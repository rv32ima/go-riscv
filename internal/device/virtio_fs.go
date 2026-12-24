package device

import (
	"bytes"
	"encoding/binary"
)

// VirtIO-FS (OASIS VirtIO 1.2 §5.11, DeviceID = 26) + Linux FUSE 7.31 wire protocol.

const (
	VirtIODeviceFS uint32 = 26

	// FUSE opcodes (include/uapi/linux/fuse.h)
	fuseLookup      uint32 = 1
	fuseForget      uint32 = 2
	fuseGetAttr     uint32 = 3
	fuseSetAttr     uint32 = 4
	fuseUnlink      uint32 = 10
	fuseOpen        uint32 = 14
	fuseRead        uint32 = 15
	fuseWrite       uint32 = 16
	fuseStatFS      uint32 = 17
	fuseRelease     uint32 = 18
	fuseFsync       uint32 = 20
	fuseFlush       uint32 = 25
	fuseInit        uint32 = 26
	fuseOpenDir     uint32 = 27
	fuseReadDir     uint32 = 28
	fuseReleaseDir  uint32 = 29
	fuseAccess      uint32 = 34
	fuseCreate      uint32 = 35
	fuseDestroy     uint32 = 38
	fuseBatchForget uint32 = 42

	fuseInHeaderSize  = 40
	fuseOutHeaderSize = 16
	fuseAttrSize      = 88
	fuseEntryOutSize  = 128
	fuseAttrOutSize   = 104
	fuseOpenOutSize   = 16
	fuseInitOutSize   = 64

	fuseFopenDirectIO uint32 = 1 << 0
	fuseFattrSize     uint32 = 1 << 3

	dtDir uint32 = 4
	dtReg uint32 = 8

	fuseENOENT int32 = -2
	fuseEIO    int32 = -5
	fuseEINVAL int32 = -22
	fuseENOSYS int32 = -38
)

// VirtIOFS exposes a DOMFS over VirtIO-FS (mount -t virtiofs <tag> /dom).
type VirtIOFS struct {
	tag    string
	fs     *DOMFS
	nextFH uint64
}

func NewVirtIOFS(tag string, fs *DOMFS) *VirtIOFS {
	if tag == "" {
		tag = "dom"
	}
	return &VirtIOFS{
		tag:    tag,
		fs:     fs,
		nextFH: 1,
	}
}

func (f *VirtIOFS) DeviceID() uint32        { return VirtIODeviceFS }
func (f *VirtIOFS) Features() uint64        { return VirtIOFVersion1 }
func (f *VirtIOFS) NumQueues() int          { return 2 } // queue 0: hiprio, queue 1: request
func (f *VirtIOFS) QueueMaxSize(q int) uint32 { return 128 }
func (f *VirtIOFS) OnReset()                {}

func (f *VirtIOFS) ReadConfig(offset uint64, size int) uint64 {
	// struct virtio_fs_config { u8 tag[36]; le32 num_request_queues; }
	var cfg [40]byte
	copy(cfg[:36], f.tag)
	binary.LittleEndian.PutUint32(cfg[36:40], 1)
	if offset >= uint64(len(cfg)) {
		return 0
	}
	var out uint64
	for i := 0; i < size && int(offset)+i < len(cfg); i++ {
		out |= uint64(cfg[int(offset)+i]) << (8 * uint(i))
	}
	return out
}

func (f *VirtIOFS) WriteConfig(offset uint64, size int, val uint64) {}

func (f *VirtIOFS) OnQueueNotify(v *VirtIOMMIO, q int) {
	for {
		head, chain, ok := v.PopAvail(q)
		if !ok {
			return
		}
		written := f.handleChain(v, chain)
		v.PushUsed(q, head, written)
	}
}

func (f *VirtIOFS) handleChain(v *VirtIOMMIO, chain []VirtDesc) uint32 {
	bus := v.Bus()

	// Gather device-readable input bytes and device-writable output descriptors.
	var inBuf bytes.Buffer
	var outDescs []VirtDesc
	for _, d := range chain {
		if (d.Flags & virtqDescFWrite) == 0 {
			if s, ok := bus.RAMSlice(d.Addr, uint64(d.Len)); ok {
				inBuf.Write(s)
			}
		} else {
			outDescs = append(outDescs, d)
		}
	}

	in := inBuf.Bytes()
	if len(in) < fuseInHeaderSize {
		return 0
	}

	opcode := binary.LittleEndian.Uint32(in[4:8])
	unique := binary.LittleEndian.Uint64(in[8:16])
	nodeid := binary.LittleEndian.Uint64(in[16:24])
	body := in[fuseInHeaderSize:]

	// FORGET / BATCH_FORGET expect no reply.
	if opcode == fuseForget || opcode == fuseBatchForget {
		return 0
	}

	errno, payload := f.dispatch(opcode, nodeid, body)

	// Build reply: fuse_out_header + payload
	totalLen := fuseOutHeaderSize + len(payload)
	resp := make([]byte, totalLen)
	binary.LittleEndian.PutUint32(resp[0:4], uint32(totalLen))
	binary.LittleEndian.PutUint32(resp[4:8], uint32(errno))
	binary.LittleEndian.PutUint64(resp[8:16], unique)
	if len(payload) > 0 {
		copy(resp[fuseOutHeaderSize:], payload)
	}

	// Scatter reply into device-writable descriptors
	var written uint32
	rem := resp
	for _, d := range outDescs {
		if len(rem) == 0 {
			break
		}
		dst, ok := bus.RAMSlice(d.Addr, uint64(d.Len))
		if !ok {
			break
		}
		n := copy(dst, rem)
		written += uint32(n)
		rem = rem[n:]
	}
	return written
}

func putFuseAttr(dst []byte, e fsEntry) {
	// struct fuse_attr (88 bytes)
	binary.LittleEndian.PutUint64(dst[0:8], e.ino)
	binary.LittleEndian.PutUint64(dst[8:16], e.size)
	binary.LittleEndian.PutUint64(dst[16:24], (e.size+511)/512)
	binary.LittleEndian.PutUint32(dst[60:64], e.mode)
	nlink := uint32(1)
	if e.isDir {
		nlink = 2
	}
	binary.LittleEndian.PutUint32(dst[64:68], nlink)
	binary.LittleEndian.PutUint32(dst[80:84], 4096) // blksize
}

func encodeEntryOut(e fsEntry) []byte {
	out := make([]byte, fuseEntryOutSize)
	binary.LittleEndian.PutUint64(out[0:8], e.ino)
	binary.LittleEndian.PutUint64(out[8:16], 1) // generation
	// entry_valid = 0, attr_valid = 0 => always re-fetch live DOM state!
	putFuseAttr(out[40:40+fuseAttrSize], e)
	return out
}

func encodeAttrOut(e fsEntry) []byte {
	out := make([]byte, fuseAttrOutSize)
	// attr_valid = 0 => always fresh!
	putFuseAttr(out[16:16+fuseAttrSize], e)
	return out
}

func cstr(b []byte) string {
	if idx := bytes.IndexByte(b, 0); idx >= 0 {
		return string(b[:idx])
	}
	return string(b)
}

func (f *VirtIOFS) dispatch(opcode uint32, nodeid uint64, body []byte) (int32, []byte) {
	switch opcode {
	case fuseInit:
		out := make([]byte, fuseInitOutSize)
		binary.LittleEndian.PutUint32(out[0:4], 7)     // major
		binary.LittleEndian.PutUint32(out[4:8], 31)    // minor
		binary.LittleEndian.PutUint32(out[8:12], 65536) // max_readahead
		binary.LittleEndian.PutUint32(out[12:16], 0)   // flags (no READDIRPLUS -> clean READDIR)
		binary.LittleEndian.PutUint16(out[16:18], 16)  // max_background
		binary.LittleEndian.PutUint16(out[18:20], 12)  // congestion_threshold
		binary.LittleEndian.PutUint32(out[20:24], 65536) // max_write
		binary.LittleEndian.PutUint32(out[24:28], 1)   // time_gran
		binary.LittleEndian.PutUint16(out[28:30], 32)  // max_pages
		return 0, out

	case fuseDestroy, fuseAccess, fuseFsync, fuseReleaseDir:
		return 0, nil

	case fuseStatFS:
		// struct fuse_kstatfs (80 bytes)
		out := make([]byte, 80)
		binary.LittleEndian.PutUint64(out[0:8], 1024)  // blocks
		binary.LittleEndian.PutUint64(out[8:16], 512)  // bfree
		binary.LittleEndian.PutUint64(out[16:24], 512) // bavail
		binary.LittleEndian.PutUint64(out[24:32], 1024) // files
		binary.LittleEndian.PutUint64(out[32:40], 512) // ffree
		binary.LittleEndian.PutUint32(out[40:44], 4096) // bsize
		binary.LittleEndian.PutUint32(out[44:48], 255) // namelen
		binary.LittleEndian.PutUint32(out[48:52], 4096) // frsize
		return 0, out

	case fuseLookup:
		name := cstr(body)
		e, ok := f.fs.Lookup(nodeid, name)
		if !ok {
			return fuseENOENT, nil
		}
		return 0, encodeEntryOut(e)

	case fuseGetAttr:
		e, ok := f.fs.GetAttr(nodeid)
		if !ok {
			return fuseENOENT, nil
		}
		return 0, encodeAttrOut(e)

	case fuseSetAttr:
		if len(body) < 24 {
			return fuseEINVAL, nil
		}
		valid := binary.LittleEndian.Uint32(body[0:4])
		if (valid & fuseFattrSize) != 0 {
			size := binary.LittleEndian.Uint64(body[16:24])
			e, errno := f.fs.Truncate(nodeid, size)
			if errno != 0 {
				return errno, nil
			}
			return 0, encodeAttrOut(e)
		}
		e, ok := f.fs.GetAttr(nodeid)
		if !ok {
			return fuseENOENT, nil
		}
		return 0, encodeAttrOut(e)

	case fuseOpen:
		if _, ok := f.fs.GetAttr(nodeid); !ok {
			return fuseENOENT, nil
		}
		f.nextFH++
		out := make([]byte, fuseOpenOutSize)
		binary.LittleEndian.PutUint64(out[0:8], f.nextFH)
		binary.LittleEndian.PutUint32(out[8:12], fuseFopenDirectIO)
		return 0, out

	case fuseOpenDir:
		if e, ok := f.fs.GetAttr(nodeid); !ok || !e.isDir {
			return fuseENOENT, nil
		}
		f.nextFH++
		out := make([]byte, fuseOpenOutSize)
		binary.LittleEndian.PutUint64(out[0:8], f.nextFH)
		return 0, out

	case fuseRead:
		if len(body) < 20 {
			return fuseEINVAL, nil
		}
		offset := binary.LittleEndian.Uint64(body[8:16])
		size := binary.LittleEndian.Uint32(body[16:20])
		data, ok := f.fs.Read(nodeid, offset, size)
		if !ok {
			return fuseENOENT, nil
		}
		return 0, data

	case fuseWrite:
		if len(body) < 40 {
			return fuseEINVAL, nil
		}
		offset := binary.LittleEndian.Uint64(body[8:16])
		size := binary.LittleEndian.Uint32(body[16:20])
		payload := body[40:]
		if uint32(len(payload)) > size {
			payload = payload[:size]
		}
		n, errno := f.fs.Write(nodeid, offset, payload)
		if errno != 0 {
			return errno, nil
		}
		out := make([]byte, 8)
		binary.LittleEndian.PutUint32(out[0:4], n)
		return 0, out

	case fuseFlush, fuseRelease:
		f.fs.Flush(nodeid)
		return 0, nil

	case fuseReadDir:
		if len(body) < 20 {
			return fuseEINVAL, nil
		}
		offset := binary.LittleEndian.Uint64(body[8:16])
		maxSize := binary.LittleEndian.Uint32(body[16:20])
		entries, ok := f.fs.ReadDir(nodeid)
		if !ok {
			return fuseENOENT, nil
		}
		var buf bytes.Buffer
		for i := int(offset); i < len(entries); i++ {
			e := entries[i]
			nameBytes := []byte(e.name)
			recLen := (24 + len(nameBytes) + 7) &^ 7
			if uint32(buf.Len()+recLen) > maxSize {
				break
			}
			var hdr [24]byte
			binary.LittleEndian.PutUint64(hdr[0:8], e.ino)
			binary.LittleEndian.PutUint64(hdr[8:16], uint64(i+1)) // next offset
			binary.LittleEndian.PutUint32(hdr[16:20], uint32(len(nameBytes)))
			typ := dtReg
			if e.isDir {
				typ = dtDir
			}
			binary.LittleEndian.PutUint32(hdr[20:24], typ)
			buf.Write(hdr[:])
			buf.Write(nameBytes)
			for pad := recLen - 24 - len(nameBytes); pad > 0; pad-- {
				buf.WriteByte(0)
			}
		}
		return 0, buf.Bytes()

	case fuseCreate:
		if len(body) < 16 {
			return fuseEINVAL, nil
		}
		name := cstr(body[16:])
		e, errno := f.fs.Create(nodeid, name)
		if errno != 0 {
			return errno, nil
		}
		f.nextFH++
		out := make([]byte, fuseEntryOutSize+fuseOpenOutSize)
		copy(out[:fuseEntryOutSize], encodeEntryOut(e))
		binary.LittleEndian.PutUint64(out[fuseEntryOutSize:fuseEntryOutSize+8], f.nextFH)
		binary.LittleEndian.PutUint32(out[fuseEntryOutSize+8:fuseEntryOutSize+12], fuseFopenDirectIO)
		return 0, out

	case fuseUnlink:
		name := cstr(body)
		errno := f.fs.Unlink(nodeid, name)
		return errno, nil

	default:
		return fuseENOSYS, nil
	}
}
