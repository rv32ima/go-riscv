package device

import (
	"encoding/binary"
	"io"
)

const (
	virtioBlkDeviceID uint32 = 2

	virtioBlkTIn    uint32 = 0
	virtioBlkTOut   uint32 = 1
	virtioBlkTFlush uint32 = 4
	virtioBlkTGetID uint32 = 8

	virtioBlkSOK     byte = 0
	virtioBlkSIOErr  byte = 1
	virtioBlkSUnsupp byte = 2

	virtioBlkFFlush uint64 = 1 << 9
)

// BlockStorage is the host backing store for a VirtIOBlk device (e.g. *os.File).
type BlockStorage interface {
	io.ReaderAt
	io.WriterAt
}

// VirtIOBlk implements a VirtIO block device backend.
type VirtIOBlk struct {
	store    BlockStorage
	capacity uint64 // in 512-byte sectors
	readOnly bool
}

func NewVirtIOBlk(store BlockStorage, sizeBytes uint64, readOnly bool) *VirtIOBlk {
	return &VirtIOBlk{
		store:    store,
		capacity: sizeBytes / 512,
		readOnly: readOnly,
	}
}

func (b *VirtIOBlk) DeviceID() uint32        { return virtioBlkDeviceID }
func (b *VirtIOBlk) NumQueues() int          { return 1 }
func (b *VirtIOBlk) QueueMaxSize(int) uint32 { return 128 }
func (b *VirtIOBlk) OnReset()                {}

func (b *VirtIOBlk) Features() uint64 {
	f := VirtIOFVersion1 | virtioBlkFFlush
	if b.readOnly {
		f |= 1 << 5 // VIRTIO_BLK_F_RO
	}
	return f
}

func (b *VirtIOBlk) ReadConfig(offset uint64, size int) uint64 {
	var cfg [8]byte
	binary.LittleEndian.PutUint64(cfg[:], b.capacity)
	if offset >= uint64(len(cfg)) {
		return 0
	}
	var out uint64
	for i := 0; i < size && int(offset)+i < len(cfg); i++ {
		out |= uint64(cfg[int(offset)+i]) << (8 * uint(i))
	}
	return out
}

func (b *VirtIOBlk) WriteConfig(offset uint64, size int, val uint64) {}

func (b *VirtIOBlk) OnQueueNotify(v *VirtIOMMIO, q int) {
	if q != 0 {
		return
	}
	bus := v.Bus()
	for {
		head, chain, ok := v.PopAvail(0)
		if !ok {
			return
		}
		if len(chain) < 2 {
			v.PushUsed(0, head, 0)
			continue
		}

		hdr, ok := bus.RAMSlice(chain[0].Addr, 16)
		if !ok {
			v.PushUsed(0, head, 0)
			continue
		}
		reqType := binary.LittleEndian.Uint32(hdr[0:4])
		sector := binary.LittleEndian.Uint64(hdr[8:16])

		statusDesc := chain[len(chain)-1]
		dataDescs := chain[1 : len(chain)-1]

		status := virtioBlkSOK
		var written uint32
		off := int64(sector) * 512

		switch reqType {
		case virtioBlkTIn:
			for _, d := range dataDescs {
				buf, ok := bus.RAMSlice(d.Addr, uint64(d.Len))
				if !ok {
					status = virtioBlkSIOErr
					break
				}
				if _, err := b.store.ReadAt(buf, off); err != nil && err != io.EOF {
					status = virtioBlkSIOErr
					break
				}
				off += int64(d.Len)
				written += d.Len
			}
		case virtioBlkTOut:
			if b.readOnly {
				status = virtioBlkSIOErr
			} else {
				for _, d := range dataDescs {
					buf, ok := bus.RAMSlice(d.Addr, uint64(d.Len))
					if !ok {
						status = virtioBlkSIOErr
						break
					}
					if _, err := b.store.WriteAt(buf, off); err != nil {
						status = virtioBlkSIOErr
						break
					}
					off += int64(d.Len)
				}
			}
		case virtioBlkTFlush:
			// No-op flush succeeds cleanly
		case virtioBlkTGetID:
			if len(dataDescs) > 0 {
				if buf, ok := bus.RAMSlice(dataDescs[0].Addr, uint64(dataDescs[0].Len)); ok {
					clear(buf)
					n := copy(buf, "go-riscv-blk")
					written += uint32(n)
				}
			}
		default:
			status = virtioBlkSUnsupp
		}

		bus.Store8(statusDesc.Addr, uint64(status))
		v.PushUsed(0, head, written+1)
	}
}
