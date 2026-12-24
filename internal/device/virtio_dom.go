package device

import (
	"bytes"
	"encoding/binary"
	"sync"
)

// VirtIO-DOM (custom vendor device, DeviceID = 0x444f "DO"):
// Bidirectional packet-framed bridge between Linux /dev/dom0 and a browser
// Preact Virtual-DOM reconciler.
//
// Wire header (8 bytes, little-endian) on both RX (q0) and TX (q1):
//   [0..4] client_id (uint32): per-open() fd identifier (1..N; 0 = broadcast)
//   [4..8] msg_type  (uint32): 0 = DATA (UTF-8 JSON payload), 1 = CLOSE (fd closed)

const (
	VirtIODeviceDOM uint32 = 0x444f // "DO"

	VirtIODOMVersion  uint32 = 1
	VirtIODOMMaxBytes uint32 = 65536

	VirtIODOMMsgData  uint32 = 0
	VirtIODOMMsgClose uint32 = 1

	virtioDOMHdrSize = 8
)

type virtioDOMPending struct {
	clientID uint32
	msgType  uint32
	payload  []byte
}

// VirtIODOM implements a bidirectional packet-framed VirtIO MMIO bridge for /dev/dom0.
type VirtIODOM struct {
	mu      sync.Mutex
	mmio    *VirtIOMMIO
	onTX    func(clientID uint32, msgType uint32, payload []byte)
	inTX    bool
	pending []virtioDOMPending
}

// NewVirtIODOM creates a VirtIO-DOM device whose onTX callback is invoked for every
// packet transmitted by Linux guests writing to or closing /dev/dom0.
func NewVirtIODOM(onTX func(clientID uint32, msgType uint32, payload []byte)) *VirtIODOM {
	return &VirtIODOM{onTX: onTX}
}

// Attach binds the owning VirtIOMMIO transport so PushEvent can deliver RX packets asynchronously.
func (d *VirtIODOM) Attach(mmio *VirtIOMMIO) {
	d.mu.Lock()
	d.mmio = mmio
	d.mu.Unlock()
}

func (d *VirtIODOM) DeviceID() uint32          { return VirtIODeviceDOM }
func (d *VirtIODOM) Features() uint64          { return VirtIOFVersion1 }
func (d *VirtIODOM) NumQueues() int            { return 2 } // queue 0: RX (host->guest), queue 1: TX (guest->host)
func (d *VirtIODOM) QueueMaxSize(q int) uint32 { return 64 }

func (d *VirtIODOM) OnReset() {
	d.mu.Lock()
	d.pending = d.pending[:0]
	d.mu.Unlock()
}

func (d *VirtIODOM) ReadConfig(offset uint64, size int) uint64 {
	// struct virtio_dom_config { le32 version; le32 max_msg_bytes; }
	var cfg [8]byte
	binary.LittleEndian.PutUint32(cfg[0:4], VirtIODOMVersion)
	binary.LittleEndian.PutUint32(cfg[4:8], VirtIODOMMaxBytes)
	if offset >= uint64(len(cfg)) {
		return 0
	}
	var out uint64
	for i := 0; i < size && int(offset)+i < len(cfg); i++ {
		out |= uint64(cfg[int(offset)+i]) << (8 * uint(i))
	}
	return out
}

func (d *VirtIODOM) WriteConfig(offset uint64, size int, val uint64) {}

func (d *VirtIODOM) OnQueueNotify(v *VirtIOMMIO, q int) {
	switch q {
	case 0: // RX queue refilled by guest -> drain queued browser events
		d.drainPendingLocked(v)
	case 1: // TX queue -> read guest VDOM packets and invoke onTX
		d.mu.Lock()
		d.inTX = true
		d.mu.Unlock()
		for {
			head, chain, ok := v.PopAvail(1)
			if !ok {
				break
			}
			var raw bytes.Buffer
			bus := v.Bus()
			for _, desc := range chain {
				if (desc.Flags & virtqDescFWrite) == 0 {
					if s, ok := bus.RAMSlice(desc.Addr, uint64(desc.Len)); ok {
						raw.Write(s)
					}
				}
			}
			v.PushUsed(1, head, 0)
			data := raw.Bytes()
			if len(data) >= virtioDOMHdrSize && d.onTX != nil {
				clientID := binary.LittleEndian.Uint32(data[0:4])
				msgType := binary.LittleEndian.Uint32(data[4:8])
				var payload []byte
				if len(data) > virtioDOMHdrSize {
					payload = make([]byte, len(data)-virtioDOMHdrSize)
					copy(payload, data[virtioDOMHdrSize:])
				}
				d.onTX(clientID, msgType, payload)
			}
		}
		d.mu.Lock()
		d.inTX = false
		d.mu.Unlock()
		d.drainPendingLocked(v)
	}
}

// PushEvent injects a browser UI event packet (JSON UTF-8) into the guest's RX queue
// targeting the given open /dev/dom0 client_id (0 = broadcast).
func (d *VirtIODOM) PushEvent(clientID uint32, payload []byte) bool {
	if len(payload) == 0 {
		return false
	}
	cp := make([]byte, len(payload))
	copy(cp, payload)
	msg := virtioDOMPending{
		clientID: clientID,
		msgType:  VirtIODOMMsgData,
		payload:  cp,
	}

	d.mu.Lock()
	v := d.mmio
	if v == nil {
		d.mu.Unlock()
		return false
	}
	if d.inTX {
		if len(d.pending) < 128 {
			d.pending = append(d.pending, msg)
		}
		d.mu.Unlock()
		return true
	}
	d.mu.Unlock()

	delivered := false
	v.WithLock(func() {
		if d.deliverOneLocked(v, msg) {
			delivered = true
			return
		}
		d.mu.Lock()
		if len(d.pending) < 128 {
			d.pending = append(d.pending, msg)
		}
		d.mu.Unlock()
	})
	return delivered
}

func (d *VirtIODOM) drainPendingLocked(v *VirtIOMMIO) {
	for {
		d.mu.Lock()
		if len(d.pending) == 0 {
			d.mu.Unlock()
			return
		}
		msg := d.pending[0]
		d.mu.Unlock()

		if !d.deliverOneLocked(v, msg) {
			return
		}
		d.mu.Lock()
		if len(d.pending) > 0 {
			d.pending = d.pending[1:]
		}
		d.mu.Unlock()
	}
}

func (d *VirtIODOM) deliverOneLocked(v *VirtIOMMIO, msg virtioDOMPending) bool {
	head, chain, ok := v.PopAvail(0)
	if !ok {
		return false
	}
	bus := v.Bus()
	pkt := make([]byte, virtioDOMHdrSize+len(msg.payload))
	binary.LittleEndian.PutUint32(pkt[0:4], msg.clientID)
	binary.LittleEndian.PutUint32(pkt[4:8], msg.msgType)
	copy(pkt[virtioDOMHdrSize:], msg.payload)

	var written uint32
	rem := pkt
	for _, desc := range chain {
		if (desc.Flags & virtqDescFWrite) == 0 {
			continue
		}
		if len(rem) == 0 {
			break
		}
		dst, ok := bus.RAMSlice(desc.Addr, uint64(desc.Len))
		if !ok {
			break
		}
		copied := copy(dst, rem)
		written += uint32(copied)
		rem = rem[copied:]
	}
	v.PushUsed(0, head, written)
	return true
}
