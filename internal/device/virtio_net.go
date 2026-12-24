package device

import (
	"bytes"
	"sync"
)

// VirtIO-Net (OASIS VirtIO 1.2 §5.1, DeviceID = 1) modern v2 split-virtqueue NIC.

const (
	VirtIODeviceNet uint32 = 1

	virtioNetFMAC    uint64 = 1 << 5
	virtioNetFStatus uint64 = 1 << 16

	virtioNetSLinkUp uint16 = 1

	// Modern v2 virtio_net_hdr_v1 is always 12 bytes.
	virtioNetHdrSize = 12
)

// VirtIONet implements a standard L2 Ethernet NIC over VirtIO MMIO.
type VirtIONet struct {
	mu      sync.Mutex
	mmio    *VirtIOMMIO
	mac     [6]byte
	onTX    func([]byte)
	inTX    bool     // true while OnQueueNotify(1) holds v.mu; avoids re-entrant v.WithLock deadlock
	pending [][]byte // RX frames queued while rxq had no available descriptors or during re-entrant TX
}

// NewVirtIONet creates a VirtIO-Net device with the given MAC (defaults to 02:ca:70:0d:13:37)
// and callback invoked on every raw L2 Ethernet frame transmitted by the guest.
func NewVirtIONet(mac [6]byte, onTX func([]byte)) *VirtIONet {
	if mac == ([6]byte{}) {
		mac = [6]byte{0x02, 0xca, 0x70, 0x0d, 0x13, 0x37}
	}
	return &VirtIONet{
		mac:  mac,
		onTX: onTX,
	}
}

// Attach binds the owning VirtIOMMIO transport so PushFrame can deliver RX packets asynchronously.
func (n *VirtIONet) Attach(mmio *VirtIOMMIO) {
	n.mu.Lock()
	n.mmio = mmio
	n.mu.Unlock()
}

// MAC returns the guest interface's 6-byte Ethernet address.
func (n *VirtIONet) MAC() [6]byte { return n.mac }

func (n *VirtIONet) DeviceID() uint32        { return VirtIODeviceNet }
func (n *VirtIONet) Features() uint64        { return VirtIOFVersion1 | virtioNetFMAC | virtioNetFStatus }
func (n *VirtIONet) NumQueues() int          { return 2 } // queue 0: RX, queue 1: TX
func (n *VirtIONet) QueueMaxSize(q int) uint32 { return 128 }

func (n *VirtIONet) OnReset() {
	n.mu.Lock()
	n.pending = n.pending[:0]
	n.mu.Unlock()
}

func (n *VirtIONet) ReadConfig(offset uint64, size int) uint64 {
	// struct virtio_net_config { u8 mac[6]; le16 status; }
	var cfg [8]byte
	copy(cfg[0:6], n.mac[:])
	cfg[6] = byte(virtioNetSLinkUp)
	cfg[7] = byte(virtioNetSLinkUp >> 8)
	if offset >= uint64(len(cfg)) {
		return 0
	}
	var out uint64
	for i := 0; i < size && int(offset)+i < len(cfg); i++ {
		out |= uint64(cfg[int(offset)+i]) << (8 * uint(i))
	}
	return out
}

func (n *VirtIONet) WriteConfig(offset uint64, size int, val uint64) {}

func (n *VirtIONet) OnQueueNotify(v *VirtIOMMIO, q int) {
	switch q {
	case 0: // RX queue refilled by guest -> drain any queued inbound frames
		n.drainPendingLocked(v)
	case 1: // TX queue -> read guest Ethernet frames and emit via onTX
		n.mu.Lock()
		n.inTX = true
		n.mu.Unlock()
		for {
			head, chain, ok := v.PopAvail(1)
			if !ok {
				break
			}
			var raw bytes.Buffer
			bus := v.Bus()
			for _, d := range chain {
				if (d.Flags & virtqDescFWrite) == 0 {
					if s, ok := bus.RAMSlice(d.Addr, uint64(d.Len)); ok {
						raw.Write(s)
					}
				}
			}
			v.PushUsed(1, head, 0)
			data := raw.Bytes()
			if len(data) > virtioNetHdrSize && n.onTX != nil {
				frame := make([]byte, len(data)-virtioNetHdrSize)
				copy(frame, data[virtioNetHdrSize:])
				n.onTX(frame)
			}
		}
		n.mu.Lock()
		n.inTX = false
		n.mu.Unlock()
		n.drainPendingLocked(v)
	}
}

// PushFrame injects an inbound raw L2 Ethernet frame into the guest's eth0 RX queue.
func (n *VirtIONet) PushFrame(frame []byte) bool {
	if len(frame) == 0 {
		return false
	}
	cp := make([]byte, len(frame))
	copy(cp, frame)

	n.mu.Lock()
	v := n.mmio
	if v == nil {
		n.mu.Unlock()
		return false
	}
	// If invoked synchronously from inside onTX (while v.mu is already held),
	// enqueue and let OnQueueNotify(1) drain immediately after the TX loop.
	if n.inTX {
		if len(n.pending) < 128 {
			n.pending = append(n.pending, cp)
		}
		n.mu.Unlock()
		return true
	}
	n.mu.Unlock()

	delivered := false
	v.WithLock(func() {
		if n.deliverOneLocked(v, cp) {
			delivered = true
			return
		}
		n.mu.Lock()
		if len(n.pending) < 128 {
			n.pending = append(n.pending, cp)
		}
		n.mu.Unlock()
	})
	return delivered
}

func (n *VirtIONet) drainPendingLocked(v *VirtIOMMIO) {
	for {
		n.mu.Lock()
		if len(n.pending) == 0 {
			n.mu.Unlock()
			return
		}
		frame := n.pending[0]
		n.mu.Unlock()

		if !n.deliverOneLocked(v, frame) {
			return
		}
		n.mu.Lock()
		if len(n.pending) > 0 {
			n.pending = n.pending[1:]
		}
		n.mu.Unlock()
	}
}

func (n *VirtIONet) deliverOneLocked(v *VirtIOMMIO, frame []byte) bool {
	head, chain, ok := v.PopAvail(0)
	if !ok {
		return false
	}
	bus := v.Bus()
	pkt := make([]byte, virtioNetHdrSize+len(frame))
	// 12-byte virtio_net_hdr_v1 stays zeroed (no checksum/GSO offload), followed by raw Ethernet frame.
	copy(pkt[virtioNetHdrSize:], frame)

	var written uint32
	rem := pkt
	for _, d := range chain {
		if (d.Flags & virtqDescFWrite) == 0 {
			continue
		}
		if len(rem) == 0 {
			break
		}
		dst, ok := bus.RAMSlice(d.Addr, uint64(d.Len))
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
