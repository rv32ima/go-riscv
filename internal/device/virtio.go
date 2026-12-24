package device

import (
	"encoding/binary"
	"sync"

	"github.com/rv32ima/go-riscv/internal/riscv"
)

const (
	VirtIOMMIOBase   uint64 = 0x1000_1000
	VirtIOMMIOStride uint64 = 0x1000
	VirtIOMMIOSize   uint64 = 0x1000

	virtioMagic    uint32 = 0x74726976 // "virt"
	virtioVersion  uint32 = 2          // modern virtio-mmio
	virtioVendorID uint32 = 0x554d4551 // "QEMU"

	VirtIOFVersion1 uint64 = 1 << 32

	virtqDescFNext  uint16 = 1
	virtqDescFWrite uint16 = 2
)

// VirtDesc represents one descriptor in a VirtIO split virtqueue chain.
type VirtDesc struct {
	Addr  uint64
	Len   uint32
	Flags uint16
	Next  uint16
}

type virtQueue struct {
	numMax    uint32
	num       uint32
	ready     bool
	descAddr  uint64
	availAddr uint64
	usedAddr  uint64
	lastAvail uint16
}

// VirtIOBackend implements device-specific behavior on top of VirtIOMMIO.
type VirtIOBackend interface {
	DeviceID() uint32
	Features() uint64
	NumQueues() int
	QueueMaxSize(q int) uint32
	ReadConfig(offset uint64, size int) uint64
	WriteConfig(offset uint64, size int, val uint64)
	OnQueueNotify(v *VirtIOMMIO, q int)
	OnReset()
}

// VirtIOMMIO implements a modern (v2) VirtIO MMIO transport with split virtqueues.
type VirtIOMMIO struct {
	mu sync.Mutex

	bus     *riscv.Bus
	backend VirtIOBackend
	onIRQ   func(bool)

	devFeatSel uint32
	drvFeatSel uint32
	drvFeat    uint64
	queueSel   uint32
	status     uint32
	intStatus  uint32
	configGen  uint32

	queues []virtQueue
}

func NewVirtIOMMIO(bus *riscv.Bus, backend VirtIOBackend, onIRQ func(bool)) *VirtIOMMIO {
	nq := backend.NumQueues()
	queues := make([]virtQueue, nq)
	for i := range queues {
		queues[i].numMax = backend.QueueMaxSize(i)
	}
	return &VirtIOMMIO{
		bus:     bus,
		backend: backend,
		onIRQ:   onIRQ,
		queues:  queues,
	}
}

func (v *VirtIOMMIO) Bus() *riscv.Bus {
	return v.bus
}

func (v *VirtIOMMIO) resetLocked() {
	v.devFeatSel = 0
	v.drvFeatSel = 0
	v.drvFeat = 0
	v.queueSel = 0
	v.status = 0
	v.intStatus = 0
	for i := range v.queues {
		max := v.queues[i].numMax
		v.queues[i] = virtQueue{numMax: max}
	}
	v.backend.OnReset()
	if v.onIRQ != nil {
		v.onIRQ(false)
	}
}

// PopAvail pops the next available descriptor chain from queue qIdx.
// Must be called with v.mu held (e.g. inside OnQueueNotify or via WithLock).
func (v *VirtIOMMIO) PopAvail(qIdx int) (uint16, []VirtDesc, bool) {
	if qIdx < 0 || qIdx >= len(v.queues) {
		return 0, nil, false
	}
	q := &v.queues[qIdx]
	if !q.ready || q.num == 0 {
		return 0, nil, false
	}

	availIdx, ok := v.bus.Load16(q.availAddr + 2)
	if !ok || uint16(availIdx) == q.lastAvail {
		return 0, nil, false
	}

	ringOff := uint64(q.lastAvail%uint16(q.num)) * 2
	head64, ok := v.bus.Load16(q.availAddr + 4 + ringOff)
	if !ok {
		return 0, nil, false
	}
	head := uint16(head64)
	q.lastAvail++

	var chain []VirtDesc
	idx := head
	for range q.num {
		descBytes, ok := v.bus.RAMSlice(q.descAddr+uint64(idx)*16, 16)
		if !ok {
			return 0, nil, false
		}
		d := VirtDesc{
			Addr:  binary.LittleEndian.Uint64(descBytes[0:8]),
			Len:   binary.LittleEndian.Uint32(descBytes[8:12]),
			Flags: binary.LittleEndian.Uint16(descBytes[12:14]),
			Next:  binary.LittleEndian.Uint16(descBytes[14:16]),
		}
		chain = append(chain, d)
		if (d.Flags & virtqDescFNext) == 0 {
			break
		}
		idx = d.Next
	}
	return head, chain, len(chain) > 0
}

// PushUsed writes a completed descriptor chain to the used ring and raises the device IRQ.
// Must be called with v.mu held.
func (v *VirtIOMMIO) PushUsed(qIdx int, head uint16, written uint32) {
	if qIdx < 0 || qIdx >= len(v.queues) {
		return
	}
	q := &v.queues[qIdx]
	if !q.ready || q.num == 0 {
		return
	}

	usedIdx64, ok := v.bus.Load16(q.usedAddr + 2)
	if !ok {
		return
	}
	usedIdx := uint16(usedIdx64)
	elemOff := uint64(usedIdx%uint16(q.num)) * 8
	v.bus.Store32(q.usedAddr+4+elemOff, uint64(head))
	v.bus.Store32(q.usedAddr+4+elemOff+4, uint64(written))
	v.bus.Store16(q.usedAddr+2, uint64(usedIdx+1))

	v.intStatus |= 1
}

// NotifyIRQ updates the external PLIC IRQ line. Call outside lock or via helper.
func (v *VirtIOMMIO) syncIRQLocked() {
	if v.onIRQ != nil {
		v.onIRQ(v.intStatus != 0)
	}
}

// WithLock executes fn while holding the transport mutex, then refreshes the IRQ line.
func (v *VirtIOMMIO) WithLock(fn func()) {
	v.mu.Lock()
	fn()
	irq := v.intStatus != 0
	v.mu.Unlock()
	if v.onIRQ != nil {
		v.onIRQ(irq)
	}
}

func (v *VirtIOMMIO) Load(offset uint64, size int) (uint64, bool) {
	v.mu.Lock()
	defer v.mu.Unlock()

	if offset >= 0x100 {
		return v.backend.ReadConfig(offset-0x100, size), true
	}

	switch offset {
	case 0x000:
		return uint64(virtioMagic), true
	case 0x004:
		return uint64(virtioVersion), true
	case 0x008:
		return uint64(v.backend.DeviceID()), true
	case 0x00c:
		return uint64(virtioVendorID), true
	case 0x010:
		feats := v.backend.Features()
		if v.devFeatSel == 0 {
			return feats & 0xffff_ffff, true
		}
		if v.devFeatSel == 1 {
			return feats >> 32, true
		}
		return 0, true
	case 0x034:
		if int(v.queueSel) < len(v.queues) {
			return uint64(v.queues[v.queueSel].numMax), true
		}
		return 0, true
	case 0x044:
		if int(v.queueSel) < len(v.queues) && v.queues[v.queueSel].ready {
			return 1, true
		}
		return 0, true
	case 0x060:
		return uint64(v.intStatus), true
	case 0x070:
		return uint64(v.status), true
	case 0x0fc:
		return uint64(v.configGen), true
	default:
		return 0, true
	}
}

func (v *VirtIOMMIO) Store(offset uint64, size int, val uint64) bool {
	v.mu.Lock()

	if offset >= 0x100 {
		v.backend.WriteConfig(offset-0x100, size, val)
		v.mu.Unlock()
		return true
	}

	val32 := uint32(val)
	switch offset {
	case 0x014:
		v.devFeatSel = val32
	case 0x020:
		if v.drvFeatSel == 0 {
			v.drvFeat = (v.drvFeat & 0xffff_ffff_0000_0000) | uint64(val32)
		} else if v.drvFeatSel == 1 {
			v.drvFeat = (v.drvFeat & 0x0000_0000_ffff_ffff) | (uint64(val32) << 32)
		}
	case 0x024:
		v.drvFeatSel = val32
	case 0x030:
		v.queueSel = val32
	case 0x038:
		if int(v.queueSel) < len(v.queues) {
			v.queues[v.queueSel].num = val32
		}
	case 0x044:
		if int(v.queueSel) < len(v.queues) {
			v.queues[v.queueSel].ready = val32 != 0
		}
	case 0x050:
		q := int(val32)
		v.backend.OnQueueNotify(v, q)
		irq := v.intStatus != 0
		v.mu.Unlock()
		if v.onIRQ != nil {
			v.onIRQ(irq)
		}
		return true
	case 0x064:
		v.intStatus &^= val32
		irq := v.intStatus != 0
		v.mu.Unlock()
		if v.onIRQ != nil {
			v.onIRQ(irq)
		}
		return true
	case 0x070:
		if val32 == 0 {
			v.resetLocked()
		} else {
			v.status = val32
		}
	case 0x080:
		if int(v.queueSel) < len(v.queues) {
			q := &v.queues[v.queueSel]
			q.descAddr = (q.descAddr & 0xffff_ffff_0000_0000) | uint64(val32)
		}
	case 0x084:
		if int(v.queueSel) < len(v.queues) {
			q := &v.queues[v.queueSel]
			q.descAddr = (q.descAddr & 0x0000_0000_ffff_ffff) | (uint64(val32) << 32)
		}
	case 0x090:
		if int(v.queueSel) < len(v.queues) {
			q := &v.queues[v.queueSel]
			q.availAddr = (q.availAddr & 0xffff_ffff_0000_0000) | uint64(val32)
		}
	case 0x094:
		if int(v.queueSel) < len(v.queues) {
			q := &v.queues[v.queueSel]
			q.availAddr = (q.availAddr & 0x0000_0000_ffff_ffff) | (uint64(val32) << 32)
		}
	case 0x0a0:
		if int(v.queueSel) < len(v.queues) {
			q := &v.queues[v.queueSel]
			q.usedAddr = (q.usedAddr & 0xffff_ffff_0000_0000) | uint64(val32)
		}
	case 0x0a4:
		if int(v.queueSel) < len(v.queues) {
			q := &v.queues[v.queueSel]
			q.usedAddr = (q.usedAddr & 0x0000_0000_ffff_ffff) | (uint64(val32) << 32)
		}
	}

	v.mu.Unlock()
	return true
}
