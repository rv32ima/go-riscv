package riscv

import "encoding/binary"

const (
	RAMBase uint64 = 0x8000_0000
)

// Device is a memory-mapped I/O peripheral attached to a Bus.
// offset is relative to the region's Base address.
type Device interface {
	Load(offset uint64, size int) (uint64, bool)
	Store(offset uint64, size int, val uint64) bool
}

// MMIORegion maps a Device into the physical address space.
type MMIORegion struct {
	Name string
	Base uint64
	Size uint64
	Dev  Device
}

// Bus connects the CPU to main RAM and MMIO peripherals.
type Bus struct {
	RAM     []byte
	RAMBase uint64
	Regions []MMIORegion
}

// NewBus creates a Bus with ramSize bytes of zero-initialized RAM at RAMBase.
func NewBus(ramSize uint64) *Bus {
	return &Bus{
		RAM:     make([]byte, ramSize),
		RAMBase: RAMBase,
	}
}

// AddDevice registers an MMIO device at [base, base+size).
func (b *Bus) AddDevice(name string, base, size uint64, dev Device) {
	b.Regions = append(b.Regions, MMIORegion{
		Name: name,
		Base: base,
		Size: size,
		Dev:  dev,
	})
}

// RAMSlice returns a direct slice into RAM for DMA or image loading.
func (b *Bus) RAMSlice(paddr, size uint64) ([]byte, bool) {
	if paddr < b.RAMBase {
		return nil, false
	}
	off := paddr - b.RAMBase
	if size > uint64(len(b.RAM)) || off > uint64(len(b.RAM))-size {
		return nil, false
	}
	return b.RAM[off : off+size], true
}

func (b *Bus) Load8(paddr uint64) (uint64, bool) {
	if paddr >= b.RAMBase {
		off := paddr - b.RAMBase
		if off < uint64(len(b.RAM)) {
			return uint64(b.RAM[off]), true
		}
	}
	return b.mmioLoad(paddr, 1)
}

func (b *Bus) Load16(paddr uint64) (uint64, bool) {
	if paddr >= b.RAMBase {
		off := paddr - b.RAMBase
		if off+2 <= uint64(len(b.RAM)) && off <= uint64(len(b.RAM))-2 {
			return uint64(binary.LittleEndian.Uint16(b.RAM[off:])), true
		}
	}
	return b.mmioLoad(paddr, 2)
}

func (b *Bus) Load32(paddr uint64) (uint64, bool) {
	if paddr >= b.RAMBase {
		off := paddr - b.RAMBase
		if off+4 <= uint64(len(b.RAM)) && off <= uint64(len(b.RAM))-4 {
			return uint64(binary.LittleEndian.Uint32(b.RAM[off:])), true
		}
	}
	return b.mmioLoad(paddr, 4)
}

func (b *Bus) Load64(paddr uint64) (uint64, bool) {
	if paddr >= b.RAMBase {
		off := paddr - b.RAMBase
		if off+8 <= uint64(len(b.RAM)) && off <= uint64(len(b.RAM))-8 {
			return binary.LittleEndian.Uint64(b.RAM[off:]), true
		}
	}
	return b.mmioLoad(paddr, 8)
}

func (b *Bus) Store8(paddr uint64, val uint64) bool {
	if paddr >= b.RAMBase {
		off := paddr - b.RAMBase
		if off < uint64(len(b.RAM)) {
			b.RAM[off] = byte(val)
			return true
		}
	}
	return b.mmioStore(paddr, 1, val)
}

func (b *Bus) Store16(paddr uint64, val uint64) bool {
	if paddr >= b.RAMBase {
		off := paddr - b.RAMBase
		if off+2 <= uint64(len(b.RAM)) && off <= uint64(len(b.RAM))-2 {
			binary.LittleEndian.PutUint16(b.RAM[off:], uint16(val))
			return true
		}
	}
	return b.mmioStore(paddr, 2, val)
}

func (b *Bus) Store32(paddr uint64, val uint64) bool {
	if paddr >= b.RAMBase {
		off := paddr - b.RAMBase
		if off+4 <= uint64(len(b.RAM)) && off <= uint64(len(b.RAM))-4 {
			binary.LittleEndian.PutUint32(b.RAM[off:], uint32(val))
			return true
		}
	}
	return b.mmioStore(paddr, 4, val)
}

func (b *Bus) Store64(paddr uint64, val uint64) bool {
	if paddr >= b.RAMBase {
		off := paddr - b.RAMBase
		if off+8 <= uint64(len(b.RAM)) && off <= uint64(len(b.RAM))-8 {
			binary.LittleEndian.PutUint64(b.RAM[off:], val)
			return true
		}
	}
	return b.mmioStore(paddr, 8, val)
}

func (b *Bus) mmioLoad(paddr uint64, size int) (uint64, bool) {
	for i := range b.Regions {
		r := &b.Regions[i]
		if paddr >= r.Base && paddr-r.Base < r.Size {
			return r.Dev.Load(paddr-r.Base, size)
		}
	}
	return 0, false
}

func (b *Bus) mmioStore(paddr uint64, size int, val uint64) bool {
	for i := range b.Regions {
		r := &b.Regions[i]
		if paddr >= r.Base && paddr-r.Base < r.Size {
			return r.Dev.Store(paddr-r.Base, size, val)
		}
	}
	return false
}
