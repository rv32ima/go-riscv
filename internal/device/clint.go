package device

import (
	"math"
	"time"

	"github.com/rv32ima/go-riscv/internal/riscv"
)

const (
	CLINTBase uint64 = 0x0200_0000
	CLINTSize uint64 = 0x10000

	// TimebaseFreq is 10 MHz (100ns per tick), matching QEMU virt.
	TimebaseFreq uint64 = 10_000_000
)

// CLINT implements the RISC-V Core Local Interruptor (msip, mtimecmp, mtime).
type CLINT struct {
	start    time.Time
	msip     uint32
	mtimecmp uint64
}

func NewCLINT() *CLINT {
	return &CLINT{
		start:    time.Now(),
		mtimecmp: math.MaxUint64,
	}
}

// Time returns the current 10 MHz mtime counter value.
func (c *CLINT) Time() uint64 {
	return uint64(time.Since(c.start).Nanoseconds() / 100)
}

// Mtimecmp returns the current M-mode timer comparator value.
func (c *CLINT) Mtimecmp() uint64 {
	return c.mtimecmp
}

// Update refreshes the CPU's M-mode timer and software interrupt lines.
func (c *CLINT) Update(cpu *riscv.CPU) {
	cpu.SetIRQ(riscv.MIPMSIP, c.msip != 0)
	cpu.SetIRQ(riscv.MIPMTIP, c.Time() >= c.mtimecmp)
}

func (c *CLINT) Load(offset uint64, size int) (uint64, bool) {
	switch offset {
	case 0x0000: // msip
		return uint64(c.msip), true
	case 0x4000: // mtimecmp (lo or full 64-bit)
		if size == 4 {
			return uint64(uint32(c.mtimecmp)), true
		}
		return c.mtimecmp, true
	case 0x4004: // mtimecmp hi
		return c.mtimecmp >> 32, true
	case 0xBFF8: // mtime (lo or full 64-bit)
		t := c.Time()
		if size == 4 {
			return uint64(uint32(t)), true
		}
		return t, true
	case 0xBFFC: // mtime hi
		return c.Time() >> 32, true
	default:
		return 0, true
	}
}

func (c *CLINT) Store(offset uint64, size int, val uint64) bool {
	switch offset {
	case 0x0000: // msip
		c.msip = uint32(val & 1)
	case 0x4000: // mtimecmp
		if size == 4 {
			c.mtimecmp = (c.mtimecmp & 0xffff_ffff_0000_0000) | (val & 0xffff_ffff)
		} else {
			c.mtimecmp = val
		}
	case 0x4004: // mtimecmp hi
		c.mtimecmp = (c.mtimecmp & 0x0000_0000_ffff_ffff) | ((val & 0xffff_ffff) << 32)
	}
	return true
}
