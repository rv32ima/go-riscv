package device

import (
	"sync"

	"github.com/rv32ima/go-riscv/internal/riscv"
)

const (
	PLICBase uint64 = 0x0C00_0000
	PLICSize uint64 = 0x0040_0000

	plicNumSources  = 64
	plicNumContexts = 2 // Context 0: Hart 0 M-mode, Context 1: Hart 0 S-mode
)

// PLIC implements a SiFive-compatible Platform-Level Interrupt Controller.
type PLIC struct {
	mu sync.Mutex

	cpu *riscv.CPU

	priority  [plicNumSources]uint32
	level     [plicNumSources]bool
	claimed   [plicNumSources]bool
	enable    [plicNumContexts][2]uint32
	threshold [plicNumContexts]uint32
}

func NewPLIC(cpu *riscv.CPU) *PLIC {
	return &PLIC{cpu: cpu}
}

// SetSource updates the level-triggered interrupt line for IRQ source id (1..63).
func (p *PLIC) SetSource(id uint32, high bool) {
	if id == 0 || id >= plicNumSources {
		return
	}
	p.mu.Lock()
	p.level[id] = high
	p.updateLocked()
	p.mu.Unlock()
}

func (p *PLIC) bestIRQ(ctx int) uint32 {
	var bestID uint32
	bestPrio := p.threshold[ctx]
	for id := uint32(1); id < plicNumSources; id++ {
		if !p.level[id] || p.claimed[id] {
			continue
		}
		if (p.enable[ctx][id/32] & (1 << (id % 32))) == 0 {
			continue
		}
		if p.priority[id] > bestPrio {
			bestPrio = p.priority[id]
			bestID = id
		}
	}
	return bestID
}

func (p *PLIC) updateLocked() {
	if p.cpu == nil {
		return
	}
	p.cpu.SetIRQ(riscv.MIPMEIP, p.bestIRQ(0) != 0)
	p.cpu.SetIRQ(riscv.MIPSEIP, p.bestIRQ(1) != 0)
}

func (p *PLIC) Load(offset uint64, size int) (uint64, bool) {
	p.mu.Lock()
	defer p.mu.Unlock()

	switch {
	case offset < 0x1000: // Priorities
		id := offset / 4
		if id < plicNumSources {
			return uint64(p.priority[id]), true
		}
	case offset >= 0x1000 && offset < 0x1080: // Pending bits
		word := (offset - 0x1000) / 4
		if word < 2 {
			var bits uint32
			for i := uint32(0); i < 32; i++ {
				id := uint32(word)*32 + i
				if id < plicNumSources && p.level[id] && !p.claimed[id] {
					bits |= 1 << i
				}
			}
			return uint64(bits), true
		}
	case offset >= 0x2000 && offset < 0x2000+0x80*plicNumContexts: // Enables
		rel := offset - 0x2000
		ctx := rel / 0x80
		word := (rel % 0x80) / 4
		if ctx < plicNumContexts && word < 2 {
			return uint64(p.enable[ctx][word]), true
		}
	case offset >= 0x200000: // Context threshold & claim/complete
		rel := offset - 0x200000
		ctx := rel / 0x1000
		reg := rel % 0x1000
		if ctx < plicNumContexts {
			switch reg {
			case 0x0:
				return uint64(p.threshold[ctx]), true
			case 0x4: // Claim
				id := p.bestIRQ(int(ctx))
				if id != 0 {
					p.claimed[id] = true
					p.updateLocked()
				}
				return uint64(id), true
			}
		}
	}
	return 0, true
}

func (p *PLIC) Store(offset uint64, size int, val uint64) bool {
	p.mu.Lock()
	defer p.mu.Unlock()

	v := uint32(val)
	switch {
	case offset < 0x1000: // Priorities
		id := offset / 4
		if id > 0 && id < plicNumSources {
			p.priority[id] = v & 0x7
			p.updateLocked()
		}
	case offset >= 0x2000 && offset < 0x2000+0x80*plicNumContexts: // Enables
		rel := offset - 0x2000
		ctx := rel / 0x80
		word := (rel % 0x80) / 4
		if ctx < plicNumContexts && word < 2 {
			p.enable[ctx][word] = v
			p.updateLocked()
		}
	case offset >= 0x200000: // Context threshold & complete
		rel := offset - 0x200000
		ctx := rel / 0x1000
		reg := rel % 0x1000
		if ctx < plicNumContexts {
			switch reg {
			case 0x0:
				p.threshold[ctx] = v & 0x7
				p.updateLocked()
			case 0x4: // Complete
				if v > 0 && v < plicNumSources {
					p.claimed[v] = false
					p.updateLocked()
				}
			}
		}
	}
	return true
}
