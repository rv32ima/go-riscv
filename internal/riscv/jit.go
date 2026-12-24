package riscv

import "unsafe"

// JITStats exposes live execution counters for a dynamic JIT backend.
type JITStats struct {
	CompiledBlocks uint64
	JITInsns       uint64
	InterpInsns    uint64
	Flushes        uint64
}

// JITBackend is an optional dynamic binary translator (e.g., RV64GC -> WebAssembly)
// attached to a CPU. Returning 0 from Exec falls back to the exact Go interpreter.
type JITBackend interface {
	Exec(c *CPU, maxSteps int) int
	Flush()
	Stats() JITStats
}

// ExpandCompressed exposes the RV64C 16-bit -> 32-bit instruction expander for JIT compilers.
func ExpandCompressed(c uint16) (uint32, bool) {
	return expandCompressed(c)
}

// TranslateExec translates a virtual instruction address to a physical address
// without raising traps. Returns (0, false) if translation fails.
func (c *CPU) TranslateExec(vaddr uint64) (uint64, bool) {
	pa, _, ok := c.translate(vaddr, AccessExec)
	return pa, ok
}

// EffectiveDataGen returns the permission-tagged TLB generation for data loads/stores,
// or 0 when running in Bare mode / effective M-mode (no translation).
func (c *CPU) EffectiveDataGen() uint64 {
	if (c.Satp >> 60) == 0 {
		return 0
	}
	effPriv := c.effectivePriv(AccessLoad)
	if effPriv == PrivM {
		return 0
	}
	return (c.tlbGen << 4) | uint64(effPriv) | ((c.Mstatus & (MstatusSUM | MstatusMXR)) >> 16)
}

// EffectiveExecGen returns the permission-tagged TLB generation for instruction fetches,
// or 0 when running in Bare mode / M-mode.
func (c *CPU) EffectiveExecGen() uint64 {
	if (c.Satp >> 60) == 0 || c.Priv == PrivM {
		return 0
	}
	return (c.tlbGen << 4) | uint64(c.Priv) | ((c.Mstatus & (MstatusSUM | MstatusMXR)) >> 16)
}

// RegsPtr returns the linear-memory pointer to CPU.X[0] (32 x uint64).
func (c *CPU) RegsPtr() uintptr { return uintptr(unsafe.Pointer(&c.X[0])) }

// PCPtr returns the linear-memory pointer to CPU.PC (uint64).
func (c *CPU) PCPtr() uintptr { return uintptr(unsafe.Pointer(&c.PC)) }

// ITLBPtr returns the linear-memory pointer to CPU.itlb[0] (4096 x 24B).
func (c *CPU) ITLBPtr() uintptr { return uintptr(unsafe.Pointer(&c.itlb[0])) }

// RTLBPtr returns the linear-memory pointer to CPU.rtlb[0] (4096 x 24B).
func (c *CPU) RTLBPtr() uintptr { return uintptr(unsafe.Pointer(&c.rtlb[0])) }

// WTLBPtr returns the linear-memory pointer to CPU.wtlb[0] (4096 x 24B).
func (c *CPU) WTLBPtr() uintptr { return uintptr(unsafe.Pointer(&c.wtlb[0])) }

// RAMPtr returns the linear-memory pointer to Bus.RAM[0].
func (b *Bus) RAMPtr() uintptr {
	if len(b.RAM) == 0 {
		return 0
	}
	return uintptr(unsafe.Pointer(&b.RAM[0]))
}

// Compile-time assertions on TLB entry layout shared with the WASM JIT.
const (
	TLBSize       = tlbSize
	TLBEntryBytes = 24
	_             = uint(TLBEntryBytes - unsafe.Sizeof(tlbEntry{}))
	_             = uint(unsafe.Sizeof(tlbEntry{}) - TLBEntryBytes)
	_             = uint(0 - unsafe.Offsetof(tlbEntry{}.vpn))
	_             = uint(8 - unsafe.Offsetof(tlbEntry{}.pfn))
	_             = uint(16 - unsafe.Offsetof(tlbEntry{}.gen))
)
