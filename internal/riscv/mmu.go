package riscv

type AccessType uint8

const (
	AccessExec  AccessType = 0
	AccessLoad  AccessType = 1
	AccessStore AccessType = 2
)

const (
	tlbSize = 4096
	tlbMask = tlbSize - 1
)

type tlbEntry struct {
	vpn uint64
	pfn uint64
	gen uint64 // packs (tlbGen << 4) | effPriv | (SUM<<2) | (MXR<<3)
}

func (c *CPU) FlushTLB() {
	c.tlbGen++
	if c.tlbGen >= (1 << 59) {
		c.tlbGen = 1
		c.itlb = [tlbSize]tlbEntry{}
		c.rtlb = [tlbSize]tlbEntry{}
		c.wtlb = [tlbSize]tlbEntry{}
	}
}

func (c *CPU) effectivePriv(access AccessType) uint8 {
	if access != AccessExec && c.Priv == PrivM && (c.Mstatus&MstatusMPRV) != 0 {
		return uint8((c.Mstatus & MstatusMPP) >> 11)
	}
	return c.Priv
}

// translate maps a virtual address to a physical address.
// On failure, it returns the architectural exception cause (PageFault or AccessFault).
func (c *CPU) translate(vaddr uint64, access AccessType) (uint64, uint64, bool) {
	mode := c.Satp >> 60
	if mode == 0 {
		return vaddr, 0, true
	}

	effPriv := c.effectivePriv(access)
	if effPriv == PrivM {
		return vaddr, 0, true
	}

	vpn := vaddr >> 12
	idx := vpn & tlbMask
	effGen := (c.tlbGen << 4) | uint64(effPriv) | ((c.Mstatus & (MstatusSUM | MstatusMXR)) >> 16)

	var entry *tlbEntry
	switch access {
	case AccessExec:
		entry = &c.itlb[idx]
	case AccessLoad:
		entry = &c.rtlb[idx]
	case AccessStore:
		entry = &c.wtlb[idx]
	}

	if entry.gen == effGen && entry.vpn == vpn {
		return entry.pfn | (vaddr & 0xfff), 0, true
	}

	return c.pageWalk(vaddr, access, effPriv, mode, effGen, entry)
}

func pageFaultCause(access AccessType) uint64 {
	switch access {
	case AccessExec:
		return CauseInstPageFault
	case AccessLoad:
		return CauseLoadPageFault
	default:
		return CauseStorePageFault
	}
}

func accessFaultCause(access AccessType) uint64 {
	switch access {
	case AccessExec:
		return CauseInstAccessFault
	case AccessLoad:
		return CauseLoadAccessFault
	default:
		return CauseStoreAccessFault
	}
}

func (c *CPU) pageWalk(vaddr uint64, access AccessType, effPriv uint8, mode uint64, effGen uint64, entry *tlbEntry) (uint64, uint64, bool) {
	var levels int
	switch mode {
	case 8: // Sv39
		levels = 3
		if uint64(int64(vaddr<<25)>>25) != vaddr {
			return 0, pageFaultCause(access), false
		}
	case 9: // Sv48
		levels = 4
		if uint64(int64(vaddr<<16)>>16) != vaddr {
			return 0, pageFaultCause(access), false
		}
	default:
		return vaddr, 0, true
	}

	ppn := c.Satp & ((1 << 44) - 1)
	for level := levels - 1; level >= 0; level-- {
		vpnPart := (vaddr >> (12 + 9*uint(level))) & 0x1ff
		pteAddr := (ppn << 12) + vpnPart*8
		pte, ok := c.Bus.Load64(pteAddr)
		if !ok {
			return 0, accessFaultCause(access), false
		}

		// Reserved bits [63:54] must be 0 when Svpbmt/Svnapot are not enabled.
		if (pte >> 54) != 0 {
			return 0, pageFaultCause(access), false
		}

		v := (pte & 1) != 0
		r := (pte & 2) != 0
		w := (pte & 4) != 0
		x := (pte & 8) != 0

		if !v || (!r && w) {
			return 0, pageFaultCause(access), false
		}

		ptePPN := (pte >> 10) & ((1 << 44) - 1)

		if !r && !x {
			// Non-leaf PTE: D, A, U bits must be zero.
			if level == 0 || (pte&0xd0) != 0 {
				return 0, pageFaultCause(access), false
			}
			ppn = ptePPN
			continue
		}

		// Leaf PTE: check privilege & access permissions.
		isU := (pte & 0x10) != 0
		if effPriv == PrivU {
			if !isU {
				return 0, pageFaultCause(access), false
			}
		} else { // PrivS
			if isU {
				if access == AccessExec || (c.Mstatus&MstatusSUM) == 0 {
					return 0, pageFaultCause(access), false
				}
			}
		}

		switch access {
		case AccessExec:
			if !x {
				return 0, CauseInstPageFault, false
			}
		case AccessLoad:
			if !r && !((c.Mstatus&MstatusMXR) != 0 && x) {
				return 0, CauseLoadPageFault, false
			}
		case AccessStore:
			if !w {
				return 0, CauseStorePageFault, false
			}
		}

		// Misaligned superpage check.
		if level > 0 {
			lowMask := (uint64(1) << (9 * uint(level))) - 1
			if (ptePPN & lowMask) != 0 {
				return 0, pageFaultCause(access), false
			}
			ptePPN = (ptePPN &^ lowMask) | ((vaddr >> 12) & lowMask)
		}

		// A and D bit checks (hardware does not auto-set A/D; OS handles via page fault).
		if (pte & 0x40) == 0 {
			return 0, pageFaultCause(access), false
		}
		if access == AccessStore && (pte&0x80) == 0 {
			return 0, CauseStorePageFault, false
		}

		pfn := ptePPN << 12
		entry.vpn = vaddr >> 12
		entry.pfn = pfn
		entry.gen = effGen
		return pfn | (vaddr & 0xfff), 0, true
	}

	return 0, pageFaultCause(access), false
}

// Virtual memory helpers supporting unaligned and cross-page accesses.

func (c *CPU) fetchInst(pc uint64) (uint32, uint64, bool) {
	if (pc & 1) != 0 {
		c.takeTrap(CauseInstAddrMisaligned, pc)
		return 0, 0, false
	}
	paddr, cause, ok := c.translate(pc, AccessExec)
	if !ok {
		c.takeTrap(cause, pc)
		return 0, 0, false
	}
	lo, ok := c.Bus.Load16(paddr)
	if !ok {
		c.takeTrap(CauseInstAccessFault, pc)
		return 0, 0, false
	}
	if (lo & 3) != 3 {
		// 16-bit compressed instruction
		inst32, valid := expandCompressed(uint16(lo))
		if !valid {
			c.takeTrap(CauseIllegalInst, lo)
			return 0, 0, false
		}
		return inst32, 2, true
	}

	// 32-bit instruction; check if high half crosses a 4 KiB page boundary.
	var hi uint64
	if (pc & 0xfff) == 0xffe {
		paddrHi, causeHi, okHi := c.translate(pc+2, AccessExec)
		if !okHi {
			c.takeTrap(causeHi, pc+2)
			return 0, 0, false
		}
		hi, ok = c.Bus.Load16(paddrHi)
		if !ok {
			c.takeTrap(CauseInstAccessFault, pc+2)
			return 0, 0, false
		}
	} else {
		hi, ok = c.Bus.Load16(paddr + 2)
		if !ok {
			c.takeTrap(CauseInstAccessFault, pc+2)
			return 0, 0, false
		}
	}

	return uint32(lo | (hi << 16)), 4, true
}

func (c *CPU) vLoad8(vaddr uint64) (uint64, bool) {
	paddr, cause, ok := c.translate(vaddr, AccessLoad)
	if !ok {
		c.takeTrap(cause, vaddr)
		return 0, false
	}
	v, ok := c.Bus.Load8(paddr)
	if !ok {
		c.takeTrap(CauseLoadAccessFault, vaddr)
		return 0, false
	}
	return v, true
}

func (c *CPU) vLoad16(vaddr uint64) (uint64, bool) {
	if (vaddr & 0xfff) <= 0xffe {
		paddr, cause, ok := c.translate(vaddr, AccessLoad)
		if !ok {
			c.takeTrap(cause, vaddr)
			return 0, false
		}
		v, ok := c.Bus.Load16(paddr)
		if !ok {
			c.takeTrap(CauseLoadAccessFault, vaddr)
			return 0, false
		}
		return v, true
	}
	return c.vLoadSplit(vaddr, 2)
}

func (c *CPU) vLoad32(vaddr uint64) (uint64, bool) {
	if (vaddr & 0xfff) <= 0xffc {
		paddr, cause, ok := c.translate(vaddr, AccessLoad)
		if !ok {
			c.takeTrap(cause, vaddr)
			return 0, false
		}
		v, ok := c.Bus.Load32(paddr)
		if !ok {
			c.takeTrap(CauseLoadAccessFault, vaddr)
			return 0, false
		}
		return v, true
	}
	return c.vLoadSplit(vaddr, 4)
}

func (c *CPU) vLoad64(vaddr uint64) (uint64, bool) {
	if (vaddr & 0xfff) <= 0xff8 {
		paddr, cause, ok := c.translate(vaddr, AccessLoad)
		if !ok {
			c.takeTrap(cause, vaddr)
			return 0, false
		}
		v, ok := c.Bus.Load64(paddr)
		if !ok {
			c.takeTrap(CauseLoadAccessFault, vaddr)
			return 0, false
		}
		return v, true
	}
	return c.vLoadSplit(vaddr, 8)
}

func (c *CPU) vLoadSplit(vaddr uint64, size int) (uint64, bool) {
	var res uint64
	for i := 0; i < size; i++ {
		b, ok := c.vLoad8(vaddr + uint64(i))
		if !ok {
			return 0, false
		}
		res |= b << (8 * uint(i))
	}
	return res, true
}

func (c *CPU) vStore8(vaddr, val uint64) bool {
	paddr, cause, ok := c.translate(vaddr, AccessStore)
	if !ok {
		c.takeTrap(cause, vaddr)
		return false
	}
	if !c.Bus.Store8(paddr, val) {
		c.takeTrap(CauseStoreAccessFault, vaddr)
		return false
	}
	return true
}

func (c *CPU) vStore16(vaddr, val uint64) bool {
	if (vaddr & 0xfff) <= 0xffe {
		paddr, cause, ok := c.translate(vaddr, AccessStore)
		if !ok {
			c.takeTrap(cause, vaddr)
			return false
		}
		if !c.Bus.Store16(paddr, val) {
			c.takeTrap(CauseStoreAccessFault, vaddr)
			return false
		}
		return true
	}
	return c.vStoreSplit(vaddr, val, 2)
}

func (c *CPU) vStore32(vaddr, val uint64) bool {
	if (vaddr & 0xfff) <= 0xffc {
		paddr, cause, ok := c.translate(vaddr, AccessStore)
		if !ok {
			c.takeTrap(cause, vaddr)
			return false
		}
		if !c.Bus.Store32(paddr, val) {
			c.takeTrap(CauseStoreAccessFault, vaddr)
			return false
		}
		return true
	}
	return c.vStoreSplit(vaddr, val, 4)
}

func (c *CPU) vStore64(vaddr, val uint64) bool {
	if (vaddr & 0xfff) <= 0xff8 {
		paddr, cause, ok := c.translate(vaddr, AccessStore)
		if !ok {
			c.takeTrap(cause, vaddr)
			return false
		}
		if !c.Bus.Store64(paddr, val) {
			c.takeTrap(CauseStoreAccessFault, vaddr)
			return false
		}
		return true
	}
	return c.vStoreSplit(vaddr, val, 8)
}

func (c *CPU) vStoreSplit(vaddr, val uint64, size int) bool {
	// Pre-translate the second page first so we don't partially write if page 2 faults.
	if _, cause, ok := c.translate(vaddr+uint64(size-1), AccessStore); !ok {
		c.takeTrap(cause, vaddr+uint64(size-1))
		return false
	}
	for i := 0; i < size; i++ {
		if !c.vStore8(vaddr+uint64(i), (val>>(8*uint(i)))&0xff) {
			return false
		}
	}
	return true
}
