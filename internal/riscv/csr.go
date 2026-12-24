package riscv

// Privilege levels.
const (
	PrivU uint8 = 0
	PrivS uint8 = 1
	PrivM uint8 = 3
)

// Synchronous exception causes.
const (
	CauseInstAddrMisaligned  uint64 = 0
	CauseInstAccessFault     uint64 = 1
	CauseIllegalInst         uint64 = 2
	CauseBreakpoint          uint64 = 3
	CauseLoadAddrMisaligned  uint64 = 4
	CauseLoadAccessFault     uint64 = 5
	CauseStoreAddrMisaligned uint64 = 6
	CauseStoreAccessFault    uint64 = 7
	CauseECallU              uint64 = 8
	CauseECallS              uint64 = 9
	CauseECallM              uint64 = 11
	CauseInstPageFault       uint64 = 12
	CauseLoadPageFault       uint64 = 13
	CauseStorePageFault      uint64 = 15
)

// Interrupt bit positions in mip/mie and cause codes (with bit 63 set).
const (
	IRQSSoft  uint64 = 1
	IRQMSoft  uint64 = 3
	IRQSTimer uint64 = 5
	IRQMTimer uint64 = 7
	IRQSExt   uint64 = 9
	IRQMExt   uint64 = 11

	MIPSSIP uint64 = 1 << IRQSSoft
	MIPMSIP uint64 = 1 << IRQMSoft
	MIPSTIP uint64 = 1 << IRQSTimer
	MIPMTIP uint64 = 1 << IRQMTimer
	MIPSEIP uint64 = 1 << IRQSExt
	MIPMEIP uint64 = 1 << IRQMExt

	CauseInterruptBit uint64 = 1 << 63
)

// mstatus / sstatus bit definitions.
const (
	MstatusSIE   uint64 = 1 << 1
	MstatusMIE   uint64 = 1 << 3
	MstatusSPIE  uint64 = 1 << 5
	MstatusUBE   uint64 = 1 << 6
	MstatusMPIE  uint64 = 1 << 7
	MstatusSPP   uint64 = 1 << 8
	MstatusMPP   uint64 = 3 << 11
	MstatusFS    uint64 = 3 << 13
	MstatusXS    uint64 = 3 << 15
	MstatusMPRV  uint64 = 1 << 17
	MstatusSUM   uint64 = 1 << 18
	MstatusMXR   uint64 = 1 << 19
	MstatusTVM   uint64 = 1 << 20
	MstatusTW    uint64 = 1 << 21
	MstatusTSR   uint64 = 1 << 22
	MstatusUXL64 uint64 = 2 << 32
	MstatusSXL64 uint64 = 2 << 34
	MstatusSD    uint64 = 1 << 63

	MstatusFSOff     uint64 = 0 << 13
	MstatusFSInitial uint64 = 1 << 13
	MstatusFSClean   uint64 = 2 << 13
	MstatusFSDirty   uint64 = 3 << 13
	MstatusXSDirty   uint64 = 3 << 15

	MstatusWriteMask uint64 = MstatusSIE | MstatusMIE | MstatusSPIE | MstatusMPIE |
		MstatusSPP | MstatusMPP | MstatusFS | MstatusMPRV | MstatusSUM |
		MstatusMXR | MstatusTVM | MstatusTW | MstatusTSR

	SstatusReadMask uint64 = MstatusSIE | MstatusSPIE | MstatusUBE | MstatusSPP |
		MstatusFS | MstatusXS | MstatusSUM | MstatusMXR | MstatusUXL64 | MstatusSD

	SstatusWriteMask uint64 = MstatusSIE | MstatusSPIE | MstatusSPP |
		MstatusFS | MstatusSUM | MstatusMXR
)

// menvcfg bits.
const (
	MenvcfgSTCE uint64 = 1 << 63
)

// MISA: RV64IMAFDC + S + U.
const (
	MisaRV64GC uint64 = (2 << 62) |
		(1 << 0) | // A
		(1 << 2) | // C
		(1 << 3) | // D
		(1 << 5) | // F
		(1 << 8) | // I
		(1 << 12) | // M
		(1 << 18) | // S
		(1 << 20) // U
)

// CSR addresses.
const (
	CSRFFlags uint32 = 0x001
	CSRFRM    uint32 = 0x002
	CSRFCSR   uint32 = 0x003

	CSRSstatus    uint32 = 0x100
	CSRSie        uint32 = 0x104
	CSRStvec      uint32 = 0x105
	CSRScounteren uint32 = 0x106
	CSRSenvcfg    uint32 = 0x10A
	CSRSscratch   uint32 = 0x140
	CSRSepc       uint32 = 0x141
	CSRScause     uint32 = 0x142
	CSRStval      uint32 = 0x143
	CSRSip        uint32 = 0x144
	CSRStimecmp   uint32 = 0x14D
	CSRSatp       uint32 = 0x180

	CSRMstatus       uint32 = 0x300
	CSRMisa          uint32 = 0x301
	CSRMedeleg       uint32 = 0x302
	CSRMideleg       uint32 = 0x303
	CSRMie           uint32 = 0x304
	CSRMtvec         uint32 = 0x305
	CSRMcounteren    uint32 = 0x306
	CSRMenvcfg       uint32 = 0x30A
	CSRMcountinhibit uint32 = 0x320
	CSRMscratch      uint32 = 0x340
	CSRMepc          uint32 = 0x341
	CSRMcause        uint32 = 0x342
	CSRMtval         uint32 = 0x343
	CSRMip           uint32 = 0x344

	CSRMcycle   uint32 = 0xB00
	CSRMinstret uint32 = 0xB02

	CSRCycle   uint32 = 0xC00
	CSRTime    uint32 = 0xC01
	CSRInstret uint32 = 0xC02

	CSRMvendorid  uint32 = 0xF11
	CSRMarchid    uint32 = 0xF12
	CSRMimpid     uint32 = 0xF13
	CSRMhartid    uint32 = 0xF14
	CSRMconfigptr uint32 = 0xF15
)

func (c *CPU) readMstatus() uint64 {
	m := (c.Mstatus & MstatusWriteMask) | MstatusUXL64 | MstatusSXL64
	if (m&MstatusFS) == MstatusFSDirty || (m&MstatusXS) == MstatusXSDirty {
		m |= MstatusSD
	}
	return m
}

func (c *CPU) writeMstatus(val uint64) {
	old := c.Mstatus
	// MPP WARL: 2 is reserved; preserve previous MPP if 2 is written.
	newMPP := (val & MstatusMPP) >> 11
	if newMPP == 2 {
		val = (val &^ MstatusMPP) | (old & MstatusMPP)
	}
	c.Mstatus = (val & MstatusWriteMask) | MstatusUXL64 | MstatusSXL64
}

func (c *CPU) effectiveMIP() uint64 {
	mip := c.mipSW | c.mipHW
	if (c.Menvcfg&MenvcfgSTCE) != 0 && c.currentTime() >= c.Stimecmp {
		mip |= MIPSTIP
	}
	return mip
}

func (c *CPU) currentTime() uint64 {
	if c.TimeFn != nil {
		return c.TimeFn()
	}
	return c.Cycle
}

func (c *CPU) canAccessCounter(bit uint64) bool {
	if c.Priv == PrivM {
		return true
	}
	if (c.Mcounteren & (1 << bit)) == 0 {
		return false
	}
	if c.Priv == PrivU && (c.Scounteren&(1<<bit)) == 0 {
		return false
	}
	return true
}

func (c *CPU) readCSR(addr uint32) (uint64, bool) {
	minPriv := uint8((addr >> 8) & 3)
	if c.Priv < minPriv {
		return 0, false
	}

	switch addr {
	case CSRFFlags:
		if (c.Mstatus & MstatusFS) == MstatusFSOff {
			return 0, false
		}
		return uint64(c.Fcsr & 0x1f), true
	case CSRFRM:
		if (c.Mstatus & MstatusFS) == MstatusFSOff {
			return 0, false
		}
		return uint64((c.Fcsr >> 5) & 0x7), true
	case CSRFCSR:
		if (c.Mstatus & MstatusFS) == MstatusFSOff {
			return 0, false
		}
		return uint64(c.Fcsr & 0xff), true

	case CSRSstatus:
		return c.readMstatus() & SstatusReadMask, true
	case CSRSie:
		return c.Mie & c.Mideleg, true
	case CSRStvec:
		return c.Stvec, true
	case CSRScounteren:
		return c.Scounteren, true
	case CSRSenvcfg:
		return c.Senvcfg, true
	case CSRSscratch:
		return c.Sscratch, true
	case CSRSepc:
		return c.Sepc, true
	case CSRScause:
		return c.Scause, true
	case CSRStval:
		return c.Stval, true
	case CSRSip:
		return c.effectiveMIP() & c.Mideleg, true
	case CSRStimecmp:
		if c.Priv == PrivS && ((c.Mcounteren&(1<<1)) == 0 || (c.Menvcfg&MenvcfgSTCE) == 0) {
			return 0, false
		}
		return c.Stimecmp, true
	case CSRSatp:
		if c.Priv == PrivS && (c.Mstatus&MstatusTVM) != 0 {
			return 0, false
		}
		return c.Satp, true

	case CSRMstatus:
		return c.readMstatus(), true
	case CSRMisa:
		return MisaRV64GC, true
	case CSRMedeleg:
		return c.Medeleg, true
	case CSRMideleg:
		return c.Mideleg, true
	case CSRMie:
		return c.Mie, true
	case CSRMtvec:
		return c.Mtvec, true
	case CSRMcounteren:
		return c.Mcounteren, true
	case CSRMenvcfg:
		return c.Menvcfg, true
	case CSRMcountinhibit:
		return c.Mcountinhibit, true
	case CSRMscratch:
		return c.Mscratch, true
	case CSRMepc:
		return c.Mepc, true
	case CSRMcause:
		return c.Mcause, true
	case CSRMtval:
		return c.Mtval, true
	case CSRMip:
		return c.effectiveMIP(), true

	case CSRMcycle:
		return c.Cycle, true
	case CSRMinstret:
		return c.Instret, true

	case CSRCycle:
		if !c.canAccessCounter(0) {
			return 0, false
		}
		return c.Cycle, true
	case CSRTime:
		if !c.canAccessCounter(1) {
			return 0, false
		}
		return c.currentTime(), true
	case CSRInstret:
		if !c.canAccessCounter(2) {
			return 0, false
		}
		return c.Instret, true

	case CSRMvendorid, CSRMarchid, CSRMimpid, CSRMconfigptr:
		return 0, true
	case CSRMhartid:
		return c.HartID, true
	}

	// PMP registers (0x3A0..0x3EF): OpenSBI probes and configures PMP.
	if addr >= 0x3A0 && addr <= 0x3AF {
		if addr&1 != 0 {
			return 0, false // odd pmpcfg CSRs do not exist on RV64
		}
		idx := (addr - 0x3A0) / 2
		return c.pmpcfg[idx], true
	}
	if addr >= 0x3B0 && addr <= 0x3EF {
		return c.pmpaddr[addr-0x3B0], true
	}

	// Hardware performance counters/events (M-mode): stubbed to 0.
	if (addr >= 0xB03 && addr <= 0xB1F) || (addr >= 0x323 && addr <= 0x33F) {
		return 0, true
	}
	// Debug trigger CSRs (tselect/tdata1..3/tinfo): stubbed to 0 for OpenSBI probe.
	if addr >= 0x7A0 && addr <= 0x7A5 {
		return 0, true
	}

	return 0, false
}

func (c *CPU) writeCSR(addr uint32, val uint64) bool {
	minPriv := uint8((addr >> 8) & 3)
	if c.Priv < minPriv {
		return false
	}
	// Read-only CSRs have bits [11:10] == 0b11.
	if ((addr >> 10) & 3) == 3 {
		return false
	}

	switch addr {
	case CSRFFlags:
		if (c.Mstatus & MstatusFS) == MstatusFSOff {
			return false
		}
		c.Fcsr = (c.Fcsr &^ 0x1f) | uint32(val&0x1f)
		c.markFSDirty()
		return true
	case CSRFRM:
		if (c.Mstatus & MstatusFS) == MstatusFSOff {
			return false
		}
		c.Fcsr = (c.Fcsr &^ 0xe0) | uint32((val&0x7)<<5)
		c.markFSDirty()
		return true
	case CSRFCSR:
		if (c.Mstatus & MstatusFS) == MstatusFSOff {
			return false
		}
		c.Fcsr = uint32(val & 0xff)
		c.markFSDirty()
		return true

	case CSRSstatus:
		c.writeMstatus((c.Mstatus &^ SstatusWriteMask) | (val & SstatusWriteMask))
		return true
	case CSRSie:
		mask := c.Mideleg
		c.Mie = (c.Mie &^ mask) | (val & mask)
		return true
	case CSRStvec:
		if val&3 > 1 {
			val &^= 3
		}
		c.Stvec = val
		return true
	case CSRScounteren:
		c.Scounteren = val & 0xFFFF_FFFF
		return true
	case CSRSenvcfg:
		c.Senvcfg = val & 0xFF
		return true
	case CSRSscratch:
		c.Sscratch = val
		return true
	case CSRSepc:
		c.Sepc = val &^ 1
		return true
	case CSRScause:
		c.Scause = val
		return true
	case CSRStval:
		c.Stval = val
		return true
	case CSRSip:
		mask := c.Mideleg & MIPSSIP
		c.mipSW = (c.mipSW &^ mask) | (val & mask)
		return true
	case CSRStimecmp:
		if c.Priv == PrivS && ((c.Mcounteren&(1<<1)) == 0 || (c.Menvcfg&MenvcfgSTCE) == 0) {
			return false
		}
		c.Stimecmp = val
		return true
	case CSRSatp:
		if c.Priv == PrivS && (c.Mstatus&MstatusTVM) != 0 {
			return false
		}
		mode := val >> 60
		// Only Bare (0), Sv39 (8), and Sv48 (9) are implemented.
		if mode != 0 && mode != 8 && mode != 9 {
			return true
		}
		if c.Satp != val {
			c.Satp = val
			c.FlushTLB()
		}
		return true

	case CSRMstatus:
		c.writeMstatus(val)
		return true
	case CSRMisa:
		return true // WARL fixed
	case CSRMedeleg:
		// Bit 11 (M-mode ecall) is hardwired to 0.
		c.Medeleg = val & 0xBFFF
		return true
	case CSRMideleg:
		c.Mideleg = val & (MIPSSIP | MIPSTIP | MIPSEIP)
		return true
	case CSRMie:
		c.Mie = val & (MIPSSIP | MIPMSIP | MIPSTIP | MIPMTIP | MIPSEIP | MIPMEIP)
		return true
	case CSRMtvec:
		if val&3 > 1 {
			val &^= 3
		}
		c.Mtvec = val
		return true
	case CSRMcounteren:
		c.Mcounteren = val & 0xFFFF_FFFF
		return true
	case CSRMenvcfg:
		c.Menvcfg = val & MenvcfgSTCE
		return true
	case CSRMcountinhibit:
		c.Mcountinhibit = val & 0xFFFF_FFFF
		return true
	case CSRMscratch:
		c.Mscratch = val
		return true
	case CSRMepc:
		c.Mepc = val &^ 1
		return true
	case CSRMcause:
		c.Mcause = val
		return true
	case CSRMtval:
		c.Mtval = val
		return true
	case CSRMip:
		const swMask = MIPSSIP | MIPSTIP | MIPSEIP
		c.mipSW = (c.mipSW &^ swMask) | (val & swMask)
		return true

	case CSRMcycle:
		c.Cycle = val
		return true
	case CSRMinstret:
		c.Instret = val
		return true
	}

	if addr >= 0x3A0 && addr <= 0x3AF {
		if addr&1 != 0 {
			return false
		}
		c.pmpcfg[(addr-0x3A0)/2] = val
		return true
	}
	if addr >= 0x3B0 && addr <= 0x3EF {
		c.pmpaddr[addr-0x3B0] = val
		return true
	}
	if (addr >= 0xB03 && addr <= 0xB1F) || (addr >= 0x323 && addr <= 0x33F) {
		return true
	}
	if addr >= 0x7A0 && addr <= 0x7A5 {
		return true
	}

	return false
}

func (c *CPU) markFSDirty() {
	c.Mstatus = (c.Mstatus &^ MstatusFS) | MstatusFSDirty
}
