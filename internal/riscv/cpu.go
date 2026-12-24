package riscv

import (
	"math"
	"math/bits"
)

// CPU implements an RV64GC (RV64IMAFDC + Zicsr + Zifencei + Sstc) hart
// with M/S/U privilege modes and Sv39/Sv48 virtual memory.
type CPU struct {
	Bus *Bus

	X  [32]uint64
	F  [32]uint64
	PC uint64

	Priv   uint8
	HartID uint64
	WFI    bool

	// Floating-point CSR (fflags [4:0], frm [7:5])
	Fcsr uint32

	// Machine CSRs
	Mstatus       uint64
	Medeleg       uint64
	Mideleg       uint64
	Mie           uint64
	Mtvec         uint64
	Mcounteren    uint64
	Menvcfg       uint64
	Mcountinhibit uint64
	Mscratch      uint64
	Mepc          uint64
	Mcause        uint64
	Mtval         uint64
	mipSW         uint64
	mipHW         uint64

	// Supervisor CSRs
	Stvec      uint64
	Scounteren uint64
	Senvcfg    uint64
	Sscratch   uint64
	Sepc       uint64
	Scause     uint64
	Stval      uint64
	Stimecmp   uint64
	Satp       uint64

	// Counters
	Cycle   uint64
	Instret uint64
	TimeFn  func() uint64

	// PMP stub storage (for OpenSBI probing/config)
	pmpcfg  [8]uint64
	pmpaddr [64]uint64

	// LR/SC reservation
	resValid bool
	resAddr  uint64

	// Split software TLB with O(1) generation-counter flush
	tlbGen uint64
	itlb   [tlbSize]tlbEntry
	rtlb   [tlbSize]tlbEntry
	wtlb   [tlbSize]tlbEntry

	// Optional dynamic JIT backend (e.g., RV64GC -> WebAssembly in browser builds)
	JIT JITBackend
}

// NewCPU initializes a new RV64GC hart in M-mode with PC at RAMBase.
func NewCPU(bus *Bus) *CPU {
	return &CPU{
		Bus:      bus,
		PC:       RAMBase,
		Priv:     PrivM,
		Mstatus:  MstatusUXL64 | MstatusSXL64,
		Stimecmp: math.MaxUint64,
		tlbGen:   1,
	}
}

// SetIRQ sets or clears a hardware-driven interrupt line in mip (e.g. MIPMTIP, MIPSEIP, MIPMEIP).
func (c *CPU) SetIRQ(mask uint64, level bool) {
	if level {
		c.mipHW |= mask
	} else {
		c.mipHW &^= mask
	}
}

// StepResult describes why a Run batch stopped.
type StepResult uint8

const (
	StepOK  StepResult = 0
	StepWFI StepResult = 1
)

// Run executes up to maxSteps instructions, stopping early if the hart enters WFI with no pending IRQ.
func (c *CPU) Run(maxSteps int) (int, StepResult) {
	if c.JIT == nil {
		for i := 0; i < maxSteps; i++ {
			if c.WFI {
				if (c.effectiveMIP() & c.Mie) == 0 {
					return i, StepWFI
				}
				c.WFI = false
			}
			if (i & 63) == 0 {
				c.checkInterrupts()
			}
			c.Step()
		}
		return maxSteps, StepOK
	}

	i := 0
	nextIRQCheck := 0
	for i < maxSteps {
		if c.WFI {
			if (c.effectiveMIP() & c.Mie) == 0 {
				return i, StepWFI
			}
			c.WFI = false
		}
		if i >= nextIRQCheck {
			c.checkInterrupts()
			nextIRQCheck = i + 64
		}
		rem := maxSteps - i
		if rem > 16384 {
			rem = 16384
		}
		if n := c.JIT.Exec(c, rem); n > 0 {
			c.X[0] = 0
			c.Instret += uint64(n)
			c.Cycle += uint64(n)
			i += n
			nextIRQCheck = i // check interrupts right after a JIT chain
			continue
		}
		c.Step()
		i++
	}
	return i, StepOK
}

// CheckInterrupts delivers the highest-priority pending enabled interrupt if allowed.
func (c *CPU) CheckInterrupts() bool {
	return c.checkInterrupts()
}

func (c *CPU) checkInterrupts() bool {
	pending := c.effectiveMIP() & c.Mie
	if pending == 0 {
		return false
	}
	c.WFI = false

	// M-mode (non-delegated) interrupts
	mPending := pending &^ c.Mideleg
	if mPending != 0 && (c.Priv < PrivM || (c.Mstatus&MstatusMIE) != 0) {
		switch {
		case (mPending & MIPMEIP) != 0:
			c.takeTrap(CauseInterruptBit|IRQMExt, 0)
			return true
		case (mPending & MIPMSIP) != 0:
			c.takeTrap(CauseInterruptBit|IRQMSoft, 0)
			return true
		case (mPending & MIPMTIP) != 0:
			c.takeTrap(CauseInterruptBit|IRQMTimer, 0)
			return true
		case (mPending & MIPSEIP) != 0:
			c.takeTrap(CauseInterruptBit|IRQSExt, 0)
			return true
		case (mPending & MIPSSIP) != 0:
			c.takeTrap(CauseInterruptBit|IRQSSoft, 0)
			return true
		case (mPending & MIPSTIP) != 0:
			c.takeTrap(CauseInterruptBit|IRQSTimer, 0)
			return true
		}
	}

	// S-mode (delegated) interrupts
	sPending := pending & c.Mideleg
	if sPending != 0 && (c.Priv < PrivS || (c.Priv == PrivS && (c.Mstatus&MstatusSIE) != 0)) {
		switch {
		case (sPending & MIPSEIP) != 0:
			c.takeTrap(CauseInterruptBit|IRQSExt, 0)
			return true
		case (sPending & MIPSSIP) != 0:
			c.takeTrap(CauseInterruptBit|IRQSSoft, 0)
			return true
		case (sPending & MIPSTIP) != 0:
			c.takeTrap(CauseInterruptBit|IRQSTimer, 0)
			return true
		}
	}

	return false
}

func (c *CPU) takeTrap(cause, tval uint64) {
	isIRQ := (cause & CauseInterruptBit) != 0
	code := cause &^ CauseInterruptBit

	delegate := false
	if c.Priv <= PrivS {
		if isIRQ {
			delegate = code < 64 && (c.Mideleg&(1<<code)) != 0
		} else {
			delegate = code < 64 && (c.Medeleg&(1<<code)) != 0
		}
	}

	c.resValid = false
	c.WFI = false

	if delegate {
		c.Sepc = c.PC
		c.Scause = cause
		c.Stval = tval

		sie := (c.Mstatus & MstatusSIE) != 0
		c.Mstatus &^= MstatusSIE | MstatusSPIE | MstatusSPP
		if sie {
			c.Mstatus |= MstatusSPIE
		}
		if c.Priv == PrivS {
			c.Mstatus |= MstatusSPP
		}
		c.Priv = PrivS

		base := c.Stvec &^ 3
		if (c.Stvec&3) == 1 && isIRQ {
			c.PC = base + 4*code
		} else {
			c.PC = base
		}
	} else {
		c.Mepc = c.PC
		c.Mcause = cause
		c.Mtval = tval

		mie := (c.Mstatus & MstatusMIE) != 0
		c.Mstatus &^= MstatusMIE | MstatusMPIE | MstatusMPP
		if mie {
			c.Mstatus |= MstatusMPIE
		}
		c.Mstatus |= uint64(c.Priv) << 11
		c.Priv = PrivM

		base := c.Mtvec &^ 3
		if (c.Mtvec&3) == 1 && isIRQ {
			c.PC = base + 4*code
		} else {
			c.PC = base
		}
	}
}

// Step fetches and executes one instruction (or delivers a pending interrupt if checkInterrupts is called).
func (c *CPU) Step() {
	if c.WFI {
		if (c.effectiveMIP() & c.Mie) != 0 {
			c.WFI = false
			if c.checkInterrupts() {
				return
			}
		} else {
			c.Cycle++
			return
		}
	}

	pc := c.PC
	inst, instLen, ok := c.fetchInst(pc)
	if !ok {
		return
	}

	c.Cycle++
	nextPC := pc + instLen

	opcode := inst & 0x7f
	rd := (inst >> 7) & 0x1f
	funct3 := (inst >> 12) & 7
	rs1 := (inst >> 15) & 0x1f
	rs2 := (inst >> 20) & 0x1f

	switch opcode {
	case 0x37: // LUI
		if rd != 0 {
			c.X[rd] = uint64(int64(int32(inst & 0xfffff000)))
		}

	case 0x17: // AUIPC
		if rd != 0 {
			c.X[rd] = pc + uint64(int64(int32(inst&0xfffff000)))
		}

	case 0x6f: // JAL
		imm := ((inst >> 31) << 20) |
			(((inst >> 21) & 0x3ff) << 1) |
			(((inst >> 20) & 1) << 11) |
			(((inst >> 12) & 0xff) << 12)
		offset := int64(int32(imm<<11) >> 11)
		if rd != 0 {
			c.X[rd] = nextPC
		}
		nextPC = uint64(int64(pc) + offset)

	case 0x67: // JALR
		if funct3 != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}
		offset := int64(int32(inst) >> 20)
		target := uint64(int64(c.X[rs1])+offset) &^ 1
		if rd != 0 {
			c.X[rd] = nextPC
		}
		nextPC = target

	case 0x63: // BRANCH
		a := c.X[rs1]
		b := c.X[rs2]
		var taken bool
		switch funct3 {
		case 0: // BEQ
			taken = a == b
		case 1: // BNE
			taken = a != b
		case 4: // BLT
			taken = int64(a) < int64(b)
		case 5: // BGE
			taken = int64(a) >= int64(b)
		case 6: // BLTU
			taken = a < b
		case 7: // BGEU
			taken = a >= b
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}
		if taken {
			imm := ((inst >> 31) << 12) |
				(((inst >> 7) & 1) << 11) |
				(((inst >> 25) & 0x3f) << 5) |
				(((inst >> 8) & 0xf) << 1)
			offset := int64(int32(imm<<19) >> 19)
			nextPC = uint64(int64(pc) + offset)
		}

	case 0x03: // LOAD
		offset := int64(int32(inst) >> 20)
		addr := uint64(int64(c.X[rs1]) + offset)
		var val uint64
		var ok bool
		switch funct3 {
		case 0: // LB
			val, ok = c.vLoad8(addr)
			val = uint64(int64(int8(val)))
		case 1: // LH
			val, ok = c.vLoad16(addr)
			val = uint64(int64(int16(val)))
		case 2: // LW
			val, ok = c.vLoad32(addr)
			val = uint64(int64(int32(val)))
		case 3: // LD
			val, ok = c.vLoad64(addr)
		case 4: // LBU
			val, ok = c.vLoad8(addr)
		case 5: // LHU
			val, ok = c.vLoad16(addr)
		case 6: // LWU
			val, ok = c.vLoad32(addr)
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}
		if !ok {
			return
		}
		if rd != 0 {
			c.X[rd] = val
		}

	case 0x07: // LOAD-FP (FLW, FLD)
		if (c.Mstatus & MstatusFS) == MstatusFSOff {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}
		offset := int64(int32(inst) >> 20)
		addr := uint64(int64(c.X[rs1]) + offset)
		switch funct3 {
		case 2: // FLW
			v, ok := c.vLoad32(addr)
			if !ok {
				return
			}
			c.setFReg(rd, boxF32(uint32(v)))
		case 3: // FLD
			v, ok := c.vLoad64(addr)
			if !ok {
				return
			}
			c.setFReg(rd, v)
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}

	case 0x23: // STORE
		imm := ((inst >> 25) << 5) | ((inst >> 7) & 0x1f)
		offset := int64(int32(imm<<20) >> 20)
		addr := uint64(int64(c.X[rs1]) + offset)
		val := c.X[rs2]
		var ok bool
		switch funct3 {
		case 0: // SB
			ok = c.vStore8(addr, val)
		case 1: // SH
			ok = c.vStore16(addr, val)
		case 2: // SW
			ok = c.vStore32(addr, val)
		case 3: // SD
			ok = c.vStore64(addr, val)
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}
		if !ok {
			return
		}

	case 0x27: // STORE-FP (FSW, FSD)
		if (c.Mstatus & MstatusFS) == MstatusFSOff {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}
		imm := ((inst >> 25) << 5) | ((inst >> 7) & 0x1f)
		offset := int64(int32(imm<<20) >> 20)
		addr := uint64(int64(c.X[rs1]) + offset)
		var ok bool
		switch funct3 {
		case 2: // FSW
			ok = c.vStore32(addr, c.F[rs2])
		case 3: // FSD
			ok = c.vStore64(addr, c.F[rs2])
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}
		if !ok {
			return
		}

	case 0x13: // OP-IMM
		imm := uint64(int64(int32(inst) >> 20))
		a := c.X[rs1]
		var res uint64
		switch funct3 {
		case 0: // ADDI
			res = a + imm
		case 1: // SLLI
			if (inst >> 26) != 0 {
				c.takeTrap(CauseIllegalInst, uint64(inst))
				return
			}
			res = a << (imm & 0x3f)
		case 2: // SLTI
			if int64(a) < int64(imm) {
				res = 1
			}
		case 3: // SLTIU
			if a < imm {
				res = 1
			}
		case 4: // XORI
			res = a ^ imm
		case 5: // SRLI / SRAI
			top := inst >> 26
			shamt := imm & 0x3f
			switch top {
			case 0x00:
				res = a >> shamt
			case 0x10:
				res = uint64(int64(a) >> shamt)
			default:
				c.takeTrap(CauseIllegalInst, uint64(inst))
				return
			}
		case 6: // ORI
			res = a | imm
		case 7: // ANDI
			res = a & imm
		}
		if rd != 0 {
			c.X[rd] = res
		}

	case 0x1b: // OP-IMM-32 (RV64)
		imm := int32(inst) >> 20
		a32 := uint32(c.X[rs1])
		var res32 uint32
		switch funct3 {
		case 0: // ADDIW
			res32 = a32 + uint32(imm)
		case 1: // SLLIW
			if (inst >> 25) != 0 {
				c.takeTrap(CauseIllegalInst, uint64(inst))
				return
			}
			res32 = a32 << (uint32(imm) & 0x1f)
		case 5: // SRLIW / SRAIW
			shamt := uint32(imm) & 0x1f
			switch inst >> 25 {
			case 0x00:
				res32 = a32 >> shamt
			case 0x20:
				res32 = uint32(int32(a32) >> shamt)
			default:
				c.takeTrap(CauseIllegalInst, uint64(inst))
				return
			}
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}
		if rd != 0 {
			c.X[rd] = uint64(int64(int32(res32)))
		}

	case 0x33: // OP (RV64I + RV64M)
		a := c.X[rs1]
		b := c.X[rs2]
		funct7 := inst >> 25
		var res uint64
		if funct7 == 0x01 { // M extension
			switch funct3 {
			case 0: // MUL
				res = a * b
			case 1: // MULH
				hi, _ := bits.Mul64(a, b)
				if int64(a) < 0 {
					hi -= b
				}
				if int64(b) < 0 {
					hi -= a
				}
				res = hi
			case 2: // MULHSU
				hi, _ := bits.Mul64(a, b)
				if int64(a) < 0 {
					hi -= b
				}
				res = hi
			case 3: // MULHU
				res, _ = bits.Mul64(a, b)
			case 4: // DIV
				sa, sb := int64(a), int64(b)
				if sb == 0 {
					res = ^uint64(0)
				} else if sa == math.MinInt64 && sb == -1 {
					res = 0x8000_0000_0000_0000
				} else {
					res = uint64(sa / sb)
				}
			case 5: // DIVU
				if b == 0 {
					res = ^uint64(0)
				} else {
					res = a / b
				}
			case 6: // REM
				sa, sb := int64(a), int64(b)
				if sb == 0 {
					res = a
				} else if sa == math.MinInt64 && sb == -1 {
					res = 0
				} else {
					res = uint64(sa % sb)
				}
			case 7: // REMU
				if b == 0 {
					res = a
				} else {
					res = a % b
				}
			}
		} else {
			switch funct3 {
			case 0:
				switch funct7 {
				case 0x00: // ADD
					res = a + b
				case 0x20: // SUB
					res = a - b
				default:
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
			case 1: // SLL
				if funct7 != 0x00 {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
				res = a << (b & 0x3f)
			case 2: // SLT
				if funct7 != 0x00 {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
				if int64(a) < int64(b) {
					res = 1
				}
			case 3: // SLTU
				if funct7 != 0x00 {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
				if a < b {
					res = 1
				}
			case 4: // XOR
				if funct7 != 0x00 {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
				res = a ^ b
			case 5:
				switch funct7 {
				case 0x00: // SRL
					res = a >> (b & 0x3f)
				case 0x20: // SRA
					res = uint64(int64(a) >> (b & 0x3f))
				default:
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
			case 6: // OR
				if funct7 != 0x00 {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
				res = a | b
			case 7: // AND
				if funct7 != 0x00 {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
				res = a & b
			}
		}
		if rd != 0 {
			c.X[rd] = res
		}

	case 0x3b: // OP-32 (RV64I + RV64M)
		a32 := uint32(c.X[rs1])
		b32 := uint32(c.X[rs2])
		funct7 := inst >> 25
		var res32 uint32
		if funct7 == 0x01 { // M-32
			switch funct3 {
			case 0: // MULW
				res32 = a32 * b32
			case 4: // DIVW
				sa, sb := int32(a32), int32(b32)
				if sb == 0 {
					res32 = 0xffff_ffff
				} else if sa == math.MinInt32 && sb == -1 {
					res32 = 0x8000_0000
				} else {
					res32 = uint32(sa / sb)
				}
			case 5: // DIVUW
				if b32 == 0 {
					res32 = 0xffff_ffff
				} else {
					res32 = a32 / b32
				}
			case 6: // REMW
				sa, sb := int32(a32), int32(b32)
				if sb == 0 {
					res32 = a32
				} else if sa == math.MinInt32 && sb == -1 {
					res32 = 0
				} else {
					res32 = uint32(sa % sb)
				}
			case 7: // REMUW
				if b32 == 0 {
					res32 = a32
				} else {
					res32 = a32 % b32
				}
			default:
				c.takeTrap(CauseIllegalInst, uint64(inst))
				return
			}
		} else {
			switch funct3 {
			case 0:
				switch funct7 {
				case 0x00: // ADDW
					res32 = a32 + b32
				case 0x20: // SUBW
					res32 = a32 - b32
				default:
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
			case 1: // SLLW
				if funct7 != 0x00 {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
				res32 = a32 << (b32 & 0x1f)
			case 5:
				switch funct7 {
				case 0x00: // SRLW
					res32 = a32 >> (b32 & 0x1f)
				case 0x20: // SRAW
					res32 = uint32(int32(a32) >> (b32 & 0x1f))
				default:
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
			default:
				c.takeTrap(CauseIllegalInst, uint64(inst))
				return
			}
		}
		if rd != 0 {
			c.X[rd] = uint64(int64(int32(res32)))
		}

	case 0x2f: // AMO (A extension)
		if !c.execAtomic(inst, rd, funct3, rs1, rs2) {
			return
		}

	case 0x0f: // MISC-MEM (FENCE, FENCE.I)
		if funct3 != 0 && funct3 != 1 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return
		}
		if funct3 == 1 && c.JIT != nil {
			if uf, ok := c.JIT.(interface{ FlushUser() }); ok && (c.Satp>>60) != 0 {
				uf.FlushUser()
			} else {
				c.JIT.Flush()
			}
		}

	case 0x43, 0x47, 0x4b, 0x4f: // FMADD, FMSUB, FNMSUB, FNMADD
		if !c.execFMA(inst) {
			return
		}

	case 0x53: // OP-FP
		if !c.execOpFP(inst) {
			return
		}

	case 0x73: // SYSTEM
		if funct3 == 0 {
			if !c.execSystem(inst, pc, nextPC) {
				return
			}
			// execSystem may have modified c.PC directly (MRET/SRET).
			if inst == 0x1020_0073 || inst == 0x3020_0073 {
				c.Instret++
				return
			}
		} else {
			csr := inst >> 20
			var src uint64
			var doWrite bool
			switch funct3 {
			case 1: // CSRRW
				src = c.X[rs1]
				doWrite = true
			case 2: // CSRRS
				src = c.X[rs1]
				doWrite = rs1 != 0
			case 3: // CSRRC
				src = c.X[rs1]
				doWrite = rs1 != 0
			case 5: // CSRRWI
				src = uint64(rs1)
				doWrite = true
			case 6: // CSRRSI
				src = uint64(rs1)
				doWrite = rs1 != 0
			case 7: // CSRRCI
				src = uint64(rs1)
				doWrite = rs1 != 0
			default:
				c.takeTrap(CauseIllegalInst, uint64(inst))
				return
			}

			var old uint64
			needRead := !(funct3 == 1 || funct3 == 5) || rd != 0
			if needRead {
				var ok bool
				old, ok = c.readCSR(csr)
				if !ok {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
			} else {
				// Still validate CSR existence & privilege even when rd == 0.
				if _, ok := c.readCSR(csr); !ok {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
			}

			if doWrite {
				var newVal uint64
				switch funct3 & 3 {
				case 1:
					newVal = src
				case 2:
					newVal = old | src
				case 3:
					newVal = old &^ src
				}
				if !c.writeCSR(csr, newVal) {
					c.takeTrap(CauseIllegalInst, uint64(inst))
					return
				}
				// Writing minstret suppresses the automatic increment for this instruction.
				if csr == CSRMinstret {
					if rd != 0 {
						c.X[rd] = old
					}
					c.PC = nextPC
					return
				}
			}

			if rd != 0 {
				c.X[rd] = old
			}
		}

	default:
		c.takeTrap(CauseIllegalInst, uint64(inst))
		return
	}

	c.PC = nextPC
	c.Instret++
}

func (c *CPU) execSystem(inst uint32, pc, nextPC uint64) bool {
	switch inst {
	case 0x0000_0073: // ECALL
		switch c.Priv {
		case PrivU:
			c.takeTrap(CauseECallU, 0)
		case PrivS:
			c.takeTrap(CauseECallS, 0)
		case PrivM:
			c.takeTrap(CauseECallM, 0)
		}
		return false

	case 0x0010_0073: // EBREAK
		c.takeTrap(CauseBreakpoint, pc)
		return false

	case 0x1020_0073: // SRET
		if c.Priv < PrivS || (c.Priv == PrivS && (c.Mstatus&MstatusTSR) != 0) {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		spp := uint8((c.Mstatus & MstatusSPP) >> 8)
		spie := (c.Mstatus & MstatusSPIE) != 0
		c.Mstatus &^= MstatusSIE | MstatusSPIE | MstatusSPP | MstatusMPRV
		if spie {
			c.Mstatus |= MstatusSIE
		}
		c.Mstatus |= MstatusSPIE
		c.Priv = spp
		c.PC = c.Sepc
		c.resValid = false
		return true

	case 0x3020_0073: // MRET
		if c.Priv != PrivM {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		mpp := uint8((c.Mstatus & MstatusMPP) >> 11)
		mpie := (c.Mstatus & MstatusMPIE) != 0
		c.Mstatus &^= MstatusMIE | MstatusMPIE | MstatusMPP
		if mpie {
			c.Mstatus |= MstatusMIE
		}
		c.Mstatus |= MstatusMPIE
		if mpp != PrivM {
			c.Mstatus &^= MstatusMPRV
		}
		c.Priv = mpp
		c.PC = c.Mepc
		c.resValid = false
		return true

	case 0x1050_0073: // WFI
		if c.Priv < PrivM && (c.Mstatus&MstatusTW) != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		c.WFI = true
		return true
	}

	// SFENCE.VMA: funct7 == 0x09, rd == 0
	if (inst>>25) == 0x09 && ((inst>>7)&0x1f) == 0 {
		if c.Priv < PrivS || (c.Priv == PrivS && (c.Mstatus&MstatusTVM) != 0) {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		c.FlushTLB()
		return true
	}

	c.takeTrap(CauseIllegalInst, uint64(inst))
	return false
}

func (c *CPU) execAtomic(inst, rd, funct3, rs1, rs2 uint32) bool {
	if funct3 != 2 && funct3 != 3 {
		c.takeTrap(CauseIllegalInst, uint64(inst))
		return false
	}
	is64 := funct3 == 3
	amoOp := inst >> 27
	vaddr := c.X[rs1]

	if is64 {
		if (vaddr & 7) != 0 {
			if amoOp == 0x02 {
				c.takeTrap(CauseLoadAddrMisaligned, vaddr)
			} else {
				c.takeTrap(CauseStoreAddrMisaligned, vaddr)
			}
			return false
		}
	} else {
		if (vaddr & 3) != 0 {
			if amoOp == 0x02 {
				c.takeTrap(CauseLoadAddrMisaligned, vaddr)
			} else {
				c.takeTrap(CauseStoreAddrMisaligned, vaddr)
			}
			return false
		}
	}

	switch amoOp {
	case 0x02: // LR.W / LR.D
		if rs2 != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		paddr, cause, ok := c.translate(vaddr, AccessLoad)
		if !ok {
			c.takeTrap(cause, vaddr)
			return false
		}
		var val uint64
		if is64 {
			val, ok = c.Bus.Load64(paddr)
		} else {
			val, ok = c.Bus.Load32(paddr)
			val = uint64(int64(int32(val)))
		}
		if !ok {
			c.takeTrap(CauseLoadAccessFault, vaddr)
			return false
		}
		c.resValid = true
		c.resAddr = paddr
		if rd != 0 {
			c.X[rd] = val
		}
		return true

	case 0x03: // SC.W / SC.D
		paddr, cause, ok := c.translate(vaddr, AccessStore)
		if !ok {
			c.takeTrap(cause, vaddr)
			return false
		}
		matched := c.resValid && c.resAddr == paddr
		c.resValid = false
		if matched {
			if is64 {
				ok = c.Bus.Store64(paddr, c.X[rs2])
			} else {
				ok = c.Bus.Store32(paddr, c.X[rs2])
			}
			if !ok {
				c.takeTrap(CauseStoreAccessFault, vaddr)
				return false
			}
			if rd != 0 {
				c.X[rd] = 0
			}
		} else {
			if rd != 0 {
				c.X[rd] = 1
			}
		}
		return true
	}

	// Read-modify-write AMO
	paddr, cause, ok := c.translate(vaddr, AccessStore)
	if !ok {
		c.takeTrap(cause, vaddr)
		return false
	}

	if is64 {
		old, ok := c.Bus.Load64(paddr)
		if !ok {
			c.takeTrap(CauseStoreAccessFault, vaddr)
			return false
		}
		src := c.X[rs2]
		var res uint64
		switch amoOp {
		case 0x01: // AMOSWAP.D
			res = src
		case 0x00: // AMOADD.D
			res = old + src
		case 0x04: // AMOXOR.D
			res = old ^ src
		case 0x0c: // AMOAND.D
			res = old & src
		case 0x08: // AMOOR.D
			res = old | src
		case 0x10: // AMOMIN.D
			if int64(old) < int64(src) {
				res = old
			} else {
				res = src
			}
		case 0x14: // AMOMAX.D
			if int64(old) > int64(src) {
				res = old
			} else {
				res = src
			}
		case 0x18: // AMOMINU.D
			if old < src {
				res = old
			} else {
				res = src
			}
		case 0x1c: // AMOMAXU.D
			if old > src {
				res = old
			} else {
				res = src
			}
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		if !c.Bus.Store64(paddr, res) {
			c.takeTrap(CauseStoreAccessFault, vaddr)
			return false
		}
		if rd != 0 {
			c.X[rd] = old
		}
		return true
	}

	// 32-bit AMO
	old64, ok := c.Bus.Load32(paddr)
	if !ok {
		c.takeTrap(CauseStoreAccessFault, vaddr)
		return false
	}
	old := uint32(old64)
	src := uint32(c.X[rs2])
	var res uint32
	switch amoOp {
	case 0x01: // AMOSWAP.W
		res = src
	case 0x00: // AMOADD.W
		res = old + src
	case 0x04: // AMOXOR.W
		res = old ^ src
	case 0x0c: // AMOAND.W
		res = old & src
	case 0x08: // AMOOR.W
		res = old | src
	case 0x10: // AMOMIN.W
		if int32(old) < int32(src) {
			res = old
		} else {
			res = src
		}
	case 0x14: // AMOMAX.W
		if int32(old) > int32(src) {
			res = old
		} else {
			res = src
		}
	case 0x18: // AMOMINU.W
		if old < src {
			res = old
		} else {
			res = src
		}
	case 0x1c: // AMOMAXU.W
		if old > src {
			res = old
		} else {
			res = src
		}
	default:
		c.takeTrap(CauseIllegalInst, uint64(inst))
		return false
	}
	if !c.Bus.Store32(paddr, uint64(res)) {
		c.takeTrap(CauseStoreAccessFault, vaddr)
		return false
	}
	if rd != 0 {
		c.X[rd] = uint64(int64(int32(old)))
	}
	return true
}
