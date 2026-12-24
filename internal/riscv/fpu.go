package riscv

import (
	"math"
)

const (
	canonNaN32 uint32 = 0x7FC0_0000
	canonNaN64 uint64 = 0x7FF8_0000_0000_0000

	flagNX uint32 = 1 << 0
	flagUF uint32 = 1 << 1
	flagOF uint32 = 1 << 2
	flagDZ uint32 = 1 << 3
	flagNV uint32 = 1 << 4
)

func boxF32(bits uint32) uint64 {
	return 0xFFFF_FFFF_0000_0000 | uint64(bits)
}

func unboxF32Bits(v uint64) uint32 {
	if (v >> 32) != 0xFFFF_FFFF {
		return canonNaN32
	}
	return uint32(v)
}

func isNaN32(bits uint32) bool {
	return (bits&0x7f80_0000) == 0x7f80_0000 && (bits&0x007f_ffff) != 0
}

func isSNaN32(bits uint32) bool {
	return isNaN32(bits) && (bits&0x0040_0000) == 0
}

func isNaN64(bits uint64) bool {
	return (bits&0x7ff0_0000_0000_0000) == 0x7ff0_0000_0000_0000 && (bits&0x000f_ffff_ffff_ffff) != 0
}

func isSNaN64(bits uint64) bool {
	return isNaN64(bits) && (bits&0x0008_0000_0000_0000) == 0
}

func canonizeF32(f float32) uint32 {
	b := math.Float32bits(f)
	if isNaN32(b) {
		return canonNaN32
	}
	return b
}

func canonizeF64(f float64) uint64 {
	b := math.Float64bits(f)
	if isNaN64(b) {
		return canonNaN64
	}
	return b
}

func (c *CPU) resolveRM(rm uint32) (uint32, bool) {
	if rm == 7 {
		rm = (c.Fcsr >> 5) & 7
	}
	if rm > 4 {
		return 0, false
	}
	return rm, true
}

func (c *CPU) setFFlags(flags uint32) {
	if flags != 0 {
		c.Fcsr |= flags & 0x1f
		c.markFSDirty()
	}
}

func (c *CPU) setFReg(rd uint32, val uint64) {
	c.F[rd] = val
	c.markFSDirty()
}

func roundFloat64(x float64, rm uint32) (float64, bool) {
	var r float64
	switch rm {
	case 0: // RNE: round to nearest, ties to even
		r = math.RoundToEven(x)
	case 1: // RTZ: round toward zero
		r = math.Trunc(x)
	case 2: // RDN: round down (-inf)
		r = math.Floor(x)
	case 3: // RUP: round up (+inf)
		r = math.Ceil(x)
	case 4: // RMM: round to nearest, ties to max magnitude
		r = math.Round(x)
	default:
		r = math.RoundToEven(x)
	}
	return r, r != x
}

func (c *CPU) fcvtToInt32(x float64, rm uint32) uint64 {
	if math.IsNaN(x) {
		c.setFFlags(flagNV)
		return math.MaxInt32
	}
	r, inexact := roundFloat64(x, rm)
	if r < float64(math.MinInt32) {
		c.setFFlags(flagNV)
		return 0xffff_ffff_8000_0000
	}
	if r > float64(math.MaxInt32) {
		c.setFFlags(flagNV)
		return math.MaxInt32
	}
	if inexact {
		c.setFFlags(flagNX)
	}
	return uint64(int64(int32(r)))
}

func (c *CPU) fcvtToUint32(x float64, rm uint32) uint64 {
	if math.IsNaN(x) {
		c.setFFlags(flagNV)
		return ^uint64(0)
	}
	r, inexact := roundFloat64(x, rm)
	if r < 0 {
		c.setFFlags(flagNV)
		return 0
	}
	if r > float64(math.MaxUint32) {
		c.setFFlags(flagNV)
		return ^uint64(0)
	}
	if inexact {
		c.setFFlags(flagNX)
	}
	return uint64(int64(int32(uint32(r))))
}

func (c *CPU) fcvtToInt64(x float64, rm uint32) uint64 {
	if math.IsNaN(x) {
		c.setFFlags(flagNV)
		return math.MaxInt64
	}
	r, inexact := roundFloat64(x, rm)
	// float64(math.MinInt64) is exact (-2^63); 2^63 is exact (9223372036854775808.0).
	if r < -9223372036854775808.0 {
		c.setFFlags(flagNV)
		return 0x8000_0000_0000_0000
	}
	if r >= 9223372036854775808.0 {
		c.setFFlags(flagNV)
		return math.MaxInt64
	}
	if inexact {
		c.setFFlags(flagNX)
	}
	return uint64(int64(r))
}

func (c *CPU) fcvtToUint64(x float64, rm uint32) uint64 {
	if math.IsNaN(x) {
		c.setFFlags(flagNV)
		return math.MaxUint64
	}
	r, inexact := roundFloat64(x, rm)
	if r < 0 {
		c.setFFlags(flagNV)
		return 0
	}
	// 2^64 is exact in float64 (18446744073709551616.0).
	if r >= 18446744073709551616.0 {
		c.setFFlags(flagNV)
		return math.MaxUint64
	}
	if inexact {
		c.setFFlags(flagNX)
	}
	return uint64(r)
}

func fclass32(bits uint32) uint64 {
	sign := (bits >> 31) != 0
	exp := (bits >> 23) & 0xff
	frac := bits & 0x7fffff
	switch {
	case exp == 0xff && frac != 0:
		if (frac & 0x400000) != 0 {
			return 1 << 9 // quiet NaN
		}
		return 1 << 8 // signaling NaN
	case exp == 0xff:
		if sign {
			return 1 << 0 // -inf
		}
		return 1 << 7 // +inf
	case exp == 0 && frac == 0:
		if sign {
			return 1 << 3 // -0
		}
		return 1 << 4 // +0
	case exp == 0:
		if sign {
			return 1 << 2 // -subnormal
		}
		return 1 << 5 // +subnormal
	default:
		if sign {
			return 1 << 1 // -normal
		}
		return 1 << 6 // +normal
	}
}

func fclass64(bits uint64) uint64 {
	sign := (bits >> 63) != 0
	exp := (bits >> 52) & 0x7ff
	frac := bits & 0xfffffffffffff
	switch {
	case exp == 0x7ff && frac != 0:
		if (frac & 0x8000000000000) != 0 {
			return 1 << 9 // quiet NaN
		}
		return 1 << 8 // signaling NaN
	case exp == 0x7ff:
		if sign {
			return 1 << 0 // -inf
		}
		return 1 << 7 // +inf
	case exp == 0 && frac == 0:
		if sign {
			return 1 << 3 // -0
		}
		return 1 << 4 // +0
	case exp == 0:
		if sign {
			return 1 << 2 // -subnormal
		}
		return 1 << 5 // +subnormal
	default:
		if sign {
			return 1 << 1 // -normal
		}
		return 1 << 6 // +normal
	}
}

func (c *CPU) fminMax32(aBits, bBits uint32, isMax bool) uint32 {
	if isSNaN32(aBits) || isSNaN32(bBits) {
		c.setFFlags(flagNV)
	}
	aNaN := isNaN32(aBits)
	bNaN := isNaN32(bBits)
	if aNaN && bNaN {
		return canonNaN32
	}
	if aNaN {
		return bBits
	}
	if bNaN {
		return aBits
	}
	a := math.Float32frombits(aBits)
	b := math.Float32frombits(bBits)
	if a == 0 && b == 0 {
		// -0.0 < +0.0
		if isMax {
			if (aBits & 0x8000_0000) == 0 {
				return aBits
			}
			return bBits
		}
		if (aBits & 0x8000_0000) != 0 {
			return aBits
		}
		return bBits
	}
	if isMax {
		if a > b {
			return aBits
		}
		return bBits
	}
	if a < b {
		return aBits
	}
	return bBits
}

func (c *CPU) fminMax64(aBits, bBits uint64, isMax bool) uint64 {
	if isSNaN64(aBits) || isSNaN64(bBits) {
		c.setFFlags(flagNV)
	}
	aNaN := isNaN64(aBits)
	bNaN := isNaN64(bBits)
	if aNaN && bNaN {
		return canonNaN64
	}
	if aNaN {
		return bBits
	}
	if bNaN {
		return aBits
	}
	a := math.Float64frombits(aBits)
	b := math.Float64frombits(bBits)
	if a == 0 && b == 0 {
		if isMax {
			if (aBits & (1 << 63)) == 0 {
				return aBits
			}
			return bBits
		}
		if (aBits & (1 << 63)) != 0 {
			return aBits
		}
		return bBits
	}
	if isMax {
		if a > b {
			return aBits
		}
		return bBits
	}
	if a < b {
		return aBits
	}
	return bBits
}

func (c *CPU) execFMA(inst uint32) bool {
	if (c.Mstatus & MstatusFS) == MstatusFSOff {
		c.takeTrap(CauseIllegalInst, uint64(inst))
		return false
	}
	opcode := inst & 0x7f
	rd := (inst >> 7) & 0x1f
	rm := (inst >> 12) & 7
	rs1 := (inst >> 15) & 0x1f
	rs2 := (inst >> 20) & 0x1f
	fmtBits := (inst >> 25) & 3
	rs3 := (inst >> 27) & 0x1f

	rmVal, ok := c.resolveRM(rm)
	if !ok {
		c.takeTrap(CauseIllegalInst, uint64(inst))
		return false
	}

	negProd := opcode == 0x4b || opcode == 0x4f
	negC := opcode == 0x47 || opcode == 0x4f

	switch fmtBits {
	case 0: // Single precision
		aBits := uint64(unboxF32Bits(c.F[rs1]))
		bBits := uint64(unboxF32Bits(c.F[rs2]))
		cBits := uint64(unboxF32Bits(c.F[rs3]))
		res, flags := sfFMA(aBits, bBits, cBits, negProd, negC, rmVal, fmtF32)
		c.setFFlags(flags)
		c.setFReg(rd, boxF32(uint32(res)))
		return true

	case 1: // Double precision
		res, flags := sfFMA(c.F[rs1], c.F[rs2], c.F[rs3], negProd, negC, rmVal, fmtF64)
		c.setFFlags(flags)
		c.setFReg(rd, res)
		return true

	default:
		c.takeTrap(CauseIllegalInst, uint64(inst))
		return false
	}
}

func (c *CPU) execOpFP(inst uint32) bool {
	if (c.Mstatus & MstatusFS) == MstatusFSOff {
		c.takeTrap(CauseIllegalInst, uint64(inst))
		return false
	}
	rd := (inst >> 7) & 0x1f
	funct3 := (inst >> 12) & 7
	rs1 := (inst >> 15) & 0x1f
	rs2 := (inst >> 20) & 0x1f
	funct7 := inst >> 25

	switch funct7 {
	// Single-precision arithmetic
	case 0x00, 0x04, 0x08, 0x0c: // FADD.S, FSUB.S, FMUL.S, FDIV.S
		rm, ok := c.resolveRM(funct3)
		if !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		aBits := uint64(unboxF32Bits(c.F[rs1]))
		bBits := uint64(unboxF32Bits(c.F[rs2]))
		var res uint64
		var flags uint32
		switch funct7 {
		case 0x00:
			res, flags = sfAddSub(aBits, bBits, false, rm, fmtF32)
		case 0x04:
			res, flags = sfAddSub(aBits, bBits, true, rm, fmtF32)
		case 0x08:
			res, flags = sfMul(aBits, bBits, rm, fmtF32)
		case 0x0c:
			res, flags = sfDiv(aBits, bBits, rm, fmtF32)
		}
		c.setFFlags(flags)
		c.setFReg(rd, boxF32(uint32(res)))

	case 0x2c: // FSQRT.S
		if rs2 != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		rm, ok := c.resolveRM(funct3)
		if !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		res, flags := sfSqrt(uint64(unboxF32Bits(c.F[rs1])), rm, fmtF32)
		c.setFFlags(flags)
		c.setFReg(rd, boxF32(uint32(res)))

	case 0x10: // FSGNJ.S, FSGNJN.S, FSGNJX.S
		aBits := unboxF32Bits(c.F[rs1])
		bBits := unboxF32Bits(c.F[rs2])
		var res uint32
		switch funct3 {
		case 0:
			res = (aBits & 0x7fff_ffff) | (bBits & 0x8000_0000)
		case 1:
			res = (aBits & 0x7fff_ffff) | ((^bBits) & 0x8000_0000)
		case 2:
			res = aBits ^ (bBits & 0x8000_0000)
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		c.setFReg(rd, boxF32(res))

	case 0x14: // FMIN.S, FMAX.S
		aBits := unboxF32Bits(c.F[rs1])
		bBits := unboxF32Bits(c.F[rs2])
		switch funct3 {
		case 0:
			c.setFReg(rd, boxF32(c.fminMax32(aBits, bBits, false)))
		case 1:
			c.setFReg(rd, boxF32(c.fminMax32(aBits, bBits, true)))
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}

	case 0x50: // FEQ.S, FLT.S, FLE.S
		aBits := unboxF32Bits(c.F[rs1])
		bBits := unboxF32Bits(c.F[rs2])
		a := math.Float32frombits(aBits)
		b := math.Float32frombits(bBits)
		var out uint64
		switch funct3 {
		case 2: // FEQ.S
			if isSNaN32(aBits) || isSNaN32(bBits) {
				c.setFFlags(flagNV)
			}
			if !isNaN32(aBits) && !isNaN32(bBits) && a == b {
				out = 1
			}
		case 1: // FLT.S
			if isNaN32(aBits) || isNaN32(bBits) {
				c.setFFlags(flagNV)
			} else if a < b {
				out = 1
			}
		case 0: // FLE.S
			if isNaN32(aBits) || isNaN32(bBits) {
				c.setFFlags(flagNV)
			} else if a <= b {
				out = 1
			}
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		if rd != 0 {
			c.X[rd] = out
		}

	case 0x60: // FCVT.{W,WU,L,LU}.S
		rm, ok := c.resolveRM(funct3)
		if !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		a := float64(math.Float32frombits(unboxF32Bits(c.F[rs1])))
		var out uint64
		switch rs2 {
		case 0:
			out = c.fcvtToInt32(a, rm)
		case 1:
			out = c.fcvtToUint32(a, rm)
		case 2:
			out = c.fcvtToInt64(a, rm)
		case 3:
			out = c.fcvtToUint64(a, rm)
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		if rd != 0 {
			c.X[rd] = out
		}

	case 0x68: // FCVT.S.{W,WU,L,LU}
		if _, ok := c.resolveRM(funct3); !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		var f float32
		switch rs2 {
		case 0:
			f = float32(int32(c.X[rs1]))
		case 1:
			f = float32(uint32(c.X[rs1]))
		case 2:
			f = float32(int64(c.X[rs1]))
		case 3:
			f = float32(c.X[rs1])
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		c.setFReg(rd, boxF32(math.Float32bits(f)))

	case 0x70: // FMV.X.W, FCLASS.S
		if rs2 != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		switch funct3 {
		case 0: // FMV.X.W (does NOT unbox; takes low 32 bits and sign-extends!)
			if rd != 0 {
				c.X[rd] = uint64(int64(int32(uint32(c.F[rs1]))))
			}
		case 1: // FCLASS.S
			if rd != 0 {
				c.X[rd] = fclass32(unboxF32Bits(c.F[rs1]))
			}
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}

	case 0x78: // FMV.W.X
		if rs2 != 0 || funct3 != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		c.setFReg(rd, boxF32(uint32(c.X[rs1])))

	// Double-precision arithmetic
	case 0x01, 0x05, 0x09, 0x0d: // FADD.D, FSUB.D, FMUL.D, FDIV.D
		rm, ok := c.resolveRM(funct3)
		if !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		var res uint64
		var flags uint32
		switch funct7 {
		case 0x01:
			res, flags = sfAddSub(c.F[rs1], c.F[rs2], false, rm, fmtF64)
		case 0x05:
			res, flags = sfAddSub(c.F[rs1], c.F[rs2], true, rm, fmtF64)
		case 0x09:
			res, flags = sfMul(c.F[rs1], c.F[rs2], rm, fmtF64)
		case 0x0d:
			res, flags = sfDiv(c.F[rs1], c.F[rs2], rm, fmtF64)
		}
		c.setFFlags(flags)
		c.setFReg(rd, res)

	case 0x2d: // FSQRT.D
		if rs2 != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		rm, ok := c.resolveRM(funct3)
		if !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		res, flags := sfSqrt(c.F[rs1], rm, fmtF64)
		c.setFFlags(flags)
		c.setFReg(rd, res)

	case 0x11: // FSGNJ.D, FSGNJN.D, FSGNJX.D
		aBits := c.F[rs1]
		bBits := c.F[rs2]
		var res uint64
		switch funct3 {
		case 0:
			res = (aBits & 0x7fff_ffff_ffff_ffff) | (bBits & 0x8000_0000_0000_0000)
		case 1:
			res = (aBits & 0x7fff_ffff_ffff_ffff) | ((^bBits) & 0x8000_0000_0000_0000)
		case 2:
			res = aBits ^ (bBits & 0x8000_0000_0000_0000)
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		c.setFReg(rd, res)

	case 0x15: // FMIN.D, FMAX.D
		aBits := c.F[rs1]
		bBits := c.F[rs2]
		switch funct3 {
		case 0:
			c.setFReg(rd, c.fminMax64(aBits, bBits, false))
		case 1:
			c.setFReg(rd, c.fminMax64(aBits, bBits, true))
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}

	case 0x20: // FCVT.S.D
		if rs2 != 1 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		if _, ok := c.resolveRM(funct3); !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		aBits := c.F[rs1]
		if isSNaN64(aBits) {
			c.setFFlags(flagNV)
		}
		c.setFReg(rd, boxF32(canonizeF32(float32(math.Float64frombits(aBits)))))

	case 0x21: // FCVT.D.S
		if rs2 != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		if _, ok := c.resolveRM(funct3); !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		aBits := unboxF32Bits(c.F[rs1])
		if isSNaN32(aBits) {
			c.setFFlags(flagNV)
		}
		c.setFReg(rd, canonizeF64(float64(math.Float32frombits(aBits))))

	case 0x51: // FEQ.D, FLT.D, FLE.D
		aBits := c.F[rs1]
		bBits := c.F[rs2]
		a := math.Float64frombits(aBits)
		b := math.Float64frombits(bBits)
		var out uint64
		switch funct3 {
		case 2: // FEQ.D
			if isSNaN64(aBits) || isSNaN64(bBits) {
				c.setFFlags(flagNV)
			}
			if !isNaN64(aBits) && !isNaN64(bBits) && a == b {
				out = 1
			}
		case 1: // FLT.D
			if isNaN64(aBits) || isNaN64(bBits) {
				c.setFFlags(flagNV)
			} else if a < b {
				out = 1
			}
		case 0: // FLE.D
			if isNaN64(aBits) || isNaN64(bBits) {
				c.setFFlags(flagNV)
			} else if a <= b {
				out = 1
			}
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		if rd != 0 {
			c.X[rd] = out
		}

	case 0x61: // FCVT.{W,WU,L,LU}.D
		rm, ok := c.resolveRM(funct3)
		if !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		a := math.Float64frombits(c.F[rs1])
		var out uint64
		switch rs2 {
		case 0:
			out = c.fcvtToInt32(a, rm)
		case 1:
			out = c.fcvtToUint32(a, rm)
		case 2:
			out = c.fcvtToInt64(a, rm)
		case 3:
			out = c.fcvtToUint64(a, rm)
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		if rd != 0 {
			c.X[rd] = out
		}

	case 0x69: // FCVT.D.{W,WU,L,LU}
		if _, ok := c.resolveRM(funct3); !ok {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		var f float64
		switch rs2 {
		case 0:
			f = float64(int32(c.X[rs1]))
		case 1:
			f = float64(uint32(c.X[rs1]))
		case 2:
			f = float64(int64(c.X[rs1]))
		case 3:
			f = float64(c.X[rs1])
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		c.setFReg(rd, math.Float64bits(f))

	case 0x71: // FMV.X.D, FCLASS.D
		if rs2 != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		switch funct3 {
		case 0: // FMV.X.D
			if rd != 0 {
				c.X[rd] = c.F[rs1]
			}
		case 1: // FCLASS.D
			if rd != 0 {
				c.X[rd] = fclass64(c.F[rs1])
			}
		default:
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}

	case 0x79: // FMV.D.X
		if rs2 != 0 || funct3 != 0 {
			c.takeTrap(CauseIllegalInst, uint64(inst))
			return false
		}
		c.setFReg(rd, c.X[rs1])

	default:
		c.takeTrap(CauseIllegalInst, uint64(inst))
		return false
	}

	return true
}
