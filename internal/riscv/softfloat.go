package riscv

import (
	"math"
	"math/bits"
)

// Exact IEEE-754 binary32 / binary64 arithmetic with all 5 RISC-V rounding modes
// and exact fflags (NV, DZ, OF, UF, NX), zero heap allocations.

type sfFmt struct {
	expBits uint
	sigBits uint
	bias    int
	maxExp  int
	signBit uint64
	canonQ  uint64
}

var (
	fmtF32 = sfFmt{
		expBits: 8,
		sigBits: 23,
		bias:    127,
		maxExp:  255,
		signBit: 1 << 31,
		canonQ:  uint64(canonNaN32),
	}
	fmtF64 = sfFmt{
		expBits: 11,
		sigBits: 52,
		bias:    1023,
		maxExp:  2047,
		signBit: 1 << 63,
		canonQ:  canonNaN64,
	}
)

type sfClass uint8

const (
	sfZero sfClass = iota
	sfFinite
	sfInf
	sfQNaN
	sfSNaN
)

type sfUnpacked struct {
	cls  sfClass
	sign bool
	exp  int    // unbiased exponent
	sig  uint64 // normalized with implicit 1 at bit 62 (for sfFinite)
}

func sfUnpack(raw uint64, f sfFmt) sfUnpacked {
	sign := (raw & f.signBit) != 0
	expMask := uint64((1 << f.expBits) - 1)
	fracMask := uint64((1 << f.sigBits) - 1)
	bexp := int((raw >> f.sigBits) & expMask)
	frac := raw & fracMask

	if bexp == f.maxExp {
		if frac == 0 {
			return sfUnpacked{cls: sfInf, sign: sign}
		}
		if (frac & (1 << (f.sigBits - 1))) != 0 {
			return sfUnpacked{cls: sfQNaN, sign: sign}
		}
		return sfUnpacked{cls: sfSNaN, sign: sign}
	}
	if bexp == 0 {
		if frac == 0 {
			return sfUnpacked{cls: sfZero, sign: sign}
		}
		// Subnormal: normalize leading 1 to bit 62.
		lz := bits.LeadingZeros64(frac) // bit 63 is 0 -> lz >= 1
		// Bit position of leading 1 is 63 - lz; value is frac * 2^(1 - bias - sigBits).
		// With leading 1 at bit (63 - lz), unbiased exp is (1 - bias - sigBits) + (63 - lz).
		exp := (1 - f.bias - int(f.sigBits)) + (63 - lz)
		sig := frac << (lz - 1) // puts leading 1 at bit 62
		return sfUnpacked{cls: sfFinite, sign: sign, exp: exp, sig: sig}
	}
	// Normal: implicit 1 at bit f.sigBits -> shift up to bit 62.
	sig := ((uint64(1) << f.sigBits) | frac) << (62 - f.sigBits)
	return sfUnpacked{cls: sfFinite, sign: sign, exp: bexp - f.bias, sig: sig}
}

func sfPackZero(sign bool, f sfFmt) uint64 {
	if sign {
		return f.signBit
	}
	return 0
}

func sfPackInf(sign bool, f sfFmt) uint64 {
	v := uint64(f.maxExp) << f.sigBits
	if sign {
		v |= f.signBit
	}
	return v
}

func sfPackMaxFinite(sign bool, f sfFmt) uint64 {
	v := (uint64(f.maxExp-1) << f.sigBits) | ((uint64(1) << f.sigBits) - 1)
	if sign {
		v |= f.signBit
	}
	return v
}

// shiftRightJam64 shifts x right by n, ORing 1 into bit 0 if any shifted-out bit was 1.
func shiftRightJam64(x uint64, n uint) uint64 {
	if n == 0 {
		return x
	}
	if n >= 64 {
		if x != 0 {
			return 1
		}
		return 0
	}
	lost := x & ((uint64(1) << n) - 1)
	res := x >> n
	if lost != 0 {
		res |= 1
	}
	return res
}

func shiftRightJam128(hi, lo uint64, n uint) (uint64, uint64) {
	if n == 0 {
		return hi, lo
	}
	if n >= 128 {
		if hi != 0 || lo != 0 {
			return 0, 1
		}
		return 0, 0
	}
	if n >= 64 {
		s := n - 64
		sticky := lo != 0
		if s > 0 && (hi&((uint64(1)<<s)-1)) != 0 {
			sticky = true
		}
		rlo := hi >> s
		if sticky {
			rlo |= 1
		}
		return 0, rlo
	}
	lost := lo & ((uint64(1) << n) - 1)
	rlo := (lo >> n) | (hi << (64 - n))
	rhi := hi >> n
	if lost != 0 {
		rlo |= 1
	}
	return rhi, rlo
}

func shouldRoundUp(sign bool, lsb uint64, roundBits uint64, half uint64, rm uint32) bool {
	if roundBits == 0 {
		return false
	}
	switch rm {
	case 0: // RNE
		return roundBits > half || (roundBits == half && lsb != 0)
	case 1: // RTZ
		return false
	case 2: // RDN
		return sign
	case 3: // RUP
		return !sign
	case 4: // RMM
		return roundBits >= half
	}
	return false
}

// sfRoundPack rounds a normalized non-zero value (sig has leading 1 at bit 62,
// bit 0 holds sticky) into format f using rounding mode rm.
func sfRoundPack(sign bool, exp int, sig uint64, rm uint32, f sfFmt) (uint64, uint32) {
	var flags uint32
	bexp := exp + f.bias
	shift := uint(62 - f.sigBits)

	if bexp <= 0 {
		// Tininess-after-rounding check (RISC-V spec):
		// Check whether the magnitude rounded with unbounded exponent is still < 2^(1-bias).
		tiny := true
		if bexp == 0 {
			// Value is in [0.5, 1) * 2^(1-bias); could round up to 1.0 * 2^(1-bias) (min normal).
			mask := (uint64(1) << shift) - 1
			half := uint64(1) << (shift - 1)
			rb := sig & mask
			mant := sig >> shift
			if shouldRoundUp(sign, mant&1, rb, half, rm) && mant+1 == (uint64(2)<<f.sigBits) {
				tiny = false
			}
		}

		subShift := uint(1 - bexp)
		sigSub := shiftRightJam64(sig, subShift)
		mask := (uint64(1) << shift) - 1
		half := uint64(1) << (shift - 1)
		rb := sigSub & mask
		mant := sigSub >> shift
		if rb != 0 {
			flags |= flagNX
			if tiny {
				flags |= flagUF
			}
		}
		if shouldRoundUp(sign, mant&1, rb, half, rm) {
			mant++
		}
		var out uint64
		if mant >= (uint64(1) << f.sigBits) {
			// Rounded up into minimum normal (bexp = 1, frac = 0).
			out = uint64(1) << f.sigBits
		} else {
			out = mant
		}
		if sign {
			out |= f.signBit
		}
		return out, flags
	}

	mask := (uint64(1) << shift) - 1
	half := uint64(1) << (shift - 1)
	rb := sig & mask
	mant := sig >> shift
	if rb != 0 {
		flags |= flagNX
	}
	if shouldRoundUp(sign, mant&1, rb, half, rm) {
		mant++
		if mant == (uint64(2) << f.sigBits) {
			mant >>= 1
			bexp++
		}
	}

	if bexp >= f.maxExp {
		flags |= flagOF | flagNX
		if rm == 1 || (rm == 2 && !sign) || (rm == 3 && sign) {
			return sfPackMaxFinite(sign, f), flags
		}
		return sfPackInf(sign, f), flags
	}

	out := (uint64(bexp) << f.sigBits) | (mant & ((uint64(1) << f.sigBits) - 1))
	if sign {
		out |= f.signBit
	}
	return out, flags
}

func sfAddSub(rawA, rawB uint64, sub bool, rm uint32, f sfFmt) (uint64, uint32) {
	a := sfUnpack(rawA, f)
	b := sfUnpack(rawB, f)
	if sub && b.cls != sfQNaN && b.cls != sfSNaN {
		b.sign = !b.sign
	}

	var flags uint32
	if a.cls == sfSNaN || b.cls == sfSNaN {
		return f.canonQ, flagNV
	}
	if a.cls == sfQNaN || b.cls == sfQNaN {
		return f.canonQ, 0
	}
	if a.cls == sfInf || b.cls == sfInf {
		if a.cls == sfInf && b.cls == sfInf && a.sign != b.sign {
			return f.canonQ, flagNV
		}
		if a.cls == sfInf {
			return sfPackInf(a.sign, f), 0
		}
		return sfPackInf(b.sign, f), 0
	}
	if a.cls == sfZero && b.cls == sfZero {
		if a.sign == b.sign {
			return sfPackZero(a.sign, f), 0
		}
		return sfPackZero(rm == 2, f), 0 // +0 except RDN gives -0
	}
	if a.cls == sfZero {
		return sfRoundPack(b.sign, b.exp, b.sig, rm, f)
	}
	if b.cls == sfZero {
		return sfRoundPack(a.sign, a.exp, a.sig, rm, f)
	}

	// Order so a has larger (or equal) magnitude.
	if a.exp < b.exp || (a.exp == b.exp && a.sig < b.sig) {
		a, b = b, a
	}

	diff := uint(a.exp - b.exp)
	// Work in 128-bit (sig << 64) so subtraction retains full precision + sticky.
	bHi, bLo := shiftRightJam128(b.sig, 0, diff)

	if a.sign == b.sign {
		lo := bLo
		hi, carry := bits.Add64(a.sig, bHi, 0)
		exp := a.exp
		if carry != 0 || (hi&(1<<63)) != 0 {
			hi, lo = shiftRightJam128(hi, lo, 1)
			if carry != 0 {
				hi |= 1 << 63
				hi, lo = shiftRightJam128(hi, lo, 1)
				exp += 2
			} else {
				exp++
			}
		}
		if lo != 0 {
			hi |= 1
		}
		return sfRoundPack(a.sign, exp, hi, rm, f)
	}

	// Subtraction (a >= b in magnitude).
	lo, borrow := bits.Sub64(0, bLo, 0)
	hi, _ := bits.Sub64(a.sig, bHi, borrow)
	if hi == 0 && lo == 0 {
		return sfPackZero(rm == 2, f), flags
	}
	exp := a.exp
	if hi == 0 {
		lz := bits.LeadingZeros64(lo)
		hi = lo << uint(lz-1)
		lo = 0
		exp -= 64 + lz - 1
	} else {
		lz := bits.LeadingZeros64(hi)
		if lz > 1 {
			s := uint(lz - 1)
			hi = (hi << s) | (lo >> (64 - s))
			lo <<= s
			exp -= int(s)
		}
	}
	if lo != 0 {
		hi |= 1
	}
	return sfRoundPack(a.sign, exp, hi, rm, f)
}

func sfMul(rawA, rawB uint64, rm uint32, f sfFmt) (uint64, uint32) {
	a := sfUnpack(rawA, f)
	b := sfUnpack(rawB, f)
	sign := a.sign != b.sign

	if a.cls == sfSNaN || b.cls == sfSNaN {
		return f.canonQ, flagNV
	}
	if a.cls == sfQNaN || b.cls == sfQNaN {
		return f.canonQ, 0
	}
	if (a.cls == sfInf && b.cls == sfZero) || (a.cls == sfZero && b.cls == sfInf) {
		return f.canonQ, flagNV
	}
	if a.cls == sfInf || b.cls == sfInf {
		return sfPackInf(sign, f), 0
	}
	if a.cls == sfZero || b.cls == sfZero {
		return sfPackZero(sign, f), 0
	}

	// a.sig and b.sig both have leading 1 at bit 62.
	// Product has leading 1 at bit 124 (bit 60 of hi) or bit 125 (bit 61 of hi).
	hi, lo := bits.Mul64(a.sig, b.sig)
	exp := a.exp + b.exp
	if (hi & (1 << 61)) != 0 {
		// Leading 1 at bit 61 -> shift left by 1 to bit 62, exp++.
		hi = (hi << 1) | (lo >> 63)
		lo <<= 1
		exp++
	} else {
		// Leading 1 at bit 60 -> shift left by 2 to bit 62.
		hi = (hi << 2) | (lo >> 62)
		lo <<= 2
	}
	if lo != 0 {
		hi |= 1
	}
	return sfRoundPack(sign, exp, hi, rm, f)
}

func sfFMA(rawA, rawB, rawC uint64, negProd, negC bool, rm uint32, f sfFmt) (uint64, uint32) {
	a := sfUnpack(rawA, f)
	b := sfUnpack(rawB, f)
	c := sfUnpack(rawC, f)

	if a.cls == sfSNaN || b.cls == sfSNaN || c.cls == sfSNaN {
		return f.canonQ, flagNV
	}
	if a.cls == sfQNaN || b.cls == sfQNaN || c.cls == sfQNaN {
		// RISC-V spec: 0*Inf + qNaN still raises NV!
		if (a.cls == sfInf && b.cls == sfZero) || (a.cls == sfZero && b.cls == sfInf) {
			return f.canonQ, flagNV
		}
		return f.canonQ, 0
	}

	pSign := (a.sign != b.sign) != negProd
	cSign := c.sign != negC

	if (a.cls == sfInf && b.cls == sfZero) || (a.cls == sfZero && b.cls == sfInf) {
		return f.canonQ, flagNV
	}
	if a.cls == sfInf || b.cls == sfInf {
		if c.cls == sfInf && pSign != cSign {
			return f.canonQ, flagNV
		}
		return sfPackInf(pSign, f), 0
	}
	if c.cls == sfInf {
		return sfPackInf(cSign, f), 0
	}
	if a.cls == sfZero || b.cls == sfZero {
		if c.cls == sfZero {
			if pSign == cSign {
				return sfPackZero(pSign, f), 0
			}
			return sfPackZero(rm == 2, f), 0
		}
		return sfRoundPack(cSign, c.exp, c.sig, rm, f)
	}

	// Exact 128-bit product normalized to bit 62 of pHi.
	pHi, pLo := bits.Mul64(a.sig, b.sig)
	pExp := a.exp + b.exp
	if (pHi & (1 << 61)) != 0 {
		pHi = (pHi << 1) | (pLo >> 63)
		pLo <<= 1
		pExp++
	} else {
		pHi = (pHi << 2) | (pLo >> 62)
		pLo <<= 2
	}

	if c.cls == sfZero {
		if pLo != 0 {
			pHi |= 1
		}
		return sfRoundPack(pSign, pExp, pHi, rm, f)
	}

	// Add/sub (pSign, pExp, pHi:pLo) and (cSign, c.exp, c.sig:0).
	cHi, cLo := c.sig, uint64(0)
	cExp := c.exp

	// Order so p has larger or equal magnitude.
	if pExp < cExp || (pExp == cExp && (pHi < cHi || (pHi == cHi && pLo < cLo))) {
		pSign, cSign = cSign, pSign
		pExp, cExp = cExp, pExp
		pHi, cHi = cHi, pHi
		pLo, cLo = cLo, pLo
	}

	diff := uint(pExp - cExp)
	cHi, cLo = shiftRightJam128(cHi, cLo, diff)

	if pSign == cSign {
		lo, carry := bits.Add64(pLo, cLo, 0)
		hi, carry2 := bits.Add64(pHi, cHi, carry)
		exp := pExp
		if carry2 != 0 {
			hi, lo = shiftRightJam128(hi, lo, 2)
			hi |= 1 << 62
			exp += 2
		} else if (hi & (1 << 63)) != 0 {
			hi, lo = shiftRightJam128(hi, lo, 1)
			exp++
		}
		if lo != 0 {
			hi |= 1
		}
		return sfRoundPack(pSign, exp, hi, rm, f)
	}

	lo, borrow := bits.Sub64(pLo, cLo, 0)
	hi, _ := bits.Sub64(pHi, cHi, borrow)
	if hi == 0 && lo == 0 {
		return sfPackZero(rm == 2, f), 0
	}
	exp := pExp
	if hi == 0 {
		lz := bits.LeadingZeros64(lo)
		hi = lo << uint(lz-1)
		lo = 0
		exp -= 64 + lz - 1
	} else {
		lz := bits.LeadingZeros64(hi)
		if lz > 1 {
			s := uint(lz - 1)
			hi = (hi << s) | (lo >> (64 - s))
			lo <<= s
			exp -= int(s)
		}
	}
	if lo != 0 {
		hi |= 1
	}
	return sfRoundPack(pSign, exp, hi, rm, f)
}

func sfDiv(rawA, rawB uint64, rm uint32, f sfFmt) (uint64, uint32) {
	a := sfUnpack(rawA, f)
	b := sfUnpack(rawB, f)
	sign := a.sign != b.sign

	if a.cls == sfSNaN || b.cls == sfSNaN {
		return f.canonQ, flagNV
	}
	if a.cls == sfQNaN || b.cls == sfQNaN {
		return f.canonQ, 0
	}
	if (a.cls == sfInf && b.cls == sfInf) || (a.cls == sfZero && b.cls == sfZero) {
		return f.canonQ, flagNV
	}
	if b.cls == sfZero {
		return sfPackInf(sign, f), flagDZ
	}
	if a.cls == sfInf {
		return sfPackInf(sign, f), 0
	}
	if a.cls == sfZero || b.cls == sfInf {
		return sfPackZero(sign, f), 0
	}

	// Both sigs have leading 1 at bit 62.
	// Adjust so aSig < bSig (strictly), then Div64(aSig, 0, bSig) gives a 64-bit quotient
	// with leading 1 at bit 63 (if aSig*2 >= bSig).
	exp := a.exp - b.exp
	aSig := a.sig
	bSig := b.sig
	if aSig >= bSig {
		// Shift bSig left by 1 (now bit 63 is 1, so aSig < bSig guaranteed).
		bSig <<= 1
		// We doubled denominator, so multiply quotient by 2 -> exp++.
		// Quotient of (aSig << 64) / (bSig*2) has leading 1 at bit 63.
		q, rem := bits.Div64(aSig, 0, bSig)
		// Shift q right by 1 to normalize leading 1 to bit 62, preserving sticky.
		sticky := rem != 0 || (q&1) != 0
		sig := q >> 1
		if sticky {
			sig |= 1
		}
		return sfRoundPack(sign, exp, sig, rm, f)
	}

	// aSig < bSig and aSig >= bSig/2, so (aSig << 64) / bSig has leading 1 at bit 63.
	exp--
	q, rem := bits.Div64(aSig, 0, bSig)
	sticky := rem != 0 || (q&1) != 0
	sig := q >> 1
	if sticky {
		sig |= 1
	}
	return sfRoundPack(sign, exp, sig, rm, f)
}

func sfSqrt(rawA uint64, rm uint32, f sfFmt) (uint64, uint32) {
	a := sfUnpack(rawA, f)
	if a.cls == sfSNaN {
		return f.canonQ, flagNV
	}
	if a.cls == sfQNaN {
		return f.canonQ, 0
	}
	if a.cls == sfZero {
		return sfPackZero(a.sign, f), 0
	}
	if a.sign {
		return f.canonQ, flagNV
	}
	if a.cls == sfInf {
		return sfPackInf(false, f), 0
	}

	// Represent value = sig * 2^(exp - 62) with even exponent.
	exp := a.exp
	sig := a.sig // bit 62 is 1 -> in [2^62, 2^63)
	if (exp & 1) != 0 {
		exp--
		sig <<= 1 // bit 63 is 1 -> in [2^63, 2^64)
	}
	outExp := exp >> 1

	// Want floor(sqrt(sig << 62)) which lies in [2^62, 2^63).
	// Use math.Sqrt for 53-bit seed, then one exact Newton step + adjustment.
	// sig / 2^62 is in [1, 4), so math.Sqrt gives [1, 2).
	approx := math.Sqrt(float64(sig) * (1.0 / float64(uint64(1)<<62)))
	q := uint64(approx * float64(uint64(1)<<62))
	if q < (1 << 62) {
		q = 1 << 62
	}
	// Exact Newton refinement: q = (q + floor((sig<<62)/q)) / 2
	// Since sig << 62 has hi = sig >> 2, lo = sig << 62:
	tHi := sig >> 2
	tLo := sig << 62
	for range 2 {
		div, _ := bits.Div64(tHi, tLo, q)
		q = (q + div) >> 1
	}

	// Adjust q so q^2 <= (tHi:tLo) < (q+1)^2 exactly.
	cmp128 := func(aHi, aLo, bHi, bLo uint64) int {
		if aHi < bHi {
			return -1
		}
		if aHi > bHi {
			return 1
		}
		if aLo < bLo {
			return -1
		}
		if aLo > bLo {
			return 1
		}
		return 0
	}
	for {
		pHi, pLo := bits.Mul64(q, q)
		if cmp128(pHi, pLo, tHi, tLo) > 0 {
			q--
			continue
		}
		nHi, nLo := bits.Mul64(q+1, q+1)
		if cmp128(nHi, nLo, tHi, tLo) <= 0 {
			q++
			continue
		}
		// Exact remainder check for sticky bit.
		if pHi != tHi || pLo != tLo {
			q |= 1
		}
		break
	}

	return sfRoundPack(false, outExp, q, rm, f)
}
