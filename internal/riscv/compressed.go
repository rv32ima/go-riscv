package riscv

// Instruction encoders used to expand RV64C (16-bit) instructions into standard 32-bit encodings.

func encR(opcode, rd, funct3, rs1, rs2, funct7 uint32) uint32 {
	return opcode | (rd << 7) | (funct3 << 12) | (rs1 << 15) | (rs2 << 20) | (funct7 << 25)
}

func encI(opcode, rd, funct3, rs1 uint32, imm int32) uint32 {
	return opcode | (rd << 7) | (funct3 << 12) | (rs1 << 15) | (uint32(imm&0xfff) << 20)
}

func encS(opcode, funct3, rs1, rs2 uint32, imm int32) uint32 {
	u := uint32(imm)
	return opcode | ((u & 0x1f) << 7) | (funct3 << 12) | (rs1 << 15) | (rs2 << 20) | (((u >> 5) & 0x7f) << 25)
}

func encB(opcode, funct3, rs1, rs2 uint32, imm int32) uint32 {
	u := uint32(imm)
	return opcode |
		(((u >> 11) & 1) << 7) |
		(((u >> 1) & 0xf) << 8) |
		(funct3 << 12) |
		(rs1 << 15) |
		(rs2 << 20) |
		(((u >> 5) & 0x3f) << 25) |
		(((u >> 12) & 1) << 31)
}

func encU(opcode, rd uint32, imm uint32) uint32 {
	return opcode | (rd << 7) | (imm & 0xfffff000)
}

func encJ(opcode, rd uint32, imm int32) uint32 {
	u := uint32(imm)
	return opcode |
		(rd << 7) |
		(((u >> 12) & 0xff) << 12) |
		(((u >> 11) & 1) << 20) |
		(((u >> 1) & 0x3ff) << 21) |
		(((u >> 20) & 1) << 31)
}

func sext(val uint32, bits uint) int32 {
	shift := 32 - bits
	return int32(val<<shift) >> shift
}

// expandCompressed expands an RV64C 16-bit instruction into its 32-bit equivalent.
func expandCompressed(c uint16) (uint32, bool) {
	if c == 0 {
		return 0, false
	}
	u := uint32(c)
	op := u & 3
	funct3 := (u >> 13) & 7

	switch op {
	case 0: // Quadrant 0
		rs1p := 8 + ((u >> 7) & 7)
		rdp := 8 + ((u >> 2) & 7)
		switch funct3 {
		case 0: // C.ADDI4SPN
			nzuimm := (((u >> 6) & 1) << 2) |
				(((u >> 5) & 1) << 3) |
				(((u >> 11) & 3) << 4) |
				(((u >> 7) & 0xf) << 6)
			if nzuimm == 0 {
				return 0, false
			}
			return encI(0x13, rdp, 0, 2, int32(nzuimm)), true
		case 1: // C.FLD
			uimm := (((u >> 10) & 7) << 3) | (((u >> 5) & 3) << 6)
			return encI(0x07, rdp, 3, rs1p, int32(uimm)), true
		case 2: // C.LW
			uimm := (((u >> 6) & 1) << 2) | (((u >> 10) & 7) << 3) | (((u >> 5) & 1) << 6)
			return encI(0x03, rdp, 2, rs1p, int32(uimm)), true
		case 3: // C.LD (RV64)
			uimm := (((u >> 10) & 7) << 3) | (((u >> 5) & 3) << 6)
			return encI(0x03, rdp, 3, rs1p, int32(uimm)), true
		case 5: // C.FSD
			uimm := (((u >> 10) & 7) << 3) | (((u >> 5) & 3) << 6)
			return encS(0x27, 3, rs1p, rdp, int32(uimm)), true
		case 6: // C.SW
			uimm := (((u >> 6) & 1) << 2) | (((u >> 10) & 7) << 3) | (((u >> 5) & 1) << 6)
			return encS(0x23, 2, rs1p, rdp, int32(uimm)), true
		case 7: // C.SD (RV64)
			uimm := (((u >> 10) & 7) << 3) | (((u >> 5) & 3) << 6)
			return encS(0x23, 3, rs1p, rdp, int32(uimm)), true
		default:
			return 0, false
		}

	case 1: // Quadrant 1
		rd := (u >> 7) & 0x1f
		rdp := 8 + ((u >> 7) & 7)
		rs2p := 8 + ((u >> 2) & 7)
		switch funct3 {
		case 0: // C.NOP / C.ADDI
			imm := sext((((u>>12)&1)<<5)|((u>>2)&0x1f), 6)
			return encI(0x13, rd, 0, rd, imm), true
		case 1: // C.ADDIW (RV64)
			if rd == 0 {
				return 0, false
			}
			imm := sext((((u>>12)&1)<<5)|((u>>2)&0x1f), 6)
			return encI(0x1b, rd, 0, rd, imm), true
		case 2: // C.LI
			imm := sext((((u>>12)&1)<<5)|((u>>2)&0x1f), 6)
			return encI(0x13, rd, 0, 0, imm), true
		case 3:
			if rd == 2 { // C.ADDI16SP
				nzimm := (((u >> 6) & 1) << 4) |
					(((u >> 2) & 1) << 5) |
					(((u >> 5) & 1) << 6) |
					(((u >> 3) & 3) << 7) |
					(((u >> 12) & 1) << 9)
				if nzimm == 0 {
					return 0, false
				}
				return encI(0x13, 2, 0, 2, sext(nzimm, 10)), true
			}
			// C.LUI
			nzimm := (((u >> 2) & 0x1f) << 12) | (((u >> 12) & 1) << 17)
			if nzimm == 0 {
				return 0, false
			}
			return encU(0x37, rd, uint32(sext(nzimm, 18))), true
		case 4:
			sub := (u >> 10) & 3
			shamt := (((u >> 12) & 1) << 5) | ((u >> 2) & 0x1f)
			switch sub {
			case 0: // C.SRLI
				return encI(0x13, rdp, 5, rdp, int32(shamt)), true
			case 1: // C.SRAI
				return encI(0x13, rdp, 5, rdp, int32(shamt|0x400)), true
			case 2: // C.ANDI
				imm := sext(shamt, 6)
				return encI(0x13, rdp, 7, rdp, imm), true
			case 3:
				bit12 := (u >> 12) & 1
				op2 := (u >> 5) & 3
				if bit12 == 0 {
					switch op2 {
					case 0: // C.SUB
						return encR(0x33, rdp, 0, rdp, rs2p, 0x20), true
					case 1: // C.XOR
						return encR(0x33, rdp, 4, rdp, rs2p, 0x00), true
					case 2: // C.OR
						return encR(0x33, rdp, 6, rdp, rs2p, 0x00), true
					case 3: // C.AND
						return encR(0x33, rdp, 7, rdp, rs2p, 0x00), true
					}
				} else {
					switch op2 {
					case 0: // C.SUBW (RV64)
						return encR(0x3b, rdp, 0, rdp, rs2p, 0x20), true
					case 1: // C.ADDW (RV64)
						return encR(0x3b, rdp, 0, rdp, rs2p, 0x00), true
					default:
						return 0, false
					}
				}
			}
		case 5: // C.J
			off := (((u >> 3) & 7) << 1) |
				(((u >> 11) & 1) << 4) |
				(((u >> 2) & 1) << 5) |
				(((u >> 7) & 1) << 6) |
				(((u >> 6) & 1) << 7) |
				(((u >> 9) & 3) << 8) |
				(((u >> 8) & 1) << 10) |
				(((u >> 12) & 1) << 11)
			return encJ(0x6f, 0, sext(off, 12)), true
		case 6: // C.BEQZ
			off := (((u >> 3) & 3) << 1) |
				(((u >> 10) & 3) << 3) |
				(((u >> 2) & 1) << 5) |
				(((u >> 5) & 3) << 6) |
				(((u >> 12) & 1) << 8)
			return encB(0x63, 0, rdp, 0, sext(off, 9)), true
		case 7: // C.BNEZ
			off := (((u >> 3) & 3) << 1) |
				(((u >> 10) & 3) << 3) |
				(((u >> 2) & 1) << 5) |
				(((u >> 5) & 3) << 6) |
				(((u >> 12) & 1) << 8)
			return encB(0x63, 1, rdp, 0, sext(off, 9)), true
		}

	case 2: // Quadrant 2
		rd := (u >> 7) & 0x1f
		rs2 := (u >> 2) & 0x1f
		switch funct3 {
		case 0: // C.SLLI
			shamt := (((u >> 12) & 1) << 5) | ((u >> 2) & 0x1f)
			return encI(0x13, rd, 1, rd, int32(shamt)), true
		case 1: // C.FLDSP
			uimm := (((u >> 5) & 3) << 3) | (((u >> 12) & 1) << 5) | (((u >> 2) & 7) << 6)
			return encI(0x07, rd, 3, 2, int32(uimm)), true
		case 2: // C.LWSP
			if rd == 0 {
				return 0, false
			}
			uimm := (((u >> 4) & 7) << 2) | (((u >> 12) & 1) << 5) | (((u >> 2) & 3) << 6)
			return encI(0x03, rd, 2, 2, int32(uimm)), true
		case 3: // C.LDSP (RV64)
			if rd == 0 {
				return 0, false
			}
			uimm := (((u >> 5) & 3) << 3) | (((u >> 12) & 1) << 5) | (((u >> 2) & 7) << 6)
			return encI(0x03, rd, 3, 2, int32(uimm)), true
		case 4:
			bit12 := (u >> 12) & 1
			if bit12 == 0 {
				if rs2 == 0 { // C.JR
					if rd == 0 {
						return 0, false
					}
					return encI(0x67, 0, 0, rd, 0), true
				}
				// C.MV
				return encR(0x33, rd, 0, 0, rs2, 0), true
			}
			if rd == 0 && rs2 == 0 { // C.EBREAK
				return 0x0010_0073, true
			}
			if rs2 == 0 { // C.JALR
				return encI(0x67, 1, 0, rd, 0), true
			}
			// C.ADD
			return encR(0x33, rd, 0, rd, rs2, 0), true
		case 5: // C.FSDSP
			uimm := (((u >> 10) & 7) << 3) | (((u >> 7) & 7) << 6)
			return encS(0x27, 3, 2, rs2, int32(uimm)), true
		case 6: // C.SWSP
			uimm := (((u >> 9) & 0xf) << 2) | (((u >> 7) & 3) << 6)
			return encS(0x23, 2, 2, rs2, int32(uimm)), true
		case 7: // C.SDSP (RV64)
			uimm := (((u >> 10) & 7) << 3) | (((u >> 7) & 7) << 6)
			return encS(0x23, 3, 2, rs2, int32(uimm)), true
		default:
			return 0, false
		}
	}

	return 0, false
}
