package wasmjit

import (
	"encoding/binary"
	"sort"

	"github.com/rv32ima/go-riscv/internal/riscv"
)

const (
	maxRegionBlocks = 24
	maxRegionInsns  = 128

	// Compiled WASM function parameters (all i32 so JS never allocates BigInts per call):
	pXPtr     uint32 = 0 // &cpu.X[0]
	pPCPtr    uint32 = 1 // &cpu.PC
	pRAMPtr   uint32 = 2 // &bus.RAM[0]
	pRAMSize  uint32 = 3 // uint32(len(bus.RAM))
	pRTLBPtr  uint32 = 4 // &cpu.rtlb[0]
	pWTLBPtr  uint32 = 5 // &cpu.wtlb[0]
	pEffGenLo uint32 = 6 // uint32(effGen)
	pEffGenHi uint32 = 7 // uint32(effGen >> 32)
	pBudget   uint32 = 8 // max retired instructions before yielding

	// Fixed i32 locals (count = 4, indices 9..12)
	locState uint32 = 9
	locSteps uint32 = 10
	locIdx   uint32 = 11
	locHAddr uint32 = 12

	// Fixed i64 locals (indices 13..19, followed by cached RV64 registers 20..)
	locEffGen  uint32 = 13
	locRAMSize uint32 = 14
	locNextPC  uint32 = 15
	locAddr    uint32 = 16
	locPAddr   uint32 = 17
	locTmp1    uint32 = 18
	locTmp2    uint32 = 19
	firstRegLoc uint32 = 20
)

type decInsn struct {
	off     uint32 // offset within 4 KiB page
	length  uint32 // 2 (RV64C) or 4
	raw     uint32 // expanded 32-bit instruction
	virtPC  uint64
}

type termKind uint8

const (
	termExit        termKind = iota // exit to nextPC (unsupported op, page end, etc.)
	termFallthrough                 // fallthrough to internal block fallBlk
	termJump                        // unconditional jump (JAL)
	termJALR                        // indirect jump (JALR)
	termBranch                      // conditional branch
)

type basicBlock struct {
	startOff uint32
	insns    []decInsn
	term     termKind
	termInsn decInsn // branch / jal / jalr instruction if term is jump/jalr/branch
	exitPC   uint64  // virtual PC for termExit
	fallBlk  int     // target block index for fallthrough (-1 if external)
	takenBlk int     // target block index for branch/jal taken (-1 if external)
	fallPC   uint64
	takenPC  uint64
}

// RegionResult holds a compiled WebAssembly module for a page-local RV64IMAC region.
type RegionResult struct {
	WasmBytes []byte
	NumBlocks int
	NumInsns  int
}

// CompileRegion compiles a page-local RV64IMAC code region starting at (virtPC, physPC)
// into a standalone WebAssembly 1.0 module. Returns (res, true) if at least one instruction
// at startPC could be compiled.
func CompileRegion(ram []byte, virtPC, physPC uint64) (RegionResult, bool) {
	if physPC < riscv.RAMBase {
		return RegionResult{}, false
	}
	pageBase := physPC &^ 0xfff
	pageRAMOff := pageBase - riscv.RAMBase
	if pageRAMOff+4096 > uint64(len(ram)) {
		return RegionResult{}, false
	}
	page := ram[pageRAMOff : pageRAMOff+4096]
	startOff := uint32(physPC & 0xfff)
	virtPageBase := virtPC &^ 0xfff

	blocks := discoverBlocks(page, virtPageBase, startOff)
	if len(blocks) == 0 {
		return RegionResult{}, false
	}
	// If block 0 has neither body instructions nor a supported terminator, bail out.
	if len(blocks[0].insns) == 0 && blocks[0].term == termExit {
		return RegionResult{}, false
	}

	// Collect registers read and written across all blocks so we cache only touched regs in WASM locals.
	var readMask, writeMask uint32
	totalInsns := 0
	for i := range blocks {
		b := &blocks[i]
		for _, ins := range b.insns {
			r, w := insnRegMasks(ins.raw)
			readMask |= r
			writeMask |= w
			totalInsns++
		}
		if b.term == termJump || b.term == termJALR || b.term == termBranch {
			r, w := insnRegMasks(b.termInsn.raw)
			readMask |= r
			writeMask |= w
			totalInsns++
		}
	}
	// x0 is hardwired to 0 and never cached.
	readMask &^= 1
	writeMask &^= 1
	usedMask := readMask | writeMask

	var regLoc [32]uint32
	var regOrder []uint32
	nextLoc := firstRegLoc
	for r := uint32(1); r < 32; r++ {
		if (usedMask & (1 << r)) != 0 {
			regLoc[r] = nextLoc
			regOrder = append(regOrder, r)
			nextLoc++
		}
	}

	c := &emitter{
		blocks:    blocks,
		regLoc:    regLoc,
		readMask:  readMask,
		writeMask: writeMask,
		regOrder:  regOrder,
	}
	c.emitFunction()

	localI32Count := uint32(4) // state, steps, idx, haddr
	localI64Count := uint32(7) + uint32(len(regOrder))
	params := []byte{
		ValI32, ValI32, ValI32, ValI32, ValI32, ValI32, ValI32, ValI32, ValI32,
	}
	results := []byte{ValI32}
	wasmBytes := buildSingleFuncModule(params, results, localI32Count, localI64Count, c.w.b)

	return RegionResult{
		WasmBytes: wasmBytes,
		NumBlocks: len(blocks),
		NumInsns:  totalInsns,
	}, true
}

func decodeAt(page []byte, off uint32) (raw uint32, length uint32, ok bool) {
	if off+2 > 4096 || (off&1) != 0 {
		return 0, 0, false
	}
	lo := binary.LittleEndian.Uint16(page[off:])
	if (lo & 3) != 3 {
		exp, valid := riscv.ExpandCompressed(lo)
		if !valid {
			return 0, 0, false
		}
		return exp, 2, true
	}
	if off+4 > 4096 {
		return 0, 0, false
	}
	return binary.LittleEndian.Uint32(page[off:]), 4, true
}

func isSupportedOp(inst uint32) bool {
	op := inst & 0x7f
	funct3 := (inst >> 12) & 7
	funct7 := inst >> 25

	switch op {
	case 0x37, 0x17, 0x6f: // LUI, AUIPC, JAL
		return true
	case 0x67: // JALR
		return funct3 == 0
	case 0x63: // BRANCH
		return funct3 != 2 && funct3 != 3
	case 0x03: // LOAD
		return funct3 <= 6
	case 0x23: // STORE
		return funct3 <= 3
	case 0x13: // OP-IMM
		switch funct3 {
		case 1: // SLLI
			return (inst >> 26) == 0
		case 5: // SRLI / SRAI
			top6 := inst >> 26
			return top6 == 0x00 || top6 == 0x10
		default:
			return true
		}
	case 0x1b: // OP-IMM-32
		switch funct3 {
		case 0: // ADDIW
			return true
		case 1: // SLLIW
			return funct7 == 0
		case 5: // SRLIW / SRAIW
			return funct7 == 0x00 || funct7 == 0x20
		default:
			return false
		}
	case 0x33: // OP + M
		if funct7 == 0x00 {
			return true
		}
		if funct7 == 0x20 {
			return funct3 == 0 || funct3 == 5
		}
		if funct7 == 0x01 {
			// MUL, DIV, DIVU, REM, REMU (skip MULH/MULHSU/MULHU -> interpreter)
			return funct3 == 0 || funct3 >= 4
		}
		return false
	case 0x3b: // OP-32 + M
		if funct7 == 0x00 {
			return funct3 == 0 || funct3 == 1 || funct3 == 5
		}
		if funct7 == 0x20 {
			return funct3 == 0 || funct3 == 5
		}
		if funct7 == 0x01 {
			return funct3 == 0 || funct3 >= 4
		}
		return false
	case 0x0f: // FENCE (nop in single-hart); FENCE.I must bail to flush JIT!
		return funct3 == 0
	default:
		return false
	}
}

func immI(inst uint32) int64 { return int64(int32(inst) >> 20) }

func immS(inst uint32) int64 {
	v := ((inst >> 7) & 0x1f) | (((inst >> 25) & 0x7f) << 5)
	return int64(int32(v<<20) >> 20)
}

func immB(inst uint32) int64 {
	v := (((inst >> 8) & 0xf) << 1) |
		(((inst >> 25) & 0x3f) << 5) |
		(((inst >> 7) & 1) << 11) |
		(((inst >> 31) & 1) << 12)
	return int64(int32(v<<19) >> 19)
}

func immU(inst uint32) int64 { return int64(int32(inst & 0xfffff000)) }

func immJ(inst uint32) int64 {
	v := (((inst >> 21) & 0x3ff) << 1) |
		(((inst >> 20) & 1) << 11) |
		(((inst >> 12) & 0xff) << 12) |
		(((inst >> 31) & 1) << 20)
	return int64(int32(v<<11) >> 11)
}

func discoverBlocks(page []byte, virtPageBase uint64, startOff uint32) []basicBlock {
	starts := map[uint32]bool{startOff: true}
	worklist := []uint32{startOff}
	scanned := map[uint32]bool{}
	insnBudget := maxRegionInsns

	addStart := func(off uint32) {
		if off >= 4096 || (off&1) != 0 || starts[off] || len(starts) >= maxRegionBlocks {
			return
		}
		starts[off] = true
		worklist = append(worklist, off)
	}

	for len(worklist) > 0 && insnBudget > 0 {
		off := worklist[0]
		worklist = worklist[1:]
		if scanned[off] {
			continue
		}
		scanned[off] = true

		cur := off
		for insnBudget > 0 {
			raw, length, ok := decodeAt(page, cur)
			if !ok || !isSupportedOp(raw) {
				break
			}
			insnBudget--
			op := raw & 0x7f
			next := cur + length

			switch op {
			case 0x6f: // JAL
				target := int64(cur) + immJ(raw)
				if target >= 0 && target < 4096 {
					addStart(uint32(target))
				}
				cur = 4096 // stop
			case 0x67: // JALR
				cur = 4096 // stop
			case 0x63: // BRANCH
				target := int64(cur) + immB(raw)
				if target >= 0 && target < 4096 {
					addStart(uint32(target))
				}
				if next < 4096 {
					addStart(next)
				}
				cur = 4096 // stop
			default:
				cur = next
				if cur >= 4096 || starts[cur] {
					cur = 4096
				}
			}
		}
	}

	// Build deterministic block order with startOff at index 0.
	other := make([]uint32, 0, len(starts))
	for off := range starts {
		if off != startOff {
			other = append(other, off)
		}
	}
	sort.Slice(other, func(i, j int) bool { return other[i] < other[j] })
	order := make([]uint32, 0, len(starts))
	order = append(order, startOff)
	order = append(order, other...)

	offToIdx := make(map[uint32]int, len(order))
	for idx, off := range order {
		offToIdx[off] = idx
	}

	blocks := make([]basicBlock, len(order))
	for idx, boff := range order {
		b := basicBlock{
			startOff: boff,
			fallBlk:  -1,
			takenBlk: -1,
		}
		cur := boff
		for len(b.insns) < 64 {
			if cur != boff {
				if nextIdx, exists := offToIdx[cur]; exists {
					b.term = termFallthrough
					b.fallBlk = nextIdx
					b.fallPC = virtPageBase + uint64(cur)
					break
				}
			}
			raw, length, ok := decodeAt(page, cur)
			if !ok || !isSupportedOp(raw) {
				b.term = termExit
				b.exitPC = virtPageBase + uint64(cur)
				break
			}
			di := decInsn{
				off:    cur,
				length: length,
				raw:    raw,
				virtPC: virtPageBase + uint64(cur),
			}
			op := raw & 0x7f
			next := cur + length

			switch op {
			case 0x6f: // JAL
				b.term = termJump
				b.termInsn = di
				target := int64(cur) + immJ(raw)
				b.takenPC = uint64(int64(di.virtPC) + immJ(raw))
				if target >= 0 && target < 4096 {
					if ti, ok := offToIdx[uint32(target)]; ok {
						b.takenBlk = ti
					}
				}
				cur = 4096
			case 0x67: // JALR
				b.term = termJALR
				b.termInsn = di
				cur = 4096
			case 0x63: // BRANCH
				b.term = termBranch
				b.termInsn = di
				b.fallPC = di.virtPC + uint64(length)
				b.takenPC = uint64(int64(di.virtPC) + immB(raw))
				if next < 4096 {
					if fi, ok := offToIdx[next]; ok {
						b.fallBlk = fi
					}
				}
				target := int64(cur) + immB(raw)
				if target >= 0 && target < 4096 {
					if ti, ok := offToIdx[uint32(target)]; ok {
						b.takenBlk = ti
					}
				}
				cur = 4096
			default:
				b.insns = append(b.insns, di)
				cur = next
				if cur >= 4096 {
					b.term = termExit
					b.exitPC = virtPageBase + uint64(cur)
				}
			}
			if cur >= 4096 {
				break
			}
		}
		if cur < 4096 && b.term == termExit && b.exitPC == 0 {
			b.exitPC = virtPageBase + uint64(cur)
		}
		blocks[idx] = b
	}

	return blocks
}

func insnRegMasks(inst uint32) (readMask, writeMask uint32) {
	op := inst & 0x7f
	rd := (inst >> 7) & 0x1f
	rs1 := (inst >> 15) & 0x1f
	rs2 := (inst >> 20) & 0x1f

	switch op {
	case 0x37, 0x17, 0x6f: // LUI, AUIPC, JAL
		return 0, 1 << rd
	case 0x67, 0x03, 0x13, 0x1b: // JALR, LOAD, OP-IMM, OP-IMM-32
		return 1 << rs1, 1 << rd
	case 0x63, 0x23: // BRANCH, STORE
		return (1 << rs1) | (1 << rs2), 0
	case 0x33, 0x3b: // OP, OP-32
		return (1 << rs1) | (1 << rs2), 1 << rd
	default:
		return 0, 0
	}
}

type emitter struct {
	w         buf
	blocks    []basicBlock
	regLoc    [32]uint32
	readMask  uint32
	writeMask uint32
	regOrder  []uint32
}

func (e *emitter) getReg(r uint32) {
	if r == 0 {
		e.w.i64Const(0)
		return
	}
	e.w.localGet(e.regLoc[r])
}

func (e *emitter) setReg(r uint32) {
	if r == 0 {
		e.w.op(OpDrop)
		return
	}
	e.w.localSet(e.regLoc[r])
}

func (e *emitter) emitFunction() {
	// Prologue: reconstruct 64-bit effGen and ramSize, load touched RV64 registers into locals.
	e.w.localGet(pEffGenLo)
	e.w.op(OpI64ExtendI32U)
	e.w.localGet(pEffGenHi)
	e.w.op(OpI64ExtendI32U)
	e.w.i64Const(32)
	e.w.op(OpI64Shl)
	e.w.op(OpI64Or)
	e.w.localSet(locEffGen)

	e.w.localGet(pRAMSize)
	e.w.op(OpI64ExtendI32U)
	e.w.localSet(locRAMSize)

	for _, r := range e.regOrder {
		e.w.localGet(pXPtr)
		e.w.memOp(OpI64Load, 3, r*8)
		e.w.localSet(e.regLoc[r])
	}

	n := len(e.blocks)

	// (block $exit (loop $dispatch ...))
	e.w.op(OpBlock)
	e.w.u8(BlockVoid)
	e.w.op(OpLoop)
	e.w.u8(BlockVoid)

	if n == 1 {
		e.emitBlock(0, 0, 1)
	} else {
		// Open N nested blocks $b_{n-1} ... $b_0
		for i := 0; i < n; i++ {
			e.w.op(OpBlock)
			e.w.u8(BlockVoid)
		}
		// Dispatch on $state via br_table
		e.w.localGet(locState)
		e.w.op(OpBrTable)
		e.w.uleb(uint32(n))
		for i := 0; i < n; i++ {
			e.w.uleb(uint32(i))
		}
		e.w.uleb(uint32(n - 1)) // default

		for k := 0; k < n; k++ {
			e.w.op(OpEnd) // closes $b_k; code for block k sits inside $b_{k+1}..$b_{n-1}, $dispatch, $exit
			depthDispatch := uint32(n - 1 - k)
			depthExit := uint32(n - k)
			e.emitBlock(k, depthDispatch, depthExit)
		}
	}

	e.w.op(OpEnd) // end $dispatch
	e.w.op(OpEnd) // end $exit

	// Epilogue: store modified RV64 registers, store nextPC, return retired steps.
	for _, r := range e.regOrder {
		if (e.writeMask & (1 << r)) != 0 {
			e.w.localGet(pXPtr)
			e.w.localGet(e.regLoc[r])
			e.w.memOp(OpI64Store, 3, r*8)
		}
	}
	e.w.localGet(pPCPtr)
	e.w.localGet(locNextPC)
	e.w.memOp(OpI64Store, 3, 0)
	e.w.localGet(locSteps)
}

func (e *emitter) addSteps(delta int32) {
	if delta == 0 {
		return
	}
	e.w.localGet(locSteps)
	e.w.i32Const(delta)
	e.w.op(OpI32Add)
	e.w.localSet(locSteps)
}

func (e *emitter) emitExit(pc uint64, stepsDelta int32, depthExit uint32) {
	e.addSteps(stepsDelta)
	e.w.i64Const(int64(pc))
	e.w.localSet(locNextPC)
	e.w.br(depthExit)
}

func (e *emitter) emitInternalJump(curOff uint32, targetBlk int, targetPC uint64, stepsDelta int32, depthDispatch, depthExit uint32) {
	e.addSteps(stepsDelta)
	// On backward edges (or self-loops), check budget so timer interrupts and yield always fire!
	if e.blocks[targetBlk].startOff <= curOff {
		e.w.localGet(locSteps)
		e.w.localGet(pBudget)
		e.w.op(OpI32GeS)
		e.w.op(OpIf)
		e.w.u8(BlockVoid)
		e.w.i64Const(int64(targetPC))
		e.w.localSet(locNextPC)
		e.w.br(depthExit + 1)
		e.w.op(OpEnd)
	}
	if len(e.blocks) > 1 {
		e.w.i32Const(int32(targetBlk))
		e.w.localSet(locState)
	}
	e.w.br(depthDispatch)
}

func (e *emitter) emitBlock(k int, depthDispatch, depthExit uint32) {
	b := &e.blocks[k]
	for idx, ins := range b.insns {
		e.emitInsn(ins, int32(idx), depthExit)
	}
	bodyCount := int32(len(b.insns))

	switch b.term {
	case termExit:
		e.emitExit(b.exitPC, bodyCount, depthExit)

	case termFallthrough:
		e.emitInternalJump(b.startOff, b.fallBlk, b.fallPC, bodyCount, depthDispatch, depthExit)

	case termJump: // JAL
		rd := (b.termInsn.raw >> 7) & 0x1f
		if rd != 0 {
			e.w.i64Const(int64(b.termInsn.virtPC + uint64(b.termInsn.length)))
			e.setReg(rd)
		}
		if b.takenBlk >= 0 {
			e.emitInternalJump(b.termInsn.off, b.takenBlk, b.takenPC, bodyCount+1, depthDispatch, depthExit)
		} else {
			e.emitExit(b.takenPC, bodyCount+1, depthExit)
		}

	case termJALR:
		rd := (b.termInsn.raw >> 7) & 0x1f
		rs1 := (b.termInsn.raw >> 15) & 0x1f
		imm := immI(b.termInsn.raw)
		e.getReg(rs1)
		if imm != 0 {
			e.w.i64Const(imm)
			e.w.op(OpI64Add)
		}
		e.w.i64Const(-2)
		e.w.op(OpI64And)
		e.w.localSet(locNextPC)
		if rd != 0 {
			e.w.i64Const(int64(b.termInsn.virtPC + uint64(b.termInsn.length)))
			e.setReg(rd)
		}
		e.addSteps(bodyCount + 1)
		e.w.br(depthExit)

	case termBranch:
		funct3 := (b.termInsn.raw >> 12) & 7
		rs1 := (b.termInsn.raw >> 15) & 0x1f
		rs2 := (b.termInsn.raw >> 20) & 0x1f
		e.getReg(rs1)
		e.getReg(rs2)
		switch funct3 {
		case 0:
			e.w.op(OpI64Eq)
		case 1:
			e.w.op(OpI64Ne)
		case 4:
			e.w.op(OpI64LtS)
		case 5:
			e.w.op(OpI64GeS)
		case 6:
			e.w.op(OpI64LtU)
		case 7:
			e.w.op(OpI64GeU)
		}
		e.w.op(OpIf)
		e.w.u8(BlockVoid)
		if b.takenBlk >= 0 {
			e.emitInternalJump(b.termInsn.off, b.takenBlk, b.takenPC, bodyCount+1, depthDispatch+1, depthExit+1)
		} else {
			e.emitExit(b.takenPC, bodyCount+1, depthExit+1)
		}
		e.w.op(OpEnd)
		// Not taken:
		if b.fallBlk >= 0 {
			e.emitInternalJump(b.termInsn.off, b.fallBlk, b.fallPC, bodyCount+1, depthDispatch, depthExit)
		} else {
			e.emitExit(b.fallPC, bodyCount+1, depthExit)
		}
	}
}

// emitAddrTranslate translates locAddr -> locHAddr (host pointer inside env.mem).
// On page-crossing unaligned access, TLB miss, or non-RAM (MMIO) address, bails out
// to the Go interpreter at insnPC with retiredSoFar instructions accounted for.
func (e *emitter) emitAddrTranslate(isStore bool, size uint32, insnPC uint64, retiredSoFar int32, depthExit uint32) {
	bail := func(extra uint32) {
		e.addSteps(retiredSoFar)
		e.w.i64Const(int64(insnPC))
		e.w.localSet(locNextPC)
		e.w.br(depthExit + extra)
	}

	// Page-crossing check for multi-byte accesses
	if size > 1 {
		e.w.localGet(locAddr)
		e.w.i64Const(0xfff)
		e.w.op(OpI64And)
		e.w.i64Const(int64(4096 - size))
		e.w.op(OpI64GtU)
		e.w.op(OpIf)
		e.w.u8(BlockVoid)
		bail(1)
		e.w.op(OpEnd)
	}

	// Bare / M-mode vs Sv39/Sv48 TLB lookup
	e.w.localGet(locEffGen)
	e.w.op(OpI64Eqz)
	e.w.op(OpIf)
	e.w.u8(BlockVoid)
	// Bare mode: paddr = vaddr
	e.w.localGet(locAddr)
	e.w.localSet(locPAddr)
	e.w.op(OpElse)
	// TLB lookup:
	//   vpn = addr >> 12 (stored in locTmp1)
	//   idx = tlbPtr + ((i32(vpn) & 4095) * 24)
	e.w.localGet(locAddr)
	e.w.i64Const(12)
	e.w.op(OpI64ShrU)
	e.w.localTee(locTmp1)
	e.w.op(OpI32WrapI64)
	e.w.i32Const(riscv.TLBSize - 1)
	e.w.op(OpI32And)
	e.w.i32Const(riscv.TLBEntryBytes)
	e.w.op(OpI32Mul)
	if isStore {
		e.w.localGet(pWTLBPtr)
	} else {
		e.w.localGet(pRTLBPtr)
	}
	e.w.op(OpI32Add)
	e.w.localTee(locIdx)

	// Check entry.gen == effGen && entry.vpn == vpn
	e.w.memOp(OpI64Load, 3, 16)
	e.w.localGet(locEffGen)
	e.w.op(OpI64Ne)
	e.w.localGet(locIdx)
	e.w.memOp(OpI64Load, 3, 0)
	e.w.localGet(locTmp1)
	e.w.op(OpI64Ne)
	e.w.op(OpI32Or)
	e.w.op(OpIf)
	e.w.u8(BlockVoid)
	bail(2) // inside outer if-else (1) + miss if (2)
	e.w.op(OpEnd)

	// TLB HIT: paddr = entry.pfn | (addr & 0xfff)
	e.w.localGet(locIdx)
	e.w.memOp(OpI64Load, 3, 8)
	e.w.localGet(locAddr)
	e.w.i64Const(0xfff)
	e.w.op(OpI64And)
	e.w.op(OpI64Or)
	e.w.localSet(locPAddr)
	e.w.op(OpEnd)

	// RAM bounds check: off = paddr - RAMBase; if off > ramSize - size -> bail (MMIO/fault)
	e.w.localGet(locPAddr)
	e.w.i64Const(int64(riscv.RAMBase))
	e.w.op(OpI64Sub)
	e.w.localTee(locTmp2)
	e.w.localGet(locRAMSize)
	e.w.i64Const(int64(size))
	e.w.op(OpI64Sub)
	e.w.op(OpI64GtU)
	e.w.op(OpIf)
	e.w.u8(BlockVoid)
	bail(1)
	e.w.op(OpEnd)

	// Host pointer: locHAddr = pRAMPtr + i32(off)
	e.w.localGet(pRAMPtr)
	e.w.localGet(locTmp2)
	e.w.op(OpI32WrapI64)
	e.w.op(OpI32Add)
	e.w.localSet(locHAddr)
}

func (e *emitter) emitInsn(ins decInsn, retiredSoFar int32, depthExit uint32) {
	inst := ins.raw
	op := inst & 0x7f
	rd := (inst >> 7) & 0x1f
	funct3 := (inst >> 12) & 7
	rs1 := (inst >> 15) & 0x1f
	rs2 := (inst >> 20) & 0x1f
	funct7 := inst >> 25

	switch op {
	case 0x37: // LUI
		if rd != 0 {
			e.w.i64Const(immU(inst))
			e.setReg(rd)
		}

	case 0x17: // AUIPC
		if rd != 0 {
			e.w.i64Const(int64(ins.virtPC) + immU(inst))
			e.setReg(rd)
		}

	case 0x0f: // FENCE (nop)

	case 0x03: // LOAD
		e.getReg(rs1)
		if imm := immI(inst); imm != 0 {
			e.w.i64Const(imm)
			e.w.op(OpI64Add)
		}
		e.w.localSet(locAddr)

		var size uint32
		var loadOp byte
		switch funct3 {
		case 0:
			size, loadOp = 1, OpI64Load8S
		case 1:
			size, loadOp = 2, OpI64Load16S
		case 2:
			size, loadOp = 4, OpI64Load32S
		case 3:
			size, loadOp = 8, OpI64Load
		case 4:
			size, loadOp = 1, OpI64Load8U
		case 5:
			size, loadOp = 2, OpI64Load16U
		case 6:
			size, loadOp = 4, OpI64Load32U
		}
		e.emitAddrTranslate(false, size, ins.virtPC, retiredSoFar, depthExit)
		e.w.localGet(locHAddr)
		e.w.memOp(loadOp, 0, 0) // align=0 safe for any unaligned intra-page access
		e.setReg(rd)

	case 0x23: // STORE
		e.getReg(rs1)
		if imm := immS(inst); imm != 0 {
			e.w.i64Const(imm)
			e.w.op(OpI64Add)
		}
		e.w.localSet(locAddr)

		var size uint32
		var storeOp byte
		switch funct3 {
		case 0:
			size, storeOp = 1, OpI64Store8
		case 1:
			size, storeOp = 2, OpI64Store16
		case 2:
			size, storeOp = 4, OpI64Store32
		case 3:
			size, storeOp = 8, OpI64Store
		}
		e.emitAddrTranslate(true, size, ins.virtPC, retiredSoFar, depthExit)
		e.w.localGet(locHAddr)
		e.getReg(rs2)
		e.w.memOp(storeOp, 0, 0)

	case 0x13: // OP-IMM
		if rd == 0 {
			return
		}
		imm := immI(inst)
		switch funct3 {
		case 0: // ADDI
			e.getReg(rs1)
			if imm != 0 {
				e.w.i64Const(imm)
				e.w.op(OpI64Add)
			}
		case 2: // SLTI
			e.getReg(rs1)
			e.w.i64Const(imm)
			e.w.op(OpI64LtS)
			e.w.op(OpI64ExtendI32U)
		case 3: // SLTIU
			e.getReg(rs1)
			e.w.i64Const(imm)
			e.w.op(OpI64LtU)
			e.w.op(OpI64ExtendI32U)
		case 4: // XORI
			e.getReg(rs1)
			e.w.i64Const(imm)
			e.w.op(OpI64Xor)
		case 6: // ORI
			e.getReg(rs1)
			e.w.i64Const(imm)
			e.w.op(OpI64Or)
		case 7: // ANDI
			e.getReg(rs1)
			e.w.i64Const(imm)
			e.w.op(OpI64And)
		case 1: // SLLI
			sh := int64((inst >> 20) & 0x3f)
			e.getReg(rs1)
			e.w.i64Const(sh)
			e.w.op(OpI64Shl)
		case 5: // SRLI / SRAI
			sh := int64((inst >> 20) & 0x3f)
			e.getReg(rs1)
			e.w.i64Const(sh)
			if (inst & (1 << 30)) != 0 {
				e.w.op(OpI64ShrS)
			} else {
				e.w.op(OpI64ShrU)
			}
		}
		e.setReg(rd)

	case 0x1b: // OP-IMM-32
		if rd == 0 {
			return
		}
		switch funct3 {
		case 0: // ADDIW
			e.getReg(rs1)
			e.w.op(OpI32WrapI64)
			if imm := int32(immI(inst)); imm != 0 {
				e.w.i32Const(imm)
				e.w.op(OpI32Add)
			}
		case 1: // SLLIW
			sh := int32((inst >> 20) & 0x1f)
			e.getReg(rs1)
			e.w.op(OpI32WrapI64)
			e.w.i32Const(sh)
			e.w.op(OpI32Shl)
		case 5: // SRLIW / SRAIW
			sh := int32((inst >> 20) & 0x1f)
			e.getReg(rs1)
			e.w.op(OpI32WrapI64)
			e.w.i32Const(sh)
			if funct7 == 0x20 {
				e.w.op(OpI32ShrS)
			} else {
				e.w.op(OpI32ShrU)
			}
		}
		e.w.op(OpI64ExtendI32S)
		e.setReg(rd)

	case 0x33: // OP + M (64-bit)
		if rd == 0 {
			return
		}
		if funct7 == 0x01 {
			e.emitMulDiv64(funct3, rs1, rs2)
			e.setReg(rd)
			return
		}
		e.getReg(rs1)
		e.getReg(rs2)
		switch funct3 {
		case 0:
			if funct7 == 0x20 {
				e.w.op(OpI64Sub)
			} else {
				e.w.op(OpI64Add)
			}
		case 1:
			e.w.op(OpI64Shl)
		case 2:
			e.w.op(OpI64LtS)
			e.w.op(OpI64ExtendI32U)
		case 3:
			e.w.op(OpI64LtU)
			e.w.op(OpI64ExtendI32U)
		case 4:
			e.w.op(OpI64Xor)
		case 5:
			if funct7 == 0x20 {
				e.w.op(OpI64ShrS)
			} else {
				e.w.op(OpI64ShrU)
			}
		case 6:
			e.w.op(OpI64Or)
		case 7:
			e.w.op(OpI64And)
		}
		e.setReg(rd)

	case 0x3b: // OP-32 + M (32-bit, sign-extended to 64-bit)
		if rd == 0 {
			return
		}
		if funct7 == 0x01 {
			e.emitMulDiv32(funct3, rs1, rs2)
			e.w.op(OpI64ExtendI32S)
			e.setReg(rd)
			return
		}
		e.getReg(rs1)
		e.w.op(OpI32WrapI64)
		e.getReg(rs2)
		e.w.op(OpI32WrapI64)
		switch funct3 {
		case 0:
			if funct7 == 0x20 {
				e.w.op(OpI32Sub)
			} else {
				e.w.op(OpI32Add)
			}
		case 1:
			e.w.op(OpI32Shl)
		case 5:
			if funct7 == 0x20 {
				e.w.op(OpI32ShrS)
			} else {
				e.w.op(OpI32ShrU)
			}
		}
		e.w.op(OpI64ExtendI32S)
		e.setReg(rd)
	}
}

func (e *emitter) emitMulDiv64(funct3, rs1, rs2 uint32) {
	switch funct3 {
	case 0: // MUL
		e.getReg(rs1)
		e.getReg(rs2)
		e.w.op(OpI64Mul)
	case 4: // DIV (signed: div-by-0 -> -1, INT64_MIN/-1 -> INT64_MIN)
		e.getReg(rs1)
		e.w.localSet(locTmp1)
		e.getReg(rs2)
		e.w.localTee(locTmp2)
		e.w.op(OpI64Eqz)
		e.w.op(OpIf)
		e.w.u8(BlockI64)
		e.w.i64Const(-1)
		e.w.op(OpElse)
		e.w.localGet(locTmp1)
		e.w.i64Const(-1 << 63)
		e.w.op(OpI64Eq)
		e.w.localGet(locTmp2)
		e.w.i64Const(-1)
		e.w.op(OpI64Eq)
		e.w.op(OpI32And)
		e.w.op(OpIf)
		e.w.u8(BlockI64)
		e.w.i64Const(-1 << 63)
		e.w.op(OpElse)
		e.w.localGet(locTmp1)
		e.w.localGet(locTmp2)
		e.w.op(OpI64DivS)
		e.w.op(OpEnd)
		e.w.op(OpEnd)
	case 5: // DIVU (unsigned: div-by-0 -> -1)
		e.getReg(rs1)
		e.w.localSet(locTmp1)
		e.getReg(rs2)
		e.w.localTee(locTmp2)
		e.w.op(OpI64Eqz)
		e.w.op(OpIf)
		e.w.u8(BlockI64)
		e.w.i64Const(-1)
		e.w.op(OpElse)
		e.w.localGet(locTmp1)
		e.w.localGet(locTmp2)
		e.w.op(OpI64DivU)
		e.w.op(OpEnd)
	case 6: // REM (signed: div-by-0 -> rs1, INT64_MIN/-1 -> 0)
		e.getReg(rs1)
		e.w.localSet(locTmp1)
		e.getReg(rs2)
		e.w.localTee(locTmp2)
		e.w.op(OpI64Eqz)
		e.w.op(OpIf)
		e.w.u8(BlockI64)
		e.w.localGet(locTmp1)
		e.w.op(OpElse)
		e.w.localGet(locTmp1)
		e.w.i64Const(-1 << 63)
		e.w.op(OpI64Eq)
		e.w.localGet(locTmp2)
		e.w.i64Const(-1)
		e.w.op(OpI64Eq)
		e.w.op(OpI32And)
		e.w.op(OpIf)
		e.w.u8(BlockI64)
		e.w.i64Const(0)
		e.w.op(OpElse)
		e.w.localGet(locTmp1)
		e.w.localGet(locTmp2)
		e.w.op(OpI64RemS)
		e.w.op(OpEnd)
		e.w.op(OpEnd)
	case 7: // REMU (unsigned: div-by-0 -> rs1)
		e.getReg(rs1)
		e.w.localSet(locTmp1)
		e.getReg(rs2)
		e.w.localTee(locTmp2)
		e.w.op(OpI64Eqz)
		e.w.op(OpIf)
		e.w.u8(BlockI64)
		e.w.localGet(locTmp1)
		e.w.op(OpElse)
		e.w.localGet(locTmp1)
		e.w.localGet(locTmp2)
		e.w.op(OpI64RemU)
		e.w.op(OpEnd)
	}
}

func (e *emitter) emitMulDiv32(funct3, rs1, rs2 uint32) {
	switch funct3 {
	case 0: // MULW
		e.getReg(rs1)
		e.w.op(OpI32WrapI64)
		e.getReg(rs2)
		e.w.op(OpI32WrapI64)
		e.w.op(OpI32Mul)
	case 4: // DIVW
		e.getReg(rs1)
		e.w.op(OpI32WrapI64)
		e.w.localSet(locIdx)
		e.getReg(rs2)
		e.w.op(OpI32WrapI64)
		e.w.localTee(locHAddr)
		e.w.op(OpI32Eqz)
		e.w.op(OpIf)
		e.w.u8(BlockI32)
		e.w.i32Const(-1)
		e.w.op(OpElse)
		e.w.localGet(locIdx)
		e.w.i32Const(-1 << 31)
		e.w.op(OpI32Eq)
		e.w.localGet(locHAddr)
		e.w.i32Const(-1)
		e.w.op(OpI32Eq)
		e.w.op(OpI32And)
		e.w.op(OpIf)
		e.w.u8(BlockI32)
		e.w.i32Const(-1 << 31)
		e.w.op(OpElse)
		e.w.localGet(locIdx)
		e.w.localGet(locHAddr)
		e.w.op(OpI32DivS)
		e.w.op(OpEnd)
		e.w.op(OpEnd)
	case 5: // DIVUW
		e.getReg(rs1)
		e.w.op(OpI32WrapI64)
		e.w.localSet(locIdx)
		e.getReg(rs2)
		e.w.op(OpI32WrapI64)
		e.w.localTee(locHAddr)
		e.w.op(OpI32Eqz)
		e.w.op(OpIf)
		e.w.u8(BlockI32)
		e.w.i32Const(-1)
		e.w.op(OpElse)
		e.w.localGet(locIdx)
		e.w.localGet(locHAddr)
		e.w.op(OpI32DivU)
		e.w.op(OpEnd)
	case 6: // REMW
		e.getReg(rs1)
		e.w.op(OpI32WrapI64)
		e.w.localSet(locIdx)
		e.getReg(rs2)
		e.w.op(OpI32WrapI64)
		e.w.localTee(locHAddr)
		e.w.op(OpI32Eqz)
		e.w.op(OpIf)
		e.w.u8(BlockI32)
		e.w.localGet(locIdx)
		e.w.op(OpElse)
		e.w.localGet(locIdx)
		e.w.i32Const(-1 << 31)
		e.w.op(OpI32Eq)
		e.w.localGet(locHAddr)
		e.w.i32Const(-1)
		e.w.op(OpI32Eq)
		e.w.op(OpI32And)
		e.w.op(OpIf)
		e.w.u8(BlockI32)
		e.w.i32Const(0)
		e.w.op(OpElse)
		e.w.localGet(locIdx)
		e.w.localGet(locHAddr)
		e.w.op(OpI32RemS)
		e.w.op(OpEnd)
		e.w.op(OpEnd)
	case 7: // REMUW
		e.getReg(rs1)
		e.w.op(OpI32WrapI64)
		e.w.localSet(locIdx)
		e.getReg(rs2)
		e.w.op(OpI32WrapI64)
		e.w.localTee(locHAddr)
		e.w.op(OpI32Eqz)
		e.w.op(OpIf)
		e.w.u8(BlockI32)
		e.w.localGet(locIdx)
		e.w.op(OpElse)
		e.w.localGet(locIdx)
		e.w.localGet(locHAddr)
		e.w.op(OpI32RemU)
		e.w.op(OpEnd)
	}
}
