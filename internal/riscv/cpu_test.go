package riscv

import (
	"encoding/binary"
	"math"
	"testing"
)

func loadProgram(bus *Bus, addr uint64, insts ...uint32) {
	for i, inst := range insts {
		if !bus.Store32(addr+uint64(i*4), uint64(inst)) {
			panic("loadProgram out of bounds")
		}
	}
}

func TestRV64IAndM(t *testing.T) {
	bus := NewBus(1 << 20)
	cpu := NewCPU(bus)

	// x1 = -10, x2 = 3
	// x3 = x1 + x2 (-7)
	// x4 = x1 * x2 (-30)
	// x5 = MULH(x1, x2) (-1)
	// x6 = DIV(x1, x2) (-3)
	// x7 = REM(x1, x2) (-1)
	// x8 = DIV(x1, x0) (-1)
	// x9 = REM(x1, x0) (-10)
	// x10 = ADDIW(0x7fff_ffff, 1) -> sign-extended -0x8000_0000
	loadProgram(bus, RAMBase,
		encI(0x13, 1, 0, 0, -10),             // addi x1, x0, -10
		encI(0x13, 2, 0, 0, 3),               // addi x2, x0, 3
		encR(0x33, 3, 0, 1, 2, 0x00),         // add x3, x1, x2
		encR(0x33, 4, 0, 1, 2, 0x01),         // mul x4, x1, x2
		encR(0x33, 5, 1, 1, 2, 0x01),         // mulh x5, x1, x2
		encR(0x33, 6, 4, 1, 2, 0x01),         // div x6, x1, x2
		encR(0x33, 7, 6, 1, 2, 0x01),         // rem x7, x1, x2
		encR(0x33, 8, 4, 1, 0, 0x01),         // div x8, x1, x0
		encR(0x33, 9, 6, 1, 0, 0x01),         // rem x9, x1, x0
		encU(0x37, 10, 0x80000000),           // lui x10, 0x80000 (sign-ext 0xffff_ffff_8000_0000)
		encI(0x13, 10, 0, 10, -1),            // addi x10, x10, -1 -> 0xffff_ffff_7fff_ffff
		encI(0x1b, 11, 0, 10, 1),             // addiw x11, x10, 1 -> 0xffff_ffff_8000_0000
	)

	for range 12 {
		cpu.Step()
	}

	neg := func(v int64) uint64 { return uint64(v) }
	checks := []struct {
		reg  int
		want uint64
	}{
		{3, neg(-7)},
		{4, neg(-30)},
		{5, neg(-1)},
		{6, neg(-3)},
		{7, neg(-1)},
		{8, ^uint64(0)},
		{9, neg(-10)},
		{11, 0xffff_ffff_8000_0000},
	}
	for _, tc := range checks {
		if cpu.X[tc.reg] != tc.want {
			t.Fatalf("x%d = 0x%x, want 0x%x", tc.reg, cpu.X[tc.reg], tc.want)
		}
	}
}

func TestRV64Atomics(t *testing.T) {
	bus := NewBus(1 << 20)
	cpu := NewCPU(bus)

	dataAddr := RAMBase + 0x1000
	bus.Store64(dataAddr, 40)
	cpu.X[1] = dataAddr
	cpu.X[2] = 2
	cpu.X[3] = 99

	loadProgram(bus, RAMBase,
		encR(0x2f, 4, 3, 1, 2, 0x00),  // amoadd.d x4, x2, (x1) -> x4=40, mem=42
		encR(0x2f, 5, 3, 1, 0, 0x08),  // lr.d x5, (x1) -> x5=42
		encR(0x2f, 6, 3, 1, 3, 0x0c),  // sc.d x6, x3, (x1) -> x6=0, mem=99
		encR(0x2f, 7, 3, 1, 2, 0x0c),  // sc.d x7, x2, (x1) -> x7=1 (reservation cleared), mem=99
	)

	for range 4 {
		cpu.Step()
	}

	if cpu.X[4] != 40 || cpu.X[5] != 42 || cpu.X[6] != 0 || cpu.X[7] != 1 {
		t.Fatalf("unexpected atomic regs: x4=%d x5=%d x6=%d x7=%d", cpu.X[4], cpu.X[5], cpu.X[6], cpu.X[7])
	}
	got, _ := bus.Load64(dataAddr)
	if got != 99 {
		t.Fatalf("mem = %d, want 99", got)
	}
}

func TestRV64Compressed(t *testing.T) {
	bus := NewBus(1 << 20)
	cpu := NewCPU(bus)

	// Place compressed instructions:
	// c.li x10, 5        -> 0x4515
	// c.addi x10, 7      -> 0x051d
	// c.mv x11, x10      -> 0x85aa
	// c.add x11, x10     -> 0x95aa
	cInsts := []uint16{0x4515, 0x051d, 0x85aa, 0x95aa}
	for i, ci := range cInsts {
		bus.Store16(RAMBase+uint64(i*2), uint64(ci))
	}

	for range 4 {
		cpu.Step()
	}

	if cpu.X[10] != 12 || cpu.X[11] != 24 {
		t.Fatalf("x10=%d x11=%d, want 12, 24", cpu.X[10], cpu.X[11])
	}
	if cpu.PC != RAMBase+8 {
		t.Fatalf("pc=0x%x, want 0x%x", cpu.PC, RAMBase+8)
	}
}

func TestRV64FDAndNaNBoxing(t *testing.T) {
	bus := NewBus(1 << 20)
	cpu := NewCPU(bus)
	cpu.Mstatus |= MstatusFSInitial

	// Load float32 1.5 and 2.5 via FMV.W.X, add them, convert to int64, and test FMA.D.
	cpu.X[1] = uint64(math.Float32bits(1.5))
	cpu.X[2] = uint64(math.Float32bits(2.5))
	cpu.X[3] = math.Float64bits(3.0)
	cpu.X[4] = math.Float64bits(4.0)
	cpu.X[5] = math.Float64bits(0.5)

	loadProgram(bus, RAMBase,
		encR(0x53, 1, 0, 1, 0, 0x78),  // fmv.w.x f1, x1
		encR(0x53, 2, 0, 2, 0, 0x78),  // fmv.w.x f2, x2
		encR(0x53, 3, 0, 1, 2, 0x00),  // fadd.s f3, f1, f2 (4.0)
		encR(0x53, 10, 0, 3, 2, 0x60), // fcvt.l.s x10, f3 (4)
		encR(0x53, 4, 0, 3, 0, 0x79),  // fmv.d.x f4, x3 (3.0)
		encR(0x53, 5, 0, 4, 0, 0x79),  // fmv.d.x f5, x4 (4.0)
		encR(0x53, 6, 0, 5, 0, 0x79),  // fmv.d.x f6, x5 (0.5)
		// fmadd.d f7, f4, f5, f6 -> 3*4 + 0.5 = 12.5
		0x43 | (7 << 7) | (0 << 12) | (4 << 15) | (5 << 20) | (1 << 25) | (6 << 27),
	)

	for range 8 {
		cpu.Step()
	}

	if (cpu.F[3] >> 32) != 0xffff_ffff {
		t.Fatalf("f3 not NaN-boxed: 0x%x", cpu.F[3])
	}
	if cpu.X[10] != 4 {
		t.Fatalf("x10 = %d, want 4", cpu.X[10])
	}
	gotD := math.Float64frombits(cpu.F[7])
	if gotD != 12.5 {
		t.Fatalf("f7 = %v, want 12.5", gotD)
	}
	if (cpu.Mstatus & MstatusFS) != MstatusFSDirty {
		t.Fatalf("mstatus.FS should be Dirty after FP op")
	}
}

func TestSv39PageTableAndTLB(t *testing.T) {
	bus := NewBus(16 << 20) // 16 MiB
	cpu := NewCPU(bus)

	// Build a minimal Sv39 2 MiB megapage + 4 KiB page mapping:
	// Level 2 table at RAMBase + 0x10000
	// Level 1 table at RAMBase + 0x11000
	// Level 0 table at RAMBase + 0x12000
	// Map VA 0x0000_0000_0000_0000 -> PA RAMBase + 0x20000 (4 KiB, R|W|X|U|A|D)
	// Map VA 0x0000_0000_0000_1000 -> PA RAMBase + 0x21000 (4 KiB, R|W|U|A|D, no X)
	l2 := RAMBase + 0x10000
	l1 := RAMBase + 0x11000
	l0 := RAMBase + 0x12000
	codePA := RAMBase + 0x20000
	dataPA := RAMBase + 0x21000

	ptePtr := func(pa uint64) uint64 { return ((pa >> 12) << 10) | 1 } // V=1
	pteLeaf := func(pa uint64, flags uint64) uint64 { return ((pa >> 12) << 10) | flags | 1 }

	bus.Store64(l2+0, ptePtr(l1))
	bus.Store64(l1+0, ptePtr(l0))
	bus.Store64(l0+0, pteLeaf(codePA, 0x02|0x04|0x08|0x10|0x40|0x80)) // R|W|X|U|A|D
	bus.Store64(l0+8, pteLeaf(dataPA, 0x02|0x04|0x10|0x40|0x80))      // R|W|U|A|D (no X)

	// Store magic in dataPA
	binary.LittleEndian.PutUint64(bus.RAM[dataPA-RAMBase:], 0xCAFE_BABE_1234_5678)

	// Code at codePA (VA 0x0):
	// ld x10, 0(x1)  (x1 = 0x1000)
	// addi x10, x10, 1
	// sd x10, 8(x1)
	// ecall
	loadProgram(bus, codePA,
		encI(0x03, 10, 3, 1, 0),
		encI(0x13, 10, 0, 10, 1),
		encS(0x23, 3, 1, 10, 8),
		0x0000_0073, // ecall
	)

	// Drop into U-mode with Sv39 enabled and trap handler at RAMBase + 0x30000
	cpu.Satp = (8 << 60) | (l2 >> 12)
	cpu.Mtvec = RAMBase + 0x30000
	cpu.Priv = PrivU
	cpu.PC = 0
	cpu.X[1] = 0x1000

	for range 4 {
		cpu.Step()
	}

	if cpu.Priv != PrivM || cpu.Mcause != CauseECallU {
		t.Fatalf("expected M-mode ecall trap, got priv=%d mcause=%d", cpu.Priv, cpu.Mcause)
	}
	got, _ := bus.Load64(dataPA + 8)
	if got != 0xCAFE_BABE_1234_5679 {
		t.Fatalf("stored value = 0x%x, want 0xCAFE_BABE_1234_5679", got)
	}
}

func BenchmarkCPULoop(b *testing.B) {
	bus := NewBus(1 << 20)
	cpu := NewCPU(bus)

	// Tight loop:
	// 0: addi x1, x1, 1
	// 4: bne x1, x2, -4
	loadProgram(bus, RAMBase,
		encI(0x13, 1, 0, 1, 1),
		encB(0x63, 1, 1, 2, -4),
	)
	cpu.X[2] = math.MaxUint64

	const batch = 100_000
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		cpu.Run(batch)
	}
	b.ReportMetric(float64(b.N)*batch/b.Elapsed().Seconds()/1e6, "MIPS")
}
