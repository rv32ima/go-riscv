package wasmjit

import (
	"encoding/binary"
	"testing"

	"github.com/rv32ima/go-riscv/internal/riscv"
)

func TestCompileTightLoop(t *testing.T) {
	ram := make([]byte, 1<<20)
	// Assemble a tiny RV64I loop at RAMBase:
	//   0x00: addi x1, x1, 1      (0x00108093)
	//   0x04: addi x2, x2, -1     (0xfff10113)
	//   0x08: bne  x2, x0, -8     (0xfe011ce3)
	//   0x0c: ecall               (0x00000073)
	insns := []uint32{
		0x00108093,
		0xfff10113,
		0xfe011ce3,
		0x00000073,
	}
	for i, ins := range insns {
		binary.LittleEndian.PutUint32(ram[i*4:], ins)
	}

	res, ok := CompileRegion(ram, riscv.RAMBase, riscv.RAMBase)
	if !ok {
		t.Fatal("CompileRegion returned ok=false on valid RV64I loop")
	}
	if len(res.WasmBytes) < 32 {
		t.Fatalf("unexpectedly small wasm module: %d bytes", len(res.WasmBytes))
	}
	// Check WASM magic + version header
	if string(res.WasmBytes[:8]) != "\x00asm\x01\x00\x00\x00" {
		t.Fatalf("invalid wasm header: %x", res.WasmBytes[:8])
	}
	if res.NumInsns != 3 {
		t.Fatalf("expected 3 compiled insns (stopping before ecall), got %d", res.NumInsns)
	}
}

func TestRejectUnsupportedStart(t *testing.T) {
	ram := make([]byte, 1<<20)
	binary.LittleEndian.PutUint32(ram[0:], 0x00000073) // ecall
	if _, ok := CompileRegion(ram, riscv.RAMBase, riscv.RAMBase); ok {
		t.Fatal("expected ok=false when entry instruction is ecall")
	}
}
