package riscv

import (
	"os"
	"path/filepath"
	"sort"
	"strings"
	"testing"
)

// TestOfficialRISCVTests runs compiled riscv-tests ISA ELF binaries when
// RISCV_TESTS_DIR points to share/riscv-tests/isa (e.g. from the Nix devShell).
func TestOfficialRISCVTests(t *testing.T) {
	dir := os.Getenv("RISCV_TESTS_DIR")
	if dir == "" {
		t.Skip("set RISCV_TESTS_DIR to run official riscv-tests ISA binaries")
	}

	entries, err := os.ReadDir(dir)
	if err != nil {
		t.Fatalf("read RISCV_TESTS_DIR: %v", err)
	}

	prefixes := []string{
		"rv64ui-p-", "rv64ui-v-",
		"rv64um-p-", "rv64um-v-",
		"rv64ua-p-", "rv64ua-v-",
		"rv64uf-p-", "rv64uf-v-",
		"rv64ud-p-", "rv64ud-v-",
		"rv64uc-p-", "rv64uc-v-",
		"rv64mi-p-",
		"rv64si-p-",
	}

	var files []string
	for _, e := range entries {
		name := e.Name()
		if e.IsDir() || strings.HasSuffix(name, ".dump") || strings.HasSuffix(name, ".d") {
			continue
		}
		for _, p := range prefixes {
			if strings.HasPrefix(name, p) {
				files = append(files, name)
				break
			}
		}
	}
	sort.Strings(files)
	if len(files) == 0 {
		t.Fatalf("no matching rv64* test binaries found in %s", dir)
	}

	for _, name := range files {
		t.Run(name, func(t *testing.T) {
			runRISCVTestELF(t, filepath.Join(dir, name))
		})
	}
}

func runRISCVTestELF(t *testing.T, path string) {
	t.Helper()

	f, err := os.Open(path)
	if err != nil {
		t.Fatalf("open: %v", err)
	}
	defer f.Close()

	bus := NewBus(64 << 20)
	info, err := LoadELF(bus, f)
	if err != nil {
		t.Fatalf("load elf: %v", err)
	}
	if !info.HasToHost {
		t.Fatalf("elf missing tohost symbol")
	}

	cpu := NewCPU(bus)
	cpu.PC = info.Entry

	const maxSteps = 5_000_000
	var total int
	for total < maxSteps {
		n, res := cpu.Run(1024)
		total += n

		v, ok := bus.Load64(info.ToHostAddr)
		if ok && v != 0 {
			if v == 1 {
				return // PASS
			}
			if (v & 1) != 0 {
				t.Fatalf("FAILED test case %d (tohost=0x%x) at pc=0x%x after %d steps", v>>1, v, cpu.PC, total)
			}
			// HTIF syscall device (dev=0, cmd=0)
			if (v >> 48) == 0 {
				magicAddr := v & ((1 << 48) - 1)
				which, _ := bus.Load64(magicAddr)
				arg0, _ := bus.Load64(magicAddr + 8)
				if which == 93 { // SYS_exit
					if arg0 == 0 {
						return
					}
					t.Fatalf("FAILED exit(%d) at pc=0x%x", arg0, cpu.PC)
				}
				// Acknowledge other HTIF syscalls (e.g. SYS_write)
				bus.Store64(info.ToHostAddr, 0)
				bus.Store64(info.ToHostAddr+0x40, 1) // fromhost
			}
		}

		if res == StepWFI {
			t.Fatalf("stuck in WFI at pc=0x%x after %d steps", cpu.PC, total)
		}
	}

	t.Fatalf("timed out after %d steps at pc=0x%x mcause=0x%x scause=0x%x priv=%d",
		total, cpu.PC, cpu.Mcause, cpu.Scause, cpu.Priv)
}
