package riscv

import (
	"debug/elf"
	"fmt"
	"io"
)

// ELFInfo holds metadata discovered while loading an ELF binary.
type ELFInfo struct {
	Entry      uint64
	ToHostAddr uint64
	HasToHost  bool
}

// LoadELF loads all PT_LOAD segments of an ELF64 RISC-V binary into bus RAM.
func LoadELF(bus *Bus, r io.ReaderAt) (ELFInfo, error) {
	f, err := elf.NewFile(r)
	if err != nil {
		return ELFInfo{}, fmt.Errorf("parse elf: %w", err)
	}
	if f.Machine != elf.EM_RISCV {
		return ELFInfo{}, fmt.Errorf("unexpected elf machine %v (want EM_RISCV)", f.Machine)
	}

	for _, prog := range f.Progs {
		if prog.Type != elf.PT_LOAD || prog.Memsz == 0 {
			continue
		}
		paddr := prog.Paddr
		if paddr == 0 {
			paddr = prog.Vaddr
		}
		dst, ok := bus.RAMSlice(paddr, prog.Memsz)
		if !ok {
			return ELFInfo{}, fmt.Errorf("segment [0x%x, 0x%x) outside RAM", paddr, paddr+prog.Memsz)
		}
		clear(dst)
		if prog.Filesz > 0 {
			if _, err := r.ReadAt(dst[:prog.Filesz], int64(prog.Off)); err != nil {
				return ELFInfo{}, fmt.Errorf("read segment at 0x%x: %w", prog.Off, err)
			}
		}
	}

	info := ELFInfo{Entry: f.Entry}
	if syms, err := f.Symbols(); err == nil {
		for _, s := range syms {
			if s.Name == "tohost" {
				info.ToHostAddr = s.Value
				info.HasToHost = true
				break
			}
		}
	}
	return info, nil
}
