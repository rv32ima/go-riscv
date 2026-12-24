# go-riscv: RV64GC Graphical Linux Emulator

Architecture & roadmap for evolving `go-riscv` from a baremetal RV32IM core into a fast, clean RV64GC emulator capable of booting a graphical Linux desktop.

## Target Machine (QEMU `virt`-compatible)

Matching the standard RISC-V `virt` platform memory map lets stock OpenSBI, mainline Linux kernels (`defconfig` / Nix `pkgsCross.riscv64`), and standard `riscv64` userspace run with zero kernel patches.

### CPU Core (`internal/riscv`)
- **ISA**: `RV64GC` = `RV64IMAFDC` + `Zicsr` + `Zifencei` (+ `Sstc` `stimecmp` for fast S-mode timer interrupts).
- **Privilege modes**: M-mode, S-mode, U-mode with trap delegation (`medeleg`/`mideleg`).
- **MMU**: `Bare`, `Sv39`, and `Sv48` page translation with split direct-mapped software TLBs (`itlb`/`rtlb`/`wtlb`) using O(1) generation-counter invalidation.
- **Performance**: flat `[32]uint64` register files, struct-field CSRs, direct opcode/funct switch, RAM fast-path on the bus, and batched timer/interrupt polling.

### Physical Memory Map (`internal/device`, `internal/machine`)
- `0x0010_0000` (4 KiB): `sifive,test` syscon (poweroff `0x5555`, reboot `0x7777`)
- `0x0200_0000` (64 KiB): CLINT (`msip`, `mtimecmp`, `mtime`)
- `0x0C00_0000` (4 MiB): PLIC (M/S external interrupt controller)
- `0x1000_0000` (256 B): NS16550A UART (serial console, PLIC IRQ 10)
- `0x1000_1000`..`0x1000_8000` (4 KiB each, PLIC IRQs 1..8): VirtIO MMIO v2 slots
  - Slot 0: `virtio-blk` (root filesystem disk image)
  - Slot 1: `virtio-input` (keyboard)
  - Slot 2: `virtio-input` (absolute tablet pointer)
- `0x8000_0000`+: RAM (default 512 MiB)
  - Reserved framebuffer region at top of RAM declared via `simple-framebuffer` in the generated Flattened Device Tree (DTB). Linux's `simpledrm` automatically exposes both `/dev/dri/card0` (DRM/KMS) and `/dev/fb0`.

## Milestones

1. **RV64GC CPU Core + `riscv-tests`**: Implement `RV64IMAFDC` + M/S/U + `Sv39`/`Sv48`, pass unit tests and official `riscv-tests`, verify interpreter throughput (target 50-150+ MIPS).
2. **SoC Peripherals + Headless Linux**: Implement CLINT, PLIC, UART 16550A, Syscon, and pure-Go DTB generator; boot OpenSBI + `riscv64` Linux kernel + busybox initramfs to an interactive serial shell.
3. **Storage, Display & Input**: Implement `virtio-blk`, `virtio-input` (keyboard + tablet), `simple-framebuffer` DTB node, and a host GUI window blitting guest framebuffer RAM at 60Hz.
4. **Graphical Linux Desktop**: Build a declarative Nix `riscv64` graphical image (Wayland `cage`/`labwc` with `WLR_RENDERER=pixman` or X11 `xf86-video-fbdev` + window manager, plus optional `softpipe`/`llvmpipe` / `virtio-gpu` experiments).
