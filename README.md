# go-riscv

An RV64GC (`RV64IMAFDC` + `Zicsr` + `Zifencei` + `Sstc`) RISC-V emulator written in Go that boots OpenSBI 1.8 and Linux 6.18 to an interactive graphical X11 desktop (with Bad Apple!! video + synced VirtIO ALSA audio).

## Features

- **RV64GC CPU Core** (`internal/riscv`):
  - Full `RV64I`, `M`, `A`, `F`, `D`, `C`, `Zicsr`, `Zifencei`, and `Sstc` (`stimecmp`) support
  - M/S/U privilege modes with trap delegation (`medeleg`/`mideleg`)
  - `Sv39` and `Sv48` virtual memory with split 4096-entry permission-tagged software TLBs (`O(1)` generation flush)
  - Zero-allocation exact IEEE-754 binary32/binary64 softfloat supporting all 5 RISC-V rounding modes and `fflags`
  - Passes all 246 official `riscv-tests` (`rv64ui`, `rv64um`, `rv64ua`, `rv64uf`, `rv64ud`, `rv64uc` physical + Sv39 virtual, plus `rv64mi` and `rv64si`)
  - ~123 MIPS tight-loop interpreter throughput on Apple Silicon
- **QEMU `virt`-compatible SoC** (`internal/device`, `internal/machine`):
  - CLINT (10 MHz wall-clock timer + software interrupts), PLIC (M/S contexts), NS16550A UART, SiFive `syscon` poweroff/reboot
  - Pure-Go Flattened Device Tree (DTB v17) generator
  - Modern v2 VirtIO MMIO transport with `virtio-blk`, `virtio-input` (keyboard + absolute tablet), and `virtio-snd` (44.1 kHz stereo S16_LE ALSA playback)
  - `simple-framebuffer` (`simpledrm` `/dev/dri/card0` + `/dev/fb0`)
- **Native Host Window & Audio** (`internal/display`):
  - Pure-Go Ebitengine (`purego`/Metal/CoreAudio) 60 FPS framebuffer window with keyboard, absolute pointer, and live `virtio-snd` PCM playback

## Building & Running

```bash
# Build guest artifacts declaratively via Nix
nix build .#opensbi -o result-opensbi
nix build .#linux -o result-linux
nix build .#desktop-disk -o result-desktop

# Build emulator and boot the graphical RV64GC desktop
./scripts/run-desktop.sh
```

To run the official `riscv-tests` ISA suite:

```bash
nix build .#riscv-tests -o result-riscv-tests
RISCV_TESTS_DIR="$PWD/result-riscv-tests/share/riscv-tests/isa" go test -v -run TestOfficialRISCVTests ./internal/riscv
```
