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
  - CLINT (10 MHz wall-clock timer + software interrupts), PLIC (M/S contexts), dual NS16550A UARTs (`ttyS0` console + optional `ttyS1` host bridge), SiFive `syscon` poweroff/reboot
  - Pure-Go Flattened Device Tree (DTB v17) generator with `/chosen/rng-seed` entropy injection
  - Modern v2 VirtIO MMIO transport with `virtio-blk`, `virtio-input` (keyboard + absolute tablet), `virtio-snd` (44.1 kHz stereo S16_LE ALSA playback), `virtio-fs` (FUSE 7.31 live bidirectional DOM filesystem + `/dom/assets` lazy-loaded blobs), `virtio-net` (L2 Ethernet NIC), and custom `virtio-dom` (`DeviceID 0x444f`, Linux driver `kernel/virtio_dom.c` exposing `/dev/dom0`)
  - `simple-framebuffer` (`simpledrm` `/dev/dri/card0` + `/dev/fb0`)
- **Browser WebAssembly Target, WASM2WASM Dynamic JIT, `virtio-dom` & Tailscale Bridge** (`cmd/riscv-wasm`, `cmd/ts-net-wasm`, `internal/riscv/wasmjit`, `kernel/virtio_dom.c`):
  - Pure-Go RV64IMAC-to-WebAssembly 1.0 dynamic JIT compiler (4096-block cache, U-mode-only `FENCE.I` flush) emitting page-local WASM modules that share Go's `WebAssembly.Memory`, cache hot registers in `i64` locals, perform inline Bare/Sv39/Sv48 TLB lookups, and chain across pages via `cpu.itlb`
  - Passes all 246/246 official `riscv-tests` under the WASM2WASM JIT (~50-70 MIPS on real Linux 6.18 userspace workloads)
  - Custom `/dev/dom0` (`virtio-dom`) kernel driver with per-`open()` `client_id` multiplexing, `poll()` IRQ wakeup (<1 ms click latency, 0% idle CPU), and automatic surface/audio teardown on `close()` / `SIGKILL` — supporting NDJSON Preact VDOM trees, resizable windows, zero-copy binary 2D Canvas draw-lists (`BLIT_1BIT`, `SET_PALETTE`, `BLIT_INDEX8`, vector ops), and live guest-decoded WebAudio PCM streaming
  - Tickless `NO_HZ_IDLE` 1.7 MB `web-linux` kernel + lean 3.5 MB initramfs (`doom`, `badapple`, `wannacry`, `procmon`, `synth`, `counter`, Dropbear SSH) with on-demand lazy loading into `/dom/assets/` (`doom1.wad`, `badapple.bin`, `badapple.adpcm`)
  - Standalone opt-in Tailscale WireGuard/DERP-over-WebSocket WASM engine (`cmd/ts-net-wasm`) bridging raw L2 Ethernet frames directly into Linux `eth0` with proxy-ARP and MagicDNS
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

# Build lean browser WASM bundle (OpenSBI + 1.7 MB tickless Linux 6.18 + 3.5 MB initramfs + lazy-loaded assets)
nix build .#web-bundle -o result-web
GOOS=js GOARCH=wasm go build -trimpath -ldflags="-s -w" -o go-riscv.wasm ./cmd/riscv-wasm
(cd cmd/ts-net-wasm && GOOS=js GOARCH=wasm go build -trimpath -ldflags="-s -w" -o ts-net.wasm .)
```

To run the official `riscv-tests` ISA suite:

```bash
nix build .#riscv-tests -o result-riscv-tests
RISCV_TESTS_DIR="$PWD/result-riscv-tests/share/riscv-tests/isa" go test -v -run TestOfficialRISCVTests ./internal/riscv
```
