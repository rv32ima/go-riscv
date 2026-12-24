#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

if [[ ! -x ./riscv ]]; then
  go build -buildvcs=false -o ./riscv ./cmd/riscv
fi

DISK="${1:-/tmp/go-riscv-desktop.ext4}"
STAMP="${DISK}.storepath"
SRC_PATH="$(readlink -f result-desktop/rootfs.ext4)"

if [[ ! -f "$DISK" ]] || [[ ! -f "$STAMP" ]] || [[ "$(cat "$STAMP")" != "$SRC_PATH" ]]; then
  rm -f "$DISK"
  cp "$SRC_PATH" "$DISK"
  chmod u+w "$DISK"
  printf '%s\n' "$SRC_PATH" > "$STAMP"
fi

exec ./riscv \
  -gui \
  -bios result-opensbi/share/opensbi/lp64/generic/firmware/fw_dynamic.bin \
  -kernel result-linux/Image \
  -disk "$DISK" \
  -cmdline "console=ttyS0 earlycon=sbi root=/dev/vda rw init=/init"
