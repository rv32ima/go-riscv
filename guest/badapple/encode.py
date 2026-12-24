#!/usr/bin/env python3
"""Encode raw 8-bit grayscale video frames from stdin into a compact BAPP RLE stream."""

import struct
import sys


def encode_frame(data: bytes) -> bytes:
    out = bytearray()
    color = 0
    run = 0
    for b in data:
        px = 1 if b >= 128 else 0
        if px == color:
            run += 1
        else:
            emit_run(out, run)
            color = px
            run = 1
    emit_run(out, run)
    return bytes(out)


def emit_run(out: bytearray, run: int) -> None:
    while run >= 65535:
        out.append(255)
        out.extend(struct.pack("<H", 65535))
        out.append(0)  # zero-length run of opposite color to keep polarity
        run -= 65535
    if run < 255:
        out.append(run)
    else:
        out.append(255)
        out.extend(struct.pack("<H", run))


def main() -> None:
    if len(sys.argv) != 5:
        sys.exit(f"usage: {sys.argv[0]} <width> <height> <fps> <out.bin>")

    width = int(sys.argv[1])
    height = int(sys.argv[2])
    fps = int(sys.argv[3])
    out_path = sys.argv[4]
    frame_size = width * height

    frames = []
    stdin = sys.stdin.buffer
    while True:
        buf = stdin.read(frame_size)
        if len(buf) < frame_size:
            break
        frames.append(encode_frame(buf))

    with open(out_path, "wb") as f:
        f.write(struct.pack("<4sHHHHI", b"BAPP", width, height, fps, 0, len(frames)))
        for fr in frames:
            f.write(struct.pack("<I", len(fr)))
            f.write(fr)

    total_bytes = sum(4 + len(fr) for fr in frames) + 16
    print(f"encoded {len(frames)} frames ({width}x{height}@{fps}fps) -> {total_bytes / 1024:.1f} KiB", file=sys.stderr)


if __name__ == "__main__":
    main()
