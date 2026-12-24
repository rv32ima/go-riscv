#!/usr/bin/env python3
"""Encode mono s16le PCM into block-aligned 4-bit IMA-ADPCM for O(1) frame seeking.

Format ("IADP", little-endian):
  [0..4]   magic "IADP"
  [4..8]   sample_rate (u32, e.g. 22050)
  [8..12]  samples_per_block (u32, e.g. 735 for exact 30fps @ 22050 Hz)
  [12..16] num_blocks (u32)

Each block (4 + ceil((samples_per_block - 1) / 2) bytes):
  [0..2]   predictor (i16) = first decoded sample of this block
  [2]      step_index (u8, 0..88)
  [3]      reserved (0)
  [4..]    packed 4-bit IMA-ADPCM nibbles (low nibble first) for samples 1..N-1

Encoder carries predictor/step_index smoothly across consecutive blocks so
continuous playback has zero boundary clicks while seeking to any block f
is O(1) at offset 16 + f * block_bytes.
"""

import struct
import sys

INDEX_TABLE = [
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8,
]

STEP_TABLE = [
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17,
    19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
    50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
    130, 143, 157, 173, 190, 209, 230, 253, 279, 307,
    337, 371, 408, 449, 494, 544, 598, 658, 724, 796,
    876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358,
    5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899,
    15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
]


def encode_pcm(pcm: bytes, sample_rate: int, spb: int) -> bytes:
    total_samples = len(pcm) // 2
    num_blocks = (total_samples + spb - 1) // spb
    nibble_bytes = (spb - 1 + 1) // 2
    block_bytes = 4 + nibble_bytes

    samples = struct.unpack(f"<{total_samples}h", pcm[: total_samples * 2])
    out = bytearray(16 + num_blocks * block_bytes)
    struct.pack_into("<4sIII", out, 0, b"IADP", sample_rate, spb, num_blocks)

    step_index = 0
    pos = 16
    idx_tab = INDEX_TABLE
    step_tab = STEP_TABLE

    for b in range(num_blocks):
        base = b * spb
        pred = samples[base] if base < total_samples else 0
        struct.pack_into("<hBB", out, pos, pred, step_index, 0)
        pos += 4

        nibs_needed = spb - 1
        byte_val = 0
        have_low = False
        for i in range(1, spb):
            s = samples[base + i] if (base + i) < total_samples else 0
            step = step_tab[step_index]
            diff = s - pred
            nib = 0
            if diff < 0:
                nib = 8
                diff = -diff
            vpdiff = step >> 3
            if diff >= step:
                nib |= 4
                diff -= step
                vpdiff += step
            step_half = step >> 1
            if diff >= step_half:
                nib |= 2
                diff -= step_half
                vpdiff += step_half
            step_quarter = step >> 2
            if diff >= step_quarter:
                nib |= 1
                vpdiff += step_quarter

            if nib & 8:
                pred -= vpdiff
            else:
                pred += vpdiff
            if pred > 32767:
                pred = 32767
            elif pred < -32768:
                pred = -32768

            step_index += idx_tab[nib]
            if step_index < 0:
                step_index = 0
            elif step_index > 88:
                step_index = 88

            if not have_low:
                byte_val = nib
                have_low = True
            else:
                out[pos] = byte_val | (nib << 4)
                pos += 1
                have_low = False

        if have_low:
            out[pos] = byte_val
            pos += 1

    return bytes(out)


def main() -> None:
    if len(sys.argv) != 4:
        sys.exit(f"usage: {sys.argv[0]} <sample_rate> <samples_per_block> <out.adpcm>")

    sample_rate = int(sys.argv[1])
    spb = int(sys.argv[2])
    out_path = sys.argv[3]
    pcm = sys.stdin.buffer.read()
    data = encode_pcm(pcm, sample_rate, spb)
    with open(out_path, "wb") as f:
        f.write(data)
    print(
        f"encoded {len(pcm) // 2} samples @ {sample_rate}Hz ({spb}/blk) -> {len(data) / 1024:.1f} KiB",
        file=sys.stderr,
    )


if __name__ == "__main__":
    main()
