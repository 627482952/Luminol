#!/usr/bin/env python3
"""Convert any JPG/PNG/WebP image into a DC-S5 Luminol S5BG menu wallpaper.

Outputs a 16-byte S5BG header + bottom-up premultiplied RGBA8888 pixel stream
ready for zero-copy OpenVG VG_sRGBA_8888_PRE rendering from the 1.42 MiB
07_postboot3 tail cave (0x07D7C000..0x07EE6FFF).

Default resolution: 720x480 (1,382,400 B = 1.32 MiB, exact 3:2 match for 960x640).

Usage:
  python3 tools/make_bg.py photo.jpg 01.S5B
  python3 tools/make_bg.py photo.jpg 01.S5B --size 480x320
"""

from __future__ import annotations

import argparse
import struct
from pathlib import Path
from PIL import Image, ImageOps

S5_BG_MAGIC = 0x47423553  # "S5BG"
S5_BG_FMT_RGBA8888_PRE = 1
MAX_POOL_BYTES = 0x0016B000  # 1,486,848 B (1.42 MiB)


def main() -> None:
    ap = argparse.ArgumentParser(description="Convert image to Luminol menu_bg.s5p S5BG wallpaper")
    ap.add_argument("src", type=Path, help="Input image (.jpg/.png/.webp)")
    ap.add_argument("dst", type=Path, help="Output .S5B file (e.g. 01.S5B)")
    ap.add_argument("--size", default="720x480", help="Target WxH (default: 720x480; max 1.42 MiB RGBA)")
    args = ap.parse_args()

    w_s, h_s = args.size.lower().split("x")
    w, h = int(w_s), int(h_s)
    px_bytes = w * h * 4
    if w < 32 or w > 960 or h < 32 or h > 640 or (w % 16) != 0 or (h % 8) != 0 or px_bytes > MAX_POOL_BYTES:
        raise SystemExit(
            f"Invalid size {w}x{h} (must be W%16==0, H%8==0, 32..960 x 32..640, <= {MAX_POOL_BYTES:,} B)"
        )

    img = Image.open(args.src).convert("RGBA")
    img = ImageOps.fit(img, (w, h), method=Image.Resampling.LANCZOS)
    # OpenVG bottom-up row order; DMP fmt 0xC2 (VG_sABGR_8888_PRE) in little-endian memory is [R, G, B, A]
    img = img.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    rgba = img.tobytes()
    out = bytearray(px_bytes)
    for i in range(0, px_bytes, 4):
        r, g, b, a = rgba[i], rgba[i + 1], rgba[i + 2], rgba[i + 3]
        if a < 255:
            r = (r * a + 127) // 255
            g = (g * a + 127) // 255
            b = (b * a + 127) // 255
        out[i + 0] = r
        out[i + 1] = g
        out[i + 2] = b
        out[i + 3] = a

    hdr = struct.pack("<IHHII", S5_BG_MAGIC, w, h, S5_BG_FMT_RGBA8888_PRE, 0)
    args.dst.write_bytes(hdr + bytes(out))
    print(f"[OK] Generated {args.dst} ({w}x{h}, {len(hdr) + len(out):,} B -> 1.42 MiB PB3 cave)")


if __name__ == "__main__":
    main()
