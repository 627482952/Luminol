#!/usr/bin/env python3
"""Host-native pixel-exact preview generator for pdeco.s5p (uses the exact C renderer!).

Compiles `plugins/pdeco_inc/pdeco_render.h` with host GCC (-DS5_HOST_TEST) and runs it
directly on real DC-S5 JPEG samples converted to Panasonic Milbeaut NV16, producing
real PNG previews of every style (Modern LUMIX, Minimalist Textless Polaroid, Vertical
4:5 Polaroid Mat, Vintage 35mm Film + Dust + Stamp, Standalone Stamp, Portrait 90°).
"""

from __future__ import annotations

import argparse
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image

TOOLS_DIR = Path(__file__).resolve().parent
DEVKIT_ROOT = TOOLS_DIR.parent

HARNESS_C = r'''
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#define S5_HOST_TEST 1
#include "pdeco_inc/pdeco_render.h"

static PfStampScratch g_sc;

int main(int argc, char **argv) {
    if (argc < 11) {
        fprintf(stderr, "usage: harness in_y in_c out_y out_c w h style orient dust stamp_fmt [filter]\n");
        return 1;
    }
    const char *in_y  = argv[1];
    const char *in_c  = argv[2];
    const char *out_y = argv[3];
    const char *out_c = argv[4];
    uint32_t w = (uint32_t)atoi(argv[5]);
    uint32_t h = (uint32_t)atoi(argv[6]);
    PfConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.style       = atoi(argv[7]);
    cfg.orient      = atoi(argv[8]);
    cfg.dust        = atoi(argv[9]);
    cfg.stamp_fmt   = atoi(argv[10]);
    cfg.stamp_size  = 1;
    cfg.show_filter = 1;
    cfg.mat_shadow  = (argc >= 12) ? atoi(argv[11]) : 0;
    const char *flt = (argc >= 13) ? argv[12] : "";

    uint32_t stride = (w + 127u) & ~127u;
    uint8_t *ybuf = (uint8_t *)calloc((size_t)stride * h, 1);
    int8_t  *cbuf = (int8_t  *)calloc((size_t)stride * h, 1);
    if (!ybuf || !cbuf) return 2;

    FILE *fy = fopen(in_y, "rb");
    FILE *fc = fopen(in_c, "rb");
    if (!fy || !fc) return 3;
    for (uint32_t row = 0; row < h; ++row) {
        if (fread(ybuf + row * stride, 1, w, fy) != w) return 4;
        if (fread(cbuf + row * stride, 1, w, fc) != w) return 5;
    }
    fclose(fy);
    fclose(fc);

    PfFrame fr;
    fr.y_base   = ybuf;
    fr.c_base   = cbuf;
    fr.w        = w;
    fr.h        = h;
    fr.ys       = stride;
    fr.cs       = stride;
    fr.is_nv16  = 1u;
    fr.y_cached = 0u;
    fr.c_cached = 0u;
    fr.orient   = (uint8_t)cfg.orient;

    S5PhotoExposure exp;
    memset(&exp, 0, sizeof(exp));
    exp.valid_mask  = S5_PHOTO_EXP_VALID_AV | S5_PHOTO_EXP_VALID_TV |
                      S5_PHOTO_EXP_VALID_ISO | S5_PHOTO_EXP_VALID_FOCAL |
                      S5_PHOTO_EXP_VALID_CLOCK;
    exp.fnum_x10    = 18u;   /* f/1.8 */
    exp.shutter_num = 1u;
    exp.shutter_den = 250u;  /* 1/250s */
    exp.iso         = 400u;  /* ISO 400 */
    exp.focal_mm    = 50u;   /* 50mm */
    exp.year        = 2026u;
    exp.month       = 12u;
    exp.day         = 9u;
    exp.hour        = 10u;
    exp.min         = 45u;
    exp.sec         = 18u;
    exp.photo_style = 0x1Cu; /* L.CLASSIC NEO (verified PR #75 mapping!) */

    pf_render_full_single(&fr, &cfg, &exp, flt, 0x20261209u, &g_sc);

    fy = fopen(out_y, "wb");
    fc = fopen(out_c, "wb");
    for (uint32_t row = 0; row < h; ++row) {
        fwrite(ybuf + row * stride, 1, w, fy);
        fwrite(cbuf + row * stride, 1, w, fc);
    }
    fclose(fy);
    fclose(fc);
    free(ybuf);
    free(cbuf);
    return 0;
}
'''


def rgb_to_milbeaut_nv16(im: Image.Image) -> tuple[bytes, bytes, int, int]:
    w, h = im.size
    w &= ~1
    h &= ~1
    if (w, h) != im.size:
        im = im.crop((0, 0, w, h))
    arr = np.asarray(im.convert("RGB"), dtype=np.int32)
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    y = np.clip((77 * r + 150 * g + 29 * b + 128) >> 8, 0, 255).astype(np.uint8)
    cb_full = np.clip(((-43 * r - 85 * g + 128 * b + 128) >> 8), -128, 127)
    cr_full = np.clip(((128 * r - 107 * g - 21 * b + 128) >> 8), -128, 127)
    cb = ((cb_full[:, 0::2] + cb_full[:, 1::2]) >> 1).astype(np.int8)
    cr = ((cr_full[:, 0::2] + cr_full[:, 1::2]) >> 1).astype(np.int8)
    c_inter = np.empty((h, w), dtype=np.int8)
    c_inter[:, 0::2] = cb
    c_inter[:, 1::2] = cr
    return y.tobytes(), c_inter.tobytes(), w, h


def milbeaut_nv16_to_rgb(y_bytes: bytes, c_bytes: bytes, w: int, h: int) -> Image.Image:
    y = np.frombuffer(y_bytes, dtype=np.uint8).reshape((h, w)).astype(np.int32)
    c = np.frombuffer(c_bytes, dtype=np.int8).reshape((h, w)).astype(np.int32)
    cb = np.repeat(c[:, 0::2], 2, axis=1)
    cr = np.repeat(c[:, 1::2], 2, axis=1)
    r = np.clip(y + ((359 * cr + 128) >> 8), 0, 255).astype(np.uint8)
    g = np.clip(y - ((88 * cb + 183 * cr + 128) >> 8), 0, 255).astype(np.uint8)
    b = np.clip(y + ((454 * cb + 128) >> 8), 0, 255).astype(np.uint8)
    rgb = np.stack([r, g, b], axis=-1)
    return Image.fromarray(rgb)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", type=Path, required=True)
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--width", type=int, default=1920)
    args = ap.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    src = Image.open(args.input).convert("RGB")
    if src.width != args.width:
        nh = int(round(src.height * args.width / src.width)) & ~1
        src = src.resize((args.width & ~1, nh), Image.Resampling.LANCZOS)

    y_raw, c_raw, w, h = rgb_to_milbeaut_nv16(src)

    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        c_src = td_p / "harness.c"
        exe = td_p / "harness.exe"
        c_src.write_text(HARNESS_C, encoding="utf-8")
        subprocess.run(
            [
                "gcc", "-O2", "-Wall", "-Wextra",
                f"-I{DEVKIT_ROOT / 'sdk' / 'include'}",
                f"-I{DEVKIT_ROOT / 'plugins'}",
                str(c_src), "-o", str(exe),
            ],
            check=True,
        )

        in_y = td_p / "in.y"
        in_c = td_p / "in.c"
        in_y.write_bytes(y_raw)
        in_c.write_bytes(c_raw)

        # (filename, style, orient, dust, stamp_fmt, mat_shadow, filter_note)
        cases = [
            ("pdeco_1_modern_lumix.png",      1, 0, 0, 0, 0, "Kodak Portra 400"),
            ("pdeco_2_mat_centered.png",      2, 0, 0, 0, 0, ""),
            ("pdeco_3a_polaroid_land.png",    3, 0, 0, 0, 0, ""),
            ("pdeco_3b_polaroid_outset.png",  3, 0, 0, 0, 1, ""),
            ("pdeco_4_film_dust_stamp.png",   4, 0, 2, 2, 0, ""),
            ("pdeco_5_polaroid_port.png",     3, 1, 0, 0, 0, ""),
        ]

        thumbs: list[Image.Image] = []
        for fname, style, orient, dust, stamp_fmt, mat_shadow, flt in cases:
            out_y = td_p / "out.y"
            out_c = td_p / "out.c"
            subprocess.run(
                [
                    str(exe), str(in_y), str(in_c), str(out_y), str(out_c),
                    str(w), str(h), str(style), str(orient), str(dust), str(stamp_fmt),
                    str(mat_shadow), flt,
                ],
                check=True,
            )
            im_out = milbeaut_nv16_to_rgb(out_y.read_bytes(), out_c.read_bytes(), w, h)
            if orient == 1:
                im_rot = im_out.rotate(-90, expand=True)
                im_rot.save(args.out_dir / fname)
                print(f"[OK] Rendered {args.out_dir / fname} (EXIF 6 rotated upright {im_rot.size})")
                # Letterbox upright into landscape thumbnail tile
                tw, th = 720, 480
                pr_w = int(im_rot.width * th / im_rot.height)
                tile = Image.new("RGB", (tw, th), (24, 24, 24))
                tile.paste(im_rot.resize((pr_w, th), Image.Resampling.LANCZOS), ((tw - pr_w) // 2, 0))
                thumbs.append(tile)
            else:
                im_out.save(args.out_dir / fname)
                print(f"[OK] Rendered {args.out_dir / fname} ({w}x{h})")
                thumbs.append(im_out.resize((720, 480), Image.Resampling.LANCZOS))

        sheet = Image.new("RGB", (720 * 3 + 32, 480 * 2 + 16), (24, 24, 24))
        for idx, t in enumerate(thumbs[:6]):
            gx, gy = idx % 3, idx // 3
            sheet.paste(t, (gx * (720 + 16), gy * (480 + 16)))
        sheet_path = args.out_dir / "pdeco_contact_sheet.png"
        sheet.save(sheet_path)
        print(f"[OK] Saved 2x3 contact sheet -> {sheet_path}")


if __name__ == "__main__":
    main()
