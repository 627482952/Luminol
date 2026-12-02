#!/usr/bin/env python3
"""Host visual preview & pixel-inspection tool for pdeco.s5p (pdeco_render.h).

Compiles the exact freestanding C renderer (`plugins/pdeco_inc/pdeco_render.h`)
with host gcc (-DS5_HOST_TEST), converts a real DC-S5 JPEG photo into Milbeaut
NV16 (4:2:2 signed int8_t [Cb, Cr]), runs every style + orientation through the
identical C code that runs on DC-S5 hardware, and exports PNG previews + a 2x2
contact sheet for visual QA.
"""

from __future__ import annotations

import argparse
import subprocess
import tempfile
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont

TOOLS_DIR = Path(__file__).resolve().parent
DEVKIT_ROOT = TOOLS_DIR.parent

HARNESS_C = r'''
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "pdeco_render.h"

static PfStampScratch g_sc;

int main(int argc, char **argv) {
    if (argc < 11) {
        fprintf(stderr, "usage: %s in_y in_c out_y out_c w h style orient dust stamp_fmt [polaroid_cap] [filter]\n", argv[0]);
        return 1;
    }
    const char *in_y  = argv[1];
    const char *in_c  = argv[2];
    const char *out_y = argv[3];
    const char *out_c = argv[4];
    uint32_t w = (uint32_t)atoi(argv[5]);
    uint32_t h = (uint32_t)atoi(argv[6]);
    uint32_t stride = (w + 127u) & ~127u;

    PfConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.style        = atoi(argv[7]);
    cfg.orient       = atoi(argv[8]);
    cfg.dust         = atoi(argv[9]);
    cfg.stamp_fmt    = atoi(argv[10]);
    cfg.stamp_size   = 1;
    cfg.polaroid_cap = (argc > 11) ? atoi(argv[11]) : 1;
    cfg.show_filter  = 1;
    const char *flt  = (argc > 12) ? argv[12] : "KODAK PORTRA 400";

    uint8_t *ybuf = (uint8_t *)calloc(stride, h);
    int8_t  *cbuf = (int8_t  *)calloc(stride, h);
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
    exp.day         = 2u;
    exp.hour        = 23u;
    exp.min         = 59u;
    exp.sec         = 42u;
    exp.photo_style = 0x03u; /* L.CLASSIC NEO */

    pf_render_full_single(&fr, &cfg, &exp, flt, 0x20261202u, &g_sc);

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
                "gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-DS5_HOST_TEST",
                f"-I{DEVKIT_ROOT / 'sdk' / 'include'}",
                f"-I{DEVKIT_ROOT / 'plugins' / 'pdeco_inc'}",
                str(c_src), "-o", str(exe),
            ],
            check=True,
        )
        in_y = td_p / "in.y"
        in_c = td_p / "in.c"
        in_y.write_bytes(y_raw)
        in_c.write_bytes(c_raw)

        cases = [
            ("1_modern_lumix",     1, 0, 0, 0, 0, "KODAK PORTRA 400"),
            ("2_polaroid",         2, 0, 0, 0, 1, "KODAK PORTRA 400"),
            ("3_film_dust_stamp",  3, 0, 2, 1, 0, "KODAK PORTRA 400"),
            ("4_stamp_standalone", 0, 0, 0, 1, 0, ""),
        ]

        tiles: list[tuple[str, Image.Image]] = []
        for name, style, orient, dust, sfmt, pcap, flt in cases:
            out_y = td_p / f"{name}.y"
            out_c = td_p / f"{name}.c"
            subprocess.run(
                [str(exe), str(in_y), str(in_c), str(out_y), str(out_c),
                 str(w), str(h), str(style), str(orient), str(dust), str(sfmt), str(pcap), flt],
                check=True,
            )
            im_out = milbeaut_nv16_to_rgb(out_y.read_bytes(), out_c.read_bytes(), w, h)
            out_png = args.out_dir / f"pdeco_{name}.png"
            im_out.save(out_png)
            print(f"[OK] Rendered {out_png} ({w}x{h})")
            tiles.append((name, im_out))

        # Also render a Portrait-90CW test (rotated upright after render to verify orientation!)
        out_y = td_p / "port_r.y"
        out_c = td_p / "port_r.c"
        subprocess.run(
            [str(exe), str(in_y), str(in_c), str(out_y), str(out_c),
             str(w), str(h), "1", "1", "0", "0", "0", "KODAK PORTRA 400"],
            check=True,
        )
        im_pr = milbeaut_nv16_to_rgb(out_y.read_bytes(), out_c.read_bytes(), w, h)
        im_pr_upright = im_pr.rotate(-90, expand=True)
        pr_png = args.out_dir / "pdeco_5_modern_portrait_upright.png"
        im_pr_upright.save(pr_png)
        print(f"[OK] Rendered {pr_png} (EXIF 6 rotated upright {im_pr_upright.size})")

        # Build 2x2 visual contact sheet
        tw, th = 960, int(round(960 * h / w))
        pad = 24
        sheet = Image.new("RGB", (tw * 2 + pad * 3, th * 2 + pad * 3), (28, 28, 30))
        for idx, (_, im) in enumerate(tiles):
            r = idx // 2
            c = idx % 2
            thumb = im.resize((tw, th), Image.Resampling.LANCZOS)
            sheet.paste(thumb, (pad + c * (tw + pad), pad + r * (th + pad)))
        sheet_path = args.out_dir / "pdeco_contact_sheet.png"
        sheet.save(sheet_path)
        print(f"[OK] Saved 2x2 contact sheet -> {sheet_path}")


if __name__ == "__main__":
    main()
