#!/usr/bin/env python3
"""Offline asset baker for pdeco.s5p (Luminol DC-S5 Direct Photo Frame plugin).

Generates `plugins/pdeco_inc/pdeco_assets.h` containing:
  1. Compact 4-bit anti-aliased Bold sans-serif ASCII glyph atlas (0x20..0x7E)
  2. Compact 4-bit anti-aliased Regular sans-serif ASCII glyph atlas (0x20..0x7E)
  3. High-resolution supersampled geometric LUMIX wordmark (4-bit alpha mask)

All runtime assets are 100% self-contained in .rodata (zero external TTF/PNG
files required on SD card) and rendered with pure-integer bilinear scaling.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

TOOLS_DIR = Path(__file__).resolve().parent
DEVKIT_ROOT = TOOLS_DIR.parent
DEFAULT_OUT = DEVKIT_ROOT / "plugins" / "pdeco_inc" / "pdeco_assets.h"

ASCII_LO = 0x20
ASCII_HI = 0x7E


def _find_font(candidates: list[str]) -> str:
    win_fonts = Path("C:/Windows/Fonts")
    linux_dirs = [
        Path("/usr/share/fonts/truetype/dejavu"),
        Path("/usr/share/fonts/truetype/liberation"),
        Path("/usr/share/fonts/truetype/noto"),
        Path("/usr/share/fonts/opentype/noto"),
    ]
    for name in candidates:
        p = win_fonts / name
        if p.is_file():
            return str(p)
        for d in linux_dirs:
            p2 = d / name
            if p2.is_file():
                return str(p2)
    raise FileNotFoundError(f"None of fonts found: {candidates}")


def _load_font(candidates: list[str], size: int, weight: int | None = None) -> ImageFont.FreeTypeFont:
    path = _find_font(candidates)
    f = ImageFont.truetype(path, size=size)
    if weight is not None:
        try:
            axes = f.get_variation_axes()
            vals = []
            for ax in axes:
                nm = ax["name"].decode("ascii", "ignore").lower()
                if "weight" in nm:
                    vals.append(weight)
                else:
                    vals.append(ax["default"])
            if vals:
                f.set_variation_by_axes(vals)
        except Exception:
            pass
    return f


def _pack_4bit(img_l: Image.Image) -> bytes:
    """Pack grayscale L image into 4-bit nibbles (2 pixels per byte, row-padded to even w)."""
    w, h = img_l.size
    px = img_l.load()
    out = bytearray()
    for y in range(h):
        for x in range(0, w, 2):
            v0 = (px[x, y] * 15 + 127) // 255
            v1 = ((px[x + 1, y] * 15 + 127) // 255) if (x + 1 < w) else 0
            out.append((v0 & 0x0F) | ((v1 & 0x0F) << 4))
    return bytes(out)


def bake_ascii_font(font: ImageFont.FreeTypeFont, line_h: int) -> tuple[list[dict], bytes, int]:
    """Bake printable ASCII 0x20..0x7E into tight 4-bit alpha glyphs."""
    ascent, descent = font.getmetrics()
    baseline = ascent
    glyphs: list[dict] = []
    blob = bytearray()

    for code in range(ASCII_LO, ASCII_HI + 1):
        ch = chr(code)
        adv = int(round(font.getlength(ch)))
        if adv < 1:
            adv = max(4, line_h // 4)
        if ch == " ":
            glyphs.append({"off": 0, "w": 0, "h": 0, "xoff": 0, "yoff": 0, "adv": adv})
            continue

        cw = max(adv + line_h, line_h * 2)
        ch_h = line_h * 2
        pad_x = line_h // 2
        pad_y = line_h // 2

        canvas = Image.new("L", (cw, ch_h), 0)
        draw = ImageDraw.Draw(canvas)
        draw.text((pad_x, pad_y), ch, fill=255, font=font)
        bbox = canvas.getbbox()
        if not bbox:
            glyphs.append({"off": 0, "w": 0, "h": 0, "xoff": 0, "yoff": 0, "adv": adv})
            continue

        x0, y0, x1, y1 = bbox
        crop = canvas.crop((x0, y0, x1, y1))
        gw, gh = crop.size
        off = len(blob)
        blob.extend(_pack_4bit(crop))
        glyphs.append({
            "off": off,
            "w": gw,
            "h": gh,
            "xoff": x0 - pad_x,
            "yoff": y0 - pad_y,
            "adv": adv,
        })

    return glyphs, bytes(blob), baseline


def render_lumix_wordmark(target_h: int = 56) -> Image.Image:
    """Render an ultra-crisp 8x supersampled geometric LUMIX wordmark.

    Constructed directly from clean extended geometric vector shapes matching
    Panasonic LUMIX's iconic wide industrial logotype proportions (L-U-M-I-X).
    """
    ss = 8
    H = target_h * ss
    stroke = int(round(H * 0.215))  # Bold industrial stem thickness
    gap = int(round(H * 0.165))     # Clean inter-letter tracking

    # Letter widths (extended geometric proportions)
    w_L = int(round(H * 0.92))
    w_U = int(round(H * 1.12))
    w_M = int(round(H * 1.38))
    w_I = int(round(H * 0.24))
    w_X = int(round(H * 1.12))

    pad = int(round(H * 0.08))
    total_w = pad * 2 + w_L + w_U + w_M + w_I + w_X + gap * 4
    total_h = H + pad * 2

    img = Image.new("L", (total_w, total_h), 0)
    d = ImageDraw.Draw(img)

    y0 = pad
    y1 = pad + H
    x = pad

    # 1. 'L': clean vertical stem + wide horizontal foot
    d.rectangle([x, y0, x + stroke, y1], fill=255)
    d.rectangle([x, y1 - stroke, x + w_L, y1], fill=255)
    x += w_L + gap

    # 2. 'U': wide geometric bowl with rounded lower outer/inner corners
    r_out = int(round(H * 0.42))
    r_in = max(stroke // 2, r_out - stroke)
    # Outer U silhouette: top rect + bottom rounded rect
    d.rounded_rectangle([x, y0 - r_out, x + w_U, y1], radius=r_out, fill=255)
    d.rectangle([x, 0, x + w_U, y0 - 1], fill=0)
    # Carve inner U cavity
    d.rounded_rectangle(
        [x + stroke, y0 - r_out, x + w_U - stroke, y1 - stroke],
        radius=r_in,
        fill=0,
    )
    x += w_U + gap

    # 3. 'M': broad bold outer stems + crisp diagonal V flush with outer top corners
    d.rectangle([x, y0, x + stroke, y1], fill=255)
    d.rectangle([x + w_M - stroke, y0, x + w_M, y1], fill=255)
    mid_x = x + w_M / 2.0
    diag_w = stroke * 0.96
    # Left diagonal bar (starts flush at outer-left stem top -> center bottom)
    d.polygon([
        (x, y0),
        (x + diag_w, y0),
        (mid_x + diag_w * 0.45, y1),
        (mid_x - diag_w * 0.45, y1),
    ], fill=255)
    # Right diagonal bar (starts flush at outer-right stem top -> center bottom)
    d.polygon([
        (x + w_M - diag_w, y0),
        (x + w_M, y0),
        (mid_x + diag_w * 0.45, y1),
        (mid_x - diag_w * 0.45, y1),
    ], fill=255)
    x += w_M + gap

    # 4. 'I': crisp vertical pillar
    d.rectangle([x, y0, x + w_I, y1], fill=255)
    x += w_I + gap

    # 5. 'X': wide balanced symmetrical diagonals with crisp horizontal top/bottom cuts
    dx_w = stroke * 1.18
    d.polygon([
        (x, y0),
        (x + dx_w, y0),
        (x + w_X, y1),
        (x + w_X - dx_w, y1),
    ], fill=255)
    d.polygon([
        (x + w_X - dx_w, y0),
        (x + w_X, y0),
        (x + dx_w, y1),
        (x, y1),
    ], fill=255)

    # Downsample with Lanczos for razor-sharp anti-aliased edges
    small_w = (total_w + ss // 2) // ss
    small_h = (total_h + ss // 2) // ss
    small = img.resize((small_w, small_h), Image.Resampling.LANCZOS)
    bbox = small.getbbox()
    if bbox:
        small = small.crop(bbox)
    return small


def _format_u8_array(name: str, data: bytes) -> str:
    lines = [f"static const uint8_t {name}[{len(data)}] = {{"]
    for i in range(0, len(data), 16):
        chunk = data[i : i + 16]
        lines.append("    " + ", ".join(f"0x{b:02X}u" for b in chunk) + ",")
    lines.append("};")
    return "\n".join(lines)


def _format_glyph_table(name: str, glyphs: list[dict]) -> str:
    lines = [f"static const PfGlyph {name}[{len(glyphs)}] = {{"]
    for i, g in enumerate(glyphs):
        ch_code = ASCII_LO + i
        ch_repr = chr(ch_code).replace("\\", "\\\\").replace("*/", "* /")
        lines.append(
            f"    {{ {g['off']:5d}u, {g['w']:2d}u, {g['h']:2d}u, "
            f"{g['xoff']:3d}, {g['yoff']:3d}, {g['adv']:2d}u }}, /* 0x{ch_code:02X} '{ch_repr}' */"
        )
    lines.append("};")
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--preview-png", type=Path, default=None)
    args = ap.parse_args()

    # Prefer modern geometric sans (Bahnschrift SemiBold/Regular -> fallback Arial / DejaVu Sans)
    f_bold = _load_font(
        ["bahnschrift.ttf", "arialbd.ttf", "LiberationSans-Bold.ttf", "DejaVuSans-Bold.ttf"],
        size=34,
        weight=600,
    )
    f_reg = _load_font(
        ["bahnschrift.ttf", "arial.ttf", "LiberationSans-Regular.ttf", "DejaVuSans.ttf"],
        size=28,
        weight=400,
    )

    g_bold, blob_bold, base_bold = bake_ascii_font(f_bold, line_h=34)
    g_reg, blob_reg, base_reg = bake_ascii_font(f_reg, line_h=28)

    logo_img = render_lumix_wordmark(target_h=52)
    logo_w, logo_h = logo_img.size
    logo_blob = _pack_4bit(logo_img)

    if args.preview_png is not None:
        prev = Image.new("RGB", (max(logo_w + 80, 720), logo_h + 150), (255, 255, 255))
        # Composite logo in dark charcoal
        l_rgb = Image.new("RGB", (logo_w, logo_h), (20, 20, 20))
        prev.paste(l_rgb, (40, 24), logo_img)
        d = ImageDraw.Draw(prev)
        d.text((40, logo_h + 44), "f/1.8  1/250s  ISO 400", fill=(24, 24, 24), font=f_bold)
        d.text((40, logo_h + 90), "DC-S5  |  PORTRA 400  2026.12.02 23:59", fill=(115, 115, 115), font=f_reg)
        args.preview_png.parent.mkdir(parents=True, exist_ok=True)
        prev.save(args.preview_png)

    header = f"""#ifndef PDECO_ASSETS_H
#define PDECO_ASSETS_H

/* Auto-generated by tools/gen_pdeco_assets.py — DO NOT EDIT MANUALLY.
 * Compact 4-bit anti-aliased ASCII font atlases (Bold + Regular) and
 * 8x-supersampled geometric LUMIX wordmark for pdeco.s5p (.rodata only).
 */

#include <stdint.h>

#define PF_ASCII_LO         0x{ASCII_LO:02X}u
#define PF_ASCII_HI         0x{ASCII_HI:02X}u
#define PF_ASCII_COUNT      {ASCII_HI - ASCII_LO + 1}u

#define PF_FONT_BOLD_H      34u
#define PF_FONT_BOLD_BASE   {base_bold}u
#define PF_FONT_REG_H       28u
#define PF_FONT_REG_BASE    {base_reg}u

#define PF_LOGO_LUMIX_W     {logo_w}u
#define PF_LOGO_LUMIX_H     {logo_h}u
#define PF_LOGO_LUMIX_ROWB  {(logo_w + 1) // 2}u

typedef struct {{
    uint16_t off;  /* Byte offset in 4-bit packed glyph blob */
    uint8_t  w;    /* Tight glyph bitmap width (px) */
    uint8_t  h;    /* Tight glyph bitmap height (px) */
    int8_t   xoff; /* Bearing X relative to pen */
    int8_t   yoff; /* Bearing Y relative to top of em box */
    uint8_t  adv;  /* Pen horizontal advance (px) */
}} PfGlyph;

{_format_glyph_table("PF_GLYPHS_BOLD", g_bold)}

{_format_u8_array("PF_BLOB_BOLD", blob_bold)}

{_format_glyph_table("PF_GLYPHS_REG", g_reg)}

{_format_u8_array("PF_BLOB_REG", blob_reg)}

{_format_u8_array("PF_LOGO_LUMIX_4BIT", logo_blob)}

#endif /* PDECO_ASSETS_H */
"""

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(header, encoding="utf-8")
    total_b = len(blob_bold) + len(blob_reg) + len(logo_blob) + (len(g_bold) + len(g_reg)) * 8
    print(
        f"[OK] Generated {args.out} "
        f"(bold={len(blob_bold)} B, reg={len(blob_reg)} B, "
        f"lumix={logo_w}x{logo_h}={len(logo_blob)} B, total~{total_b/1024:.1f} KiB)"
    )


if __name__ == "__main__":
    main()
