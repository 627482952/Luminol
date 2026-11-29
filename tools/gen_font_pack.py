#!/usr/bin/env python3
"""Generate built-in 3,755+ Chinese + ASCII 2-bit anti-aliased OpenVG font pack.

Architecture:
  - Style 0 (27px, wght=450 Source Han Sans SC / Noto Sans SC):
      Full GB2312 Level-1 Hanzi (3,755 common Chinese characters) + printable ASCII
      + full-width CJK punctuation + Traditional UI chars + all chars scanned from C sources.
      Every glyph fits strictly within a 28x28 GPU glyph-cache cell.
  - Style 1 (21px, wght=450):
      Native 2-bit AA glyphs for ASCII + header status chrome badges.
      Any other of the 3,755+ Chinese chars requested in Style 1 is dynamically downsampled
      (3/4 integer box-filter) from Style 0 at runtime inside s5_ui_render.c!
  - Storage: lossless prefix-coded 2-bit (4-level AA: 0, 85, 170, 255) bit-stream (~488 KB total),
      so S5_DK.BIN (.text + .rodata + 128B-aligned 448x224 RGBA8888 GPU cache) fits cleanly in <1 MB!
"""

from __future__ import annotations

import argparse
import os
import re
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

FONT_FILENAMES = (
    "SourceHanSansSC-Regular.otf",
    "SourceHanSansCN-Regular.otf",
    "NotoSansSC-VF.ttf",
    "NotoSansSC-Regular.otf",
    "NotoSansSC-Regular.ttf",
    "NotoSansCJK-Regular.ttc",
    "NotoSansCJKsc-Regular.otf",
)


def candidate_font_paths() -> list[Path]:
    out: list[Path] = []
    env_font = os.environ.get("S5_FONT_PATH")
    if env_font:
        out.append(Path(env_font))
    search_dirs: list[Path] = []
    if os.name == "nt":
        windir = os.environ.get("WINDIR", r"C:\Windows")
        search_dirs.append(Path(windir) / "Fonts")
        local_app = os.environ.get("LOCALAPPDATA")
        if local_app:
            search_dirs.append(Path(local_app) / "Microsoft" / "Windows" / "Fonts")
    else:
        search_dirs.extend([
            Path.home() / ".local" / "share" / "fonts",
            Path.home() / "Library" / "Fonts",
            Path("/Library/Fonts"),
            Path("/usr/share/fonts/opentype/noto"),
            Path("/usr/share/fonts/truetype/noto"),
            Path("/usr/share/fonts/noto-cjk"),
            Path("/usr/share/fonts/adobe-source-han-sans"),
            Path("/usr/share/fonts"),
        ])
    for d in search_dirs:
        for fn in FONT_FILENAMES:
            out.append(d / fn)
    return out

ASCII_PRINTABLE = "".join(chr(c) for c in range(0x20, 0x7F))

EXTRA_CJK_PUNCT_AND_TRAD = (
    "，。、；：？！“”‘’（）【】《》—…·￥℃°±×÷"
    "自訂控制面板開啟關閉執行預設儲存退出載入錯誤顯示恢復切換選項頁鍵實時動態監控測試"
)

CORE_CHROME_ZH_18 = "默认卡已加载保存未无页"


def gb2312_level1_hanzi() -> list[str]:
    """Return all 3,755 GB2312 Level-1 common Simplified Chinese characters."""
    out: list[str] = []
    for area in range(16, 56):
        max_pos = 89 if area == 55 else 94
        for pos in range(1, max_pos + 1):
            b = bytes([area + 0xA0, pos + 0xA0])
            try:
                ch = b.decode("gb2312")
                if len(ch) == 1 and 0x4E00 <= ord(ch) <= 0x9FFF:
                    out.append(ch)
            except UnicodeDecodeError:
                pass
    return out


def _pick_ttc_sc_index(font_path: Path, size: int) -> int:
    """For TTC/OTC collections (e.g. NotoSansCJK-Regular.ttc), select the Simplified Chinese face."""
    if font_path.suffix.lower() not in (".ttc", ".otc"):
        return 0
    for idx in range(16):
        try:
            f = ImageFont.truetype(str(font_path), size, index=idx)
            family, _style = f.getname()
            fam_u = family.upper()
            if "SC" in fam_u.split() or fam_u.endswith("SC") or "SIMPLIFIED" in fam_u:
                return idx
        except OSError:
            break
    return 0


def load_source_han_sans(size: int, weight: int, override: Path | None = None) -> tuple[ImageFont.FreeTypeFont, Path, int]:
    paths = ([override] if override else []) + candidate_font_paths()
    font_path = next((p for p in paths if p and p.exists()), None)
    if font_path is None:
        raise FileNotFoundError(
            "Source Han Sans SC / Noto Sans SC font not found! "
            "Install Noto Sans SC / Source Han Sans SC, set S5_FONT_PATH, or pass --font <path>."
        )
    face_idx = _pick_ttc_sc_index(font_path, size)
    font = ImageFont.truetype(str(font_path), size, index=face_idx)
    try:
        axes = font.get_variation_axes()
        if axes:
            font.set_variation_by_axes([weight])
    except OSError:
        pass
    return font, font_path, face_idx


def scan_c_string_chars(scan_dirs: list[Path]) -> set[str]:
    chars: set[str] = set()
    str_re = re.compile(r'"((?:[^"\\]|\\.)*)"')
    for d in scan_dirs:
        if not d.exists():
            continue
        files = [d] if d.is_file() else list(d.rglob("*.c")) + list(d.rglob("*.h"))
        for f in files:
            if "generated" in f.parts:
                continue
            try:
                text = f.read_text(encoding="utf-8", errors="ignore")
            except OSError:
                continue
            for m in str_re.finditer(text):
                for ch in m.group(1):
                    cp = ord(ch)
                    if 0x80 <= cp <= 0xFFFF:
                        chars.add(ch)
    return chars


def pack_2bit_rle_bitmap(img: Image.Image) -> bytes:
    """Losslessly compress quantized 2-bit AA pixels into a compact LSB-first prefix bit-stream.

    Prefix codes (decoded identically in s5_ui_render.c):
      - '00'           : 1 transparent pixel (level 0)
      - '01' + 3b(k-2) : run of 2..9 transparent pixels (level 0)
      - '100'          : 1 solid pixel (level 3)
      - '101' + 2b(k-2): run of 2..5 solid pixels (level 3)
      - '110'          : 1 soft-AA pixel (level 1)
      - '111'          : 1 strong-AA pixel (level 2)
    """
    px = [min(3, (a + 42) // 85) for a in img.tobytes()]
    out = bytearray()
    cur = 0
    nbits = 0

    def emit(val: int, width: int) -> None:
        nonlocal cur, nbits
        for b in range(width):
            if (val >> b) & 1:
                cur |= (1 << nbits)
            nbits += 1
            if nbits == 8:
                out.append(cur)
                cur = 0
                nbits = 0

    i = 0
    n = len(px)
    while i < n:
        v = px[i]
        if v == 0:
            j = i
            while j < n and px[j] == 0 and j - i < 9:
                j += 1
            k = j - i
            if k == 1:
                emit(0b00, 2)
            else:
                emit(0b10, 2)  # LSB first: bit0=0, bit1=1
                emit(k - 2, 3)
            i = j
        elif v == 3:
            j = i
            while j < n and px[j] == 3 and j - i < 5:
                j += 1
            k = j - i
            if k == 1:
                emit(0b001, 3)  # bit0=1, bit1=0, bit2=0
            else:
                emit(0b101, 3)  # bit0=1, bit1=0, bit2=1
                emit(k - 2, 2)
            i = j
        elif v == 1:
            emit(0b011, 3)  # bit0=1, bit1=1, bit2=0
            i += 1
        else:
            emit(0b111, 3)  # bit0=1, bit1=1, bit2=1
            i += 1

    if nbits > 0:
        out.append(cur)

    # Mandatory lossless round-trip verification
    dec = unpack_2bit_rle_bitmap(out, n)
    if dec != px:
        raise RuntimeError("Font 2-bit prefix codec round-trip mismatch!")
    return bytes(out)


def unpack_2bit_rle_bitmap(data: bytes | bytearray, total_px: int) -> list[int]:
    """Reference decoder matching s5_ui_render.c ui_decode_glyph_2bit()."""
    bit_pos = 0

    def get_bit() -> int:
        nonlocal bit_pos
        b = (data[bit_pos >> 3] >> (bit_pos & 7)) & 1
        bit_pos += 1
        return b

    def get_bits(w: int) -> int:
        v = 0
        for b in range(w):
            v |= get_bit() << b
        return v

    out: list[int] = []
    while len(out) < total_px:
        if get_bit() == 0:
            cnt = 1 if get_bit() == 0 else (2 + get_bits(3))
            out.extend([0] * min(cnt, total_px - len(out)))
        elif get_bit() == 0:
            cnt = 1 if get_bit() == 0 else (2 + get_bits(2))
            out.extend([3] * min(cnt, total_px - len(out)))
        else:
            out.append(2 if get_bit() else 1)
    return out


def render_style_glyphs(
    style: int,
    font: ImageFont.FreeTypeFont,
    chars: list[str],
    max_cell: int,
    blob: bytearray,
    entries: list[tuple[int, int, int, int, int, int, int, int]],
) -> None:
    tmp_img = Image.new("L", (64, 64), 0)
    tmp_draw = ImageDraw.Draw(tmp_img)
    for ch in chars:
        cp = ord(ch)
        adv = max(1, min(63, int(round(font.getlength(ch)))))
        if ch == " ":
            entries.append((style, cp, 0, 0, 0, max(6, adv), 0, 0))
            continue
        bx0, by0, bx1, by1 = tmp_draw.textbbox((0, 0), ch, font=font)
        gw = max(0, bx1 - bx0)
        gh = max(0, by1 - by0)
        if gw == 0 or gh == 0:
            entries.append((style, cp, 0, 0, 0, max(4, adv), 0, 0))
            continue

        gimg = Image.new("L", (gw, gh), 0)
        gdraw = ImageDraw.Draw(gimg)
        gdraw.text((-bx0, -by0), ch, font=font, fill=255)

        # Ensure every glyph fits inside max_cell x max_cell GPU cache slot
        if gw > max_cell or gh > max_cell:
            scale = min(max_cell / gw, max_cell / gh)
            nw = max(1, min(max_cell, int(round(gw * scale))))
            nh = max(1, min(max_cell, int(round(gh * scale))))
            gimg = gimg.resize((nw, nh), Image.Resampling.BILINEAR)
            gw, gh = nw, nh

        off = len(blob)
        blob.extend(pack_2bit_rle_bitmap(gimg))
        xoff = max(-128, min(127, bx0))
        yoff = max(-128, min(127, by0))
        entries.append((style, cp, off, gw, gh, max(gw, adv), xoff, yoff))


def build_font_header(
    out_header: Path,
    scan_dirs: list[Path],
    debug_png: Path | None = None,
    font_override: Path | None = None,
) -> None:
    MAX_CELL = 28
    font27, used_path, face_idx = load_source_han_sans(27, 450, font_override)
    font21, _, _ = load_source_han_sans(21, 450, font_override)

    gb_l1 = gb2312_level1_hanzi()
    scanned = scan_c_string_chars(scan_dirs)

    chars_s0 = sorted(set(ASCII_PRINTABLE) | set(gb_l1) | set(EXTRA_CJK_PUNCT_AND_TRAD) | scanned, key=ord)
    chars_s1 = sorted(set(ASCII_PRINTABLE) | set(CORE_CHROME_ZH_18), key=ord)

    blob = bytearray()
    entries: list[tuple[int, int, int, int, int, int, int, int]] = []
    render_style_glyphs(0, font27, chars_s0, MAX_CELL, blob, entries)
    render_style_glyphs(1, font21, chars_s1, MAX_CELL, blob, entries)

    if len(blob) >= (1 << 20):
        raise RuntimeError(f"2-bit font blob {len(blob)} B exceeds 20-bit offset limit (1 MB)!")

    entries.sort(key=lambda e: (e[0] << 16) | e[1])

    # Optional debug preview sheet showing first 220 glyphs (ASCII + sample GB2312 Hanzi)
    if debug_png is not None:
        debug_png.parent.mkdir(parents=True, exist_ok=True)
        prev = Image.new("L", (512, 256), 0)
        cx, cy = 2, 2
        sample_entries = [e for e in entries if e[0] == 0 and e[3] > 0][:220]
        for _, _, off, gw, gh, _, _, _ in sample_entries:
            if cx + gw + 2 > 512:
                cx = 2
                cy += MAX_CELL + 2
                if cy + MAX_CELL > 256:
                    break
            px = unpack_2bit_rle_bitmap(blob[off:], gw * gh)
            for y in range(gh):
                for x in range(gw):
                    lvl = px[y * gw + x]
                    if lvl:
                        prev.putpixel((cx + x, cy + y), lvl * 85)
            cx += gw + 2
        prev.save(debug_png)

    out_header.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "/* AUTO-GENERATED by tools/gen_font_pack.py — DO NOT EDIT BY HAND */",
        "#ifndef S5_UI_FONT_BUILTIN_H",
        "#define S5_UI_FONT_BUILTIN_H",
        "#include <stdint.h>",
        "",
        f"#define S5_UI_GLYPH_CELL_PX   {MAX_CELL}u",
        f"#define S5_UI_GLYPH_COUNT     {len(entries)}u",
        f"#define S5_UI_FONT_BLOB_BYTES {len(blob)}u",
        "",
        "typedef struct {",
        "    uint32_t key;    /* (style << 16) | unicode_cp */",
        "    uint32_t off_wh; /* [19:0]=blob_off, [25:20]=w, [31:26]=h */",
        "    uint8_t  adv;",
        "    int8_t   xoff;",
        "    int8_t   yoff;",
        "    uint8_t  pad;",
        "} S5UiGlyph;",
        "",
        "static const S5UiGlyph S5_UI_GLYPHS[S5_UI_GLYPH_COUNT] = {",
    ]
    for style, cp, off, gw, gh, adv, xoff, yoff in entries:
        key = (style << 16) | cp
        off_wh = (off & 0xFFFFF) | ((gw & 0x3F) << 20) | ((gh & 0x3F) << 26)
        lines.append(f"    {{ 0x{key:06X}u, 0x{off_wh:08X}u, {adv}u, {xoff}, {yoff}, 0u }},")
    lines += [
        "};",
        "",
        f"static const uint8_t S5_UI_FONT_2B[{len(blob)}] = {{",
    ]
    for i in range(0, len(blob), 24):
        chunk = ",".join(str(b) for b in blob[i:i + 24])
        lines.append(f"    {chunk},")
    lines += [
        "};",
        "",
        "#endif /* S5_UI_FONT_BUILTIN_H */",
        "",
    ]
    out_header.write_text("\n".join(lines), encoding="utf-8")
    total_ro = len(entries) * 12 + len(blob)
    face_label = f"{used_path.name}"
    if used_path.suffix.lower() in (".ttc", ".otc"):
        face_label += f" [index={face_idx}, {font27.getname()[0]}]"
    print(
        f"[PASS] Generated {out_header.name} ({face_label}): "
        f"{len(chars_s0)} Style-0 (GB2312 L1={len(gb_l1)} + ASCII/punct) + {len(chars_s1)} Style-1 native glyphs, "
        f"2-bit AA blob={len(blob):,} B, table={len(entries)*12:,} B, total_rodata={total_ro:,} B"
    )
    if total_ro > 542_000:
        print(
            f"[WARN] Font rodata {total_ro:,} B exceeds safe S5_DK.BIN 1 MB budget (~542,000 B); "
            f"link may overflow MOD_CODE. Prefer variable font NotoSansSC-VF.ttf via --font or S5_FONT_PATH."
        )


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate 3,755+ Chinese 2-bit AA OpenVG font pack")
    ap.add_argument("--out-header", type=Path, required=True)
    ap.add_argument("--scan-dir", type=Path, action="append", default=[])
    ap.add_argument("--debug-png", type=Path, default=None)
    ap.add_argument("--font", type=Path, default=None)
    args = ap.parse_args()
    build_font_header(args.out_header, args.scan_dir, args.debug_png, args.font)


if __name__ == "__main__":
    main()
