#!/usr/bin/env python3
"""Static Zero-Hook Video Unlock Patcher for S5___V29_DEVKIT_BASE.bin (03_program.bin).

Bakes all verified DC-S5 (MC801 V2.9) video unlocks directly into 03_program.bin
at build time — ZERO runtime video hooks, ZERO boot-order races, 100% stock modes
preserved, and 100% compliant with lumix-s5-safe-updater --strict (47/48 partitions
0-byte diff, all 47 protected 03_program.bin regions untouched):

  1. Recording Time Limit (0x068261B6, 2 B):
     mov r0, r5 (0x4628) -> movs r0, #0 (0x2000).
  2. Hidden MOV Format Classifier Jump Table (0x067E6DD8 + (qid-2)*4):
     Patches ALL unlocked hidden MOV QIDs from 0x03FA (fmt=0) -> 0x03FC (fmt=6 MOV).
  3. Extended Whitelist (ntsc_wl / pal_wl) & Menu Templates (ntsc_tpl / pal_tpl):
     Written into verified unused 0xFF ROM cave @ 0x070F4000..0x070F8000 (right before
     Safe-To-Flash Gate v2 @ 0x070F8000), updating ONLY the 4 sole literal pointers
     (0x06462C34, 0x06462C40, 0x066931B8, 0x066931D4):
       - Preserves 100% of ALL stock NTSC (52 wl / 34 tpl) & PAL (34 wl / 22 tpl) modes,
         including fallback targets 0x00BE / 0x00BF.
       - Keeps 0x0646287E, 0x06462A1A, and 0x066930B6 100% consistent from cold boot.
       - Strictly enforces 0x066B777E FPS domains: ZERO 24.00p (fps=1) in NTSC,
         ZERO NTSC QIDs in PAL -> ZERO reverts to 1080p 100M!
  4. High-Res HEVC Bitrate (ROM w[6]/w[7] ONLY @ 0x06A08A7C..0x06A08DA8):
     Matches lumix-s5-v29-firmware's safe ROM-only pattern (200M or 300M) covering
     all 8 high-res HEVC entries (6K OG 0x1052/53, 5.4K OG 0x1054/55, 5.9K 0x1056..59)
     while leaving w[17]=1, w[18]=192M, rc12=(206249,185624), 0x0656DDAA=200M, and
     DRAM UI row[5]=200 100% stock (eliminating the hook/VCL-DSP crash on 5.9K/6K).
"""

from __future__ import annotations

import struct

PROG_BASE_LOW = 0x06280000

# Verified unused 0xFF cave right before Safe-To-Flash Gate v2 (0x070F8000)
VIDEO_TBL_CAVE_VA   = 0x070F4000
VIDEO_TBL_CAVE_SIZE = 0x00004000  # 16 KB (we use ~1.6 KB)

# Stock table VAs & the 4 sole literal pool references in 03_program.bin
VA_STOCK_NTSC_WL      = 0x06F15E30
VA_STOCK_PAL_WL       = 0x06F15E9A
VA_STOCK_NTSC_TPL_ROM = 0x07089524
VA_STOCK_PAL_TPL_ROM  = 0x0708963C
VA_STOCK_NTSC_TPL_RAM = 0x08A68B6C
VA_STOCK_PAL_TPL_RAM  = 0x08A68C84

VA_PTR_NTSC_WL  = 0x06462C34
VA_PTR_PAL_WL   = 0x06462C40
VA_PTR_NTSC_TPL = 0x066931B8
VA_PTR_PAL_TPL  = 0x066931D4

# Recording time limit (2B static instruction patch)
VA_REC_LIMIT_PATCH = 0x068261B6

# MOV QID format classifier jump table (4-byte relative offsets, indexed by qid - 2)
VA_QID_FMT_TBL = 0x067E6DD8

# High-res HEVC ROM profile (w[6], w[7]) offsets from PROG_BASE_LOW
BITRATE_OFFSETS_HIGHRES_HEVC = (
    (0x788A7C, "6k_og_0x1052"),
    (0x788AF0, "6k_og_0x1053"),
    (0x788B64, "54k_og_0x1054"),
    (0x788BD8, "54k_og_0x1055"),
    (0x788C4C, "59k_0x1056"),
    (0x788CC0, "59k_0x1057"),
    (0x788D34, "59k_0x1058"),
    (0x788DA8, "59k_0x1059"),
)

# Unlocked NTSC MOV QIDs (ALL strictly fps_code in {0=23.98p, 3=29.97p, 7=59.94p} -> 0 reverts in 0x066B777E!)
# Tuple: (qid, supports_apsc_crop)
UNLOCK_NTSC_MODES = (
    (0x00ED, False),  # 6K Open Gate 3:2 23.98p HEVC 10-bit (FF only; HW confirmed working)
    (0x00F4, False),  # 5.9K 16:9 29.97p HEVC 10-bit (FF only)
    (0x00F1, False),  # 5.9K 16:9 23.98p HEVC 10-bit (FF only)
    (0x0090, True),   # C4K  29.97p 400M 4:2:2 10-bit ALL-I
    (0x0098, True),   # C4K  23.98p 400M 4:2:2 10-bit ALL-I
    (0x00A3, True),   # 4K   29.97p 400M 4:2:2 10-bit ALL-I
    (0x00A9, True),   # 4K   23.98p 400M 4:2:2 10-bit ALL-I
    (0x00B5, True),   # 4K-A 29.97p 400M 4:2:2 10-bit ALL-I
    (0x00B8, True),   # 4K-A 23.98p 400M 4:2:2 10-bit ALL-I
    (0x00BC, True),   # FHD  59.94p 200M 4:2:2 10-bit ALL-I
    (0x00CA, True),   # FHD  29.97p 200M 4:2:2 10-bit ALL-I
    (0x00D0, True),   # FHD  23.98p 200M 4:2:2 10-bit ALL-I
    (0x008B, True),   # C4K  59.94p 200M 4:2:0 10-bit HEVC
    (0x00AE, True),   # 4K-A 59.94p 200M 4:2:0 10-bit HEVC
    (0x00B4, True),   # 4K-A 29.97p 150M 4:2:2 10-bit LongGOP
    (0x00B7, True),   # 4K-A 23.98p 150M 4:2:2 10-bit LongGOP
)

# Unlocked PAL MOV QIDs (ALL strictly fps_code in {2=25.00p, 6=50.00p} -> 0 reverts in 0x066B777E!)
UNLOCK_PAL_MODES = (
    (0x00EF, False),  # 5.4K Open Gate 3:2 25.00p HEVC 10-bit (FF only; 84M pool safe)
    (0x00F3, False),  # 5.9K 16:9 25.00p HEVC 10-bit (FF only; 84M pool safe)
    (0x008C, True),   # C4K  50.00p 200M 4:2:0 10-bit HEVC
    (0x00AF, True),   # 4K-A 50.00p 200M 4:2:0 10-bit HEVC
)

# Hidden MOV QIDs whose stock 0x067E6DD8 entry is 0x03FA (fmt=0) and must become 0x03FC (fmt=6 MOV)
HIDDEN_MOV_FMT_FIX_QIDS = (
    0x0090, 0x0098, 0x00A3, 0x00A9,
    0x00AE, 0x00AF, 0x00B4, 0x00B5, 0x00B7, 0x00B8,
    0x00BC, 0x00CA, 0x00D0,
)


def _read_stock_wl(prog: bytes | bytearray, va: int) -> list[int]:
    off = va - PROG_BASE_LOW
    out: list[int] = []
    for i in range(128):
        v = struct.unpack_from("<H", prog, off + i * 2)[0]
        if v == 0xFFFF:
            return out
        out.append(v)
    raise RuntimeError(f"Stock whitelist @ 0x{va:08X} missing 0xFFFF sentinel")


def _read_stock_tpl(prog: bytes | bytearray, va: int) -> list[bytes]:
    off = va - PROG_BASE_LOW
    out: list[bytes] = []
    for i in range(128):
        entry = bytes(prog[off + i * 8 : off + i * 8 + 8])
        if struct.unpack_from("<H", entry, 0)[0] == 0xFFFF:
            return out
        out.append(entry)
    raise RuntimeError(f"Stock template @ 0x{va:08X} missing 0xFFFF sentinel")


def _extend_wl(stock: list[int], extras: tuple[tuple[int, bool], ...]) -> bytes:
    entries = list(stock)
    seen = set(entries)
    for qid, has_crop in extras:
        if qid not in seen:
            entries.append(qid)
            seen.add(qid)
        if has_crop and (qid | 0x8000) not in seen:
            entries.append(qid | 0x8000)
            seen.add(qid | 0x8000)
    assert len(entries) < 255, f"Whitelist exceeds 255-entry scan limit: {len(entries)}"
    entries.append(0xFFFF)
    return struct.pack(f"<{len(entries)}H", *entries)


def _extend_tpl(stock: list[bytes], extras: tuple[tuple[int, bool], ...]) -> bytes:
    entries = list(stock)
    seen = {struct.unpack_from("<H", e, 0)[0] for e in entries}
    for qid, has_crop in extras:
        if qid not in seen:
            entries.append(struct.pack("<HHHH", qid, 0x0101, 0, 0))
            seen.add(qid)
        if has_crop and (qid | 0x8000) not in seen:
            entries.append(struct.pack("<HHHH", qid | 0x8000, 0x0101, 0, 0))
            seen.add(qid | 0x8000)
    assert len(entries) <= 150, f"Menu template exceeds 0x08A6836C 154-entry buffer: {len(entries)}"
    entries.append(struct.pack("<HHHH", 0xFFFF, 0, 0, 0))
    return b"".join(entries)


def apply_static_video_unlock(prog: bytearray, bitrate_mbps: int = 300) -> dict:
    """Apply all static zero-hook video unlock patches in-place to 03_program.bin."""
    if bitrate_mbps not in (200, 250, 300, 350, 400):
        raise ValueError(f"Unsupported --video-bitrate {bitrate_mbps}; choose from 200, 250, 300, 350, 400")

    # 1. Recording time limit @ 0x068261B6: mov r0, r5 (0x4628) -> movs r0, #0 (0x2000)
    lim_off = VA_REC_LIMIT_PATCH - PROG_BASE_LOW
    assert struct.unpack_from("<HHH", prog, lim_off - 2) == (0x460D, 0x4628, 0xE8BD), (
        f"Guard mismatch around 0x{VA_REC_LIMIT_PATCH:08X}"
    )
    struct.pack_into("<H", prog, lim_off, 0x2000)

    # 2. Hidden MOV format classifier jump table @ 0x067E6DD8 (0x03FA -> 0x03FC)
    for qid in HIDDEN_MOV_FMT_FIX_QIDS:
        off = (VA_QID_FMT_TBL - PROG_BASE_LOW) + (qid - 2) * 4
        cur = struct.unpack_from("<I", prog, off)[0]
        assert cur == 0x000003FA, f"Unexpected 0x067E6DD8 entry for QID 0x{qid:04X}: 0x{cur:08X}"
        struct.pack_into("<I", prog, off, 0x000003FC)

    # 3. Build extended ROM tables in verified 0xFF cave @ 0x070F4000
    stock_ntsc_wl  = _read_stock_wl(prog, VA_STOCK_NTSC_WL)
    stock_pal_wl   = _read_stock_wl(prog, VA_STOCK_PAL_WL)
    stock_ntsc_tpl = _read_stock_tpl(prog, VA_STOCK_NTSC_TPL_ROM)
    stock_pal_tpl  = _read_stock_tpl(prog, VA_STOCK_PAL_TPL_ROM)

    ext_ntsc_wl  = _extend_wl(stock_ntsc_wl, UNLOCK_NTSC_MODES)
    ext_pal_wl   = _extend_wl(stock_pal_wl, UNLOCK_PAL_MODES)
    ext_ntsc_tpl = _extend_tpl(stock_ntsc_tpl, UNLOCK_NTSC_MODES)
    ext_pal_tpl  = _extend_tpl(stock_pal_tpl, UNLOCK_PAL_MODES)

    # Pack 8-byte aligned inside 0x070F4000..0x070F8000 (ldrd in 0x06651F7E needs >= 4B align)
    cave_buf = bytearray()
    def _place(blob: bytes) -> int:
        while len(cave_buf) & 7:
            cave_buf.append(0xFF)
        va = VIDEO_TBL_CAVE_VA + len(cave_buf)
        cave_buf.extend(blob)
        return va

    va_ntsc_wl  = _place(ext_ntsc_wl)
    va_pal_wl   = _place(ext_pal_wl)
    va_ntsc_tpl = _place(ext_ntsc_tpl)
    va_pal_tpl  = _place(ext_pal_tpl)
    assert len(cave_buf) <= VIDEO_TBL_CAVE_SIZE, f"Video table cave overflow: {len(cave_buf)} B"

    cave_off = VIDEO_TBL_CAVE_VA - PROG_BASE_LOW
    assert bytes(prog[cave_off : cave_off + len(cave_buf)]) == b"\xff" * len(cave_buf), (
        f"Cave 0x{VIDEO_TBL_CAVE_VA:08X} is not clean 0xFF!"
    )
    prog[cave_off : cave_off + len(cave_buf)] = cave_buf

    # Repoint ONLY the 4 sole literal pool references
    for ptr_va, expected_old, new_va, label in (
        (VA_PTR_NTSC_WL,  VA_STOCK_NTSC_WL,      va_ntsc_wl,  "ntsc_wl_ptr"),
        (VA_PTR_PAL_WL,   VA_STOCK_PAL_WL,       va_pal_wl,   "pal_wl_ptr"),
        (VA_PTR_NTSC_TPL, VA_STOCK_NTSC_TPL_RAM, va_ntsc_tpl, "ntsc_tpl_ptr"),
        (VA_PTR_PAL_TPL,  VA_STOCK_PAL_TPL_RAM,  va_pal_tpl,  "pal_tpl_ptr"),
    ):
        off = ptr_va - PROG_BASE_LOW
        cur = struct.unpack_from("<I", prog, off)[0]
        assert cur == expected_old, f"{label} @ 0x{ptr_va:08X}: got 0x{cur:08X}, expected 0x{expected_old:08X}"
        struct.pack_into("<I", prog, off, new_va)

    # 4. High-res HEVC ROM bitrate (w[6], w[7] ONLY — leaves w[17]=1, w[18]=192M, rc12 & 0x0656DDAA stock!)
    if bitrate_mbps != 200:
        new_bps = bitrate_mbps * 1_000_000
        for rel_off, label in BITRATE_OFFSETS_HIGHRES_HEVC:
            b1, b2 = struct.unpack_from("<II", prog, rel_off)
            assert (b1, b2) == (200_000_000, 200_000_000), (
                f"Bitrate guard mismatch for {label} @ 0x{PROG_BASE_LOW + rel_off:08X}: {(b1, b2)}"
            )
            struct.pack_into("<II", prog, rel_off, new_bps, new_bps)

    info = {
        "cave_va": f"0x{VIDEO_TBL_CAVE_VA:08X}",
        "cave_bytes": len(cave_buf),
        "ntsc_wl_va": f"0x{va_ntsc_wl:08X}",
        "pal_wl_va": f"0x{va_pal_wl:08X}",
        "ntsc_tpl_va": f"0x{va_ntsc_tpl:08X}",
        "pal_tpl_va": f"0x{va_pal_tpl:08X}",
        "ntsc_tpl_entries": (len(ext_ntsc_tpl) // 8) - 1,
        "pal_tpl_entries": (len(ext_pal_tpl) // 8) - 1,
        "hidden_fmt_fixed": len(HIDDEN_MOV_FMT_FIX_QIDS),
        "bitrate_mbps": bitrate_mbps,
    }
    print(
        f"[PASS] Gate 3D [static_video_unlock]: ZERO hooks, cave={len(cave_buf)} B @ 0x{VIDEO_TBL_CAVE_VA:08X}, "
        f"NTSC {len(stock_ntsc_tpl)}->{info['ntsc_tpl_entries']} / PAL {len(stock_pal_tpl)}->{info['pal_tpl_entries']} "
        f"(0 stock lost), fmt_fix={len(HIDDEN_MOV_FMT_FIX_QIDS)}, highres_hevc={bitrate_mbps}M (w[17]/w[18]/rc12 stock)"
    )
    return info
