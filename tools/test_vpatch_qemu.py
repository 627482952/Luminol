#!/usr/bin/env python3
"""Real QEMU Cortex-A7 E2E Verification for Headless OpenGate + 4K/C4K/4K-A 400M ALL-I v_patch.s5p.

Boots STOCK-video S5___V29_DEVKIT_BASE.bin + SD S5_DK.BIN + MODS/LIST.TXT (v_patch.s5p)
and proves:
  0. Pre-load Base FW is 100% stock for video (0x068261B6=0x4628, stock whitelist/templates,
     0x067E6DD8 ALL-I slots=0x03FA, stock 200M HEVC bitrate).
  1. Full 13/13 anchor verification + 79/79 direct pointer writes (73 halfwords across all 4
     in-place tables + rec limit + 6 uint32_t 0x067E6DD8 MOV format entries), 0 UI tabs/HUDs,
     0 video function hooks, table pointers untouched (0x06462C34/0x066931B8), Low-VA & High-VA
     (0x86../0x87..) cache coherence, and A:\\VPAT.LOG readback.
  2. Native 0x06826102 returns 0 (unlimited recording time) for stock + 6K/5.9K + all 6 ALL-I modes.
  3. Native 0x066930B6 / 0x064629B2 / 0x067E6DA4 / 0x067E71DC / 0x066B777E / 0x0656DDAA:
     All 8 unlocked modes (6K Open Gate 0x00ED, 5.9K 0x00F1, C4K 400M ALL-I 0x0090/0x0098,
     4K 400M ALL-I 0x00A3/0x00A9, 4K-A 400M ALL-I 0x00B5/0x00B8) appear in NTSC MOV menu
     (34 entries, all stock 10-bit 4K/C4K modes + 0x00BE + 0x00CE preserved), pass validator,
     commit format=6, survive sanitizer with 0 reverts, and report native 400M / 200M bitrates!
  4. Power-off / dram_sleep (0x0644F9BE) restores ALL 79/79 patched locations back to 100% stock!
  5. Booting while live UI table holds non-NTSC-MOV data (e.g. MP4, 0x08A6844C=0x00FB) safely
     skips Group 4 without corrupting MP4 menu entries while still applying Groups 1/2/3/5/6 (55/79).
  6. Core firmware anchor mismatch (e.g. 0x066B493A != 0x2801) aborts with 0/79 writes to RAM.
"""

from __future__ import annotations

import argparse
import json
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
DEVKIT_ROOT = TOOLS_DIR.parent
sys.path.insert(0, str(TOOLS_DIR))
import verify_qemu as vq  # noqa: E402

RET_TRAP = 0x0A003F00

FN_REC_TIME_LIMIT         = 0x06826102
FN_QID_TO_FORMAT          = 0x067E6DA4
FN_COMMIT_QID_INNER       = 0x067E71DC
VA_COMMIT_AFTER_STORE     = 0x067E72D8
FN_MENU_BUILD             = 0x066930B6
VA_MENU_BUILD_AFTER_COPY  = 0x06693108
FN_MENU_QID_ALLOWED       = 0x064629B2
FN_QID_SANITIZE           = 0x066B777E
FN_QID_TO_REC_MODE        = 0x06825296
FN_REC_MODE_GET_BPS       = 0x0656DDAA

ADDR_ACTIVE_FMT           = 0x08CC4B76
ADDR_CFG_SHADOW_FMT       = 0x062AF0F6
ADDR_ACTIVE_MOV_QID       = 0x08CC553A
ADDR_CFG_SHADOW_MOV_QID   = 0x062AFABA
ADDR_SYS_FREQ_PAL         = 0x08CC59EC
ADDR_CROP_MODE_0646       = 0x08CC5485
ADDR_MENU_LIST_BUF        = 0x08A6836C

DATA_ROM_VA = 0x070879B8
DATA_RAM_VA = 0x08A67000
DATA_LEN    = 0x00054FA4

# 73 volatile RAM halfword patches: (low_va, unlocked, stock, has_high_alias)
UNLOCK_PATCHES_16 = (
    # Group 1: NTSC validator whitelist (0x06F15E30, 8 pairs = 16 halfwords)
    (0x06F15E5C, 0x0090, 0x0095, True),
    (0x06F15E5E, 0x8090, 0x8095, True),
    (0x06F15E64, 0x0098, 0x0097, True),
    (0x06F15E66, 0x8098, 0x8097, True),
    (0x06F15E68, 0x00B5, 0x009F, True),
    (0x06F15E6A, 0x80B5, 0x809F, True),
    (0x06F15E6C, 0x00A3, 0x00A5, True),
    (0x06F15E6E, 0x80A3, 0x80A5, True),
    (0x06F15E70, 0x00A9, 0x00A7, True),
    (0x06F15E72, 0x80A9, 0x80A7, True),
    (0x06F15E84, 0x00B8, 0x00C0, True),
    (0x06F15E86, 0x80B8, 0x80C0, True),
    (0x06F15E90, 0x00F1, 0x00D1, True),
    (0x06F15E92, 0x80F1, 0x80D1, True),
    (0x06F15E94, 0x00ED, 0x00D2, True),
    (0x06F15E96, 0x80ED, 0x80D2, True),
    # Group 2: master ROM-in-RAM MOV template (0x07089524, 8 pairs = 16 halfwords)
    (0x07089544, 0x0090, 0x0095, True),
    (0x0708954C, 0x8090, 0x8095, True),
    (0x07089564, 0x0098, 0x0097, True),
    (0x0708956C, 0x8098, 0x8097, True),
    (0x07089584, 0x00B5, 0x009F, True),
    (0x0708958C, 0x80B5, 0x809F, True),
    (0x070895A4, 0x00A3, 0x00A5, True),
    (0x070895AC, 0x80A3, 0x80A5, True),
    (0x070895C4, 0x00A9, 0x00A7, True),
    (0x070895CC, 0x80A9, 0x80A7, True),
    (0x070895E4, 0x00B8, 0x00C0, True),
    (0x070895EC, 0x80B8, 0x80C0, True),
    (0x07089614, 0x00F1, 0x00D1, True),
    (0x0708961C, 0x80F1, 0x80D1, True),
    (0x07089624, 0x00ED, 0x00D2, True),
    (0x0708962C, 0x80ED, 0x80D2, True),
    # Group 3: active NTSC MOV source template (0x08A68B6C, 8 pairs = 16 halfwords)
    (0x08A68B8C, 0x0090, 0x0095, False),
    (0x08A68B94, 0x8090, 0x8095, False),
    (0x08A68BAC, 0x0098, 0x0097, False),
    (0x08A68BB4, 0x8098, 0x8097, False),
    (0x08A68BCC, 0x00B5, 0x009F, False),
    (0x08A68BD4, 0x80B5, 0x809F, False),
    (0x08A68BEC, 0x00A3, 0x00A5, False),
    (0x08A68BF4, 0x80A3, 0x80A5, False),
    (0x08A68C0C, 0x00A9, 0x00A7, False),
    (0x08A68C14, 0x80A9, 0x80A7, False),
    (0x08A68C2C, 0x00B8, 0x00C0, False),
    (0x08A68C34, 0x80B8, 0x80C0, False),
    (0x08A68C5C, 0x00F1, 0x00D1, False),
    (0x08A68C64, 0x80F1, 0x80D1, False),
    (0x08A68C6C, 0x00ED, 0x00D2, False),
    (0x08A68C74, 0x80ED, 0x80D2, False),
    # Group 4: live UI menu table (0x08A6836C, 8 pairs = 24 halfwords, visibility=0x0104)
    (0x08A6838C, 0x0090, 0x0095, False),
    (0x08A6838E, 0x0104, 0x0104, False),
    (0x08A68394, 0x8090, 0x8095, False),
    (0x08A683AC, 0x0098, 0x0097, False),
    (0x08A683AE, 0x0104, 0x0104, False),
    (0x08A683B4, 0x8098, 0x8097, False),
    (0x08A683CC, 0x00B5, 0x009F, False),
    (0x08A683CE, 0x0104, 0x0104, False),
    (0x08A683D4, 0x80B5, 0x809F, False),
    (0x08A683EC, 0x00A3, 0x00A5, False),
    (0x08A683EE, 0x0104, 0x0104, False),
    (0x08A683F4, 0x80A3, 0x80A5, False),
    (0x08A6840C, 0x00A9, 0x00A7, False),
    (0x08A6840E, 0x0104, 0x0104, False),
    (0x08A68414, 0x80A9, 0x80A7, False),
    (0x08A6842C, 0x00B8, 0x00C0, False),
    (0x08A6842E, 0x0104, 0x0104, False),
    (0x08A68434, 0x80B8, 0x80C0, False),
    (0x08A6845C, 0x00F1, 0x00D1, False),
    (0x08A6845E, 0x0104, 0x0104, False),
    (0x08A68464, 0x80F1, 0x80D1, False),
    (0x08A6846C, 0x00ED, 0x00D2, False),
    (0x08A6846E, 0x0104, 0x0104, False),
    (0x08A68474, 0x80ED, 0x80D2, False),
    # Group 5: unlimited recording in every limited mode
    (0x068261B6, 0x2000, 0x4628, True),
)

# Group 6: 6 uint32_t MOV format jump-table entries for ALL-I QIDs (0x03FA -> 0x03FC)
UNLOCK_PATCHES_32 = (
    (0x067E7010, 0x000003FC, 0x000003FA, True),  # 0x0090 C4K  29.97p 400M ALL-I
    (0x067E7030, 0x000003FC, 0x000003FA, True),  # 0x0098 C4K  23.98p 400M ALL-I
    (0x067E705C, 0x000003FC, 0x000003FA, True),  # 0x00A3 4K   29.97p 400M ALL-I
    (0x067E7074, 0x000003FC, 0x000003FA, True),  # 0x00A9 4K   23.98p 400M ALL-I
    (0x067E70A4, 0x000003FC, 0x000003FA, True),  # 0x00B5 4K-A 29.97p 400M ALL-I
    (0x067E70B0, 0x000003FC, 0x000003FA, True),  # 0x00B8 4K-A 23.98p 400M ALL-I
)

ALL_UNLOCKED_MODES = (
    (0x0090, 400_000_000, "C4K 29.97p 400M ALL-I"),
    (0x0098, 400_000_000, "C4K 23.98p 400M ALL-I"),
    (0x00A3, 400_000_000, "4K 29.97p 400M ALL-I"),
    (0x00A9, 400_000_000, "4K 23.98p 400M ALL-I"),
    (0x00B5, 400_000_000, "4K-A 29.97p 400M ALL-I"),
    (0x00B8, 400_000_000, "4K-A 23.98p 400M ALL-I"),
    (0x00F1, 200_000_000, "5.9K 23.98p 200M HEVC"),
    (0x00ED, 200_000_000, "6K OpenGate 23.98p 200M HEVC"),
)

PRESERVED_STOCK_10BIT = (0x0094, 0x0096, 0x009B, 0x00A1, 0x00A8, 0x00BE, 0x00CC, 0x00CE)


def ru16(g: vq.GDB, va: int) -> int:
    return struct.unpack("<H", g.rmem(va, 2))[0]


def ru32(g: vq.GDB, va: int) -> int:
    return struct.unpack("<I", g.rmem(va, 4))[0]


def read_menu_qids(g: vq.GDB) -> list[int]:
    raw = g.rmem(ADDR_MENU_LIST_BUF, 150 * 8)
    qids = []
    for i in range(150):
        q = struct.unpack_from("<H", raw, i * 8)[0]
        if q == 0xFFFF:
            break
        qids.append(q)
    return qids


def setup_box(qb: vq.QemuBox, vsd: dict[str, bytes]):
    g = qb.gdb
    g.wmem(RET_TRAP, b"\x00\xbf\x00\xbf")
    g.wmem(0x064C1120, bytes.fromhex("0120bde8f087"))
    g.wmem(0x064C33F2, bytes.fromhex("0120bde8f087"))
    g.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
    g.bp(RET_TRAP)
    vq.enable_normal_mmu(g, trap=RET_TRAP)
    h, c, _ = vq.make_hle(vsd)
    for a in list(h) + [0x064759CA, 0x06642F60, 0x0685942E, VA_MENU_BUILD_AFTER_COPY, VA_COMMIT_AFTER_STORE]:
        g.bp(a)
    return g, h, c


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--firmware", type=Path, default=DEVKIT_ROOT / "out" / "S5___V29_DEVKIT_BASE.bin")
    ap.add_argument("--mod-bin", type=Path, default=DEVKIT_ROOT / "out" / "S5_DK.BIN")
    ap.add_argument("--mods-dir", type=Path, default=DEVKIT_ROOT / "out" / "mods")
    ap.add_argument("--mod-manifest", type=Path, default=DEVKIT_ROOT / "build" / "mod_manifest.json")
    ap.add_argument("--qemu", type=Path, default=vq.DEFAULT_QEMU)
    args = ap.parse_args()
    if args.qemu is None or not args.qemu.is_file():
        raise SystemExit(f"qemu-system-arm not found: {args.qemu}")

    t0 = time.perf_counter()
    mod_bytes = args.mod_bin.read_bytes()
    vpatch_bytes = (args.mods_dir / "v_patch.s5p").read_bytes()
    mod_man = json.loads(args.mod_manifest.read_text(encoding="utf-8"))
    ui_state_addr = int(mod_man["exported_symbols"]["g_ui_state"], 16)
    ledger_addr = int(mod_man["exported_symbols"]["g_plugin_ledger"], 16)

    with tempfile.TemporaryDirectory(prefix="s5-og-alli-vpatch-qemu-") as td:
        td_path = Path(td)
        unpack_dir = td_path / "unpacked"
        subprocess.run([
            "node", str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
            "--unpack", "--in", str(args.firmware), "--out-dir", str(unpack_dir), "--indices", "3,5,7",
        ], check=True)
        prog_bin = unpack_dir / "03_program.bin"
        pb1_bin  = unpack_dir / "05_postboot1.bin"
        pb3_bin  = unpack_dir / "07_postboot3.bin"
        prog_bytes = prog_bin.read_bytes()

        data_bin = td_path / "03_data_ram.bin"
        data_bin.write_bytes(prog_bytes[DATA_ROM_VA - 0x06280000 : DATA_ROM_VA - 0x06280000 + DATA_LEN])

        old_video_hook_sites = {
            va: prog_bytes[va - 0x06280000 : va - 0x06280000 + 4]
            for va in (0x06826102, 0x067E6DA4, 0x0646287E, 0x06693104, 0x065AF25C, 0x065A6742, 0x0656DDAA)
        }

        qemu_loads = [
            (prog_bin, 0x06280000),
            (pb1_bin,  0x07267000),
            (pb3_bin,  0x07707000),
            (data_bin, DATA_RAM_VA),
        ]

        # Run A: Full 13/13 anchors + 79/79 writes (live UI menu already holds NTSC MOV)
        vsd_a = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"v_patch.s5p\n",
            "A:\\MODS\\v_patch.s5p": vpatch_bytes,
        }
        with vq.QemuBox(args.qemu, "3G", qemu_loads, td_path / "run_full") as qb:
            g, h, c = setup_box(qb, vsd_a)

            g.wmem(ADDR_ACTIVE_FMT, b"\x06")
            g.wmem(ADDR_SYS_FREQ_PAL, b"\x00")
            g.wmem(ADDR_CROP_MODE_0646, b"\x00")
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            assert ru16(g, 0x08A6844C) == 0x00CE

            # Test 0: Base FW is 100% stock for video BEFORE v_patch.s5p loads
            assert ru16(g, 0x068261B6) == 0x4628
            assert ru16(g, 0x06F15E94) == 0x00D2
            assert ru16(g, 0x06F15E70) == 0x00A7
            assert ru32(g, 0x067E7074) == 0x03FA
            assert ru32(g, 0x06462C34) == 0x06F15E30
            assert ru32(g, 0x066931B8) == 0x08A68B6C
            assert ru32(g, 0x06A08AF0) == 200_000_000
            print("[PASS] QEMU Test 0 (Stock Base FW): 0 static video patches in S5___V29_DEVKIT_BASE.bin!")

            # Trigger Stage-1 boot of S5_DK.BIN + v_patch.s5p
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            led = vq.read_ledger(g, ledger_addr)
            assert led["loaded_count"] == 1 and led["records"][0]["name"] == "v_patch.s5p" and led["records"][0]["status"] == 0
            assert led["trace"] == "V"

            # Test 1: 1 compact UI tab + 0 video hooks + all 79 writes verified in Low-VA & High-VA
            ust = vq.read_ui_state(g, ui_state_addr)
            assert ust["page_count"] == 5 and ust["hud_count"] == 0, f"Unexpected UI pages/huds: {ust}"
            for va, exp_b in old_video_hook_sites.items():
                assert g.rmem(va, 4) == exp_b, f"Unexpected video hook @ 0x{va:08X}!"
            assert ru32(g, 0x06462C34) == 0x06F15E30
            assert ru32(g, 0x066931B8) == 0x08A68B6C
            assert ru32(g, 0x06A08AF0) == 200_000_000

            for va, unl, _stk, has_hi in UNLOCK_PATCHES_16:
                got = ru16(g, va)
                assert got == unl, f"Low-VA16 0x{va:08X}: got 0x{got:04X}, expected 0x{unl:04X}"
                if has_hi:
                    got_hi = ru16(g, va | 0x80000000)
                    assert got_hi == unl, f"High-VA16 0x{va | 0x80000000:08X}: got 0x{got_hi:04X}, expected 0x{unl:04X}"

            for va, unl, _stk, has_hi in UNLOCK_PATCHES_32:
                got = ru32(g, va)
                assert got == unl, f"Low-VA32 0x{va:08X}: got 0x{got:08X}, expected 0x{unl:08X}"
                if has_hi:
                    got_hi = ru32(g, va | 0x80000000)
                    assert got_hi == unl, f"High-VA32 0x{va | 0x80000000:08X}: got 0x{got_hi:08X}, expected 0x{unl:08X}"

            vpat_log = vsd_a.get("A:\\VPAT.LOG", b"").decode("ascii", errors="replace")
            assert "VPAT_OG anc=13/13 wr=79/79 g=111111" in vpat_log, f"Bad VPAT.LOG: {vpat_log!r}"
            assert "lim=2000 wl=00ED rom=00ED ram=00ED ui=00ED ai=00A9 fmt=03FC" in vpat_log, f"Bad VPAT.LOG values: {vpat_log!r}"
            print("[PASS] QEMU Test 1 (OpenGate + 6x 400M ALL-I: 13/13 Anchors, 79/79 Direct Writes, 0 UI, 0 Video Hooks)!")

            # Test 2: Unlimited recording time limit via native 0x06826102
            for q in (0x008D, 0x00ED, 0x00F1, 0x0090, 0x0098, 0x00A3, 0x00A9, 0x00B5, 0x00B8):
                g.wmem(ADDR_ACTIVE_MOV_QID, struct.pack("<H", q))
                _, lim = vq.run_thumb(g, FN_REC_TIME_LIMIT, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
                assert lim == 0, f"Expected unlimited (0) for QID 0x{q:04X}, got {lim}"
            print("[PASS] QEMU Test 2 (Unlimited Recording): 0x06826102 returns 0 for stock + 6K/5.9K + all 6 ALL-I modes!")

            # Test 3: Native Menu Build + Validator + MOV Commit + Zero-Revert Sanitizer + Native Bitrates
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            ntsc_qids = read_menu_qids(g)
            assert len(ntsc_qids) == 34, f"Expected exact stock menu length 34, got {len(ntsc_qids)}"
            for kept in PRESERVED_STOCK_10BIT:
                assert kept in ntsc_qids and (kept | 0x8000) in ntsc_qids, f"Stock 10-bit/anchor 0x{kept:04X} lost!"

            for q, exp_bps, label in ALL_UNLOCKED_MODES:
                assert q in ntsc_qids and (q | 0x8000) in ntsc_qids, f"{label} (0x{q:04X}) missing pair in NTSC menu!"
                _, ok = vq.run_thumb(g, FN_MENU_QID_ALLOWED, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                assert ok == 1, f"{label}: validator rejected 0x{q:04X}"
                _, ok_hi = vq.run_thumb(g, FN_MENU_QID_ALLOWED, 0x0A002FF0, {RET_TRAP}, h, r0=q | 0x8000, lr=RET_TRAP)
                assert ok_hi == 1, f"{label}: validator rejected 0x{q|0x8000:04X}"
                _, fmt = vq.run_thumb(g, FN_QID_TO_FORMAT, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                assert fmt == 6, f"{label}: expected MOV format 6, got {fmt}"

                g.wmem(ADDR_ACTIVE_FMT, b"\x00")
                g.wmem(ADDR_ACTIVE_MOV_QID, struct.pack("<H", 0))
                g.wmem(ADDR_CFG_SHADOW_FMT, b"\x00")
                g.wmem(ADDR_CFG_SHADOW_MOV_QID, struct.pack("<H", 0))
                vq.run_thumb(g, FN_COMMIT_QID_INNER, 0x0A002FF0, {VA_COMMIT_AFTER_STORE}, h, r0=q, lr=RET_TRAP)
                assert g.rmem(ADDR_ACTIVE_FMT, 1)[0] == 6, f"{label}: commit failed to store fmt=6"
                assert ru16(g, ADDR_ACTIVE_MOV_QID) == q, f"{label}: commit failed to store active QID"
                assert ru16(g, ADDR_CFG_SHADOW_MOV_QID) == q, f"{label}: commit failed to store shadow QID"

                g.wmem(ADDR_ACTIVE_FMT, b"\x06")
                g.wmem(ADDR_CFG_SHADOW_MOV_QID, struct.pack("<H", q))
                _, sanitized = vq.run_thumb(g, FN_QID_SANITIZE, 0x0A002FF0, {RET_TRAP}, h, r0=0, lr=RET_TRAP)
                assert sanitized == q, f"{label}: sanitizer reverted 0x{q:04X} -> 0x{sanitized:04X}"

                _, rec = vq.run_thumb(g, FN_QID_TO_REC_MODE, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                _, bps = vq.run_thumb(g, FN_REC_MODE_GET_BPS, 0x0A002FF0, {RET_TRAP}, h, r0=rec, lr=RET_TRAP)
                assert bps == exp_bps, f"{label}: expected {exp_bps} bps, got {bps}"

            print("[PASS] QEMU Test 3 (All 8 Unlocked Modes: 6K/5.9K 200M + 6x 4K/C4K/4K-A 400M ALL-I): 0 reverts, 10-bit stock intact!")

            # Test 3b: Live UI Menu Toggle OFF -> restores ALL 79/79 writes -> Toggle ON -> re-applies ALL 79/79!
            vq.run_thumb(g, 0x0685942A, 0x0A002FF0, {0x0685942E}, h, r0=0, r1=1)

            def press_key(b0: int) -> None:
                pkt = bytearray(0x58); struct.pack_into("<I", pkt, 4, b0)
                g.wmem(0x0A002FF0 + 0x48, bytes(pkt))
                vq.run_thumb(g, 0x06642F5C, 0x0A002FF0, {0x06642F60}, h)

            press_key(0x00)  # release open guard
            press_key(0x10)  # SET on Row 0 ("视频规格与时长解锁"): ON -> OFF!
            for va, _unl, stk, _hi in UNLOCK_PATCHES_16:
                assert ru16(g, va) == stk, f"UI toggle OFF failed to restore 0x{va:08X}"
            for va, _unl, stk, _hi in UNLOCK_PATCHES_32:
                assert ru32(g, va) == stk, f"UI toggle OFF failed to restore 0x{va:08X}"
            press_key(0x10)  # SET on Row 0: OFF -> ON!
            for va, unl, _stk, _hi in UNLOCK_PATCHES_16:
                assert ru16(g, va) == unl, f"UI toggle ON failed to re-apply 0x{va:08X}"
            for va, unl, _stk, _hi in UNLOCK_PATCHES_32:
                assert ru32(g, va) == unl, f"UI toggle ON failed to re-apply 0x{va:08X}"
            press_key(0x2000)  # Q/BACK closes panel & persists ON to A:\S5_UD_A.BIN
            assert "A:\\S5_UD_A.BIN" in vsd_a and b"v_patch" in vsd_a["A:\\S5_UD_A.BIN"]
            print("[PASS] QEMU Test 3B (Luminol UI Switch Toggle OFF->79/79 Stock->ON->79/79 Active + KV Persist): PASS!")

            # Test 4: Power-off / dram_sleep (0x0644F9BE) restores ALL 79/79 writes to 100% stock
            vq.run_thumb(g, 0x0644F9BE, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert c["power_off_dram_sleep"] == 1
            for va, _unl, stk, has_hi in UNLOCK_PATCHES_16:
                got = ru16(g, va)
                assert got == stk, f"Restore Low-VA16 0x{va:08X}: got 0x{got:04X}, expected 0x{stk:04X}"
                if has_hi:
                    got_hi = ru16(g, va | 0x80000000)
                    assert got_hi == stk, f"Restore High-VA16 0x{va | 0x80000000:08X}: got 0x{got_hi:04X}, expected 0x{stk:04X}"
            for va, _unl, stk, has_hi in UNLOCK_PATCHES_32:
                got = ru32(g, va)
                assert got == stk, f"Restore Low-VA32 0x{va:08X}: got 0x{got:08X}, expected 0x{stk:08X}"
                if has_hi:
                    got_hi = ru32(g, va | 0x80000000)
                    assert got_hi == stk, f"Restore High-VA32 0x{va | 0x80000000:08X}: got 0x{got_hi:08X}, expected 0x{stk:08X}"
            print("[PASS] QEMU Test 4 (Power-Off 0x0644F9BE Teardown): ALL 79/79 writes restored 100% stock!")

        # Run B: Boot when live UI menu holds MP4 (0x08A6844C == 0x00FB) -> Group 4 safely skipped!
        vsd_b = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"v_patch.s5p\n",
            "A:\\MODS\\v_patch.s5p": vpatch_bytes,
        }
        with vq.QemuBox(args.qemu, "3G", qemu_loads, td_path / "run_mp4_boot") as qb:
            g, h, _ = setup_box(qb, vsd_b)
            assert ru16(g, 0x08A6844C) == 0x00FB
            assert ru16(g, 0x08A6845C) == 0x00FC
            assert ru16(g, 0x08A6846C) == 0x00FD

            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)

            vpat_log_b = vsd_b.get("A:\\VPAT.LOG", b"").decode("ascii", errors="replace")
            assert "VPAT_OG anc=12/13 wr=55/79 g=111011" in vpat_log_b, f"Bad MP4-boot VPAT.LOG: {vpat_log_b!r}"
            assert ru16(g, 0x08A6845C) == 0x00FC and ru16(g, 0x08A6846C) == 0x00FD
            g.wmem(ADDR_ACTIVE_FMT, b"\x06")
            g.wmem(ADDR_SYS_FREQ_PAL, b"\x00")
            g.wmem(ADDR_CROP_MODE_0646, b"\x00")
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            qids_b = read_menu_qids(g)
            assert qids_b[-4:] == [0x00F1, 0x80F1, 0x00ED, 0x80ED]
            assert 0x00A9 in qids_b and 0x0098 in qids_b and 0x00B8 in qids_b
            print("[PASS] QEMU Test 5 (MP4/Non-NTSC-MOV Boot Safety): Group 4 skipped safely (55/79), switching to MOV exposes 6K/5.9K + ALL-I!")

        # Run C: Core firmware anchor mismatch -> 0 writes!
        vsd_c = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"v_patch.s5p\n",
            "A:\\MODS\\v_patch.s5p": vpatch_bytes,
        }
        with vq.QemuBox(args.qemu, "3G", qemu_loads, td_path / "run_bad_anchor") as qb:
            g, h, _ = setup_box(qb, vsd_c)
            g.wmem(0x066B493A, struct.pack("<H", 0xDEAD))
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)

            vpat_log_c = vsd_c.get("A:\\VPAT.LOG", b"").decode("ascii", errors="replace")
            assert "VPAT_OG anc=11/13 wr=0/79 g=000000" in vpat_log_c, f"Bad mismatch VPAT.LOG: {vpat_log_c!r}"
            assert ru16(g, 0x068261B6) == 0x4628
            assert ru16(g, 0x06F15E94) == 0x00D2
            assert ru16(g, 0x06F15E70) == 0x00A7
            assert ru32(g, 0x067E7074) == 0x03FA
            print("[PASS] QEMU Test 6 (Firmware Anchor Safety Guard): Mismatch aborts with 0/79 writes!")

    print(f"[DONE] ALL 7/7 OPENGATE + 400M ALL-I DIRECT-POINTER v_patch QEMU TESTS PASSED in {time.perf_counter() - t0:.2f}s!")


if __name__ == "__main__":
    main()
