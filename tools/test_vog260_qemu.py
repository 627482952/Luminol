#!/usr/bin/env python3
"""Real Cortex-A7 QEMU E2E Verification for Fused Video Unlock + 265M OpenGate Plugin (v_og260.s5p).

Proves against real decrypted stock MC801 V2.90 03_program.bin + 05_postboot1.bin + 07_postboot3.bin:
  0. Pre-load Base FW is 100% stock for video (0 static patches, 0x067E6DD8=0x03FA, VBV2=182400).
  1. Instant Live NTSC Menu Sync on lazy boot (without needing MOV<->MP4 toggle!):
     11/11 core anchors, 13/13 0x067E6DD8 format-table data writes (Low-VA & High-VA), 6/6 clean
     chained hooks (0 hook on 0x067E6DA4!), table pointers untouched, 0x08A6836C expands 34 -> 64
     (<= 92 hard cap, 0x08A68654 next table untouched!), 100% stock 8-bit & 10-bit modes preserved,
     0x0104 visibility set immediately, VBV2 synced, and A:\\VOG260.LOG readback verified.
  2. Full Native Stock Firmware Execution for ALL 17 NTSC Unlocked Modes:
     5.4K OG 29.97p (0x00F0 -> 265M), 5.9K 29.97p (0x00F4 -> 265M), 6K OG 23.98p (0x00ED -> 200M stock!),
     5.9K 23.98p (0x00F1 -> 200M), 6x 4K/C4K/4K-A 400M ALL-I, 3x FHD 200M ALL-I, 4x Extra MOV:
     validator, format=6, commit, 0-revert sanitizer, rec_bps, rcp_prof/rc12 immutability,
     unlimited recording (0x06826102 -> 0 + 0x08CC2048 0x707 -> 0x57E3F), and HDMI RAW block.
  3. Full PAL Support (5.4K OG 25p 210M, 5.9K 25p 210M, PAL Extra) + strict NTSC/PAL isolation.
  4. Live Luminol UI Toggles (Master OFF/ON, Bitrate 265M/200M/250M/265M, OpenGate OFF/ON,
     ALL-I OFF/ON, Refresh Action) + instant RAM sync + unified A/B KV persistence.
  5. Power-off / dram_sleep (0x0644F9BE) restores 100% of hooks, format words, VBV2, & live menu!
  6. MP4/Non-MOV Boot Safety: skips live 0x08A6836C safely without corrupting MP4; switching to
     MOV via FN_MENU_BUILD immediately exposes all 64 NTSC MOV entries.
  7. Core Firmware Anchor Mismatch Guard: aborts with 0 hooks and 0 RAM writes.
  8. Mutual-Exclusion Guard vs standalone v_patch.s5p: detects CONFLICT_VPATCH and skips cleanly.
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

K_LEFT   = 0x00000001
K_RIGHT  = 0x00000002
K_UP     = 0x00000004
K_DOWN   = 0x00000008
K_CENTER = 0x00000010
K_BACK   = 0x00000020

FN_REC_TIME_LIMIT        = 0x06826102
FN_QID_TO_FORMAT         = 0x067E6DA4
FN_COMMIT_QID_INNER      = 0x067E71DC
VA_COMMIT_AFTER_STORE    = 0x067E72D8
FN_MENU_BUILD            = 0x066930B6
VA_MENU_BUILD_AFTER_COPY = 0x06693108
FN_MENU_UPDATE_VIS       = 0x06693126
VA_MENU_VIS_DONE         = 0x0669316C
FN_MENU_QID_ALLOWED      = 0x064629B2
FN_QID_SANITIZE          = 0x066B777E
FN_QID_TO_REC_MODE       = 0x06825296
FN_REC_MODE_GET_BPS      = 0x0656DDAA
FN_RCP_PROF              = 0x065AF25C
FN_RCP_RC12              = 0x065A6742

ADDR_ACTIVE_FMT          = 0x08CC4B76
ADDR_CFG_SHADOW_FMT      = 0x062AF0F6
ADDR_ACTIVE_MOV_QID      = 0x08CC553A
ADDR_CFG_SHADOW_MOV_QID  = 0x062AFABA
ADDR_SYS_FREQ_PAL        = 0x08CC59EC
ADDR_HDMI_RAW_EN         = 0x08CC59E6
ADDR_CROP_MODE_0646      = 0x08CC5485
ADDR_REC_MAX_SEC         = 0x08CC2048
ADDR_MENU_LIST_BUF       = 0x08A6836C
ADDR_NEXT_MENU_TBL       = 0x08A68654

DATA_ROM_VA = 0x070879B8
DATA_RAM_VA = 0x08A67000
DATA_LEN    = 0x00054FA4

VBV2_ADDRS = (0x069C0FC4, 0x069C1710, 0x069C1E5C, 0x069C25A8, 0x069C2CF4, 0x069C3440)

FMT_PATCH_ADDRS_ALLI = (
    0x067E7010, 0x067E7030, 0x067E705C, 0x067E7074, 0x067E70A4, 0x067E70B0,
    0x067E70C0, 0x067E70F8, 0x067E7110,
)
FMT_PATCH_ADDRS_EXTRA = (0x067E7088, 0x067E708C, 0x067E70A0, 0x067E70AC)
FMT_PATCH_ADDRS_ALL = FMT_PATCH_ADDRS_ALLI + FMT_PATCH_ADDRS_EXTRA

NTSC_UNLOCKED_MODES = (
    (0x00F0, 265_000_000, False, "5.4K OpenGate 29.97p 265M HEVC"),
    (0x00ED, 200_000_000, False, "6K OpenGate 23.98p 200M HEVC (stock!)"),
    (0x00F4, 265_000_000, False, "5.9K 29.97p 265M HEVC"),
    (0x00F1, 200_000_000, False, "5.9K 23.98p 200M HEVC"),
    (0x0090, 400_000_000, True,  "C4K 29.97p 400M ALL-I"),
    (0x0098, 400_000_000, True,  "C4K 23.98p 400M ALL-I"),
    (0x00A3, 400_000_000, True,  "4K 29.97p 400M ALL-I"),
    (0x00A9, 400_000_000, True,  "4K 23.98p 400M ALL-I"),
    (0x00B5, 400_000_000, True,  "4K-A 29.97p 400M ALL-I"),
    (0x00B8, 400_000_000, True,  "4K-A 23.98p 400M ALL-I"),
    (0x00BC, 200_000_000, True,  "FHD 59.94p 200M ALL-I"),
    (0x00CA, 200_000_000, True,  "FHD 29.97p 200M ALL-I"),
    (0x00D0, 200_000_000, True,  "FHD 23.98p 200M ALL-I"),
    (0x008B, 200_000_000, True,  "C4K 59.94p 200M"),
    (0x00AE, 200_000_000, True,  "4K-A 59.94p 200M"),
    (0x00B4, 150_000_000, True,  "4K-A 29.97p 150M 10-bit"),
    (0x00B7, 150_000_000, True,  "4K-A 23.98p 150M 10-bit"),
)

PAL_UNLOCKED_MODES = (
    (0x00EF, 210_000_000, False, "5.4K OpenGate 25.00p 210M HEVC"),
    (0x00F3, 210_000_000, False, "5.9K 25.00p 210M HEVC"),
    (0x008C, 200_000_000, True,  "C4K 50.00p 200M"),
    (0x00AF, 200_000_000, True,  "4K-A 50.00p 200M"),
)

STOCK_NTSC_8BIT_PRESERVED = (0x0095, 0x0097, 0x009F, 0x00A5, 0x00A7, 0x00C0, 0x00D1, 0x00D2)
STOCK_NTSC_10BIT_PRESERVED = (0x0092, 0x0094, 0x0096, 0x009B, 0x00A1, 0x00A8, 0x00BE, 0x00CC, 0x00CE)


def ru16(g: vq.GDB, va: int) -> int:
    return struct.unpack("<H", g.rmem(va, 2))[0]


def ru32(g: vq.GDB, va: int) -> int:
    return struct.unpack("<I", g.rmem(va, 4))[0]


def read_menu_entries(g: vq.GDB) -> list[tuple[int, int]]:
    raw = g.rmem(ADDR_MENU_LIST_BUF, 93 * 8)
    out = []
    for i in range(93):
        q, vis = struct.unpack_from("<HH", raw, i * 8)
        if q == 0xFFFF:
            break
        out.append((q, vis))
    return out


def setup_box(qb: vq.QemuBox, vsd: dict[str, bytes]):
    g = qb.gdb
    g.wmem(RET_TRAP, b"\x00\xbf\x00\xbf")
    g.wmem(0x064C1120, bytes.fromhex("0120bde8f087"))
    g.wmem(0x064C33F2, bytes.fromhex("0120bde8f087"))
    g.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
    g.bp(RET_TRAP)
    vq.enable_normal_mmu(g, trap=RET_TRAP)
    h, c, _ = vq.make_hle(vsd)
    for a in list(h) + [
        0x064759CA, 0x06642F60, 0x0685942E,
        VA_MENU_BUILD_AFTER_COPY, VA_MENU_VIS_DONE, VA_COMMIT_AFTER_STORE,
    ]:
        g.bp(a)
    return g, h, c


def main() -> None:
    ap = vq.add_common_qemu_args(
        argparse.ArgumentParser(description="Real Cortex-A7 QEMU E2E test for fused v_og260.s5p")
    )
    args = ap.parse_args()
    qemu_bin = vq.resolve_qemu_bin(args.qemu)

    t0 = time.perf_counter()
    mod_bytes = args.mod_bin.read_bytes()
    vog_bytes = (args.mods_dir / "v_og260.s5p").read_bytes()
    vpatch_bytes = (args.mods_dir / "v_patch.s5p").read_bytes()
    mod_man = json.loads(args.mod_manifest.read_text(encoding="utf-8"))
    ledger_addr = int(mod_man["exported_symbols"]["g_plugin_ledger"], 16)

    with tempfile.TemporaryDirectory(prefix="s5-vog260-qemu-") as td:
        td_path = Path(td)
        unpack_dir = td_path / "unpacked"
        subprocess.run([
            "node", str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
            "--unpack", "--in", str(args.firmware), "--out-dir", str(unpack_dir), "--indices", "3,5,7",
        ], check=True)
        prog_bin = unpack_dir / "03_program.bin"
        pb1_bin = unpack_dir / "05_postboot1.bin"
        pb3_bin = unpack_dir / "07_postboot3.bin"
        prog_bytes = prog_bin.read_bytes()

        data_bin = td_path / "03_data_ram.bin"
        data_bin.write_bytes(prog_bytes[DATA_ROM_VA - 0x06280000 : DATA_ROM_VA - 0x06280000 + DATA_LEN])

        hook_sites = {
            va: prog_bytes[va - 0x06280000 : va - 0x06280000 + 4]
            for va in (0x06826102, 0x0646287E, 0x06693104, 0x065AF25C, 0x065A6742, 0x0656DDAA)
        }
        stock_fmt_fn_6b = prog_bytes[FN_QID_TO_FORMAT - 0x06280000 : FN_QID_TO_FORMAT - 0x06280000 + 6]

        qemu_loads = [
            (prog_bin, 0x06280000),
            (pb1_bin,  0x07267000),
            (pb3_bin,  0x07707000),
            (data_bin, DATA_RAM_VA),
        ]

        # ----------------------------------------------------------------------
        # Run A: Full NTSC + PAL + UI Toggles + KV Persist + Power-Off Teardown
        # ----------------------------------------------------------------------
        vsd_a = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"v_og260.s5p\n",
            "A:\\MODS\\v_og260.s5p": vog_bytes,
        }
        with vq.QemuBox(qemu_bin, "3G", qemu_loads, td_path / "run_full") as qb:
            g, h, c = setup_box(qb, vsd_a)

            # Simulate real camera state AFTER boot (before Luminol lazy load):
            # NTSC MOV menu built (34 entries) AND visibility evaluated (0x0104 / 0x0102)!
            g.wmem(ADDR_ACTIVE_FMT, b"\x06")
            g.wmem(ADDR_SYS_FREQ_PAL, b"\x00")
            g.wmem(ADDR_HDMI_RAW_EN, b"\x00")
            g.wmem(ADDR_CROP_MODE_0646, b"\x00")
            g.wmem(ADDR_REC_MAX_SEC, struct.pack("<I", 0x707))
            next_tbl_before = g.rmem(ADDR_NEXT_MENU_TBL, 32)

            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            vq.run_thumb(g, FN_MENU_UPDATE_VIS, 0x0A002FF0, {VA_MENU_VIS_DONE}, h, lr=RET_TRAP)
            pre_entries = read_menu_entries(g)
            assert len(pre_entries) == 34 and pre_entries[0] == (0x0092, 0x0104), f"Pre-boot menu unexpected: {pre_entries[:4]}"

            # Test 0: Verify 100% stock Base FW
            assert ru16(g, 0x068261B6) == 0x4628
            for va in FMT_PATCH_ADDRS_ALL:
                assert ru32(g, va) == 0x03FA
            for va in VBV2_ADDRS:
                assert ru32(g, va) == 182400
            assert ru32(g, 0x06462C34) == 0x06F15E30
            assert ru32(g, 0x066931B8) == 0x08A68B6C
            print("[PASS] QEMU Test 0 (Stock Base FW): 0 static video patches, stock fmt/VBV2/pointers OK!")

            # Trigger Stage-1 boot of S5_DK.BIN + v_og260.s5p
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            led = vq.read_ledger(g, ledger_addr)
            assert led["loaded_count"] == 1 and led["records"][0]["name"] == "v_og260.s5p" and led["records"][0]["status"] == 0
            assert led["trace"] == "V"

            # Test 1: Instant Live NTSC Menu Sync (WITHOUT calling FN_MENU_BUILD!) + Data Patches + Log
            assert g.rmem(FN_QID_TO_FORMAT, 6) == stock_fmt_fn_6b, "0x067E6DA4 must NOT be hooked!"
            assert ru16(g, 0x068261B6) == 0x4628, "0x068261B6 must stay stock (rec_limit uses clean hook)!"
            assert ru32(g, 0x06462C34) == 0x06F15E30 and ru32(g, 0x066931B8) == 0x08A68B6C
            assert g.rmem(ADDR_NEXT_MENU_TBL, 32) == next_tbl_before, "Overflowed into 0x08A68654!"

            for va in FMT_PATCH_ADDRS_ALL:
                assert ru32(g, va) == 0x03FC, f"Low-VA fmt 0x{va:08X} not 0x03FC"
                assert ru32(g, va | 0x80000000) == 0x03FC, f"High-VA fmt 0x{va|0x80000000:08X} not 0x03FC"

            vbv_expected = [265 * 977, 210 * 977, 265 * 977, 210 * 977, 200 * 977, 200 * 977]
            for va, exp_v in zip(VBV2_ADDRS, vbv_expected):
                assert ru32(g, va) == exp_v, f"VBV2 Low-VA 0x{va:08X}: {ru32(g, va)} != {exp_v}"
                assert ru32(g, va | 0x80000000) == exp_v, f"VBV2 High-VA 0x{va|0x80000000:08X} mismatch"

            live_entries = read_menu_entries(g)
            live_qids = [q for q, _ in live_entries]
            live_vis = dict(live_entries)
            assert len(live_entries) == 64, f"Expected 64 instant NTSC live entries (34+30), got {len(live_entries)}"
            for kept in STOCK_NTSC_8BIT_PRESERVED + STOCK_NTSC_10BIT_PRESERVED:
                assert kept in live_qids and (kept | 0x8000) in live_qids, f"Stock mode 0x{kept:04X} lost!"
            for q, _bps, has_crop, label in NTSC_UNLOCKED_MODES:
                assert q in live_vis and live_vis[q] == 0x0104, f"Instant live {label} (0x{q:04X}) missing or not visible: {live_vis.get(q)}"
                if has_crop:
                    assert (q | 0x8000) in live_vis, f"Crop pair missing for {label}"

            log_a = vsd_a.get("A:\\VOG260.LOG", b"").decode("ascii", errors="replace")
            assert "VOG260 anc=11/11 hk=6/6 fmt=13/13" in log_a, f"Bad VOG260.LOG: {log_a!r}"
            assert "live=NTSC(64) br=265M vbv2=258905 fmtA9=03FC og=1 ai=1" in log_a, f"Bad VOG260.LOG body: {log_a!r}"
            print("[PASS] QEMU Test 1 (Instant Live Sync 34->64 + 11/11 Anchors + 13/13 Fmt + 6/6 Hooks + VBV2 + VOG260.LOG): PASS!")

            # Test 2: Full Native Stock Execution for ALL 17 NTSC Unlocked Modes + Rate Control + Unlimited Time
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            rebuilt_qids = [q for q, _ in read_menu_entries(g)]
            assert len(rebuilt_qids) == 64, f"FN_MENU_BUILD expected 64 entries, got {len(rebuilt_qids)}"

            for q, exp_bps, has_crop, label in NTSC_UNLOCKED_MODES:
                assert q in rebuilt_qids, f"{label} missing after FN_MENU_BUILD"
                _, ok = vq.run_thumb(g, FN_MENU_QID_ALLOWED, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                assert ok == 1, f"{label}: validator rejected 0x{q:04X}"
                _, ok_hi = vq.run_thumb(g, FN_MENU_QID_ALLOWED, 0x0A002FF0, {RET_TRAP}, h, r0=q | 0x8000, lr=RET_TRAP)
                assert ok_hi == (1 if has_crop else 0), f"{label}: crop validator expected {1 if has_crop else 0}, got {ok_hi}"
                _, fmt = vq.run_thumb(g, FN_QID_TO_FORMAT, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                assert fmt == 6, f"{label}: expected fmt=6, got {fmt}"

                g.wmem(ADDR_ACTIVE_FMT, b"\x00")
                g.wmem(ADDR_ACTIVE_MOV_QID, struct.pack("<H", 0))
                g.wmem(ADDR_CFG_SHADOW_FMT, b"\x00")
                g.wmem(ADDR_CFG_SHADOW_MOV_QID, struct.pack("<H", 0))
                vq.run_thumb(g, FN_COMMIT_QID_INNER, 0x0A002FF0, {VA_COMMIT_AFTER_STORE}, h, r0=q, lr=RET_TRAP)
                assert g.rmem(ADDR_ACTIVE_FMT, 1)[0] == 6 and ru16(g, ADDR_ACTIVE_MOV_QID) == q

                g.wmem(ADDR_ACTIVE_FMT, b"\x06")
                g.wmem(ADDR_CFG_SHADOW_MOV_QID, struct.pack("<H", q))
                _, sanitized = vq.run_thumb(g, FN_QID_SANITIZE, 0x0A002FF0, {RET_TRAP}, h, r0=0, lr=RET_TRAP)
                assert sanitized == q, f"{label}: sanitizer reverted 0x{q:04X} -> 0x{sanitized:04X}"

                _, rec = vq.run_thumb(g, FN_QID_TO_REC_MODE, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                _, bps = vq.run_thumb(g, FN_REC_MODE_GET_BPS, 0x0A002FF0, {RET_TRAP}, h, r0=rec, lr=RET_TRAP)
                assert bps == exp_bps, f"{label} (rec=0x{rec:04X}): expected {exp_bps} bps, got {bps}"

                g.wmem(ADDR_REC_MAX_SEC, struct.pack("<I", 0x707))
                _, lim = vq.run_thumb(g, FN_REC_TIME_LIMIT, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
                assert lim == 0 and ru32(g, ADDR_REC_MAX_SEC) == 0x57E3F, f"{label}: rec_limit failed"

            # Verify immutable rcp_prof & rcp_rc12 for 0x1054..0x1059
            _, p_1054 = vq.run_thumb(g, FN_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1054, lr=RET_TRAP)
            _, p_1056 = vq.run_thumb(g, FN_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1056, lr=RET_TRAP)
            _, p_1056_b = vq.run_thumb(g, FN_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1056, lr=RET_TRAP)
            _, p_1055 = vq.run_thumb(g, FN_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1055, lr=RET_TRAP)
            _, p_1059 = vq.run_thumb(g, FN_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1059, lr=RET_TRAP)
            assert p_1056 == p_1056_b, "Profile slot must be permanently immutable!"
            assert ru32(g, p_1054 + 6 * 4) == 265_000_000 and ru32(g, p_1054 + 18 * 4) == 265_000_000 and ru32(g, p_1054 + 17 * 4) == 0
            assert ru32(g, p_1056 + 6 * 4) == 265_000_000 and ru32(g, p_1055 + 6 * 4) == 210_000_000
            assert ru32(g, p_1059 + 6 * 4) == 200_000_000 and ru32(g, p_1059 + 18 * 4) == 200_000_000
            _, rc_1056 = vq.run_thumb(g, FN_RCP_RC12, 0x0A002FF0, {RET_TRAP}, h, r0=0x1056, lr=RET_TRAP)
            rc_w = struct.unpack("<4I", g.rmem(rc_1056, 16))
            assert rc_w[0] == 273279 and rc_w[1] == 245951, f"rc12 mismatch: {rc_w}"

            # Exercise REAL stock 30-min (0x707) branch of 0x06826102 (0x066C1C46=1, 0x064502F4=1)
            # so stock writes 0x707 into 0x08CC2048 and v_og260 genuinely upgrades 0x707 -> 0x57E3F!
            h[0x066C1C46] = lambda gdb: gdb.wreg(0, 1)
            h[0x064502F4] = lambda gdb: gdb.wreg(0, 1)
            g.bp(0x066C1C46)
            g.bp(0x064502F4)
            g.wmem(ADDR_REC_MAX_SEC, struct.pack("<I", 0))
            _, lim_30m = vq.run_thumb(g, FN_REC_TIME_LIMIT, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert lim_30m == 0 and ru32(g, ADDR_REC_MAX_SEC) == 0x57E3F, "30-min rec_limit upgrade failed!"

            # HDMI RAW safety guard
            g.wmem(ADDR_HDMI_RAW_EN, b"\x01")
            _, raw_ok = vq.run_thumb(g, FN_MENU_QID_ALLOWED, 0x0A002FF0, {RET_TRAP}, h, r0=0x00F0, lr=RET_TRAP)
            assert raw_ok == 0, "HDMI RAW must block unlocked modes!"
            g.wmem(ADDR_HDMI_RAW_EN, b"\x00")
            print("[PASS] QEMU Test 2 (All 17 NTSC Modes: 5.4K/5.9K 265M + 6K OG Stock 200M + 6x 400M ALL-I + 3x FHD ALL-I + HDMI RAW Guard): PASS!")

            # Test 3: Full PAL Support + Strict NTSC/PAL Isolation
            g.wmem(ADDR_SYS_FREQ_PAL, b"\x01")
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            pal_qids = [q for q, _ in read_menu_entries(g)]
            assert len(pal_qids) == 28, f"Expected 28 PAL entries (22+6), got {len(pal_qids)}"
            for q, exp_bps, has_crop, label in PAL_UNLOCKED_MODES:
                assert q in pal_qids, f"PAL {label} missing"
                _, ok = vq.run_thumb(g, FN_MENU_QID_ALLOWED, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                assert ok == 1, f"PAL {label} rejected"
                _, fmt = vq.run_thumb(g, FN_QID_TO_FORMAT, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                assert fmt == 6, f"PAL {label} fmt != 6"
                _, rec = vq.run_thumb(g, FN_QID_TO_REC_MODE, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                _, bps = vq.run_thumb(g, FN_REC_MODE_GET_BPS, 0x0A002FF0, {RET_TRAP}, h, r0=rec, lr=RET_TRAP)
                assert bps == exp_bps, f"PAL {label}: expected {exp_bps}, got {bps}"
            # NTSC modes MUST be rejected in PAL mode!
            for ntsc_q in (0x00F0, 0x00F4, 0x00ED, 0x0090):
                _, ok = vq.run_thumb(g, FN_MENU_QID_ALLOWED, 0x0A002FF0, {RET_TRAP}, h, r0=ntsc_q, lr=RET_TRAP)
                assert ok == 0, f"NTSC 0x{ntsc_q:04X} leaked into PAL!"
            g.wmem(ADDR_SYS_FREQ_PAL, b"\x00")
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            vq.run_thumb(g, FN_MENU_UPDATE_VIS, 0x0A002FF0, {VA_MENU_VIS_DONE}, h, lr=RET_TRAP)
            print("[PASS] QEMU Test 3 (PAL 5.4K/5.9K 210M + PAL Extra + Strict NTSC/PAL Isolation): PASS!")

            # Test 4: Live UI Menu Toggles (Master, Bitrate, OpenGate, ALL-I, Refresh + KV Persist)
            vq.run_thumb(g, 0x0685942A, 0x0A002FF0, {0x0685942E}, h, r0=0, r1=1)

            def key(b0: int) -> None:
                pkt = bytearray(0x58)
                struct.pack_into("<I", pkt, 4, b0)
                g.wmem(0x0A002FF0 + 0x48, bytes(pkt))
                vq.run_thumb(g, 0x06642F5C, 0x0A002FF0, {0x06642F60}, h)

            key(0x00)
            # Row 0: Master toggle ON -> OFF
            key(K_CENTER); key(0x00)
            assert len(read_menu_entries(g)) == 34, "Master OFF must immediately restore live menu to 34!"
            assert all(ru32(g, va) == 0x03FA for va in FMT_PATCH_ADDRS_ALL), "Master OFF must restore 13/13 fmt words!"
            assert all(ru32(g, va) == 182400 for va in VBV2_ADDRS), "Master OFF must restore VBV2 to 182400!"
            assert ru32(g, ADDR_REC_MAX_SEC) == 0x707, "Master OFF must restore 0x08CC2048 back to 0x707!"
            # Master OFF -> ON
            key(K_CENTER); key(0x00)
            assert len(read_menu_entries(g)) == 64
            assert all(ru32(g, va) == 0x03FC for va in FMT_PATCH_ADDRS_ALL)
            assert ru32(g, VBV2_ADDRS[0]) == 265 * 977

            # Row 1: Bitrate 265M (2) -> 200M (0) -> 250M (1) -> 265M (2)
            key(K_DOWN); key(0x00)
            key(K_CENTER); key(0x00)  # -> 200M
            assert all(ru32(g, va) == 182400 for va in VBV2_ADDRS), "200M tier must restore VBV2 to stock 182400!"
            _, p_200 = vq.run_thumb(g, FN_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1056, lr=RET_TRAP)
            assert ru32(g, p_200 + 6 * 4) == 200_000_000 and ru32(g, p_200 + 18 * 4) == 192_000_000
            key(K_CENTER); key(0x00)  # -> 250M
            assert ru32(g, VBV2_ADDRS[0]) == 250 * 977 and ru32(g, VBV2_ADDRS[1]) == 210 * 977
            _, p_250 = vq.run_thumb(g, FN_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1056, lr=RET_TRAP)
            assert ru32(g, p_250 + 6 * 4) == 250_000_000 and p_250 != p_1056
            key(K_CENTER); key(0x00)  # -> 265M
            assert ru32(g, VBV2_ADDRS[0]) == 265 * 977

            # Row 2: OpenGate toggle ON -> OFF -> ON
            key(K_DOWN); key(0x00)
            key(K_CENTER); key(0x00)
            q_no_og = [q for q, _ in read_menu_entries(g)]
            assert len(q_no_og) == 62 and 0x00F0 not in q_no_og and 0x00ED not in q_no_og
            key(K_CENTER); key(0x00)
            assert len(read_menu_entries(g)) == 64

            # Row 3: ALL-I toggle ON -> OFF -> ON
            key(K_DOWN); key(0x00)
            key(K_CENTER); key(0x00)
            q_no_ai = [q for q, _ in read_menu_entries(g)]
            assert len(q_no_ai) == 46 and 0x0090 not in q_no_ai and 0x00A9 not in q_no_ai
            assert all(ru32(g, va) == 0x03FA for va in FMT_PATCH_ADDRS_ALLI)
            assert all(ru32(g, va) == 0x03FC for va in FMT_PATCH_ADDRS_EXTRA)
            key(K_CENTER); key(0x00)
            assert len(read_menu_entries(g)) == 64
            assert all(ru32(g, va) == 0x03FC for va in FMT_PATCH_ADDRS_ALL)

            # Row 6: Refresh Action
            for _ in range(3):
                key(K_DOWN); key(0x00)
            vsd_a.pop("A:\\VOG260.LOG", None)
            key(K_CENTER); key(0x00)
            assert "A:\\VOG260.LOG" in vsd_a

            # Close & persist KV
            key(0x2000)
            assert "A:\\S5_UD_A.BIN" in vsd_a and b"v_og260" in vsd_a["A:\\S5_UD_A.BIN"]
            print("[PASS] QEMU Test 4 (UI Toggles: Master / Bitrate 200-250-265M / OpenGate / ALL-I / Refresh + KV Persist): PASS!")

            # Test 5: Power-Off dram_sleep (0x0644F9BE) restores 100% stock
            vq.run_thumb(g, 0x0644F9BE, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert c["power_off_dram_sleep"] == 1
            for va, exp_b in hook_sites.items():
                assert g.rmem(va, 4) == exp_b, f"Hook @ 0x{va:08X} not restored on dram_sleep!"
            for va in FMT_PATCH_ADDRS_ALL:
                assert ru32(g, va) == 0x03FA and ru32(g, va | 0x80000000) == 0x03FA
            for va in VBV2_ADDRS:
                assert ru32(g, va) == 182400 and ru32(g, va | 0x80000000) == 182400
            assert len(read_menu_entries(g)) == 34, "Live menu not truncated back to 34 on dram_sleep!"
            assert g.rmem(ADDR_NEXT_MENU_TBL, 32) == next_tbl_before
            print("[PASS] QEMU Test 5 (Power-Off 0x0644F9BE Teardown): ALL 6 hooks + 13 fmt + 6 VBV2 + live menu 100% stock!")

        # ----------------------------------------------------------------------
        # Run B: MP4 Boot Safety (live UI menu does NOT hold NTSC/PAL MOV)
        # ----------------------------------------------------------------------
        vsd_b = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"v_og260.s5p\n",
            "A:\\MODS\\v_og260.s5p": vog_bytes,
        }
        with vq.QemuBox(qemu_bin, "3G", qemu_loads, td_path / "run_mp4_boot") as qb:
            g, h, _ = setup_box(qb, vsd_b)
            assert ru16(g, 0x08A6844C) == 0x00FB and ru16(g, 0x08A6845C) == 0x00FC
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            log_b = vsd_b.get("A:\\VOG260.LOG", b"").decode("ascii", errors="replace")
            assert "VOG260 anc=11/11 hk=6/6 fmt=13/13" in log_b and "live=SKIP(0)" in log_b, f"Bad MP4 log: {log_b!r}"
            assert ru16(g, 0x08A6845C) == 0x00FC and ru16(g, 0x08A6846C) == 0x00FD

            # Switching to NTSC MOV immediately exposes all 64 entries!
            g.wmem(ADDR_ACTIVE_FMT, b"\x06")
            g.wmem(ADDR_SYS_FREQ_PAL, b"\x00")
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            assert len(read_menu_entries(g)) == 64
            print("[PASS] QEMU Test 6 (MP4 Boot Safety): live=SKIP(0), MP4 untouched, switching to MOV exposes 64 entries!")

        # ----------------------------------------------------------------------
        # Run C: Core Firmware Anchor Mismatch Guard -> 0 hooks, 0 writes
        # ----------------------------------------------------------------------
        vsd_c = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"v_og260.s5p\n",
            "A:\\MODS\\v_og260.s5p": vog_bytes,
        }
        with vq.QemuBox(qemu_bin, "3G", qemu_loads, td_path / "run_bad_anchor") as qb:
            g, h, _ = setup_box(qb, vsd_c)
            g.wmem(0x066B493A, struct.pack("<H", 0xDEAD))
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            log_c = vsd_c.get("A:\\VOG260.LOG", b"").decode("ascii", errors="replace")
            assert "VOG260 anc=10/11 hk=0/6 fmt=0/13" in log_c, f"Bad mismatch log: {log_c!r}"
            for va, exp_b in hook_sites.items():
                assert g.rmem(va, 4) == exp_b
            assert all(ru32(g, va) == 0x03FA for va in FMT_PATCH_ADDRS_ALL)
            assert all(ru32(g, va) == 182400 for va in VBV2_ADDRS)
            print("[PASS] QEMU Test 7 (Core Firmware Anchor Guard): mismatch aborts with 0/6 hooks & 0 writes!")

        # ----------------------------------------------------------------------
        # Run D: Mutual-Exclusion Guard when standalone v_patch.s5p is ALSO listed
        # ----------------------------------------------------------------------
        vsd_d = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"v_patch.s5p\nv_og260.s5p\n",
            "A:\\MODS\\v_patch.s5p": vpatch_bytes,
            "A:\\MODS\\v_og260.s5p": vog_bytes,
        }
        with vq.QemuBox(qemu_bin, "3G", qemu_loads, td_path / "run_conflict_vpatch") as qb:
            g, h, _ = setup_box(qb, vsd_d)
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            log_d = vsd_d.get("A:\\VOG260.LOG", b"").decode("ascii", errors="replace")
            assert "hk=0/6 fmt=0/13 CONFLICT_VPATCH" in log_d, f"Expected CONFLICT_VPATCH in log: {log_d!r}"
            for va, exp_b in hook_sites.items():
                assert g.rmem(va, 4) == exp_b, f"v_og260 must install 0 hooks when v_patch is active!"
            assert all(ru32(g, va) == 182400 for va in VBV2_ADDRS)
            print("[PASS] QEMU Test 8 (v_patch Mutual-Exclusion Guard): CONFLICT_VPATCH detected, 0 hooks / 0 collision!")

    print(f"[DONE] ALL 9/9 FUSED v_og260.s5p QEMU E2E TESTS PASSED in {time.perf_counter() - t0:.2f}s!")


if __name__ == "__main__":
    main()
