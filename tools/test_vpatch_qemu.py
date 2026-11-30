#!/usr/bin/env python3
"""Real QEMU Cortex-A7 E2E Verification for Headless OpenGate v_patch.s5p (Lumix Tool 19-hw method).

Boots STOCK-video S5___V29_DEVKIT_BASE.bin + SD S5_DK.BIN + MODS/LIST.TXT (v_patch.s5p)
and proves:
  0. Pre-load Base FW is 100% stock for video (0x068261B6=0x4628, stock whitelist/templates, 200M bitrate).
  1. Full 13/13 anchor verification + 19/19 direct pointer halfword writes (exact Lumix Tool /
     rileydeacon/s5-unlocker table), 0 UI tabs/HUDs, 0 video function hooks, Low-VA & High-VA
     (0x86../0x87..) cache coherence, and A:\\VPAT.LOG readback.
  2. Native 0x06826102 returns 0 (unlimited recording time) for stock + 6K/5.9K modes.
  3. Native 0x066930B6 / 0x064629B2 / 0x067E6DA4 / 0x067E71DC / 0x066B777E: 6K Open Gate
     (0x00ED/0x80ED) and 5.9K 16:9 (0x00F1/0x80F1) appear in NTSC MOV menu, pass validator,
     commit format=6, and survive sanitizer with 0 reverts.
  4. Power-off / dram_sleep (0x0644F9BE) restores ALL 19 halfwords back to 100% stock!
  5. Booting while live UI table holds non-NTSC-MOV data (e.g. MP4, 0x08A6844C=0x00FB) safely
     skips Group 4 without corrupting MP4 menu entries while still applying Groups 1/2/3/5 (13/19).
  6. Core firmware anchor mismatch (e.g. 0x066B493A != 0x2801) aborts with 0 writes to RAM.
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

# Exact Lumix Tool (s5focus.py) 19 volatile RAM halfword patches: (low_va, unlocked, stock, has_high_alias)
UNLOCK_PATCHES = (
    # Group 1: NTSC validator whitelist (0x06F15E30 tail)
    (0x06F15E90, 0x00F1, 0x00D1, True),
    (0x06F15E92, 0x80F1, 0x80D1, True),
    (0x06F15E94, 0x00ED, 0x00D2, True),
    (0x06F15E96, 0x80ED, 0x80D2, True),
    # Group 2: master ROM-in-RAM MOV template (0x07089524 tail)
    (0x07089614, 0x00F1, 0x00D1, True),
    (0x0708961C, 0x80F1, 0x80D1, True),
    (0x07089624, 0x00ED, 0x00D2, True),
    (0x0708962C, 0x80ED, 0x80D2, True),
    # Group 3: active NTSC MOV source template (0x08A68B6C tail)
    (0x08A68C5C, 0x00F1, 0x00D1, False),
    (0x08A68C64, 0x80F1, 0x80D1, False),
    (0x08A68C6C, 0x00ED, 0x00D2, False),
    (0x08A68C74, 0x80ED, 0x80D2, False),
    # Group 4: live UI menu table (0x08A6836C tail, visibility=0x0104)
    (0x08A6845C, 0x00F1, 0x00D1, False),
    (0x08A6845E, 0x0104, 0x0104, False),
    (0x08A68464, 0x80F1, 0x80D1, False),
    (0x08A6846C, 0x00ED, 0x00D2, False),
    (0x08A6846E, 0x0104, 0x0104, False),
    (0x08A68474, 0x80ED, 0x80D2, False),
    # Group 5: unlimited recording in every limited mode
    (0x068261B6, 0x2000, 0x4628, True),
)


def ru16(g: vq.GDB, va: int) -> int:
    return struct.unpack("<H", g.rmem(va, 2))[0]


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
    for a in list(h) + [0x064759CA, 0x06642F60, VA_MENU_BUILD_AFTER_COPY, VA_COMMIT_AFTER_STORE]:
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

    with tempfile.TemporaryDirectory(prefix="s5-og-vpatch-qemu-") as td:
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

        # Run A: Full 13/13 anchors + 19/19 halfwords (live UI menu already holds NTSC MOV)
        vsd_a = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"v_patch.s5p\n",
            "A:\\MODS\\v_patch.s5p": vpatch_bytes,
        }
        with vq.QemuBox(args.qemu, "3G", qemu_loads, td_path / "run_full") as qb:
            g, h, c = setup_box(qb, vsd_a)

            # Populate live UI menu table (0x08A6836C) via native FN_MENU_BUILD in NTSC MOV mode
            # just like a live camera booted in NTSC MOV before Stage-1 triggers
            g.wmem(ADDR_ACTIVE_FMT, b"\x06")
            g.wmem(ADDR_SYS_FREQ_PAL, b"\x00")
            g.wmem(ADDR_CROP_MODE_0646, b"\x00")
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            assert ru16(g, 0x08A6844C) == 0x00CE

            # Test 0: Base FW is 100% stock for video BEFORE v_patch.s5p loads
            assert ru16(g, 0x068261B6) == 0x4628
            assert ru16(g, 0x06F15E94) == 0x00D2
            assert ru16(g, 0x07089624) == 0x00D2
            assert ru16(g, 0x08A68C6C) == 0x00D2
            assert ru16(g, 0x08A6846C) == 0x00D2
            assert struct.unpack("<I", g.rmem(0x06462C34, 4))[0] == 0x06F15E30
            assert struct.unpack("<I", g.rmem(0x066931B8, 4))[0] == 0x08A68B6C
            assert struct.unpack("<I", g.rmem(0x06A08AF0, 4))[0] == 200_000_000
            print("[PASS] QEMU Test 0 (Stock Base FW): 0 static video patches in S5___V29_DEVKIT_BASE.bin!")

            # Trigger Stage-1 boot of S5_DK.BIN + v_patch.s5p
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            led = vq.read_ledger(g, ledger_addr)
            assert led["loaded_count"] == 1 and led["records"][0]["name"] == "v_patch.s5p" and led["records"][0]["status"] == 0
            assert led["trace"] == "V"

            # Test 1: Headless + 0 video hooks + all 19 halfwords verified in Low-VA & High-VA
            ust = vq.read_ui_state(g, ui_state_addr)
            assert ust["page_count"] == 4 and ust["hud_count"] == 0
            for va, exp_b in old_video_hook_sites.items():
                assert g.rmem(va, 4) == exp_b, f"Unexpected video hook @ 0x{va:08X}!"
            assert struct.unpack("<I", g.rmem(0x06462C34, 4))[0] == 0x06F15E30
            assert struct.unpack("<I", g.rmem(0x066931B8, 4))[0] == 0x08A68B6C
            assert struct.unpack("<I", g.rmem(0x06A08AF0, 4))[0] == 200_000_000

            for va, unl, _stk, has_hi in UNLOCK_PATCHES:
                got = ru16(g, va)
                assert got == unl, f"Low-VA 0x{va:08X}: got 0x{got:04X}, expected 0x{unl:04X}"
                if has_hi:
                    got_hi = ru16(g, va | 0x80000000)
                    assert got_hi == unl, f"High-VA 0x{va | 0x80000000:08X}: got 0x{got_hi:04X}, expected 0x{unl:04X}"

            vpat_log = vsd_a.get("A:\\VPAT.LOG", b"").decode("ascii", errors="replace")
            assert "VPAT_OG anc=13/13 wr=19/19 g=11111" in vpat_log, f"Bad VPAT.LOG: {vpat_log!r}"
            assert "lim=2000 wl=00ED rom=00ED ram=00ED ui=00ED" in vpat_log, f"Bad VPAT.LOG values: {vpat_log!r}"
            print("[PASS] QEMU Test 1 (Lumix Tool OpenGate 13/13 Anchors + 19/19 Direct Pointer Writes, 0 UI, 0 Video Hooks)!")

            # Test 2: Unlimited recording time limit via native 0x06826102
            for q in (0x008D, 0x00ED, 0x00F1):
                g.wmem(ADDR_ACTIVE_MOV_QID, struct.pack("<H", q))
                _, lim = vq.run_thumb(g, FN_REC_TIME_LIMIT, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
                assert lim == 0, f"Expected unlimited (0) for QID 0x{q:04X}, got {lim}"
            print("[PASS] QEMU Test 2 (Unlimited Recording): 0x06826102 returns 0 natively!")

            # Test 3: Native Menu Build + Validator + MOV Commit + Zero-Revert Sanitizer for 6K (0x00ED) & 5.9K (0x00F1)
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            ntsc_qids = read_menu_qids(g)
            assert len(ntsc_qids) == 34
            assert ntsc_qids[-4:] == [0x00F1, 0x80F1, 0x00ED, 0x80ED], f"Unexpected NTSC tail: {[hex(x) for x in ntsc_qids[-4:]]}"

            for q in (0x00ED, 0x00F1):
                _, ok = vq.run_thumb(g, FN_MENU_QID_ALLOWED, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                assert ok == 1
                _, ok_hi = vq.run_thumb(g, FN_MENU_QID_ALLOWED, 0x0A002FF0, {RET_TRAP}, h, r0=q | 0x8000, lr=RET_TRAP)
                assert ok_hi == 1
                _, fmt = vq.run_thumb(g, FN_QID_TO_FORMAT, 0x0A002FF0, {RET_TRAP}, h, r0=q, lr=RET_TRAP)
                assert fmt == 6

                g.wmem(ADDR_ACTIVE_FMT, b"\x00")
                g.wmem(ADDR_ACTIVE_MOV_QID, struct.pack("<H", 0))
                g.wmem(ADDR_CFG_SHADOW_FMT, b"\x00")
                g.wmem(ADDR_CFG_SHADOW_MOV_QID, struct.pack("<H", 0))
                vq.run_thumb(g, FN_COMMIT_QID_INNER, 0x0A002FF0, {VA_COMMIT_AFTER_STORE}, h, r0=q, lr=RET_TRAP)
                assert g.rmem(ADDR_ACTIVE_FMT, 1)[0] == 6
                assert struct.unpack("<H", g.rmem(ADDR_ACTIVE_MOV_QID, 2))[0] == q
                assert struct.unpack("<H", g.rmem(ADDR_CFG_SHADOW_MOV_QID, 2))[0] == q

                g.wmem(ADDR_ACTIVE_FMT, b"\x06")
                g.wmem(ADDR_CFG_SHADOW_MOV_QID, struct.pack("<H", q))
                _, sanitized = vq.run_thumb(g, FN_QID_SANITIZE, 0x0A002FF0, {RET_TRAP}, h, r0=0, lr=RET_TRAP)
                assert sanitized == q
            print("[PASS] QEMU Test 3 (Native Menu + Validator + Commit + Sanitizer): 6K Open Gate (0x00ED) & 5.9K (0x00F1) 100% PASS!")

            # Test 4: Power-off / dram_sleep (0x0644F9BE) restores ALL 19 halfwords to stock
            vq.run_thumb(g, 0x0644F9BE, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert c["power_off_dram_sleep"] == 1
            for va, _unl, stk, has_hi in UNLOCK_PATCHES:
                got = ru16(g, va)
                assert got == stk, f"Restore Low-VA 0x{va:08X}: got 0x{got:04X}, expected 0x{stk:04X}"
                if has_hi:
                    got_hi = ru16(g, va | 0x80000000)
                    assert got_hi == stk, f"Restore High-VA 0x{va | 0x80000000:08X}: got 0x{got_hi:04X}, expected 0x{stk:04X}"
            print("[PASS] QEMU Test 4 (Power-Off 0x0644F9BE Teardown): ALL 19/19 halfwords restored 100% stock!")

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
            assert "VPAT_OG anc=12/13 wr=13/19 g=11101" in vpat_log_b, f"Bad MP4-boot VPAT.LOG: {vpat_log_b!r}"
            # MP4 live UI entries untouched!
            assert ru16(g, 0x08A6845C) == 0x00FC and ru16(g, 0x08A6846C) == 0x00FD
            # Groups 1, 2, 3, 5 still applied -> switching to MOV immediately exposes 6K & 5.9K!
            g.wmem(ADDR_ACTIVE_FMT, b"\x06")
            g.wmem(ADDR_SYS_FREQ_PAL, b"\x00")
            g.wmem(ADDR_CROP_MODE_0646, b"\x00")
            vq.run_thumb(g, FN_MENU_BUILD, 0x0A002FF0, {VA_MENU_BUILD_AFTER_COPY}, h, lr=RET_TRAP)
            assert read_menu_qids(g)[-4:] == [0x00F1, 0x80F1, 0x00ED, 0x80ED]
            print("[PASS] QEMU Test 5 (MP4/Non-NTSC-MOV Boot Safety): Group 4 skipped safely (13/19), switching to MOV exposes 6K & 5.9K!")

        # Run C: Core firmware anchor mismatch -> 0 writes!
        vsd_c = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"v_patch.s5p\n",
            "A:\\MODS\\v_patch.s5p": vpatch_bytes,
        }
        with vq.QemuBox(args.qemu, "3G", qemu_loads, td_path / "run_bad_anchor") as qb:
            g, h, _ = setup_box(qb, vsd_c)
            # Corrupt one core MC801 V2.9 anchor before boot
            g.wmem(0x066B493A, struct.pack("<H", 0xDEAD))
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)

            vpat_log_c = vsd_c.get("A:\\VPAT.LOG", b"").decode("ascii", errors="replace")
            assert "VPAT_OG anc=11/13 wr=0/19 g=00000" in vpat_log_c, f"Bad mismatch VPAT.LOG: {vpat_log_c!r}"
            assert ru16(g, 0x068261B6) == 0x4628
            assert ru16(g, 0x06F15E94) == 0x00D2
            assert ru16(g, 0x07089624) == 0x00D2
            assert ru16(g, 0x08A68C6C) == 0x00D2
            print("[PASS] QEMU Test 6 (Firmware Anchor Safety Guard): Mismatch aborts with 0/19 writes!")

    print(f"[DONE] ALL 7/7 OPENGATE DIRECT-POINTER v_patch QEMU TESTS PASSED in {time.perf_counter() - t0:.2f}s!")


if __name__ == "__main__":
    main()
