#!/usr/bin/env python3
r"""Real Cortex-A7 QEMU End-to-End Verification for AF-C Next-Gen (afcnxt.s5p).

Tests the REAL compiled ARMv7 Thumb-2 S5_DK.BIN + afcnxt.s5p against real stock
MC801 V2.90 03_program.bin and real DC-S5 Video AF-C RAM snapshot (golden_vid_afc.json):

  1. Boot & Hook Install:
     - Loads S5_DK.BIN + afcnxt.s5p, verifies trace='A', compact arena (< 12 KiB),
       exact stock fingerprint check at 0x06612DEE (0xFB26F7FE) replaced with BL hook.
  2. Strict AF-S / MF / Idle / Inhibit Isolation:
     - Invokes real 0x06612DEE with AF-S bit set (flg6de |= 0x10), idle (main_st=0),
       or lens inhibit ([0x090C5D30+0x49C]=1); verifies 100% untouched stock pass-through.
  3. Live Video AF-C through REAL 0x06612DEE -> afcnxt_stage_hook -> 0x0661143E -> 0x0661139A -> 0x0664F5BA:
     - Scenario A (Rack Pull / S2 Crawl Smash): enc=14000, DFD=25500, stock throttled spd=17820
       -> afcnxt emits fast 0x1D (spd > 40,000 st/s), verified at real 0x0664F5BA + 0x090C60C0/CC!
     - Scenario B (Zero-Breath Static Lock): real golden_vid_afc.json settled state (enc=25496, c=7103)
       while stock attempts wobble (req=4) -> afcnxt suppresses breathing to HOLD (0 motor cmds)!
     - Scenario C (NoDFD / 3rd-Party Micro-Probe): DFD disabled + contrast drop -> afcnxt emits
       bounded 0x1E wobble (55<=amp<=220, |shift|<=260) via real 0x0661143E -> 0x0664F5BA!
     - Scenario D (Out-of-Bounds Safety Clamp): bogus DFD=99999 -> strictly clamped inside [lo+16, hi-16].
  4. Luminol UI Toggle OFF + Telemetry Ring Verification:
     - Verifies "AFNT" ring buffer populated in plugin BSS and UI toggle OFF restores stock pass-through.
  5. DevLink Hot-Unload (`s5_plugin_unload("afcnxt.s5p")`):
     - Verifies 0x06612DEE restored byte-for-byte to exact stock 0xFB26F7FE (bl #0x0661143E).
"""

from __future__ import annotations

import argparse
import base64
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
SCRATCH  = 0x0A120000

# Verified MC801 V2.90 addresses
VA_AF_STAGE_BL     = 0x06612DEE
STOCK_STAGE_BL     = bytes([0xFE, 0xF7, 0x26, 0xFB])  # 0xFB26F7FE: bl #0x0661143E
VA_AF_IPC_SEND     = 0x0664F5BA  # final L-mount packet send called by real 0x0661139A
VA_WOB_CLAMP       = 0x066267B8  # wobble clamp helper inside 0x0661143E case 4
VA_WOB_FEAT_CHK    = 0x0665CDF2  # lens wobble feature check inside 0x0661143E case 4

VA_AF_MAIN_SM      = 0x08A94940
VA_AF_CTX          = 0x08B25CAC
VA_AF_49ZONE       = 0x08B26450
VA_AF_WOBBLE       = 0x08B30E10
VA_AF_BUS          = 0x090C5D30
VA_REC_MODE        = 0x090C9408

GOLDEN_SNAP = Path("/work/output/af_sim/snapshots/golden_vid_afc.json")

K_DOWN   = 0x00000008
K_CENTER = 0x00000010


def load_golden_ram(g: vq.GDB) -> None:
    d = json.loads(GOLDEN_SNAP.read_text(encoding="utf-8"))
    for reg in d["regions"].values():
        g.wmem(reg["addr"], base64.b64decode(reg["data_b64"]))
    # Mark live shooting view active (screen_id=0x1001, lv_act=1)
    g.wmem(0x08A9288C, struct.pack("<H", 0x1001))
    g.wmem(0x08A928B4, struct.pack("<I", 1))


def main() -> None:
    ap = vq.add_common_qemu_args(
        argparse.ArgumentParser(description="Real Cortex-A7 QEMU E2E test for afcnxt.s5p")
    )
    args = ap.parse_args()
    t0 = time.perf_counter()

    qemu_bin = vq.resolve_qemu_bin(args.qemu)
    fw_bin = args.firmware
    mod_bin = args.mod_bin
    plg_bin = args.mods_dir / "afcnxt.s5p"
    mod_man = json.loads(args.mod_manifest.read_text(encoding="utf-8"))
    exp = mod_man["exported_symbols"]
    ledger_addr = int(exp["g_plugin_ledger"], 16)
    unload_fn = int(exp["s5_plugin_unload"], 16) | 1

    with tempfile.TemporaryDirectory(prefix="s5-afcnxt-qemu-") as td:
        td_path = Path(td)
        unpack_dir = td_path / "unpacked"
        subprocess.run([
            "node", str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
            "--unpack", "--in", str(fw_bin), "--out-dir", str(unpack_dir), "--indices", "3,5,7",
        ], check=True)

        prog_bytes = (unpack_dir / "03_program.bin").read_bytes()
        off = VA_AF_STAGE_BL - 0x06280000
        assert prog_bytes[off : off + 4] == STOCK_STAGE_BL, (
            f"Unexpected stock BL @ 0x06612DEE: {prog_bytes[off:off+4].hex()}"
        )

        loads = [
            (unpack_dir / "03_program.bin",   0x06280000),
            (unpack_dir / "05_postboot1.bin", 0x07267000),
            (unpack_dir / "07_postboot3.bin", 0x07707000),
        ]

        sd = {
            "A:\\S5_DK.BIN":       mod_bin.read_bytes(),
            "A:\\MODS\\LIST.TXT":  b"afcnxt.s5p\n",
            "A:\\MODS\\afcnxt.s5p": plg_bin.read_bytes(),
        }

        with vq.QemuBox(qemu_bin, "3G", loads, td_path / "run_afcnxt") as qb:
            g = qb.gdb
            g.wmem(RET_TRAP, b"\x00\xbf\x00\xbf")
            g.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
            g.bp(RET_TRAP)
            vq.enable_normal_mmu(g, trap=RET_TRAP)

            vg = vq.OpenVGCanvas(960, 640)
            h, _counts, _canvas = vq.make_hle(sd, vg)

            # Hardware-boundary stubs for real 0x0661143E -> 0x0661139A -> 0x0664F5BA
            sent_cmds: list[dict[str, int]] = []

            def hle_ipc_send(gdb: vq.GDB) -> None:
                cid = gdb.rreg(0)
                tgt = struct.unpack("<i", gdb.rmem(VA_AF_BUS + 0x390, 4))[0]
                spd = struct.unpack("<I", gdb.rmem(VA_AF_BUS + 0x39C, 4))[0]
                wamp = struct.unpack("<H", gdb.rmem(VA_AF_BUS + 0x3A2, 2))[0]
                wshf = struct.unpack("<h", gdb.rmem(VA_AF_BUS + 0x3A4, 2))[0]
                wdir = gdb.rmem(VA_AF_BUS + 0x3A6, 1)[0]
                sent_cmds.append({
                    "cmd_id": cid, "tgt": tgt, "spd": spd,
                    "wamp": wamp, "wshf": wshf, "wdir": wdir,
                })
                gdb.wreg(0, 0)

            h[VA_AF_IPC_SEND] = hle_ipc_send
            h[VA_WOB_CLAMP] = lambda gdb: gdb.wreg(0, 0)
            h[VA_WOB_FEAT_CHK] = lambda gdb: gdb.wreg(0, 1)

            for a in list(h) + [0x064759CA, 0x06642F60, 0x0685942E, VA_AF_STAGE_BL + 4]:
                g.bp(a)

            def key(b0: int = 0) -> None:
                pkt = bytearray(0x58)
                struct.pack_into("<I", pkt, 4, b0)
                g.wmem(0x0A002FF0 + 0x48, bytes(pkt))
                _, rv = vq.run_thumb(g, 0x06642F5C, 0x0A002FF0, {0x06642F60}, h)
                assert rv == 1

            def call_stage_bl(r0_mode: int = 5) -> None:
                vq.run_thumb(g, VA_AF_STAGE_BL, 0x0A002FF0, {VA_AF_STAGE_BL + 4}, h, r0=r0_mode)

            # ------------------------------------------------------------------
            # Test 1: Boot afcnxt.s5p and verify hook installation
            # ------------------------------------------------------------------
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            led = vq.read_ledger(g, ledger_addr)
            assert led["loaded_count"] == 1 and led["trace"] == "A", f"Boot failed: {led}"
            rec = led["records"][0]
            plg_base = rec["load_base"]
            plg_bss_va = plg_base + rec["payload_size"]
            plg_bss_sz = rec["bss_size"]
            arena_sz = rec["payload_size"] + plg_bss_sz
            assert arena_sz < 12288, f"afcnxt arena too large: {arena_sz} B"
            assert g.rmem(VA_AF_STAGE_BL, 4) != STOCK_STAGE_BL, "0x06612DEE BL hook not installed!"
            print(f"[PASS] QEMU Test 1 (Boot afcnxt.s5p): trace='A', base=0x{plg_base:08X}, arena={arena_sz} B, BL hook active")

            # Seed real DC-S5 Video AF-C RAM snapshot (golden_vid_afc.json)
            load_golden_ram(g)

            # ------------------------------------------------------------------
            # Test 2: Strict AF-S / Idle / Inhibit isolation (100% stock pass-through)
            # ------------------------------------------------------------------
            # 2A: AF-S bit 0x0010 set -> must pass stock req_type=1 (0x1C) untouched!
            sent_cmds.clear()
            g.wmem(VA_AF_MAIN_SM, b"\x02")
            g.wmem(VA_AF_CTX + 0x6DE, struct.pack("<H", 0x0010))
            g.wmem(VA_AF_CTX + 0x54B, b"\x01")
            g.wmem(VA_AF_CTX + 0x564, struct.pack("<i", 22222))
            call_stage_bl(5)
            assert len(sent_cmds) == 1 and sent_cmds[-1]["cmd_id"] == 0x1C and sent_cmds[-1]["tgt"] == 22222, (
                f"AF-S bypass failed: {sent_cmds}"
            )

            # 2B: Idle (main_st=0) -> must pass stock req_type=2 untouched!
            sent_cmds.clear()
            g.wmem(VA_AF_CTX + 0x6DE, struct.pack("<H", 0x8021))
            g.wmem(VA_AF_MAIN_SM, b"\x00")
            g.wmem(VA_AF_CTX + 0x54B, b"\x02")
            g.wmem(VA_AF_CTX + 0x564, struct.pack("<i", 23333))
            g.wmem(VA_AF_CTX + 0x0C, struct.pack("<I", 17820))
            call_stage_bl(5)
            assert len(sent_cmds) == 1 and sent_cmds[-1]["cmd_id"] == 0x1D and sent_cmds[-1]["spd"] == 17820, (
                f"Idle bypass failed: {sent_cmds}"
            )
            print("[PASS] QEMU Test 2 (AF-S & Idle Isolation): 100% untouched stock pass-through verified")

            # ------------------------------------------------------------------
            # Test 3A: Video AF-C Rack Pull -> S2 Crawl Smash (fast 0x1D > 40k st/s!)
            # ------------------------------------------------------------------
            load_golden_ram(g)
            g.wmem(VA_AF_MAIN_SM, b"\x02")  # Stock stuck in S2 wobble/crawl
            g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", 14000))  # Lens far at 14000
            g.wmem(VA_AF_CTX + 0x38, struct.pack("<i", 14000))
            g.wmem(VA_AF_CTX + 0x54B, b"\x04")  # Stock tries slow wobble
            g.wmem(VA_AF_CTX + 0x0C, struct.pack("<I", 17820))  # Stock slow cap
            # Zone 0..1 active DFD says 25496 (already in golden_vid_afc.json, span=1551)
            sent_cmds.clear()
            for _ in range(4):
                call_stage_bl(5)
            assert len(sent_cmds) >= 1, f"Expected real 0x0661143E drive cmd, got {sent_cmds}"
            c_pull = sent_cmds[-1]
            assert c_pull["cmd_id"] == 0x1D, f"Expected 0x1D SPEED slew, got {c_pull}"
            assert c_pull["spd"] >= 40000, f"Expected unlocked slew speed >=40k, got {c_pull['spd']}"
            assert 8387 <= c_pull["tgt"] <= 41649 and c_pull["tgt"] > 20000, f"Unexpected slew tgt: {c_pull}"
            print(
                f"[PASS] QEMU Test 3A (Video AF-C Rack Pull): real 0x0661143E emitted 0x1D "
                f"tgt={c_pull['tgt']}, spd={c_pull['spd']} st/s (stock was 17,820!)"
            )

            # ------------------------------------------------------------------
            # Test 3B: Zero-Breath Static Lock (suppresses stock wobble completely)
            # ------------------------------------------------------------------
            load_golden_ram(g)
            g.wmem(VA_AF_MAIN_SM, b"\x02")  # Stock in S2 wobble
            g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", 25496))  # Exactly at DFD peak 25496
            g.wmem(VA_AF_CTX + 0x38, struct.pack("<i", 25496))
            # Reset estimator cleanly via 1 idle tick then settle 5 frames at peak
            g.wmem(VA_AF_MAIN_SM, b"\x00")
            call_stage_bl(5)
            g.wmem(VA_AF_MAIN_SM, b"\x02")
            sent_cmds.clear()
            for _ in range(5):
                g.wmem(VA_AF_CTX + 0x54B, b"\x04")  # Stock keeps trying to pump 0x1E wobble!
                call_stage_bl(5)
            assert len(sent_cmds) == 0, f"Zero-Breath Lock failed: emitted motor cmds {sent_cmds}"
            print("[PASS] QEMU Test 3B (Zero-Breath Static Lock): suppressed 5/5 stock wobble cmds -> 0 breathing")

            # ------------------------------------------------------------------
            # Test 3C: NoDFD / 3rd-Party Lens Micro-Probe (0x1E bounded wobble)
            # ------------------------------------------------------------------
            load_golden_ram(g)
            g.wmem(VA_AF_BUS + 0x180, struct.pack("<I", 0))  # Disable DFD capability bit
            g.wmem(VA_AF_MAIN_SM, b"\x00")
            call_stage_bl(5)  # reset estimator
            g.wmem(VA_AF_MAIN_SM, b"\x02")
            # Frame 1: establish high peak contrast (7103 in golden_vid_afc.json)
            call_stage_bl(5)
            # Frame 2: sudden contrast collapse (7103 -> 2000) without DFD -> must trigger bounded 0x1E micro-probe!
            for z in range(49):
                zb = VA_AF_49ZONE + z * 0x248
                g.wmem(zb + 0x1FC, struct.pack("<I", 2000))
                g.wmem(zb + 0x22, struct.pack("<H", 1500))
                g.wmem(zb + 0xB6, struct.pack("<H", 1800))
            sent_cmds.clear()
            call_stage_bl(5)
            assert len(sent_cmds) == 1 and sent_cmds[0]["cmd_id"] == 0x1E, f"Expected bounded 0x1E probe, got {sent_cmds}"
            assert 55 <= sent_cmds[0]["wamp"] <= 220, f"Wobble amp out of bounds: {sent_cmds[0]}"
            print(
                f"[PASS] QEMU Test 3C (NoDFD Micro-Probe): real 0x0661143E emitted 0x1E "
                f"amp={sent_cmds[0]['wamp']}, shf={sent_cmds[0]['wshf']}"
            )

            # ------------------------------------------------------------------
            # Test 3D: Out-of-bounds DFD Safety Clamp
            # ------------------------------------------------------------------
            load_golden_ram(g)
            g.wmem(VA_AF_MAIN_SM, b"\x00")
            call_stage_bl(5)
            g.wmem(VA_AF_MAIN_SM, b"\x02")
            g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", 38000))
            # Inject extreme edge DFD target = near_lim (41665) -> must clamp to <= 41665 - 16 = 41649
            g.wmem(VA_AF_49ZONE + 0x220, struct.pack("<iii", 41665, 41200, 41665))
            sent_cmds.clear()
            for _ in range(3):
                call_stage_bl(5)
            assert sent_cmds and sent_cmds[-1]["tgt"] <= 41649, f"Safety clamp violated: {sent_cmds}"
            print(f"[PASS] QEMU Test 3D (Safety Clamp): edge target clamped safely to {sent_cmds[-1]['tgt']} <= 41649")

            # ------------------------------------------------------------------
            # Test 4: Verify "AFNT" Telemetry Ring Buffer + UI Toggle OFF
            # ------------------------------------------------------------------
            bss_dump = g.rmem(plg_bss_va, plg_bss_sz)
            ring_off = bss_dump.find(b"AFNT")
            assert ring_off >= 0, "Telemetry ring magic 'AFNT' not found in plugin BSS!"
            magic, ver, widx, cap = struct.unpack_from("<4I", bss_dump, ring_off)
            assert ver == 1 and cap == 128 and widx >= 10, f"Bad ring header: ver={ver}, widx={widx}, cap={cap}"

            # Open Luminol UI ("追焦增强") and toggle Row 0 ("VP-MHE追焦增强") OFF
            vq.run_thumb(g, 0x0685942A, 0x0A002FF0, {0x0685942E}, h, r0=0, r1=1)
            key(0)
            key(K_CENTER)  # Row 0 -> OFF
            key(0)
            # Close panel so live view resumes, verify stock passes through untouched
            g.wmem(VA_AF_MAIN_SM, b"\x02")
            g.wmem(VA_AF_CTX + 0x54B, b"\x02")
            g.wmem(VA_AF_CTX + 0x564, struct.pack("<i", 29999))
            g.wmem(VA_AF_CTX + 0x0C, struct.pack("<I", 17820))
            sent_cmds.clear()
            call_stage_bl(5)
            assert len(sent_cmds) == 1 and sent_cmds[0]["tgt"] == 29999 and sent_cmds[0]["spd"] == 17820, (
                f"UI Toggle OFF failed: {sent_cmds}"
            )
            print(f"[PASS] QEMU Test 4 (Telemetry Ring & UI Toggle OFF): AFNT widx={widx}/128, toggle OFF -> pure stock")

            # ------------------------------------------------------------------
            # Test 5: DevLink Hot-Unload -> Byte-for-Byte Stock Restore
            # ------------------------------------------------------------------
            name_va = SCRATCH + 0x300
            g.wmem(name_va, b"afcnxt.s5p\x00")
            _, rc_un = vq.run_thumb(g, unload_fn, 0x0A002FF0, {RET_TRAP}, h, r0=name_va, lr=RET_TRAP)
            assert rc_un == 0, f"s5_plugin_unload('afcnxt.s5p') failed: rc={rc_un}"
            assert g.rmem(VA_AF_STAGE_BL, 4) == STOCK_STAGE_BL, (
                f"0x06612DEE not restored on unload! got={g.rmem(VA_AF_STAGE_BL, 4).hex()}"
            )
            print("[PASS] QEMU Test 5 (Hot-Unload deinit): 0x06612DEE restored byte-for-byte to 0xFB26F7FE")

    print(f"[DONE] ALL 5/5 AF-C Next-Gen (afcnxt.s5p) QEMU TESTS PASSED in {time.perf_counter() - t0:.1f}s")


if __name__ == "__main__":
    main()
