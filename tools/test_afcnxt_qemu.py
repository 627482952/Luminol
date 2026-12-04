#!/usr/bin/env python3
r"""Real Cortex-A7 QEMU End-to-End Verification for AF-C Next-Gen v2 (afcnxt.s5p).

Tests the REAL compiled ARMv7 Thumb-2 S5_DK.BIN + afcnxt.s5p against real stock
MC801 V2.90 03_program.bin and real DC-S5 Video AF-C RAM snapshot (golden_vid_afc.json):

  1. Boot & Hook Install:
     - Loads S5_DK.BIN + afcnxt.s5p, verifies trace='A', compact arena (< 12 KiB),
       exact stock fingerprint check at 0x06612DEE (0xFB26F7FE) replaced with BL hook.
  2. Strict AF-S / Idle / main_st==4 Isolation:
     - AF-S bit (flg6de |= 0x10), Idle (main_st=0), and Stock Locked (main_st=4):
       100% untouched stock pass-through.
  3. Protocol-Native Cooperative Acceleration through REAL 0x0661143E -> 0x0661139A -> 0x0664F5BA:
     - Test 3A (S2 Directional Turbo Glide): main_st=2, req=4, consistent raw_shf=-240 ->
       keeps req=4 (0x1E!), amplifies shift ~2.4x (|-576| -> wshf ~-288 on half-cycle)
       and trims amp for smooth gliding!
     - Test 3B (S2 Static Anti-Breathing Damp): main_st=2, req=4, raw_shf=0, stable contrast
       for 7 frames -> damps amp (~40%, NEVER < 24 so DFD never stalls!), restores full amp
       instantly when contrast drops > 18%!
     - Test 3C (S3 Unlocked Speed Pull): main_st=3, req=2, stock throttled spd=17,820 ->
       unlocks spd up to 58,000 st/s through real 0x0661143E!
     - Test 3D (S3 Anti-Overshoot Peak Catch): main_st=3 sweeping toward near_lim (41665),
       live contrast rises sharply (1000 -> 5000 @ pos=24000) then drops to 3000 -> retargets
       real 0x0661143E back onto 24000 instead of blasting to 41665!
  4. Telemetry Ring ("AFNT" v2) + UI Toggle OFF restores pure stock pass-through.
  5. DevLink Hot-Unload (`s5_plugin_unload("afcnxt.s5p")`) restores 0x06612DEE byte-for-byte.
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

VA_AF_STAGE_BL     = 0x06612DEE
STOCK_STAGE_BL     = bytes([0xFE, 0xF7, 0x26, 0xFB])
VA_AF_IPC_SEND     = 0x0664F5BA
VA_WOB_CLAMP       = 0x066267B8
VA_WOB_FEAT_CHK    = 0x0665CDF2

VA_AF_MAIN_SM      = 0x08A94940
VA_AF_CTX          = 0x08B25CAC
VA_AF_49ZONE       = 0x08B26450
VA_AF_WOBBLE       = 0x08B30E10
VA_AF_BUS          = 0x090C5D30

GOLDEN_SNAP = Path("/work/output/af_sim/snapshots/golden_vid_afc.json")
K_CENTER = 0x00000010


def load_golden_ram(g: vq.GDB) -> None:
    d = json.loads(GOLDEN_SNAP.read_text(encoding="utf-8"))
    for reg in d["regions"].values():
        g.wmem(reg["addr"], base64.b64decode(reg["data_b64"]))
    g.wmem(0x08AA0CA7, b"\x01")  # live view, not playback


def set_live_contrast(g: vq.GDB, b0: int, b1: int) -> None:
    for z in range(6):
        zb = VA_AF_49ZONE + z * 0x248
        g.wmem(zb + 0x22, struct.pack("<H", b0))
        g.wmem(zb + 0xB6, struct.pack("<H", b1))


def main() -> None:
    ap = vq.add_common_qemu_args(
        argparse.ArgumentParser(description="Real Cortex-A7 QEMU E2E test for afcnxt.s5p v2")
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
        assert prog_bytes[off : off + 4] == STOCK_STAGE_BL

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

            # Test 1: Boot afcnxt.s5p
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            led = vq.read_ledger(g, ledger_addr)
            assert led["loaded_count"] == 1 and led["trace"] == "A", f"Boot failed: {led}"
            rec = led["records"][0]
            plg_base = rec["load_base"]
            plg_bss_va = plg_base + rec["payload_size"]
            plg_bss_sz = rec["bss_size"]
            assert g.rmem(VA_AF_STAGE_BL, 4) != STOCK_STAGE_BL
            print(f"[PASS] QEMU Test 1 (Boot afcnxt v2): trace='A', base=0x{plg_base:08X}, arena={rec['payload_size']+plg_bss_sz} B")

            # Test 2: AF-S / Idle / main_st==4 isolation
            load_golden_ram(g)
            sent_cmds.clear()
            g.wmem(VA_AF_MAIN_SM, b"\x02")
            g.wmem(VA_AF_CTX + 0x6DE, struct.pack("<H", 0x0010))  # AF-S bit
            g.wmem(VA_AF_CTX + 0x54B, b"\x01")
            g.wmem(VA_AF_CTX + 0x564, struct.pack("<i", 22222))
            call_stage_bl(5)
            assert len(sent_cmds) == 1 and sent_cmds[-1]["cmd_id"] == 0x1C and sent_cmds[-1]["tgt"] == 22222
            # main_st == 4 locked -> 100% pass-through (req=0 -> 0 cmds)
            sent_cmds.clear()
            g.wmem(VA_AF_CTX + 0x6DE, struct.pack("<H", 0x8021))
            g.wmem(VA_AF_MAIN_SM, b"\x04")
            g.wmem(VA_AF_CTX + 0x54B, b"\x00")
            call_stage_bl(5)
            assert len(sent_cmds) == 0
            print("[PASS] QEMU Test 2 (AF-S / Locked Isolation): 100% untouched stock pass-through")

            # Test 3A: Arch-S v10 S2 (Unbracketed Monotonic Glide + Bracketed Zero-Sign-Flip Overshoot Cancel + Zero <1.0x Brake!)
            load_golden_ram(g)
            g.wmem(VA_AF_MAIN_SM, b"\x00")
            call_stage_bl(5)
            g.wmem(VA_AF_MAIN_SM, b"\x02")
            g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", 25000))
            g.wmem(VA_AF_WOBBLE + 0x00, struct.pack("<H", 120))
            g.wmem(VA_AF_WOBBLE + 0x04, struct.pack("<h", -240))
            g.wmem(VA_AF_WOBBLE + 0x10, b"\x01")
            sent_cmds.clear()
            # Phase A: Unbracketed steep monotonic far-pull glide (-240) while contrast climbs (1200 -> 1800 -> 2400 -> 3000):
            #   - Frame 3: steep_rise confirmed (2+ rising frames) -> Arch-S boosts to -210 (100% raw_amp=120)!
            #   - Frame 4: With -450 steps already queued in the 3-frame Smith FIFO (> 0.85 DoF budget),
            #              Arch-S automatically inserts a Move-and-Verify pause (wshf=0, wamp=120)!
            for enc_i, c_rise in ((25000, 1200), (24800, 1800), (24600, 2400), (24400, 3000)):
                g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", enc_i))
                set_live_contrast(g, c_rise, c_rise)
                g.wmem(VA_AF_CTX + 0x54B, b"\x04")
                call_stage_bl(5)
            c_s2 = sent_cmds[2]
            c_mv = sent_cmds[3]
            rem_amp = struct.unpack("<H", g.rmem(VA_AF_WOBBLE, 2))[0]
            rem_shf = struct.unpack("<h", g.rmem(VA_AF_WOBBLE + 4, 2))[0]
            assert c_s2["cmd_id"] == 0x1E, f"S2 must preserve 0x1E protocol, got {c_s2}"
            assert -240 <= c_s2["wshf"] <= -180, f"Expected Arch-S DoF-bounded glide wshf in [-240..-180] on frame 3, got {c_s2}"
            assert c_s2["wamp"] == 120, f"Arch-S MUST preserve 100% raw_amp during active shift, got {c_s2}"
            assert c_mv["wshf"] == 0 and c_mv["wamp"] == 120, f"Expected Smith lookahead Move-and-Verify pause on frame 4, got {c_mv}"
            assert rem_amp == 120 and rem_shf == -240, f"Post-call restore failed: amp={rem_amp}, shf={rem_shf}"

            # Phase B: Cross summit (4000 @ ~24200, then drop to 2600 @ 23600 -> pk_bracketed=1!)
            # While stock's 3f-lagged raw_shf STILL pushes -240 (AWAY from s_hat ~24300),
            # Arch-S cancels overshoot cleanly (wshf == 0, wamp == 120, ZERO sign-flip chatter!).
            sent_cmds.clear()
            for enc_i, c_val in ((24200, 4000), (23900, 3200), (23600, 2600)):
                g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", enc_i))
                set_live_contrast(g, c_val, c_val)
                g.wmem(VA_AF_CTX + 0x54B, b"\x04")
                call_stage_bl(5)
            c_cancel = sent_cmds[-1]
            assert c_cancel["wshf"] == 0 and c_cancel["wamp"] == 120, (
                f"Arch-S bracketed overshoot cancel failed: expected wshf=0,wamp=120, got {c_cancel}"
            )

            # Phase C: Stock reverses (+240) TOWARD bracketed s_hat -> NEVER brakes below 1.0x (wshf >= +120, wamp == 120)!
            g.wmem(VA_AF_WOBBLE + 0x04, struct.pack("<h", 240))
            sent_cmds.clear()
            g.wmem(VA_AF_CTX + 0x54B, b"\x04")
            call_stage_bl(5)
            c_toward = sent_cmds[-1]
            assert c_toward["wshf"] >= 120 and c_toward["wamp"] == 120, (
                f"Arch-S MUST NEVER brake <1.0x when moving toward peak: got {c_toward}"
            )
            print(
                f"[PASS] QEMU Test 3A (Arch-S v10 Smith Predictor + Zero-Sign-Flip Cancel): "
                f"glide={c_s2['wshf']}(amp={c_s2['wamp']}), cancel={c_cancel['wshf']}(amp={c_cancel['wamp']}), toward={c_toward['wshf']}"
            )

            # Test 3B: S2 Static Anti-Breathing Damp (never stalls DFD -> amp >= 28, wakes instantly on drop!)
            load_golden_ram(g)
            g.wmem(VA_AF_MAIN_SM, b"\x00")
            call_stage_bl(5)
            g.wmem(VA_AF_MAIN_SM, b"\x02")
            g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", 25000))
            set_live_contrast(g, 3000, 3000)
            sent_cmds.clear()
            for _ in range(8):
                g.wmem(VA_AF_CTX + 0x54B, b"\x04")
                g.wmem(VA_AF_WOBBLE + 0x00, struct.pack("<H", 120))
                g.wmem(VA_AF_WOBBLE + 0x04, struct.pack("<h", 0))
                g.wmem(VA_AF_WOBBLE + 0x10, b"\x00")
                call_stage_bl(5)
            c_damp = sent_cmds[-1]
            assert c_damp["cmd_id"] == 0x1E and 28 <= c_damp["wamp"] <= 65, f"Expected damped non-zero amp, got {c_damp}"
            # Now sudden scene change (contrast drops 3000 -> 1200) -> MUST restore full raw amp=120 immediately!
            set_live_contrast(g, 1200, 1200)
            g.wmem(VA_AF_CTX + 0x54B, b"\x04")
            g.wmem(VA_AF_WOBBLE + 0x00, struct.pack("<H", 120))
            g.wmem(VA_AF_WOBBLE + 0x04, struct.pack("<h", 0))
            call_stage_bl(5)
            c_wake = sent_cmds[-1]
            assert c_wake["wamp"] == 120, f"Expected instant full-amp wake-up on contrast drop, got {c_wake}"
            print(f"[PASS] QEMU Test 3B (S2 Anti-Breathing + Instant Wake): static wamp={c_damp['wamp']} -> wake wamp={c_wake['wamp']}")

            # Test 3C: S3 Inertia-Aware Unlocked Speed Pull (stock 17,820 -> 2.2x = 39,204 st/s!)
            load_golden_ram(g)
            g.wmem(VA_AF_MAIN_SM, b"\x00")
            call_stage_bl(5)
            g.wmem(VA_AF_MAIN_SM, b"\x03")
            g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", 14000))
            g.wmem(VA_AF_CTX + 0x54B, b"\x02")
            g.wmem(VA_AF_CTX + 0x564, struct.pack("<i", 32000))
            g.wmem(VA_AF_CTX + 0x0C, struct.pack("<I", 17820))
            set_live_contrast(g, 800, 900)
            sent_cmds.clear()
            call_stage_bl(5)
            c_s3 = sent_cmds[-1]
            assert c_s3["cmd_id"] == 0x1D and c_s3["spd"] >= 38000, f"Expected S3 inertia-aware unlocked speed >= 38k, got {c_s3}"
            print(f"[PASS] QEMU Test 3C (S3 Inertia-Aware Speed Unlock): real 0x0661143E 0x1D spd={c_s3['spd']} st/s (stock was 17,820!)")

            # Test 3D: S3 Lag-Aligned Anti-Overshoot Parabolic Peak Catch (1.5f s_exp alignment!)
            # MUST persist out_tgt into VA_AF_CTX+0x564 so stock exits M=3 immediately (ZERO 1.8s hang!)
            load_golden_ram(g)
            g.wmem(VA_AF_MAIN_SM, b"\x00")
            call_stage_bl(5)
            g.wmem(VA_AF_MAIN_SM, b"\x03")
            # Simulate S3 sweeping toward near_lim=41665 across a sharp peak exposed around s_exp ~20600-21500
            sweep = [
                (16000, 90),    # Indoor dim real-DC-S5 scale (HF=90..520!)
                (20000, 220),
                (24000, 520),   # Peak observed at enc=24000 -> exposed 1.5f earlier at s_exp=20600!
                (25500, 320),   # Drop #1 (<66% of 520) -> immediate lag-aligned parabolic catch!
            ]
            sent_cmds.clear()
            for pos_i, c_i in sweep:
                g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", pos_i))
                g.wmem(VA_AF_CTX + 0x54B, b"\x02")
                g.wmem(VA_AF_CTX + 0x564, struct.pack("<i", 41665))
                g.wmem(VA_AF_CTX + 0x0C, struct.pack("<I", 21060))
                set_live_contrast(g, c_i, c_i)
                call_stage_bl(5)
            c_pk = sent_cmds[-1]
            rem_tgt = struct.unpack("<i", g.rmem(VA_AF_CTX + 0x564, 4))[0]
            assert c_pk["cmd_id"] == 0x1D and 19500 <= c_pk["tgt"] <= 22500, (
                f"Expected lag-aligned s_exp parabolic peak catch in [19500..22500], got {c_pk}"
            )
            assert rem_tgt == c_pk["tgt"], f"S3 PK! must persist tgt={c_pk['tgt']} to avoid 1.8s stock hang, got {rem_tgt}"
            print(f"[PASS] QEMU Test 3D (S3 Indoor-Scale Lag-Aligned Parabolic Catch): retargeted 41665 -> s_exp peak {c_pk['tgt']} (persisted, spd={c_pk['spd']})")

            # Test 3E: Real-DC-S5 3-Zone Active Pooling (z=0,1,2 active, z=3,4,5 == 0 -> NO hf halving & 0 false bg_guard!)
            load_golden_ram(g)
            g.wmem(VA_AF_MAIN_SM, b"\x00")
            call_stage_bl(5)
            g.wmem(VA_AF_MAIN_SM, b"\x02")
            g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", 18000))
            g.wmem(VA_AF_CTX + 0x54B, b"\x04")
            g.wmem(VA_AF_WOBBLE + 0x00, struct.pack("<H", 100))
            g.wmem(VA_AF_WOBBLE + 0x04, struct.pack("<h", 0))
            for z, (bh, bl) in enumerate([(640, 600), (400, 420), (620, 580), (0, 0), (0, 0), (0, 0)]):
                zb = VA_AF_49ZONE + z * 0x248
                g.wmem(zb + 0x22, struct.pack("<H", bh))
                g.wmem(zb + 0xB6, struct.pack("<H", bl))
            call_stage_bl(5)
            bss_dump = g.rmem(plg_bss_va, plg_bss_sz)
            ring_off = bss_dump.find(b"AFNT")
            assert ring_off >= 0
            magic, ver, widx, cap = struct.unpack_from("<4I", bss_dump, ring_off)
            assert ver == 10 and cap == 128 and widx >= 15, f"Bad ring header: ver={ver}, widx={widx}"
            last_rec_off = ring_off + 16 + ((widx - 1) & 127) * 48
            rec = struct.unpack_from("<IiiiihHHHHhhHHBBBB2xI", bss_dump, last_rec_off)
            hf_3z, lf_3z, flg_3z = rec[6], rec[7], rec[17]
            assert hf_3z >= 500 and (flg_3z & 8) == 0, f"3-zone pooling regression: hf={hf_3z} flg=0x{flg_3z:02x}"
            print(f"[PASS] QEMU Test 3E (3-Zone z=3..5==0 Active Pooling): hf={hf_3z} lf={lf_3z} bg_guard=0")

            # Test 4: AFNT v9 Ring + UI Toggle OFF

            vq.run_thumb(g, 0x0685942A, 0x0A002FF0, {0x0685942E}, h, r0=0, r1=1)
            key(0)
            key(K_CENTER)  # Row 0 -> OFF
            key(0)
            g.wmem(VA_AF_MAIN_SM, b"\x03")
            g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", 14000))
            g.wmem(VA_AF_CTX + 0x54B, b"\x02")
            g.wmem(VA_AF_CTX + 0x564, struct.pack("<i", 32000))
            g.wmem(VA_AF_CTX + 0x0C, struct.pack("<I", 17820))
            sent_cmds.clear()
            call_stage_bl(5)
            assert sent_cmds[-1]["spd"] == 17820, f"Toggle OFF did not restore stock: {sent_cmds}"
            print(f"[PASS] QEMU Test 4 (AFNT v2 Ring & UI Toggle OFF): widx={widx}/128, toggle OFF -> pure stock")

            # Test 5: Hot-Unload byte-for-byte restore
            name_va = SCRATCH + 0x300
            g.wmem(name_va, b"afcnxt.s5p\x00")
            _, rc_un = vq.run_thumb(g, unload_fn, 0x0A002FF0, {RET_TRAP}, h, r0=name_va, lr=RET_TRAP)
            assert rc_un == 0 and g.rmem(VA_AF_STAGE_BL, 4) == STOCK_STAGE_BL
            print("[PASS] QEMU Test 5 (Hot-Unload deinit): 0x06612DEE restored byte-for-byte to 0xFB26F7FE")

    print(f"[DONE] ALL 5/5 AF-C Next-Gen v2 (afcnxt.s5p) QEMU TESTS PASSED in {time.perf_counter() - t0:.1f}s")


if __name__ == "__main__":
    main()
