#!/usr/bin/env python3
"""
test_afcnxt_arch_h_qemu.py — Real Compiled ARMv7 Thumb-2 `afcnxt.s5p` (Arch-H v11)
End-to-End Closed-Loop Verification in Cortex-A7 QEMU (Strict Sim v3).

Executes the ACTUAL compiled `S5_DK.BIN` + `out/mods/afcnxt.s5p` ARMv7 machine code
hooked at `0x06612DEE` (`bl 0x0661143E`) inside real Panasonic MC801 V2.90 `03_program.bin`:
  - Gate A: Boot + trace='A' + compact arena + stock fingerprint check at 0x06612DEE
  - Gate B: Strict AF-S / Playback / Idle / Inhibit pass-through isolation
  - Gate C: Closed-loop Strict Sim v3 (2-frame physical DFD baseline >= 0.10 DoF):
              Primary (4 lenses x 5 scenarios) + OOD (14 unseen) + Stress (14 brutal)
  - Gate D: Live DevLink telemetry ring ("AFNT" v11) verification
  - Gate E: DevLink hot-unload restores 0x06612DEE byte-for-byte to stock 0xFB26F7FE
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import random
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
import test_true_fw_fil_qemu as tf  # noqa: E402

STOCK_STAGE_BL = bytes([0xFE, 0xF7, 0x26, 0xFB])
SCRATCH_VA     = 0x0A120000


def reset_plugin_state_via_idle_tick(
    g: vq.GDB,
    base_regs: list[tuple[int, bytes]],
    vid_regs: list[tuple[int, bytes]],
    hook_bl: bytes,
    h: dict,
) -> None:
    """Trigger afcnxt_stage_hook with main_st=0 so plugin cleanly runs afnx_core_reset(&s_st)."""
    for a, b in base_regs:
        g.wmem(a, b)
    for a, b in vid_regs:
        g.wmem(a, b)
    g.wmem(0x08AA0CA7, b"\x01")  # live shooting view, not playback
    g.wmem(tf.VA_AF_STAGE_BL, hook_bl)
    g.wmem(tf.VA_AF_MAIN_SM, b"\x00")
    g.wmem(tf.VA_AF_CTX + 0x54B, b"\x00")
    # Call 0x06612DEE directly? Even cleaner: execute 1 full tick from VA_AF_TICK? No, VA_AF_TICK
    # transitions M0->M2 before 0x06612DEE! Instead call the hooked BL target directly with main_st=0!
    # Or set inhibit=1 during 1 call to 0x06612DEE (which returns via RET_TRAP after 0x06612DF2)!
    g.wmem(tf.VA_AF_BUS + 0x49C, struct.pack("<I", 1))
    g.bp(tf.VA_AF_STAGE_BL + 4)
    try:
        tf.run_thumb_ext(g, tf.VA_AF_STAGE_BL, 0x0A002FF0, {tf.RET_TRAP, tf.VA_AF_STAGE_BL + 4}, h, r0=5, lr=tf.RET_TRAP)
    finally:
        g.unbp(tf.VA_AF_STAGE_BL + 4)


def run_real_s5p_episode(
    g: vq.GDB,
    base_regs: list[tuple[int, bytes]],
    vid_regs: list[tuple[int, bytes]],
    stock_bl: bytes,
    hook_bl: bytes,
    L: tf.TrueFilLens,
    stk: dict,
    use_s5p: bool,
    scenario: str,
    n_frames: int = 105,
    trace: bool = False,
    seed: int = 1337,
    af_area_mode: int | None = None,
    dfd_noise_mult: float = 1.0,
    dfd_drop_prob: float = 0.06,
    bg_outlier_prob: float = 0.0,
    extra_cmd_lag: int = 0,
    motor_accel_ramp: bool = False,
) -> dict:
    # Local closures wired to HLE handlers
    d_start, traj_d, step2_f = tf.make_scenario_traj(L, scenario, n_frames)
    pos = float(L.d_to_step(d_start))
    pos_hist = [pos, pos, pos, pos]
    true_d_hist = [traj_d[0], traj_d[0], traj_d[0], traj_d[0]]
    cmd_q: list[dict | None] = [None] * (L.cmd_lag + extra_cmd_lag)
    dof_st = L.dof_steps()
    dof_unit = max(40, int(round(0.8418 * dof_st)))

    mcu_mode = 0
    mcu_tgt = pos
    mcu_spd = float(L.vid_vmax)
    mcu_wob_streak = 0
    mcu_drive_f = 0
    motor_busy = 0
    wob_active = 0
    last_vel_st = 0.0
    frame_idx = 0
    sent_cmds: list[dict] = []
    rng = random.Random(seed)
    dfd_rng = random.Random(4242 if seed == 1337 else (seed ^ 0x15A5))
    jitter = 0.065 if scenario == "static_jitter" else 0.025

    def hle_ipc_send(gdb: vq.GDB) -> None:
        cid = gdb.rreg(0)
        tgt = struct.unpack("<i", gdb.rmem(tf.VA_AF_BUS + 0x390, 4))[0]
        spd = struct.unpack("<I", gdb.rmem(tf.VA_AF_BUS + 0x39C, 4))[0]
        wamp = struct.unpack("<H", gdb.rmem(tf.VA_AF_BUS + 0x3A2, 2))[0]
        wshf = struct.unpack("<h", gdb.rmem(tf.VA_AF_BUS + 0x3A4, 2))[0]
        wdir = gdb.rmem(tf.VA_AF_BUS + 0x3A6, 1)[0]
        sent_cmds.append({"cid": cid, "tgt": tgt, "spd": spd, "wamp": wamp, "wshf": wshf, "wdir": wdir})
        gdb.wreg(0, 0)

    def hle_lens_lim(gdb: vq.GDB) -> None:
        idx = gdb.rreg(0)
        if idx <= 1:
            val = L.lo
        elif idx >= 10:
            val = L.hi
        else:
            val = int(L.lo + (L.hi - L.lo) * (idx / 11.0))
        gdb.wreg(0, val & 0xFFFFFFFF)

    def hle_dfd_parse(gdb: vq.GDB):
        dfd_mode = gdb.rreg(0)
        if not L.has_dfd or frame_idx < 3:
            return None
        # STRICT 2-frame DFD physical baseline: >= 0.10 DoF focus separation required!
        sep = max(abs(pos_hist[1] - pos_hist[2]), abs(pos_hist[0] - pos_hist[2]))
        if sep < 0.10 * dof_st:
            return None
        if abs(last_vel_st) > 1800.0 or dfd_rng.random() < dfd_drop_prob:
            return None
        ref_pos = pos_hist[2]
        true_t_pos = float(L.d_to_step(true_d_hist[2]))
        e_true_dof = (true_t_pos - ref_pos) / max(1.0, dof_st)
        sigma_dof = (0.30 + 0.12 * abs(e_true_dof)) * dfd_noise_mult
        est_err_dof = max(-14.0, min(14.0, e_true_dof + dfd_rng.gauss(0.0, sigma_dof)))
        if bg_outlier_prob > 0.0 and abs(e_true_dof) < 1.2 and dfd_rng.random() < bg_outlier_prob:
            est_err_dof = -8.0 if L.near_lim > L.far_lim else 8.0
        dfd_pos = int(max(L.lo, min(L.hi, round(ref_pos + est_err_dof * dof_st))))
        band = int(max(dof_st * 0.25, abs(est_err_dof) * dof_st * 0.08 + dof_st * 0.25))
        dfd_lo = max(L.lo, dfd_pos - band)
        dfd_hi = min(L.hi, dfd_pos + band)
        dfd_bin = int(max(0x0400, min(0x3C00, round(0x2000 + est_err_dof * 512.0))))
        bin_hi = min(0x3C00, dfd_bin + 0x600)
        bin_lo = max(0x0400, dfd_bin - 0x600)
        n_zones = max(12, gdb.rmem(0x08B30D20 + 6, 1)[0])
        z_cur = gdb.rmem(tf.VA_AF_CTX + 0x7E, 1)[0]
        dfd_pkt = struct.pack("<HHHHHHiii",
                              dfd_bin, bin_hi, bin_lo, 0x2000, 0x0400, 0,
                              dfd_pos, dfd_lo, dfd_hi)
        for z in range(max(n_zones, z_cur + 1)):
            gdb.wmem(tf.VA_AF_49ZONE + z * 0x248 + 0x214, dfd_pkt)
        gdb.wmem(tf.VA_AF_CTX + 0x724, struct.pack("<H", 0x2000))
        if dfd_mode in (5, 6, 7, 10, 11):
            gdb.wreg(0, dfd_mode)
            return tf.VA_DFD_UPDATE
        if dfd_mode == 1:
            gdb.wmem(tf.VA_AF_CTX + 0x708, struct.pack("<i", dfd_pos))
            gdb.wmem(tf.VA_AF_CTX + 0x704, struct.pack("<i", dfd_pos))
            st_v = 1 if abs(dfd_pos - ref_pos) <= 2 * dof_st else 2
            d_v = 1 if dfd_pos > ref_pos + dof_st * 0.5 else (-1 if dfd_pos < ref_pos - dof_st * 0.5 else 0)
            gdb.wmem(tf.VA_AF_CTX + 0x714, struct.pack("<I", st_v))
            gdb.wmem(tf.VA_AF_CTX + 0x710, struct.pack("<b", d_v))
        return None

    h = {
        tf.VA_AF_IPC_SEND: hle_ipc_send,
        tf.VA_AF_IPC_AUX:  lambda gdb: gdb.wreg(0, 0),
        tf.VA_WOB_CLAMP:   lambda gdb: gdb.wreg(0, 0),
        tf.VA_WOB_FEAT:    lambda gdb: gdb.wreg(0, 1),
        tf.VA_DFD_PARSE:   hle_dfd_parse,
        tf.VA_LENS_LIM:    hle_lens_lim,
        tf.VA_STILLS_VMAX: lambda gdb: gdb.wreg(0, L.vmax),
        tf.VA_VIDEO_VMAX:  lambda gdb: gdb.wreg(0, L.vid_vmax),
        tf.VA_LENS_VMIN:   lambda gdb: gdb.wreg(0, 4000),
        tf.VA_WOB_MAX:     lambda gdb: gdb.wreg(0, max(120, min(1200, int(round(1.92 * dof_st))))),
        tf.VA_WOB_MIN:     lambda gdb: gdb.wreg(0, max(16, min(48, int(round(0.06 * dof_st))))),
        tf.VA_M3_ACTIVE:   lambda gdb: gdb.wreg(0, motor_busy),
        tf.VA_FOCUS_BUSY:  lambda gdb: gdb.wreg(0, motor_busy),
        tf.VA_WOB_ACTIVE:  lambda gdb: gdb.wreg(0, wob_active),
        tf.VA_NEAR_END:    lambda gdb: gdb.wreg(0, 1 if abs(pos - L.near_lim) <= 20 else 0),
        tf.VA_FAR_END:     lambda gdb: gdb.wreg(0, 1 if abs(pos - L.far_lim) <= 20 else 0),
        tf.VA_TIMER_54M:   lambda gdb: gdb.wreg(0, (frame_idx * 900000) & 0xFFFFFFFF),
        tf.VA_DOF_UNIT_1:  lambda gdb: gdb.wreg(0, dof_unit),
        tf.VA_DOF_UNIT_2:  lambda gdb: gdb.wreg(0, dof_unit),
        0x065A06F6:        lambda gdb: gdb.wreg(0, 0),
        0x06511C84:        lambda gdb: gdb.wreg(0, 0),
        0x06597F50:        lambda gdb: gdb.wreg(0, 0),
    }

    if use_s5p:
        reset_plugin_state_via_idle_tick(g, base_regs, vid_regs, hook_bl, h)

    for a, b in base_regs:
        g.wmem(a, b)
    for a, b in vid_regs:
        g.wmem(a, b)
    g.wmem(0x08AA0CA7, b"\x01")  # live shooting view
    if af_area_mode is not None:
        g.wmem(0x08B30D24, struct.pack("<H", af_area_mode))

    g.wmem(tf.VA_AF_STAGE_BL, hook_bl if use_s5p else stock_bl)
    g.wmem(tf.VA_AF_CTX + 0x20, struct.pack("<ii", L.far_lim, L.near_lim))
    g.wmem(tf.VA_AF_CTX + 0x10, struct.pack("<I", L.vid_vmax))
    g.wmem(tf.VA_AF_CTX + 0x724, struct.pack("<H", 0))
    bus180 = struct.unpack("<H", g.rmem(tf.VA_AF_BUS + 0x180, 2))[0]
    bus180 = (bus180 | 1) if L.has_dfd else (bus180 & ~1)
    g.wmem(tf.VA_AF_BUS + 0x180, struct.pack("<H", bus180))

    if scenario == "static_jitter":
        g.wmem(tf.VA_AF_MAIN_SM, b"\x04")
        g.wmem(tf.VA_AF_MAIN_SM + 0x15, b"\x01")

    hit1 = 0
    hit05 = 0
    sq_err = 0.0
    m4_unlocks = 0
    prev_locked = (scenario == "static_jitter")
    settle_f = None
    settle_streak = 0
    first_lock_f = None
    hunt_dof = 0.0
    prev_d = L.step_to_d(pos)
    trace_lines = []

    for f in range(n_frames):
        frame_idx = f + 1
        true_d = traj_d[f]
        true_d_hist = [true_d] + true_d_hist[:3]
        exp_pos = 0.325 * pos_hist[0] + 0.500 * pos_hist[1] + 0.175 * pos_hist[2]
        exp_i = int(round(exp_pos))
        enc_i = int(round(pos))

        lens_d = L.step_to_d(pos)
        exp_d = L.step_to_d(exp_pos)
        e_now = L.err_dof(true_d, lens_d)
        e_exp = L.err_dof(true_d, exp_d)

        hf, lf, b2 = tf.sample_stack_hf_lf(stk, L, e_exp, rng, jitter)

        isp_buf = bytearray(74 * 12)
        for z in range(74):
            struct.pack_into("<III", isp_buf, z * 12, hf, lf, b2)
        g.wmem(tf.VA_ISP_STATS, bytes(isp_buf))
        g.wmem(tf.VA_STAT_READY, b"\x01")
        g.wmem(tf.VA_AF_BUS + 0x498, b"\x01")
        g.wmem(tf.VA_AF_BUS + 0x4AE, b"\x01")
        g.wmem(tf.VA_AF_BUS + 0x4B0, struct.pack("<i", enc_i))
        g.wmem(tf.VA_VSYNC_STAT + 0x34, struct.pack("<i", exp_i))
        g.wmem(tf.VA_AF_BUS + 0x404, struct.pack("<4i", int(round(pos_hist[0])), int(round(pos_hist[1])), int(round(pos_hist[2])), int(round(pos_hist[3]))))

        sent_cmds.clear()
        tf.run_thumb_ext(g, tf.VA_AF_TICK, 0x0A002FF0, {tf.RET_TRAP}, h, r0=0, lr=tf.RET_TRAP)

        c = sent_cmds[-1] if sent_cmds else None
        mst = g.rmem(tf.VA_AF_MAIN_SM, 1)[0]
        is_locked = (mst == 4)

        if is_locked and first_lock_f is None and scenario != "static_jitter":
            first_lock_f = f
        if prev_locked and (not is_locked) and f < step2_f:
            m4_unlocks += 1
        prev_locked = is_locked

        cmd_q = [c] + cmd_q[:-1]
        ec = cmd_q[-1]
        prev_pos = pos
        if ec is not None:
            cid = ec["cid"]
            if cid == 0x1E:
                if mcu_mode != 0x1E:
                    mcu_wob_streak = 0
                mcu_mode = 0x1E
                mcu_wob_streak += 1
                wg = 0.25 if mcu_wob_streak == 1 else (0.50 if mcu_wob_streak == 2 else L.wob_gain)
                wob = (1.0 if ec["wdir"] else -1.0) * ec["wamp"] * wg
                pos += (ec["wshf"] * 0.5) + wob
                wob_active = 1
                motor_busy = 0
            elif cid in (0x1D, 0x1C):
                if mcu_mode != cid:
                    mcu_drive_f = 0
                mcu_mode = cid
                mcu_drive_f += 1
                mcu_tgt = float(ec["tgt"])
                mcu_spd = float(max(4000, ec["spd"]) if ec["spd"] else L.vid_vmax)
                mcu_wob_streak = 0
                wob_active = 0
                d = mcu_tgt - pos
                eff_spd = mcu_spd * (0.55 if (motor_accel_ramp and mcu_drive_f == 1) else 1.0)
                step = max(-eff_spd / 60.0, min(eff_spd / 60.0, d))
                pos += step
                motor_busy = 1 if abs(mcu_tgt - pos) > 20.0 else 0
            elif cid == 0x1B:
                mcu_mode = 0
                mcu_drive_f = 0
                mcu_wob_streak = 0
                wob_active = 0
                motor_busy = 0
        else:
            if mcu_mode in (0x1D, 0x1C) and abs(mcu_tgt - pos) > 1.0:
                mcu_drive_f += 1
                d = mcu_tgt - pos
                eff_spd = mcu_spd * (0.55 if (motor_accel_ramp and mcu_drive_f == 1) else 1.0)
                step = max(-eff_spd / 60.0, min(eff_spd / 60.0, d))
                pos += step
                motor_busy = 1 if abs(mcu_tgt - pos) > 20.0 else 0
                wob_active = 0
            else:
                motor_busy = 0
                if mcu_mode != 0x1E:
                    wob_active = 0

        pos = max(float(L.lo), min(float(L.hi), pos))
        last_vel_st = pos - prev_pos
        pos_hist = [pos] + pos_hist[:3]
        if motor_busy == 0 and (mcu_mode in (0x1C, 0x1D) or (ec is not None and ec["cid"] in (0x1C, 0x1D, 0x1B))):
            f6da = struct.unpack("<H", g.rmem(tf.VA_AF_CTX + 0x6DA, 2))[0]
            if f6da & 0x0200:
                g.wmem(tf.VA_AF_CTX + 0x6DA, struct.pack("<H", f6da & ~0x0200))

        if trace and f < 65:
            cid_s = f"{c['cid']:02x}" if c else "--"
            tgt_s = c["tgt"] if c else 0
            spd_s = c["spd"] if c else 0
            trace_lines.append(
                f"  f{f:2d} M{mst} cid={cid_s} pos={enc_i:5d}({last_vel_st:+6.0f}) err={e_now:+5.2f} hf={hf:4d} lf={lf:4d} spd={spd_s:5d} tgt={tgt_s:5d}"
            )

        ae = abs(e_now)
        if ae <= 1.0:
            hit1 += 1
        if ae <= 0.5:
            hit05 += 1
        sq_err += ae * ae
        if f >= 40:
            hunt_dof += abs(L.err_dof(lens_d, prev_d))
        prev_d = lens_d
        if settle_f is None and f >= 3 and scenario != "static_jitter":
            if ae <= 1.0:
                settle_streak += 1
                if settle_streak >= 4:
                    settle_f = (f - 3) * (1000.0 / 60.0)
            else:
                settle_streak = 0

    return {
        "hit1": 100.0 * hit1 / n_frames,
        "hit05": 100.0 * hit05 / n_frames,
        "rms": math.sqrt(sq_err / n_frames),
        "settle_ms": settle_f if settle_f is not None else n_frames * (1000.0 / 60.0),
        "lock_ms": first_lock_f * 16.67 if first_lock_f is not None else -1.0,
        "unlocks": m4_unlocks,
        "hunt": hunt_dof,
        "trace": trace_lines,
    }


def main() -> None:
    ap = vq.add_common_qemu_args(
        argparse.ArgumentParser(description="Real Compiled ARMv7 afcnxt.s5p (Arch-H v11) QEMU E2E Verification")
    )
    ap.add_argument("--frames", type=int, default=105)
    ap.add_argument("--smoke", action="store_true", help="Fast smoke test (Gates A/B/D/E + 50/1.8 + Sigma)")
    ap.add_argument("--ood", action="store_true")
    ap.add_argument("--stress", action="store_true")
    args = ap.parse_args()
    t0 = time.perf_counter()

    stacks = tf.load_stacks(tf.STACKS_BIN)
    lenses = tf.make_default_lenses(stacks)
    scenarios = ["small_rack", "med_pull", "big_pull", "ramp_track", "static_jitter"]

    snap_full = json.loads(tf.SNAP_FULL.read_text())
    snap_vid = json.loads(tf.SNAP_VID.read_text())
    base_regs = [(r["addr"], base64.b64decode(r["data_b64"])) for r in snap_full["regions"].values()]
    vid_regs = [(r["addr"], base64.b64decode(r["data_b64"])) for r in snap_vid["regions"].values()]

    qemu_bin = vq.resolve_qemu_bin(args.qemu)
    mod_man = json.loads(args.mod_manifest.read_text(encoding="utf-8"))
    exp = mod_man["exported_symbols"]
    ledger_addr = int(exp["g_plugin_ledger"], 16)
    unload_fn = int(exp["s5_plugin_unload"], 16) | 1

    with tempfile.TemporaryDirectory(prefix="s5-s5p-archh-") as td:
        td_path = Path(td)
        unpack_dir = td_path / "unpacked"
        subprocess.run([
            "node", str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
            "--unpack", "--in", str(args.firmware), "--out-dir", str(unpack_dir), "--indices", "3,5,7",
        ], check=True, stdout=subprocess.DEVNULL)

        loads = [
            (unpack_dir / "03_program.bin",   0x06280000),
            (unpack_dir / "05_postboot1.bin", 0x07267000),
            (unpack_dir / "07_postboot3.bin", 0x07707000),
        ]
        sd = {
            "A:\\S5_DK.BIN":       args.mod_bin.read_bytes(),
            "A:\\MODS\\LIST.TXT":  b"afcnxt.s5p\n",
            "A:\\MODS\\afcnxt.s5p": (args.mods_dir / "afcnxt.s5p").read_bytes(),
        }
        with vq.QemuBox(qemu_bin, "3G", loads, td_path / "run_s5p") as qb:
            g = qb.gdb
            g.wmem(tf.RET_TRAP, b"\x00\xbf\x00\xbf")
            g.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
            g.bp(tf.RET_TRAP)
            vq.enable_normal_mmu(g, trap=tf.RET_TRAP)

            stock_bl = g.rmem(tf.VA_AF_STAGE_BL, 4)
            assert stock_bl == STOCK_STAGE_BL, f"Unexpected stock BL: {stock_bl.hex()}"

            # ---- Gate A: Boot DevKit + afcnxt.s5p ----
            vg = vq.OpenVGCanvas(960, 640)
            h_boot, _, _ = vq.make_hle(sd, vg)
            for addr in list(h_boot) + [0x064759CA]:
                g.bp(addr)
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h_boot, r0=0x0A003000)
            led = vq.read_ledger(g, ledger_addr)
            assert led["loaded_count"] == 1 and led["trace"] == "A", f"Bad boot ledger: {led}"
            rec = led["records"][0]
            plg_base = rec["load_base"]
            plg_total = rec["payload_size"] + rec["bss_size"]
            hook_bl = g.rmem(tf.VA_AF_STAGE_BL, 4)
            assert hook_bl != stock_bl, "afcnxt.s5p failed to patch 0x06612DEE"
            print(f"[PASS] Gate A (Boot real afcnxt.s5p): trace='A', base=0x{plg_base:08X}, arena={plg_total} B, hook={hook_bl.hex()}")
            for addr in list(h_boot) + [0x064759CA]:
                g.unbp(addr)

            bp_set = [
                tf.VA_AF_IPC_SEND, tf.VA_AF_IPC_AUX, tf.VA_WOB_CLAMP, tf.VA_WOB_FEAT, tf.VA_DFD_PARSE,
                tf.VA_LENS_LIM, tf.VA_STILLS_VMAX, tf.VA_VIDEO_VMAX, tf.VA_LENS_VMIN,
                tf.VA_WOB_MAX, tf.VA_WOB_MIN, tf.VA_M3_ACTIVE, tf.VA_FOCUS_BUSY, tf.VA_WOB_ACTIVE,
                tf.VA_NEAR_END, tf.VA_FAR_END, tf.VA_TIMER_54M, tf.VA_DOF_UNIT_1, tf.VA_DOF_UNIT_2,
                0x065A06F6, 0x06511C84, 0x06597F50,
            ]
            for a in bp_set:
                g.bp(a)

            # ---- Gate B: Strict AF-S / Playback / Idle / Inhibit isolation ----
            for iso_name, patch_fn in [
                ("AF-S (flg6de|=0x10)", lambda: g.wmem(tf.VA_AF_CTX + 0x6DE, struct.pack("<H", 0x0010))),
                ("Playback (disp=2)",   lambda: g.wmem(0x08AA0CA7, b"\x02")),
                ("Inhibit (bus+49C=1)", lambda: g.wmem(tf.VA_AF_BUS + 0x49C, struct.pack("<I", 1))),
            ]:
                for a, b in base_regs: g.wmem(a, b)
                for a, b in vid_regs: g.wmem(a, b)
                g.wmem(0x08AA0CA7, b"\x01")
                g.wmem(tf.VA_AF_STAGE_BL, hook_bl)
                g.wmem(tf.VA_AF_MAIN_SM, b"\x02")
                g.wmem(tf.VA_AF_CTX + 0x54B, b"\x04")  # stock wobble req
                patch_fn()
                sent_iso = []
                def _iso_ipc(gdb: vq.GDB) -> None:
                    sent_iso.append(gdb.rreg(0))
                    gdb.wreg(0, 0)
                h_iso = {
                    tf.VA_AF_IPC_SEND: _iso_ipc,
                    tf.VA_AF_IPC_AUX:  lambda gdb: gdb.wreg(0, 0),
                    tf.VA_WOB_CLAMP:   lambda gdb: gdb.wreg(0, 0),
                    tf.VA_WOB_FEAT:    lambda gdb: gdb.wreg(0, 1),
                    tf.VA_DOF_UNIT_2:  lambda gdb: gdb.wreg(0, 357),
                    tf.VA_FOCUS_BUSY:  lambda gdb: gdb.wreg(0, 0),
                }
                g.bp(tf.VA_AF_STAGE_BL + 4)
                try:
                    tf.run_thumb_ext(g, tf.VA_AF_STAGE_BL, 0x0A002FF0, {tf.RET_TRAP, tf.VA_AF_STAGE_BL + 4}, h_iso, r0=5, lr=tf.RET_TRAP)
                finally:
                    g.unbp(tf.VA_AF_STAGE_BL + 4)
                if "Inhibit" in iso_name:
                    assert len(sent_iso) == 0, f"{iso_name} sent unexpected IPC: {sent_iso}"
                else:
                    assert sent_iso == [0x1E], f"{iso_name} mutated stock req! got {sent_iso}"
            print("[PASS] Gate B (Strict Isolation): AF-S / Playback / Inhibit 100% stock pass-through")

            # ---- Gate C: Real Compiled .s5p Binary Closed-Loop Benchmark ----
            run_lenses = [lenses[0], lenses[3]] if args.smoke else lenses
            agg = {"real_stock": [], "afcnxt_s5p": []}
            print(f"\n=== GATE C: REAL COMPILED afcnxt.s5p (Arch-H v11) vs REAL STOCK ({len(run_lenses)} Lenses x 5 Scenarios x {args.frames}f) ===")
            for L, stk in run_lenses:
                for sc in scenarios:
                    r_st = run_real_s5p_episode(g, base_regs, vid_regs, stock_bl, hook_bl, L, stk, False, sc, args.frames)
                    r_c  = run_real_s5p_episode(g, base_regs, vid_regs, stock_bl, hook_bl, L, stk, True,  sc, args.frames, trace=(args.smoke and sc == "big_pull"))
                    agg["real_stock"].append((L.name, L.has_dfd, sc, r_st))
                    agg["afcnxt_s5p"].append((L.name, L.has_dfd, sc, r_c))
                    print(
                        f"  {L.name:16s} {'DFD' if L.has_dfd else 'NO ':3s} {sc:13s} | "
                        f"{r_st['hit1']:4.0f}%/{r_st['hit05']:3.0f}%/{r_st['settle_ms']:4.0f}ms | "
                        f"{r_c['hit1']:4.0f}%/{r_c['hit05']:3.0f}%/{r_c['settle_ms']:4.0f}ms ({r_c['hit1']-r_st['hit1']:+5.1f}pp)"
                    )
                print("-" * 82)

            print("\n=== PRIMARY AGGREGATE (REAL COMPILED ARMv7 afcnxt.s5p BINARY) ===")
            for k in ("real_stock", "afcnxt_s5p"):
                xs = [r for _, _, _, r in agg[k]]
                ps = [r for _, _, sc, r in agg[k] if sc != "static_jitter"]
                nd = [r for _, dfd, _, r in agg[k] if not dfd]
                ndp = [r for _, dfd, sc, r in agg[k] if (not dfd) and sc != "static_jitter"]
                print(
                    f"  {k:12s}: Hit@1={sum(x['hit1'] for x in xs)/len(xs):5.1f}% | "
                    f"Hit@0.5={sum(x['hit05'] for x in xs)/len(xs):5.1f}% | "
                    f"RMS={sum(x['rms'] for x in xs)/len(xs):4.2f} | "
                    f"Settle={sum(x['settle_ms'] for x in ps)/len(ps):4.0f}ms | "
                    f"Unlk={sum(x['unlocks'] for x in xs):2d} | "
                    f"Hunt={sum(x['hunt'] for x in xs)/len(xs):4.1f} | "
                    f"NoDFD={sum(x['hit1'] for x in nd)/len(nd):5.1f}%/{sum(x['settle_ms'] for x in ndp)/len(ndp):3.0f}ms"
                )

            if args.ood:
                used_names = {stk["name"] for _, stk in lenses}
                ood_stks = [s for s in stacks if s["name"] not in used_names and s.get("split", 0) >= 1 and s.get("peak_hf", 0) > 1000]
                ood_cases = [
                    ("OOD tele_135_20 (DFD, dof=85st)", tf.TrueFilLens("tele_135_20", 135.0, 2.0, 1.0/0.85, 1600, 32000, 280000, 140000, 2, 0.80, 0.10, 0.95, True), ood_stks[0], scenarios, 7777, None),
                    ("OOD cine_35_14 (NoDFD, slow)",   tf.TrueFilLens("cine_35_14", 35.0, 1.4, 1.0/0.30, 2000, 18000, 84000, 42000, 2, 0.84, -0.08, 0.85, False), ood_stks[len(ood_stks)//2], scenarios, 8888, None),
                    ("OOD 1-Area AF (0x0001)",         lenses[0][0], lenses[0][1], ["med_pull", "big_pull", "ramp_track", "static_jitter"], 9999, 0x0001),
                ]
                print("\n=== OOD GENERALIZATION SUITE (14 UNSEEN EPISODES, REAL afcnxt.s5p) ===")
                ood_all = {"real_stock": [], "afcnxt_s5p": []}
                for label, oL, ostk, oscs, oseed, omode in ood_cases:
                    print(f"  -- {label} (stk={ostk['name']}) --")
                    for sc in oscs:
                        r_st = run_real_s5p_episode(g, base_regs, vid_regs, stock_bl, hook_bl, oL, ostk, False, sc, args.frames, seed=oseed, af_area_mode=omode)
                        r_c  = run_real_s5p_episode(g, base_regs, vid_regs, stock_bl, hook_bl, oL, ostk, True,  sc, args.frames, seed=oseed, af_area_mode=omode)
                        ood_all["real_stock"].append((sc, r_st))
                        ood_all["afcnxt_s5p"].append((sc, r_c))
                        print(f"    {oL.name:14s} {sc:13s} | {r_st['hit1']:4.0f}%/{r_st['settle_ms']:4.0f}ms | {r_c['hit1']:4.0f}%/{r_c['settle_ms']:4.0f}ms ({r_c['hit1']-r_st['hit1']:+5.1f}pp)")
                print("  OOD AGGREGATE (14 unseen):")
                for k in ("real_stock", "afcnxt_s5p"):
                    xs = [r for _, r in ood_all[k]]
                    ps = [r for sc, r in ood_all[k] if sc != "static_jitter"]
                    print(f"    {k:12s}: Hit@1={sum(x['hit1'] for x in xs)/len(xs):5.1f}% | Hit@0.5={sum(x['hit05'] for x in xs)/len(xs):5.1f}% | RMS={sum(x['rms'] for x in xs)/len(xs):4.2f} | Settle={sum(x['settle_ms'] for x in ps)/len(ps):4.0f}ms | Hunt={sum(x['hunt'] for x in xs)/len(xs):4.1f}")

            if args.stress:
                L50, stk50 = lenses[0]
                Lsig, stksig = lenses[3]
                stress_cases = [
                    ("3f-Lag+Accel 50/1.8", L50, stk50, ["med_pull", "big_pull", "ramp_track"], dict(seed=3101, extra_cmd_lag=1, motor_accel_ramp=True)),
                    ("3f-Lag+Accel Sigma",  Lsig, stksig, ["med_pull", "big_pull", "ramp_track"], dict(seed=3102, extra_cmd_lag=1, motor_accel_ramp=True)),
                    ("2xDFDNoise+25%BGOutlier 50/1.8", L50, stk50, scenarios, dict(seed=3103, dfd_noise_mult=2.0, dfd_drop_prob=0.20, bg_outlier_prob=0.25)),
                    ("100% DFD Blackout 50/1.8", L50, stk50, ["med_pull", "big_pull", "ramp_track"], dict(seed=3104, dfd_drop_prob=1.0)),
                ]
                print("\n=== BRUTAL DEGRADATION STRESS SUITE (14 EPISODES, REAL afcnxt.s5p) ===")
                st_all = {"real_stock": [], "afcnxt_s5p": []}
                for label, sL, sstk, sscs, skw in stress_cases:
                    print(f"  -- {label} --")
                    for sc in sscs:
                        r_st = run_real_s5p_episode(g, base_regs, vid_regs, stock_bl, hook_bl, sL, sstk, False, sc, args.frames, **skw)
                        r_c  = run_real_s5p_episode(g, base_regs, vid_regs, stock_bl, hook_bl, sL, sstk, True,  sc, args.frames, **skw)
                        st_all["real_stock"].append((sc, r_st))
                        st_all["afcnxt_s5p"].append((sc, r_c))
                        print(f"    {sL.name:14s} {sc:13s} | {r_st['hit1']:4.0f}%/{r_st['settle_ms']:4.0f}ms | {r_c['hit1']:4.0f}%/{r_c['settle_ms']:4.0f}ms ({r_c['hit1']-r_st['hit1']:+5.1f}pp)")
                print("  STRESS AGGREGATE (14 brutal):")
                for k in ("real_stock", "afcnxt_s5p"):
                    xs = [r for _, r in st_all[k]]
                    ps = [r for sc, r in st_all[k] if sc != "static_jitter"]
                    print(f"    {k:12s}: Hit@1={sum(x['hit1'] for x in xs)/len(xs):5.1f}% | Hit@0.5={sum(x['hit05'] for x in xs)/len(xs):5.1f}% | RMS={sum(x['rms'] for x in xs)/len(xs):4.2f} | Settle={sum(x['settle_ms'] for x in ps)/len(ps):4.0f}ms | Hunt={sum(x['hunt'] for x in xs)/len(xs):4.1f}")

            # ---- Gate D: Telemetry Ring ("AFNT" v11) Check ----
            bss_dump = g.rmem(plg_base + rec["payload_size"], rec["bss_size"])
            off_afnt = bss_dump.find(b"AFNT")
            assert off_afnt >= 0, "AFNT telemetry ring magic not found in plugin .bss!"
            magic, ver, widx, cap = struct.unpack_from("<4sIII", bss_dump, off_afnt)
            assert ver == 11 and cap == 128 and widx > 50, f"Unexpected AFNT header: {magic} v{ver} w={widx} cap={cap}"
            print(f"\n[PASS] Gate D (Telemetry Ring): magic='AFNT', version={ver}, write_idx={widx}, cap={cap}")

            # ---- Gate E: DevLink Hot-Unload restores 0x06612DEE byte-for-byte ----
            for a in bp_set:
                g.unbp(a)
            g.wmem(tf.VA_AF_STAGE_BL, hook_bl)
            for addr in list(h_boot):
                g.bp(addr)
            g.wmem(SCRATCH_VA, b"afcnxt.s5p\x00")
            vq.run_thumb(g, unload_fn, 0x0A002FF0, {tf.RET_TRAP}, h_boot, r0=SCRATCH_VA, lr=tf.RET_TRAP)
            restored_bl = g.rmem(tf.VA_AF_STAGE_BL, 4)
            assert restored_bl == stock_bl, f"Hot-unload failed to restore 0x06612DEE! got {restored_bl.hex()}"
            print(f"[PASS] Gate E (Hot-Unload): 0x06612DEE restored byte-for-byte to stock {restored_bl.hex()}")
            print(f"\n[ALL GATES PASSED] Real compiled afcnxt.s5p (Arch-H v11) verified in {time.perf_counter()-t0:.1f}s!")


if __name__ == "__main__":
    main()
