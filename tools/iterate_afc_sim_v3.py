#!/usr/bin/env python3
"""
iterate_afc_sim_v3.py — Offline Algorithm Iteration (Arch-U: 4-Hook Upstream-Native Panasonic AF-C)

100% upstream-native via 4 safe hook_bl sites (all outside s5_redlines.h, ZERO 0x0661143E override):
  1. `0x0660276A` (`bl 0x06601DFE`) — M2 verdict post-wrapper:
       - Ballistic DFD escalation (`v = 8/9` + target `dfd_pos` when `dfd_dist >= 3.5 DoF` for 2f)
       - No-DFD / Far-veto 60Hz normalized multi-band `(HF/mean + 0.5*LF/mean)` OLS slope tracker
         with instant scene-jump ring reset (immune to far-bokeh noise flips & stale-scene wrong-way jumps)
       - Scene-crash fake-M4-lock veto + geometry-verified static summit Peak-Recall
       - Motion-safe contrast-weighted centroid fast summit lock (`v = 14`, writes `[WOBBLE+0x78]`)
  2. `0x065FEBB8` (`bl 0x0661DADC`) — M3 Ballistic Target Injector (`[AF_CTX+0x30] = dfd_pos`)
  3. `0x06615934` (`bl 0x065FAED4`) — Dual-regime M3 Speed Governor:
       - Ballistic DFD jump (`m3_ballistic_tgt is not None`): FULL `L.vid_vmax` (97,920 st/s -> 50ms!)
       - Blind CDAF scan (No-DFD / Far-veto): Nyquist-safe `1.55 DoF/frame` for accurate peak capture
  4. `0x065FE542/7E/BC` (`bl 0x065FDFF8`) — Per-Zone Signed-Drop + DFD-Motion M4 Anti-Breathing:
       - Instant 1f wake on real sharpness drop `>= 22%` HF / `>= 28%` LF, 3f monotonic wake on `>= 11.5%`
         HF drop or DFD depth-shift `>= 1.35 DoF`, rejects indoor flicker & positive contrast spikes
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

VA_M2_VERDICT_POST = 0x0660276E  # 4B: str.w r0, [r8, #56]
VA_M2_VERDICT_NEXT = 0x06602772
VA_M2_RAMP_BL      = 0x065FB810  # 4B: bl 0x0659c0b0
VA_M2_RAMP_NEXT    = 0x065FB814
VA_M3_TGT_INJ_BL   = 0x065FEBC4  # 4B: ldr.w r1, [fp, #48]
VA_M3_TGT_INJ_NEXT = 0x065FEBC8
VA_M3_VSPD_BL      = 0x06615934  # 4B: bl 0x065faed4
VA_M3_VSPD_NEXT    = 0x06615938
VA_M4_UNLK_FN      = 0x065FDFF8


def weighted_peak_centroid(pts: list[tuple[float, int, int]]) -> int:
    """Contrast-weighted quadratic centroid over recent (exp_pos, hf, lf) samples (zero-FPU integer-ready)."""
    h_min = min(p[1] for p in pts)
    num = 0.0
    den = 0.0
    for p, h, _ in pts:
        w = float(max(0, h - h_min))
        w2 = w * w
        num += p * w2
        den += w2
    if den <= 1e-6:
        return int(round(pts[-1][0]))
    return int(round(num / den))


def run_candidate_episode(
    g: vq.GDB,
    base_regs: list[tuple[int, bytes]],
    vid_regs: list[tuple[int, bytes]],
    L: tf.TrueFilLens,
    stk: dict,
    algo: str,
    scenario: str,
    n_frames: int = 105,
    trace: bool = False,
    seed: int = 1337,
    af_area_mode: int | None = None,
) -> dict:
    for a, b in base_regs:
        g.wmem(a, b)
    for a, b in vid_regs:
        g.wmem(a, b)
    if af_area_mode is not None:
        g.wmem(0x08B30D24, struct.pack("<H", af_area_mode))

    g.wmem(tf.VA_AF_CTX + 0x20, struct.pack("<ii", L.far_lim, L.near_lim))
    g.wmem(tf.VA_AF_CTX + 0x10, struct.pack("<I", L.vid_vmax))
    bus180 = struct.unpack("<H", g.rmem(tf.VA_AF_BUS + 0x180, 2))[0]
    bus180 = (bus180 | 1) if L.has_dfd else (bus180 & ~1)
    g.wmem(tf.VA_AF_BUS + 0x180, struct.pack("<H", bus180))

    if scenario == "static_jitter":
        g.wmem(tf.VA_AF_MAIN_SM, b"\x04")
        g.wmem(tf.VA_AF_MAIN_SM + 0x15, b"\x01")

    d_start, traj_d, step2_f = tf.make_scenario_traj(L, scenario, n_frames)
    pos = float(L.d_to_step(d_start))
    pos_hist = [pos, pos, pos, pos]
    true_d_hist = [traj_d[0], traj_d[0], traj_d[0], traj_d[0]]
    cmd_q: list[dict | None] = [None] * L.cmd_lag
    dof_st = L.dof_steps()
    dof_unit = max(40, int(round(0.8418 * dof_st)))

    mcu_mode = 0
    mcu_tgt = pos
    mcu_spd = float(L.vid_vmax)
    mcu_wob_streak = 0
    motor_busy = 0
    wob_active = 0
    last_vel_st = 0.0
    frame_idx = 0
    sent_cmds: list[dict] = []

    rng = random.Random(seed)
    dfd_rng = random.Random(4242 if seed == 1337 else (seed ^ 0x15A5))
    jitter = 0.065 if scenario == "static_jitter" else 0.025

    use_u3 = algo != "real_stock"
    use_m3_ballistic = algo in ("U3_ballistic_only", "U3_arch_nextgen")
    use_nodfd_ols    = algo in ("U3_arch_nextgen",)
    use_fast_lock    = algo in ("U3_arch_nextgen",)

    m4_drop_streak: dict[int, int] = {}
    m4_pos_streak: dict[int, int] = {}
    m4_dfd_streak = 0
    m4_dfd_last_f = -1
    m2_dfd_agree = 0
    m2_dfd_last_dir = 0
    m2_dfd_last_pos = 0
    m2_uni_dir = 0
    m2_uni_streak = 0
    m2_rev_cnt = 0
    m2_last_vdir = 0
    m2_frames_in_state = 0
    m2_ring: list[tuple[float, int, int]] = []
    m2_slope_dir = 0
    m2_slope_streak = 0
    m2_best_p = pos
    m2_best_hf = 0
    m2_best_age = 0
    m2_crash_guard = 0
    m3_ballistic_tgt: int | None = None
    m3_ballistic_active = False
    m3_has_moved = False
    m3_frames_in_state = 0
    m3_cooldown = 0
    cur_hf_now = 0
    cur_lf_now = 0
    cur_exp_now = pos

    def reset_m2_state():
        nonlocal m2_dfd_agree, m2_dfd_last_dir, m2_uni_dir, m2_uni_streak
        nonlocal m2_rev_cnt, m2_last_vdir, m2_frames_in_state, m2_ring
        nonlocal m2_slope_dir, m2_slope_streak, m2_best_p, m2_best_hf, m2_best_age, m2_crash_guard
        m2_dfd_agree = 0
        m2_dfd_last_dir = 0
        m2_uni_dir = 0
        m2_uni_streak = 0
        m2_rev_cnt = 0
        m2_last_vdir = 0
        m2_frames_in_state = 0
        m2_ring.clear()
        m2_slope_dir = 0
        m2_slope_streak = 0
        m2_best_p = pos
        m2_best_hf = 0
        m2_best_age = 0
        m2_crash_guard = 0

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
        if abs(last_vel_st) > 1800.0 or dfd_rng.random() < 0.06:
            return None
        ref_pos = pos_hist[2]
        true_t_pos = float(L.d_to_step(true_d_hist[2]))
        e_true_dof = (true_t_pos - ref_pos) / max(1.0, dof_st)
        sigma_dof = 0.30 + 0.12 * abs(e_true_dof)
        est_err_dof = max(-14.0, min(14.0, e_true_dof + dfd_rng.gauss(0.0, sigma_dof)))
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

    # --- Hook 1: 0x065FB810 (M2 far-pull ramp: boost ONLY when defocused; near focus -> native stock ramp!) ---
    def hle_m2_ramp(gdb: vq.GDB):
        step_cnt = gdb.rreg(0)
        dfd_st = struct.unpack("<I", gdb.rmem(tf.VA_AF_CTX + 0x714, 4))[0]
        # Only accelerate M2 shift when clearly defocused; when near focus (e.g. ramp_track), NEVER overshoot!
        is_defocused = (dfd_st == 2) or (cur_lf_now > 0 and cur_hf_now * 100 < cur_lf_now * 62)
        braking = (not is_defocused) or (
            len(m2_ring) >= 4 and m2_ring[-4][1] >= 80 and cur_hf_now > int(1.55 * m2_ring[-4][1])
        )
        if braking:
            # Native Panasonic gentle ramp (no 320% overshoot on in-focus moving ramps!)
            x0, x1, y0, y1 = 4, 14, 100, 140
        else:
            x0, x1, y0, y1 = 2, 12, 100, 260
        if step_cnt <= x0:
            pct = y0
        elif step_cnt >= x1:
            pct = y1
        else:
            pct = y0 + (y1 - y0) * (step_cnt - x0) // (x1 - x0)
        gdb.wreg(0, pct)
        return VA_M2_RAMP_NEXT

    # --- Hook 2: 0x065FEBC4 (M3 Ballistic Target Injector @ bl 0x0661DADC) ---
    def hle_m3_tgt_inj(gdb: vq.GDB):
        nonlocal m3_ballistic_active
        fp = gdb.rreg(11)
        orig_tgt = struct.unpack("<i", gdb.rmem(fp + 0x30, 4))[0]
        if m3_ballistic_tgt is not None and (orig_tgt - pos) * (m3_ballistic_tgt - pos) > 0:
            tgt = max(L.lo, min(L.hi, m3_ballistic_tgt))
            gdb.wreg(1, tgt & 0xFFFFFFFF)
            m3_ballistic_active = True
            return VA_M3_TGT_INJ_NEXT
        m3_ballistic_active = False
        gdb.wreg(1, orig_tgt & 0xFFFFFFFF)
        return VA_M3_TGT_INJ_NEXT

    # --- Hook 2: 0x06615934 (Dual-regime M3 Speed Governor) ---
    def hle_m3_vspd(gdb: vq.GDB):
        if m3_ballistic_tgt is not None or m3_ballistic_active:
            # Ballistic DFD jump -> FULL vid_vmax! (NEVER override reverse-leg blind CDAF scan!)
            spd = L.vid_vmax
        else:
            # Blind CDAF scan (No-DFD / Far-veto) -> Nyquist-optimal ~1.55 DoF/frame for clean peak capture
            nyq = int(round(1.55 * dof_st * 60.0))
            spd = max(12000, min(L.vid_vmax, nyq))
        gdb.wreg(0, spd)
        return VA_M3_VSPD_NEXT

    # --- Hook 3: 0x065FDFF8 (Calibrated Signed-Drop + DFD-Motion Per-Zone M4 Anti-Breathing) ---
    def hle_m4_unlk(gdb: vq.GDB):
        nonlocal m4_dfd_streak, m4_dfd_last_f
        z = gdb.rreg(0)
        za = tf.VA_AF_49ZONE + z * 0x248
        hf_cur = struct.unpack("<H", gdb.rmem(za + 0x22, 2))[0]
        hf_hi = struct.unpack("<H", gdb.rmem(za + 0x2E, 2))[0]
        hf_lo = struct.unpack("<H", gdb.rmem(za + 0x30, 2))[0]
        lf_cur = struct.unpack("<H", gdb.rmem(za + 0xB6, 2))[0]
        lf_hi = struct.unpack("<H", gdb.rmem(za + 0xC2, 2))[0]
        lf_lo = struct.unpack("<H", gdb.rmem(za + 0xC4, 2))[0]
        hf_mid = max(1, (hf_hi + hf_lo) // 2)
        lf_mid = max(1, (lf_hi + lf_lo) // 2)
        drop_h = (hf_mid - hf_cur) / hf_mid
        drop_l = (lf_mid - lf_cur) / lf_mid
        rise_h = (hf_cur - hf_mid) / hf_mid

        # DFD depth-shift wake (once per frame across zones): ONLY when optical blur also confirms drop_h >= 6%
        # AND z_dfd_m4 is valid (non-zero) — prevents stale/uninitialized DFD from ever waking a sharp static lock!
        if frame_idx != m4_dfd_last_f:
            m4_dfd_last_f = frame_idx
            dfd_st_m4 = struct.unpack("<I", gdb.rmem(tf.VA_AF_CTX + 0x714, 4))[0]
            z_cur_m4 = gdb.rmem(tf.VA_AF_CTX + 0x7E, 1)[0]
            z_dfd_m4 = struct.unpack("<i", gdb.rmem(tf.VA_AF_49ZONE + z_cur_m4 * 0x248 + 0x220, 4))[0]
            if z_dfd_m4 != 0 and (dfd_st_m4 == 2 or (dfd_st_m4 >= 1 and abs(z_dfd_m4 - pos) >= 1.50 * dof_st)):
                m4_dfd_streak += 1
            else:
                m4_dfd_streak = 0
        if m4_dfd_streak >= 3 and drop_h >= 0.06:
            m4_dfd_streak = 0
            m4_drop_streak[z] = 0
            gdb.wreg(0, 1)
            return None

        # Instant 1f wake on clear sharpness drop (>=22% HF or >=28% LF)
        if drop_h >= 0.22 or drop_l >= 0.28:
            m4_drop_streak[z] = 0
            m4_pos_streak[z] = 0
            gdb.wreg(0, 1)
            return None
        # Monotonic mild defocus (ramp_track): >=11.5% HF drop for 3 consecutive frames
        if drop_h >= 0.115:
            cnt = m4_drop_streak.get(z, 0) + 1
            m4_drop_streak[z] = cnt
            if cnt >= 3:
                m4_drop_streak[z] = 0
                gdb.wreg(0, 1)
                return None
        else:
            m4_drop_streak[z] = 0
        # Large positive contrast shift (scene changed to sharper/higher contrast): 5 frames
        if rise_h >= 0.38:
            pcnt = m4_pos_streak.get(z, 0) + 1
            m4_pos_streak[z] = pcnt
            if pcnt >= 5:
                m4_pos_streak[z] = 0
                gdb.wreg(0, 1)
                return None
        else:
            m4_pos_streak[z] = 0
        gdb.wreg(0, 0)
        return None

    # --- Hook 4: 0x0660276E (M2 verdict post-wrapper @ bl 0x06601DFE) ---
    def hle_m2_verdict_post(gdb: vq.GDB):
        nonlocal m2_dfd_agree, m2_dfd_last_dir, m2_dfd_last_pos
        nonlocal m2_uni_dir, m2_uni_streak, m2_rev_cnt, m2_last_vdir, m2_frames_in_state
        nonlocal m2_slope_dir, m2_slope_streak, m3_ballistic_tgt
        nonlocal m2_best_p, m2_best_hf, m2_best_age, m2_crash_guard

        v = gdb.rreg(0)
        r8 = gdb.rreg(8)
        m2_frames_in_state += 1
        if m2_crash_guard > 0:
            m2_crash_guard -= 1

        # Update global M2 best peak with gentle aging (>25 cycles) so scene changes never trap best_p
        if m2_ring:
            pk_recent = max(m2_ring[-min(4, len(m2_ring)):], key=lambda t: t[1])
            if pk_recent[1] > m2_best_hf:
                m2_best_hf = pk_recent[1]
                m2_best_p = pk_recent[0]
                m2_best_age = 0
            else:
                m2_best_age += 1
                if m2_best_age > 25:
                    m2_best_hf = int(m2_best_hf * 0.96)

        dfd_st = struct.unpack("<I", gdb.rmem(tf.VA_AF_CTX + 0x714, 4))[0]
        dfd_dir = struct.unpack("<b", gdb.rmem(tf.VA_AF_WOBBLE + 0x32, 1))[0]
        dfd_dist_10x = struct.unpack("<h", gdb.rmem(tf.VA_AF_WOBBLE + 0x36, 2))[0]
        # WOBBLE+0x36 is only populated by 0x06606B8A when dfd_st == 2 (when dfd_st == 1 it can hold a sentinel!)
        dfd_dist_dof = (abs(dfd_dist_10x) / 10.0) if (dfd_st == 2 and abs(dfd_dist_10x) < 1000) else 0.0
        z_cur = gdb.rmem(tf.VA_AF_CTX + 0x7E, 1)[0]
        z_dfd_pos = struct.unpack("<i", gdb.rmem(tf.VA_AF_49ZONE + z_cur * 0x248 + 0x220, 4))[0]

        if dfd_st == 2 and dfd_dir in (-1, 1):
            if dfd_dir == m2_dfd_last_dir:
                m2_dfd_agree += 1
                m2_dfd_last_pos = (m2_dfd_last_pos + z_dfd_pos) // 2
            else:
                m2_dfd_last_dir = dfd_dir
                m2_dfd_last_pos = z_dfd_pos
                m2_dfd_agree = 1
        else:
            m2_dfd_agree = 0
            m2_dfd_last_dir = 0

        vdir = 1 if v == 4 else (-1 if v == 5 else 0)
        if vdir != 0:
            if m2_last_vdir != 0 and vdir != m2_last_vdir:
                m2_rev_cnt += 1
            m2_last_vdir = vdir
            if vdir == m2_uni_dir:
                m2_uni_streak += 1
            else:
                m2_uni_dir = vdir
                m2_uni_streak = 1
        else:
            m2_uni_streak = 0

        # ---- Normalized Multi-Band (HF/mean + 0.5*LF/mean) 60Hz OLS slope tracker for No-DFD / Far-veto ----
        ols_dir = 0
        # Purely dimensionless scale-invariant far-bokeh gate (works on dim/low-contrast scenes too!):
        # Real far bokeh (>=3.5 DoF) has HF/LF < 0.45 (vs focus 0.60..0.98) and HF < 1500
        is_far_bokeh = (cur_lf_now >= 200) and (cur_hf_now * 100 < cur_lf_now * 45) and (cur_hf_now < 1500)
        if use_nodfd_ols and dfd_st == 0 and is_far_bokeh and len(m2_ring) >= 8:
            pts = m2_ring[-min(12, len(m2_ring)):]
            n_p = len(pts)
            xs_p = [p[0] for p in pts]
            hm = max(15.0, sum(p[1] for p in pts) / n_p)
            lm = max(15.0, sum(p[2] for p in pts) / n_p)
            ys_p = [(p[1] / hm) + 0.5 * (p[2] / lm) for p in pts]
            span = max(xs_p) - min(xs_p)
            xm = sum(xs_p) / n_p
            ym = sum(ys_p) / n_p
            sxx = sum((x - xm) ** 2 for x in xs_p)
            sxy = sum((x - xm) * (y - ym) for x, y in zip(xs_p, ys_p))
            if span >= 0.30 * dof_st and sxx > 1.0:
                rel_slope_dof = (sxy / sxx) * dof_st
                if rel_slope_dof > 0.065:
                    ols_dir = 1
                elif rel_slope_dof < -0.065:
                    ols_dir = -1
            if ols_dir != 0 and ols_dir == m2_slope_dir:
                m2_slope_streak += 1
            elif ols_dir != 0:
                m2_slope_dir = ols_dir
                m2_slope_streak = 1
            else:
                m2_slope_streak = 0
        elif not is_far_bokeh:
            m2_slope_streak = 0

        # ---- 1) Ballistic DFD M3 Jump & Fast Nyquist CDAF M3 Escalation ----
        if use_m3_ballistic and m3_cooldown == 0 and v in (4, 5, 6):
            if m2_dfd_agree >= 2:
                # Ballistic DFD jump ONLY for large jumps (>= 3.5 DoF) so 2-DoF moving ramps stay smooth in M2!
                if dfd_dist_dof >= 3.5:
                    m3_ballistic_tgt = m2_dfd_last_pos
                    v = 8 if m2_dfd_last_dir > 0 else 9
                else:
                    v = 4 if m2_dfd_last_dir > 0 else 5
            elif use_nodfd_ols and dfd_st == 0 and m2_slope_streak >= 1 and is_far_bokeh:
                # Far-bokeh No-DFD / Far-veto: NEVER let noise flip direction or fake summit!
                m2_rev_cnt = 0
                if m2_slope_streak >= 2:
                    m3_ballistic_tgt = None
                    v = 8 if m2_slope_dir > 0 else 9
                else:
                    v = 4 if m2_slope_dir > 0 else 5
            elif m2_uni_streak >= 8 and m2_rev_cnt == 0 and dfd_st != 1 and is_far_bokeh:
                m3_ballistic_tgt = None
                v = 8 if m2_uni_dir > 0 else 9

        # ---- 2) Instant Contrast-Crash M4-Lock Veto + Geometry-Verified Static Peak-Recall Guard ----
        # Stateless check (NO sticky timer!): only veto stock M4 lock if CURRENT frame hf is <75% of recent 12f peak!
        recent12_pk = max((t[1] for t in m2_ring[-12:]), default=0)
        if use_fast_lock and (v <= 3 or v >= 13):
            if recent12_pk >= 500 and cur_hf_now < int(0.75 * recent12_pk):
                v = 4 if m2_uni_dir > 0 else (5 if m2_uni_dir < 0 else (4 if m2_best_p > pos else 5))

        if use_fast_lock and m2_best_hf >= 500 and (not is_far_bokeh):
            # Strict static-wander geometry check:
            #   - On DFD lenses: DFD must agree m2_best_p is STILL the target (<= 0.75 DoF) AND on the SAME side of pos!
            #   - On No-DFD lenses: ONLY when stationary (drift <= 0.20 DoF over last 10f) — NEVER yank a moving ramp!
            if dfd_st >= 1:
                static_best_ok = (
                    abs(z_dfd_pos - m2_best_p) <= 0.75 * dof_st
                    and (z_dfd_pos - pos) * (m2_best_p - pos) > 0
                )
            elif len(m2_ring) >= 12:
                mn_now = sum(t[0] for t in m2_ring[-4:]) / 4.0
                mn_old = sum(t[0] for t in m2_ring[-12:-8]) / 4.0
                static_best_ok = abs(mn_now - mn_old) <= 0.20 * dof_st
            else:
                static_best_ok = False

            if (v <= 3 or v >= 13) and m2_rev_cnt >= 2 and m2_best_age <= 14 and m2_uni_streak <= 2 and static_best_ok:
                if cur_hf_now < int(0.88 * m2_best_hf) and abs(pos - m2_best_p) > 0.55 * dof_st:
                    p_lock = max(L.lo, min(L.hi, int(round(m2_best_p))))
                    gdb.wmem(tf.VA_AF_WOBBLE + 0x78, struct.pack("<i", p_lock))
                    v = 14
            elif v in (4, 5, 6) and m2_rev_cnt >= 2 and m2_uni_streak <= 2 and m2_best_age <= 14 and dfd_st != 2 and static_best_ok:
                prev_hf = m2_ring[-4][1] if len(m2_ring) >= 4 else cur_hf_now
                if cur_hf_now < int(0.88 * m2_best_hf) and cur_hf_now <= prev_hf and abs(pos - m2_best_p) > 0.70 * dof_st:
                    v = 4 if m2_best_p > pos else 5

        # ---- 3) Motion-Safe Peak-Confirmed Fast Summit Lock (native verdict 14 -> M4!) ----
        # Use 60Hz len(m2_ring) >= 16 (267ms), >=2 reversals (DFD near) / >=4 (No-DFD two-sided),
        # CURRENT hf >= 90% of peak, and 16-frame drift <= 0.25 DoF so static targets lock crisp & early while
        # moving ramps NEVER lock early!
        dfd_is_far = (dfd_st == 2 and dfd_dist_dof > 1.8)
        if use_fast_lock and v in (4, 5, 6) and m2_rev_cnt >= 2 and (not dfd_is_far) and (not is_far_bokeh):
            if len(m2_ring) >= 16:
                recent = m2_ring[-12:]
                prev4 = m2_ring[-16:-12]
                p_vals = [p[0] for p in recent]
                h_vals = [p[1] for p in recent]
                h_max = max(h_vals)
                span_recent = max(p_vals) - min(p_vals)
                mean_now = sum(p_vals[-4:]) / 4.0
                mean_old = sum(p[0] for p in prev4) / 4.0
                drift_dof = abs(mean_now - mean_old) / max(1.0, dof_st)
                if h_max >= 400 and span_recent <= 1.75 * dof_st and drift_dof <= 0.25:
                    if abs(pos - m2_best_p) <= 0.75 * dof_st and cur_hf_now >= int(0.90 * m2_best_hf):
                        p_pk = m2_best_p
                        lefts = [h for (p, h, _) in m2_ring if p <= p_pk - 0.22 * dof_st]
                        rights = [h for (p, h, _) in m2_ring if p >= p_pk + 0.22 * dof_st]
                        two_sided = bool(lefts and rights and min(lefts) <= 0.94 * m2_best_hf and min(rights) <= 0.94 * m2_best_hf)
                        if (dfd_st == 1 and m2_rev_cnt >= 2) or (dfd_st == 2 and dfd_dist_dof <= 1.8 and m2_rev_cnt >= 3) or (two_sided and m2_rev_cnt >= 4):
                            near_pk = [t for t in m2_ring if abs(t[0] - m2_best_p) <= 0.85 * dof_st]
                            p_lock = max(L.lo, min(L.hi, weighted_peak_centroid(near_pk if len(near_pk) >= 4 else recent)))
                            gdb.wmem(tf.VA_AF_WOBBLE + 0x78, struct.pack("<i", p_lock))
                            v = 14  # Native Panasonic M2 -> M4 lock!

        gdb.wreg(0, v)
        gdb.wmem(r8 + 56, struct.pack("<I", v))
        return VA_M2_VERDICT_NEXT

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

    extra_bps = []
    if use_u3:
        # 4 clean hooks only (native Panasonic M2 ramp at 0x065FB810 untouched -> zero ramp_track overshoot!)
        h[VA_M3_VSPD_BL] = hle_m3_vspd
        h[VA_M4_UNLK_FN] = hle_m4_unlk
        h[VA_M2_VERDICT_POST] = hle_m2_verdict_post
        h[VA_M3_TGT_INJ_BL] = hle_m3_tgt_inj
        extra_bps.extend([VA_M3_VSPD_BL, VA_M4_UNLK_FN, VA_M2_VERDICT_POST, VA_M3_TGT_INJ_BL])
    for bp_a in extra_bps:
        g.bp(bp_a)

    hit1 = 0
    hit05 = 0
    sq_err = 0.0
    m4_unlocks = 0
    prev_mst = g.rmem(tf.VA_AF_MAIN_SM, 1)[0]
    settle_f = None
    settle_streak = 0
    first_m4_f = None
    m3_frames = 0
    hunt_dof = 0.0
    prev_d = L.step_to_d(pos)
    trace_lines = []

    try:
        for f in range(n_frames):
            frame_idx = f + 1
            if m3_cooldown > 0:
                m3_cooldown -= 1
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
            cur_hf_now, cur_lf_now, cur_exp_now = hf, lf, exp_pos
            if prev_mst == 2:
                # Scene-jump detector: sudden >42% HF crash in <=6 frames -> clear stale OLS buffer ONLY (no sticky lock veto!)
                if len(m2_ring) >= 3:
                    recent_pk_6 = max(t[1] for t in m2_ring[-min(6, len(m2_ring)):])
                    if recent_pk_6 >= 600 and hf < int(0.58 * recent_pk_6):
                        m2_ring.clear()
                        m2_slope_streak = 0
                        m2_slope_dir = 0
                        m2_rev_cnt = 0
                        m2_uni_streak = 0
                        m2_best_hf = 0
                        m2_best_age = 0
                m2_ring.append((exp_pos, hf, lf))
                if len(m2_ring) > 24:
                    m2_ring.pop(0)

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

            mst = g.rmem(tf.VA_AF_MAIN_SM, 1)[0]
            if mst == 3:
                m3_frames += 1
                m3_frames_in_state += 1
                if mcu_mode == 0x1D:
                    m3_has_moved = True
                # Exit ballistic M3 as soon as the 0x1D command actually executed (even 1-frame jump!) and arrived at tgt!
                if m3_ballistic_active and m3_has_moved and motor_busy == 0 and abs(mcu_tgt - pos) <= 40.0:
                    g.wmem(tf.VA_AF_MAIN_SM, b"\x00")
                    m3_ballistic_active = False
                    m3_ballistic_tgt = None
                    m3_has_moved = False
                    m3_cooldown = 8
            else:
                if prev_mst == 3:
                    m3_ballistic_active = False
                    m3_ballistic_tgt = None
                    m3_has_moved = False
                    m3_cooldown = 8
                m3_frames_in_state = 0
            if mst != 2 and prev_mst == 2:
                reset_m2_state()
            if mst == 4 and first_m4_f is None and scenario != "static_jitter":
                first_m4_f = f
            if prev_mst == 4 and mst != 4 and f < step2_f:
                m4_unlocks += 1
            prev_mst = mst

            c = sent_cmds[-1] if sent_cmds else None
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
                    mcu_mode = cid
                    mcu_tgt = float(ec["tgt"])
                    mcu_spd = float(max(4000, ec["spd"]) if ec["spd"] else L.vid_vmax)
                    mcu_wob_streak = 0
                    wob_active = 0
                    d = mcu_tgt - pos
                    step = max(-mcu_spd / 60.0, min(mcu_spd / 60.0, d))
                    pos += step
                    motor_busy = 1 if abs(mcu_tgt - pos) > 20.0 else 0
                elif cid == 0x1B:
                    mcu_mode = 0
                    mcu_wob_streak = 0
                    wob_active = 0
                    motor_busy = 0
            else:
                if mcu_mode in (0x1D, 0x1C) and abs(mcu_tgt - pos) > 1.0:
                    d = mcu_tgt - pos
                    step = max(-mcu_spd / 60.0, min(mcu_spd / 60.0, d))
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

            if trace and f < 60:
                cid_s = f"{c['cid']:02x}" if c else "--"
                spd_s = c["spd"] if c else 0
                shf_s = c["wshf"] if c else 0
                tgt_s = c["tgt"] if c else 0
                trace_lines.append(
                    f"  f{f:2d} M{mst} cid={cid_s} pos={enc_i:5d}({last_vel_st:+6.0f}) err={e_now:+5.2f} hf={hf:4d} lf={lf:4d} shf={shf_s:+4d} spd={spd_s:5d} tgt={tgt_s:5d}"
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
    finally:
        for bp_a in extra_bps:
            g.unbp(bp_a)

    return {
        "hit1": 100.0 * hit1 / n_frames,
        "hit05": 100.0 * hit05 / n_frames,
        "rms": math.sqrt(sq_err / n_frames),
        "settle_ms": settle_f if settle_f is not None else n_frames * (1000.0 / 60.0),
        "m4_ms": first_m4_f * 16.67 if first_m4_f is not None else -1.0,
        "m3_f": m3_frames,
        "unlocks": m4_unlocks,
        "hunt": hunt_dof,
        "trace": trace_lines,
    }


def main() -> None:
    ap = vq.add_common_qemu_args(
        argparse.ArgumentParser(description="Offline Arch-U3 AF-C Ablation on True-Firmware Sim v3")
    )
    ap.add_argument("--frames", type=int, default=105)
    ap.add_argument("--algos", default="real_stock,U3_arch_nextgen")
    ap.add_argument("--trace-big", action="store_true")
    ap.add_argument("--ood", action="store_true", help="Also run unseen OOD lenses, focal stacks, RNG seed, and 1-Area AF mode")
    ap.add_argument("--ood-only", action="store_true", help="Run only the unseen OOD generalization suite")
    args = ap.parse_args()
    t0 = time.perf_counter()

    algos = [x.strip() for x in args.algos.split(",") if x.strip()]
    stacks = tf.load_stacks(tf.STACKS_BIN)
    lenses = tf.make_default_lenses(stacks)
    scenarios = ["small_rack", "med_pull", "big_pull", "ramp_track", "static_jitter"]

    snap_full = json.loads(tf.SNAP_FULL.read_text())
    snap_vid = json.loads(tf.SNAP_VID.read_text())
    base_regs = [(r["addr"], base64.b64decode(r["data_b64"])) for r in snap_full["regions"].values()]
    vid_regs = [(r["addr"], base64.b64decode(r["data_b64"])) for r in snap_vid["regions"].values()]
    qemu_bin = vq.resolve_qemu_bin(args.qemu)

    with tempfile.TemporaryDirectory(prefix="s5-iter-u3-") as td:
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
        with vq.QemuBox(qemu_bin, "3G", loads, td_path / "run") as qb:
            g = qb.gdb
            g.wmem(tf.RET_TRAP, b"\x00\xbf\x00\xbf")
            g.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
            g.bp(tf.RET_TRAP)
            vq.enable_normal_mmu(g, trap=tf.RET_TRAP)

            for a in [
                tf.VA_AF_IPC_SEND, tf.VA_AF_IPC_AUX, tf.VA_WOB_CLAMP, tf.VA_WOB_FEAT, tf.VA_DFD_PARSE,
                tf.VA_LENS_LIM, tf.VA_STILLS_VMAX, tf.VA_VIDEO_VMAX, tf.VA_LENS_VMIN,
                tf.VA_WOB_MAX, tf.VA_WOB_MIN, tf.VA_M3_ACTIVE, tf.VA_FOCUS_BUSY, tf.VA_WOB_ACTIVE,
                tf.VA_NEAR_END, tf.VA_FAR_END, tf.VA_TIMER_54M, tf.VA_DOF_UNIT_1, tf.VA_DOF_UNIT_2,
                0x065A06F6, 0x06511C84, 0x06597F50,
            ]:
                g.bp(a)

            if not args.ood_only:
                results: dict[str, list[tuple[str, bool, str, dict]]] = {a: [] for a in algos}
                print(f"=== SIM V3 ARCH-U ABLATION ({len(lenses)} Lenses x {len(scenarios)} Scenarios x {args.frames}f) ===")
                for L, stk in lenses:
                    for sc in scenarios:
                        row = []
                        for algo in algos:
                            do_tr = args.trace_big and L.name in ("lumix_s_50_18", "sigma_28_70_inv") and sc == "big_pull" and algo == algos[-1]
                            r = run_candidate_episode(g, base_regs, vid_regs, L, stk, algo, sc, args.frames, trace=do_tr)
                            results[algo].append((L.name, L.has_dfd, sc, r))
                            row.append(f"{r['hit1']:4.0f}%/{r['settle_ms']:4.0f}ms")
                            if do_tr:
                                print(f"  [TRACE {L.name} big_pull {algo} (M3={r['m3_f']}f M4={r['m4_ms']:.0f}ms)]")
                                for ln in r["trace"][:45]:
                                    print(ln)
                        print(f"{L.name:16s} {'DFD' if L.has_dfd else 'NO ':3s} {sc:13s} | " + " | ".join(row))
                    print("-" * (36 + 15 * len(algos)))

                print("\n=== AGGREGATED RESULTS (ALL 4 LENSES x 5 SCENARIOS) ===")
                print(f"{'Algorithm':20s} | {'Hit@1':6s} | {'Hit@.5':6s} | {'RMS':5s} | {'PullSettle':10s} | {'M4Lock':7s} | {'Unlk':4s} | {'Hunt':5s} | {'NoDFD Hit1/Set':15s}")
                print("-" * 102)
                for algo in algos:
                    rs = results[algo]
                    xs = [r for _, _, _, r in rs]
                    pulls = [r for _, _, sc, r in rs if sc != "static_jitter"]
                    m4s = [r["m4_ms"] for r in pulls if r["m4_ms"] >= 0]
                    nodfd = [r for _, dfd, _, r in rs if not dfd]
                    nodfd_p = [r for _, dfd, sc, r in rs if (not dfd) and sc != "static_jitter"]
                    print(
                        f"{algo:20s} | "
                        f"{sum(x['hit1'] for x in xs)/len(xs):5.1f}% | "
                        f"{sum(x['hit05'] for x in xs)/len(xs):5.1f}% | "
                        f"{sum(x['rms'] for x in xs)/len(xs):5.2f} | "
                        f"{sum(x['settle_ms'] for x in pulls)/len(pulls):8.0f}ms | "
                        f"{(sum(m4s)/len(m4s) if m4s else -1):5.0f}ms | "
                        f"{sum(x['unlocks'] for x in xs):4d} | "
                        f"{sum(x['hunt'] for x in xs)/len(xs):5.1f} | "
                        f"{sum(x['hit1'] for x in nodfd)/len(nodfd):5.1f}%/{sum(x['settle_ms'] for x in nodfd_p)/len(nodfd_p):4.0f}ms"
                    )
                print(f"\n=== PER-LENS BREAKDOWN (real_stock vs {algos[-1]}) ===")
                for L, _ in lenses:
                    st_r = [r for ln, _, _, r in results["real_stock"] if ln == L.name]
                    st_p = [r for ln, _, sc, r in results["real_stock"] if ln == L.name and sc != "static_jitter"]
                    nv_r = [r for ln, _, _, r in results[algos[-1]] if ln == L.name]
                    nv_p = [r for ln, _, sc, r in results[algos[-1]] if ln == L.name and sc != "static_jitter"]
                    print(
                        f"  {L.name:16s} ({'DFD' if L.has_dfd else 'NoDFD':5s}): "
                        f"Hit@1 {sum(x['hit1'] for x in st_r)/len(st_r):5.1f}% -> {sum(x['hit1'] for x in nv_r)/len(nv_r):5.1f}% "
                        f"({(sum(x['hit1'] for x in nv_r)-sum(x['hit1'] for x in st_r))/len(st_r):+5.1f}pp) | "
                        f"Settle {sum(x['settle_ms'] for x in st_p)/len(st_p):4.0f}ms -> {sum(x['settle_ms'] for x in nv_p)/len(nv_p):4.0f}ms | "
                        f"RMS {sum(x['rms'] for x in st_r)/len(st_r):4.2f} -> {sum(x['rms'] for x in nv_r)/len(nv_r):4.2f} | "
                        f"Unlk {sum(x['unlocks'] for x in st_r):2d} -> {sum(x['unlocks'] for x in nv_r):2d}"
                    )
            if args.ood or args.ood_only:
                # Pick genuinely unseen held-out stacks from different rooms/scenes!
                used_names = {stk["name"] for _, stk in lenses}
                ood_stks = [s for s in stacks if s["name"] not in used_names and s.get("split", 0) >= 1 and s.get("peak_hf", 0) > 1000]
                if len(ood_stks) < 2:
                    ood_stks = [s for s in stacks if s["name"] not in used_names and s.get("peak_hf", 0) > 1000]
                stk_ood_a = ood_stks[0]
                stk_ood_b = ood_stks[len(ood_stks) // 2]
                ood_cases = [
                    # (label, TrueFilLens, stk, scenarios, seed, af_area_mode)
                    (
                        "OOD tele_135_20 (DFD, thin DoF, unseen held-out stk+seed)",
                        tf.TrueFilLens(
                            name="tele_135_20", f_mm=135.0, ap=2.0, d_max=1.0 / 0.85,
                            far_lim=1600, near_lim=32000, vmax=280000, vid_vmax=140000,
                            cmd_lag=2, wob_gain=0.80, sa=0.10, ev=0.95, has_dfd=True,
                        ),
                        stk_ood_a,
                        ["small_rack", "med_pull", "big_pull", "ramp_track", "static_jitter"],
                        7777,
                        None,
                    ),
                    (
                        "OOD cine_35_14 (NoDFD, +pol, slow motor, unseen held-out stk+seed)",
                        tf.TrueFilLens(
                            name="cine_35_14", f_mm=35.0, ap=1.4, d_max=1.0 / 0.30,
                            far_lim=2000, near_lim=18000, vmax=84000, vid_vmax=42000,
                            cmd_lag=2, wob_gain=0.84, sa=-0.08, ev=0.85, has_dfd=False,
                        ),
                        stk_ood_b,
                        ["small_rack", "med_pull", "big_pull", "ramp_track", "static_jitter"],
                        8888,
                        None,
                    ),
                    (
                        "OOD 1-Area AF (0x0001 bidir DFD) on lumix_s_50_18",
                        lenses[0][0],
                        lenses[0][1],
                        ["med_pull", "big_pull", "ramp_track", "static_jitter"],
                        9999,
                        0x0001,
                    ),
                ]
                print(f"\n=== OOD GENERALIZATION SUITE (UNSEEN LENSES / STACKS / SEEDS / 1-AREA AF) ===")
                ood_all: dict[str, list[tuple[str, dict]]] = {"real_stock": [], algos[-1]: []}
                for label, oL, ostk, oscs, oseed, omode in ood_cases:
                    print(f"  -- {label} (stk={ostk['name']}, dof={oL.dof_steps():.0f}st) --")
                    for sc in oscs:
                        r_st = run_candidate_episode(g, base_regs, vid_regs, oL, ostk, "real_stock", sc, args.frames, seed=oseed, af_area_mode=omode)
                        r_nv = run_candidate_episode(g, base_regs, vid_regs, oL, ostk, algos[-1], sc, args.frames, seed=oseed, af_area_mode=omode)
                        ood_all["real_stock"].append((sc, r_st))
                        ood_all[algos[-1]].append((sc, r_nv))
                        print(f"    {oL.name:14s} {sc:13s} | {r_st['hit1']:4.0f}%/{r_st['settle_ms']:4.0f}ms | {r_nv['hit1']:4.0f}%/{r_nv['settle_ms']:4.0f}ms ({r_nv['hit1']-r_st['hit1']:+5.1f}pp)")
                print("\n  OOD AGGREGATE (14 unseen episodes):")
                for k in ("real_stock", algos[-1]):
                    xs = [r for _, r in ood_all[k]]
                    ps = [r for sc, r in ood_all[k] if sc != "static_jitter"]
                    print(
                        f"    {k:18s}: Hit@1={sum(x['hit1'] for x in xs)/len(xs):5.1f}% | "
                        f"Hit@0.5={sum(x['hit05'] for x in xs)/len(xs):5.1f}% | "
                        f"RMS={sum(x['rms'] for x in xs)/len(xs):4.2f} | "
                        f"PullSettle={sum(x['settle_ms'] for x in ps)/len(ps):4.0f}ms | "
                        f"Unlk={sum(x['unlocks'] for x in xs):2d} | "
                        f"Hunt={sum(x['hunt'] for x in xs)/len(xs):4.1f}"
                    )
            print(f"\nTotal elapsed: {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
