#!/usr/bin/env python3
"""
test_true_fw_fil_qemu.py — True-Firmware Upstream Multi-Lens Closed-Loop ARMv7 QEMU-FIL

Replaces the hand-written toy stock state machine with 100% REAL Panasonic LUMIX DC-S5
(MC801 V2.90) `03_program.bin` upstream AF-C machine code running on Cortex-A7 QEMU:
  `0x0661247A` (60Hz AF tick)
    -> `0x06612152` (74-zone Venus Engine ISP AF-stat DMA ingest from 0x08B25850)
    -> `0x0660611A` (real M0/M1/M2/M3/M4 AF-C/DFD state machine: 0x066023F6, 0x065FEABA, 0x065FE2C0)
    -> `0x06611838` (post-SM drive/assist gate)
    -> `0x06612DEE` -> [optional afcnxt.s5p hook] -> `0x0661143E` -> `0x0664F5BA` (IPC dispatch)

Driven by:
  - Real calibrated open camera focal stacks (`real_focal_stacks_v2.bin`) + realistic indoor HF/LF jitter
  - SysID-calibrated 2-3f L-mount lens physics (half-cycle wobble + 0x1D/0x1C motor drive)
  - 4 cross-lens profiles parameterized via the real leaf hardware getters (0x0665D1FC/AF98/AFF8/CE94/CEEA + 0x06611414)

Evaluates side-by-side:
  1. `real_stock`       : 100% unmodified Panasonic V2.90 firmware
  2. `v10_hook_06612dee`: Current compiled `out/mods/afcnxt.s5p` v10 (Retrodiction Gate!)
  3. `internal_knobs`   : Non-destructive internal Panasonic AF-C tuning (M2 ramp + shrink + M3 speed + M4 hysteresis)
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

RET_TRAP        = 0x0A003F00
VA_AF_TICK      = 0x0661247A
VA_AF_STAGE_BL  = 0x06612DEE
VA_AF_IPC_SEND  = 0x0664F5BA
VA_AF_IPC_AUX   = 0x0664F5F6
VA_WOB_CLAMP    = 0x066267B8
VA_WOB_FEAT     = 0x0665CDF2

# Leaf lens / HW getters (exact MC801 V2.90 VAs)
VA_LENS_LIM     = 0x0665D1FC
VA_STILLS_VMAX  = 0x0665AF98
VA_VIDEO_VMAX   = 0x0665AFF8
VA_LENS_VMIN    = 0x0665B02E
VA_WOB_MAX      = 0x0665CE94
VA_WOB_MIN      = 0x0665CEEA
VA_M3_ACTIVE    = 0x0665CA86
VA_FOCUS_BUSY   = 0x0665C8D6
VA_WOB_ACTIVE   = 0x066598A4
VA_NEAR_END     = 0x0665C9EE
VA_FAR_END      = 0x0665CA3A
VA_TIMER_54M    = 0x066C19E2
VA_DOF_UNIT_1   = 0x06611414
VA_DOF_UNIT_2   = 0x0661329A

# Internal AF-C choke points (for non-destructive knob evaluation)
VA_CALC_WOB_SHF = 0x065FAFBA
VA_CALC_AF_SPD  = 0x06615522
VA_M4_CHK_UNLK  = 0x065FDFF8

# Key DRAM addresses
VA_AF_MAIN_SM   = 0x08A94940
VA_VSYNC_STAT   = 0x08A94A5C
VA_ISP_STATS    = 0x08B25850
VA_AF_CTX       = 0x08B25CAC
VA_AF_49ZONE    = 0x08B26450
VA_AF_WOBBLE    = 0x08B30E10
VA_AF_BUS       = 0x090C5D30
VA_STAT_READY   = 0x090C7A92

SNAP_FULL   = Path("/work/output/af_sim/snapshots/pure_stock_complete_af_dfd_ram.json")
SNAP_VID    = Path("/work/output/af_sim/snapshots/golden_vid_afc.json")
STACKS_BIN  = Path("/work/output/af_sim/open_datasets/real_focal_stacks_v2.bin")
COC_1DOF    = 0.030


def load_stacks(path: Path) -> list[dict]:
    raw = path.read_bytes()
    magic, ver, n, nsl, nz, _, _ = struct.unpack_from("<8sIIIIII", raw, 0)
    assert magic == b"AFSTK002" and ver == 2 and nsl == 49 and nz == 6
    off = 32
    out = []
    rec_hf_sz = nsl * nz * 2
    for _ in range(n):
        nm, eg, sp, stype, _, _ = struct.unpack_from("<48s24sBBBB", raw, off)
        fvals = struct.unpack_from("<13f", raw, off + 76)
        off += 128
        hf = struct.unpack_from(f"<{nsl*nz}H", raw, off); off += rec_hf_sz
        lf = struct.unpack_from(f"<{nsl*nz}H", raw, off); off += rec_hf_sz
        out.append({
            "name": nm.split(b"\x00", 1)[0].decode(),
            "split": sp,
            "peak_slice": fvals[0],
            "dof_slices": fvals[1],
            "peak_hf": fvals[2],
            "hf": [hf[i*6:(i+1)*6] for i in range(nsl)],
            "lf": [lf[i*6:(i+1)*6] for i in range(nsl)],
        })
    return out


class TrueFilLens:
    def __init__(self, name: str, f_mm: float, ap: float, d_max: float,
                 far_lim: int, near_lim: int, vmax: int, vid_vmax: int,
                 cmd_lag: int, wob_gain: float, sa: float, ev: float, has_dfd: bool):
        self.name = name
        self.f_mm = f_mm
        self.ap = ap
        self.d_max = d_max
        self.far_lim = far_lim
        self.near_lim = near_lim
        self.lo = min(far_lim, near_lim)
        self.hi = max(far_lim, near_lim)
        self.vmax = vmax
        self.vid_vmax = vid_vmax
        self.cmd_lag = cmd_lag
        self.wob_gain = wob_gain
        self.sa = sa
        self.ev = ev
        self.has_dfd = has_dfd

    def step_to_d(self, s: float) -> float:
        u = max(0.0, min(1.0, (s - self.far_lim) / (self.near_lim - self.far_lim)))
        return self.d_max * u

    def d_to_step(self, d: float) -> int:
        u = max(0.0, min(1.0, d / self.d_max))
        return int(round(self.far_lim + (self.near_lim - self.far_lim) * u))

    def err_dof(self, true_d: float, lens_d: float) -> float:
        return ((self.f_mm * self.f_mm * 0.001 / self.ap) * (true_d - lens_d)) / COC_1DOF

    def dof_steps(self) -> float:
        dd = COC_1DOF * self.ap / (self.f_mm * self.f_mm * 0.001)
        return max(32.0, min(1600.0, abs(self.near_lim - self.far_lim) * (dd / self.d_max)))


def sample_stack_hf_lf(stk: dict, L: TrueFilLens, e_dof: float, rng: random.Random, jitter: float) -> tuple[int, int, int]:
    sgn = 1.0 if e_dof >= 0 else -1.0
    u = e_dof * max(0.55, min(1.45, 1.0 + L.sa * sgn))
    kf = stk["peak_slice"] + u * stk["dof_slices"]
    tail = 1.0
    if kf < 0.0:
        over = -kf / (stk["dof_slices"] + 1.0)
        tail = 1.0 / (1.0 + 0.14 * over + 0.04 * over * over)
        kf = 0.0
    elif kf > 48.0:
        over = (kf - 48.0) / (stk["dof_slices"] + 1.0)
        tail = 1.0 / (1.0 + 0.14 * over + 0.04 * over * over)
        kf = 48.0
    k0 = int(math.floor(kf))
    k1 = min(48, k0 + 1)
    fr = kf - k0
    # Pool primary center zones 0..2 from real calibrated stack
    h_raw = sum((1.0 - fr) * stk["hf"][k0][z] + fr * stk["hf"][k1][z] for z in range(3)) / 3.0
    l_raw = sum((1.0 - fr) * stk["lf"][k0][z] + fr * stk["lf"][k1][z] for z in range(3)) / 3.0
    noise_h = 1.0 + rng.gauss(0.0, jitter)
    noise_l = 1.0 + rng.gauss(0.0, jitter * 0.85)
    hf = int(max(12, min(65535, round(h_raw * tail * L.ev * noise_h))))
    lf = int(max(12, min(65535, round(l_raw * math.sqrt(tail) * L.ev * noise_l))))
    b2 = int(max(12, min(65535, round(0.5 * (hf + lf)))))
    return hf, lf, b2


def run_true_episode(
    g: vq.GDB,
    base_regs: list[tuple[int, bytes]],
    vid_regs: list[tuple[int, bytes]],
    stock_bl_bytes: bytes,
    hook_bl_bytes: bytes,
    L: TrueFilLens,
    stk: dict,
    mode: str,
    scenario: str,
    n_frames: int = 130,
) -> dict:
    """Run closed-loop episode executing 100% REAL Panasonic `0x0661247A` in Cortex-A7 QEMU."""
    # Restore clean DRAM snapshot
    for a, b in base_regs:
        g.wmem(a, b)
    for a, b in vid_regs:
        g.wmem(a, b)

    # Toggle afcnxt.s5p BL hook at 0x06612DEE cleanly
    if mode == "v10_hook":
        g.wmem(VA_AF_STAGE_BL, hook_bl_bytes)
        # Reset plugin internal state via 1 idle frame at 0x06612DEE
        g.wmem(VA_AF_MAIN_SM, b"\x00")
    else:
        g.wmem(VA_AF_STAGE_BL, stock_bl_bytes)

    # Configure virtual lens limits & DFD capability bit in real Panasonic RAM
    g.wmem(VA_AF_CTX + 0x20, struct.pack("<ii", L.far_lim, L.near_lim))
    g.wmem(VA_AF_CTX + 0x10, struct.pack("<I", L.vmax))
    bus180 = struct.unpack("<H", g.rmem(VA_AF_BUS + 0x180, 2))[0]
    bus180 = (bus180 | 1) if L.has_dfd else (bus180 & ~1)
    g.wmem(VA_AF_BUS + 0x180, struct.pack("<H", bus180))

    # Apply internal Panasonic ROM/RAM knobs if mode == "internal_knobs"
    # Note: we patch ONLY the verified ROM tables inside QEMU RAM (for fast A/B evaluation)
    # and restore stock ROM bytes after each run!
    orig_rom = {}
    if mode == "internal_knobs":
        rom_patches = {
            # 1. M2 far-pull ramp-up LUT (0x06306372..74, hookable via BL 0x065FB810): start ramping at step 3 instead of 8 (x=[3,18], y=[100%,400%])
            0x06306372: struct.pack("<HH", 0x0312, 0x0A28),
            # 2. M3 video speed cap scalar (0x0630582A, hookable via BL 0x06615934): 14080 -> 28160 (2.0x video speed cap!)
            0x0630582A: struct.pack("<H", 28160),
            # 3. M4 anti-false-unlock hysteresis (0x06305A56 & 0x06305A4E, hookable via BL 0x065FE542/7E/BC): 5-10f delay + ±15% band on Sens +3
            0x06305A56: struct.pack("<4H", 128, 96, 64, 64),
            0x06305A4E: struct.pack("<H", 154),
        }
        for pa, pb in rom_patches.items():
            orig_rom[pa] = g.rmem(pa, len(pb))
            g.wmem(pa, pb)

    # Scenario trajectory in diopters
    dd_1dof = COC_1DOF * L.ap / (L.f_mm * L.f_mm * 0.001)
    d_mid = 0.45 * L.d_max
    if scenario == "med_pull":
        jump = min(3.5 * dd_1dof, 0.22 * L.d_max)
        d_start = max(0.08 * L.d_max, d_mid + jump)
        d_t1 = d_mid
        d_t2 = max(0.08 * L.d_max, d_mid - jump)
        step2_f = 75
    elif scenario == "big_pull":
        jump = min(9.0 * dd_1dof, 0.34 * L.d_max)
        d_start = max(0.08 * L.d_max, d_mid + jump)
        d_t1 = max(0.08 * L.d_max, d_mid - 0.5 * jump)
        d_t2 = d_t1
        step2_f = 999
    else:  # static_jitter
        jump = min(2.0 * dd_1dof, 0.15 * L.d_max)
        d_start = max(0.08 * L.d_max, d_mid + jump)
        d_t1 = d_mid
        d_t2 = d_mid
        step2_f = 999

    pos = float(L.d_to_step(d_start))
    pos_hist = [pos, pos, pos, pos]
    cmd_q: list[dict | None] = [None] * L.cmd_lag
    dof_st = int(round(L.dof_steps()))
    motor_busy = 0
    wob_active = 0
    frame_idx = 0
    sent_cmds: list[dict] = []

    # Dynamic HLE callbacks for leaf lens/HW functions
    def hle_ipc_send(gdb: vq.GDB) -> None:
        cid = gdb.rreg(0)
        tgt = struct.unpack("<i", gdb.rmem(VA_AF_BUS + 0x390, 4))[0]
        spd = struct.unpack("<I", gdb.rmem(VA_AF_BUS + 0x39C, 4))[0]
        wamp = struct.unpack("<H", gdb.rmem(VA_AF_BUS + 0x3A2, 2))[0]
        wshf = struct.unpack("<h", gdb.rmem(VA_AF_BUS + 0x3A4, 2))[0]
        wdir = gdb.rmem(VA_AF_BUS + 0x3A6, 1)[0]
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

    h = {
        VA_AF_IPC_SEND: hle_ipc_send,
        VA_AF_IPC_AUX:  lambda gdb: gdb.wreg(0, 0),
        VA_WOB_CLAMP:   lambda gdb: gdb.wreg(0, 0),
        VA_WOB_FEAT:    lambda gdb: gdb.wreg(0, 1),
        VA_LENS_LIM:    hle_lens_lim,
        VA_STILLS_VMAX: lambda gdb: gdb.wreg(0, L.vmax),
        VA_VIDEO_VMAX:  lambda gdb: gdb.wreg(0, L.vid_vmax),
        VA_LENS_VMIN:   lambda gdb: gdb.wreg(0, 4000),
        VA_WOB_MAX:     lambda gdb: gdb.wreg(0, max(60, min(280, int(0.65 * dof_st)))),
        VA_WOB_MIN:     lambda gdb: gdb.wreg(0, max(16, min(48, int(0.08 * dof_st)))),
        VA_M3_ACTIVE:   lambda gdb: gdb.wreg(0, motor_busy),
        VA_FOCUS_BUSY:  lambda gdb: gdb.wreg(0, motor_busy),
        VA_WOB_ACTIVE:  lambda gdb: gdb.wreg(0, wob_active),
        VA_NEAR_END:    lambda gdb: gdb.wreg(0, 1 if abs(pos - L.near_lim) <= 20 else 0),
        VA_FAR_END:     lambda gdb: gdb.wreg(0, 1 if abs(pos - L.far_lim) <= 20 else 0),
        VA_TIMER_54M:   lambda gdb: gdb.wreg(0, (frame_idx * 900000) & 0xFFFFFFFF),
        VA_DOF_UNIT_1:  lambda gdb: gdb.wreg(0, max(40, int(dof_st * 0.35))),
        VA_DOF_UNIT_2:  lambda gdb: gdb.wreg(0, max(40, int(dof_st * 0.35))),
        0x065A06F6:     lambda gdb: gdb.wreg(0, 0),
        0x06511C84:     lambda gdb: gdb.wreg(0, 0),
        0x06597F50:     lambda gdb: gdb.wreg(0, 0),
    }

    rng = random.Random(1337)
    jitter = 0.06 if scenario == "static_jitter" else 0.025

    hit1 = 0
    hit05 = 0
    sq_err = 0.0
    m4_frames = 0
    m3_frames = 0
    m4_unlocks = 0
    prev_mst = 0
    settle_f = None
    settle_streak = 0
    hunt_dof = 0.0
    prev_d = L.step_to_d(pos)

    for f in range(n_frames):
        frame_idx = f + 1
        true_d = d_t1 if f < step2_f else d_t2
        exp_pos = 0.325 * pos_hist[0] + 0.500 * pos_hist[1] + 0.175 * pos_hist[2]
        exp_i = int(round(exp_pos))
        enc_i = int(round(pos))

        lens_d = L.step_to_d(pos)
        exp_d = L.step_to_d(exp_pos)
        e_now = L.err_dof(true_d, lens_d)
        e_exp = L.err_dof(true_d, exp_d)

        hf, lf, b2 = sample_stack_hf_lf(stk, L, e_exp, rng, jitter)
        isp_buf = bytearray(74 * 12)
        for z in range(74):
            struct.pack_into("<III", isp_buf, z * 12, hf, lf, b2)
        g.wmem(VA_ISP_STATS, bytes(isp_buf))
        g.wmem(VA_STAT_READY, b"\x01")
        g.wmem(VA_AF_BUS + 0x4AE, b"\x01")
        g.wmem(VA_AF_BUS + 0x4B0, struct.pack("<i", enc_i))
        g.wmem(VA_VSYNC_STAT + 0x34, struct.pack("<i", exp_i))
        g.wmem(VA_AF_BUS + 0x404, struct.pack("<4i", int(round(pos_hist[0])), int(round(pos_hist[1])), int(round(pos_hist[2])), int(round(pos_hist[3]))))

        sent_cmds.clear()
        vq.run_thumb(g, VA_AF_TICK, 0x0A002FF0, {RET_TRAP}, h, r0=0, lr=RET_TRAP)

        mst = g.rmem(VA_AF_MAIN_SM, 1)[0]
        if mst == 4:
            m4_frames += 1
        elif mst == 3:
            m3_frames += 1
        if prev_mst == 4 and mst != 4 and f < step2_f:
            m4_unlocks += 1
        prev_mst = mst

        c = sent_cmds[-1] if sent_cmds else None
        cmd_q = [c] + cmd_q[:-1]
        ec = cmd_q[-1]
        motor_busy = 0
        wob_active = 0
        if ec is not None:
            cid = ec["cid"]
            if cid == 0x1E:
                wob_active = 1
                wob = (1.0 if ec["wdir"] else -1.0) * ec["wamp"] * L.wob_gain
                pos += ec["wshf"] + wob
            elif cid in (0x1D, 0x1C):
                spd_e = max(4000, ec["spd"]) if ec["spd"] else L.vid_vmax
                d = ec["tgt"] - pos
                step = max(-spd_e / 60.0, min(spd_e / 60.0, d))
                pos += step
                if abs(ec["tgt"] - pos) > 20:
                    motor_busy = 1
        pos = max(float(L.lo), min(float(L.hi), pos))
        pos_hist = [pos] + pos_hist[:3]

        ae = abs(e_now)
        if ae <= 1.0:
            hit1 += 1
        if ae <= 0.5:
            hit05 += 1
        sq_err += ae * ae
        if f >= 40:
            hunt_dof += abs(L.err_dof(lens_d, prev_d))
        prev_d = lens_d
        if settle_f is None and f >= 3:
            if ae <= 1.0:
                settle_streak += 1
                if settle_streak >= 4:
                    settle_f = (f - 3) * (1000.0 / 60.0)
            else:
                settle_streak = 0

    # Restore any patched ROM bytes
    for pa, pb in orig_rom.items():
        g.wmem(pa, pb)

    return {
        "hit1": 100.0 * hit1 / n_frames,
        "hit05": 100.0 * hit05 / n_frames,
        "rms": math.sqrt(sq_err / n_frames),
        "settle_ms": settle_f if settle_f is not None else n_frames * (1000.0 / 60.0),
        "m4_pct": 100.0 * m4_frames / n_frames,
        "m3_pct": 100.0 * m3_frames / n_frames,
        "unlocks": m4_unlocks,
        "hunt": hunt_dof,
    }


def main() -> None:
    ap = vq.add_common_qemu_args(
        argparse.ArgumentParser(description="True-Firmware Upstream Multi-Lens Closed-Loop ARMv7 QEMU-FIL")
    )
    ap.add_argument("--frames", type=int, default=110, help="Frames per episode")
    args = ap.parse_args()
    t0 = time.perf_counter()

    stacks = load_stacks(STACKS_BIN)
    dev_stks = [s for s in stacks if s["split"] == 0]
    ood_stks = [s for s in stacks if s["split"] == 1]

    snap_full = json.loads(SNAP_FULL.read_text())
    snap_vid = json.loads(SNAP_VID.read_text())
    base_regs = [(r["addr"], base64.b64decode(r["data_b64"])) for r in snap_full["regions"].values()]
    vid_regs = [(r["addr"], base64.b64decode(r["data_b64"])) for r in snap_vid["regions"].values()]

    lenses = [
        (TrueFilLens("lumix_s_50_18",   50.0, 1.8, 2.22, 8371, 41665, 97920, 24000, 3, 0.50, 0.14, 0.45, True),  dev_stks[5]),
        (TrueFilLens("lumix_20_60_w",   20.0, 3.5, 6.67, 4200, 11200, 62000, 14500, 2, 0.55, -0.08, 0.60, True), dev_stks[20]),
        (TrueFilLens("lumix_s_85_18",   85.0, 1.8, 1.25, 5000, 48000, 82000, 19200, 3, 0.50, -0.18, 0.50, True), ood_stks[2]),
        (TrueFilLens("sigma_28_70_inv", 70.0, 2.8, 2.63, 38000, 6000, 54000, 16200, 2, 0.55, -0.24, 0.55, False), ood_stks[10]),
    ]
    scenarios = ["med_pull", "static_jitter"]

    qemu_bin = vq.resolve_qemu_bin(args.qemu)
    mod_man = json.loads(args.mod_manifest.read_text(encoding="utf-8"))
    ledger_addr = int(mod_man["exported_symbols"]["g_plugin_ledger"], 16)

    with tempfile.TemporaryDirectory(prefix="s5-true-fw-fil-") as td:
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

        with vq.QemuBox(qemu_bin, "3G", loads, td_path / "run_true_fil") as qb:
            g = qb.gdb
            g.wmem(RET_TRAP, b"\x00\xbf\x00\xbf")
            g.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
            g.bp(RET_TRAP)
            vq.enable_normal_mmu(g, trap=RET_TRAP)

            stock_bl_bytes = g.rmem(VA_AF_STAGE_BL, 4)

            # Boot DevKit + afcnxt.s5p once to install plugin into DRAM and capture patched BL instruction
            vg = vq.OpenVGCanvas(960, 640)
            h_boot, _, _ = vq.make_hle(sd, vg)
            for a in list(h_boot) + [0x064759CA]:
                g.bp(a)
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h_boot, r0=0x0A003000)
            led = vq.read_ledger(g, ledger_addr)
            assert led["loaded_count"] == 1 and led["trace"] == "A"
            hook_bl_bytes = g.rmem(VA_AF_STAGE_BL, 4)
            assert hook_bl_bytes != stock_bl_bytes
            for a in list(h_boot) + [0x064759CA]:
                g.unbp(a)

            # Set persistent breakpoints for leaf HW stubs
            for a in [
                VA_AF_IPC_SEND, VA_AF_IPC_AUX, VA_WOB_CLAMP, VA_WOB_FEAT,
                VA_LENS_LIM, VA_STILLS_VMAX, VA_VIDEO_VMAX, VA_LENS_VMIN,
                VA_WOB_MAX, VA_WOB_MIN, VA_M3_ACTIVE, VA_FOCUS_BUSY,
                VA_WOB_ACTIVE, VA_NEAR_END, VA_FAR_END, VA_TIMER_54M,
                VA_DOF_UNIT_1, VA_DOF_UNIT_2, 0x065A06F6, 0x06511C84, 0x06597F50,
            ]:
                g.bp(a)

            modes = ["real_stock", "v10_hook", "internal_knobs"]
            agg = {m: {"hit1": 0.0, "hit05": 0.0, "rms": 0.0, "settle": 0.0, "m4": 0.0, "unlocks": 0, "hunt": 0.0, "n": 0} for m in modes}

            print(f"=== TRUE-FIRMWARE UPSTREAM (0x0661247A) MULTI-LENS QEMU-FIL ({args.frames}f/ep) ===")
            print(f"{'Lens':16s} | {'Scenario':13s} | {'Mode':14s} | {'Hit@1':6s} | {'Hit@.5':6s} | {'RMS':5s} | {'Settle':7s} | {'M4%':5s} | {'Unlk':4s} | {'Hunt':5s}")
            print("-" * 108)
            for L, stk in lenses:
                for sc in scenarios:
                    for m in modes:
                        r = run_true_episode(g, base_regs, vid_regs, stock_bl_bytes, hook_bl_bytes, L, stk, m, sc, n_frames=args.frames)
                        agg[m]["hit1"] += r["hit1"]
                        agg[m]["hit05"] += r["hit05"]
                        agg[m]["rms"] += r["rms"]
                        agg[m]["settle"] += r["settle_ms"]
                        agg[m]["m4"] += r["m4_pct"]
                        agg[m]["unlocks"] += r["unlocks"]
                        agg[m]["hunt"] += r["hunt"]
                        agg[m]["n"] += 1
                        print(f"{L.name:16s} | {sc:13s} | {m:14s} | {r['hit1']:5.1f}% | {r['hit05']:5.1f}% | {r['rms']:5.2f} | {r['settle_ms']:5.0f}ms | {r['m4_pct']:4.1f}% | {r['unlocks']:4d} | {r['hunt']:5.1f}")
                    print("-" * 108)

            print("\n=== AGGREGATED TRUE-FIRMWARE COMPARISON (4 Lenses x 2 Scenarios) ===")
            print(f"{'Mode':16s} | {'Hit@1':7s} | {'Hit@.5':7s} | {'RMS':6s} | {'Settle':8s} | {'M4 Lock%':8s} | {'FalseUnlk':9s} | {'Hunt':6s}")
            print("-" * 86)
            for m in modes:
                a = agg[m]
                n = a["n"]
                print(f"{m:16s} | {a['hit1']/n:6.1f}% | {a['hit05']/n:6.1f}% | {a['rms']/n:6.2f} | {a['settle']/n:6.0f}ms | {a['m4']/n:7.1f}% | {a['unlocks']:9d} | {a['hunt']/n:6.2f}")
            print(f"\n[DONE] True-Firmware Upstream QEMU-FIL completed in {time.perf_counter() - t0:.1f}s")


if __name__ == "__main__":
    main()
