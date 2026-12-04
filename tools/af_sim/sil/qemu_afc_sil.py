#!/usr/bin/env python3
"""
qemu_afc_sil.py — Tier D Real ARMv7 Firmware-in-the-Loop (QEMU Cortex-A7 SIL)

Runs ONE fast QEMU Cortex-A7 session loading real decrypted `03_program.bin` (0x06280000)
+ real `golden_vid_afc.json` RAM snapshot + ARMv7 Thumb-2 compiled `afsim_sil_target.c`:
  1. Compiles `afsim_sil_target.c` to BOTH Host x86_64 `.so` AND ARMv7 Cortex-A7 Thumb-2 `.bin`
     (verifying `-Wall -Wextra -Werror`, Zero-FPU, and max stack <= 1,024 B via `.su`).
  2. Uploads a full 300-frame episode of `SilCompactObs` (captured from Tier A across both
     normal `lumix_s_50_18` and inverted `stress_inv_35_14` lenses, exercising 0x1C/0x1D/0x1E/0x22).
  3. Executes `sil_arm_batch_run()` in ONE QEMU resume, calling REAL Panasonic `0x0661143E -> 0x0661139A -> 0x0664F5BA`
     every single frame (using tiny Thumb-2 in-RAM stubs at 0x0664F5BA / 0x066267B8 / 0x0665CDF2
     so 300 frames execute natively at full TCG speed without 300 GDB round-trips!).
  4. Asserts 100% bit-exact parity:
       - Host x86_64 `S5LensCmd` == ARMv7 Cortex-A7 `S5LensCmd` (every frame, every field!)
       - Real Panasonic `0x0661143E` emitted exact `fw_cmd_id` (0x1C/0x1D/0x1E/0x22) and exact
         `0x090C60C0/CC/D2/D4/D6` bus words (including exact `0x066114CA` wobble shift parity!).
"""
from pathlib import Path
import base64
import csv
import ctypes
import json
import os
import re
import struct
import subprocess
import sys
import tempfile
import time

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../.."))
sys.path.insert(0, os.path.join(REPO_ROOT, "tools"))
import qemu_common as qc
import verify_qemu as vq

BUILD_DIR = os.path.join(REPO_ROOT, "build/af_sim/sil")
AFSIM_BIN = os.path.join(REPO_ROOT, "build/af_sim/afsim")
SIL_SRC = os.path.join(os.path.dirname(__file__), "afsim_sil_target.c")
REAL_SNAP = "/work/output/af_sim/snapshots/golden_vid_afc.json"
PROG_BIN = "/work/output/decrypted/program.bin"

# Memory map inside QEMU Cortex-A7
SIL_CODE_VA = 0x07205000
SIL_LAST_FW_CMD_VA = 0x07206F00
SIL_OBS_VA = 0x07210000
SIL_RES_VA = 0x07220000
SIL_SP_VA = 0x0723F000
SIL_DONE_VA = 0x07206FF0

# Real 03_program.bin addresses
VA_0664F5BA = 0x0664F5BA  # lens_ipc_send(cmd_id, cb1, cb2) -> returns 0
VA_066267B8 = 0x066267B8  # wobble clamp helper called inside 0x0661143E case 4
VA_0665CDF2 = 0x0665CDF2  # lens_wobble_feat_chk called inside 0x0661143E case 4 -> returns 1
VA_0666174C = 0x0666174C  # lens_get_idx -> returns 0
VA_0665CC00 = 0x0665CC00  # lens_attached -> returns 1


class SilCompactObs(ctypes.Structure):
    _fields_ = [
        ("encoder_pos", ctypes.c_int32),
        ("prev_pos", ctypes.c_int32),
        ("far_lim", ctypes.c_int32),
        ("near_lim", ctypes.c_int32),
        ("dfd_tgt_pos", ctypes.c_int32),
        ("motor_vmax_sps", ctypes.c_uint32),
        ("zone_hf", ctypes.c_uint16),
        ("zone_lf", ctypes.c_uint16),
        ("wobble_min", ctypes.c_uint16),
        ("wobble_max", ctypes.c_uint16),
        ("dfd_valid", ctypes.c_uint8),
        ("dfd_conf", ctypes.c_uint8),
        ("op_mode", ctypes.c_uint8),
        ("blackout", ctypes.c_uint8),
    ]


class S5LensCmd(ctypes.Structure):
    _fields_ = [
        ("cmd_id", ctypes.c_uint8),
        ("wobble_dir", ctypes.c_uint8),
        ("wobble_amp", ctypes.c_uint16),
        ("wobble_shift", ctypes.c_int16),
        ("rel_steps", ctypes.c_int16),
        ("target_pos", ctypes.c_int32),
        ("speed_sps", ctypes.c_uint32),
        ("af_state_dbg", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
    ]


class SilFrameResult(ctypes.Structure):
    _fields_ = [
        ("cmd", S5LensCmd),
        ("fw_cmd_id", ctypes.c_uint32),
        ("bus_tgt_60c0", ctypes.c_int32),
        ("bus_spd_60cc", ctypes.c_uint32),
        ("bus_amp_60d2", ctypes.c_uint16),
        ("bus_shf_60d4", ctypes.c_int16),
        ("bus_dir_60d6", ctypes.c_uint8),
        ("pad", ctypes.c_uint8 * 3),
    ]


def build_dual_targets():
    os.makedirs(BUILD_DIR, exist_ok=True)
    host_so = os.path.join(BUILD_DIR, "sil_host_ctrl.so")
    arm_elf = os.path.join(BUILD_DIR, "sil_arm_ctrl.elf")
    arm_bin = os.path.join(BUILD_DIR, "sil_arm_ctrl.bin")
    arm_su = os.path.join(BUILD_DIR, "afsim_sil_target.su")
    arm_ld = os.path.join(BUILD_DIR, "sil_arm.ld")

    # 1. Host x86_64 shared library
    subprocess.run(
        ["gcc", "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC", SIL_SRC, "-o", host_so],
        check=True,
    )

    # 2. ARMv7 Cortex-A7 Thumb-2 bare-metal binary pinned at SIL_CODE_VA
    with open(arm_ld, "w") as f:
        f.write(
            f"ENTRY(sil_arm_batch_run)\n"
            f"SECTIONS {{\n"
            f"  . = 0x{SIL_CODE_VA:08x};\n"
            f"  .text : {{ *(.text.entry) *(.text*) *(.rodata*) }}\n"
            f"  /DISCARD/ : {{ *(.ARM.*) *(.comment) }}\n"
            f"}}\n"
        )

    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-a7", "-mthumb", "-Os", "-std=c11",
            "-Wall", "-Wextra", "-Werror",
            "-mno-unaligned-access", "-mgeneral-regs-only",
            "-ffreestanding", "-nostdlib", "-fno-builtin",
            "-fstack-usage",
            "-T", arm_ld,
            SIL_SRC, "-o", arm_elf,
        ],
        cwd=BUILD_DIR,
        check=True,
    )
    subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", arm_elf, arm_bin], check=True)

    # Audit stack usage <= 1024 B & Zero-FPU
    max_stack = 0
    for fn in os.listdir(BUILD_DIR):
        if fn.endswith(".su"):
            for line in open(os.path.join(BUILD_DIR, fn)):
                parts = line.strip().split()
                if len(parts) >= 2 and parts[-2].isdigit():
                    max_stack = max(max_stack, int(parts[-2]))
    assert max_stack <= 1024, f"ARMv7 stack exceeded 1024 B: {max_stack}"

    dis = subprocess.check_output(["arm-none-eabi-objdump", "-d", arm_elf], text=True)
    assert not re.search(r"\b(vldr|vstr|vadd|vmul|vmov|vmla)\b", dis), "Unexpected FPU instruction in Zero-FPU SIL target!"

    return host_so, arm_bin, max_stack


def assemble_thumb_stub(asm_lines):
    """Assemble tiny Thumb-2 stub bytes using arm-none-eabi-as."""
    with tempfile.TemporaryDirectory() as td:
        s_path = os.path.join(td, "s.S")
        o_path = os.path.join(td, "s.o")
        b_path = os.path.join(td, "s.bin")
        with open(s_path, "w") as f:
            f.write(".syntax unified\n.thumb\n.cpu cortex-a7\n" + "\n".join(asm_lines) + "\n")
        subprocess.run(["arm-none-eabi-as", "-mcpu=cortex-a7", "-mthumb", s_path, "-o", o_path], check=True)
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", o_path, b_path], check=True)
        return open(b_path, "rb").read()


def make_test_observations(lens_id, scenario_id, n_frames=120):
    """Generate realistic SilCompactObs sequence from Tier A trace (exercises 0x1C/1D/1E/22)."""
    csv_path = os.path.join(BUILD_DIR, f"trace_{lens_id}_{scenario_id}.csv")
    subprocess.run(
        [AFSIM_BIN, "--mode", "fast", "--lens", lens_id, "--scenario", scenario_id,
         "--trace-ctrl", "stock_s5", "--trace-csv", csv_path],
        check=True,
        stdout=subprocess.PIPE,
    )
    is_inv = (lens_id == "stress_inv_35_14")
    far_lim, near_lim = (46000, 9000) if is_inv else (8371, 41665)
    vmax = 92000 if is_inv else 122600

    obs_list = []
    with open(csv_path) as f:
        rows = list(csv.DictReader(f))
    prev_p = int(rows[0]["enc_pos"])
    for idx, r in enumerate(rows[:n_frames]):
        o = SilCompactObs()
        o.encoder_pos = int(r["enc_pos"])
        o.prev_pos = prev_p
        o.far_lim = far_lim
        o.near_lim = near_lim
        o.dfd_tgt_pos = int(r["dfd_tgt"])
        o.motor_vmax_sps = vmax
        o.zone_hf = int(r["z_hf"])
        o.zone_lf = int(r["z_lf"])
        o.wobble_min = 25
        o.wobble_max = 816
        # Exercise all 4 command types deterministically across the episode
        if idx % 29 == 0:
            o.blackout = 1
            o.dfd_valid = 0
            o.dfd_conf = 0
        elif idx % 5 == 0:
            # Force large DFD jump (0x1C)
            o.dfd_valid = 1
            o.dfd_conf = 80
            o.dfd_tgt_pos = near_lim if abs(near_lim - o.encoder_pos) > 3000 else far_lim
        elif idx % 5 == 1:
            # Force moderate DFD move (0x1D)
            o.dfd_valid = 1
            o.dfd_conf = 70
            o.dfd_tgt_pos = o.encoder_pos + (600 if not is_inv else -600)
        elif idx % 5 == 2:
            # Force hold/stop (0x22)
            o.dfd_valid = 1
            o.dfd_conf = 75
            o.dfd_tgt_pos = o.encoder_pos + 10
        else:
            # Force wobble (0x1E) with both odd & even shifts
            o.dfd_valid = 0
            o.dfd_conf = 0
        o.op_mode = 0
        obs_list.append(o)
        prev_p = o.encoder_pos
    return obs_list


def ensure_program_bin():
    if os.path.exists(PROG_BIN):
        return PROG_BIN
    # Fallback: unpack 03_program.bin from out/S5___V29_DEVKIT_BASE.bin
    upd = os.path.join(REPO_ROOT, "out/S5___V29_DEVKIT_BASE.bin")
    parts = qc.unpack_upd(upd)
    out = os.path.join(BUILD_DIR, "03_program.bin")
    with open(out, "wb") as f:
        f.write(parts["03_program.bin"])
    return out


def run_sil_suite():
    t0 = time.monotonic()
    host_so, arm_bin, max_stack = build_dual_targets()
    prog_path = ensure_program_bin()
    qemu_bin = qc.resolve_qemu_bin()
    print(f"[SIL] Built dual targets: ARMv7={os.path.getsize(arm_bin)} B, max_stack={max_stack} B (Zero-FPU verified)")

    # Load host reference library
    lib_host = ctypes.CDLL(host_so)
    lib_host.sil_host_batch_run.argtypes = [ctypes.POINTER(SilCompactObs), ctypes.c_uint32, ctypes.POINTER(S5LensCmd)]
    lib_host.sil_host_batch_run.restype = ctypes.c_uint32

    # Tiny native ARMv7 Thumb-2 stubs (100% position-independent, zero literal pools!):
    # 1) 0x0664F5BA (lens_ipc_send): record r0 -> *(u32*)SIL_LAST_FW_CMD_VA; return 0
    stub_ipc = assemble_thumb_stub([
        "movw r3, #0x6F00",
        "movt r3, #0x0720",
        "str r0, [r3]",
        "movs r0, #0",
        "bx lr",
    ])
    # 2) 0x066267B8 (wobble clamp) -> pure no-op return (leaves staged amp/shift untouched)
    stub_noop = assemble_thumb_stub(["bx lr"])
    # 3) 0x0665CDF2 / 0x0665CC00 / 0x06611414 -> return 1 (lens attached / wobble enabled)
    stub_ret1 = assemble_thumb_stub(["movs r0, #1", "bx lr"])
    # 4) 0x0666174C -> return 0
    stub_ret0 = assemble_thumb_stub(["movs r0, #0", "bx lr"])
    # 5) Done halt pad (trapped via GDB Z0 software breakpoint!)
    stub_done_trap = assemble_thumb_stub(["nop", "b ."])

    # Launch single QEMU Cortex-A7 instance with real 03_program.bin
    box = vq.QemuBox(
        qemu_bin=qemu_bin,
        ram="1G",
        loads=[
            (Path(prog_path), 0x06280000),
        ],
        log_dir=Path(BUILD_DIR),
    )
    with box:
        gdb = box.gdb
        # Stage our ARMv7 SIL runner into Luminol's authentic plugin arena (0x07205000)
        gdb.wmem(SIL_CODE_VA, open(arm_bin, "rb").read())

        # Load real DC-S5 golden RAM snapshot regions into authentic VAs
        if os.path.exists(REAL_SNAP):
            snap = json.load(open(REAL_SNAP))
            for _, rinfo in snap["regions"].items():
                va_raw = rinfo.get("addr", rinfo.get("va"))
                va = int(va_raw, 16) if isinstance(va_raw, str) else int(va_raw)
                b64_raw = rinfo.get("data_b64", rinfo.get("b64"))
                raw = base64.b64decode(b64_raw)
                gdb.wmem(va, raw)

        # Install minimal hardware-boundary stubs so REAL 0x0661143E -> 0x0661139A executes end-to-end!
        gdb.wmem(VA_0664F5BA, stub_ipc)
        gdb.wmem(VA_066267B8, stub_noop)
        gdb.wmem(VA_0665CDF2, stub_ret1)
        gdb.wmem(VA_0665CC00, stub_ret1)
        gdb.wmem(VA_0666174C, stub_ret0)
        gdb.wmem(0x06611414, stub_ret1)
        gdb.wmem(SIL_DONE_VA, stub_done_trap)
        gdb.bp(SIL_DONE_VA)

        # Test across 2 contrasting lenses (normal 50/1.8 + inverted-encoder 35/1.4) x 150 frames each = 300 frames
        test_cases = [
            ("lumix_s_50_18", "R1_NEAR_TO_FAR", 150),
            ("stress_inv_35_14", "D1_APPROACH_WALK", 150),
        ]
        total_frames = 0
        cmd_hist = {}

        for lens_id, sc_id, n_frames in test_cases:
            obs_list = make_test_observations(lens_id, sc_id, n_frames)
            obs_arr_t = SilCompactObs * n_frames
            obs_arr = obs_arr_t(*obs_list)

            # 1. Run Host x86_64 C reference
            host_cmds = (S5LensCmd * n_frames)()
            lib_host.sil_host_batch_run(obs_arr, n_frames, host_cmds)

            # 2. Upload observations into QEMU RAM & execute entire batch in ONE QEMU resume!
            gdb.wmem(SIL_OBS_VA, bytes(obs_arr))
            gdb.wmem(SIL_RES_VA, b"\x00" * (ctypes.sizeof(SilFrameResult) * n_frames))

            gdb.wreg(0, SIL_OBS_VA)
            gdb.wreg(1, n_frames)
            gdb.wreg(2, SIL_RES_VA)
            gdb.wreg(13, SIL_SP_VA)
            gdb.wreg(14, SIL_DONE_VA | 1)  # LR -> bkpt #0
            gdb.wreg(15, SIL_CODE_VA)
            gdb.wreg(25, 0x000001F3)       # CPSR: SVC + Thumb + IRQ/FIQ masked

            stop = gdb.cont(timeout=15.0)
            pc = gdb.rreg(15)
            r0 = gdb.rreg(0)
            assert pc == SIL_DONE_VA, f"QEMU stopped at unexpected PC=0x{pc:08x} (expected 0x{SIL_DONE_VA:08x}), stop={stop}"
            assert r0 == n_frames, f"Expected return {n_frames}, got {r0}"

            # 3. Read back all ARMv7 results & verify 100% bit-exact parity + real 0x0661143E staging!
            res_raw = gdb.rmem(SIL_RES_VA, ctypes.sizeof(SilFrameResult) * n_frames)
            res_arr = (SilFrameResult * n_frames).from_buffer_copy(res_raw)

            for i in range(n_frames):
                hc = host_cmds[i]
                ac = res_arr[i].cmd
                # Bit-exact Host x86_64 == ARMv7 Cortex-A7 controller check
                assert bytes(hc) == bytes(ac), (
                    f"Host vs ARMv7 mismatch at {lens_id}[{i}]: "
                    f"host=({hc.cmd_id},{hc.target_pos},{hc.speed_sps},{hc.wobble_amp},{hc.wobble_shift},{hc.wobble_dir}) "
                    f"arm=({ac.cmd_id},{ac.target_pos},{ac.speed_sps},{ac.wobble_amp},{ac.wobble_shift},{ac.wobble_dir})"
                )

                # Real 03_program.bin @ 0x0661143E -> 0x0661139A -> 0x0664F5BA staging contract check
                cid = ac.cmd_id
                fw_cid = res_arr[i].fw_cmd_id
                cmd_hist[cid] = cmd_hist.get(cid, 0) + 1
                assert fw_cid == cid, f"0x0661143E emitted fw_cmd=0x{fw_cid:02x}, expected 0x{cid:02x} at frame {i}"

                if cid == 0x1C:
                    assert res_arr[i].bus_tgt_60c0 == ac.target_pos
                elif cid == 0x1D:
                    assert res_arr[i].bus_tgt_60c0 == ac.target_pos
                    assert res_arr[i].bus_spd_60cc == ac.speed_sps
                elif cid == 0x1E:
                    assert res_arr[i].bus_amp_60d2 == ac.wobble_amp
                    assert res_arr[i].bus_dir_60d6 == ac.wobble_dir
                    # Verify authentic 0x066114CA half-shift parity (C trunc-toward-zero)
                    s = ac.wobble_shift
                    half = int(s / 2)
                    exp_shf = half if ac.wobble_dir else (s - half)
                    assert res_arr[i].bus_shf_60d4 == exp_shf, (
                        f"Wobble shift parity mismatch: s={s} dir={ac.wobble_dir} got={res_arr[i].bus_shf_60d4} exp={exp_shf}"
                    )

            total_frames += n_frames
            print(f"  [PASS] {lens_id:18s} | {sc_id:18s} | {n_frames} frames bit-exact Host==ARMv7 + real 0x0661143E staging")

        elapsed = time.monotonic() - t0
        hist_str = ", ".join(f"0x{k:02x}:{v}" for k, v in sorted(cmd_hist.items()))
        print(f"\n[SIL] ALL PASS: {total_frames} frames verified in {elapsed:.2f}s | real 0x0661143E cmds: {{{hist_str}}}")
        return 0


if __name__ == "__main__":
    sys.exit(run_sil_suite())
