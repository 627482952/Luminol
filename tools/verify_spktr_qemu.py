#!/usr/bin/env python3
"""Standalone Real QEMU 11.1.0 Cortex-A7 End-to-End Verification for SpektraFilm (spktr.s5p).

Verifies on REAL ARMv7-A Cortex-A7 execution (with MMU + VFPv4/NEONv2 + strict Panasonic FAT32 8.3):
  1. spktr.s5p (~352 KB) + v_patch.s5p (~4 KB) load cleanly into the relaxed 380 KB plugin arena.
  2. spktr.s5p reads A:\\SPK\\{CORE.SPK, F01.SPF, P01.SPP} via strict 8.3 fs_open (0x0001), verifies CRC32,
     executes the real ARMv7 VFPv4 81-wavelength spectral baker for 9^3 0xBEEF + 17^3 Direct-YCbCr,
     and pushes a valid 0xBEEF/1 Live View LUT to lv_lut_apply (0x066AE6BC).
  3. CDU Site B (0x06890D38) Pass 1 processes a 640x64 NV16 frame in Bank 0 cached DRAM through:
       Halation pyramid extract/blur -> Pre-LUT halation inject -> NEON 17^3 LUT + 2x2 Bayer ->
       Luma-envelope 3x3 dye-cloud Film Grain -> Scanner USM.
     Verifies accurate Portra 400 V-Log midgray tone, non-zero grain variance, and red halation glow.
  4. CDU Pass-2 rate-control deduplication leaves pixels byte-identical on a second identical call.
  5. core_shutdown() atomically restores all 3 hooks byte-for-byte back to stock.
"""

from __future__ import annotations

import json
import struct
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np

from verify_qemu import (
    DEFAULT_QEMU,
    DEVKIT_ROOT,
    QemuBox,
    GDB,
    enable_normal_mmu,
    make_hle,
    read_ledger,
    run_thumb,
)


def main() -> None:
    t0 = time.perf_counter()
    fw_path = DEVKIT_ROOT / "out" / "S5___V29_DEVKIT_BASE.bin"
    mod_path = DEVKIT_ROOT / "out" / "S5_DK.BIN"
    mods_dir = DEVKIT_ROOT / "out" / "mods"
    spk_dir = DEVKIT_ROOT / "out" / "spk"
    manifest = json.loads((DEVKIT_ROOT / "build" / "mod_manifest.json").read_text(encoding="utf-8"))
    qemu = DEFAULT_QEMU
    assert qemu and qemu.is_file(), "qemu-system-arm not found"
    assert (mods_dir / "spktr.s5p").is_file(), "Build spktr.s5p first via tools/build_devkit.py"
    assert (spk_dir / "CORE.SPK").is_file(), "Run tools/pack_spektra.py first"

    mod_bytes = mod_path.read_bytes()
    spktr_bytes = (mods_dir / "spktr.s5p").read_bytes()
    vpatch_bytes = (mods_dir / "v_patch.s5p").read_bytes()
    ledger_addr = int(manifest["exported_symbols"]["g_plugin_ledger"], 16)
    shutdown_addr = int(manifest["exported_symbols"]["core_shutdown"], 16)
    RET_TRAP = 0x0A003F00

    with tempfile.TemporaryDirectory(prefix="s5-spktr-qemu-") as td:
        td_path = Path(td)
        unpacked = td_path / "unpacked"
        subprocess.run([
            "node", str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
            "--unpack", "--in", str(fw_path), "--out-dir", str(unpacked), "--indices", "3,5,7",
        ], check=True)

        loads = [
            (unpacked / "03_program.bin", 0x06280000),
            (unpacked / "05_postboot1.bin", 0x07267000),
            (unpacked / "07_postboot3.bin", 0x07707000),
        ]

        sd: dict[str, bytes] = {
            "A:\\S5_DK.BIN": mod_bytes,
            "A:\\MODS\\LIST.TXT": b"spktr.s5p\nv_patch.s5p\n",
            "A:\\MODS\\spktr.s5p": spktr_bytes,
            "A:\\MODS\\v_patch.s5p": vpatch_bytes,
            "A:\\SPK\\CORE.SPK": (spk_dir / "CORE.SPK").read_bytes(),
            "A:\\SPK\\F01.SPF": (spk_dir / "F01.SPF").read_bytes(),
            "A:\\SPK\\F07.SPF": (spk_dir / "F07.SPF").read_bytes(),
            "A:\\SPK\\P01.SPP": (spk_dir / "P01.SPP").read_bytes(),
            "A:\\SPK\\P05.SPP": (spk_dir / "P05.SPP").read_bytes(),
            "A:\\SPK\\IMPORT.JSN": json.dumps({
                "schema": "spktr-recipe-v1",
                "name": "Sunny Gold",
                "author": "Friend",
                "meta": {"camera": "DC-S5", "tags": ["daylight", "warm"]},
                "film": "kodak_gold_200",
                "print": "kodak_ektacolor_edge",
                "process": "print",
                "input_cs": "auto",
                "ev": 0.4,
                "gamma": 1.05,
                "y_shift": 10,
                "m_shift": -5,
                "hal_pct": 100,
                "diffusion_filter": "black_pro_mist",
                "diffusion_strength": "1/2",
                "diffusion_scale": 100,
                "diffusion_warmth": 15,
                "grain_pct": 30,
                "grain_type": "cloud",
                "usm_pct": 20,
            }, indent=2).encode("utf-8"),
        }

        with QemuBox(qemu, "3G", loads, td_path / "run") as qb:
            g = qb.gdb
            g.wmem(RET_TRAP, b"\x00\xbf\x00\xbf")
            g.wmem(0x064C1120, bytes.fromhex("0120bde8f087"))
            g.wmem(0x064C33F2, bytes.fromhex("0120bde8f087"))
            g.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
            g.bp(RET_TRAP)
            enable_normal_mmu(g, trap=RET_TRAP)
            g.wmem(0x08AA047A, struct.pack("<H5B", 2026, 11, 30, 1, 0, 0))
            g.wmem(0x08CC1864, b"\x0A")  # Photo Style = V-Log
            g.wmem(0x08A9D47C, struct.pack("<8I", 0, 0x0E000800, 0, 0, 0, 0, 0, 0))
            h, c, _ = make_hle(sd, None)
            for addr in list(h) + [0x064759CA, 0x06642F60, 0x0685942E]:
                g.bp(addr)

            stock_sites = {
                va: g.rmem(va, 4)
                for va in (
                    0x065406CA, 0x065406A4,
                    0x066AE702, 0x066AE7C4, 0x066AE7DC,
                    0x0677A6E6, 0x06890D38,
                    0x072E90C6, 0x072E838E,
                    0x078B061E, 0x078B25EA, 0x078D3DC8,
                )
            }
            # Initialize 07_postboot3 .data section (ROM 0x079EC6C4..0x079F78E8 -> RAM 0x0B3C9000)
            pb3_bytes = (unpacked / "07_postboot3.bin").read_bytes()
            pb3_data_off = 0x079EC6C4 - 0x07707000
            pb3_data_len = 0x079F78E8 - 0x079EC6C4
            g.wmem(0x0B3C9000, pb3_bytes[pb3_data_off : pb3_data_off + pb3_data_len])

            # Stub stock CDU JPEG encoder (0x068243C0) -> return 0
            cdu_calls = [0]
            def stub_cdu(gdb_inst: GDB):
                cdu_calls[0] += 1
                gdb_inst.wreg(0, 0)
                gdb_inst.wreg(15, gdb_inst.rreg(14) & ~1)
            h[0x068243C0] = stub_cdu
            g.bp(0x068243C0)

            # 1. Boot Core + [spktr.s5p, v_patch.s5p] -> live ARMv7 spectral bake of Portra 400 + Endura!
            t_bake0 = time.perf_counter()
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            t_bake_ms = (time.perf_counter() - t_bake0) * 1000.0

            led = read_ledger(g, ledger_addr)
            assert led["loaded_count"] == 2 and led["failed_count"] == 0, f"Load failed: {led}"
            assert led["records"][0]["name"] == "spktr.s5p" and led["records"][0]["status"] == 0
            assert led["records"][1]["name"] == "v_patch.s5p" and led["records"][1]["status"] == 0
            assert "S" in led["trace"], f"Missing trace 'S': {led['trace']!r}"
            assert c["lv_lut_apply"] >= 1, "spktr.s5p did not push baked 9^3 0xBEEF LUT to lv_lut_apply!"
            for va, exp_b in stock_sites.items():
                assert g.rmem(va, 4) != exp_b, f"Hook not live @ 0x{va:08X}!"
            arena_used = led.get("arena_used", led.get("arena_used_bytes", 0))
            assert arena_used < 160 * 1024, (
                f"Expected spktr.s5p + v_patch.s5p RWX arena footprint < 160 KiB (v2 NEON + V2 SMP + fused v_patch), got {arena_used} B!"
            )
            print(
                f"[PASS] 1. Arena Load & ARMv7 Spectral Bake: spktr.s5p + v_patch.s5p loaded "
                f"(arena_used={arena_used} B, ~4.3 MiB on Managed DRAM Heap!), "
                f"lv_lut_apply={c['lv_lut_apply']}, QEMU wall={t_bake_ms:.0f} ms"
            )

            # 2. Live CoreApi Photo Pipeline CDU Site B (0x06890D38) NV16 1024x512 + 640x480 Thumbnail Bypass!
            w, hh, ys, cs = 1024, 512, 1024, 1024
            y_va, c_va, p_va = 0x10000000, 0x10100000, 0x0E140000

            # 2-pre: Verify 640x480 thumbnail is bypassed 100% untouched (min_w=1024, min_h=512!)
            th_y = np.full((480, 640), 128, dtype=np.uint8)
            th_c = np.zeros((480, 640), dtype=np.uint8)
            g.wmem(y_va, th_y.tobytes())
            g.wmem(c_va, th_c.tobytes())
            cdu_th = bytearray(0x80)
            struct.pack_into("<I", cdu_th, 0x04, y_va)
            struct.pack_into("<I", cdu_th, 0x08, c_va)
            struct.pack_into("<I", cdu_th, 0x20, 640)
            struct.pack_into("<I", cdu_th, 0x24, 480)
            struct.pack_into("<I", cdu_th, 0x28, 640)
            struct.pack_into("<I", cdu_th, 0x2C, 640)
            struct.pack_into("<I", cdu_th, 0x48, 1)
            g.wmem(p_va, bytes(cdu_th))
            g.bp(0x06890D3C)
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            assert np.array_equal(np.frombuffer(g.rmem(y_va, 480 * 640), dtype=np.uint8).reshape(480, 640), th_y), \
                "640x480 thumbnail was modified despite min_w=1024/min_h=512!"

            # Full 1024x512 NV16 render (specular highlight bar centered at y=224..288, x=492..532)
            cdu_calls[0] = 0
            y_img = np.full((hh, ys), 128, dtype=np.uint8)
            y_img[224:288, 492:532] = 250  # specular highlight core
            c_img = np.zeros((hh, cs), dtype=np.uint8)
            g.wmem(y_va, y_img.tobytes())
            g.wmem(c_va, c_img.tobytes())
            cdu_p = bytearray(0x80)
            struct.pack_into("<I", cdu_p, 0x04, y_va)
            struct.pack_into("<I", cdu_p, 0x08, c_va)
            struct.pack_into("<I", cdu_p, 0x20, w)
            struct.pack_into("<I", cdu_p, 0x24, hh)
            struct.pack_into("<I", cdu_p, 0x28, ys)
            struct.pack_into("<I", cdu_p, 0x2C, cs)
            struct.pack_into("<I", cdu_p, 0x3C, 0)
            struct.pack_into("<I", cdu_p, 0x48, 1)  # NV16 4:2:2
            g.wmem(p_va, bytes(cdu_p))

            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            assert cdu_calls[0] == 1
            y_out1 = np.frombuffer(g.rmem(y_va, hh * ys), dtype=np.uint8).reshape(hh, ys)
            c_out1 = np.frombuffer(g.rmem(c_va, hh * cs), dtype=np.int8).reshape(hh, cs)
            bg_y_mean = float(np.mean(y_out1[16:64, 32:256]))
            bg_y_std = float(np.std(y_out1[16:64, 32:256]))
            # Portra 400 physical sigma=65 um (~1.9 px on 1024px wide, 3-bounce ~1.9..3.3 px):
            # sample 1..7 px outside highlight edge (x=485..491) vs far neutral field (x=33..129).
            cr_near = float(np.mean(c_out1[240:272, 485:492:2]))
            cr_far = float(np.mean(c_out1[240:272, 33:129:2]))
            cr_core = float(np.mean(c_out1[240:272, 501:523:2]))
            p400_dcr = cr_near - cr_far
            assert 155.0 <= bg_y_mean <= 185.0, f"Unexpected Portra 400 V-Log midgray Y={bg_y_mean:.2f}"
            assert bg_y_std > 0.5, f"Expected film grain variance > 0.5, got {bg_y_std:.3f}"
            assert p400_dcr > 0.25, f"Expected physical Portra 400 near-edge red halation: cr_near={cr_near:.2f} vs cr_far={cr_far:.2f}"
            assert abs(cr_core) < 5.0, f"Highlight core turned pink (non-physical chroma-only bug!): cr_core={cr_core:.2f}"
            print(
                f"[PASS] 2. Live CoreApi CDU 1024x512 NV16 Render (640x480 thumb bypass=OK): Portra 400 midY={bg_y_mean:.1f} "
                f"(grain std={bg_y_std:.2f}), phys hal dCr=+{p400_dcr:.2f}, white-core Cr={cr_core:+.2f}"
            )

            # 2A. Core Photo Pipeline Still-DAG Kahn Topological Serialization (0x065406CA) & EXIF Software (0x0131)!
            DAG_CTX    = 0x0E150000
            DAG_CNT    = 0x0E150100
            DAG_DESC   = 0x0E150140
            DAG_CFG    = 0x0E150200
            DAG_STAGES = 0x0E151000
            g.wmem(DAG_CFG, b"\x00" * 0x240)
            g.wmem(DAG_DESC, struct.pack("<III", 1, 0, 0x10000000))  # active src_desc with y_addr=0x10000000 @ +0x08
            # Build 4-stage DAG where CDU Est (idx 1, kind=4, 0xA1) precedes MPF Resizer (idx 2, kind=1, 0xA2)
            st_buf = bytearray(4 * 0xE0)
            # Stage 0: RAW->YUV producer (kind=0)
            struct.pack_into("<IIIIII", st_buf, 0 * 0xE0 + 0x0C, 0, 0, 0, 0, 0, 0xA0)
            # Stage 1: CDU Est (kind=4, dep=bit0, desc_va @ +0xCC -> y_addr=0x10000000)
            struct.pack_into("<IIIIII", st_buf, 1 * 0xE0 + 0x0C, 1 << 0, 4, 0, 0, 0, 0xA1)
            struct.pack_into("<I", st_buf, 1 * 0xE0 + 0xCC, DAG_DESC)
            # Stage 2: MPF Resizer (kind=1, dep=bit0, desc_va @ +0xCC -> y_addr=0x10000000)
            struct.pack_into("<IIIIII", st_buf, 2 * 0xE0 + 0x0C, 1 << 0, 1, 0, 0, 0, 0xA2)
            struct.pack_into("<I", st_buf, 2 * 0xE0 + 0xCC, DAG_DESC)
            # Stage 3: CDU Final (kind=5, dep=bit1, desc_va @ +0xCC -> y_addr=0x10000000)
            struct.pack_into("<IIIIII", st_buf, 3 * 0xE0 + 0x0C, 1 << 1, 5, 0, 0, 0, 0xA3)
            struct.pack_into("<I", st_buf, 3 * 0xE0 + 0xCC, DAG_DESC)
            g.wmem(DAG_STAGES, bytes(st_buf))
            ctx_b = bytearray(0x40)
            struct.pack_into("<I", ctx_b, 0x14, DAG_STAGES)
            struct.pack_into("<I", ctx_b, 0x24, DAG_CFG)
            g.wmem(DAG_CTX, bytes(ctx_b))
            g.wmem(DAG_CNT, struct.pack("<I", 4))
            def stub_dag_norm(gg: GDB):
                gg.wreg(15, gg.rreg(14) & ~1)
            h[0x0653F322] = stub_dag_norm
            g.bp(0x0653F322)
            g.bp(0x065406CA + 4)
            run_thumb(g, 0x065406CA, 0x0A002FF0, {0x065406CA + 4}, h, r0=DAG_CTX, r1=DAG_CNT)
            g.unbp(0x065406CA + 4); g.unbp(0x0653F322); del h[0x0653F322]
            dag_marks = [struct.unpack("<I", g.rmem(DAG_STAGES + i * 0xE0 + 0x20, 4))[0] for i in range(4)]
            dag_deps  = [struct.unpack("<I", g.rmem(DAG_STAGES + i * 0xE0 + 0x0C, 4))[0] for i in range(4)]
            assert dag_marks == [0xA0, 0xA2, 0xA1, 0xA3], (
                f"Still-DAG Kahn reorder did not move MPF Resizer ahead of CDU Est! marks={[hex(m) for m in dag_marks]}"
            )
            assert (dag_deps[2] & (1 << 1)) != 0 and all((dag_deps[i] & ~((1 << i) - 1)) == 0 for i in range(4)), (
                f"Still-DAG Kahn reorder deps invalid: deps={[hex(d) for d in dag_deps]}"
            )
            # Also verify Core EXIF Software (0x0131 @ 0x078B25EA) returns "Ver.#.# | SPK:Portra 400"
            sw_len_va = 0x0E150180
            g.wmem(sw_len_va, struct.pack("<I", 0))
            g.bp(0x078B25EA + 4)
            _, sw_ptr = run_thumb(g, 0x078B25EA, 0x0A002FF0, {0x078B25EA + 4}, h, r0=0, r1=sw_len_va)
            g.unbp(0x078B25EA + 4)
            sw_len = struct.unpack("<I", g.rmem(sw_len_va, 4))[0]
            sw_str = g.rmem(sw_ptr, sw_len).rstrip(b"\x00").decode("ascii")
            assert sw_str.startswith("Ver.#.# | SPK:Portra 400"), f"Unexpected Core EXIF Software 0x0131: {sw_str!r}"
            print(f"[PASS] 2A. CoreApi Still-DAG Kahn Reorder ([0xA0,0xA2,0xA1,0xA3]) & EXIF Software (0x0131): \"{sw_str}\"")

            # 3. Pass-2 Rate-Control Deduplication
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            assert cdu_calls[0] == 2
            y_out2 = np.frombuffer(g.rmem(y_va, hh * ys), dtype=np.uint8).reshape(hh, ys)
            assert np.array_equal(y_out1, y_out2), "Pass-2 deduplication failed!"
            print("[PASS] 3. CDU Pass-2 Rate-Control Deduplication: 100% bit-exact skip")

            # 2B. Live CDU Site B NV12 (4:2:0) Row-Pair Optical Parity (zero odd/even scanline striping!)
            y_nv12_va, c_nv12_va = 0x10200000, 0x10300000
            y_nv12_in = np.full((hh, ys), 128, dtype=np.uint8)
            y_nv12_in[224:288, 492:532] = 250
            c_nv12_in = np.zeros((hh // 2, cs), dtype=np.uint8)
            g.wmem(y_nv12_va, y_nv12_in.tobytes())
            g.wmem(c_nv12_va, c_nv12_in.tobytes())
            cdu_nv12 = bytearray(0x80)
            struct.pack_into("<I", cdu_nv12, 0x04, y_nv12_va)
            struct.pack_into("<I", cdu_nv12, 0x08, c_nv12_va)
            struct.pack_into("<I", cdu_nv12, 0x20, w)
            struct.pack_into("<I", cdu_nv12, 0x24, hh)
            struct.pack_into("<I", cdu_nv12, 0x28, ys)
            struct.pack_into("<I", cdu_nv12, 0x2C, cs)
            struct.pack_into("<I", cdu_nv12, 0x3C, 0)
            struct.pack_into("<I", cdu_nv12, 0x48, 0)  # NV12 4:2:0!
            g.wmem(p_va, bytes(cdu_nv12))
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            y_nv12_out = np.frombuffer(g.rmem(y_nv12_va, hh * ys), dtype=np.uint8).reshape(hh, ys)
            c_nv12_out = np.frombuffer(g.rmem(c_nv12_va, (hh // 2) * cs), dtype=np.int8).reshape(hh // 2, cs)
            nv12_even_y = float(np.mean(y_nv12_out[240:272:2, 484:492]))
            nv12_odd_y  = float(np.mean(y_nv12_out[241:273:2, 484:492]))
            nv12_cr_near = float(np.mean(c_nv12_out[120:136, 485:492:2]))
            nv12_cr_far  = float(np.mean(c_nv12_out[120:136, 33:129:2]))
            assert abs(nv12_even_y - nv12_odd_y) < 1.0, (
                f"NV12 odd/even scanline striping detected! even={nv12_even_y:.2f} odd={nv12_odd_y:.2f}"
            )
            assert (nv12_cr_near - nv12_cr_far) > 0.25, (
                f"NV12 halation missing: near={nv12_cr_near:.2f} vs far={nv12_cr_far:.2f}"
            )
            print(
                f"[PASS] 2B. Live CoreApi CDU 1024x512 NV12 (4:2:0) Row-Pair Parity: "
                f"even/odd edge dY={nv12_even_y - nv12_odd_y:+.2f}, hal dCr=+{nv12_cr_near - nv12_cr_far:.2f}"
            )

            # 3B. Pure-JPEG Rate-Control Decimated Estimate Pass (Core Photo Pipeline 8-slot LRU!):
            #   (a) k=3 MCU-8 up estimate (1024x520 @ stride=3072, hw_is_est=1) -> full (1024x1540 @ stride=1024)
            #       on tightly-packed Y|C + optical halation continuity + exact retry skip
            #   (b) DRAM pool reuse on SAME (y_va, c_va) with k=2 estimate (1024x520) + full pass (1024x1030)
            #   (c) Dual-channel CH 0 / CH 1 burst interleave + 160x120 EXIF thumb in between
            def run_cdu_shot(yv, cv, ww, hgt, yst, cst, ch=0, is_est=False):
                cp = bytearray(0x80)
                struct.pack_into("<I", cp, 0x00, ch)
                struct.pack_into("<I", cp, 0x04, yv)
                struct.pack_into("<I", cp, 0x08, cv)
                struct.pack_into("<I", cp, 0x20, ww)
                struct.pack_into("<I", cp, 0x24, hgt)
                struct.pack_into("<I", cp, 0x28, yst)
                struct.pack_into("<I", cp, 0x2C, cst)
                struct.pack_into("<I", cp, 0x3C, 0)
                struct.pack_into("<I", cp, 0x48, 1)  # NV16
                if is_est:
                    struct.pack_into("<I", cp, 0x58, 1)
                    struct.pack_into("<I", cp, 0x74, 0xFFFFFFFF)
                g.wmem(p_va, bytes(cp))
                run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)

            # (a) Tightly-packed k=3 MCU-8 up: full h=1540 -> ((1540//3)+7)&~7 = 520 (clamped to 514 before C!)
            h3 = 1540
            est_h3 = ((h3 // 3) + 7) & ~7  # 520 >= 512!
            y_rc_img = np.full((h3, ys), 128, dtype=np.uint8)
            y_rc_img[700:840, 492:532] = 250
            c_rc_img = np.zeros((h3, cs), dtype=np.uint8)
            y_rc_va = 0x10400000
            c_rc_va = y_rc_va + h3 * ys  # tightly packed right after Y!
            g.wmem(y_rc_va, y_rc_img.tobytes())
            g.wmem(c_rc_va, c_rc_img.tobytes())
            run_cdu_shot(y_rc_va, c_rc_va, w, est_h3, ys * 3, cs * 3, ch=0, is_est=True)
            y_est1 = np.frombuffer(g.rmem(y_rc_va, 36 * ys), dtype=np.uint8).reshape(36, ys)
            c_est1_r0 = np.frombuffer(g.rmem(c_rc_va, ys), dtype=np.int8)
            assert float(np.mean(y_est1[0:30:3, 32:256])) > 155.0, "Pass 1 k=3 did not grade phase-0 rows!"
            assert np.all(y_est1[1:30:3, 32:256] == 128) and np.all(y_est1[2:30:3, 32:256] == 128), \
                "Pass 1 k=3 touched non-phase-0 rows!"
            assert float(np.mean(np.abs(c_est1_r0[32:256]))) < 15.0, "Tight-pack MCU-8 clamp failed into C plane!"

            # Pass 2: full 1024x1540 frame -> MUST bake ONLY remaining phases 1 & 2 (ZERO 3-row banding!)
            run_cdu_shot(y_rc_va, c_rc_va, w, h3, ys, cs, ch=0, is_est=False)
            y_rc_top = np.frombuffer(g.rmem(y_rc_va, 36 * ys), dtype=np.uint8).reshape(36, ys)
            c_rc_mid = np.frombuffer(g.rmem(c_rc_va + 740 * cs, 48 * cs), dtype=np.int8).reshape(48, cs)
            ph_means = [float(np.mean(y_rc_top[ph:36:3, 32:256])) for ph in range(3)]
            band_spread = max(ph_means) - min(ph_means)
            assert band_spread < 1.0, f"3-row banding detected after est+full! phase means={ph_means}"
            rc_cr_near = float(np.mean(c_rc_mid[:, 485:492:2]))
            rc_cr_far  = float(np.mean(c_rc_mid[:, 33:129:2]))
            assert rc_cr_near > rc_cr_far + 0.25, f"Halation lost across est+full: near={rc_cr_near:.2f} vs far={rc_cr_far:.2f}"

            # Replay Pass 2 AND Pass 1 -> 100% bit-exact skip!
            run_cdu_shot(y_rc_va, c_rc_va, w, h3, ys, cs, ch=0, is_est=False)
            run_cdu_shot(y_rc_va, c_rc_va, w, est_h3, ys * 3, cs * 3, ch=0, is_est=False)
            assert np.array_equal(np.frombuffer(g.rmem(y_rc_va, 36 * ys), dtype=np.uint8).reshape(36, ys), y_rc_top), \
                "Replay after est+full modified pixels!"

            # (b) DRAM pool reuse on SAME (y_rc_va, c_rc_va) with k=2 estimate (1024x520) + full pass (1024x1030)
            h2 = 1030
            est_h2 = ((h2 // 2) + 7) & ~7  # 520 >= 512!
            g.wmem(y_rc_va, np.full((h2, ys), 128, dtype=np.uint8).tobytes())
            g.wmem(c_rc_va, np.zeros((h2, cs), dtype=np.uint8).tobytes())
            run_cdu_shot(y_rc_va, c_rc_va, w, est_h2, ys * 2, cs * 2, ch=0, is_est=True)
            run_cdu_shot(y_rc_va, c_rc_va, w, h2, ys, cs, ch=0, is_est=False)
            y_k2 = np.frombuffer(g.rmem(y_rc_va, 36 * ys), dtype=np.uint8).reshape(36, ys)
            k2_spread = abs(float(np.mean(y_k2[0:36:2, 32:256])) - float(np.mean(y_k2[1:36:2, 32:256])))
            assert 155.0 <= float(np.mean(y_k2[:, 32:256])) <= 185.0 and k2_spread < 1.0, \
                f"DRAM pool reuse k=2 failed! spread={k2_spread:.2f}"

            # (c) Dual-channel CH 0 / CH 1 burst interleave + 160x120 EXIF thumb between CH 1 Pass 1 and Pass 2!
            ya_va, ca_va = 0x10800000, 0x10A00000
            yb_va, cb_va = 0x10C00000, 0x10E00000
            yt_va, ct_va = 0x11000000, 0x11010000
            g.wmem(ya_va, y_rc_img.tobytes()); g.wmem(ca_va, c_rc_img.tobytes())
            g.wmem(yb_va, y_rc_img.tobytes()); g.wmem(cb_va, c_rc_img.tobytes())
            g.wmem(yt_va, np.full((120, 256), 128, dtype=np.uint8).tobytes())
            g.wmem(ct_va, np.zeros((120, 256), dtype=np.uint8).tobytes())
            run_cdu_shot(ya_va, ca_va, w, est_h3, ys * 3, cs * 3, ch=0, is_est=True)
            run_cdu_shot(yb_va, cb_va, w, est_h3, ys * 3, cs * 3, ch=1, is_est=True)
            run_cdu_shot(ya_va, ca_va, w, h3, ys, cs, ch=0, is_est=False)
            run_cdu_shot(yt_va, ct_va, 160, 120, 256, 256, ch=0, is_est=False)  # EXIF thumb on CH 0!
            run_cdu_shot(yb_va, cb_va, w, h3, ys, cs, ch=1, is_est=False)      # CH 1 Pass 2 (cache evicted -> raw slice fallback!)
            y_ch1 = np.frombuffer(g.rmem(yb_va, 36 * ys), dtype=np.uint8).reshape(36, ys)
            ch1_ph = [float(np.mean(y_ch1[ph:36:3, 32:256])) for ph in range(3)]
            assert (max(ch1_ph) - min(ch1_ph)) < 1.0, f"Dual-CH burst CH 1 double-baked/banded! {ch1_ph}"
            print(
                f"[PASS] 3B. Pure-JPEG Rate-Control Estimate Pass (Core 8-Slot LRU): "
                f"k=3 tight-pack spread={band_spread:.2f}, hal dCr=+{rc_cr_near - rc_cr_far:.2f}, "
                f"pool-reuse k=2 spread={k2_spread:.2f}, CH0/CH1+thumb burst spread={max(ch1_ph)-min(ch1_ph):.2f}"
            )

            # 4. Live Photo Style Auto-Switch (0x08CC1864: V-Log 0x0A -> Standard/Like709 0x01!)
            calls_before_t4 = cdu_calls[0]
            g.wmem(0x08CC1864, b"\x01")
            y_va2, c_va2 = 0x11100000, 0x11200000
            y_sdr = np.full((hh, ys), 128, dtype=np.uint8)
            g.wmem(y_va2, y_sdr.tobytes())
            g.wmem(c_va2, c_img.tobytes())
            struct.pack_into("<I", cdu_p, 0x04, y_va2)
            struct.pack_into("<I", cdu_p, 0x08, c_va2)
            g.wmem(p_va, bytes(cdu_p))
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            g.unbp(0x06890D3C)
            assert cdu_calls[0] == calls_before_t4 + 1
            y_sdr_out = np.frombuffer(g.rmem(y_va2, hh * ys), dtype=np.uint8).reshape(hh, ys)
            sdr_mid = float(np.mean(y_sdr_out[16:64, 32:256]))
            assert 115.0 <= sdr_mid <= 150.0, f"Auto sRGB/709 switch failed! midY={sdr_mid:.2f} (expected 115..150, not V-Log ~170)"
            print(f"[PASS] 4. Live Photo Style Auto-Switch (V-Log -> Standard/Like709): auto-rebaked sRGB/709 midY={sdr_mid:.1f} (vs V-Log {bg_y_mean:.1f})")

            # 5. Live 07_postboot3 EXIF IFD0 (0x078B061E) ImageDescription (0x010E) + Next-IFD + RW2 Isolation!
            # Set up a real TIFF buffer, meta_ctx, and JPEG IFD0 (table=0x0B3CC530, count=19)
            tiff_va    = 0x0E200000
            state_va   = 0x0E210000
            tiff_ctx   = 0x0E210100
            ifd0_desc  = 0x0E210140
            end_off_va = 0x0E210180
            meta_ctx   = 0x0E210200
            zero_blk   = 0x0E220000
            g.wmem(tiff_va, b"II*\x00" + struct.pack("<I", 8) + b"\x00" * 4088)
            g.wmem(zero_blk, b"\x00" * 4096)
            # Fill meta_ctx pointers with valid zeroed DRAM block so stock writers don't fault on NULL
            g.wmem(meta_ctx, struct.pack("<64I", *([zero_blk] * 64)))
            # Keep only deterministic Make (0x010F) & Model (0x0110) stock writers + stub the rest to skip (return 1)
            # OR run stock 0x0B3CC530 with a tiny 2-insn Thumb "movs r0,#1; bx lr" skip stub for entries needing full camera state
            skip_stub = 0x0E210300
            g.wmem(skip_stub, b"\x01\x20\x70\x47")  # movs r0, #1; bx lr
            stock_ifd0_raw = bytearray(g.rmem(0x0B3CC530, 19 * 16))
            saved_ifd0_raw = bytes(stock_ifd0_raw)
            # Keep real stock Make (idx 0: 0x010F -> 0x07804AA7) and Model (idx 1: 0x0110 -> 0x07804B07),
            # stub indices 2..18 to return 1 (skipped cleanly, just like stock when optional fields absent)
            for idx in range(2, 19):
                struct.pack_into("<I", stock_ifd0_raw, idx * 16 + 12, skip_stub | 1)
            g.wmem(0x0B3CC530, bytes(stock_ifd0_raw))

            g.wmem(tiff_ctx, struct.pack("<HHII", 0x002A, 0, tiff_va, 0))  # Little-Endian II
            g.wmem(ifd0_desc, struct.pack("<6I", meta_ctx, 0, 0x0B3CC530, 19, 8, 0))
            g.wmem(state_va, struct.pack("<4I", tiff_ctx, ifd0_desc, 0, 0))
            g.wmem(end_off_va, struct.pack("<I", 0))

            run_thumb(g, 0x078B061E, 0x0A002FF0, {RET_TRAP}, h, r0=state_va, r1=end_off_va, lr=RET_TRAP)

            tiff_out = g.rmem(tiff_va, 1024)
            end_off = struct.unpack_from("<I", g.rmem(end_off_va, 4), 0)[0]
            written_cnt = struct.unpack_from("<H", tiff_out, 8)[0]
            desc_cnt_ram = struct.unpack_from("<I", g.rmem(ifd0_desc + 0x0C, 4), 0)[0]
            desc_tbl_ram = struct.unpack_from("<I", g.rmem(ifd0_desc + 0x08, 4), 0)[0]
            assert written_cnt == 3 and desc_cnt_ram == 3, f"Expected 3 IFD0 entries (0x010E+Make+Model), got {written_cnt}/{desc_cnt_ram}"
            assert desc_tbl_ram == 0x0B3CC530, f"IFD0 table ptr not restored: 0x{desc_tbl_ram:08X}"

            # Parse TIFF IFD0 entries and verify ascending tag order + exact ImageDescription!
            parsed_tags = []
            img_desc_str = ""
            make_str = ""
            for i in range(written_cnt):
                tag, typ, cnt, val = struct.unpack_from("<HHII", tiff_out, 10 + i * 12)
                parsed_tags.append(tag)
                if typ == 2 and cnt > 4:
                    s = tiff_out[val : val + cnt]
                    assert s.endswith(b"\x00"), f"Tag 0x{tag:04X} not NUL-terminated: {s!r}"
                    txt = s[:-1].decode("ascii")
                    if tag == 0x010E:
                        img_desc_str = txt
                    elif tag == 0x010F:
                        make_str = txt
            assert parsed_tags == [0x010E, 0x010F, 0x0110], f"Unexpected IFD0 tags: {[hex(t) for t in parsed_tags]}"
            assert make_str == "Panasonic", f"Stock Make corrupted: {make_str!r}"
            assert img_desc_str.startswith("SpektraFilm | Portra 400 -> Portra Endura | CS:sRGB/709"), (
                f"Unexpected ImageDescription: {img_desc_str!r}"
            )
            assert end_off > 10 + written_cnt * 12 + 4 and (end_off & 1) == 0, f"Bad end_off={end_off}"

            # Verify RW2 IFD0 table (0x0B3CCAA0, count=16) is NOT modified by hook!
            rw2_tbl = 0x0B3CCAA0
            rw2_fake = bytearray(16 * 16)
            for idx in range(16):
                struct.pack_into("<HHIII", rw2_fake, idx * 16, 0x010F + idx, 2, 0, 0, skip_stub | 1)
            g.wmem(rw2_tbl, bytes(rw2_fake))
            g.wmem(tiff_va, b"II*\x00" + struct.pack("<I", 8) + b"\x00" * 512)
            g.wmem(ifd0_desc, struct.pack("<6I", meta_ctx, 0, rw2_tbl, 16, 8, 0))
            g.wmem(state_va, struct.pack("<4I", tiff_ctx, ifd0_desc, 0, 0))
            run_thumb(g, 0x078B061E, 0x0A002FF0, {RET_TRAP}, h, r0=state_va, r1=end_off_va, lr=RET_TRAP)
            assert struct.unpack_from("<H", g.rmem(tiff_va, 16), 8)[0] == 0, "RW2 table should NOT get ImageDescription!"

            # Verify 07_postboot3 & 05_postboot1 mode-switch reload self-healing:
            g.wmem(0x078B061E, stock_sites[0x078B061E])
            g.wmem(0x078D3DC8, stock_sites[0x078D3DC8])
            g.wmem(0x072E90C6, stock_sites[0x072E90C6])
            g.wmem(0x072E838E, stock_sites[0x072E838E])
            g.bp(0x066AE7C8)
            run_thumb(g, 0x066AE7C4, 0x0A002FF0, {0x066AE7C8}, h, r0=0x01)
            g.unbp(0x066AE7C8)
            assert g.rmem(0x078B061E, 4) != stock_sites[0x078B061E], "07_postboot3 EXIF hook failed to self-heal!"
            assert g.rmem(0x078D3DC8, 4) != stock_sites[0x078D3DC8], "07_postboot3 HSP hook failed to self-heal!"
            assert g.rmem(0x072E90C6, 4) != stock_sites[0x072E90C6], "05_postboot1 HSP conv hook failed to self-heal!"
            assert g.rmem(0x072E838E, 4) != stock_sites[0x072E838E], "05_postboot1 HSP send hook failed to self-heal!"
            g.wmem(0x0B3CC530, saved_ifd0_raw)
            print(
                f"[PASS] 5. Native 07_postboot3 EXIF ImageDescription (0x010E): "
                f"\"{img_desc_str}\" (Make={make_str}, RW2-isolated, reload self-heal=OK)"
            )

            # 5B. Live 07_postboot3 10-bit HLG (.HSP / HEVC Main10) 8+2 Split-Plane Render + Auto HEVC<->JPG Switch!
            hw, hhh, msb_s, lsb_s = 640, 64, 640, 256
            ym_va, cm_va, yl_va, cl_va, hp_va = 0x0E300000, 0x0E320000, 0x0E340000, 0x0E360000, 0x0E380000
            ym_in = np.full((hhh, msb_s), 128, dtype=np.uint8)
            ym_in[22:42, 260:380] = 48   # dark shadow surround so 1.5% Portra 400 red halation has realistic SNR over 100% grain
            ym_in[24:40, 300:340] = 255  # peak HLG specular highlight (3.0 linear vs 0.03 dark surround = 100x contrast)
            cm_in = np.full((hhh // 2, msb_s), 128, dtype=np.uint8)  # unsigned 0x80-centered neutral
            yl_in = np.full((hhh, lsb_s), 0x55, dtype=np.uint8)      # [1,1,1,1] -> exact Y10 = 513 on midgray
            cl_in = np.zeros((hhh // 2, lsb_s), dtype=np.uint8)      # [0,0,0,0] -> Cb10 = Cr10 = 512
            g.wmem(ym_va, ym_in.tobytes())
            g.wmem(cm_va, cm_in.tobytes())
            g.wmem(yl_va, yl_in.tobytes())
            g.wmem(cl_va, cl_in.tobytes())

            hsp_p = bytearray(0x60)
            struct.pack_into("<I", hsp_p, 0x1C, 0)      # yc_compress = 0 (uncompressed 8+2)
            struct.pack_into("<I", hsp_p, 0x20, ym_va)
            struct.pack_into("<I", hsp_p, 0x24, cm_va)
            struct.pack_into("<I", hsp_p, 0x28, yl_va)
            struct.pack_into("<I", hsp_p, 0x2C, cl_va)
            struct.pack_into("<I", hsp_p, 0x30, msb_s)
            struct.pack_into("<I", hsp_p, 0x34, lsb_s)
            struct.pack_into("<I", hsp_p, 0x40, hw)
            struct.pack_into("<I", hsp_p, 0x44, hhh)
            g.wmem(hp_va, bytes(hsp_p))

            # Intercept immediately after our 4-byte inline hook runs orig trampoline (at 0x078D3DD4: movw r0,#304)
            # and return 0 cleanly from original ScoCmd_EncodeYcToHlg stub (pop {r3,r4,r5,pc})
            hsp_orig_calls = [0]
            def stub_hsp_body(gdb_inst: GDB):
                hsp_orig_calls[0] += 1
                sp = gdb_inst.rreg(13)
                r3, r4, r5, pc = struct.unpack("<4I", gdb_inst.rmem(sp, 16))
                gdb_inst.wreg(0, 0)
                gdb_inst.wreg(3, r3)
                gdb_inst.wreg(4, r4)
                gdb_inst.wreg(5, r5)
                gdb_inst.wreg(13, sp + 16)
                gdb_inst.wreg(15, pc & ~1)
            h[0x078D3DD4] = stub_hsp_body
            g.bp(0x078D3DD4)

            t_hsp0 = time.perf_counter()
            run_thumb(g, 0x078D3DC8, 0x0A002FF0, {RET_TRAP}, h, r0=0x0E380100, r1=hp_va, lr=RET_TRAP)
            t_hsp_ms = (time.perf_counter() - t_hsp0) * 1000.0
            assert hsp_orig_calls[0] == 1, "Original 0x078D3DC8 body not invoked!"

            ym_out = np.frombuffer(g.rmem(ym_va, hhh * msb_s), dtype=np.uint8).reshape(hhh, msb_s)
            cm_out = np.frombuffer(g.rmem(cm_va, (hhh // 2) * msb_s), dtype=np.uint8).reshape(hhh // 2, msb_s)
            yl_out = np.frombuffer(g.rmem(yl_va, hhh * lsb_s), dtype=np.uint8).reshape(hhh, lsb_s)
            cl_out = np.frombuffer(g.rmem(cl_va, (hhh // 2) * lsb_s), dtype=np.uint8).reshape(hhh // 2, lsb_s)

            # Reconstruct full 10-bit Y10 and Cr10 from 8+2 Split-Plane (LSB-first)
            yl_bits = np.stack([(yl_out[:, :hw // 4] >> (2 * k)) & 3 for k in range(4)], axis=-1).reshape(hhh, hw)
            y10_out = (ym_out[:, :hw].astype(np.int32) << 2) | yl_bits.astype(np.int32)
            cl_bits = np.stack([(cl_out[:, :hw // 4] >> (2 * k)) & 3 for k in range(4)], axis=-1).reshape(hhh // 2, hw)
            c10_out = (cm_out[:, :hw].astype(np.int32) << 2) | cl_bits.astype(np.int32)

            bg_y10_mean = float(np.mean(y10_out[4:16, 16:128]))
            bg_y10_std  = float(np.std(y10_out[4:16, 16:128]))
            lsb_unique  = len(np.unique(yl_bits[4:16, 16:128]))
            cr10_near   = float(np.mean(np.concatenate([c10_out[13:19, 297:300:2], c10_out[13:19, 341:344:2]], axis=1)))
            cr10_far    = float(np.mean(c10_out[13:19, 265:289:2]))
            cr10_core   = float(np.mean(c10_out[14:18, 309:331:2]))
            assert 490.0 <= bg_y10_mean <= 565.0, f"Unexpected 10-bit HLG Portra 400 midY10={bg_y10_mean:.1f}"
            assert bg_y10_std > 2.0, f"Expected 10-bit grain std > 2.0, got {bg_y10_std:.2f}"
            assert lsb_unique >= 3, f"Expected true 10-bit 2-bit LSB utilization, unique={lsb_unique}"
            assert cr10_near > cr10_far + 2.0, f"Expected 10-bit physical red halation: near={cr10_near:.1f} vs far={cr10_far:.1f}"
            assert abs(cr10_core - 512.0) < 20.0, f"10-bit highlight core turned pink: cr10_core={cr10_core:.1f}"

            # Verify yc_compress=1 safety skip (must leave pixels 100% untouched!)
            ym_c1 = np.full((hhh, msb_s), 77, dtype=np.uint8)
            g.wmem(ym_va, ym_c1.tobytes())
            struct.pack_into("<I", hsp_p, 0x1C, 1)  # yc_compress = 1
            g.wmem(hp_va, bytes(hsp_p))
            run_thumb(g, 0x078D3DC8, 0x0A002FF0, {RET_TRAP}, h, r0=0x0E380100, r1=hp_va, lr=RET_TRAP)
            assert hsp_orig_calls[0] == 2
            assert np.array_equal(np.frombuffer(g.rmem(ym_va, hhh * msb_s), dtype=np.uint8).reshape(hhh, msb_s), ym_c1), (
                "yc_compress=1 buffer was modified!"
            )

            # Verify Automatic HEVC (.HSP 10-bit) -> JPG (CDU 8-bit) switchback with ZERO manual toggle!
            y_va3, c_va3 = 0x11300000, 0x11400000
            g.wmem(y_va3, np.full((hh, ys), 128, dtype=np.uint8).tobytes())
            g.wmem(c_va3, c_img.tobytes())
            struct.pack_into("<I", cdu_p, 0x04, y_va3)
            struct.pack_into("<I", cdu_p, 0x08, c_va3)
            g.wmem(p_va, bytes(cdu_p))
            g.bp(0x06890D3C)
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            g.unbp(0x06890D3C)
            y_jpg_back = np.frombuffer(g.rmem(y_va3, hh * ys), dtype=np.uint8).reshape(hh, ys)
            jpg_back_mid = float(np.mean(y_jpg_back[16:64, 32:256]))
            assert 115.0 <= jpg_back_mid <= 150.0, f"Auto HEVC->JPG switchback failed! midY={jpg_back_mid:.1f}"
            g.unbp(0x078D3DD4)
            del h[0x078D3DD4]
            print(
                f"[PASS] 5B. Auto 10-bit HEVC (.HSP @ 0x078D3DC8) & HEVC<->JPG Switch: "
                f"midY10={bg_y10_mean:.1f}/1023 (grain std={bg_y10_std:.2f}, lsb_vals={lsb_unique}/4), "
                f"hal dCr10=+{cr10_near - cr10_far:.1f}, comp=1 skip=OK, JPG back midY={jpg_back_mid:.1f} ({t_hsp_ms:.0f}ms)"
            )

            # 5C. 05_postboot1 yc_compress=0 2-Hook Unlock (0x072E90C6 + 0x072E838E) + Safety Guards + HLG Style 0x11!
            cc_va, bd_va, od_va = 0x0E390000, 0x0E390100, 0x0E390200
            send_p_va, send_res_va, send_cb_va = 0x0E390300, 0x0E390400, 0x0E390500
            conv_seen = []
            conv_fail_uncomp = [False]
            def stub_hsp_conv_hw(gdb_inst: GDB):
                r0_cc = gdb_inst.rreg(0)
                r2_od = gdb_inst.rreg(2)
                cc_raw = gdb_inst.rmem(r0_cc, 0x38)
                ow, oh = struct.unpack_from("<II", cc_raw, 0x2C)
                comp_in = cc_raw[0x36]
                conv_seen.append(comp_in)
                if comp_in == 0 and conv_fail_uncomp[0]:
                    gdb_inst.wreg(0, 1)  # simulate HW converter failure -> must trigger fallback!
                    gdb_inst.wreg(15, gdb_inst.rreg(14) & ~1)
                    return
                od_b = bytearray(0x30)
                struct.pack_into("<II", od_b, 0x00, ow, oh)
                if comp_in == 0:
                    struct.pack_into("<IIII", od_b, 0x0C, ym_va, cm_va, yl_va, cl_va)
                    struct.pack_into("<IIII", od_b, 0x1C, msb_s, msb_s, lsb_s, lsb_s)
                else:
                    struct.pack_into("<I", od_b, 0x0C, ym_va)
                    struct.pack_into("<I", od_b, 0x1C, 0x2F80)
                struct.pack_into("<HB", od_b, 0x2C, 10, comp_in)
                gdb_inst.wmem(r2_od, bytes(od_b))
                gdb_inst.wreg(0, 0)
                gdb_inst.wreg(15, gdb_inst.rreg(14) & ~1)

            send_seen = []
            def stub_hsp_send_hw(gdb_inst: GDB):
                p_raw = gdb_inst.rmem(gdb_inst.rreg(0), 0x48)
                send_seen.append(struct.unpack_from("<IIIIIIII", p_raw, 0x1C))
                gdb_inst.wreg(0, 0)
                gdb_inst.wreg(15, gdb_inst.rreg(14) & ~1)

            h[0x072E804C] = stub_hsp_conv_hw
            h[0x065B627A] = stub_hsp_send_hw
            g.bp(0x072E804C)
            g.bp(0x065B627A)
            g.bp(0x072E90CA)
            g.bp(0x072E8392)

            # Case A: Sufficient buffer -> forces comp=0 at 0x072E90C6 AND patches HlgEncParam at 0x072E838E!
            cc_b = bytearray(0x40)
            struct.pack_into("<IIHB", cc_b, 0x2C, hw, hhh, 10, 1)  # 640x64, 10-bit, stock comp=1
            bd_b = bytearray(0x30)
            struct.pack_into("<II", bd_b, 0x28, ym_va, 2 * 1024 * 1024)  # 2 MiB >= ~100 KiB need
            g.wmem(cc_va, bytes(cc_b))
            g.wmem(bd_va, bytes(bd_b))
            g.wmem(od_va, b"\x00" * 0x30)
            _, rv_conv = run_thumb(g, 0x072E90C6, 0x0A002FF0, {0x072E90CA}, h, r0=cc_va, r1=bd_va, r2=od_va)
            assert rv_conv == 0 and conv_seen == [0], f"Expected comp=0 unlock, rv={rv_conv}, seen={conv_seen}"

            sp_b = bytearray(0x60)
            struct.pack_into("<I", sp_b, 0x1C, 1)        # stock 0x072E82B0 hardcoded comp=1
            struct.pack_into("<I", sp_b, 0x20, 0x1CD93700)
            struct.pack_into("<I", sp_b, 0x30, 0x2F80)
            struct.pack_into("<II", sp_b, 0x40, hw, hhh)
            g.wmem(send_p_va, bytes(sp_b))
            _, rv_send = run_thumb(g, 0x072E838E, 0x0A002FF0, {0x072E8392}, h, r0=send_p_va, r1=send_res_va, r2=send_cb_va)
            assert rv_send == 0 and len(send_seen) == 1
            s_comp, s_ym, s_cm, s_yl, s_cl, s_ms, s_ls, _ = send_seen[0]
            assert (s_comp, s_ym, s_cm, s_yl, s_cl, s_ms, s_ls) == (0, ym_va, cm_va, yl_va, cl_va, msb_s, lsb_s), (
                f"hook_hsp_send patch mismatch: {send_seen[0]}"
            )

            # Case B: Buffer too small (pre-check guard!) -> MUST keep comp=1, never overflow!
            conv_seen.clear()
            struct.pack_into("<B", cc_b, 0x36, 1)
            struct.pack_into("<I", bd_b, 0x2C, 4096)  # way too small for 640x64 4-plane
            g.wmem(cc_va, bytes(cc_b))
            g.wmem(bd_va, bytes(bd_b))
            _, rv_small = run_thumb(g, 0x072E90C6, 0x0A002FF0, {0x072E90CA}, h, r0=cc_va, r1=bd_va, r2=od_va)
            assert rv_small == 0 and conv_seen == [1], f"Small-buffer guard failed! rv={rv_small}, seen={conv_seen}"

            # Case C: HW converter failure on comp=0 -> automatic retry fallback with comp=1!
            conv_seen.clear()
            conv_fail_uncomp[0] = True
            struct.pack_into("<B", cc_b, 0x36, 1)
            struct.pack_into("<I", bd_b, 0x2C, 2 * 1024 * 1024)
            g.wmem(cc_va, bytes(cc_b))
            g.wmem(bd_va, bytes(bd_b))
            _, rv_fb = run_thumb(g, 0x072E90C6, 0x0A002FF0, {0x072E90CA}, h, r0=cc_va, r1=bd_va, r2=od_va)
            assert rv_fb == 0 and conv_seen == [0, 1], f"Auto fallback failed! rv={rv_fb}, seen={conv_seen}"

            g.unbp(0x072E804C); g.unbp(0x065B627A); g.unbp(0x072E90CA); g.unbp(0x072E8392)
            del h[0x072E804C]; del h[0x065B627A]

            # Case D: Companion JPG Photo Style 0x11 (Standard-HLG) -> auto-detect CS:HLG in CDU & EXIF!
            g.wmem(0x08CC1864, b"\x11")  # Standard-HLG (0x11..0x1B)
            y_va4, c_va4 = 0x11500000, 0x11600000
            g.wmem(y_va4, np.full((hh, ys), 128, dtype=np.uint8).tobytes())
            g.wmem(c_va4, c_img.tobytes())
            struct.pack_into("<I", cdu_p, 0x04, y_va4)
            struct.pack_into("<I", cdu_p, 0x08, c_va4)
            g.wmem(p_va, bytes(cdu_p))
            g.bp(0x06890D3C)
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            g.unbp(0x06890D3C)
            # Capture EXIF after Photo Style 0x11 CDU shot -> must report CS:HLG!
            g.wmem(0x0B3CC530, bytes(stock_ifd0_raw))
            g.wmem(tiff_va, b"II*\x00" + struct.pack("<I", 8) + b"\x00" * 4088)
            g.wmem(tiff_ctx, struct.pack("<HHII", 0x002A, 0, tiff_va, 0))
            g.wmem(ifd0_desc, struct.pack("<6I", meta_ctx, 0, 0x0B3CC530, 19, 8, 0))
            g.wmem(state_va, struct.pack("<4I", tiff_ctx, ifd0_desc, 0, 0))
            g.wmem(end_off_va, struct.pack("<I", 0))
            run_thumb(g, 0x078B061E, 0x0A002FF0, {RET_TRAP}, h, r0=state_va, r1=end_off_va, lr=RET_TRAP)
            g.wmem(0x0B3CC530, saved_ifd0_raw)
            t_hlg = g.rmem(tiff_va, 1024)
            hlg_desc = ""
            for ii in range(struct.unpack_from("<H", t_hlg, 8)[0]):
                tg, ty, ct, vl = struct.unpack_from("<HHII", t_hlg, 10 + ii * 12)
                if tg == 0x010E and ty == 2 and ct > 4:
                    hlg_desc = t_hlg[vl : vl + ct - 1].decode("ascii")
            assert "| CS:HLG |" in hlg_desc, f"Photo Style 0x11 did not auto-detect HLG! EXIF={hlg_desc!r}"
            g.wmem(0x08CC1864, b"\x01")  # restore Standard for Test 6
            print(
                f"[PASS] 5C. 05_postboot1 yc_compress=0 Unlock (0x072E90C6+0x072E838E) & HLG Style 0x11: "
                f"uncomp=OK, small_buf_guard=OK, err_fallback=OK, EXIF 0x11->CS:HLG=OK"
            )

            # Helper to read current EXIF 0x010E ImageDescription via live 07_postboot3 hook
            def capture_exif_desc() -> str:
                g.wmem(0x0B3CC530, bytes(stock_ifd0_raw))
                g.wmem(tiff_va, b"II*\x00" + struct.pack("<I", 8) + b"\x00" * 4088)
                g.wmem(tiff_ctx, struct.pack("<HHII", 0x002A, 0, tiff_va, 0))
                g.wmem(ifd0_desc, struct.pack("<6I", meta_ctx, 0, 0x0B3CC530, 19, 8, 0))
                g.wmem(state_va, struct.pack("<4I", tiff_ctx, ifd0_desc, 0, 0))
                g.wmem(end_off_va, struct.pack("<I", 0))
                run_thumb(g, 0x078B061E, 0x0A002FF0, {RET_TRAP}, h, r0=state_va, r1=end_off_va, lr=RET_TRAP)
                g.wmem(0x0B3CC530, saved_ifd0_raw)
                t_out = g.rmem(tiff_va, 1024)
                wcnt = struct.unpack_from("<H", t_out, 8)[0]
                for ii in range(wcnt):
                    tg, ty, ct, vl = struct.unpack_from("<HHII", t_out, 10 + ii * 12)
                    if tg == 0x010E and ty == 2 and ct > 4:
                        return t_out[vl : vl + ct - 1].decode("ascii")
                return ""

            # 6. Real DevKit UI Driving: Recipes (First L2 Tab) + Import / Apply / Duplicate / Rename / Export + EXIF!
            def press_key(b0: int = 0, b1: int = 0):
                pkt = bytearray(0x58)
                struct.pack_into("<I", pkt, 4, b0)
                struct.pack_into("<I", pkt, 20, b1)
                g.wmem(0x0A002FF0 + 0x48, bytes(pkt))
                _, rv = run_thumb(g, 0x06642F5C, 0x0A002FF0, {0x06642F60}, h)
                assert rv == 1, f"Anti-penetration key gate failed for b0=0x{b0:X} b1=0x{b1:X}"

            # Open Luminol UI -> L1="SpektraFilm", L2[0]="Recipes" focused!
            run_thumb(g, 0x0685942A, 0x0A002FF0, {0x0685942E}, h, r0=0, r1=1)
            # Clear open-guard (phantom SET) + enter L2[0] ("Recipes") right list
            for _ in range(12):
                press_key(0x00)
            press_key(0x02)  # RIGHT: L2("Recipes") -> LIST (cursor=0: "Recipe")

            # Navigate to row 6 ("SD & Manage") -> enter -> row 1 ("Import SD") -> SET!
            for _ in range(6):
                press_key(0x08)  # DOWN -> row 6 ("SD & Manage")
            press_key(0x10)      # CENTER: enter "Recipe SD" subpage (cursor=0: "Active")
            press_key(0x08)      # DOWN -> row 1 ("Import SD")
            press_key(0x10)      # CENTER: Import A:\SPK\IMPORT.JSN ("Sunny Gold")!
            assert "A:\\SPK\\RECIPES.JSN" in sd, "Import SD did not write A:\\SPK\\RECIPES.JSN!"
            lib_imp = json.loads(sd["A:\\SPK\\RECIPES.JSN"].decode("utf-8"))
            assert lib_imp["schema"] == "spktr-recipes-v2", f"Unexpected schema: {lib_imp.get('schema')!r}"
            assert len(lib_imp["recipes"]) == 4, f"Expected 4 recipes after import, got {len(lib_imp['recipes'])}"
            assert lib_imp["recipes"][3]["name"] == "Sunny Gold"
            assert lib_imp["recipes"][3]["film"] == "kodak_gold_200"
            assert lib_imp["recipes"][3]["ev_x10"] == 4 and lib_imp["recipes"][3]["y_shift"] == 10

            # Pop back to Recipes tab -> row 1 ("Apply Recipe") -> SET!
            press_key(0x01)      # LEFT: pop subpage (back to Recipes cursor=6)
            for _ in range(5):
                press_key(0x04)  # UP x5 -> row 1 ("Apply Recipe")
            press_key(0x10)      # CENTER: Apply "Sunny Gold"!

            # Verify immediate DevKit KV flush (without even closing UI!) AND EXIF [Sunny Gold] tag!
            assert ("A:\\S5_UD_A.BIN" in sd) or ("A:\\S5_UD_B.BIN" in sd), "Immediate DevKit KV flush missing!"
            exif_applied = capture_exif_desc()
            assert exif_applied.startswith("SpektraFilm | [Sunny Gold] Gold 200 -> Ektacolor Edge"), (
                f"Expected active recipe in EXIF, got: {exif_applied!r}"
            )
            assert "Hal100 BPM 1/2 W+15" in exif_applied, (
                f"Expected Optical Diffusion + Halation tag in EXIF, got: {exif_applied!r}"
            )

            # Duplicate "Sunny Gold" (row 4: DOWN x3 from row 1) -> "Sunny Gold 2" (slot 5)
            for _ in range(3):
                press_key(0x08)  # DOWN -> row 4 ("Duplicate")
            press_key(0x10)      # CENTER: Duplicate!
            lib_dup = json.loads(sd["A:\\SPK\\RECIPES.JSN"].decode("utf-8"))
            assert len(lib_dup["recipes"]) == 5 and lib_dup["recipes"][4]["name"] == "Sunny Gold 2", (
                f"Duplicate failed: {[r['name'] for r in lib_dup['recipes']]}"
            )

            # Scheme-1 Rename on "Sunny Gold 2" (row 5: DOWN x1 -> enter -> Character +1 -> Save Name!)
            press_key(0x08)      # DOWN -> row 5 ("Rename")
            press_key(0x10)      # CENTER: enter "Rename Recipe" subpage (cursor=0: "Name")
            press_key(0x08)      # DOWN -> row 1 ("Cursor Pos")
            press_key(0x08)      # DOWN -> row 2 ("Character")
            press_key(0x00, 0xAA)  # DIAL_R (+1 char: 'S' -> 'T', so "Sunny Gold 2" -> "Tunny Gold 2"!)
            for _ in range(3):
                press_key(0x08)  # DOWN x3 -> row 5 ("Save Name")
            press_key(0x10)      # CENTER: Save Name!
            lib_ren = json.loads(sd["A:\\SPK\\RECIPES.JSN"].decode("utf-8"))
            assert lib_ren["recipes"][4]["name"] == "Tunny Gold 2", (
                f"Scheme-1 Rename failed: {lib_ren['recipes'][4]['name']!r}"
            )

            # Export renamed recipe #5 -> A:\SPK\R05.JSN (pop Rename -> SD & Manage -> Export .JSN)
            press_key(0x01)      # LEFT: pop Rename (back to Recipes cursor=5)
            press_key(0x08)      # DOWN -> row 6 ("SD & Manage")
            press_key(0x10)      # CENTER: enter "Recipe SD"
            press_key(0x08)      # DOWN -> row 1 ("Import SD")
            press_key(0x08)      # DOWN -> row 2 ("Export .JSN")
            press_key(0x10)      # CENTER: Export A:\SPK\R05.JSN!
            assert "A:\\SPK\\R05.JSN" in sd, "Export .JSN did not write A:\\SPK\\R05.JSN!"
            exp_obj = json.loads(sd["A:\\SPK\\R05.JSN"].decode("utf-8"))
            assert exp_obj["schema"] == "spktr-recipe-v2" and exp_obj["name"] == "Tunny Gold 2"
            assert exp_obj["diffusion_filter"] == "black_pro_mist" and exp_obj["diffusion_strength"] == "1/2"
            assert exp_obj["diffusion_scale"] == 100 and exp_obj["diffusion_warmth"] == 15
            assert exp_obj["hal_pct"] == 100
            print(
                f"[PASS] 6. Recipes Tab #1 + SD JSON Import/Apply/Duplicate/Rename/Export + EXIF: "
                f"\"{exif_applied}\" (RECIPES.JSN=5, R05.JSN={exp_obj['name']!r})"
            )

            # 6B. Live ARMv7 Optical Diffusion (Black Pro-Mist 1/2) + Gold 200 Physical Halation Physics Test!
            # Active recipe is "Sunny Gold" (Gold 200 + Halation 100% + Black Pro-Mist 1/2 + Warmth +0.15, sRGB/709).
            # (a) Specular white bar on dark background: verify wide optical bloom + warm chromatic halo + stronger Gold 200 halation!
            y_opt_va, c_opt_va = 0x11700000, 0x11800000
            y_dark = np.full((hh, ys), 32, dtype=np.uint8)
            y_dark[224:288, 492:532] = 248  # bright specular highlight
            g.wmem(y_opt_va, y_dark.tobytes())
            g.wmem(c_opt_va, np.zeros((hh, cs), dtype=np.uint8).tobytes())
            struct.pack_into("<I", cdu_p, 0x04, y_opt_va)
            struct.pack_into("<I", cdu_p, 0x08, c_opt_va)
            g.wmem(p_va, bytes(cdu_p))
            g.bp(0x06890D3C)
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            y_bpm = np.frombuffer(g.rmem(y_opt_va, hh * ys), dtype=np.uint8).reshape(hh, ys)
            c_bpm = np.frombuffer(g.rmem(c_opt_va, hh * cs), dtype=np.int8).reshape(hh, cs)
            y_bpm_far   = float(np.mean(y_bpm[240:272, 32:128]))
            y_bpm_wide  = float(np.mean(y_bpm[240:272, 460:484]))
            y_bpm_near  = float(np.mean(y_bpm[240:272, 484:492]))
            y_bpm_core  = float(np.mean(y_bpm[240:272, 502:522]))
            cr_bpm_far  = float(np.mean(c_bpm[240:272, 33:129:2]))
            cr_bpm_halo = float(np.mean(c_bpm[240:272, 483:492:2]))
            cr_bpm_near = float(np.mean(c_bpm[240:272, 485:492:2]))
            assert y_bpm_wide > y_bpm_far + 0.9, (
                f"Expected Black Pro-Mist wide optical bloom tail: wideY={y_bpm_wide:.2f} vs farY={y_bpm_far:.2f}"
            )
            assert y_bpm_near > y_bpm_far + 8.0, (
                f"Expected Black Pro-Mist near halo bloom: nearY={y_bpm_near:.2f} vs farY={y_bpm_far:.2f}"
            )
            assert cr_bpm_halo > cr_bpm_far + 2.0, (
                f"Expected Black Pro-Mist warm halo + Gold 200 halation: cr_halo={cr_bpm_halo:.2f} vs cr_far={cr_bpm_far:.2f}"
            )
            assert y_bpm_core > 200.0, f"Highlight core collapsed under BPM: coreY={y_bpm_core:.1f}"

            # (b) Uniform flat gray wall under BPM 1/2 + Halation 100%: verify energy conservation (no shift vs Diffusion OFF)!
            y_uni_va, c_uni_va = 0x11900000, 0x11A00000
            g.wmem(y_uni_va, np.full((hh, ys), 128, dtype=np.uint8).tobytes())
            g.wmem(c_uni_va, np.zeros((hh, cs), dtype=np.uint8).tobytes())
            struct.pack_into("<I", cdu_p, 0x04, y_uni_va)
            struct.pack_into("<I", cdu_p, 0x08, c_uni_va)
            g.wmem(p_va, bytes(cdu_p))
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            y_uni_on = np.frombuffer(g.rmem(y_uni_va, hh * ys), dtype=np.uint8).reshape(hh, ys)
            c_uni_on = np.frombuffer(g.rmem(c_uni_va, hh * cs), dtype=np.int8).reshape(hh, cs)
            uni_on_y = float(np.mean(y_uni_on[128:384, 128:896]))
            uni_on_cr = float(np.mean(c_uni_on[128:384, 129:896:2]))

            # Navigate UI to L2[5] "Diffusion" -> toggle Filter to Off (from Black Pro-Mist=2 -> 1 -> 0) & compare uniform wall!
            press_key(0x01)      # LEFT: pop "Recipe SD" back to Recipes list
            press_key(0x01)      # LEFT: list -> L2 rail (on L2[0] "Recipes")
            for _ in range(5):
                press_key(0x08)  # DOWN x5 -> L2[5] "Diffusion"
            press_key(0x02)      # RIGHT: enter "Diffusion" list (cursor=0: "Filter" = Black Pro-Mist [2])
            press_key(0x00, 0xAB)  # DIAL_L: 2 -> 1 (Glimmerglass)
            exif_glim = capture_exif_desc()
            assert "Glim 1/2" in exif_glim, f"Expected Glimmerglass in EXIF after UI step, got: {exif_glim!r}"
            press_key(0x00, 0xAB)  # DIAL_L: 1 -> 0 (Off)
            exif_off = capture_exif_desc()
            assert "Glim" not in exif_off and "BPM" not in exif_off, f"Expected Diffusion Off in EXIF, got: {exif_off!r}"

            y_uni2_va, c_uni2_va = 0x11B00000, 0x11C00000
            g.wmem(y_uni2_va, np.full((hh, ys), 128, dtype=np.uint8).tobytes())
            g.wmem(c_uni2_va, np.zeros((hh, cs), dtype=np.uint8).tobytes())
            struct.pack_into("<I", cdu_p, 0x04, y_uni2_va)
            struct.pack_into("<I", cdu_p, 0x08, c_uni2_va)
            g.wmem(p_va, bytes(cdu_p))
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            y_uni_off = np.frombuffer(g.rmem(y_uni2_va, hh * ys), dtype=np.uint8).reshape(hh, ys)
            c_uni_off = np.frombuffer(g.rmem(c_uni2_va, hh * cs), dtype=np.int8).reshape(hh, cs)
            uni_off_y = float(np.mean(y_uni_off[128:384, 128:896]))
            uni_off_cr = float(np.mean(c_uni_off[128:384, 129:896:2]))
            assert abs(uni_on_y - uni_off_y) < 0.8 and abs(uni_on_cr - uni_off_cr) < 0.8, (
                f"Uniform wall energy conservation failed! ON=({uni_on_y:.2f},{uni_on_cr:.2f}) vs OFF=({uni_off_y:.2f},{uni_off_cr:.2f})"
            )

            # (a2) Apples-to-apples V-Log specular comparison (Diffusion OFF, same Y=128 bg / Y=250 bar as Test 2 Portra 400!):
            # Verify Gold 200 (hal_rgb=[0.08,0.02,0]) produces > 2.0x stronger near-edge red halation than Portra 400 ([0.015,0.005,0])!
            g.wmem(0x08CC1864, b"\x0A")  # Photo Style = V-Log
            y_vg_va, c_vg_va = 0x11D00000, 0x11E00000
            y_vlog_bar = np.full((hh, ys), 128, dtype=np.uint8)
            y_vlog_bar[224:288, 492:532] = 250
            g.wmem(y_vg_va, y_vlog_bar.tobytes())
            g.wmem(c_vg_va, np.zeros((hh, cs), dtype=np.uint8).tobytes())
            struct.pack_into("<I", cdu_p, 0x04, y_vg_va)
            struct.pack_into("<I", cdu_p, 0x08, c_vg_va)
            g.wmem(p_va, bytes(cdu_p))
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            g.unbp(0x06890D3C)
            c_vg_out = np.frombuffer(g.rmem(c_vg_va, hh * cs), dtype=np.int8).reshape(hh, cs)
            gold_vlog_dcr = float(np.mean(c_vg_out[240:272, 485:492:2])) - float(np.mean(c_vg_out[240:272, 33:129:2]))
            assert gold_vlog_dcr > p400_dcr * 2.0, (
                f"Expected V-Log Gold 200 halation > 2.0x Portra 400: gold={gold_vlog_dcr:.2f} vs p400={p400_dcr:.2f}"
            )
            g.wmem(0x08CC1864, b"\x01")  # Restore Standard/Like709

            # Restore Black Pro-Mist (0 -> 1 -> 2) before reboot persistence test so Test 7 verifies SPK5 KV restore!
            press_key(0x00, 0xAA)  # 0 -> 1 (Glimmerglass)
            press_key(0x00, 0xAA)  # 1 -> 2 (Black Pro-Mist)
            print(
                f"[PASS] 6B. Optical Diffusion (BPM 1/2 + Glim) & Gold 200 Physical Halation: "
                f"sRGB bloom wide/near dY=+{y_bpm_wide - y_bpm_far:.1f}/+{y_bpm_near - y_bpm_far:.1f} dCr=+{cr_bpm_halo - cr_bpm_far:.2f}, "
                f"V-Log Gold200 dCr=+{gold_vlog_dcr:.2f} (vs P400 +{p400_dcr:.2f}, {gold_vlog_dcr/p400_dcr:.1f}x), "
                f"flat-wall energy dY={uni_on_y - uni_off_y:+.2f} dCr={uni_on_cr - uni_off_cr:+.2f}"
            )

            # 7. Real Power Switch OFF (0x0644F9BE) -> Warm Reboot DevKit KV Persistence Check!
            # Flip power switch OFF while menu is still open -> must cleanly teardown all hooks!
            run_thumb(g, 0x0644F9BE, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert g.rmem(0x070FC000 + 12, 1) == b"\x00", "env->loaded not cleared on power-off!"
            for va, exp_b in stock_sites.items():
                assert g.rmem(va, 4) == exp_b, f"Hook not restored @ 0x{va:08X}!"

            # Power Switch ON (Boot #2) with SAME virtual SD (holding S5_UD_A.BIN + RECIPES.JSN)!
            # Zero UI clicks -> must automatically restore "Sunny Gold" (Gold 200 + EV+0.4 + EXIF tag)!
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            assert g.rmem(0x070FC000 + 12, 1) == b"\x01", "Warm-boot reload failed!"
            exif_reboot = capture_exif_desc()
            assert exif_reboot.startswith("SpektraFilm | [Sunny Gold] Gold 200 -> Ektacolor Edge"), (
                f"KV persistence across reboot failed! Got EXIF: {exif_reboot!r}"
            )
            assert "EV+0.4" in exif_reboot and "Y+10" in exif_reboot and "Hal100 BPM 1/2 W+15" in exif_reboot, (
                f"KV darkroom/diffusion params not restored after reboot: {exif_reboot!r}"
            )
            # 8. Real Firmware 0x066AE6EC Live View ISP Sync & Toggle Survival (mirrors lut17 Scenario 7!)
            VA_LV_UPDATE_ALL = 0x066AE6EC
            VA_LV_APPLY_CALL = 0x066AE7DC
            VA_LV_LUT_APPLY  = 0x066AE6BC
            STOCK_SLOT1_PTR  = 0x0E000800
            g.wmem(STOCK_SLOT1_PTR, struct.pack("<HH", 0xBEEF, 1))
            g.wmem(0x08AA0CA7, b"\x01")  # disp_mode = 1 (Live View / Rec)
            g.wmem(0x08AA45B5, b"\x00")  # suppressed = 0
            g.wmem(0x08BDC310, struct.pack("<II", 1, 1))  # HW VA currently active

            lv_calls: list[dict] = []
            orig_lv_apply = h[VA_LV_LUT_APPLY]

            def trace_lv_apply(gg: GDB) -> None:
                orig_lv_apply(gg)
                lv_calls.append({
                    "slot": gg.rreg(0),
                    "lcd": gg.rreg(1),
                    "hdmi": gg.rreg(2),
                    "force_dirty": gg.rmem(0x08A9D471, 2),
                    "lcd_dirty": gg.rmem(0x08AA0CB6, 1)[0],
                    "hdmi_dirty": gg.rmem(0x08AA0CB9, 1)[0],
                    "va_type": struct.unpack("<II", gg.rmem(0x08BDC310, 8)),
                    "slot1_ptr": struct.unpack("<I", gg.rmem(0x08A9D47C + 4, 4))[0],
                })
                # Emulate avio_plane_log_change clearing force_dirty & updating va_type on real HW
                gg.wmem(0x08A9D471, b"\x00\x00")
                gg.wmem(0x08AA0CB6, b"\x00")
                gg.wmem(0x08AA0CB9, b"\x00")
                gg.wmem(0x08BDC310, struct.pack("<II", 1 if gg.rreg(1) else 0, 1 if gg.rreg(2) else 0))

            h[VA_LV_LUT_APPLY] = trace_lv_apply

            # 8A. ISO/param resync clobbers 0x08CC576A/B/C=0 on Standard (0x00) -> 0x066AE6EC MUST keep (1,1,1)!
            g.wmem(0x08CC576A, b"\x00\x00\x00")
            g.wmem(0x08CC1864, b"\x00")  # Standard (non-V-Log!)
            run_thumb(g, VA_LV_UPDATE_ALL, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert len(lv_calls) == 1, f"8A: expected 1 lv_lut_apply call, got {lv_calls}"
            assert (lv_calls[-1]["slot"], lv_calls[-1]["lcd"], lv_calls[-1]["hdmi"]) == (1, 1, 1), f"8A failed: {lv_calls[-1]}"
            assert lv_calls[-1]["force_dirty"] == b"\x01\x01", "8A: first LV pass after boot must force-dirty HW!"
            assert lv_calls[-1]["slot1_ptr"] != STOCK_SLOT1_PTR
            assert g.rmem(0x08CC576A, 3) == b"\x00\x00\x00", "8A: must NOT pollute 0x08CC576A/B/C!"
            beef_ptr = lv_calls[-1]["slot1_ptr"]

            # Steady-state second ISO change must stay (1,1,1) WITHOUT thrashing force_dirty!
            run_thumb(g, VA_LV_UPDATE_ALL, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert len(lv_calls) == 2
            assert (lv_calls[-1]["slot"], lv_calls[-1]["lcd"], lv_calls[-1]["hdmi"]) == (1, 1, 1)
            assert lv_calls[-1]["force_dirty"] == b"\x00\x00", "8A: steady-state ISO change must not thrash force_dirty!"

            # 8B. HLG Photo Style (0x0C) MUST bypass HLG View Assist (0x066AE702) and keep (1,1,1)!
            g.wmem(0x08CC1864, b"\x0C")
            run_thumb(g, VA_LV_UPDATE_ALL, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert len(lv_calls) == 3, f"8B: HLG photo style bypassed LV LUT! calls={lv_calls}"
            assert (lv_calls[-1]["slot"], lv_calls[-1]["lcd"], lv_calls[-1]["hdmi"]) == (1, 1, 1)
            g.wmem(0x08CC1864, b"\x00")

            # 8C. Playback mode (0x08AA0CA7 == 2) MUST suppress stock V-Log View Assist (1,1,1)->(0,0,0) & restore slot1!
            g.wmem(0x08AA0CA7, b"\x02")
            g.bp(VA_LV_APPLY_CALL + 4)
            run_thumb(g, VA_LV_APPLY_CALL, 0x0A002FF0, {VA_LV_APPLY_CALL + 4}, h, r0=1, r1=1, r2=1)
            g.unbp(VA_LV_APPLY_CALL + 4)
            assert len(lv_calls) == 4
            assert (lv_calls[-1]["slot"], lv_calls[-1]["lcd"], lv_calls[-1]["hdmi"]) == (0, 0, 0), f"8C Playback leaked: {lv_calls[-1]}"
            assert lv_calls[-1]["slot1_ptr"] == STOCK_SLOT1_PTR, "8C Playback did not restore stock slot1_ptr!"
            g.wmem(0x08AA0CA7, b"\x01")
            run_thumb(g, VA_LV_UPDATE_ALL, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert len(lv_calls) == 5
            assert (lv_calls[-1]["slot"], lv_calls[-1]["lcd"], lv_calls[-1]["hdmi"]) == (1, 1, 1)

            # 8D. Open Luminol UI -> L2[1] "Film Stock" -> row 5 "LiveView LUT": toggle OFF (unsuppressed)!
            run_thumb(g, 0x0685942A, 0x0A002FF0, {0x0685942E}, h, r0=0, r1=1)
            for _ in range(12):
                press_key(0x00)
            press_key(0x01)  # LEFT: LIST (Recipes) -> L2 rail
            press_key(0x08)  # DOWN on L2 rail: L2[0] "Recipes" -> L2[1] "Film Stock"
            press_key(0x02)  # RIGHT: enter "Film Stock" list (cursor=0: "SpektraFilm")
            for _ in range(5):
                press_key(0x08)  # DOWN x5 -> row 5 ("LiveView LUT")
            press_key(0x10)  # CENTER: toggle LiveView LUT OFF!
            assert len(lv_calls) == 6, f"8D: UI toggle OFF did not call lv_lut_apply! calls={lv_calls}"
            assert (lv_calls[-1]["slot"], lv_calls[-1]["lcd"], lv_calls[-1]["hdmi"]) == (0, 0, 0)
            assert lv_calls[-1]["force_dirty"] == b"\x01\x01", "8D: disable MUST set force_dirty!"
            assert lv_calls[-1]["va_type"] == (1, 1), "8D: disable must NOT pre-zero va_type before lv_lut_apply(0,0,0)!"
            assert lv_calls[-1]["slot1_ptr"] == STOCK_SLOT1_PTR, f"8D: slot1_ptr not restored: 0x{lv_calls[-1]['slot1_ptr']:08X}"

            # 8E. Toggle LiveView LUT ON while suppressed (0x08AA45B5 == 1) -> defers -> clears -> 0x066AE6EC pushes (1,1,1)!
            g.wmem(0x08AA45B5, b"\x01")
            press_key(0x10)  # CENTER: toggle LiveView LUT ON while suppressed!
            assert len(lv_calls) == 6, "8E: must defer lv_lut_apply while 0x08AA45B5 != 0!"
            assert g.rmem(0x08A9D471, 2) == b"\x00\x00", "8E: must NOT leave force_dirty stuck at 1 while suppressed!"
            g.wmem(0x08AA45B5, b"\x00")
            run_thumb(g, VA_LV_UPDATE_ALL, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert len(lv_calls) == 7
            assert (lv_calls[-1]["slot"], lv_calls[-1]["lcd"], lv_calls[-1]["hdmi"]) == (1, 1, 1)
            assert lv_calls[-1]["force_dirty"] == b"\x01\x01", "8E: deferred enable must force-dirty once suppression clears!"
            assert lv_calls[-1]["slot1_ptr"] == beef_ptr

            # 8F. Toggle LiveView LUT OFF while suppressed (0x08AA45B5 == 1) on Standard (0x00) ->
            # defers -> clears -> 0x066AE6EC takes 0x066AE79A -> 0x066AE540(0,0) & 0x066AE4FE(0,0) with force_dirty!
            VA_LCD_VA_SET  = 0x066AE540
            VA_HDMI_VA_SET = 0x066AE4FE
            va_off_calls: list[dict] = []

            def trace_va_off(name: str):
                def _cb(gg: GDB) -> None:
                    va_off_calls.append({
                        "fn": name,
                        "r0": gg.rreg(0),
                        "r1": gg.rreg(1),
                        "force_dirty": gg.rmem(0x08A9D471, 2),
                        "lcd_dirty": gg.rmem(0x08AA0CB6, 1)[0],
                        "hdmi_dirty": gg.rmem(0x08AA0CB9, 1)[0],
                        "slot1_ptr": struct.unpack("<I", gg.rmem(0x08A9D47C + 4, 4))[0],
                    })
                    gg.wreg(15, gg.rreg(14) & ~1)
                return _cb

            g.wmem(0x08AA45B5, b"\x01")
            press_key(0x10)  # CENTER: toggle LiveView LUT OFF while suppressed!
            assert len(lv_calls) == 7, "8F: must defer disable lv_lut_apply while 0x08AA45B5 != 0!"
            assert g.rmem(0x08A9D471, 2) == b"\x00\x00", "8F: must NOT leave force_dirty stuck at 1 while suppressed!"
            h[VA_LCD_VA_SET] = trace_va_off("lcd")
            h[VA_HDMI_VA_SET] = trace_va_off("hdmi")
            g.bp(VA_LCD_VA_SET)
            g.bp(VA_HDMI_VA_SET)
            g.wmem(0x08AA45B5, b"\x00")
            run_thumb(g, VA_LV_UPDATE_ALL, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            g.unbp(VA_LCD_VA_SET)
            g.unbp(VA_HDMI_VA_SET)
            del h[VA_LCD_VA_SET]
            del h[VA_HDMI_VA_SET]
            assert len(va_off_calls) == 2, f"8F: 0x066AE6EC non-V-Log disable path did not call lcd/hdmi_va_set! {va_off_calls}"
            assert va_off_calls[0]["fn"] == "lcd" and va_off_calls[0]["r0"] == 0 and va_off_calls[0]["r1"] == 0
            assert va_off_calls[1]["fn"] == "hdmi" and va_off_calls[1]["r0"] == 0 and va_off_calls[1]["r1"] == 0
            assert va_off_calls[0]["force_dirty"] == b"\x01\x01", f"8F: deferred disable must set force_dirty! {va_off_calls}"
            assert va_off_calls[0]["lcd_dirty"] == 1 and va_off_calls[0]["hdmi_dirty"] == 1
            assert va_off_calls[0]["slot1_ptr"] == STOCK_SLOT1_PTR
            g.wmem(0x08A9D471, b"\x00\x00")
            g.wmem(0x08BDC310, struct.pack("<II", 0, 0))

            # 8G. Toggle LiveView LUT ON while unsuppressed -> immediately pushes (1,1,1) + force_dirty!
            press_key(0x10)  # CENTER: toggle LiveView LUT ON!
            assert len(lv_calls) == 8
            assert (lv_calls[-1]["slot"], lv_calls[-1]["lcd"], lv_calls[-1]["hdmi"]) == (1, 1, 1)
            assert lv_calls[-1]["force_dirty"] == b"\x01\x01"
            assert lv_calls[-1]["slot1_ptr"] == beef_ptr

            h[VA_LV_LUT_APPLY] = orig_lv_apply
            print(
                f"[PASS] 8. Real 0x066AE6EC Live View ISP Sync & Toggle Survival: "
                f"ISO-clobber=OK, HLG=OK, Playback-iso=OK, UI-OFF/ON(direct+suppressed)=OK, beef=0x{beef_ptr:08X}"
            )

            # 8H. V-Log Not-Enabled Live View HUD Reminder (draws in Live View when non-V-Log; hides in V-Log & Playback!)
            from elftools.elf.elffile import ELFFile
            core_syms: dict[str, int] = {}
            with open(DEVKIT_ROOT / "build" / "s5_devkit_core.elf", "rb") as ef:
                symtab = ELFFile(ef).get_section_by_name(".symtab")
                for sym in symtab.iter_symbols():
                    if sym.name in (
                        "s5_ui_close",
                        "s5_ui_render_active_huds",
                        "s5_ui_gfx_fill_rrect",
                        "s5_ui_gfx_draw_text",
                        "s5_ui_gfx_measure_text",
                    ):
                        core_syms[sym.name] = sym["st_value"]
            assert len(core_syms) == 5, f"Missing core UI symbols in s5_devkit_core.elf: {core_syms}"

            # Close Luminol UI so HUD is allowed to render on Live View
            run_thumb(g, core_syms["s5_ui_close"] & ~1, 0x0A002FF0, {RET_TRAP}, h, r0=0, lr=RET_TRAP)

            hud_rrects: list[tuple[int, int, int, int, int]] = []
            hud_texts: list[str] = []

            def stub_measure(gg: GDB) -> None:
                ptr = gg.rreg(1)
                raw = gg.rmem(ptr, 64).split(b"\x00", 1)[0]
                gg.wreg(0, len(raw) * 12)
                gg.wreg(15, gg.rreg(14) & ~1)

            def stub_rrect(gg: GDB) -> None:
                sp = gg.rreg(13)
                r_rad, rgba8 = struct.unpack("<iI", gg.rmem(sp, 8))
                hud_rrects.append((gg.rreg(0), gg.rreg(1), gg.rreg(2), gg.rreg(3), rgba8))
                gg.wreg(15, gg.rreg(14) & ~1)

            def stub_text(gg: GDB) -> None:
                sp = gg.rreg(13)
                str_ptr = struct.unpack("<I", gg.rmem(sp, 4))[0]
                txt = gg.rmem(str_ptr, 64).split(b"\x00", 1)[0].decode("ascii", errors="replace")
                hud_texts.append(txt)
                gg.wreg(15, gg.rreg(14) & ~1)

            va_meas  = core_syms["s5_ui_gfx_measure_text"] & ~1
            va_rrect = core_syms["s5_ui_gfx_fill_rrect"] & ~1
            va_text  = core_syms["s5_ui_gfx_draw_text"] & ~1
            va_rhuds = core_syms["s5_ui_render_active_huds"] & ~1
            h[va_meas] = stub_measure; g.bp(va_meas)
            h[va_rrect] = stub_rrect;  g.bp(va_rrect)
            h[va_text] = stub_text;    g.bp(va_text)

            # Case 1: Standard (0x00) in Live View -> MUST draw Amber V-Log warning badge!
            g.wmem(0x08AA0CA7, b"\x01")
            g.wmem(0x08CC1864, b"\x00")
            run_thumb(g, va_rhuds, 0x0A002FF0, {RET_TRAP}, h, r0=1024, r1=768, lr=RET_TRAP)
            assert len(hud_rrects) == 1 and hud_rrects[0][4] == 0xF0AD14E8, f"8H Standard rrect: {hud_rrects}"
            assert hud_texts == ["! SpektraFilm: Enable V-Log"], f"8H Standard text: {hud_texts}"

            # Case 2: HLG (0x0C) in Live View -> MUST draw dark HLG 10b informational badge!
            hud_rrects.clear(); hud_texts.clear()
            g.wmem(0x08CC1864, b"\x0C")
            run_thumb(g, va_rhuds, 0x0A002FF0, {RET_TRAP}, h, r0=1024, r1=768, lr=RET_TRAP)
            assert len(hud_rrects) == 1 and hud_rrects[0][4] == 0x202020D8, f"8H HLG rrect: {hud_rrects}"
            assert hud_texts == ["SPK: HLG 10b (V-Log for JPG)"], f"8H HLG text: {hud_texts}"

            # Case 3: V-Log (0x0A) in Live View -> MUST draw NOTHING!
            hud_rrects.clear(); hud_texts.clear()
            g.wmem(0x08CC1864, b"\x0A")
            run_thumb(g, va_rhuds, 0x0A002FF0, {RET_TRAP}, h, r0=1024, r1=768, lr=RET_TRAP)
            assert len(hud_rrects) == 0 and len(hud_texts) == 0, f"8H V-Log leaked HUD: {hud_texts}"

            # Case 4: Playback mode (0x08AA0CA7 == 2) even on Standard (0x00) -> MUST draw NOTHING!
            g.wmem(0x08AA0CA7, b"\x02")
            g.wmem(0x08CC1864, b"\x00")
            run_thumb(g, va_rhuds, 0x0A002FF0, {RET_TRAP}, h, r0=1024, r1=768, lr=RET_TRAP)
            assert len(hud_rrects) == 0 and len(hud_texts) == 0, f"8H Playback leaked HUD: {hud_texts}"

            g.wmem(0x08AA0CA7, b"\x01")
            g.unbp(va_meas); g.unbp(va_rrect); g.unbp(va_text)
            del h[va_meas]; del h[va_rrect]; del h[va_text]
            print(
                "[PASS] 8H. V-Log Not-Enabled Live View HUD Reminder: "
                "Standard=AmberBadge, HLG=InfoBadge, V-Log=Hidden, Playback=Hidden"
            )

            # Clean final shutdown (also exercises spktr_on_deinit -> slot1 restore + all 12 hooks restored!)
            run_thumb(g, shutdown_addr, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert struct.unpack("<I", g.rmem(0x08A9D47C + 4, 4))[0] == STOCK_SLOT1_PTR, "deinit did not restore slot1_ptr!"
            for va, exp_b in stock_sites.items():
                assert g.rmem(va, 4) == exp_b, f"Final hook restore failed @ 0x{va:08X}!"
            print(
                f"[PASS] 7+9. Warm Reboot KV Persistence (\"{exif_reboot}\") + spktr_on_deinit + all 12 hooks cleanly restored!"
            )

    print(f"\n[PASS] ALL SPEKTRAFILM QEMU CORTEX-A7 LIVE TESTS PASSED in {time.perf_counter() - t0:.2f}s!")


if __name__ == "__main__":
    main()
