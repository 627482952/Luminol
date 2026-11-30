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
            "A:\\SPK\\P01.SPP": (spk_dir / "P01.SPP").read_bytes(),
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

            stock_sites = {va: g.rmem(va, 4) for va in (0x066AE7C4, 0x0677A6E6, 0x06890D38, 0x078B061E)}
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
            print(
                f"[PASS] 1. Arena Load & ARMv7 Spectral Bake: spktr.s5p + v_patch.s5p loaded "
                f"(arena_used={led.get('arena_used', led.get('arena_used_bytes', 0))} B), "
                f"lv_lut_apply={c['lv_lut_apply']}, QEMU wall={t_bake_ms:.0f} ms"
            )

            # 2. Live CDU Site B (0x06890D38) NV16 640x64: Halation + NEON 17^3 LUT + Grain + USM!
            w, hh, ys, cs = 640, 64, 640, 640
            y_va, c_va, p_va = 0x0E100000, 0x0E120000, 0x0E140000
            y_img = np.full((hh, ys), 128, dtype=np.uint8)
            y_img[24:40, 300:340] = 250  # specular highlight core
            c_img = np.zeros((hh, cs), dtype=np.uint8)
            g.wmem(y_va, y_img.tobytes())
            g.wmem(c_va, c_img.tobytes())
            cdu_p = bytearray(0x60)
            struct.pack_into("<I", cdu_p, 0x04, y_va)
            struct.pack_into("<I", cdu_p, 0x08, c_va)
            struct.pack_into("<I", cdu_p, 0x20, w)
            struct.pack_into("<I", cdu_p, 0x24, hh)
            struct.pack_into("<I", cdu_p, 0x28, ys)
            struct.pack_into("<I", cdu_p, 0x2C, cs)
            struct.pack_into("<I", cdu_p, 0x3C, 0)
            struct.pack_into("<I", cdu_p, 0x48, 1)  # NV16 4:2:2
            g.wmem(p_va, bytes(cdu_p))

            g.bp(0x06890D3C)
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            assert cdu_calls[0] == 1
            y_out1 = np.frombuffer(g.rmem(y_va, hh * ys), dtype=np.uint8).reshape(hh, ys)
            c_out1 = np.frombuffer(g.rmem(c_va, hh * cs), dtype=np.int8).reshape(hh, cs)
            bg_y_mean = float(np.mean(y_out1[4:16, 16:128]))
            bg_y_std = float(np.std(y_out1[4:16, 16:128]))
            cr_near = float(np.mean(c_out1[28:36, 285:299:2]))
            cr_far = float(np.mean(c_out1[28:36, 17:65:2]))
            assert 155.0 <= bg_y_mean <= 185.0, f"Unexpected Portra 400 V-Log midgray Y={bg_y_mean:.2f}"
            assert bg_y_std > 0.5, f"Expected film grain variance > 0.5, got {bg_y_std:.3f}"
            assert cr_near > cr_far + 0.3, f"Expected red halation glow: cr_near={cr_near:.2f} vs cr_far={cr_far:.2f}"
            print(
                f"[PASS] 2. Live ARMv7 CDU 640x64 NV16 Render: Portra 400 midY={bg_y_mean:.1f} "
                f"(grain std={bg_y_std:.2f}), halation dCr=+{cr_near - cr_far:.2f}"
            )

            # 3. Pass-2 Rate-Control Deduplication
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            assert cdu_calls[0] == 2
            y_out2 = np.frombuffer(g.rmem(y_va, hh * ys), dtype=np.uint8).reshape(hh, ys)
            assert np.array_equal(y_out1, y_out2), "Pass-2 deduplication failed!"
            print("[PASS] 3. CDU Pass-2 Rate-Control Deduplication: 100% bit-exact skip")

            # 4. Live Photo Style Auto-Switch (0x08CC1864: V-Log 0x0A -> Standard/Like709 0x01!)
            g.wmem(0x08CC1864, b"\x01")
            y_va2, c_va2 = 0x0E160000, 0x0E180000
            y_sdr = np.full((hh, ys), 128, dtype=np.uint8)
            g.wmem(y_va2, y_sdr.tobytes())
            g.wmem(c_va2, c_img.tobytes())
            struct.pack_into("<I", cdu_p, 0x04, y_va2)
            struct.pack_into("<I", cdu_p, 0x08, c_va2)
            g.wmem(p_va, bytes(cdu_p))
            run_thumb(g, 0x06890D38, 0x0A002FF0, {0x06890D3C}, h, r0=p_va)
            g.unbp(0x06890D3C)
            assert cdu_calls[0] == 3
            y_sdr_out = np.frombuffer(g.rmem(y_va2, hh * ys), dtype=np.uint8).reshape(hh, ys)
            sdr_mid = float(np.mean(y_sdr_out[4:16, 16:128]))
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

            # Verify 07_postboot3 mode-switch reload self-healing: overwrite 0x078B061E back to stock,
            # trigger LiveView gate -> hook must automatically self-heal without leaking slots!
            g.wmem(0x078B061E, stock_sites[0x078B061E])
            g.bp(0x066AE7C8)
            run_thumb(g, 0x066AE7C4, 0x0A002FF0, {0x066AE7C8}, h, r0=0x01)
            g.unbp(0x066AE7C8)
            assert g.rmem(0x078B061E, 4) != stock_sites[0x078B061E], "07_postboot3 EXIF hook failed to self-heal!"
            g.wmem(0x0B3CC530, saved_ifd0_raw)
            print(
                f"[PASS] 5. Native 07_postboot3 EXIF ImageDescription (0x010E): "
                f"\"{img_desc_str}\" (Make={make_str}, RW2-isolated, reload self-heal=OK)"
            )

            # 6. Atomic Shutdown Hook Restore
            run_thumb(g, shutdown_addr, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            for va, exp_b in stock_sites.items():
                assert g.rmem(va, 4) == exp_b, f"Hook not restored @ 0x{va:08X}!"
            print("[PASS] 6. Atomic core_shutdown(): all 4 spktr.s5p hooks restored byte-for-byte!")

    print(f"\n[PASS] ALL SPEKTRAFILM QEMU CORTEX-A7 LIVE TESTS PASSED in {time.perf_counter() - t0:.2f}s!")


if __name__ == "__main__":
    main()
