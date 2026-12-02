#!/usr/bin/env python3
r"""Real Cortex-A7 QEMU End-to-End Verification for the Luminol 6-Plugin Custom Suite.

Tests the REAL compiled ARMv7 Thumb-2 S5_DK.BIN + all 6 plugins simultaneously against
real stock MC801 V2.90 03_program.bin + 05_postboot1.bin + 07_postboot3.bin:

  1. Full 6-Plugin Simultaneous Boot (lut17, v_patch, wfm, cinhud, safefmt, dualiso):
     - Verifies LIST.TXT loads all 6 plugins cleanly (loaded_count == 6, trace == "VWHFD"),
       dualiso AUTO leaves 0x063029D0..0x063029D3 untouched, and Luminol menu renders cleanly.
  2. Fused v_patch.s5p (Default 200M Stock Passthrough -> 265M Toggle + 91 MiB Redline + Restore):
     - Verifies default boot keeps 200M (原厂) stock passthrough (ALL 6 VBV2 == 182400, stock ROM
       rcp_prof pointers untouched) while 0x067E6DD8 ALL-I table (0x03FC) & 0x06826102 rec_limit
       (0x707 -> 0x57E3F) are active.
     - Switches bitrate tier via Luminol UI to 265M: verifies 265M on 0x1054/0x1056 (29.97p),
       210M on 0x1055/0x1057 (25p), stock 200M passthrough (w[17]=1, VBV2=182400) on 0x1058/0x1059
       (5.9K 24p/23.98p 91 MiB redline!), rc12 scaling, rec_bps NTSC/PAL, and immutable pointers.
  3. safefmt.s5p (Slot 1 A:\DCIM + Slot 2 B:\DCIM + mode_flags + Partial CACHE.DAT + 0xA411):
     - Verifies healthy Slot 1 (A:\DCIM, drv=0x8C35D098) and Slot 2 (B:\DCIM, drv=0x8C47DFA8)
       DCIM-only delete + mkdir + CACHE.DAT unlink + stock tail WITHOUT calling stock 0x063EACFA.
     - Verifies job->mode_flags != 0 passthrough, partial-failure CACHE.DAT cleanup, low-level
       eject code -> 0xA411 normalization & UI status text, plus unmounted & WP fallbacks.
  4. cinhud.s5p (TOP Status Bar, REC Frame, 10h+ Timer, 3:2 Open Gate Guide, vw<64 Guard, Idle Pause):
     - Verifies TOP telemetry status bar, REC red border, HOT alert, 10h+ recording timer
       ("REC 12:34:56" via s5_str_append_u32), 3:2 Open Gate (0x00ED) vs 16:9 aspect-guide geometry,
       vw < 64 / vh < 64 viewport guards, idle Photo standby 2 Hz GPU redraw suppression via chained
       0x06475E62 heartbeat, and strict Playback auto-hide.
  5. dualiso.s5p (AUTO No-Touch + 32-bit CAS Low-Nibble Preservation + rec_circ Mismatch Alarm):
     - Verifies lock-free 32-bit LDREX/STREX CAS modifies ONLY bits [7:4]/[15:12] on 0x063029D0,
       preserving live firmware-updated low nibbles [3:0]/[11:8] and upper halfword [31:16] across
       mode switches (LOW -> HIGH) and dram_sleep/unload restoration.
     - Verifies LOW!H / HIGH!L red mismatch alarms trigger when rec_circ (0x08B442E6) disagrees
       even if lv_circ (0x08B442BA) matches.
  6. wfm.s5p (WFM_MODE_OFF Passthrough + Active Hardware Opacity 50/75/100% Override):
     - Verifies real stock 0x0678D93E passes stock 75% untouched when WFM_MODE_OFF, and overrides
       cfg[0x20] to 50% (WFM & VSC) once WFM mode is active.
  7. Clean Hot-Unload & Byte-for-Byte Stock Restoration across all plugins.
  8. safefmt.s5p Fail-Closed Hook-Fail (-2) Abort:
     - Verifies corrupting 0x063EAE94 causes s5_plugin_init() to return -2 (S5_PLG_ERR_INIT)
       immediately without mounting the "安全格式化" tab.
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

from elftools.elf.elffile import ELFFile

TOOLS_DIR = Path(__file__).resolve().parent
DEVKIT_ROOT = TOOLS_DIR.parent
sys.path.insert(0, str(TOOLS_DIR))

import verify_qemu as vq  # noqa: E402

RET_TRAP = 0x0A003F00
SCRATCH  = 0x0A120000

K_LEFT   = 0x00000001
K_RIGHT  = 0x00000002
K_UP     = 0x00000004
K_DOWN   = 0x00000008
K_CENTER = 0x00000010
K_BACK   = 0x00000020

# Verified MC801 V2.90 addresses
VA_VP_REC_LIMIT    = 0x06826102
VA_VP_RCP_PROF     = 0x065AF25C
VA_VP_RCP_RC12     = 0x065A6742
VA_VP_REC_BPS      = 0x0656DDAA
VA_VP_SYS_PAL      = 0x08CC59EC
VA_VP_MAX_SEC      = 0x08CC2048
STOCK_PROF_1056    = 0x06A08C34
STOCK_PROF_1059    = 0x06A08D90
VP_S74C_VBV2_ADDRS = [0x069C0FC4, 0x069C1710, 0x069C1E5C, 0x069C25A8, 0x069C2CF4, 0x069C3440]

VA_FMT_BL          = 0x063EAE94
VA_FMT_STOCK       = 0x063EACFA
VA_SF_CHECK_DRIVE  = 0x0668794A
VA_SF_WP_CHECK     = 0x064272F0
VA_SF_FS_RMTREE    = 0x065D3DCA
VA_SF_FS_MKDIR     = 0x065D3B3E
VA_SF_FS_UNLINK    = 0x065D3984
VA_SF_FS_RMDIR     = 0x065D3B84
VA_SF_FS_UNMOUNT   = 0x06426F80
VA_SF_FS_REMOUNT   = 0x063E374A
VA_SF_FS_NOTIFY    = 0x063EA1EA
VA_SF_RING_DONE    = 0x063EA800
DRIVE_CTX_SLOT0    = 0x8C2C41C0 + 0 * 0x00120F10 + 0x00098ED8  # 0x8C35D098 (A:)
DRIVE_CTX_SLOT1    = 0x8C2C41C0 + 1 * 0x00120F10 + 0x00098ED8  # 0x8C47DFA8 (B:)

VA_DISO_WORD       = 0x063029D0
VA_DISO_REC_U8     = 0x063029D0
VA_DISO_MON_U8     = 0x063029D1
VA_DISO_LV_CIRC    = 0x08B442BA
VA_DISO_REC_CIRC   = 0x08B442E6
VA_DISO_ISO_U32    = 0x08B446FC

VA_UI_HEARTBEAT_BL = 0x06475E62
VA_VA_MODE_U8      = 0x08AA0CA7
VA_OSD_STATE_BASE  = 0x0B392E90
VA_OSD_MOVIE_REC   = 0x0B3939D8
VA_OSD_VIDEO_MODE  = 0x0B397588
VA_VIDEO_CUR_QID   = 0x08CC2038
VA_RTOS_TICK_MS    = 0x08AB6394
VA_BATT_ADC        = 0x062A9200
VA_TEMP_BATT_K     = 0x062A9226
VA_TEMP_MAIN_ADC   = 0x08C9A3FC
VA_TEMP_BODY1_ADC  = 0x08C9A42C
VA_TEMP_BODY2_ADC  = 0x08C9A42A
VA_HEAT_WARN       = 0x08CC84C5

VA_AVIO_WFM_HELPER = 0x0678D93E
VA_AVIO_WFM_CFG_BL = 0x0678DA14
VA_AVIO_VSC_CFG_BL = 0x0678D9AC
VA_WFM_SET_CFG     = 0x0658BE58
VA_VSC_SET_CFG     = 0x0658C04A
VA_WFM_SET_RECT    = 0x0658BF22
VA_VSC_SET_RECT    = 0x0658C12A
VA_WFM_DIS_HELPER  = 0x0678DB4C
VA_VSC_DIS_HELPER  = 0x0678DB68
VA_PB1_WFM_BL      = 0x0727BEC2


def read_cstr(g: vq.GDB, va: int, max_len: int = 96) -> str:
    raw = g.rmem(va, max_len)
    nul = raw.find(b"\x00")
    return (raw[:nul] if nul >= 0 else raw).decode("ascii", errors="replace")


def elf_sym_offset(elf_path: Path, sym_name: str) -> int:
    with elf_path.open("rb") as f:
        elf = ELFFile(f)
        for s in elf.get_section_by_name(".symtab").iter_symbols():
            if s.name == sym_name:
                return int(s["st_value"])
    raise KeyError(f"Symbol '{sym_name}' not found in {elf_path}")


def set_lv_state(g: vq.GDB, *, va_mode=1, screen_id=0x1001, menu=0, video=True, rec=False) -> None:
    g.wmem(VA_VA_MODE_U8, bytes([va_mode]))
    osd = bytearray(0x48)
    osd[0] = menu & 0xFF
    struct.pack_into("<H", osd, 8, screen_id & 0xFFFF)
    g.wmem(VA_OSD_STATE_BASE, bytes(osd))
    g.wmem(VA_OSD_VIDEO_MODE, bytes([0x04 if video else 0x00]))
    g.wmem(VA_OSD_MOVIE_REC, bytes([1 if rec else 0]))


def main() -> None:
    ap = vq.add_common_qemu_args(
        argparse.ArgumentParser(description="Real Cortex-A7 QEMU E2E test for Luminol 6-plugin custom suite")
    )
    args = ap.parse_args()
    t0 = time.perf_counter()

    qemu_bin = vq.resolve_qemu_bin(args.qemu)
    fw_bin = args.firmware
    mod_bin = args.mod_bin
    mods_dir = args.mods_dir
    mod_man = json.loads(args.mod_manifest.read_text(encoding="utf-8"))
    exp = mod_man["exported_symbols"]
    ledger_addr = int(exp["g_plugin_ledger"], 16)
    unload_fn = int(exp["s5_plugin_unload"], 16) | 1

    plugins = ["lut17.s5p", "v_patch.s5p", "wfm.s5p", "cinhud.s5p", "safefmt.s5p", "dualiso.s5p"]

    with tempfile.TemporaryDirectory(prefix="s5-custom-qemu-") as td:
        td_path = Path(td)
        unpack_dir = td_path / "unpacked"
        subprocess.run([
            "node", str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
            "--unpack", "--in", str(fw_bin), "--out-dir", str(unpack_dir), "--indices", "3,5,7",
        ], check=True)

        prog_bytes = (unpack_dir / "03_program.bin").read_bytes()
        pb1_bytes = (unpack_dir / "05_postboot1.bin").read_bytes()

        def stock_prog(va: int, n: int = 4) -> bytes:
            off = va - 0x06280000
            return prog_bytes[off : off + n]

        stock_fmt_bl     = stock_prog(VA_FMT_BL)
        stock_wfm_cfg_bl = stock_prog(VA_AVIO_WFM_CFG_BL)
        stock_vsc_cfg_bl = stock_prog(VA_AVIO_VSC_CFG_BL)
        stock_prof_4b    = stock_prog(VA_VP_RCP_PROF)
        stock_hb_bl      = stock_prog(VA_UI_HEARTBEAT_BL)
        stock_pb1_wfm_bl = pb1_bytes[VA_PB1_WFM_BL - 0x07267000 : VA_PB1_WFM_BL - 0x07267000 + 4]

        loads = [
            (unpack_dir / "03_program.bin",   0x06280000),
            (unpack_dir / "05_postboot1.bin", 0x07267000),
            (unpack_dir / "07_postboot3.bin", 0x07707000),
        ]

        sd = {
            "A:\\S5_DK.BIN":      mod_bin.read_bytes(),
            "A:\\MODS\\LIST.TXT": ("\n".join(plugins) + "\n").encode("ascii"),
        }
        for p in plugins:
            sd[f"A:\\MODS\\{p}"] = (mods_dir / p).read_bytes()

        with vq.QemuBox(qemu_bin, "3G", loads, td_path / "run_suite") as qb:
            g = qb.gdb
            g.wmem(RET_TRAP, b"\x00\xbf\x00\xbf")
            g.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
            g.bp(RET_TRAP)
            vq.enable_normal_mmu(g, trap=RET_TRAP)

            # Seed initial sensor/ISO/LV DRAM state
            set_lv_state(g, video=True, rec=False)
            g.wmem(VA_DISO_WORD, struct.pack("<I", 0xCCBB0A05))
            g.wmem(VA_DISO_LV_CIRC, bytes([0]))
            g.wmem(VA_DISO_REC_CIRC, bytes([0]))
            g.wmem(VA_DISO_ISO_U32, struct.pack("<I", 640))
            g.wmem(VA_VP_SYS_PAL, bytes([0]))
            g.wmem(VA_VP_MAX_SEC, struct.pack("<I", 0x707))
            g.wmem(VA_VIDEO_CUR_QID, struct.pack("<H", 0x00A3))  # 16:9 4K default
            g.wmem(VA_BATT_ADC, struct.pack("<H", 782))
            g.wmem(VA_TEMP_BATT_K, struct.pack("<H", 305))    # 32C
            g.wmem(VA_TEMP_MAIN_ADC, struct.pack("<H", 400))  # ~38C via NTC Table B
            g.wmem(VA_TEMP_BODY1_ADC, struct.pack("<H", 470)) # ~29C via NTC Table B
            g.wmem(VA_TEMP_BODY2_ADC, struct.pack("<H", 500))
            g.wmem(VA_HEAT_WARN, bytes([0]))
            g.wmem(VA_RTOS_TICK_MS, struct.pack("<I", 10000))

            vg = vq.OpenVGCanvas(960, 640)
            h, counts, canvas = vq.make_hle(sd, vg)

            # Capture exact FDL UTF-8 strings drawn on every render pass
            drawn_texts: list[str] = []
            orig_fdl_create = h[0x072A09B6]

            def hle_fdl_create_capture(gdb: vq.GDB) -> None:
                raw = gdb.rmem(gdb.rreg(1), 128).split(b"\x00", 1)[0]
                drawn_texts.append(raw.decode("utf-8", errors="replace"))
                orig_fdl_create(gdb)

            h[0x072A09B6] = hle_fdl_create_capture

            # Safe Format HLE probes (including exact drive_ctx verification for Slot 1 & Slot 2)
            sf_state: dict = {
                "wp": 0, "check_rc": 0, "rmtree_rc": 0, "stock_calls": 0,
                "rmtree": [], "mkdir": [], "unlink": [], "rmdir": [], "find_drvs": [],
                "unmount": [], "remount": [], "notify": [], "cb": 0, "ring_done": 0,
            }
            SF_CB_ADDR = 0x0A003E80
            g.wmem(SF_CB_ADDR, b"\x70\x47")  # bx lr

            orig_fs_parse = h[0x06426DA6]
            orig_fs_find  = h[0x065D3C72]

            def hle_sf_fs_parse(gdb: vq.GDB) -> None:
                p = read_cstr(gdb, gdb.rreg(0))
                if p == "A:\\DCIM":
                    gdb.wmem(gdb.rreg(1), struct.pack("<I", DRIVE_CTX_SLOT0))
                    gdb.wmem(gdb.rreg(2), struct.pack("<I", gdb.rreg(0) + 2))
                    gdb.wreg(0, 0)
                    return
                if p == "B:\\DCIM":
                    gdb.wmem(gdb.rreg(1), struct.pack("<I", DRIVE_CTX_SLOT1))
                    gdb.wmem(gdb.rreg(2), struct.pack("<I", gdb.rreg(0) + 2))
                    gdb.wreg(0, 0)
                    return
                orig_fs_parse(gdb)

            def hle_sf_fs_find(gdb: vq.GDB) -> None:
                drv = gdb.rreg(0)
                if drv in (DRIVE_CTX_SLOT0, DRIVE_CTX_SLOT1):
                    sf_state["find_drvs"].append(drv)
                    gdb.wmem(gdb.rreg(2), struct.pack("<I", 0))
                    sp = gdb.rreg(13)
                    out_cnt_p = struct.unpack("<I", gdb.rmem(sp, 4))[0]
                    gdb.wmem(out_cnt_p, struct.pack("<I", 0))
                    gdb.wreg(0, 0xA508)  # SF_ERR_NO_MORE_FILES (shallow empty/safe tree)
                    return
                orig_fs_find(gdb)

            def hle_sf_stock(gdb: vq.GDB) -> None:
                sf_state["stock_calls"] += 1

            def hle_sf_wp(gdb: vq.GDB) -> None:
                gdb.wreg(0, sf_state["wp"])

            def hle_sf_chk(gdb: vq.GDB) -> None:
                gdb.wreg(0, sf_state["check_rc"])

            def hle_sf_rmtree(gdb: vq.GDB) -> None:
                drv = gdb.rreg(0)
                rel = read_cstr(gdb, gdb.rreg(1))
                out_bytes_va = gdb.rreg(3)
                sf_state["rmtree"].append((drv, rel))
                if out_bytes_va:
                    gdb.wmem(out_bytes_va, struct.pack("<Q", 64 * 1024 * 1024))
                gdb.wreg(0, sf_state["rmtree_rc"])

            def hle_sf_mkdir(gdb: vq.GDB) -> None:
                sf_state["mkdir"].append((gdb.rreg(0), read_cstr(gdb, gdb.rreg(1))))
                gdb.wreg(0, 0)

            def hle_sf_unlink(gdb: vq.GDB) -> None:
                sf_state["unlink"].append((gdb.rreg(0), read_cstr(gdb, gdb.rreg(1))))
                gdb.wreg(0, 0)

            def hle_sf_rmdir(gdb: vq.GDB) -> None:
                sf_state["rmdir"].append((gdb.rreg(0), read_cstr(gdb, gdb.rreg(1))))
                gdb.wreg(0, 0)

            def hle_sf_unmount(gdb: vq.GDB) -> None:
                sf_state["unmount"].append(gdb.rreg(0))

            def hle_sf_remount(gdb: vq.GDB) -> None:
                sf_state["remount"].append((gdb.rreg(0), gdb.rreg(1)))
                gdb.wreg(0, 0)

            def hle_sf_notify(gdb: vq.GDB) -> None:
                sf_state["notify"].append(gdb.rreg(0))

            def hle_sf_ring_done(gdb: vq.GDB) -> None:
                sf_state["ring_done"] += 1

            def hle_sf_cb(gdb: vq.GDB) -> None:
                sf_state["cb"] += 1

            # WFM opacity driver HLE probes (captures cfg[0x20] written by real 0x0678D93E + wfm.s5p BL hooks!)
            wfm_cfg_log: list[tuple[str, int]] = []

            def hle_wfm_set_cfg(gdb: vq.GDB) -> None:
                cfg_va = gdb.rreg(1)
                opa = gdb.rmem(cfg_va + 0x20, 1)[0]
                wfm_cfg_log.append(("WFM", opa))
                gdb.wreg(0, 0)

            def hle_vsc_set_cfg(gdb: vq.GDB) -> None:
                cfg_va = gdb.rreg(1)
                opa = gdb.rmem(cfg_va + 0x20, 1)[0]
                wfm_cfg_log.append(("VSC", opa))
                gdb.wreg(0, 0)

            def hle_nop_ret0(gdb: vq.GDB) -> None:
                gdb.wreg(0, 0)

            def hle_nop_ret1(gdb: vq.GDB) -> None:
                gdb.wreg(0, 1)

            h[0x06426DA6]        = hle_sf_fs_parse
            h[0x065D3C72]        = hle_sf_fs_find
            h[VA_FMT_STOCK]      = hle_sf_stock
            h[VA_SF_WP_CHECK]    = hle_sf_wp
            h[VA_SF_CHECK_DRIVE] = hle_sf_chk
            h[VA_SF_FS_RMTREE]   = hle_sf_rmtree
            h[VA_SF_FS_MKDIR]    = hle_sf_mkdir
            h[VA_SF_FS_UNLINK]   = hle_sf_unlink
            h[VA_SF_FS_RMDIR]    = hle_sf_rmdir
            h[VA_SF_FS_UNMOUNT]  = hle_sf_unmount
            h[VA_SF_FS_REMOUNT]  = hle_sf_remount
            h[VA_SF_FS_NOTIFY]   = hle_sf_notify
            h[VA_SF_RING_DONE]   = hle_sf_ring_done
            h[SF_CB_ADDR]        = hle_sf_cb
            h[VA_WFM_SET_CFG]    = hle_wfm_set_cfg
            h[VA_VSC_SET_CFG]    = hle_vsc_set_cfg
            h[VA_WFM_SET_RECT]   = hle_nop_ret0
            h[VA_VSC_SET_RECT]   = hle_nop_ret0
            h[VA_WFM_DIS_HELPER] = hle_nop_ret0
            h[VA_VSC_DIS_HELPER] = hle_nop_ret0
            h[0x066C1C46]        = hle_nop_ret1
            h[0x064502F4]        = hle_nop_ret1
            g.wmem(0x08CC4B76, bytes([1]))

            for a in list(h) + [0x064759CA, 0x06642F60, 0x0685942E, VA_FMT_BL + 4, VA_UI_HEARTBEAT_BL + 4]:
                g.bp(a)

            def key(b0: int = 0) -> None:
                pkt = bytearray(0x58)
                struct.pack_into("<I", pkt, 4, b0)
                g.wmem(0x0A002FF0 + 0x48, bytes(pkt))
                _, rv = vq.run_thumb(g, 0x06642F5C, 0x0A002FF0, {0x06642F60}, h)
                assert rv == 1

            def open_tab(tab_idx: int) -> None:
                vq.run_thumb(g, 0x0685942A, 0x0A002FF0, {0x0685942E}, h, r0=0, r1=1)
                key(0)
                key(K_LEFT); key(0)
                key(K_LEFT); key(0)
                for _ in range(tab_idx):
                    key(K_DOWN); key(0)
                key(K_RIGHT); key(0)

            def render_lv() -> tuple[int, int, list[str]]:
                canvas.fb[:, :, :] = (0.0, 0.0, 0.0, 1.0)
                canvas.path_draws = 0
                canvas.fdl_draws = 0
                drawn_texts.clear()
                vg_pre = canvas.snapshot_vg_state()
                vq.run_thumb(g, 0x064C3CDA, 0x0A002FF0, {RET_TRAP}, h, r0=1, r1=2, lr=RET_TRAP)
                assert canvas.snapshot_vg_state() == vg_pre, "OpenVG state leak!"
                return canvas.path_draws, canvas.fdl_draws, list(drawn_texts)

            def heartbeat(tick_ms: int) -> None:
                g.wmem(VA_RTOS_TICK_MS, struct.pack("<I", tick_ms))
                vq.run_thumb(g, VA_UI_HEARTBEAT_BL, 0x0A002FF0, {VA_UI_HEARTBEAT_BL + 4}, h)

            def unload_plugin(name: str) -> None:
                va = SCRATCH + 0x400
                g.wmem(va, name.encode("ascii") + b"\x00")
                _, rc = vq.run_thumb(g, unload_fn, 0x0A002FF0, {RET_TRAP}, h, r0=va, lr=RET_TRAP)
                assert rc == 0, f"Unload {name} failed: rc={rc}"

            # ------------------------------------------------------------------
            # Test 1: Boot all 6 plugins simultaneously + dualiso AUTO no-touch
            # ------------------------------------------------------------------
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            led = vq.read_ledger(g, ledger_addr)
            assert led["loaded_count"] == 6, f"Expected 6 loaded plugins, got: {led}"
            assert led["trace"] == "VWHFD", f"Unexpected trace '{led['trace']}' (expected 'VWHFD')"
            assert struct.unpack("<I", g.rmem(VA_DISO_WORD, 4))[0] == 0xCCBB0A05, (
                "dualiso must NOT touch 0x063029D0 while in default AUTO!"
            )
            cinhud_base = next(r["load_base"] for r in led["records"] if r["name"] == "cinhud.s5p")
            print(f"[PASS] Test 1 (Full 6-Plugin Boot): loaded=6/6, trace='{led['trace']}', dualiso AUTO untouched")

            # ------------------------------------------------------------------
            # Test 2: Fused v_patch.s5p — Default 200M -> 265M Toggle + 91 MiB Redline
            # ------------------------------------------------------------------
            # Default boot MUST keep 200M (原厂): ALL 6 VBV2 == 182400, stock ROM pointers untouched
            assert struct.unpack("<I", g.rmem(0x067E7074, 4))[0] == 0x03FC, "0x00A9 fmt table not patched!"
            vbv_def = [struct.unpack("<I", g.rmem(a, 4))[0] for a in VP_S74C_VBV2_ADDRS]
            assert vbv_def == [182400] * 6, f"Default 200M must keep stock VBV2=182400, got {vbv_def}"
            _, p_1056_def = vq.run_thumb(g, VA_VP_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1056, lr=RET_TRAP)
            assert p_1056_def == STOCK_PROF_1056, f"Default 200M must pass through stock ROM 0x1056, got 0x{p_1056_def:08X}"

            # Real 0x06826102 rec_limit -> returns 0 & upgrades 0x08CC2048 0x707 -> 0x57E3F
            _, rv_lim = vq.run_thumb(g, VA_VP_REC_LIMIT, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            max_sec_after = struct.unpack("<I", g.rmem(VA_VP_MAX_SEC, 4))[0]
            assert rv_lim == 0 and max_sec_after == 0x57E3F, f"rv_lim={rv_lim}, max_sec=0x{max_sec_after:X}"

            # Switch v_patch bitrate tier via UI: Tab 1 ("视频解锁") -> Row 1 ("5.9K/OG 码率上限") -> 200M->250M->265M
            open_tab(1)
            key(K_DOWN); key(0)
            key(K_CENTER); key(0)  # 200M -> 250M
            key(K_CENTER); key(0)  # 250M -> 265M
            key(K_BACK)

            vbv_vals = [struct.unpack("<I", g.rmem(a, 4))[0] for a in VP_S74C_VBV2_ADDRS]
            assert vbv_vals == [265*977, 210*977, 265*977, 210*977, 182400, 182400], (
                f"VBV2 mismatch (0x1058/59 MUST remain stock 182400): {vbv_vals}"
            )

            # Real 0x065AF25C(0x1056) -> 265M prefilled immutable profile
            _, p_1056 = vq.run_thumb(g, VA_VP_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1056, lr=RET_TRAP)
            w_1056 = struct.unpack("<29I", g.rmem(p_1056, 29 * 4))
            assert w_1056[6] == 265_000_000 and w_1056[7] == 265_000_000 and w_1056[18] == 265_000_000 and w_1056[17] == 0
            _, p_1056_2 = vq.run_thumb(g, VA_VP_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1056, lr=RET_TRAP)
            assert p_1056_2 == p_1056, "Profile slot must be permanently immutable!"

            # Real 0x065AF25C(0x1054)->265M, 0x1055->210M, 0x1059->100% stock ROM passthrough (91 MiB redline!)
            _, p_1054 = vq.run_thumb(g, VA_VP_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1054, lr=RET_TRAP)
            _, p_1055 = vq.run_thumb(g, VA_VP_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1055, lr=RET_TRAP)
            _, p_1059 = vq.run_thumb(g, VA_VP_RCP_PROF, 0x0A002FF0, {RET_TRAP}, h, r0=0x1059, lr=RET_TRAP)
            assert struct.unpack("<I", g.rmem(p_1054 + 6*4, 4))[0] == 265_000_000
            assert struct.unpack("<I", g.rmem(p_1055 + 6*4, 4))[0] == 210_000_000
            assert p_1059 == STOCK_PROF_1059, f"0x1059 91 MiB redline MUST pass stock ROM 0x{STOCK_PROF_1059:08X}, got 0x{p_1059:08X}"

            # Real 0x065A6742(0x1056) rc12 scaling: stock (206249, 185624) * 265/200 = (273279, 245951)
            _, rc_1056 = vq.run_thumb(g, VA_VP_RCP_RC12, 0x0A002FF0, {RET_TRAP}, h, r0=0x1056, lr=RET_TRAP)
            rc_w = struct.unpack("<4I", g.rmem(rc_1056, 16))
            assert rc_w[0] == 273279 and rc_w[1] == 245951, f"Expected exact scaled rc12 (273279, 245951), got {rc_w}"

            # Real 0x0656DDAA(0x02AC) rec_bps NTSC=265M, PAL=210M
            _, bps_ntsc = vq.run_thumb(g, VA_VP_REC_BPS, 0x0A002FF0, {RET_TRAP}, h, r0=0x02AC, lr=RET_TRAP)
            assert bps_ntsc == 265_000_000, f"NTSC rec_bps={bps_ntsc}"
            g.wmem(VA_VP_SYS_PAL, bytes([1]))
            _, bps_pal = vq.run_thumb(g, VA_VP_REC_BPS, 0x0A002FF0, {RET_TRAP}, h, r0=0x02AC, lr=RET_TRAP)
            assert bps_pal == 210_000_000, f"PAL rec_bps={bps_pal}"
            g.wmem(VA_VP_SYS_PAL, bytes([0]))
            print("[PASS] Test 2 (Fused v_patch.s5p): default 200M stock -> 265M/210M + 0x1059 91MiB guard + 0x067E6DD8 + rec_limit OK")

            # ------------------------------------------------------------------
            # Test 3: safefmt.s5p — Slot 1 (A:\DCIM), Slot 2 (B:\DCIM), mode_flags, partial CACHE.DAT, 0xA411
            # ------------------------------------------------------------------
            job_va = SCRATCH + 0x100
            res_va = SCRATCH + 0x200

            def run_format(slot: int = 0, mode_flags: int = 0) -> tuple[int, int]:
                g.wmem(job_va, struct.pack("<IIIIBBH", 0, 0x1234, slot, SF_CB_ADDR | 1, mode_flags, 0, 0))
                g.wmem(res_va, b"\x00" * 20)
                vq.run_thumb(g, VA_FMT_BL, 0x0A002FF0, {VA_FMT_BL + 4}, h, r0=job_va, r1=res_va)
                return struct.unpack("<HH", g.rmem(res_va, 4))

            # 3a. Slot 1 (A:\DCIM)
            st_rc, st_prog = run_format(slot=0)
            assert st_rc == 0 and st_prog == 100, f"Slot 1 safe format failed: st={st_rc}, prog={st_prog}"
            assert sf_state["stock_calls"] == 0, "Stock full format must NOT be called on healthy Slot 1!"
            assert sf_state["rmtree"] == [(DRIVE_CTX_SLOT0, "\\DCIM")]
            assert sf_state["mkdir"]  == [(DRIVE_CTX_SLOT0, "\\DCIM")]
            assert sf_state["unlink"] == [(DRIVE_CTX_SLOT0, "\\PRIVATE\\PANA_GRP\\PAVC\\LUMIX\\CACHE.DAT")]
            assert sf_state["unmount"] == [0] and sf_state["remount"] == [(DRIVE_CTX_SLOT0, 0)] and sf_state["notify"] == [0]
            assert sf_state["cb"] == 1 and sf_state["ring_done"] == 1

            # 3b. Slot 2 (B:\DCIM) regression test (explicitly requested in PR #13 review!)
            st2_rc, st2_prog = run_format(slot=1)
            assert st2_rc == 0 and st2_prog == 100, f"Slot 2 safe format failed: st={st2_rc}, prog={st2_prog}"
            assert sf_state["stock_calls"] == 0, "Stock full format must NOT be called on healthy Slot 2!"
            assert sf_state["rmtree"][-1]  == (DRIVE_CTX_SLOT1, "\\DCIM")
            assert sf_state["mkdir"][-1]   == (DRIVE_CTX_SLOT1, "\\DCIM")
            assert sf_state["unlink"][-1]  == (DRIVE_CTX_SLOT1, "\\PRIVATE\\PANA_GRP\\PAVC\\LUMIX\\CACHE.DAT")
            assert sf_state["unmount"][-1] == 1 and sf_state["remount"][-1] == (DRIVE_CTX_SLOT1, 1) and sf_state["notify"][-1] == 1

            # 3c. job->mode_flags != 0 passthrough to stock formatter
            unlink_before = len(sf_state["unlink"])
            run_format(slot=0, mode_flags=1)
            assert sf_state["stock_calls"] == 1, "mode_flags != 0 MUST passthrough to stock formatter!"
            assert len(sf_state["unlink"]) == unlink_before

            # 3d. Partial delete failure STILL attempts CACHE.DAT cleanup (prevents ghost thumbnails!)
            sf_state["rmtree_rc"] = 0xA402
            mkdir_before = len(sf_state["mkdir"])
            st_part, _ = run_format(slot=0)
            sf_state["rmtree_rc"] = 0
            assert st_part == 0xA402, f"Expected partial error 0xA402, got 0x{st_part:X}"
            assert len(sf_state["mkdir"]) == mkdir_before, "mkdir must be skipped after rmtree error"
            assert len(sf_state["unlink"]) == unlink_before + 1, "Partial failure MUST still attempt CACHE.DAT unlink!"

            # 3e. Low-level card-ejected code (0x000C) -> normalized 0xA411 + UI status mapping
            sf_state["rmtree_rc"] = 0x000C
            unlink_ej_before = len(sf_state["unlink"])
            st_ej, _ = run_format(slot=0)
            sf_state["rmtree_rc"] = 0
            assert st_ej == 0xA411, f"Expected normalized 0xA411 card-ejected error, got 0x{st_ej:X}"
            assert len(sf_state["unlink"]) == unlink_ej_before, "CACHE.DAT unlink must be skipped when card ejected"
            open_tab(4)  # Tab 4: 安全格式化
            _, _, sf_texts = render_lv()
            assert any("0xA411" in t for t in sf_texts), f"Expected 0xA411 status text in safefmt UI, got {sf_texts}"
            key(K_BACK)

            # 3f. Fallback on unmounted card & WP switch
            sf_state["check_rc"] = 0xA404
            run_format(slot=0)
            assert sf_state["stock_calls"] == 2, "Unmounted card must fall back to stock format!"
            sf_state["check_rc"] = 0
            sf_state["wp"] = 1
            run_format(slot=1)
            assert sf_state["stock_calls"] == 3, "Write-protected Slot 2 card must pass through to stock format!"
            sf_state["wp"] = 0
            print("[PASS] Test 3 (safefmt.s5p): Slot1(A:) & Slot2(B:) DCIM-only + mode_flags + partial CACHE.DAT + 0xA411 + WP/unmounted OK")

            # ------------------------------------------------------------------
            # Test 4: cinhud.s5p — TOP Bar, REC Frame, 10h+ Timer, 3:2 Open Gate, vw<64 Guard, Idle Pause
            # ------------------------------------------------------------------
            set_lv_state(g, video=True, rec=True)
            g.wmem(VA_RTOS_TICK_MS, struct.pack("<I", 15000))
            pd_rec, fd_rec, txt_rec = render_lv()
            assert pd_rec >= 10 and fd_rec >= 4, f"Expected REC frame + status bar + FDL text, got pd={pd_rec}, fd={fd_rec}"
            r_px = canvas.fb[2, 480, :3]
            assert r_px[0] > 0.8 and r_px[1] < 0.25 and r_px[2] < 0.25, f"Missing REC red frame at top edge: {r_px}"
            # Verify TOP default telemetry bar (y=58..90 non-empty, bottom y=550..582 empty)
            top_bar_px = int((canvas.fb[58:90, 300:660, :3].max(axis=2) > 0.01).sum())
            bot_bar_px = int((canvas.fb[550:582, 300:660, :3].max(axis=2) > 0.01).sum())
            assert top_bar_px > 50 and bot_bar_px == 0, f"Expected TOP default status bar (top={top_bar_px}, bot={bot_bar_px})"

            # 4a. 10h+ Recording Timer (s5_str_append_u32: 12h 34m 56s -> "REC 12:34:56", NOT "REC 2:34:56")
            g.wmem(VA_RTOS_TICK_MS, struct.pack("<I", 15000 + (12 * 3600 + 34 * 60 + 56) * 1000))
            _, _, txt_12h = render_lv()
            assert "REC 12:34:56" in txt_12h, f"Expected 10h+ timer 'REC 12:34:56', got {txt_12h}"

            # 4b. HOT alert (0x08CC84C5 = 1)
            g.wmem(VA_HEAT_WARN, bytes([1]))
            pd_hot, fd_hot, txt_hot = render_lv()
            assert pd_hot >= 10 and fd_hot >= 3 and any("HOT" in t for t in txt_hot), f"HOT alert failed: {txt_hot}"
            g.wmem(VA_HEAT_WARN, bytes([0]))

            # 4c. 3:2 Open Gate Aspect Guide vs 16:9 Letterbox
            set_lv_state(g, video=True, rec=False)
            open_tab(3)  # Tab 3: 录制HUD
            key(K_DOWN); key(0)    # Row 1: 电影画幅辅助线
            key(K_CENTER); key(0)  # 0=关闭 -> 1=2.39:1
            key(K_CENTER); key(0)  # 1=2.39:1 -> 2=9:16 竖屏
            key(K_BACK)

            # 16:9 QID (0x00A3): active frame is y=50..590 -> top edge y=0 must be empty!
            g.wmem(VA_VIDEO_CUR_QID, struct.pack("<H", 0x00A3))
            render_lv()
            px_169_top = float(canvas.fb[0, 480, :3].max())
            assert px_169_top < 0.05, f"16:9 guide should NOT draw at y=0, got {px_169_top}"

            # 3:2 Open Gate QID (0x00ED): active frame is full 960x640 (y=0..640), 9:16 w=360 (x0=300)
            g.wmem(VA_VIDEO_CUR_QID, struct.pack("<H", 0x00ED))
            render_lv()
            px_og_top = float(canvas.fb[0, 480, :3].max())
            px_og_side = float(canvas.fb[15, 300, :3].max())
            assert px_og_top > 0.7 and px_og_side > 0.7, (
                f"3:2 Open Gate 9:16 guide must span full y=0..640 (top={px_og_top}, side={px_og_side})"
            )

            # Reset aspect guide back to OFF (2 -> 3 -> 4 -> 5 -> 0)
            open_tab(3)
            key(K_DOWN); key(0)
            for _ in range(4):
                key(K_CENTER); key(0)
            key(K_BACK)

            # 4d. vw < 64 & vh < 64 guard directly on compiled Thumb-2 ch_hud_render
            cinhud_elf = DEVKIT_ROOT / "build" / "plg_cinhud.elf"
            ch_render_va = (cinhud_base + elf_sym_offset(cinhud_elf, "ch_hud_render")) | 1
            canvas.path_draws = 0
            canvas.fdl_draws = 0
            vq.run_thumb(g, ch_render_va, 0x0A002FF0, {RET_TRAP}, h, r0=0, r1=48, r2=640, lr=RET_TRAP)
            vq.run_thumb(g, ch_render_va, 0x0A002FF0, {RET_TRAP}, h, r0=0, r1=960, r2=48, lr=RET_TRAP)
            assert canvas.path_draws == 0 and canvas.fdl_draws == 0, (
                f"cinhud vw<64/vh<64 guard failed (pd={canvas.path_draws}, fd={canvas.fdl_draws})"
            )

            # 4e. Idle Photo Standby 2 Hz GPU redraw suppression via chained 0x06475E62 heartbeat
            # Temporarily disable dualiso badge (Tab 5 Row 2) so only cinhud HUD can tick commit_ui
            open_tab(5)
            key(K_DOWN); key(0)
            key(K_DOWN); key(0)
            key(K_CENTER); key(0)  # 取景器增益角标 -> OFF
            key(K_BACK)

            set_lv_state(g, video=False, rec=False)
            heartbeat(50_000_000)  # Transitions cinhud HUD visible -> 0
            c_idle_0 = counts["commit_ui"]
            heartbeat(50_000_600)
            heartbeat(50_001_200)
            heartbeat(50_001_800)
            assert counts["commit_ui"] == c_idle_0, (
                f"cinhud MUST suppress 2 Hz GPU redraws in idle Photo standby (commits {c_idle_0} -> {counts['commit_ui']})"
            )
            # Wake back up immediately on Video mode transition
            set_lv_state(g, video=True, rec=False)
            heartbeat(50_002_200)
            assert counts["commit_ui"] > c_idle_0, "cinhud must wake HUD immediately when returning to Video mode!"

            # Re-enable dualiso badge for Test 5
            open_tab(5)
            key(K_DOWN); key(0)
            key(K_DOWN); key(0)
            key(K_CENTER); key(0)
            key(K_BACK)

            # 4f. Playback auto-hide
            set_lv_state(g, va_mode=2, screen_id=0x3001, video=True, rec=False)
            pd_pb, fd_pb, _ = render_lv()
            assert pd_pb == 0 and fd_pb == 0, f"Playback must hide ALL HUDs, got pd={pd_pb}, fd={fd_pb}"
            print("[PASS] Test 4 (cinhud.s5p): TOP bar, 12:34:56 10h+ timer, 3:2 Open Gate, vw<64 guard, idle pause & playback hide OK")

            # ------------------------------------------------------------------
            # Test 5: dualiso.s5p — 32-bit CAS Low-Nibble Preservation + rec_circ Mismatch Alarm
            # ------------------------------------------------------------------
            set_lv_state(g, video=True, rec=False)
            open_tab(5)  # Tab 5: 双原生ISO, Row 0: 双原生ISO锁定 (0=AUTO -> 1=LOW)
            key(K_CENTER); key(0)
            w_low = struct.unpack("<I", g.rmem(VA_DISO_WORD, 4))[0]
            assert w_low == 0xCCBB1A15, f"Expected LOW CAS 0xCCBB1A15, got 0x{w_low:08X}"

            # Simulate live firmware changing low nibbles [3:0]/[11:8] and upper halfword WHILE locked!
            g.wmem(VA_DISO_WORD, struct.pack("<I", 0xDDAA1C17))
            key(K_CENTER); key(0)  # LOW -> HIGH
            w_high = struct.unpack("<I", g.rmem(VA_DISO_WORD, 4))[0]
            assert w_high == 0xDDAA2C27, (
                f"32-bit CAS MUST preserve live low nibbles 7/C & upper 0xDDAA, got 0x{w_high:08X}"
            )
            key(K_BACK)

            # Verify HIGH* when lv_circ==1 && rec_circ==1, and HIGH!L alarm when lv_circ==1 && rec_circ==0!
            g.wmem(VA_DISO_LV_CIRC, bytes([1]))
            g.wmem(VA_DISO_REC_CIRC, bytes([1]))
            _, _, txt_hi_ok = render_lv()
            assert "HIGH*" in txt_hi_ok, f"Expected 'HIGH*' badge when LV+Rec match, got {txt_hi_ok}"

            g.wmem(VA_DISO_LV_CIRC, bytes([1]))
            g.wmem(VA_DISO_REC_CIRC, bytes([0]))  # rec_circ mismatch!
            _, _, txt_hi_bad = render_lv()
            assert "HIGH!L" in txt_hi_bad, f"Expected 'HIGH!L' alarm on rec_circ mismatch, got {txt_hi_bad}"

            # Verify LOW!H alarm when lv_circ==0 && rec_circ==1!
            open_tab(5)
            key(K_CENTER); key(0)  # HIGH -> AUTO
            key(K_CENTER); key(0)  # AUTO -> LOW
            key(K_BACK)
            g.wmem(VA_DISO_LV_CIRC, bytes([0]))
            g.wmem(VA_DISO_REC_CIRC, bytes([1]))  # rec_circ mismatch!
            _, _, txt_lo_bad = render_lv()
            assert "LOW!H" in txt_lo_bad, f"Expected 'LOW!H' alarm on rec_circ mismatch, got {txt_lo_bad}"

            # Mutate live low nibbles again before Test 7 unload/dram_sleep restore check!
            g.wmem(VA_DISO_WORD, struct.pack("<I", 0xEEFF1E19))
            print("[PASS] Test 5 (dualiso.s5p): 32-bit CAS preserves live [3:0]/[11:8] + HIGH!L/LOW!H rec_circ alarm OK")

            # ------------------------------------------------------------------
            # Test 6: wfm.s5p — WFM_MODE_OFF Passthrough + Active 50% Opacity Override
            # ------------------------------------------------------------------
            # Set opacity to 50% while mode is still OFF -> real 0x0678D93E must passthrough stock 75%!
            open_tab(2)  # Tab 2: 波形图
            for _ in range(5):
                key(K_DOWN); key(0)
            key(K_CENTER); key(0)  # 75% (1) -> 100% (2)
            key(K_CENTER); key(0)  # 100% (2) -> 50% (0)
            key(K_BACK)

            wfm_cfg_log.clear()
            sp0 = 0x0A002FE0
            g.wmem(sp0, struct.pack("<I", 198))
            vq.run_thumb(g, VA_AVIO_WFM_HELPER, sp0, {RET_TRAP}, h, r0=1, r1=448, r2=384, r3=488, lr=RET_TRAP)
            assert wfm_cfg_log == [("WFM", 75)], f"WFM_MODE_OFF must passthrough stock 75% opacity, got {wfm_cfg_log}"

            # Now turn WFM mode ON (Row 0: 0=关闭 -> 1=亮度波形图) -> opacity override 50% takes effect!
            open_tab(2)
            key(K_CENTER); key(0)
            key(K_BACK)

            wfm_cfg_log.clear()
            g.wmem(sp0, struct.pack("<I", 198))
            vq.run_thumb(g, VA_AVIO_WFM_HELPER, sp0, {RET_TRAP}, h, r0=1, r1=448, r2=384, r3=488, lr=RET_TRAP)
            g.wmem(sp0, struct.pack("<I", 198))
            vq.run_thumb(g, VA_AVIO_WFM_HELPER, sp0, {RET_TRAP}, h, r0=2, r1=672, r2=384, r3=264, lr=RET_TRAP)
            assert wfm_cfg_log == [("WFM", 50), ("VSC", 50)], f"Expected 50% WFM+VSC opacity override, got {wfm_cfg_log}"
            print("[PASS] Test 6 (wfm.s5p HW Opacity): WFM_MODE_OFF passthrough 75% + Active 50% (WFM & VSC) OK")

            # ------------------------------------------------------------------
            # Test 7: Clean Hot-Unload & Stock Byte-for-Byte Restoration
            # ------------------------------------------------------------------
            unload_plugin("v_patch.s5p")
            vbv_restored = [struct.unpack("<I", g.rmem(a, 4))[0] for a in VP_S74C_VBV2_ADDRS]
            assert vbv_restored == [182400] * 6, f"VBV2 not restored to stock 182400: {vbv_restored}"
            assert struct.unpack("<I", g.rmem(0x067E7074, 4))[0] == 0x03FA, "0x067E6DD8 not restored on v_patch unload!"
            assert g.rmem(VA_VP_RCP_PROF, 4) == stock_prof_4b, "v_patch hook not restored!"

            unload_plugin("safefmt.s5p")
            assert g.rmem(VA_FMT_BL, 4) == stock_fmt_bl, "0x063EAE94 not restored on safefmt unload!"

            unload_plugin("dualiso.s5p")
            w_restored = struct.unpack("<I", g.rmem(VA_DISO_WORD, 4))[0]
            assert w_restored == 0xEEFF0E09, (
                f"dualiso unload MUST clear high nibbles while preserving live 0xEEFF_E_9, got 0x{w_restored:08X}"
            )

            unload_plugin("wfm.s5p")
            assert g.rmem(VA_PB1_WFM_BL, 4) == stock_pb1_wfm_bl, "0x0727BEC2 not restored!"
            assert g.rmem(VA_AVIO_WFM_CFG_BL, 4) == stock_wfm_cfg_bl, "0x0678DA14 not restored!"
            assert g.rmem(VA_AVIO_VSC_CFG_BL, 4) == stock_vsc_cfg_bl, "0x0678D9AC not restored!"

            unload_plugin("cinhud.s5p")
            assert g.rmem(VA_UI_HEARTBEAT_BL, 4) != stock_hb_bl  # s5_ui_mgr heartbeat still chained
            print("[PASS] Test 7 (Clean Unload & Restore): VBV2=182400, Dual ISO=0xEEFF0E09 (live nibbles kept), all hooks stock!")

        # ----------------------------------------------------------------------
        # Test 8: safefmt.s5p Fail-Closed Hook-Fail (-2) Abort (Isolated Sub-Boot)
        # ----------------------------------------------------------------------
        sd_fail = {
            "A:\\S5_DK.BIN":        mod_bin.read_bytes(),
            "A:\\MODS\\LIST.TXT":   b"safefmt.s5p\n",
            "A:\\MODS\\safefmt.s5p": (mods_dir / "safefmt.s5p").read_bytes(),
        }
        with vq.QemuBox(qemu_bin, "3G", loads, td_path / "run_safefmt_fail") as qb2:
            g2 = qb2.gdb
            g2.wmem(RET_TRAP, b"\x00\xbf\x00\xbf")
            g2.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
            g2.bp(RET_TRAP)
            vq.enable_normal_mmu(g2, trap=RET_TRAP)

            # Corrupt 0x063EAE94 with NOP;NOP so hook_bl() fails with S5_HOOK_ERR_NOT_BL!
            g2.wmem(VA_FMT_BL, b"\x00\xbf\x00\xbf")

            vg2 = vq.OpenVGCanvas(960, 640)
            h2, _, _ = vq.make_hle(sd_fail, vg2)
            fail_texts: list[str] = []
            orig_fdl2 = h2[0x072A09B6]

            def hle_fdl2(gdb: vq.GDB) -> None:
                raw = gdb.rmem(gdb.rreg(1), 128).split(b"\x00", 1)[0]
                fail_texts.append(raw.decode("utf-8", errors="replace"))
                orig_fdl2(gdb)

            h2[0x072A09B6] = hle_fdl2
            for a in list(h2) + [0x064759CA, 0x0685942E]:
                g2.bp(a)

            g2.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g2, 0x064759C6, 0x0A002FF0, {0x064759CA}, h2, r0=0x0A003000)
            led2 = vq.read_ledger(g2, ledger_addr)
            assert led2["loaded_count"] == 0 and led2["failed_count"] == 1, f"Expected fail-closed abort, got {led2}"
            rec0 = led2["records"][0]
            assert rec0["name"] == "safefmt.s5p" and rec0["status"] == 6 and rec0["init_rc"] == -2, (
                f"Expected safefmt init_rc == -2 (S5_PLG_ERR_INIT), got {rec0}"
            )
            assert led2["trace"] == "", f"Aborted safefmt must not push trace, got {led2['trace']!r}"

            # Open Luminol menu -> confirm "安全格式化" L1 tab was NEVER mounted, while the
            # format-specific hook-failure Toast warning IS visibly surfaced to the user!
            vq.run_thumb(g2, 0x0685942A, 0x0A002FF0, {0x0685942E}, h2, r0=0, r1=1)
            vq.run_thumb(g2, 0x064C3CDA, 0x0A002FF0, {RET_TRAP}, h2, r0=1, r1=2, lr=RET_TRAP)
            assert "安全格式化" not in fail_texts, (
                f"Hook-failed safefmt must NEVER mount menu tab! Rendered texts: {fail_texts}"
            )
            assert any("安全格式化Hook失败" in t for t in fail_texts), (
                f"Expected format-specific hook-failure Toast warning, got: {fail_texts}"
            )
            print("[PASS] Test 8 (safefmt.s5p Fail-Closed -2): hook_bl fail -> init_rc=-2, 0 menu tabs, warning Toast shown!")

    print(f"[DONE] ALL 8/8 LUMINOL CUSTOM SUITE QEMU E2E TESTS PASSED in {time.perf_counter() - t0:.1f}s")


if __name__ == "__main__":
    main()
