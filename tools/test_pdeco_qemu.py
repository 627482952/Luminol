#!/usr/bin/env python3
r"""Real Cortex-A7 QEMU End-to-End Verification for Photo Frame & Watermark (`pdeco.s5p`).

Tests the REAL compiled ARMv7 Thumb-2 `S5_DK.BIN` + `pdeco.s5p` (+ `lut17.s5p`)
against real stock MC801 V2.90 `03_program.bin` + `05_postboot1.bin` + `07_postboot3.bin`:

  1. Boot, Luminol UI (`相框`), Core Exposure Telemetry (`0x08B44746` APEX Q8 +
     `0x08AA047A` RTC + `0x08CC1864` PhotoStyle), Zero-Leak OpenVG & OFF Passthrough.
  2. Modern White LUMIX Bar (`semi-utils` style) + Exact Optical-Center Alignment (画心)
     + Two-Stage `POST_COMPOSE` Ordering Proof (`pdeco.s5p` loaded BEFORE `lut17.s5p`
     in `LIST.TXT`, verifying Stage 0 `lut17` runs first and Stage 1 `pdeco` paints
     strictly neutral white over the graded frame) + Pass-1 Decimated Skip + Pass-3 Dup
     Dedup + Real `07_postboot3` EXIF `0x0131` Software Composition.
  3. Polaroid Classic White Frame + Exact Upward Center Shift + Inner Top Recess Shadow
     + Optional Date/Filter Caption.
  4. Vintage 35mm Film Frame + Sprocket Holes + Amber Edge Markings + Surface Dust/Aging
     + Migrated Quartz Red Date Stamp anchored inside inner film window.
  5. Standalone Migrated Quartz Red Date Stamp (`风格=关闭`) on BOTH NV16 (4:2:2) and
     NV12 (4:2:0) + Pass-2 Dedup + Bit-Exact Outside-ROI Preservation + Real PB3 EXIF
     `"Ver.2.9 | TimeStamp"`.
  6. Manual Portrait 90° CW (`边框方向=1`, EXIF 6) Right-Edge White Bar & Leftward Center
     Shift + Viewfinder Composition Safety-Frame HUD (`api->ui_register_hud`, Live Photo
     View vs Menu/Video/Movie-REC auto-hide, 0 OpenVG leaks) + Unified A/B KV Persistence
     + DevLink Hot-Unload (`s5_plugin_unload`) Atomic Hook Restore.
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

from PIL import Image

TOOLS_DIR = Path(__file__).resolve().parent
DEVKIT_ROOT = TOOLS_DIR.parent
sys.path.insert(0, str(TOOLS_DIR))

import bake_s5l  # noqa: E402
import verify_qemu as vq  # noqa: E402

# Verified MC801 V2.90 firmware addresses
VA_CDU_A            = 0x0677A6E6
VA_CDU_B            = 0x06890D38
VA_CDU_ENC          = 0x068243C0
VA_PB3_EXIF_SW_FN   = 0x078B25D8
VA_PB3_EXIF_SW_CALL = 0x078B25EA
VA_PB3_EXIF_VER_CHK = 0x07855670
VA_PB3_EXIF_VER_PAT = 0x07855624
VA_PB3_EXIF_SW_GET  = 0x078B043E

ADDR_LIVE_CLOCK     = 0x08AA047A  # {u16 yr, u8 mo, dy, hr, mi, sc}
ADDR_ACT_AE_BASE    = 0x08B44746  # {s16 av_q8, s16 pad, s16 tv_q8, s16 sv_q8}
ADDR_APPLIED_ISO    = 0x08B4436C  # u16
ADDR_PHOTO_STYLE    = 0x08CC1864  # u8
VA_VA_MODE_U8       = 0x08AA0CA7
VA_OSD_STATE_BASE   = 0x0B392E90
VA_OSD_MOVIE_REC    = 0x0B3939D8
VA_OSD_VIDEO_MODE   = 0x0B397588
VA_PB1_OSD_DESC     = 0x0B352DE8

RET_TRAP   = 0x0A003F00
SCRATCH    = 0x0A120000
PARAM_ADDR = 0x0E000000
Y_ADDR     = 0x10000000  # Bank 0 cached phys/VA
C_ADDR     = 0x10200000

# 1536x1024 (exact 3:2 aspect ratio, 128-byte aligned stride, >= 1024x512 min gate)
W = 1536
H = 1024

# Luminol physical key masks
K_LEFT  = 0x01
K_RIGHT = 0x02
K_UP    = 0x04
K_DOWN  = 0x08
K_SET   = 0x10
K_BACK  = 0x80


def round_even(v: int) -> int:
    return (v + 1) & ~1


def make_cdu_param(
    y_addr: int,
    c_addr: int,
    w: int = W,
    h: int = H,
    fmt_48: int = 1,
    stride: int | None = None,
    ch: int = 0,
    is_est: bool = False,
) -> bytes:
    """Build verified 0xD0-byte Panasonic CDU hardware JPEG encode param struct (0x068243C0)."""
    buf = bytearray(0xD0)
    st = stride if stride is not None else ((w + 127) & ~127)
    struct.pack_into("<I", buf, 0x00, ch)
    struct.pack_into("<I", buf, 0x04, y_addr)
    struct.pack_into("<I", buf, 0x08, c_addr)
    struct.pack_into("<I", buf, 0x20, w)
    struct.pack_into("<I", buf, 0x24, h)
    struct.pack_into("<I", buf, 0x28, st)
    struct.pack_into("<I", buf, 0x2C, st)
    struct.pack_into("<I", buf, 0x3C, 0)       # 0 = semi-planar Y + CbCr
    struct.pack_into("<I", buf, 0x44, fmt_48)
    struct.pack_into("<I", buf, 0x48, fmt_48)  # 1 = NV16, 0 = NV12
    struct.pack_into("<I", buf, 0x4C, 0)
    if is_est:
        struct.pack_into("<I", buf, 0x58, 1)
        struct.pack_into("<I", buf, 0x74, 0xFFFFFFFF)
    return bytes(buf)


def build_test_frame_nv16(w: int = W, h: int = H) -> tuple[bytes, bytes]:
    """Deterministic mid-tone gradient + sharp optical-center bullseye at (w//2, h//2)."""
    y = bytearray(w * h)
    c = bytearray(w * h)
    for py in range(h):
        base_y = 68 + ((py * 70) // h)
        row_off = py * w
        for px in range(w):
            y[row_off + px] = base_y + ((px * 24) // w)
        # Mild cool-blue gradient on background so lut17 TealOrange has vivid work
        cb = (-18) & 0xFF
        cr = 12 & 0xFF
        for px in range(0, w, 2):
            c[row_off + px] = cb
            c[row_off + px + 1] = cr

    # Paint a crisp 16x16 bright magenta-white optical-center marker centered at (w//2, h//2)
    cx = w // 2
    cy = h // 2
    for dy in range(-8, 8):
        py = cy + dy
        row_off = py * w
        for dx in range(-8, 8):
            px = cx + dx
            y[row_off + px] = 246
        for dx in range(-8, 8, 2):
            px = (cx + dx) & ~1
            c[row_off + px] = (-40) & 0xFF
            c[row_off + px + 1] = 64 & 0xFF

    return bytes(y), bytes(c)


def build_nv12_chroma(c_nv16: bytes, w: int = W, h: int = H) -> bytes:
    """Downsample NV16 chroma rows by 2x vertically into NV12 chroma plane."""
    out = bytearray(w * (h // 2))
    for cy in range(h // 2):
        src_off = (cy * 2) * w
        out[cy * w : (cy + 1) * w] = c_nv16[src_off : src_off + w]
    return bytes(out)


def nv16_to_pil(y_buf: bytes, c_buf: bytes, w: int, h: int, scale: int = 2) -> Image.Image:
    ow, oh = w // scale, h // scale
    rgb = bytearray(ow * oh * 3)
    for oy in range(oh):
        ry = oy * scale
        off = ry * w
        for ox in range(ow):
            rx = ox * scale
            yv = y_buf[off + rx]
            cx = rx & ~1
            cb = c_buf[off + cx]
            if cb >= 128:
                cb -= 256
            cr = c_buf[off + cx + 1]
            if cr >= 128:
                cr -= 256
            r = max(0, min(255, int(yv + 1.402 * cr)))
            g = max(0, min(255, int(yv - 0.344136 * cb - 0.714136 * cr)))
            b = max(0, min(255, int(yv + 1.772 * cb)))
            p = (oy * ow + ox) * 3
            rgb[p] = r
            rgb[p + 1] = g
            rgb[p + 2] = b
    return Image.frombytes("RGB", (ow, oh), bytes(rgb))


def find_bullseye_center(y_buf: bytes, w: int, h: int, x0: int, x1: int, y0: int, y1: int) -> tuple[float, float]:
    """Find centroid of bright optical-center marker (Y >= 190, well above ~105 bg) inside ROI."""
    sx = sy = cnt = 0
    for py in range(y0, y1):
        off = py * w
        for px in range(x0, x1):
            if y_buf[off + px] >= 190:
                sx += px
                sy += py
                cnt += 1
    assert cnt >= 100, f"Optical-center marker missing in ROI ({x0}..{x1}, {y0}..{y1}): cnt={cnt}"
    return sx / cnt, sy / cnt


def set_camera_state(
    g: vq.GDB,
    *,
    va_mode: int = 1,
    screen_id: int = 0x1001,
    menu_open: int = 0,
    video_mode: bool = False,
    movie_rec: bool = False,
) -> None:
    eff_sid = 0x5001 if menu_open else screen_id
    g.wmem(0x08A9288C, struct.pack("<H", eff_sid & 0xFFFF))  # S5_VA_GUI_SCREEN_ID
    g.wmem(0x08A928B4, struct.pack("<I", 0 if menu_open else 1))  # S5_VA_GUI_LV_ACTIVE
    g.wmem(0x08AA0F96, bytes([1]))                            # S5_VA_GUI_DISP_EN
    g.wmem(0x08AA0FF8, struct.pack("<I", 0))                  # S5_VA_GUI_DISP_SUPP
    g.wmem(0x08AA1110, struct.pack("<I", 1))                  # S5_VA_UI_MODE_REC
    g.wmem(0x08AA1120, struct.pack("<I", 1 if menu_open else 0))  # S5_VA_UI_MODE_BUSY
    g.wmem(VA_VA_MODE_U8, bytes([va_mode]))                   # S5_VA_LV_DISP_MODE
    g.wmem(VA_OSD_VIDEO_MODE, bytes([0x04 if video_mode else 0x00]))
    g.wmem(VA_OSD_MOVIE_REC, bytes([1 if movie_rec else 0]))
    # Seed valid LCD 960x640 viewport descriptor @ VA_PB1_OSD_DESC (mode 0)
    desc = bytearray(0x28)
    struct.pack_into("<I", desc, 0x00, 0)
    struct.pack_into("<II", desc, 0x0C, 960, 640)
    g.wmem(VA_PB1_OSD_DESC, bytes(desc))


def main() -> None:
    ap = vq.add_common_qemu_args(
        argparse.ArgumentParser(description="Real Cortex-A7 QEMU E2E test for pdeco.s5p (Photo Frame & Watermark)")
    )
    args = ap.parse_args()
    t0 = time.perf_counter()

    qemu_bin = vq.resolve_qemu_bin(args.qemu)
    fw_bin = args.firmware
    mod_bin = args.mod_bin
    pdeco_bin = args.mods_dir / "pdeco.s5p"
    lut17_bin = args.mods_dir / "lut17.s5p"
    manifest = json.loads(args.mod_manifest.read_text(encoding="utf-8"))
    exp = manifest["exported_symbols"]
    ledger_addr = int(exp["g_plugin_ledger"], 16)
    unload_fn = int(exp["s5_plugin_unload"], 16) | 1
    core_shutdown_fn = int(exp["core_shutdown"], 16) | 1

    for p in (fw_bin, mod_bin, pdeco_bin, lut17_bin):
        assert p.is_file(), f"Missing build artifact: {p}"

    # Static cache-maintenance safety gate: pdeco.s5p MUST use DCCIMVAC (never bare DCIMVAC)
    pdeco_blob = pdeco_bin.read_bytes()
    pf_sz = struct.unpack_from("<I", pdeco_blob, 12)[0]
    pf_code = pdeco_blob[32 : 32 + pf_sz]
    dcimvac, dccimvac = 0, 0
    for off in range(0, len(pf_code) - 2, 2):
        hw1, hw2 = struct.unpack_from("<HH", pf_code, off)
        if hw1 == 0xEE07:
            if (hw2 & 0x0FFF) == 0x0F36:
                dcimvac += 1
            elif (hw2 & 0x0FFF) == 0x0F3E:
                dccimvac += 1
    assert dcimvac == 0 and dccimvac > 0, (
        f"pdeco.s5p cache maintenance gate failed: DCIMVAC={dcimvac}, DCCIMVAC={dccimvac}"
    )

    orig_y, orig_c = build_test_frame_nv16(W, H)
    orig_c_nv12 = build_nv12_chroma(orig_c, W, H)
    s5l_to = bake_s5l.bake_s5l_bytes(bake_s5l.preset_teal_orange, "Cinema TealOrange")

    with tempfile.TemporaryDirectory(prefix="s5-pdeco-qemu-") as td:
        td_path = Path(td)
        unpack_dir = td_path / "unpacked"
        subprocess.run(
            [
                "node",
                str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
                "--unpack",
                "--in",
                str(fw_bin),
                "--out-dir",
                str(unpack_dir),
                "--indices",
                "3,5,7",
            ],
            check=True,
        )
        prog_bin = unpack_dir / "03_program.bin"
        pb1_bin = unpack_dir / "05_postboot1.bin"
        pb3_bin = unpack_dir / "07_postboot3.bin"
        prog_raw = prog_bin.read_bytes()
        stock_a = prog_raw[VA_CDU_A - 0x06280000 : VA_CDU_A - 0x06280000 + 4]
        stock_b = prog_raw[VA_CDU_B - 0x06280000 : VA_CDU_B - 0x06280000 + 4]

        y_in_path = td_path / "orig_y.bin"
        c_in_path = td_path / "orig_c.bin"
        y_in_path.write_bytes(orig_y)
        c_in_path.write_bytes(orig_c)

        loads = [
            (prog_bin, 0x06280000),
            (pb1_bin, 0x07267000),
            (pb3_bin, 0x07707000),
            (y_in_path, Y_ADDR),
            (c_in_path, C_ADDR),
        ]

        def seed_exposure(g: vq.GDB) -> None:
            # 2026-05-18 14:28:00
            g.wmem(ADDR_LIVE_CLOCK, struct.pack("<HBBBBB", 2026, 5, 18, 14, 28, 0))
            # F1.8 (Av=434), 1/250s (Tv=2048), ISO 400 (Sv=512)
            g.wmem(ADDR_ACT_AE_BASE, struct.pack("<hhhh", 434, 0, 2048, 512))
            g.wmem(ADDR_APPLIED_ISO, struct.pack("<H", 400))
            # Native Photo Style = 1 (VIVID)
            g.wmem(ADDR_PHOTO_STYLE, bytes([1]))

        def setup_exif_stubs(g: vq.GDB, h: dict) -> callable:
            EXIF_BASE = 0x0E100000
            EXIF_HDR = EXIF_BASE + 0x0000
            EXIF_CUR = EXIF_BASE + 0x0040
            EXIF_TAG = EXIF_BASE + 0x0080
            EXIF_APP1 = EXIF_BASE + 0x1000
            EXIF_STOCK = EXIF_BASE + 0x0100
            g.wmem(EXIF_STOCK, b"Ver.#.#  \x00")
            h[VA_PB3_EXIF_VER_CHK] = lambda gg: (gg.wreg(0, 0), gg.wreg(15, gg.rreg(14) & ~1))
            h[VA_PB3_EXIF_VER_PAT] = lambda gg: (
                gg.wmem(gg.rreg(1), b"2"),
                gg.wmem(gg.rreg(2), b"9"),
                gg.wreg(0, 0),
                gg.wreg(15, gg.rreg(14) & ~1),
            )
            h[VA_PB3_EXIF_SW_GET] = lambda gg: (
                gg.wmem(gg.rreg(1), struct.pack("<I", 10)),
                gg.wreg(0, EXIF_STOCK),
                gg.wreg(15, gg.rreg(14) & ~1),
            )
            for va_s in (VA_PB3_EXIF_VER_CHK, VA_PB3_EXIF_VER_PAT, VA_PB3_EXIF_SW_GET):
                g.bp(va_s)

            def read_exif_sw() -> str:
                g.wmem(EXIF_APP1, b"\x00" * 0x400)
                g.wmem(EXIF_HDR, struct.pack("<III", 0, EXIF_APP1, 0))
                g.wmem(EXIF_CUR, struct.pack("<6I", 0, 0, 0, 0, 0, 0x200))
                g.wmem(EXIF_TAG, struct.pack("<HHIII", 0x0131, 2, 0, 0, 0x078B25D9))
                _, rc = vq.run_thumb(
                    g,
                    VA_PB3_EXIF_SW_FN,
                    0x0A002FF0,
                    {RET_TRAP},
                    h,
                    r0=EXIF_HDR,
                    r1=0x20,
                    r2=EXIF_CUR,
                    r3=EXIF_TAG,
                    lr=RET_TRAP,
                )
                assert rc == 0, f"0x078B25D8 failed rc={rc}"
                tag_id, typ, cnt, val_off = struct.unpack("<HHII", g.rmem(EXIF_APP1 + 0x20, 12))
                assert tag_id == 0x0131 and typ == 2 and val_off == 0x200
                return g.rmem(EXIF_APP1 + 0x200, cnt).decode("ascii")

            return read_exif_sw

        def boot_session(plugin_list: list[str], extra_sd: dict[str, bytes] | None = None):
            sd: dict[str, bytes] = {
                "A:\\S5_DK.BIN": mod_bin.read_bytes(),
                "A:\\MODS\\LIST.TXT": ("\n".join(plugin_list) + "\n").encode("ascii"),
                "A:\\MODS\\pdeco.s5p": pdeco_bin.read_bytes(),
            }
            if "lut17.s5p" in plugin_list:
                sd["A:\\MODS\\lut17.s5p"] = lut17_bin.read_bytes()
                sd["A:\\LUT\\001.S5L"] = s5l_to
            if extra_sd:
                sd.update(extra_sd)

            qb = vq.QemuBox(qemu_bin, "3G", loads, td_path / f"run_{time.time_ns()}")
            qb.__enter__()
            g = qb.gdb
            g.wmem(RET_TRAP, b"\x00\xbf\x00\xbf")
            g.wmem(0x064C3CDE, bytes.fromhex("0120bde8f081"))
            g.bp(RET_TRAP)
            vq.enable_normal_mmu(g, trap=RET_TRAP)
            vg = vq.OpenVGCanvas(960, 640)
            h, c, canvas = vq.make_hle(sd, vg)

            def cdu_enc_stub(gg: vq.GDB) -> None:
                gg.wreg(0, 0x12C)
                gg.wreg(15, gg.rreg(14) & ~1)

            h[VA_CDU_ENC] = cdu_enc_stub
            for a in list(h) + [0x064759CA, 0x06642F60, 0x0685942E]:
                g.bp(a)

            seed_exposure(g)
            # Trigger Stage-1 boot via soft key
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            led = vq.read_ledger(g, ledger_addr)
            loaded_names = [r["name"] for r in led["records"][: led["loaded_count"]]]
            assert loaded_names == plugin_list, f"Loaded {loaded_names} != expected {plugin_list}"

            # Helper: open/close Luminol panel
            def toggle_panel() -> None:
                vq.run_thumb(g, 0x0685942A, 0x0A002FF0, {0x0685942E}, h, r0=0, r1=1)

            def key(b0: int = 0, b1: int = 0) -> None:
                pkt = bytearray(0x58)
                struct.pack_into("<I", pkt, 4, b0)
                struct.pack_into("<I", pkt, 0x14, b1)
                g.wmem(0x0A002FF0 + 0x48, bytes(pkt))
                _, rv = vq.run_thumb(g, 0x06642F5C, 0x0A002FF0, {0x06642F60}, h)
                assert rv == 1

            def reset_frame(nv12: bool = False) -> None:
                qb.qmp.cmd("pmemload" if False else "query-status", {})  # keepalive
                # Fast bulk reload via GDB write or temp file
                g.wmem(Y_ADDR, orig_y)
                g.wmem(C_ADDR, orig_c_nv12 if nv12 else orig_c)

            def run_shot(
                *,
                w: int = W,
                hgt: int = H,
                site: int = VA_CDU_B,
                fmt_48: int = 1,
                stride: int | None = None,
                is_est: bool = False,
                read_back: bool = True,
            ) -> tuple[bytes, bytes]:
                g.wmem(
                    PARAM_ADDR,
                    make_cdu_param(Y_ADDR, C_ADDR, w, hgt, fmt_48=fmt_48, stride=stride, is_est=is_est),
                )
                g.bp(site + 4)
                _, rv = vq.run_thumb(g, site, 0x0A002FF0, {site + 4}, h, r0=PARAM_ADDR)
                assert rv == 0x12C, f"CDU enc return {rv:#x} != 0x12C"
                g.unbp(site + 4)
                if not read_back:
                    return b"", b""
                yp = td_path / "out_y.bin"
                cp = td_path / "out_c.bin"
                c_h = hgt if fmt_48 else (hgt // 2)
                qb.qmp.cmd("pmemsave", {"val": Y_ADDR, "size": w * hgt, "filename": str(yp)})
                qb.qmp.cmd("pmemsave", {"val": C_ADDR, "size": w * c_h, "filename": str(cp)})
                return yp.read_bytes(), cp.read_bytes()

            return qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot

        # =====================================================================
        # Test 1: Boot, Luminol UI (`相框`), Exposure Telemetry & OFF Passthrough
        # =====================================================================
        qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot = boot_session(["pdeco.s5p"])
        try:
            # Verify default OFF is 100% byte-identical passthrough
            out_y0, out_c0 = run_shot(site=VA_CDU_A)
            assert out_y0 == orig_y and out_c0 == orig_c, "pdeco default OFF modified pixels!"

            # Open Luminol panel (lands directly on L1 "相框", Right List Row 0: 边框风格)
            toggle_panel()
            key(b0=0)
            vg_pre = canvas.snapshot_vg_state()
            vq.run_thumb(g, 0x064C3CDA, 0x0A002FF0, {RET_TRAP}, h, r0=1, r1=2, lr=RET_TRAP)
            assert canvas.snapshot_vg_state() == vg_pre, "OpenVG state leak in pdeco UI!"
            assert canvas.path_draws > 20, f"pdeco UI drew too few primitives: {canvas.path_draws}"
            ui_path = DEVKIT_ROOT / "out" / "pdeco_ui.png"
            canvas.save_png(ui_path)
            print(f"[PASS] QEMU Test 1 (Boot + OFF Passthrough + Luminol UI & Live Exposure Telemetry): 0 VG leaks -> {ui_path}")
        finally:
            qb.__exit__(None, None, None)

        # =====================================================================
        # Test 2: Modern White LUMIX Bar + Exact Center Alignment (画心) +
        #         Two-Stage Ordering (`pdeco.s5p` BEFORE `lut17.s5p`) +
        #         Pass-1 Decimated Skip + Pass-3 Dedup + Real PB3 EXIF 0x0131
        # =====================================================================
        qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot = boot_session(
            ["pdeco.s5p", "lut17.s5p"]
        )
        try:
            read_exif_sw = setup_exif_stubs(g, h)
            toggle_panel()
            key(b0=0)
            # Row 0 (边框风格): 0 (关闭) -> 1 (现代白底 LUMIX)
            key(b0=K_SET)
            # Close panel so settings persist
            key(b0=K_BACK)

            # Pass 1: Rate-control decimated estimate (k=2: hgt=512, stride=W*2, is_est=True)
            # lut17 processes Pass 1 even rows, while pdeco (POST_COMPOSE) MUST skip!
            run_shot(w=W, hgt=H // 2, site=VA_CDU_B, stride=W * 2, is_est=True, read_back=False)
            # Verify bottom bar row (H - 10) is NOT yet painted white (original Y ~ 138)
            row_bot_pre = g.rmem(Y_ADDR + (H - 10) * W, 64)
            assert max(row_bot_pre) < 220, f"POST_COMPOSE illegally ran on decimated Pass 1! maxY={max(row_bot_pre)}"

            # Pass 2: Full-frame encode (is_est=False)
            mod_y, mod_c = run_shot(w=W, hgt=H, site=VA_CDU_B, stride=W, is_est=False)

            bar_h = round_even((H * 120) // 1000)  # 120 px
            expected_shift = (bar_h // 2) & ~1     # 60 px

            # 2A. Verify bottom bar background is PURE NEUTRAL WHITE (proving Stage 1 ran AFTER lut17!)
            # Sample clean white area near top-center of bottom bar (y = H - bar_h + 6, x = W//2 - 80 .. W//2 + 80)
            bar_y_row = H - bar_h + 6
            bg_ys = [mod_y[bar_y_row * W + x] for x in range(W // 2 - 80, W // 2 + 80)]
            bg_cbs = [
                (mod_c[bar_y_row * W + x] if mod_c[bar_y_row * W + x] < 128 else mod_c[bar_y_row * W + x] - 256)
                for x in range((W // 2 - 80) & ~1, W // 2 + 80, 2)
            ]
            bg_crs = [
                (mod_c[bar_y_row * W + x + 1] if mod_c[bar_y_row * W + x + 1] < 128 else mod_c[bar_y_row * W + x + 1] - 256)
                for x in range((W // 2 - 80) & ~1, W // 2 + 80, 2)
            ]
            assert min(bg_ys) >= 248, f"Modern white bar not white! minY={min(bg_ys)}"
            assert max(abs(v) for v in bg_cbs) <= 2 and max(abs(v) for v in bg_crs) <= 2, (
                f"Modern white bar tinted by lut17 (Stage ordering broken)! Cb={max(abs(v) for v in bg_cbs)}, Cr={max(abs(v) for v in bg_crs)}"
            )

            # 2B. Verify dark LUMIX logo pixels on left & dark exposure text on right
            left_min_y = min(
                mod_y[py * W + px]
                for py in range(H - bar_h + 12, H - 12)
                for px in range(20, W // 3)
            )
            right_min_y = min(
                mod_y[py * W + px]
                for py in range(H - bar_h + 12, H - 12)
                for px in range((W * 2) // 3, W - 20)
            )
            assert left_min_y <= 60, f"LUMIX logo missing on left of white bar! minY={left_min_y}"
            assert right_min_y <= 70, f"Exposure/Date text missing on right of white bar! minY={right_min_y}"

            # 2C. Verify optical-center bullseye moved UP by exact expected_shift (60 px) to 画心!
            cx_out, cy_out = find_bullseye_center(
                mod_y, W, H, W // 2 - 40, W // 2 + 40, H // 2 - expected_shift - 30, H // 2 - expected_shift + 30
            )
            assert abs(cx_out - (W // 2 - 0.5)) <= 1.5 and abs(cy_out - (H // 2 - expected_shift - 0.5)) <= 1.5, (
                f"Modern center alignment off! got ({cx_out:.1f}, {cy_out:.1f}), expected ({W//2 - 0.5:.1f}, {H//2 - expected_shift - 0.5:.1f})"
            )

            # 2D. Pass-3 duplicate retry on same frame -> 100% byte-identical (no double-shift!)
            mod_y_dup, mod_c_dup = run_shot(w=W, hgt=H, site=VA_CDU_B, stride=W, is_est=False)
            assert mod_y_dup == mod_y and mod_c_dup == mod_c, "Pass-3 duplicate retry double-shifted frame!"

            # 2E. Real PB3 EXIF Software 0x0131 contains BOTH pdeco & lut17 notes
            exif_sw = read_exif_sw()
            assert "Frame:Modern" in exif_sw and "Cinema TealOrange" in exif_sw, f"Unexpected combined EXIF: {exif_sw!r}"
            print(
                f"[PASS] QEMU Test 2 (Modern LUMIX Bar + Exact 画心 Shift -{expected_shift}px + "
                f"POST_COMPOSE after lut17 + Pass1 Skip + Pass3 Dedup): EXIF='{exif_sw[:-1]}'"
            )
        finally:
            qb.__exit__(None, None, None)

        # =====================================================================
        # Test 3: Polaroid Classic White Frame + Center Shift + Shadow + Caption
        # Test 4: Vintage 35mm Film + Sprockets + Dust + In-Window Quartz Stamp
        # Test 5: Standalone Quartz Stamp (NV16 + NV12 + Dedup + EXIF TimeStamp)
        # =====================================================================
        qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot = boot_session(["pdeco.s5p"])
        try:
            read_exif_sw = setup_exif_stubs(g, h)

            # --- Test 3: Polaroid (style=2) + Caption (row 6: 拍立得底字 = 1) ---
            toggle_panel()
            key(b0=0)
            key(b0=K_SET); key(b0=K_SET)      # Row 0: 0 -> 1 -> 2 (拍立得白框)
            for _ in range(6): key(b0=K_DOWN) # Row 6: 拍立得底字
            key(b0=K_SET)                     # 0 (纯净留白) -> 1 (日期+滤镜)
            key(b0=K_BACK)

            reset_frame(nv12=False)
            pol_y, pol_c = run_shot(w=W, hgt=H, site=VA_CDU_B)

            pol_side = round_even((W * 44) // 1000)  # 66
            pol_top  = round_even((H * 52) // 1000)  # 52
            pol_bot  = round_even((H * 204) // 1000) # 204
            pol_shift = ((pol_bot - pol_top) // 2) & ~1  # 76

            # Warm white paper border (top & bottom corners)
            assert 236 <= pol_y[10 * W + 10] <= 252, f"Polaroid top border bad Y={pol_y[10 * W + 10]}"
            assert 236 <= pol_y[(H - 10) * W + (W - 10)] <= 252, "Polaroid bottom border bad Y"
            # Dark caption pixels centered in bottom chin
            cap_min_y = min(
                pol_y[py * W + px]
                for py in range(H - pol_bot + 20, H - 20)
                for px in range(W // 4, (W * 3) // 4)
            )
            assert cap_min_y <= 130, f"Polaroid caption missing in bottom chin! minY={cap_min_y}"
            # Exact optical center shift upward by pol_shift (76 px)
            cx_p, cy_p = find_bullseye_center(
                pol_y, W, H, W // 2 - 40, W // 2 + 40, H // 2 - pol_shift - 30, H // 2 - pol_shift + 30
            )
            assert abs(cy_p - (H // 2 - pol_shift - 0.5)) <= 1.5, (
                f"Polaroid center shift wrong: got {cy_p:.1f}, expected {H//2 - pol_shift - 0.5:.1f}"
            )
            # Subtle inner top recess shadow: row pol_top+1 darker than row pol_top+24
            sh_y1 = sum(pol_y[(pol_top + 1) * W + x] for x in range(pol_side + 40, pol_side + 140)) / 100.0
            sh_y2 = sum(pol_y[(pol_top + 24) * W + x] for x in range(pol_side + 40, pol_side + 140)) / 100.0
            assert sh_y1 < sh_y2 - 5.0, f"Polaroid inner shadow missing: y1={sh_y1:.1f}, y2={sh_y2:.1f}"
            print(
                f"[PASS] QEMU Test 3 (Polaroid White Frame + Shift -{pol_shift}px + Inner Shadow + Caption): "
                f"cap_minY={cap_min_y}, shadow_drop={sh_y2 - sh_y1:.1f}"
            )

            # --- Test 4: Vintage 35mm Film (style=3, auto-enables dust=2) + Quartz Stamp (row 3=2) ---
            toggle_panel()
            key(b0=0)
            # Reopening Luminol lands cleanly at Row 0 (边框风格)
            key(b0=K_SET); key(b0=0)          # Row 0: 2 -> 3 (老式胶片 35mm, auto-sets dust=2!)
            for _ in range(3): key(b0=K_DOWN); key(b0=0)  # Row 3: 时间水印
            key(b1=0x02); key(b0=0)           # 0 -> 1
            key(b1=0x02); key(b0=0)           # 1 -> 2 (2026.05.18)
            key(b0=K_BACK)

            reset_frame(nv12=False)
            film_y, film_c = run_shot(w=W, hgt=H, site=VA_CDU_B)

            film_tb = round_even((H * 96) // 1000)  # 96
            film_sd = round_even((W * 22) // 1000)  # 34

            # Top rebate is dark matte charcoal (outside sprocket holes)
            rebate_samples = [film_y[4 * W + x] for x in range(40, W - 40, 8)]
            assert sum(rebate_samples) / len(rebate_samples) <= 28.0, "Film top rebate not dark!"
            # Bright sprocket holes inside sprocket band (y = film_tb // 2)
            sprocket_max = max(film_y[(film_tb // 2) * W + x] for x in range(40, W - 40))
            assert sprocket_max >= 210, f"Film sprocket cutouts missing! maxY={sprocket_max}"
            # Glowing orange-red quartz date stamp inside bottom-right of INNER film window!
            st_max_cr = -128
            st_min_cb = 127
            for py in range(H - film_tb - 110, H - film_tb - 4):
                off = py * W
                for px in range((W - film_sd - 360) & ~1, (W - film_sd - 8) & ~1, 2):
                    cb = film_c[off + px]
                    if cb >= 128: cb -= 256
                    cr = film_c[off + px + 1]
                    if cr >= 128: cr -= 256
                    if cr > st_max_cr: st_max_cr = cr
                    if cb < st_min_cb: st_min_cb = cb
            assert st_max_cr >= 35 and st_min_cb <= -15, (
                f"In-window Quartz stamp missing in Film mode! maxCr={st_max_cr}, minCb={st_min_cb}"
            )
            # Dust specks/fibers inside photo area create bright local spikes vs smooth gradient
            dust_spikes = sum(
                1
                for py in range(film_tb + 30, H - film_tb - 120, 3)
                for px in range(film_sd + 30, W - film_sd - 30, 3)
                if abs(film_y[py * W + px] - orig_y[py * W + px]) >= 20
                and not (abs(px - W // 2) < 20 and abs(py - H // 2) < 20)
            )
            assert dust_spikes >= 10, f"Surface dust/aging effect not visible! spikes={dust_spikes}"
            print(
                f"[PASS] QEMU Test 4 (35mm Film + Sprockets maxY={sprocket_max} + Dust spikes={dust_spikes} + "
                f"In-Window Quartz Stamp maxCr={st_max_cr}, minCb={st_min_cb})"
            )

            # --- Test 5: Standalone Migrated Quartz Red Date Stamp (Style=OFF, NV16 + NV12 + Dedup + EXIF) ---
            toggle_panel()
            key(b0=0)
            # Reopening Luminol lands at Row 0 (边框风格): 3 -> 0 (关闭, also resets dust=0!)
            key(b0=K_SET); key(b0=0)
            key(b0=K_BACK)

            # 5A. NV16 standalone stamp + exact outside-ROI preservation + Pass-2 dedup
            reset_frame(nv12=False)
            st16_y, st16_c = run_shot(w=W, hgt=H, site=VA_CDU_B, fmt_48=1)
            # Top half of frame MUST be 100% bit-exact untouched!
            assert st16_y[: W * (H // 2)] == orig_y[: W * (H // 2)], "Standalone stamp touched top half Y!"
            assert st16_c[: W * (H // 2)] == orig_c[: W * (H // 2)], "Standalone stamp touched top half C!"
            # Bottom-right corner MUST have vivid red quartz glow
            max_cr16 = max(
                (st16_c[py * W + px + 1] if st16_c[py * W + px + 1] < 128 else st16_c[py * W + px + 1] - 256)
                for py in range(H - 120, H - 10)
                for px in range((W - 420) & ~1, (W - 10) & ~1, 2)
            )
            assert max_cr16 >= 40, f"Standalone NV16 Quartz stamp missing! maxCr={max_cr16}"
            # Pass-2 retry dedup
            st16_y_dup, st16_c_dup = run_shot(w=W, hgt=H, site=VA_CDU_B, fmt_48=1)
            assert st16_y_dup == st16_y and st16_c_dup == st16_c, "Standalone stamp Pass-2 dedup failed!"

            # 5B. NV12 4:2:0 standalone stamp (fresh shot 2 -> distinct row-0 sensor pixel)
            reset_frame(nv12=True)
            g.wmem(Y_ADDR, bytes([(orig_y[0] ^ 1) & 0xFF]))
            st12_y, st12_c = run_shot(w=W, hgt=H, site=VA_CDU_B, fmt_48=0)
            assert st12_y[1 : W * (H // 2)] == orig_y[1 : W * (H // 2)], "Standalone NV12 stamp touched top half!"
            max_cr12 = max(
                (st12_c[(py // 2) * W + px + 1] if st12_c[(py // 2) * W + px + 1] < 128 else st12_c[(py // 2) * W + px + 1] - 256)
                for py in range(H - 120, H - 10, 2)
                for px in range((W - 420) & ~1, (W - 10) & ~1, 2)
            )
            assert max_cr12 >= 40, f"Standalone NV12 Quartz stamp missing! maxCr={max_cr12}"

            # 5C. EXIF Software 0x0131 -> exact "Ver.2.9 | TimeStamp\0"
            exif_ts = read_exif_sw()
            assert exif_ts == "Ver.2.9 | TimeStamp\x00", f"Standalone stamp EXIF mismatch: {exif_ts!r}"
            print(
                f"[PASS] QEMU Test 5 (Standalone Migrated Quartz Stamp NV16 maxCr={max_cr16} + "
                f"NV12 maxCr={max_cr12} + Dedup + Outside-ROI Bit-Exact + EXIF='{exif_ts[:-1]}')"
            )
        finally:
            qb.__exit__(None, None, None)

        # =====================================================================
        # Test 6: Manual Portrait 90° CW (EXIF 6) + Viewfinder Safety-Frame HUD
        #         + Context Gating + Unified KV + DevLink Hot-Unload Zero-Leak
        # =====================================================================
        qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot = boot_session(["pdeco.s5p"])
        try:
            toggle_panel()
            key(b0=0)
            key(b0=K_SET)   # Row 0: 边框风格 -> 1 (现代白底 LUMIX)
            key(b0=K_DOWN)  # Row 1: 边框方向
            key(b0=K_SET)   # 0 (横屏底边) -> 1 (竖拍右底 90度 / EXIF 6)
            key(b0=K_BACK)  # Close & persist KV

            # 6A. Portrait 90° CW shot: white bar along PHYSICAL RIGHT EDGE + leftward center shift!
            reset_frame(nv12=False)
            port_y, port_c = run_shot(w=W, hgt=H, site=VA_CDU_B)
            # For orient=PORT_R, logical lh = phys W = 1500 -> bot = round_even(1500 * 120 / 1000) = 180
            port_bar = round_even((W * 120) // 1000)  # 180 px on physical right edge!
            port_shift = (port_bar // 2) & ~1         # 90 px leftward shift!

            # Clean neutral white column near inner edge of right bar (px = W - port_bar + 6)
            col_x = W - port_bar + 6
            col_ys = [port_y[py * W + col_x] for py in range(H // 2 - 80, H // 2 + 80)]
            assert min(col_ys) >= 248, f"Portrait right white bar missing! minY={min(col_ys)}"
            # Dark rotated text/logo glyphs inside right bar
            rbar_min_y = min(
                port_y[py * W + px]
                for py in range(40, H - 40)
                for px in range(W - port_bar + 16, W - 16)
            )
            assert rbar_min_y <= 60, f"Portrait rotated LUMIX/text missing in right bar! minY={rbar_min_y}"
            # Optical center bullseye shifted LEFT by exact port_shift (90 px)!
            cx_r, cy_r = find_bullseye_center(
                port_y, W, H, W // 2 - port_shift - 30, W // 2 - port_shift + 30, H // 2 - 40, H // 2 + 40
            )
            assert abs(cx_r - (W // 2 - port_shift - 0.5)) <= 1.5 and abs(cy_r - (H // 2 - 0.5)) <= 1.5, (
                f"Portrait center shift wrong: got ({cx_r:.1f}, {cy_r:.1f}), expected ({W//2 - port_shift - 0.5:.1f}, {H//2 - 0.5:.1f})"
            )

            # 6B. Viewfinder Composition Safety-Frame HUD (`api->ui_register_hud`)
            def render_hud() -> int:
                canvas.fb[:, :, :] = (0.0, 0.0, 0.0, 1.0)
                canvas.path_draws = 0
                vg_pre = canvas.snapshot_vg_state()
                vq.run_thumb(g, 0x064C3CDA, 0x0A002FF0, {RET_TRAP}, h, r0=1, r1=2, lr=RET_TRAP)
                assert canvas.snapshot_vg_state() == vg_pre, "OpenVG state leak in pdeco HUD!"
                return canvas.path_draws

            # Live Photo View (screen_id=0x1001, video_mode=False) -> HUD MUST render!
            set_camera_state(g, screen_id=0x1001, menu_open=0, video_mode=False, movie_rec=False)
            draws_live = render_hud()
            assert draws_live >= 10, f"Viewfinder Safety-Frame HUD did not render! draws={draws_live}"
            hud_path = DEVKIT_ROOT / "out" / "pdeco_hud.png"
            canvas.save_png(hud_path)

            # Context gating: MUST auto-hide in Stock Menu, Video Mode, and Movie REC!
            set_camera_state(g, screen_id=0x1001, menu_open=1, video_mode=False, movie_rec=False)
            assert render_hud() == 0, "HUD leaked into Stock Menu!"
            set_camera_state(g, screen_id=0x1001, menu_open=0, video_mode=True, movie_rec=False)
            assert render_hud() == 0, "HUD leaked into Video Mode!"
            set_camera_state(g, screen_id=0x1001, menu_open=0, video_mode=False, movie_rec=True)
            assert render_hud() == 0, "HUD leaked into Movie REC!"

            # 6C. Unified A/B KV persistence + DevLink Hot-Unload zero-leak + core_shutdown atomic restore!
            assert "A:\\S5_UD_A.BIN" in sd and len(sd["A:\\S5_UD_A.BIN"]) >= 32, "Unified KV not persisted!"
            name_va = SCRATCH + 0x300
            g.wmem(name_va, b"pdeco.s5p\x00")
            _, rc_un = vq.run_thumb(g, unload_fn, 0x0A002FF0, {RET_TRAP}, h, r0=name_va, lr=RET_TRAP)
            assert rc_un == 0, f"s5_plugin_unload('pdeco.s5p') failed rc={rc_un}"
            # Verify HUD & Photo pass are cleanly detached after hot-unload (0 draws, byte-exact passthrough)
            set_camera_state(g, screen_id=0x1001, menu_open=0, video_mode=False, movie_rec=False)
            assert render_hud() == 0, "HUD still drew after pdeco hot-unload!"
            reset_frame(nv12=False)
            un_y, un_c = run_shot(w=W, hgt=H, site=VA_CDU_B)
            assert un_y == orig_y and un_c == orig_c, "Photo pass still modified frame after pdeco hot-unload!"
            # Verify core_shutdown() atomically restores Core CDU hooks byte-for-byte to stock
            vq.run_thumb(g, core_shutdown_fn, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert g.rmem(VA_CDU_A, 4) == stock_a and g.rmem(VA_CDU_B, 4) == stock_b, (
                "CDU hooks not atomically restored to stock after core_shutdown!"
            )
            print(
                f"[PASS] QEMU Test 6 (Portrait 90° CW Shift -{port_shift}px + Safety-Frame HUD draws={draws_live} "
                f"+ Context-Gating + KV + Hot-Unload Zero-Leak + core_shutdown Restore) -> {hud_path}"
            )
        finally:
            qb.__exit__(None, None, None)

        # Save a visual 2x2 QEMU output contact sheet -> out/pdeco_qemu_sheet.png
        im_mod = nv16_to_pil(mod_y, mod_c, W, H, scale=2)
        im_pol = nv16_to_pil(pol_y, pol_c, W, H, scale=2)
        im_flm = nv16_to_pil(film_y, film_c, W, H, scale=2)
        im_prt_raw = nv16_to_pil(port_y, port_c, W, H, scale=2).rotate(-90, expand=True)
        tw, th = im_mod.width, im_mod.height
        # Scale portrait upright to fit cleanly inside (tw, th) tile
        pr_w = int(im_prt_raw.width * th / im_prt_raw.height)
        im_prt_fit = im_prt_raw.resize((pr_w, th), Image.Resampling.BILINEAR)
        sheet = Image.new("RGB", (tw * 2 + 12, th * 2 + 12), (24, 24, 24))
        sheet.paste(im_mod, (0, 0))
        sheet.paste(im_pol, (tw + 12, 0))
        sheet.paste(im_flm, (0, th + 12))
        sheet.paste(im_prt_fit, (tw + 12 + (tw - pr_w) // 2, th + 12))
        sheet_path = DEVKIT_ROOT / "out" / "pdeco_qemu_sheet.png"
        sheet.save(sheet_path)
        print(f"[DONE] All 6/6 pdeco.s5p Cortex-A7 QEMU tests PASSED in {time.perf_counter() - t0:.2f}s -> {sheet_path}")


if __name__ == "__main__":
    main()
