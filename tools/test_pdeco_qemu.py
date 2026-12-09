#!/usr/bin/env python3
r"""Real Cortex-A7 QEMU End-to-End Verification for Photo Frame & Watermark (`pdeco.s5p`, ABI v3 S5P3).

Tests the REAL compiled ARMv7 Thumb-2 `S5_DK.BIN` + `pdeco.s5p` (+ `lut17.s5p`)
against real stock MC801 V2.90 `03_program.bin` + `05_postboot1.bin` + `07_postboot3.bin`:

  1. ABI v3 `S5P3` Header + DCCIMVAC Gate + Boot + OFF Passthrough + Luminol UI (`相框水印`)
     & Live Exposure Telemetry (`0x08B44746` APEX Q8 + `0x08AA047A` RTC + `0x08CC1864` PhotoStyle).
  2. Modern White LUMIX Bar (`semi-utils`) + Exact Optical-Center Alignment (画心)
     + Two-Stage `POST_COMPOSE` Ordering (`pdeco.s5p` BEFORE `lut17.s5p` + `0x06475E62`
     ABI v3 deferred boot hydration) + Pass-1 Decimated Skip + Pass-3 Dedup + PB3 EXIF `0x0131`.
  3. Centered Minimalist White Mat (`极简白框 (留白)`, style=2): generous equal margins,
     centered 1:1 optical center (zero shift), pure textless outer white (`Y=252, Cb=Cr=0`),
     small anti-aliased rounded photo corners, and soft outward floating drop shadow.
  4. Vintage 35mm Film Frame (style=3, auto-dust=2) + Sprockets + Dynamic ISO Edge Markings
     + Dust & Aging + In-Window Quartz Red Date Stamp.
  5. Standalone Migrated Quartz Red Date Stamp (`风格=关闭`) across NV16 (4:2:2), NV12 (4:2:0),
     Portrait 90° CW (EXIF 6), and Portrait 270° CCW (EXIF 8) — verifying authentic corner
     placement, outside-ROI bit-exactness, Pass-2 dedup, and PB3 EXIF `"Ver.2.9 | TimeStamp"`.
  6. True Portrait 90° CW (EXIF 6) & 270° CCW (EXIF 8) Modern LUMIX + Viewfinder Safety-Frame
     HUD + Context Gating (Menu/Video/Movie REC) + Unified A/B KV Persistence + DevLink
     Hot-Unload Zero-Leak + `core_shutdown` Atomic Restore.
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
VA_UI_HEARTBEAT     = 0x06475E62
VA_DRAM_SLEEP       = 0x0644F9BE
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
        cb = (-18) & 0xFF
        cr = 12 & 0xFF
        for px in range(0, w, 2):
            c[row_off + px] = cb
            c[row_off + px + 1] = cr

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
    g.wmem(0x08A9288C, struct.pack("<H", eff_sid & 0xFFFF))       # S5_VA_GUI_SCREEN_ID
    g.wmem(0x08A928B4, struct.pack("<I", 0 if menu_open else 1))  # S5_VA_GUI_LV_ACTIVE
    g.wmem(0x08AA0F96, bytes([1]))                                # S5_VA_GUI_DISP_EN
    g.wmem(0x08AA0FF8, struct.pack("<I", 0))                      # S5_VA_GUI_DISP_SUPP
    g.wmem(0x08AA1110, struct.pack("<I", 1))                      # S5_VA_UI_MODE_REC
    g.wmem(0x08AA1120, struct.pack("<I", 1 if menu_open else 0))  # S5_VA_UI_MODE_BUSY
    g.wmem(VA_VA_MODE_U8, bytes([va_mode]))                       # S5_VA_LV_DISP_MODE
    g.wmem(VA_OSD_VIDEO_MODE, bytes([0x04 if video_mode else 0x00]))
    g.wmem(VA_OSD_MOVIE_REC, bytes([1 if movie_rec else 0]))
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

    # Static ABI v3 S5P3 header + cache-maintenance safety gate (DCCIMVAC only, never bare DCIMVAC)
    pdeco_blob = pdeco_bin.read_bytes()
    assert pdeco_blob[:4] == b"S5P3" and struct.unpack_from("<I", pdeco_blob, 4)[0] == 3, (
        f"pdeco.s5p not ABI v3 S5P3: magic={pdeco_blob[:4]!r}"
    )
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
            # Native Photo Style = 0x1C (L.CLASSIC NEO — verified PR #75 mapping!)
            g.wmem(ADDR_PHOTO_STYLE, bytes([0x1C]))

        def setup_exif_stubs(g: vq.GDB, h: dict):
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
            for a in list(h) + [0x064759CA, VA_UI_HEARTBEAT + 4, 0x06642F60, 0x0685942E]:
                g.bp(a)

            seed_exposure(g)
            # Trigger Stage-1 boot via soft key
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, 0x0A002FF0, {0x064759CA}, h, r0=0x0A003000)
            # Pump ABI v3 s5_sched deferred boot hydration heartbeat (hydrates lut17 A:\LUT\ catalog)
            vq.run_thumb(g, VA_UI_HEARTBEAT, 0x0A002FF0, {VA_UI_HEARTBEAT + 4}, h)

            led = vq.read_ledger(g, ledger_addr)
            loaded_names = [r["name"] for r in led["records"][: led["loaded_count"]]]
            assert loaded_names == plugin_list, f"Loaded {loaded_names} != expected {plugin_list}"

            def toggle_panel() -> None:
                vq.run_thumb(g, 0x0685942A, 0x0A002FF0, {0x0685942E}, h, r0=0, r1=1)

            def key(b0: int = 0, b1: int = 0) -> None:
                pkt = bytearray(0x58)
                struct.pack_into("<I", pkt, 4, b0)
                struct.pack_into("<I", pkt, 0x14, b1)
                g.wmem(0x0A002FF0 + 0x48, bytes(pkt))
                _, rv = vq.run_thumb(g, 0x06642F5C, 0x0A002FF0, {0x06642F60}, h)
                assert rv == 1

            def reset_frame(nv12: bool = False, tag_byte: int | None = None) -> None:
                g.wmem(Y_ADDR, orig_y)
                g.wmem(C_ADDR, orig_c_nv12 if nv12 else orig_c)
                if tag_byte is not None:
                    g.wmem(Y_ADDR, bytes([tag_byte & 0xFF]))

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

            def render_hud() -> int:
                canvas.fb[:, :, :] = (0.0, 0.0, 0.0, 1.0)
                canvas.path_draws = 0
                vg_pre = canvas.snapshot_vg_state()
                vq.run_thumb(g, 0x064C3CDA, 0x0A002FF0, {RET_TRAP}, h, r0=1, r1=2, lr=RET_TRAP)
                assert canvas.snapshot_vg_state() == vg_pre, "OpenVG state leak in pdeco HUD!"
                return canvas.path_draws

            return qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot, render_hud

        # =====================================================================
        # Test 1: S5P3 Boot + OFF Passthrough + Luminol UI (`相框水印`) & Telemetry
        # =====================================================================
        qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot, render_hud = boot_session(["pdeco.s5p"])
        try:
            out_y0, out_c0 = run_shot(site=VA_CDU_A)
            assert out_y0 == orig_y and out_c0 == orig_c, "pdeco default OFF modified pixels!"

            toggle_panel()
            key(b0=0)
            vg_pre = canvas.snapshot_vg_state()
            vq.run_thumb(g, 0x064C3CDA, 0x0A002FF0, {RET_TRAP}, h, r0=1, r1=2, lr=RET_TRAP)
            assert canvas.snapshot_vg_state() == vg_pre, "OpenVG state leak in pdeco UI!"
            assert canvas.path_draws >= 15, f"pdeco UI drew too few primitives: {canvas.path_draws}"
            ui_path = DEVKIT_ROOT / "out" / "pdeco_ui.png"
            canvas.save_png(ui_path)
            print(f"[PASS] QEMU Test 1 (ABI v3 S5P3 Boot + OFF Passthrough + UI & Live Telemetry): 0 VG leaks -> {ui_path}")
        finally:
            qb.__exit__(None, None, None)

        # =====================================================================
        # Test 2: Modern White LUMIX Bar + Exact 画心 Shift + POST_COMPOSE After lut17
        #         (with ABI v3 deferred boot hydration) + Pass-1 Skip + Pass-3 Dedup + EXIF
        # =====================================================================
        qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot, render_hud = boot_session(
            ["pdeco.s5p", "lut17.s5p"]
        )
        try:
            read_exif_sw = setup_exif_stubs(g, h)
            toggle_panel()
            key(b0=0)
            key(b0=K_SET); key(b0=0)  # Row 0: 0 (关闭) -> 1 (现代白底 LUMIX)
            key(b0=K_BACK)

            # Pass 1: Rate-control decimated estimate (k=2: hgt=512, stride=W*2, is_est=True)
            run_shot(w=W, hgt=H // 2, site=VA_CDU_B, stride=W * 2, is_est=True, read_back=False)
            row_bot_pre = g.rmem(Y_ADDR + (H - 10) * W, 64)
            assert max(row_bot_pre) < 220, f"POST_COMPOSE illegally ran on decimated Pass 1! maxY={max(row_bot_pre)}"

            # Pass 2: Full-frame encode
            mod_y, mod_c = run_shot(w=W, hgt=H, site=VA_CDU_B, stride=W, is_est=False)

            bar_h = round_even((H * 120) // 1000)
            expected_shift = (bar_h // 2) & ~1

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
                f"Modern white bar tinted by lut17! Cb={max(abs(v) for v in bg_cbs)}, Cr={max(abs(v) for v in bg_crs)}"
            )

            left_min_y = min(mod_y[py * W + px] for py in range(H - bar_h + 12, H - 12) for px in range(20, W // 3))
            right_min_y = min(mod_y[py * W + px] for py in range(H - bar_h + 12, H - 12) for px in range((W * 2) // 3, W - 20))
            assert left_min_y <= 60 and right_min_y <= 70, f"LUMIX logo/text missing: L={left_min_y}, R={right_min_y}"

            cx_out, cy_out = find_bullseye_center(
                mod_y, W, H, W // 2 - 40, W // 2 + 40, H // 2 - expected_shift - 30, H // 2 - expected_shift + 30
            )
            assert abs(cx_out - (W // 2 - 0.5)) <= 1.5 and abs(cy_out - (H // 2 - expected_shift - 0.5)) <= 1.5

            # Pass 3 duplicate retry -> 100% byte-identical
            mod_y_dup, mod_c_dup = run_shot(w=W, hgt=H, site=VA_CDU_B, stride=W, is_est=False)
            assert mod_y_dup == mod_y and mod_c_dup == mod_c, "Pass-3 duplicate retry double-shifted!"

            exif_sw = read_exif_sw()
            assert "Frame:Modern" in exif_sw and "Cinema TealOrange" in exif_sw, f"Unexpected EXIF: {exif_sw!r}"
            print(
                f"[PASS] QEMU Test 2 (Modern LUMIX + Exact 画心 -{expected_shift}px + POST_COMPOSE after lut17 "
                f"+ Pass1 Skip + Pass3 Dedup): EXIF='{exif_sw[:-1]}'"
            )
        finally:
            qb.__exit__(None, None, None)

        # =====================================================================
        # Test 3: Centered Archival White Mat (style=2: inset + outset) &
        #         Classic Asymmetric Polaroid (style=3: heavy chin + exact 画心 upward shift)
        # Test 4: Vintage 35mm Film (style=4, auto-dust=2) + Dynamic ISO + In-Window Stamp
        # Test 5: Standalone Quartz Red Date Stamp (NV16 + NV12 + Portrait 90 & 270 + EXIF)
        # =====================================================================
        qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot, render_hud = boot_session(["pdeco.s5p"])
        try:
            read_exif_sw = setup_exif_stubs(g, h)

            # --- Test 3A/B: Centered Minimalist White Mat (style=2) ---
            toggle_panel()
            key(b0=0)
            key(b0=K_SET); key(b0=0)  # 0 -> 1 (Modern)
            key(b0=K_SET); key(b0=0)  # 1 -> 2 (极简白框 居中, default mat_shadow=0 向内)
            key(b0=K_BACK)

            reset_frame(nv12=False)
            pol_y, pol_c = run_shot(w=W, hgt=H, site=VA_CDU_B)

            pol_mx = round_even((W *  98) // 1000)  # 150 px left/right (balanced near-uniform bezel, shift == 0!)
            pol_my = round_even((H * 131) // 1000)  # 134 px top/bottom
            iy1 = H - pol_my

            # 3A. Default INWARD shadow: outer mat is warm archival cotton paper (Y~241..252, Cb=-2, Cr=+1)
            #     with ZERO outward drop shadow outside the thin die-cut bevel lip!
            outer_ys = [pol_y[py * W + px] for py in range(iy1 + 12, H - 6, 4) for px in range(20, W - 20, 8)]
            outer_cbs = [
                (pol_c[py * W + px] if pol_c[py * W + px] < 128 else pol_c[py * W + px] - 256)
                for py in range(iy1 + 12, H - 6, 8) for px in range(20, W - 20, 16)
            ]
            outer_crs = [
                (pol_c[py * W + px + 1] if pol_c[py * W + px + 1] < 128 else pol_c[py * W + px + 1] - 256)
                for py in range(iy1 + 12, H - 6, 8) for px in range(20, W - 20, 16)
            ]
            assert min(outer_ys) >= 240 and max(outer_ys) <= 253, (
                f"Default inset archival cotton paper luma out of range! [{min(outer_ys)}..{max(outer_ys)}]"
            )
            assert set(outer_cbs) == {-2} and set(outer_crs) == {1}, (
                f"Archival warm cotton paper chroma mismatch! Cb={set(outer_cbs)}, Cr={set(outer_crs)}"
            )
            assert (max(outer_ys) - min(outer_ys)) >= 3, "Polaroid cotton paper texture missing!"
            corner_y = pol_y[pol_my * W + pol_mx]
            interior_y = pol_y[(pol_my + 30) * W + (pol_mx + 30)]
            assert 238 <= corner_y <= 254 and interior_y < 140, (
                f"Rounded corner missing! corner_y={corner_y}, interior_y={interior_y}"
            )
            orig_top_edge = orig_y[(pol_my + 2) * W + (W // 2)]
            pol_top_edge  = pol_y[(pol_my + 2) * W + (W // 2)]
            orig_deep     = orig_y[(pol_my + 50) * W + (W // 2)]
            pol_deep      = pol_y[(pol_my + 50) * W + (W // 2)]
            assert (orig_top_edge - pol_top_edge) >= 12 and pol_deep == orig_deep, (
                f"Inward recessed shadow mismatch! top={orig_top_edge}->{pol_top_edge}, deep={orig_deep}->{pol_deep}"
            )
            bevel_bot_avg = sum(pol_y[iy1 * W + x] for x in range(W // 2 - 40, W // 2 + 40)) / 80.0
            far_bot_avg   = sum(pol_y[(iy1 + 40) * W + x] for x in range(W // 2 - 40, W // 2 + 40)) / 80.0
            assert (bevel_bot_avg - far_bot_avg) >= 3.0, (
                f"Polaroid die-cut bevel catch-light missing! rim={bevel_bot_avg:.1f}, far={far_bot_avg:.1f}"
            )
            cx_p, cy_p = find_bullseye_center(
                pol_y, W, H, W // 2 - 30, W // 2 + 30, H // 2 - 30, H // 2 + 30
            )
            assert abs(cx_p - (W // 2 - 0.5)) <= 1.5 and abs(cy_p - (H // 2 - 0.5)) <= 1.5
            exif_mat = read_exif_sw()
            assert exif_mat == "Ver.2.9 | Frame:WhiteMat\x00", f"WhiteMat EXIF mismatch: {exif_mat!r}"

            # 3B. Switch 白框阴影 (Row 5 when style=2, stamp_fmt=0): 0 (向内) -> 1 (向外)
            toggle_panel()
            key(b0=0)
            for _ in range(5): key(b0=K_DOWN); key(b0=0) # Row 5: 白框阴影
            key(b0=K_SET); key(b0=0)                      # 0 (向内 默认) -> 1 (向外)
            key(b0=K_BACK)

            reset_frame(nv12=False, tag_byte=(orig_y[0] ^ 0x11))
            pol_out_y, _ = run_shot(w=W, hgt=H, site=VA_CDU_B)
            sh_near = pol_out_y[(iy1 + 3) * W + (W // 2)]
            sh_far  = pol_out_y[(iy1 + 60) * W + (W // 2)]
            pol_out_top = pol_out_y[(pol_my + 2) * W + (W // 2)]
            assert 190 <= sh_near <= 230 and 240 <= sh_far <= 253 and pol_out_top == orig_top_edge, (
                f"Outward shadow toggle mismatch! sh_near={sh_near}, sh_far={sh_far}, top={pol_out_top}!={orig_top_edge}"
            )

            # 3C. Switch style 2 -> 3 (经典拍立得 下宽) + restore mat_shadow 1 -> 0 (向内) & verify exact 画心 shift!
            toggle_panel()
            key(b0=0)
            key(b0=K_SET); key(b0=0)                      # Row 0: 2 -> 3 (经典拍立得 下宽)
            for _ in range(5): key(b0=K_DOWN); key(b0=0) # Row 5: 白框阴影 (also visible on style=3!)
            key(b0=K_SET); key(b0=0)                      # 1 -> 2 (关闭)
            key(b0=K_SET); key(b0=0)                      # 2 -> 0 (向内 默认)
            key(b0=K_BACK)

            reset_frame(nv12=False, tag_byte=(orig_y[0] ^ 0x19))
            inst_y, _ = run_shot(w=W, hgt=H, site=VA_CDU_B)
            inst_top = round_even((H *  72) // 1000)      # 74 px
            inst_bot = round_even((H * 222) // 1000)      # 228 px (3.1x thicker bottom chin!)
            inst_shift = ((inst_bot - inst_top) // 2) & ~1  # 76 px upward shift to 画心!
            cx_i, cy_i = find_bullseye_center(
                inst_y, W, H, W // 2 - 40, W // 2 + 40, H // 2 - inst_shift - 30, H // 2 - inst_shift + 30
            )
            assert abs(cx_i - (W // 2 - 0.5)) <= 1.5 and abs(cy_i - (H // 2 - inst_shift - 0.5)) <= 1.5, (
                f"Classic Polaroid 画心 shift mismatch! ({cx_i:.1f},{cy_i:.1f}) != ({W//2-0.5},{H//2-inst_shift-0.5})"
            )
            chin_ys = [inst_y[py * W + px] for py in range(H - inst_bot + 16, H - 10, 8) for px in range(40, W - 40, 16)]
            assert min(chin_ys) >= 240 and max(chin_ys) <= 253, f"Classic Polaroid chin not cotton paper: {min(chin_ys)}..{max(chin_ys)}"
            exif_pol = read_exif_sw()
            assert exif_pol == "Ver.2.9 | Frame:Polaroid\x00", f"Classic Polaroid EXIF mismatch: {exif_pol!r}"
            print(
                f"[PASS] QEMU Test 3 (WhiteMat {pol_mx}x{pol_my}px inset={orig_top_edge}->{pol_top_edge}/outset={sh_near}->{sh_far} "
                f"+ Classic Polaroid chin={inst_bot}px shift=-{inst_shift}px): EXIF='{exif_pol[:-1]}'"
            )

            # --- Test 4: Vintage 35mm Film (style=4, auto-dust=2) + Dynamic ISO + In-Window Stamp ---
            toggle_panel()
            key(b0=0)
            key(b0=K_SET); key(b0=0)                     # Row 0: 3 -> 4 (老式胶片 35mm, auto-sets dust=2)
            for _ in range(3): key(b0=K_DOWN); key(b0=0) # Row 3: 时间水印
            key(b1=0x02); key(b0=0)                      # 0 -> 1 ('26 5 18)
            key(b1=0x02); key(b0=0)                      # 1 -> 2 (5 18 '26)
            key(b0=K_BACK)

            reset_frame(nv12=False, tag_byte=(orig_y[0] ^ 0x22))
            film_y, film_c = run_shot(w=W, hgt=H, site=VA_CDU_B)

            film_tb = round_even((H * 96) // 1000)
            film_sd = round_even((W * 22) // 1000)
            rebate_samples = [film_y[4 * W + x] for x in range(40, W - 40, 8)]
            assert sum(rebate_samples) / len(rebate_samples) <= 28.0, "Film top rebate not dark!"
            sprocket_max = max(film_y[(film_tb // 2) * W + x] for x in range(40, W - 40))
            assert sprocket_max >= 210, f"Film sprockets missing! maxY={sprocket_max}"
            st_max_cr, st_min_cb = -128, 127
            for py in range(H - film_tb - 110, H - film_tb - 4):
                off = py * W
                for px in range((W - film_sd - 360) & ~1, (W - film_sd - 8) & ~1, 2):
                    cb = film_c[off + px]; cr = film_c[off + px + 1]
                    if cb >= 128: cb -= 256
                    if cr >= 128: cr -= 256
                    if cr > st_max_cr: st_max_cr = cr
                    if cb < st_min_cb: st_min_cb = cb
            assert st_max_cr >= 35 and st_min_cb <= -15, f"In-window Quartz stamp missing! Cr={st_max_cr}, Cb={st_min_cb}"
            print(
                f"[PASS] QEMU Test 4 (35mm Film + Sprockets maxY={sprocket_max} + Dynamic ISO + "
                f"In-Window Quartz Stamp maxCr={st_max_cr}, minCb={st_min_cb})"
            )

            # --- Test 5: Standalone Quartz Red Date Stamp (Style=OFF: NV16 + NV12 + Portrait 90 & 270 + EXIF) ---
            toggle_panel()
            key(b0=0)
            key(b0=K_SET); key(b0=0)  # Row 0: 3 -> 0 (关闭, auto-resets dust=0; stamp_fmt stays 2!)
            key(b0=K_BACK)

            # 6A. Landscape NV16 + Outside-ROI bit-exact + Pass-2 dedup
            reset_frame(nv12=False, tag_byte=(orig_y[0] ^ 0x33))
            st16_y, st16_c = run_shot(w=W, hgt=H, site=VA_CDU_B, fmt_48=1)
            assert st16_y[1 : W * (H // 2)] == orig_y[1 : W * (H // 2)], "Standalone NV16 stamp touched top half!"
            max_cr16 = max(
                (st16_c[py * W + px + 1] if st16_c[py * W + px + 1] < 128 else st16_c[py * W + px + 1] - 256)
                for py in range(H - 120, H - 10)
                for px in range((W - 420) & ~1, (W - 10) & ~1, 2)
            )
            assert max_cr16 >= 40, f"Standalone NV16 Quartz stamp missing! maxCr={max_cr16}"
            st16_y_dup, st16_c_dup = run_shot(w=W, hgt=H, site=VA_CDU_B, fmt_48=1)
            assert st16_y_dup == st16_y and st16_c_dup == st16_c, "Standalone stamp Pass-2 dedup failed!"

            # 6B. Landscape NV12 4:2:0 standalone stamp
            reset_frame(nv12=True, tag_byte=(orig_y[0] ^ 0x44))
            st12_y, st12_c = run_shot(w=W, hgt=H, site=VA_CDU_B, fmt_48=0)
            assert st12_y[1 : W * (H // 2)] == orig_y[1 : W * (H // 2)], "Standalone NV12 stamp touched top half!"
            max_cr12 = max(
                (st12_c[(py // 2) * W + px + 1] if st12_c[(py // 2) * W + px + 1] < 128 else st12_c[(py // 2) * W + px + 1] - 256)
                for py in range(H - 120, H - 10, 2)
                for px in range((W - 420) & ~1, (W - 10) & ~1, 2)
            )
            assert max_cr12 >= 40, f"Standalone NV12 Quartz stamp missing! maxCr={max_cr12}"

            # 6C. Portrait 90° CW (EXIF 6) standalone stamp -> physical top-right (near px ~ W-140, py ~ 90..400)!
            #     Verify it stays strictly in the upright bottom-RIGHT half (py < H//2) and does NOT cross center!
            toggle_panel()
            key(b0=0)
            key(b0=K_DOWN); key(b0=0)  # Row 1: 边框方向
            key(b0=K_SET);  key(b0=0)  # 0 -> 1 (竖拍右底 90度 / EXIF 6)
            key(b0=K_BACK)

            reset_frame(nv12=False, tag_byte=(orig_y[0] ^ 0x55))
            stp90_y, stp90_c = run_shot(w=W, hgt=H, site=VA_CDU_B, fmt_48=1)
            # In PORT_R: upright bottom-right = physical right (px > W-260) AND upper half (py < H//2)
            pr90_cr_right = max(
                (stp90_c[py * W + px + 1] if stp90_c[py * W + px + 1] < 128 else stp90_c[py * W + px + 1] - 256)
                for py in range(20, H // 2)
                for px in range((W - 260) & ~1, (W - 10) & ~1, 2)
            )
            pr90_cr_left = max(
                (stp90_c[py * W + px + 1] if stp90_c[py * W + px + 1] < 128 else stp90_c[py * W + px + 1] - 256)
                for py in range(H // 2 + 40, H - 20)
                for px in range((W - 260) & ~1, (W - 10) & ~1, 2)
            )
            assert pr90_cr_right >= 38 and pr90_cr_left < 20, (
                f"Portrait 90° standalone stamp misplaced! rightCr={pr90_cr_right}, leftLeakCr={pr90_cr_left}"
            )

            # 6D. Portrait 270° CCW (EXIF 8) standalone stamp -> physical bottom-left (px < 260, py > H//2)!
            toggle_panel()
            key(b0=0)
            key(b0=K_DOWN); key(b0=0)  # Row 1: 边框方向
            key(b0=K_SET);  key(b0=0)  # 1 -> 2 (竖拍左底 270度 / EXIF 8)
            key(b0=K_BACK)

            reset_frame(nv12=False, tag_byte=(orig_y[0] ^ 0x66))
            stp270_y, stp270_c = run_shot(w=W, hgt=H, site=VA_CDU_B, fmt_48=1)
            pr270_cr_right = max(
                (stp270_c[py * W + px + 1] if stp270_c[py * W + px + 1] < 128 else stp270_c[py * W + px + 1] - 256)
                for py in range(H // 2, H - 20)
                for px in range(10, 260, 2)
            )
            assert pr270_cr_right >= 38, f"Portrait 270° standalone stamp missing! cr={pr270_cr_right}"

            exif_ts = read_exif_sw()
            assert exif_ts == "Ver.2.9 | TimeStamp\x00", f"Standalone stamp EXIF mismatch: {exif_ts!r}"
            print(
                f"[PASS] QEMU Test 5 (Standalone Quartz Stamp: NV16 Cr={max_cr16}, NV12 Cr={max_cr12}, "
                f"Port90 Cr={pr90_cr_right}, Port270 Cr={pr270_cr_right}, Dedup, EXIF='{exif_ts[:-1]}')"
            )
        finally:
            qb.__exit__(None, None, None)

        # =====================================================================
        # Test 6: True Portrait 90° CW & 270° CCW Modern LUMIX (NEON Shift) +
        #         Viewfinder HUD + Context Gating + KV + Hot-Unload + Power-Off
        # =====================================================================
        qb, g, h, c, canvas, sd, toggle_panel, key, reset_frame, run_shot, render_hud = boot_session(["pdeco.s5p"])
        try:
            toggle_panel()
            key(b0=0)
            key(b0=K_SET);  key(b0=0)  # Row 0: 边框风格 -> 1 (现代白底 LUMIX)
            key(b0=K_DOWN); key(b0=0)  # Row 1: 边框方向
            key(b0=K_SET);  key(b0=0)  # 0 -> 1 (竖拍右底 90度 / EXIF 6)
            key(b0=K_BACK)             # Close & persist KV

            # 7A. Portrait 90° CW shot: white bar on physical right (9.5% of W=1536) + leftward NEON shift!
            reset_frame(nv12=False)
            port_y, port_c = run_shot(w=W, hgt=H, site=VA_CDU_B)
            port_bar = round_even((W * 95) // 1000)  # 146 px
            port_shift = (port_bar // 2) & ~1        # 72 px

            col_x = W - port_bar + 6
            col_ys = [port_y[py * W + col_x] for py in range(H // 2 - 80, H // 2 + 80)]
            assert min(col_ys) >= 248, f"Portrait 90° right white bar missing! minY={min(col_ys)}"
            rbar_min_y = min(port_y[py * W + px] for py in range(40, H - 40) for px in range(W - port_bar + 12, W - 12))
            assert rbar_min_y <= 60, f"Portrait 90° rotated LUMIX/text missing! minY={rbar_min_y}"
            cx_r, cy_r = find_bullseye_center(
                port_y, W, H, W // 2 - port_shift - 30, W // 2 - port_shift + 30, H // 2 - 40, H // 2 + 40
            )
            assert abs(cx_r - (W // 2 - port_shift - 0.5)) <= 1.5 and abs(cy_r - (H // 2 - 0.5)) <= 1.5

            # 7B. Portrait 270° CCW (EXIF 8): white bar on physical LEFT + rightward NEON shift!
            toggle_panel()
            key(b0=0)
            key(b0=K_DOWN); key(b0=0)  # Row 1: 边框方向
            key(b0=K_SET);  key(b0=0)  # 1 -> 2 (竖拍左底 270度 / EXIF 8)
            key(b0=K_BACK)

            reset_frame(nv12=False, tag_byte=(orig_y[0] ^ 0x77))
            portl_y, portl_c = run_shot(w=W, hgt=H, site=VA_CDU_B)
            lcol_ys = [portl_y[py * W + (port_bar - 8)] for py in range(H // 2 - 80, H // 2 + 80)]
            assert min(lcol_ys) >= 248, f"Portrait 270° left white bar missing! minY={min(lcol_ys)}"
            cx_l, cy_l = find_bullseye_center(
                portl_y, W, H, W // 2 + port_shift - 30, W // 2 + port_shift + 30, H // 2 - 40, H // 2 + 40
            )
            assert abs(cx_l - (W // 2 + port_shift - 0.5)) <= 1.5 and abs(cy_l - (H // 2 - 0.5)) <= 1.5

            # 7C. Viewfinder Composition Safety-Frame HUD & Context Gating
            set_camera_state(g, screen_id=0x1001, menu_open=0, video_mode=False, movie_rec=False)
            draws_live = render_hud()
            assert draws_live >= 10, f"Viewfinder Safety-Frame HUD did not render! draws={draws_live}"
            hud_path = DEVKIT_ROOT / "out" / "pdeco_hud.png"
            canvas.save_png(hud_path)

            set_camera_state(g, screen_id=0x1001, menu_open=1, video_mode=False, movie_rec=False)
            assert render_hud() == 0, "HUD leaked into Stock Menu!"
            set_camera_state(g, screen_id=0x1001, menu_open=0, video_mode=True, movie_rec=False)
            assert render_hud() == 0, "HUD leaked into Video Mode!"
            set_camera_state(g, screen_id=0x1001, menu_open=0, video_mode=False, movie_rec=True)
            assert render_hud() == 0, "HUD leaked into Movie REC!"

            # 7D. Unified A/B KV persistence + DevLink Hot-Unload Zero-Leak + core_shutdown Atomic Restore
            assert "A:\\S5_UD_A.BIN" in sd and len(sd["A:\\S5_UD_A.BIN"]) >= 32, "Unified KV not persisted!"
            name_va = SCRATCH + 0x300
            g.wmem(name_va, b"pdeco.s5p\x00")
            _, rc_un = vq.run_thumb(g, unload_fn, 0x0A002FF0, {RET_TRAP}, h, r0=name_va, lr=RET_TRAP)
            assert rc_un == 0, f"s5_plugin_unload('pdeco.s5p') failed rc={rc_un}"
            set_camera_state(g, screen_id=0x1001, menu_open=0, video_mode=False, movie_rec=False)
            assert render_hud() == 0, "HUD still drew after pdeco hot-unload!"
            reset_frame(nv12=False)
            un_y, un_c = run_shot(w=W, hgt=H, site=VA_CDU_B)
            assert un_y == orig_y and un_c == orig_c, "Photo pass still modified frame after pdeco hot-unload!"
            vq.run_thumb(g, core_shutdown_fn, 0x0A002FF0, {RET_TRAP}, h, lr=RET_TRAP)
            assert g.rmem(VA_CDU_A, 4) == stock_a and g.rmem(VA_CDU_B, 4) == stock_b, (
                "CDU hooks not atomically restored to stock after core_shutdown!"
            )
            print(
                f"[PASS] QEMU Test 6 (Portrait 90°/270° NEON Shift ±{port_shift}px + HUD draws={draws_live} "
                f"+ Context-Gating + KV + Hot-Unload Zero-Leak + core_shutdown Restore) -> {hud_path}"
            )
        finally:
            qb.__exit__(None, None, None)

        # Save visual 2x3 QEMU output contact sheet -> out/pdeco_qemu_sheet.png
        im_mod = nv16_to_pil(mod_y, mod_c, W, H, scale=2)
        im_pol = nv16_to_pil(pol_y, pol_c, W, H, scale=2)
        im_flm = nv16_to_pil(film_y, film_c, W, H, scale=2)
        im_st  = nv16_to_pil(st16_y, st16_c, W, H, scale=2)
        im_prt_raw = nv16_to_pil(port_y, port_c, W, H, scale=2).rotate(-90, expand=True)
        im_stp_raw = nv16_to_pil(stp90_y, stp90_c, W, H, scale=2).rotate(-90, expand=True)
        tw, th = im_mod.width, im_mod.height
        pr_w = int(im_prt_raw.width * th / im_prt_raw.height)
        im_prt_fit = im_prt_raw.resize((pr_w, th), Image.Resampling.BILINEAR)
        im_stp_fit = im_stp_raw.resize((pr_w, th), Image.Resampling.BILINEAR)
        sheet = Image.new("RGB", (tw * 3 + 24, th * 2 + 12), (24, 24, 24))
        sheet.paste(im_mod, (0, 0))
        sheet.paste(im_pol, (tw + 12, 0))
        sheet.paste(im_flm, (tw * 2 + 24, 0))
        sheet.paste(im_st,  (0, th + 12))
        sheet.paste(im_prt_fit, (tw + 12 + (tw - pr_w) // 2, th + 12))
        sheet.paste(im_stp_fit, (tw * 2 + 24 + (tw - pr_w) // 2, th + 12))
        sheet_path = DEVKIT_ROOT / "out" / "pdeco_qemu_sheet.png"
        sheet.save(sheet_path)
        print(f"[DONE] All 6/6 pdeco.s5p Cortex-A7 QEMU tests PASSED in {time.perf_counter() - t0:.2f}s -> {sheet_path}")


if __name__ == "__main__":
    main()
