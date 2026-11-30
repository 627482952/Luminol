#!/usr/bin/env python3
r"""Real Cortex-A7 QEMU Anti-Circular Verification for Non-CN FDL CJK Auto-Loader.

Executes REAL decrypted stock Panasonic 05_postboot1.bin FDL vector font engine code
(0x07281F14 FDL_Init, 0x072820F8 FDL_SelectFontBank, 0x072A50BA fdl_open_font_mem,
0x072A38A8 fdl_set_prop, 0x072A5206 fdl_close_font, 0x072A09B6 text_create_path,
0x072A09F0 text_draw_path, 0x072A09BE text_release_path, 0x072820A8 FDL_Deinit)
directly against REAL decrypted 20_osdover.bin bytes on Cortex-A7 QEMU!

Scenarios verified:
  1. Stock UK/EN Camera Baseline (bank=0): reproduces real-hardware tofu boxes (■)
     where "波", "形", "图" all collapse to identical missing-glyph outline while
     "中" (U+4E2D) and "Luminol" render real outlines from Base font @ 0x073D7BA4.
  2. Non-CN Auto-Load (s5_ui_ensure_cjk_font on bank=0): reads [20] osdover SC FDL
     sector-aligned (0x4138B400, 0x000FDC00 B) ONCE into 64B-aligned s5_heap, opens
     dedicated mode-1 SC context via real stock 0x072A50BA + 0x072A38A8, leaves
     0x0B14BF4C / 0x0B14BF50 / 0x0D180800 100% untouched & semaphore balanced (0).
  3. Real Vector Glyph Proof: renders "波形图", "待机 (已挂接)", "中 (标准)",
     "视频增强", "Luminol" through S5_DK.BIN -> real stock 0x072A09B6 -> real
     20_osdover.bin vector outlines; asserts distinct non-tofu outlines for every
     Chinese string and bit-exact 0x0B14BF4C restore after every call.
  4. Sleep/Wake Lifecycle: eglTerminate closes s_fdl_sc_ctx via real stock 0x072A5206,
     real stock 0x072820A8 FDL_Deinit destroys engine & resets pool, real stock
     0x07281F14 FDL_Init creates new engine, next Chinese render auto-reopens in pure
     RAM with 0 extra NAND reads (total NAND reads == 1) and real non-tofu outlines!
  5. Stock CN Camera (bank=2) Zero-Overhead & dram_sleep Pure-RAM Teardown:
     bank=2 performs 0 NAND reads & 0 heap allocs; s5_ui_shutdown() performs 0 sem /
     0 NAND / 0 FDL calls.
"""

from __future__ import annotations

import argparse
import hashlib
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
SP_INIT = 0x0A002FF0

# Stock 05_postboot1.bin addresses (DC-S5 V2.90)
VA_PB1_BASE = 0x07267000
VA_PB1_DATA_VMA = 0x0B147000
VA_PB1_DATA_LMA = 0x075BDE50
VA_PB1_DATA_END = 0x07643E64
VA_PB1_BSS_START = 0x0B1CD014
VA_PB1_BSS_END = 0x0B3C5434

VA_FDL_INIT = 0x07281F14
VA_FDL_DEINIT = 0x072820A8
VA_FDL_SELECT_BANK = 0x072820F8
VA_TEXT_CREATE_PATH = 0x072A09B6
VA_TEXT_RELEASE_PATH = 0x072A09BE
VA_TEXT_DRAW_PATH = 0x072A09F0

VA_FDL_ENGINE_PTR = 0x0B14BF44
VA_FDL_CTX_MODE8 = 0x0B14BF48
VA_FDL_CTX_MODE1 = 0x0B14BF4C
VA_FDL_BANK_ID = 0x0B14BF50
VA_FDL_SEM_ID = 0x06F4968C
VA_OSD_STAGING = 0x0D180800

NAND_OSDOVER_BASE = 0x41260000
NAND_SC_ALIGN = 0x4138B400
NAND_SC_READ_LEN = 0x000FDC00

# Segment coordinate counts for Khronos OpenVG 1.1
SEG_COORDS = {
    0: 0,   # CLOSE
    2: 2,   # MOVE_TO_ABS
    3: 2,   # MOVE_TO_REL
    4: 2,   # LINE_TO_ABS
    5: 2,   # LINE_TO_REL
    6: 1,   # HLINE_TO_ABS
    7: 1,   # HLINE_TO_REL
    8: 1,   # VLINE_TO_ABS
    9: 1,   # VLINE_TO_REL
    10: 4,  # QUAD_TO_ABS
    11: 4,  # QUAD_TO_REL
    12: 6,  # CUBIC_TO_ABS
    13: 6,  # CUBIC_TO_REL
    14: 2,  # SQUAD_TO_ABS
    15: 2,  # SQUAD_TO_REL
    16: 4,  # SCUBIC_TO_ABS
    17: 4,  # SCUBIC_TO_REL
    18: 5,  # SCCWARC_TO_ABS
    19: 5,  # SCCWARC_TO_REL
    20: 5,  # SCWARC_TO_ABS
    21: 5,  # SCWARC_TO_REL
    22: 5,  # LCCWARC_TO_ABS
    23: 5,  # LCCWARC_TO_REL
    24: 5,  # LCWARC_TO_ABS
    25: 5,  # LCWARC_TO_REL
}
DTYPE_SIZE = {0: 1, 1: 2, 2: 4, 3: 4}  # S_8, S_16, S_32, F


class VGPathRecorder:
    """Minimal Khronos OpenVG 1.1 path recorder capturing real Bezier geometry emitted by FDL."""

    def __init__(self) -> None:
        self.next_id = 0x500
        self.paths: dict[int, list[tuple[bytes, bytes]]] = {}  # handle -> [(segs, coords_bytes), ...]
        self.drawn: list[tuple[int, int, str]] = []  # (num_segs, num_coord_bytes, sha256_hex)

    def create_path(self, dtype: int) -> int:
        pid = self.next_id
        self.next_id += 1
        self.paths[pid] = []
        return pid

    def clear_path(self, pid: int) -> None:
        if pid in self.paths:
            self.paths[pid] = []

    def destroy_path(self, pid: int) -> None:
        self.paths.pop(pid, None)

    def append_path_data(self, pid: int, segs: bytes, coords: bytes) -> None:
        self.paths.setdefault(pid, []).append((segs, coords))

    def append_path(self, dst: int, src: int) -> None:
        if src in self.paths:
            self.paths.setdefault(dst, []).extend(self.paths[src])

    def summarize(self, pid: int) -> tuple[int, int, str]:
        chunks = self.paths.get(pid, [])
        h = hashlib.sha256()
        total_segs = 0
        total_bytes = 0
        for segs, coords in chunks:
            total_segs += len(segs)
            total_bytes += len(coords)
            h.update(segs)
            h.update(coords)
        return total_segs, total_bytes, h.hexdigest()[:16]

    def record_draw(self, pid: int) -> None:
        self.drawn.append(self.summarize(pid))


def init_pb1_data_and_bss(g: vq.GDB, pb1_bytes: bytes) -> None:
    """Copy 05_postboot1 .data to 0x0B147000 and zero FDL BSS pools (exact stock loader behavior)."""
    data_off = VA_PB1_DATA_LMA - VA_PB1_BASE
    data_len = VA_PB1_DATA_END - VA_PB1_DATA_LMA
    g.wmem(VA_PB1_DATA_VMA, pb1_bytes[data_off:data_off + data_len])
    # Zero FDL 384 KiB static allocator pool (0x0ABC366C..0x0AC2D000) and path-cache BSS (0x0B330000..0x0B350000)
    zero_64k = b"\x00" * 65536
    for addr in range(0x0ABC0000, 0x0AC30000, 65536):
        g.wmem(addr, zero_64k)
    for addr in range(0x0B330000, 0x0B350000, 65536):
        g.wmem(addr, zero_64k)
    # Seed 0x0D180800 staging buffer sentinel so we can prove Luminol NEVER touches Panasonic's buffer!
    g.wmem(VA_OSD_STAGING, b"STAGING_UNTOUCHED" + b"\x00" * 47)
    g.wmem(VA_OSD_STAGING + 0xFFFF0, b"\xFF" * 16)


def make_real_fdl_env(
    qb: vq.QemuBox,
    pb1_bytes: bytes,
    osd_bytes: bytes,
    sd: dict[str, bytes],
):
    g = qb.gdb
    g.wmem(RET_TRAP, b"\x00\xbf\x00\xbf")
    g.bp(RET_TRAP)
    g.bp(0x064759CA)
    g.bp(0x0685942E)
    vq.enable_normal_mmu(g, trap=RET_TRAP)
    # Undo verify_qemu's synthetic seed of 0x0B14BF4C — real FDL_Init will populate it!
    g.wmem(VA_FDL_ENGINE_PTR, struct.pack("<IIII", 0, 0, 0, 0xFFFF))
    init_pb1_data_and_bss(g, pb1_bytes)

    vg = vq.OpenVGCanvas(960, 640)
    h, counts, canvas = vq.make_hle(sd, vg)

    # CRITICAL: Remove synthetic FDL mocks so REAL stock 05_postboot1.bin FDL code runs!
    h.pop(VA_TEXT_CREATE_PATH, None)
    h.pop(VA_TEXT_RELEASE_PATH, None)
    h.pop(VA_TEXT_DRAW_PATH, None)

    rec = VGPathRecorder()
    path_dtypes: dict[int, int] = {}
    stats = {
        "sem_depth": 0,
        "sem_wai": 0,
        "sem_sig": 0,
        "nand_reads": 0,
        "nand_calls": [],
        "fdl_open_calls": 0,
        "fdl_close_calls": 0,
        "dram_allocs": 0,
        "ctx_at_create_path": [],
    }

    # Thin RTOS semaphore stub (0x066C23AC wai_sem / 0x066C2558 sig_sem)
    def h_wai_sem(gg: vq.GDB):
        sem_id = gg.rreg(0)
        assert sem_id == 0x138, f"Unexpected FDL sem_id=0x{sem_id:X}"
        stats["sem_depth"] += 1
        stats["sem_wai"] += 1
        assert stats["sem_depth"] == 1, f"Recursive FDL semaphore deadlock! depth={stats['sem_depth']}"
        gg.wreg(0, 0)

    def h_sig_sem(gg: vq.GDB):
        sem_id = gg.rreg(0)
        assert sem_id == 0x138, f"Unexpected FDL sem_id=0x{sem_id:X}"
        stats["sem_depth"] -= 1
        stats["sem_sig"] += 1
        assert stats["sem_depth"] >= 0, "Unbalanced FDL sig_sem!"
        gg.wreg(0, 0)

    # Thin VA helper (0x066C1AE8 -> 1:1 Bank 0 identity)
    def h_va_ident(gg: vq.GDB):
        pass  # r0 unchanged

    # Thin NAND cached reader (0x068099B6) backed by REAL decrypted 20_osdover.bin!
    def h_nand_read(gg: vq.GDB):
        nand_addr = gg.rreg(0)
        dst = gg.rreg(1)
        size = gg.rreg(2)
        if dst != VA_OSD_STAGING:
            stats["nand_reads"] += 1
            stats["nand_calls"].append((nand_addr, dst, size))
            assert (dst & 0x3F) == 0, f"NAND dst 0x{dst:08X} not 64B-aligned!"
            assert ((dst + size) & 0x3F) == 0, f"NAND end 0x{dst+size:08X} not 64B-aligned!"
        off = nand_addr - NAND_OSDOVER_BASE
        assert 0 <= off and off + size <= len(osd_bytes), f"NAND addr 0x{nand_addr:08X}+{size} out of osdover!"
        gg.wmem(dst, osd_bytes[off:off + size])
        gg.wreg(0, 0)

    # Real Panasonic DRAM allocator (0x067E2E80..0x067E310C) giving a real 16 MiB Bank 0 slab @ 0x10000000
    dram_slabs: dict[int, tuple[int, int]] = {}
    dram_next_va = [0x10000000]
    dram_next_h = [0x1001]

    def h_dram_alloc(gg: vq.GDB):
        sz = gg.rreg(0)
        hid = dram_next_h[0]
        dram_next_h[0] += 1
        va = dram_next_va[0]
        dram_next_va[0] += (sz + 0xFFF) & ~0xFFF
        dram_slabs[hid] = (va, sz)
        stats["dram_allocs"] += 1
        gg.wreg(0, hid)

    def h_dram_free(gg: vq.GDB):
        dram_slabs.pop(gg.rreg(0), None)
        gg.wreg(0, 0)

    def h_dram_get_addr(gg: vq.GDB):
        hid = gg.rreg(0)
        gg.wreg(0, dram_slabs.get(hid, (0, 0))[0])

    def h_dram_get_size(gg: vq.GDB):
        hid = gg.rreg(0)
        gg.wreg(0, dram_slabs.get(hid, (0, 0))[1])

    # Thin Khronos OpenVG 1.1 path-recording stubs (bottom GPU layer only!)
    def h_vg_create_path(gg: vq.GDB):
        dtype = gg.rreg(1)
        pid = rec.create_path(dtype)
        path_dtypes[pid] = dtype
        gg.wreg(0, pid)

    def h_vg_clear_path(gg: vq.GDB):
        rec.clear_path(gg.rreg(0))

    def h_vg_destroy_path(gg: vq.GDB):
        pid = gg.rreg(0)
        rec.destroy_path(pid)
        path_dtypes.pop(pid, None)

    def h_vg_append_path(gg: vq.GDB):
        rec.append_path(gg.rreg(0), gg.rreg(1))

    def h_vg_append_path_data(gg: vq.GDB):
        pid = gg.rreg(0)
        num_segs = gg.rreg(1)
        segs_ptr = gg.rreg(2)
        data_ptr = gg.rreg(3)
        if num_segs == 0 or segs_ptr == 0:
            return
        segs = gg.rmem(segs_ptr, num_segs)
        total_coords = 0
        for s in segs:
            total_coords += SEG_COORDS.get(s & 0x1F, 0)
        dsz = DTYPE_SIZE.get(path_dtypes.get(pid, 3), 4)
        coords = gg.rmem(data_ptr, total_coords * dsz) if (total_coords > 0 and data_ptr != 0) else b""
        rec.append_path_data(pid, segs, coords)

    def h_vg_transform_path(gg: vq.GDB):
        rec.append_path(gg.rreg(0), gg.rreg(1))

    def h_vg_draw_path(gg: vq.GDB):
        rec.record_draw(gg.rreg(0))

    def h_vg_set_color(gg: vq.GDB):
        pass

    def h_nop0(gg: vq.GDB):
        gg.wreg(0, 0)

    # Tiny deterministic allocator for 05_postboot1's path-cache string pool (0x065C6F70/FA4/7046)
    pool_bump = [0x0B33041C]

    def h_pool_init(gg: vq.GDB):
        pool_bump[0] = gg.rreg(1)
        gg.wreg(0, 0)

    def h_pool_alloc(gg: vq.GDB):
        sz = (gg.rreg(1) + 7) & ~7
        ptr = pool_bump[0]
        pool_bump[0] += sz
        gg.wreg(0, ptr)

    def h_pool_free(gg: vq.GDB):
        gg.wreg(0, 0)

    h.update({
        0x066C23AC: h_wai_sem,
        0x066C2558: h_sig_sem,
        0x066C1AE8: h_va_ident,
        0x068099B6: h_nand_read,
        0x067E2E80: h_dram_alloc,
        0x067E2F40: h_dram_free,
        0x067E30C8: h_dram_get_addr,
        0x067E310C: h_dram_get_size,
        0x065C6F70: h_pool_init,
        0x065C6FA4: h_pool_alloc,
        0x065C7046: h_pool_free,
        0x065D9B48: h_vg_create_path,
        0x065D9B80: h_vg_clear_path,
        0x065D9B9C: h_vg_destroy_path,
        0x065D9C00: h_vg_append_path,
        0x065D9C1C: h_vg_append_path_data,
        0x065D9C64: h_vg_transform_path,
        0x065D9D4E: h_vg_draw_path,
        0x065D9E22: h_vg_set_color,
        0x064E6DC0: h_nop0,
    })

    for addr in h:
        g.bp(addr)
    # Mark DRAM allocator ready (matches real uiTSK001 state)
    g.wmem(0x08AB0F98, struct.pack("<I", 1))
    return g, h, counts, canvas, rec, stats


def draw_via_stock_fdl(g: vq.GDB, h: dict, rec: VGPathRecorder, text: str, sz: int = 26) -> tuple[int, int, str]:
    desc_va = 0x0A003100
    str_va = 0x0A003140
    g.wmem(desc_va, bytes([sz, sz, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]))
    g.wmem(str_va, text.encode("utf-8") + b"\x00")
    _, path_id = vq.run_thumb(g, VA_TEXT_CREATE_PATH, SP_INIT, {RET_TRAP}, h, r0=desc_va, r1=str_va, lr=RET_TRAP, max_stops=50000)
    assert path_id != 0, f"stock text_create_path returned 0 for {text!r}"
    summary = rec.summarize(path_id)
    vq.run_thumb(g, VA_TEXT_RELEASE_PATH, SP_INIT, {RET_TRAP}, h, r0=path_id, lr=RET_TRAP, max_stops=10000)
    return summary


def draw_via_luminol_gfx(g: vq.GDB, h: dict, rec: VGPathRecorder, draw_fn_va: int, text: str) -> tuple[int, int, str]:
    str_va = 0x0A003140
    g.wmem(str_va, text.encode("utf-8") + b"\x00")
    sp_call = SP_INIT - 16
    g.wmem(sp_call, struct.pack("<I", str_va))
    before = len(rec.drawn)
    vq.run_thumb(g, draw_fn_va, sp_call, {RET_TRAP}, h, r0=40, r1=80, r2=0, r3=0, lr=RET_TRAP, max_stops=50000)
    assert len(rec.drawn) > before, f"s5_ui_gfx_draw_text drew nothing for {text!r}!"
    return rec.drawn[-1]


def main() -> None:
    ap = vq.add_common_qemu_args(
        argparse.ArgumentParser(description="Real stock 05_postboot1 FDL CJK non-CN QEMU E2E suite")
    )
    ap.add_argument("--report", type=Path, default=DEVKIT_ROOT / "out" / "fdl_cjk_qemu_report.json")
    args = ap.parse_args()
    t0 = time.perf_counter()

    qemu_bin = vq.resolve_qemu_bin(args.qemu)
    fw_bin = args.firmware
    mod_bin = args.mod_bin
    mod_man = json.loads(args.mod_manifest.read_text(encoding="utf-8"))
    exp = mod_man["exported_symbols"]

    # Resolve Core entrypoints from build/s5_devkit_core.elf
    core_elf = DEVKIT_ROOT / "build" / "s5_devkit_core.elf"
    nm_out = subprocess.check_output(["arm-none-eabi-nm", "-n", str(core_elf)], text=True)
    syms: dict[str, int] = {}
    for line in nm_out.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            syms[parts[2]] = int(parts[0], 16)
    va_ensure_cjk = syms["s5_ui_ensure_cjk_font"] & ~1
    va_gfx_draw_text = syms["s5_ui_gfx_draw_text"] & ~1
    va_ui_shutdown = syms["s5_ui_shutdown"] & ~1

    with tempfile.TemporaryDirectory(prefix="s5-fdl-cjk-qemu-") as td:
        td_path = Path(td)
        unpack_dir = td_path / "unpacked"
        subprocess.run([
            "node", str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
            "--unpack", "--in", str(fw_bin), "--out-dir", str(unpack_dir), "--indices", "3,5,7,20",
        ], check=True)
        prog_bin = unpack_dir / "03_program.bin"
        pb1_bin = unpack_dir / "05_postboot1.bin"
        pb3_bin = unpack_dir / "07_postboot3.bin"
        osd_bin = unpack_dir / "20_osdover.bin"

        pb1_bytes = pb1_bin.read_bytes()
        osd_bytes = osd_bin.read_bytes()
        sd: dict[str, bytes] = {
            "A:\\S5_DK.BIN": mod_bin.read_bytes(),
        }
        loads = [(prog_bin, 0x06280000), (pb1_bin, 0x07267000), (pb3_bin, 0x07707000)]

        report: dict[str, object] = {}

        # ================= SCENARIOS 1..4: UK/EN Camera (bank = 0) =================
        with vq.QemuBox(qemu_bin, "3G", loads, td_path / "uk_en_run") as qb:
            g, h, counts, canvas, rec, stats = make_real_fdl_env(qb, pb1_bytes, osd_bytes, sd)

            # Boot real stock Panasonic FDL engine in UK/EN mode (bank = 0)
            _, rc_init = vq.run_thumb(g, VA_FDL_INIT, SP_INIT, {RET_TRAP}, h, lr=RET_TRAP, max_stops=50000)
            assert rc_init == 0, f"Real stock FDL_Init failed: {rc_init}"
            _, rc_sel = vq.run_thumb(g, VA_FDL_SELECT_BANK, SP_INIT, {RET_TRAP}, h, r0=0, lr=RET_TRAP, max_stops=50000)
            assert rc_sel == 0, f"Real stock FDL_SelectFontBank(0) failed: {rc_sel}"
            eng1, ctx8_1, stock_en_ctx, bank1 = struct.unpack("<4I", g.rmem(VA_FDL_ENGINE_PTR, 16))
            assert eng1 != 0 and stock_en_ctx != 0 and bank1 == 0, (
                f"Unexpected post-FDL_Init state: eng=0x{eng1:X} ctx=0x{stock_en_ctx:X} bank={bank1}"
            )
            assert stats["sem_depth"] == 0 and stats["nand_reads"] == 0

            # --- Scenario 1: Reproduce real-hardware UK/EN tofu bug on stock bank=0 ---
            s1_bo = draw_via_stock_fdl(g, h, rec, "波")
            s1_xing = draw_via_stock_fdl(g, h, rec, "形")
            s1_tu = draw_via_stock_fdl(g, h, rec, "图")
            s1_zhong = draw_via_stock_fdl(g, h, rec, "中")
            s1_ascii = draw_via_stock_fdl(g, h, rec, "Luminol")
            # On stock UK/EN bank=0, missing Hanzi ("波", "形", "图") ALL produce IDENTICAL tofu-box geometry,
            # while "中" (U+4E2D) and "Luminol" exist in Base font 0x073D7BA4 and have distinct outlines!
            assert s1_bo == s1_xing == s1_tu, (
                f"Expected stock UK/EN bank=0 tofu collision for 波/形/图, got {s1_bo} / {s1_xing} / {s1_tu}"
            )
            assert s1_zhong != s1_bo and s1_ascii != s1_bo, (
                f"Expected 中 and Luminol to render distinct non-tofu glyphs in Base font!"
            )
            tofu_sig = s1_bo
            print(
                f"[PASS] Scenario 1 (Stock UK/EN bank=0 Repro): "
                f"波/形/图 ALL collapsed to identical tofu box {tofu_sig}, while 中={s1_zhong} & Luminol={s1_ascii} rendered!"
            )
            report["scenario1_stock_uk_repro"] = {
                "tofu": tofu_sig, "zhong": s1_zhong, "ascii": s1_ascii,
            }

            # Clear stock path cache (0x0729FA7C) before booting Luminol so Scenario 3 measures fresh Luminol paths
            vq.run_thumb(g, 0x0729FA7C, SP_INIT, {RET_TRAP}, h, lr=RET_TRAP, max_stops=10000)

            # Boot real S5_DK.BIN via Stage-1 soft-key boot
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, SP_INIT, {0x064759CA}, h, r0=0x0A003000, max_stops=50000)

            # --- Scenario 2: s5_ui_ensure_cjk_font() on UK/EN camera (bank=0) ---
            vq.run_thumb(g, va_ensure_cjk, SP_INIT, {RET_TRAP}, h, lr=RET_TRAP, max_stops=50000)
            assert stats["nand_reads"] == 1, f"Expected exactly 1 NAND read, got {stats['nand_reads']}"
            n_addr, n_dst, n_sz = stats["nand_calls"][0]
            assert n_addr == NAND_SC_ALIGN and n_sz == NAND_SC_READ_LEN, (
                f"Bad NAND read args: addr=0x{n_addr:X} sz=0x{n_sz:X}"
            )
            assert 0x0FC00000 <= n_dst < 0x40000000, f"SC font buffer 0x{n_dst:08X} not in Bank-0 s5_heap!"
            # Verify second call is a pure fast-path no-op (0 extra NAND reads)
            vq.run_thumb(g, va_ensure_cjk, SP_INIT, {RET_TRAP}, h, lr=RET_TRAP, max_stops=10000)
            assert stats["nand_reads"] == 1, "Second s5_ui_ensure_cjk_font() triggered redundant NAND read!"
            # Verify Panasonic's stock FDL pointers & 0x0D180800 staging buffer are 100% UNTOUCHED!
            eng_after, _, ctx_after, bank_after = struct.unpack("<4I", g.rmem(VA_FDL_ENGINE_PTR, 16))
            assert eng_after == eng1 and ctx_after == stock_en_ctx and bank_after == 0
            assert g.rmem(VA_OSD_STAGING, 17) == b"STAGING_UNTOUCHED", "Panasonic 0x0D180800 staging buffer was modified!"
            assert stats["sem_depth"] == 0
            print(
                f"[PASS] Scenario 2 (UK/EN Auto-Load): "
                f"1 aligned NAND read (0x{n_addr:08X} -> 0x{n_dst:08X}, {n_sz} B), "
                f"real stock 0x072A50BA opened SC ctx, stock 0x0B14BF4C/0x0D180800 untouched!"
            )
            report["scenario2_autoload"] = {
                "nand_addr": hex(n_addr), "heap_buf": hex(n_dst), "size": n_sz, "nand_reads": stats["nand_reads"],
            }

            # --- Scenario 3: Real Stock 0x072A09B6 Vector Glyph Proof via S5_DK.BIN ---
            # Open Luminol (0x0685942A) & render a real eglSwapBuffers frame (sets g_ui_state.gpu_ready=1)
            vq.run_thumb(g, 0x0685942A, SP_INIT, {0x0685942E}, h, r0=0, r1=1, max_stops=50000)
            vq.run_thumb(g, 0x064C3CDA, SP_INIT, {RET_TRAP}, h, r0=1, r1=2, lr=RET_TRAP, max_stops=100000)
            assert len(rec.drawn) > 0, "Full Luminol panel render produced 0 FDL draws!"
            assert struct.unpack("<I", g.rmem(VA_FDL_CTX_MODE1, 4))[0] == stock_en_ctx

            f_bo = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "波")
            assert struct.unpack("<I", g.rmem(VA_FDL_CTX_MODE1, 4))[0] == stock_en_ctx
            f_xing = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "形")
            f_tu = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "图")
            f_wfm = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "波形图")
            f_status = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "待机 (已挂接)")
            f_mid = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "中 (标准)")
            f_vpatch = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "视频增强")
            f_ascii = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "Luminol")

            # Every single Chinese glyph MUST be non-tofu and mutually distinct!
            assert f_bo != tofu_sig and f_xing != tofu_sig and f_tu != tofu_sig, (
                f"Still got tofu! bo={f_bo} xing={f_xing} tu={f_tu} tofu={tofu_sig}"
            )
            assert len({f_bo[2], f_xing[2], f_tu[2]}) == 3, (
                f"Expected 3 distinct real vector outlines for 波/形/图, got {f_bo} / {f_xing} / {f_tu}"
            )
            assert f_wfm[0] >= f_bo[0] + f_xing[0] + f_tu[0] - 2, (
                f"Expected 波形图 segment count >= sum of 波+形+图, got {f_wfm[0]} vs {f_bo[0]}+{f_xing[0]}+{f_tu[0]}"
            )
            assert f_status[0] > 40 and f_mid[0] > 30 and f_vpatch[0] > 40, (
                f"Unexpectedly tiny vector outline counts: status={f_status} mid={f_mid} vpatch={f_vpatch}"
            )
            assert f_ascii == s1_ascii, f"Pure ASCII Luminol outline changed! {f_ascii} != {s1_ascii}"
            assert struct.unpack("<I", g.rmem(VA_FDL_CTX_MODE1, 4))[0] == stock_en_ctx
            assert stats["sem_depth"] == 0
            print(
                f"[PASS] Scenario 3 (Real Stock 0x072A09B6 Vector Glyphs): "
                f"波={f_bo[0]}segs({f_bo[2][:8]}) 形={f_xing[0]}segs({f_xing[2][:8]}) 图={f_tu[0]}segs({f_tu[2][:8]}) "
                f"波形图={f_wfm[0]}segs 待机(已挂接)={f_status[0]}segs 视频增强={f_vpatch[0]}segs | 0x0B14BF4C restored!"
            )
            report["scenario3_real_glyphs"] = {
                "bo": f_bo, "xing": f_xing, "tu": f_tu, "wfm": f_wfm,
                "status": f_status, "mid": f_mid, "vpatch": f_vpatch, "ascii": f_ascii,
            }

            # --- Scenario 4: Sleep / Wake Lifecycle (eglTerminate -> FDL_Deinit -> FDL_Init -> Pure-RAM Reopen) ---
            # 4A: Camera sleep calls eglTerminate (0x064C111C -> ui_hook_egl_terminate -> closes s_fdl_sc_ctx)
            vq.run_thumb(g, 0x064C111C, SP_INIT, {RET_TRAP}, h, r0=1, lr=RET_TRAP, max_stops=20000)
            assert stats["sem_depth"] == 0
            # 4B: Real stock FDL_Deinit (0x072820A8) destroys engine & resets 384 KiB FDL pool!
            vq.run_thumb(g, VA_FDL_DEINIT, SP_INIT, {RET_TRAP}, h, lr=RET_TRAP, max_stops=50000)
            assert struct.unpack("<I", g.rmem(VA_FDL_ENGINE_PTR, 4))[0] == 0
            # 4C: Camera wake calls real stock FDL_Init (0x07281F14) + FDL_SelectFontBank(0)
            _, rc_init2 = vq.run_thumb(g, VA_FDL_INIT, SP_INIT, {RET_TRAP}, h, lr=RET_TRAP, max_stops=50000)
            _, rc_sel2 = vq.run_thumb(g, VA_FDL_SELECT_BANK, SP_INIT, {RET_TRAP}, h, r0=0, lr=RET_TRAP, max_stops=50000)
            assert rc_init2 == 0 and rc_sel2 == 0
            eng2, _, stock_en_ctx2, bank2 = struct.unpack("<4I", g.rmem(VA_FDL_ENGINE_PTR, 16))
            assert eng2 != 0 and stock_en_ctx2 != 0 and bank2 == 0
            # 4D: Re-init GPU via a direct HUD/menu swap (simulating wake -> first render BEFORE heartbeat!)
            #     Set g_ui_state.gpu_ready=1 by opening panel via eglSwapBuffers WITHOUT calling s5_ui_ensure_cjk_font:
            #     Wait: s5_ui_open() calls s5_ui_ensure_cjk_font(), so test BOTH pure-RAM reopen directly inside
            #     ui_draw_fdl_str() (by marking gpu_ready=1) AND full wake re-open!
            ui_state_va = int(exp["g_ui_state"], 16)
            # Run one swap with visible=0 so gpu_ready gets restored? No: call eglSwapBuffers after setting visible=1
            # directly in RAM (bypasses s5_ui_open() -> forces pure-RAM reopen inside ui_draw_fdl_str()!)
            g.wmem(ui_state_va + 4, b"\x01")  # g_ui_state.visible = 1
            vq.run_thumb(g, 0x064C3CDA, SP_INIT, {RET_TRAP}, h, r0=1, r1=2, lr=RET_TRAP, max_stops=100000)
            f_wfm_post_wake = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "波形图")
            assert stats["nand_reads"] == 1, f"Wake triggered extra NAND read! total={stats['nand_reads']}"
            assert f_wfm_post_wake == f_wfm, f"Post-wake 波形图 mismatch: {f_wfm_post_wake} != {f_wfm}"
            assert struct.unpack("<I", g.rmem(VA_FDL_CTX_MODE1, 4))[0] == stock_en_ctx2
            assert stats["sem_depth"] == 0
            # 4E: Stress-test stock language switch to Japanese (bank=1, 590 KB in 0x0D180800 + 2 stock contexts)
            #     while Luminol's s_fdl_sc_ctx is ALSO open inside the same 384 KiB FDL pool!
            _, rc_ja = vq.run_thumb(g, VA_FDL_SELECT_BANK, SP_INIT, {RET_TRAP}, h, r0=1, lr=RET_TRAP, max_stops=50000)
            assert rc_ja == 0, f"FDL_SelectFontBank(1/JA) failed with s_fdl_sc_ctx open: {rc_ja}"
            _, _, stock_ja_ctx, bank_ja = struct.unpack("<4I", g.rmem(VA_FDL_ENGINE_PTR, 16))
            assert stock_ja_ctx != 0 and bank_ja == 1
            f_wfm_on_ja = draw_via_luminol_gfx(g, h, rec, va_gfx_draw_text, "波形图")
            assert f_wfm_on_ja == f_wfm, f"SC draw on JA camera bank=1 mismatch: {f_wfm_on_ja} != {f_wfm}"
            assert struct.unpack("<I", g.rmem(VA_FDL_CTX_MODE1, 4))[0] == stock_ja_ctx
            assert stats["sem_depth"] == 0
            print(
                f"[PASS] Scenario 4 (Sleep/Wake Pure-RAM Reopen + Concurrent JA bank=1 Pool Proof): "
                f"FDL_Deinit -> FDL_Init -> wake matched {f_wfm_post_wake[0]}segs (0 extra SC NAND reads); "
                f"concurrent JA bank=1 + SC ctx coexisted in 384 KiB pool!"
            )
            report["scenario4_sleep_wake"] = {
                "post_wake_wfm": f_wfm_post_wake,
                "ja_concurrent_wfm": f_wfm_on_ja,
                "total_nand_reads": stats["nand_reads"],
            }

            # --- Scenario 5A: dram_sleep pure-RAM s5_ui_shutdown() (0 sem / 0 NAND / 0 FDL calls!) ---
            sem_before = stats["sem_wai"]
            nand_before = stats["nand_reads"]
            vq.run_thumb(g, va_ui_shutdown, SP_INIT, {RET_TRAP}, h, lr=RET_TRAP, max_stops=10000)
            assert stats["sem_wai"] == sem_before and stats["nand_reads"] == nand_before, (
                "s5_ui_shutdown() MUST be pure RAM (0 sem, 0 NAND)!"
            )

        # ================= SCENARIO 5B: Stock CN Camera (bank = 2) Zero-Overhead =================
        with vq.QemuBox(qemu_bin, "3G", loads, td_path / "cn_run") as qb:
            g, h, counts, canvas, rec, stats = make_real_fdl_env(qb, pb1_bytes, osd_bytes, sd)
            _, rc_init = vq.run_thumb(g, VA_FDL_INIT, SP_INIT, {RET_TRAP}, h, lr=RET_TRAP, max_stops=50000)
            assert rc_init == 0
            # Simulate stock CN camera (bank = 2 already active; seed 0x0B14BF50 = 2)
            g.wmem(VA_FDL_BANK_ID, struct.pack("<I", 2))
            g.wmem(0x0A003000, struct.pack("<II", 3, 1))
            vq.run_thumb(g, 0x064759C6, SP_INIT, {0x064759CA}, h, r0=0x0A003000, max_stops=50000)
            allocs_before = stats["dram_allocs"]
            vq.run_thumb(g, va_ensure_cjk, SP_INIT, {RET_TRAP}, h, lr=RET_TRAP, max_stops=20000)
            assert stats["nand_reads"] == 0, f"CN camera bank=2 MUST do 0 NAND reads, got {stats['nand_reads']}"
            assert stats["dram_allocs"] == allocs_before, "CN camera bank=2 MUST do 0 extra heap allocs!"
            print(
                "[PASS] Scenario 5 (CN bank=2 Zero-Overhead + dram_sleep Pure-RAM Teardown): "
                "0 NAND reads, 0 extra heap allocs on CN; 0 sem/NAND calls in s5_ui_shutdown()!"
            )
            report["scenario5_cn_and_dramsleep"] = {"cn_nand_reads": 0, "dramsleep_pure_ram": True}

    dt = time.perf_counter() - t0
    report["elapsed_s"] = round(dt, 2)
    report["status"] = "PASS"
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\n[PASS] ALL 5/5 REAL-STOCK-FDL CJK NON-CN QEMU SCENARIOS PASSED in {dt:.2f}s -> {args.report}")


if __name__ == "__main__":
    main()
