#!/usr/bin/env python3
"""Offline Binary Asset Packer: spektrafilm -> Lumix DC-S5 FAT32 8.3 Binary Pack (A:\\SPK\\).

Packs ALL 20 filming stocks + ALL 8 print media + illuminants/CMFS/dichroics/neutral CC/matrices
into compact, 4-byte-aligned, IEEE-CRC32-protected binary files matching plugins/spktr_inc/spktr_fmt.h:

  out/spk/CORE.SPK          (~6.7 KB)  : Shared spectral tables, matrices, 160 neutral CC, catalog
  out/spk/F01.SPF..F20.SPF  (~29.1 KB) : Per-film spectral data + pre-baked 64x64x3 fp16 tc_lut
  out/spk/P01.SPP..P08.SPP  ( ~5.5 KB) : Per-print spectral data + 256x3 curve + 27-float CDF model

Usage:
  python tools/pack_spektra.py --spektra-src <path/to/spektrafilm> --out-dir out/spk
"""

from __future__ import annotations

import argparse
import math
import os
import struct
import sys
import types
import zlib
from pathlib import Path

import numpy as np

SPK_MAGIC_CORE = 0x434B5053   # "SPKC"
SPK_MAGIC_FILM = 0x464B5053   # "SPKF"
SPK_MAGIC_PRINT = 0x504B5053  # "SPKP"
SPK_FMT_VERSION = 1

SPK_WL_N = 81
SPK_CURVE_N = 256
SPK_TC_N = 64
SPK_MAX_FILMS = 20
SPK_MAX_PRINTS = 8
SPK_NUM_ILLUMS = 5
SPK_NUM_INPUT_CS = 3

SPK_FLAG_POSITIVE = 0x01
SPK_FLAG_CINE = 0x02

# Canonical ordered 20 filming stocks (strict FAT32 8.3 filenames F01..F20.SPF)
FILM_CATALOG = [
    ("F01.SPF", "kodak_portra_400",         "Portra 400"),
    ("F02.SPF", "kodak_portra_160",         "Portra 160"),
    ("F03.SPF", "kodak_portra_800",         "Portra 800"),
    ("F04.SPF", "kodak_portra_800_push1",   "Portra 800 +1"),
    ("F05.SPF", "kodak_portra_800_push2",   "Portra 800 +2"),
    ("F06.SPF", "kodak_ektar_100",          "Ektar 100"),
    ("F07.SPF", "kodak_gold_200",           "Gold 200"),
    ("F08.SPF", "kodak_ultramax_400",       "UltraMax 400"),
    ("F09.SPF", "kodak_vision3_50d",        "Vision3 50D"),
    ("F10.SPF", "kodak_vision3_250d",       "Vision3 250D"),
    ("F11.SPF", "kodak_verita_200d",        "Verita 200D"),
    ("F12.SPF", "kodak_vision3_200t",       "Vision3 200T"),
    ("F13.SPF", "kodak_vision3_500t",       "Vision3 500T"),
    ("F14.SPF", "fujifilm_pro_400h",        "Fuji Pro 400H"),
    ("F15.SPF", "fujifilm_c200",            "Fuji C200"),
    ("F16.SPF", "fujifilm_xtra_400",        "Fuji X-TRA 400"),
    ("F17.SPF", "fujifilm_velvia_100",      "Velvia 100"),
    ("F18.SPF", "fujifilm_provia_100f",     "Provia 100F"),
    ("F19.SPF", "kodak_ektachrome_100",     "Ektachrome 100"),
    ("F20.SPF", "kodak_kodachrome_64",      "Kodachrome 64"),
]

# Canonical ordered 8 printing stocks (strict FAT32 8.3 filenames P01..P08.SPP)
PRINT_CATALOG = [
    ("P01.SPP", "kodak_portra_endura",             "Portra Endura"),
    ("P02.SPP", "kodak_supra_endura",              "Supra Endura"),
    ("P03.SPP", "kodak_ultra_endura",              "Ultra Endura"),
    ("P04.SPP", "kodak_endura_premier",            "Endura Premier"),
    ("P05.SPP", "kodak_ektacolor_edge",            "Ektacolor Edge"),
    ("P06.SPP", "fujifilm_crystal_archive_typeii", "Fuji Crystal"),
    ("P07.SPP", "kodak_2383",                      "Kodak 2383"),
    ("P08.SPP", "kodak_2393",                      "Kodak 2393"),
]

ILLUM_NAMES = ["D55", "T", "TH-KG3", "D50", "K75P"]
INPUT_CS_PRIMARIES = ["V-Gamut", "sRGB", "ITU-R BT.2020"]


def _import_spektrafilm(spektra_src: Path | None):
    if spektra_src is not None:
        src_dir = spektra_src / "src" if (spektra_src / "src" / "spektrafilm").is_dir() else spektra_src
        if str(src_dir) not in sys.path:
            sys.path.insert(0, str(src_dir))
    elif env_src := os.environ.get("SPEKTRAFILM_SRC"):
        p = Path(env_src)
        src_dir = p / "src" if (p / "src" / "spektrafilm").is_dir() else p
        if str(src_dir) not in sys.path:
            sys.path.insert(0, str(src_dir))

    import colour
    for opt_mod in ("OpenImageIO", "rawpy", "exiv2", "lensfunpy"):
        if opt_mod not in sys.modules:
            try:
                __import__(opt_mod)
            except ImportError:
                sys.modules[opt_mod] = types.ModuleType(opt_mod)

    from scipy.interpolate import RegularGridInterpolator
    from spektrafilm.config import LOG_EXPOSURE, STANDARD_OBSERVER_CMFS
    from spektrafilm.model.color_filters import custom_dichroic_filters
    from spektrafilm.model.couplers import compute_dir_couplers_matrix
    from spektrafilm.model.illuminants import standard_illuminant
    from spektrafilm.profiles.io import load_profile
    from spektrafilm.runtime.api import digest_params, init_params
    from spektrafilm.utils.gamut_compression import InputGamutCompressSpec
    from spektrafilm.utils.morph_curves import _evaluate_fitted_density
    from spektrafilm.utils.spectral_upsampling import _illuminant_to_xy, compute_hanatos2025_tc_lut

    return (
        colour, RegularGridInterpolator, LOG_EXPOSURE, STANDARD_OBSERVER_CMFS,
        custom_dichroic_filters, compute_dir_couplers_matrix, standard_illuminant,
        load_profile, init_params, digest_params, InputGamutCompressSpec,
        _evaluate_fitted_density, _illuminant_to_xy, compute_hanatos2025_tc_lut,
    )


def _pad_ascii(s: str, length: int) -> bytes:
    b = s.encode("ascii", errors="replace")[: length - 1]
    return b + b"\x00" * (length - len(b))


def _ref_illum_idx(label: str) -> int:
    return 1 if label == "T" else 0  # 0=D55, 1=T


def _view_illum_idx(label: str) -> int:
    return 1 if label == "K75P" else 0  # 0=D50, 1=K75P


def _ah_level(ah: str) -> int:
    if ah == "no":
        return 0
    if ah == "weak":
        return 1
    return 2  # strong


def _pack_with_crc(magic: int, version: int, meta4: bytes, payload: bytes) -> bytes:
    assert len(meta4) == 4
    body = meta4 + payload
    crc = zlib.crc32(body) & 0xFFFFFFFF
    return struct.pack("<3I", magic, version, crc) + body


def pack_all(spektra_src: Path | None, out_dir: Path) -> None:
    (
        colour, RegularGridInterpolator, LOG_EXPOSURE, STANDARD_OBSERVER_CMFS,
        custom_dichroic_filters, compute_dir_couplers_matrix, standard_illuminant,
        load_profile, init_params, digest_params, InputGamutCompressSpec,
        _evaluate_fitted_density, _illuminant_to_xy, compute_hanatos2025_tc_lut,
    ) = _import_spektrafilm(spektra_src)

    out_dir.mkdir(parents=True, exist_ok=True)
    log2_10 = math.log2(10.0)

    print_idx_by_name = {name: i for i, (_, name, _) in enumerate(PRINT_CATALOG)}
    film_idx_by_name = {name: i for i, (_, name, _) in enumerate(FILM_CATALOG)}

    # 1. Core spectral tables: illuminants, CMFS, dichroics
    illums = np.stack([np.asarray(standard_illuminant(n)[:], dtype=np.float32) for n in ILLUM_NAMES], axis=0)
    assert illums.shape == (SPK_NUM_ILLUMS, SPK_WL_N)
    cmfs = np.asarray(STANDARD_OBSERVER_CMFS[:], dtype=np.float32)
    assert cmfs.shape == (SPK_WL_N, 3)
    dichroic = np.asarray(custom_dichroic_filters.filters, dtype=np.float32)
    assert dichroic.shape == (SPK_WL_N, 3)

    # 2. Exact 160 pre-balanced neutral CC triplets (8 prints x 20 films x 3)
    neutral_cc = np.zeros((SPK_MAX_PRINTS, SPK_MAX_FILMS, 3), dtype=np.float32)
    for fi, (_, fname, _) in enumerate(FILM_CATALOG):
        for pi, (_, pname, _) in enumerate(PRINT_CATALOG):
            p = digest_params(init_params(film_profile=fname, print_profile=pname))
            neutral_cc[pi, fi, 0] = float(p.enlarger.c_filter_neutral)
            neutral_cc[pi, fi, 1] = float(p.enlarger.m_filter_neutral)
            neutral_cc[pi, fi, 2] = float(p.enlarger.y_filter_neutral)

    # 3. Exact 3x3 row-major matrices via colour-science identity probing
    # Note: out = M @ rgb => column j of M is f(e_j), so M = np.stack([f(e0), f(e1), f(e2)], axis=1)
    in_to_xyz_ref = np.zeros((SPK_NUM_INPUT_CS, 2, 9), dtype=np.float32)
    for ci, primaries in enumerate(INPUT_CS_PRIMARIES):
        for ri, r_label in enumerate(("D55", "T")):
            ref_xy = _illuminant_to_xy(r_label)
            m = colour.RGB_to_XYZ(
                np.eye(3, dtype=np.float64),
                colourspace=primaries,
                apply_cctf_decoding=False,
                illuminant=ref_xy,
                chromatic_adaptation_transform="CAT16",
            ).T  # transpose so row-major m @ rgb matches row-vector rgb @ M_col
            in_to_xyz_ref[ci, ri] = m.astype(np.float32).reshape(9)

    xyz_view_to_srgb = np.zeros((2, 9), dtype=np.float32)
    view_norm_y = np.zeros((2,), dtype=np.float32)
    for vi, v_label in enumerate(("D50", "K75P")):
        v_ill = np.asarray(standard_illuminant(v_label)[:], dtype=np.float64)
        norm_y = float(np.sum(v_ill * np.asarray(STANDARD_OBSERVER_CMFS[:][:, 1], dtype=np.float64)))
        view_norm_y[vi] = norm_y
        ill_xyz = np.einsum("k,kl->l", v_ill, np.asarray(STANDARD_OBSERVER_CMFS[:], dtype=np.float64)) / norm_y
        ill_xy = colour.XYZ_to_xy(ill_xyz)
        m = colour.XYZ_to_RGB(
            np.eye(3, dtype=np.float64),
            colourspace="sRGB",
            apply_cctf_encoding=False,
            illuminant=ill_xy,
        ).T
        xyz_view_to_srgb[vi] = m.astype(np.float32).reshape(9)

    # 4. Pack all 20 filming stocks (F01..F20.SPF)
    film_entries = bytearray()
    igc_spec = InputGamutCompressSpec(active=True, algorithm="xy", knee=(0.0, 1.0, 6.0))
    grid_out = np.linspace(0.0, 1.0, SPK_TC_N, dtype=np.float64)
    gx, gy = np.meshgrid(grid_out, grid_out, indexing="ij")
    pts_64 = np.stack([gx, gy], axis=-1)

    total_bytes = 0
    for fi, (short_fn, stock_name, ui_label) in enumerate(FILM_CATALOG):
        prof = load_profile(stock_name)
        dp = digest_params(init_params(film_profile=stock_name))

        is_pos = 1 if prof.info.type == "positive" else 0
        is_cine = 1 if prof.info.use == "cine" else 0
        flags = (SPK_FLAG_POSITIVE if is_pos else 0) | (SPK_FLAG_CINE if is_cine else 0)
        ref_idx = _ref_illum_idx(prof.info.reference_illuminant)
        view_idx = _view_illum_idx(prof.info.viewing_illuminant)
        def_p = print_idx_by_name.get(prof.info.target_print or "", 0)
        ah = _ah_level(prof.info.antihalation)

        film_entries += struct.pack(
            "<12s16s4B",
            _pad_ascii(short_fn, 12),
            _pad_ascii(ui_label, 16),
            def_p, flags, ref_idx, view_idx,
        )

        # Spectral channel_density & base_density (propagate NaN mask into base_trans=0!)
        ch_d = np.asarray(prof.data.channel_density, dtype=np.float64)
        base_d = np.asarray(prof.data.base_density, dtype=np.float64)
        valid = np.isfinite(base_d) & np.all(np.isfinite(ch_d), axis=1)
        neg_ch_d_log2 = np.where(valid[:, None], -log2_10 * np.nan_to_num(ch_d), 0.0).astype(np.float32)
        base_trans = np.where(valid, np.power(10.0, -np.nan_to_num(base_d)), 0.0).astype(np.float32)

        # Normalized H&D density curves (min=0 per channel, matching develop_simple)
        dc = np.asarray(prof.data.density_curves, dtype=np.float64)
        dc_norm = np.nan_to_num(dc - np.nanmin(dc, axis=0))
        d_max = np.nanmax(dc_norm, axis=0).astype(np.float32)

        # Base DIR matrix (before amount scale)
        dir_m = compute_dir_couplers_matrix(dp.film_render.dir_couplers).astype(np.float32).reshape(9)
        dir_def_amt = float(dp.film_render.dir_couplers.amount) if dp.film_render.dir_couplers.active else 0.0

        hal_rgb = np.asarray(dp.film_render.halation.halation_strength, dtype=np.float32)
        hal_sig_val = dp.film_render.halation.halation_first_sigma_um
        hal_sig = float(hal_sig_val[0]) if isinstance(hal_sig_val, (tuple, list, np.ndarray)) else float(hal_sig_val)
        d_min_gr = np.asarray(dp.film_render.grain.density_min, dtype=np.float32)

        # Pre-baked Hanatos2025 tc_lut in log2 domain (192x192x3 -> 64x64x3 fp16)
        # Storing log2(max(raw,0) + 1e-7) gives smooth interpolation across 4+ orders of magnitude!
        sens = np.nan_to_num(np.power(10.0, np.asarray(prof.data.log_sensitivity, dtype=np.float64)))
        adapt = prof.hanatos2025_adaptation()
        adapt.apply_window = True
        adapt.apply_surface = False
        adapt.spectral_gaussian_blur = 0.0
        tc192 = compute_hanatos2025_tc_lut(sens, adapt, gamut_compress=igc_spec)
        ltc192 = np.log2(np.fmax(tc192, 0.0) + 1e-7)
        grid_in = np.linspace(0.0, 1.0, tc192.shape[0], dtype=np.float64)
        tc64 = np.zeros((SPK_TC_N, SPK_TC_N, 3), dtype=np.float32)
        for ch in range(3):
            interp = RegularGridInterpolator((grid_in, grid_in), ltc192[:, :, ch], method="cubic")
            tc64[:, :, ch] = np.clip(interp(pts_64), -24.0, 24.0).astype(np.float32)
        tc64_fp16 = tc64.astype("<f2")

        meta4 = struct.pack("<4B", fi, flags, ref_idx, view_idx)
        payload = bytearray()
        payload += struct.pack("<4B24s", def_p, ah, 0, 0, _pad_ascii(ui_label, 24))
        payload += neg_ch_d_log2.astype("<f4").tobytes()
        payload += base_trans.astype("<f4").tobytes()
        payload += dc_norm.astype("<f4").tobytes()
        payload += d_max.astype("<f4").tobytes()
        payload += dir_m.astype("<f4").tobytes()
        payload += struct.pack("<f", dir_def_amt)
        payload += hal_rgb.astype("<f4").tobytes()
        payload += struct.pack("<f", hal_sig)
        payload += d_min_gr.astype("<f4").tobytes()
        payload += tc64_fp16.tobytes()

        blob = _pack_with_crc(SPK_MAGIC_FILM, SPK_FMT_VERSION, meta4, bytes(payload))
        (out_dir / short_fn).write_bytes(blob)
        total_bytes += len(blob)
        print(f"[FILM {fi+1:02d}/20] {short_fn}  {ui_label:16s}  valid_wl={int(valid.sum()):2d}/81  size={len(blob)} B")

    # 5. Pack all 8 printing stocks (P01..P08.SPP)
    print_entries = bytearray()
    for pi, (short_fn, stock_name, ui_label) in enumerate(PRINT_CATALOG):
        prof = load_profile(stock_name)
        is_pos = 1 if prof.info.type == "positive" else 0
        is_cine = 1 if prof.info.use == "cine" else 0
        flags = (SPK_FLAG_POSITIVE if is_pos else 0) | (SPK_FLAG_CINE if is_cine else 0)
        view_idx = _view_illum_idx(prof.info.viewing_illuminant)

        print_entries += struct.pack(
            "<12s16s4B",
            _pad_ascii(short_fn, 12),
            _pad_ascii(ui_label, 16),
            0, flags, 0, view_idx,
        )

        sens = np.nan_to_num(np.power(10.0, np.asarray(prof.data.log_sensitivity, dtype=np.float64))).astype(np.float32)
        ch_d = np.asarray(prof.data.channel_density, dtype=np.float64)
        base_d = np.asarray(prof.data.base_density, dtype=np.float64)
        valid = np.isfinite(base_d) & np.all(np.isfinite(ch_d), axis=1)
        neg_ch_d_log2 = np.where(valid[:, None], -log2_10 * np.nan_to_num(ch_d), 0.0).astype(np.float32)
        base_trans = np.where(valid, np.power(10.0, -np.nan_to_num(base_d)), 0.0).astype(np.float32)

        # Default print curves match PrintingStage.develop (evaluated from density_curves_model!)
        dcm = prof.data.density_curves_model
        dc_fit = _evaluate_fitted_density(LOG_EXPOSURE, dcm, prof.info.type).astype(np.float32)

        meta4 = struct.pack("<4B", pi, flags, view_idx, 0)
        payload = bytearray()
        payload += _pad_ascii(ui_label, 24)
        payload += sens.astype("<f4").tobytes()
        payload += neg_ch_d_log2.astype("<f4").tobytes()
        payload += base_trans.astype("<f4").tobytes()
        payload += dc_fit.astype("<f4").tobytes()
        payload += np.asarray(dcm.centers, dtype="<f4").reshape(9).tobytes()
        payload += np.asarray(dcm.amplitudes, dtype="<f4").reshape(9).tobytes()
        payload += np.asarray(dcm.sigmas, dtype="<f4").reshape(9).tobytes()

        blob = _pack_with_crc(SPK_MAGIC_PRINT, SPK_FMT_VERSION, meta4, bytes(payload))
        (out_dir / short_fn).write_bytes(blob)
        total_bytes += len(blob)
        print(f"[PRNT {pi+1:02d}/08] {short_fn}  {ui_label:16s}  valid_wl={int(valid.sum()):2d}/81  size={len(blob)} B")

    # 6. Pack CORE.SPK
    core_meta4 = struct.pack("<4B", len(FILM_CATALOG), len(PRINT_CATALOG), SPK_NUM_ILLUMS, 0)
    core_payload = bytearray()
    core_payload += illums.astype("<f4").tobytes()
    core_payload += cmfs.astype("<f4").tobytes()
    core_payload += dichroic.astype("<f4").tobytes()
    core_payload += neutral_cc.astype("<f4").tobytes()
    core_payload += in_to_xyz_ref.astype("<f4").tobytes()
    core_payload += xyz_view_to_srgb.astype("<f4").tobytes()
    core_payload += view_norm_y.astype("<f4").tobytes()
    core_payload += film_entries
    core_payload += print_entries

    core_blob = _pack_with_crc(SPK_MAGIC_CORE, SPK_FMT_VERSION, core_meta4, bytes(core_payload))
    (out_dir / "CORE.SPK").write_bytes(core_blob)
    total_bytes += len(core_blob)
    print(f"[CORE]       CORE.SPK  size={len(core_blob)} B")
    print(f"[DONE] Packed all 28 stocks + CORE.SPK -> {out_dir} (total {total_bytes:,} B = {total_bytes / 1024.0:.1f} KiB)")


def main() -> None:
    ap = argparse.ArgumentParser(description="Pack spektrafilm data into DC-S5 FAT32 8.3 binary assets")
    ap.add_argument("--spektra-src", type=Path, default=None, help="Path to spektrafilm repo root")
    ap.add_argument("--out-dir", type=Path, default=Path("out/spk"), help="Output directory (deploy to A:\\SPK\\)")
    args = ap.parse_args()
    pack_all(args.spektra_src, args.out_dir)


if __name__ == "__main__":
    main()
