#!/usr/bin/env python3
"""Offline Binary Asset Packer (v2): spektrafilm -> Lumix DC-S5 FAT32 8.3 Binary Pack (A:\\SPK\\).

Packs ALL 20 filming stocks + ALL 8 print media + illuminants/CMFS/dichroics/neutral CC/matrices
into compact, 4-byte-aligned, IEEE-CRC32-protected binary files matching plugins/spktr_inc/spktr_fmt.h
(SPK_FMT_VERSION = 2, SPK_TC_N = 96):

  out/spk/CORE.SPK          ( 6,788 B) : Shared spectral tables, matrices (sRGB & BT.2020),
                                         glare viewing XYZ, 160 neutral CC, catalog
  out/spk/F01.SPF..F20.SPF  (63,148 B) : Per-film spectral data, in-emulsion scatter, halation,
                                         3-sublayer Poisson-Binomial grain RMS, Camera->FilmRaw 3x3,
                                         pre-baked 96x96x3 fp16 Hanatos2025 tc_lut
  out/spk/P01.SPP..P08.SPP  ( 5,488 B) : Per-print spectral data + 256x3 curve + 27-float CDF model

Supports two modes:
  1. Full colour-science mode (default when `colour` is installed and `--bootstrap-core` is omitted).
  2. Pure-NumPy/SciPy bootstrap mode (`--bootstrap-core <CORE.SPK>`, or automatic fallback when
     `colour` is unavailable and an existing v1/v2 CORE.SPK is found).

Usage:
  python tools/pack_spektra.py --spektra-src <path/to/spektrafilm> --out-dir out/spk
  python tools/pack_spektra.py --spektra-src <path/to/spektrafilm> --bootstrap-core b/SPK/CORE.SPK --out-dir out/spk
"""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
import sys
import types
import zlib
from pathlib import Path
from typing import Any

import numpy as np
from scipy.interpolate import RegularGridInterpolator
from scipy.ndimage import map_coordinates
from scipy.special import erf

SPK_MAGIC_CORE = 0x434B5053   # "SPKC"
SPK_MAGIC_FILM = 0x464B5053   # "SPKF"
SPK_MAGIC_PRINT = 0x504B5053  # "SPKP"
SPK_FMT_VERSION = 2

SPK_WL_N = 81
SPK_CURVE_N = 256
SPK_TC_N = 96
SPK_MAX_FILMS = 20
SPK_MAX_PRINTS = 8
SPK_NUM_ILLUMS = 5
SPK_NUM_INPUT_CS = 3

SPK_FLAG_POSITIVE = 0x01
SPK_FLAG_CINE = 0x02

EXPECTED_CORE_SIZE = 6788
EXPECTED_FILM_SIZE = 63148
EXPECTED_PRINT_SIZE = 5488

# Exact ITU-R BT.2087-0 Linear sRGB (D65) -> Linear BT.2020 (D65)
M_SRGB_TO_2020 = np.array(
    [
        [0.62740390, 0.32928304, 0.04331307],
        [0.06909729, 0.91954040, 0.01136232],
        [0.01639144, 0.08801331, 0.89559525],
    ],
    dtype=np.float64,
)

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

LOG_EXPOSURE_GRID = np.linspace(-3.0, 4.0, SPK_CURVE_N, dtype=np.float64)
WAVELENGTHS_NM = np.arange(380.0, 785.0, 5.0, dtype=np.float64)

# Upstream HalationParams defaults (runtime/params_schema.py)
DEFAULT_SCATTER_CORE_UM = (2.2, 2.0, 1.6)
DEFAULT_SCATTER_TAIL_UM = (9.3, 9.7, 9.1)
DEFAULT_SCATTER_TAIL_W = (0.78, 0.65, 0.67)

# Upstream GrainParams defaults (runtime/params_schema.py)
DEFAULT_GRAIN_PARTICLE_AREA_UM2 = 0.2
DEFAULT_GRAIN_PARTICLE_SCALE = np.array([1.6, 1.6, 3.2], dtype=np.float64)
DEFAULT_GRAIN_PARTICLE_SCALE_LAYERS = np.array([2.0, 1.0, 0.5], dtype=np.float64)
DEFAULT_GRAIN_UNIFORMITY = np.array([0.97, 0.99, 0.97], dtype=np.float64)
DEFAULT_GRAIN_DENSITY_MIN = np.array([0.03, 0.03, 0.03], dtype=np.float64)
DEFAULT_GRAIN_BLUR = 0.65
DEFAULT_GRAIN_BLUR_DYE_CLOUDS_UM = 1.0
DEFAULT_GRAIN_REF_PX_UM = 35000.0 / 6000.0  # Canonical DC-S5 24MP 35mm pixel pitch (5.8333 um)

# Upstream _HALATION_PRESETS (runtime/params_builder.py)
_HALATION_PRESETS: dict[tuple[str, str], tuple[float, tuple[float, float, float]]] = {
    ("still", "strong"): (65.0, (0.015, 0.005, 0.0)),
    ("still", "weak"):   (65.0, (0.08,  0.02,  0.0)),
    ("still", "no"):     (65.0, (0.30,  0.10,  0.015)),
    ("cine",  "strong"): (50.0, (0.015, 0.005, 0.0)),
    ("cine",  "weak"):   (50.0, (0.08,  0.02,  0.0)),
    ("cine",  "no"):     (50.0, (0.30,  0.10,  0.015)),
}


# ---------------------------------------------------------------------------
# Pure-NumPy/SciPy upstream physical helpers
# ---------------------------------------------------------------------------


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


def _resolve_spektra_data_dir(spektra_src: Path | None) -> Path:
    base = spektra_src
    if base is None:
        env_src = os.environ.get("SPEKTRAFILM_SRC")
        if env_src:
            base = Path(env_src)
    if base is None:
        raise FileNotFoundError("Please pass --spektra-src or set SPEKTRAFILM_SRC")
    candidates = [
        base / "src" / "spektrafilm" / "data",
        base / "spektrafilm" / "data",
        base / "data",
    ]
    for c in candidates:
        if (c / "profiles").is_dir():
            return c
    raise FileNotFoundError(f"Could not find spektrafilm/data/profiles under {base}")


def _tri2quad(xy: np.ndarray) -> np.ndarray:
    tx = xy[..., 0]
    ty = xy[..., 1]
    y = np.clip(ty / np.fmax(1.0 - tx, 1e-10), 0.0, 1.0)
    x = np.clip((1.0 - tx) * (1.0 - tx), 0.0, 1.0)
    return np.stack((x, y), axis=-1)


def _quad2tri(tc: np.ndarray) -> np.ndarray:
    x = tc[..., 0]
    y = tc[..., 1]
    sx = np.sqrt(np.fmax(x, 0.0))
    return np.stack((1.0 - sx, y * sx), axis=-1)


def _eval_erf4_spectral_bandpass(params: np.ndarray) -> np.ndarray:
    """Exact upstream eval_erf4_spectral_bandpass (utils/spectral_upsampling.py)."""
    sqrt2 = math.sqrt(2.0)
    c_uv, sigma_uv, c_ir, sigma_ir = (float(v) for v in params)
    edge_uv = 0.5 * (1.0 + erf((WAVELENGTHS_NM - c_uv) / (sigma_uv * sqrt2)))
    edge_ir = 0.5 * (1.0 - erf((WAVELENGTHS_NM - c_ir) / (sigma_ir * sqrt2)))
    common = edge_uv * edge_ir
    return np.repeat(common[:, None], 3, axis=1)


def _ray_polygon_distance(origin: np.ndarray, direction: np.ndarray, polygon: np.ndarray) -> np.ndarray:
    """Exact upstream _ray_polygon_distance (utils/gamut_compression.py)."""
    flat = direction.reshape(-1, 2)
    t_min = np.full(flat.shape[0], np.inf, dtype=np.float64)
    a = polygon[:-1]
    b = polygon[1:]
    edge = b - a
    dx = flat[:, 0]
    dy = flat[:, 1]
    for k in range(len(edge)):
        ex, ey = edge[k]
        ax, ay = a[k]
        denom = dx * ey - dy * ex
        valid = np.abs(denom) > 1e-12
        ox = origin[0] - ax
        oy = origin[1] - ay
        safe_d = np.where(valid, denom, 1.0)
        t = np.where(valid, (-ox * ey + oy * ex) / safe_d, np.inf)
        s = np.where(valid, (-ox * dy + oy * dx) / safe_d, np.inf)
        good = valid & (t > 1e-9) & (s >= 0.0) & (s <= 1.0)
        t_min = np.where(good & (t < t_min), t, t_min)
    return t_min.reshape(direction.shape[:-1])


def _compress_xy_radial(
    xy: np.ndarray,
    white_xy: np.ndarray,
    locus: np.ndarray,
    threshold: float = 0.0,
    limit: float = 1.0,
    power: float = 6.0,
) -> np.ndarray:
    """Exact upstream compress_xy_radial (utils/gamut_compression.py)."""
    delta = xy - white_xy
    dist = np.linalg.norm(delta, axis=-1)
    with np.errstate(invalid="ignore", divide="ignore"):
        direction = delta / np.fmax(dist, 1e-12)[..., None]
        boundary = _ray_polygon_distance(white_xy, direction, locus)
        d_norm = dist / np.fmax(boundary, 1e-12)
        d_comp = d_norm.copy()
        mask = d_comp > threshold
        if np.any(mask):
            scale = limit - threshold
            x = (d_comp[mask] - threshold) / scale
            d_comp[mask] = threshold + scale * x / np.power(1.0 + np.power(x, power), 1.0 / power)
        new_xy = white_xy + direction * (d_comp * boundary)[..., None]
    return np.where((dist < 1e-9)[..., None], xy, new_xy)


def _remap_tc_lut_for_compression_np(
    tc_lut: np.ndarray,
    ref_xy: np.ndarray,
    locus: np.ndarray,
) -> np.ndarray:
    """Exact upstream remap_tc_lut_for_compression with xy knee (0.0, 1.0, 6.0)."""
    h, w, c = tc_lut.shape
    assert c == 3
    ii, jj = np.meshgrid(np.arange(h, dtype=np.float64), np.arange(w, dtype=np.float64), indexing="ij")
    tc_cells = np.stack([ii / (h - 1), jj / (w - 1)], axis=-1)
    xy_cells = _quad2tri(tc_cells)
    xy_comp = _compress_xy_radial(xy_cells.reshape(-1, 2), ref_xy, locus, 0.0, 1.0, 6.0).reshape(h, w, 2)
    tc_comp = _tri2quad(xy_comp)
    coords = np.stack([(tc_comp[..., 0] * (h - 1)).ravel(), (tc_comp[..., 1] * (w - 1)).ravel()], axis=0)
    out = np.empty_like(tc_lut)
    for ch in range(3):
        out[..., ch] = map_coordinates(tc_lut[..., ch], coords, order=1, mode="nearest").reshape(h, w)
    return out


def _compute_hanatos2025_tc_lut_np(
    sens: np.ndarray,
    window_params: np.ndarray,
    ref_illum_spd: np.ndarray,
    cmfs_f64: np.ndarray,
    spectra_lut: np.ndarray,
    locus: np.ndarray,
) -> np.ndarray:
    """Pure-NumPy/SciPy equivalent of compute_hanatos2025_tc_lut(apply_window=True, xy knee (0,1,6))."""
    if window_params.size == 4:
        window = _eval_erf4_spectral_bandpass(window_params)
        norm = (
            np.sum(sens * ref_illum_spd[:, None] * window, axis=0)
            / np.sum(sens * ref_illum_spd[:, None], axis=0)
        )
        window = window / norm
        raw_lut = np.einsum("ijl,lm->ijm", spectra_lut, sens * window)
    else:
        raw_lut = np.einsum("ijl,lm->ijm", spectra_lut, sens)

    ref_xyz = np.einsum("k,kl->l", ref_illum_spd, cmfs_f64)
    ref_xy = ref_xyz[:2] / np.sum(ref_xyz)
    return _remap_tc_lut_for_compression_np(raw_lut, ref_xy, locus)


def _dir_matrix_for_stock(stock_name: str, is_positive: bool) -> tuple[np.ndarray, float]:
    """Exact upstream _apply_film_specifics + compute_dir_couplers_matrix."""
    if is_positive:
        g_same = (0.12, 0.08, 0.06)
        g_r = (0.12, 0.06)
        g_g = (0.08, 0.06)
        g_b = (0.06, 0.06)
    else:
        g_same = (0.336, 0.319, 0.273)
        g_r = (0.353, 0.302)
        g_g = (0.154, 0.353)
        g_b = (0.168, 0.226)

    if stock_name == "fujifilm_velvia_100":
        g_same = (0.108, 0.072, 0.054)
        g_r = (0.108, 0.054)
        g_g = (0.072, 0.054)
        g_b = (0.054, 0.054)
    elif stock_name == "fujifilm_provia_100f":
        g_same = (0.156, 0.104, 0.078)
        g_r = (0.156, 0.078)
        g_g = (0.104, 0.078)
        g_b = (0.078, 0.078)

    m = np.diag(np.array(g_same, dtype=np.float64))
    m[0, 1], m[0, 2] = g_r
    m[1, 0], m[1, 2] = g_g
    m[2, 0], m[2, 1] = g_b
    return m.astype(np.float32).reshape(9), 1.0


def _halation_for_stock(use: str, antihalation: str) -> tuple[np.ndarray, float]:
    """Exact upstream _apply_halation_preset."""
    sigma_h, strength = _HALATION_PRESETS.get((use, antihalation), (65.0, (0.05, 0.015, 0.0)))
    return np.asarray(strength, dtype=np.float32), float(sigma_h)


def _evaluate_fitted_density_np(
    log_exposure: np.ndarray,
    centers: np.ndarray,
    amplitudes: np.ndarray,
    sigmas: np.ndarray,
    profile_type: str,
) -> np.ndarray:
    """Exact upstream _evaluate_fitted_density (utils/morph_curves.py) via scipy.special.erf."""
    inv_sqrt2 = 1.0 / math.sqrt(2.0)
    sign = -1.0 if profile_type == "positive" else 1.0
    n_ch = centers.shape[0]
    fitted = np.empty((log_exposure.size, n_ch), dtype=np.float64)
    for ch in range(n_ch):
        tot = np.zeros(log_exposure.size, dtype=np.float64)
        for l in range(centers.shape[1]):
            sz = sign * ((log_exposure - centers[ch, l]) / sigmas[ch, l])
            cdf = 0.5 * (1.0 + erf(sz * inv_sqrt2))
            tot += amplitudes[ch, l] * cdf
        fitted[:, ch] = tot
    return fitted


def _gauss1d_kernel(sigma: float) -> np.ndarray:
    if sigma <= 1e-6:
        return np.array([1.0], dtype=np.float64)
    rad = max(int(math.ceil(4.0 * sigma)), 1)
    x = np.arange(-rad, rad + 1, dtype=np.float64)
    k = np.exp(-0.5 * (x / sigma) ** 2)
    return k / np.sum(k)


def _compute_grain_tables(
    dc_norm: np.ndarray,
    d_max: np.ndarray,
    dcl_raw: np.ndarray | None,
    density_min: np.ndarray = DEFAULT_GRAIN_DENSITY_MIN,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute exact 3-sublayer grain_layer_max[3][3] and physical Poisson-Binomial
    grain_curve_rms[256][3] at canonical 24MP 35mm pitch (5.8333 um), including exact
    2D Gaussian variance attenuation from upstream blur_dye_clouds_um=1.0 and grain_blur=0.65."""
    if dcl_raw is not None and dcl_raw.shape == (SPK_CURVE_N, 3, 3):
        dcl = np.nan_to_num(dcl_raw.astype(np.float64), nan=0.0)
        grain_layer_max = np.nanmax(dcl, axis=0)  # (3, 3) [sublayer, ch]
    else:
        weights = np.array([0.33, 0.33, 0.34], dtype=np.float64)
        grain_layer_max = weights[:, None] * d_max.astype(np.float64)[None, :]
        dcl = dc_norm.astype(np.float64)[:, None, :] * weights[None, :, None]

    d_max_tot = np.sum(grain_layer_max, axis=0)  # (3,)
    frac = grain_layer_max / np.fmax(d_max_tot[None, :], 1e-12)  # (3, 3)
    d_min_vec = np.asarray(density_min, dtype=np.float64)
    d_min_l = frac * d_min_vec[None, :]  # (3, 3)
    d_max_l = grain_layer_max + d_min_l  # (3, 3)

    pixel_area_um2 = DEFAULT_GRAIN_REF_PX_UM ** 2
    particle_area_l = (
        DEFAULT_GRAIN_PARTICLE_AREA_UM2
        * DEFAULT_GRAIN_PARTICLE_SCALE[None, :]
        * DEFAULT_GRAIN_PARTICLE_SCALE_LAYERS[:, None]
    )
    n_part = pixel_area_um2 * frac / particle_area_l  # (3, 3)
    od_part = d_max_l / np.fmax(n_part, 1e-12)  # (3, 3)

    # Exact upstream 2D variance attenuation: per-sublayer dye-cloud blur * final grain_blur
    k_g = _gauss1d_kernel(DEFAULT_GRAIN_BLUR)
    blur_energy_2d = np.ones((3, 3), dtype=np.float64)
    for sl in range(3):
        for ch in range(3):
            sig_p = DEFAULT_GRAIN_BLUR_DYE_CLOUDS_UM * math.sqrt(max(float(od_part[sl, ch]), 0.0))
            k_tot = np.convolve(_gauss1d_kernel(sig_p), k_g)
            blur_energy_2d[sl, ch] = float(np.sum(k_tot ** 2) ** 2)

    p = np.clip((dcl + d_min_l[None, :, :]) / np.fmax(d_max_l[None, :, :], 1e-12), 1e-6, 1.0 - 1e-6)
    sat = 1.0 - p * DEFAULT_GRAIN_UNIFORMITY[None, None, :] * (1.0 - 1e-6)
    var_sl = (d_max_l[None, :, :] ** 2 / np.fmax(n_part[None, :, :], 1e-12)) * p * sat
    var_sl *= blur_energy_2d[None, :, :]
    rms = np.sqrt(np.fmax(np.sum(var_sl, axis=1), 0.0))  # (256, 3)

    return grain_layer_max.astype(np.float32), rms.astype(np.float32)


def _fit_film_raw_matrices(
    tc192: np.ndarray,
    in_to_xyz_ref: np.ndarray,
    ref_idx: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Fit Camera Linear RGB -> Film Emulsion Raw 3x3 M (and inv(M)) for all 3 input CS.

    Samples 27 interior RGB probe points [0.1, 0.5, 0.9]^3 through exact
    in_to_xyz_ref[cs][ref_idx] + tc192, and solves constrained least-squares
    with exact neutral (1, 1, 1) anchor: M @ [1, 1, 1] == raw([1, 1, 1]).
    """
    g = np.linspace(0.0, 1.0, tc192.shape[0], dtype=np.float64)
    interps = [RegularGridInterpolator((g, g), tc192[:, :, ch], method="cubic") for ch in range(3)]

    vals = (0.1, 0.5, 0.9)
    probes = np.array([[r, gr, b] for r in vals for gr in vals for b in vals], dtype=np.float64)
    w = np.array([1.0, 1.0, 1.0], dtype=np.float64)
    q1 = np.array([1.0, -1.0, 0.0], dtype=np.float64) / math.sqrt(2.0)
    q2 = np.array([1.0, 1.0, -2.0], dtype=np.float64) / math.sqrt(6.0)
    q_basis = np.stack([q1, q2], axis=1)  # (3, 2) orthonormal basis of w^perp
    pq = probes @ q_basis  # (27, 2)
    pw = probes @ w        # (27,)

    def _eval_raw(mat33: np.ndarray, rgb: np.ndarray) -> np.ndarray:
        xyz = rgb @ mat33.T
        s = np.sum(xyz, axis=-1)
        xy = xyz[..., :2] / np.fmax(s[..., None], 1e-12)
        tc = _tri2quad(xy)
        out = np.empty_like(rgb)
        for ch in range(3):
            out[..., ch] = interps[ch](tc) * s
        return out

    film_raw_mat = np.zeros((SPK_NUM_INPUT_CS, 9), dtype=np.float32)
    film_raw_inv = np.zeros((SPK_NUM_INPUT_CS, 9), dtype=np.float32)
    for cs in range(SPK_NUM_INPUT_CS):
        mat33 = in_to_xyz_ref[cs, ref_idx].astype(np.float64).reshape(3, 3)
        raw_p = _eval_raw(mat33, probes)
        raw_w = _eval_raw(mat33, w[None, :])[0]
        m = np.zeros((3, 3), dtype=np.float64)
        for ch in range(3):
            rhs = raw_p[:, ch] - (pw / 3.0) * raw_w[ch]
            u, _, _, _ = np.linalg.lstsq(pq, rhs, rcond=None)
            m[ch] = (raw_w[ch] / 3.0) * w + q_basis @ u
        m_inv = np.linalg.inv(m)
        film_raw_mat[cs] = m.astype(np.float32).reshape(9)
        film_raw_inv[cs] = m_inv.astype(np.float32).reshape(9)
    return film_raw_mat, film_raw_inv


def _resample_tc_lut_fp16(tc192: np.ndarray) -> np.ndarray:
    """Resample 192x192x3 tc_lut to SPK_TC_N x SPK_TC_N x 3 fp16 in log2 domain."""
    ltc192 = np.log2(np.fmax(tc192, 0.0) + 1e-7)
    grid_in = np.linspace(0.0, 1.0, tc192.shape[0], dtype=np.float64)
    grid_out = np.linspace(0.0, 1.0, SPK_TC_N, dtype=np.float64)
    gx, gy = np.meshgrid(grid_out, grid_out, indexing="ij")
    pts = np.stack([gx, gy], axis=-1)
    tc_out = np.zeros((SPK_TC_N, SPK_TC_N, 3), dtype=np.float32)
    for ch in range(3):
        interp = RegularGridInterpolator((grid_in, grid_in), ltc192[:, :, ch], method="cubic")
        tc_out[:, :, ch] = np.clip(interp(pts), -24.0, 24.0).astype(np.float32)
    return tc_out.astype("<f2")


def _read_bootstrap_core(core_path: Path) -> dict[str, np.ndarray]:
    """Read shared spectral tables and matrices from an existing v1 (6692 B) or v2 (6788 B) CORE.SPK."""
    raw = core_path.read_bytes()
    if len(raw) < 16:
        raise ValueError(f"Invalid CORE.SPK (too small): {core_path}")
    magic, ver, crc, nf, np_, ni, _ = struct.unpack_from("<3I4B", raw, 0)
    if magic != SPK_MAGIC_CORE:
        raise ValueError(f"Bad magic 0x{magic:08x} in {core_path}")
    calc_crc = zlib.crc32(raw[12:]) & 0xFFFFFFFF
    if calc_crc != crc:
        raise ValueError(f"CRC32 mismatch in {core_path}: stored=0x{crc:08x} calc=0x{calc_crc:08x}")
    if ver not in (1, 2) or nf != SPK_MAX_FILMS or np_ != SPK_MAX_PRINTS or ni != SPK_NUM_ILLUMS:
        raise ValueError(f"Unsupported CORE.SPK header v{ver} ({nf} films, {np_} prints, {ni} illums)")

    off = 16

    def _take(shape: tuple[int, ...]) -> np.ndarray:
        nonlocal off
        cnt = int(np.prod(shape))
        arr = np.frombuffer(raw, dtype="<f4", count=cnt, offset=off).reshape(shape).copy()
        off += cnt * 4
        return arr

    illums = _take((SPK_NUM_ILLUMS, SPK_WL_N))
    cmfs = _take((SPK_WL_N, 3))
    dichroic = _take((SPK_WL_N, 3))
    neutral_cc = _take((SPK_MAX_PRINTS, SPK_MAX_FILMS, 3))
    in_to_xyz_ref = _take((SPK_NUM_INPUT_CS, 2, 9))
    xyz_view_to_srgb = _take((2, 9))
    if ver == 2:
        _ = _take((2, 9))  # xyz_view_to_bt2020 (recomputed below)
    view_norm_y = _take((2,))

    return {
        "illums": illums,
        "cmfs": cmfs,
        "dichroic": dichroic,
        "neutral_cc": neutral_cc,
        "in_to_xyz_ref": in_to_xyz_ref,
        "xyz_view_to_srgb": xyz_view_to_srgb,
        "view_norm_y": view_norm_y,
    }


def _compute_bt2020_and_view_xyz(
    illums: np.ndarray,
    cmfs: np.ndarray,
    xyz_view_to_srgb: np.ndarray,
    view_norm_y: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute xyz_view_to_bt2020[2][9] and normalized view_illum_xyz[2][3]."""
    xyz_view_to_bt2020 = np.zeros((2, 9), dtype=np.float32)
    view_illum_xyz = np.zeros((2, 3), dtype=np.float32)
    cmfs_f64 = cmfs.astype(np.float64)
    for vi, ill_id in enumerate((3, 4)):  # 3=D50, 4=K75P
        m_srgb = xyz_view_to_srgb[vi].astype(np.float64).reshape(3, 3)
        m_2020 = M_SRGB_TO_2020 @ m_srgb
        xyz_view_to_bt2020[vi] = m_2020.astype(np.float32).reshape(9)

        v_ill = illums[ill_id].astype(np.float64)
        v_xyz = np.einsum("k,kl->l", v_ill, cmfs_f64) / float(view_norm_y[vi])
        view_illum_xyz[vi] = v_xyz.astype(np.float32)
    return xyz_view_to_bt2020, view_illum_xyz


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
        colour, LOG_EXPOSURE, STANDARD_OBSERVER_CMFS,
        custom_dichroic_filters, compute_dir_couplers_matrix, standard_illuminant,
        load_profile, init_params, digest_params, InputGamutCompressSpec,
        _evaluate_fitted_density, _illuminant_to_xy, compute_hanatos2025_tc_lut,
    )


def _find_default_bootstrap_core(out_dir: Path) -> Path | None:
    candidates = [
        Path("b/SPK/CORE.SPK"),
        Path("../b/SPK/CORE.SPK"),
        out_dir / "CORE.SPK",
    ]
    for c in candidates:
        if c.is_file():
            return c
    return None


def _load_profile_json(data_dir: Path, stock_name: str) -> dict[str, Any]:
    path = data_dir / "profiles" / f"{stock_name}.json"
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def _pack_core_file(
    out_dir: Path,
    illums: np.ndarray,
    cmfs: np.ndarray,
    dichroic: np.ndarray,
    neutral_cc: np.ndarray,
    in_to_xyz_ref: np.ndarray,
    xyz_view_to_srgb: np.ndarray,
    xyz_view_to_bt2020: np.ndarray,
    view_norm_y: np.ndarray,
    view_illum_xyz: np.ndarray,
    film_entries: bytes,
    print_entries: bytes,
) -> int:
    core_meta4 = struct.pack("<4B", len(FILM_CATALOG), len(PRINT_CATALOG), SPK_NUM_ILLUMS, 0)
    core_payload = bytearray()
    core_payload += illums.astype("<f4").tobytes()
    core_payload += cmfs.astype("<f4").tobytes()
    core_payload += dichroic.astype("<f4").tobytes()
    core_payload += neutral_cc.astype("<f4").tobytes()
    core_payload += in_to_xyz_ref.astype("<f4").tobytes()
    core_payload += xyz_view_to_srgb.astype("<f4").tobytes()
    core_payload += xyz_view_to_bt2020.astype("<f4").tobytes()
    core_payload += view_norm_y.astype("<f4").tobytes()
    core_payload += view_illum_xyz.astype("<f4").tobytes()
    core_payload += film_entries
    core_payload += print_entries

    core_blob = _pack_with_crc(SPK_MAGIC_CORE, SPK_FMT_VERSION, core_meta4, bytes(core_payload))
    assert len(core_blob) == EXPECTED_CORE_SIZE, (
        f"SpkCoreFile size mismatch: got {len(core_blob)}, expected {EXPECTED_CORE_SIZE}"
    )
    (out_dir / "CORE.SPK").write_bytes(core_blob)
    print(f"[CORE]       CORE.SPK  v{SPK_FMT_VERSION}  size={len(core_blob)} B")
    return len(core_blob)


def _pack_film_blob(
    fi: int,
    flags: int,
    ref_idx: int,
    view_idx: int,
    def_p: int,
    ah: int,
    ui_label: str,
    neg_ch_d_log2: np.ndarray,
    base_trans: np.ndarray,
    dc_norm: np.ndarray,
    d_max: np.ndarray,
    dir_m: np.ndarray,
    dir_def_amt: float,
    hal_rgb: np.ndarray,
    hal_sig: float,
    scatter_core_um: tuple[float, float, float],
    scatter_tail_um: tuple[float, float, float],
    scatter_tail_w: tuple[float, float, float],
    d_min_gr: np.ndarray,
    grain_layer_max: np.ndarray,
    grain_curve_rms: np.ndarray,
    film_raw_mat: np.ndarray,
    film_raw_inv: np.ndarray,
    tc_fp16: np.ndarray,
) -> bytes:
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
    payload += np.asarray(scatter_core_um, dtype="<f4").tobytes()
    payload += np.asarray(scatter_tail_um, dtype="<f4").tobytes()
    payload += np.asarray(scatter_tail_w, dtype="<f4").tobytes()
    payload += d_min_gr.astype("<f4").tobytes()
    payload += grain_layer_max.astype("<f4").tobytes()
    payload += grain_curve_rms.astype("<f4").tobytes()
    payload += film_raw_mat.astype("<f4").tobytes()
    payload += film_raw_inv.astype("<f4").tobytes()
    payload += tc_fp16.astype("<f2").tobytes()

    blob = _pack_with_crc(SPK_MAGIC_FILM, SPK_FMT_VERSION, meta4, bytes(payload))
    assert len(blob) == EXPECTED_FILM_SIZE, (
        f"SpkFilmFile size mismatch: got {len(blob)}, expected {EXPECTED_FILM_SIZE}"
    )
    return blob


def _pack_print_blob(
    pi: int,
    flags: int,
    view_idx: int,
    ui_label: str,
    sens: np.ndarray,
    neg_ch_d_log2: np.ndarray,
    base_trans: np.ndarray,
    dc_fit: np.ndarray,
    centers: np.ndarray,
    amplitudes: np.ndarray,
    sigmas: np.ndarray,
) -> bytes:
    meta4 = struct.pack("<4B", pi, flags, view_idx, 0)
    payload = bytearray()
    payload += _pad_ascii(ui_label, 24)
    payload += sens.astype("<f4").tobytes()
    payload += neg_ch_d_log2.astype("<f4").tobytes()
    payload += base_trans.astype("<f4").tobytes()
    payload += dc_fit.astype("<f4").tobytes()
    payload += np.asarray(centers, dtype="<f4").reshape(9).tobytes()
    payload += np.asarray(amplitudes, dtype="<f4").reshape(9).tobytes()
    payload += np.asarray(sigmas, dtype="<f4").reshape(9).tobytes()

    blob = _pack_with_crc(SPK_MAGIC_PRINT, SPK_FMT_VERSION, meta4, bytes(payload))
    assert len(blob) == EXPECTED_PRINT_SIZE, (
        f"SpkPrintFile size mismatch: got {len(blob)}, expected {EXPECTED_PRINT_SIZE}"
    )
    return blob


def pack_all_bootstrap(spektra_src: Path | None, bootstrap_core: Path, out_dir: Path) -> None:
    """Pure-NumPy/SciPy v2 packer bootstrapping colour-science tables from an existing CORE.SPK."""
    print(f"[MODE] Pure-NumPy/SciPy bootstrap mode (CORE={bootstrap_core})")
    core_tables = _read_bootstrap_core(bootstrap_core)
    data_dir = _resolve_spektra_data_dir(spektra_src)
    out_dir.mkdir(parents=True, exist_ok=True)
    log2_10 = math.log2(10.0)

    illums = core_tables["illums"]
    cmfs = core_tables["cmfs"]
    dichroic = core_tables["dichroic"]
    neutral_cc = core_tables["neutral_cc"]
    in_to_xyz_ref = core_tables["in_to_xyz_ref"]
    xyz_view_to_srgb = core_tables["xyz_view_to_srgb"]
    view_norm_y = core_tables["view_norm_y"]

    # Refresh neutral_cc from neutral_print_filters.json if present (identical to upstream)
    npf_path = data_dir / "filters" / "neutral_print_filters.json"
    if npf_path.is_file():
        npf = json.loads(npf_path.read_text(encoding="utf-8"))
        for pi, (_, pname, _) in enumerate(PRINT_CATALOG):
            for fi, (_, fname, _) in enumerate(FILM_CATALOG):
                vals = npf.get(pname, {}).get("TH-KG3", {}).get(fname)
                if vals is not None:
                    neutral_cc[pi, fi] = [float(v) for v in vals]

    xyz_view_to_bt2020, view_illum_xyz = _compute_bt2020_and_view_xyz(
        illums, cmfs, xyz_view_to_srgb, view_norm_y
    )

    # Spectral locus polygon (380..700 nm at 5 nm steps -> 65 vertices + closing vertex)
    cmfs_f64 = cmfs.astype(np.float64)
    xyz_loc = cmfs_f64[:65]
    xy_loc = xyz_loc[:, :2] / np.fmax(xyz_loc.sum(axis=-1, keepdims=True), 1e-12)
    locus = np.concatenate([xy_loc, xy_loc[:1]], axis=0)

    spectra_lut_path = data_dir / "luts" / "spectral_upsampling" / "irradiance_xy_tc.npy"
    spectra_lut = np.load(spectra_lut_path).astype(np.float64)

    print_idx_by_name = {name: i for i, (_, name, _) in enumerate(PRINT_CATALOG)}

    # Pack 20 filming stocks
    film_entries = bytearray()
    total_bytes = 0
    for fi, (short_fn, stock_name, ui_label) in enumerate(FILM_CATALOG):
        prof = _load_profile_json(data_dir, stock_name)
        info = prof["info"]
        pdata = prof["data"]

        is_pos = info["type"] == "positive"
        is_cine = info["use"] == "cine"
        flags = (SPK_FLAG_POSITIVE if is_pos else 0) | (SPK_FLAG_CINE if is_cine else 0)
        ref_idx = _ref_illum_idx(info["reference_illuminant"])
        view_idx = _view_illum_idx(info["viewing_illuminant"])
        def_p = print_idx_by_name.get(info.get("target_print") or "", 0)
        ah = _ah_level(info["antihalation"])

        film_entries += struct.pack(
            "<12s16s4B",
            _pad_ascii(short_fn, 12),
            _pad_ascii(ui_label, 16),
            def_p, flags, ref_idx, view_idx,
        )

        ch_d = np.array(pdata["channel_density"], dtype=np.float64)
        base_d = np.array(pdata["base_density"], dtype=np.float64)
        valid = np.isfinite(base_d) & np.all(np.isfinite(ch_d), axis=1)
        neg_ch_d_log2 = np.where(valid[:, None], -log2_10 * np.nan_to_num(ch_d), 0.0).astype(np.float32)
        base_trans = np.where(valid, np.power(10.0, -np.nan_to_num(base_d)), 0.0).astype(np.float32)

        dc = np.array(pdata["density_curves"], dtype=np.float64)
        dc_norm = np.nan_to_num(dc - np.nanmin(dc, axis=0))
        d_max = np.nanmax(dc_norm, axis=0).astype(np.float32)

        dir_m, dir_def_amt = _dir_matrix_for_stock(stock_name, is_pos)
        hal_rgb, hal_sig = _halation_for_stock(info["use"], info["antihalation"])
        d_min_gr = DEFAULT_GRAIN_DENSITY_MIN.astype(np.float32)

        dcl_raw = np.array(pdata.get("density_curves_layers", []), dtype=np.float64)
        grain_layer_max, grain_curve_rms = _compute_grain_tables(dc_norm, d_max, dcl_raw, d_min_gr)

        sens = np.nan_to_num(np.power(10.0, np.array(pdata["log_sensitivity"], dtype=np.float64)))
        wp = np.array(pdata.get("hanatos2025_adaptation_window_params", []), dtype=np.float64)
        tc192 = _compute_hanatos2025_tc_lut_np(
            sens, wp, illums[ref_idx].astype(np.float64), cmfs_f64, spectra_lut, locus
        )

        film_raw_mat, film_raw_inv = _fit_film_raw_matrices(tc192, in_to_xyz_ref, ref_idx)
        tc96_fp16 = _resample_tc_lut_fp16(tc192)

        blob = _pack_film_blob(
            fi, flags, ref_idx, view_idx, def_p, ah, ui_label,
            neg_ch_d_log2, base_trans, dc_norm, d_max,
            dir_m, dir_def_amt, hal_rgb, hal_sig,
            DEFAULT_SCATTER_CORE_UM, DEFAULT_SCATTER_TAIL_UM, DEFAULT_SCATTER_TAIL_W,
            d_min_gr, grain_layer_max, grain_curve_rms,
            film_raw_mat, film_raw_inv, tc96_fp16,
        )
        (out_dir / short_fn).write_bytes(blob)
        total_bytes += len(blob)
        print(
            f"[FILM {fi+1:02d}/20] {short_fn}  {ui_label:16s}  valid_wl={int(valid.sum()):2d}/81  "
            f"rms=[{grain_curve_rms.min():.4f}..{grain_curve_rms.max():.4f}]  size={len(blob)} B"
        )

    # Pack 8 printing stocks
    print_entries = bytearray()
    for pi, (short_fn, stock_name, ui_label) in enumerate(PRINT_CATALOG):
        prof = _load_profile_json(data_dir, stock_name)
        info = prof["info"]
        pdata = prof["data"]

        is_pos = info["type"] == "positive"
        is_cine = info["use"] == "cine"
        flags = (SPK_FLAG_POSITIVE if is_pos else 0) | (SPK_FLAG_CINE if is_cine else 0)
        view_idx = _view_illum_idx(info["viewing_illuminant"])

        print_entries += struct.pack(
            "<12s16s4B",
            _pad_ascii(short_fn, 12),
            _pad_ascii(ui_label, 16),
            0, flags, 0, view_idx,
        )

        sens = np.nan_to_num(np.power(10.0, np.array(pdata["log_sensitivity"], dtype=np.float64))).astype(np.float32)
        ch_d = np.array(pdata["channel_density"], dtype=np.float64)
        base_d = np.array(pdata["base_density"], dtype=np.float64)
        valid = np.isfinite(base_d) & np.all(np.isfinite(ch_d), axis=1)
        neg_ch_d_log2 = np.where(valid[:, None], -log2_10 * np.nan_to_num(ch_d), 0.0).astype(np.float32)
        base_trans = np.where(valid, np.power(10.0, -np.nan_to_num(base_d)), 0.0).astype(np.float32)

        dcm = pdata["density_curves_model"]
        centers = np.array(dcm["centers"], dtype=np.float64)
        amplitudes = np.array(dcm["amplitudes"], dtype=np.float64)
        sigmas = np.array(dcm["sigmas"], dtype=np.float64)
        dc_fit = _evaluate_fitted_density_np(LOG_EXPOSURE_GRID, centers, amplitudes, sigmas, info["type"]).astype(np.float32)

        blob = _pack_print_blob(
            pi, flags, view_idx, ui_label,
            sens, neg_ch_d_log2, base_trans, dc_fit,
            centers, amplitudes, sigmas,
        )
        (out_dir / short_fn).write_bytes(blob)
        total_bytes += len(blob)
        print(f"[PRNT {pi+1:02d}/08] {short_fn}  {ui_label:16s}  valid_wl={int(valid.sum()):2d}/81  size={len(blob)} B")

    total_bytes += _pack_core_file(
        out_dir,
        illums, cmfs, dichroic, neutral_cc,
        in_to_xyz_ref, xyz_view_to_srgb, xyz_view_to_bt2020,
        view_norm_y, view_illum_xyz,
        bytes(film_entries), bytes(print_entries),
    )
    print(f"[DONE] Packed v{SPK_FMT_VERSION} (28 stocks + CORE.SPK) -> {out_dir} (total {total_bytes:,} B = {total_bytes / 1024.0:.1f} KiB)")


def pack_all_colour(spektra_src: Path | None, out_dir: Path) -> None:
    """Full colour-science + upstream spektrafilm v2 packer."""
    print("[MODE] Full colour-science + upstream spektrafilm mode")
    (
        colour, LOG_EXPOSURE, STANDARD_OBSERVER_CMFS,
        custom_dichroic_filters, compute_dir_couplers_matrix, standard_illuminant,
        load_profile, init_params, digest_params, InputGamutCompressSpec,
        _evaluate_fitted_density, _illuminant_to_xy, compute_hanatos2025_tc_lut,
    ) = _import_spektrafilm(spektra_src)

    out_dir.mkdir(parents=True, exist_ok=True)
    log2_10 = math.log2(10.0)
    print_idx_by_name = {name: i for i, (_, name, _) in enumerate(PRINT_CATALOG)}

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
            ).T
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

    xyz_view_to_bt2020, view_illum_xyz = _compute_bt2020_and_view_xyz(
        illums, cmfs, xyz_view_to_srgb, view_norm_y
    )

    # 4. Pack all 20 filming stocks (F01..F20.SPF)
    film_entries = bytearray()
    igc_spec = InputGamutCompressSpec(active=True, algorithm="xy", knee=(0.0, 1.0, 6.0))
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

        ch_d = np.asarray(prof.data.channel_density, dtype=np.float64)
        base_d = np.asarray(prof.data.base_density, dtype=np.float64)
        valid = np.isfinite(base_d) & np.all(np.isfinite(ch_d), axis=1)
        neg_ch_d_log2 = np.where(valid[:, None], -log2_10 * np.nan_to_num(ch_d), 0.0).astype(np.float32)
        base_trans = np.where(valid, np.power(10.0, -np.nan_to_num(base_d)), 0.0).astype(np.float32)

        dc = np.asarray(prof.data.density_curves, dtype=np.float64)
        dc_norm = np.nan_to_num(dc - np.nanmin(dc, axis=0))
        d_max = np.nanmax(dc_norm, axis=0).astype(np.float32)

        dir_m = compute_dir_couplers_matrix(dp.film_render.dir_couplers).astype(np.float32).reshape(9)
        dir_def_amt = float(dp.film_render.dir_couplers.amount) if dp.film_render.dir_couplers.active else 0.0

        hal_rgb = np.asarray(dp.film_render.halation.halation_strength, dtype=np.float32)
        hal_sig_val = dp.film_render.halation.halation_first_sigma_um
        hal_sig = float(hal_sig_val[0]) if isinstance(hal_sig_val, (tuple, list, np.ndarray)) else float(hal_sig_val)
        scatter_core_um = tuple(float(v) for v in dp.film_render.halation.scatter_core_um)
        scatter_tail_um = tuple(float(v) for v in dp.film_render.halation.scatter_tail_um)
        scatter_tail_w = tuple(float(v) for v in dp.film_render.halation.scatter_tail_weight)
        d_min_gr = np.asarray(dp.film_render.grain.density_min, dtype=np.float32)

        dcl_raw = np.asarray(prof.data.density_curves_layers, dtype=np.float64)
        grain_layer_max, grain_curve_rms = _compute_grain_tables(dc_norm, d_max, dcl_raw, d_min_gr)

        sens = np.nan_to_num(np.power(10.0, np.asarray(prof.data.log_sensitivity, dtype=np.float64)))
        adapt = prof.hanatos2025_adaptation()
        adapt.apply_window = True
        adapt.apply_surface = False
        adapt.spectral_gaussian_blur = 0.0
        tc192 = compute_hanatos2025_tc_lut(sens, adapt, gamut_compress=igc_spec)

        film_raw_mat, film_raw_inv = _fit_film_raw_matrices(tc192, in_to_xyz_ref, ref_idx)
        tc96_fp16 = _resample_tc_lut_fp16(tc192)

        blob = _pack_film_blob(
            fi, flags, ref_idx, view_idx, def_p, ah, ui_label,
            neg_ch_d_log2, base_trans, dc_norm, d_max,
            dir_m, dir_def_amt, hal_rgb, hal_sig,
            scatter_core_um, scatter_tail_um, scatter_tail_w,
            d_min_gr, grain_layer_max, grain_curve_rms,
            film_raw_mat, film_raw_inv, tc96_fp16,
        )
        (out_dir / short_fn).write_bytes(blob)
        total_bytes += len(blob)
        print(
            f"[FILM {fi+1:02d}/20] {short_fn}  {ui_label:16s}  valid_wl={int(valid.sum()):2d}/81  "
            f"rms=[{grain_curve_rms.min():.4f}..{grain_curve_rms.max():.4f}]  size={len(blob)} B"
        )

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

        dcm = prof.data.density_curves_model
        dc_fit = _evaluate_fitted_density(LOG_EXPOSURE, dcm, prof.info.type).astype(np.float32)

        blob = _pack_print_blob(
            pi, flags, view_idx, ui_label,
            sens, neg_ch_d_log2, base_trans, dc_fit,
            dcm.centers, dcm.amplitudes, dcm.sigmas,
        )
        (out_dir / short_fn).write_bytes(blob)
        total_bytes += len(blob)
        print(f"[PRNT {pi+1:02d}/08] {short_fn}  {ui_label:16s}  valid_wl={int(valid.sum()):2d}/81  size={len(blob)} B")

    total_bytes += _pack_core_file(
        out_dir,
        illums, cmfs, dichroic, neutral_cc,
        in_to_xyz_ref, xyz_view_to_srgb, xyz_view_to_bt2020,
        view_norm_y, view_illum_xyz,
        bytes(film_entries), bytes(print_entries),
    )
    print(f"[DONE] Packed v{SPK_FMT_VERSION} (28 stocks + CORE.SPK) -> {out_dir} (total {total_bytes:,} B = {total_bytes / 1024.0:.1f} KiB)")


def pack_all(spektra_src: Path | None, out_dir: Path, bootstrap_core: Path | None = None) -> None:
    if bootstrap_core is not None:
        pack_all_bootstrap(spektra_src, bootstrap_core, out_dir)
        return
    try:
        import colour  # noqa: F401
        has_colour = True
    except ImportError:
        has_colour = False

    if has_colour:
        pack_all_colour(spektra_src, out_dir)
    else:
        fallback = _find_default_bootstrap_core(out_dir)
        if fallback is None:
            raise RuntimeError(
                "`colour-science` is not installed and no existing CORE.SPK was found. "
                "Install `colour-science` or pass `--bootstrap-core <path/to/CORE.SPK>`."
            )
        pack_all_bootstrap(spektra_src, fallback, out_dir)


def main() -> None:
    ap = argparse.ArgumentParser(description="Pack spektrafilm data into DC-S5 FAT32 8.3 v2 binary assets")
    ap.add_argument("--spektra-src", type=Path, default=None, help="Path to spektrafilm repo root")
    ap.add_argument("--bootstrap-core", type=Path, default=None, help="Existing v1/v2 CORE.SPK for pure-NumPy/SciPy mode")
    ap.add_argument("--out-dir", type=Path, default=Path("out/spk"), help="Output directory (deploy to A:\\SPK\\)")
    args = ap.parse_args()
    pack_all(args.spektra_src, args.out_dir, args.bootstrap_core)


if __name__ == "__main__":
    main()
