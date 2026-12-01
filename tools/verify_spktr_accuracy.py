#!/usr/bin/env python3
"""Golden-Reference Accuracy Verifier (v2): Compare C spktr_engine.h against Python spektrafilm.

Exercises:
  - CAM16-UCS (upstream default, gc_mode=0) & Oklch (gc_mode=1)
  - Negative->Print->Scan and direct slide scan (Velvia 100)
  - Enlarger Y/M CC filter shifts
  - Film push/pull gamma (film_gamma != 1.0)
  - Print preflash exposure combined with Y/M CC filter shifts (verifies neutral preflash illuminant)
  - Print s023 coupled-gamma morph + Gumbel developer exhaustion (dev_exhaust > 0)
  - Deterministic viewing glare (glare_x100 > 0)
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import os
import subprocess
import sys
import types
from pathlib import Path

import numpy as np

GC_ALGO_BY_MODE = {
    0: "cam16ucs",
    1: "oklch",
    2: "aces_rgc",
    3: "off",
}


@dataclass(frozen=True)
class VerifyCase:
    label: str
    film: str
    print_stock: str
    f_bin: str
    p_bin: str
    scan_film: bool = False
    ev: float = 0.0
    y_shift: int = 0
    m_shift: int = 0
    gc_mode: int = 0          # 0=CAM16-UCS (upstream default), 1=Oklch, 2=ACES-RGC, 3=Off
    input_cs: int = 0         # 0=V-Log(V-Gamut), 1=sRGB/709, 2=HLG(BT.2020)
    out_mode: int = 0         # 0=sRGB
    film_gamma_x100: int = 100
    print_exp_x10: int = 0
    print_gamma_x100: int = 100
    preflash_pct: int = 0     # preflash_exposure * 1000 (e.g. 50 -> 0.05)
    dev_exhaust_pct: int = 0  # developer_exhaustion * 100 (e.g. 50 -> 0.50)
    glare_x100: int = 0       # glare.percent * 100 (e.g. 3 -> 0.03%, 50 -> 0.50%)


DEFAULT_CASES: list[VerifyCase] = [
    VerifyCase("Portra 400 + Endura (CAM16)",   "kodak_portra_400",   "kodak_portra_endura",             "F01.SPF", "P01.SPP", gc_mode=0),
    VerifyCase("Portra 400 + Endura (Oklch)",   "kodak_portra_400",   "kodak_portra_endura",             "F01.SPF", "P01.SPP", gc_mode=1),
    VerifyCase("Portra 400 (Y+15, M-10)",       "kodak_portra_400",   "kodak_portra_endura",             "F01.SPF", "P01.SPP", y_shift=15, m_shift=-10, gc_mode=0),
    VerifyCase("Vision3 500T + Kodak 2383",     "kodak_vision3_500t", "kodak_2383",                      "F13.SPF", "P07.SPP", gc_mode=0),
    VerifyCase("Fuji Pro 400H + Crystal",       "fujifilm_pro_400h",  "fujifilm_crystal_archive_typeii", "F14.SPF", "P06.SPP", gc_mode=0),
    VerifyCase("Velvia 100 (Slide Scan)",       "fujifilm_velvia_100","kodak_portra_endura",             "F17.SPF", "P01.SPP", scan_film=True, gc_mode=0),
    VerifyCase("Portra 400 (film_gamma=1.20)",  "kodak_portra_400",   "kodak_portra_endura",             "F01.SPF", "P01.SPP", film_gamma_x100=120, gc_mode=0),
    VerifyCase("Portra 400 (preflash+Y/M)",     "kodak_portra_400",   "kodak_portra_endura",             "F01.SPF", "P01.SPP", y_shift=15, m_shift=-10, preflash_pct=50, gc_mode=0),
    VerifyCase("Portra 400 (exhaust+pGamma)",   "kodak_portra_400",   "kodak_portra_endura",             "F01.SPF", "P01.SPP", print_gamma_x100=115, dev_exhaust_pct=50, gc_mode=0),
    VerifyCase("Portra 400 (glare 0.50%)",      "kodak_portra_400",   "kodak_portra_endura",             "F01.SPF", "P01.SPP", glare_x100=50, gc_mode=0),
]


def main() -> None:
    ap = argparse.ArgumentParser(description="Verify C spktr_engine.h v2 accuracy against unmodified Python spektrafilm")
    ap.add_argument("--spektra-src", type=Path, required=True)
    ap.add_argument("--spk-dir", type=Path, default=Path("out/spk"))
    ap.add_argument("--c-exe", type=Path, default=Path("build/test_spktr_accuracy.exe"))
    ap.add_argument("--grid", type=int, default=17)
    args = ap.parse_args()

    os.environ["NUMBA_NUM_THREADS"] = "1"
    src_dir = args.spektra_src / "src" if (args.spektra_src / "src" / "spektrafilm").is_dir() else args.spektra_src
    sys.path.insert(0, str(src_dir))

    import colour
    for m in ("OpenImageIO", "rawpy", "exiv2", "lensfunpy"):
        if m not in sys.modules:
            sys.modules[m] = types.ModuleType(m)

    from spektrafilm.runtime.api import Simulator, digest_params, init_params
    from spektrafilm.utils.gamut_compression import OutputGamutCompressSpec
    from spektrafilm.utils.morph_curves import PrintCurvesMorphParams

    n = args.grid
    axis = np.linspace(0.0, 1.0, n, dtype=np.float64)
    bb, gg, rr = np.meshgrid(axis, axis, axis, indexing="ij")
    rgb_enc = np.stack([rr, gg, bb], axis=-1).reshape(n, n * n, 3)
    rgb_lin = np.maximum(colour.cctf_decoding(rgb_enc, function="V-Log"), 0.0)

    all_ok = True
    out_tmp = args.c_exe.parent / "_c_verify.bin"
    for case in DEFAULT_CASES:
        cmd = [
            str(args.c_exe),
            str(args.spk_dir),
            case.f_bin,
            case.p_bin,
            str(out_tmp),
            str(n),
            "1" if case.scan_film else "0",
            str(int(round(case.ev * 10))),
            str(case.y_shift),
            str(case.m_shift),
            str(case.gc_mode),
            str(case.input_cs),
            str(case.out_mode),
            str(case.film_gamma_x100),
            str(case.print_exp_x10),
            str(case.print_gamma_x100),
            str(case.preflash_pct),
            str(case.dev_exhaust_pct),
            str(case.glare_x100),
        ]
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)

        p = init_params(film_profile=case.film, print_profile=case.print_stock)
        p.debug.lut_mode = True
        p.io.input_color_space = "V-Gamut"
        p.io.input_cctf_decoding = False
        p.io.output_color_space = "sRGB"
        p.io.output_cctf_encoding = True
        p.io.scan_film = case.scan_film
        p.film_render.density_curve_gamma = case.film_gamma_x100 * 0.01
        p.enlarger.y_filter_shift = float(case.y_shift)
        p.enlarger.m_filter_shift = float(case.m_shift)
        p.enlarger.preflash_exposure = case.preflash_pct * 0.001
        if case.print_gamma_x100 != 100 or case.dev_exhaust_pct != 0:
            p.print_render.density_curves_morph = PrintCurvesMorphParams(
                active=True,
                gamma_factor=case.print_gamma_x100 * 0.01,
                developer_exhaustion=case.dev_exhaust_pct * 0.01,
            )
        p.io.output_gamut_compress = OutputGamutCompressSpec(algorithm=GC_ALGO_BY_MODE[case.gc_mode])
        p.settings.use_enlarger_lut = False
        p.settings.use_scanner_lut = False

        dp = digest_params(p)
        # Re-apply explicit overrides that lut_mode zeros inside digest_params
        if case.ev != 0.0:
            dp.camera.exposure_compensation_ev = case.ev
        if case.print_exp_x10 != 0:
            dp.enlarger.print_exposure = 2.0 ** (case.print_exp_x10 * 0.1)
        if case.glare_x100 > 0:
            dp.print_render.glare.active = True
            dp.print_render.glare.percent = case.glare_x100 * 0.01
            dp.print_render.glare.roughness = 0.0
            dp.print_render.glare.blur = 0.0

        py_out = np.clip(Simulator(dp).process(rgb_lin), 0.0, 1.0).reshape(-1, 3)

        c_out = np.fromfile(out_tmp, dtype=np.float32).reshape(-1, 3).astype(np.float64)
        diff = np.abs(py_out - c_out)
        rmse_8 = float(np.sqrt(np.mean(diff ** 2)) * 255.0)
        lab_py = colour.XYZ_to_Lab(colour.RGB_to_XYZ(py_out, "sRGB", apply_cctf_decoding=True))
        lab_c = colour.XYZ_to_Lab(colour.RGB_to_XYZ(c_out, "sRGB", apply_cctf_decoding=True))
        de = colour.delta_E(lab_py, lab_c, method="CIE 2000")
        mean_de = float(np.mean(de))
        p95_de = float(np.percentile(de, 95))
        p99_de = float(np.percentile(de, 99))
        max_de = float(np.max(de))
        ok = (mean_de < 0.35 and p95_de < 1.5)
        all_ok = all_ok and ok
        tag = "PASS" if ok else "WARN"
        print(
            f"[{tag}] {case.label:29s} | RMSE={rmse_8:5.3f}/255 | "
            f"dE00: mean={mean_de:.4f}  p95={p95_de:.4f}  p99={p99_de:.4f}  max={max_de:.4f}"
        )

    if not all_ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
