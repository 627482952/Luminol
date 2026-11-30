#!/usr/bin/env python3
"""Golden-Reference Accuracy Verifier: Compare C spktr_engine.h against Python spektrafilm v0.3.4."""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import types
from pathlib import Path

import numpy as np


def main() -> None:
    ap = argparse.ArgumentParser(description="Verify C spktr_engine.h accuracy against unmodified Python spektrafilm")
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

    n = args.grid
    axis = np.linspace(0.0, 1.0, n, dtype=np.float64)
    bb, gg, rr = np.meshgrid(axis, axis, axis, indexing="ij")
    rgb_enc = np.stack([rr, gg, bb], axis=-1).reshape(n, n * n, 3)
    rgb_lin = np.maximum(colour.cctf_decoding(rgb_enc, function="V-Log"), 0.0)

    cases = [
        ("Portra 400 + Endura",       "kodak_portra_400",   "kodak_portra_endura",             "F01.SPF", "P01.SPP", False, 0.0,  0,  0),
        ("Portra 400 (Y+15, M-10)",   "kodak_portra_400",   "kodak_portra_endura",             "F01.SPF", "P01.SPP", False, 0.0, 15, -10),
        ("Vision3 500T + Kodak 2383", "kodak_vision3_500t", "kodak_2383",                      "F13.SPF", "P07.SPP", False, 0.0,  0,  0),
        ("Fuji Pro 400H + Crystal",   "fujifilm_pro_400h",  "fujifilm_crystal_archive_typeii", "F14.SPF", "P06.SPP", False, 0.0,  0,  0),
        ("Velvia 100 (Slide Scan)",   "fujifilm_velvia_100","kodak_portra_endura",             "F17.SPF", "P01.SPP", True,  0.0,  0,  0),
    ]

    all_ok = True
    out_tmp = args.c_exe.parent / "_c_verify.bin"
    for label, film, pr, f_bin, p_bin, sf, ev, ys, ms in cases:
        subprocess.run([
            str(args.c_exe), str(args.spk_dir), f_bin, p_bin, str(out_tmp),
            str(n), "1" if sf else "0", str(int(round(ev * 10))), str(ys), str(ms), "0",
        ], check=True, stdout=subprocess.DEVNULL)

        p = init_params(film_profile=film, print_profile=pr)
        p.debug.lut_mode = True
        p.io.input_color_space = "V-Gamut"
        p.io.input_cctf_decoding = False
        p.io.output_color_space = "sRGB"
        p.io.output_cctf_encoding = True
        p.io.scan_film = sf
        p.camera.exposure_compensation_ev = ev
        p.enlarger.y_filter_shift = float(ys)
        p.enlarger.m_filter_shift = float(ms)
        p.io.output_gamut_compress = OutputGamutCompressSpec(algorithm="oklch")
        p.settings.use_enlarger_lut = False
        p.settings.use_scanner_lut = False
        py_out = np.clip(Simulator(digest_params(p)).process(rgb_lin), 0.0, 1.0).reshape(-1, 3)

        c_out = np.fromfile(out_tmp, dtype=np.float32).reshape(-1, 3).astype(np.float64)
        diff = np.abs(py_out - c_out)
        rmse_8 = float(np.sqrt(np.mean(diff ** 2)) * 255.0)
        max_8 = float(np.max(diff) * 255.0)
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
        print(f"[{tag}] {label:26s} | RMSE={rmse_8:5.3f}/255 | dE00: mean={mean_de:.4f}  p95={p95_de:.4f}  p99={p99_de:.4f}  max={max_de:.4f}")

    if not all_ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
