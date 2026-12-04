#!/usr/bin/env python3
"""
bench.py — Unified CLI, Sony-Parity Scoring Gate, & PIL Diagnostic Dashboard for Lumix S5 AF-C Sim.

Usage examples:
  python3 tools/af_sim/bench.py --mode fast --plot
  python3 tools/af_sim/bench.py --mode 2d --lenses lumix_s_50_18,sigma_85_14_art --plot
  python3 tools/af_sim/bench.py --mode calibrate
  python3 tools/af_sim/bench.py --mode sil
  python3 tools/af_sim/bench.py --mode fast --plugin-so build/af_sim/my_cand.so --plot
"""
import argparse
import csv
import json
import math
import os
import statistics
import subprocess
import sys
from PIL import Image, ImageDraw

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
CORE_DIR = os.path.join(os.path.dirname(__file__), "core")
BUILD_DIR = os.path.join(REPO_ROOT, "build/af_sim")
REPORT_DIR = os.path.join(BUILD_DIR, "reports")
AFSIM_BIN = os.path.join(BUILD_DIR, "afsim")


def ensure_built():
    if not os.path.exists(AFSIM_BIN):
        subprocess.run(["make", "-C", CORE_DIR], check=True)


def gap_closed(cand, stock, sony, higher_is_better=True):
    denom = (sony - stock) if higher_is_better else (stock - sony)
    if abs(denom) < 1e-6:
        return 100.0
    num = (cand - stock) if higher_is_better else (stock - cand)
    return max(-100.0, min(150.0, 100.0 * num / denom))


def print_sony_parity_report(data):
    eps = data["episodes"]
    ctrls = sorted({e["ctrl"] for e in eps})
    lenses = sorted({e["lens"] for e in eps})
    tracks = ["DYNAMIC", "RACK", "TRACK", "STATIC", "BURST"]

    print(f"\n=== AF-C Benchmark Summary ({data['optics_mode'].upper()}, {data['total_frames']} frames in {data['elapsed_s']:.2f}s = {data['sim_fps']:.0f} sim-fps) ===")

    # 1. Per-Track Hit@1DoF comparison
    hdr = f"{'Track':10s} | " + " | ".join(f"{c:14s}" for c in ctrls)
    print("\n--- Per-Track Mean Hit@1DoF (%) ---")
    print(hdr)
    print("-" * len(hdr))
    for tr in tracks:
        vals = []
        for c in ctrls:
            sub = [e["hit_1dof"] for e in eps if e["ctrl"] == c and e["track"] == tr]
            vals.append(f"{statistics.mean(sub):13.1f}%" if sub else f"{'n/a':>14s}")
        print(f"{tr:10s} | " + " | ".join(vals))

    # 2. Per-Lens Hit@1DoF comparison (checks multi-lens & No-DFD 3rd-party generalization!)
    print("\n--- Per-Lens Mean Hit@1DoF (%) ---")
    hdr_l = f"{'Lens':18s} | " + " | ".join(f"{c:14s}" for c in ctrls)
    print(hdr_l)
    print("-" * len(hdr_l))
    for ln in lenses:
        vals = []
        for c in ctrls:
            sub = [e["hit_1dof"] for e in eps if e["ctrl"] == c and e["lens"] == ln]
            vals.append(f"{statistics.mean(sub):13.1f}%" if sub else f"{'n/a':>14s}")
        print(f"{ln:18s} | " + " | ".join(vals))

    # 3. Sony-Parity Gate for any non-baseline candidate controller
    cands = [c for c in ctrls if c not in ("stock_s5", "sony_pdaf_ref", "physics_oracle")]
    if cands and "stock_s5" in ctrls and "sony_pdaf_ref" in ctrls:
        for cand in cands:
            def agg(ctrl, key, pred=lambda e: True):
                s = [e[key] for e in eps if e["ctrl"] == ctrl and pred(e)]
                return statistics.mean(s) if s else 0.0

            g_hit1 = gap_closed(agg(cand, "hit_1dof"), agg("stock_s5", "hit_1dof"), agg("sony_pdaf_ref", "hit_1dof"), True)
            g_dyn = gap_closed(
                agg(cand, "hit_1dof", lambda e: e["track"] == "DYNAMIC"),
                agg("stock_s5", "hit_1dof", lambda e: e["track"] == "DYNAMIC"),
                agg("sony_pdaf_ref", "hit_1dof", lambda e: e["track"] == "DYNAMIC"),
                True,
            )
            g_rms = gap_closed(agg(cand, "rms_dof"), agg("stock_s5", "rms_dof"), agg("sony_pdaf_ref", "rms_dof"), False)
            g_set = gap_closed(
                agg(cand, "t_settle_ms", lambda e: e["t_settle_ms"] > 0),
                agg("stock_s5", "t_settle_ms", lambda e: e["t_settle_ms"] > 0),
                agg("sony_pdaf_ref", "t_settle_ms", lambda e: e["t_settle_ms"] > 0),
                False,
            )
            g_hunt = gap_closed(
                agg(cand, "hunt_p90", lambda e: e["track"] == "STATIC"),
                agg("stock_s5", "hunt_p90", lambda e: e["track"] == "STATIC"),
                agg("sony_pdaf_ref", "hunt_p90", lambda e: e["track"] == "STATIC"),
                False,
            )
            g_nodfd = gap_closed(
                agg(cand, "hit_1dof", lambda e: e["lens"] in ("sigma_85_14_art", "stress_inv_35_14")),
                agg("stock_s5", "hit_1dof", lambda e: e["lens"] in ("sigma_85_14_art", "stress_inv_35_14")),
                agg("sony_pdaf_ref", "hit_1dof", lambda e: e["lens"] in ("sigma_85_14_art", "stress_inv_35_14")),
                True,
            )

            composite = 0.25 * g_hit1 + 0.25 * g_dyn + 0.15 * g_rms + 0.15 * g_set + 0.10 * g_hunt + 0.10 * g_nodfd
            # Check lens regression
            worst_delta = min(
                agg(cand, "hit_1dof", lambda e, l=ln: e["lens"] == l)
                - agg("stock_s5", "hit_1dof", lambda e, l=ln: e["lens"] == l)
                for ln in lenses
            )

            if composite < 30.0:
                verdict = "REJECT_MINOR_GAIN (<30% Sony gap closed)"
            elif composite >= 75.0 and worst_delta >= -2.0:
                verdict = "SONY_CLASS_PASS (>=75% Sony gap closed, zero lens regression)"
            else:
                verdict = "PARTIAL_PROGRESS (keep iterating toward >=75%)"

            print(f"\n=== Sony-Parity Gate: `{cand}` ===")
            print(f"  Overall Hit@1DoF Gap Closed : {g_hit1:6.1f}%")
            print(f"  Dynamic Track Gap Closed    : {g_dyn:6.1f}%")
            print(f"  Defocus RMS Gap Closed      : {g_rms:6.1f}%")
            print(f"  Rack Settle Time Gap Closed : {g_set:6.1f}%")
            print(f"  Static Anti-Hunt Gap Closed : {g_hunt:6.1f}%")
            print(f"  No-DFD 3rd-Party Gap Closed : {g_nodfd:6.1f}%")
            print(f"  Worst Single-Lens Delta     : {worst_delta:+6.1f} pp")
            print(f"  COMPOSITE SONY-PARITY SCORE : {composite:6.1f}%  -->  {verdict}")


def hit_to_rgb(pct):
    """Map Hit@1DoF [0..100] -> Red -> Amber -> Emerald."""
    p = max(0.0, min(100.0, pct)) / 100.0
    if p < 0.5:
        t = p * 2.0
        return (int(195 + 35 * t), int(50 + 135 * t), int(55))
    t = (p - 0.5) * 2.0
    return (int(230 - 190 * t), int(185 + 25 * t), int(55 + 65 * t))


def render_heatmap(data, out_png):
    eps = data["episodes"]
    ctrls = [c for c in ("stock_s5", "sony_pdaf_ref", "physics_oracle") if any(e["ctrl"] == c for e in eps)]
    ctrls += [c for c in sorted({e["ctrl"] for e in eps}) if c not in ctrls]
    lenses = sorted({e["lens"] for e in eps})
    scenarios = sorted({e["scenario"] for e in eps})

    cell_w, cell_h = 56, 22
    left_w, top_h = 155, 58
    panel_gap = 28
    panel_h = top_h + len(lenses) * cell_h + 16
    img_w = left_w + len(scenarios) * cell_w + 24
    img_h = len(ctrls) * (panel_h + panel_gap) + 32

    img = Image.new("RGB", (img_w, img_h), (20, 22, 28))
    draw = ImageDraw.Draw(img)

    lookup = {(e["ctrl"], e["lens"], e["scenario"]): e["hit_1dof"] for e in eps}

    for pi, ctrl in enumerate(ctrls):
        y0 = 16 + pi * (panel_h + panel_gap)
        mean_h1 = statistics.mean(e["hit_1dof"] for e in eps if e["ctrl"] == ctrl)
        draw.text((14, y0), f"Controller: {ctrl}   |   Mean Hit@1DoF = {mean_h1:.1f}%", fill=(235, 240, 250))
        for si, sc in enumerate(scenarios):
            cx = left_w + si * cell_w
            short_sc = sc.split("_")[0]
            draw.text((cx + 8, y0 + 24), short_sc, fill=(180, 190, 210))
        for li, ln in enumerate(lenses):
            ry = y0 + top_h + li * cell_h
            draw.text((10, ry + 4), ln[:20], fill=(210, 218, 232))
            for si, sc in enumerate(scenarios):
                cx = left_w + si * cell_w
                val = lookup.get((ctrl, ln, sc), 0.0)
                col = hit_to_rgb(val)
                draw.rectangle([cx + 1, ry + 1, cx + cell_w - 2, ry + cell_h - 2], fill=col)
                draw.text((cx + 10, ry + 5), f"{val:4.0f}%", fill=(15, 18, 22))

    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    img.save(out_png)
    print(f"[PLOT] Saved heatmap: {out_png}")


def render_waveforms(lens_id, mode, plugin_so, out_png):
    panels = [
        "D1_APPROACH_WALK",
        "D2_APPROACH_RUN",
        "R1_NEAR_TO_FAR",
        "R3_OCCLUDER_PASS",
        "S1_STATIC_NOISY_BG",
        "B1_STILLS_BURST_7FPS",
    ]
    ctrls = [("stock_s5", (235, 85, 85)), ("sony_pdaf_ref", (70, 210, 145))]
    if plugin_so:
        ctrls.append(("candidate", (90, 175, 255)))

    pw, ph = 420, 210
    cols, rows = 2, 3
    img = Image.new("RGB", (cols * pw + 30, rows * ph + 55), (18, 20, 26))
    draw = ImageDraw.Draw(img)
    draw.text((16, 12), f"Focus Tracking Waveforms ({lens_id}, mode={mode})  |  White=True Z, Red=Stock S5, Green=Sony PDAF", fill=(235, 240, 250))

    os.makedirs(REPORT_DIR, exist_ok=True)
    for idx, sc in enumerate(panels):
        gx, gy = idx % cols, idx // cols
        x0 = 15 + gx * pw
        y0 = 42 + gy * ph
        draw.rectangle([x0, y0, x0 + pw - 12, y0 + ph - 12], outline=(55, 62, 78), fill=(26, 29, 38))
        draw.text((x0 + 8, y0 + 6), sc, fill=(220, 228, 245))

        traces = {}
        for cname, _ in ctrls:
            csv_p = os.path.join(REPORT_DIR, f"tmp_{sc}_{cname}.csv")
            cmd = [AFSIM_BIN, "--mode", mode, "--lens", lens_id, "--scenario", sc,
                   "--trace-ctrl", cname, "--trace-csv", csv_p]
            if plugin_so and cname == "candidate":
                cmd += ["--plugin-so", plugin_so]
            subprocess.run(cmd, check=True, stdout=subprocess.PIPE)
            with open(csv_p) as f:
                traces[cname] = list(csv.DictReader(f))

        # Plot in encoder step space (normalized to episode range)
        ref_rows = traces["stock_s5"]
        all_p = [int(r["true_pos"]) for r in ref_rows]
        for tr in traces.values():
            all_p += [int(r["enc_pos"]) for r in tr]
        p_min, p_max = min(all_p) - 200, max(all_p) + 200
        if p_max <= p_min:
            p_max = p_min + 1000

        px1, py1, px2, py2 = x0 + 10, y0 + 24, x0 + pw - 22, y0 + ph - 22

        def map_pt(fi, pos, n):
            tx = px1 + int((px2 - px1) * fi / max(1, n - 1))
            ty = py2 - int((py2 - py1) * (pos - p_min) / (p_max - p_min))
            return (tx, ty)

        n = len(ref_rows)
        # Shade occluder frames
        for i, r in enumerate(ref_rows):
            if int(r["occ_active"]):
                tx = px1 + int((px2 - px1) * i / max(1, n - 1))
                draw.line([(tx, py1), (tx, py2)], fill=(65, 48, 36), width=1)

        # True target curve (white)
        pts_gt = [map_pt(i, int(r["true_pos"]), n) for i, r in enumerate(ref_rows)]
        draw.line(pts_gt, fill=(235, 235, 240), width=2)

        # Controller curves
        for cname, col in ctrls:
            tr = traces[cname]
            pts = [map_pt(i, int(r["enc_pos"]), len(tr)) for i, r in enumerate(tr)]
            draw.line(pts, fill=col, width=2)

    img.save(out_png)
    print(f"[PLOT] Saved waveforms: {out_png}")


def render_sample_2d_y(out_png):
    raw_y = os.path.join(REPORT_DIR, "sample_y.raw")
    tmp_csv = os.path.join(REPORT_DIR, "tmp_sample_y.csv")
    subprocess.run(
        [AFSIM_BIN, "--mode", "2d", "--lens", "lumix_s_50_18", "--scenario", "R3_OCCLUDER_PASS",
         "--trace-ctrl", "sony_pdaf_ref", "--trace-csv", tmp_csv, "--sample-y", raw_y],
        check=True,
        stdout=subprocess.PIPE,
    )
    buf = open(raw_y, "rb").read()
    img = Image.new("L", (406, 270))
    px = img.load()
    for y in range(270):
        row_off = y * 512
        for x in range(406):
            px[x, y] = buf[row_off + x]
    img.save(out_png)
    print(f"[PLOT] Saved 2D Y-plane sample: {out_png}")


def main():
    ap = argparse.ArgumentParser(description="Lumix S5 Next-Gen AF-C Simulation & Verification CLI")
    ap.add_argument("--mode", choices=["fast", "2d", "sil", "calibrate", "all"], default="fast")
    ap.add_argument("--lens", default="all", help="Lens ID or 'all'")
    ap.add_argument("--scenario", default="all", help="Scenario ID or 'all'")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seeds", type=int, default=1)
    ap.add_argument("--plugin-so", default=None, help="Path to candidate controller .so")
    ap.add_argument("--plot", action="store_true", help="Generate PIL PNG diagnostic dashboards")
    args = ap.parse_args()

    ensure_built()
    os.makedirs(REPORT_DIR, exist_ok=True)

    if args.mode in ("calibrate", "all"):
        rc = subprocess.run([sys.executable, os.path.join(os.path.dirname(__file__), "calibrate/calibrate_stock.py")]).returncode
        if rc != 0:
            return rc

    if args.mode in ("fast", "2d", "all"):
        run_modes = ["fast", "2d"] if args.mode == "all" else [args.mode]
        for m in run_modes:
            out_json = os.path.join(BUILD_DIR, f"bench_{m}.json")
            cmd = [
                AFSIM_BIN, "--mode", m, "--jobs", str(args.jobs), "--seeds", str(args.seeds),
                "--lens", args.lens, "--scenario", args.scenario, "--out-json", out_json,
            ]
            if args.plugin_so:
                cmd += ["--plugin-so", args.plugin_so]
            subprocess.run(cmd, check=True)
            data = json.load(open(out_json))
            print_sony_parity_report(data)
            if args.plot:
                render_heatmap(data, os.path.join(REPORT_DIR, f"heatmap_{m}.png"))
                if m == "fast":
                    render_waveforms("lumix_s_50_18", "fast", args.plugin_so, os.path.join(REPORT_DIR, "waveforms_50f18.png"))
                if m == "2d":
                    render_sample_2d_y(os.path.join(REPORT_DIR, "sample_2d_yplane.png"))

    if args.mode in ("sil", "all"):
        rc = subprocess.run([sys.executable, os.path.join(os.path.dirname(__file__), "sil/qemu_afc_sil.py")]).returncode
        if rc != 0:
            return rc

    return 0


if __name__ == "__main__":
    sys.exit(main())
