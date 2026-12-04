#!/usr/bin/env python3
"""
bench.py — Unified CLI, Anti-Cheat Gates, Blind OOD Holdout, Sony-Parity Score, & PIL Diagnostics.

Usage examples:
  python3 tools/af_sim/bench.py --mode fast --suite both --plot
  python3 tools/af_sim/bench.py --mode all --suite both --plot
  python3 tools/af_sim/bench.py --mode fast --suite both --plugin-so build/af_sim/cand.so --plot
"""
import argparse
import csv
import json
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


def compute_composite_score(eps, cand, suite_filter):
    sub = [e for e in eps if e.get("suite", "dev") == suite_filter]
    if not sub:
        return None

    def agg(ctrl, key, pred=lambda e: True):
        s = [e[key] for e in sub if e["ctrl"] == ctrl and pred(e)]
        return statistics.mean(s) if s else 0.0

    g_hit1 = gap_closed(agg(cand, "hit_1dof"), agg("stock_s5", "hit_1dof"), agg("sony_pdaf_ref", "hit_1dof"), True)
    g_rms = gap_closed(agg(cand, "rms_dof"), agg("stock_s5", "rms_dof"), agg("sony_pdaf_ref", "rms_dof"), False)
    g_mrms = gap_closed(agg(cand, "motion_rms"), agg("stock_s5", "motion_rms"), agg("sony_pdaf_ref", "motion_rms"), False)

    if suite_filter == "dev":
        g_dyn = gap_closed(
            agg(cand, "hit_1dof", lambda e: e["track"] == "DYNAMIC"),
            agg("stock_s5", "hit_1dof", lambda e: e["track"] == "DYNAMIC"),
            agg("sony_pdaf_ref", "hit_1dof", lambda e: e["track"] == "DYNAMIC"),
            True,
        )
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
        comp = 0.25 * g_hit1 + 0.25 * g_dyn + 0.15 * g_rms + 0.15 * g_set + 0.10 * g_hunt + 0.10 * g_nodfd
        lenses = sorted({e["lens"] for e in sub})
        worst_delta = min(
            agg(cand, "hit_1dof", lambda e, l=ln: e["lens"] == l)
            - agg("stock_s5", "hit_1dof", lambda e, l=ln: e["lens"] == l)
            for ln in lenses
        )
        return {
            "composite": comp, "hit1": g_hit1, "dyn": g_dyn, "rms": g_rms,
            "settle": g_set, "hunt": g_hunt, "nodfd": g_nodfd,
            "worst_delta": worst_delta, "cand_hit1": agg(cand, "hit_1dof"),
        }
    else:
        comp = 0.50 * g_hit1 + 0.25 * g_rms + 0.25 * g_mrms
        return {
            "composite": comp, "hit1": g_hit1, "rms": g_rms, "mrms": g_mrms,
            "cand_hit1": agg(cand, "hit_1dof"),
        }


def print_sony_parity_report(data):
    eps = data["episodes"]
    ctrls = sorted({e["ctrl"] for e in eps})
    dev_eps = [e for e in eps if e.get("suite", "dev") == "dev"]
    ood_eps = [e for e in eps if e.get("suite") == "ood"]

    print(f"\n=== AF-C Benchmark Summary ({data['optics_mode'].upper()}, {data['total_frames']} frames in {data['elapsed_s']:.2f}s = {data['sim_fps']:.0f} sim-fps) ===")

    if dev_eps:
        lenses = sorted({e["lens"] for e in dev_eps})
        tracks = ["DYNAMIC", "RACK", "TRACK", "STATIC", "BURST"]
        hdr = f"{'Track':10s} | " + " | ".join(f"{c:14s}" for c in ctrls)
        print("\n--- [DEV] Per-Track Mean Hit@1DoF (%) ---")
        print(hdr)
        print("-" * len(hdr))
        for tr in tracks:
            vals = []
            for c in ctrls:
                sub = [e["hit_1dof"] for e in dev_eps if e["ctrl"] == c and e["track"] == tr]
                vals.append(f"{statistics.mean(sub):13.1f}%" if sub else f"{'n/a':>14s}")
            print(f"{tr:10s} | " + " | ".join(vals))

        print("\n--- [DEV] Per-Lens Mean Hit@1DoF (%) ---")
        hdr_l = f"{'Lens':18s} | " + " | ".join(f"{c:14s}" for c in ctrls)
        print(hdr_l)
        print("-" * len(hdr_l))
        for ln in lenses:
            vals = []
            for c in ctrls:
                sub = [e["hit_1dof"] for e in dev_eps if e["ctrl"] == c and e["lens"] == ln]
                vals.append(f"{statistics.mean(sub):13.1f}%" if sub else f"{'n/a':>14s}")
            print(f"{ln:18s} | " + " | ".join(vals))

    if ood_eps:
        print("\n--- [BLIND OOD 64] Mean Hit@1DoF (%) & RMS (DoF) ---")
        for c in ctrls:
            s = [e for e in ood_eps if e["ctrl"] == c]
            if s:
                print(f"  {c:16s} | Hit@1DoF={statistics.mean(e['hit_1dof'] for e in s):5.1f}% | "
                      f"Hit@0.5D={statistics.mean(e['hit_05dof'] for e in s):5.1f}% | "
                      f"RMS={statistics.mean(e['rms_dof'] for e in s):5.2f} DoF")

    cands = [c for c in ctrls if c not in ("stock_s5", "sony_pdaf_ref", "physics_oracle")]
    if cands and "stock_s5" in ctrls and "sony_pdaf_ref" in ctrls:
        for cand in cands:
            dev_s = compute_composite_score(eps, cand, "dev")
            ood_s = compute_composite_score(eps, cand, "ood")
            print(f"\n=== Sony-Parity Anti-Overfit Gate: `{cand}` ===")
            if dev_s:
                print(f"  [DEV] Composite Sony-Parity : {dev_s['composite']:6.1f}% "
                      f"(Hit1={dev_s['hit1']:.1f}%, Dyn={dev_s['dyn']:.1f}%, Settle={dev_s['settle']:.1f}%, "
                      f"NoDFD={dev_s['nodfd']:.1f}%, WorstLens={dev_s['worst_delta']:+.1f}pp)")
            if ood_s:
                print(f"  [OOD] Composite Sony-Parity : {ood_s['composite']:6.1f}% "
                      f"(Hit1={ood_s['hit1']:.1f}%, RMS={ood_s['rms']:.1f}%, MotRMS={ood_s['mrms']:.1f}%)")

            dev_c = dev_s["composite"] if dev_s else ood_s["composite"]
            ood_c = ood_s["composite"] if ood_s else dev_c
            gen_drop = (dev_s["cand_hit1"] - ood_s["cand_hit1"]) if (dev_s and ood_s) else 0.0
            worst_l = dev_s["worst_delta"] if dev_s else 0.0

            if max(dev_c, ood_c) < 30.0:
                verdict = "REJECT_MINOR_GAIN (<30% Sony gap closed)"
            elif dev_c >= 75.0 and ood_c >= 75.0 and gen_drop <= 8.0 and worst_l >= -2.0:
                verdict = "SONY_CLASS_PASS (Dev>=75% & Blind-OOD>=75%, zero overfit/regression)"
            elif dev_c >= 75.0 and (ood_c < 75.0 or gen_drop > 8.0):
                verdict = f"REJECT_OVERFIT (Dev={dev_c:.1f}% but Blind-OOD={ood_c:.1f}%, drop={gen_drop:+.1f}pp)"
            else:
                verdict = "PARTIAL_PROGRESS (keep iterating toward Dev>=75% & Blind-OOD>=75%)"
            print(f"  FINAL GATE VERDICT          : {verdict}")


def hit_to_rgb(pct):
    p = max(0.0, min(100.0, pct)) / 100.0
    if p < 0.5:
        t = p * 2.0
        return (int(195 + 35 * t), int(50 + 135 * t), 55)
    t = (p - 0.5) * 2.0
    return (int(230 - 190 * t), int(185 + 25 * t), int(55 + 65 * t))


def render_heatmap(data, out_png):
    eps = [e for e in data["episodes"] if e.get("suite", "dev") == "dev"]
    if not eps:
        return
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
            draw.text((cx + 8, y0 + 24), sc.split("_")[0], fill=(180, 190, 210))
        for li, ln in enumerate(lenses):
            ry = y0 + top_h + li * cell_h
            draw.text((10, ry + 4), ln[:20], fill=(210, 218, 232))
            for si, sc in enumerate(scenarios):
                cx = left_w + si * cell_w
                val = lookup.get((ctrl, ln, sc), 0.0)
                draw.rectangle([cx + 1, ry + 1, cx + cell_w - 2, ry + cell_h - 2], fill=hit_to_rgb(val))
                draw.text((cx + 10, ry + 5), f"{val:4.0f}%", fill=(15, 18, 22))

    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    img.save(out_png)
    print(f"[PLOT] Saved heatmap: {out_png}")


def render_waveforms(lens_id, mode, plugin_so, out_png):
    panels = [
        "D1_APPROACH_WALK", "D2_APPROACH_RUN", "R1_NEAR_TO_FAR",
        "R3_OCCLUDER_PASS", "S1_STATIC_NOISY_BG", "B1_STILLS_BURST_7FPS",
    ]
    ctrls = [("stock_s5", (235, 85, 85)), ("sony_pdaf_ref", (70, 210, 145))]
    if plugin_so:
        ctrls.append(("candidate", (90, 175, 255)))

    pw, ph = 420, 210
    img = Image.new("RGB", (2 * pw + 30, 3 * ph + 55), (18, 20, 26))
    draw = ImageDraw.Draw(img)
    draw.text((16, 12), f"Focus Waveforms ({lens_id}, mode={mode}) | White=True Z, Red=Stock S5, Green=Sony, Blue=Cand", fill=(235, 240, 250))

    os.makedirs(REPORT_DIR, exist_ok=True)
    for idx, sc in enumerate(panels):
        gx, gy = idx % 2, idx // 2
        x0, y0 = 15 + gx * pw, 42 + gy * ph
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

        ref_rows = traces["stock_s5"]
        all_p = [int(r["true_pos"]) for r in ref_rows]
        for tr in traces.values():
            all_p += [int(r["enc_pos"]) for r in tr]
        p_min, p_max = min(all_p) - 200, max(all_p) + 200
        if p_max <= p_min:
            p_max = p_min + 1000
        px1, py1, px2, py2 = x0 + 10, y0 + 24, x0 + pw - 22, y0 + ph - 22

        def map_pt(fi, pos, n):
            return (px1 + int((px2 - px1) * fi / max(1, n - 1)),
                    py2 - int((py2 - py1) * (pos - p_min) / (p_max - p_min)))

        n = len(ref_rows)
        for i, r in enumerate(ref_rows):
            if int(r["occ_active"]):
                tx = px1 + int((px2 - px1) * i / max(1, n - 1))
                draw.line([(tx, py1), (tx, py2)], fill=(65, 48, 36), width=1)
        draw.line([map_pt(i, int(r["true_pos"]), n) for i, r in enumerate(ref_rows)], fill=(235, 235, 240), width=2)
        for cname, col in ctrls:
            tr = traces[cname]
            draw.line([map_pt(i, int(r["enc_pos"]), len(tr)) for i, r in enumerate(tr)], fill=col, width=2)

    img.save(out_png)
    print(f"[PLOT] Saved waveforms: {out_png}")


def render_sample_2d_y(out_png):
    raw_y = os.path.join(REPORT_DIR, "sample_y.raw")
    tmp_csv = os.path.join(REPORT_DIR, "tmp_sample_y.csv")
    subprocess.run(
        [AFSIM_BIN, "--mode", "2d", "--lens", "lumix_s_50_18", "--scenario", "R3_OCCLUDER_PASS",
         "--trace-ctrl", "sony_pdaf_ref", "--trace-csv", tmp_csv, "--sample-y", raw_y],
        check=True, stdout=subprocess.PIPE,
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
    ap = argparse.ArgumentParser(description="Lumix S5 Next-Gen AF-C Simulation & Anti-Cheat Verification CLI")
    ap.add_argument("--mode", choices=["fast", "2d", "sil", "calibrate", "all"], default="fast")
    ap.add_argument("--suite", choices=["dev", "ood", "both"], default="both")
    ap.add_argument("--lens", default="all")
    ap.add_argument("--scenario", default="all")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seeds", type=int, default=1)
    ap.add_argument("--plugin-so", default=None)
    ap.add_argument("--hw-strict", action="store_true",
                    help="Real DC-S5 hardware fidelity: 1.5f optical lag, z=0..5 live sub-windows, stale-latched DFD")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    ensure_built()
    os.makedirs(REPORT_DIR, exist_ok=True)

    # Mandatory Anti-Cheat Symbol Audit + Real-Pixel Replay Gate for any candidate .so!
    if args.plugin_so:
        rc = subprocess.run([
            sys.executable, os.path.join(os.path.dirname(__file__), "calibrate/real_pixel_gate.py"), args.plugin_so
        ]).returncode
        if rc != 0:
            print("[ABORT] Candidate failed Anti-Cheat Symbol Audit or Real-Pixel Replay Gate!")
            return rc

    if args.mode in ("calibrate", "all"):
        rc = subprocess.run([sys.executable, os.path.join(os.path.dirname(__file__), "calibrate/calibrate_stock.py")]).returncode
        if rc != 0:
            return rc

    if args.mode in ("fast", "2d", "all"):
        run_modes = ["fast", "2d"] if args.mode == "all" else [args.mode]
        for m in run_modes:
            out_json = os.path.join(BUILD_DIR, f"bench_{m}.json")
            cmd = [
                AFSIM_BIN, "--mode", m, "--suite", args.suite,
                "--jobs", str(args.jobs), "--seeds", str(args.seeds),
                "--lens", args.lens, "--scenario", args.scenario, "--out-json", out_json,
            ]
            if args.hw_strict:
                cmd += ["--hw-strict"]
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
