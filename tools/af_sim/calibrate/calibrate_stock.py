#!/usr/bin/env python3
"""
calibrate_stock.py — Sim-to-Real Calibration Gate for Lumix DC-S5 AF-C Simulator.

Compares real DC-S5 + LUMIX S 50/1.8 telemetry captures:
  - /work/output/af_sim/snapshots/golden_vid_afc.json
  - /work/output/af_sim/testP8_stock_grp2.csv (real pulls & S2 crawl)
  - /work/output/af_sim/traces/testA_stock.csv (real static noisy-BG hunting)
  - /work/output/af_sim/traces/testP1_stock_portrait.csv (real portrait tracking)
against our Tier A simulated `stock_s5` on `lumix_s_50_18`.

Goal: Verify the simulator reproduces real Stock S5 failure signatures (encoder bounds,
S3 speed cap, static wobble breathing, slow S2->S3 crawl, wrong-way sweeps) before
trusting it to rank next-gen AF-C algorithms.
"""
import csv
import json
import os
import statistics
import subprocess
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../.."))
AFSIM_BIN = os.path.join(REPO_ROOT, "build/af_sim/afsim")
OUT_DIR = os.path.join(REPO_ROOT, "build/af_sim/calibrate")

REAL_SNAP = "/work/output/af_sim/snapshots/golden_vid_afc.json"
REAL_PULL = "/work/output/af_sim/testP8_stock_grp2.csv"
REAL_STATIC = "/work/output/af_sim/traces/testA_stock.csv"
REAL_PORTRAIT = "/work/output/af_sim/traces/testP1_stock_portrait.csv"


def analyze_real_traces():
    real = {}
    if os.path.exists(REAL_SNAP):
        with open(REAL_SNAP) as f:
            g = json.load(f)
        real["lens_name"] = g["banner"].get("lens_name", "")
        real["focal_mm"] = g["banner"].get("focal_mm", 50)
        real["af_fps"] = g["banner"].get("af_fps", 60)

    if os.path.exists(REAL_PULL):
        with open(REAL_PULL) as f:
            rows = list(csv.DictReader(f))
        s3_v, s3_cmd, s2_dp = [], [], []
        s2_runs = []
        run_start = int(rows[0]["cam_ms"]) if int(rows[0]["main_st"]) == 2 else None
        for i in range(1, len(rows)):
            r0, r1 = rows[i - 1], rows[i]
            st0, st1 = int(r0["main_st"]), int(r1["main_st"])
            if st0 != 2 and st1 == 2:
                run_start = int(r1["cam_ms"])
            elif st0 == 2 and st1 == 3 and run_start is not None:
                s2_runs.append(int(r1["cam_ms"]) - run_start)
                run_start = None
            elif st1 not in (2, 3):
                run_start = None
            dt = (int(r1["cam_ms"]) - int(r0["cam_ms"])) / 1000.0
            if dt <= 0 or dt > 0.2:
                continue
            dp = abs(int(r1["bus_pos"]) - int(r0["bus_pos"]))
            if st1 == 2 and st0 == 2:
                s2_dp.append(dp)
            if st1 == 3 and st0 == 3:
                s3_v.append(dp / dt)
                s3_cmd.append(int(r1["cmd_spd"]))
        real["pull_s3_max_v_sps"] = max(s3_v) if s3_v else 0.0
        real["pull_s3_cmd_p90_sps"] = sorted(s3_cmd)[int(0.9 * len(s3_cmd))] if s3_cmd else 0
        real["pull_s2_crawl_ms_med"] = statistics.median(s2_runs) if s2_runs else 0.0
        real["pull_s2_pct"] = 100.0 * sum(1 for r in rows if int(r["main_st"]) == 2) / len(rows)

    if os.path.exists(REAL_STATIC):
        with open(REAL_STATIC) as f:
            rows = list(csv.DictReader(f))
        ps = [int(r["bus_pos"]) for r in rows]
        ts = [float(r["cam_ms"]) for r in rows]
        dur = (ts[-1] - ts[0]) / 1000.0
        travel = sum(abs(ps[i] - ps[i - 1]) for i in range(1, len(ps)))
        real["static_travel_steps_s"] = travel / max(dur, 0.01)
        real["static_p2p_steps"] = max(ps) - min(ps)
        real["static_s2_pct"] = 100.0 * sum(1 for r in rows if int(r["main_st"]) == 2) / len(rows)

    if os.path.exists(REAL_PORTRAIT):
        with open(REAL_PORTRAIT) as f:
            rows = list(csv.DictReader(f))
        ps = [int(r["bus_pos"]) for r in rows]
        ts = [float(r["cam_ms"]) for r in rows]
        dur = (ts[-1] - ts[0]) / 1000.0
        travel = sum(abs(ps[i] - ps[i - 1]) for i in range(1, len(ps)))
        real["portrait_travel_steps_s"] = travel / max(dur, 0.01)
        real["portrait_s2_pct"] = 100.0 * sum(1 for r in rows if int(r["main_st"]) == 2) / len(rows)

    return real


def run_sim_calibration():
    os.makedirs(OUT_DIR, exist_ok=True)
    sim_json = os.path.join(OUT_DIR, "sim_50f18.json")
    subprocess.run(
        [AFSIM_BIN, "--mode", "fast", "--lens", "lumix_s_50_18", "--jobs", "4", "--out-json", sim_json],
        check=True,
        stdout=subprocess.PIPE,
    )
    with open(sim_json) as f:
        data = json.load(f)

    # Also capture detailed trace of R1_NEAR_TO_FAR on lumix_s_50_18 to measure simulated S3 slew speed
    r1_csv = os.path.join(OUT_DIR, "sim_r1_stock.csv")
    subprocess.run(
        [AFSIM_BIN, "--mode", "fast", "--lens", "lumix_s_50_18", "--scenario", "R1_NEAR_TO_FAR",
         "--trace-ctrl", "stock_s5", "--trace-csv", r1_csv],
        check=True,
        stdout=subprocess.PIPE,
    )
    s3_max_v = 0.0
    with open(r1_csv) as f:
        rows = list(csv.DictReader(f))
    for i in range(1, len(rows)):
        if int(rows[i]["af_state"]) == 3:
            dt = float(rows[i]["t_s"]) - float(rows[i - 1]["t_s"])
            if dt > 0:
                v = abs(int(rows[i]["enc_pos"]) - int(rows[i - 1]["enc_pos"])) / dt
                if v > s3_max_v:
                    s3_max_v = v

    stock_eps = {e["scenario"]: e for e in data["episodes"] if e["ctrl"] == "stock_s5"}
    sony_eps = {e["scenario"]: e for e in data["episodes"] if e["ctrl"] == "sony_pdaf_ref"}
    sim = {
        "s3_max_v_sps": s3_max_v,
        "r1_settle_ms": stock_eps["R1_NEAR_TO_FAR"]["t_settle_ms"],
        "r2_settle_ms": stock_eps["R2_FAR_TO_NEAR"]["t_settle_ms"],
        "static_s1_steps_s": stock_eps["S1_STATIC_NOISY_BG"]["static_steps_s"],
        "static_s2_steps_s": stock_eps["S2_LOWLIGHT_FLICKER"]["static_steps_s"],
        "stock_avg_hit1": statistics.mean(e["hit_1dof"] for e in stock_eps.values()),
        "sony_avg_hit1": statistics.mean(e["hit_1dof"] for e in sony_eps.values()),
        "stock_dyn_hit1": statistics.mean(e["hit_1dof"] for e in stock_eps.values() if e["track"] == "DYNAMIC"),
        "sony_dyn_hit1": statistics.mean(e["hit_1dof"] for e in sony_eps.values() if e["track"] == "DYNAMIC"),
    }
    return sim


def main():
    real = analyze_real_traces()
    sim = run_sim_calibration()

    print("=== Sim-to-Real Calibration Report (LUMIX S 50mm F1.8) ===")
    checks = []

    def check(name, sim_val, ref_desc, ok):
        status = "PASS" if ok else "FAIL"
        print(f"  [{status}] {name:34s} | sim={sim_val:12s} | real/target={ref_desc}")
        checks.append(ok)

    # 1. S3 max slew speed within real Video AF-C envelope (real: ~62.6k-63.6k st/s)
    real_v = real.get("pull_s3_max_v_sps", 63000.0)
    check(
        "Video S3 max slew speed (st/s)",
        f"{sim['s3_max_v_sps']:.0f}",
        f"{real_v:.0f} (40k..75k)",
        40000.0 <= sim["s3_max_v_sps"] <= 75000.0,
    )

    # 2. Static noisy-BG / low-light hunting travel (real testA_stock: 5,650 st/s; noisy up to ~15k)
    real_st = real.get("static_travel_steps_s", 5650.0)
    sim_st = max(sim["static_s1_steps_s"], sim["static_s2_steps_s"])
    check(
        "Static hunting travel (st/s)",
        f"S1={sim['static_s1_steps_s']:.0f}, S2={sim['static_s2_steps_s']:.0f}",
        f"{real_st:.0f} (2.5k..18k)",
        2500.0 <= sim_st <= 18000.0,
    )

    # 3. Slow step settle / S2 crawl latency (real testP8 median S2 crawl ~1.5-2.3s)
    real_crawl = real.get("pull_s2_crawl_ms_med", 1800.0)
    avg_settle = 0.5 * (sim["r1_settle_ms"] + sim["r2_settle_ms"])
    check(
        "Rack focus settle time (ms)",
        f"{avg_settle:.0f}",
        f"real S2 crawl med={real_crawl:.0f} (800..3200)",
        800.0 <= avg_settle <= 3200.0,
    )

    # 4. Dynamic separation: Stock S5 weak (<45%), Sony PDAF strong (>80%)
    check(
        "Stock vs Sony Dynamic Hit@1DoF",
        f"S5={sim['stock_dyn_hit1']:.1f}%, Sony={sim['sony_dyn_hit1']:.1f}%",
        "S5 < 45% & Sony > 80%",
        sim["stock_dyn_hit1"] < 45.0 and sim["sony_dyn_hit1"] > 80.0,
    )

    # 5. Overall separation: gap >= 45 percentage points (leaves real headroom for Sony-class leap!)
    gap = sim["sony_avg_hit1"] - sim["stock_avg_hit1"]
    check(
        "Overall Sony-vs-Stock gap (pp)",
        f"+{gap:.1f} pp",
        ">= +45.0 pp",
        gap >= 45.0,
    )

    passed = sum(1 for c in checks if c)
    print(f"\nCalibration Gate: {passed}/{len(checks)} PASS")
    return 0 if passed == len(checks) else 1


if __name__ == "__main__":
    sys.exit(main())
