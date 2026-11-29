#!/usr/bin/env python3
"""Unified multi-tier QEMU test orchestrator with automatic failure forensics bundles.

Suites:
  L2 Fast HLE (-M none -cpu cortex-a7):
    - core   : tools/verify_qemu.py       (14 core/UI/KV/EGL/warm-reboot scenarios)
    - neon   : tools/test_neon_qemu.py    (15 NEON/VFPv4-D32 tests)
    - vpatch : tools/test_vpatch_qemu.py  (6 video spec/bitrate/sanitizer tests)
    - lut17  : tools/test_lut17_qemu.py   (5 pixel-exact 17^3 LUT + date-stamp tests)
  L3 Full-Chain Hardware (-M pvc03v -smp 4):
    - pvc03v : tools/test_pvc03v_fullchain.py (full loader1->program->RTOS->DMP GUI + NAND audit)

On any failure, automatically saves a self-contained forensics bundle under
`build/qemu_failures/<timestamp>_<suite>/` containing stdout/stderr, git state,
artifact SHA-256s, mod_manifest.json, rendered PNG snapshots, and the exact
minimal repro command.

Exit codes:
  0 = all selected suites passed (or skipped cleanly when optional)
  1 = one or more suites failed
  2 = preflight doctor failed
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import os
import shlex
import shutil
import subprocess
import sys
import time
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
DEVKIT_ROOT = TOOLS_DIR.parent
sys.path.insert(0, str(TOOLS_DIR))

import doctor  # noqa: E402
import verify_qemu as vq  # noqa: E402

ALL_SUITES = ("core", "neon", "vpatch", "lut17", "pvc03v")


def _sha256_if_exists(path: Path) -> str | None:
    if not path.is_file():
        return None
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _git_info() -> dict:
    def run_git(*args: str) -> str:
        try:
            r = subprocess.run(["git", "-C", str(DEVKIT_ROOT), *args], capture_output=True, text=True, timeout=5)
            return r.stdout.strip() if r.returncode == 0 else ""
        except OSError:
            return ""
    return {
        "head": run_git("rev-parse", "--short", "HEAD"),
        "branch": run_git("rev-parse", "--abbrev-ref", "HEAD"),
        "status": run_git("status", "--short"),
    }


def _save_failure_bundle(
    base_dir: Path,
    suite: str,
    cmd: list[str],
    rc: int,
    duration_s: float,
    stdout: str,
    stderr: str,
) -> Path:
    ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    bundle = base_dir / f"{ts}_{suite}"
    bundle.mkdir(parents=True, exist_ok=True)
    (bundle / "stdout.log").write_text(stdout, encoding="utf-8", errors="replace")
    (bundle / "stderr.log").write_text(stderr, encoding="utf-8", errors="replace")

    manifest = DEVKIT_ROOT / "build" / "mod_manifest.json"
    if manifest.is_file():
        shutil.copy2(manifest, bundle / "mod_manifest.json")

    shots_dir = bundle / "screenshots"
    out_dir = DEVKIT_ROOT / "out"
    if out_dir.is_dir():
        pngs = sorted(out_dir.glob("*.png"))
        if pngs:
            shots_dir.mkdir(exist_ok=True)
            for p in pngs:
                shutil.copy2(p, shots_dir / p.name)

    repro_cmd = " ".join(shlex.quote(c) for c in cmd)
    summary = {
        "suite": suite,
        "returncode": rc,
        "duration_s": round(duration_s, 2),
        "repro_cmd": repro_cmd,
        "git": _git_info(),
        "artifacts_sha256": {
            "S5___V29_DEVKIT_BASE.bin": _sha256_if_exists(out_dir / "S5___V29_DEVKIT_BASE.bin"),
            "S5_DK.BIN": _sha256_if_exists(out_dir / "S5_DK.BIN"),
            "lut17.s5p": _sha256_if_exists(out_dir / "mods" / "lut17.s5p"),
            "v_patch.s5p": _sha256_if_exists(out_dir / "mods" / "v_patch.s5p"),
            "neontst.s5p": _sha256_if_exists(out_dir / "mods" / "neontst.s5p"),
        },
    }
    (bundle / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return bundle


def _build_suite_cmd(suite: str, args: argparse.Namespace, qemu_bin: Path) -> list[str]:
    common = [
        "--firmware", str(args.firmware),
        "--mod-bin", str(args.mod_bin),
        "--mods-dir", str(args.mods_dir),
        "--mod-manifest", str(args.mod_manifest),
        "--qemu", str(qemu_bin),
    ]
    if suite == "core":
        return [sys.executable, str(TOOLS_DIR / "verify_qemu.py"), *common]
    if suite == "neon":
        return [sys.executable, str(TOOLS_DIR / "test_neon_qemu.py"), *common]
    if suite == "vpatch":
        return [sys.executable, str(TOOLS_DIR / "test_vpatch_qemu.py"), *common]
    if suite == "lut17":
        return [sys.executable, str(TOOLS_DIR / "test_lut17_qemu.py"), *common]
    if suite == "pvc03v":
        cmd = [
            sys.executable, str(TOOLS_DIR / "test_pvc03v_fullchain.py"),
            "--firmware", str(args.firmware),
            "--qemu", str(qemu_bin),
        ]
        if args.require_pvc03v:
            cmd.append("--require-pvc03v")
        return cmd
    raise ValueError(f"Unknown suite: {suite}")


def main() -> int:
    ap = vq.add_common_qemu_args(argparse.ArgumentParser(description="Unified multi-tier QEMU suite runner"))
    ap.add_argument(
        "--only",
        default=",".join(ALL_SUITES),
        help=f"Comma-separated subset of suites to run (choices: {', '.join(ALL_SUITES)})",
    )
    ap.add_argument("--require-pvc03v", action="store_true", help="Fail instead of SKIP if QEMU lacks -M pvc03v")
    ap.add_argument("--skip-doctor", action="store_true", help="Skip preflight doctor check")
    ap.add_argument("--continue-on-error", action="store_true", help="Run remaining suites even after a failure")
    ap.add_argument("--report", type=Path, default=DEVKIT_ROOT / "out" / "qemu_suite_report.json")
    ap.add_argument("--failure-dir", type=Path, default=DEVKIT_ROOT / "build" / "qemu_failures")
    args = ap.parse_args()

    selected = [s.strip() for s in args.only.split(",") if s.strip()]
    unknown = [s for s in selected if s not in ALL_SUITES]
    if unknown:
        raise SystemExit(f"Unknown suite(s): {', '.join(unknown)} (valid: {', '.join(ALL_SUITES)})")

    qemu_bin = vq.resolve_qemu_bin(args.qemu)

    if not args.skip_doctor:
        doc_checks = doctor.run_all(qemu_bin)
        fails = [c for c in doc_checks if c["status"] == "FAIL"]
        warns = [c for c in doc_checks if c["status"] == "WARN"]
        if fails:
            print("[FAIL] Preflight doctor failed:")
            for c in fails:
                print(f"  [FAIL] {c['name']}: {c['detail']}")
            return 2
        print(f"[PASS] Preflight doctor OK ({len(doc_checks)} checks, {len(warns)} warn)")

    t_all = time.perf_counter()
    records: list[dict] = []
    any_failed = False

    print("========================================================================")
    print(f" Running QEMU Suites ({', '.join(selected)}) via {qemu_bin}")
    print("========================================================================")

    for suite in selected:
        cmd = _build_suite_cmd(suite, args, qemu_bin)
        print(f"\n>>> [{suite}] {' '.join(cmd)}")
        t0 = time.perf_counter()
        proc = subprocess.run(cmd, capture_output=True, text=True)
        dt_s = time.perf_counter() - t0
        if proc.stdout:
            sys.stdout.write(proc.stdout)
        if proc.stderr:
            sys.stderr.write(proc.stderr)

        skipped = (proc.returncode == 0) and ("[SKIP]" in proc.stdout)
        status = "SKIP" if skipped else ("PASS" if proc.returncode == 0 else "FAIL")
        rec: dict = {"suite": suite, "status": status, "returncode": proc.returncode, "duration_s": round(dt_s, 2)}

        if proc.returncode != 0:
            any_failed = True
            bundle = _save_failure_bundle(
                args.failure_dir, suite, cmd, proc.returncode, dt_s, proc.stdout, proc.stderr,
            )
            rec["failure_bundle"] = str(bundle)
            print(f"[FAIL] Suite '{suite}' failed (rc={proc.returncode}, {dt_s:.2f}s). Forensics bundle -> {bundle}")
            records.append(rec)
            if not args.continue_on_error:
                break
        else:
            print(f"[{status}] Suite '{suite}' finished in {dt_s:.2f}s")
            records.append(rec)

    total_s = round(time.perf_counter() - t_all, 2)
    report = {
        "qemu": str(qemu_bin),
        "total_duration_s": total_s,
        "all_passed": not any_failed,
        "suites": records,
    }
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    print("\n========================================================================")
    for r in records:
        print(f"  [{r['status']:4s}] {r['suite']:8s} ({r['duration_s']:5.2f}s)")
    print(f" Total: {total_s:.2f}s | Report -> {args.report}")
    print("========================================================================")
    return 1 if any_failed else 0


if __name__ == "__main__":
    sys.exit(main())
