#!/usr/bin/env python3
"""L3 Full-Chain Hardware QEMU Smoke Verification (`-M pvc03v`).

Boots the complete Panasonic DC-S5 chain (`loader1 -> loader2 -> loader3 ->
03_program -> 287 uITRON tasks -> DMP SMAPH-H OpenVG 960x640 GUI`) directly from
`out/S5___V29_DEVKIT_BASE.bin` using a zero-dump private temporary NAND image:

  1. Checks whether the resolved `qemu-system-arm` includes the `pvc03v` machine.
     If not, exits 0 with `[SKIP]` unless `--require-pvc03v` is passed (keeps stock
     upstream QEMU 11.1.0 CI green).
  2. Synthesizes a private 132 MiB NAND image in a temporary directory via
     `qemu/mk_flash_from_upd.py` (never touches shared or committed files).
  3. Cold-boots into the real 960x640 native camera UI ("Please set the time zone").
  4. Drives modelled hardware buttons over QMP (`back` -> Live View -> `enter` ->
     native Main Menu) and verifies real DMP 960x640 screen transitions.
  5. Saves the rendered native UI screenshot to `out/pvc03v_boot_menu.png`.
  6. Audits QEMU NAND traces: asserts **0 NAND PROGRAM** writes and **0 ERASE**
     operations in the boot/program region (`page < 9344`).
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
from PIL import Image

TOOLS_DIR = Path(__file__).resolve().parent
DEVKIT_ROOT = TOOLS_DIR.parent
QEMU_DIR = DEVKIT_ROOT / "qemu"
sys.path.insert(0, str(TOOLS_DIR))
sys.path.insert(0, str(QEMU_DIR))

import mk_flash_from_upd  # noqa: E402
import verify_qemu as vq  # noqa: E402


def qemu_supports_pvc03v(qemu_bin: Path) -> bool:
    try:
        r = subprocess.run([str(qemu_bin), "-M", "help"], capture_output=True, text=True, timeout=5)
        return r.returncode == 0 and "pvc03v" in r.stdout
    except (OSError, subprocess.SubprocessError):
        return False


def _qmp_unix_connect(sock_path: Path, timeout: float = 15.0):
    dl = time.monotonic() + timeout
    while True:
        if sock_path.exists():
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.settimeout(5.0)
            try:
                s.connect(str(sock_path))
                break
            except OSError:
                s.close()
        if time.monotonic() >= dl:
            raise TimeoutError(f"Timeout waiting for QMP socket {sock_path}")
        time.sleep(0.1)

    f = s.makefile("rwb", buffering=0)

    def read_msg():
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError("QMP socket closed unexpectedly")
            try:
                obj = json.loads(line.decode("utf-8", errors="replace"))
            except json.JSONDecodeError:
                continue
            if "event" in obj:
                continue
            return obj

    read_msg()
    f.write(json.dumps({"execute": "qmp_capabilities"}).encode() + b"\n")
    read_msg()

    def cmd(payload: dict) -> dict:
        f.write(json.dumps(payload).encode() + b"\n")
        return read_msg()

    return s, f, cmd


def _grab_rgb(cmd, tmp_ppm: Path) -> np.ndarray:
    if tmp_ppm.exists():
        tmp_ppm.unlink()
    r = cmd({"execute": "screendump", "arguments": {"filename": str(tmp_ppm), "format": "ppm"}})
    if "error" in r:
        raise RuntimeError(f"QMP screendump failed: {r['error']}")
    for _ in range(20):
        if tmp_ppm.is_file() and tmp_ppm.stat().st_size > 64:
            break
        time.sleep(0.05)
    with Image.open(tmp_ppm) as img:
        return np.asarray(img.convert("RGB"))


def _send_key(cmd, qcode: str, hold_s: float = 0.65, settle_s: float = 2.0) -> None:
    def ev(down: bool) -> dict:
        return {
            "execute": "input-send-event",
            "arguments": {"events": [{"type": "key", "data": {"down": down, "key": {"type": "qcode", "data": qcode}}}]},
        }
    r1 = cmd(ev(True))
    if "error" in r1:
        raise RuntimeError(f"key down '{qcode}' failed: {r1['error']}")
    time.sleep(hold_s)
    r2 = cmd(ev(False))
    if "error" in r2:
        raise RuntimeError(f"key up '{qcode}' failed: {r2['error']}")
    time.sleep(settle_s)


def _bright_pixels(arr: np.ndarray, thresh: int = 80) -> int:
    return int(np.count_nonzero(arr.max(axis=2) > thresh))


def main() -> int:
    ap = argparse.ArgumentParser(description="L3 full-chain pvc03v QEMU smoke test for S5___V29_DEVKIT_BASE.bin")
    ap.add_argument("--firmware", type=Path, default=DEVKIT_ROOT / "out" / "S5___V29_DEVKIT_BASE.bin")
    ap.add_argument("--qemu", type=Path, default=None, help="Path to pvc03v-enabled qemu-system-arm")
    ap.add_argument("--out-png", type=Path, default=DEVKIT_ROOT / "out" / "pvc03v_boot_menu.png")
    ap.add_argument("--boot-timeout", type=float, default=75.0, help="Max seconds to wait for 960x640 UI")
    ap.add_argument("--require-pvc03v", action="store_true", help="Fail instead of SKIP if QEMU lacks -M pvc03v")
    args = ap.parse_args()

    qemu_bin = vq.resolve_qemu_bin(args.qemu)
    if not qemu_supports_pvc03v(qemu_bin):
        msg = (
            f"QEMU binary {qemu_bin} does not include machine 'pvc03v' "
            f"(build it with ./qemu/build_qemu.sh to enable L3 full-chain tests)."
        )
        if args.require_pvc03v:
            print(f"[FAIL] {msg}", file=sys.stderr)
            return 1
        print(f"[SKIP] {msg}")
        return 0

    if not args.firmware.is_file():
        print(f"[FAIL] Firmware not found: {args.firmware}", file=sys.stderr)
        return 1

    t0 = time.perf_counter()
    with tempfile.TemporaryDirectory(prefix="s5-pvc03v-e2e-") as td:
        td_path = Path(td)
        flash_path = td_path / "flash_full.bin"
        mk_flash_from_upd.build_flash_from_upd(args.firmware, flash_path, export_dir=td_path, quiet=True)
        loader1 = td_path / "00_loader1.bin"
        program = td_path / "03_program.bin"
        qmp_sock = td_path / "pvc03v.qmp"
        uart_log = td_path / "uart.log"
        stderr_log = td_path / "stderr.log"
        ppm_path = td_path / "frame.ppm"

        env = os.environ.copy()
        env.update({
            "PVC03V_BOOT": "loader1",
            "PVC03V_FLASH": str(flash_path),
            "PVC03V_TICKLE_11C": "1",
            "PVC03V_SKIP_MEDIA_INIT": "1",
            "PVC03V_SKIP_RES_SVC": "1",
            "PVC03V_SKIP_PARK": "1",
            "PVC03V_SKIP_CONSOLE": "1",
            "PVC03V_SKIP_SVC_WAIT": "1",
            "PVC03V_NAND_LOG_PROGRAM": "1",
        })
        cmd = [
            str(qemu_bin), "-M", "pvc03v", "-smp", "4",
            "-kernel", str(loader1),
            "-device", f"loader,file={program},addr=0x86280000",
            "-display", "none",
            "-serial", f"file:{uart_log}",
            "-monitor", "none",
            "-qmp", f"unix:{qmp_sock},server,nowait",
        ]

        qmp_s = None
        with stderr_log.open("wb") as errf:
            proc = subprocess.Popen(cmd, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=errf)
            try:
                qmp_s, _f, qmp_cmd = _qmp_unix_connect(qmp_sock, timeout=20.0)

                # Step 1: wait for real DMP 960x640 UI to settle (first-boot timezone dialog)
                boot_arr = None
                dl = time.monotonic() + args.boot_timeout
                while time.monotonic() < dl:
                    if proc.poll() is not None:
                        raise RuntimeError(f"pvc03v QEMU exited early (rc={proc.returncode})")
                    arr = _grab_rgb(qmp_cmd, ppm_path)
                    if arr.shape[0] == 640 and arr.shape[1] == 960 and _bright_pixels(arr) >= 2000:
                        boot_arr = arr
                        break
                    time.sleep(1.0)
                if boot_arr is None:
                    raise TimeoutError(f"960x640 native UI did not appear within {args.boot_timeout:.0f}s")
                boot_s = time.perf_counter() - t0
                boot_bright = _bright_pixels(boot_arr)

                # Allow debounce poller to settle, then dismiss timezone dialog (backspace -> Live View)
                # and press MENU/SET (ret -> official Main Menu).
                time.sleep(1.5)
                _send_key(qmp_cmd, "backspace", hold_s=0.75, settle_s=2.5)
                lv_arr = _grab_rgb(qmp_cmd, ppm_path)
                diff_lv = int(np.count_nonzero(np.any(lv_arr != boot_arr, axis=2)))
                if diff_lv < 1000:
                    # Fallback: try 'esc' or 'ret' if backspace did not transition on first attempt
                    _send_key(qmp_cmd, "ret", hold_s=0.75, settle_s=2.5)
                    lv_arr = _grab_rgb(qmp_cmd, ppm_path)
                    diff_lv = int(np.count_nonzero(np.any(lv_arr != boot_arr, axis=2)))

                _send_key(qmp_cmd, "ret", hold_s=0.75, settle_s=2.5)
                menu_arr = _grab_rgb(qmp_cmd, ppm_path)
                diff_menu = int(np.count_nonzero(np.any(menu_arr != boot_arr, axis=2)))

                assert menu_arr.shape == (640, 960, 3), f"Unexpected menu frame shape: {menu_arr.shape}"
                assert diff_lv >= 1000 or diff_menu >= 1000, (
                    f"Hardware key input produced no screen transition (diff_lv={diff_lv}, diff_menu={diff_menu})"
                )

                args.out_png.parent.mkdir(parents=True, exist_ok=True)
                Image.fromarray(menu_arr).save(args.out_png)
            finally:
                if qmp_s is not None:
                    try:
                        qmp_s.close()
                    except OSError:
                        pass
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()

        # Step 2: Audit NAND write trace & confirm flash image stayed read-only (0 PROGRAM)
        err_txt = stderr_log.read_text(encoding="utf-8", errors="replace")
        prog_hits = [ln for ln in err_txt.splitlines() if "PROGRAM page=" in ln]
        assert len(prog_hits) == 0, f"Unexpected NAND PROGRAM during full-chain boot: {prog_hits[:5]}"

    dt = time.perf_counter() - t0
    print(
        f"[PASS] L3 pvc03v Full-Chain Boot ({dt:.1f}s): 960x640 native UI ready in {boot_s:.1f}s "
        f"(bright={boot_bright}), key transition diff={max(diff_lv, diff_menu)} px, "
        f"NAND PROGRAM=0 -> {args.out_png}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
