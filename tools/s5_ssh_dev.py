#!/usr/bin/env python3
r"""LumiMod DC-S5 Rapid Remote SSH Debug CLI (Zero SD-Card Swapping!).

Wraps standard OpenSSH `ssh` to turn a multi-minute "compile -> pull SD -> reboot -> pull log"
iteration into a 5-second one-liner over Wi-Fi:

Examples:
  # 1. Build (--mod-only), upload lut17.s5p, verify on-camera SHA-256, toast LCD, and reboot:
  python tools/s5_ssh_dev.py --host 192.168.54.1 deploy lut17.s5p --build --reboot

  # 2. Deploy S5_DK.BIN core runtime with SHA-256 verify + cold reboot:
  python tools/s5_ssh_dev.py --host 192.168.54.1 deploy S5_DK.BIN --reboot

  # 3. Interactive "Cheat-Engine" RAM diff workflow (find which address changes on menu toggle):
  python tools/s5_ssh_dev.py --host 192.168.54.1 diff 0x08CC0000 0x4000

  # 4. Live zero-recompile function call tracing:
  python tools/s5_ssh_dev.py --host 192.168.54.1 exec "trace_add 0x066AE6BC inline"
  python tools/s5_ssh_dev.py --host 192.168.54.1 exec "trace_read --clear"
  python tools/s5_ssh_dev.py --host 192.168.54.1 exec "trace_del all"

  # 5. Pull live ring log or dump 128 KB eep_adj to PC:
  python tools/s5_ssh_dev.py --host 192.168.54.1 logs
  python tools/s5_ssh_dev.py --host 192.168.54.1 dump 0x062E0000 0x20000 eep_adj.bin
"""

from __future__ import annotations

import argparse
import hashlib
import os
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

DEVKIT_ROOT = Path(__file__).resolve().parent.parent


def run_ssh(
    host: str,
    port: int,
    user: str,
    password: str | None,
    remote_cmd: str,
    stdin_bytes: bytes | None = None,
    timeout: float = 30.0,
) -> tuple[int, bytes, bytes]:
    cmd = [
        "ssh",
        "-o", "StrictHostKeyChecking=no",
        "-o", "UserKnownHostsFile=" + ("NUL" if os.name == "nt" else "/dev/null"),
        "-o", "PreferredAuthentications=password",
        "-o", "PubkeyAuthentication=no",
        "-p", str(port),
        f"{user}@{host}",
        remote_cmd,
    ]
    env = os.environ.copy()
    tmp_dir = None
    try:
        if password is not None:
            tmp_dir = tempfile.TemporaryDirectory(prefix="s5-ssh-ask-")
            if os.name == "nt":
                ask = Path(tmp_dir.name) / "ask.cmd"
                ask.write_text(f"@echo {password}\r\n", encoding="ascii")
            else:
                ask = Path(tmp_dir.name) / "ask.sh"
                ask.write_text(f"#!/bin/sh\necho '{password}'\n", encoding="utf-8")
                os.chmod(ask, 0o700)
            env["SSH_ASKPASS"] = str(ask)
            env["SSH_ASKPASS_REQUIRE"] = "force"
            env["DISPLAY"] = env.get("DISPLAY", "1")
        p = subprocess.run(cmd, input=stdin_bytes, capture_output=True, env=env, timeout=timeout)
        return p.returncode, p.stdout, p.stderr
    finally:
        if tmp_dir is not None:
            tmp_dir.cleanup()


def cmd_exec(args: argparse.Namespace) -> int:
    rc, out, err = run_ssh(args.host, args.port, args.user, args.password, args.command)
    if out:
        sys.stdout.buffer.write(out)
    if err:
        sys.stderr.buffer.write(err)
    return rc


def cmd_logs(args: argparse.Namespace) -> int:
    remote = f"log_file {args.file}" if args.file else (f"log {args.tail}" if args.tail else "log")
    rc, out, err = run_ssh(args.host, args.port, args.user, args.password, remote)
    if out:
        sys.stdout.buffer.write(out)
    if err:
        sys.stderr.buffer.write(err)
    return rc


def cmd_push(args: argparse.Namespace) -> int:
    local = Path(args.local)
    data = local.read_bytes()
    exp_crc = zlib.crc32(data) & 0xFFFFFFFF
    exp_sha = hashlib.sha256(data).hexdigest().upper()
    print(f"[push] {local.name} ({len(data)} B, CRC32=0x{exp_crc:08X}) -> {args.remote}")
    rc, out, err = run_ssh(args.host, args.port, args.user, args.password, f"send_file {args.remote}", stdin_bytes=data, timeout=120.0)
    if rc != 0:
        sys.stderr.buffer.write(err or out)
        return rc
    print(out.decode("utf-8", errors="replace").strip())
    if not args.no_verify:
        rc2, out2, err2 = run_ssh(args.host, args.port, args.user, args.password, f"sha256 {args.remote}")
        if rc2 != 0 or exp_sha.encode() not in out2:
            print(f"[FAIL] SHA-256 verification mismatch! expected={exp_sha}", file=sys.stderr)
            sys.stderr.buffer.write(out2 + err2)
            return 2
        print(f"[PASS] On-camera SHA-256 verified: {exp_sha[:16]}...")
    return 0


def cmd_pull(args: argparse.Namespace) -> int:
    rc, out, err = run_ssh(args.host, args.port, args.user, args.password, f"get_file {args.remote}", timeout=120.0)
    if rc != 0:
        sys.stderr.buffer.write(err or out)
        return rc
    dst = Path(args.local)
    dst.write_bytes(out)
    print(f"[PASS] Saved {len(out)} B -> {dst} (CRC32=0x{zlib.crc32(out) & 0xFFFFFFFF:08X})")
    return 0


def cmd_dump(args: argparse.Namespace) -> int:
    rc, out, err = run_ssh(args.host, args.port, args.user, args.password, f"mem_dump {args.addr} {args.length}", timeout=120.0)
    if rc != 0:
        sys.stderr.buffer.write(err or out)
        return rc
    dst = Path(args.output)
    dst.write_bytes(out)
    print(f"[PASS] Dumped {len(out)} B from {args.addr} -> {dst} (CRC32=0x{zlib.crc32(out) & 0xFFFFFFFF:08X})")
    return 0


def cmd_deploy(args: argparse.Namespace) -> int:
    if args.build:
        print("[build] Running build_devkit.py --mod-only ...")
        brc = subprocess.run([sys.executable, str(DEVKIT_ROOT / "tools" / "build_devkit.py"), "--mod-only"]).returncode
        if brc != 0:
            return brc

    target = args.target
    if target.upper() == "S5_DK.BIN":
        local = DEVKIT_ROOT / "out" / "S5_DK.BIN"
        remote = f"{args.drive}:\\S5_DK.BIN"
    else:
        name = target if target.lower().endswith(".s5p") else f"{target}.s5p"
        local = Path(target) if Path(target).is_file() else (DEVKIT_ROOT / "out" / "mods" / name)
        remote = f"{args.drive}:\\MODS\\{local.name}"

    if not local.is_file():
        print(f"[ERR] Artifact not found: {local}", file=sys.stderr)
        return 1

    push_ns = argparse.Namespace(
        host=args.host, port=args.port, user=args.user, password=args.password,
        local=str(local), remote=remote, no_verify=False,
    )
    rc = cmd_push(push_ns)
    if rc != 0:
        return rc

    run_ssh(args.host, args.port, args.user, args.password, f"toast Deployed_{local.name}")
    if args.beep:
        run_ssh(args.host, args.port, args.user, args.password, "beep 1")
    if args.reboot:
        print("[reboot] Triggering safe cold reboot ...")
        rc_r, out_r, err_r = run_ssh(args.host, args.port, args.user, args.password, "reboot")
        print((out_r or err_r).decode("utf-8", errors="replace").strip())
        return rc_r
    return 0


def cmd_diff(args: argparse.Namespace) -> int:
    rc, out, err = run_ssh(args.host, args.port, args.user, args.password, f"mem_snap {args.addr} {args.length}")
    if rc != 0:
        sys.stderr.buffer.write(err or out)
        return rc
    print(out.decode("utf-8", errors="replace").strip())
    step = 1
    while True:
        try:
            ans = input(f"[diff #{step}] Change a camera setting, then press Enter (or type 'q' to quit): ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0
        if ans == "q":
            return 0
        rc, out, err = run_ssh(args.host, args.port, args.user, args.password, "mem_diff --update")
        if out:
            sys.stdout.buffer.write(out)
        if err:
            sys.stderr.buffer.write(err)
        step += 1


def main() -> int:
    ap = argparse.ArgumentParser(description="LumiMod DC-S5 Rapid Remote SSH Debug CLI")
    ap.add_argument("--host", required=True, help="Camera Wi-Fi IP (e.g. 192.168.54.1)")
    ap.add_argument("--port", type=int, default=2222, help="SSH port (default: 2222)")
    ap.add_argument("--user", default="root", help="SSH username (default: root)")
    ap.add_argument("--password", default=os.environ.get("S5_SSH_PASS"), help="SSH password (or env S5_SSH_PASS)")

    sub = ap.add_subparsers(dest="sub", required=True)

    p_ex = sub.add_parser("exec", help="Execute any remote SSH command")
    p_ex.add_argument("command")
    p_ex.set_defaults(fn=cmd_exec)

    p_lg = sub.add_parser("logs", help="Dump persistent ring log or SD log file")
    p_lg.add_argument("--file", choices=["dk", "ui", "lut", "neon"], help="Read SD log file instead of ring log")
    p_lg.add_argument("--tail", type=int, help="Last N bytes of ring log")
    p_lg.set_defaults(fn=cmd_logs)

    p_ps = sub.add_parser("push", help="Upload local file to SD (8.3) + on-camera SHA-256 verify")
    p_ps.add_argument("local")
    p_ps.add_argument("remote", help="Strict 8.3 path (e.g. A:\\MODS\\lut17.s5p)")
    p_ps.add_argument("--no-verify", action="store_true")
    p_ps.set_defaults(fn=cmd_push)

    p_pl = sub.add_parser("pull", help="Download SD file (8.3) to local path")
    p_pl.add_argument("remote")
    p_pl.add_argument("local")
    p_pl.set_defaults(fn=cmd_pull)

    p_dp = sub.add_parser("dump", help="Stream raw camera memory (up to 1 MiB) to local binary file")
    p_dp.add_argument("addr")
    p_dp.add_argument("length")
    p_dp.add_argument("output")
    p_dp.set_defaults(fn=cmd_dump)

    p_de = sub.add_parser("deploy", help="One-command build -> push -> SHA-256 verify -> toast -> optional reboot")
    p_de.add_argument("target", help="Plugin name (e.g. lut17.s5p, v_patch, netssh.s5p) or S5_DK.BIN")
    p_de.add_argument("--drive", default="A", choices=["A", "B"])
    p_de.add_argument("--build", action="store_true", help="Run build_devkit.py --mod-only before uploading")
    p_de.add_argument("--reboot", action="store_true", help="Trigger safe cold reboot after SHA-256 verification")
    p_de.add_argument("--beep", action="store_true", help="Beep camera after upload")
    p_de.set_defaults(fn=cmd_deploy)

    p_df = sub.add_parser("diff", help="Interactive Cheat-Engine RAM snapshot/diff loop")
    p_df.add_argument("addr", help="Base hex address (e.g. 0x08CC0000)")
    p_df.add_argument("length", help="Length in bytes (1..16384, e.g. 0x4000)")
    p_df.set_defaults(fn=cmd_diff)

    args = ap.parse_args()
    return args.fn(args)


if __name__ == "__main__":
    raise SystemExit(main())
