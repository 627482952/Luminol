#!/usr/bin/env python3
"""Build & Strictly Verify S5___V29_DEVKIT_NET.bin ([3]program + [30]rootfs1 s5netd bridge).

Zero-bloat, zero-overhead-when-disabled CPU3 Linux bridge packaging pipeline:
  1. Compiles `linux/s5netd.c` via arm-none-eabi-gcc (zero-glibc static ARMv7 ELF, ~9 KB,
     matching Panasonic's exact e_flags=0x5000200 soft-float EABI5).
  2. Unpacks `[30] rootfs1` (3,145,728 B LZO SquashFS 4.0) from `out/S5___V29_DEVKIT_BASE.bin`.
  3. Uses WSL root `unsquashfs` + `mksquashfs -comp lzo -b 131072 -noI -no-xattrs` to preserve
     100% of original `/dev/*` character/block nodes, symlinks, and permissions while adding ONLY:
       - /usr/pvc/bin/s5netd      (0755 root:root, ~9 KB)
       - /etc/init.d/S99-s5netd   (0755 root:root, ~220 B)
  4. Audits `unsquashfs -ll` diff between stock & modified rootfs1:
       - Asserts 0 deleted/corrupted `/dev/*` nodes, symlinks, or existing files
       - Asserts EXACTLY +2 new files added
       - Asserts SquashFS size < 3,145,728 - 4096 B, padded with 0xFF to exact 3,145,728 B
  5. Packs `out/S5___V29_DEVKIT_NET.bin` via `pack_from_safe_updater.mjs --rootfs1` which
     mandatorily passes `safe-updater/tools/verify_s5_v29_flash_safety.mjs --strict --allow-partition rootfs1`.
"""

from __future__ import annotations

import argparse
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

DEVKIT_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_DIR))
from build_devkit import find_default_arm_bin, resolve_arm_tool  # noqa: E402

ROOTFS1_EXACT_SIZE = 3 * 1024 * 1024  # 3,145,728 B (0x300000)


def win_to_wsl_path(p: Path) -> str:
    s = str(p.resolve())
    if len(s) >= 2 and s[1] == ":":
        drv = s[0].lower()
        rest = s[2:].replace("\\", "/")
        return f"/mnt/{drv}{rest}"
    return s.replace("\\", "/")


def compile_s5netd(arm_bin: Path | None, out_elf: Path) -> bytes:
    gcc = resolve_arm_tool(arm_bin, "arm-none-eabi-gcc")
    strip = resolve_arm_tool(arm_bin, "arm-none-eabi-strip")
    src = DEVKIT_ROOT / "linux" / "s5netd.c"
    cmd = [
        gcc,
        "-mcpu=cortex-a7+nofp", "-marm", "-mfloat-abi=soft",
        "-ffreestanding", "-fno-builtin", "-fno-stack-protector",
        "-Os", "-Wall", "-Wextra", "-Werror",
        "-I", str(DEVKIT_ROOT / "sdk" / "include"),
        "-nostdlib", "-static",
        "-Wl,-e,_start",
        "-Wl,-Ttext=0x00010000",
        "-Wl,--gc-sections",
        "-Wl,--build-id=none",
        "-Wl,-z,max-page-size=0x1000",
        "-Wl,--no-warn-rwx-segments",
        str(src), "-o", str(out_elf),
    ]
    subprocess.run(cmd, check=True)
    subprocess.run([strip, str(out_elf)], check=True)
    raw = out_elf.read_bytes()
    assert raw[:4] == b"\x7fELF", "s5netd not an ELF!"
    e_flags = struct.unpack_from("<I", raw, 36)[0]
    assert e_flags == 0x05000200, f"Unexpected ARM ELF e_flags=0x{e_flags:08X} (expected 0x05000200)"
    print(f"[PASS] Compiled static zero-glibc ARMv7 Linux s5netd: {len(raw)} B (e_flags=0x{e_flags:08X})")
    return raw


def parse_unsquashfs_ll(txt: str) -> dict[str, str]:
    """Map path -> 'mode owner type/dev/link' (ignoring mtime & file size for dirs)."""
    out: dict[str, str] = {}
    for line in txt.splitlines():
        if not line or line.startswith("Parallel") or line.startswith("squashfs-root"):
            continue
        parts = line.split()
        if len(parts) < 6:
            continue
        mode = parts[0]
        owner = parts[1]
        # Character / block device nodes have 'major, minor' instead of size
        if mode[0] in ("c", "b"):
            dev = f"{parts[2]}{parts[3]}"
            path = parts[6]
            out[path] = f"{mode} {owner} {dev}"
        else:
            path = parts[5]
            extra = " ".join(parts[6:]) if len(parts) > 6 else ""
            out[path] = f"{mode} {owner} {extra}".strip()
    return out


def repack_rootfs1_wsl(stock_rfs1: Path, s5netd_bin: Path, init_script: Path, out_rfs1: Path, distro: str) -> None:
    wsl_in   = win_to_wsl_path(stock_rfs1)
    wsl_bin  = win_to_wsl_path(s5netd_bin)
    wsl_init = win_to_wsl_path(init_script)
    wsl_out  = win_to_wsl_path(out_rfs1)

    script = f"""set -euo pipefail
WORK=$(mktemp -d /tmp/s5-rfs1-XXXXXX)
case "$WORK" in /tmp/s5-rfs1-*) ;; *) echo "BAD WORK=$WORK" >&2; exit 99 ;; esac
trap 'rm -rf "$WORK"' EXIT
unsquashfs -ll "{wsl_in}" > "$WORK/before.txt"
unsquashfs -d "$WORK/root" "{wsl_in}" >/dev/null
install -m 0755 -o 0 -g 0 "{wsl_bin}" "$WORK/root/usr/pvc/bin/s5netd"
tr -d '\\r' < "{wsl_init}" > "$WORK/root/etc/init.d/S99-s5netd"
chown 0:0 "$WORK/root/etc/init.d/S99-s5netd"
chmod 0755 "$WORK/root/etc/init.d/S99-s5netd"
mksquashfs "$WORK/root" "$WORK/new.sqfs" -comp lzo -b 131072 -noI -no-xattrs -noappend >/dev/null
unsquashfs -ll "$WORK/new.sqfs" > "$WORK/after.txt"
cp "$WORK/new.sqfs" "{wsl_out}"
cp "$WORK/before.txt" "{wsl_out}.before.txt"
cp "$WORK/after.txt" "{wsl_out}.after.txt"
"""
    if os.name == "nt":
        subprocess.run(["wsl", "-d", distro, "-u", "root", "--", "bash", "-s"], input=script.encode("utf-8"), check=True)
    else:
        if os.geteuid() == 0:
            subprocess.run(["bash", "-s"], input=script.encode("utf-8"), check=True)
        else:
            uid, gid = os.getuid(), os.getgid()
            script_sudo = script + f'chown {uid}:{gid} "{wsl_out}" "{wsl_out}.before.txt" "{wsl_out}.after.txt"\n'
            subprocess.run(["sudo", "bash", "-s"], input=script_sudo.encode("utf-8"), check=True)

    raw_sqfs = out_rfs1.read_bytes()
    assert raw_sqfs[:4] == b"hsqs", "Repacked rootfs1 missing SquashFS 'hsqs' magic!"
    assert len(raw_sqfs) <= ROOTFS1_EXACT_SIZE - 4096, (
        f"Repacked rootfs1 too large: {len(raw_sqfs)} > {ROOTFS1_EXACT_SIZE - 4096}"
    )

    before_map = parse_unsquashfs_ll(Path(str(out_rfs1) + ".before.txt").read_text(encoding="utf-8", errors="replace"))
    after_map  = parse_unsquashfs_ll(Path(str(out_rfs1) + ".after.txt").read_text(encoding="utf-8", errors="replace"))

    missing = sorted(set(before_map) - set(after_map))
    added   = sorted(set(after_map) - set(before_map))
    changed = sorted(k for k in (set(before_map) & set(after_map)) if before_map[k] != after_map[k])

    assert not missing, f"ABORT: Repacked rootfs1 lost entries: {missing[:10]}"
    assert not changed, f"ABORT: Repacked rootfs1 mutated existing entries (e.g. /dev nodes!): {changed[:10]}"
    expected_added = ["squashfs-root/etc/init.d/S99-s5netd", "squashfs-root/usr/pvc/bin/s5netd"]
    assert added == expected_added, f"ABORT: Unexpected added entries: {added}"

    # Verify critical device nodes preserved verbatim
    for dev in ("squashfs-root/dev/icc2", "squashfs-root/dev/icsm", "squashfs-root/dev/mem", "squashfs-root/dev/wmtWifi"):
        assert dev in after_map and after_map[dev].startswith("c"), f"Missing char device node {dev}!"

    # Pad with 0xFF to exact 3,145,728 B (matches stock NAND partition layout + 4B tail version slot)
    padded = raw_sqfs + b"\xff" * (ROOTFS1_EXACT_SIZE - len(raw_sqfs))
    out_rfs1.write_bytes(padded)
    print(
        f"[PASS] Repacked 30_rootfs1.bin (LZO SquashFS 4.0): used={len(raw_sqfs):,}/{ROOTFS1_EXACT_SIZE:,} B "
        f"(free={ROOTFS1_EXACT_SIZE - len(raw_sqfs):,} B), +2 files verified, 0 existing entries/dev nodes altered!"
    )


def main() -> None:
    ap = argparse.ArgumentParser(description="Build Safe-Updater-verified S5___V29_DEVKIT_NET.bin with s5netd")
    ap.add_argument("--base", type=Path, default=DEVKIT_ROOT / "out" / "S5___V29_DEVKIT_BASE.bin")
    ap.add_argument("--out", type=Path, default=DEVKIT_ROOT / "out" / "S5___V29_DEVKIT_NET.bin")
    ap.add_argument("--arm-bin", type=Path, default=find_default_arm_bin())
    ap.add_argument("--wsl-distro", default="Ubuntu-24.04")
    ap.add_argument("--version-bcd", default="0x0300")
    args = ap.parse_args()

    build_dir = DEVKIT_ROOT / "build"
    build_dir.mkdir(parents=True, exist_ok=True)
    s5netd_elf = build_dir / "s5netd"
    compile_s5netd(args.arm_bin, s5netd_elf)

    with tempfile.TemporaryDirectory(prefix="s5-net-fw-") as td:
        td_path = Path(td)
        unpacked = td_path / "unpacked"
        subprocess.run([
            "node", str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
            "--unpack", "--in", str(args.base), "--out-dir", str(unpacked), "--indices", "30",
        ], check=True)
        stock_rfs1 = unpacked / "30_rootfs1.bin"
        new_rfs1 = build_dir / "30_rootfs1_net.bin"
        repack_rootfs1_wsl(
            stock_rfs1, s5netd_elf, DEVKIT_ROOT / "linux" / "S99-s5netd", new_rfs1, args.wsl_distro
        )

        subprocess.run([
            "node", str(DEVKIT_ROOT / "tools" / "pack_from_safe_updater.mjs"),
            "--pack",
            "--base", str(args.base),
            "--rootfs1", str(new_rfs1),
            "--out", str(args.out),
            "--version-bcd", args.version_bcd,
        ], check=True)


if __name__ == "__main__":
    main()
