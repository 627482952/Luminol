#!/usr/bin/env python3
"""Build & Strictly Verify S5___V29_DEVKIT_NET.bin ([3]program + [30]rootfs1 s5netd bridge).

Zero-bloat, zero-overhead-when-disabled CPU3 Linux bridge packaging pipeline:
  1. Compiles `linux/s5netd.c` (zero-glibc static ARMv7 ELF, e_flags=0x5000200) and
     `linux/s5_sae.c` (Linux 3.18.18 WPA3-SAE + 5 GHz VHT80 + /proc/s5_dma LKM).
  2. Unpacks `[30] rootfs1` (3,145,728 B LZO SquashFS 4.0) from `out/S5___V29_DEVKIT_BASE.bin`.
  3. Uses root `unsquashfs` + `mksquashfs -comp lzo -b 131072 -noI -no-xattrs` to preserve
     100% of original `/dev/*` character/block nodes, symlinks, and permissions while adding ONLY:
       - /usr/pvc/bin/s5netd      (0755 root:root)
       - /etc/init.d/S99-s5netd   (0755 root:root)
       - /usr/pvc/bin/hostapd_sae (0755 root:root, static soft-float hostapd-2.11 SAE)
       - /usr/pvc/bin/s5_sae.ko   (0644 root:root, companion WPA3-SAE/VHT80/DMA LKM)
  4. Audits `unsquashfs -ll` diff between stock & modified rootfs1:
       - Asserts 0 deleted/corrupted `/dev/*` nodes, symlinks, or existing files
       - Asserts EXACTLY +4 new files added
       - Asserts SquashFS size < 3,145,728 - 4096 B, padded with 0xFF to exact 3,145,728 B
  5. Packs `out/S5___V29_DEVKIT_NET.bin` via `pack_from_safe_updater.mjs --rootfs1` which
     mandatorily passes `safe-updater/tools/verify_s5_v29_flash_safety.mjs --strict --allow-partition rootfs1`.
"""

from __future__ import annotations

import argparse
import os
import shlex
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


def compile_s5_sae_ko(arm_bin: Path | None, out_ko: Path) -> bytes:
    gcc = resolve_arm_tool(arm_bin, "arm-none-eabi-gcc")
    nm = resolve_arm_tool(arm_bin, "arm-none-eabi-nm")
    src = DEVKIT_ROOT / "linux" / "s5_sae.c"
    cmd = [
        gcc,
        "-march=armv7-a", "-marm", "-mfloat-abi=soft",
        "-fno-pic", "-fno-stack-protector", "-fno-common",
        "-ffreestanding", "-mword-relocations",
        "-Os", "-Wall", "-Wextra", "-Werror",
        "-c", str(src), "-o", str(out_ko),
    ]
    subprocess.run(cmd, check=True)
    raw = out_ko.read_bytes()
    assert raw[:4] == b"\x7fELF", "s5_sae.ko not an ELF!"
    assert b"vermagic=3.18.18 SMP mod_unload ARMv7 \x00" in raw, "s5_sae.ko missing exact Linux 3.18.18 vermagic!"
    assert b"license=GPL\x00" in raw, "s5_sae.ko missing license=GPL!"
    undef = sorted(
        line.split()[-1]
        for line in subprocess.check_output([nm, "-u", str(out_ko)], text=True).splitlines()
        if line.strip()
    )
    assert undef == ["kallsyms_lookup_name", "printk"], f"Unexpected s5_sae.ko imports: {undef}"
    print(f"[PASS] Compiled Linux 3.18.18 WPA3-SAE companion module s5_sae.ko: {len(raw)} B (imports={undef})")
    return raw


def verify_hostapd_sae(bin_path: Path) -> None:
    assert bin_path.is_file(), f"Missing prebuilt static hostapd_sae at {bin_path}"
    raw = bin_path.read_bytes()
    assert raw[:4] == b"\x7fELF", "hostapd_sae not an ELF!"
    e_type = struct.unpack_from("<H", raw, 16)[0]
    e_flags = struct.unpack_from("<I", raw, 36)[0]
    assert e_type == 2, f"hostapd_sae must be static ET_EXEC (got e_type={e_type})"
    assert e_flags == 0x05000200, f"Unexpected hostapd_sae e_flags=0x{e_flags:08X} (expected 0x05000200)"
    print(f"[PASS] Verified static soft-float ARMv7 hostapd_sae: {len(raw):,} B (e_flags=0x{e_flags:08X})")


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


def repack_rootfs1_wsl(
    stock_rfs1: Path,
    s5netd_bin: Path,
    init_script: Path,
    hostapd_sae_bin: Path,
    s5_sae_ko: Path,
    out_rfs1: Path,
    distro: str,
) -> None:
    q_in   = shlex.quote(win_to_wsl_path(stock_rfs1))
    q_bin  = shlex.quote(win_to_wsl_path(s5netd_bin))
    q_init = shlex.quote(win_to_wsl_path(init_script))
    q_hapd = shlex.quote(win_to_wsl_path(hostapd_sae_bin))
    q_ko   = shlex.quote(win_to_wsl_path(s5_sae_ko))
    q_out  = shlex.quote(win_to_wsl_path(out_rfs1))

    with tempfile.TemporaryDirectory(prefix="s5-rfs1-audit-") as ad:
        before_p = Path(ad) / "before.txt"
        after_p  = Path(ad) / "after.txt"
        q_bef    = shlex.quote(win_to_wsl_path(before_p))
        q_aft    = shlex.quote(win_to_wsl_path(after_p))

        script = f"""set -euo pipefail
WORK=$(mktemp -d /tmp/s5-rfs1-XXXXXX)
case "$WORK" in /tmp/s5-rfs1-*) ;; *) echo "BAD WORK=$WORK" >&2; exit 99 ;; esac
trap 'rm -rf "$WORK"' EXIT
unsquashfs -ll {q_in} > "$WORK/before.txt"
unsquashfs -d "$WORK/root" {q_in} >/dev/null
install -m 0755 -o 0 -g 0 {q_bin} "$WORK/root/usr/pvc/bin/s5netd"
install -m 0755 -o 0 -g 0 {q_hapd} "$WORK/root/usr/pvc/bin/hostapd_sae"
install -m 0644 -o 0 -g 0 {q_ko} "$WORK/root/usr/pvc/bin/s5_sae.ko"
tr -d '\\r' < {q_init} > "$WORK/root/etc/init.d/S99-s5netd"
chown 0:0 "$WORK/root/etc/init.d/S99-s5netd"
chmod 0755 "$WORK/root/etc/init.d/S99-s5netd"
mksquashfs "$WORK/root" "$WORK/new.sqfs" -comp lzo -b 131072 -noI -no-xattrs -noappend >/dev/null
unsquashfs -ll "$WORK/new.sqfs" > "$WORK/after.txt"
cp "$WORK/new.sqfs" {q_out}
cp "$WORK/before.txt" {q_bef}
cp "$WORK/after.txt" {q_aft}
"""
        if os.name == "nt":
            subprocess.run(["wsl", "-d", distro, "-u", "root", "--", "bash", "-s"], input=script.encode("utf-8"), check=True)
        else:
            if os.geteuid() == 0:
                subprocess.run(["bash", "-s"], input=script.encode("utf-8"), check=True)
            else:
                uid, gid = os.getuid(), os.getgid()
                script_sudo = script + f"chown {uid}:{gid} {q_out} {q_bef} {q_aft}\n"
                subprocess.run(["sudo", "bash", "-s"], input=script_sudo.encode("utf-8"), check=True)

        raw_sqfs = out_rfs1.read_bytes()
        assert raw_sqfs[:4] == b"hsqs", "Repacked rootfs1 missing SquashFS 'hsqs' magic!"
        assert len(raw_sqfs) <= ROOTFS1_EXACT_SIZE - 4096, (
            f"Repacked rootfs1 too large: {len(raw_sqfs)} > {ROOTFS1_EXACT_SIZE - 4096}"
        )

        before_map = parse_unsquashfs_ll(before_p.read_text(encoding="utf-8", errors="replace"))
        after_map  = parse_unsquashfs_ll(after_p.read_text(encoding="utf-8", errors="replace"))

    missing = sorted(set(before_map) - set(after_map))
    added   = sorted(set(after_map) - set(before_map))
    changed = sorted(k for k in (set(before_map) & set(after_map)) if before_map[k] != after_map[k])

    assert not missing, f"ABORT: Repacked rootfs1 lost entries: {missing[:10]}"
    assert not changed, f"ABORT: Repacked rootfs1 mutated existing entries (e.g. /dev nodes!): {changed[:10]}"
    expected_added = [
        "squashfs-root/etc/init.d/S99-s5netd",
        "squashfs-root/usr/pvc/bin/hostapd_sae",
        "squashfs-root/usr/pvc/bin/s5_sae.ko",
        "squashfs-root/usr/pvc/bin/s5netd",
    ]
    assert added == expected_added, f"ABORT: Unexpected added entries: {added}"

    # Verify critical device nodes preserved verbatim
    for dev in ("squashfs-root/dev/icc2", "squashfs-root/dev/icsm", "squashfs-root/dev/mem", "squashfs-root/dev/wmtWifi"):
        assert dev in after_map and after_map[dev].startswith("c"), f"Missing char device node {dev}!"

    # Pad with 0xFF to exact 3,145,728 B (matches stock NAND partition layout + 4B tail version slot)
    padded = raw_sqfs + b"\xff" * (ROOTFS1_EXACT_SIZE - len(raw_sqfs))
    out_rfs1.write_bytes(padded)
    print(
        f"[PASS] Repacked 30_rootfs1.bin (LZO SquashFS 4.0): used={len(raw_sqfs):,}/{ROOTFS1_EXACT_SIZE:,} B "
        f"(free={ROOTFS1_EXACT_SIZE - len(raw_sqfs):,} B), +4 files verified, 0 existing entries/dev nodes altered!"
    )


def main() -> None:
    ap = argparse.ArgumentParser(description="Build Safe-Updater-verified S5___V29_DEVKIT_NET.bin with s5netd + WPA3-SAE")
    ap.add_argument("--base", type=Path, default=DEVKIT_ROOT / "out" / "S5___V29_DEVKIT_BASE.bin")
    ap.add_argument("--out", type=Path, default=DEVKIT_ROOT / "out" / "S5___V29_DEVKIT_NET.bin")
    ap.add_argument("--arm-bin", type=Path, default=find_default_arm_bin())
    ap.add_argument("--wsl-distro", default="Ubuntu-24.04")
    ap.add_argument("--version-bcd", default="0x0300")
    args = ap.parse_args()

    build_dir = DEVKIT_ROOT / "build"
    build_dir.mkdir(parents=True, exist_ok=True)
    s5netd_elf = build_dir / "s5netd"
    s5_sae_ko  = build_dir / "s5_sae.ko"
    hostapd_sae = DEVKIT_ROOT / "linux" / "prebuilt" / "hostapd_sae"

    compile_s5netd(args.arm_bin, s5netd_elf)
    compile_s5_sae_ko(args.arm_bin, s5_sae_ko)
    verify_hostapd_sae(hostapd_sae)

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
            stock_rfs1, s5netd_elf, DEVKIT_ROOT / "linux" / "S99-s5netd",
            hostapd_sae, s5_sae_ko, new_rfs1, args.wsl_distro,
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
