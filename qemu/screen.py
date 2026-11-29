#!/usr/bin/env python3
"""Grab the pvc03v screen over QMP and save it as PNG.

The machine's OSD scanout is exposed as a normal QEMU console, so this
works with `-display none` as well.  QEMU writes a PPM; Pillow (if
available) converts it to PNG.

Usage:
    ./qemu/screen.py /tmp/s5.png
    ./qemu/screen.py /tmp/s5.png --qmp /tmp/pvc03v.qmp
"""
import argparse
import json
import os
import socket
import sys
import tempfile
import time


def qmp_connect(path):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(5)
    s.connect(path)
    f = s.makefile("rwb", buffering=0)

    def read():
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError("QMP closed")
            try:
                obj = json.loads(line.decode(errors="replace"))
            except json.JSONDecodeError:
                continue
            if "event" in obj:
                continue
            return obj

    read()
    f.write(json.dumps({"execute": "qmp_capabilities"}).encode() + b"\n")
    read()

    def command(obj):
        f.write(json.dumps(obj).encode() + b"\n")
        return read()

    return s, f, command


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out", nargs="?", default="screen.png",
                    help="output file (.png or .ppm)")
    ap.add_argument("--qmp", default="/tmp/pvc03v.qmp",
                    help="QMP socket (default: %(default)s)")
    ap.add_argument("--keep-ppm", action="store_true",
                    help="keep the intermediate PPM next to the PNG")
    args = ap.parse_args()

    if not os.path.exists(args.qmp):
        sys.exit(f"QMP socket not found: {args.qmp}\n"
                 "Start QEMU with -qmp unix:<path>,server,nowait "
                 "(run_full.sh honours PVC03V_QMP).")

    s, f, command = qmp_connect(args.qmp)
    if args.out.lower().endswith(".ppm"):
        ppm = args.out
    else:
        ppm = args.out + ".ppm" if args.keep_ppm else \
            tempfile.mktemp(suffix=".ppm")

    r = command({"execute": "screendump",
                 "arguments": {"filename": ppm, "format": "ppm"}})
    if "error" in r:
        sys.exit(f"screendump failed: {r['error']}")
    # QEMU renders asynchronously; give the refresh timer a moment.
    time.sleep(0.15)
    if not os.path.exists(ppm):
        sys.exit(f"{ppm} was not created")

    if args.out.lower().endswith(".ppm"):
        print(f"saved {args.out}")
        return

    try:
        from PIL import Image
    except ImportError:
        fallback = os.path.splitext(args.out)[0] + ".ppm"
        os.replace(ppm, fallback)
        print(f"Pillow not available; saved {fallback}")
        return

    Image.open(ppm).save(args.out)
    if not args.keep_ppm:
        os.unlink(ppm)
    print(f"saved {args.out}")

    s.close()


if __name__ == "__main__":
    main()
