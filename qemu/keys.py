#!/usr/bin/env python3
"""Send keys to the pvc03v virtual key controller over QMP.

Mapping:
    up/down/left/right -> arrow keys
    enter/ret          -> CENTER (MENU/SET)
    esc                -> Q_MENU
    back/backspace     -> DELETE/BACK
    space/spc          -> SHUTTER_FULL
    tab                -> MOVIE
    a                  -> SHUTTER_HALF
    d                  -> DISPLAY
    p                  -> PLAY
    f                  -> AF_AE_LOCK

Examples:
    ./qemu/keys.py right
    ./qemu/keys.py right --hold 800
    ./qemu/keys.py enter --hold 500
    ./qemu/keys.py up up down down
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from qemu_common import QmpUnixClient  # noqa: E402

ALIASES = {
    "up": "up", "down": "down", "left": "left", "right": "right",
    "enter": "ret", "ret": "ret", "return": "ret",
    "esc": "esc", "escape": "esc",
    "space": "spc", "spc": "spc",
    "tab": "tab", "movie": "tab",
    "a": "a", "shutterhalf": "a",
    "d": "d", "display": "d",
    "p": "p", "play": "p",
    "f": "f", "af": "f",
    "back": "backspace", "backspace": "backspace", "del": "delete", "delete": "delete",
    "e": "e", "evf": "e",
    "i": "i", "iso": "i",
    "f1": "f1", "fn1": "f1",
    "f5": "f5", "fn5": "f5",
    "kp_enter": "kp_enter",
    "kp_4": "kp_4", "kp_8": "kp_8",
    "kp_6": "kp_6", "kp_2": "kp_2",
    "joyleft": "kp_4", "joyup": "kp_8",
    "joyright": "kp_6", "joydown": "kp_2",
}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("keys", nargs="+", help="key names (see mapping above)")
    ap.add_argument("--hold", type=int, default=1500, help="hold time in ms (default: %(default)s)")
    ap.add_argument("--qmp", default="/tmp/pvc03v.qmp", help="QMP socket (default: %(default)s)")
    args = ap.parse_args()

    qcodes = []
    for k in args.keys:
        q = ALIASES.get(k.lower())
        if not q:
            sys.exit(f"unknown key: {k}")
        qcodes.append(q)

    if not os.path.exists(args.qmp):
        sys.exit(f"QMP socket not found: {args.qmp}")

    with QmpUnixClient(args.qmp, connect_timeout=5.0) as qmp:
        qmp.send_keys(qcodes, hold_s=max(args.hold, 1) / 1000.0)
    print("sent: " + " ".join(args.keys))


if __name__ == "__main__":
    main()
