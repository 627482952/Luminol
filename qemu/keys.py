#!/usr/bin/env python3
"""Send keys to the pvc03v virtual key controller over QMP.

Mapping:
    up/down/left/right -> arrow keys
    enter/ret          -> CENTER
    esc                -> Q_MENU
    space/spc          -> SHUTTER_FULL
    tab                -> MOVIE
    a                  -> SHUTTER_HALF
    d                  -> DISPLAY
    p                  -> PLAY
    f                  -> AF_AE_LOCK

Examples:
    ./qemu/keys.py right
    ./qemu/keys.py right --hold 800
    ./qemu/keys.py enter --hold 100
    ./qemu/keys.py up up down down
"""
import argparse
import json
import os
import socket
import sys
import time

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

    return s, command


def key_event(qcode, down):
    return {
        "type": "key",
        "data": {
            "down": down,
            "key": {"type": "qcode", "data": qcode},
        },
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("keys", nargs="+", help="key names (see mapping above)")
    ap.add_argument("--hold", type=int, default=1500,
                    help="hold time in ms (default: %(default)s)")
    ap.add_argument("--qmp", default="/tmp/pvc03v.qmp",
                    help="QMP socket (default: %(default)s)")
    args = ap.parse_args()

    qcodes = []
    for k in args.keys:
        q = ALIASES.get(k.lower())
        if not q:
            sys.exit(f"unknown key: {k}")
        qcodes.append(q)

    if not os.path.exists(args.qmp):
        sys.exit(f"QMP socket not found: {args.qmp}")

    s, command = qmp_connect(args.qmp)
    events = [key_event(q, True) for q in qcodes]
    r = command({"execute": "input-send-event", "arguments": {"events": events}})
    if "error" in r:
        sys.exit(f"key down failed: {r['error']}")
    time.sleep(max(args.hold, 1) / 1000.0)
    events = [key_event(q, False) for q in qcodes]
    r = command({"execute": "input-send-event", "arguments": {"events": events}})
    if "error" in r:
        sys.exit(f"key up failed: {r['error']}")
    print("sent: " + " ".join(args.keys))
    s.close()


if __name__ == "__main__":
    main()
