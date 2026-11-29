#!/bin/sh
# Boot the full Panasonic DC-S5 loader1 -> loader2 -> loader3 -> program chain
# in QEMU (-M pvc03v) using the DevKit base firmware package.
#
# Usage:
#   ./qemu/run_full.sh                 # UART on stdio, QMP at /tmp/pvc03v.qmp
#   ./qemu/run_full.sh /tmp/s5.uart    # UART logged to file
#   PVC03V_VNC=:1 ./qemu/run_full.sh   # expose 960x640 LCD over VNC :1
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$here/.." && pwd)

QEMU=${S5_QEMU:-${QEMU:-$here/build/qemu-system-arm}}
UPD=${PVC03V_UPD:-$root/out/S5___V29_DEVKIT_BASE.bin}
WORK_DIR=${PVC03V_WORK_DIR:-$root/build/pvc03v}
FLASH=${PVC03V_FULL_FLASH:-$WORK_DIR/flash_full.bin}
LOADER1=${PVC03V_LOADER1:-$WORK_DIR/00_loader1.bin}
PROGRAM=${PVC03V_PROGRAM:-$WORK_DIR/03_program.bin}

if [ ! -x "$QEMU" ]; then
    echo "pvc03v-enabled qemu-system-arm not found: $QEMU" >&2
    echo "Build it with ./qemu/build_qemu.sh or set S5_QEMU=/path/to/qemu-system-arm." >&2
    exit 1
fi

if [ ! -f "$FLASH" ] || [ ! -f "$LOADER1" ] || [ ! -f "$PROGRAM" ]; then
    python3 "$here/mk_flash_from_upd.py" --in "$UPD" -o "$FLASH" --export-dir "$WORK_DIR"
elif [ -f "$UPD" ]; then
    python3 -c "import sys; from pathlib import Path; sys.path.insert(0, '$root/tools'); from qemu_common import ensure_pvc03v_flash; ensure_pvc03v_flash(Path('$UPD'), Path('$WORK_DIR'))"
fi

if [ $# -ge 1 ]; then
    serial_arg="-serial file:$1"
    monitor_arg="-monitor none"
else
    serial_arg="-serial mon:stdio"
    monitor_arg=""
fi

qmp=${PVC03V_QMP:-/tmp/pvc03v.qmp}
if [ "$qmp" != "0" ]; then
    monitor_arg="$monitor_arg -qmp unix:$qmp,server,nowait"
fi
vnc=${PVC03V_VNC:-0}
if [ "$vnc" != "0" ]; then
    monitor_arg="$monitor_arg -vnc $vnc"
fi

PVC03V_BOOT=loader1 \
PVC03V_FLASH="$FLASH" \
PVC03V_TICKLE_11C="${PVC03V_TICKLE_11C:-1}" \
PVC03V_SKIP_MEDIA_INIT="${PVC03V_SKIP_MEDIA_INIT:-1}" \
PVC03V_SKIP_RES_SVC="${PVC03V_SKIP_RES_SVC:-1}" \
PVC03V_SKIP_PARK="${PVC03V_SKIP_PARK:-1}" \
PVC03V_SKIP_CONSOLE="${PVC03V_SKIP_CONSOLE:-1}" \
PVC03V_SKIP_SVC_WAIT="${PVC03V_SKIP_SVC_WAIT:-1}" \
exec "$QEMU" \
    -M pvc03v -smp 4 \
    -kernel "$LOADER1" \
    -device loader,file="$PROGRAM",addr=0x86280000 \
    -display none \
    $serial_arg $monitor_arg
