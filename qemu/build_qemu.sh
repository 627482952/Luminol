#!/bin/sh
# Build QEMU 8.2.2 with the Panasonic DC-S5 (pvc03v) full-chain machine model.
#
# Usage:
#   ./qemu/build_qemu.sh [QEMU_8_2_2_SRC] [BUILD_DIR]
#
# Defaults:
#   QEMU_SRC  = build/qemu-8.2.2
#   BUILD_DIR = qemu/build
#
# The resulting qemu/build/qemu-system-arm supports BOTH:
#   - `-M none -cpu cortex-a7` (existing Gate 5 HLE suites)
#   - `-M pvc03v -smp 4`       (full loader1 -> program -> RTOS -> OpenVG GUI)
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$here/.." && pwd)
src=${1:-$root/build/qemu-8.2.2}
build=${2:-$here/build}

if [ ! -f "$src/configure" ]; then
    echo "QEMU 8.2.2 source not found: $src" >&2
    echo "Download and extract it first:" >&2
    echo "  mkdir -p \"$root/build\" && cd \"$root/build\"" >&2
    echo "  curl -LO https://download.qemu.org/qemu-8.2.2.tar.xz && tar xf qemu-8.2.2.tar.xz" >&2
    exit 1
fi

echo "==> installing pvc03v.c into $src/hw/arm/pvc03v.c"
cp "$here/pvc03v.c" "$src/hw/arm/pvc03v.c"

apply_if_missing() {
    marker=$1
    patchfile=$2
    file=$3
    if grep -q "$marker" "$src/$file"; then
        echo "==> already applied: $patchfile"
    else
        echo "==> applying $patchfile"
        patch -p1 -d "$src" < "$here/patches/$patchfile"
    fi
}

apply_if_missing CONFIG_PVC03V 0001-hw-arm-register-pvc03v.patch hw/arm/meson.build
apply_if_missing 'config PVC03V' 0002-hw-arm-kconfig-pvc03v.patch hw/arm/Kconfig
apply_if_missing 'pvc03v bring-up' 0003-hw-timer-sp804-virtual-counter.patch hw/timer/arm_timer.c

need_config=0
if [ ! -f "$build/Makefile" ]; then
    need_config=1
elif ! grep -q '^CONFIG_VNC=y' "$build/config-host.mak" 2>/dev/null; then
    need_config=1
fi
if [ "$need_config" = 1 ]; then
    echo "==> configuring in $build"
    mkdir -p "$build"
    (cd "$build" && "$src/configure" \
        --target-list=arm-softmmu \
        --disable-werror --disable-docs --disable-gtk --disable-sdl \
        --enable-vnc --disable-opengl --disable-spice \
        --disable-guest-agent --disable-tools --disable-tcg-interpreter)
fi

echo "==> building qemu-system-arm"
(cd "$build" && ninja qemu-system-arm)

echo "==> done: $build/qemu-system-arm"
"$build/qemu-system-arm" -M help | grep pvc03v || true
