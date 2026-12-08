# `pvc03v` Full-Chain Hardware QEMU Machine (L3 System Simulation)

`qemu/pvc03v.c` is a custom QEMU 8.2.2 machine model (`-M pvc03v`, 4× Cortex-A7) for the **Panasonic LUMIX DC-S5 (`panasonic,pvc03v`)**. It boots the complete stock/DevKit boot chain **`loader1 → loader2 → loader3 → 03_program → 287 μITRON tasks`** from a 132 MiB NAND image, renders the official 960×640 camera UI through a software model of the **DMP SMAPH-H OpenVG/2D GPU**, feeds button presses through the modelled **ADC/GPIO hardware matrix**, and audits every NAND `PROGRAM`/`ERASE` operation.

## Complementary Relationship with Gate 5 (`tools/verify_qemu.py`)

This repository uses a **two-tier QEMU verification strategy** — the two tiers are strictly complementary and **do not replace each other**:

| Layer | Machine | Speed | What It Verifies |
| :--- | :--- | :---: | :--- |
| **L2 Fast HLE (`tools/verify_qemu.py` + `test_*_qemu.py`)** | `-M none -cpu cortex-a7` (stock upstream QEMU) | ~45 s total | 5 suites (46 cases): Hook engine, explicit `LIST.TXT`, Safe-To-Flash Gate v2.1, OpenVG 960×640 + native FDL UI, KV A/B store, sleep/EGL teardown, warm-reboot cleanup, NEON 15/15, `v_patch`, `lut17` (17³/33³) & `sfx` (28-slot WAV + 5-plugin 3-segment 1.24 MiB arena) |
| **L3 Full-Chain HW (`qemu/pvc03v.c` + `test_pvc03v_fullchain.py` + `test_deploy_e2e.py`)** | `-M pvc03v -smp 4` (QEMU 8.2.2 + `pvc03v.c`) | ~30 s cached | Full `loader1→loader2→loader3→program` cold boot of `out/S5___V29_DEVKIT_BASE.bin`, real RTOS scheduler & 287 tasks, 6 live DRAM anchors, DMP GPU rendering of native menus, ADC/GPIO button pipeline, live SVC EEPROM backup & RAM-unlock E2E, and **zero NAND `PROGRAM`/`ERASE` audit** |

> [!NOTE]
> See [docs/guides/testing-and-qemu.md](../docs/guides/testing-and-qemu.md) for the complete L0–L3 testing workflow, command cheat-sheet, and failure forensics guide. The `qemu/build/qemu-system-arm` binary produced by `./qemu/build_qemu.sh` supports **both** `-M none` (L2) and `-M pvc03v` (L3) and is auto-detected by `tools/qemu_common.py`. If you use a stock upstream QEMU binary without `pvc03v`, `tools/test_pvc03v_fullchain.py` automatically reports `[SKIP]` unless `--require-pvc03v` is passed.

## Directory Layout

| Path | Purpose |
| :--- | :--- |
| `pvc03v.c` | Complete SoC machine model (NAND controller, GICv2, SP804, DMP SMAPH-H GPU, ADC/GPIO matrix, out-of-band SVC channel) |
| `patches/` | Minimal QEMU 8.2.2 integration patches (`hw/arm/meson.build`, `hw/arm/Kconfig`, `hw/timer/arm_timer.c`) |
| `build_qemu.sh` | Install `pvc03v.c` + patches into a QEMU 8.2.2 source tree and build `qemu/build/qemu-system-arm` |
| `mk_flash_from_upd.py` | **Zero-dump** 132 MiB NAND image builder directly from `out/S5___V29_DEVKIT_BASE.bin` or official `S5___V29.bin` |
| `run_full.sh` | Launch an interactive full-chain session (QMP socket + optional VNC) |
| `keys.py` | Inject hardware button presses via QMP (`enter`, arrows, `esc`, `back`, `d`, `p`, …) |
| `screen.py` | Capture the 960×640 OSD screen via QMP to PNG/PPM |

## Build QEMU 8.2.2 with `pvc03v`

Dependencies on Debian/Ubuntu: `ninja-build`, `meson`, `libglib2.0-dev`, `libpixman-1-dev`, `zlib1g-dev`.

```bash
mkdir -p build && cd build
curl -LO https://download.qemu.org/qemu-8.2.2.tar.xz
tar xf qemu-8.2.2.tar.xz
cd ..

./qemu/build_qemu.sh
# -> qemu/build/qemu-system-arm  (auto-detected by tools/verify_qemu.py and tools/doctor.py)
```

## Automated Full-Chain Smoke Test

```bash
python3 tools/test_pvc03v_fullchain.py --require-pvc03v
```

This builds a private temporary 132 MiB NAND image from `out/S5___V29_DEVKIT_BASE.bin`, boots the complete chain into the native camera UI, navigates into the official menu via modelled hardware buttons, saves a real 960×640 screenshot to `out/pvc03v_boot_menu.png`, and asserts **0 NAND `PROGRAM`/`ERASE`** operations.

## Interactive Session

```bash
# Terminal 1: boot with optional VNC display on :1
PVC03V_VNC=:1 ./qemu/run_full.sh /tmp/s5.uart

# Terminal 2: capture screenshots & inject buttons
./qemu/screen.py /tmp/shot.png
./qemu/keys.py enter
./qemu/keys.py back
./qemu/keys.py right
```
