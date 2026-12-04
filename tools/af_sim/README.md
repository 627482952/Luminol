# Lumix DC-S5 Next-Gen AF-C Simulation & Verification Infrastructure (`tools/af_sim`)

Offline, zero-cheat, multi-lens AF-C closed-loop simulation and ARMv7 firmware-in-the-loop (SIL) test bench targeting a **Sony high-end PDAF-class** leap for Lumix DC-S5 (`MC801` V2.90), prioritizing **Video AF-C** first and **Stills AF-C** second.

## Architecture

- **`core/`** — Native C11 (`-O3 -march=native -pthread`) simulation engine:
  - `afsim_types.h`: Zero-cheat hardware observables (`S5AfObs`) matching real `03_program.bin` RAM/ISP/CDNN layouts & universal `0x0661139A` lens commands (`0x1C`/`0x1D`/`0x1E`/`0x1F`/`0x22`).
  - `afsim_lenses.c`: 8 diverse L-Mount lens archetypes (calibrated `lumix_s_50_18`, `lumix_20_60_w/t`, `sigma_85_14_art` No-DFD, `lumix_70_200_28`, `sigma_24_70_28` Coarse-DFD, `macro_100_28`, and inverted-encoder `stress_inv_35_14`), modeling nonlinear diopter↔step curves, focus breathing, front/back SA asymmetry, 600 Hz 2nd-order motor inertia, command latency, and reversal backlash.
  - `afsim_optics.c`: Tier A-Fast multi-layer 49-zone analytical OTF + zero-cheat 2-frame degraded DFD + realistic 12 Hz delayed alternating-tile CDNN (`48 px` small-face blind spot).
  - `afsim_scene2d.c`: Tier A-2D fast `406×270` (stride 512) multi-plane defocused Y-plane synthesizer + hardware-matched 49-zone HF/LF FIR filters.
  - `afsim_scenarios.c`: 16 standardized scenarios (`DYNAMIC D1..D4`, `RACK R1..R4`, `TRACK T1..T3`, `STATIC S1..S4`, `BURST B1`).
  - `afsim_baselines.c`: `stock_s5` (calibrated to real DC-S5 traces), `sony_pdaf_ref` (same physical lenses/motors + realistic PDAF + 30 Hz AI tracking), and `physics_oracle`.
  - `afsim_runner.c`: 4-thread parallel batch runner + `dlopen` candidate plugin hook (`--plugin-so`).
- **`calibrate/calibrate_stock.py`** — Sim-to-Real calibration gate verifying simulated `stock_s5` against real DC-S5 + LUMIX S 50mm f/1.8 traces.
- **`sil/afsim_sil_target.c` + `sil/qemu_afc_sil.py`** — Tier D QEMU Cortex-A7 SIL executing dual-compiled ARMv7 Thumb-2 controller code + real Panasonic `03_program.bin @ 0x0661143E -> 0x0661139A -> 0x0664F5BA` in a single batched QEMU run.
- **`bench.py`** — Unified CLI, Sony-Parity Score & Anti-Minor-Gain Gate (`<30%` = `REJECT_MINOR_GAIN`, `>=75%` = `SONY_CLASS_PASS`), and PIL PNG visual diagnostics.

## Quick Commands

```bash
# Build native C11 engine
make -C tools/af_sim/core

# Run full suite (Sim-to-Real Calibration + Fast 8x16 + 2D 8x16 + QEMU ARMv7 SIL + PNG plots)
S5_QEMU=/work/tools_re/qemu-build/qemu-system-arm \
  python3 tools/af_sim/bench.py --mode all --plot

# Fast batch evaluation of a candidate controller (.so exporting afsim_create_controller)
python3 tools/af_sim/bench.py --mode fast --plugin-so build/af_sim/my_cand.so --plot

# 2D 406x270 Y-plane closed-loop evaluation
python3 tools/af_sim/bench.py --mode 2d --plugin-so build/af_sim/my_cand.so --plot

# Tier D ARMv7 Cortex-A7 bit-exact + real 03_program.bin 0x0661143E SIL check
S5_QEMU=/work/tools_re/qemu-build/qemu-system-arm \
  python3 tools/af_sim/bench.py --mode sil
```
