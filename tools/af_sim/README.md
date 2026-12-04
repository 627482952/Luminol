# Lumix DC-S5 Next-Gen AF-C Simulation & Anti-Cheat Verification Infrastructure (`tools/af_sim`)

Offline, zero-cheat, multi-lens AF-C closed-loop simulation and ARMv7 firmware-in-the-loop (SIL) test bench targeting a **Sony high-end PDAF-class** leap for Lumix DC-S5 (`MC801` V2.90), prioritizing **Video AF-C** first and **Stills AF-C** second.

## 5 Anti-Cheat & Realism Pillars

1. **Hard Candidate ABI Isolation** ([afsim_candidate_abi.h](core/afsim_candidate_abi.h)): Candidate `.so` plugins see ONLY real DC-S5 public registers (`S5PublicCameraInfo` + `S5AfObs`). `S5LensProfile`, `S5ScenarioSpec`, `S5WorldFrame`, and internal curve functions are never passed and are blocked via `nm -u` symbol audit.
2. **Physical Domain Randomization**: Per-object native spectral slopes `[0.45..2.2]` (destroys hardcoded `HF/LF` ratio cheats), signed SA asymmetry (`+`, `-`, and near-`0`), AE exposure step jumps, global camera pan/tilt, and blind out-of-focus starts (`±10 DoF`).
3. **Dev (128 ep) + Blind OOD (64 ep) Split** ([afsim_ood.c](core/afsim_ood.c)): 64 unseen randomized episodes with disjoint seeds, unseen lenses, 25% inverted encoders, and 1/3 No-DFD 3rd-party lenses. Passing requires **both Dev ≥ 75% and Blind OOD ≥ 75%** Sony-Parity with `< 8 pp` generalization drop.
4. **Compute-Latency Closed-Loop Penalty**: Candidate `est_cpu_ms` is injected directly into the motor command delay queue; exceeding `16.67 ms` automatically drops update cadence (30 Hz / 20 Hz).
5. **Natural `1/f` 2D Optics + Real DC-S5 `406×270` Pixel Replay Gate** ([real_pixel_gate.py](calibrate/real_pixel_gate.py)): Synthesizes multi-octave `1/f` feathered scenes in Tier A-2D and replays 97 genuine DC-S5 `406×270` Y-plane + 49-zone captures through every candidate `.so`.

## Quick Commands

```bash
# Build native C11 engine
make -C tools/af_sim/core

# Build & evaluate a candidate controller (.so exporting afsim_create_candidate)
gcc -O2 -std=c11 -Wall -Wextra -Werror -shared -fPIC my_cand.c -o build/af_sim/my_cand.so
S5_QEMU=/work/tools_re/qemu-build/qemu-system-arm \
  python3 tools/af_sim/bench.py --mode fast --suite both --plugin-so build/af_sim/my_cand.so --plot

# Run Sim-to-Real Calibration + Tier D QEMU ARMv7 SIL
S5_QEMU=/work/tools_re/qemu-build/qemu-system-arm \
  python3 tools/af_sim/bench.py --mode calibrate
S5_QEMU=/work/tools_re/qemu-build/qemu-system-arm \
  python3 tools/af_sim/bench.py --mode sil
```
