# AF-C Next-Gen (`feat/afc-nextgen`) Archive & Live DC-S5 Hardware Postmortem

**Date**: 2026-12-05  
**Target**: Panasonic LUMIX DC-S5 (`MC801` V2.90, ARMv7 Cortex-A7, LUMIX S 50mm f/1.8)  
**Status**: **Archived** (`archive/feat-afc-nextgen`). Live `afcnxt.s5p` unloaded; camera restored to stock V2.90 AF-C.

---

## 1. Why This Branch Is Archived (Strategic Postmortem)

Full-replacement motor control at `0x06612DEE` (`BL 0x0661143E`) achieved strong offline 1D QEMU-FIL results (**Arch-H v11**: `89.6%` vs stock `58.5%` Hit@1 on 20 Primary, `88.5%` on 14 OOD, `69.5%` on 14 Stress), but **4 rounds of live DC-S5 hardware testing proved that full-replacement via a single-zone `(hf, lf, dfd_pos)` controller is an architectural dead end**:

1. **Bypasses ~300 KB of Panasonic's real-world perceptual engine**: 49-zone & Face/Eye ROI arbitration (`4×2` tiny boxes vs large boxes span **200×** contrast scale: `hf=44` vs `8,185`), AGC/exposure normalization, handheld pan/framing immunity (`±40%` HF drift while stationary), 9-mode Venus Engine DFD orchestration, blank-wall handling, and lens cam/backlash tables.
2. **Fundamental Sim-to-Real gap**: 1D focal-stack simulation cannot reproduce 2D framing drift, ROI mode switching, lighting/exposure flicker, multi-plane occlusion, or texture-correlated 48×36 DFD cell blackout (`bin=31`).
3. **Hardware ceiling**: DC-S5 lacks on-sensor PDAF. Any future AF-C work on DC-S5 should **not** replace `0x06612DEE` wholesale, and should instead keep stock perception/DFD intact and apply narrow, A/B-toggleable surgical hooks (e.g., M4 anti-breathing wake hysteresis, near-focus `0x1E` wobble clamping, or video speed-cap relaxation) validated directly on real hardware via dry-run telemetry.

---

## 2. Verified Live DC-S5 (`MC801` V2.90) AF / DFD Hardware Findings

Preserved here for future Luminol research:

### Timing & Sensor Pipeline
- **`AF_BUS + 0x404..0x410` (`pos_hist[0..3]`) runs at ~240 Hz (4 ms sub-frame)**, NOT 60 Hz (`(325*p0 + 500*p1 + 175*p2)/1000` lags `enc_pos` by only `0.22 frames`).
- **`AF_49ZONE` (`0x08B26450`) contrast stats lag `AF_BUS+0x404` by an extra 1.0 full frame** (`1.22 frames` behind `enc_pos` @ `0x06612DEE`). Pairing `hf(t)` with `exp_pos(t - 1)` raised live S_TRACK correlation from `+0.723` to **`+0.957`** and cut S_SCAN 3-point parabolic vertex error from `-1.60 DoF` to **`+0.18 DoF`**.
- **2-frame physical DFD baseline (`sep`)** must be computed from 60 Hz `enc_pos` history, not `AF_BUS+0x404..0x40C` (which only spans 8 ms).

### Optical & Mechanical Registers
- **`0x0661329A()` (`dof_unit`)** returns cam-curve-scaled values (`~77` -> `dof=92` at far focus on 50mm f/1.8), ~4× smaller than true optical DoF. `AF_WOBBLE + 0x00` (`0x08B30E10`, `~112`) × `3.2` gives true `dof_st ≈ 358..393`.
- **`AF_CTX + 0x10` (`vid_vmax`)** can read `0` live; true video max speed (`97,920 steps/s` on 50/1.8) is in `VA_LENS_DESC + 0x114` (`0x0632F418 + 0x114`; stills max `195,840` at `+0x110`).
- **Live `0x1C` / `0x1D` IPC**: `0x1C` (ABS) snaps cleanly at `~75k–102k steps/s` with 1-frame command lag and ~2-frame braking inertia when reversing from a high-speed `0x1D` scan (`+850 -> -1696 steps/f`).
- **Active AF zones (`0x08B26450`, stride `0x248`)**: ROI cell coordinates live at `+0x1F8` (u16 idx), `+0x1FA` (u8 height), `+0x1FB` (u8 width). In Face/Eye/1-Area mode, `Z[0..5]` shrink to `4×2` cells where extreme bokeh drops to `hf=41..47, lf=17..20` (`HF/LF ≈ 2.3` from sensor noise).

### Venus Engine Hardware DFD Coprocessor (Unlocked & Verified Live)
- **Direct HW DFD Job Submitter**: `0x0659C8A2(const DfdHwJob *job)` — pure 30-instruction non-blocking leaf function; increments 7-slot ring, sets pending flag `3`, copies 48-byte job descriptor.
  - Helper functions: `0x0659C92E(*(u32*)0x08B30D20)` (`lut_tag`), `0x06626002(|pos_b - pos_a|)` (`dof_delta`), `0x0659C922(slot, lag)` (`(slot - lag) & 7`, where `slot = *(u32*)(0x090C5D30 + 0x5CC)`).
  - Verified live: submitting `mode=9` (`num_bins=16`, `dir_flag=1`) actively populated all 7 hardware DSP output slots (`0x08C7A6E8`, stride `0xAD5 * 4`) at 30 Hz with real 48×36 depth maps (`+0xDE4` bins `0..15`, `31` = textureless/invalid).
- **DSP Parser & Mode Table**: `0x06622C02(uint32_t mode, uint32_t dsp_buf)` checks `*(u32*)(0x08C8D634 + dfd_idx * 4) == mode` (`dfd_idx = *(u8*)0x08AA04B0`, 0..6) and atomically clears the slot to `0`. Stock firmware uses modes `1, 3, 4, 5, 6, 7, 8, 9` (`mode=7` M2 wobble, `mode=9` continuous).
- **Exact Zone Validity Sentinel (`0x066230E2`)**: Invalid zones write `+0x214=0x0000`, **`+0x216=0xFFFF`**, **`+0x21C=0xFFFF`**, and `+0x220 = current enc_pos`. Valid zones have `+0x214 <= 0x3C00` (including bin 0 `0x0000`), `+0x216 <= 0x3C00`, `+0x21C != 0xFFFF`.
