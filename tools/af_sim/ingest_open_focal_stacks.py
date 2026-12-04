#!/usr/bin/env python3
"""
ingest_open_focal_stacks.py — Open Real Camera Focal-Stack Ingestion + DC-S5 Venus ISP Calibration

Streams real in-the-wild 49-slice camera focal stacks from HuggingFace
`blaze-leo/Learning-to-Autofocus` (Google CVPR 2020 "Learning to Autofocus" Test.zip)
using HTTP Range requests (fetching ONLY `scaled_images/` ~307 MB, skipping 3 GB raw PD),
applies the calibrated DC-S5 Venus Engine AF hardware filter (fit on 97 real DC-S5 frames
in `real_pulls_02/dataset.npz`, p90 corr HF=0.945 / LF=0.972), normalizes each stack's
real optical focus axis into DoF units for cross-lens optical retargeting, and writes a
compact C-readable binary volume:

  /work/output/af_sim/open_datasets/real_focal_stacks_v2.bin

Binary format (little-endian):
  Header (32 bytes):
    char     magic[8]    = "AFSTK002"
    uint32_t version     = 2
    uint32_t num_stacks
    uint32_t num_slices  = 49
    uint32_t num_zones   = 6
    uint32_t reserved[2]
  Per-stack record (128 + 49*6*2*2 = 1304 bytes):
    char     name[48]
    char     env_group[24]
    uint8_t  split       (0 = DEV, 1 = OOD)
    uint8_t  scene_type  (0 = indoor_dim, 1 = indoor_std, 2 = textured_high)
    uint8_t  pad[2]
    float    peak_slice       (0..48 continuous peak index)
    float    dof_slices       (measured 1-DoF width in slice units)
    float    peak_hf
    float    peak_lf
    float    min_hf
    float    contrast_ratio   (peak_hf / max(min_hf, 1))
    float    sa_asymmetry     (measured front/back optical asymmetry)
    float    reserved_f[6]
    uint16_t hf[49][6]        (calibrated DC-S5 Venus 0x08B26450+0x22 units)
    uint16_t lf[49][6]        (calibrated DC-S5 Venus 0x08B26450+0xB6 units)
"""
from __future__ import annotations

import concurrent.futures
import io
import json
import math
import pathlib
import struct
import sys
import time
import urllib.request
import zipfile
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image

HF_URL = "https://huggingface.co/datasets/blaze-leo/Learning-to-Autofocus/resolve/main/Test.zip"
OUT_DIR = pathlib.Path("/work/output/af_sim/open_datasets")
CACHE_DIR = OUT_DIR / "learnaf_test_scaled"
OUT_BIN = OUT_DIR / "real_focal_stacks_v2.bin"
OUT_META = OUT_DIR / "real_focal_stacks_v2_meta.json"

# DC-S5 Venus Engine AF hardware filter parameters calibrated on real_pulls_02/dataset.npz
# (97 real DC-S5 406x270 Y-plane frames paired with 0x08B26450 49-zone HF/LF):
#   HF: |2*Y[x] - Y[x-1] - Y[x+1]| with coring=8.0, gain=735.9 (p90 r=0.945)
#   LF: |2*Y[x] - Y[x-3] - Y[x+3]| with coring=8.0, gain=176.8 (p90 r=0.972)
VENUS_CORING = 8.0
VENUS_HF_GAIN = 735.9
VENUS_LF_GAIN = 176.8

NUM_SLICES = 49
NUM_ZONES = 6


class HttpRangeFile(io.RawIOBase):
    def __init__(self, url: str):
        for attempt in range(5):
            try:
                req = urllib.request.Request(url, method="HEAD", headers={"User-Agent": "Luminol-AFSim/2.0"})
                with urllib.request.urlopen(req, timeout=20) as r:
                    self.final_url = r.geturl()
                    self.size = int(r.headers["Content-Length"])
                break
            except Exception:
                if attempt == 4:
                    raise
                time.sleep(1.5)
        self.pos = 0

    def seekable(self) -> bool:
        return True

    def readable(self) -> bool:
        return True

    def tell(self) -> int:
        return self.pos

    def seek(self, offset: int, whence: int = io.SEEK_SET) -> int:
        if whence == io.SEEK_SET:
            self.pos = offset
        elif whence == io.SEEK_CUR:
            self.pos += offset
        elif whence == io.SEEK_END:
            self.pos = self.size + offset
        return self.pos

    def read(self, n: int = -1) -> bytes:
        if n == 0 or self.pos >= self.size:
            return b""
        end = self.size - 1 if n < 0 else min(self.size - 1, self.pos + n - 1)
        data = fetch_range(self.final_url, self.pos, end)
        self.pos += len(data)
        return data


def fetch_range(url: str, start: int, end: int) -> bytes:
    for attempt in range(5):
        try:
            req = urllib.request.Request(
                url,
                headers={"User-Agent": "Luminol-AFSim/2.0", "Range": f"bytes={start}-{end}"},
            )
            with urllib.request.urlopen(req, timeout=30) as r:
                return r.read()
        except Exception:
            if attempt == 4:
                raise
            time.sleep(1.0 + attempt * 0.5)
    raise RuntimeError("unreachable")


def venus_hf_lf_3x2(y_406x270: np.ndarray, roi_box: Tuple[float, float, float, float]) -> Tuple[np.ndarray, np.ndarray]:
    """Compute calibrated DC-S5 Venus Engine HF & LF across a 3x2 ROI (6 sub-windows)."""
    H, W = y_406x270.shape
    x0 = max(4, int(round(roi_box[0] * W)))
    y0 = max(4, int(round(roi_box[1] * H)))
    x1 = min(W - 4, int(round(roi_box[2] * W)))
    y1 = min(H - 4, int(round(roi_box[3] * H)))

    # Venus horizontal 2nd-derivative bandpass + coring
    patch = y_406x270[y0:y1, x0 - 3 : x1 + 3]
    lap1 = np.abs(2.0 * patch[:, 3:-3] - patch[:, 2:-4] - patch[:, 4:-2])
    lap3 = np.abs(2.0 * patch[:, 3:-3] - patch[:, 0:-6] - patch[:, 6:])

    hf_m = np.maximum(lap1 - VENUS_CORING, 0.0) * VENUS_HF_GAIN
    lf_m = np.maximum(lap3 - VENUS_CORING, 0.0) * VENUS_LF_GAIN

    ph, pw = hf_m.shape
    z_hf = np.zeros(6, dtype=np.float32)
    z_lf = np.zeros(6, dtype=np.float32)
    for r in range(2):
        ry0 = (r * ph) // 2
        ry1 = ((r + 1) * ph) // 2
        for c in range(3):
            cx0 = (c * pw) // 3
            cx1 = ((c + 1) * pw) // 3
            z = r * 3 + c
            z_hf[z] = float(hf_m[ry0:ry1, cx0:cx1].mean())
            z_lf[z] = float(lf_m[ry0:ry1, cx0:cx1].mean())
    return z_hf, z_lf


def download_scene_jpegs(final_url: str, scene: str, entries: List[Tuple[int, zipfile.ZipInfo]]) -> Dict[int, bytes]:
    """Download all 49 slice JPEGs for one scene in a single coalesced HTTP Range request (or from cache)."""
    scene_cache = CACHE_DIR / scene
    scene_cache.mkdir(parents=True, exist_ok=True)

    result: Dict[int, bytes] = {}
    missing: List[Tuple[int, zipfile.ZipInfo]] = []
    for sl, info in entries:
        p = scene_cache / f"{sl}.jpg"
        if p.exists() and p.stat().st_size == info.file_size:
            result[sl] = p.read_bytes()
        else:
            missing.append((sl, info))

    if not missing:
        return result

    # Sort by file offset in ZIP and coalesce nearby entries into minimal HTTP Range fetches!
    missing.sort(key=lambda x: x[1].header_offset)
    groups: List[List[Tuple[int, zipfile.ZipInfo]]] = []
    for item in missing:
        if not groups:
            groups.append([item])
        else:
            prev_info = groups[-1][-1][1]
            prev_end = prev_info.header_offset + 64 + len(prev_info.filename) + prev_info.compress_size
            if item[1].header_offset - prev_end < 512 * 1024:
                groups[-1].append(item)
            else:
                groups.append([item])

    for grp in groups:
        start_off = grp[0][1].header_offset
        last_info = grp[-1][1]
        end_off = last_info.header_offset + 128 + len(last_info.filename) + last_info.compress_size
        blob = fetch_range(final_url, start_off, end_off)
        for sl, info in grp:
            rel = info.header_offset - start_off
            # Parse local file header: signature(4) + 22 bytes + fn_len(2) + ex_len(2)
            fn_len, ex_len = struct.unpack_from("<HH", blob, rel + 26)
            data_off = rel + 30 + fn_len + ex_len
            comp = blob[data_off : data_off + info.compress_size]
            if info.compress_type == zipfile.ZIP_STORED:
                raw = comp
            elif info.compress_type == zipfile.ZIP_DEFLATED:
                import zlib
                raw = zlib.decompress(comp, -15)
            else:
                raise RuntimeError(f"Unsupported zip method {info.compress_type}")
            (scene_cache / f"{sl}.jpg").write_bytes(raw)
            result[sl] = raw
    return result


def analyze_and_pack_stack(name: str, env_group: str, split: int,
                           hf_arr: np.ndarray, lf_arr: np.ndarray) -> dict | None:
    """Calibrate real optical focus peak, 1-DoF slice width, and front/back SA asymmetry."""
    # Mean across the 6 zones for peak finding
    hf_mean = hf_arr.mean(axis=1)
    lf_mean = lf_arr.mean(axis=1)
    c_mean = hf_mean + 0.35 * lf_mean

    pk_i = int(np.argmax(hf_mean))
    pk_hf = float(hf_mean[pk_i])
    pk_lf = float(lf_mean[pk_i])
    min_hf = float(np.percentile(hf_mean, 10))

    # Reject flat blank wall crops with no optical signal or boundary-clipped peaks
    if pk_hf < 40.0 or pk_i < 2 or pk_i > NUM_SLICES - 3:
        return None
    contrast_ratio = pk_hf / max(min_hf, 8.0)
    if contrast_ratio < 1.35:
        return None

    # Sub-slice parabolic refinement of true optical peak
    y0, y1, y2 = float(hf_mean[pk_i - 1]), float(hf_mean[pk_i]), float(hf_mean[pk_i + 1])
    denom = y0 - 2.0 * y1 + y2
    frac = 0.5 * (y0 - y2) / denom if abs(denom) > 1e-6 else 0.0
    frac = max(-0.5, min(0.5, frac))
    peak_slice = float(pk_i) + frac

    # Measure empirical half-maximum width on left (near/far side A) & right (side B)
    # 1 DoF on real Lorentzian MTF corresponds to ~62% of peak HF above baseline
    thr = min_hf + 0.55 * (pk_hf - min_hf)
    left_w = 0.0
    for k in range(pk_i, 0, -1):
        if hf_mean[k - 1] <= thr:
            t = (hf_mean[k] - thr) / max(hf_mean[k] - hf_mean[k - 1], 1e-6)
            left_w = (pk_i - k) + max(0.0, min(1.0, t))
            break
    if left_w <= 0.1:
        left_w = float(pk_i) * 0.5

    right_w = 0.0
    for k in range(pk_i, NUM_SLICES - 1):
        if hf_mean[k + 1] <= thr:
            t = (hf_mean[k] - thr) / max(hf_mean[k] - hf_mean[k + 1], 1e-6)
            right_w = (k - pk_i) + max(0.0, min(1.0, t))
            break
    if right_w <= 0.1:
        right_w = float(NUM_SLICES - 1 - pk_i) * 0.5

    dof_slices = max(0.75, min(12.0, 0.5 * (left_w + right_w)))
    sa_asym = max(-0.40, min(0.40, (right_w - left_w) / max(left_w + right_w, 0.5)))

    if pk_hf < 320.0:
        scene_type = 0  # indoor_dim (like our v6/v8 indoor desk failure!)
    elif pk_hf < 1400.0:
        scene_type = 1  # indoor_std
    else:
        scene_type = 2  # textured_high

    return {
        "name": name,
        "env_group": env_group,
        "split": split,
        "scene_type": scene_type,
        "peak_slice": peak_slice,
        "dof_slices": dof_slices,
        "peak_hf": pk_hf,
        "peak_lf": pk_lf,
        "min_hf": min_hf,
        "contrast_ratio": contrast_ratio,
        "sa_asymmetry": sa_asym,
        "hf": np.clip(np.rint(hf_arr), 0, 65535).astype(np.uint16),
        "lf": np.clip(np.rint(lf_arr), 0, 65535).astype(np.uint16),
    }


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    CACHE_DIR.mkdir(parents=True, exist_ok=True)

    t0 = time.perf_counter()
    print(f"[1/4] Indexing {HF_URL} via HTTP Range...")
    rf = HttpRangeFile(HF_URL)
    zf = zipfile.ZipFile(rf)

    scene_entries: Dict[str, List[Tuple[int, zipfile.ZipInfo]]] = {}
    for info in zf.infolist():
        if not info.filename.startswith("Test/scaled_images/") or not info.filename.endswith(".jpg"):
            continue
        parts = info.filename.split("/")
        if len(parts) != 4:
            continue
        scene = parts[2]
        sl = int(parts[3].replace(".jpg", ""))
        if 0 <= sl < NUM_SLICES:
            scene_entries.setdefault(scene, []).append((sl, info))

    valid_scenes = sorted(s for s, ents in scene_entries.items() if len(ents) == NUM_SLICES)
    env_groups = sorted(set(s.split("_")[0] for s in valid_scenes))
    print(f"Found {len(valid_scenes)} complete 49-slice real focal stacks across {len(env_groups)} environments: {env_groups}")

    # Strict environment-level DEV / BLIND OOD split (~70% / ~30%, ZERO environment leakage!)
    ood_envs = set()
    # Deterministically put ~30% of distinct physical environments into Blind OOD
    for i, eg in enumerate(env_groups):
        if (i % 3) == 2:
            ood_envs.add(eg)
    dev_envs = [e for e in env_groups if e not in ood_envs]
    print(f"DEV environments ({len(dev_envs)}): {dev_envs}")
    print(f"OOD environments ({len(ood_envs)}): {sorted(ood_envs)}")

    print(f"[2/4] Downloading & processing {len(valid_scenes)} scenes (parallel HTTP Range -> cached)...")
    # 3 distinct ROI patches per scene -> up to 141 real optical focal stacks!
    ROIS = [
        ("ctr", (0.28, 0.25, 0.72, 0.75)),
        ("top", (0.25, 0.08, 0.75, 0.50)),
        ("sid", (0.50, 0.25, 0.92, 0.75)),
    ]

    def process_one(scene: str) -> List[dict]:
        jpegs = download_scene_jpegs(rf.final_url, scene, scene_entries[scene])
        env_g = scene.split("_")[0]
        split = 1 if env_g in ood_envs else 0

        hf_rois = [np.zeros((NUM_SLICES, NUM_ZONES), dtype=np.float32) for _ in ROIS]
        lf_rois = [np.zeros((NUM_SLICES, NUM_ZONES), dtype=np.float32) for _ in ROIS]

        for sl in range(NUM_SLICES):
            im = Image.open(io.BytesIO(jpegs[sl])).convert("L")
            if im.size != (406, 270):
                im = im.resize((406, 270), Image.BILINEAR)
            y = np.asarray(im, dtype=np.float32)
            for ri, (_, box) in enumerate(ROIS):
                zh, zl = venus_hf_lf_3x2(y, box)
                hf_rois[ri][sl] = zh
                lf_rois[ri][sl] = zl

        out = []
        for ri, (tag, _) in enumerate(ROIS):
            st = analyze_and_pack_stack(f"laf_{scene}_{tag}", env_g, split, hf_rois[ri], lf_rois[ri])
            if st is not None:
                out.append(st)
        return out

    all_stacks: List[dict] = []
    done = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as ex:
        futs = {ex.submit(process_one, sc): sc for sc in valid_scenes}
        for fut in concurrent.futures.as_completed(futs):
            sc = futs[fut]
            res = fut.result()
            all_stacks.extend(res)
            done += 1
            if done % 10 == 0 or done == len(valid_scenes):
                print(f"  [{done}/{len(valid_scenes)}] stacks collected: {len(all_stacks)} ({time.perf_counter()-t0:.1f}s)")

    all_stacks.sort(key=lambda s: s["name"])

    # Also add real DC-S5 hardware focus-sweep calibration stack from real_pulls_02!
    s5_npz = pathlib.Path("/work/output/af_sim/depth_ds/real_pulls_02/dataset.npz")
    s5_meta = pathlib.Path("/work/output/af_sim/depth_ds/real_pulls_02/meta.json")
    if s5_npz.exists() and s5_meta.exists():
        d5 = np.load(s5_npz)
        m5 = json.loads(s5_meta.read_text())
        pos5 = np.array([fr["cur_pos"] for fr in m5["frames"]], dtype=np.float32)
        zh5 = d5["z_hf"][:, :6].astype(np.float32)
        zl5 = d5["z_lf"][:, :6].astype(np.float32)
        order = np.argsort(pos5)
        p_grid = np.linspace(pos5[order[0]], pos5[order[-1]], NUM_SLICES)
        hf5_49 = np.zeros((NUM_SLICES, 6), dtype=np.float32)
        lf5_49 = np.zeros((NUM_SLICES, 6), dtype=np.float32)
        for z in range(6):
            hf5_49[:, z] = np.interp(p_grid, pos5[order], zh5[order, z])
            lf5_49[:, z] = np.interp(p_grid, pos5[order], zl5[order, z])
        st5 = analyze_and_pack_stack("reals5_50f18_pull02", "reals5", 0, hf5_49, lf5_49)
        if st5 is not None:
            all_stacks.append(st5)
            print("  + Added real DC-S5 hardware calibration stack: reals5_50f18_pull02")

    # Write compact binary volume for C11 AF-Sim v2 & Python QEMU-FIL
    print(f"[3/4] Writing {len(all_stacks)} calibrated real focal stacks to {OUT_BIN}...")
    with open(OUT_BIN, "wb") as f:
        f.write(struct.pack("<8sIIIIII", b"AFSTK002", 2, len(all_stacks), NUM_SLICES, NUM_ZONES, 0, 0))
        for st in all_stacks:
            nm = st["name"].encode("ascii")[:47].ljust(48, b"\x00")
            eg = st["env_group"].encode("ascii")[:23].ljust(24, b"\x00")
            f.write(struct.pack(
                "<48s24sBBBBfffffff6f",
                nm, eg, st["split"], st["scene_type"], 0, 0,
                st["peak_slice"], st["dof_slices"], st["peak_hf"], st["peak_lf"],
                st["min_hf"], st["contrast_ratio"], st["sa_asymmetry"],
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            ))
            f.write(st["hf"].astype("<u2").tobytes())
            f.write(st["lf"].astype("<u2").tobytes())

    # Write readable metadata summary
    n_dev = sum(1 for s in all_stacks if s["split"] == 0)
    n_ood = sum(1 for s in all_stacks if s["split"] == 1)
    by_type = [sum(1 for s in all_stacks if s["scene_type"] == t) for t in range(3)]
    ratios = [s["contrast_ratio"] for s in all_stacks]
    pkhfs = [s["peak_hf"] for s in all_stacks]
    dofs = [s["dof_slices"] for s in all_stacks]
    meta_out = {
        "source": "blaze-leo/Learning-to-Autofocus (Test/scaled_images) + reals5_50f18_pull02",
        "venus_calibration": {"coring": VENUS_CORING, "hf_gain": VENUS_HF_GAIN, "lf_gain": VENUS_LF_GAIN},
        "total_stacks": len(all_stacks),
        "dev_stacks": n_dev,
        "ood_stacks": n_ood,
        "by_scene_type": {"indoor_dim": by_type[0], "indoor_std": by_type[1], "textured_high": by_type[2]},
        "peak_hf_p10_p50_p90": [float(np.percentile(pkhfs, p)) for p in (10, 50, 90)],
        "contrast_ratio_p10_p50_p90": [float(np.percentile(ratios, p)) for p in (10, 50, 90)],
        "dof_slices_p10_p50_p90": [float(np.percentile(dofs, p)) for p in (10, 50, 90)],
        "stacks": [{k: v for k, v in s.items() if k not in ("hf", "lf")} for s in all_stacks],
    }
    OUT_META.write_text(json.dumps(meta_out, indent=2, default=float), encoding="utf-8")
    print(f"[4/4] DONE in {time.perf_counter()-t0:.1f}s!")
    print(f"  Total={len(all_stacks)} (DEV={n_dev}, BLIND OOD={n_ood})")
    print(f"  Scene types: dim={by_type[0]}, std={by_type[1]}, high={by_type[2]}")
    print(f"  Peak HF p10/p50/p90: {meta_out['peak_hf_p10_p50_p90']}")
    print(f"  Peak/Blur ratio p10/p50/p90: {meta_out['contrast_ratio_p10_p50_p90']}")
    print(f"  Binary size: {OUT_BIN.stat().st_size / 1024:.1f} KB")


if __name__ == "__main__":
    main()
