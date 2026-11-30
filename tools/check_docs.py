#!/usr/bin/env python3
"""Documentation integrity & anti-drift gate (also invoked by tools/doctor.py).

Verifies:
  1. Every relative Markdown link in active documentation resolves to an existing file.
  2. Every doc in docs/*.md is linked from README.md (no orphan guides).
  3. Key operational facts stay synchronized with the codebase:
     - Active build/docs do not advertise stale "11-Scenario" / "11 场景" counts
       when verify_qemu.py executes 14 scenarios.
     - Tool/header comments do not instruct deploying stale "S5_DEVKIT.BIN"
       (which violates FAT32 8.3 and fails with 0xA402 on <= 32 GB SDHC cards).

Usage:
    python3 tools/check_docs.py
"""

from __future__ import annotations

import glob
import os
import re
import sys
from pathlib import Path

DEVKIT_ROOT = Path(__file__).resolve().parent.parent

SCOPE_GLOBS = (
    "README.md",
    "AGENTS.md",
    "CONTRIBUTING.md",
    "FIRMWARE_FEATURES.md",
    "docs/*.md",
    "qemu/*.md",
    "safe-updater/*.md",
    "safe-updater/docs/*.md",
)

LINK_RE = re.compile(r"\[[^\]]*\]\(([^)\s]+)")
TEST_CASE_RE = re.compile(r"^\s*Test\s+(\d+)\s*:", re.M)


def active_docs() -> list[Path]:
    seen: set[Path] = set()
    for pat in SCOPE_GLOBS:
        for hit in glob.glob(str(DEVKIT_ROOT / pat)):
            p = Path(hit)
            if p.is_file():
                seen.add(p)
    return sorted(seen)


def check_links(docs: list[Path]) -> tuple[int, list[str]]:
    total = 0
    broken: list[str] = []
    for doc in docs:
        text = doc.read_text(encoding="utf-8", errors="replace")
        text = re.sub(r"```.*?```", "", text, flags=re.S)
        for m in LINK_RE.finditer(text):
            tgt = m.group(1).split("#", 1)[0]
            if not tgt or tgt.startswith(("http://", "https://", "mailto:", "file://")):
                continue
            total += 1
            resolved = (doc.parent / tgt).resolve()
            if not resolved.exists():
                rel = doc.relative_to(DEVKIT_ROOT)
                broken.append(f"{rel} -> {tgt}")
    return total, broken


def check_orphans() -> list[str]:
    readme = DEVKIT_ROOT / "README.md"
    if not readme.is_file():
        return ["README.md missing"]
    readme_txt = readme.read_text(encoding="utf-8", errors="replace")
    orphans: list[str] = []
    docs_dir = DEVKIT_ROOT / "docs"
    if docs_dir.is_dir():
        for doc in sorted(docs_dir.glob("*.md")):
            if doc.name not in readme_txt:
                orphans.append(str(doc.relative_to(DEVKIT_ROOT)))
    return orphans


def check_facts() -> list[str]:
    problems: list[str] = []
    docs = active_docs()

    # 1. Verify QEMU scenario count consistency against tools/verify_qemu.py
    vq_path = DEVKIT_ROOT / "tools" / "verify_qemu.py"
    if vq_path.is_file():
        vq_txt = vq_path.read_text(encoding="utf-8", errors="replace")
        nums = [int(n) for n in TEST_CASE_RE.findall(vq_txt[:3000])]
        expected_scenarios = max(nums) if nums else 14
        if expected_scenarios >= 14:
            stale_targets = list(docs) + [DEVKIT_ROOT / "tools" / "build_devkit.py"]
            for p in stale_targets:
                if not p.is_file():
                    continue
                txt = p.read_text(encoding="utf-8", errors="replace")
                if re.search(r"11[-\s]*Scenario|11\s*场景|11\s*组", txt, re.I):
                    problems.append(
                        f"{p.relative_to(DEVKIT_ROOT)} still references stale 11-scenario count "
                        f"(verify_qemu.py runs {expected_scenarios} scenarios)"
                    )

    # 2. Anti-drift checks for retired facts across all active docs
    retired_patterns = (
        (r"5,144\s*B", "stale Safe-Updater v2.0 gate size 5,144 B (current v2.1 is 5,224 B)"),
        (r"1,965,682\s*B", "stale Safe-Updater v2.0 protected size 1,965,682 B (current v2.1 is 48 regions / 1,965,678 B)"),
        (r"gen_font_pack\.py|3,755\+", "stale 2-bit TTF font pack reference (Core now uses native official FDL vector font)"),
        (r"自定义控制面板", "stale UI menu entry name '自定义控制面板' (current entry name is 'Luminol')"),
        (r"零堆分配", "stale '零堆分配' rule (Core now provides 16 MiB managed DRAM heap via api->heap_alloc/heap_free)"),
        (r"1,268\s*KiB|1,268\s*KB", "stale 1,268 KiB plugin arena total (current 3-seg arena is 1,012 KiB = 392K + 512K + 108K after 256K devlink_stage)"),
    )
    for p in docs:
        txt = p.read_text(encoding="utf-8", errors="replace")
        for pat, desc in retired_patterns:
            if re.search(pat, txt):
                problems.append(f"{p.relative_to(DEVKIT_ROOT)} contains {desc}")

    # 3. Ensure core build/sdkgen comments do not instruct stale non-8.3 S5_DEVKIT.BIN
    for rel in ("tools/build_devkit.py", "tools/sdkgen.py"):
        p = DEVKIT_ROOT / rel
        if p.is_file() and "S5_DEVKIT.BIN" in p.read_text(encoding="utf-8", errors="replace"):
            problems.append(f"{rel} still mentions stale non-8.3 filename S5_DEVKIT.BIN (should be S5_DK.BIN)")

    return problems


def run() -> tuple[str, str]:
    docs = active_docs()
    total, broken = check_links(docs)
    orphans = check_orphans()
    fact_issues = check_facts()
    issues: list[str] = []
    if broken:
        issues.append(f"{len(broken)} broken link(s): " + "; ".join(broken[:5]))
    if orphans:
        issues.append("orphan docs not in README.md: " + ", ".join(orphans))
    issues.extend(fact_issues)
    if issues:
        return "FAIL", " | ".join(issues)
    return "PASS", f"{len(docs)} docs, {total} links OK, 0 orphans, facts in sync"


def main() -> int:
    docs = active_docs()
    total, broken = check_links(docs)
    orphans = check_orphans()
    fact_issues = check_facts()
    print(f"docs scanned : {len(docs)}")
    print(f"links checked: {total}  broken: {len(broken)}")
    for b in broken:
        print(f"  [BROKEN] {b}")
    print(f"orphan docs  : {len(orphans)}")
    for o in orphans:
        print(f"  [ORPHAN] {o}")
    print(f"fact issues  : {len(fact_issues)}")
    for f in fact_issues:
        print(f"  [DRIFT ] {f}")
    if broken or orphans or fact_issues:
        print("[FAIL] Documentation integrity check failed")
        return 1
    print("[PASS] Documentation integrity check passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
