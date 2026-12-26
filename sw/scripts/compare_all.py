#!/usr/bin/env python3
"""Compare two CTS answer trees (reference implementation and cmodel).

With --report, every answer is scored by the Khronos report tool against the
rating tables of the CTS, taking the first tree as the reference pictures, or
with --official those that Khronos publishes with the CTS.
That verdict is the result: the CTS allows small differences from the
reference, so equal bytes are not required.  Byte-identical files are counted
next to it.

Without --report, the result is PASS only if all files are byte-identical."""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
import tempfile
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

CTS = Path(__file__).resolve().parent.parent / "OpenVG-CTS/1.1_CTS"
RATINGS = CTS / "report/make/bin/ratingtables"
KHRONOS_REF = CTS / "data/reference"        # official answers: pictures, and .dat files of the other tests
SURFACES = ("sRGB_NONPRE", "lRGB_NONPRE", "sRGB_PRE", "lRGB_PRE")
JOBS = min(8, os.cpu_count() or 1)


def collect_files(root: Path) -> set[str]:
    out = set()
    for dirpath, _, names in os.walk(root):
        rel = os.path.relpath(dirpath, root)
        out.update(f"{rel}/{n}" for n in names)
    return out


def group_of(rel: str) -> str:
    """Test group letter of e.g. '1/sRGB_PRE/A10101_Ans.dat'."""
    m = re.match(r"([A-Z])\d", rel.rsplit("/", 1)[-1])
    return m.group(1) if m else "?"


def same_bytes(a: Path, b: Path) -> bool:
    return a.stat().st_size == b.stat().st_size and a.read_bytes() == b.read_bytes()


# --- official scoring --------------------------------------------------------

def read_configs(info: Path) -> dict[int, list[int]]:
    rows = [[int(v) for v in line.split()] for line in info.read_text().splitlines()[1:] if line.strip()]
    return {r[0]: r for r in rows}


def link_references(ref: Path, cfg: list[int], dest: Path, official: bool) -> None:
    """Lay out the reference answers of one config as the report tool expects them."""
    key = "".join(map(str, cfg[2:7])) + str(cfg[8])
    for surface in SURFACES:
        out = dest / key / surface
        out.mkdir(parents=True)
        have = set()
        known = KHRONOS_REF / key / surface
        for name in os.listdir(known) if known.is_dir() else ():
            if not official and not name.endswith(".dat"):
                continue
            os.symlink(known / name, out / name)
            have.add(name)
        answers = ref / str(cfg[0]) / surface
        for name in os.listdir(answers) if answers.is_dir() else ():
            base, ext = name.rsplit("_Ans.", 1)
            if base[0] == "F" and cfg[7] == 0:      # mask tests of configs without a mask
                base += "_0"
            target = f"{base}_Ref.{ext}"
            if target not in have:
                os.symlink(answers / name, out / target)


def score_config(tool: Path, ref: Path, cand: Path, info: Path, cfg: list[int], work: Path,
                 official: bool) -> dict[str, tuple[bool, str]]:
    """Run the report tool on one config: {answer without extension: (passed, score text)}."""
    d = work / str(cfg[0])
    (d / "info").mkdir(parents=True)
    link_references(ref, cfg, d / "reference", official)
    os.symlink(cand, d / "answer")
    os.symlink(RATINGS, d / "ratingtables")
    os.symlink(info, d / "info/config.inf")
    r = subprocess.run([tool, "-c", str(cfg[0]), "-v", "2"], cwd=d, capture_output=True, text=True, errors="replace")
    if r.returncode:
        print(f"WARNING: the report tool ended with code {r.returncode} on config {cfg[0]}", file=sys.stderr)
    out, surface = {}, ""
    for line in r.stdout.splitlines():
        m = re.match(r"Config : #\d+, (\w+),", line)
        if m:
            surface = m.group(1)
        m = re.match(r"\s+([A-Z]\d{5}\w*) Test (passed|failed)\.\[(.*)\]", line)
        if m:
            out[f"{cfg[0]}/{surface}/{m.group(1)}"] = (m.group(2) == "passed", m.group(3))
    return out


def official_scores(args: argparse.Namespace) -> dict[str, tuple[bool, str]]:
    configs = read_configs(args.info)
    present = sorted(int(n) for n in os.listdir(args.reference) if n.isdigit() and int(n) in configs)
    scores: dict[str, tuple[bool, str]] = {}
    with tempfile.TemporaryDirectory(prefix="score_", dir=args.work) as tmp, ThreadPoolExecutor(JOBS) as ex:
        for part in ex.map(lambda c: score_config(args.report, args.reference, args.candidate, args.info,
                                                  configs[c], Path(tmp), args.official), present):
            scores.update(part)
    return scores


# --- main --------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("reference", type=Path, help="reference answer tree (RI)")
    ap.add_argument("candidate", type=Path, help="candidate answer tree (cmodel)")
    ap.add_argument("--report", type=Path, help="Khronos report tool; score with the CTS limits")
    ap.add_argument("--info", type=Path, help="config.inf written by the generator (with --report)")
    ap.add_argument("--work", type=Path, default=None, help="folder for temporary files")
    ap.add_argument("--official", action="store_true",
                    help="with --report: score against the pictures of Khronos, not those of the first tree")
    ap.add_argument("--list", type=Path, help="write the names of files with different bytes here")
    args = ap.parse_args()
    for name in ("reference", "candidate"):
        p = getattr(args, name).resolve()
        if not p.is_dir():
            print(f"ERROR: answer directory not found: {p}\nRun 'make gen' first.", file=sys.stderr)
            return 2
        setattr(args, name, p)
    if args.report:
        args.report = args.report.resolve()
        if not args.info or not args.info.is_file():
            print(f"ERROR: --report needs the generator's config.inf (--info), got {args.info}", file=sys.stderr)
            return 2
        args.info = args.info.resolve()

    ref, cand = collect_files(args.reference), collect_files(args.candidate)
    common, only_ref, only_cand = sorted(ref & cand), sorted(ref - cand), sorted(cand - ref)
    with ThreadPoolExecutor(JOBS) as ex:
        equal = list(ex.map(lambda r: same_bytes(args.reference / r, args.candidate / r), common, chunksize=256))
    differ = [r for r, e in zip(common, equal) if not e]
    scores = official_scores(args) if args.report else {}

    # An answer that the report tool did not score counts as failed.
    failed = []
    if args.report:
        for rel in common:
            ok, text = scores.get(rel.rsplit("_Ans.", 1)[0], (False, "not scored"))
            if not ok:
                failed.append((rel, text))
    else:
        failed = [(r, "different bytes") for r in differ]

    stats: dict[str, list[int]] = defaultdict(lambda: [0, 0, 0, 0, 0])
    for k, names in enumerate((common, [r for r, _ in failed], differ, only_ref, only_cand)):
        for rel in names:
            stats[group_of(rel)][k] += 1
    total = [sum(s[k] for s in stats.values()) for k in range(5)]

    print(f"RI files:       {len(ref)}")
    print(f"cmodel files:   {len(cand)}")
    pictures = "the pictures published by Khronos" if args.official else "the pictures of the RI"
    print(f"Pass rule:      {f'official CTS limits, against {pictures}' if args.report else 'identical bytes'}")
    print(f"\n{'Group':<6} {'Answers':>8} {'Pass':>7} {'Fail':>7} {'Same bytes':>11} {'RI-only':>8} {'CM-only':>8}")
    print("-" * 61)
    for g, s in [*sorted(stats.items()), ("TOTAL", total)]:
        if g == "TOTAL":
            print("-" * 61)
        print(f"{g:<6} {s[0]:>8} {s[0] - s[1]:>7} {s[1]:>7} {s[0] - s[2]:>11} {s[3]:>8} {s[4]:>8}")

    if args.list:
        args.list.write_text("".join(f"{r}\n" for r in differ))
        if differ and args.report:
            print(f"\nFiles with different bytes are listed in {args.list}")
    for title, rows in (("FAILED", [f"{r}  [{t}]" for r, t in failed]), ("ONLY IN RI (missing in cmodel)", only_ref),
                        ("ONLY IN CMODEL (extra)", only_cand)):
        if rows:
            print(f"\n=== {len(rows)} {title} ===")
            for r in rows:
                print(f"  {r}")

    if common and not failed and not only_ref and not only_cand:
        what = f"are within the CTS limits ({total[0] - total[2]} byte-identical)" if args.report else "are byte-identical"
        print(f"\nRESULT: PASS - all {total[0]} answers {what}.")
    else:
        print(f"\nRESULT: FAIL - {total[1]} of {total[0]} answers failed, {total[3]} RI-only, {total[4]} CM-only")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
