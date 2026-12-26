#!/usr/bin/env python3
"""ddr5.py - rows against tiles with DDR5 memory behind the AXI master of the RTL.

  ddr5.py DIR [TIGER_DIR [ramulator | tiles | tiles_ramulator]]

DIR holds perf_big, TIGER_DIR holds tiger_rtl.  Every job runs with all its buffers in rows and in tiles, on
each memory of MEMORY, on a core with 500 MHz.  The memory model is ddr5.h; the first memory is the
fixed latency of the other benchmarks, for comparison.  Results: a table for each memory, and all numbers in
DIR/ddr5.csv.

With "ramulator" three memories run with ddr5.h and with two controllers of Ramulator 2 (ramulator.cpp): one that
prefers open pages, like ddr5.h, and one that takes whatever is ready first.  The programs are perf_big_ram and
tiger_rtl_ram, the results DIR/ramulator.csv.

With "tiles" every job runs with the pictures in rows and in tiles of ten shapes, on the four DDR5-4800 memories, with
ddr5.h.  "tiles_ramulator" does it with Ramulator and has DDR4 and LPDDR5 as well.  Only the memory sees the other
shapes (VG_SIM_TILE), so this shows what they do to pages and banks; the core and its caches go on with tiles of
256 bytes and 8 rows.  Results: DIR/tiles.csv or DIR/tiles_ramulator.csv.

Exit code 0: every operation gave the same result as the C core.
"""
import csv
import math
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

PIXELS = 1920 * 128
#         number in perf.c, name
JOBS = ((0, "solid, opaque"), (1, "solid, translucent"), (3, "solid through a mask"), (4, "linear gradient"),
        (7, "image 1:1, bilinear"), (8, "image rotated 30, bilinear"), (9, "image rotated 90, bilinear"),
        (11, "image reduced 2x, bilinear"), (12, "image rotated 30, best"), (13, "image reduced 3x, best"),
        (14, "image in perspective"))
TIGER = "Khronos tiger, 1024 wide"
#         name, environment
MEMORY = (("fixed latency of 40 clocks", {}),
          ("DDR5-4800, 32 bits, addresses use all bank groups", {"VG_SIM_DDR5": "4800", "VG_SIM_DDR5_BITS": "32"}),
          ("DDR5-4800, 16 bits, addresses use all bank groups", {"VG_SIM_DDR5": "4800", "VG_SIM_DDR5_BITS": "16"}),
          ("DDR5-4800, 32 bits, one page after the other", {"VG_SIM_DDR5": "4800", "VG_SIM_DDR5_BITS": "32", "VG_SIM_DDR5_MAP": "page"}),
          ("DDR5-4800, 16 bits, one page after the other", {"VG_SIM_DDR5": "4800", "VG_SIM_DDR5_BITS": "16", "VG_SIM_DDR5_MAP": "page"}),
          ("DDR5-3200, 16 bits, addresses use all bank groups", {"VG_SIM_DDR5": "3200", "VG_SIM_DDR5_BITS": "16"}))
MODELS = (("ddr5.h", ""), ("Ramulator", "ramulator"), ("Ramulator, ready first", "ramulator_ready"))
#        bytes x rows; None: rows, the "linear" layout of the core
SHAPES = (None, "64x4", "64x16", "128x8", "256x4", "64x32", "128x16", "256x8", "128x32", "256x16", "512x8")
#         number in MEMORY or environment, short name
TILE_MEMORY = ((1, "DDR5 32 bits"), (2, "DDR5 16 bits"), (3, "DDR5 32, by page"), (4, "DDR5 16, by page"),
               ({"VG_SIM_DDR5": "3200", "VG_SIM_DDR5_BITS": "32", "VG_SIM_DDR5_MODEL": "ddr4"}, "DDR4 32 bits"),
               ({"VG_SIM_DDR5": "6400", "VG_SIM_DDR5_BITS": "16", "VG_SIM_DDR5_MODEL": "lpddr5"}, "LPDDR5 16 bits"))
DDR = re.compile(r"(\d+) bursts read, (\d+) written, open page ([\d.]+) %.*?, (\d+) activates.*data bus busy ([\d.]+) %, read latency ([\d.]+)")


def run(args):
    mem, job, tiled, d, tiger, *model = args
    env = {**os.environ, **(mem if isinstance(mem, dict) else MEMORY[mem][1])}
    if isinstance(tiled, str) or tiled is None:         # a shape of SHAPES
        env.update({"VG_SIM_TILED": "1", "VG_SIM_TILE": tiled} if tiled else {"VG_SIM_TILED": "0"})
    else:
        env["VG_SIM_TILED"] = str(tiled)
    ram = ""
    if model:
        env.setdefault("VG_SIM_DDR5_MODEL", model[0])
        ram = "_ram"
    if job is None:
        env["VG_SIM_BATCH"] = "16"                      # overlapping, in command lists
        name = env.get("VG_SIM_DDR5_MODEL", "") if isinstance(mem, dict) else f"{mem}{''.join(model)}"
        cmd = [f"./tiger_rtl{ram}", f"ddr5_{name}_{tiled}.ppm", "1024"]
    else:
        cmd = [f"./perf_big{ram}", str(job), "1"]
    r = subprocess.run(["nice"] + cmd, cwd=tiger if job is None else d, env=env, capture_output=True, text=True)
    text = r.stdout + r.stderr
    if job is None and os.path.exists(os.path.join(tiger, cmd[1])):
        os.remove(os.path.join(tiger, cmd[1]))          # the picture is the same every time
    clocks = re.search(r"operations on the RTL, (\d+) clocks", text)
    same = re.search(r"operations compared with the C core, 0 different", text)
    if r.returncode or not clocks or not same:
        return None, text
    m = DDR.search(text)
    v = [float(x) for x in m.groups()] if m else [0] * 6
    return {"clocks": int(clocks[1]), "bursts": int(v[0] + v[1]), "open": v[2], "act": int(v[3]), "bus": v[4], "lat": v[5]}, text


def compare(d, tiger):
    """Every job in rows and tiles, with each of MODELS."""
    jobs = [j for j, _ in JOBS] + [None]
    names = {**dict(JOBS), None: TIGER}
    mems = (1, 2, 4)
    work = [(m, j, t, d, tiger, k) for j in reversed(jobs) for m in mems for t in (0, 1) for _, k in MODELS]
    with ThreadPoolExecutor(int(os.environ.get("JOBS", max(1, (os.cpu_count() or 2) * 2 // 3)))) as pool:
        res = dict(zip([w[:3] + w[5:] for w in work], pool.map(run, work)))
    bad = [k for k, (v, _) in res.items() if v is None]
    for k in bad:
        print(f"FAILED: {names[k[1]]}, {MEMORY[k[0]][0]}, {'tiles' if k[2] else 'rows'}, {k[3] or 'ddr5.h'}\n{res[k][1][-1000:]}")
    if bad:
        return 1
    with open(os.path.join(d, "ramulator.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["memory", "model", "job", "layout", "clocks", "bursts", "open page %", "activates", "data bus %", "read latency"])
        for m in mems:
            for mn, k in MODELS:
                for j in jobs:
                    for t in (0, 1):
                        v = res[m, j, t, k][0]
                        w.writerow([MEMORY[m][0], mn, names[j], ("rows", "tiles")[t]] + [v[x] for x in ("clocks", "bursts", "open", "act", "bus", "lat")])
    for m in mems:
        print(f"\n{MEMORY[m][0]}\n{'':28s}" + "".join(f" | {mn:^37s}" for mn, _ in MODELS))
        print(f"{'':28s}" + f" | {'clocks/pixel':>14s} {'time':>6s} {'act.':>5s} {'open, %':>9s}" * len(MODELS))
        for j in jobs:
            print(f"{names[j]:28s}", end="")
            for _, k in MODELS:
                a, b = res[m, j, 0, k][0], res[m, j, 1, k][0]
                px = PIXELS if j is not None else 1e6
                print(f" | {a['clocks'] / px:6.2f} {b['clocks'] / px:7.2f} {100 * (b['clocks'] / a['clocks'] - 1):+5.1f}% {100 * (b['act'] / max(a['act'], 1) - 1):+4.0f}% {a['open']:4.0f} {b['open']:4.0f}", end="")
            print()
    print("\nFor each model: clocks per pixel in rows and in tiles (tiger: millions of clocks), change of the time and of the activates, open pages.")
    return 0


def tiles(d, tiger, model):
    """Every job in rows and in tiles of all SHAPES."""
    jobs = [j for j, _ in JOBS] + [None]
    names = {**dict(JOBS), None: TIGER}
    mems = [m for m in TILE_MEMORY if model or not isinstance(m[0], dict)]
    work = [(m, j, s, d, tiger, *model) for j in reversed(jobs) for m, _ in mems for s in SHAPES]
    short = {id(m) if isinstance(m, dict) else m: n for m, n in mems}
    key = lambda w: (short[id(w[0]) if isinstance(w[0], dict) else w[0]], w[1], w[2])
    with ThreadPoolExecutor(int(os.environ.get("JOBS", max(1, (os.cpu_count() or 2) * 2 // 3)))) as pool:
        res = dict(zip([key(w) for w in work], pool.map(run, work)))
    bad = [k for k, (v, _) in res.items() if v is None]
    for k in bad:
        print(f"FAILED: {names[k[1]]}, {k[0]}, {k[2] or 'rows'}\n{res[k][1][-1000:]}")
    if bad:
        return 1
    mems = [n for _, n in mems]
    with open(os.path.join(d, "tiles_ramulator.csv" if model else "tiles.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["memory", "job", "tile", "clocks", "bursts", "open page %", "activates", "data bus %", "read latency"])
        for (m, j, s), (v, _) in sorted(res.items(), key=lambda x: (mems.index(x[0][0]), jobs.index(x[0][1]), SHAPES.index(x[0][2]))):
            w.writerow([m, names[j], s or "rows"] + [v[x] for x in ("clocks", "bursts", "open", "act", "bus", "lat")])
    val = lambda m, j, s, k="clocks": res[m, j, s][0][k]
    ratio = lambda m, j, s, k="clocks": max(val(m, j, s, k), 1) / max(val(m, j, None, k), 1)
    mean = lambda x: math.exp(sum(map(math.log, x)) / len(x))
    head = f"{'':28s}" + "".join(f" {s or 'rows':>7s}" for s in SHAPES)
    for m in mems:
        print(f"\n{m}: clocks per pixel in rows, then change of the time in %\n{head}")
        for j in jobs:
            print(f"{names[j]:28s} {val(m, j, None) / (PIXELS if j is not None else 1e6):7.2f}" + "".join(f" {100 * (ratio(m, j, s) - 1):+7.1f}" for s in SHAPES[1:]))
    size = lambda s: 0 if not s else int(s.split("x")[0]) * int(s.split("x")[1])
    for what, k in (("time", "clocks"), ("activates", "act")):
        print(f"\nChange of the {what} against rows in %, mean of all jobs (worst job)\n{'tile':8s} {'bytes':>6s}" + "".join(f" {n:>18s}" for n in mems))
        for s in SHAPES[1:]:
            print(f"{s:8s} {size(s):6d}", end="")
            for m in mems:
                r = [ratio(m, j, s, k) for j in jobs]
                print(f" {100 * (mean(r) - 1):+9.1f} ({100 * (max(r) - 1):+6.1f})", end="")
            print()
    print("\nClocks per pixel, mean of all jobs but the tiger" + f"\n{'tile':15s}" + "".join(f" {n:>18s}" for n in mems))
    for s in SHAPES:
        print(f"{s or 'rows':15s}" + "".join(f" {mean([val(m, j, s) / PIXELS for j in jobs if j is not None]):18.3f}" for m in mems))
    print("\nDDR5-4800, DDR4-3200, LPDDR5-6400.  Tiger in rows: millions of clocks.  The core has tiles of 256x8.")
    return 0


def main():
    d = os.path.abspath(sys.argv[1])
    tiger = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else None
    if sys.argv[3:] in (["tiles"], ["tiles_ramulator"]):
        return tiles(d, tiger, ["ramulator"] if sys.argv[3] == "tiles_ramulator" else [])
    if sys.argv[3:] == ["ramulator"]:
        return compare(d, tiger)
    jobs = [j for j, _ in JOBS] + ([None] if tiger else [])
    names = dict(JOBS)
    names[None] = TIGER
    work = [(m, j, t, d, tiger) for j in reversed(jobs) for m in range(len(MEMORY)) for t in (0, 1)]    # the longest first
    with ThreadPoolExecutor(int(os.environ.get("JOBS", max(1, (os.cpu_count() or 2) * 2 // 3)))) as pool:
        res = dict(zip([w[:3] for w in work], pool.map(run, work)))
    bad = [k for k, (v, _) in res.items() if v is None]
    for k in bad:
        print(f"FAILED: {names[k[1]]}, {MEMORY[k[0]][0]}, {'tiles' if k[2] else 'rows'}\n{res[k][1][-1000:]}")
    if bad:
        return 1
    with open(os.path.join(d, "ddr5.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["memory", "job", "layout", "clocks", "bursts", "open page %", "activates", "data bus %", "read latency"])
        for m, (mn, _) in enumerate(MEMORY):
            for j in jobs:
                for t in (0, 1):
                    v = res[m, j, t][0]
                    w.writerow([mn, names[j], ("rows", "tiles")[t]] + [v[k] for k in ("clocks", "bursts", "open", "act", "bus", "lat")])
    for m, (mn, _) in enumerate(MEMORY):
        print(f"\n{mn}\n{'':28s} {'clocks per pixel':>18s} {'time':>7s}", end="")
        print(f" {'open page, %':>16s} {'activates':>17s} {'read latency':>14s} {'data bus, %':>12s}" if m else "")
        for j in jobs:
            a, b = res[m, j, 0][0], res[m, j, 1][0]
            px = PIXELS if j is not None else 1e6       # tiger: millions of clocks
            print(f"{names[j]:28s} {a['clocks'] / px:8.2f} {b['clocks'] / px:9.2f} {100 * (b['clocks'] / a['clocks'] - 1):+6.1f}%", end="")
            print(f" {a['open']:8.1f} {b['open']:7.1f} {a['act']:9d} {b['act']:7d} {a['lat']:7.0f} {b['lat']:6.0f} {a['bus']:6.0f} {b['bus']:5.0f}" if m else "")
    print("\nIn every pair: rows, then tiles.  Tiger: millions of clocks.  Read latency in clocks of the core.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
