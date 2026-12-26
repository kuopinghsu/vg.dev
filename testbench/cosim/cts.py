#!/usr/bin/env python3
"""cts.py - run CTS tests on the C model and on the RTL and compare the answer files.

Both must produce exactly the same files: every byte counts, no CTS limits are applied.
The answers of the RTL come from the RTL alone (the check against the C core inside
vg_sim.cpp is off, so nothing can be repaired on the way).

  cts.py DIR [-t TESTS] [-c CONFIGS] [-j JOBS] [-b BATCH]

DIR holds the programs gen_cmodel and gen_rtl.  Results go to DIR/cts_run1, or to cts_run2,
... while another run is using the first one:
  cmodel/answer, rtl/answer   answer files: CONFIG/COLOUR FORMAT/TEST...
  differences.txt             files that differ
Every run works with its own copy of the programs, so they can be rebuilt meanwhile.

A terminal shows a progress line that is updated every second; a log file gets one line
per minute.  The remaining time comes from the times of earlier runs (DIR/cts_times.json)
and of the tests finished so far.  Ctrl-C stops the run.
TESTS:   IDs or beginnings of IDs, e.g. "A10101" or "A1 G2"; default all
BATCH:   operations overlap: the RTL gets them in command lists of up to BATCH.  The program must see
         its picture before the list is full, so it works with the C core's; the simulator compares
         the RTL's memory with it after every list, and any difference makes the program fail.
The variable VG_SIM_TILED (make: TILED=1) gives the RTL its buffers in the tiled layout, see vg_sim.cpp.
CONFIGS: config IDs, e.g. "1 6"; default all that support pbuffers of the CTS

Exit code 0: all files identical.  1: differences, missing files or a program failed.
"""
import argparse
import collections
import fcntl
import filecmp
import json
import os
import re
import shutil
import subprocess
import sys
import time
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait

MODELS = ("cmodel", "rtl")
CHUNK = 2                               # tests per process


def words(s):
    return [w for w in re.split(r"[\s,]+", s) if w and w != "all"]


def generator(model, work, args, **env):
    os.makedirs(os.path.join(work, "info"), exist_ok=True)
    link = os.path.join(work, "answer")
    if not os.path.lexists(link):                               # a real folder keeps its answers to itself
        os.symlink(os.path.join(OUT, model, "answer"), link)
    with open(os.path.join(work, "log"), "w") as log:
        return subprocess.run(["nice", os.path.join(OUT, "gen_" + model)] + args, cwd=work, stdout=log,
                              stderr=subprocess.STDOUT, env={**os.environ, **env}).returncode


def answers(model, config, tests):
    """relative name -> path, for the answer files of these tests"""
    root = os.path.join(OUT, model, "answer", str(config))
    r = {}
    for d, _, files in os.walk(root):
        for f in files:
            if f[:6] in tests:
                p = os.path.join(d, f)
                r[os.path.relpath(p, os.path.join(OUT, model, "answer"))] = p
    return r


def job(config, k, tests):
    """Runs a few tests of one config on both models."""
    started[config, k] = time.time()
    r = {"config": config, "tests": tests, "bad": [], "failed": [], "files": 0, "ops": 0, "clocks": 0}
    found = {}
    for m in MODELS:
        for p in answers(m, config, set(tests)).values():       # never compare files of an earlier run
            os.remove(p)
        work = os.path.join(OUT, m, "work", f"{config}_{k}")
        os.makedirs(work, exist_ok=True)
        with open(os.path.join(work, "list.txt"), "w") as f:
            f.write("\n".join(tests) + "\n")
        code = generator(m, work, ["-c", str(config), "-f", "list.txt"], VG_SIM_CHECK="0", VG_SIM_BATCH=str(opt.batch))
        log = open(os.path.join(work, "log"), errors="replace").read()
        if code:
            r["failed"].append(f"config {config}: {m} ended with code {code}, see {work}/log")
        s = re.search(r"vg_sim: (\d+) operations on the RTL, (\d+) clocks", log)
        if m == "rtl":
            if s:
                r["ops"], r["clocks"] = int(s.group(1)), int(s.group(2))
            else:
                r["failed"].append(f"config {config}: no report from the simulator, see {work}/log")
        found[m] = answers(m, config, set(tests))
    a, b = found["cmodel"], found["rtl"]
    r["files"] = len(a)
    for n in sorted(set(a) | set(b)):
        if n not in b:
            r["bad"].append((n, "missing from the RTL"))
        elif n not in a:
            r["bad"].append((n, "missing from the C model"))
        elif not filecmp.cmp(a[n], b[n], shallow=False):
            x, y = open(a[n], "rb").read(), open(b[n], "rb").read()
            r["bad"].append((n, f"{sum(p != q for p, q in zip(x, y)) + abs(len(x) - len(y))} of {len(x)} bytes differ"))
    return r


def explain(config, test):
    """Repeats a test with the check after every draw and returns what it reports."""
    work = os.path.join(OUT, "rtl", "work", f"why_{config}_{test}")
    os.makedirs(os.path.join(work, "answer"), exist_ok=True)    # not into the results
    generator("rtl", work, ["-c", str(config), "-1", test], VG_SIM_CHECK="1", VG_SIM_MAXDIFF="1")
    return [l.rstrip() for l in open(os.path.join(work, "log"), errors="replace") if l.startswith(("vg_sim:", "  row", "  cov", "  error"))]


def clock(t):
    t = int(t)
    return f"{t // 3600}:{t // 60 % 60:02d}:{t % 60:02d}" if t >= 3600 else f"{t // 60}:{t % 60:02d}"


class Progress:
    """Progress line, estimate of the remaining time."""

    def __init__(self, jobs, n, path):
        self.jobs, self.n, self.path = {(c, k): (f"{c} {' '.join(t)}", " ".join(t), len(t)) for c, k, t in jobs}, n, path
        self.t0 = self.last = time.time()
        self.took, self.tty = {}, sys.stdout.isatty()
        self.total = sum(j[2] for j in self.jobs.values())
        try:
            self.old = json.load(open(path))
        except (OSError, ValueError):
            self.old = {}

    def left(self):
        """Seconds: the work that is left, spread over all processes.  None: no basis yet."""
        old = collections.defaultdict(list)                     # earlier runs: the same tests in any config
        for key, t in self.old.items():
            old[key.split(" ", 1)[1]].append(t)

        def before(j):
            key, tests, _ = self.jobs[j]
            return self.old[key] if key in self.old else sum(old[tests]) / len(old[tests]) if tests in old else None

        done = [(t, before(j)) for j, t in self.took.items()]
        speed = sum(t for t, b in done if b) / max(sum(b for _, b in done if b), 1e-3)
        same = collections.defaultdict(list)                    # this run: the same tests in other configs
        for j, t in self.took.items():
            same[self.jobs[j][1]].append(t)
        now, work, longest, unknown = time.time(), 0, 0, 0
        for j in self.jobs:
            if j in self.took:
                continue
            tests, b = self.jobs[j][1], before(j)
            if tests in same:
                t = sum(same[tests]) / len(same[tests])
            elif b is not None:
                t = b * (speed or 1)
            else:
                t, unknown = sum(self.took.values()) / max(len(self.took), 1), unknown + 1
            if j in started:
                t = max(t - (now - started[j]), 0)
                longest = max(longest, t)
            work += t
        # short tests finish first, so a mean of them says little about the others
        if unknown > (len(self.jobs) - len(self.took)) / 4 and len(self.took) < len(self.jobs) / 2:
            return None
        return max(work / self.n, longest)

    def line(self, differ):
        done = sum(self.jobs[j][2] for j in self.took)
        now = sorted({c for c, k in list(started) if (c, k) not in self.took})
        left = self.left()
        bar = "#" * (24 * done // self.total)
        return (f"[{bar:.<24}] {100 * done // self.total:3d} %  {done}/{self.total} tests  {clock(time.time() - self.t0)} elapsed"
                + ("" if left is None or done == self.total else f", about {clock(left)} left" if left >= 2 else ", last tests running")
                + (f"  config {' '.join(map(str, now[:4]))}" if now else "") + f"  {differ} files differ")

    def draw(self, differ):
        if self.tty:
            print("\r" + self.line(differ)[:shutil.get_terminal_size().columns - 1] + "\x1b[K", end="", flush=True)
        elif time.time() - self.last >= 60:
            self.last = time.time()
            print(self.line(differ), flush=True)

    def say(self, text):
        print(("\r\x1b[K" if self.tty else "") + text, flush=True)

    def save(self):
        self.old.update({self.jobs[j][0]: round(t, 2) for j, t in self.took.items()})
        with open(self.path + ".new", "w") as f:
            json.dump(self.old, f)
        os.replace(self.path + ".new", self.path)


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("dir")
ap.add_argument("-t", "--tests", default="")
ap.add_argument("-c", "--configs", default="")
ap.add_argument("-j", "--jobs", type=int, default=0)
ap.add_argument("-b", "--batch", type=int, default=0)
opt = ap.parse_args()
DIR = os.path.abspath(opt.dir)
for i in range(1, 100):                 # the first folder that no other run is using
    OUT = os.path.join(DIR, f"cts_run{i}")
    os.makedirs(OUT, exist_ok=True)
    lock = open(os.path.join(OUT, "lock"), "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        break
    except OSError:
        lock.close()
for m in MODELS:
    shutil.copy2(os.path.join(DIR, "gen_" + m), os.path.join(OUT, "gen_" + m))
started = {}                            # (config, k) -> time
for m in MODELS:
    os.makedirs(os.path.join(OUT, m, "answer"), exist_ok=True)

# the program itself knows the tests and the configs
work = os.path.join(OUT, "list")
os.makedirs(work, exist_ok=True)
generator("cmodel", work, ["-g", "tests.txt"])
every = [l.strip() for l in open(os.path.join(work, "tests.txt")) if l.strip() and not l.startswith("#")]
one = os.path.join(OUT, "list", "one")
os.makedirs(os.path.join(one, "answer"), exist_ok=True)
generator("cmodel", one, ["-c", "1", "-1", every[0]])
rows = [list(map(int, l.split())) for l in open(os.path.join(one, "info", "config.inf")).read().split("\n")[1:] if l.strip()]
usable = [r[0] for r in rows if r[1] & 15 == 0]

want = words(opt.tests)
tests = [t for t in every if not want or any(t.startswith(w) for w in want)]
unknown = [w for w in want if not any(t.startswith(w) for t in every)]
configs = [int(c) for c in words(opt.configs)] or usable
unknown += [f"config {c}" for c in configs if c not in usable]
if unknown:
    sys.exit(f"unknown: {', '.join(unknown)}\ntests: {every[0]} .. {every[-1]}; configs: {' '.join(map(str, usable))}")

jobs = [(c, k, tests[k * CHUNK:(k + 1) * CHUNK]) for c in configs for k in range((len(tests) + CHUNK - 1) // CHUNK)]
left = collections.Counter(c for c, _, _ in jobs)
sums = {c: collections.Counter() for c in configs}
bad, failed, t0 = [], [], time.time()
n = min(opt.jobs or max(1, (os.cpu_count() or 2) - 1), len(jobs))
print(f"{len(tests)} tests on {len(configs)} configs, C model against RTL, {n} processes"
      + (f", overlapping operations in lists of up to {opt.batch}" if opt.batch else ""), flush=True)
print(f"results: {OUT}", flush=True)
bar = Progress(jobs, n, os.path.join(DIR, "cts_times.json"))
ex = ThreadPoolExecutor(n)
todo = {ex.submit(job, *j): j for j in jobs}
try:
    while todo:
        ready, _ = wait(todo, timeout=1, return_when=FIRST_COMPLETED)
        for f in ready:
            c, k, _ = todo.pop(f)
            r, s = f.result(), sums[c]
            bar.took[c, k] = time.time() - started[c, k]
            for key in ("files", "ops", "clocks"):
                s[key] += r[key]
            s["bad"] += len(r["bad"])
            s["failed"] += len(r["failed"])
            for name, why in r["bad"]:
                bad.append((c, name, why))
                if len(bad) <= 10:
                    bar.say(f"DIFFERENT: {name}: {why}")
            failed += r["failed"]
            left[c] -= 1
            if left[c] == 0:
                state = "identical" if not s["bad"] and not s["failed"] else f"{s['bad']} files DIFFER" if s["bad"] else "FAILED"
                bar.say(f"config {c:3d}: {s['files']:6d} files, {s['ops']:6d} RTL operations, {s['clocks'] / 1e6:8.1f} M clocks: {state}")
        bar.draw(len(bad))
except KeyboardInterrupt:               # the programs got the signal from the terminal, too
    ex.shutdown(wait=False, cancel_futures=True)
    done = sum(len(j[2]) for j in jobs) - sum(len(j[2]) for j in todo.values())
    bar.say(f"stopped after {done} of {bar.total} tests, {len(bad)} files differ")
    bar.save()
    sys.stdout.flush()
    os._exit(130)
bar.say(bar.line(len(bad)))
bar.save()

files, ops = sum(s["files"] for s in sums.values()), sum(s["ops"] for s in sums.values())
with open(os.path.join(OUT, "differences.txt"), "w") as f:
    for c, name, why in sorted(bad):
        f.write(f"{name}: {why}\n")
if files == 0:
    failed.append("no answer files at all")
for line in failed[:20]:
    print("FAILED:", line)
if bad:
    names = sorted({(c, os.path.basename(p)[:6]) for c, p, _ in bad})
    print(f"\n{len(bad)} files differ, {len({t for _, t in names})} tests; list in {OUT}/differences.txt")
    for c, name, why in sorted(bad)[:10]:
        print(f"  {name}: {why}")
    for c, t in names[:3]:
        print(f"\nconfig {c}, {t}, checked after every draw:")
        for line in explain(c, t)[:8]:
            print("  " + line)
print(f"\n{files} files, {ops} RTL operations, {time.time() - t0:.0f} s: "
      + ("all files identical" if not bad and not failed else "NOT identical"))
sys.exit(1 if bad or failed else 0)
