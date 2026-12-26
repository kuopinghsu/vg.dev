#!/usr/bin/env python3
"""tiger.py - draw the Khronos tiger with the reference implementation, the C model and the RTL.

  tiger.py DIR [WIDTH]

DIR holds the programs tiger_ri, tiger_cmodel and tiger_rtl: the same main.c (fills and strokes
through the OpenVG API), linked with three libraries.  Results in DIR:
  ri.ppm cmodel.ppm rtl.ppm, and the same as .png
  diff_ri_cmodel.png, diff_cmodel_rtl.png   differences, 64 times amplified
  compare.png                               RI, C model, RTL, and the difference RI - RTL
  *.log                                     output of the programs

The picture of the RTL comes from the RTL alone: the check against the C core inside vg_sim.cpp
is off, because it repairs the picture after a difference.

Exit code 0: the RTL and the C model give identical pictures, and the C model is as close to the RI
as the limits below ask for.
"""
import os
import re
import struct
import subprocess
import sys
import time
import zlib

import numpy as np

MODELS = (("ri", "reference"), ("cmodel", "C model"), ("rtl", "RTL"))
GAIN = 64                               # amplification of the difference pictures
MAX_MEAN, MAX_FAR = 0.05, 0.05          # C model against RI: mean difference in levels, % of pixels > 16 levels
                                        # (0.0083 and 0 at 512 pixels)


def read_ppm(path):
    with open(path, "rb") as f:
        head = re.match(rb"P6\s+(\d+)\s+(\d+)\s+255\s", data := f.read())
    w, h = int(head[1]), int(head[2])
    return np.frombuffer(data, np.uint8, w * h * 3, head.end()).reshape(h, w, 3)


def write_png(path, a):
    h, w, _ = a.shape
    rows = np.concatenate([np.zeros((h, 1), np.uint8), a.reshape(h, w * 3)], 1).tobytes()
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b""))


def difference(a, b):
    return np.abs(a.astype(int) - b.astype(int))


def report(name, d):
    m = d.max(2)
    print(f"{name:22s} {int((m > 0).sum()):8d} {100 * (m > 0).mean():6.2f} % {int((m > 1).sum()):8d} {int((m > 16).sum()):8d}"
          f" {int(m.max()):5d} {m.mean():8.4f}")
    return m


def main():
    os.chdir(sys.argv[1])
    width = sys.argv[2] if len(sys.argv) > 2 else "512"
    pic = {}
    for key, name in MODELS:
        if os.path.exists(key + ".ppm"):
            os.remove(key + ".ppm")
        t = time.time()
        with open(key + ".log", "w") as log:
            r = subprocess.run(["./tiger_" + key, key + ".ppm", width], stdout=log, stderr=log,
                               env={**os.environ, "VG_SIM_CHECK": "0"}).returncode
        text = open(key + ".log").read()
        if r or not os.path.exists(key + ".ppm"):
            sys.exit(f"{name}: tiger_{key} failed with exit code {r}\n{text}")
        pic[key] = read_ppm(key + ".ppm")
        write_png(key + ".png", pic[key])
        if key == "rtl" and "interface, %" in text:             # built with PROF=1
            print(text[:text.index("vg_sim:")])
        sim = re.search(r"(\d+) operations on the RTL, (\d+) clocks", text)
        print(f"{name:10s} {pic[key].shape[1]}x{pic[key].shape[0]}  {time.time() - t:6.1f} s"
              + (f"  {sim[1]} operations, {int(sim[2]):,} clocks" if sim else ""))

    cm, rtl = difference(pic["ri"], pic["cmodel"]), difference(pic["cmodel"], pic["rtl"])
    print("\npixels that differ          any               >1      >16   max     mean")
    m = report("reference - C model", cm)
    report("reference - RTL", difference(pic["ri"], pic["rtl"]))
    n = report("C model - RTL", rtl)
    amplify = lambda d: np.minimum(d * GAIN, 255).astype(np.uint8)
    write_png("diff_ri_cmodel.png", amplify(cm))
    write_png("diff_cmodel_rtl.png", amplify(rtl))
    gap = np.full((cm.shape[0], 8, 3), 128, np.uint8)
    write_png("compare.png", np.concatenate([pic["ri"], gap, pic["cmodel"], gap, pic["rtl"], gap,
                                             amplify(difference(pic["ri"], pic["rtl"]))], 1))
    print(f"\npictures: {os.getcwd()}/compare.png (reference, C model, RTL, difference reference - RTL x{GAIN})")

    same, close = not n.any(), m.mean() <= MAX_MEAN and 100 * (m > 16).mean() <= MAX_FAR
    if not same:
        y, x = np.argwhere(n)[0]
        print(f"FAILED: RTL and C model differ, first at column {x}, row {y}: {pic['rtl'][y, x]} instead of {pic['cmodel'][y, x]}")
    if not close:
        print(f"FAILED: the C model is too far from the reference (limits: mean {MAX_MEAN}, {MAX_FAR} % of the pixels > 16)")
    if same and close:
        print("PASSED: RTL and C model are identical, and close to the reference")
    return not (same and close)


if __name__ == "__main__":
    sys.exit(main())
