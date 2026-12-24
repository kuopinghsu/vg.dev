#!/usr/bin/env python3
"""cross_check.py REFERENCE CMODEL - compare two outputs of cross_check.c.

For each kind of scene: scenes with a difference, pixels that differ, pixels
that differ by more than 1 and more than 16 levels, and the worst scene."""
import sys

import numpy as np

SIZE = 96
KINDS = ["fill", "stroke", "linear", "radial", "pattern", "image-near", "image-fast", "image-best", "perspective", "blend"]


def load(path):
    a = np.fromfile(path, np.uint8).reshape(-1, 1 + SIZE * SIZE * 4)
    return a[:, 0], a[:, 1:].reshape(-1, SIZE * SIZE, 4).astype(int)


kind, ref = load(sys.argv[1])
kind2, cm = load(sys.argv[2])
if not np.array_equal(kind, kind2):
    sys.exit("the two files hold different scenes")
diff = np.abs(ref - cm).max(2)
print("kind          scenes  differ    pixels      any       >1      >16  max  worst scene (pixels >16)")
for k, name in enumerate(KINDS):
    d = diff[kind == k]
    if not len(d):
        continue
    big = (d > 16).sum(1)
    w = int(big.argmax())
    print(f"{name:12s} {len(d):7d} {int((d.max(1) > 0).sum()):7d} {d.size:9d} {int((d > 0).sum()):8d} {int((d > 1).sum()):8d}"
          f" {int((d > 16).sum()):8d}  {int(d.max()):3d}  {np.flatnonzero(kind == k)[w]} ({int(big[w])})")
