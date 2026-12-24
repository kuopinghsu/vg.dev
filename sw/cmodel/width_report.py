#!/usr/bin/env python3
"""width_report.py LOG... - combine the logs of width_check.c.

Prints each signal of vg_core.c with its declared width and the widest value
seen in any log.  Exits with 1 if a declared width was exceeded."""
import sys

need = {}
for path in sys.argv[1:]:
    with open(path) as f:
        for row in f:
            line, bits, seen, _, name = row.rstrip("\n").split("\t", 4)
            key = (int(line), name)
            old = need.get(key, (0, 0))
            need[key] = (max(old[0], int(bits)), max(old[1], int(seen)))
bad = sum(seen > bits for bits, seen in need.values())
print("line  declared  needed  signal")
for (line, name), (bits, seen) in sorted(need.items()):
    print(f"{line:4d}  {bits:8d}  {seen:6d}  {name[:90]}{'   EXCEEDED' if seen > bits else ''}")
print(f"{bad} of {len(need)} widths exceeded" if bad else f"widths: OK ({len(need)} signals)")
sys.exit(bad > 0 or not need)
