#!/bin/sh
# Generate the SRAM macros of macros.txt with OpenRAM (FreePDK45), JOBS at a time.
# Runs inside the vg-openram image; results: /out/<name>.{gds,lef,lib,v,sp}.  Macros that exist are
# kept, so an interrupted run can be repeated.
set -u
JOBS=${JOBS:-3}
OUT=${OUT:-/out}
mkdir -p "$OUT"
one() {
  name=$1 words=$2 bits=$3
  [ -s "$OUT/$name.lib" ] && { echo "$name: exists"; return; }
  dir=$(mktemp -d) && cd "$dir" || exit 1
  cat > cfg.py <<X
word_size = $bits
num_words = $words
num_rw_ports = 0
num_r_ports = 1
num_w_ports = 1
tech_name = "freepdk45"
nominal_corner_only = True
process_corners = ["TT"]
supply_voltages = [1.1]
temperatures = [25]
route_supplies = "ring"
perimeter_pins = False
check_lvsdrc = False
use_nix = False
output_path = "o"
output_name = "$name"
X
  if python3 /openram/sram_compiler.py cfg.py > log.txt 2>&1 && [ -s o/$name.lef ]; then
    cp o/$name.gds o/$name.lef o/$name.v o/$name.sp "$OUT/"
    cp o/${name}_TT_*.lib "$OUT/$name.lib"
    echo "$name: done"
  else
    cp log.txt "$OUT/$name.failed.log"
    echo "$name: FAILED, see $name.failed.log"
    return 1
  fi
}
if [ $# = 3 ]; then one "$@"; exit; fi
# OpenRAM draws via2 65 nm wide; the design rules (VIA2.1) ask for 70 nm
T=/openram/technology/freepdk45/tech/tech.py
python3 - "$T" <<'X'
import re, sys
s = open(sys.argv[1]).read()
s, n = re.subn(r'(drc\.add_layer\("via2",\s*width=)0\.065', r'\g<1>0.070', s)
assert n == 1 or 'width=0.070' in s, 'via2 rule not found'
open(sys.argv[1], 'w').write(s)
X
grep -v '^#' "$(dirname "$0")/macros.txt" | xargs -P "$JOBS" -L 1 sh "$0"
# the exit code is that of xargs: not 0 if a macro has failed in this run
