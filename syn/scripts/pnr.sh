#!/bin/sh
# Place and route one block, or the chip ("top") out of the finished blocks.  Runs inside the
# vg-pnr image.   usage: pnr.sh <block> [last stage: floorplan place opt cts groute route]
set -eu
b=$1
d=/build/blocks/$b
mkdir -p "$d/out"
export NETLIST=$d/net.v OUT=$d/out FLOORPLAN=$d/fp.tcl LAST=${2:-route}
if [ "$b" = top ]; then
  export TOP=vg_top SDC=/scripts/vg_top.sdc MAXLAYER=metal10 DENSITY=${DENSITY:-0.4}
  MACROS=""
  for l in /build/blocks/*/out/*.lib; do
    n=$(basename "$l" .lib)
    [ "$n" = vg_top ] || MACROS="$MACROS ${l%.lib}"
  done
else
  export TOP=$b SDC=/scripts/block.sdc MAXLAYER=metal7 STATIC_CELLS=$d/static.txt STATIC_PORTS=$d/quiet.txt IO_BUDGET=$d/budget.tcl
  MACROS=""
  for l in /sram/*.lib; do
    n=$(basename "$l" .lib)
    if grep -q "  $n " "$NETLIST"; then MACROS="$MACROS ${l%.lib}"; fi
  done
fi
export MACROS
if [ "$b" = top ] && [ -s "$OUT/floorplan.odb" ]; then     # has a block been placed again since then?
  for l in $MACROS; do
    if [ "$l.lib" -nt "$OUT/floorplan.odb" ]; then
      old=$d/old_$(date +%Y%m%d_%H%M%S)
      echo "top: $(basename "$l") is newer than the chip, which starts again; the last one is in $old"
      mv "$OUT" "$old"
      mkdir -p "$OUT"
      break
    fi
  done
fi
[ -s "$OUT/$TOP.lib" ] && { echo "$b: finished before"; exit 0; }
export MALLOC_ARENA_MAX=2   # else the threads of the router keep gigabytes of free memory
run() {  # script: one process, one log
  n=$(ls "$OUT"/run*.log 2>/dev/null | wc -l)
  log=$OUT/run$((n + 1)).log
  echo "$b: $1, log $log"
  cp "/scripts/$1" /tmp   # openroad reads a script while it runs, so a change of the file would hit this run
  if openroad -exit -no_splash "/tmp/$1" > "$log" 2>&1; then
    grep -hE '^===|^worst slack|^tns|violations\. *$' "$log" | tail -30
  else
    tail -20 "$log"
    exit 1
  fi
}
if [ "$LAST" != route ] && [ -s "$OUT/$LAST.odb" ]; then echo "$b: $LAST finished before"; exit 0; fi
[ -s "$OUT/groute.odb" ] || [ -s "$OUT/route.odb" ] || run pnr.tcl
[ "$LAST" = route ] || exit 0
[ -s "$OUT/route.odb" ] || run route.tcl
run pnr.tcl
