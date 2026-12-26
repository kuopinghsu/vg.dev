#!/bin/sh
# Layout (GDS) and design rule check of finished blocks and of the chip ("top").  Runs inside the
# vg-pnr image.   usage: drc_all.sh <block> ...
# Blocks without a layout are skipped.  A result newer than its layout is kept, a GDS file if it is newer
# than the wires (.def) and the layouts of the cells in it.
# In a block the SRAM macros count as known: lib/*.drc.txt has their own check.  In the chip the
# blocks do.  Around and across known cells everything is checked.
set -eu
out=/build/drc
mkdir -p $out
for b in "$@"; do
  d=/build/blocks/$b
  if [ "$b" = top ]; then
    top=vg_top cells=$(ls /build/blocks/*/out/*.gds | grep -v /vg_top.gds || true)
    known=$(for c in $cells; do basename "$c" .gds; done | tr '\n' '|')
    known="(${known%|})"
  else
    top=$b cells="" known='vg_ram_.*'
    for g in /sram/*.gds; do
      if grep -q "  $(basename "$g" .gds) " "$d/net.v"; then cells="$cells $g"; fi
    done
  fi
  def=$d/out/$top.def gds=$d/out/$top.gds
  [ -s "$def" ] || { echo "$b: no layout yet"; continue; }
  old=
  for f in "$def" $cells; do if [ ! -s "$gds" ] || [ "$f" -nt "$gds" ]; then old=1; fi; done
  if [ -n "$old" ]; then
    part=$d/out/.$top.part.gds                  # gds.py writes in several steps
    # shellcheck disable=SC2086
    python3 /scripts/gds.py "$def" "$part" "$top" $cells > "$out/$b.gds.log" 2>&1 || { tail -5 "$out/$b.gds.log"; exit 1; }
    mv "$part" "$gds"
  fi
  if [ -s "$out/$b.txt" ] && [ "$out/$b.txt" -nt "$gds" ]; then echo "$b: checked before"; head -1 "$out/$b.txt"; continue; fi
  python3 /scripts/drc.py "$gds" --out "$out/$b" --jobs "${THREADS:-4}" --known "$known"
done
