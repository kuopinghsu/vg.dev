#!/bin/bash
# Simulate vg_sram_45.sv with the macro models of OpenRAM against rtl/vg_sram.sv (Verilator).
# usage: test_sram.sh <folder with vg_ram_*.v> <build folder> [clocks]
set -e -o pipefail
cd "$(dirname "$0")"
M=$(cd "$1" && pwd); mkdir -p "$2"; B=$(cd "$2" && pwd)
# T_HOLD (time until the read data are lost) must be longer than the delay of the clock gate, 1
sed 's/^module vg_sram #/module vg_sram_syn #/' vg_sram_45.sv > "$B/vg_sram_syn.sv"
for f in "$M"/vg_ram_*.v; do sed -e 's/VERBOSE = 1/VERBOSE = 0/' -e 's/T_HOLD = 1/T_HOLD = 2/' "$f" > "$B/$(basename "$f")"; done
verilator --binary --timing -j 4 -O3 --x-assign unique --x-initial unique -Wno-fatal -Wno-lint -Wno-style \
  -DCLOCKS=${3:-60000} --Mdir "$B" --top-module test_sram \
  test_sram.sv "$B/vg_sram_syn.sv" ../../rtl/vg_sram.sv "$B"/vg_ram_*.v > "$B/build.log" 2>&1 || { tail -30 "$B/build.log"; exit 1; }
"$B/Vtest_sram" +verilator+seed+${SEED:-1} +verilator+rand+reset+2 | tee "$B/run.log" | grep -v finish
grep -q " 0 wrong clocks" "$B/run.log"
