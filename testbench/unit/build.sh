#!/bin/bash
# build.sh NAME [verilator flags] - build and run testbench/unit/NAME.{sv,cpp}
cd "$(dirname "$0")" || exit 2
R=../../rtl B=${BUILD:-../../build}/rtl/unit/$1${TAG:+_$TAG}; n=$1; shift
mkdir -p "$B" && B=$(cd "$B" && pwd)
cc -O2 -std=gnu11 -w -I../../sw/cmodel -I../../sw/driver -I. -c core_shim.c -o "$B/core_shim.o" || exit 1
verilator --cc --exe --build -DVG_SRAM_CHECK -O3 --x-assign fast --x-initial fast --assert -DVG_ASSERT -I$R -j 4 -Wno-fatal -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-DECLFILENAME \
  -CFLAGS "-O2 -std=gnu++17 -I$PWD -I$PWD/../../sw/driver" --Mdir "$B" --top-module "$n" "$@" $R/vg_rom_pkg.sv $R/vg_pkg.sv $(ls $R/vg_*.sv | grep -v _pkg.sv) $([ -f "$n.sv" ] && echo "$n.sv") "$PWD/${n/vg_/unit_}.cpp" "$B/core_shim.o" > "$B/build.log" 2>&1 || { tail -40 "$B/build.log"; exit 1; }
grep -E "^%Warning" "$B/build.log" | sort | uniq -c | head
"$B/V$n" ${RUN_ARGS}
