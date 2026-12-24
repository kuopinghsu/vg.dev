#!/bin/bash
# Lint the whole core with Verilator.
cd "$(dirname "$0")" || exit 2
verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-VARHIDDEN --top-module "${1:-vg_top}" \
  vg_rom_pkg.sv vg_pkg.sv $(ls vg_*.sv | grep -v _pkg.sv) && echo "lint: clean"
