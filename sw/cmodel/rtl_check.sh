#!/bin/bash
# rtl_check.sh - check that vg_core.c stays implementable in RTL.
#   1. compiled with the FP/SIMD registers disabled: any float is an error
#   2. no external calls except the compiler's own integer helpers, so no
#      malloc, libm or stdio
#   3. no floating-point types or allocation in the source text
# Usage: rtl_check.sh [extra compiler flags]
cd "$(dirname "$0")" || exit 2
CC=${CC:-cc}
case $(uname -m) in
    arm64|aarch64) nofp=-mgeneral-regs-only ;;
    *)             nofp="-mno-sse -mno-80387" ;;
esac
obj=$(mktemp "${TMPDIR:-/tmp}/vgcoreXXXXXX") || exit 2
trap 'rm -f "$obj"' EXIT
bad=0

if ! $CC -O2 -std=c11 -Wall -Wextra -Werror $nofp -I. -I../driver "$@" -c vg_core.c -o "$obj"; then
    echo "FAIL: does not compile without floating point"; exit 1
fi
ext=$(nm -u "$obj" | awk '{print $NF}' |
      grep -Ev '^_*(divti3|udivti3|modti3|umodti3|stack_chk_fail|stack_chk_guard|bzero|memset|memcpy)$')
if [ -n "$ext" ]; then echo "FAIL: external calls:" $ext; bad=1; fi
src=$(sed -e 's://.*$::' vg_core.c vg_core.h vg_core_rom.h | perl -0pe 's:/\*.*?\*/::gs' |
      grep -nE '\b(float|double|malloc|calloc|realloc|free|alloca)\b')
if [ -n "$src" ]; then echo "FAIL: forbidden identifiers:"; echo "$src"; bad=1; fi
[ $bad = 0 ] && echo "RTL rules: OK"
exit $bad
