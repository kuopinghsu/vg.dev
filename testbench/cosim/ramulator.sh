#!/bin/bash
# ramulator.sh - builds Ramulator 2 for ramulator.cpp, without CMake and without changing its folder.
#
#   ramulator.sh RAMULATOR OUT
#
# RAMULATOR: a copy of https://github.com/CMU-SAFARI/ramulator2 with yaml-cpp and fmt in ext/ (rtl/README.md).
# OUT gets lib.o, everything in one object file because its classes register themselves; the YAML files of
# ramulator_cfg.py; src, a link to RAMULATOR; fix/, a header with a correction that newer versions of clang ask for.
set -e
src=$(cd "$1" && pwd); mkdir -p "$2/obj" "$2/fix/ramulator/base"; out=$(cd "$2" && pwd)
ln -sfn "$src" "$out/src"
here=$(cd "$(dirname "$0")" && pwd)
for f in src/ramulator/base/param.h ext/yaml-cpp/src/parser.cpp ext/fmt/src/format.cc; do
    [ -f "$src/$f" ] || { echo "ramulator.sh: $src/$f is missing"; exit 1; }
done
sed 's/config\[name\]\.as<T>()/config[name].template as<T>()/' "$src/src/ramulator/base/param.h" > "$out/fix/ramulator/base/param.h"
while read -r kind mt bits; do
    MT=$mt BITS=$bits KIND=$kind PYTHONPATH=$src/python PYTHONDONTWRITEBYTECODE=1 \
        python3 -m ramulator export "$here/ramulator_cfg.py" -o "$out/$kind-$mt-$bits.yaml"
done <<END
ramulator 4800 32
ramulator 4800 16
ramulator 3200 32
ramulator 3200 16
ramulator_ready 4800 32
ramulator_ready 4800 16
ramulator_ready 3200 32
ramulator_ready 3200 16
ddr4 3200 32
ddr4 3200 16
lpddr5 6400 16
END
cat > "$out/cc.sh" <<END
o=$out/obj/\$(echo "\$1" | tr / _).o
nice c++ -std=c++20 -O2 -w -DFMT_CONSTEVAL= -DYAML_CPP_STATIC_DEFINE -I"$out/fix" -I"$src/src" -I"$src/ext/yaml-cpp/include" -I"$src/ext/fmt/include" -c "$src/\$1" -o "\$o"
END
cd "$src"
{ find src/ramulator -name '*.cpp' ! -path '*/python/*'; ls ext/yaml-cpp/src/*.cpp ext/fmt/src/format.cc ext/fmt/src/os.cc; } > "$out/files"
xargs -P 6 -n 1 sh "$out/cc.sh" < "$out/files"
ld -r -o "$out/lib.o" "$out"/obj/*.o
