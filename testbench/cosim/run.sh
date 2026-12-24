#!/bin/bash
# run.sh KIND DIR [ARGS] - run the co-simulation programs of one kind side by side.
#
#   run.sh examples DIR RI_DIR COMPARE.py   all programs in DIR; pictures compared with the RI
#   run.sh scenes DIR N SEED                8 processes with N random scenes each
#   run.sh fuzz DIR N SEED                  8 processes with N random draws each; half of them use the
#                                           packed registers and read registers back,
#                                           half of them reset the core during draws,
#                                           half of them get AXI error responses
#   run.sh perf DIR                         benchmark, texture cache on and off, latency 40 and 120
#
# The exit code is 0 only if every operation gave the same result as the C core.
kind=$1 dir=$2
cd "$dir" || exit 2
r=0
verdict() {             # LOG NAME
    grep '^vg_sim\|^  ' "$1" | tail -n 30 | sed "s/^/$2: /"
    grep -q '^vg_sim: .* 0 different' "$1" || { echo "$2: FAILED, see $dir/$1"; r=1; }
}
if [ "$kind" = examples ]; then
    names=$(ls -d [0-9]* | grep -v '\.')
    for t in $names; do ./"$t" "$t.ppm" > "$t.log" 2>&1 & done
    wait
    for t in $names; do
        verdict "$t.log" "$t"
        if [ -f "$3/$t/ri.ppm" ]; then python3 "$4" "$3/$t/ri.ppm" "$t.ppm" "$t" || r=1; fi
    done
elif [ "$kind" = perf ]; then
    for l in 40 120; do for off in 0 1; do for p in 0 6 9 12 14; do
        n=$((p == 0 ? 6 : p == 12 || p == 14 ? 2 : 3))
        VG_SIM_LATENCY=$l VG_SIM_NOCACHE=$off ./perf $p $n > "perf_${l}_${off}_$p.log" 2>&1 &
    done; done; wait; done
    for l in 40 120; do for off in 0 1; do
        echo "memory latency $l clocks, texture cache $([ $off = 0 ] && echo on || echo off)"
        for p in 0 6 9 12 14; do
            [ $off = 1 ] && [ $p = 0 ] && continue
            grep 'clocks/pixel' "perf_${l}_${off}_$p.log" | sed 's/^/  /'
            grep -q '^vg_sim: .* 0 different' "perf_${l}_${off}_$p.log" || { echo "FAILED: perf_${l}_${off}_$p.log"; r=1; }
        done
    done; done
else
    n=$3 seed=$4
    for i in 0 1 2 3 4 5 6 7; do
        stall=0 lat=40                                  # half of them with a bus that pauses all the time
        case $i in 1|5) stall=30 lat=90 ;; 3|7) stall=60 lat=7 ;; esac
        cut=$((i / 4 * 20))                             # half of them with resets during draws
        case $i in 2|3|4|5) buserr=20 ;; *) buserr=0 ;; esac    # half of them with error responses
        samples=$((i / 2 % 2 * 3 + 1)) k=$((seed * 8 + i))
        if [ "$kind" = scenes ]; then set -- "scenes$i.bin" "$n" $samples $((k * n)); else set -- "$n" $k; fi
        VG_SIM_ALIAS=$((i / 2 % 2)) VG_SIM_STALL=$stall VG_SIM_LATENCY=$lat VG_SIM_RESET=$cut VG_SIM_BUSERR=$buserr ./"$kind" "$@" > "$kind$i.log" 2>&1 &
    done
    wait
    for i in 0 1 2 3 4 5 6 7; do verdict "$kind$i.log" "$kind$i"; done
fi
exit $r
