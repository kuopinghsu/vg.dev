#!/bin/bash
# run.sh KIND DIR [ARGS] - run the co-simulation programs of one kind side by side.
#
#   run.sh examples DIR RI_DIR COMPARE.py   all programs in DIR; pictures compared with the RI
#   run.sh scenes DIR N SEED                8 processes with N random scenes each
#   run.sh fuzz DIR N SEED                  8 processes with N random draws each; half of them use the
#                                           packed registers and read registers back,
#                                           half of them reset the core during draws,
#                                           half of them get AXI error responses,
#                                           two have DDR5 memory; the same for scenes
#   run.sh shapes DIR                       draws with more than 256 shapes
#   run.sh overlap DIR N SEED               operations that overlap: 4 processes with random draws as
#                                           command lists, 4 as register writes without waiting; half of
#                                           them with resets and AXI error responses; 2 with random scenes,
#                                           2 with lists made by the driver
#   run.sh tiled DIR N SEED                 buffers in the tiled layout: 4 processes with random draws one at
#                                           a time, 4 that overlap, 2 with random scenes, 1 with the driver
#   run.sh ramulator DIR N SEED             Ramulator 2 as the memory: 6 processes with random draws, 2 with random
#                                           scenes; two controllers, three memories, resets, AXI error responses,
#                                           tiles of several shapes, overlap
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
    for t in $names; do                                 # every program writes cmodel.ppm into its folder
        rm -rf "$t.out"; mkdir "$t.out"; (cd "$t.out" && exec ../"$t") > "$t.log" 2>&1 &
    done
    wait
    for t in $names; do
        verdict "$t.log" "$t"
        if [ -f "$3/$t/ri.ppm" ]; then python3 "$4" "$3/$t/ri.ppm" "$t.out/cmodel.ppm" "$t" || r=1; fi
    done
elif [ "$kind" = shapes ]; then
    ./shapes > shapes.log 2>&1
    verdict shapes.log shapes
elif [ "$kind" = overlap ]; then
    n=$3 seed=$4
    for i in 0 1 2 3 4 5 6 7; do                        # i: bit 0: list, bits 1 and 2: faults and bus
        cut=0 buserr=0
        case $i in 2|3) cut=60 ;; 6|7) buserr=60 cut=10 ;; esac
        VG_SIM_BATCH=$((i % 4 * 5 + 3)) VG_SIM_LIST=$((i % 2)) VG_SIM_ALIAS=$((i / 4 * (1 - i / 2 % 2))) VG_SIM_STALL=$((i / 2 * 20)) \
            VG_SIM_LATENCY=$((i % 3 * 40 + 10)) VG_SIM_RESET=$cut VG_SIM_BUSERR=$buserr ./fuzz "$n" $((seed * 8 + i)) > "overlap$i.log" 2>&1 &
    done
    for i in 8 9; do
        VG_SIM_BATCH=20 VG_SIM_LIST=$((i % 2)) VG_SIM_STALL=$((i % 2 * 30)) ./scenes "overlap$i.bin" "$n" $((i % 2 * 3 + 1)) $((seed * 2000 + i * 1000)) > "overlap$i.log" 2>&1 &
        VG_SIM_BATCH=30 VG_SIM_LIST=$((i % 2)) VG_SIM_STALL=$((i % 2 * 30)) ./cmdlist $((n / 4 + 1)) $((seed * 2 + i)) > "overlap1$i.log" 2>&1 || echo "FAILED: cmdlist, see $dir/overlap1$i.log" >> "overlap1$i.log" &
    done
    wait
    for i in 0 1 2 3 4 5 6 7 8 9 18 19; do verdict "overlap$i.log" "overlap$i"; grep "lists wrong" "overlap$i.log"; ! grep "^FAILED" "overlap$i.log" || r=1; done
elif [ "$kind" = tiled ]; then
    n=$3 seed=$4
    for i in 0 1 2 3 4 5 6 7; do                        # i: bit 0: all buffers or a random choice, bit 1: faults, bit 2: overlap
        cut=$((i / 2 % 2 * 15))
        ddr=0 tile=                                     # two of them with DDR5 memory that sees other tiles
        case $i in 2) ddr=4800 tile=64x4 ;; 4) ddr=3200 tile=128x32 ;; esac
        VG_SIM_DDR5=$ddr VG_SIM_TILE=$tile \
            VG_SIM_TILED=$((i % 2 + 1)) VG_SIM_BATCH=$((i / 4 * (i + 3))) VG_SIM_LIST=$((i / 2 % 2)) VG_SIM_ALIAS=$((i % 2)) VG_SIM_STALL=$((i % 3 * 25)) \
            VG_SIM_RESET=$cut VG_SIM_BUSERR=$cut ./fuzz "$n" $((seed * 8 + 5000 + i)) > "tiled$i.log" 2>&1 &
    done
    VG_SIM_TILED=1 ./scenes tiled8.bin "$n" 1 $((seed * 1000 + 700)) > tiled8.log 2>&1 &
    VG_SIM_TILED=2 VG_SIM_BATCH=20 ./scenes tiled9.bin "$n" 4 $((seed * 1000 + 900)) > tiled9.log 2>&1 &
    VG_SIM_TILED=2 VG_SIM_BATCH=30 ./cmdlist $((n / 4 + 1)) $((seed + 50)) > tiled10.log 2>&1 || echo "FAILED: cmdlist, see $dir/tiled10.log" >> tiled10.log &
    wait
    for i in 0 1 2 3 4 5 6 7 8 9 10; do verdict "tiled$i.log" "tiled$i"; done
    ! grep "^FAILED" tiled10.log || r=1
elif [ "$kind" = ramulator ]; then
    n=$3 seed=$4
    for i in 0 1 2 3 4 5 6 7; do                        # i: bit 0: width, bit 1: map, bit 2: faults
        cut=$((i / 4 * 15)) model=ramulator map=bg mt=4800
        case $i in 1|4) model=ramulator_ready ;; esac
        case $i in 2|3|6|7) map=page ;; esac
        case $i in 3|5) mt=3200 ;; esac
        tile=                                           # these have tiles, here of another shape
        case $i in 1) tile=512x8 ;; 4) tile=64x16 model=ddr4 mt=3200 ;; 7) tile=192x5 model=lpddr5 mt=6400 ;; esac
        set -- ./fuzz_ram "$n" $((seed * 8 + 9000 + i))
        case $i in 3|6) set -- ./scenes_ram "ramulator$i.bin" "$n" 4 $((seed * 1000 + 3000 + i * 100)) ;; esac
        VG_SIM_DDR5_MODEL=$model VG_SIM_DDR5=$mt VG_SIM_DDR5_BITS=$((32 - i % 2 * 16)) VG_SIM_DDR5_MAP=$map VG_SIM_TILED=$((i % 3)) VG_SIM_TILE=$tile \
            VG_SIM_BATCH=$((i % 2 * 9)) VG_SIM_STALL=$((i / 4 * 20)) VG_SIM_RESET=$cut VG_SIM_BUSERR=$cut "$@" > "ramulator$i.log" 2>&1 &
    done
    wait
    for i in 0 1 2 3 4 5 6 7; do verdict "ramulator$i.log" "ramulator$i"; done
elif [ "$kind" = perf ]; then
    for l in 40 120; do for off in 0 1; do for p in 0 6 9 12 14 16; do    # 16: small operations
        n=$((p == 0 ? 6 : p == 12 || p == 14 ? 2 : p == 16 ? 4 : 3))
        VG_SIM_LATENCY=$l VG_SIM_NOCACHE=$off ./perf $p $n > "perf_${l}_${off}_$p.log" 2>&1 &
    done; done; wait; done
    for l in 40 120; do for off in 0 1; do
        echo "memory latency $l clocks, texture cache $([ $off = 0 ] && echo on || echo off)"
        for p in 0 6 9 12 14 16; do
            [ $off = 1 ] && { [ $p = 0 ] || [ $p = 16 ]; } && continue
            grep -v '^vg_sim' "perf_${l}_${off}_$p.log" | grep ' clocks' | sed 's/^/  /'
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
        ddr=0 bits=32 map=bg                            # two of them with DDR5 memory
        case $i in 2) ddr=4800 bits=16 ;; 7) ddr=3200 map=page ;; esac
        samples=$((i / 2 % 2 * 3 + 1)) k=$((seed * 8 + i))
        if [ "$kind" = scenes ]; then set -- "scenes$i.bin" "$n" $samples $((k * n)); else set -- "$n" $k; fi
        VG_SIM_ALIAS=$((i / 2 % 2)) VG_SIM_STALL=$stall VG_SIM_LATENCY=$lat VG_SIM_RESET=$cut VG_SIM_BUSERR=$buserr \
            VG_SIM_DDR5=$ddr VG_SIM_DDR5_BITS=$bits VG_SIM_DDR5_MAP=$map ./"$kind" "$@" > "$kind$i.log" 2>&1 &
    done
    wait
    for i in 0 1 2 3 4 5 6 7; do verdict "$kind$i.log" "$kind$i"; done
fi
exit $r
