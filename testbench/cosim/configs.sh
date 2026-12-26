#!/bin/bash
# configs.sh BUILD N SEED - random register settings on vg_top with other parameters, one operation
#                           at a time and overlapping, and buffers in the tiled layout.
#
# Every result must equal the C core's, whatever the size of the caches and FIFOs.
# Three configurations are built at a time; each run uses 8 processes.
cd "$(dirname "$0")" || exit 2
b=$1/configs n=$2 seed=$3
mkdir -p "$b"
cat > "$b/list" <<'EOF'
smallest -GTC_SIZE=128 -GTC_WAYS=1 -GTC_LINE=16 -GMC_SIZE=32 -GMC_WAYS=1 -GMC_LINE=16 -GTC_RD=4 -GDST_RD=2 -GRQD=2 -GWQD=2 -GEAW=6 -GLANES=8
line16 -GTC_WAYS=2 -GTC_LINE=16 -GMC_LINE=16 -GEAW=10
line32 -GTC_SIZE=8192 -GTC_WAYS=1 -GTC_LINE=32 -GMC_SIZE=512 -GMC_WAYS=1 -GMC_LINE=32
line128 -GTC_SIZE=32768 -GTC_WAYS=8 -GTC_LINE=128 -GMC_SIZE=2048 -GMC_WAYS=4 -GMC_LINE=128 -GRQD=16
onetiler -GTILERS=1
largest -GTC_SIZE=131072 -GTC_WAYS=16 -GMC_SIZE=8192 -GMC_WAYS=8 -GTC_RD=128 -GDST_RD=64 -GRQD=8 -GWQD=32 -GLANES=32
EOF
xargs -P 3 -L 1 sh -c 'd=$1/$2; b=$1; shift; n=$1; shift; make BUILD="$d" VG_PARAMS="$*" all "$d/rtl/cosim/fuzz" "$d/rtl/cosim/scenes" "$d/rtl/cosim/cmdlist" > "$b/$n.build" 2>&1 || echo "$n: build failed, see $b/$n.build"' _ "$b" < "$b/list"
r=0
while read -r name params; do
    # requests that may still follow a bus error: the depth of the FIFOs
    rqd=4 wqd=16
    case $params in *-GRQD=*) rqd=${params##*-GRQD=} rqd=${rqd%% *} ;; esac
    case $params in *-GWQD=*) wqd=${params##*-GWQD=} wqd=${wqd%% *} ;; esac
    if VG_SIM_RQD=$rqd VG_SIM_WQD=$wqd ./run.sh fuzz "$b/$name/rtl/cosim" "$n" "$seed" > "$b/$name.log" 2>&1 &&
        ./run.sh overlap "$b/$name/rtl/cosim" "$n" "$seed" >> "$b/$name.log" 2>&1 &&
        VG_SIM_RQD=$rqd VG_SIM_WQD=$wqd ./run.sh tiled "$b/$name/rtl/cosim" "$n" "$seed" >> "$b/$name.log" 2>&1; then v="0 different"; else v="FAILED, see $b/$name.log"; r=1; fi
    echo "$name: $(awk '/compared with/ { k += $3 } END { print k + 0 }' "$b/$name.log") operations, $v   ($params)"
done < "$b/list"
exit $r
