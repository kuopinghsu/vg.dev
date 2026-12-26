# Detailed routing: OUT/groute.odb -> OUT/route.odb.  A process of its own, without libraries and
# timing: the router alone needs about 20 kB per cell.
set out $::env(OUT)
set_thread_count [expr {[info exists ::env(THREADS)] ? $::env(THREADS) : 4}]
read_db $out/groute.odb
detailed_route -output_drc $out/route_drc.rpt -output_maze $out/maze.log -verbose 1 \
  -droute_end_iter [expr {[info exists ::env(ROUTE_ITER)] ? $::env(ROUTE_ITER) : 40}]
write_db $out/route.odb.part
file rename -force $out/route.odb.part $out/route.odb   ;# complete
puts "=== route done, [clock format [clock seconds] -format %H:%M:%S]"
exit
