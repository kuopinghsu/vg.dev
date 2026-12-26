# Timing of the finished chip, runs in OpenSTA.
#   MODE flat     every gate of every block with its extracted wires (needs about 10 GB)
#   MODE model    the chip with the timing models of the blocks
# Environment: BLOCKS (names), PERIOD.  Output: worst slacks, slowest paths, paths between blocks.
set b /build/blocks
set mode [expr {[info exists ::env(MODE)] ? $::env(MODE) : "flat"}]
read_liberty $::env(PDK)/lib/NangateOpenCellLibrary_typical.lib
foreach l [glob /sram/*.lib] { read_liberty $l }
if {$mode eq "flat"} {
  foreach n $::env(BLOCKS) { read_verilog $b/$n/out/$n.v }
} else {
  foreach n $::env(BLOCKS) { read_liberty $b/$n/out/$n.lib }
}
read_verilog $b/top/out/vg_top.v
link_design vg_top
if {$mode eq "flat"} {
  # configuration flip-flops: blocks/<b>/static.txt has the names inside the block
  set f [open /build/sta/static.txt w]
  foreach n $::env(BLOCKS) {
    set g [open $b/$n/static.txt]
    foreach c [split [string trim [read $g]] "\n"] { if {$c ne ""} { puts $f "vg_top_$n/$c" } }
    close $g
  }
  close $f
  set ::env(STATIC_CELLS) /build/sta/static.txt
}
source /scripts/vg_top.sdc
set_propagated_clock [all_clocks]
if {$mode eq "flat"} { foreach n $::env(BLOCKS) { read_spef -path vg_top_$n $b/$n/out/$n.spef } }
read_spef $b/top/out/vg_top.spef
puts "=== $mode"
report_worst_slack -max -digits 3
report_worst_slack -min -digits 3
report_tns -digits 3
report_clock_skew
puts "=== slowest paths"
report_checks -path_delay max -group_path_count 20 -unique -fields {slew cap fanout} -digits 3
puts "=== shortest paths"
report_checks -path_delay min -group_path_count 5 -unique -digits 3
report_check_types -max_slew -max_cap -violators
exit
