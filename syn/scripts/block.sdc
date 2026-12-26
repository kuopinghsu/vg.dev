# Constraints of one block of the chip (or of one unit on its own).
#   PERIOD UNCERTAINTY   clock period and uncertainty, ns
#   IO_BUDGET            Tcl file with set_input_delay / set_output_delay for the ports
#                        (budget.py writes it from the timing of the whole chip);
#                        without it a fixed part of the clock (IO_PART) is outside at every port
#   STATIC_CELLS         file with the names of configuration flip-flops, see vg_top.sdc
#   STATIC_PORTS         file with the inputs that come from such flip-flops in other blocks
# The ports belong to a clock of their own, io: once the clock tree is built it gets the delay of the
# tree (pnr.tcl), as the flip-flops of the neighbour blocks sit behind such a tree as well.
proc env_or {name default} { return [expr {[info exists ::env($name)] ? $::env($name) : $default}] }
set period [env_or PERIOD 2.0]
create_clock -name clk -period $period [get_ports clk]
create_clock -name io -period $period
set_clock_uncertainty [env_or UNCERTAINTY 0.05] [get_clocks {clk io}]
set_clock_transition 0.05 [get_clocks clk]
set ins [list]
foreach p [all_inputs -no_clocks] { lappend ins $p }
set part [env_or IO_PART 0.3]
if {[llength $ins]} {
  set_input_delay [expr {$part * $period}] -clock io $ins
  set_input_delay -min 0.1 -clock io $ins
  set_driving_cell -lib_cell BUF_X4 $ins
}
set_output_delay [expr {$part * $period}] -clock io [all_outputs]
set_output_delay -min 0 -clock io [all_outputs]
set_load 25 [all_outputs]
if {[info exists ::env(IO_BUDGET)] && [file exists $::env(IO_BUDGET)]} { source $::env(IO_BUDGET) }
if {[info exists ::env(STATIC_PORTS)] && [file exists $::env(STATIC_PORTS)]} {
  set f [open $::env(STATIC_PORTS)]
  set st [list]
  foreach n [split [string trim [read $f]] "\n"] {
    set c [get_ports -quiet $n]
    if {[llength $c]} { lappend st [lindex $c 0] }
  }
  close $f
  puts "static inputs: [llength $st]"
  if {[llength $st]} {
    set_multicycle_path 4 -setup -from $st
    set_multicycle_path 3 -hold -from $st
  }
}
if {[info exists ::env(STATIC_CELLS)] && [file exists $::env(STATIC_CELLS)]} {
  set f [open $::env(STATIC_CELLS)]
  set st [list]
  foreach n [split [string trim [read $f]] "\n"] {
    set c [get_cells -quiet $n]
    if {[llength $c]} { lappend st [lindex $c 0] }
  }
  close $f
  puts "static flip-flops: [llength $st]"
  if {[llength $st]} {
    set_multicycle_path 4 -setup -from $st
    set_multicycle_path 3 -hold -from $st
  }
}
