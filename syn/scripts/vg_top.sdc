# Constraints of vg_top.  Used by OpenSTA after synthesis and by OpenROAD.
set period [expr {[info exists ::env(PERIOD)] ? $::env(PERIOD) : 2.0}]
create_clock -name clk -period $period [get_ports clk]
set_clock_uncertainty [expr {[info exists ::env(UNCERTAINTY)] ? $::env(UNCERTAINTY) : 0.05}] [get_clocks clk]
set_clock_transition 0.05 [get_clocks clk]

# AXI ports: a quarter of the clock on each side is outside
set ins [list]
foreach p [all_inputs -no_clocks] { if {[get_property $p full_name] ne "rst_n"} { lappend ins $p } }
set_input_delay [expr {0.25 * $period}] -clock clk $ins
set_output_delay [expr {0.25 * $period}] -clock clk [all_outputs]
set_driving_cell -lib_cell BUF_X4 $ins
set_load 10 [all_outputs]

# asynchronous reset, synchronised by vg_rst_sync
set_false_path -from [get_ports rst_n]

# Configuration: the registers change at least four clocks before they are copied (GO_LAT in vg_regs),
# the copies four clocks before a unit uses them (LAT in vg_ctl).  synth.py lists the flip-flops.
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
