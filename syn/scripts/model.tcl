# Timing of one block before placement, runs in OpenROAD.  Environment: TOP NETLIST MACROS OUT
# (as pnr.tcl), STATIC_CELLS.
#   OUT/pre.lib      timing model of the ports (budget.py puts the models of all blocks together)
#   OUT/pre.paths    slack, start and end of the paths in the block with less than 0.6 ns of slack
#   the log          the slowest path for every pair of units
# With DB=<file>, a database behind placement, the wires and buffers are the real ones of the layout.
# With SLACKS=<file>, lines of a number and pins, it only writes the slack at the first pin that exists
# to <file>.out, for partition.py; EARLY is a file with the delays outside the ports.
# There are no wires yet, and nets with many loads have no buffers: they get the delay of a buffer
# tree instead of a value far outside the tables of the library.
set pdk $::env(PDK)
set out $::env(OUT)
set top $::env(TOP)
set period [expr {[info exists ::env(PERIOD)] ? $::env(PERIOD) : 2.0}]
set placed [info exists ::env(DB)]
read_liberty $pdk/lib/NangateOpenCellLibrary_typical.lib
foreach m $::env(MACROS) { read_liberty $m.lib }
if {$placed} {
  read_db $::env(DB)
} else {
  read_lef $pdk/lef/NangateOpenCellLibrary.tech.lef
  read_lef $pdk/lef/NangateOpenCellLibrary.macro.mod.lef
  foreach m $::env(MACROS) { read_lef $m.lef }
  read_verilog $::env(NETLIST)
  link_design $top
}
create_clock -name clk -period $period [get_ports clk]
if {$placed} {
  source $pdk/setRC.tcl
  set_wire_rc -signal -layer metal5
  # the clock has no tree yet: as one wire to all flip-flops it would take many ns
  set_wire_rc -clock -resistance 1e-9 -capacitance 1e-9
  set_clock_transition 0.05 [get_clocks clk]
  estimate_parasitics -placement
} else {
  remove_buffers   ;# as in pnr.tcl; new ones are placed where the loads are
  buffer_ports     ;# so a port does not depend on the estimates for big nets below
}
set many 0
foreach net [expr {$placed ? {} : [[ord::get_db_block] getNets]}] {
  set n [$net getITermCount]
  if {$n < 26 || [$net getName] eq "clk"} { continue }
  set d [$net getFirstOutput]
  # a strong gate drives more loads itself
  if {$d ne "NULL" && $d ne "" && [regexp {_X(\d+)$} [[[$d getInst] getMaster] getName] - x] && $n < 25 * $x} { continue }
  set slew {}
  foreach t [$net getITerms] { lappend slew "[[$t getInst] getName]/[[$t getMTerm] getName]" }
  if {$d ne "NULL" && $d ne ""} {
    set i [$d getInst]
    if {[string match {CLKGATE*} [[$i getMaster] getName]]} { continue }
    set o "[$i getName]/[[$d getMTerm] getName]"
    foreach t [$i getITerms] {
      set p [[$t getMTerm] getName]
      if {[$t isInputSignal] && [$t getNet] ne "NULL"} {
        # one stage of buffers for every factor of 8
        set v [expr {0.05 + 0.035 * ceil(log($n / 8.0) / log(8.0))}]
        catch { set_assigned_delay -cell $v -from [get_pins "[$i getName]/$p"] -to [get_pins $o] }
      }
    }
  }
  catch { set_assigned_transition 0.04 [get_pins $slew] }
  incr many
}
puts "$many nets with more than 24 loads"
set st [list]
if {[info exists ::env(STATIC_CELLS)]} {
  set f [open $::env(STATIC_CELLS)]
  foreach n [split [string trim [read $f]] "\n"] { set c [get_cells -quiet $n]; if {[llength $c]} { lappend st [lindex $c 0] } }
  close $f
}
if {[llength $st]} { set_multicycle_path 4 -setup -from $st }
if {[info exists ::env(SLACKS)]} {
  source $::env(EARLY)
  set f [open $::env(SLACKS)]
  set o [open $::env(SLACKS).out w]
  while {[gets $f l] >= 0} {
    foreach p [lrange $l 1 end] {
      set q [get_pins -quiet $p]
      if {[llength $q] && ![catch {get_property [lindex $q 0] slack_max} v] && [string is double -strict $v]} {
        puts $o "[lindex $l 0] $v"
        break
      }
    }
  }
  close $o
  exit
}
set f [open $out/pre.paths w]
array set seen {}
proc unit {p} { set q [split $p /]; if {[llength $q] > 2} { return [join [lrange $q 0 end-2] /] }; return [regsub {(_[0-9]+_?)+$} [lindex $q 0] {}] }
proc paths {ends n slack} {
  global f seen
  if {![llength $ends]} { return }
  foreach p [find_timing_paths -path_delay max -group_path_count $n -endpoint_path_count 1 -slack_max $slack -to $ends] {
    set a [get_property [get_property $p startpoint] full_name]
    set e [get_property [get_property $p endpoint] full_name]
    puts $f "[format %.3f [get_property $p slack]] $a $e"
    set k "[regsub -all {[0-9]+} [unit $a] N] [regsub -all {[0-9]+} [unit $e] N]"
    if {![info exists seen($k)]} { set seen($k) $e }
  }
}
paths [all_registers -edge_triggered -data_pins] 40000 0.6
paths [all_registers -level_sensitive -data_pins] 4000 -0.001
close $f
foreach k [array names seen] {
  puts "=== $k"
  catch { report_checks -path_delay max -to $seen($k) -fields {fanout slew} }
}
if {[llength $st]} { set_false_path -from $st }
write_timing_model $out/pre.lib
exit
