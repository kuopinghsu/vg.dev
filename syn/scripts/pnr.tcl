# Place and route of one block with OpenROAD.  Settings come from the environment:
#   TOP NETLIST SDC OUT          design, input files, output folder
#   FLOORPLAN                    Tcl file with DIE, CORE and the macros (floorplan.py)
#   MACROS                       base names (path without suffix) of macros: .lef .lib
#   DENSITY MAXLAYER THREADS     placement density, highest routing layer
#   LAST                         stop behind this stage: floorplan place opt cts groute route
# Every stage writes OUT/<stage>.odb; a run starts behind the last stage found.
# The chip (TOP vg_top) consists of the finished blocks and of nothing else: its own cells are the
# buffers between them and the clock tree, in the channels.
set pdk $::env(PDK)
set out $::env(OUT)
set top $::env(TOP)
proc env {name default} { return [expr {[info exists ::env($name)] ? $::env($name) : $default}] }
set threads [env THREADS 4]
set maxlayer [env MAXLAYER metal8]
set_thread_count $threads
set stages {floorplan place opt cts groute route}
set chip [expr {$top eq "vg_top"}]

proc libs {} {
  read_liberty $::pdk/lib/NangateOpenCellLibrary_typical.lib
  foreach m $::env(MACROS) { read_liberty $m.lib }
}
proc rc {} {
  source $::pdk/setRC.tcl
  # Before routing every wire counts as one of this layer.  The kit takes metal3, but where resistance
  # matters, in long wires, the router uses metal4 to metal7.
  set_wire_rc -signal -layer metal5
}
proc constraints {} { source $::env(SDC) }
# The database gets its name last: a run that is stopped in here leaves no stage that looks finished.
proc done {stage} {
  write_db $::out/$stage.odb.part
  write_sdc -no_timestamp $::out/$stage.sdc
  file rename -force $::out/$stage.odb.part $::out/$stage.odb
  puts "=== $stage done, [clock format [clock seconds] -format %H:%M:%S]"
  if {$stage in [list [env LAST route] groute]} { exit }   ;# route.tcl is a process of its own
}
proc report {stage} {
  puts "=== timing after $stage"
  report_worst_slack -max
  report_worst_slack -min
  report_tns
  report_design_area
  # violating paths, grouped by the registers or ports at both ends
  foreach p [find_timing_paths -path_delay max -group_path_count 20000 -endpoint_path_count 1 -slack_max 0] {
    set k {}
    foreach e {startpoint endpoint} { lappend k [regsub -all {[0-9]+} [get_property [get_property $p $e] full_name] N] }
    set v [get_property $p slack]
    if {![info exists n($k)]} { set n($k) 0; set w($k) 9 }
    incr n($k)
    if {$v < $w($k)} { set w($k) $v }
  }
  set l {}
  foreach k [array names n] { lappend l [list $w($k) $n($k) $k] }
  foreach x [lrange [lsort -real -index 0 $l] 0 24] { puts "  [format {%7.3f %6d} [lindex $x 0] [lindex $x 1]]  [lindex $x 2]" }
}
# The ports are clocked behind a clock tree like the one of this block.  Only flip-flops and SRAMs count: they are what
# the neighbours are connected to, and thousands of latches behind clock gates would hide them.
proc io_latency {} {
  if {[catch {get_clocks io}]} { return }
  set pins [all_registers -edge_triggered -clock_pins]
  set step [expr {[llength $pins] / 2000 + 1}]
  set sum 0.0
  set n 0
  for {set i 0} {$i < [llength $pins]} {incr i $step} {
    if {![catch {get_property [lindex $pins $i] arrival_max_rise} v] && [string is double -strict $v] && $v < 3} {
      set sum [expr {$sum + $v}]
      incr n
    }
  }
  if {$n} {
    set_clock_latency [expr {$sum / $n}] [get_clocks io]
    puts "delay of the clock tree: [format %.3f [expr {$sum / $n}]] ns"
  }
}
# Reserve for the steps that follow, through the clock.  -setup_margin would do the same, but it also
# asks for reserve at latches: one that is open when the data arrive has a slack of 0, always.
# The real wires are slower than the estimate: up to the router there are ROUTE_RESERVE ns more.
proc reserve {ns} {
  set_clock_uncertainty -setup [expr {[env UNCERTAINTY 0.05] + [env ROUTE_RESERVE 0.07] + $ns}] [all_clocks]
}
# One big net, such as reset, can hold most of the violations, and repair_timing stops when the sum of all
# gets smaller too slowly.  So it runs again until that is no longer worth it.
proc repair_setup {part} {
  set old 1e9
  for {set i 1} {$i <= [env REPAIRS 6]} {incr i} {
    repair_timing -setup -repair_tns $part
    set tns [expr {abs([total_negative_slack -max])}]
    puts "setup repair $i: worst slack [format %.3f [worst_slack -max]], sum [format %.1f $tns]"
    if {$tns < 0.01 || $tns > 0.95 * $old} { break }
    set old $tns
  }
}
# Where a power stripe ends at the edge of another one, pdngen can put a via there whose cuts lie outside of
# the upper metal.  The stripes have many other vias, so these go.  Below metal5, metal of the SRAMs counts, too.
proc drop_loose_vias {} {
  set n 0
  foreach net [[ord::get_db_block] getNets] {
    if {![$net isSpecial]} { continue }
    array unset metal
    set vias {}
    foreach w [$net getSWires] {
      foreach s [$w getWires] {
        if {[$s isVia]} { lappend vias $s; continue }
        lappend metal([[$s getTechLayer] getName]) [list [$s xMin] [$s yMin] [$s xMax] [$s yMax]]
      }
    }
    foreach s $vias {
      set v [$s getBlockVia]
      if {$v eq "NULL"} { set v [$s getTechVia] }
      set top [[$v getTopLayer] getName]
      if {$top in {metal1 metal2 metal3 metal4}} { continue }
      lassign [$s getViaXY] x y
      set cuts {}
      set pad {}         ;# upper metal: that of the via itself, then the stripes
      foreach c [$v getBoxes] {
        set r [list [expr {$x + [$c xMin]}] [expr {$y + [$c yMin]}] [expr {$x + [$c xMax]}] [expr {$y + [$c yMax]}]]
        if {[[$c getTechLayer] getType] eq "CUT"} { lappend cuts $r }
        if {[[$c getTechLayer] getName] eq $top} { lappend pad $r }
      }
      set loose 0
      foreach c $cuts {
        lassign $c cx0 cy0 cx1 cy1
        set in 0
        foreach m [concat $pad [expr {[info exists metal($top)] ? $metal($top) : {}}]] {
          lassign $m x0 y0 x1 y1
          if {$cx0 >= $x0 && $cx1 <= $x1 && $cy0 >= $y0 && $cy1 <= $y1} { set in 1; break }
        }
        if {!$in} { set loose 1; break }
      }
      if {$loose} { odb::dbSBox_destroy $s; incr n }
    }
  }
  puts "power vias with cuts outside of the upper metal removed: $n"
}
proc connect_power {} {
  add_global_connection -net VDD -inst_pattern .* -pin_pattern {^(VDD|vdd)$} -power
  add_global_connection -net VSS -inst_pattern .* -pin_pattern {^(VSS|gnd)$} -ground
  global_connect
}

# The sRGB tables (vg_gamma_inv, vg_gamma_fwd) are gates with very many wires.  Packed like the rest they
# make spots of 10 um with half as many wires again as anywhere else, where the router starts with very many
# shorts.  So each of their cells keeps a free site on both sides.  This isn't stored in the database: it is
# set again in every run.  Returns the part of the block that is reserved this way.
proc space_tables {} {
  set b [ord::get_db_block]
  set l {}
  foreach i [$b getInsts] {
    if {[regexp {g_(inv|fwd)[/_.]} [string map {\\ {}} [$i getName]]]} { lappend l [$i getName] }
  }
  if {![llength $l]} { return 0.0 }
  set_placement_padding -instances [get_cells $l] -left 1 -right 1
  set r [$b getCoreArea]
  set u [expr {double([$b getDbUnitsPerMicron])}]
  set part [expr {[llength $l] * 2 * 0.19 * 1.4 / (([$r xMax] - [$r xMin]) / $u * ([$r yMax] - [$r yMin]) / $u)}]
  puts "[llength $l] cells of the sRGB tables with space beside them, [format %.1f [expr {100 * $part}]] % of the block"
  return $part
}

# The data register of a big memory of latches reaches all its words in half a clock.  With more than n
# latches at one bit it gets copies, each for n latches whose words follow each other.
proc split_registers {n} {
  set b [ord::get_db_block]
  set copies 0
  foreach net [$b getNets] {
    if {[$net getITermCount] <= $n} { continue }
    set d [$net getFirstOutput]
    if {$d eq "NULL" || $d eq ""} { continue }
    set r [$d getInst]
    if {![regexp {^DFF_X\d$} [[$r getMaster] getName]] || [[$d getMTerm] getName] ne "Q"} { continue }
    set l {}
    foreach t [$net getITerms] {
      set i [$t getInst]
      if {[string match DLH_X* [[$i getMaster] getName]] && [[$t getMTerm] getName] eq "D" &&
          [regexp {_(\d+)$} [$i getName] - k]} { lappend l [list $k $t] }
    }
    set l [lsort -integer -index 0 $l]
    for {set c 1} {$c * $n < [llength $l]} {incr c} {
      set q [odb::dbNet_create $b [$net getName]_copy$c]
      set x [odb::dbInst_create $b [$r getMaster] [$r getName]_copy$c]
      foreach pin {CK D} { [$x findITerm $pin] connect [[$r findITerm $pin] getNet] }
      [$x findITerm Q] connect $q
      foreach t [lrange $l [expr {$c * $n}] [expr {$c * $n + $n - 1}]] {
        [lindex $t 1] disconnect
        [lindex $t 1] connect $q
      }
      incr copies
    }
  }
  puts "$copies copies of data registers with more than $n latches at one bit"
}

# An SRAM drives long wires badly, and no later step sees it: behind an SRAM there is a latch, and a path
# that ends in an open latch always has a slack of 0.  Outputs with a wire longer than um get a buffer in the
# nearest row of cells, if there is one within um or if that makes the wire of the SRAM shorter by um (there
# are no rows between the SRAMs).  The rest of the net keeps its name.
proc buffer_srams {um} {
  set b [ord::get_db_block]
  set u [$b getDbUnitsPerMicron]
  set n 0
  set far 0
  set away 0
  set rows {}
  foreach r [$b getRows] { set x [$r getBBox]; lappend rows [list [$x xMin] [$x yMin] [$x xMax] [$x yMax]] }
  foreach i [$b getInsts] {
    if {![$i isBlock]} { continue }
    set m [$i getBBox]
    set d [expr {$um * $u}]
    set near {}
    foreach r $rows {
      lassign $r x0 y0 x1 y1
      if {$x1 > [$m xMin] - $d && $x0 < [$m xMax] + $d && $y1 > [$m yMin] - $d && $y0 < [$m yMax] + $d &&
          $x1 - $x0 > 5 * $u} { lappend near $r }
    }
    foreach t [$i getITerms] {
      set net [$t getNet]
      if {![$t isOutputSignal] || $net eq "NULL"} { continue }
      set r [$net getTermBBox]
      set len [expr {double([$r xMax] - [$r xMin] + [$r yMax] - [$r yMin]) / $u}]
      if {$len < $um} { continue }
      set p [$t getBBox]
      set x [expr {([$p xMin] + [$p xMax]) / 2}]
      set y [expr {([$p yMin] + [$p yMax]) / 2}]
      set best [list $d]
      foreach l [list $near $rows] {
        foreach r $l {
          lassign $r x0 y0 x1 y1
          set xx [expr {max($x0, min($x, $x1 - 3 * $u))}]
          set k [expr {abs($xx - $x) + abs($y0 - $y)}]
          if {$k < [lindex $best 0]} { set best [list $k $xx $y0] }
        }
        if {[llength $best] > 1} { break }
        set best [list [expr {($len - $um) * $u}]]
      }
      if {[llength $best] == 1} { incr far; continue }
      if {[lindex $best 0] > $d} { incr away }
      set c [odb::dbInst_create $b [[ord::get_db] findMaster [expr {$len > 300 ? "BUF_X8" : "BUF_X4"}]] sram_out$n]
      set q [odb::dbNet_create $b sram_out${n}_net]
      $t disconnect
      $t connect $q
      [$c findITerm A] connect $q
      [$c findITerm Z] connect $net
      $c setLocation [lindex $best 1] [lindex $best 2]
      $c setPlacementStatus PLACED
      incr n
    }
  }
  puts "$n outputs of SRAMs with a buffer beside the SRAM or, for $away of them, farther away; $far without"
}

# Rows of cells in strips lower than um, between an SRAM and the edge of the block, cannot be reached by the
# power grid: metal7 doesn't cross them.
proc remove_thin_rows {um} {
  set b [ord::get_db_block]
  set d [expr {$um * [$b getDbUnitsPerMicron]}]
  set core [$b getCoreArea]
  set m {}
  foreach i [$b getInsts] {
    if {[$i isBlock]} { set x [$i getBBox]; lappend m [list [$x xMin] [$x yMin] [$x xMax] [$x yMax]] }
  }
  set gone {}
  foreach r [$b getRows] {
    set x [$r getBBox]
    foreach k $m {
      lassign $k x0 y0 x1 y1
      if {[$x xMax] <= $x0 || [$x xMin] >= $x1} { continue }
      if {($y0 >= [$x yMax] && $y0 - [$core yMin] < $d) || ($y1 <= [$x yMin] && [$core yMax] - $y1 < $d)} {
        set at([$x yMin]) 1
        lappend gone [list [$x xMin] [$x yMin] [$x xMax] $r]
        break
      }
    }
  }
  foreach i [$b getInsts] {      ;# the tap cells in them
    if {[$i isBlock]} { continue }
    lassign [$i getLocation] ix iy
    if {![info exists at($iy)]} { continue }
    foreach g $gone { if {[lindex $g 1] == $iy && $ix >= [lindex $g 0] && $ix < [lindex $g 2]} { odb::dbInst_destroy $i; break } }
  }
  foreach g $gone { odb::dbRow_destroy [lindex $g 3] }
  puts "[llength $gone] rows of cells between SRAMs and the edge removed"
}

# ---- start or resume -------------------------------------------------------------------------------
set last ""
foreach s $stages { if {[file exists $out/$s.odb]} { set last $s } }
if {$last eq ""} {
  read_lef $pdk/lef/NangateOpenCellLibrary.tech.lef
  read_lef $pdk/lef/NangateOpenCellLibrary.macro.mod.lef
  foreach m $::env(MACROS) { read_lef $m.lef }
  libs
  read_verilog $::env(NETLIST)
  link_design $top
  constraints
} else {
  libs
  read_db $out/$last.odb
  source $out/[expr {$last eq "route" ? "groute" : $last}].sdc   ;# route.tcl writes no constraints
  # the share of the clock at the ports may have moved since then
  if {[info exists ::env(IO_BUDGET)] && [file exists $::env(IO_BUDGET)]} { source $::env(IO_BUDGET) }
  puts "=== resuming behind $last"
}
rc
# These library cells break the design rules on their own (contact enclosure, metal1 spacing).
# The netlist gets the next size that is clean; no step may bring them back.
set faulty {CLKGATE_X1 CLKGATE_X4  CLKGATE_X2 CLKGATE_X4  OAI221_X4 OAI221_X2}
set_dont_use {TAPCELL_X1 FILLCELL_X* ANTENNA_X1 CLKGATE_X1 CLKGATE_X2 CLKGATETST_X8 OAI221_X4 SDFF_X1 SDFFRS_X1 SDFFRS_X2}
if {$last eq ""} {
  set n 0
  foreach i [[ord::get_db_block] getInsts] {
    set m [[$i getMaster] getName]
    if {[dict exists $faulty $m]} { replace_cell [$i getName] [dict get $faulty $m]; incr n }
  }
  puts "$n cells with design rule errors of their own replaced"
  # ABC builds long chains of buffers for big nets; repair_design builds trees where the loads are
  remove_buffers
  if {!$chip} { split_registers 512 }
}
# a new buffer over an SRAM (or over a block, in the chip) has to move beside it: um / site, um / row
set move {-max_displacement {8000 1000}}
proc todo {stage} { return [expr {[lsearch $::stages $stage] > [lsearch $::stages $::last]}] }

# ---- floorplan ------------------------------------------------------------------------------------
if {[todo floorplan]} {
  source $::env(FLOORPLAN)   ;# die, core, macros {name x y orientation}, pins
  initialize_floorplan -die_area $die -core_area $core -site FreePDK45_38x28_10R_NP_162NW_34O
  source $pdk/make_tracks.tcl
  # names in the floorplan file have no backslashes
  foreach i [[ord::get_db_block] getInsts] {
    if {[[$i getMaster] isBlock]} { set real([string map {\\ {}} [$i getName]]) [$i getName] }
  }
  foreach m $macros {
    lassign $m name x y orient
    place_macro -macro_name $real($name) -location [list $x $y] -orientation $orient -exact
  }
  # No rows in the strips at the left and at the right of the SRAMs: too narrow for the power grid.  Above and
  # below them, where their pins are, there is room for buffers and latches.
  tapcell -distance 120 -tapcell_master TAPCELL_X1 -endcap_master TAPCELL_X1 -halo_width_x 6.2 -halo_width_y 2.8
  if {$chip} { source /scripts/chip.tcl; done floorplan }
  remove_thin_rows 14
}
if {[todo floorplan] && !$chip} {
  connect_power
  set_voltage_domain -name CORE -power VDD -ground VSS
  define_pdn_grid -name grid -voltage_domains CORE -pins metal7
  add_pdn_stripe -grid grid -layer metal1 -width 0.17 -followpins
  add_pdn_stripe -grid grid -layer metal4 -width 0.48 -pitch 28 -offset 2
  add_pdn_stripe -grid grid -layer metal7 -width 1.4 -pitch 30 -offset 2
  add_pdn_connect -grid grid -layers {metal1 metal4}
  add_pdn_connect -grid grid -layers {metal4 metal7}
  if {[llength $macros]} {
    # SRAMs have a ring on metal3 and metal4; hard blocks bring their metal7 stripes
    define_pdn_grid -name sram -voltage_domains CORE -macro -default -halo {2 2 2 2}
    add_pdn_stripe -grid sram -layer metal5 -width 0.93 -pitch 20 -offset 3
    add_pdn_stripe -grid sram -layer metal6 -width 0.93 -pitch 20 -offset 3
    add_pdn_connect -grid sram -layers {metal4 metal5}
    add_pdn_connect -grid sram -layers {metal5 metal6}
    add_pdn_connect -grid sram -layers {metal6 metal7}
  }
  pdngen
  drop_loose_vias
  if {[info commands place_ports] ne ""} { place_ports } else {
    place_pins -hor_layers metal5 -ver_layers metal6
  }
  done floorplan
}

# ---- placement ------------------------------------------------------------------------------------
set tables [expr {$chip ? 0.0 : [space_tables]}]
if {[todo place] && $chip} {
  estimate_parasitics -placement
  report "floorplan"
  repair_design -slew_margin 10 -cap_margin 10 -verbose
  detailed_placement {*}$move
  estimate_parasitics -placement
  report placement
  done place
}
if {[todo place] && !$chip} {
  set_routing_layers -signal metal2-$maxlayer -clock metal4-$maxlayer
  set_macro_extension 2
  buffer_ports   ;# before placement, because the edges of the block can be full of SRAMs
  # no padding for the others: the cells are so small that one site beside each would fill the block
  source $::env(FLOORPLAN)   ;# density, keepout
  if {[info exists keepout]} { create_blockage -region $keepout }
  # The placer chooses its grid for the whole area of the block.  Where most of that is SRAMs, the grid is
  # far too fine for the few cells, and the placer loses its way: the wires get 15 times as long at once.
  set r [[ord::get_db_block] getDieArea]
  set mm2 [expr {double([$r dx]) * [$r dy] / ([[ord::get_db_block] getDbUnitsPerMicron] * 1000.0) ** 2}]
  set grid [expr {$mm2 > 2 ? {-bin_grid_count 512} : $mm2 > 1.5 ? {-bin_grid_count 256} : {}}]
  global_placement -density [env DENSITY [expr {min($density + $tables, 0.8)}]] -timing_driven -routability_driven {*}$grid
  buffer_srams 60
  estimate_parasitics -placement
  repair_design -slew_margin 10 -cap_margin 10
  repair_tie_fanout LOGIC0_X1/Z
  repair_tie_fanout LOGIC1_X1/Z
  detailed_placement {*}$move
  estimate_parasitics -placement
  report placement
  done place
}

# ---- faster cells, buffers ------------------------------------------------------------------------
if {[todo opt]} {
  # the closed part has done its work, and check_placement would reject the tap cells in it
  foreach b [[ord::get_db_block] getBlockages] { odb::dbBlockage_destroy $b }
  estimate_parasitics -placement
  reserve 0.05
  repair_setup [env TNS 100]
  reserve 0
  detailed_placement {*}$move
  if {!$chip} { improve_placement }
  if {$tables > 0} { detailed_placement {*}$move }   ;# improve_placement can use up the space beside a cell
  estimate_parasitics -placement
  check_placement -verbose
  report "timing repair"
  done opt
}

# ---- clock tree -----------------------------------------------------------------------------------
# The clock and the gated clocks with more than n sinks.  A clock gate drives the latches of one word
# without help: thousands of trees with three buffers each push the cells apart, and the delay
# buffers that balance them bring the clock to the SRAMs too late.
proc big_clocks {n} {
  foreach p [all_registers -clock_pins] {
    set net [[[ord::get_db_block] findITerm [get_full_name $p]] getNet]
    if {$net ne "NULL"} { incr sinks([$net getName]) }
  }
  set nets clk
  foreach {net k} [array get sinks] { if {$k > $n && $net ne "clk"} { lappend nets $net } }
  puts "clock trees: [llength $nets] of [array size sinks] nets"
  return $nets
}
# clock.txt: blocks whose clock tree needs something else than the others
proc clock_option {name default} {
  set f [open /scripts/clock.txt]
  foreach l [split [read $f] "\n"] {
    if {[lindex $l 0] eq $::top && [lindex $l 1] eq $name} { set default [lindex $l 2] }
  }
  close $f
  return $default
}
# n buffers in front of the tree of the clock gates (and of the SRAMs, if there are any)
proc delay_gates {n} {
  set block [ord::get_db_block]
  set b [$block findInst clkbuf_0_clk]
  for {set i 0} {$i < $n} {incr i} {
    set new [odb::dbInst_create $block [[ord::get_db] findMaster BUF_X16] gatedelay_$i]
    set net [odb::dbNet_create $block gatedelay_net_$i]
    $net setSigType CLOCK
    $new setSourceType TIMING
    $new setOrient [$b getOrient]
    $new setLocation {*}[$b getLocation]
    $new setPlacementStatus PLACED
    [$new findITerm A] connect [[$b findITerm A] getNet]
    [$new findITerm Z] connect $net
    [$b findITerm A] disconnect
    [$b findITerm A] connect $net
  }
  if {$n} { global_connect; puts "$n buffers in front of the clock gates" }
}
if {[todo cts]} {
  if {!$chip} { repair_clock_inverters }
  clock_tree_synthesis -buf_list {CLKBUF_X3 BUF_X8 BUF_X16} -root_buf BUF_X16 -sink_clustering_enable \
    -apply_ndr none -clk_nets [big_clocks 40] {*}[expr {[clock_option one_tree 0] ? "-no_insertion_delay" : ""}]
  delay_gates [clock_option late_gates 0]
  set_propagated_clock [all_clocks]
  detailed_placement {*}$move
  estimate_parasitics -placement
  repair_clock_nets
  detailed_placement {*}$move
  estimate_parasitics -placement
  # The clock gates have moved to their latches.  The gates in front of them have long wires now, and many
  # are the weakest of their kind.
  repair_design -slew_margin 10 -cap_margin 10
  detailed_placement {*}$move
  estimate_parasitics -placement
  report_clock_skew
  io_latency
  reserve 0.03
  repair_setup 100
  reserve 0
  repair_timing -hold -hold_margin 0.02 -max_buffer_percent [env HOLD_BUFFERS 40]
  detailed_placement {*}$move
  check_placement -verbose
  estimate_parasitics -placement
  report "clock tree"
  done cts
}

# ---- routing: tracks here, wires in route.tcl -----------------------------------------------------
if {[todo groute]} {
  # The clock tree asks for double spacing.  With thousands of small gated clocks that is too much,
  # and the router counts wrongly when it drops the rule of a net in order to remove congestion.
  foreach net [[ord::get_db_block] getNets] {
    if {[$net getNonDefaultRule] ne "NULL"} { $net setNonDefaultRule NULL }
  }
  set_routing_layers -signal metal2-$maxlayer -clock metal4-$maxlayer
  # -resistance_aware: long wires go to the thick layers.  Else a wire of 1 mm can land on metal3,
  # where it is 0.15 ns slower than the steps before have assumed.
  # part of the tracks held back for pins and vias: on metal2 and metal3, and above
  foreach {low high} {0.5 0.25  0.4 0.15  0.3 0.1} {
    set_global_routing_layer_adjustment metal2-metal3 $low
    set_global_routing_layer_adjustment metal4-$maxlayer $high
    set failed [catch {global_route -congestion_iterations 15 -resistance_aware -verbose} message]
    puts "=== global routing, $low and $high of the tracks held back: [expr {$failed ? $message : {no overflow}}]"
    if {!$failed} { break }
  }
  if {$failed} { exit 1 }
  estimate_parasitics -global_routing
  report "global routing"
  if {!$chip && [worst_slack -max] < -0.005} {   ;# open latches have a slack of 0
    # The detours are known now.  Only nets that change are routed again.  That can cost more than the repair gains:
    # then the block stays as it was.
    set was [list [worst_slack -max] [total_negative_slack -max] [worst_slack -min]]
    write_db $out/unrepaired.odb
    reserve 0.02
    repair_setup 100
    reserve 0
    global_route -start_incremental -allow_congestion
    detailed_placement {*}$move
    global_route -end_incremental -congestion_iterations 15 -resistance_aware
    check_placement -verbose
    estimate_parasitics -global_routing
    report "repair behind global routing"
    lassign $was setup sum hold
    set gain [expr {[worst_slack -max] - $setup}]
    if {$gain < -0.002 || ($gain < 0.002 && [total_negative_slack -max] < $sum) || [worst_slack -min] < min($hold, 0)} {
      puts "=== the repair made it worse: back to the state before it"
      puts "worst slack max [format %.2f $setup]"
      puts "worst slack min [format %.2f $hold]"
      puts "tns max [format %.2f $sum]"
      write_sdc -no_timestamp $out/groute.sdc
      file rename -force $out/unrepaired.odb $out/groute.odb
      puts "=== groute done, [clock format [clock seconds] -format %H:%M:%S]"
      exit
    }
    file delete $out/unrepaired.odb
  }
  done groute
}

# ---- results --------------------------------------------------------------------------------------
# The clock tree of the chip lines the blocks up by the clock delay in their models.  There it is the longest one of
# all, latches included.  The timing of the ports holds for the delay that io_latency found, so that one goes in.
proc model_latency {file} {
  set f [open $::out/groute.sdc]
  set ok [regexp {set_clock_latency ([0-9.]+) \[get_clocks \{io\}\]} [read $f] - ns]
  close $f
  if {!$ok} { puts "no clock delay of the ports"; exit 1 }
  set f [open $file]
  set in 0
  set n 0
  foreach l [split [read $f] "\n"] {
    if {[regexp {timing_type : ([a-z_]+);} $l - type]} { set in [string match *_clock_tree_path $type] }
    if {$in && [regsub {values\("[0-9.eE+-]+"\)} $l "values(\"$ns\")" l]} { incr n }
    lappend lines $l
  }
  close $f
  set f [open $file w]
  puts -nonewline $f [join $lines "\n"]
  close $f
  puts "clock delay in the model: $ns ns, $n values"
}
# fillers are placed behind the router, which would need more memory with them
filler_placement {FILLCELL_X32 FILLCELL_X16 FILLCELL_X8 FILLCELL_X4 FILLCELL_X2 FILLCELL_X1}
global_connect
check_antennas -report_file $out/antennas.rpt
define_process_corner -ext_model_index 0 typ
extract_parasitics -ext_model_file $pdk/rcx_patterns.rules
write_spef $out/$top.spef
write_db $out/final.odb
write_def $out/$top.def
write_verilog $out/$top.v
write_verilog -include_pwr_gnd $out/$top.pwr.v
read_spef $out/$top.spef
# The real wires are known now: nothing is held back for them any more (see reserve; groute.sdc has it).
set_clock_uncertainty -setup [env UNCERTAINTY 0.05] [all_clocks]
puts "=== timing after routing, extracted wires"
report_worst_slack -max
report_worst_slack -min
report_tns
report_wns
report_clock_skew
report_checks -path_delay max -fields {slew cap input_pin net fanout} -digits 3
report_checks -path_delay min -fields {slew cap input_pin net fanout} -digits 3
report_check_types -max_slew -max_cap -violators
report_design_area
report_cell_usage
report_power
write_abstract_lef -bloat_occupied_layers $out/$top.lef
write_timing_model $out/$top.lib.part
if {!$chip} { model_latency $out/$top.lib.part }
file rename -force $out/$top.lib.part $out/$top.lib   ;# the sign that everything is there
puts "=== finished"
exit
