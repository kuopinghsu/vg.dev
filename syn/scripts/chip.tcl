# Power grid and ports of the chip, read by pnr.tcl.
# The blocks end at metal7 with horizontal power stripes.  Vertical stripes on metal8 run over the
# whole chip and connect to them; metal9 joins the metal8 stripes.
connect_power
set_voltage_domain -name CORE -power VDD -ground VSS
define_pdn_grid -name grid -voltage_domains CORE -pins metal9
add_pdn_stripe -grid grid -layer metal1 -width 0.17 -followpins
add_pdn_stripe -grid grid -layer metal4 -width 0.48 -pitch 28 -offset 2
add_pdn_stripe -grid grid -layer metal7 -width 1.4 -pitch 30 -offset 2
add_pdn_stripe -grid grid -layer metal8 -width 3.2 -pitch 48 -offset 4
add_pdn_stripe -grid grid -layer metal9 -width 3.2 -pitch 60 -offset 4
add_pdn_connect -grid grid -layers {metal1 metal4}
add_pdn_connect -grid grid -layers {metal4 metal7}
add_pdn_connect -grid grid -layers {metal7 metal8}
add_pdn_connect -grid grid -layers {metal8 metal9}
define_pdn_grid -name block -voltage_domains CORE -macro -default -halo {3 3 3 3}
add_pdn_connect -grid block -layers {metal7 metal8}
pdngen
place_pins -hor_layers metal5 -ver_layers metal6
