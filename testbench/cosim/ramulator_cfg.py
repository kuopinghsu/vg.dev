"""ramulator_cfg.py - the memory of ddr5.h for Ramulator 2.  ramulator.sh exports it to YAML files with

  python3 -m ramulator export ramulator_cfg.py -o FILE      environment: MT, BITS (32, 16), KIND

KIND ramulator: requests to open pages go first, like in ddr5.h.  ramulator_ready: the oldest request whose
next command is allowed now goes first, even if it closes a page that others still want.  ddr4, lpddr5: like
ramulator, with these memories.
"""
import os

import ramulator as r

mt, bits, kind = os.environ["MT"], int(os.environ["BITS"]), os.environ["KIND"]
if kind == "ddr4":
    dram = r.dram.DDR4(org_preset="DDR4_16Gb_x16", timing_preset=f"DDR4_{mt}AA", channel_width=bits)
elif kind == "lpddr5":
    dram = r.dram.LPDDR5(org_preset="LPDDR5_16Gb_x16", timing_preset=f"LPDDR5_{mt}")
else:
    dram = r.dram.DDR5(org_preset="DDR5_16Gb_x16", timing_preset=f"DDR5_{mt}B", channel_width=bits)
ctrl = (r.controller.LPDDR5 if kind == "lpddr5" else r.controller.GenericDDR)(
    dram=dram,
    scheduler=r.scheduler.FRFCFS() if kind == "ramulator_ready" else r.scheduler.FRFCFSRowHit(),
    refresh_manager=r.refresh_manager.AllBank(),
    row_policy=r.row_policy.Open(),
    addr_mapper=r.addr_mapper.PassThroughAddrMapper(),          # ramulator.cpp gives bank, row and column
    read_buffer_size=64, write_buffer_size=64)
r.Simulation(r.frontend.External(clock_ratio=1),
             r.memory_system.GenericDRAM(clock_ratio=1, controllers=[ctrl], channel_mapper=r.channel_mapper.PassThroughChannelMapper()))
