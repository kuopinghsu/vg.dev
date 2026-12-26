# Synthesis and layout in 45 nm

This folder takes `rtl/` to a layout: SRAM macros, synthesis, place and route, design rule check, and a
report with timing, area, gate count and a picture. All tools are open source and run in Docker.

| | |
|---|---|
| Process | FreePDK45, a free 45 nm kit for teaching and research. It can't be manufactured. |
| Cells | Nangate 45 nm Open Cell Library, typical corner: 1.1 V, 25 °C |
| SRAMs | OpenRAM, FreePDK45 |
| Tools | Yosys with slang and ABC, OpenROAD, OpenSTA, KLayout |
| Goal | 500 MHz (2.0 ns, of which 0.05 ns are kept for clock uncertainty) |

## Use

```bash
make -C syn docker     # build the image, once
make -C syn all        # everything; many hours
```

Or step by step. Every step starts where an interrupted one stopped.

| Step | What it does | Result in `syn/build` |
|---|---|---|
| `ram` | SRAM macros with OpenRAM. Only runs if `syn/lib` is missing | `../lib` |
| `synth` | gates; modules that didn't change come from a cache | `synth/out` |
| `split` | blocks, their places, their share of the clock period. Starts anew if the netlist or its scripts have changed, and then deletes the old layouts | `blocks` |
| `pnr`, `pnr-<block>`, `pnr-top` | place and route: the blocks, then the chip | `blocks/<block>/out` |
| `budget` | new shares of the clock period, from the placed blocks; `pnr` calls it | `blocks/<block>/budget.tcl` |
| `sta` | timing of the whole chip | `sta` |
| `drc` | layouts (GDS) and design rules | `blocks/<block>/out`, `drc` |
| `report` | the tables and pictures | `report` |

Variables: `PERIOD` (ns), `CPUS` and `MEM` (limits of one container), `NAME` (its name), `LAST` (last stage
of place and route: `floorplan place opt cts groute route`). A block needs up to 4 GB of memory,
`split` 8 GB.

`syn/build` is not part of the repository, `syn/lib` is: so nobody has to run OpenRAM again. To make
the macros again, delete `syn/lib` and run `make -C syn ram`.

## How it works

### SRAMs

`ram/macros.txt` lists five macros with one read and one write port. `ram/vg_sram_45.sv` replaces
`rtl/vg_sram.sv` and builds the memories of `vg_top` from them. Memories with a write enable per bit or
with up to 32 words are latches, because OpenRAM can't make them.

OpenRAM needed corrections, which `ram/gen.sh` and `ram/views.py` make:

- two shapes in the layout that broke the design rules (width of a via2, a step in metal3)
- blockages in the LEF file that let the router run wires over the macro's own
- limits for load and slope in the Liberty file, and its slope thresholds (30 and 70 %)
- signal pins that lie on the 5 nm grid of the router: they grow by less than 5 nm on a side

An OpenRAM macro drops its read data with the next rising edge of its clock, although the Liberty file
doesn't say so. The latches behind the macros in `vg_sram_45.sv` hold the data. `ram/test_sram.sh` compares
all sizes with the model in `rtl/`.

### Synthesis

`scripts/synth.py` maps every module on its own, first with a small recipe and, if the module is too slow, with
two fast ones. FIFOs become latches with a clock gate per word, which take less than half the area of
flip-flops. The script stops if the enable of a latch also reaches its data.

### Blocks

The chip has 2.8 million cells. An ordinary computer can't route that as a whole, so
`scripts/partition.py` cuts it into 27 blocks of up to 173,000 cells:

1. `scripts/blocks.txt` names the units of each block.
2. Big units are cut again where the fewest wires cross. A wire with little slack counts up to 3000 times, so
   slow paths stay in one block.
3. `scripts/floorplan.py` places the blocks. `--search` looks for a better arrangement and writes `chip.txt`.
   A line `border A B um` there gives a block with very many wires more room at the cost of its right neighbour.
   `middle A um` limits the height between the rows of SRAMs in block A, and `swap A X Y` exchanges two of its
   SRAMs, both for slow paths that start or end at an SRAM: a block with much free space would else have its
   SRAMs far from the logic. `beside A left` (or `right`) puts all SRAMs of block A at that side.
4. `scripts/budget.py` gives every port its share of the clock period. A block gets time for its gates and
   0.4 ns more for wires and port buffers, so a block that only passes a signal on has enough as well.
   `later PORTS ns` in `chip.txt` corrects a share by hand: the block that drives these ports gets more time and
   the block behind them less, or the other way round if the number is negative. Run the script again after a change.
   Before placement the shares rest on estimates without wires. Behind placement and repair `make budget` sets them
   again from the real places and buffers.

### Place and route

`scripts/pnr.tcl` and `scripts/route.tcl` do the work for a block and for the chip. In the blocks wires use metal2 to metal7.
The chip connects the blocks in the channels between them and on metal8 to metal10.

The sRGB tables are gates with very many wires. Their cells keep a free site on both sides (`space_tables` in
`pnr.tcl`), or they make spots with half as many wires again as anywhere else, where the router starts with
very many shorts.
A data register that feeds more than 512 latches at one bit gets copies (`split_registers`), because its
data has only half a clock to reach them.
SRAM outputs with a wire longer than 60 um get a buffer in the nearest row of cells (`buffer_srams`), because an
SRAM drives long wires badly.
A free part of a block above its SRAMs (`middle` in `chip.txt`) is closed to cells.

The clock gets a tree, and so does every gated clock with more than 40 latches; the many small ones are driven
by their clock gate alone. The tree moves clock gates to their latches, which leaves long wires in front of them, so slow
signals are repaired once more behind it. Global routing first holds back half of the tracks on metal2 and metal3 and a quarter
above. If the wires don't fit, it tries again with less held back, twice at most. A block that is too slow
once the detours of its wires are known is repaired again, and the changed nets get new routes. If that makes it slower,
the state before the repair counts. Long wires go to the upper layers, because their resistance decides how fast they are.

`scripts/clock.txt` has settings for blocks whose clock tree needs something else than the others. `one_tree`: by itself
the tool builds one tree for SRAMs and clock gates and another one for flip-flops, and holds one of them back to line them
up. In the big block with 64 SRAMs that missed by 0.1 ns, so there everything hangs on one tree; in two others that gained
0.01 ns, and five more came out the same or slower. `late_gates`: some buffers in front of the clock gates give their
enables more time.

The model of a finished block says how long its clock takes to the flip-flops, and the clock tree of the chip lines the
blocks up by that. The timing of the ports was computed with the same number (`model_latency` in `pnr.tcl`).

Detailed routing makes wires longer than global routing expects, and blocks came out up to 0.15 ns slower than their
estimate. So all steps up to the router keep 0.07 ns of the clock period free (`ROUTE_RESERVE`). The last report, with
extracted wires, doesn't.

Power vias that the power grid leaves without metal on one side are removed (`drop_loose_vias`).

Some library cells break the design rules by themselves (`CLKGATE_X1`, `CLKGATE_X2`, `OAI221_X4` and others). The
flow replaces them or doesn't use them.

### Design rules

`scripts/drc.py` runs the unchanged FreePDK45 rules of KLayout in tiles. Antenna rules are checked by
OpenROAD instead. An SRAM inside a block, or a block inside the chip, counts as checked; everything
around and across it is checked again.

When `scripts/gds.py` writes the layout, it closes notches between a wire and the pin of an SRAM, and fills corners
where two wires meet in less than the smallest width. It only adds metal where that breaks no other rule.
