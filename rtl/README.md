# OpenVG accelerator core, SystemVerilog

The RTL computes the same integers as the C core `sw/cmodel/vg_core.c`: same registers, same
memory contents, same result for every byte. The C core is the reference; change both together.

`docs/datasheet.adoc` describes signals, clock and reset, registers and integration; `make datasheet`
builds `docs/datasheet.pdf` with Docker.

## Structure

```
AXI4-Lite registers (vg_regs)
  -> path front end (vg_fe): fetch, float to fixed, transform, curves to edges
  -> edge store and tile walker (vg_tiler), tiles of 64x8 pixels
  -> rasteriser (vg_raster), 1 to 32 samples per pixel      or coverage resolver (vg_resolve)
  -> dispatch -> mask -> shade -> split (vg_pixel)
       shade: gradients (vg_grad, vg_ramp), images (vg_tex, vg_ewa, vg_cache), colour (vg_color)
  -> blending and destination line cache (vg_rop)
  -> memory interface (vg_axi), one 128-bit AXI4 master
```

`vg_core.sv` connects the units and has a group of ports for every SRAM. `vg_top.sv` connects
`vg_core` to the SRAMs, contains the reset synchroniser (`vg_rst_sync.sv`) and is the block to
integrate. `vg_pkg.sv` holds types and shared
functions, `vg_lib.sv` FIFOs, dividers and roots, `vg_sram.sv` the SRAM model. `vg_rom_pkg.sv` is
generated from the C headers: `python3 rtl/gen_rom_pkg.py > rtl/vg_rom_pkg.sv`.

Parameters of `vg_top` and `vg_core`; illegal values stop the build with a message:

| Parameter | Default | Meaning |
|---|---|---|
| `TC_SIZE` | 16384 | texture cache, bytes; a power of 2 |
| `TC_WAYS` | 4 | ways: 1, 2, 4, 8, 16 |
| `TC_LINE` | 64 | bytes per line: 16, 32, 64, 128 |
| `MC_SIZE`, `MC_WAYS`, `MC_LINE` | 1024, 2, 64 | the same for the mask cache |
| `TC_RD` | 2048 / `TC_LINE` | read data FIFO of the texture cache: lines in flight, 4 to 128 |
| `DST_RD` | 16 | read data FIFO for destination lines, 2 to 128 |
| `RQD` | 4 | read request FIFO |
| `WQD` | 16 | write address and write data FIFOs, in lines of 64 bytes |
| `EAW` | 12 | 2^EAW edges on the chip; larger shapes go through the edge buffer in memory |
| `LANES` | 16 | samples per clock and edge in the rasteriser: 8, 16, 32 |
| `RST_STAGES` | 2 | flip-flops of the reset synchroniser, at least 2 (`vg_top` only) |

The texture cache always has 4 banks, so it has `TC_SIZE / (4 x TC_WAYS x TC_LINE)` sets, at least 2.
The results don't depend on any of these parameters.

## SRAMs

The large memories are outside of `vg_core`. All have one read and one write port and the same signals:
`we wa wd` write, `re ra rd` read. Data is valid one clock after `re` and must stay until the next `re`.
The core never uses data that it reads from a word written in the same clock, so any macro will do; the
simulation returns wrong data in that case to prove it (`VG_SRAM_CHECK`).

With the default parameters, 215 KB in total:

| Ports | Contents | SRAMs | Words x bits | Kbit | |
|---|---|---|---|---|---|
| `tct_*` | texture cache tags | 4 | 16 x 104 | 6.5 | write enable per way |
| `tcd_*` | texture cache lines | 4 | 64 x 512 | 128.0 |  |
| `mct_*` | mask cache tags | 1 | 8 x 52 | 0.4 | write enable per way |
| `mcd_*` | mask cache lines | 1 | 16 x 512 | 8.0 |  |
| `edg_*` | edges | 1 | 4096 x 125 | 500.0 |  |
| `lnk_*` | links of the edge lists | 1 | 4096 x 21 | 84.0 |  |
| `wnd_*` | winding deltas | 64 | 512 x 16 | 512.0 | one per sample, two buffers |
| `stp_*` | gradient stops as written | 1 | 2064 x 33 | 66.5 |  |
| `rmp_*` | gradient intervals | 2 | 258 x 667 | 336.1 | two copies: two reads per clock |
| `dst_*` | destination lines | 2 | 16 x 512 | 16.0 | write enable per bit |
| `reg_*` | register copy for reading back | 1 | 2048 x 32 | 64.0 |  |

To use macros, replace the contents of `vg_sram.sv`, or connect them to `vg_core` in place of `vg_top`.
FIFOs, delay lines, the list heads of the edge store, and the valid bits and ages of the caches stay
inside the core as registers.

## Memory interface

`vg_axi.sv` joins 6 read and 3 write clients on one AXI4 master. A read request waits in a FIFO of `RQD`
entries and is only sent when the client's read data FIFO has room, so read data is never held up.
A cache line is one burst: 1 to 8 beats of 16 bytes. Written lines wait in FIFOs of `WQD` entries.

| Clocks per pixel | `WQD` 4 | 8 | 16 | 32 |
|---|---|---|---|---|
| solid, opaque | 0.33 | 0.30 | 0.25 | 0.25 |
| solid, 4 samples per pixel | 1.23 | 1.13 | 1.00 | 1.00 |

0.25 is the limit of a 128-bit bus with 4 bytes per pixel. The depth of the read request FIFO makes no
difference in simulation, where the memory accepts a request in every clock.

## Texture cache

By default 16 KB, 4 banks, 4-way, least recently used line replaced. Neighbouring rows and neighbouring
lines are in different banks, so a bilinear footprint takes one clock. A miss doesn't stop the pipeline:
the pixel waits in a queue of 128 while later pixels are looked up, and up to 32 lines are on
their way from memory. Every draw starts with an empty cache, so software never has to flush it.
Bit 0 of register `0x310` switches the cache off, for measurements.

Clocks per pixel / texture bytes read per pixel, one parameter changed at a time:

| Bilinear image | default | 4 KB | 32 KB | 1 way | 2 ways | 16-byte lines | 32-byte lines | 128-byte lines |
|---|---|---|---|---|---|---|---|---|
| 1:1 | 1.22 / 4.0 | 1.22 / 4.0 | 1.22 / 4.0 | 1.22 / 4.0 | 1.22 / 4.0 | 1.22 / 4.0 | 1.22 / 4.0 | 1.22 / 4.5 |
| rotated 30° | 1.22 / 7.6 | 1.22 / 8.7 | 1.22 / 6.2 | 1.58 / 20.2 | 1.28 / 11.3 | 1.22 / 4.4 | 1.22 / 5.0 | 1.35 / 12.8 |
| rotated 90° | 1.54 / 12.0 | 4.60 / 68.5 | 1.54 / 12.0 | 3.26 / 47.0 | 1.56 / 13.4 | 1.22 / 4.1 | 1.22 / 4.2 | 2.12 / 24.5 |
| reduced 2x | 1.67 / 21.6 | 1.86 / 24.6 | 1.62 / 20.8 | 2.40 / 33.2 | 2.10 / 28.5 | 1.38 / 17.0 | 1.48 / 18.5 | 2.17 / 29.6 |

The simulated memory delivers short bursts as fast as long ones. Real DRAM doesn't, which costs lines
of 16 and 32 bytes part of their lead.

Clocks per pixel, 256x192 pixels, RGBA8888, 40 clocks memory latency (`make -C testbench/cosim perf`):

| Job | Cache on | Cache off | Texture bytes per pixel, on / off |
|---|---|---|---|
| image 1:1 | 1.22 | 4.32 | 4.0 / 64 |
| image rotated 30°, bilinear | 1.22 | 8.82 | 7.6 / 136 |
| image rotated 90°, bilinear | 1.54 | 6.76 | 12.0 / 103 |
| image reduced 2x, bilinear | 1.67 | 8.82 | 21.6 / 136 |
| image in perspective, bilinear | 2.01 | 8.82 | 2.7 / 136 |
| image rotated 30°, best quality | 3.59 | 16.08 | 8.3 / 252 |
| image reduced 3x, best quality | 8.06 | 29.20 | 22.2 / 462 |

| Job without texture | Clocks per pixel |
|---|---|
| solid, opaque | 0.25 |
| solid, translucent | 1.01 |
| linear gradient | 1.08 |
| radial gradient | 2.10 |

With a memory latency of 120 clocks the numbers with the cache on grow by about 11 % at most.

## Rules for software

- Don't write registers while the core is busy, and write whole 32-bit words.
- After reset the core accepts register accesses after 2048 clocks; until then the bus waits.
- An AXI error response (SLVERR, DECERR) stops the operation: the core finishes the open transactions,
  sets the error bits in `STATUS` and `IRQ_STATUS` (31 and 30) and raises `irq`. Registers keep their values.
- Set the coverage buffer to 0 after a reset, and after an error in an operation that uses it.
- `IMAGE_MODE` takes 0, 1, 2 (normal, multiply, stencil), which is what the driver writes, not the
  `VGImageMode` values that the comment in `vg_reg.h` mentions.
- Ramp stops (`0x2000` and up) are write-only.

## Tests

Run from the top folder:

```bash
make rtl-check                       # lint, unit tests, examples, random tests (1 to 2 min)
make rtl-configs                     # random tests on 5 other sizes of caches, FIFOs and edge store (about 1 min)
make rtl-test TEST=A10101            # one CTS test on the C model and on the RTL
make rtl-test TEST="A1 G2" CFG="1 6" # all tests whose IDs begin with A1 or G2, configs 1 and 6
make rtl-cts                         # all CTS tests on all 48 configs (one to two hours)
```

`rtl-test` and `rtl-cts` run the CTS once on the C model and once on the RTL alone and compare the
answer files byte for byte, without the limits of the CTS. For a difference they name the test, the
draw and the pixel. Add `JOBS=n` for the number of processes.

While they run, a terminal shows the tests done, the elapsed and the remaining time, the current
config and the number of different files; a log file gets such a line every minute. Results are in
`build/rtl/cosim/cts_run1` (`cts_run2` for a second run at the same time). Ctrl-C stops a run.

Every target takes other parameters, for example `make rtl-test TEST=I VG_PARAMS="-GTC_LINE=32"`.

`testbench/cosim` links any program that uses the C model with the simulated RTL instead; see the
top of `vg_sim.cpp` for memory latency, bus stalls, resets and bus errors during operations, statistics
and waveforms.

## Not done yet

The code is linted and simulated with Verilator only. It hasn't been synthesised, so clock
frequency and area are unknown.
