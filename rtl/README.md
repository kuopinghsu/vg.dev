# OpenVG accelerator core, SystemVerilog

The RTL computes the same integers as the C core `sw/cmodel/vg_core.c`: same registers, same
memory contents, same result for every byte. The C core is the reference; change both together.

## Structure

```
AXI4-Lite registers (vg_regs)
  -> path front end (vg_fe): fetch, float to fixed, transform, curves to edges
  -> edge store and tile walker (vg_tiler), tiles of 64x8 pixels
  -> rasteriser (vg_raster), 1 to 32 samples per pixel      or coverage resolver (vg_resolve)
  -> dispatch -> mask -> shade -> split (vg_pixel)
       shade: gradients (vg_grad, vg_ramp), images (vg_tex, vg_ewa, vg_cache), colour (vg_color)
  -> blending and destination line cache (vg_rop)
  -> memory hub (vg_mem), one 128-bit AXI4 master
```

`vg_top.sv` connects the units, `vg_pkg.sv` holds types and shared functions, `vg_lib.sv` FIFOs,
RAMs, dividers and roots. `vg_rom_pkg.sv` is generated from the C headers by `gen_rom_pkg.py`.

| Parameter of `vg_top` | Default | Meaning |
|---|---|---|
| `EAW` | 12 | 2^EAW edges on the chip; larger shapes go through the edge buffer in memory |
| `LANES` | 16 | samples per clock and edge in the rasteriser |
| `CSW`, `CWAYS` | 4, 4 | texture cache: 4 banks x 2^CSW sets x CWAYS ways x 64 bytes |

## Texture cache

16 KB, 4 banks, 4-way, least recently used line replaced. Neighbouring rows and neighbouring lines
are in different banks, so a bilinear footprint takes one clock. A miss doesn't stop the pipeline:
the pixel waits in a queue of 128 while later pixels are looked up, and up to 32 lines are on
their way from memory. Every draw starts with an empty cache, so software never has to flush it.
Bit 0 of register `0x310` switches the cache off, for measurements.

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
| solid, opaque | 0.33 |
| solid, translucent | 1.01 |
| linear gradient | 1.08 |
| radial gradient | 2.10 |

With a memory latency of 120 clocks the numbers with the cache on grow by about 11 % at most.

## Rules for software

- Don't write registers while the core is busy, and write whole 32-bit words.
- After reset the core accepts register accesses after 2048 clocks; until then the bus waits.
- `IMAGE_MODE` takes 0, 1, 2 (normal, multiply, stencil), which is what the driver writes, not the
  `VGImageMode` values that the comment in `vg_reg.h` mentions.
- Ramp stops (`0x2000` and up) are write-only.

## Tests

Run from the top folder:

```bash
make rtl-check                       # lint, unit tests, examples, random tests (about 25 s)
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

`testbench/cosim` links any program that uses the C model with the simulated RTL instead; see the
top of `vg_sim.cpp` for memory latency, bus stalls, statistics and waveforms.

## Not done yet

The code is linted and simulated with Verilator only. It hasn't been synthesised, so clock
frequency and area are unknown.
