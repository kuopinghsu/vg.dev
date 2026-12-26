//==================================================================================================
// File    : vg_rst_sync.sv
// Project : Tessara-VG
// Module  : vg_rst_sync
// Purpose : Reset synchroniser: asynchronous assertion, synchronous release
// Used by : vg_top
//
// rst_n goes low as soon as arst_n does, with or without a clock.  It goes high STAGES rising
// clock edges after arst_n, so all flip-flops of the core leave reset in the same clock.
//
//   arst_n  __/~~~~~~~~~~~~~~~~        STAGES = 2; arst_n may change at any time
//   clk     _/~\_/~\_/~\_/~\_
//   rst_n   _________/~~~~~~~~
//
// Only meta[0] can become metastable; it has a whole clock to settle before the next flip-flop
// samples it.
// For silicon replace the chain by the synchroniser cell of the library.  Timing: false path to
// the asynchronous clear pins from arst_n; recovery and removal are checked from rst_n.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_rst_sync #(
  parameter int STAGES = 2  // flip-flops, at least 2
) (
  input  logic clk,
  input  logic arst_n,  // from outside, asynchronous
  output logic rst_n    // to the core
);

  if (STAGES < 2) begin : g_err
    $error("vg_rst_sync: STAGES must be at least 2");
  end

  // keeps FPGA tools from moving, merging or retiming the chain
  (* ASYNC_REG = "TRUE" *) logic [STAGES-2:0] meta;

  always_ff @(posedge clk or negedge arst_n)
    if (!arst_n) begin
      meta  <= '0;
      rst_n <= 1'b0;
    end else begin
      meta  <= (STAGES - 1)'({meta, 1'b1});
      rst_n <= meta[STAGES-2];
    end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK_NR(a_assert, !arst_n |-> !rst_n, "the core runs although reset is active")
  `VG_CHK_NR(a_release, $rose(rst_n) |-> $past(arst_n, STAGES - 1), "reset ends too early")
`endif
endmodule
