//==================================================================================================
// File    : vg_sram.sv
// Project : Tessara-VG
// Module  : vg_sram
// Purpose : SRAM with one read and one write port, behavioural model
// Used by : vg_top
//
// Every SRAM of the core is an instance of this module in vg_top.  For silicon, put the macros
// of the process here (or in vg_top), selected by the parameters.
//
//   read    data is valid one clock after re and stays until the next re
//   write   the bits with wm = 1; with MASK = 0 the whole word, wm is not used
//   both    the core never uses data read from a word that is written in the same clock, so any
//           behaviour of the macro is fine.  With VG_SRAM_CHECK defined the model returns wrong
//           data in that case, to prove it in simulation.
//
// There is no reset: the contents are undefined until written.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_sram #(
  parameter  int W         = 8,         // bits per word
  parameter  int D         = 16,        // words
  parameter  bit MASK      = 1'b0,      // 1: write enable per bit (wm)
  // Hint for macros: ra and re arrive late in the clock, rd is only stored.  No effect here.
  parameter  bit ADDR_LATE = 1'b0,
  localparam int AW        = $clog2(D)  // bits of an address
) (
  input  logic          clk,  // both ports
  input  logic          we,   // write enable
  input  logic [AW-1:0] wa,   // write address
  input  logic [ W-1:0] wm,   // bits to write
  input  logic [ W-1:0] wd,   // write data
  input  logic          re,   // read enable
  input  logic [AW-1:0] ra,   // read address
  output logic [ W-1:0] rd    // read data, registered
);
  logic [W-1:0] mem[D];
  if (MASK) begin : g_mask
    always_ff @(posedge clk) if (we) mem[wa] <= (mem[wa] & ~wm) | (wd & wm);
  end else begin : g_word
    always_ff @(posedge clk) if (we) mem[wa] <= wd;
    wire unused = &{1'b0, wm};
  end
`ifdef VG_SRAM_CHECK
  always_ff @(posedge clk) if (re) rd <= we && wa == ra ? ~mem[ra] : mem[ra];
`else
  always_ff @(posedge clk) if (re) rd <= mem[ra];
`endif

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK_NR(a_write, we |-> int'(wa) < D, "write address behind the last word")
  // a read behind the last word is legal, if nobody uses the data: the users check that
`endif
endmodule
