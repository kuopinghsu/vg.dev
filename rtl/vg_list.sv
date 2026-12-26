//==================================================================================================
// File    : vg_list.sv
// Project : Tessara-VG
// Module  : vg_list
// Purpose : Command list: register writes that the core reads from memory
// Used by : vg_core
// C model : none; a list has the same effect as its writes, one after the other
//
// An entry has two 32-bit words, the register address and the value; 8 entries make a memory line.
// The entries go to the registers in order, one per clock.  A write that has to wait for the
// registers (see vg_regs) stops the list, so operations need no other synchronisation.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_list
  import vg_pkg::*;
#(
  parameter int LINES = 4  // lines in flight; vg_axi has room for them
) (
  // clock and reset
  input  logic           clk,
  input  logic           rst_n,
  // control
  input  logic           start,  // take addr and n
  input  logic [LAW-1:0] addr,   // first line
  input  logic [   31:0] n,      // number of entries
  input  logic           halt,   // stop: deliver nothing more
  output logic           busy,
  // memory
  output logic           rq_v,
  input  logic           rq_r,
  output logic [LAW-1:0] rq_a,
  input  logic           rs_v,
  output logic           rs_r,
  input  logic [ LW-1:0] rs_d,
  // register writes
  output logic           w_v,
  input  logic           w_r,
  output logic [   14:0] w_a,
  output logic [   31:0] w_d
);

  localparam int CW = $clog2(LINES) + 1;
  logic [LAW-1:0] la;  // next line to request
  logic [   29:0] nl;  // lines still to request
  logic [ CW-1:0] credit;  // lines that may be requested
  logic [   31:0] left;  // entries not read from their line yet
  logic [    2:0] ix;  // entry inside the line
  logic c_v, c_r, o_v;

  assign rq_v = nl != 0 && credit != 0;
  assign rq_a = la;
  assign c_v  = rs_v && left != 0;
  assign rs_r = left == 0 || (c_r && (ix == 3'd7 || left == 32'd1));
  assign busy = left != 0 || nl != 0 || credit != CW'(LINES) || o_v;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      la     <= '0;
      nl     <= '0;
      credit <= CW'(LINES);
      left   <= '0;
      ix     <= '0;
    end else if (start) begin
      la   <= addr;
      nl   <= {1'b0, n[31:3]} + 30'(n[2:0] != 0);
      left <= n;
      ix   <= '0;
    end else begin
      if (rq_v && rq_r) begin
        la <= la + 1'b1;
        nl <= nl - 1'b1;
      end
      credit <= credit - CW'(rq_v && rq_r) + CW'(rs_v && rs_r);
      if (c_v && c_r) begin
        ix   <= ix + 1'b1;
        left <= left - 1'b1;
      end
    end

  // The choice of the entry ends in a register; the registers' decoder starts from one.
  wire  [63:0] e = rs_d[{ix, 6'd0}+:64];
  logic        unused;

  vg_cut #(
    .W(47)
  ) u_o (
    .clk,
    .rst_n,
    .vi(c_v),
    .ri(c_r),
    .d ({e[14:0], e[63:32]}),
    .vo(o_v),
    .ro(w_r && !halt),
    .q ({w_a, w_d})
  );
  assign w_v    = o_v && !halt;
  assign unused = &{1'b0, e[31:15]};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_start, start |-> !busy, "a list starts while another one is read")
  `VG_CHK(a_credit, credit <= CW'(LINES), "more free lines than there are")
  `VG_CHK(a_left, c_v && c_r |-> left != 0, "an entry too many")
  `VG_CHK(a_line, rs_v |-> credit != CW'(LINES), "a line that nobody has asked for")
  `VG_HOLD(a_rq, rq_v, rq_r, rq_a)
  // a register write waits until it is taken; only a bus error withdraws it
  `VG_CHK(a_write, $past(w_v && !w_r) && !halt |-> w_v && $stable({w_a, w_d}), "a write is lost")
  // each entry gives one register write
  `VG_BALANCE(a_entries, ck_n, start ? 48'(n) : 48'd0, w_v && w_r, !busy)
`endif
endmodule
