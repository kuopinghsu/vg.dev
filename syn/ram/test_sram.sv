//==================================================================================================
// File    : test_sram.sv
// Project : Tessara-VG
// Module  : test_sram, test_one
// Purpose : Random reads and writes: vg_sram_45.sv (here vg_sram_syn) must behave like rtl/vg_sram.sv
//
// Run by test_sram.sh for all shapes of memories in vg_top.  A word is never read in the clock in
// which it is written: the core does not use the data of such a read.
//==================================================================================================

module test_sram;
  // The macro models use delays of 1 and 3 units: a slow clock.
  logic        clk = 1'b0, init = 1'b1;  // init: write all words
  logic [31:0] bad, reads;
  int          clocks = 0;
  always #10 clk = !clk;
  always @(posedge clk) begin
    clocks <= clocks + 1;
    init <= clocks < 4200;
    if (clocks == 4200 + `CLOCKS) begin
      $display("SRAM macros: %0d reads, %0d wrong clocks", reads, bad);
      $finish;
    end
  end
  localparam int N = 11;
  logic [N-1:0][31:0] b, r;
  test_one #(104, 16, 1'b1) u0 (.clk, .init, .bad(b[0]), .reads(r[0]));   // texture cache tags
  test_one #(512, 64, 1'b0) u1 (.clk, .init, .bad(b[1]), .reads(r[1]));   // texture cache lines
  test_one #(52, 8, 1'b1) u2 (.clk, .init, .bad(b[2]), .reads(r[2]));     // mask cache tags
  test_one #(512, 16, 1'b0) u3 (.clk, .init, .bad(b[3]), .reads(r[3]));   // mask cache lines
  test_one #(125, 4096, 1'b0) u4 (.clk, .init, .bad(b[4]), .reads(r[4])); // edges
  test_one #(21, 4096, 1'b0, 1'b1) u5 (.clk, .init, .bad(b[5]), .reads(r[5]));  // links
  test_one #(16, 512, 1'b0) u6 (.clk, .init, .bad(b[6]), .reads(r[6]));   // winding deltas
  test_one #(33, 2064, 1'b0) u7 (.clk, .init, .bad(b[7]), .reads(r[7]));  // gradient stops
  test_one #(667, 258, 1'b0) u8 (.clk, .init, .bad(b[8]), .reads(r[8]));  // stop intervals
  test_one #(512, 16, 1'b1) u9 (.clk, .init, .bad(b[9]), .reads(r[9]));   // destination lines
  test_one #(32, 2048, 1'b0) ua (.clk, .init, .bad(b[10]), .reads(r[10])); // register copy
  always_comb begin
    bad = '0;
    reads = '0;
    for (int i = 0; i < N; i++) begin
      bad += b[i];
      reads += r[i];
    end
  end
endmodule

module test_one #(
  parameter  int W    = 8,
  parameter  int D    = 16,
  parameter  bit MASK = 1'b0,
  parameter  bit LATE = 1'b0,
  localparam int AW   = $clog2(D)
) (
  input  logic        clk,
  input  logic        init,
  output logic [31:0] bad,
  output logic [31:0] reads
);
  logic          we = 1'b0, re = 1'b0, any = 1'b0;
  logic [AW-1:0] wa = '0, ra = '0, cnt = '0;
  logic [W-1:0]  wm = '1, wd = '0, q0, q1;
  vg_sram #(.W(W), .D(D), .MASK(MASK)) u_ref (.clk, .we, .wa, .wm, .wd, .re, .ra, .rd(q0));
  vg_sram_syn #(.W(W), .D(D), .MASK(MASK), .ADDR_LATE(LATE)) u_dut (.clk, .we, .wa, .wm, .wd, .re, .ra, .rd(q1));

  function automatic logic [W-1:0] rnd();
    logic [W+31:0] v;
    for (int i = 0; i < W; i += 32) v[i +: 32] = $urandom;
    return W'(v);
  endfunction

  initial {bad, reads} = '0;
  always_ff @(posedge clk) begin
    logic [AW-1:0] a, b;
    logic          x, y;
    a = AW'($urandom % D);
    // often the word just written, or a neighbour
    b = $urandom % 4 == 0 ? wa : $urandom % 4 == 0 && int'(ra) + 1 < D ? ra + 1'b1 : AW'($urandom % D);
    x = $urandom % 2 == 0;
    y = $urandom % 3 != 0;
    if (init) begin
      we <= 1'b1;
      wa <= cnt;
      wm <= '1;
      cnt <= int'(cnt) == D - 1 ? '0 : cnt + 1'b1;
      re <= 1'b0;
    end else begin
      we <= x;
      wa <= a;
      wm <= MASK ? rnd() : '1;
      re <= y && !(x && a == b);
      ra <= b;
    end
    wd <= rnd();
    if (re) any <= 1'b1;
    if (re) reads <= reads + 1;
    // compared in every clock: the data must also be kept while re is 0
    if (any && q0 !== q1) begin
      if (bad == 0) $display("%0d x %0d mask %b: %h, expected %h", D, W, MASK, q1, q0);
      bad <= bad + 1;
    end
  end
endmodule

// Clock gate of the cell library: E is taken while CK is low.
module CLKGATE_X1 (
  input  logic CK,
  input  logic E,
  output logic GCK
);
  logic q;
  always_latch if (!CK) q = E;
  // As in the cell, GCK follows CK a little later: flip-flops on CK still see the old data.
  assign #1 GCK = CK && q;
endmodule

// Latch of the cell library: open while G is high.
module DLH_X1 (
  input  logic G,
  input  logic D,
  output logic Q
);
  always_latch if (G) Q = D;
endmodule
