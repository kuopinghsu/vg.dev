//==================================================================================================
// File    : vg_resolve.sv
// Project : Tessara-VG
// Module  : vg_resolve
// Purpose : Turns the coverage buffer into chunks and clears it
// Used by : vg_core
// C model : vgc_resolve() in sw/cmodel/vg_core.c
//
// The coverage buffer holds one 32-bit sample mask per surface pixel.  Shapes drawn in sink mode
// (strokes, for example) are OR-ed into it; a resolve then paints their union in one go.
//
// Lines are read row by row.  Of each line, words with the same mask leave as one chunk, and the
// words that were not zero are written back as zero.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_resolve
  import vg_pkg::*, vg_rom_pkg::*;
(
  // clock and reset
  input  logic                clk,
  input  logic                rst_n,
  // control
  input  logic                start,
  input  draw_t               cfg,     // state of the draw
  // area that may hold coverage: cx0 <= x < cx1, cy0 <= y < cy1
  input  logic   [    XW-1:0] cx0,
  input  logic   [    XW-1:0] cy0,
  input  logic   [    XW-1:0] cx1,
  input  logic   [    XW-1:0] cy1,
  // memory: read
  output logic                rq_v,
  input  logic                rq_r,
  output logic   [   LAW-1:0] rq_a,
  input  logic                rs_v,
  output logic                rs_r,
  input  logic   [    LW-1:0] rs_d,
  // memory: write zeros
  output logic                wq_v,
  input  logic                wq_r,
  output logic   [   LAW-1:0] wq_a,
  output logic   [    LW-1:0] wq_d,
  output logic   [LINE_B-1:0] wq_s,
  input  logic                w_idle,  // all writes are done
  // chunks
  output logic                o_v,
  input  logic                o_r,
  output chunk_t              o_c,
  output logic                busy     // rows, words or writes left
);

  // ---- requests: lines of one row after the other -----------------------------------------------
  // x: pixel of word 0
  typedef struct packed {
    logic [LAW-1:0]       la;  // line address
    logic [15:0]          m;   // words inside the area
    logic [XW-1:0]        y;
    logic signed [XW+1:0] x;
  } r_t;

  logic run, rowv;  // rows left; row address valid
  logic        [XW-1:0] y;
  logic signed [XW+1:0] x;
  logic        [  31:0] ra;  // byte address of pixel (0, y); tiled: of the first row of its tiles
  logic mv, mr, h_v, h_r;  // FIFO of lines on their way
  r_t mi, h;
  logic [4:0] cnt;
  // word at x
  wire [31:0] fa = ra + (cfg.cov_tl ? 32'({x[XW-1:6], y[2:0], x[5:0], 2'b00}) : 32'({x, 2'b00}));
  wire [3:0] w0 = fa[5:2];
  wire signed [XW+1:0] xb = x - (XW + 2)'($signed({1'b0, w0}));

  always_comb begin
    mi.la = fa[31:6];
    mi.y  = y;
    mi.x  = xb;
    for (int k = 0; k < 16; k++) begin
      mi.m[k] = xb + (XW + 2)'(k) >= x && xb + (XW + 2)'(k) < $signed({2'b00, cx1});
    end
  end

  assign mv   = run && rowv && rq_r;
  assign rq_v = run && rowv && mr;
  assign rq_a = mi.la;
  wire                 go = rq_v && rq_r;
  wire signed [XW+1:0] xn = xb + (XW + 2)'(16);  // pixel after this line
  wire                 eol = xn >= $signed({2'b00, cx1});  // last line of the row

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      run  <= 1'b0;
      rowv <= 1'b0;
    end else if (start) begin
      run  <= cx0 < cx1 && cy0 < cy1;
      rowv <= 1'b0;
    end else if (run) begin
      if (!rowv) rowv <= 1'b1;
      else if (go && eol) begin
        rowv <= 1'b0;
        if (y + 1'b1 >= cy1) run <= 1'b0;
      end
    end

  always_ff @(posedge clk)
    if (start) begin
      y <= cy0;
      x <= $signed({2'b00, cx0});
    end else if (run) begin
      if (!rowv) ra <= cfg.cov_addr + 32'(tl_row(cfg.cov_tl, y)) * 32'(cfg.cov_stride);
      else if (go) begin
        x <= eol ? $signed({2'b00, cx0}) : xn;
        if (eol) y <= y + 1'b1;
      end
    end

  vg_fifo #(
    .W($bits(r_t)),
    .D(16)
  ) u_f (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (mv),
    .ri (mr),
    .d  (mi),
    .vo (h_v),
    .ro (h_r),
    .q  (h),
    .cnt
  );

  // ---- words with equal masks leave together ----------------------------------------------------
  logic a_v;  // a line is being worked on
  r_t   a;  // which one
  logic [15:0] nz, eq, nzi;  // words left; words equal to v; words not zero in a new line
  logic [LW-1:0] d;  // the line
  logic [   3:0] fi;  // first word left
  logic [  31:0] v;  // its sample mask
  logic [   5:0] pc;  // samples covered

  always_comb begin
    for (int k = 0; k < 16; k++) nzi[k] = h.m[k] && rs_d[32*k+:32] != 0;
    fi = '0;
    for (int k = 15; k >= 0; k--) begin
      if (nz[k]) fi = 4'(k);
    end
    v = d[{fi, 5'd0}+:32];
    for (int k = 0; k < 16; k++) eq[k] = nz[k] && d[32*k+:32] == v;
    pc = '0;
    for (int k = 0; k < 32; k++) pc += 6'(v[k]);
  end

  wire a_done = nz == 0 || (o_r && (nz & ~eq) == 0);  // this line needs no further clock
  wire wfree = !wq_v || wq_r;  // write register is free
  wire take = h_v && rs_v && (!a_v || a_done) && wfree;
  assign h_r  = take;
  assign rs_r = h_v && (!a_v || a_done) && wfree;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      a_v  <= 1'b0;
      wq_v <= 1'b0;
    end else begin
      if (!a_v || a_done) a_v <= take;
      if (wfree) wq_v <= take && nzi != 0;
    end

  always_ff @(posedge clk) begin
    if (take) begin
      a    <= h;
      d    <= rs_d;
      nz   <= nzi;
      wq_a <= h.la;
      for (int k = 0; k < 16; k++) wq_s[4*k+:4] <= {4{nzi[k]}};
    end else if (a_v && o_r) nz <= nz & ~eq;
  end

  assign wq_d = '0;
  assign o_v = a_v && nz != 0;
  // verilog_format: off
  assign o_c = '{sh: '0, x: XW'(a.x + (XW+2)'($signed({1'b0, fi}))), y: a.y, px: 64'(eq >> fi),
      smp: v,
      cov: cfg.smp_n == 6'd1 ? (WF+1)'(pc) << WF : cfg.smp_n == 6'd4 ? (WF+1)'(pc) << (WF - 2) :
      cfg.smp_n == 6'd8 ? (WF+1)'(pc) << (WF - 3) : (WF+1)'(pc) << (WF - 5)};
  // verilog_format: on
  assign busy = run || h_v || a_v || wq_v || !w_idle;
  wire unused = &{1'b0, cnt, a.la, a.m};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_start, start |-> !busy, "the last area is still in work")
  `VG_CHK(a_max, start |-> cx1 <= XW'(MAX_DIM) && cy1 <= XW'(MAX_DIM), "area is too large")
  `VG_CHK(a_stable, busy |-> $stable({cx0, cy0, cx1, cy1, cfg.cov_addr, cfg.cov_stride, cfg.cov_tl,
                                      cfg.smp_n}), "a register changes")
  `VG_HOLD(a_rq, rq_v, rq_r, rq_a)
  `VG_HOLD(a_wq, wq_v, wq_r, ({wq_a, wq_d, wq_s}))
  `VG_HOLD(a_out, o_v, o_r, o_c)
  `VG_CHK(a_row, o_v |-> o_c.y >= cy0 && o_c.y < cy1, "a row outside of the area")
  `VG_CHK(a_column, o_v |-> o_c.x >= cx0 && o_c.x < cx1 && (o_c.px >> (cx1 - o_c.x)) == 0,
          "a pixel outside of the area")
  `VG_CHK(a_chunk, o_v |-> o_c.px[0] && o_c.smp != 0, "an empty chunk")
  `VG_CHK(a_cover, o_v |-> pc <= cfg.smp_n && o_c.cov <= WONE, "more samples than a pixel has")
  `VG_CHK(a_zero, wq_v |-> wq_s != 0, "a write without bytes")
  `VG_CHK(a_word, a_v && nz != 0 |-> (nz & ~a.m) == 0 && eq != 0, "a word outside of the area")
  `VG_BALANCE(a_lines, ck_line, go, take, !busy)
  // every word with samples leaves in a chunk
  `VG_BALANCE(a_words, ck_word, take ? $countones(nzi) : 0, o_v && o_r ? $countones(eq) : 0, !busy)
  // the lines cover each pixel of the area once
  logic [31:0] ck_px, ck_area;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {ck_px, ck_area} <= '0;
    else if (start) begin
      ck_px   <= '0;
      ck_area <= cx0 < cx1 && cy0 < cy1 ? 32'(cx1 - cx0) * 32'(cy1 - cy0) : '0;
    end else if (go) ck_px <= ck_px + 32'($countones(mi.m));
  `VG_CHK(a_pixels, !run |-> ck_px == ck_area, "pixels of the area are left out")
`endif
endmodule
