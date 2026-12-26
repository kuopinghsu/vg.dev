//==================================================================================================
// File    : vg_raster.sv
// Project : Tessara-VG
// Module  : vg_raster
// Purpose : Sample rasteriser for 64x8 tiles
// Used by : vg_core
// C model : tile(), first_px(), coverage(), scissor_row() in sw/cmodel/vg_core.c
//
// Edge side: for one edge, one pixel row and LANES samples per clock, find the first pixel whose
// sample lies on or right of the edge (first_px() of the C core) and add the edge's direction to a
// winding-delta RAM, one RAM per sample.
// Scan side: running sums of the deltas along each row give the winding number of every sample;
// pixels between two touched columns have the same coverage and leave as one chunk.
// Two delta buffers let the next tile's edges in while a tile is scanned.  That tile may belong to
// the next shape: the end of a tile brings along which columns the shape may paint.
//
//   j_* -> 10 stages: first pixel per sample -> add to buffer A    (swap at the end of a tile)
//          buffer B -> running sum -> fill rule -> coverage -> o_*
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_raster
  import vg_pkg::*, vg_rom_pkg::*;
#(
  parameter int LANES = 16,  // samples per clock: 8, 16, 32
  parameter int WW    = 16   // bits of a winding number
) (
  // clock and reset
  input  logic                              clk,
  input  logic                              rst_n,
  // state of the draw
  input  draw_t                             cfg,
  input  logic   [  31:0][     3:0][XW-1:0] rect,     // scissor: x0 y0 x1 y1 in 0 1 2 3
  // jobs: one edge, row and sample group, or the end of a tile
  input  logic                              j_v,
  output logic                              j_r,
  input  logic                              j_tile,   // end of a tile
  input  edge_t                             j_e,      // edge
  input  logic   [XW-1:0]                   j_y,      // pixel row
  input  logic   [   2:0]                   j_g,      // sample group
  input  logic   [XW-1:0]                   j_x,      // left border of the tile
  input  logic                              j_first,  // first tile of the band: no carry from left
  input  logic   [   5:0]                   j_c0,     // first and last pixel column of the shape
  input  logic   [   5:0]                   j_c1,
  input  logic                              j_new,    // first tile of a shape
  // chunks
  output logic                              o_v,
  input  logic                              o_r,
  output chunk_t                            o_c,
  output logic                              busy,     // a tile is being filled or scanned
  // SRAM: winding deltas, two buffers with one RAM per sample, 8 rows x 64 columns each
  output logic   [   1:0][NSMP-1:0]         wnd_we,
  output logic   [   1:0][NSMP-1:0][   8:0] wnd_wa,
  output logic   [   1:0][NSMP-1:0][WW-1:0] wnd_wd,
  output logic   [   1:0][NSMP-1:0]         wnd_re,
  output logic   [   1:0][NSMP-1:0][   8:0] wnd_ra,
  input  logic   [   1:0][NSMP-1:0][WW-1:0] wnd_rd
);

  localparam int NG = NSMP / LANES, LGW = $clog2(LANES);  // sample groups per pixel
  typedef logic signed [WW-1:0] wn_t;  // winding number

  // ---- sample pattern ---------------------------------------------------------------------------
  // Position of sample s relative to the pixel centre.
  function automatic logic signed [VF:0] sx(input logic [1:0] pat, input logic [4:0] s);
    case (pat)
      2'd0:    return '0;
      2'd1:    return cfg.ns == 1 ? SMP_FASTER_X[s] : SMP_MS4_X[s];
      2'd2:    return SMP_MS32_X[s];
      default: return SMP_BETTER_X[s];
    endcase
  endfunction

  function automatic logic signed [VF:0] sy(input logic [1:0] pat, input logic [4:0] s);
    case (pat)
      2'd0:    return '0;
      2'd1:    return cfg.ns == 1 ? SMP_FASTER_Y[s] : SMP_MS4_Y[s];
      2'd2:    return SMP_MS32_Y[s];
      default: return SMP_BETTER_Y[s];
    endcase
  endfunction

  // ---- edge pipeline ----------------------------------------------------------------------------
  // px * D >= n with D = dy << VF; everything is relative to the tile's left border.
  localparam int NS = 10;  // stages up to the RAM address
  localparam int CW = VW + 2, PW = 2 * CW, TW = PW - VF;
  logic        ce;  // the pipeline advances
  logic [NS:1] v;  // stage is valid

  typedef struct packed {
    logic          tile, first, nw;
    logic [5:0]    c0,   c1;
    logic [2:0]    g;
    logic [XW-1:0] x,    y;
    edge_t         e;
  } job_t;

  typedef struct packed {
    logic          tile, first, nw, up;
    logic [5:0]    c0,   c1;
    logic [2:0]    row,  g;
    logic [XW-1:0] x,    y;
  } ctl_t;

  job_t i_j;  // job at the input of the pipeline
  logic i_v;

  vg_cut #(
    .W($bits(job_t))
  ) u_in (
    .clk,
    .rst_n,
    .vi(j_v),
    .ri(j_r),
    .d ({j_tile, j_first, j_new, j_c0, j_c1, j_g, j_x, j_y, j_e}),
    .vo(i_v),
    .ro(ce),
    .q (i_j)
  );

  ctl_t c[1:NS];  // job in each stage
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) v <= '0;
    else if (ce) v <= {v[NS-1:1], i_v};
  // 1: differences        2, 3: common products, per-sample products   4, 5: per-sample sums
  // 6: numerator, limits  7: range check                               8 .. 10: quotient
  logic signed [CW-1:0] dy[1:6];  // height of the edge
  logic signed [CW-1:0] dx1, ax1, ay1;  // width; centre of column 0 from its upper end
  logic signed [VW-1:0] y0a[1:4], y1a[1:4];  // y range of the edge
  logic signed [VW-1:0] yc1, yc2, yc3;  // centre of the row
  logic signed [PW-1:0] m3a, m3b, n4;  // products; numerator for the pixel centre
  logic signed [TW-1:0] hi6, lo6;  // limits of the numerator: 63 dy, -dy
  // Per lane.  in*: the sample row crosses the edge; z*: result is column 0.
  logic signed [VF:0] sx1[LANES], sy1[LANES], sy2[LANES], sy3[LANES];  // sample position
  logic signed [CW+VF:0] ox3[LANES], oy3[LANES], o4[LANES];  // its share of n
  logic signed [VW:0] syy4[LANES];  // sample row
  logic [LANES-1:0] in5, in6, in7, in8, in9, z7, z8, z9;
  logic signed [   PW-1:0] n5                       [LANES];  // numerator for the sample
  logic signed [   TW-1:0] t6                       [LANES];  // .. (n - 1) >> VF
  logic        [LANES-1:0] inn;  // the delta counts
  logic        [      5:0] pn                       [LANES];  // its column
  logic [CW+5:0] r7[LANES], r8[LANES], r9[LANES];  // remainder
  logic [5:0] q8[LANES], q9[LANES];  // quotient so far
  logic [CW-1:0] d7, d8, d9;  // denominator
  wire signed [VW-1:0] yc = VW'({1'b0, i_j.y, 1'b1, {(VF - 1) {1'b0}}});  // y + 1/2
  localparam logic signed [CW-1:0] HALF = CW'(1) <<< (VF - 1);
  vg_mul #(
    .AW(CW),
    .BW(CW)
  ) u_ma (
    .clk,
    .ce,
    .a(ax1),
    .b(dy[1]),
    .p(m3a)
  );
  vg_mul #(
    .AW(CW),
    .BW(CW)
  ) u_mb (
    .clk,
    .ce,
    .a(ay1),
    .b(dx1),
    .p(m3b)
  );

  always_ff @(posedge clk)
    if (ce) begin
      c[1] <= '{
          tile: i_j.tile,
          first: i_j.first,
          nw: i_j.nw,
          up: i_j.e.up,
          c0: i_j.c0,
          c1: i_j.c1,
          row: i_j.y[2:0],
          g: i_j.g,
          x: i_j.x,
          y: i_j.y
      };
      for (int i = 2; i <= NS; i++) begin
        if (v[i-1]) c[i] <= c[i-1];
      end
      if (i_v && !i_j.tile) begin
        dy[1]  <= CW'(i_j.e.y1) - CW'(i_j.e.y0);
        dx1    <= CW'(i_j.e.x1) - CW'(i_j.e.x0);
        ax1    <= CW'(i_j.e.x0) - HALF - $signed(CW'({i_j.x, {VF{1'b0}}}));
        ay1    <= CW'(yc) - CW'(i_j.e.y0);
        yc1    <= yc;
        y0a[1] <= i_j.e.y0;
        y1a[1] <= i_j.e.y1;
      end
      for (int i = 2; i <= 4; i++) begin
        if (v[i-1]) begin
          y0a[i] <= y0a[i-1];
          y1a[i] <= y1a[i-1];
        end
      end
      for (int i = 2; i <= 6; i++) begin
        if (v[i-1]) dy[i] <= dy[i-1];
      end
      if (v[1]) yc2 <= yc1;
      if (v[2]) yc3 <= yc2;
      if (v[3]) n4 <= m3a + m3b;
      if (v[5]) begin
        hi6 <= (TW'(dy[5]) <<< 6) - TW'(dy[5]);
        lo6 <= -TW'(dy[5]);
      end
      if (v[6]) d7 <= CW'(dy[6]);
      if (v[7]) d8 <= d7;
      if (v[8]) d9 <= d8;
    end

  for (genvar l = 0; l < LANES; l++) begin : g_lane
    // sample of this lane
    wire [4:0] s0 = 5'(l) + (5'(i_j.g) << LGW), s4 = 5'(l) + (5'(c[4].g) << LGW);
    vg_mul #(
      .AW(CW),
      .BW(VF + 1),
      .CH((VF + 2) / 2)
    ) u_ox (
      .clk,
      .ce,
      .a(dy[1]),
      .b(sx1[l]),
      .p(ox3[l])
    );
    vg_mul #(
      .AW(CW),
      .BW(VF + 1),
      .CH((VF + 2) / 2)
    ) u_oy (
      .clk,
      .ce,
      .a(dx1),
      .b(sy1[l]),
      .p(oy3[l])
    );

    always_ff @(posedge clk)
      if (ce) begin
        if (i_v && !i_j.tile) begin
          sx1[l] <= sx(cfg.pat, s0);
          sy1[l] <= sy(cfg.pat, s0);
        end
        if (v[1]) sy2[l] <= sy1[l];
        if (v[2]) sy3[l] <= sy2[l];
        if (v[3]) begin
          o4[l]   <= oy3[l] - ox3[l];
          syy4[l] <= (VW + 1)'(yc3) + (VW + 1)'(sy3[l]);
        end
        if (v[4]) begin
          n5[l] <= n4 + PW'(o4[l]);
          in5[l] <= !c[4].tile && 6'(s4) < cfg.smp_n && syy4[l] >= (VW+1)'(y0a[4]) &&
              syy4[l] < (VW+1)'(y1a[4]);
        end
        if (v[5]) begin
          in6[l] <= in5[l];
          t6[l]  <= TW'((n5[l] - PW'(1)) >>> VF);  // the low bits do not change the quotient
        end
        if (v[6]) begin  // left of the tile, column 0, or a 6-bit quotient
          in7[l] <= in6[l] && t6[l] < hi6 && (c[6].first || t6[l] >= lo6);
          z7[l]  <= t6[l] < 0;
          r7[l]  <= (CW + 6)'(t6[l]);
        end
        if (v[7]) begin
          in8[l]         <= in7[l];
          z8[l]          <= z7[l];
          {q8[l], r8[l]} <= div2(6'd0, r7[l], d7, 2);
        end
        if (v[8]) begin
          in9[l]         <= in8[l];
          z9[l]          <= z8[l];
          {q9[l], r9[l]} <= div2(q8[l], r8[l], d8, 1);
        end
        if (v[9]) begin
          inn[l] <= in9[l];
          pn[l]  <= z9[l] ? '0 : 6'(div2(q9[l], r9[l], d9, 0) >> (CW + 6)) + 1'b1;
        end
      end
  end

  // two restoring steps with weights 2^(2k+1), 2^(2k)
  function automatic logic [CW+11:0] div2(input logic [5:0] q, input logic [CW+5:0] r,
                                          input logic [CW-1:0] d, input int k);
    logic [   5:0] qq;
    logic [CW+5:0] rr;
    qq = q;
    rr = r;
    for (int b = 2 * k + 1; b >= 2 * k; b--) begin
      if (rr >= ((CW + 6)'(d) << b)) begin
        rr    = rr - ((CW + 6)'(d) << b);
        qq[b] = 1'b1;
      end
    end
    return {qq, rr};
  endfunction

  // ---- winding-delta RAMs: read at stage NS, add and write one clock later ----------------------
  logic       wsel;  // buffer the edge side uses
  logic       init;  // clearing after reset
  logic [8:0] ini;  // .. address
  logic wv, wup, wtile;  // write stage: valid, direction, end of a tile
  ctl_t             wc;  // .. job
  logic [LANES-1:0] win;  // .. samples with a delta
  logic [      5:0] wp                                         [LANES];  // .. columns
  logic             hand;  // tile complete, scan side takes it
  logic             sc_idle;  // scan side is finished
  assign hand = ce && wv && wtile;

  // The pipeline waits during init, and at the end of a tile until the scan side is finished.  The
  // stall and the choice of the buffer go to all winding SRAMs, so both are computed one clock
  // ahead and come from registers.
  logic stall, rsel;  // ce is 0; buffer the edge side reads
  wire init_n = init && !(&ini);
  wire tile_n = ce ? v[NS] && c[NS].tile : wv && wtile;  // wv && wtile in the next clock
  wire stall_n = init_n || (tile_n && !(sc_idle && !hand));
  assign ce = !stall;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      stall <= 1'b1;
      rsel  <= 1'b0;
    end else begin
      stall <= stall_n;
      rsel  <= wsel ^ hand ^ (tile_n && !stall_n);  // wsel ^ hand in the next clock
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      wv   <= 1'b0;
      wsel <= 1'b0;
      init <= 1'b1;
      ini  <= '0;
    end else begin
      if (init) begin
        ini <= ini + 1'b1;
        if (&ini) init <= 1'b0;
      end
      if (ce) wv <= v[NS];
      if (hand) wsel <= !wsel;
    end

  always_ff @(posedge clk)
    if (ce && v[NS]) begin
      wc    <= c[NS];
      wup   <= c[NS].up;
      wtile <= c[NS].tile;
      win   <= inn;
      wp    <= pn;
    end

  logic [       7:0][TILE_W-1:0] tch                                  [2];  // touched columns
  logic [ LANES-1:0][TILE_W-1:0] hot;  // column of each lane, one-hot
  logic [TILE_W-1:0]             hot_or;

  always_comb begin
    hot_or = '0;
    for (int l = 0; l < LANES; l++) begin
      hot[l] = win[l] ? TILE_W'(1) << wp[l] : '0;
      hot_or |= hot[l];
    end
  end

  // scan side RAM port
  logic s_rd, s_clr;  // read a column; clear it afterwards
  logic [8:0] s_ra, s_ca;  // their addresses
  wire [1:0][NSMP-1:0][WW-1:0] dq = wnd_rd;
  wn_t                         lsum        [LANES];
  for (genvar s = 0; s < NSMP; s++) begin : g_smp
    localparam int L = s % LANES, G = s / LANES;
    wire  e_re = ce && v[NS] && inn[L] && c[NS].g == 3'(G);
    wire  e_wr = ce && wv && !wtile && win[L] && wc.g == 3'(G);
    // a second update of the same cell in the next clock uses the sum just written
    logic fw;
    wn_t last, sum;

    always_ff @(posedge clk) begin
      if (ce) fw <= e_wr && e_re && wc.row == c[NS].row && wp[L] == pn[L];
      if (e_wr) last <= sum;
    end

    wire wn_t old = fw ? last : wn_t'(wsel ? dq[1][s] : dq[0][s]);
    assign sum = wup ? old + 1'b1 : old - 1'b1;
    for (genvar b = 0; b < 2; b++) begin : g_buf
      wire mine = wsel == 1'(b);  // the edge side writes here
      wire mrd = rsel == 1'(b);  // and reads here: one clock ahead of the swap
      assign wnd_we[b][s] = init || (mine ? e_wr : s_clr);
      assign wnd_wa[b][s] = init ? ini : mine ? {wc.row, wp[L]} : s_ca;
      assign wnd_wd[b][s] = init || !mine ? '0 : sum;
      assign wnd_re[b][s] = mrd ? e_re : s_rd;
      assign wnd_ra[b][s] = mrd ? {c[NS].row, pn[L]} : s_ra;
    end
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      tch[0] <= '0;
      tch[1] <= '0;
    end else begin
      if (ce && wv && !wtile) tch[wsel][wc.row] <= tch[wsel][wc.row] | hot_or;
      if (hand) tch[!wsel] <= '0;  // the scan side has its own copy
    end

  // ---- scan side --------------------------------------------------------------------------------
  // Rows: pend -> next row (f_*, with its scissor mask) -> current row (r_*).
  // Then one segment per clock, columns [a, next touched column):
  //   sa  first column and rest, one-hot   sb  RAM address, pixels   sd  RAM data, carry
  //   s1  winding numbers                  s2  samples inside        s3, s4  coverage
  logic                   s_ce;  // output pipeline advances
  logic [7:0][TILE_W-1:0] t;  // touched columns, per row
  logic [7:0] pend, cnz;  // rows to scan; rows whose carry is not zero
  logic sbuf;  // buffer of the tile being scanned
  logic [XW-1:0] sx0, sy0;  // its origin
  logic [TILE_W-1:0] rng;  // columns of the shape in this tile
  logic [       2:0] prow;  // next row
  logic f_v, f_ok;  // next row: valid, scissor mask is complete
  logic [2:0] f_row;
  logic [TILE_W-1:0] f_t, f_vis;  // .. touched columns, pixels inside the scissor area
  logic r_v, r_mid;  // current row: valid, not at its first segment
  logic [2:0] r_row;
  logic [TILE_W-1:0] r_t, r_vis;  // .. touched columns left, pixels that may be drawn

  always_comb begin
    prow = '0;
    for (int i = 7; i >= 0; i--) begin
      if (pend[i]) prow = 3'(i);
    end
  end

  wire [TILE_W-1:0] low = r_t & (~r_t + 1'b1);  // first column left
  wire              hit = r_mid || r_t[0];  // this segment starts at a touched column
  wire [TILE_W-1:0] rest = hit ? r_t & ~low : r_t;  // touched columns after this segment
  wire              seg_last = rest == 0;  // last segment of the row
  wire              seg_go = r_v && s_ce;
  wire              r_load = f_v && f_ok && (!r_v || (seg_go && seg_last));
  wire              f_load = pend != 0 && (!f_v || r_load);

  // stages: valid, starts at a touched column, first and last segment of the row, row
  logic sa_v, sb_v, sd_v, s1_v, s2_v, s3_v, s4_v;
  logic sa_hit, sb_hit, sd_hit, sa_first, sb_first, sd_first, s1_first;
  logic sa_last, sb_last, sd_last, s1_last;
  logic [2:0] sa_row, sb_row, sd_row, s1_row;
  logic [TILE_W-1:0] sa_low, sa_rest, sa_vis;  // first column, rest, visible pixels
  logic [5:0] sa_col, sb_col, sd_col;  // first column, binary
  logic [TILE_W-1:0] sb_px, sd_px, s1_px, s2_px, s3_px, s4_px;
  logic [XW-1:0] s1_y, s2_y, s3_y, s4_y, s1_x, s2_x, s3_x, s4_x;
  logic [7:0] s3_sh, s4_sh;  // number of the shape
  assign sc_idle = pend == 0 && !(f_v || r_v || sa_v || sb_v || sd_v || s1_v);  // carries settled
  assign s_rd    = sb_v && sb_hit && s_ce;
  assign s_ra    = {sb_row, sb_col};
  assign s_clr   = sd_v && sd_hit && s_ce;
  assign s_ca    = {sd_row, sd_col};

  always_comb begin
    sa_col = '0;
    for (int i = 0; i < TILE_W; i++) begin
      if (sa_low[i]) sa_col |= 6'(i);
    end
  end

  // carry: winding numbers at the left border of the next tile, per row
  logic [NSMP-1:0][WW-1:0] carry[8];
  logic [NSMP-1:0][WW-1:0] s1_c, s1_d, w, wn;  // carry, deltas, sum so far, new sum
  logic [NSMP-1:0] s2_m, s3_m, s4_m, mn;
  logic paints;  // the segment in stage 2 has pixels to draw

  always_comb
    // Winding number of each sample = sum so far (or carry) + delta; then the fill rule.
    for (
        int s = 0; s < NSMP; s++
    ) begin
      wn[s] = (s1_first ? s1_c[s] : w[s]) + s1_d[s];
      mn[s] = cfg.even_odd ? wn[s][0] : wn[s] != 0;
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      pend                                       <= '0;
      cnz                                        <= '0;
      f_v                                        <= 1'b0;
      r_v                                        <= 1'b0;
      r_mid                                      <= 1'b0;
      {sa_v, sb_v, sd_v, s1_v, s2_v, s3_v, s4_v} <= '0;
    end else begin
      if (hand) begin
        // Rows without edges and without carry are skipped.
        for (int r = 0; r < 8; r++) pend[r] <= tch[wsel][r] != 0 || (cnz[r] && !wc.first);
        if (wc.first) cnz <= '0;
      end else if (f_load) pend <= pend & (pend - 1'b1);
      if (f_load) f_v <= 1'b1;
      else if (r_load) f_v <= 1'b0;
      if (r_load) r_v <= 1'b1;
      else if (seg_go && seg_last) r_v <= 1'b0;
      if (seg_go) r_mid <= !seg_last;
      if (s_ce) begin
        {sa_v, sb_v, sd_v, s1_v, s2_v} <= {r_v, sa_v, sb_v, sd_v, s1_v};
        s3_v                           <= s2_v && paints;
        s4_v                           <= s3_v;
        if (s1_v && s1_last) cnz[s1_row] <= wn != 0;
      end
    end

  always_ff @(posedge clk) begin
    if (hand) begin
      t    <= tch[wsel];
      sbuf <= wsel;
      sx0  <= wc.x;
      sy0  <= wc.y;
      rng  <= ({TILE_W{1'b1}} << wc.c0) & ({TILE_W{1'b1}} >> ~wc.c1);  // c0 .. c1
    end
    if (f_load) begin
      f_row <= prow;
      f_t   <= t[prow];
    end
    if (r_load) begin
      r_row <= f_row;
      r_t   <= f_t;
      r_vis <= f_vis & rng;
    end else if (seg_go) r_t <= rest;
    if (s_ce) begin
      sa_hit   <= hit;
      sa_first <= !r_mid;
      sa_last  <= seg_last;
      sa_row   <= r_row;
      sa_low   <= low;
      sa_rest  <= rest;
      sa_vis   <= r_vis;
      sb_hit   <= sa_hit;
      sb_first <= sa_first;
      sb_last  <= sa_last;
      sb_row   <= sa_row;
      sb_col   <= sa_col;
      // columns from the start of the segment up to the next touched one (to the end if none)
      sb_px    <= (sa_hit ? ~(sa_low - 1'b1) : '1) & ~sa_rest & (sa_rest - 1'b1) & sa_vis;
      sd_hit   <= sb_hit;
      sd_first <= sb_first;
      sd_last  <= sb_last;
      sd_row   <= sb_row;
      sd_col   <= sb_col;
      sd_px    <= sb_px;
      s1_first <= sd_first;
      s1_last  <= sd_last;
      s1_row   <= sd_row;
      s1_px    <= sd_px;
      s1_x     <= sx0;
      s1_y     <= {sy0[XW-1:3], sd_row};
      s1_c     <= cnz[sd_row] ? carry[sd_row] : '0;
      s1_d     <= sd_hit ? dq[sbuf] : '0;
      if (s1_v) begin
        w <= wn;
        if (s1_last) carry[s1_row] <= wn;
        s2_m  <= mn;
        s2_px <= s1_px;
        s2_x  <= s1_x;
        s2_y  <= s1_y;
      end
      if (s2_v) begin
        s3_m  <= s2_m;
        s3_px <= s2_px;
        s3_x  <= s2_x;
        s3_y  <= s2_y;
      end
      if (s3_v) begin
        s4_m  <= s3_m;
        s4_px <= s3_px;
        s4_x  <= s3_x;
        s4_y  <= s3_y;
        s4_sh <= s3_sh;
      end
    end
  end

  // Number of the shape, for the blend unit.  It is modulo 256, and shapes in the blend unit at the
  // same time must differ, so shapes that paint nothing are not counted (see also vg_mask).
  logic st_new;  // next segment is the first of a shape
  logic sa_new, sb_new, sd_new, s1_new, s2_new;  // segment is the first of a shape
  logic held;  // .. an earlier one was, but painted nothing
  assign paints = s2_m != 0 && s2_px != 0;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      {st_new, sa_new, sb_new, sd_new, s1_new, s2_new, held} <= '0;
      s3_sh                                                  <= '0;
    end else begin
      if (hand && wc.nw) st_new <= 1'b1;
      else if (seg_go) st_new <= 1'b0;
      if (s_ce) begin
        {sa_new, sb_new, sd_new, s1_new} <= {seg_go && st_new, sa_new, sb_new, sd_new};
        s2_new                           <= s1_new;
        held                             <= (held || s2_new) && !(s2_v && paints);
        if (s2_v && paints) s3_sh <= s3_sh + 8'(held || s2_new);
      end
    end

  // Coverage of a pixel: sum of the sample weights (pattern 3), else covered / all samples.
  localparam int NQ = 4, QS = NSMP / NQ;  // sums of stage 3, samples in each
  logic [NQ-1:0][WF:0] s3_a;  // weights
  logic [NQ-1:0][ 5:0] s3_n;  // samples
  logic [WF:0] s4_c, a4;  // coverage; sum of the weights
  logic [5:0] n4s;  // .. of the samples

  always_comb begin
    a4  = '0;
    n4s = '0;
    for (int q = 0; q < NQ; q++) begin
      a4 += s3_a[q];
      n4s += s3_n[q];
    end
  end

  function automatic logic [WF:0] sum_w(input logic [QS-1:0] m, input int q);
    logic [WF:0] a;
    a = '0;
    for (int s = 0; s < QS; s++) begin
      if (m[s]) a += (WF + 1)'(SMP_BETTER_W[q*QS+s]);
    end
    return a;
  endfunction

  always_ff @(posedge clk)
    if (s_ce) begin
      for (int q = 0; q < NQ; q++) begin
        s3_a[q] <= sum_w(s2_m[q*QS+:QS], q);
        s3_n[q] <= 6'($countones(s2_m[q*QS+:QS]));
      end
      if (cfg.pat == 2'd3) s4_c <= a4;
      else
        case (cfg.smp_n)
          6'd1:    s4_c <= (WF+1)'(n4s) << WF;
          6'd4:    s4_c <= (WF+1)'(n4s) << (WF - 2);
          6'd8:    s4_c <= (WF+1)'(n4s) << (WF - 3);
          default: s4_c <= (WF+1)'(n4s) << (WF - 5);
        endcase
    end

  logic out_r;  // the output has room
  assign s_ce = !s4_v || out_r;

  vg_cut #(
    .W($bits(chunk_t))
  ) u_out (
    .clk,
    .rst_n,
    .vi(s4_v),
    .ri(out_r),
    .d (chunk_t'{sh: s4_sh, x: s4_x, y: s4_y, px: s4_px, smp: s4_m, cov: s4_c}),
    .vo(o_v),
    .ro(o_r),
    .q (o_c)
  );

  // ---- pixels of the row that may be drawn ------------------------------------------------------
  // Pixels of the tile with a <= x < b.
  function automatic logic [TILE_W-1:0] span(input logic [XW-1:0] x, input logic [XW-1:0] a,
                                             input logic [XW-1:0] b);
    int l, h;  // a <= x + i < b
    logic [TILE_W-1:0] m;
    l = int'(a) - int'(x);
    h = int'(b) - int'(x);
    m = '1;
    if (l > 0) m = l >= TILE_W ? '0 : m << l[5:0];
    if (h < TILE_W) m = h <= 0 ? '0 : m & ((TILE_W'(1) << h[5:0]) - 1'b1);
    return m;
  endfunction

  // Scissor: union of up to 32 rectangles, 4 per clock, for the next row.
  //   1  rectangles that contain the row   2  their pixels   3  union
  logic [2:0] ri;  // group of rectangles
  logic       ri_end;  // all groups are on their way
  logic x1_v, x2_v, x1_l, x2_l, x_ok;  // stage valid, last group; mask complete
  logic [3:0] x1_in;
  logic [3:0][XW-1:0] x1_a, x1_b;  // columns of the rectangles
  logic [TILE_W-1:0] now, x2_m, acc;  // pixels of one group; union so far
  wire [XW-1:0] ry = {sy0[XW-1:3], f_row};  // row on the surface
  wire [   2:0] rl = 3'((cfg.sc_n - 6'd1) >> 2);  // last group
  wire          x_go = f_v && cfg.sc_en && !ri_end;
  assign f_vis = !cfg.sc_en ? '1 : acc;
  assign f_ok  = !cfg.sc_en || x_ok;

  always_comb begin
    now = '0;
    for (int k = 0; k < 4; k++) begin
      if (x1_in[k]) now |= span(sx0, x1_a[k], x1_b[k]);
    end
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      ri                         <= '0;
      {ri_end, x1_v, x2_v, x_ok} <= '0;
      acc                        <= '0;
    end else begin
      x1_v <= x_go;
      x2_v <= x1_v;
      if (f_load) begin
        ri     <= '0;
        ri_end <= 1'b0;
        x_ok   <= 1'b0;
        acc    <= '0;
      end else begin
        if (x_go) begin
          ri     <= ri + 1'b1;
          ri_end <= ri == rl;
        end
        if (x2_v) begin
          acc  <= acc | x2_m;
          x_ok <= x2_l;
        end
      end
    end

  always_ff @(posedge clk) begin
    for (int k = 0; k < 4; k++) begin
      x1_in[k] <= 6'({ri, 2'(k)}) < cfg.sc_n && ry >= rect[{ri, 2'(k)}][1] &&
          ry < rect[{ri, 2'(k)}][3];
      x1_a[k] <= rect[{ri, 2'(k)}][0];
      x1_b[k] <= rect[{ri, 2'(k)}][2];
    end
    x1_l <= ri == rl;
    x2_l <= x1_l;
    x2_m <= now;
  end

  assign busy = i_v || |v || wv || !sc_idle || s2_v || s3_v || s4_v || o_v || init;

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  localparam int CK_L = LANES;
  `VG_CHK(a_stable, busy && !init |-> $stable({cfg.smp_n, cfg.pat, cfg.ns, cfg.even_odd, cfg.sc_en,
                                               cfg.sc_n, rect}), "a register changes")
  // jobs
  `VG_CHK(a_edge, i_v && !i_j.tile |-> i_j.e.y0 < i_j.e.y1 && int'(i_j.g) < NG, "illegal job")
  `VG_CHK(a_tile, i_v |-> i_j.c0 <= i_j.c1 && i_j.x[5:0] == 0, "illegal tile")
  `VG_BALANCE(a_tiles, ck_tile, i_v && ce && i_j.tile, hand, !busy)
  // column of a delta = floor(((n - 1) >> VF) / dy) + 1, or 0 if that is negative
  logic signed [CW-1:0] ck_d[7:10];
  always_ff @(posedge clk)
    if (ce) begin
      ck_d[7] <= dy[6];
      for (int i = 8; i <= 10; i++) ck_d[i] <= ck_d[i-1];
    end
  for (genvar l = 0; l < CK_L; l++) begin : g_ck
    logic signed [TW-1:0] ck_t[7:10];
    always_ff @(posedge clk)
      if (ce) begin
        ck_t[7] <= t6[l];
        for (int i = 8; i <= 10; i++) ck_t[i] <= ck_t[i-1];
      end
    `VG_CHK(a_column,
            v[NS] && !c[NS].tile && inn[l] |-> ck_t[10] < 0 ? pn[l] == 0 : pn[l] != 0 &&
            TW'(ck_d[10]) * TW'(pn[l]) > ck_t[10] &&
            TW'(ck_d[10]) * (TW'(pn[l]) - TW'(1)) <= ck_t[10],
            "column of a delta")
  end
  // winding numbers wrap as in the C core; a shape that does so is probably not wanted
  for (genvar s = 0; s < NSMP; s++) begin : g_ck_s
    `VG_WARN(
        w_winding,
        g_smp[s].e_wr |-> g_smp[s].old != (wup ? {1'b0, {WW - 1{1'b1}}} : {1'b1, {WW - 1{1'b0}}}),
        "a winding number overflows")
  end
  // buffers
  `VG_CHK(a_swap, hand |-> sc_idle, "the buffers are swapped before the end of the scan")
  `VG_CHK(a_buffer, s_rd || s_clr |-> sbuf != wsel, "both sides use one buffer")
  `VG_BALANCE(a_columns, ck_col, hand ? $countones(tch[wsel]) : 0, s_clr, sc_idle)
  `VG_CHK(a_segment, sb_v && s_ce |=> (sd_px & ~$past(sb_px)) == 0, "pixels of a segment")
  // chunks
  `VG_HOLD(a_out, o_v, o_r, o_c)
  `VG_CHK(a_chunk, o_v |-> o_c.px != 0 && o_c.smp != 0 && o_c.cov != 0 && o_c.cov <= WONE,
          "an empty chunk, or coverage larger than 1.0")
  `VG_CHK(a_samples, o_v |-> (o_c.smp >> cfg.smp_n) == 0, "a sample that the pattern has not")
  `VG_CHK(a_inside, o_v |-> o_c.y < cfg.h && o_c.x < cfg.w && (o_c.px >> (cfg.w - o_c.x)) == 0,
          "a pixel outside of the surface")
  // Pixels from x on in row y that lie in one of the scissor rectangles, one by one.
  function automatic logic [TILE_W-1:0] ck_vis(input logic [XW-1:0] x, input logic [XW-1:0] y);
    ck_vis = '0;
    for (int k = 0; k < int'(cfg.sc_n); k++) begin
      if (y >= rect[k][1] && y < rect[k][3])
        for (int i = 0; i < TILE_W; i++) begin
          if (int'(x) + i >= int'(rect[k][0]) && int'(x) + i < int'(rect[k][2])) ck_vis[i] = 1'b1;
        end
    end
  endfunction
  `VG_CHK(a_mask, r_load && cfg.sc_en |-> f_vis == ck_vis(sx0, ry), "scissor mask of a row")
  `VG_CHK(a_scissor, o_v && cfg.sc_en |-> (o_c.px & ~ck_vis(o_c.x, o_c.y)) == 0,
          "a pixel outside of the scissor")
`endif
endmodule
