//==================================================================================================
// File    : vg_raster.sv
// Project : OpenVG 1.1 accelerator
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
// Two delta buffers let the next tile's edges in while a tile is scanned.
//
//   j_* -> 8 stages: first pixel per sample -> add to buffer A    (swap at the end of a tile)
//          buffer B -> running sum -> fill rule -> coverage -> o_*
//==================================================================================================

module vg_raster
  import vg_pkg::*;
#(
  parameter int LANES = 16,  // samples per clock: 8, 16, 32
  parameter int WW    = 16   // bits of a winding number
) (
  // clock and reset
  input logic clk,
  input logic rst_n,
  // state of the draw
  input draw_t                    cfg,
  input logic [31:0][3:0][XW-1:0] rect,  // scissor: x0 y0 x1 y1 in 0 1 2 3
  // jobs: one edge, row and sample group, or the end of a tile
  input  logic          j_v,
  output logic          j_r,
  input  logic          j_tile,   // end of a tile
  input  edge_t         j_e,      // edge
  input  logic [XW-1:0] j_y,      // pixel row
  input  logic [2:0]    j_g,      // sample group
  input  logic [XW-1:0] j_x,      // left border of the tile
  input  logic          j_first,  // first tile of the band: no carry from the left
  input  logic [XW-1:0] xs,       // pixel range of the shape
  input  logic [XW-1:0] xe,
  // chunks
  output logic   o_v,
  input  logic   o_r,
  output chunk_t o_c,
  output logic   busy,  // a tile is being filled or scanned
  // SRAM: winding deltas, two buffers with one RAM per sample, 8 rows x 64 columns each
  output logic [1:0][NSMP-1:0]         wnd_we,
  output logic [1:0][NSMP-1:0][8:0]    wnd_wa,
  output logic [1:0][NSMP-1:0][WW-1:0] wnd_wd,
  output logic [1:0][NSMP-1:0]         wnd_re,
  output logic [1:0][NSMP-1:0][8:0]    wnd_ra,
  input  logic [1:0][NSMP-1:0][WW-1:0] wnd_rd
);

  localparam int NG = NSMP / LANES, LGW = $clog2(LANES);  // sample groups per pixel
  typedef logic signed [WW-1:0] wn_t;                     // winding number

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
  localparam int NS = 8;  // stages up to the RAM address
  localparam int CW = VW + 2, PW = 2 * CW;
  logic        ce;  // the pipeline advances
  logic [NS:1] v;   // stage is valid

  typedef struct packed {
    logic          tile, first, up;
    logic [2:0]    row, g;
    logic [XW-1:0] x, y;
  } ctl_t;

  ctl_t c [1:NS];  // job in each stage
  assign j_r = ce;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) v <= '0;
    else if (ce) v <= {v[NS-1:1], j_v};
  // 1: differences   2: common products   3: per-sample products   4: per-sample sums
  logic signed [CW-1:0] dy1, dx1, ax1, ay1, dy2, dx2, dy3, dy4;
  logic signed [VW-1:0] y0a [1:3], y1a [1:3];  // y range of the edge
  logic signed [VW-1:0] yc1, yc2, yc3;         // centre of the row
  logic signed [PW-1:0] m2a, m2b, n3;          // products; numerator for the pixel centre
  // Per lane.  in*: the sample row crosses the edge; z*: result is column 0.
  logic signed [CW+VF:0] ox3 [LANES], oy3 [LANES];
  logic [LANES-1:0]      in4, z5, in5, in6, in7, z6, z7;
  logic signed [PW-1:0]  n4 [LANES];                                   // numerator for the sample
  logic [LANES-1:0]      in8;                                          // the delta counts
  logic [5:0]            p8 [LANES];                                   // its column
  logic [CW+5:0]         r5 [LANES], r6 [LANES], r7 [LANES];           // remainder
  logic [5:0]            q6 [LANES], q7 [LANES];                       // quotient so far
  logic [CW-1:0]         d5, d6, d7;                                   // denominator
  wire signed [VW-1:0]   yc = VW'({1'b0, j_y, 1'b1, {(VF-1){1'b0}}});  // y + 1/2
  localparam logic signed [CW-1:0] HALF = CW'(1) <<< (VF - 1);

  always_ff @(posedge clk)
    if (ce) begin
      c[1] <= '{tile: j_tile, first: j_first, up: j_e.up, row: j_y[2:0], g: j_g, x: j_x, y: j_y};
      for (int i = 2; i <= NS; i++)
        if (v[i-1]) c[i] <= c[i-1];
      if (j_v && !j_tile) begin
        dy1 <= CW'(j_e.y1) - CW'(j_e.y0);
        dx1 <= CW'(j_e.x1) - CW'(j_e.x0);
        ax1 <= CW'(j_e.x0) - HALF - $signed(CW'({j_x, {VF{1'b0}}}));
        ay1 <= CW'(yc) - CW'(j_e.y0);
        yc1 <= yc;
        y0a[1] <= j_e.y0;
        y1a[1] <= j_e.y1;
      end
      if (v[1]) begin
        m2a <= PW'(ax1) * PW'(dy1);
        m2b <= PW'(ay1) * PW'(dx1);
        dy2 <= dy1;
        dx2 <= dx1;
        yc2 <= yc1;
        y0a[2] <= y0a[1];
        y1a[2] <= y1a[1];
      end
      if (v[2]) begin
        n3 <= m2a + m2b;
        dy3 <= dy2;
        yc3 <= yc2;
        y0a[3] <= y0a[2];
        y1a[3] <= y1a[2];
      end
      if (v[3]) dy4 <= dy3;
      if (v[4]) d5 <= CW'(dy4);
      if (v[5]) d6 <= d5;
      if (v[6]) d7 <= d6;
    end

  for (genvar l = 0; l < LANES; l++) begin : g_lane
    wire [4:0]         s2 = 5'(l) + (5'(c[2].g) << LGW), s3 = 5'(l) + (5'(c[3].g) << LGW);
    wire signed [VW:0] syy = (VW+1)'(yc3) + (VW+1)'(sy(cfg.pat, s3));
    // t = (n - 1) >> VF: the low bits of n do not change the quotient
    wire signed [PW-1:0] t4 = (n4[l] - PW'(1)) >>> VF;
    wire signed [PW-1:0] dd = PW'(dy4);

    always_ff @(posedge clk)
      if (ce) begin
        if (v[2]) begin
          ox3[l] <= (CW+VF+1)'(sx(cfg.pat, s2)) * (CW+VF+1)'(dy2);
          oy3[l] <= (CW+VF+1)'(sy(cfg.pat, s2)) * (CW+VF+1)'(dx2);
        end
        if (v[3]) begin
          n4[l] <= n3 - PW'(ox3[l]) + PW'(oy3[l]);
          in4[l] <= !c[3].tile && 6'(s3) < cfg.smp_n && syy >= (VW+1)'(y0a[3]) &&
              syy < (VW+1)'(y1a[3]);
        end
        if (v[4]) begin  // left of the tile, column 0, or a 6-bit quotient
          in5[l] <= in4[l] && t4 < 63 * dd && (c[4].first || t4 >= -dd);
          z5[l] <= t4 < 0;
          r5[l] <= (CW+6)'(t4);
        end
        if (v[5]) begin
          in6[l] <= in5[l];
          z6[l] <= z5[l];
          {q6[l], r6[l]} <= div2(6'd0, r5[l], d5, 2);
        end
        if (v[6]) begin
          in7[l] <= in6[l];
          z7[l] <= z6[l];
          {q7[l], r7[l]} <= div2(q6[l], r6[l], d6, 1);
        end
        if (v[7]) begin
          in8[l] <= in7[l];
          p8[l] <= z7[l] ? '0 : 6'(div2(q7[l], r7[l], d7, 0) >> (CW + 6)) + 1'b1;
        end
      end
  end

  // two restoring steps with weights 2^(2k+1), 2^(2k)
  function automatic logic [CW+11:0] div2(input logic [5:0] q, input logic [CW+5:0] r,
      input logic [CW-1:0] d, input int k);
    logic [5:0]    qq;
    logic [CW+5:0] rr;
    qq = q;
    rr = r;
    for (int b = 2 * k + 1; b >= 2 * k; b--)
      if (rr >= ((CW+6)'(d) << b)) begin
        rr = rr - ((CW+6)'(d) << b);
        qq[b] = 1'b1;
      end
    return {qq, rr};
  endfunction

  // ---- winding-delta RAMs: read at stage NS, add and write one clock later ----------------------
  logic             wsel;            // buffer the edge side uses
  logic             init;            // clearing after reset
  logic [8:0]       ini;             // .. address
  logic             wv, wup, wtile;  // write stage: valid, direction, end of a tile
  ctl_t             wc;              // .. job
  logic [LANES-1:0] win;             // .. samples with a delta
  logic [5:0]       wp [LANES];      // .. columns
  logic             hand;            // tile complete, scan side takes it
  logic             sc_idle;         // scan side is finished
  assign ce = !init && !(wv && wtile && !sc_idle);
  assign hand = ce && wv && wtile;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      wv <= 1'b0;
      wsel <= 1'b0;
      init <= 1'b1;
      ini <= '0;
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
      wc <= c[NS];
      wup <= c[NS].up;
      wtile <= c[NS].tile;
      win <= in8;
      wp <= p8;
    end

  logic [7:0][TILE_W-1:0]       tch [2];  // touched columns
  logic [LANES-1:0][TILE_W-1:0] hot;      // column of each lane, one-hot
  logic [TILE_W-1:0]            hot_or;

  always_comb begin
    hot_or = '0;
    for (int l = 0; l < LANES; l++) begin
      hot[l] = win[l] ? TILE_W'(1) << wp[l] : '0;
      hot_or |= hot[l];
    end
  end

  // scan side RAM port
  logic                        s_rd, s_clr;  // read a column; clear it afterwards
  logic [8:0]                  s_ra, s_ca;   // their addresses
  wire [1:0][NSMP-1:0][WW-1:0] dq = wnd_rd;
  wn_t                         lsum [LANES];
  for (genvar s = 0; s < NSMP; s++) begin : g_smp
    localparam int L = s % LANES, G = s / LANES;
    wire e_re = ce && v[NS] && in8[L] && c[NS].g == 3'(G);
    wire e_wr = ce && wv && !wtile && win[L] && wc.g == 3'(G);
    // a second update of the same cell in the next clock uses the sum just written
    logic fw;
    wn_t  last;

    always_ff @(posedge clk) begin
      if (ce) fw <= e_wr && e_re && wc.row == c[NS].row && wp[L] == p8[L];
      if (e_wr) last <= sum;
    end

    wire wn_t old = fw ? last : wn_t'(wsel ? dq[1][s] : dq[0][s]);
    wire wn_t sum = wup ? old + 1'b1 : old - 1'b1;
    for (genvar b = 0; b < 2; b++) begin : g_buf
      wire mine = wsel == 1'(b);          // the edge side writes here
      wire mrd = (wsel ^ hand) == 1'(b);  // and reads here: one clock ahead of the swap
      assign wnd_we[b][s] = init || (mine ? e_wr : s_clr);
      assign wnd_wa[b][s] = init ? ini : mine ? {wc.row, wp[L]} : s_ca;
      assign wnd_wd[b][s] = init || !mine ? '0 : sum;
      assign wnd_re[b][s] = mrd ? e_re : s_rd;
      assign wnd_ra[b][s] = mrd ? {c[NS].row, p8[L]} : s_ra;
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
  // One segment per clock: columns [a, next touched column).
  logic                   s_ce;        // output pipeline advances
  logic [7:0][TILE_W-1:0] t;           // columns still to visit, per row
  logic [7:0]             pend, cnz;   // rows to scan; rows whose carry is not zero
  logic                   scan, sbuf;  // tile being scanned; its buffer
  logic [XW-1:0]          sx0, sy0;    // its origin
  logic [2:0]             sr;          // current row
  logic                   mid;         // inside row sr
  logic                   sc_rdy;      // scissor of this row is complete
  logic [TILE_W-1:0]      vis;         // pixels inside the scissor area
  logic [2:0]             prow;        // next row

  always_comb begin
    prow = '0;
    for (int i = 7; i >= 0; i--)
      if (pend[i]) prow = 3'(i);
  end

  wire [2:0]        row = mid ? sr : prow;
  wire [TILE_W-1:0] tr = t[row];
  wire [TILE_W-1:0] low = tr & (~tr + 1'b1);      // first column left
  wire              hit = mid || tr[0];           // this segment starts at a touched column
  wire [TILE_W-1:0] rest = hit ? tr & ~low : tr;  // touched columns after this segment
  wire [TILE_W-1:0] low2 = rest & (~rest + 1'b1);
  logic [5:0]       col;  // first column left, binary

  always_comb begin
    col = '0;
    for (int i = 0; i < TILE_W; i++)
      if (low[i]) col |= 6'(i);
  end

  wire [TILE_W-1:0] from = hit ? ~(low - 1'b1) : '1;  // columns >= start
  wire [TILE_W-1:0] upto = low2 - 1'b1;               // columns < next (all when none)
  wire              seg_v = scan && |pend;
  wire              seg_go = seg_v && s_ce && sc_rdy;
  wire              seg_last = rest == 0;  // last segment of the row
  assign s_rd = seg_go && hit;
  assign s_ra = {row, col};
  assign sc_idle = !scan && !(s1_v || s2_v);  // carries are settled
  // carry: winding numbers at the left border of the next tile, per row
  logic [NSMP-1:0][WW-1:0] carry [8];
  logic                    s1_v, s1_hit, s1_first, s1_last, s2_v, s3_v;
  logic [2:0]              s1_row;
  logic [8:0]              s1_a;
  logic [TILE_W-1:0]       s1_px, s2_px, s3_px;
  logic [XW-1:0]           s1_y, s2_y, s3_y, s1_x, s2_x, s3_x;
  logic [NSMP-1:0][WW-1:0] w, wn;
  logic [NSMP-1:0]         s2_m, s3_m, mn;
  logic [WF:0]             s3_c;
  assign s_clr = s1_v && s1_hit && s_ce;
  assign s_ca = s1_a;

  always_comb
    // Winding number of each sample = sum so far (or carry) + delta; then the fill rule.
    for (int s = 0; s < NSMP; s++) begin
      wn[s] =
          (!s1_first ? w[s] : cnz[s1_row] ? carry[s1_row][s] : '0) + (s1_hit ? dq[sbuf][s] : '0);
      mn[s] = cfg.even_odd ? wn[s][0] : wn[s] != 0;
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      scan <= 1'b0;
      pend <= '0;
      cnz <= '0;
      mid <= 1'b0;
      {s1_v, s2_v, s3_v} <= '0;
    end else begin
      if (hand) begin
        scan <= 1'b1;
        mid <= 1'b0;
        // Rows without edges and without carry are skipped.
        for (int r = 0; r < 8; r++) pend[r] <= tch[wsel][r] != 0 || (cnz[r] && !wc.first);
        if (wc.first) cnz <= '0;
      end else if (scan && pend == 0) scan <= 1'b0;
      if (seg_go) begin
        mid <= !seg_last;
        if (seg_last) pend[row] <= 1'b0;
      end
      if (s_ce) begin
        s1_v <= seg_go;
        s2_v <= s1_v;
        s3_v <= s2_v && s2_m != 0 && s2_px != 0;
        if (s1_v && s1_last) cnz[s1_row] <= wn != 0;
      end
    end

  always_ff @(posedge clk) begin
    if (hand) begin
      t <= tch[wsel];
      sbuf <= wsel;
      sx0 <= wc.x;
      sy0 <= wc.y;
    end
    if (seg_go) begin
      t[row] <= rest;
      sr <= row;
    end
    if (s_ce) begin
      if (seg_go) begin
        s1_hit <= hit;
        s1_first <= !mid;
        s1_last <= seg_last;
        s1_row <= row;
        s1_a <= {row, col};
        s1_px <= from & upto & vis & rng;
        s1_x <= sx0;
        s1_y <= {sy0[XW-1:3], row};
      end
      if (s1_v) begin
        w <= wn;
        if (s1_last) carry[s1_row] <= wn;
        s2_m <= mn;
        s2_px <= s1_px;
        s2_x <= s1_x;
        s2_y <= s1_y;
      end
      if (s2_v) begin
        s3_m <= s2_m;
        s3_px <= s2_px;
        s3_x <= s2_x;
        s3_y <= s2_y;
        s3_c <= coverage(s2_m);
      end
    end
  end

  // Coverage of a pixel: sum of the sample weights (pattern 3), else covered / all samples.
  function automatic logic [WF:0] coverage(input logic [NSMP-1:0] m);
    logic [WF:0] a;
    logic [5:0]  n;
    a = '0;
    n = '0;
    for (int s = 0; s < NSMP; s++)
      if (m[s]) begin
        a += (WF+1)'(SMP_BETTER_W[s]);
        n += 6'd1;
      end
    if (cfg.pat == 2'd3) return a;
    case (cfg.smp_n)
      6'd1:    return (WF+1)'(n) << WF;
      6'd4:    return (WF+1)'(n) << (WF - 2);
      6'd8:    return (WF+1)'(n) << (WF - 3);
      default: return (WF+1)'(n) << (WF - 5);
    endcase
  endfunction

  assign s_ce = !s3_v || o_r;
  assign o_v = s3_v;
  assign o_c = '{x: s3_x, y: s3_y, px: s3_px, smp: s3_m, cov: s3_c};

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

  wire [TILE_W-1:0] rng = span(sx0, xs, xe);
  // scissor: union of up to 32 rectangles, 4 per clock; done once per row
  logic [2:0]        ri;                               // group of rectangles
  logic [TILE_W-1:0] acc, now;                         // union so far; rectangles of this group
  wire [XW-1:0]      ry = {sy0[XW-1:3], row};          // row on the surface
  wire [2:0]         rl = 3'((cfg.sc_n - 6'd1) >> 2);  // last group

  always_comb begin
    now = '0;
    for (int k = 0; k < 4; k++)
      if (6'({ri, 2'(k)}) < cfg.sc_n && ry >= rect[{ri, 2'(k)}][1] && ry < rect[{ri, 2'(k)}][3])
        now |= span(sx0, rect[{ri, 2'(k)}][0], rect[{ri, 2'(k)}][2]);
  end

  assign vis = !cfg.sc_en ? '1 : acc | now;
  assign sc_rdy = !cfg.sc_en || ri == rl;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      ri <= '0;
      acc <= '0;
    end else if (!seg_v || (seg_go && seg_last)) begin
      ri <= '0;
      acc <= '0;
    end else if (!sc_rdy) begin
      ri <= ri + 1'b1;
      acc <= vis;
    end

  assign busy = |v || wv || scan || s1_v || s2_v || s3_v || init;
endmodule
