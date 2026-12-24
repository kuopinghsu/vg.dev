//==================================================================================================
// File    : vg_tiler.sv
// Project : OpenVG 1.1 accelerator
// Module  : vg_tiler
// Purpose : Edge store and tile walker
// Used by : vg_core
// C model : shape_fill(), add_edge(), edge_cols() in sw/cmodel/vg_core.c
//
// Collects the edges of one shape, then visits its 64x8 tiles in raster order and hands the
// rasteriser every edge that can cross the tile, row by row.  A row of tiles is called a band.
//
// The edges of a shape live in one RAM of E entries.  Every edge is in exactly one linked list at
// any time, so a single link RAM serves all of them:
//   band list b    edges waiting for tile row b (first the row in which they start)
//   tile list t    edges of the current band waiting for tile column t
// Band set-up moves a band list into tile lists; an edge that is done with a tile moves to the
// next tile it crosses, or to the next band.
//
// A shape with more than E edges is written to the edge buffer in memory and processed in windows
// of bands that fit.  A single band that does not fit is drawn by streaming all edges for each of
// its tiles: slow, but there is no limit below MAX_EDGES.
//
// Curves arrive as many short edges.  An edge that lies between two sample rows changes nothing
// and is not stored; the sweep sends only the sample groups an edge crosses.
//
// State machine (st):
//   T_FILL   store the edges from the front end           T_BAND   start a band
//   T_DUMP   store is full: move it to memory             T_SETUP  band list -> tile lists
//   T_SPILL  write the other edges to memory              T_SWEEP  send the edges of each tile
//   T_FLUSH  write the last line, wait for memory         T_FB     fallback: stream all edges
//   T_CHECK  bounds of the shape                          T_NEXT   choose the next window
//   T_WIN    load the edges of a window of bands          T_DONE   shape finished
//   T_ABORT  they do not fit: smaller window
//==================================================================================================

module vg_tiler
  import vg_pkg::*;
#(
  parameter  int EAW   = 12,                                 // edge store: 2^EAW edges
  parameter  int LANES = 16,                           // samples tested per clock by the rasteriser
  localparam int LKW   = EAW + 1 + $clog2(MAX_DIM / TILE_W)  // bits of a link
) (
  // clock and reset
  input logic clk,
  input logic rst_n,
  // control
  input logic  start,  // new draw
  input draw_t cfg,    // state of the draw
  // edges from the front end
  input  logic                 i_v,
  output logic                 i_r,
  input  logic signed [VW-1:0] i_x0,
  input  logic signed [VW-1:0] i_y0,
  input  logic signed [VW-1:0] i_x1,
  input  logic signed [VW-1:0] i_y1,
  input  logic                 i_line,  // there is an edge
  input  logic                 i_end,   // last edge of the shape
  input  logic                 i_last,  // last edge of the draw
  // edge buffer in memory: write
  output logic              wq_v,
  input  logic              wq_r,
  output logic [LAW-1:0]    wq_a,
  output logic [LW-1:0]     wq_d,
  output logic [LINE_B-1:0] wq_s,
  input  logic              w_idle,  // all lines are written
  // edge buffer in memory: read
  output logic           rq_v,
  input  logic           rq_r,
  output logic [LAW-1:0] rq_a,
  input  logic           rs_v,
  output logic           rs_r,
  input  logic [LW-1:0]  rs_d,
  // to the rasteriser: one edge, row and sample group, or the end of a tile
  output logic          j_v,
  input  logic          j_r,
  output logic          j_tile,   // end of a tile
  output edge_t         j_e,      // edge
  output logic [XW-1:0] j_y,      // pixel row
  output logic [2:0]    j_g,      // sample group
  output logic [XW-1:0] j_x,      // left border of the tile
  output logic          j_first,  // first tile of the band
  // shape: xs <= x < xe, ys <= y < ye; changes only when the rasteriser is empty
  output logic [XW-1:0] xs,
  output logic [XW-1:0] xe,
  output logic [XW-1:0] ys,
  output logic [XW-1:0] ye,
  output logic          bb_v,      // pulse: xs..ye is a drawn shape
  output logic [7:0]    sh,        // shape number, changes with xs..ye
  input  logic          ras_busy,  // rasteriser is not empty
  // state
  output logic        done,     // pulse: draw finished
  output logic        err,      // a shape had more than MAX_EDGES edges
  output logic [31:0] n_edges,  // edges of the draw
  output logic        busy,
  // SRAM: 2^EAW edges
  output logic              edg_we,
  output logic [EAW-1:0]    edg_wa,
  output logic [EDGE_W-1:0] edg_wd,
  output logic              edg_re,
  output logic [EAW-1:0]    edg_ra,
  input  logic [EDGE_W-1:0] edg_rd,
  // SRAM: links of the edge lists
  output logic           lnk_we,
  output logic [EAW-1:0] lnk_wa,
  output logic [LKW-1:0] lnk_wd,
  output logic           lnk_re,
  output logic [EAW-1:0] lnk_ra,
  input  logic [LKW-1:0] lnk_rd
);

  localparam int E = 1 << EAW;  // edges on the chip
  // bits of a band, of a tile column
  localparam int BAW = $clog2(MAX_DIM / TILE_H), TAW = $clog2(MAX_DIM / TILE_W);
  localparam int NGM = NSMP / LANES;    // sample groups
  typedef logic [EAW-1:0] id_t;         // edge number
  typedef logic [BAW-1:0] bd_t;         // band
  typedef logic [TAW-1:0] tl_t;         // tile column
  typedef logic signed [VI+1:0] row_t;  // rows and columns before clipping
  typedef enum logic [3:0] { T_FILL, T_DUMP, T_SPILL, T_FLUSH, T_CHECK, T_WIN, T_ABORT, T_BAND,
      T_SETUP, T_SWEEP, T_FB, T_NEXT, T_DONE } st_e;
  st_e st;

  // ---- rows an edge can touch: some sample of the row is within [y0,y1) -------------------------
  localparam logic signed [VW+1:0] HALF = (VW+2)'(1) <<< (VF - 1), UP = ((VW+2)'(1) <<< VF) - 1'b1;
  // First and last row; r: vertical reach of the samples.
  function automatic row_t row_a(input logic signed [VW-1:0] y0, input logic [VF:0] r);
    return row_t'(((VW+2)'(y0) - HALF - $signed({{(VW+1-VF){1'b0}}, r}) + UP) >>> VF);
  endfunction
  function automatic row_t row_b(input logic signed [VW-1:0] y1, input logic [VF:0] r);
    return row_t'(((VW+2)'(y1) - HALF + $signed({{(VW+1-VF){1'b0}}, r}) + UP) >>> VF) - 1'b1;
  endfunction

  // ---- sample rows ------------------------------------------------------------------------------
  // distance of sample s from the upper border of its pixel
  function automatic logic signed [VF+1:0] smp_y(input logic [1:0] pat, input logic ms,
      input int s);
    logic signed [VF:0] o;
    case (pat)
      2'd0:    o = '0;
      2'd1:    o = ms ? SMP_MS4_Y[s] : SMP_FASTER_Y[s];
      2'd2:    o = SMP_MS32_Y[s];
      default: o = SMP_BETTER_Y[s];
    endcase
    return (VF+2)'(o) + (VF+2)'(1 << (VF - 1));
  endfunction

  // some sample row, of any pixel row, is within [y0,y1)
  function automatic logic any_row(input logic signed [VW-1:0] y0, input logic signed [VW-1:0] y1);
    logic signed [VW:0] d;
    logic               h;
    d = (VW+1)'(y1) - (VW+1)'(y0);
    h = d >= (VW+1)'(1 << VF);
    for (int s = 0; s < NSMP; s++)
      if (6'(s) < cfg.smp_n &&
          VF'(smp_y(cfg.pat, cfg.ns != 6'd1, s) - $signed((VF+2)'(y0))) < d[VF-1:0])
        h = 1'b1;
    return h;
  endfunction

  // ---- input: normalise, bounding box, cull -----------------------------------------------------
  logic                 n_v, n_line, n_end, n_last, n_r;  // edge register: valid, contents, ready
  edge_t                n_e;                              // normalised: y0 < y1
  logic [18:0]          n_cnt;                           // edges of the shape, culled ones included
  logic signed [VW-1:0] bx0, by0, bx1, by1;               // bounding box of the shape
  assign i_r = !n_v || n_r;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) n_v <= 1'b0;
    else if (i_r) n_v <= i_v;

  always_ff @(posedge clk)
    if (i_r) begin
      n_line <= i_line && i_y0 != i_y1;
      n_end <= i_end;
      n_last <= i_last;
      n_e <= i_y0 < i_y1 ? '{up: 1'b1, x0: i_x0, y0: i_y0, x1: i_x1, y1: i_y1} :
          '{up: 1'b0, x0: i_x1, y0: i_y1, x1: i_x0, y1: i_y0};
    end

  // insertion: from the input or, for a window, from memory
  edge_t s_e;       // edge read back from the edge buffer
  logic  s_v, s_r;  // .. valid, ready
  logic  ins_mem;   // insert from memory
  edge_t ie;        // edge to insert
  assign ins_mem = st == T_WIN;
  assign ie = ins_mem ? s_e : n_e;
  wire row_t           ia = row_a(ie.y0, cfg.smp_r), ib = row_b(ie.y1, cfg.smp_r);
  wire row_t           ih = row_t'($signed({1'b0, cfg.h}));
  wire signed [VW-1:0] iminx = ie.x0 < ie.x1 ? ie.x0 : ie.x1;
  // no row, or right of the surface
  wire i_cull = ib < 0 || ia >= ih || ib < ia || iminx >= $signed(VW'({cfg.w + 1'b1, {VF{1'b0}}}));
  wire bd_t iba = ia < 0 ? '0 : bd_t'(ia >>> 3),
      ibb = ib >= ih ? bd_t'((cfg.h - 1'b1) >> 3) : bd_t'(ib >>> 3);

  // ---- edge RAM, link RAM, list heads -----------------------------------------------------------
  typedef struct packed { logic v; id_t p; tl_t t1; } lk_t;  // next edge, last tile column
  id_t   ecnt;                                               // next free entry
  logic  full;                                               // store is full
  logic  e_we, l_we, rd;                                     // write edge, write link, read both
  id_t   rid, l_wa;                                          // edge to read; link to write
  lk_t   l_wd, lkq;                                          // link: write data, read data
  edge_t eq;                                                 // edge read
  assign edg_we = e_we;
  assign edg_wa = ecnt;
  assign edg_wd = ie;
  assign edg_re = rd;
  assign edg_ra = rid;
  assign eq = edg_rd;
  assign lnk_we = l_we;
  assign lnk_wa = l_wa;
  assign lnk_wd = l_wd;
  assign lnk_re = rd;
  assign lnk_ra = rid;
  assign lkq = lnk_rd;
  // First edge of each band list and tile list.  Read in the same clock, so not in an SRAM.
  id_t                 bhead [1 << BAW], thead [1 << TAW];
  logic [(1<<BAW)-1:0] bval;  // band list is not empty
  logic [(1<<TAW)-1:0] tval;  // tile list is not empty

  // ---- shape bounds (shape_fill() of the C core) ------------------------------------------------
  function automatic logic signed [VW-1:0] mn(input logic signed [VW-1:0] a, b);
    return a < b ? a : b;
  endfunction
  function automatic logic signed [VW-1:0] mx(input logic signed [VW-1:0] a, b);
    return a > b ? a : b;
  endfunction

  // First pixel, and last pixel + 1, of a range;
  // pre: pixel mode, the range starts one pixel earlier.
  function automatic logic [XW-1:0] lo_px(input logic signed [VW-1:0] a, input logic pre);
    row_t t;
    t = row_t'(a >>> VF) - row_t'($signed({1'b0, pre}));
    return t < 0 ? '0 : t > row_t'(MAX_DIM) ? XW'(MAX_DIM) : XW'(t);
  endfunction

  function automatic logic [XW-1:0] hi_px(input logic signed [VW-1:0] a, input logic pre,
      input logic [XW-1:0] m);
    row_t t;
    t = row_t'(a >>> VF) + 1'b1;
    if (t < row_t'($signed({1'b0, pre}))) t = row_t'($signed({1'b0, pre}));
    return t > row_t'($signed({1'b0, m})) ? m : XW'(t);
  endfunction

  wire pre = !cfg.sink;
  wire check_go = st == T_CHECK && !ras_busy && !k_v;

  always_ff @(posedge clk)
    if (check_go) begin
      xs <= lo_px(bx0, pre);
      xe <= hi_px(bx1, pre, cfg.w);
      ys <= lo_px(by0, pre);
      ye <= hi_px(by1, pre, cfg.h);
    end

  // ---- edge buffer in memory: 4 edges per line --------------------------------------------------
  logic              spilled;  // shape is in memory
  logic [18:0]       xcnt;     // edges in memory
  logic [3:0][127:0] pk;       // line being filled
  logic              pk_v;     // .. is complete
  edge_t             x_e;
  logic              x_v, x_r;  // edge to append
  assign x_r = !pk_v || wq_r;
  assign wq_v = pk_v;
  assign wq_d = pk;
  assign wq_s = '1;
  logic [LAW-1:0] wline;  // next line to write
  assign wq_a = wline;
  wire flush_pk = st == T_FLUSH && x_r && xcnt[1:0] != 0;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      pk_v <= 1'b0;
      xcnt <= '0;
      wline <= '0;
    end else begin
      if (wq_v && wq_r) begin
        pk_v <= 1'b0;
        wline <= wline + 1'b1;
      end
      if (st == T_FILL) begin
        xcnt <= '0;
        wline <= cfg.ebuf_addr[31:6];
      end
      if (x_v && x_r) begin
        xcnt <= xcnt + 1'b1;
        if (xcnt[1:0] == 2'd3) pk_v <= 1'b1;
      end
      if (flush_pk) begin
        pk_v <= 1'b1;
        xcnt <= {xcnt[18:2] + 1'b1, 2'b00};
      end
    end

  logic [18:0] xn;  // edges in memory, before padding to a line

  always_ff @(posedge clk) begin
    if (x_v && x_r) pk[xcnt[1:0]] <= 128'(x_e);
    if (st == T_FILL) xn <= '0;
    else if (x_v && x_r) xn <= xn + 1'b1;
  end

  // reader: streams the whole buffer, one edge per clock
  localparam int RL = 16;        // lines on their way; vg_axi has room for them
  logic           r_go, r_kill;  // start; stop and discard
  logic [16:0]    r_nl;          // lines still to request
  logic [LAW-1:0] r_a;           // next line
  logic [4:0]     r_cr;          // lines that may be requested
  logic           lf_v, lf_r;    // line at the input
  logic [LW-1:0]  lf_d;
  logic [1:0]     r_ix;    // edge inside the line
  logic [18:0]    r_left;  // edges still to deliver
  assign lf_v = rs_v;
  assign lf_d = rs_d;
  assign rs_r = lf_r;
  assign rq_v = r_nl != 0 && r_cr != 0;
  assign rq_a = r_a;
  assign s_v = lf_v && r_left != 0;
  assign s_e = edge_t'(lf_d[r_ix * 128 +: EDGE_W]);
  assign lf_r = r_left == 0 || (s_r && (r_ix == 2'd3 || r_left == 1));
  wire r_idle = r_nl == 0 && r_cr == 5'(RL);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      r_nl <= '0;
      r_a <= '0;
      r_cr <= 5'(RL);
      r_ix <= '0;
      r_left <= '0;
    end else begin
      r_cr <= r_cr - 5'(rq_v && rq_r) + 5'(lf_v && lf_r);
      if (rq_v && rq_r) begin
        r_nl <= r_nl - 1'b1;
        r_a <= r_a + 1'b1;
      end
      if (s_v && s_r) begin
        r_ix <= r_ix + 1'b1;
        r_left <= r_left - 1'b1;
      end
      if (r_kill) begin
        r_nl <= '0;
        r_left <= '0;
      end
      if (r_go) begin
        r_nl <= 17'((xn + 19'd3) >> 2);
        r_a <= cfg.ebuf_addr[31:6];
        r_ix <= '0;
        r_left <= xn;
      end
    end

  // ---- control ----------------------------------------------------------------------------------
  bd_t          bmin, bmax, b, w0, w1;   // bands of the shape, current band, window
  logic [BAW:0] wsz;                     // window size to try
  tl_t          t0, t1, tx;              // tile columns of the shape, current one
  logic         ovf, end_q, last_q, fb;  // too many edges; shape end seen; fallback
  id_t          dp;                      // dump pointer
  logic         dq_v, dp_end;            // dump: edge read; last one read
  logic         win_go;                  // edges come from memory, window by window
  logic [18:0]  n_kept;                  // edges that touch a row of the surface
  logic         j_done, fb_tile_end;
  wire          ins_ok = n_v && n_line && !ovf;
  // The edge is stored: it crosses a sample row on the surface.
  wire keep = ins_ok && !i_cull && any_row(n_e.y0, n_e.y1) && n_cnt != 19'(MAX_EDGES);
  // The edge crosses the window; its first band there.
  wire      w_hit = !(ibb < w0 || iba > w1);
  wire bd_t w_key = iba < w0 ? w0 : iba;
  assign n_r = (st == T_FILL && !(keep && full)) || (st == T_SPILL && x_r);
  assign s_r = st == T_WIN ? !(w_hit && full) : fb && j_done;
  wire fill_we = st == T_FILL && keep && !full, win_we = st == T_WIN && s_v && w_hit && !full;
  assign e_we = fill_we || win_we;
  assign x_v = st == T_DUMP ? dq_v : st == T_SPILL && n_v && keep;
  assign x_e = st == T_DUMP ? eq : n_e;
  // nothing to draw
  wire empty = n_cnt == 0 || ovf || xs >= xe || ys >= ye || (cfg.sc_en && cfg.sc_n == 0);
  assign r_go = (st == T_BAND && fb) || (st == T_NEXT && win_go && w0 <= bmax) ||
      (st == T_FB && fb_tile_end && tx != t1);
  assign r_kill = st == T_ABORT;

  // ---- walk of a list: rid -> edge and link one clock later -------------------------------------
  logic c_v;  // eq / lkq hold the edge c_id
  id_t  c_id;
  logic c_r;   // it is consumed
  logic hd_v;  // list head not read yet
  id_t  hd;    // .. which one
  wire  walk = st == T_SETUP || st == T_SWEEP;
  wire  nx_v = c_v ? lkq.v : hd_v;  // another edge follows

  always_comb begin
    rd = 1'b0;
    rid = c_v ? lkq.p : hd;
    if (st == T_DUMP) begin
      rd = !dq_v || x_r;
      rid = dp;
    end else if (walk) rd = nx_v && (!c_v || c_r);
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) c_v <= 1'b0;
    else if (!walk) c_v <= 1'b0;
    else if (rd) c_v <= 1'b1;
    else if (c_r) c_v <= 1'b0;

  always_ff @(posedge clk)
    if (rd) c_id <= rid;

  // ---- band set-up: columns an edge can cross inside the band -----------------------------------
  wire row_t cb = row_b(eq.y1, cfg.smp_r);
  // also in the next band
  wire c_cont = cb >= row_t'($signed({1'b0, b + 1'b1, 3'd0})) && b != bmax;
  // clip one row outside the band
  wire signed [VW+1:0] ya = ((VW+2)'($signed({1'b0, b, 3'd0})) - 1'b1) <<< VF;
  wire signed [VW+1:0] yb = ((VW+2)'($signed({1'b0, b, 3'd0})) + (VW+2)'(9)) <<< VF;
  // Long slanted edges are clipped to the band, or they would visit too many tiles.
  wire signed [VW:0] dx = (VW+1)'(eq.x1) - (VW+1)'(eq.x0);
  wire [VW:0]        adx = dx < 0 ? (VW+1)'(-dx) : (VW+1)'(dx);
  wire               clip_a = ya > (VW+2)'(eq.y0), clip_b = yb < (VW+2)'(eq.y1);
  wire               c_long = adx > ((VW+1)'(TILE_W) << VF) && (clip_a || clip_b);

  typedef struct packed {
    id_t id;
    // also in the next band; dx < 0; upper, lower end clipped
    logic                 cont, neg, ca, cb;
    logic signed [VW-1:0] x0, x1;
  } dt_t;

  logic                 dv_v, dv_r, dr_v, dr_r, dv_busy;
  logic [1:0][2*VW+3:0] dnum;
  logic [1:0][VW:0]     dquo;
  dt_t                  dti, dto;
  logic [1:0]           dov, dix;
  assign dti = '{id: c_id, cont: c_cont, neg: dx < 0, ca: clip_a, cb: clip_b, x0: eq.x0, x1: eq.x1};
  assign dnum = {clip_b ? (2*VW+4)'(adx) * (2*VW+4)'(yb - (VW+2)'(eq.y0)) : '0,
      clip_a ? (2*VW+4)'(adx) * (2*VW+4)'(ya - (VW+2)'(eq.y0)) : '0};
  assign dv_v = st == T_SETUP && c_v && c_long;

  vg_div_bank #(.NW(2*VW+4), .DW(VW+1), .QW(VW+1), .C(2), .T($bits(dt_t)), .U(8), .BPS(2)) u_div (
    .clk,
    .rst_n,
    .vi   (dv_v),
    .ri   (dv_r),
    .num  (dnum),
    .den  ((VW+1)'(eq.y1) - (VW+1)'(eq.y0)),
    .ti   (dti),
    .vo   (dr_v),
    .ro   (dr_r),
    .q    (dquo),
    .ovf  (dov),
    .inex (dix),
    .to   (dto),
    .busy (dv_busy)
  );

  // x at a distance q from the upper end of the edge.
  function automatic logic signed [VW:0] along(input dt_t t, input logic [VW:0] q);
    return t.neg ? (VW+1)'(t.x0) - $signed(q) : (VW+1)'(t.x0) + $signed(q);
  endfunction
  // one insertion per clock; results of the divider go first
  logic               q_v, q_cont;
  id_t                q_id;        // edge to insert
  logic signed [VW:0] q_xa, q_xb;  // its x range in the band
  assign dr_r = 1'b1;
  wire set_dir = st == T_SETUP && c_v && !c_long;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) q_v <= 1'b0;
    else q_v <= dr_v || set_dir;

  always_ff @(posedge clk)
    if (dr_v) begin
      q_id <= dto.id;
      q_cont <= dto.cont;
      q_xa <= dto.ca ? along(dto, dquo[0]) : (VW+1)'(dto.x0);
      q_xb <= dto.cb ? along(dto, dquo[1]) : (VW+1)'(dto.x1);
    end else begin
      q_id <= c_id;
      q_cont <= c_cont;
      q_xa <= (VW+1)'(eq.x0);
      q_xb <= (VW+1)'(eq.x1);
    end

  wire row_t qlo = row_t'((q_xa < q_xb ? q_xa : q_xb) >>> VF) - row_t'(2),
      qhi = row_t'((q_xa > q_xb ? q_xa : q_xb) >>> VF) + row_t'(3);
  wire row_t xt0 = row_t'($signed({1'b0, t0, 6'd0})), xt1 = row_t'($signed({1'b0, t1, 6'd63}));
  // first and last tile
  wire tl_t q_t0 = qlo < xt0 ? t0 : tl_t'(qlo >>> 6);
  wire tl_t q_t1 = qhi < xt0 ? t0 : qhi > xt1 ? t1 : tl_t'(qhi >>> 6);
  wire      q_out = qlo > xt1;  // right of the shape's last tile

  // ---- sweep: rows and sample groups of the edge in eq (or, in fallback, s_e) -------------------
  edge_t je;  // edge being sent
  assign je = fb ? s_e : eq;
  logic          je_v;   // .. is valid
  logic [XW-1:0] row;    // next row
  logic          row_v;  // row holds the current row of this edge
  wire row_t     ra = row_a(je.y0, cfg.smp_r), rb = row_b(je.y1, cfg.smp_r);
  wire [XW-1:0]  by = {1'b0, b, 3'd0};
  wire [XW-1:0]  y_lo = by > ys ? by : ys, y_hi = (by | XW'(7)) < ye ? by | XW'(7) : ye - 1'b1;
  // first and last row of the edge inside the band and the shape
  wire [XW-1:0] ja = ra < row_t'($signed({1'b0, y_lo})) ? y_lo : XW'(ra);
  wire [XW-1:0] jb = rb > row_t'($signed({1'b0, y_hi})) ? y_hi : XW'(rb);
  wire          j_none = y_lo > y_hi || ra > row_t'($signed({1'b0, y_hi})) ||
      rb < row_t'($signed({1'b0, y_lo})) || rb < ra;
  assign je_v = fb ? st == T_FB && s_v : st == T_SWEEP && c_v;
  wire [XW-1:0] cur = row_v ? row : ja;  // row of this clock
  // all edges of the tile are out
  wire tile_fin = fb ? st == T_FB && !s_v && r_left == 0 : st == T_SWEEP && !c_v && !hd_v;
  // one row of an edge, or the end of a tile
  logic          k_v, k_r, k_tile, k_first;  // valid, ready, end of a tile, first tile of the band
  edge_t         k_e;
  logic [XW-1:0] k_y, k_x;
  wire           jn_r = !k_v || k_r;
  assign j_done = je_v && (j_none || (jn_r && cur == jb));

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      row_v <= 1'b0;
      k_v <= 1'b0;
    end else begin
      if (!je_v || j_done) row_v <= 1'b0;
      else if (jn_r) row_v <= 1'b1;
      if (jn_r) k_v <= (je_v && !j_none) || tile_fin;
    end

  always_ff @(posedge clk)
    if (jn_r) begin
      if (je_v) row <= cur + 1'b1;
      k_tile <= !je_v;
      k_e <= je;
      k_y <= je_v ? cur : by;
      k_x <= {1'b0, tx, 6'd0};
      k_first <= tx == t0;
    end

  // the sample groups it crosses
  localparam int SY = VF + 2;

  // Saturate to SY bits: larger distances compare the same.
  function automatic logic signed [SY-1:0] satv(input logic signed [VW:0] v);
    return v > $signed((VW+1)'((1 << (SY - 1)) - 1)) ? {1'b0, {(SY-1){1'b1}}} :
        v < -$signed((VW+1)'(1 << (SY - 1))) ? {1'b1, {(SY-1){1'b0}}} : SY'(v);
  endfunction

  wire signed [SY-1:0] ka = satv((VW+1)'(k_e.y0) - $signed((VW+1)'({k_y, {VF{1'b0}}}))),
      kb = satv((VW+1)'(k_e.y1) - $signed((VW+1)'({k_y, {VF{1'b0}}})));
  logic [NGM-1:0] gh, gd, gl;  // groups crossed, sent, still to send
  logic [2:0]     gi;          // group of this clock

  always_comb begin
    gh = '0;
    gi = '0;
    for (int s = 0; s < NSMP; s++)
      if (6'(s) < cfg.smp_n && smp_y(cfg.pat, cfg.ns != 6'd1, s) >= ka &&
          smp_y(cfg.pat, cfg.ns != 6'd1, s) < kb)
        gh[s / LANES] = 1'b1;
    gl = gh & ~gd;
    for (int k = NGM - 1; k >= 0; k--)
      if (gl[k]) gi = 3'(k);
  end

  wire k_last = (gl & (gl - 1'b1)) == 0;  // last group of the row
  assign j_v = k_v && (k_tile || gl != 0);
  assign k_r = k_tile ? j_r : gl == 0 || (j_r && k_last);
  assign j_tile = k_tile;
  assign j_e = k_e;
  assign j_y = k_y;
  assign j_g = k_tile ? 3'd0 : gi;
  assign j_x = k_x;
  assign j_first = k_first;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) gd <= '0;
    else if (jn_r) gd <= '0;
    else if (j_v && j_r) gd <= gd | (gl & ~(gl - 1'b1));

  wire tile_end = tile_fin && jn_r;
  assign fb_tile_end = fb && tile_end;
  assign c_r = st == T_SETUP ? (c_long ? dv_r : !dr_v) : j_done;

  // list updates: at most one per clock
  // band list is empty, all edges are inserted
  wire setup_done = st == T_SETUP && !c_v && !hd_v && !dv_busy && !q_v;
  wire sw_cont = row_b(eq.y1, cfg.smp_r) >= row_t'($signed({1'b0, b + 1'b1, 3'd0})) && b != bmax &&
      b != w1;
  wire sw_push = st == T_SWEEP && c_v && j_done;  // edge is done with this tile
  // Next list of the edge: a tile list (push_t) or the next band's list (push_b).
  wire push_t = (st == T_SETUP && q_v && !q_out) || (sw_push && lkq.t1 != tx);
  wire push_b = (st == T_SETUP && q_v && q_out && q_cont && b != w1) ||
      (sw_push && lkq.t1 == tx && sw_cont);
  wire tl_t pt = st == T_SETUP ? q_t0 : tx + 1'b1;  // tile list to insert into
  wire id_t pid = st == T_SETUP ? q_id : c_id;      // edge to insert
  wire bd_t bnx = b + 1'b1;
  wire bd_t ikey = ins_mem ? w_key : iba;  // band list for a new edge

  // insert at the front: the new link points to the old head
  always_comb begin
    l_we = e_we || push_t || push_b;
    l_wa = e_we ? ecnt : pid;
    if (e_we) l_wd = '{v: bval[ikey], p: bhead[ikey], t1: '0};
    else if (push_t) l_wd = '{v: tval[pt], p: thead[pt], t1: st == T_SETUP ? q_t1 : lkq.t1};
    else l_wd = '{v: bval[bnx], p: bhead[bnx], t1: '0};
  end

  always_ff @(posedge clk) begin
    if (e_we) bhead[ikey] <= ecnt;
    else if (push_b) bhead[bnx] <= pid;
    if (push_t) thead[pt] <= pid;
  end

  wire band_go = st == T_BAND && !fb;
  // load the list of the next tile
  wire      tile_go = setup_done || (st == T_SWEEP && tile_end && tx != t1);
  wire tl_t tn = setup_done ? t0 : tx + 1'b1;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      bval <= '0;
      tval <= '0;
    end else if (st == T_DONE || st == T_ABORT || st == T_DUMP || (st == T_NEXT && win_go)) begin
      bval <= '0;
      tval <= '0;
    end else begin
      if (band_go) bval[b] <= 1'b0;
      if (e_we) bval[ikey] <= 1'b1;
      else if (push_b) bval[bnx] <= 1'b1;
      if (tile_go) tval[tn] <= 1'b0;
      if (push_t) tval[pt] <= 1'b1;
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) hd_v <= 1'b0;
    else if (band_go) hd_v <= bval[b];
    else if (tile_go) hd_v <= tval[tn] || (push_t && pt == tn);  // pushed in this very clock
    else if (rd && !c_v) hd_v <= 1'b0;

  always_ff @(posedge clk)
    if (band_go) hd <= bhead[b];
    else if (tile_go) hd <= push_t && pt == tn ? pid : thead[tn];

  wire [BAW:0] nb = {1'b0, bmax} - {1'b0, w0} + 1'b1;  // bands left

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      st <= T_FILL;
      ecnt <= '0;
      full <= 1'b0;
      n_cnt <= '0;
      ovf <= 1'b0;
      err <= 1'b0;
      spilled <= 1'b0;
      fb <= 1'b0;
      bx0 <= '0;
      bx1 <= '0;
      by0 <= '0;
      by1 <= '0;
      bmin <= '0;
      bmax <= '0;
      b <= '0;
      w0 <= '0;
      w1 <= '0;
      wsz <= '0;
      t0 <= '0;
      t1 <= '0;
      tx <= '0;
      end_q <= 1'b0;
      last_q <= 1'b0;
      sh <= '0;
      dp <= '0;
      dq_v <= 1'b0;
      win_go <= 1'b0;
      done <= 1'b0;
      bb_v <= 1'b0;
      n_edges <= '0;
    end else begin
      done <= 1'b0;
      bb_v <= 1'b0;
      if (start) begin
        err <= 1'b0;
        ovf <= 1'b0;
        n_edges <= '0;
      end
      if (n_v && n_r) begin
        if (ins_ok) begin
          if (n_cnt == 19'(MAX_EDGES)) begin
            ovf <= 1'b1;
            err <= 1'b1;
          end else begin
            n_cnt <= n_cnt + 1'b1;
            if (n_cnt == 0) begin
              bx0 <= mn(n_e.x0, n_e.x1);
              bx1 <= mx(n_e.x0, n_e.x1);
              by0 <= n_e.y0;
              by1 <= n_e.y1;
            end else begin
              bx0 <= mn(bx0, mn(n_e.x0, n_e.x1));
              bx1 <= mx(bx1, mx(n_e.x0, n_e.x1));
              by0 <= mn(by0, n_e.y0);
              by1 <= mx(by1, n_e.y1);
            end
          end
          if (keep) begin
            if (n_kept == 0 || iba < bmin) bmin <= iba;
            if (n_kept == 0 || ibb > bmax) bmax <= ibb;
          end
        end
        if (n_end) begin
          end_q <= 1'b1;
          last_q <= n_last;
        end
      end
      if (e_we) begin
        ecnt <= ecnt + 1'b1;
        if (&ecnt) full <= 1'b1;
      end
      unique case (st)
        T_FILL: begin
          if (n_v && !n_r) begin
            st <= T_DUMP;
            spilled <= 1'b1;
            dp <= '0;
            dq_v <= 1'b0;
          end else if (n_v && n_end) st <= T_CHECK;
        end
        T_DUMP: begin  // move the RAM contents to memory
          if (rd) begin
            dq_v <= !dp_end;
            dp <= dp + 1'b1;
          end
          if (dp_end && dq_v && x_r) begin
            st <= T_SPILL;
            dq_v <= 1'b0;
            ecnt <= '0;
            full <= 1'b0;
          end
        end
        T_SPILL:
          if (n_v && n_r && n_end) st <= T_FLUSH;
        T_FLUSH:
          if (xcnt[1:0] == 0 && !pk_v && w_idle) st <= T_CHECK;
        T_CHECK:
          if (check_go) begin
            sh <= sh + 1'b1;
            w0 <= bmin;
            w1 <= bmax;
            b <= bmin;
            st <= T_NEXT;
            win_go <= 1'b0;
            wsz <= {1'b0, bmax} - {1'b0, bmin} + 1'b1;
            fb <= 1'b0;
          end
        T_NEXT: begin  // first use: xs..ye are valid here
          if (!win_go) begin
            t0 <= tl_t'(xs >> 6);
            t1 <= tl_t'((xe - 1'b1) >> 6);
            if (bmax > bd_t'((ye - 1'b1) >> 3)) bmax <= bd_t'((ye - 1'b1) >> 3);
            if (empty || n_kept == 0) begin
              st <= T_DONE;
              bb_v <= !empty;
            end else if (!spilled) st <= T_BAND;
            else win_go <= 1'b1;
          end else begin  // load the edges of bands w0..w1 from memory
            w1 <= wsz >= nb ? bmax : w0 + bd_t'(wsz) - 1'b1;
            b <= w0;
            ecnt <= '0;
            full <= 1'b0;
            fb <= 1'b0;
            st <= T_WIN;
            if (w0 > bmax) st <= T_DONE;
          end
        end
        T_WIN:
          if (s_v && w_hit && full) st <= T_ABORT;
          else if (r_left == 0 && r_idle) st <= T_BAND;
        // does not fit: smaller window, or no window at all
        T_ABORT:
          if (r_idle) begin
            if (w1 == w0) begin
              fb <= 1'b1;
              b <= w0;
              tx <= t0;
              st <= T_BAND;
            end else begin
              wsz <= {1'b0, (w1 - w0) >> 1} + 1'b1;
              st <= T_NEXT;
            end
          end
        T_BAND: st <= fb ? T_FB : T_SETUP;
        T_SETUP:
          if (setup_done) begin
            tx <= t0;
            st <= T_SWEEP;
          end
        T_SWEEP:
          if (tile_end) begin
            if (tx != t1) tx <= tx + 1'b1;
            else if (b == bmax) begin
              st <= T_DONE;
              bb_v <= 1'b1;
            end else if (b == w1) begin  // next window; a larger one if this was half empty
              w0 <= b + 1'b1;
              st <= T_NEXT;
              if (!full && !ecnt[EAW-1]) wsz <= wsz[BAW] ? wsz : wsz << 1;
            end else begin
              b <= b + 1'b1;
              st <= T_BAND;
            end
          end
        T_FB:
          if (tile_end) begin
            if (tx != t1) tx <= tx + 1'b1;
            else if (b == bmax) begin
              st <= T_DONE;
              bb_v <= 1'b1;
            end else begin
              w0 <= b + 1'b1;
              st <= T_NEXT;
            end
          end
        T_DONE: begin
          if (!ovf) n_edges <= n_edges + 32'(n_cnt);
          n_cnt <= '0;
          ecnt <= '0;
          full <= 1'b0;
          spilled <= 1'b0;
          end_q <= 1'b0;
          fb <= 1'b0;
          win_go <= 1'b0;
          done <= last_q;
          st <= T_FILL;
        end
        default: st <= T_FILL;
      endcase
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) n_kept <= '0;
    else if (st == T_DONE) n_kept <= '0;
    else if (n_v && n_r && keep) n_kept <= n_kept + 1'b1;

  always_ff @(posedge clk)
    if (st != T_DUMP) dp_end <= 1'b0;
    else if (rd && &dp) dp_end <= 1'b1;
  assign busy = st != T_FILL || k_v || n_v || n_cnt != 0;
  wire unused = &{1'b0, end_q, dov, dix};
endmodule
