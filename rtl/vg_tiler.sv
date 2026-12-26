//==================================================================================================
// File    : vg_tiler.sv
// Project : Tessara-VG
// Module  : vg_tiler
// Purpose : Edge store and tile walker
// Used by : vg_core
// C model : shape_fill(), add_edge(), edge_cols() in sw/cmodel/vg_core.c
//
// Collects the edges of one shape, then visits its 64x8 tiles in raster order and hands the
// rasteriser every edge that can cross the tile, row by row.  A row of tiles is called a band.
// Only tiles inside the area of the operation count (vg_area).  Edges above, below and right of it
// are dropped; those on its left count for the first tile, because they change the winding there.
//
// The edges of a shape live in one RAM of E entries.  Every edge is in exactly one linked list at
// any time, so a single link RAM serves all of them:
//   band list b    edges waiting for tile row b (first the row in which they start)
//   tile list t    edges of the current band waiting for tile column t
// Band set-up moves a band list into tile lists; an edge that is done with a tile moves to the
// next tile it crosses, or to the next band.  A shape inside one tile column needs no set-up: the
// band list is the list of its only tile.  Most pieces of a stroke are that small.
//
// A shape with more than E edges goes through the edge buffer in memory.  Whenever the store is
// full it is written there band by band, so memory holds runs of E edges, each sorted by first
// band.  Then the bands are drawn one after the other; before each, the next edges of every run are
// read until all that start in the band are here.  Every edge is read once.  Entries of edges that
// are done go to a free list and are used again.
//
// If the store is too small for that, or there are more than RN runs, the bands are drawn in
// windows that fit, and all edges are read for each window.  A single band that does not fit is
// drawn by streaming all edges for each of its tiles: slow, but there is no limit below MAX_EDGES.
//
// Curves arrive as many short edges.  An edge that lies between two sample rows changes nothing
// and is not stored; the sweep sends only the sample groups an edge crosses.
//
// Strokes consist of many small shapes, so these have a way of their own.  The first edges of every
// shape go into a queue as well.  If all of them fit and the shape lies in one tile, the queue
// feeds the rasteriser and the next shape is stored meanwhile; the lists are not used.
//
// State machine (st):
//   T_FILL   store the edges from the front end           T_BAND   start a band
//   T_DUMP   store is full: move it to memory             T_SETUP  band list -> tile lists
//   T_FLUSH  write the last line, wait for memory         T_SWEEP  send the edges of each tile
//   T_CHECK  bounds of the shape                          T_FB     fallback: stream all edges
//   T_NEED   which runs have edges for this band?         T_NEXT   choose the next window
//   T_LOAD   read the next edges of these runs            T_DONE   shape finished
//   T_WIN    load the edges of a window of bands
//   T_ABORT  they do not fit: windows, a smaller one, or fallback
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_tiler
  import vg_pkg::*, vg_rom_pkg::*;
#(
  parameter int EAW = 12,  // edge store: 2^EAW edges
  parameter int LANES = 16,  // samples tested per clock by the rasteriser
  localparam int LKW = EAW + 1 + $clog2(MAX_DIM / TILE_W)  // bits of a link
) (
  // clock and reset
  input  logic                     clk,
  input  logic                     rst_n,
  // control
  input  logic                     start,    // new draw
  input  draw_t                    cfg,      // state of the draw
  input  area_t                    ar,       // area to draw to; needed two clocks after an edge
  // edges from the front end
  input  logic                     i_v,
  output logic                     i_r,
  input  logic signed [    VW-1:0] i_x0,
  input  logic signed [    VW-1:0] i_y0,
  input  logic signed [    VW-1:0] i_x1,
  input  logic signed [    VW-1:0] i_y1,
  input  logic                     i_line,   // there is an edge
  input  logic                     i_end,    // last edge of the shape
  input  logic                     i_last,   // last edge of the draw
  // edge buffer in memory: two tilers share it, one after the other
  output logic                     m_need,   // this draw uses it or may still need it
  input  logic                     m_ok,     // it is this tiler's; stays 1 until m_need is 0
  // edge buffer in memory: write
  output logic                     wq_v,
  input  logic                     wq_r,
  output logic        [   LAW-1:0] wq_a,
  output logic        [    LW-1:0] wq_d,
  output logic        [LINE_B-1:0] wq_s,
  input  logic                     w_idle,   // all lines are written
  // edge buffer in memory: read
  output logic                     rq_v,
  input  logic                     rq_r,
  output logic        [   LAW-1:0] rq_a,
  input  logic                     rs_v,
  output logic                     rs_r,
  input  logic        [    LW-1:0] rs_d,
  // to the rasteriser: one edge, row and sample group, or the end of a tile
  output logic                     j_v,
  input  logic                     j_r,
  output logic                     j_tile,   // end of a tile
  output edge_t                    j_e,      // edge
  output logic        [    XW-1:0] j_y,      // pixel row
  output logic        [       2:0] j_g,      // sample group
  output logic        [    XW-1:0] j_x,      // left border of the tile
  output logic                     j_first,  // first tile of the band
  output logic        [       5:0] j_c0,     // first and last pixel column of the shape
  output logic        [       5:0] j_c1,
  output logic                     j_new,    // first tile of a shape
  // shape in work: xs <= x < xe, ys <= y < ye; the rasteriser may still hold earlier ones
  output logic        [    XW-1:0] xs,
  output logic        [    XW-1:0] xe,
  output logic        [    XW-1:0] ys,
  output logic        [    XW-1:0] ye,
  output logic                     bb_v,     // pulse: xs..ye is a drawn shape
  // state
  output logic                     done,     // pulse: draw finished
  output logic                     err,      // a shape had more than MAX_EDGES edges
  output logic        [      31:0] n_edges,  // edges of the draw
  output logic                     busy,
  // SRAM: 2^EAW edges
  output logic                     edg_we,
  output logic        [   EAW-1:0] edg_wa,
  output logic        [EDGE_W-1:0] edg_wd,
  output logic                     edg_re,
  output logic        [   EAW-1:0] edg_ra,
  input  logic        [EDGE_W-1:0] edg_rd,
  // SRAM: links of the edge lists
  output logic                     lnk_we,
  output logic        [   EAW-1:0] lnk_wa,
  output logic        [   LKW-1:0] lnk_wd,
  output logic                     lnk_re,
  output logic        [   EAW-1:0] lnk_ra,
  input  logic        [   LKW-1:0] lnk_rd
);

  localparam int E = 1 << EAW;  // edges on the chip
  // bits of a band, of a tile column
  localparam int BAW = $clog2(MAX_DIM / TILE_H), TAW = $clog2(MAX_DIM / TILE_W);
  localparam int NGM = NSMP / LANES;  // sample groups
  typedef logic [EAW-1:0] id_t;  // edge number
  typedef logic [BAW-1:0] bd_t;  // band
  typedef logic [TAW-1:0] tl_t;  // tile column
  typedef logic signed [VI+1:0] row_t;  // rows and columns before clipping
  typedef enum logic [3:0] {
    T_FILL,
    T_DUMP,
    T_FLUSH,
    T_CHECK,
    T_NEED,
    T_LOAD,
    T_WIN,
    T_ABORT,
    T_BAND,
    T_SETUP,
    T_SWEEP,
    T_FB,
    T_NEXT,
    T_DONE
  } st_e;
  st_e st;

  // ---- rows an edge can touch: some sample of the row is within [y0,y1) -------------------------
  localparam logic signed [VW+1:0] HALF = (VW+2)'(1) <<< (VF - 1), UP = ((VW+2)'(1) <<< VF) - 1'b1;
  // First and last row; r: vertical reach of the samples.
  function automatic row_t row_a(input logic signed [VW-1:0] y0, input logic [VF:0] r);
    return row_t'(((VW + 2)'(y0) - HALF - $signed({{(VW + 1 - VF) {1'b0}}, r}) + UP) >>> VF);
  endfunction
  function automatic row_t row_b(input logic signed [VW-1:0] y1, input logic [VF:0] r);
    return row_t'(((VW + 2)'(y1) - HALF + $signed({{(VW + 1 - VF) {1'b0}}, r}) + UP) >>> VF) - 1'b1;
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
    return (VF + 2)'(o) + (VF + 2)'(1 << (VF - 1));
  endfunction

  // some sample row, of any pixel row, is within [y0,y1)
  function automatic logic any_row(input logic signed [VW-1:0] y0, input logic signed [VW-1:0] y1);
    logic signed [VW:0] d;
    logic               h;
    d = (VW + 1)'(y1) - (VW + 1)'(y0);
    h = d >= (VW + 1)'(1 << VF);
    for (int s = 0; s < NSMP; s++) begin
      // verilog_format: off
      if (6'(s) < cfg.smp_n &&
          VF'(smp_y(cfg.pat, cfg.ns != 6'd1, s) - $signed((VF+2)'(y0))) < d[VF-1:0])
        h = 1'b1;
      // verilog_format: on
    end
    return h;
  endfunction

  // ---- input: normalise; rows and columns; bands and cull ---------------------------------------
  wire row_t y0 = row_t'($signed({1'b0, ar.y0})), y1 = row_t'($signed({1'b0, ar.y1}));  // rows
  // bands of the first and the last row
  function automatic bd_t band_a(input row_t a, input row_t l);
    return a < l ? bd_t'(l >>> 3) : bd_t'(a >>> 3);
  endfunction
  function automatic bd_t band_b(input row_t b, input row_t h);
    return b >= h ? bd_t'((h - 1'b1) >>> 3) : bd_t'(b >>> 3);
  endfunction

  typedef struct packed {
    logic  line, fin, last;  // there is an edge; last one of the shape, of the draw
    edge_t e;                // normalised: y0 < y1
  } ni_t;

  ni_t n0, n1, n2;  // stage registers; n2 is the edge to store
  logic n0_v, n1_v, n_v;  // .. valid
  logic n0_r, n1_r, n_r;  // .. taken by the next stage
  row_t n1_a, n1_b;  // first and last row
  logic n1_any;  // crosses a sample row
  logic signed [VW-1:0] n1_x0, n1_x1, n_x0, n_x1;  // left and right end
  bd_t n_ba, n_bb;  // first and last band
  logic        n_in;  // touches a sample row of the area
  logic [18:0] n_cnt;  // edges of the shape, culled ones included
  logic [18:0] n_add;  // .. of the shape just finished
  logic        n_max;  // n_cnt == MAX_EDGES
  logic signed [VW-1:0] bx0, by0, bx1, by1;  // bounding box of the shape
  assign n1_r = !n_v || n_r;
  assign n0_r = !n1_v || n1_r;
  assign i_r  = !n0_v || n0_r;
  wire        n_line = n2.line, n_end = n2.fin, n_last = n2.last;
  wire edge_t n_e = n2.e;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {n0_v, n1_v, n_v} <= '0;
    else begin
      if (i_r) n0_v <= i_v;
      if (n0_r) n1_v <= n0_v;
      if (n1_r) n_v <= n1_v;
    end

  always_ff @(posedge clk) begin
    if (i_r) begin
      n0.line <= i_line && i_y0 != i_y1;
      n0.fin <= i_end;
      n0.last <= i_last;
      n0.e <= i_y0 < i_y1 ?
      '{up: 1'b1, x0: i_x0, y0: i_y0, x1: i_x1, y1: i_y1}
      :
      '{up: 1'b0, x0: i_x1, y0: i_y1, x1: i_x0, y1: i_y0};
    end
    if (n0_r) begin
      n1     <= n0;
      n1_a   <= row_a(n0.e.y0, cfg.smp_r);
      n1_b   <= row_b(n0.e.y1, cfg.smp_r);
      n1_any <= any_row(n0.e.y0, n0.e.y1);
      n1_x0  <= n0.e.x0 < n0.e.x1 ? n0.e.x0 : n0.e.x1;
      n1_x1  <= n0.e.x0 < n0.e.x1 ? n0.e.x1 : n0.e.x0;
    end
    if (n1_r) begin
      n2 <= n1;
      n_x0 <= n1_x0;
      n_x1 <= n1_x1;
      n_ba <= band_a(n1_a, y0);
      n_bb <= band_b(n1_b, y1);
      // culled: no row, or right of the area
      // verilog_format: off
      n_in <= ar.some && n1_any && n1_b >= y0 && n1_a < y1 && n1_b >= n1_a &&
          n1_x0 < $signed(VW'({ar.x1 + 1'b1, {VF{1'b0}}}));
      // verilog_format: on
    end
  end

  // Edges read back from memory: rows, then bands.
  wire ins_mem = st == T_WIN || st == T_LOAD;  // insert from memory
  edge_t s_e, m1_e, m2_e;  // edge from memory; stages
  logic s_v, s_r;  // s_e valid, taken
  logic m1_v, m2_v;  // stages valid
  row_t m1_a, m1_b;  // first and last row
  logic m2_hit;  // crosses the window
  bd_t  m2_key;  // .. its first band there
  bd_t w0, w1;  // window; all bands while the runs are read
  wire bd_t m1_ba = band_a(m1_a, y0), m1_bb = band_b(m1_b, y1);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {m1_v, m2_v} <= '0;
    else {m1_v, m2_v} <= ins_mem ? {s_v, m1_v} : 2'b00;

  always_ff @(posedge clk) begin
    m1_e   <= s_e;
    m1_a   <= row_a(s_e.y0, cfg.smp_r);
    m1_b   <= row_b(s_e.y1, cfg.smp_r);
    m2_e   <= m1_e;
    m2_hit <= !(m1_bb < w0 || m1_ba > w1);
    m2_key <= m1_ba < w0 ? w0 : m1_ba;
  end

  // insertion: from the input or from memory
  edge_t ie;  // edge to insert
  assign ie = ins_mem ? m2_e : n_e;

  // ---- edge RAM, link RAM, list heads -----------------------------------------------------------
  typedef struct packed {
    logic v;
    id_t  p;
    tl_t  t1;
  } lk_t;  // next edge, last tile column
  id_t  ecnt;  // next entry not used yet
  logic full;  // .. there is none
  id_t  eid;  // entry for a new edge
  logic e_we, l_we, e_rd, rd;  // write edge, link; read edge, link
  id_t e_ra, rid, l_wa;  // edge, link to read; link to write
  lk_t l_wd, lkq;  // link: write data, read data
  edge_t eq;  // edge read
  assign edg_we = e_we;
  assign edg_wa = eid;
  assign edg_wd = ie;
  assign edg_re = e_rd;
  assign edg_ra = e_ra;
  assign eq     = edg_rd;
  // Written one clock later: the old head comes out of a big multiplexer.  A list is read two
  // clocks after the last insertion at the earliest.
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) lnk_we <= 1'b0;
    else lnk_we <= l_we;
  always_ff @(posedge clk) begin
    lnk_wa <= l_wa;
    lnk_wd <= l_wd;
  end
  assign lnk_re = rd;
  assign lnk_ra = rid;
  assign lkq    = lnk_rd;
  // First edge of each band list and tile list.  Read in the same clock, so not in an SRAM.
  id_t bhead[1 << BAW], thead[1 << TAW];
  logic [(1<<BAW)-1:0] bval;  // band list is not empty
  logic [(1<<TAW)-1:0] tval;  // tile list is not empty

  // ---- shape bounds (shape_fill() of the C core) ------------------------------------------------
  function automatic logic signed [VW-1:0] mn(input logic signed [VW-1:0] a, b);
    return a < b ? a : b;
  endfunction
  function automatic logic signed [VW-1:0] mx(input logic signed [VW-1:0] a, b);
    return a > b ? a : b;
  endfunction

  // First pixel, and last pixel + 1, of a range, not outside the area: l, m;
  // pre: pixel mode, the range starts one pixel earlier.
  function automatic logic [XW-1:0] lo_px(input logic signed [VW-1:0] a, input logic pre,
                                          input logic [XW-1:0] l);
    row_t t;
    t = row_t'(a >>> VF) - row_t'($signed({1'b0, pre}));
    return t < row_t'($signed({1'b0, l})) ? l : t > row_t'(MAX_DIM) ? XW'(MAX_DIM) : XW'(t);
  endfunction

  function automatic logic [XW-1:0] hi_px(input logic signed [VW-1:0] a, input logic pre,
                                          input logic [XW-1:0] m);
    row_t t;
    t = row_t'(a >>> VF) + 1'b1;
    if (t < row_t'($signed({1'b0, pre}))) t = row_t'($signed({1'b0, pre}));
    return t > row_t'($signed({1'b0, m})) ? m : XW'(t);
  endfunction

  wire  pre = !cfg.sink;
  logic k_v;  // a job for the rasteriser is waiting in the output register
  logic k1_v, k2_v;  // .. in the stages behind it
  // Jobs of the shape before may still be on their way: they carry all they need.
  wire check_go = st == T_CHECK;

  // ---- queue of small shapes --------------------------------------------------------------------
  // What an edge needs to know about its tile.
  typedef struct packed {
    tl_t           tx;           // tile column
    bd_t           b;            // band
    logic [5:0]    c0,    c1;    // pixel columns of the shape
    logic [XW-1:0] y_lo,  y_hi;  // rows of band and shape
    logic          first, nw;    // first tile of the band, of the shape
  } tc_t;

  localparam int QD = 32, QW = $clog2(QD);  // edges in the queue
  typedef struct packed {
    logic [QW-1:0] n;
    tc_t           c;
  } sq_t;  // small shape: edges, its tile
  edge_t qm[QD];
  logic [QW-1:0] q_wp, q_cp, q_rp;  // next one to write; first one of the shape; next one to read
  logic [QW-1:0] q_n;  // edges of the shape
  logic          q_bad;  // they do not fit
  logic          p0_v;  // stage 0 of the sweep holds one of them
  logic          tiny;  // the shape in T_BAND goes this way
  logic          tiny_go;  // .. now
  logic sq_v, sq_r, sq_go;  // a small shape is being sent
  logic          sq_vi;  // there is room for one more
  sq_t           sq;
  logic [QW-1:0] sq_i;  // its edges sent so far
  logic          shape_done;  // the edge store is free for the next shape
  wire           q_full = q_wp + 1'b1 == q_rp;

  always_ff @(posedge clk)
    if (check_go) begin
      xs <= lo_px(bx0, pre, ar.x0);
      xe <= hi_px(bx1, pre, ar.x1);
      ys <= lo_px(by0, pre, ar.y0);
      ye <= hi_px(by1, pre, ar.y1);
    end

  // ---- edge buffer in memory: 4 edges per line --------------------------------------------------
  logic                spilled;  // shape is in memory
  logic  [18:0]        xcnt;  // edges in memory
  logic  [ 3:0][127:0] pk;  // line being filled
  logic                pk_v;  // .. is complete
  edge_t               x_e;
  logic x_v, x_r;  // edge to append
  assign x_r  = !pk_v;  // not in the clock in which the bus takes the line: that signal comes late
  assign wq_v = pk_v;
  assign wq_d = pk;
  assign wq_s = '1;
  logic [LAW-1:0] wline;  // next line to write
  assign wq_a = wline;
  wire flush_pk = st == T_FLUSH && x_r && xcnt[1:0] != 0;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      pk_v  <= 1'b0;
      xcnt  <= '0;
      wline <= '0;
    end else begin
      if (wq_v && wq_r) begin
        pk_v  <= 1'b0;
        wline <= wline + 1'b1;
      end
      if (st == T_FILL && !spilled) begin
        xcnt  <= '0;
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
    if (st == T_FILL && !spilled) xn <= '0;
    else if (x_v && x_r) xn <= xn + 1'b1;
  end

  // ---- runs -------------------------------------------------------------------------------------
  // A run is read in chunks.  Before band b is drawn, one chunk is read of every run whose last
  // edge so far starts in band b or before; this is repeated until there is none.
  localparam int RN  = 16, RNW = $clog2(RN);      // runs at most
  localparam int CHW = EAW > 8 ? EAW - 8 : 0;     // a chunk has 2^CHW lines
  localparam int CEW = CHW + 2, CPW = EAW - CEW;  // bits of an edge in it, of a chunk in its run
  localparam int CIW = RNW + CPW;
  typedef logic [RNW-1:0] rn_t;
  bd_t bmin, bmax, b;  // bands of the shape, current band
  logic r_go, r_kill;  // reader: start with all edges; stop and discard
  logic run;  // the shape is drawn from its runs
  logic [18:0] xm;  // edges in memory - 1
  bd_t rk[RN];  // first band of the last edge read
  logic [CPW-1:0] rp[RN];  // next chunk
  logic [RN-1:0] r_all;  // all chunks are requested
  logic [RN-1:0] nd, qd, sd;  // runs to read in this round: all, to request, to arrive
  logic [CEW+RNW:0] r_tot;  // edges of the round
  logic [      1:0] nd_c;  // clocks since T_NEED started
  logic             nd_any;
  logic             rd_go;  // the round starts
  logic ci_v, ci_r;  // a chunk is chosen, taken by the reader
  logic [CIW-1:0] ci;  // .. which one
  logic [CEW-1:0] s_ix;  // edge in the chunk that arrives
  rn_t            m1_rn;
  wire            ci_end = 19'(ci) == xm >> CEW;  // it is the last one of the shape

  function automatic rn_t lowest(input logic [RN-1:0] v);
    lowest = '0;
    for (int k = RN - 1; k >= 0; k--) if (v[k]) lowest = rn_t'(k);
  endfunction

  function automatic logic [RNW:0] ones(input logic [RN-1:0] v);
    ones = '0;
    for (int k = 0; k < RN; k++) ones += (RNW + 1)'(v[k]);
  endfunction

  wire rn_t           q_rn = lowest(qd), s_rn = lowest(sd);
  wire rn_t           l_rn = rn_t'(xm >> EAW);  // last run
  // the round contains the last chunk of the shape, which may be shorter
  wire                nd_end = nd[l_rn] && rp[l_rn] == xm[CEW+:CPW];
  wire      [CEW-1:0] lacks = ~xm[CEW-1:0];  // edges it has less than the others
  assign rd_go = st == T_NEED && nd_c == 2'd2 && nd_any;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      nd     <= '0;
      qd     <= '0;
      sd     <= '0;
      nd_c   <= '0;
      nd_any <= 1'b0;
      r_all  <= '0;
      ci_v   <= 1'b0;
      s_ix   <= '0;
    end else begin
      nd_c <= st == T_NEED ? nd_c + 1'b1 : '0;
      for (int k = 0; k < RN; k++) nd[k] <= rn_t'(k) <= l_rn && !r_all[k] && rk[k] <= b;
      nd_any <= nd != 0;
      if (!ci_v || ci_r) begin
        ci_v <= qd != 0;
        qd   <= qd & (qd - 1'b1);
        if (qd != 0 && (&rp[q_rn] || (q_rn == l_rn && rp[q_rn] == xm[CEW+:CPW])))
          r_all[q_rn] <= 1'b1;
      end
      if (st == T_LOAD && s_v) begin
        s_ix <= s_ix + 1'b1;
        if (&s_ix) sd <= sd & (sd - 1'b1);
      end
      if (rd_go) begin
        qd   <= nd;
        sd   <= nd;
        s_ix <= '0;
      end
      if (st == T_CHECK) r_all <= '0;
      if (r_kill) begin
        qd   <= '0;
        ci_v <= 1'b0;
      end
    end

  always_ff @(posedge clk) begin
    xm    <= xn - 1'b1;
    r_tot <= {ones(nd), CEW'(0)} - (nd_end ? (CEW + RNW + 1)'(lacks) : '0);
    if (!ci_v || ci_r) begin
      ci <= {q_rn, rp[q_rn]};
      if (qd != 0) rp[q_rn] <= rp[q_rn] + 1'b1;
    end
    m1_rn <= s_rn;
    if (st == T_LOAD && m1_v) rk[m1_rn] <= m1_ba;
    if (st == T_CHECK)
      for (int k = 0; k < RN; k++) begin
        rk[k] <= '0;
        rp[k] <= '0;
      end
  end

  // reader: streams the whole buffer or the chunks of a round, one edge per clock
  localparam int RL = 16;  // lines on their way; vg_axi has room for them
  logic [   16:0] r_nl;  // lines still to request
  logic [LAW-1:0] r_a;  // next line
  logic [    4:0] r_cr;  // lines that may be requested
  logic lf_v, lf_r;  // line at the input
  logic [LW-1:0] lf_d;
  logic [   1:0] r_ix;  // edge inside the line
  logic [  18:0] r_left;  // edges still to deliver
  assign lf_v = rs_v;
  assign lf_d = rs_d;
  assign rs_r = lf_r;
  assign rq_v = r_nl != 0 && r_cr != 0;
  assign rq_a = r_a;
  assign s_v  = lf_v && r_left != 0;
  assign s_e  = edge_t'(lf_d[r_ix*128+:EDGE_W]);
  assign lf_r = r_left == 0 || (s_r && (r_ix == 2'd3 || r_left == 1));
  wire r_idle = r_nl == 0 && r_cr == 5'(RL);
  assign ci_r = r_nl == 0;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      r_nl   <= '0;
      r_a    <= '0;
      r_cr   <= 5'(RL);
      r_ix   <= '0;
      r_left <= '0;
    end else begin
      r_cr <= r_cr - 5'(rq_v && rq_r) + 5'(lf_v && lf_r);
      if (rq_v && rq_r) begin
        r_nl <= r_nl - 1'b1;
        r_a  <= r_a + 1'b1;
      end
      if (s_v && s_r) begin
        r_ix   <= r_ix + 1'b1;
        r_left <= r_left - 1'b1;
      end
      if (ci_v && ci_r) begin
        r_nl <= ci_end ? 17'(xm[CEW-1:0] >> 2) + 1'b1 : 17'(1 << CHW);
        r_a  <= cfg.ebuf_addr[31:6] + (LAW'(ci) << CHW);
      end
      if (rd_go) begin
        r_ix   <= '0;
        r_left <= 19'(r_tot);
      end
      if (r_kill) begin
        r_nl   <= '0;
        r_left <= '0;
      end
      if (r_go) begin
        r_nl   <= 17'((xn + 19'd3) >> 2);
        r_a    <= cfg.ebuf_addr[31:6];
        r_ix   <= '0;
        r_left <= xn;
      end
    end

  // ---- control ----------------------------------------------------------------------------------
  logic [BAW:0] wsz;  // window size to try
  tl_t t0, t1, tx;  // tile columns of the shape, current one
  logic       one;  // t0 == t1, valid from the first clock after T_BAND
  logic [5:0] c1;  // last pixel column of the shape in tile t1
  logic       fresh;  // no tile of the shape is finished
  logic ovf, end_q, last_q, fb;  // too many edges; shape end seen; fallback
  logic dp_v, dp_end;  // dump: b is valid; last list started
  id_t         fl;  // free list: first entry
  logic        fl_v;  // .. there is one
  logic        win_go;  // edges come from memory, window by window
  logic [18:0] n_kept;  // edges that touch a row of the area
  logic        fb_tile_end;
  logic        ed_r;  // the walk's output has room for an edge
  wire         ins_ok = n_v && n_line && !ovf;
  // The edge is stored: it crosses a sample row of the area.
  wire         keep = ins_ok && n_in && !n_max;
  assign n_r = st == T_FILL && !(keep && full);
  // a window or a run that does not fit is given up, so nothing waits here
  assign s_r = ins_mem || (st == T_FB && ed_r);
  // nothing to draw
  wire empty = n_cnt == 0 || ovf || !ar.some || xs >= xe || ys >= ye;
  // The lists wait until the small shapes in front have left.
  wire band_ok = st == T_BAND && !tiny && !sq_v && !p0_v;
  assign r_go = (band_ok && fb) || (st == T_NEXT && win_go && w0 <= bmax) ||
      (st == T_FB && fb_tile_end && tx != t1);
  assign r_kill = st == T_ABORT;

  // ---- walk of a list ---------------------------------------------------------------------------
  // Band and tile lists are walked to read their edges, the free list to use its entries.
  // rid -> link one clock later (l_v, l_id) -> edge after another one (c_v, c_id).  The link read
  // is the address of the next one, a loop through the SRAM that must fit one clock.  So nothing
  // else hangs on that address: the edge SRAM gets it from a register.  Whether there is a next
  // one isn't asked before reading: behind the last edge a word is read that nobody uses.
  logic l_v;  // lkq holds the link of l_id
  id_t  l_id;
  logic l_go;  // .. it moves on
  logic c_v;  // eq holds the edge c_id
  id_t  c_id;
  tl_t  c_t1;  // .. its last tile column
  wire  c_r = ed_r;  // it is consumed
  logic hd_v;  // list head not read yet
  id_t  hd;  // .. which one
  wire  load = st == T_LOAD;  // the entry goes to an edge from memory
  wire  walk = st == T_SETUP || st == T_SWEEP || st == T_DUMP || load;
  assign l_go = l_v && (load ? m2_v : !c_v || c_r);

  assign rd   = walk && (l_v ? l_go : hd_v);
  assign rid  = l_v ? lkq.p : hd;
  assign e_rd = l_go && !load;
  assign e_ra = l_id;

  // new edges take entries of the free list first
  wire no_room = full && !(load && l_v);
  assign eid = load && l_v ? l_id : ecnt;
  wire fill_we = st == T_FILL && keep && !full, mem_we = ins_mem && m2_v && m2_hit && !no_room;
  assign e_we = fill_we || mem_we;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      l_v <= 1'b0;
      c_v <= 1'b0;
    end else if (!walk) begin
      l_v <= 1'b0;
      c_v <= 1'b0;
    end else begin
      if (rd) l_v <= !l_v || lkq.v;
      if (e_rd) c_v <= 1'b1;
      else if (c_r) c_v <= 1'b0;
    end

  always_ff @(posedge clk) begin
    if (rd) l_id <= rid;
    if (l_go) begin
      c_id <= l_id;
      c_t1 <= lkq.t1;
    end
  end

  // The cut keeps the loop from the RAM outputs to their next address short.
  typedef struct packed {
    id_t   id;
    tl_t   t1;  // last tile column
    edge_t e;
  } wk_t;

  wk_t ed;  // edge for set-up, sweep or, in fallback, from memory
  logic ed_v, ed_go;  // valid, taken

  vg_cut #(
    .W($bits(wk_t))
  ) u_ed (
    .clk,
    .rst_n,
    .vi(st == T_FB ? s_v : c_v),
    .ri(ed_r),
    .d ({c_id, c_t1, st == T_FB ? s_e : eq}),
    .vo(ed_v),
    .ro(ed_go),
    .q (ed)
  );

  assign x_v = st == T_DUMP && ed_v;
  assign x_e = ed.e;

  // ---- band set-up: columns an edge can cross inside the band -----------------------------------
  // clip one row outside the band
  wire signed [VW+1:0] ya = ((VW + 2)'($signed({1'b0, b, 3'd0})) - 1'b1) <<< VF;
  wire signed [VW+1:0] yb = ((VW + 2)'($signed({1'b0, b, 3'd0})) + (VW + 2)'(9)) <<< VF;
  // 1: differences; 2: magnitude, flags
  logic u_ce, u1_v, u2_v;  // stages advance, valid
  id_t u1_id;
  logic signed [VW-1:0] u1_x0, u1_x1;
  logic signed [VW:0] u1_dx;  // x1 - x0
  logic [VW:0] u1_dy, u2_dy, u2_adx;  // y1 - y0, |dx|
  logic signed [VW+2:0] u1_a, u1_b, u1_c;  // ya - y0, yb - y0, yb - y1
  logic signed [VW+2:0] u2_a, u2_b;
  row_t u1_rb;  // last row

  typedef struct packed {
    id_t                  id;
    // also in the next band; dx < 0; upper, lower end clipped
    logic                 cont, neg, ca, cb;
    logic signed [VW-1:0] x0,   x1;
  } dt_t;

  dt_t u2_t, u4_t;
  logic dv_v, dv_r, dr_v, dr_r, dv_busy, mu_b;
  logic        [ 2:0]           mu_v;
  logic        [VW:0]           u4_dy;
  logic signed [ 1:0][2*VW+4:0] u4_p;  // products
  logic        [ 1:0][2*VW+3:0] dnum;
  logic        [ 1:0][    VW:0] dquo;
  dt_t dti, dto;
  logic [1:0] dov, dix;
  // Long slanted edges are clipped to the band, or they would visit too many tiles.
  wire u2_long = u2_adx > ((VW + 1)'(TILE_W) << VF) && (u2_t.ca || u2_t.cb);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {u1_v, u2_v} <= '0;
    else if (u_ce) {u1_v, u2_v} <= {st == T_SETUP && ed_v, u1_v};

  always_ff @(posedge clk)
    if (u_ce) begin
      u1_id <= ed.id;
      u1_x0 <= ed.e.x0;
      u1_x1 <= ed.e.x1;
      u1_dx <= (VW + 1)'(ed.e.x1) - (VW + 1)'(ed.e.x0);
      u1_dy <= (VW + 1)'(ed.e.y1) - (VW + 1)'(ed.e.y0);
      u1_a <= (VW + 3)'(ya) - (VW + 3)'(ed.e.y0);
      u1_b <= (VW + 3)'(yb) - (VW + 3)'(ed.e.y0);
      u1_c <= (VW + 3)'(yb) - (VW + 3)'(ed.e.y1);
      u1_rb <= row_b(ed.e.y1, cfg.smp_r);
      u2_t <= '{
          id: u1_id,
          cont: u1_rb >= row_t'($signed({1'b0, b + 1'b1, 3'd0})) && b != bmax,
          neg: u1_dx < 0,
          ca: u1_a > 0,
          cb: u1_c < 0,
          x0: u1_x0,
          x1: u1_x1
      };
      u2_adx <= u1_dx < 0 ? (VW + 1)'(-u1_dx) : (VW + 1)'(u1_dx);
      u2_dy <= u1_dy;
      u2_a <= u1_a;
      u2_b <= u1_b;
    end

  // the products in front of the divider take two clocks
  logic mu_ce;
  assign mu_ce = !dv_v || dv_r;

  vg_vpipe #(2) u_muv (
    .clk,
    .rst_n,
    .ce  (mu_ce),
    .vi  (u2_v && u2_long),
    .vo  (dv_v),
    .busy(mu_b),
    .v   (mu_v)
  );

  vg_mul #(
    .AW(VW + 3),
    .BW(VW + 2)
  ) u_pa (
    .clk,
    .ce(mu_ce),
    .a (u2_a),
    .b ({1'b0, u2_adx}),
    .p (u4_p[0])
  );

  vg_mul #(
    .AW(VW + 3),
    .BW(VW + 2)
  ) u_pb (
    .clk,
    .ce(mu_ce),
    .a (u2_b),
    .b ({1'b0, u2_adx}),
    .p (u4_p[1])
  );

  vg_dly #(
    .W($bits(dt_t) + VW + 1),
    .N(2)
  ) u_mud (
    .clk,
    .rst_n,
    .ce(mu_ce),
    .d ({u2_t, u2_dy}),
    .q ({u4_t, u4_dy})
  );

  assign dti  = u4_t;
  assign dnum = {u4_t.cb ? (2 * VW + 4)'(u4_p[1]) : '0, u4_t.ca ? (2 * VW + 4)'(u4_p[0]) : '0};

  vg_div_bank #(
    .NW (2 * VW + 4),
    .DW (VW + 1),
    .QW (VW + 1),
    .C  (2),
    .T  ($bits(dt_t)),
    .U  (8),
    .BPS(2)
  ) u_div (
    .clk,
    .rst_n,
    .vi  (dv_v),
    .ri  (dv_r),
    .num (dnum),
    .den (u4_dy),
    .ti  (dti),
    .vo  (dr_v),
    .ro  (dr_r),
    .q   (dquo),
    .ovf (dov),
    .inex(dix),
    .to  (dto),
    .busy(dv_busy)
  );

  // x at a distance q from the upper end of the edge.
  function automatic logic signed [VW:0] along(input dt_t t, input logic [VW:0] q);
    return t.neg ? (VW + 1)'(t.x0) - $signed(q) : (VW + 1)'(t.x0) + $signed(q);
  endfunction
  // one insertion per clock; results of the divider go first
  logic q_v, q_cont;
  id_t q_id;  // edge to insert
  assign dr_r = 1'b1;
  wire set_dir = u2_v && !u2_long && !dr_v;
  assign u_ce = !u2_v || (u2_long ? mu_ce : !dr_v);

  // 1: x range; 2: pixel columns; 3: tiles
  logic q1_v, q2_v, q1_cont, q2_cont;
  id_t q1_id, q2_id;
  row_t q2_lo, q2_hi;
  logic signed [VW:0] q1_xa, q1_xb;
  tl_t q_t0, q_t1;  // first and last tile
  logic q_out;  // right of the shape's last tile
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {q1_v, q2_v, q_v} <= '0;
    else {q1_v, q2_v, q_v} <= {dr_v || set_dir, q1_v, q2_v};

  wire row_t xt0 = row_t'($signed({1'b0, t0, 6'd0})), xt1 = row_t'($signed({1'b0, t1, 6'd63}));

  always_ff @(posedge clk) begin
    if (dr_v) begin
      q1_id   <= dto.id;
      q1_cont <= dto.cont;
      q1_xa   <= dto.ca ? along(dto, dquo[0]) : (VW + 1)'(dto.x0);
      q1_xb   <= dto.cb ? along(dto, dquo[1]) : (VW + 1)'(dto.x1);
    end else begin
      q1_id   <= u2_t.id;
      q1_cont <= u2_t.cont;
      q1_xa   <= (VW + 1)'(u2_t.x0);
      q1_xb   <= (VW + 1)'(u2_t.x1);
    end
    q2_id   <= q1_id;
    q2_cont <= q1_cont;
    q2_lo   <= row_t'((q1_xa < q1_xb ? q1_xa : q1_xb) >>> VF) - row_t'(2);
    q2_hi   <= row_t'((q1_xa > q1_xb ? q1_xa : q1_xb) >>> VF) + row_t'(3);
    q_id    <= q2_id;
    q_cont  <= q2_cont;
    q_t0    <= q2_lo < xt0 ? t0 : tl_t'(q2_lo >>> 6);
    q_t1    <= q2_hi < xt0 ? t0 : q2_hi > xt1 ? t1 : tl_t'(q2_hi >>> 6);
    q_out   <= q2_lo > xt1;
  end

  // ---- sweep: rows and sample groups of the edge in eq (or, in fallback, s_e) -------------------
  // 0: next edge of a small shape, or its end
  // 1: rows of the edge; 2: rows inside the band and the shape, counted by row
  typedef struct packed {
    wk_t  w;
    logic sm, fin;  // edge of a small shape; no edge, but the end of the tile
    tc_t  c;
  } pj_t;

  pj_t p0, p1, p2;
  tc_t gc;  // tile of the edges from the lists
  logic p1_v, p2_v, p1_r, p2_r, j_done;  // valid, taken by the next stage; p2 is done
  row_t p1_a, p1_b;
  logic [XW-1:0] row, jb, y_lo, y_hi;  // next row, last row; rows of band and shape
  logic j_none, sw_cont;  // no row at all; also in the next band
  wire [XW-1:0] by = {1'b0, b, 3'd0};
  wire row_t r_lo = row_t'($signed({1'b0, p1.c.y_lo})), r_hi = row_t'($signed({1'b0, p1.c.y_hi}));
  wire sweep = st == T_SWEEP || st == T_FB;
  // one row of an edge, or the end of a tile (k_v: valid)
  logic k_r, k_tile, k_first;  // ready, end of a tile, first tile of the band
  edge_t k_e;
  logic [XW-1:0] k_y, k_x;
  logic [5:0] k_c0, k_c1;  // pixel columns of the shape
  logic k_new;  // first tile of the shape
  wire jn_r = !k_v || k_r;
  wire tc_t kc = p2_v ? p2.c : gc;
  // all edges of the tile are out
  wire tile_fin = !ed_v && !p1_v && !p2_v &&
      (fb ? st == T_FB && !s_v && r_left == 0 : st == T_SWEEP && !l_v && !c_v && !hd_v);
  assign j_done = p2_v && (j_none || (jn_r && (row == jb || p2.fin)));
  assign p2_r = !p2_v || j_done;
  assign p1_r = !p1_v || p2_r;
  assign ed_go = sweep ? p1_r : st == T_DUMP ? x_r : u_ce;
  assign sq_go = sq_v && (!p0_v || p1_r);
  assign sq_r = sq_go && sq_i == sq.n;
  assign gc = '{
          tx: tx,
          b: b,
          c0: tx == t0 ? xs[5:0] : 6'd0,
          c1: tx == t1 ? c1 : 6'd63,
          y_lo: y_lo,
          y_hi: y_hi,
          first: tx == t0,
          nw: fresh
      };

  vg_cut #(
    .W($bits(sq_t))
  ) u_sq (
    .clk,
    .rst_n,
    .vi(st == T_BAND && tiny),
    .ri(sq_vi),
    .d ({q_n, t0, b, xs[5:0], c1, y_lo, y_hi, 2'b11}),
    .vo(sq_v),
    .ro(sq_r),
    .q (sq)
  );

  assign tiny_go    = st == T_BAND && tiny && sq_vi;
  assign shape_done = tiny_go || st == T_DONE;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      q_wp  <= '0;
      q_cp  <= '0;
      q_rp  <= '0;
      q_n   <= '0;
      q_bad <= 1'b0;
      sq_i  <= '0;
      p0_v  <= 1'b0;
    end else begin
      if (fill_we) begin
        if (q_full) q_bad <= 1'b1;
        else if (!q_bad) begin
          q_wp <= q_wp + 1'b1;
          q_n  <= q_n + 1'b1;
        end
      end
      if (shape_done) begin  // the queue keeps the edges of a small shape only
        if (tiny_go) q_cp <= q_wp;
        else q_wp <= q_cp;
        q_n   <= '0;
        q_bad <= 1'b0;
      end
      if (!p0_v || p1_r) p0_v <= sq_v;
      if (sq_go) begin
        sq_i <= sq_r ? '0 : sq_i + 1'b1;
        if (!sq_r) q_rp <= q_rp + 1'b1;
      end
    end

  always_ff @(posedge clk) begin
    if (fill_we) qm[q_wp] <= n_e;
    if (sq_go) p0 <= '{w: '{id: '0, t1: '0, e: qm[q_rp]}, sm: 1'b1, fin: sq_r, c: sq.c};
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      p1_v <= 1'b0;
      p2_v <= 1'b0;
      k_v  <= 1'b0;
    end else begin
      if (p1_r) p1_v <= p0_v || (sweep && ed_v);
      if (p2_r) p2_v <= p1_v;
      if (jn_r) k_v <= (p2_v && !j_none) || tile_fin;
    end

  always_ff @(posedge clk) begin
    y_lo <= by > ys ? by : ys;
    y_hi <= (by | XW'(7)) < ye ? by | XW'(7) : ye - 1'b1;
    if (p1_r) begin
      p1   <= p0_v ? p0 : '{w: ed, sm: 1'b0, fin: 1'b0, c: gc};
      p1_a <= row_a(p0_v ? p0.w.e.y0 : ed.e.y0, cfg.smp_r);
      p1_b <= row_b(p0_v ? p0.w.e.y1 : ed.e.y1, cfg.smp_r);
    end
    if (p2_r) begin
      p2      <= p1;
      row     <= p1.fin ? {1'b0, p1.c.b, 3'd0} : p1_a < r_lo ? p1.c.y_lo : XW'(p1_a);
      jb      <= p1_b > r_hi ? p1.c.y_hi : XW'(p1_b);
      j_none  <= !p1.fin && (p1.c.y_lo > p1.c.y_hi || p1_a > r_hi || p1_b < r_lo || p1_b < p1_a);
      sw_cont <= p1_b >= row_t'($signed({1'b0, b + 1'b1, 3'd0})) && b != bmax && b != w1;
    end else if (jn_r) row <= row + 1'b1;
    if (jn_r) begin
      k_tile  <= !p2_v || p2.fin;
      k_e     <= p2.w.e;
      k_y     <= p2_v ? row : by;
      k_x     <= {1'b0, kc.tx, 6'd0};
      k_first <= kc.first;
      k_c0    <= kc.c0;
      k_c1    <= kc.c1;
      k_new   <= kc.nw;
    end
  end

  // the sample groups it crosses
  localparam int SY = VF + 2;

  // Saturate to SY bits: larger distances compare the same.
  function automatic logic signed [SY-1:0] satv(input logic signed [VW:0] v);
    return v > $signed((VW + 1)'((1 << (SY - 1)) - 1)) ? {1'b0, {(SY - 1) {1'b1}}} :
        v < -$signed((VW + 1)'(1 << (SY - 1))) ? {1'b1, {(SY - 1) {1'b0}}} : SY'(v);
  endfunction

  // 1: ends of the edge relative to the row; 2: groups
  logic k1_r, k2_r, k1_tile, k2_tile, k1_first, k2_first;
  edge_t k1_e, k2_e;
  logic [XW-1:0] k1_y, k2_y, k1_x, k2_x;
  logic [5:0] k1_c0, k2_c0, k1_c1, k2_c1;
  logic k1_new, k2_new;
  logic signed [SY-1:0] ka, kb;
  logic [NGM-1:0] gh, gl;  // groups crossed, still to send
  logic [2:0] gi;  // group of this clock

  always_comb begin
    gh = '0;
    gi = '0;
    for (int s = 0; s < NSMP; s++) begin
      if (6'(s) < cfg.smp_n && smp_y(
              cfg.pat, cfg.ns != 6'd1, s
          ) >= ka && smp_y(
              cfg.pat, cfg.ns != 6'd1, s
          ) < kb)
        gh[s/LANES] = 1'b1;
    end
    for (int k = NGM - 1; k >= 0; k--) begin
      if (gl[k]) gi = 3'(k);
    end
  end

  wire k_last = (gl & (gl - 1'b1)) == 0;  // last group of the row
  assign j_v     = k2_v && (k2_tile || gl != 0);
  assign k2_r    = !k2_v || (k2_tile ? j_r : gl == 0 || (j_r && k_last));
  assign k1_r    = !k1_v || k2_r;
  assign k_r     = k1_r;
  assign j_tile  = k2_tile;
  assign j_e     = k2_e;
  assign j_y     = k2_y;
  assign j_g     = k2_tile ? 3'd0 : gi;
  assign j_x     = k2_x;
  assign j_first = k2_first;
  assign j_c0    = k2_c0;
  assign j_c1    = k2_c1;
  assign j_new   = k2_new;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {k1_v, k2_v} <= '0;
    else begin
      if (k1_r) k1_v <= k_v;
      if (k2_r) k2_v <= k1_v;
    end

  always_ff @(posedge clk) begin
    if (k1_r) begin
      k1_tile  <= k_tile;
      k1_first <= k_first;
      k1_e     <= k_e;
      k1_y     <= k_y;
      k1_x     <= k_x;
      k1_c0    <= k_c0;
      k1_c1    <= k_c1;
      k1_new   <= k_new;
      ka       <= satv((VW + 1)'(k_e.y0) - $signed((VW + 1)'({k_y, {VF{1'b0}}})));
      kb       <= satv((VW + 1)'(k_e.y1) - $signed((VW + 1)'({k_y, {VF{1'b0}}})));
    end
    if (k2_r) begin
      k2_tile  <= k1_tile;
      k2_first <= k1_first;
      k2_e     <= k1_e;
      k2_y     <= k1_y;
      k2_x     <= k1_x;
      k2_c0    <= k1_c0;
      k2_c1    <= k1_c1;
      k2_new   <= k1_new;
      gl       <= gh;
    end else if (j_v && j_r) gl <= gl & (gl - 1'b1);
  end

  wire tile_end = tile_fin && jn_r;
  assign fb_tile_end = fb && tile_end;

  // list updates: at most one per clock
  // band list is empty, all edges are inserted
  wire setup_done = st == T_SETUP && !l_v && !c_v && !hd_v && !ed_v && !u1_v && !u2_v && !mu_b &&
      !dv_busy && !q1_v && !q2_v && !q_v;
  wire sw_push = st == T_SWEEP && j_done && !p2.sm;  // edge is done with this tile
  // Next list of the edge: a tile list (push_t) or the next band's list (push_b).
  wire push_t = (st == T_SETUP && q_v && !q_out) || (sw_push && !one && p2.w.t1 != tx);
  wire push_b = (st == T_SETUP && q_v && q_out && q_cont && b != w1) ||
      (sw_push && (one || p2.w.t1 == tx) && sw_cont);
  wire tl_t pt = st == T_SETUP ? q_t0 : tx + 1'b1;  // tile list to insert into
  wire id_t pid = st == T_SETUP ? q_id : p2.w.id;  // edge to insert
  wire bd_t bnx = b + 1'b1;
  wire bd_t ikey = ins_mem ? m2_key : n_ba;  // band list for a new edge

  wire bd_t bin = e_we ? ikey : bnx;  // band list to insert into: one at most per clock

  // The edge has seen its last tile: its entry is free.
  wire push_f = run && ((st == T_SETUP && q_v) || sw_push) && !push_t && !push_b;

  // insert at the front: the new link points to the old head
  always_comb begin
    l_we = e_we || push_t || push_b || push_f;
    l_wa = e_we ? eid : pid;
    if (!e_we && push_t) l_wd = '{v: tval[pt], p: thead[pt], t1: st == T_SETUP ? q_t1 : p2.w.t1};
    else if (!e_we && push_f) l_wd = '{v: fl_v, p: fl, t1: '0};
    else l_wd = '{v: bval[bin], p: bhead[bin], t1: '0};
  end

  always_ff @(posedge clk) begin
    if (e_we || push_b) bhead[bin] <= e_we ? eid : pid;
    if (push_t) thead[pt] <= pid;
  end

  // what is left of the free list after a round
  always_ff @(posedge clk)
    if (st == T_CHECK) fl_v <= 1'b0;
    else if (push_f) fl_v <= 1'b1;
    else if (load && !hd_v) fl_v <= l_v;

  always_ff @(posedge clk)
    if (push_f) fl <= pid;
    else if (load && !hd_v) fl <= l_id;

  // next list to write to memory
  wire      dump_go = st == T_DUMP && dp_v && !dp_end && !hd_v && !l_v;
  wire      dump_end = dp_end && !hd_v && !l_v && !c_v && !ed_v;
  wire      band_go = (band_ok && !fb) || dump_go;
  // load the list of the next tile
  wire      tile_go = setup_done || (st == T_SWEEP && tile_end && tx != t1);
  wire tl_t tn = setup_done ? t0 : tx + 1'b1;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      bval <= '0;
      tval <= '0;
    end else if (shape_done || st == T_ABORT || (st == T_NEXT && win_go)) begin
      bval <= '0;
      tval <= '0;
    end else begin
      if (band_go) bval[b] <= 1'b0;
      if (e_we || push_b) bval[bin] <= 1'b1;
      if (tile_go) tval[tn] <= 1'b0;
      if (push_t) tval[pt] <= 1'b1;
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) hd_v <= 1'b0;
    else if (band_go) hd_v <= bval[b];
    else if (tile_go) hd_v <= tval[tn];  // nothing is pushed in this clock
    else if (rd_go) hd_v <= fl_v;
    else if (rd && !l_v) hd_v <= 1'b0;

  always_ff @(posedge clk)
    if (band_go) hd <= bhead[b];
    else if (tile_go) hd <= thead[tn];
    else if (rd_go) hd <= fl;

  always_ff @(posedge clk) one <= t0 == t1;

  wire      [ BAW:0] nb = {1'b0, bmax} - {1'b0, w0} + 1'b1;  // bands left
  wire      [XW-1:0] x_last = xe - 1'b1;  // last column of the shape
  wire bd_t          b_last = bd_t'((ye - 1'b1) >> 3);  // .. band

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      st      <= T_FILL;
      ecnt    <= '0;
      full    <= 1'b0;
      n_cnt   <= '0;
      n_max   <= 1'b0;
      ovf     <= 1'b0;
      err     <= 1'b0;
      spilled <= 1'b0;
      fb      <= 1'b0;
      bx0     <= '0;
      bx1     <= '0;
      by0     <= '0;
      by1     <= '0;
      bmin    <= '0;
      bmax    <= '0;
      b       <= '0;
      w0      <= '0;
      w1      <= '0;
      wsz     <= '0;
      t0      <= '0;
      t1      <= '0;
      tx      <= '0;
      c1      <= '0;
      end_q   <= 1'b0;
      last_q  <= 1'b0;
      fresh   <= 1'b0;
      tiny    <= 1'b0;
      dp_v    <= 1'b0;
      dp_end  <= 1'b0;
      run     <= 1'b0;
      win_go  <= 1'b0;
      done    <= 1'b0;
      bb_v    <= 1'b0;
      n_edges <= '0;
      n_add   <= '0;
    end else begin
      done <= 1'b0;
      bb_v <= 1'b0;
      if (start) begin
        err     <= 1'b0;
        ovf     <= 1'b0;
        n_edges <= '0;
      end else n_edges <= n_edges + 32'(n_add);  // read long after done
      n_add <= '0;
      if (n_v && n_r) begin
        if (ins_ok) begin
          if (n_max) begin
            ovf <= 1'b1;
            err <= 1'b1;
          end else begin
            n_cnt <= n_cnt + 1'b1;
            n_max <= n_cnt == 19'(MAX_EDGES - 1);
            if (n_cnt == 0) begin
              bx0 <= n_x0;
              bx1 <= n_x1;
              by0 <= n_e.y0;
              by1 <= n_e.y1;
            end else begin
              bx0 <= mn(bx0, n_x0);
              bx1 <= mx(bx1, n_x1);
              by0 <= mn(by0, n_e.y0);
              by1 <= mx(by1, n_e.y1);
            end
          end
          if (keep) begin
            if (n_kept == 0 || n_ba < bmin) bmin <= n_ba;
            if (n_kept == 0 || n_bb > bmax) bmax <= n_bb;
          end
        end
        if (n_end) begin
          end_q  <= 1'b1;
          last_q <= n_last;
        end
      end
      if (e_we && !(load && l_v)) begin
        ecnt <= ecnt + 1'b1;
        if (&ecnt) full <= 1'b1;
      end
      if (tile_end) fresh <= 1'b0;
      unique case (st)
        T_FILL: begin
          dp_v   <= 1'b0;
          dp_end <= 1'b0;
          if (n_v && !n_r) begin
            if (m_ok) begin  // full: the edges wait until the memory is free
              st      <= T_DUMP;
              spilled <= 1'b1;
            end
          end else if (n_v && n_end) st <= spilled ? T_DUMP : T_CHECK;
        end
        T_DUMP: begin  // move the store to memory, band by band
          dp_v <= 1'b1;
          if (!dp_v) b <= bmin;
          else if (dump_go) begin
            b      <= b + 1'b1;
            dp_end <= b == bmax;
          end
          if (dump_end) begin
            st   <= end_q ? T_FLUSH : T_FILL;
            ecnt <= '0;
            full <= 1'b0;
          end
        end
        T_FLUSH: if (xcnt[1:0] == 0 && !pk_v && w_idle) st <= T_CHECK;
        T_CHECK:
        if (check_go) begin
          fresh  <= 1'b1;
          w0     <= bmin;
          w1     <= bmax;
          b      <= bmin;
          st     <= T_NEXT;
          win_go <= 1'b0;
          wsz    <= {1'b0, bmax} - {1'b0, bmin} + 1'b1;
          fb     <= 1'b0;
        end
        T_NEXT: begin  // first use: xs..ye are valid here
          if (!win_go) begin
            t0       <= tl_t'(xs >> 6);
            {t1, c1} <= (TAW + 6)'(x_last);
            if (bmax > b_last) bmax <= b_last;
            tiny <= !spilled && !q_bad && xs[XW-1:6] == x_last[XW-1:6] &&
                b == (bmax > b_last ? b_last : bmax);
            if (empty || n_kept == 0) begin
              st   <= T_DONE;
              bb_v <= !empty;
            end else if (!spilled) st <= T_BAND;
            else if (xm >> EAW < 19'(RN)) begin
              run <= 1'b1;
              st  <= T_NEED;
            end else win_go <= 1'b1;
          end else begin  // load the edges of bands w0..w1 from memory
            w1   <= wsz >= nb ? bmax : w0 + bd_t'(wsz) - 1'b1;
            b    <= w0;
            ecnt <= '0;
            full <= 1'b0;
            fb   <= 1'b0;
            st   <= T_WIN;
            if (w0 > bmax) st <= T_DONE;
          end
        end
        T_NEED: if (nd_c == 2'd2) st <= nd_any ? T_LOAD : T_BAND;
        T_LOAD, T_WIN:
        if (m2_v && m2_hit && no_room) st <= T_ABORT;
        else if (r_left == 0 && r_idle && !m1_v && !m2_v) st <= run ? T_NEED : T_BAND;
        // does not fit: windows, a smaller window, or no window at all
        T_ABORT:
        if (r_idle) begin
          if (run) begin
            run    <= 1'b0;
            win_go <= 1'b1;
            w0     <= b;
            wsz    <= (BAW + 1)'(1);
            st     <= T_NEXT;
          end else if (w1 == w0) begin
            fb <= 1'b1;
            b  <= w0;
            st <= T_BAND;
          end else begin
            wsz <= {1'b0, (w1 - w0) >> 1} + 1'b1;
            st  <= T_NEXT;
          end
        end
        T_BAND:
        if (tiny_go) begin
          tiny <= 1'b0;
          bb_v <= 1'b1;
        end else if (band_ok) begin
          tx <= t0;
          st <= fb ? T_FB : t0 == t1 ? T_SWEEP : T_SETUP;
        end
        T_SETUP: if (setup_done) st <= T_SWEEP;
        T_SWEEP:
        if (tile_end) begin
          if (tx != t1) tx <= tx + 1'b1;
          else if (b == bmax) begin
            st   <= T_DONE;
            bb_v <= 1'b1;
          end else if (b == w1) begin  // next window; a larger one if this was half empty
            w0 <= b + 1'b1;
            st <= T_NEXT;
            if (!full && !ecnt[EAW-1]) wsz <= wsz[BAW] ? wsz : wsz << 1;
          end else begin
            b  <= b + 1'b1;
            st <= run ? T_NEED : T_BAND;
          end
        end
        T_FB:
        if (tile_end) begin
          if (tx != t1) tx <= tx + 1'b1;
          else if (b == bmax) begin
            st   <= T_DONE;
            bb_v <= 1'b1;
          end else begin
            w0 <= b + 1'b1;
            st <= T_NEXT;
          end
        end
        T_DONE: ;  // see below
        default: st <= T_FILL;
      endcase
      if (shape_done) begin
        if (!ovf) n_add <= n_cnt;
        n_cnt   <= '0;
        n_max   <= 1'b0;
        ecnt    <= '0;
        full    <= 1'b0;
        spilled <= 1'b0;
        run     <= 1'b0;
        end_q   <= 1'b0;
        fb      <= 1'b0;
        win_go  <= 1'b0;
        done    <= last_q;
        st      <= T_FILL;
      end
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) n_kept <= '0;
    else if (shape_done) n_kept <= '0;
    else if (n_v && n_r && keep) n_kept <= n_kept + 1'b1;

  // From the start of the draw until its last shape is known to fit in the store, or is drawn.
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) m_need <= 1'b0;
    else if (start) m_need <= 1'b1;
    else if (last_q && ((st == T_CHECK && !spilled) || shape_done)) m_need <= 1'b0;

  assign busy = st != T_FILL || sq_v || p0_v || p1_v || p2_v || k_v || k1_v || k2_v || n0_v ||
      n1_v || n_v || n_cnt != 0;
  wire unused = &{1'b0, dov, dix};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_st, st <= T_DONE, "illegal state")
  // one end of the draw for every start
  logic ck_open;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) ck_open <= 1'b0;
    else if (start) ck_open <= 1'b1;
    else if (done) ck_open <= 1'b0;
  `VG_CHK(a_start, start |-> !busy && !ck_open, "a draw starts before the end of the last one")
  `VG_CHK(a_done, done |-> ck_open, "a draw ends twice")
  `VG_CHK(a_stable, ck_open && busy |-> $stable({cfg.smp_n, cfg.smp_r, cfg.pat, cfg.ns, cfg.sink,
                                                 cfg.ebuf_addr}), "a register changes")
  // edges from the front end
  `VG_HOLD(a_in, i_v, i_r, ({i_x0, i_y0, i_x1, i_y1, i_line, i_end, i_last}))
  `VG_CHK(a_norm, n_v && n_line |-> n_e.y0 < n_e.y1, "an edge is not normalised")
  `VG_CHK(a_bands, n_v && n_line && n_in |-> n_ba <= n_bb && n_bb <= bd_t'((ar.y1 - 1'b1) >> 3),
          "bands of an edge")
  `VG_CHK(a_count, n_cnt <= 19'(MAX_EDGES) && n_kept <= n_cnt && n_max == (n_cnt == 19'(MAX_EDGES)),
          "counter of edges")
  // edge store and lists
  `VG_CHK(a_room, e_we && !(load && l_v) |-> !full, "an edge is stored without a place")
  `VG_CHK(a_kept, n_v && n_r && keep |-> e_we, "an edge is lost")
  `VG_CHK(a_used, full |-> ecnt == 0, "number of edges in the store")
  `VG_CHK(a_one, $onehot0({e_we, push_t, push_b, push_f}), "two changes of the lists at once")
  `VG_CHK(a_push_t, push_t |-> pt >= t0 && pt <= t1, "an edge outside of the shape's tiles")
  `VG_CHK(a_push_q, st == T_SETUP && q_v && !q_out |-> q_t0 <= q_t1, "tiles of an edge")
  `VG_CHK(a_push_b, push_b |-> bin <= w1 && bin <= bmax && bin > b, "band list of an edge")
  `VG_CHK(a_load, load && l_v && e_we |-> m2_v, "a free entry is used without an edge")
  // edges in the lists: every one leaves the list it was put in
  logic [31:0] ck_l;
  wire         ck_rd = walk && l_go && !load;  // an edge leaves its list
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) ck_l <= '0;
    else if (shape_done || st == T_ABORT || (st == T_NEXT && win_go)) ck_l <= '0;
    else ck_l <= ck_l + 32'(e_we || push_t || push_b) - 32'(ck_rd);
  `VG_CHK(a_list, ck_rd |-> ck_l != 0, "an edge is read twice")
  `VG_CHK(a_list_z, st == T_DONE && $past(st) == T_SWEEP |-> ck_l == 0, "an edge is not drawn")
  `VG_CHK(a_dump_z, st == T_DUMP && dump_end |-> ck_l == 0 && bval == 0,
          "an edge does not reach the memory")
  `VG_CHK(a_tiles_z, st == T_SWEEP && tile_end && tx == t1 |-> tval == 0, "a tile is left out")
  // where the drawing is
  `VG_CHK(a_window,
          st inside {T_WIN, T_LOAD, T_SETUP, T_SWEEP, T_FB} |-> w0 <= b && b <= w1 && b <= bmax,
          "band outside of the window")
  `VG_CHK(a_tile, st inside {T_SETUP, T_SWEEP, T_FB} |-> t0 <= tx && tx <= t1, "tile column")
  `VG_CHK(a_size, st == T_NEXT && win_go |-> wsz != 0, "a window without bands")
  `VG_CHK(a_bbox, bb_v |-> xs < xe && ys < ye && xe <= XW'(MAX_DIM) && ye <= XW'(MAX_DIM),
          "bounds of the shape")
  // queue of small shapes
  `VG_CHK(a_q_n, !q_bad |-> QW'(q_wp - q_cp) == q_n, "edges in the queue")
  `VG_CHK(a_q_rd, sq_go && !sq_r |-> q_rp != q_cp, "an edge is read that is not there")
  `VG_CHK(a_q_i, sq_v |-> sq_i <= sq.n && sq.n != 0, "edge of a small shape")
  // columns inside a band
  `VG_CHK(a_num,
          dv_v |-> u4_dy != 0 && !(u4_t.ca && u4_p[0][2*VW+4]) && !(u4_t.cb && u4_p[1][2*VW+4]),
          "operands of the divider")
  `VG_CHK(a_quo, dr_v |-> (!dto.ca || (!dov[0] && along(dto, dquo[0]) >= (VW + 1)'(mn(
                 dto.x0, dto.x1)) && along(dto, dquo[0]) <= (VW + 1)'(mx(dto.x0, dto.x1
                 )))) && (!dto.cb || (!dov[1] && along(dto, dquo[1]) >= (VW + 1)'(mn(dto.x0, dto.x1
                 )) && along(dto, dquo[1]) <= (VW + 1)'(mx(dto.x0, dto.x1)))),
          "a point that is not on the edge")
  // rows, jobs for the rasteriser
  `VG_CHK(a_row, p2_v && !p2.fin && !j_none |-> row >= p2.c.y_lo && row <= jb && jb <= p2.c.y_hi,
          "a row outside of the band")
  `VG_HOLD(a_job, j_v, j_r, ({j_tile, j_e, j_y, j_g, j_x, j_first, j_c0, j_c1, j_new}))
  `VG_CHK(a_j_edge, j_v && !j_tile |-> j_e.y0 < j_e.y1 && int'(j_g) < NGM, "an illegal job")
  `VG_CHK(a_j_row, j_v && !j_tile |-> ar.some && j_y >= ar.y0 && j_y < ar.y1,
          "a job outside of the area")
  `VG_CHK(
      a_j_tile,
      j_v |-> j_c0 <= j_c1 && j_x[5:0] == 0 && j_x + XW'(j_c0) >= ar.x0 && j_x + XW'(j_c1) < ar.x1,
      "a tile outside of the area")
  // edge buffer in memory
  `VG_CHK(a_own, wq_v || rq_v |-> m_ok && m_need, "the buffer belongs to the other tiler")
  `VG_CHK(a_keep, m_ok && m_need |=> m_ok || !m_need, "the buffer is taken away")
  `VG_HOLD(a_wq, wq_v, wq_r, ({wq_a, wq_d, wq_s}))
  `VG_CHK(a_rq, rq_v && !rq_r && !r_kill |=> rq_v && $stable(rq_a), "a request changes")
  `VG_CHK(a_credit, r_cr <= 5'(RL), "more free lines than there are")
  `VG_CHK(a_answer, lf_v |-> r_cr != 5'(RL), "a line that nobody has asked for")
  `VG_CHK(a_reader, r_go || rd_go |-> r_nl == 0 && r_left == 0 && r_cr == 5'(RL),
          "the reader is still busy")
  `VG_CHK(a_flush, st == T_CHECK && spilled |-> xn == n_kept && w_idle, "an edge is not in memory")
  `VG_CHK(a_round, $past(st) == T_LOAD && st == T_NEED |-> qd == 0 && !ci_v, "a run is not read")
  `VG_CHK(a_runs, run |-> xm >> EAW < 19'(RN), "too many runs")
  `VG_CHK(a_idle, !busy |-> !wq_v && !rq_v && r_cr == 5'(RL) && ck_l == 0, "not idle yet")
`endif
endmodule
