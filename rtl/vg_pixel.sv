//==================================================================================================
// File    : vg_pixel.sv
// Project : OpenVG 1.1 accelerator
// Contains: vg_dispatch, vg_mask, vg_shade, vg_split
// Purpose : From coverage to destination operations
// Used by : vg_core
// C model : pixel(), shade() in sw/cmodel/vg_core.c
//
//   vg_dispatch  chunk -> pieces (constant colour) or single pixels
//   vg_mask      mask layer
//   vg_shade     paint, image, colour transform, conversion to the destination space
//   vg_split     piece -> operations on memory lines
//
// Constant-colour spans skip the pixel stages: 64 pixels enter vg_split per clock.
//==================================================================================================

// Chunks from the rasteriser wait in a FIFO; each is cut into pieces or pixels.
module vg_dispatch
  import vg_pkg::*;
(
  // clock and reset
  input logic clk,
  input logic rst_n,
  // state of the draw
  input draw_t       cfg,
  input logic        sink,   // target is the coverage buffer
  input logic        fast,   // constant colour: pieces, no pixels
  input logic        ready,  // draw set-up complete
  input col_t        src,    // constant source colour
  input chan_t [2:0] srca,   // its alpha per channel
  // chunks
  input  logic       c_v,
  output logic       c_r,
  input  chunk_t     c,
  input  logic [7:0] c_sh,  // shape number
  // pieces: constant colour, or coverage-buffer update
  output logic   p_v,
  input  logic   p_r,
  output piece_t p,
  // single pixels: everything else
  output logic x_v,
  input  logic x_r,
  output pix_t x,
  output logic busy  // a chunk is waiting
);
  logic       f_v, f_r;  // FIFO output
  chunk_t     f;         // chunk being cut
  logic [7:0] f_sh;      // its shape
  logic [4:0] cnt;

  vg_fifo #(.W($bits(chunk_t) + 8), .D(16)) u_f (
    .clk,
    .rst_n,
    .clr (1'b0),
    .vi  (c_v),
    .ri  (c_r),
    .d   ({c_sh, c}),
    .vo  (f_v),
    .ro  (f_r),
    .q   ({f_sh, f}),
    .cnt
  );

  logic        part;                       // some of its pixels are done
  logic [63:0] left;                       // the others
  wire [63:0]  px = part ? left : f.px;    // pixels to do
  wire         one = sink || cfg.ns == 1;  // one item per pixel
  logic [5:0]  fi, base;                   // first pixel; first pixel of the piece
  logic [63:0] sel, grp;                   // size of the piece; its pixels, from bit 0

  // Pixels of this clock: 64 / items per pixel, or one for the pixel stages.
  always_comb begin
    fi = '0;
    for (int i = 63; i >= 0; i--)
      if (px[i]) fi = 6'(i);
    // one pixel
    if (!fast) begin
      base = fi;
      sel = 64'd1;
    end else if (one) begin
      base = '0;
      sel = '1;
    end else if (cfg.ns == 4) begin
      // 16 pixels x 4 samples
      base = {fi[5:4], 4'd0};
      sel = 64'hFFFF;
    end else begin
      // 2 pixels x 32 samples
      base = {fi[5:1], 1'b0};
      sel = 64'd3;
    end
    grp = (px >> base) & sel;
  end

  wire [63:0] rest = px & ~(sel << base);
  wire        o_r = fast ? p_r : x_r;
  wire        v = f_v && ready;
  assign f_r = ready && o_r && rest == 0;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) part <= 1'b0;
    else if (v && o_r) part <= rest != 0;
  always_ff @(posedge clk)
    if (v && o_r) left <= rest;
  assign p_v = v && fast;
  assign x_v = v && !fast;
  assign x = '{sh: f_sh, x: f.x + XW'(base), y: f.y, cov: f.cov, smp: f.smp};

  always_comb begin
    p.sh = f_sh;
    p.y = f.y;
    p.cov = f.cov;
    p.s = sink ? (4*(CF+1))'(f.smp) : src;
    p.a = srca;
    p.it = one ? (XW+5)'(f.x) : cfg.ns == 4 ? {3'd0, f.x + XW'(base), 2'd0} :
        {f.x + XW'(base), 5'd0};
    p.m = grp;
    if (!one && cfg.ns == 4)
      for (int i = 0; i < 16; i++) p.m[4*i +: 4] = grp[i] ? f.smp[3:0] : 4'd0;
    if (!one && cfg.ns != 4) p.m = {grp[1] ? f.smp : 32'd0, grp[0] ? f.smp : 32'd0};
  end

  assign busy = f_v;
  wire unused = &{1'b0, cnt};
endmodule

// Mask layer: scales the coverage (or, with several samples per pixel, removes samples).
// Without a mask layer pixels pass straight through.
module vg_mask
  import vg_pkg::*;
#(
  parameter  int CSW   = 3,                    // cache: log2 of the sets
  parameter  int CWAYS = 2,                    // ways
  parameter  int CLINE = 64,                   // bytes per line
  localparam int COW   = $clog2(CLINE) + 3,    // bits of a bit offset in a line
  localparam int CAW   = 35 - COW,             // bits of a line address
  localparam int CRAW  = CSW + $clog2(CWAYS),  // address bits of the line SRAM
  localparam int CDW   = CLINE * 8             // bits per line
) (
  // clock and reset
  input logic clk,
  input logic rst_n,
  // control
  input logic  go,   // start of a draw: forget cached lines
  input draw_t cfg,  // state of the draw
  // pixels in
  input  logic i_v,
  output logic i_r,
  input  pix_t i,
  // memory: mask lines
  output logic           rq_v,
  input  logic           rq_r,
  output logic [CAW-1:0] rq_a,
  input  logic           rs_v,
  output logic           rs_r,
  input  logic [CDW-1:0] rs_d,
  // pixels out, fully masked ones removed
  output logic o_v,
  input  logic o_r,
  output pix_t o,
  output logic busy,  // pixels inside
  // SRAM: cache tags (write enable per way) and lines
  output logic [CWAYS-1:0]          ct_we,
  output logic [CSW-1:0]            ct_wa,
  output logic [CAW-1:0]            ct_wd,
  output logic                      ct_re,
  output logic [CSW-1:0]            ct_ra,
  input  logic [CWAYS-1:0][CAW-1:0] ct_rd,
  output logic                      cd_we,
  output logic [CRAW-1:0]           cd_wa,
  output logic [CDW-1:0]            cd_wd,
  output logic                      cd_re,
  output logic [CRAW-1:0]           cd_ra,
  input  logic [CDW-1:0]            cd_rd
);
  logic          a_ce, a_v, a_b, c_ri;  // address stages: enable, output valid, busy; cache ready
  logic [2:0]    av;
  pix_t          a1, a2;  // pixel in the address stages
  logic [31:0]   row1;    // byte address of the row
  logic [XW+4:0] bx1;     // bit offset in the row
  logic [34:0]   ba;      // bit address of the mask sample

  vg_vpipe #(2) u_a (
    .clk,
    .rst_n,
    .ce   (a_ce),
    .vi   (i_v && cfg.mask_en),
    .vo   (a_v),
    .busy (a_b),
    .v    (av)
  );

  assign a_ce = !a_v || c_ri;

  always_ff @(posedge clk)
    if (a_ce) begin
      a1 <= i;
      row1 <= cfg.mask_addr + 32'(i.y) * cfg.mask_stride;
      bx1 <= cfg.ns == 1 ? (XW+5)'(i.x) << cfg.mask_l2 : cfg.ns == 4 ? {3'd0, i.x, 2'd0} :
          {i.x, 5'd0};
      a2 <= a1;
      ba <= {row1, 3'd0} + 35'(bx1);
    end

  logic        c_v, m_ce, fin, c_b;
  logic [0:0]  lvo;
  logic [31:0] q;   // mask samples from bit 0
  pix_t        ct;  // pixel that belongs to them
  logic [3:0]  nh, nm;

  vg_cache #(
    .LANES (1),
    .BW    (0),
    .SW    (CSW),
    .WAYS  (CWAYS),
    .LINE  (CLINE),
    .DEPTH (128),
    .T     ($bits(pix_t))
  ) u_c (
    .clk,
    .rst_n,
    .inval  (go),
    .enable (1'b1),
    .vi     (a_v),
    .ri     (c_ri),
    .lv     (1'b1),
    .la     (ba[34:COW]),
    .lb     (1'b0),
    .ls     (ba[COW +: CSW] ^ a2.y[CSW-1:0]),
    .lo     (ba[COW-1:0]),
    .ti     (a2),
    .rq_v,
    .rq_r,
    .rq_a,
    .rs_v,
    .rs_r,
    .rs_d,
    .vo     (c_v),
    .ro     (m_ce),
    .lvo,
    .q,
    .fin,
    .to     (ct),
    .busy   (c_b),
    .n_hit  (nh),
    .n_miss (nm),
    .t_we   (ct_we),
    .t_wa   (ct_wa),
    .t_wd   (ct_wd),
    .t_re   (ct_re),
    .t_ra   (ct_ra),
    .t_rd   (ct_rd),
    .d_we   (cd_we),
    .d_wa   (cd_wa),
    .d_wd   (cd_wd),
    .d_re   (cd_re),
    .d_ra   (cd_ra),
    .d_rd   (cd_rd)
  );

  // cov = (cov * v + max / 2) / max; division by 255, 15 or 1 with a reciprocal
  logic [3:0]  mv;          // valid bits
  pix_t        m1, m2, m3;  // pixel in the stages
  logic [31:0] v1, t2;
  logic        z2;  // mask is 0
  logic [WF:0] c3;  // scaled coverage
  logic        k3;  // drop the pixel
  // mask value of the pixel, or one bit per sample
  wire [31:0] vm = cfg.ns == 32 ? q : cfg.ns == 4 ? q & 32'hF : cfg.mask_l2 == 0 ? q & 32'h1 :
      cfg.mask_l2 == 2 ? q & 32'hF : q & 32'hFF;
  wire [63:0] rcp = 64'(t2) * (cfg.mask_l2 == 2 ? 64'h8888_8889 : 64'h8080_8081);
  wire [WF:0] qd = cfg.mask_l2 == 0 ? (WF+1)'(t2) : cfg.mask_l2 == 2 ? (WF+1)'(rcp >> 35) :
      (WF+1)'(rcp >> 39);
  assign m_ce = !mv[3] || (o_r || k3);
  assign mv[0] = c_v;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) mv[3:1] <= '0;
    else if (m_ce) mv[3:1] <= mv[2:0];

  always_ff @(posedge clk)
    if (m_ce) begin
      m1 <= ct;
      v1 <= vm;
      m2 <= m1;
      m2.smp <= m1.smp & v1;
      z2 <= v1 == 0;
      t2 <= 32'(m1.cov) * 32'(v1[7:0]) +
          (cfg.mask_l2 == 0 ? 32'd0 : cfg.mask_l2 == 2 ? 32'd7 : 32'd127);
      m3 <= m2;
      c3 <= qd;
      k3 <= cfg.ns == 1 ? z2 || qd == 0 : m2.smp == 0;
    end

  always_comb begin
    if (cfg.mask_en) begin
      o_v = mv[3] && !k3;
      o = m3;
      if (cfg.ns == 1) o.cov = c3;
      i_r = a_ce;
    end else begin
      o_v = i_v;
      o = i;
      i_r = o_r;
    end
  end

  assign busy = a_b || c_b || |mv[3:1];
  wire unused = &{1'b0, av, lvo, fin, nh, nm};
endmodule

// shade() of the C core.  Also used during set-up for single conversions (su_*) and to compute the
// constant source colour of a solid fill (cs_v).
// A pixel is sent to the units that its colour needs: gradient and ramp, texture unit (up to
// twice), and a FIFO for the pixel itself.  The results are joined and pass a
// pipeline of fixed length.
module vg_shade
  import vg_pkg::*;
#(
  parameter  int CSW   = 4,                    // texture cache: log2 of the sets per bank
  parameter  int CWAYS = 4,                    // ways
  parameter  int CLINE = 64,                   // bytes per line
  localparam int CAW   = 32 - $clog2(CLINE),   // bits of a line address
  localparam int CRAW  = CSW + $clog2(CWAYS),  // address bits of a line SRAM
  localparam int CDW   = CLINE * 8             // bits per line
) (
  // clock, reset, control
  input logic  clk,
  input logic  rst_n,
  input logic  go,        // start of a draw
  input logic  cache_en,  // texture cache on
  input draw_t cfg,       // state of the draw
  // gradient, see vg_grad
  input logic signed [5:0][MF+28:0] gm,
  input logic signed [31:0]         g_rho,
  input logic signed [RF+1:0]       g_fx,
  input logic signed [RF+1:0]       g_fy,
  input logic signed [RF+10:0]      g_d,
  // gradient stops, see vg_ramp
  input  logic        rw_we,
  input  logic [8:0]  rw_n,
  input  logic [2:0]  rw_k,
  input  logic [32:0] rw_d,
  input  logic        ramp_go,
  output logic        ramp_busy,
  // texture units, see vg_tex
  input tex_t [1:0]                      tcfg,
  input level_t [1:0][MAX_MIP-1:0]       tlvl,
  input logic signed [1:0][8:0][MF+28:0] tm,
  input col_t [1:0]                      tfill,  // tile fill colours, converted
  input col_t                            solid,  // solid paint, premultiplied sRGB
  input logic signed [3:0][23:0]         xf_s,   // colour transform: scale
  input logic signed [3:0][CF+1:0]       xf_b,   // .. bias
  // conversions during set-up: su_d in su_from -> su_q in su_to
  input  logic su,  // set-up uses the converter
  input  logic su_v,
  input  col_t su_d,
  input  cs_t  su_from,
  input  cs_t  su_to,
  output col_t su_q,
  output logic su_vo,
  input  logic cs_v,  // send one pixel for the constant colour
  // pixels
  input  logic i_v,
  output logic i_r,
  input  pix_t i,
  // memory: texture lines
  output logic           rq_v,
  input  logic           rq_r,
  output logic [CAW-1:0] rq_a,
  input  logic           rs_v,
  output logic           rs_r,
  input  logic [CDW-1:0] rs_d,
  // shaded pixels
  output logic        o_v,
  input  logic        o_r,
  output pix_t        o,      // the pixel
  output col_t        o_s,    // premultiplied source colour in the surface encoding
  output chan_t [2:0] o_a,    // source alpha per channel
  output logic        busy,   // pixels inside
  output logic [3:0]  n_hit,  // texture cache, this clock
  output logic [3:0]  n_miss,
  // SRAM: texture cache tags (write enable per way) and lines
  output logic [4-1:0][CWAYS-1:0]          ct_we,
  output logic [4-1:0][CSW-1:0]            ct_wa,
  output logic [4-1:0][CAW-1:0]            ct_wd,
  output logic [4-1:0]                     ct_re,
  output logic [4-1:0][CSW-1:0]            ct_ra,
  input  logic [4-1:0][CWAYS-1:0][CAW-1:0] ct_rd,
  output logic [4-1:0]                     cd_we,
  output logic [4-1:0][CRAW-1:0]           cd_wa,
  output logic [CDW-1:0]                   cd_wd,
  output logic [4-1:0]                     cd_re,
  output logic [4-1:0][CRAW-1:0]           cd_ra,
  input  logic [4-1:0][CDW-1:0]            cd_rd,
  // SRAM: gradient stops as written, stop intervals (see vg_ramp)
  output logic                   stp_we,
  output logic [11:0]            stp_wa,
  output logic [32:0]            stp_wd,
  output logic                   stp_re,
  output logic [11:0]            stp_ra,
  input  logic [32:0]            stp_rd,
  output logic                   rmp_we,
  output logic [8:0]             rmp_wa,
  output logic [RAMP_W-1:0]      rmp_wd,
  output logic                   rmp_re,
  output logic [1:0][8:0]        rmp_ra,
  input  logic [1:0][RAMP_W-1:0] rmp_rd
);

  // What this draw needs: gradient (use_g), pattern (use_t).
  wire multiply = cfg.image_en && cfg.image_mode == IM_MULTIPLY,
      stencil = cfg.image_en && cfg.image_mode == IM_STENCIL;
  wire need_p = !(cfg.image_en && cfg.image_mode == IM_NORMAL);
  wire use_g = need_p && (cfg.paint == PT_LINEAR || cfg.paint == PT_RADIAL),
      use_t = need_p && cfg.paint == PT_PATTERN;

  // ---- fork: every pixel goes to the units that contribute to it --------------------------------
  logic half;  // pattern request sent, image request next
  // ready of the units; texture request, its unit; all can take it
  logic mf_r, gr_r, tx_r, tx_v, tx_u, send;
  wire  two = use_t && cfg.image_en;  // two texture requests per pixel
  wire  any_t = use_t || cfg.image_en;
  assign send = i_v && mf_r && (!use_g || gr_r) && (!any_t || tx_r);  // all of them can take it
  wire last = !two || half;                                           // last request of the pixel
  assign i_r = mf_r && (!use_g || gr_r) && (!any_t || tx_r) && last;
  assign tx_v = send && any_t;
  assign tx_u = use_t && !half;  // the pattern goes first
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) half <= 1'b0;
    else if (send) half <= two && !half;

  // ---- paint and image --------------------------------------------------------------------------
  logic                  g_v, g_r, gb, rb, r_v, r_r;
  logic signed [GF+31:0] g;    // position in the gradient
  logic signed [GF+33:0] rho;  // filter width
  col_t                  r_q;  // ramp colour

  vg_grad u_g (
    .clk,
    .rst_n,
    .radial (cfg.paint == PT_RADIAL),
    .gm,
    .rho_l  (g_rho),
    .fx     (g_fx),
    .fy     (g_fy),
    .gd     (g_d),
    .vi     (send && last && use_g),
    .ri     (gr_r),
    .x      (i.x),
    .y      (i.y),
    .vo     (g_v),
    .ro     (g_r),
    .g,
    .rho,
    .busy   (gb)
  );

  vg_ramp u_r (
    .clk,
    .rst_n,
    .rw_we,
    .rw_n,
    .rw_k,
    .rw_d,
    .set_go   (ramp_go),
    .set_busy (ramp_busy),
    .n_stops  (cfg.ramp_n),
    .pre      (cfg.ramp_pre),
    .spread   (cfg.spread),
    .vi       (g_v),
    .ri       (g_r),
    .g,
    .rho,
    .vo       (r_v),
    .ro       (r_r),
    .q        (r_q),
    .busy     (rb),
    .stp_we,
    .stp_wa,
    .stp_wd,
    .stp_re,
    .stp_ra,
    .stp_rd,
    .rmp_we,
    .rmp_wa,
    .rmp_wd,
    .rmp_re,
    .rmp_ra,
    .rmp_rd
  );

  logic t_v, t_r, t_u, tb;  // texture unit: output valid, ready, unit, busy
  col_t t_q;                // texel colour

  vg_tex #(.CSW(CSW), .CWAYS(CWAYS), .CLINE(CLINE)) u_t (
    .clk,
    .rst_n,
    .go,
    .en    ({use_t, cfg.image_en}),
    .cfg   (tcfg),
    .lvl   (tlvl),
    .m     (tm),
    .fillc (tfill),
    .cache_en,
    .vi    (tx_v),
    .ri    (tx_r),
    .un    (tx_u),
    .x     (i.x),
    .y     (i.y),
    .rq_v,
    .rq_r,
    .rq_a,
    .rs_v,
    .rs_r,
    .rs_d,
    .vo    (t_v),
    .ro    (t_r),
    .uno   (t_u),
    .q     (t_q),
    .busy  (tb),
    .n_hit,
    .n_miss,
    .ct_we,
    .ct_wa,
    .ct_wd,
    .ct_re,
    .ct_ra,
    .ct_rd,
    .cd_we,
    .cd_wa,
    .cd_wd,
    .cd_re,
    .cd_ra,
    .cd_rd
  );

  logic       pf_r, pf_v, if_r, if_v, mf_v, j_go;
  col_t       pf_q, if_q;
  pix_t       mf_q;
  logic [7:0] pc;
  logic [3:0] ic;
  logic [8:0] mc;

  // paint colours
  vg_fifo #(.W($bits(col_t)), .D(128)) u_pf (
    .clk,
    .rst_n,
    .clr (1'b0),
    .vi  (use_g ? r_v : t_v && t_u),
    .ri  (pf_r),
    .d   (use_g ? r_q : t_q),
    .vo  (pf_v),
    .ro  (j_go && (use_g || use_t)),
    .q   (pf_q),
    .cnt (pc)
  );

  // image colours
  vg_fifo #(.W($bits(col_t)), .D(8)) u_if (
    .clk,
    .rst_n,
    .clr (1'b0),
    .vi  (t_v && !t_u),
    .ri  (if_r),
    .d   (t_q),
    .vo  (if_v),
    .ro  (j_go && cfg.image_en),
    .q   (if_q),
    .cnt (ic)
  );

  assign r_r = pf_r;
  assign t_r = t_u ? pf_r : if_r;

  // the pixels themselves
  vg_fifo #(.W($bits(pix_t)), .D(256)) u_mf (
    .clk,
    .rst_n,
    .clr (1'b0),
    .vi  (send && last),
    .ri  (mf_r),
    .d   (i),
    .vo  (mf_v),
    .ro  (j_go),
    .q   (mf_q),
    .cnt (mc)
  );

  // ---- join, then a fixed-latency pipeline ------------------------------------------------------
  localparam int LC = conv_lat(1'b0, 1'b0, 1'b0), LD = conv_lat(1'b1, 1'b1, 1'b1);
  localparam int LT = 1 + LC + 2 + XFORM_LAT + LD + 2;  // length of the pipeline
  logic        ce, p_b;
  logic [LT:0] v;
  // paint, image and pixel are there
  wire jv = mf_v && (!(use_g || use_t) || pf_v) && (!cfg.image_en || if_v);
  assign j_go = jv && ce;
  vg_vpipe #(LT) u_v (.clk, .rst_n, .ce, .vi(jv || cs_v), .vo(o_v), .busy(p_b), .v);
  assign ce = !o_v || o_r;
  vg_dly #(.W($bits(pix_t)), .N(LT)) u_md (.clk, .rst_n, .ce, .d(mf_q), .q(o));

  cs_t pcs, ics, ics2, c0, c1, dst;  // colour spaces, constant during a draw

  // pcs: paint, ics: image, ics2: image as multiplied, c0: product, c1: after the transform,
  // dst: surface
  always_comb begin
    pcs = cfg.paint == PT_PATTERN ? tcfg[1].fmt.cs : '{lum: 1'b0, pre: 1'b1, srgb: 1'b1};
    pcs.pre = 1'b1;
    ics = tcfg[0].fmt.cs;
    ics.pre = 1'b1;
    // luminance image on a colour paint
    ics2 = ics;
    if (multiply && !pcs.lum) ics2.lum = 1'b0;
    c0 = cfg.image_en && !stencil ? ics2 : pcs;
    c1 = c0;
    if (cfg.xform_en) c1.lum = 1'b0;
    dst = cfg.sfmt.cs;
    dst.pre = 1'b1;
  end

  // 0: select
  col_t p0, i0, i1, p1, l1;  // paint and image after selection, after conversion; stencil factors

  always_ff @(posedge clk)
    if (ce) begin
      p0 <= use_g || use_t ? pf_q : solid;
      i0 <= if_q;
    end

  vg_convert #(.HAS_INV(0), .HAS_LUM(0), .HAS_FWD(0)) u_ci (
    .clk,
    .rst_n,
    .ce,
    .from (ics),
    .to   (ics2),
    .d    (i0),
    .q    (i1)
  );

  vg_dly #(.W($bits(col_t)), .N(LC)) u_pd (.clk, .rst_n, .ce, .d(p0), .q(p1));
  // stencil factors; a colour image on a luminance surface counts with its luminance
  chan_t y2;  // luminance of the image
  col_t  i2, l2;
  vg_luma u_l (.clk, .ce, .d(i0), .q(y2));
  vg_dly #(.W($bits(col_t)), .N(LUM_LAT)) u_id (.clk, .rst_n, .ce, .d(i0), .q(i2));
  wire chan_t ym = y2 < i2.a ? y2 : i2.a;
  assign l2 = dst.lum && !ics.lum ? '{r: ym, g: ym, b: ym, a: i2.a} : i2;
  localparam int LS = LC - LUM_LAT + 2 + XFORM_LAT + LD;
  vg_dly #(.W($bits(col_t)), .N(LS)) u_ld (.clk, .rst_n, .ce, .d(l2), .q(l1));
  // image x paint
  function automatic logic [2*CF+1:0] mul(input chan_t a, input chan_t b);
    return (2*CF+2)'(a) * (2*CF+2)'(b) + (2*CF+2)'(ONE >> 1);
  endfunction
  logic [3:0][2*CF+1:0] mp;
  // product; after the colour transform (s3) and the conversion (s4)
  col_t s1, s2, s3, s4;

  // multiply mode: image x paint; else the image, or the paint
  always_ff @(posedge clk)
    if (ce) begin
      mp <= {mul(i1.r, p1.r), mul(i1.g, p1.g), mul(i1.b, p1.b), mul(i1.a, p1.a)};
      s1 <= cfg.image_en && !stencil ? i1 : p1;
      s2 <= multiply ? {chan_t'(mp[3] >> CF), chan_t'(mp[2] >> CF), chan_t'(mp[1] >> CF),
          chan_t'(mp[0] >> CF)} : s1;
    end

  vg_color_xform u_x (.clk, .ce, .en(cfg.xform_en), .scale(xf_s), .bias(xf_b), .d(s2), .q(s3));

  vg_convert u_cv (
    .clk,
    .rst_n,
    .ce   (ce || su),
    .from (su ? su_from : c1),
    .to   (su ? su_to : dst),
    .d    (su ? su_d : s3),
    .q    (s4)
  );

  logic [LD:0] suv;
  logic        sub;
  vg_vpipe #(LD) u_su (.clk, .rst_n, .ce(1'b1), .vi(su_v), .vo(su_vo), .busy(sub), .v(suv));
  assign su_q = s4;
  // stencil: per-channel alpha
  logic [6:0][2*CF+1:0] st;  // colour x stencil 6..3, alpha x stencil 2..0
  col_t                 s5;

  always_ff @(posedge clk)
    if (ce) begin
      st <= {mul(s4.r, l1.r), mul(s4.g, l1.g), mul(s4.b, l1.b), mul(s4.a, l1.a), mul(s4.a, l1.r),
          mul(s4.a, l1.g), mul(s4.a, l1.b)};
      s5 <= s4;
      o_s <= stencil ? {chan_t'(st[6] >> CF), chan_t'(st[5] >> CF), chan_t'(st[4] >> CF),
          chan_t'(st[3] >> CF)} : s5;
      for (int k = 0; k < 3; k++) o_a[k] <= stencil ? chan_t'(st[k] >> CF) : s5.a;
    end

  assign busy = gb || rb || tb || mf_v || p_b || half;
  wire unused = &{1'b0, pc, ic, mc, v, suv, sub, pf_r};
endmodule

// Memory lines touched by a piece, one operation per clock.
module vg_split
  import vg_pkg::*;
(
  // clock and reset
  input logic clk,
  input logic rst_n,
  // state of the draw
  input draw_t cfg,
  input logic  sink,  // target is the coverage buffer
  // pieces
  input  logic   p_v,
  output logic   p_r,
  input  piece_t p,
  // operations
  output logic o_v,
  input  logic o_r,
  output op_t  o,
  output logic busy  // a piece is inside
);
  wire [2:0] l2 = sink ? 3'd5 : cfg.sfmt.l2bpp;  // log2 of the bits per item
  // log2 of the items per operation
  wire [2:0]    gl = l2 == 3'd5 ? 3'd4 : l2 == 3'd4 ? 3'd5 : 3'd6;
  logic         v1, v2, r1, r2;  // stages: valid, ready
  piece_t       p1, p2;          // piece in the stages
  logic [31:0]  row1;            // byte address of the row
  logic [34:0]  ia2;             // address in items, start of the first window
  logic [127:0] m2;              // items to write, from ia2
  logic [7:0]   w2;              // windows left
  logic         nf1, nf2;        // result does not depend on the destination
  // the result is the same whatever the destination holds
  wire solid1 = p.cov == WONE || cfg.ns != 1;     // no mixing by coverage
  wire opaque = p.s.a == ONE && p.a == {3{ONE}};  // all alphas are 1.0
  wire nf = !sink && l2 >= 3'd3 && solid1 &&
      (cfg.blend == BL_SRC || (cfg.blend == BL_SRC_OVER && opaque));
  assign p_r = !v1 || r1;
  assign r1 = !v2 || r2;
  // address of the first item, in items
  wire [34:0]  ia = ({row1, 3'd0} + (35'(p1.it) << l2)) >> l2;
  wire [5:0]   io = ia[5:0] & 6'((7'd1 << gl) - 7'd1);  // .. inside its window
  wire [127:0] ms = 128'(p1.m) << io;                   // items, from the start of the window

  // Windows with something to write; a window has 2^g items.
  function automatic logic [7:0] wins(input logic [127:0] m, input logic [2:0] g);
    logic [7:0] w;
    w = '0;
    for (int i = 0; i < 8; i++)
      w[i] = g == 3'd4 ? m[16*i +: 16] != 0 : g == 3'd5 ? i < 4 && m[32*(i & 3) +: 32] != 0 :
          i < 2 && m[64*(i & 1) +: 64] != 0;
    return w;
  endfunction

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      v1 <= 1'b0;
      v2 <= 1'b0;
    end else begin
      if (p_r) v1 <= p_v;
      if (r1) v2 <= v1;
    end

  always_ff @(posedge clk) begin
    if (p_r) begin
      p1 <= p;
      nf1 <= nf;
      row1 <= (sink ? cfg.cov_addr : cfg.surf_addr) +
          32'(p.y) * (sink ? 32'({cfg.w, 2'b00}) : cfg.surf_stride);
    end
    if (r1) begin
      p2 <= p1;
      nf2 <= nf1;
      ia2 <= ia - 35'(io);
      m2 <= ms;
      w2 <= wins(ms, gl);
    end else if (o_r && w2 != 0) w2 <= w2 & (w2 - 1'b1);
  end

  logic [2:0] k;  // window of this clock

  always_comb begin
    k = '0;
    for (int i = 7; i >= 0; i--)
      if (w2[i]) k = 3'(i);
  end

  wire [34:0] iw = ia2 + (35'(k) << gl);  // its first item
  assign r2 = w2 == 0 || (o_r && (w2 & (w2 - 1'b1)) == 0);
  assign o_v = v2 && w2 != 0;

  // op_t: line address, group inside the line, items
  always_comb begin
    o.la = LAW'(iw >> (4'd9 - 4'(l2)));
    o.grp = l2 == 3'd2 ? {2'd0, iw[6]} : l2 < 3'd2 ? iw[8:6] : 3'd0;
    o.nf = nf2;
    o.sh = p2.sh;
    o.cov = p2.cov;
    o.s = p2.s;
    o.a = p2.a;
    o.m = 64'(m2 >> (7'(k) << gl)) & (gl == 3'd4 ? 64'hFFFF : gl == 3'd5 ? 64'hFFFF_FFFF : '1);
  end

  assign busy = v1 || v2;
endmodule
