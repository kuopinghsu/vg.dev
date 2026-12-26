//==================================================================================================
// File    : vg_pixel.sv
// Project : Tessara-VG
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
`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_dispatch
  import vg_pkg::*, vg_rom_pkg::*;
(
  // clock and reset
  input  logic         clk,
  input  logic         rst_n,
  // state of the draw
  input  draw_t        cfg,
  input  logic         sink,   // target is the coverage buffer
  input  logic         fast,   // constant colour: pieces, no pixels
  input  logic         ready,  // draw set-up complete
  input  col_t         src,    // constant source colour
  input  chan_t  [2:0] srca,   // its alpha per channel
  // chunks
  input  logic         c_v,
  output logic         c_r,
  input  chunk_t       c,
  // pieces: constant colour, or coverage-buffer update
  output logic         p_v,
  input  logic         p_r,
  output piece_t       p,
  // single pixels: everything else
  output logic         x_v,
  input  logic         x_r,
  output pix_t         x,
  output logic         busy    // a chunk is waiting
);
  logic q_v, q_r;  // FIFO output
  chunk_t q;
  logic f_v, f_r;  // chunk being cut
  chunk_t       f;
  logic   [4:0] cnt;

  vg_fifo #(
    .W($bits(chunk_t)),
    .D(16)
  ) u_f (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (c_v),
    .ri (c_r),
    .d  (c),
    .vo (q_v),
    .ro (q_r),
    .q  (q),
    .cnt
  );

  // keeps the search for the last pixel away from the FIFO
  vg_cut #(
    .W($bits(chunk_t))
  ) u_q (
    .clk,
    .rst_n,
    .vi(q_v),
    .ri(q_r),
    .d (q),
    .vo(f_v),
    .ro(f_r),
    .q (f)
  );

  logic        part;  // some of its pixels are done
  logic [63:0] left;  // the others
  wire  [63:0] px = part ? left : f.px;  // pixels to do
  wire         one = sink || cfg.ns == 1;  // one item per pixel
  logic [5:0] fi, base;  // first pixel; first pixel of the piece
  logic [63:0] sel, grp;  // size of the piece; its pixels, from bit 0

  // Pixels of this clock: 64 / items per pixel, or one for the pixel stages.
  always_comb begin
    fi = '0;
    for (int i = 63; i >= 0; i--) begin
      if (px[i]) fi = 6'(i);
    end
    // one pixel
    if (!fast) begin
      base = fi;
      sel  = 64'd1;
    end else if (one) begin
      base = '0;
      sel  = '1;
    end else if (cfg.ns == 4) begin
      // 16 pixels x 4 samples
      base = {fi[5:4], 4'd0};
      sel  = 64'hFFFF;
    end else begin
      // 2 pixels x 32 samples
      base = {fi[5:1], 1'b0};
      sel  = 64'd3;
    end
    grp = (px >> base) & sel;
  end

  wire  [63:0] rest = px & ~(sel << base);
  pix_t        x0;  // single pixel in front of its cut
  logic        x0_r;  // .. taken
  wire         o_r = fast ? p_r : x0_r;
  wire         v = f_v && ready;
  assign f_r = ready && o_r && rest == 0;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) part <= 1'b0;
    else if (v && o_r) part <= rest != 0;
  always_ff @(posedge clk) if (v && o_r) left <= rest;
  assign p_v = v && fast;
  // The search for the pixel and the adder fill a clock; the mask stage starts in the next one.
  assign x0  = '{sh: f.sh, x: f.x + XW'(base), y: f.y, cov: f.cov, smp: f.smp};
  vg_cut #(
    .W($bits(pix_t))
  ) u_x (
    .clk,
    .rst_n,
    .vi(v && !fast),
    .ri(x0_r),
    .d (x0),
    .vo(x_v),
    .ro(x_r),
    .q (x)
  );

  always_comb begin
    p.sh = f.sh;
    p.y = f.y;
    p.cov = f.cov;
    p.s = sink ? (4 * (CF + 1))'(f.smp) : src;
    p.a = srca;
    p.it = one ? (XW+5)'(f.x) : cfg.ns == 4 ? {3'd0, f.x + XW'(base), 2'd0} :
        {f.x + XW'(base), 5'd0};
    p.m = grp;
    if (!one && cfg.ns == 4) for (int i = 0; i < 16; i++) p.m[4*i+:4] = grp[i] ? f.smp[3:0] : 4'd0;
    if (!one && cfg.ns != 4) p.m = {grp[1] ? f.smp : 32'd0, grp[0] ? f.smp : 32'd0};
  end

  assign busy = q_v || f_v || x_v;
  wire unused = &{1'b0, cnt};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_HOLD(a_in, c_v, c_r, c)
  // a piece waits until it is taken; only the stop after a bus error withdraws it
  `VG_CHK(a_piece, $past(p_v && !p_r) && ready |-> p_v && $stable(p), "a piece is lost")
  `VG_HOLD(a_pixel, x_v, x_r, x)
  `VG_CHK(a_stable, f_v && ready |=> $stable({fast, sink, cfg.ns}), "the state of the draw changes")
  `VG_CHK(a_chunk, c_v |-> c.px != 0 && c.smp != 0 && c.cov <= WONE, "an empty chunk")
  `VG_CHK(a_left, part |-> f_v && left != 0 && (left & ~f.px) == 0, "pixels left of a chunk")
  `VG_CHK(a_items, p_v |-> p.m != 0, "an empty piece")
  `VG_CHK(a_inside, x_v |-> x.x < cfg.w && x.y < cfg.h, "a pixel outside of the surface")
  `VG_BALANCE(a_pixels, ck_px, c_v && c_r ? $countones(c.px) : 0, (p_v && p_r ? $countones(grp)
              : 0) + 32'(x_v && x_r), !busy)
`endif
endmodule

// Mask layer: scales the coverage (or, with several samples per pixel, removes samples).
// Without a mask layer pixels pass straight through.
module vg_mask
  import vg_pkg::*, vg_rom_pkg::*;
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
  input  logic                       clk,
  input  logic                       rst_n,
  // control
  input  logic                       go,     // start of a draw: forget cached lines
  input  draw_t                      cfg,    // state of the draw
  // pixels in
  input  logic                       i_v,
  output logic                       i_r,
  input  pix_t                       i,
  // memory: mask lines
  output logic                       rq_v,
  input  logic                       rq_r,
  output logic  [  CAW-1:0]          rq_a,
  input  logic                       rs_v,
  output logic                       rs_r,
  input  logic  [  CDW-1:0]          rs_d,
  // pixels out, fully masked ones removed
  output logic                       o_v,
  input  logic                       o_r,
  output pix_t                       o,
  output logic                       busy,   // pixels inside
  // SRAM: cache tags (write enable per way) and lines
  output logic  [CWAYS-1:0]          ct_we,
  output logic  [  CSW-1:0]          ct_wa,
  output logic  [  CAW-1:0]          ct_wd,
  output logic                       ct_re,
  output logic  [  CSW-1:0]          ct_ra,
  input  logic  [CWAYS-1:0][CAW-1:0] ct_rd,
  output logic                       cd_we,
  output logic  [ CRAW-1:0]          cd_wa,
  output logic  [  CDW-1:0]          cd_wd,
  output logic                       cd_re,
  output logic  [ CRAW-1:0]          cd_ra,
  input  logic  [  CDW-1:0]          cd_rd
);
  logic a_ce, a_v, a_b, c_ri;  // address stages: enable, output valid, busy; cache ready
  logic [2:0] av;
  pix_t a1, a2;  // pixel in the address stages
  logic [  31:0] row1;  // byte address of the row
  logic [XW+4:0] bx1;  // bit offset in the row
  logic [  34:0] ba;  // bit address of the mask sample

  vg_vpipe #(2) u_a (
    .clk,
    .rst_n,
    .ce  (a_ce),
    .vi  (i_v && cfg.mask_en),
    .vo  (a_v),
    .busy(a_b),
    .v   (av)
  );

  assign a_ce = !a_v || c_ri;

  always_ff @(posedge clk)
    if (a_ce) begin
      a1 <= i;
      row1 <= cfg.mask_addr + 32'(tl_row(cfg.mask_tl, i.y)) * cfg.mask_stride;
      bx1 <= cfg.ns == 1 ? (XW+5)'(i.x) << cfg.mask_l2 : cfg.ns == 4 ? {3'd0, i.x, 2'd0} :
          {i.x, 5'd0};
      a2 <= a1;
      ba <= {row1, 3'd0} + tl_ofs(cfg.mask_tl, a1.y[2:0], 35'(bx1));
    end
  // line address for the set index
  wire [31:0] sa = tl_line(cfg.mask_tl, 32'(ba[34:COW]), 11 - COW);

  logic c_v, m_ce, fin, c_b;
  logic [ 0:0] lvo;
  logic [31:0] q;  // mask samples from bit 0
  pix_t        ct;  // pixel that belongs to them
  logic [3:0] nh, nm;

  vg_cache #(
    .LANES(1),
    .BW   (0),
    .SW   (CSW),
    .WAYS (CWAYS),
    .LINE (CLINE),
    .DEPTH(128),
    .T    ($bits(pix_t))
  ) u_c (
    .clk,
    .rst_n,
    .inval (go),
    .enable(1'b1),
    .vi    (a_v),
    .ri    (c_ri),
    .lv    (1'b1),
    .la    (ba[34:COW]),
    .lb    (1'b0),
    .ls    (sa[CSW-1:0] ^ a2.y[CSW-1:0]),
    .lo    (ba[COW-1:0]),
    .ti    (a2),
    .rq_v,
    .rq_r,
    .rq_a,
    .rs_v,
    .rs_r,
    .rs_d,
    .vo    (c_v),
    .ro    (m_ce),
    .lvo,
    .q,
    .fin,
    .to    (ct),
    .busy  (c_b),
    .n_hit (nh),
    .n_miss(nm),
    .t_we  (ct_we),
    .t_wa  (ct_wa),
    .t_wd  (ct_wd),
    .t_re  (ct_re),
    .t_ra  (ct_ra),
    .t_rd  (ct_rd),
    .d_we  (cd_we),
    .d_wa  (cd_wa),
    .d_wd  (cd_wd),
    .d_re  (cd_re),
    .d_ra  (cd_ra),
    .d_rd  (cd_rd)
  );

  // cov = (cov * v + max / 2) / max; division by 255, 15 or 1 with a reciprocal
  logic [3:0] mv;  // valid bits
  pix_t m1, m2, m3;  // pixel in the stages
  logic [31:0] v1, t2;
  logic        z2;  // mask is 0
  logic [WF:0] c3;  // scaled coverage
  logic        k3;  // drop the pixel
  logic [7:0] last, nsh, sh3;  // shape of the last pixel, as numbered before and here; of this one
  logic new3, held;  // first pixel of a shape; there was one, but it was dropped
  // mask value of the pixel, or one bit per sample
  wire [31:0] vm = cfg.ns == 32 ? q : cfg.ns == 4 ? q & 32'hF : cfg.mask_l2 == 0 ? q & 32'h1 :
      cfg.mask_l2 == 2 ? q & 32'hF : q & 32'hFF;
  wire [63:0] rcp = 64'(t2) * (cfg.mask_l2 == 2 ? 64'h8888_8889 : 64'h8080_8081);
  wire [WF:0] qd = cfg.mask_l2 == 0 ? (WF+1)'(t2) : cfg.mask_l2 == 2 ? (WF+1)'(rcp >> 35) :
      (WF+1)'(rcp >> 39);
  assign m_ce  = !mv[3] || (o_r || k3);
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
      new3 <= m2.sh != last;
      if (mv[2]) last <= m2.sh;
    end

  // A shape may lose all its pixels here, so the shapes are numbered again.  Each number then
  // stands for at least one operation in the blend unit.  That holds less than 256, so shapes that
  // are in it at the same time have different numbers.
  assign sh3 = nsh + 8'(new3 || held);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      nsh  <= '0;
      held <= 1'b0;
    end else if (m_ce && mv[3]) begin
      held <= (new3 || held) && k3;
      if (!k3) nsh <= sh3;
    end

  always_comb begin
    if (cfg.mask_en) begin
      o_v  = mv[3] && !k3;
      o    = m3;
      o.sh = sh3;
      if (cfg.ns == 1) o.cov = c3;
      i_r = a_ce;
    end else begin
      o_v = i_v;
      o   = i;
      i_r = o_r;
    end
  end

  assign busy = a_b || c_b || |mv[3:1];
  wire unused = &{1'b0, av, lvo, fin, nh, nm};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_HOLD(a_in, i_v, i_r, i)
  `VG_HOLD(a_out, o_v, o_r, o)
  `VG_CHK(a_stable, busy |-> $stable({cfg.mask_en, cfg.mask_l2, cfg.mask_addr, cfg.mask_stride,
                                      cfg.mask_tl, cfg.ns}), "a register changes")
  `VG_CHK(a_pixel, o_v |-> o.cov != 0 && o.cov <= WONE && (cfg.ns == 1 || o.smp != 0),
          "a pixel without coverage")
  // (cov * v + max / 2) / max, rounded down
  wire [31:0] ck_max = cfg.mask_l2 == 0 ? 32'd1 : cfg.mask_l2 == 2 ? 32'd15 : 32'd255;
  wire [63:0] ck_lo = 64'(qd) * 64'(ck_max);
  `VG_CHK(a_scale, mv[2] && cfg.ns == 1 |-> ck_lo <= 64'(t2) && 64'(t2) < ck_lo + 64'(ck_max),
          "coverage times mask")
  `VG_CHK(a_number, mv[3] && m_ce && !k3 && (new3 || held) |=> nsh == $past(nsh) + 8'd1,
          "number of a shape")
  `VG_BALANCE(a_pixels, ck_px, i_v && i_r && cfg.mask_en, mv[3] && m_ce, !busy)
`endif
endmodule

// shade() of the C core.  Also used during set-up for single conversions (su_*) and to compute the
// constant source colour of a solid fill (cs_v).
// A pixel is sent to the units that its colour needs: gradient and ramp, texture unit (up to
// twice), and a FIFO for the pixel itself.  The results are joined and pass a
// pipeline of fixed length.
module vg_shade
  import vg_pkg::*, vg_rom_pkg::*;
#(
  parameter  int CSW   = 4,                    // texture cache: log2 of the sets per bank
  parameter  int CWAYS = 4,                    // ways
  parameter  int CLINE = 64,                   // bytes per line
  localparam int CAW   = 32 - $clog2(CLINE),   // bits of a line address
  localparam int CRAW  = CSW + $clog2(CWAYS),  // address bits of a line SRAM
  localparam int CDW   = CLINE * 8             // bits per line
) (
  // clock, reset, control
  input  logic                                           clk,
  input  logic                                           rst_n,
  input  logic                                           go,         // start of a draw
  input  logic                                           cache_en,   // texture cache on
  input  draw_t                                          cfg,        // state of the draw
  // gradient, see vg_grad
  input  logic signed [       5:0][    MF+28:0]          gm,
  input  logic signed [      31:0]                       g_rho,
  input  logic signed [    RF+1:0]                       g_fx,
  input  logic signed [    RF+1:0]                       g_fy,
  input  logic signed [   RF+10:0]                       g_d,
  // gradient stops, see vg_ramp
  input  logic                                           rw_we,
  input  logic        [       8:0]                       rw_n,
  input  logic        [       2:0]                       rw_k,
  input  logic        [      32:0]                       rw_d,
  input  logic                                           ramp_go,
  output logic                                           ramp_busy,
  // texture units, see vg_tex
  input  tex_t        [       1:0]                       tcfg,
  input  level_t      [       1:0][MAX_MIP-1:0]          tlvl,
  input  logic signed [       1:0][        8:0][MF+28:0] tm,
  input  col_t        [       1:0]                       tfill,      // fill colours, converted
  input  col_t                                           solid,      // solid paint, premult. sRGB
  input  logic signed [       3:0][       23:0]          xf_s,       // colour transform: scale
  input  logic signed [       3:0][     CF+1:0]          xf_b,       // .. bias
  // conversions during set-up: su_d in su_from -> su_q in su_to
  input  logic                                           su,         // set-up uses the converter
  input  logic                                           su_v,
  input  col_t                                           su_d,
  input  cs_t                                            su_from,
  input  cs_t                                            su_to,
  output col_t                                           su_q,
  output logic                                           su_vo,
  input  logic                                           cs_v,       // send the constant colour
  // pixels
  input  logic                                           i_v,
  output logic                                           i_r,
  input  pix_t                                           i,
  // memory: texture lines
  output logic                                           rq_v,
  input  logic                                           rq_r,
  output logic        [   CAW-1:0]                       rq_a,
  input  logic                                           rs_v,
  output logic                                           rs_r,
  input  logic        [   CDW-1:0]                       rs_d,
  // shaded pixels
  output logic                                           o_v,
  input  logic                                           o_r,
  output pix_t                                           o,          // the pixel
  // premultiplied source colour in the surface encoding
  output col_t                                           o_s,
  output chan_t       [       2:0]                       o_a,        // source alpha per channel
  output logic        [      15:0]                       busy,       // pixels inside, per section
  output logic        [       3:0]                       n_hit,      // texture cache, this clock
  output logic        [       3:0]                       n_miss,
  // SRAM: texture cache tags (write enable per way) and lines
  output logic        [     4-1:0][  CWAYS-1:0]          ct_we,
  output logic        [     4-1:0][    CSW-1:0]          ct_wa,
  output logic        [     4-1:0][    CAW-1:0]          ct_wd,
  output logic        [     4-1:0]                       ct_re,
  output logic        [     4-1:0][    CSW-1:0]          ct_ra,
  input  logic        [     4-1:0][  CWAYS-1:0][CAW-1:0] ct_rd,
  output logic        [     4-1:0]                       cd_we,
  output logic        [     4-1:0][   CRAW-1:0]          cd_wa,
  output logic        [   CDW-1:0]                       cd_wd,
  output logic        [     4-1:0]                       cd_re,
  output logic        [     4-1:0][   CRAW-1:0]          cd_ra,
  input  logic        [     4-1:0][    CDW-1:0]          cd_rd,
  // SRAM: gradient stops as written, stop intervals (see vg_ramp)
  output logic                                           stp_we,
  output logic        [      11:0]                       stp_wa,
  output logic        [      32:0]                       stp_wd,
  output logic                                           stp_re,
  output logic        [      11:0]                       stp_ra,
  input  logic        [      32:0]                       stp_rd,
  output logic                                           rmp_we,
  output logic        [       8:0]                       rmp_wa,
  output logic        [RAMP_W-1:0]                       rmp_wd,
  output logic                                           rmp_re,
  output logic        [       1:0][        8:0]          rmp_ra,
  input  logic        [       1:0][ RAMP_W-1:0]          rmp_rd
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
  wire two = use_t && cfg.image_en;  // two texture requests per pixel
  wire any_t = use_t || cfg.image_en;
  assign send = i_v && mf_r && (!use_g || gr_r) && (!any_t || tx_r);  // all of them can take it
  wire last = !two || half;  // last request of the pixel
  assign i_r  = mf_r && (!use_g || gr_r) && (!any_t || tx_r) && last;
  assign tx_v = send && any_t;
  assign tx_u = use_t && !half;  // the pattern goes first
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) half <= 1'b0;
    else if (send) half <= two && !half;

  // ---- paint and image --------------------------------------------------------------------------
  // valid, ready; i_g: input, g_: output of vg_grad
  logic i_gv, i_gr, g_v, g_r, gb, gv, gr, rb, r_v, r_r;
  logic [XW-1:0] gix, giy;
  logic signed [GF+31:0] g, gg;  // position in the gradient; output of vg_grad
  logic signed [GF+33:0] rho, grho;  // filter width
  col_t r_q;  // ramp colour

  vg_cut #(
    .W(2 * XW)
  ) u_gi (
    .clk,
    .rst_n,
    .vi(send && last && use_g),
    .ri(gr_r),
    .d ({i.x, i.y}),
    .vo(i_gv),
    .ro(i_gr),
    .q ({gix, giy})
  );

  vg_grad u_g (
    .clk,
    .rst_n,
    .radial(cfg.paint == PT_RADIAL),
    .gm,
    .rho_l (g_rho),
    .fx    (g_fx),
    .fy    (g_fy),
    .gd    (g_d),
    .vi    (i_gv),
    .ri    (i_gr),
    .x     (gix),
    .y     (giy),
    .vo    (g_v),
    .ro    (g_r),
    .g     (gg),
    .rho   (grho),
    .busy  (gb)
  );

  vg_cut #(
    .W($bits(g) + $bits(rho))
  ) u_gc (
    .clk,
    .rst_n,
    .vi(g_v),
    .ri(g_r),
    .d ({gg, grho}),
    .vo(gv),
    .ro(gr),
    .q ({g, rho})
  );

  vg_ramp u_r (
    .clk,
    .rst_n,
    .rw_we,
    .rw_n,
    .rw_k,
    .rw_d,
    .set_go  (ramp_go),
    .set_busy(ramp_busy),
    .n_stops (cfg.ramp_n),
    .pre     (cfg.ramp_pre),
    .spread  (cfg.spread),
    .vi      (gv),
    .ri      (gr),
    .g,
    .rho,
    .vo      (r_v),
    .ro      (r_r),
    .q       (r_q),
    .busy    (rb),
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

  logic t_v, t_r, t_u;  // texture unit: output valid, ready, unit
  logic [7:0] tb;  // .. busy
  col_t       t_q;  // texel colour

  vg_tex #(
    .CSW  (CSW),
    .CWAYS(CWAYS),
    .CLINE(CLINE)
  ) u_t (
    .clk,
    .rst_n,
    .go,
    .en   ({use_t, cfg.image_en}),
    .cfg  (tcfg),
    .lvl  (tlvl),
    .m    (tm),
    .fillc(tfill),
    .cache_en,
    .vi   (tx_v),
    .ri   (tx_r),
    .un   (tx_u),
    .x    (i.x),
    .y    (i.y),
    .rq_v,
    .rq_r,
    .rq_a,
    .rs_v,
    .rs_r,
    .rs_d,
    .vo   (t_v),
    .ro   (t_r),
    .uno  (t_u),
    .q    (t_q),
    .busy (tb),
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

  logic pf_r, pf_v, if_r, if_v, mf_v, j_go;
  col_t pf_q, if_q;
  pix_t       mf_q;
  logic [7:0] pc;
  logic [3:0] ic;
  logic [8:0] mc;

  // paint colours
  vg_fifo #(
    .W($bits(col_t)),
    .D(128)
  ) u_pf (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (use_g ? r_v : t_v && t_u),
    .ri (pf_r),
    .d  (use_g ? r_q : t_q),
    .vo (pf_v),
    .ro (j_go && (use_g || use_t)),
    .q  (pf_q),
    .cnt(pc)
  );

  // image colours
  vg_fifo #(
    .W($bits(col_t)),
    .D(8)
  ) u_if (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (t_v && !t_u),
    .ri (if_r),
    .d  (t_q),
    .vo (if_v),
    .ro (j_go && cfg.image_en),
    .q  (if_q),
    .cnt(ic)
  );

  assign r_r = pf_r;
  assign t_r = t_u ? pf_r : if_r;

  // the pixels themselves
  vg_fifo #(
    .W($bits(pix_t)),
    .D(256)
  ) u_mf (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (send && last),
    .ri (mf_r),
    .d  (i),
    .vo (mf_v),
    .ro (j_go),
    .q  (mf_q),
    .cnt(mc)
  );

  // ---- join, then a fixed-latency pipeline ------------------------------------------------------
  localparam int LC = conv_lat(1'b0, 1'b0, 1'b0), LD = conv_lat(1'b1, 1'b1, 1'b1);
  localparam int LT = 1 + LC + 3 + XFORM_LAT + LD + 3;  // length of the pipeline
  logic ce, p_b;
  logic  [LT:0] v;
  // last stage of the pipeline: valid; pixel, colour, alpha per channel
  logic         e_v;
  pix_t         e_p;
  col_t         e_s;
  chan_t [ 2:0] e_a;
  // paint, image and pixel are there
  wire          jv = mf_v && (!(use_g || use_t) || pf_v) && (!cfg.image_en || if_v);
  assign j_go = jv && ce;
  vg_vpipe #(LT) u_v (
    .clk,
    .rst_n,
    .ce,
    .vi  (jv || cs_v),
    .vo  (e_v),
    .busy(p_b),
    .v
  );
  vg_dly #(
    .W($bits(pix_t)),
    .N(LT)
  ) u_md (
    .clk,
    .rst_n,
    .ce,
    .d(mf_q),
    .q(e_p)
  );
  // The enable drives every register of the pipeline, so no logic may come before it in its clock:
  // it is the ready of this cut, a register.  The pipeline stands still while the cut is full.
  vg_cut #(
    .W($bits(pix_t) + $bits(col_t) + 3 * $bits(chan_t))
  ) u_eo (
    .clk,
    .rst_n,
    .vi(e_v),
    .ri(ce),
    .d ({e_p, e_s, e_a}),
    .vo(o_v),
    .ro(o_r),
    .q ({o, o_s, o_a})
  );

  cs_t pcs, ics, ics2, c0, c1, dst;  // colour spaces, constant during a draw

  // pcs: paint, ics: image, ics2: image as multiplied, c0: product, c1: after the transform,
  // dst: surface
  always_comb begin
    pcs     = cfg.paint == PT_PATTERN ? tcfg[1].fmt.cs : '{lum: 1'b0, pre: 1'b1, srgb: 1'b1};
    pcs.pre = 1'b1;
    ics     = tcfg[0].fmt.cs;
    ics.pre = 1'b1;
    // luminance image on a colour paint
    ics2    = ics;
    if (multiply && !pcs.lum) ics2.lum = 1'b0;
    c0 = cfg.image_en && !stencil ? ics2 : pcs;
    c1 = c0;
    if (cfg.xform_en) c1.lum = 1'b0;
    dst     = cfg.sfmt.cs;
    dst.pre = 1'b1;
  end

  // 0: select
  col_t p0, i0, i1, p1, l1;  // paint and image after selection, after conversion; stencil factors

  always_ff @(posedge clk)
    if (ce) begin
      p0 <= use_g || use_t ? pf_q : solid;
      i0 <= if_q;
    end

  vg_convert #(
    .HAS_INV(0),
    .HAS_LUM(0),
    .HAS_FWD(0)
  ) u_ci (
    .clk,
    .rst_n,
    .ce,
    .from(ics),
    .to  (ics2),
    .d   (i0),
    .q   (i1)
  );

  vg_dly #(
    .W($bits(col_t)),
    .N(LC)
  ) u_pd (
    .clk,
    .rst_n,
    .ce,
    .d(p0),
    .q(p1)
  );
  // stencil factors; a colour image on a luminance surface counts with its luminance
  chan_t y2;  // luminance of the image
  col_t i2, l2;
  vg_luma u_l (
    .clk,
    .ce,
    .d(i0),
    .q(y2)
  );
  vg_dly #(
    .W($bits(col_t)),
    .N(LUM_LAT)
  ) u_id (
    .clk,
    .rst_n,
    .ce,
    .d(i0),
    .q(i2)
  );
  wire chan_t ym = y2 < i2.a ? y2 : i2.a;
  assign l2 = dst.lum && !ics.lum ? '{r: ym, g: ym, b: ym, a: i2.a} : i2;
  localparam int LS = LC - LUM_LAT + 3 + XFORM_LAT + LD;
  vg_dly #(
    .W($bits(col_t)),
    .N(LS)
  ) u_ld (
    .clk,
    .rst_n,
    .ce,
    .d(l2),
    .q(l1)
  );
  // products take two clocks; rounding behind them
  localparam int CB = $bits(chan_t) + 1;
  typedef logic signed [2*CB-1:0] prod_t;
  function automatic chan_t rnd(input prod_t p);
    return chan_t'((p + (prod_t'(ONE) >>> 1)) >> CF);
  endfunction

  // image x paint
  prod_t      [3:0] mp;
  wire chan_t [3:0] mi = {i1.r, i1.g, i1.b, i1.a}, mj = {p1.r, p1.g, p1.b, p1.a};
  for (genvar k = 0; k < 4; k++) begin : g_mp
    vg_mul #(
      .AW(CB),
      .BW(CB)
    ) u_m (
      .clk,
      .ce,
      .a({1'b0, mi[k]}),
      .b({1'b0, mj[k]}),
      .p(mp[k])
    );
  end
  // product; after the colour transform (s3) and the conversion (s4)
  col_t s0, s1, s2, s3, s4;

  // multiply mode: image x paint; else the image, or the paint
  always_ff @(posedge clk)
    if (ce) begin
      s0 <= cfg.image_en && !stencil ? i1 : p1;
      s1 <= s0;
      s2 <= multiply ? {rnd(mp[3]), rnd(mp[2]), rnd(mp[1]), rnd(mp[0])} : s1;
    end

  vg_color_xform u_x (
    .clk,
    .ce,
    .en   (cfg.xform_en),
    .scale(xf_s),
    .bias (xf_b),
    .d    (s2),
    .q    (s3)
  );

  vg_convert u_cv (
    .clk,
    .rst_n,
    .ce  (ce || su),
    .from(su ? su_from : c1),
    .to  (su ? su_to : dst),
    .d   (su ? su_d : s3),
    .q   (s4)
  );

  logic [LD:0] suv;
  logic        sub;
  vg_vpipe #(LD) u_su (
    .clk,
    .rst_n,
    .ce  (1'b1),
    .vi  (su_v),
    .vo  (su_vo),
    .busy(sub),
    .v   (suv)
  );
  assign su_q = s4;
  // stencil: per-channel alpha
  prod_t [6:0] st;  // colour x stencil 6..3, alpha x stencil 2..0
  col_t s5, s6;
  wire chan_t [6:0] sm = {s4.r, s4.g, s4.b, s4.a, s4.a, s4.a, s4.a};
  wire chan_t [6:0] sn = {l1.r, l1.g, l1.b, l1.a, l1.r, l1.g, l1.b};
  for (genvar k = 0; k < 7; k++) begin : g_st
    vg_mul #(
      .AW(CB),
      .BW(CB)
    ) u_m (
      .clk,
      .ce,
      .a({1'b0, sm[k]}),
      .b({1'b0, sn[k]}),
      .p(st[k])
    );
  end

  always_ff @(posedge clk)
    if (ce) begin
      s5  <= s4;
      s6  <= s5;
      e_s <= stencil ? {rnd(st[6]), rnd(st[5]), rnd(st[4]), rnd(st[3])} : s6;
      for (int k = 0; k < 3; k++) e_a[k] <= stencil ? rnd(st[k]) : s6.a;
    end

  assign busy = {i_gv, gb, gv, rb, mf_v, p_b, o_v, half, tb};
  wire unused = &{1'b0, pc, ic, mc, v, suv, sub, pf_r};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  localparam int CK2 = 1 + LC + 3, CK3 = CK2 + XFORM_LAT;  // stages of s2, s3
  `VG_HOLD(a_in, i_v, i_r, i)
  `VG_HOLD(a_out, o_v, o_r, ({o, o_s, o_a}))
  `VG_CHK(a_half, half |-> two, "second request of a pixel that has one only")
  `VG_CHK(a_send, send |-> mf_r && (!use_g || gr_r) && (!any_t || tx_r), "a unit misses a pixel")
  `VG_CHK(a_unit, t_v |-> (t_u ? use_t : cfg.image_en), "a colour that nobody has asked for")
  `VG_CHK(a_paint, pf_v |-> use_g || use_t, "a paint colour without a paint")
  `VG_CHK(a_image, if_v |-> cfg.image_en, "an image colour without an image")
  `VG_CHK(a_setup, su || cs_v |-> !i_v && !mf_v, "set-up and pixels use the converter at once")
  `VG_CHK(a_stable, busy != 0 |-> $stable
                    ({use_g, use_t, two, stencil, multiply, c1, dst, ics, ics2}),
          "the state of the draw changes")
  // values
  `VG_CHK(a_c_paint, pf_v |-> col_ok(pf_q), "paint colour larger than 1.0")
  `VG_CHK(a_c_image, if_v |-> col_ok(if_q), "image colour larger than 1.0")
  `VG_CHK(a_c_solid, v[1] |-> col_ok(p0), "paint colour larger than 1.0")
  `VG_CHK(a_c_product, v[CK2] |-> col_ok(s2), "product larger than 1.0")
  `VG_CHK(a_c_xform, v[CK3] |-> col_ok(s3), "transformed colour larger than 1.0")
  `VG_CHK(a_c_conv, v[CK3+LD] |-> col_ok(s4), "converted colour larger than 1.0")
  `VG_CHK(a_c_out, o_v |-> col_ok(o_s) && o_a[0] <= ONE && o_a[1] <= ONE && o_a[2] <= ONE,
          "source colour larger than 1.0")
  `VG_BALANCE(a_pixels, ck_px, 32'(i_v && i_r) + 32'(cs_v && ce), o_v && o_r, busy == 0)
  `VG_BALANCE(a_texels, ck_tx, tx_v && tx_r, t_v && t_r, busy == 0)
`endif
endmodule

// Memory lines touched by a piece, one operation per clock.
module vg_split
  import vg_pkg::*;
(
  // clock and reset
  input  logic   clk,
  input  logic   rst_n,
  // state of the draw
  input  draw_t  cfg,
  input  logic   sink,   // target is the coverage buffer
  // pieces
  input  logic   p_v,
  output logic   p_r,
  input  piece_t p,
  // operations
  output logic   o_v,
  input  logic   o_r,
  output op_t    o,
  output logic   busy    // a piece is inside
);
  wire [   2:0] l2 = sink ? 3'd5 : cfg.sfmt.l2bpp;  // log2 of the bits per item
  wire          tl = sink ? cfg.cov_tl : cfg.surf_tl;  // target is stored in tiles
  wire [XW-1:0] ys = tl_row(tl, p.y);  // row for the product with the stride
  // log2 of the items per operation
  wire [   2:0] gl = l2 == 3'd5 ? 3'd4 : l2 == 3'd4 ? 3'd5 : 3'd6;
  logic v1, v2, r1, r2;  // stages: valid, ready
  piece_t p1, p2;  // piece in the stages
  logic [ 31:0] row1;  // byte address of the row
  logic [ 34:0] ia2;  // address in items, start of the first window
  logic [127:0] m2;  // items to write, from ia2
  logic [  7:0] w2;  // windows left
  logic nf1, nf2;  // result does not depend on the destination
  op_t c;  // operation of this clock; the output register takes it
  logic c_r;
  // the result is the same whatever the destination holds
  wire solid1 = p.cov == WONE || cfg.ns != 1;  // no mixing by coverage
  wire opaque = p.s.a == ONE && p.a == {3{ONE}};  // all alphas are 1.0
  wire nf = !sink && l2 >= 3'd3 && solid1 &&
      (cfg.blend == BL_SRC || (cfg.blend == BL_SRC_OVER && opaque));
  assign p_r = !v1 || r1;
  assign r1  = !v2 || r2;
  // address of the first item, in items
  // Tiled layout: the address bits of the row inside the tile are 1 here, so that the carry from
  // one window to the next goes on into the number of the tile; the row itself comes in c.la.
  wire [ 34:0] ia = ({row1, 3'd0} + tl_ofs(tl, 3'd7, 35'(p1.it) << l2)) >> l2;
  wire [  5:0] io = ia[5:0] & 6'((7'd1 << gl) - 7'd1);  // .. inside its window
  wire [127:0] ms = 128'(p1.m) << io;  // items, from the start of the window

  // Windows with something to write; a window has 2^g items.
  function automatic logic [7:0] wins(input logic [127:0] m, input logic [2:0] g);
    logic [7:0] w;
    w = '0;
    for (int i = 0; i < 8; i++) begin
      w[i] = g == 3'd4 ? m[16*i +: 16] != 0 : g == 3'd5 ? i < 4 && m[32*(i & 3) +: 32] != 0 :
          i < 2 && m[64*(i & 1) +: 64] != 0;
    end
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
          32'(ys) * (sink ? 32'(cfg.cov_stride) : cfg.surf_stride);
    end
    if (r1) begin
      p2  <= p1;
      nf2 <= nf1;
      ia2 <= ia - 35'(io);
      m2  <= ms;
      w2  <= wins(ms, gl);
    end else if (c_r && w2 != 0) w2 <= w2 & (w2 - 1'b1);
  end

  logic [2:0] k;  // window of this clock

  always_comb begin
    k = '0;
    for (int i = 7; i >= 0; i--) begin
      if (w2[i]) k = 3'(i);
    end
  end

  wire [34:0] iw = ia2 + (35'(k) << gl);  // its first item
  // Search, adder and shifter fill a clock: the operation goes to vg_rop from a register.
  assign c_r = !o_v || o_r;
  assign r2  = w2 == 0 || (c_r && (w2 & (w2 - 1'b1)) == 0);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) o_v <= 1'b0;
    else if (c_r) o_v <= v2 && w2 != 0;
  always_ff @(posedge clk) if (c_r) o <= c;

  // op_t: line address, group inside the line, items
  always_comb begin
    c.la = LAW'(iw >> (4'd9 - 4'(l2)));
    if (tl) c.la[4:2] = p2.y[2:0];
    c.grp = l2 == 3'd2 ? {2'd0, iw[6]} : l2 < 3'd2 ? iw[8:6] : 3'd0;
    c.nf  = nf2;
    c.sh  = p2.sh;
    c.cov = p2.cov;
    c.s   = p2.s;
    c.a   = p2.a;
    c.m   = 64'(m2 >> (7'(k) << gl)) & (gl == 3'd4 ? 64'hFFFF : gl == 3'd5 ? 64'hFFFF_FFFF : '1);
  end

  assign busy = v1 || v2 || o_v;

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_HOLD(a_in, p_v, p_r, p)
  `VG_HOLD(a_out, o_v, o_r, o)
  `VG_CHK(a_stable, busy |-> $stable({l2, tl, cfg.blend}), "the state of the draw changes")
  `VG_CHK(a_piece, p_v |-> p.m != 0 && p.cov <= WONE, "an empty piece")
  `VG_CHK(a_op, o_v |-> o.m != 0, "an operation without items")
  `VG_CHK(a_window, v2 |-> w2 != 0, "a piece without windows")
  `VG_BALANCE(a_items, ck_item, p_v && p_r ? $countones(p.m) : 0, o_v && o_r ? $countones(o.m) : 0,
              !busy)
`endif
endmodule
