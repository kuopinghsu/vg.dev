//==================================================================================================
// File    : vg_tex.sv
// Project : Tessara-VG
// Module  : vg_tex
// Purpose : Texture unit for the image and the pattern paint
// Used by : vg_shade in vg_pixel.sv
// C model : tex_sample(), texel() in sw/cmodel/vg_core.c
//
//   coordinates -> projective divide -> EWA shape -> mip scaling -> footprint -> wrap
//     -> texel jobs (4 lanes) -> address -> cache -> unpack, premultiply -> weighted sum
//
// Nearest and bilinear samples take one job, i.e. one pixel per clock.  The elliptical filter
// walks its footprint 4 texels per clock and leaves out empty jobs.
// Both textures share the unit; requests and results stay in order.  Stages that the current draw
// does not need (dividers, EWA engines) are bypassed for the whole draw.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_tex
  import vg_pkg::*, vg_rom_pkg::*;
#(
  parameter  int PU    = 12,                   // units of the projective divider
  parameter  int EU    = 2,                    // EWA set-up engines
  parameter  int SU    = 4,                    // units of each mip scaling divider
  parameter  int AU    = 4,                    // units of the output divider
  parameter  int CSW   = 4,                    // cache: log2 of the sets per bank (4 banks)
  parameter  int CWAYS = 4,                    // ways
  parameter  int CLINE = 64,                   // bytes per line
  localparam int COW   = $clog2(CLINE) + 3,    // bits of a bit offset in a line
  localparam int CAW   = 35 - COW,             // bits of a line address
  localparam int CRAW  = CSW + $clog2(CWAYS),  // address bits of a line SRAM
  localparam int CDW   = CLINE * 8             // bits per line
) (
  // clock and reset
  input  logic                                        clk,
  input  logic                                        rst_n,
  // control
  input  logic                                        go,        // new registers; forget old data
  input  logic        [    1:0]                       en,        // units used: 0 image, 1 pattern
  input  tex_t        [    1:0]                       cfg,       // texture units
  input  level_t      [    1:0][MAX_MIP-1:0]          lvl,       // mip levels
  input  logic signed [    1:0][        8:0][MF+28:0] m,         // surface -> texel, S.MF
  input  col_t        [    1:0]                       fillc,     // fill colours, premultiplied
  input  logic                                        cache_en,  // texture cache on
  // pixels
  input  logic                                        vi,
  output logic                                        ri,
  input  logic                                        un,        // texture unit
  input  logic        [ XW-1:0]                       x,         // pixel
  input  logic        [ XW-1:0]                       y,
  // memory
  output logic                                        rq_v,
  input  logic                                        rq_r,
  output logic        [CAW-1:0]                       rq_a,      // byte address / CLINE
  input  logic                                        rs_v,
  output logic                                        rs_r,
  input  logic        [CDW-1:0]                       rs_d,
  // colours, in the order of the pixels
  output logic                                        vo,
  input  logic                                        ro,
  output logic                                        uno,       // texture unit
  output col_t                                        q,         // encoded as fmt.cs | PRE
  output logic        [    7:0]                       busy,      // pixels inside, per section
  output logic        [    3:0]                       n_hit,     // cache look-ups in this clock
  output logic        [    3:0]                       n_miss,
  // SRAM: cache tags (write enable per way)
  output logic        [  4-1:0][  CWAYS-1:0]          ct_we,
  output logic        [  4-1:0][    CSW-1:0]          ct_wa,
  output logic        [  4-1:0][    CAW-1:0]          ct_wd,
  output logic        [  4-1:0]                       ct_re,
  output logic        [  4-1:0][    CSW-1:0]          ct_ra,
  input  logic        [  4-1:0][  CWAYS-1:0][CAW-1:0] ct_rd,
  // SRAM: cache lines
  output logic        [  4-1:0]                       cd_we,
  output logic        [  4-1:0][   CRAW-1:0]          cd_wa,
  output logic        [CDW-1:0]                       cd_wd,
  output logic        [  4-1:0]                       cd_re,
  output logic        [  4-1:0][   CRAW-1:0]          cd_ra,
  input  logic        [  4-1:0][    CDW-1:0]          cd_rd
);

  localparam int CO = UF + 29;  // S.UF coordinate
  localparam int WW = MF + 32;  // S.MF sums
  // filter: nearest, bilinear, elliptical
  typedef enum logic [1:0] {
    K_NEAR,
    K_LIN,
    K_EWA
  } kind_e;
  // unit uses the elliptical filter
  wire  [1:0] is_ewa = {en[1] && cfg[1].quality[1], en[0] && cfg[0].quality[1]};
  wire        any_ewa = |is_ewa;
  // some unit is projective
  wire        any_proj = (en[0] && cfg[0].proj) || (en[1] && cfg[1].proj);
  // .. and uses the elliptical filter
  wire        any_pe = (is_ewa[0] && cfg[0].proj) || (is_ewa[1] && cfg[1].proj);
  logic [7:0] bsy;  // busy, one bit per section
  assign busy = bsy;

  // ==== coordinates: (u, v, w) = M * (x + 1/2, y + 1/2, 1) =======================================
  logic a_ce, a_v, a_b;  // enable, valid, busy
  logic [4:1] aun;  // unit in stages 1 to 4
  logic [4:0] av;
  vg_vpipe #(4) u_av (
    .clk,
    .rst_n,
    .ce  (a_ce),
    .vi,
    .vo  (a_v),
    .busy(a_b),
    .v   (av)
  );
  assign ri = a_ce;
  logic signed [2:0][WW-1:0] ma, mb;  // matrix columns of the unit
  logic signed [2:0][WW+XW+1:0] pa, pb;  // products with x, y
  logic signed [2:0][WW-1:0] s2;  // u, v, w
  // 2x + 1, 2y + 1
  logic signed [XW+1:0] x2, y2;
  for (genvar r = 0; r < 3; r++) begin : g_uvw
    vg_mul #(
      .AW(WW),
      .BW(XW + 2),
      .CH(9)
    ) u_px (
      .clk,
      .ce(a_ce),
      .a (ma[r]),
      .b (x2),
      .p (pa[r])
    );
    vg_mul #(
      .AW(WW),
      .BW(XW + 2),
      .CH(9)
    ) u_py (
      .clk,
      .ce(a_ce),
      .a (mb[r]),
      .b (y2),
      .p (pb[r])
    );
  end

  always_ff @(posedge clk)
    if (a_ce) begin
      x2 <= $signed({1'b0, x, 1'b1});
      y2 <= $signed({1'b0, y, 1'b1});
      for (int r = 0; r < 3; r++) begin
        ma[r] <= WW'($signed(m[un][3*r]));
        mb[r] <= WW'($signed(m[un][3*r+1]));
        // verilog_format: off
        s2[r] <= WW'(((WW+2)'($signed(pa[r])) + (WW+2)'($signed(pb[r])) +
            ((WW+2)'($signed(m[aun[3]][3*r+2])) <<< 1)) >>> 1);
        // verilog_format: on
      end
      aun <= {aun[3:1], un};
    end

  // ==== projective divide, floor(u * 2^UF / w); affine units divide by 1.0 =======================
  typedef struct packed {
    logic                 un;
    logic signed [CO-1:0] u,  v;
    logic signed [WW-1:0] w;
  } c_t;

  c_t a_c, d_c, b_c;  // coordinates: affine; from the divider; the ones used
  logic d_v, d_r, d_o, d_b, m_r, b_v, b_r;
  logic signed [WW-1:0] w1;  // denominator, never 0
  logic [1:0] dsg, dsq, dov, dinx;  // sign in, sign out, overflow, inexact
  logic [1:0][WW+UF-1:0] dnum;
  logic [1:0][   CO-2:0] dqq;

  // Quotient with sign, rounded down.
  function automatic logic signed [CO-1:0] flr(input logic [CO-2:0] mq, input logic neg, inx, ov);
    return !neg ? $signed({1'b0, mq}) :
        ov || (&mq) ? -$signed({1'b0, mq}) : -$signed({1'b0, mq}) - CO'(inx);
  endfunction

  always_comb begin
    w1 = !cfg[aun[4]].proj ? WW'(1) << MF : s2[2] == 0 ? WW'(1) : $signed(s2[2]);
    for (int i = 0; i < 2; i++) begin
      dsg[i]  = (s2[i][WW-1] ^ w1[WW-1]) && s2[i] != 0;
      dnum[i] = (WW + UF)'(s2[i][WW-1] ? WW'(-s2[i]) : s2[i]) << UF;
    end
    a_c.un = aun[4];
    a_c.w  = w1;
    a_c.u  = CO'(satw(128'($signed(s2[0]) >>> (MF - UF)), CO));
    a_c.v  = CO'(satw(128'($signed(s2[1]) >>> (MF - UF)), CO));
    d_c.u  = flr(dqq[0], dsq[0], dinx[0], dov[0]);
    d_c.v  = flr(dqq[1], dsq[1], dinx[1], dov[1]);
  end

  vg_div_bank #(
    .NW (WW + UF),
    .DW (WW),
    .QW (CO - 1),
    .C  (2),
    .T  (WW + 3),
    .U  (PU),
    .BPS(2)
  ) u_pd (
    .clk,
    .rst_n,
    .vi  (a_v && any_proj),
    .ri  (d_r),
    .num (dnum),
    .den (w1[WW-1] ? WW'(-w1) : w1),
    .ti  ({dsg, aun[4], w1}),
    .vo  (d_v),
    .ro  (d_o),
    .q   (dqq),
    .ovf (dov),
    .inex(dinx),
    .to  ({dsq, d_c.un, d_c.w}),
    .busy(d_b)
  );

  vg_cut #(
    .W($bits(c_t))
  ) u_bc (
    .clk,
    .rst_n,
    .vi(any_proj ? d_v : a_v),
    .ri(m_r),
    .d (any_proj ? d_c : a_c),
    .vo(b_v),
    .ro(b_r),
    .q (b_c)
  );

  assign d_o    = m_r;
  assign a_ce   = !a_v || (any_proj ? d_r : m_r);
  assign bsy[0] = a_b || d_b || b_v;

  // ==== EWA shape: once per draw, or per pixel when a texture is projective ======================
  ewa_t [   1:0] ew;  // shapes of affine textures
  logic [   1:0] ew_need;  // still to be computed
  ewa_t [EU-1:0] ee;  // results of the engines
  logic [EU-1:0] e_vi, e_ri, e_vo, e_ro;  // handshakes of the engines
  c_t [EU-1:0] e_c;  // pixel in the engine
  localparam int EPW = EU > 1 ? $clog2(EU) : 1;
  logic [EPW-1:0] ewp, erp;  // engine for the next pixel, with the oldest pixel
  wire  st_u = !ew_need[0];  // unit of the per-draw computation
  wire  st_go = ew_need != 0 && !any_pe;  // a per-draw computation is due
  logic st_run;  // .. is running
  c_t   e_in;  // input of the engines
  assign e_in = st_go ? '{un: st_u, u: '0, v: '0, w: '0} : b_c;
  function automatic logic [EPW-1:0] einc(input logic [EPW-1:0] p);
    return p == EPW'(EU - 1) ? '0 : p + 1'b1;
  endfunction
  for (genvar i = 0; i < EU; i++) begin : g_e
    wire iu = e_c[i].un;
    assign e_vi[i] = st_go ? i == 0 && !st_run : any_pe && b_v && ewp == EPW'(i);

    vg_ewa_setup u_e (
      .clk,
      .rst_n,
      .vi(e_vi[i]),
      .ri(e_ri[i]),
      .byp(!is_ewa[e_in.un]),
      .proj(cfg[e_in.un].proj),
      .dm({
        m[e_in.un][4][MF+14:0],
        m[e_in.un][1][MF+14:0],
        m[e_in.un][3][MF+14:0],
        m[e_in.un][0][MF+14:0]
      }),
      .pm({m[e_in.un][7][MF+14:0], m[e_in.un][6][MF+14:0]}),
      .u(e_in.u),
      .v(e_in.v),
      .w(e_in.w),
      .levels(cfg[iu].levels),
      .lvl(lvl[iu]),
      .vo(e_vo[i]),
      .ro(e_ro[i]),
      .e(ee[i])
    );

    always_ff @(posedge clk) if (e_vi[i] && e_ri[i]) e_c[i] <= e_in;
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      ew_need <= '0;
      st_run  <= 1'b0;
      ewp     <= '0;
      erp     <= '0;
    end else begin
      if (go) ew_need <= is_ewa;  // is_ewa is stable at go
      else if (any_pe) ew_need <= '0;
      if (st_go && !st_run) st_run <= 1'b1;
      if (st_run && e_vo[0]) begin
        st_run        <= 1'b0;
        ew_need[st_u] <= 1'b0;
      end
      if (any_pe && b_v && b_r) ewp <= einc(ewp);
      if (any_pe && e_vo[erp] && e_ro[erp]) erp <= einc(erp);
    end

  always_ff @(posedge clk) if (st_run && e_vo[0]) ew[st_u] <= ee[0];

  // Pixel with its filter shape; i_e: from an engine, i_s: the one used.
  typedef struct packed {
    logic                 un;
    logic signed [CO-1:0] u,  v;
    ewa_t                 e;
  } i_t;
  i_t i_s, i_e;
  logic i_v, i_r;  // .. valid, ready
  assign i_e = '{un: e_c[erp].un, u: e_c[erp].u, v: e_c[erp].v, e: ee[erp]};
  assign i_s = any_pe ? i_e : '{un: b_c.un, u: b_c.u, v: b_c.v, e: ew[b_c.un]};
  assign i_v = any_pe ? e_vo[erp] : b_v && ew_need == 0 && !go;
  assign b_r = any_pe ? e_ri[ewp] : i_r && ew_need == 0 && !go;

  always_comb begin
    e_ro = '0;
    if (any_pe) e_ro[erp] = i_r;
    else e_ro[0] = st_run;
  end

  logic e_any;  // an engine is busy

  always_comb begin
    e_any = ew_need != 0;
    for (int i = 0; i < EU; i++) begin
      if (!e_ri[i]) e_any = 1'b1;
    end
  end

  assign bsy[1] = e_any;

  // ==== scale to the mip level: U0 = u * w[lv] / w[0] ============================================
  localparam int SW = CO + 8;  // S.24
  // u, v: S.24 for EWA, else S.UF
  typedef struct packed {
    logic                 un;
    logic signed [SW-1:0] u,  v;
    ewa_t                 e;
  } s_t;
  // some pixel may need scaling
  wire any_sc = any_pe || (is_ewa[0] && ew[0].lv != 0) || (is_ewa[1] && ew[1].lv != 0);
  // t_n: not scaled, t_d: from the dividers, t_s: the one used
  s_t t_n, t_d, t_s;
  logic [1:0] ssg, ssg2, ssg3, ssq, sc_v, sc_r, sc_b, sc_o, sc_x;
  logic [SW-2:0] squ, sqv;
  logic t_r, t_v, t_i;  // t_s taken, valid; cut in front of it has room
  // elliptical filter; .. on a smaller mip level
  wire                 i_ew = is_ewa[i_s.un], i_lv = i_ew && i_s.e.lv != 0;
  // verilog_format: off
  wire signed [SW-1:0] iu8 = i_ew ? SW'($signed(i_s.u)) <<< 8 : SW'($signed(i_s.u)),
      iv8 = i_ew ? SW'($signed(i_s.v)) <<< 8 : SW'($signed(i_s.v));
  // verilog_format: on
  // level 0, level used
  wire level_t l0 = lvl[i_s.un][0], ln = lvl[i_s.un][i_s.e.lv];

  // three stages in front of the dividers: magnitudes and sizes, then the products
  localparam int SN = SW + XW;
  logic sc_ce, scp_v, scp_b;  // enable; products valid; busy
  logic [3:0] scv;
  logic [SW-1:0] mu, mv;  // |u|, |v|
  logic [XW-1:0] nw1, nh1;  // size of the level used
  logic [XW-1:0] dw1, dh1, dw2, dh2, dw3, dh3;  // size of level 0
  logic [SN+1:0] nu3, nv3;  // products; the two top bits are 0
  logic sun1, sun2, sun3;
  ewa_t se1, se2, se3;

  vg_mul #(
    .AW(SW + 1),
    .BW(XW + 1),
    .CH(8)
  ) u_nu (
    .clk,
    .ce(sc_ce),
    .a ({1'b0, mu}),
    .b ({1'b0, nw1}),
    .p (nu3)
  );

  vg_mul #(
    .AW(SW + 1),
    .BW(XW + 1),
    .CH(8)
  ) u_nv (
    .clk,
    .ce(sc_ce),
    .a ({1'b0, mv}),
    .b ({1'b0, nh1}),
    .p (nv3)
  );

  vg_vpipe #(3) u_sc (
    .clk,
    .rst_n,
    .ce  (sc_ce),
    .vi  (i_v && any_sc),
    .vo  (scp_v),
    .busy(scp_b),
    .v   (scv)
  );

  assign sc_ce = !scp_v || sc_r[0];

  always_ff @(posedge clk)
    if (sc_ce) begin
      mu   <= iu8 < 0 ? -iu8 : iu8;
      mv   <= iv8 < 0 ? -iv8 : iv8;
      ssg  <= {iv8 < 0, iu8 < 0};
      nw1  <= i_lv ? ln.w : XW'(1);
      nh1  <= i_lv ? ln.h : XW'(1);
      dw1  <= i_lv ? l0.w : XW'(1);
      dh1  <= i_lv ? l0.h : XW'(1);
      sun1 <= i_s.un;
      se1  <= i_s.e;
      dw2  <= dw1;
      dh2  <= dh1;
      ssg2 <= ssg;
      sun2 <= sun1;
      se2  <= se1;
      dw3  <= dw2;
      dh3  <= dh2;
      ssg3 <= ssg2;
      sun3 <= sun2;
      se3  <= se2;
    end

  vg_div_bank #(
    .NW (SN),
    .DW (XW),
    .QW (SW - 1),
    .T  (3 + $bits(ewa_t)),
    .U  (SU),
    .BPS(2)
  ) u_su (
    .clk,
    .rst_n,
    .vi  (scp_v),
    .ri  (sc_r[0]),
    .num (nu3[SN-1:0]),
    .den (dw3),
    .ti  ({ssg3, sun3, se3}),
    .vo  (sc_v[0]),
    .ro  (t_i),
    .q   (squ),
    .ovf (sc_o[0]),
    .inex(sc_x[0]),
    .to  ({ssq, t_d.un, t_d.e}),
    .busy(sc_b[0])
  );

  logic sv_t;

  vg_div_bank #(
    .NW (SN),
    .DW (XW),
    .QW (SW - 1),
    .U  (SU),
    .BPS(2)
  ) u_sv (
    .clk,
    .rst_n,
    .vi  (scp_v),
    .ri  (sc_r[1]),
    .num (nv3[SN-1:0]),
    .den (dh3),
    .ti  (1'b0),
    .vo  (sc_v[1]),
    .ro  (t_i),
    .q   (sqv),
    .ovf (sc_o[1]),
    .inex(sc_x[1]),
    .to  (sv_t),
    .busy(sc_b[1])
  );

  assign t_d.u = ssq[0] ? -$signed({1'b0, squ}) : $signed({1'b0, squ});
  assign t_d.v = ssq[1] ? -$signed({1'b0, sqv}) : $signed({1'b0, sqv});
  assign t_n   = '{un: i_s.un, u: iu8, v: iv8, e: i_s.e};

  vg_cut #(
    .W($bits(s_t))
  ) u_ts (
    .clk,
    .rst_n,
    .vi(any_sc ? sc_v[0] : i_v),
    .ri(t_i),
    .d (any_sc ? t_d : t_n),
    .vo(t_v),
    .ro(t_r),
    .q (t_s)
  );

  assign i_r    = any_sc ? sc_ce : t_i;
  assign bsy[2] = |sc_b || scp_b || t_v;

  // ==== footprint: base texel, rows, columns, start values of the quadratic form =================
  localparam int BW = 30, OW = 34, EW = 104, DW1 = 96, DQW = 72;
  localparam int MOD_LAT = BW / 2 + 2, GL = MOD_LAT + 1;  // stages of this section
  localparam logic signed [SW:0] HF = (SW + 1)'(1) <<< 23;

  typedef struct packed {
    logic          un;
    kind_e         k;
    logic [UF-1:0] fu, fv;
    logic [8:0]    nc, nr;
    ewa_t          e;
  } g_t;

  logic g_ce, g_v, g_b;  // enable, valid, busy
  logic [GL:0] gv;
  vg_vpipe #(GL) u_gv (
    .clk,
    .rst_n,
    .ce  (g_ce),
    .vi  (t_v),
    .vo  (g_v),
    .busy(g_b),
    .v   (gv)
  );
  assign t_r    = g_ce;
  assign bsy[3] = g_b;
  g_t g1, gz;  // first and last stage of the section
  logic signed [BW-1:0] bu1, bv1, mbu, mbv;  // base texel; after the modulo
  logic signed [SW-1:0] u01, v01;
  logic ew1;
  // filter of the pixel
  wire kind_e k0 = cfg[t_s.un].quality == 0 ? K_NEAR : cfg[t_s.un].quality == 1 ? K_LIN : K_EWA;
  wire signed [SW:0] usx = (SW+1)'(t_s.e.us) <<< (24 - EF), vsx = (SW+1)'(t_s.e.vs) <<< (24 - EF);
  wire signed [SW:0] tu = (SW + 1)'(t_s.u), tv = (SW + 1)'(t_s.v);
  // bilinear
  wire signed [SW:0] ul = tu - (SW + 1)'(1 << (UF - 1)), vl = tv - (SW + 1)'(1 << (UF - 1));
  // ellipse: columns eu1 .. eu2 - 1, rows ev1 .. ev2 - 1
  wire signed [BW-1:0] eu1 = BW'((tu - usx + HF) >>> 24), eu2 = BW'((tu + usx + HF) >>> 24);
  wire signed [BW-1:0] ev1 = BW'((tv - vsx + HF) >>> 24), ev2 = BW'((tv + vsx + HF) >>> 24);
  wire none = !t_s.e.ok || eu2 <= eu1 || ev2 <= ev1;  // footprint is empty

  always_ff @(posedge clk)
    if (g_ce) begin
      g1.un <= t_s.un;
      g1.k  <= k0;
      g1.e  <= t_s.e;
      ew1   <= k0 == K_EWA;
      g1.fu <= ul[UF-1:0];
      g1.fv <= vl[UF-1:0];
      g1.nc <= k0 != K_EWA ? 9'd1 : none ? '0 : 9'(eu2 - eu1);
      g1.nr <= k0 != K_EWA || none ? 9'd1 : 9'(ev2 - ev1);
      bu1   <= k0 == K_EWA ? eu1 : BW'((k0 == K_LIN ? ul : tu) >>> UF);
      bv1   <= k0 == K_EWA ? ev1 : BW'((k0 == K_LIN ? vl : tv) >>> UF);
      u01   <= t_s.u;
      v01   <= t_s.v;
    end

  wire tex_t gc1 = cfg[g1.un];
  wire level_t gl1 = lvl[g1.un][ew1 ? g1.e.lv : 4'd0];
  // period of repeat and reflect, in texels
  wire [15:0] mw = gc1.tiling[0] ? {gl1.w, 1'b0} : {1'b0, gl1.w},
      mh = gc1.tiling[0] ? {gl1.h, 1'b0} : {1'b0, gl1.h};
  vg_mod #(
    .NW(BW),
    .DW(16)
  ) u_mu (
    .clk,
    .ce (g_ce),
    .byp(!gc1.tiling[1]),
    .a  (bu1),
    .m  (mw),
    .r  (mbu)
  );
  vg_mod #(
    .NW(BW),
    .DW(16)
  ) u_mv (
    .clk,
    .ce (g_ce),
    .byp(!gc1.tiling[1]),
    .a  (bv1),
    .m  (mh),
    .r  (mbv)
  );
  vg_dly #(
    .W($bits(g_t)),
    .N(MOD_LAT)
  ) u_gd (
    .clk,
    .rst_n,
    .ce(g_ce),
    .d (g1),
    .q (gz)
  );
  // Q(U,V) = A U^2 + B U V + C V^2 at the first texel; forward differences for the rows
  logic signed [OW-1:0] U2, V2, U3, V3, U4, V4;
  logic signed [2*OW-1:0] uu4, uv4, vv4;  // products of U2 and V2
  logic signed [OW+1:0] uh4, vh4;
  ewa_t e2, e3, e4;
  logic signed [EW-1:0] q7, qz;
  logic signed [DW1-25:0] d7, dz;
  logic signed [DQW-1:0] x7, xz;
  vg_mul #(
    .AW(OW),
    .BW(OW)
  ) u_uu (
    .clk,
    .ce(g_ce),
    .a (U2),
    .b (U2),
    .p (uu4)
  );
  vg_mul #(
    .AW(OW),
    .BW(OW)
  ) u_uv (
    .clk,
    .ce(g_ce),
    .a (U2),
    .b (V2),
    .p (uv4)
  );
  vg_mul #(
    .AW(OW),
    .BW(OW)
  ) u_vv (
    .clk,
    .ce(g_ce),
    .a (V2),
    .b (V2),
    .p (vv4)
  );
  // products of stage 6, two clocks each
  logic signed [2*OW+32:0] q6a, q6c;
  logic signed [2*OW+33:0] q6b;
  logic signed [OW+34:0] d6a, x6a;
  logic signed [OW+33:0] d6b, x6b;
  vg_mul #(
    .AW(2 * OW),
    .BW(33)
  ) u_qa (
    .clk,
    .ce(g_ce),
    .a (uu4),
    .b (e4.a),
    .p (q6a)
  );
  vg_mul #(
    .AW(2 * OW),
    .BW(34)
  ) u_qb (
    .clk,
    .ce(g_ce),
    .a (uv4),
    .b (e4.b),
    .p (q6b)
  );
  vg_mul #(
    .AW(2 * OW),
    .BW(33)
  ) u_qc (
    .clk,
    .ce(g_ce),
    .a (vv4),
    .b (e4.c),
    .p (q6c)
  );
  vg_mul #(
    .AW(OW + 2),
    .BW(33)
  ) u_da (
    .clk,
    .ce(g_ce),
    .a (vh4),
    .b (e4.c),
    .p (d6a)
  );
  vg_mul #(
    .AW(OW),
    .BW(34)
  ) u_db (
    .clk,
    .ce(g_ce),
    .a (U4),
    .b (e4.b),
    .p (d6b)
  );
  vg_mul #(
    .AW(OW + 2),
    .BW(33)
  ) u_xa (
    .clk,
    .ce(g_ce),
    .a (uh4),
    .b (e4.a),
    .p (x6a)
  );
  vg_mul #(
    .AW(OW),
    .BW(34)
  ) u_xb (
    .clk,
    .ce(g_ce),
    .a (V4),
    .b (e4.b),
    .p (x6b)
  );

  always_ff @(posedge clk)
    if (g_ce) begin
      U2  <= OW'(((SW + 1)'(bu1) <<< 24) - (SW + 1)'(u01) + HF);
      V2  <= OW'(((SW + 1)'(bv1) <<< 24) - (SW + 1)'(v01) + HF);
      e2  <= g1.e;
      U3  <= U2;
      V3  <= V2;
      e3  <= e2;
      uh4 <= ((OW + 2)'(U3) <<< 1) + (OW + 2)'(1 << 24);
      vh4 <= ((OW + 2)'(V3) <<< 1) + (OW + 2)'(1 << 24);
      U4  <= U3;
      V4  <= V3;
      e4  <= e3;
      q7  <= EW'(q6a) + EW'(q6b) + EW'(q6c);
      d7  <= (DW1 - 24)'(d6a) + (DW1 - 24)'(d6b);
      x7  <= DQW'(x6a) + DQW'(x6b);
    end

  vg_dly #(
    .W(EW + DW1 - 24 + DQW),
    .N(GL - 7)
  ) u_qd (
    .clk,
    .rst_n,
    .ce(g_ce),
    .d ({q7, d7, x7}),
    .q ({qz, dz, xz})
  );

  // ==== walk the footprint =======================================================================
  typedef struct packed {
    logic                 un;
    kind_e                k;
    logic                 last;
    logic [3:0]           lv;        // lanes used
    logic [3:0]           lod;
    logic signed [BW-1:0] cu,   cv;
    logic [15:0]          mw,   mh;  // repeat period, 0 when not periodic
    logic [3:0][29:0]     w;         // EWA: Q per lane; bilinear: fu, fv in lane 0
  } j_t;

  // ---- rows: one per clock, the quadratic form by forward differences ---------------------------
  g_t yg;  // pixel whose rows are made
  logic signed [BW-1:0] zu, zv, y_bu, y_cv;  // base texel at the input; first column, row
  logic signed [EW-1:0] zq, y_E;  // Q at the start of the row
  logic signed [DW1-25:0] zd, y_D;  // .. its step from row to row
  logic signed [DQW-1:0] zx, y_X;  // .. step along the row
  logic [8:0] y_nr;  // rows left
  logic [15:0] y_mw, y_mh;  // repeat periods, 0: none
  logic z_v, z_r, y_v;  // input valid, taken; y is valid
  logic g_i;  // the cut has room
  g_t   z;

  // The cut keeps the enable of this section away from the long pipeline in front of it.
  vg_cut #(
    .W($bits(g_t) + 2 * BW + EW + DW1 - 24 + DQW)
  ) u_gz (
    .clk,
    .rst_n,
    .vi(g_v),
    .ri(g_i),
    .d ({gz, mbu, mbv, qz, dz, xz}),
    .vo(z_v),
    .ro(z_r),
    .q ({z, zu, zv, zq, zd, zx})
  );

  assign g_ce = !g_v || g_i;
  // Next texel; jumps to 0 at the end of the period.
  function automatic logic signed [BW-1:0] inc(input logic signed [BW-1:0] c, input logic [15:0] p);
    return p != 0 && c + 1'b1 == BW'($signed({1'b0, p})) ? '0 : c + 1'b1;
  endfunction

  // n texels on, n = 1 .. 4; with a period c is always inside it.
  function automatic logic signed [BW-1:0] inck(input logic signed [BW-1:0] c, input logic [15:0] p,
                                                input logic [2:0] n);
    logic signed [BW-1:0] t, u;
    logic [2:0] m;
    t = c + BW'($signed({1'b0, n}));
    u = c + BW'($signed({1'b0, n})) - BW'($signed({1'b0, p}));
    m = 3'(c[1:0]) + n;  // periods below 4: the rest of a small number
    if (p == 0) return t;
    if (p[15:2] == 0)
      case (p[1:0])
        2'd1:    return '0;
        2'd2:    return BW'(m[0]);
        default: return BW'(3'(m >= 3'd6 ? m - 3'd6 : m >= 3'd3 ? m - 3'd3 : m));
      endcase
    return u < 0 ? t : u;
  endfunction

  wire tex_t   gcz = cfg[z.un];
  wire level_t glz = lvl[z.un][z.k == K_EWA ? z.e.lv : 4'd0];
  logic r_ce, y_end;  // the row stages advance; last row of the pixel
  assign y_end = y_nr == 9'd1;
  assign z_r   = !y_v || (r_ce && y_end);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) y_v <= 1'b0;
    else if (z_r) y_v <= z_v;

  always_ff @(posedge clk)
    if (z_r) begin
      yg   <= z;
      y_bu <= zu;
      y_cv <= zv;
      y_nr <= z.nr;
      y_mw <= !gcz.tiling[1] ? '0 : gcz.tiling[0] ? {glz.w, 1'b0} : {1'b0, glz.w};
      y_mh <= !gcz.tiling[1] ? '0 : gcz.tiling[0] ? {glz.h, 1'b0} : {1'b0, glz.h};
      y_E  <= zq;
      y_D  <= zd;
      y_X  <= zx;
    end else if (r_ce) begin
      y_nr <= y_nr - 1'b1;
      y_cv <= inc(y_cv, y_mh);
      y_E  <= y_E + (EW'(y_D) <<< 24);
      y_D  <= y_D + ((DW1 - 24)'(yg.e.c) <<< 25);
      y_X  <= y_X + (DQW'(yg.e.b) <<< 24);
    end

  // ---- start values of a row, two stages --------------------------------------------------------
  // Q(i) = Q + i DQ + i (i - 1) A at column i; four columns on it grows by s(i), and s by 32 A
  typedef logic signed [51:0] qv_t;

  typedef struct packed {
    logic                 un;
    kind_e                k;
    logic                 last;      // last row of the pixel
    logic [3:0]           lv;        // mip level
    logic [UF-1:0]        fu,   fv;  // bilinear weights
    logic [8:0]           nc;        // columns
    logic signed [BW-1:0] bu,   cv;  // first column, row
    logic [15:0]          mw,   mh;
    logic signed [32:0]   a;         // A
  } r_t;

  r_t r1, r2, w;  // rows in the stages; row being walked
  logic r1_v, r2_v, w_free;
  qv_t r1_q, r1_dq, r1_a2, r1_b3, r1_a6, r1_s, r2_d;
  qv_t [3:0] r2_q, r2_s, n2_q, n2_s;  // four columns: values, steps; n2: on their way to r2
  wire qv_t yq = qv_t'(y_E >>> 48), yd = qv_t'(y_X >>> 24), ya = qv_t'(yg.e.a);
  wire qv_t ra1 = qv_t'(r1.a);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) r1_v <= 1'b0;
    else if (r_ce) r1_v <= y_v;

  always_ff @(posedge clk)
    if (r_ce) begin
      r1 <= '{
          un: yg.un,
          k: yg.k,
          last: y_end,
          lv: yg.e.lv,
          fu: yg.fu,
          fv: yg.fv,
          nc: yg.nc,
          bu: y_bu,
          cv: y_cv,
          mw: y_mw,
          mh: y_mh,
          a: yg.e.a
      };
      r1_q <= yq;
      r1_dq <= yd;
      r1_a2 <= (yd <<< 1) + (ya <<< 1);
      r1_b3 <= (yd <<< 1) + yd;
      r1_a6 <= (ya <<< 2) + (ya <<< 1);
      r1_s <= (yd <<< 2) + (ya <<< 3) + (ya <<< 2);
    end

  always_comb begin
    n2_q[0] = r1_q;
    n2_q[1] = r1_q + r1_dq;
    n2_q[2] = r1_q + r1_a2;
    n2_q[3] = r1_q + r1_b3 + r1_a6;
    n2_s[0] = r1_s;
    n2_s[1] = r1_s + (ra1 <<< 3);
    n2_s[2] = r1_s + (ra1 <<< 4);
    n2_s[3] = r1_s + (ra1 <<< 4) + (ra1 <<< 3);
  end
  // The second stage is a cut: whether the walk takes a row is known late in the clock, and the
  // enable of the first stage and of yg has many loads.
  vg_cut #(
    .W($bits(r_t) + 9 * $bits(qv_t))
  ) u_r2 (
    .clk,
    .rst_n,
    .vi(r1_v),
    .ri(r_ce),
    .d ({r1, n2_q, n2_s, r1_dq + r1_a6}),
    .vo(r2_v),
    .ro(w_free),
    .q ({r2, r2_q, r2_s, r2_d})
  );

  // ---- columns: up to four per clock ------------------------------------------------------------
  logic                 w_act;  // w is valid
  logic signed [BW-1:0] w_cu;  // current column
  logic        [   8:0] w_nc;  // columns left
  qv_t [3:0] qk, sk;  // Q of four neighbours, their steps
  qv_t        w_d3;  // step of Q behind the fourth one
  j_t         j0;  // job of this clock
  logic       j_ce;  // address stages advance
  logic [3:0] in;  // neighbour is inside the ellipse: 0 <= Q < 1.0
  always_comb for (int i = 0; i < 4; i++) in[i] = 9'(i) < w_nc && qk[i][51:30] == 0;
  wire w_ewa = w.k == K_EWA;
  // rest of the row is outside: Q >= 1.0 and growing
  wire w_rend = !w_ewa || w_nc <= 9'd4 || (!qk[3][51] && qk[3][50:30] != 0 && !w_d3[51]);
  wire w_last = w_rend && w.last;  // last job of the pixel
  wire w_emit = w_act && (!w_ewa || in != 0 || w_last);  // the job is sent; empty ones are left out
  wire w_step = w_act && (!w_emit || j_ce);  // go on to the next job
  assign w_free = !w_act || (w_step && w_rend);  // take the next row

  always_comb begin
    j0      = '0;
    j0.un   = w.un;
    j0.k    = w.k;
    j0.last = w_last;
    j0.lod  = w_ewa ? w.lv : 4'd0;
    j0.cu   = w_cu;
    j0.cv   = w.cv;
    j0.mw   = w.mw;
    j0.mh   = w.mh;
    unique case (w.k)
      K_NEAR: j0.lv = 4'b0001;
      K_LIN: begin
        j0.lv   = {w.fu != 0 && w.fv != 0, w.fv != 0, w.fu != 0, 1'b1};
        j0.w[0] = 30'(w.fu);
        j0.w[1] = 30'(w.fv);
      end
      default: begin
        j0.lv = in;
        for (int i = 0; i < 4; i++) j0.w[i] = qk[i][29:0];
      end
    endcase
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) w_act <= 1'b0;
    else if (w_free) w_act <= r2_v;

  always_ff @(posedge clk)
    if (w_free) begin
      w    <= r2;
      w_cu <= r2.bu;
      w_nc <= r2.nc;
      qk   <= r2_q;
      sk   <= r2_s;
      w_d3 <= r2_d;
    end else if (w_step) begin
      w_nc <= w_nc - 9'd4;
      w_cu <= inck(w_cu, w.mw, 3'd4);
      for (int i = 0; i < 4; i++) begin
        qk[i] <= qk[i] + sk[i];
        sk[i] <= sk[i] + (qv_t'(w.a) <<< 5);
      end
      w_d3 <= w_d3 + (qv_t'(w.a) <<< 3);
    end

  assign bsy[4] = z_v || y_v || r1_v || r2_v || w_act;

  // ==== lanes: wrap, row address, bit address ====================================================
  localparam int UW = 24;  // texel position including the image offset

  typedef struct packed {
    logic             un;
    kind_e            k;
    logic             last;
    logic [3:0]       use_, fill;  // lanes used; lanes that show the fill colour
    logic [3:0][29:0] w;
  } tag_t;

  logic [6:0] jv;
  logic jvo, jb, c_ri;
  logic k_v, k_r;  // job in front of the cache
  vg_vpipe #(6) u_jv (
    .clk,
    .rst_n,
    .ce  (j_ce),
    .vi  (w_emit),
    .vo  (jvo),
    .busy(jb),
    .v   (jv)
  );
  assign j_ce   = !jvo || c_ri;
  assign bsy[5] = jb || k_v;
  j_t j1, j2, j3, j4, j5, j6;  // job in the stages
  logic signed [3:0][BW-1:0] u1;  // 1: lane positions
  logic signed [1:0][BW-1:0] v1;
  logic [3:0][UW-1:0] u2, u3, u4;  // 2: after tiling; 3: + image offset
  logic [1:0][XW-1:0] vt2, vt3, vt4, vt5, vt6;  // the same for the rows
  logic [1:0][XW-1:0] vs3;  // 3: row that is multiplied with the stride
  logic [3:0] f2, f3, f4, f5, f6;  // lane shows the fill colour
  level_t lj2;  // level of j2
  logic [31:0] ad3, ad4, sd3;  // its address; stride
  logic [1:0][31:0] rp4, ra5;  // 4: row times stride; 5: row address
  logic [3:0][   34:0] uo5;  // 5: bit offset from there
  logic [3:0][CAW-1:0] la6;  // 6: line, bit offset in the line
  logic [3:0][COW-1:0] lo6;

  // Tiling: 0 fill, 1 pad, 2 repeat, 3 reflect.
  function automatic logic [XW:0] wrap(input logic signed [BW-1:0] c, input logic [1:0] mode,
                                       input logic [XW-1:0] n);
    logic signed [BW-1:0] sn;  // {outside, position}
    sn = BW'($signed({1'b0, n}));
    unique case (mode)
      2'd0:    return {c < 0 || c >= sn, XW'(c)};
      2'd1:    return {1'b0, c < 0 ? XW'(0) : c >= sn ? n - 1'b1 : XW'(c)};
      2'd2:    return {1'b0, XW'(c)};
      default: return {1'b0, c >= sn ? XW'((sn <<< 1) - 1'b1 - c) : XW'(c)};
    endcase
  endfunction

  wire level_t             lj1 = lvl[j1.un][j1.lod];
  logic        [3:0][XW:0] wu;
  logic        [1:0][XW:0] wv;

  always_comb begin
    for (int i = 0; i < 4; i++) wu[i] = wrap(u1[i], cfg[j1.un].tiling, lj1.w);
    for (int i = 0; i < 2; i++) wv[i] = wrap(v1[i], cfg[j1.un].tiling, lj1.h);
  end

  logic [3:0][34:0] ba;  // bit address of each texel
  always_comb for (int i = 0; i < 4; i++) ba[i] = {ra5[i>>1], 3'b000} + uo5[i];
  logic [1:0][XW-1:0] vo2;  // row in the storage
  always_comb
    for (int i = 0; i < 2; i++) begin
      vo2[i] = vt2[i] + (j2.lod == 0 ? XW'(cfg[j2.un].orgy) : '0);
    end

  always_ff @(posedge clk)
    if (j_ce) begin
      // lanes 0..3: a run of 4 texels (EWA) or a 2 x 2 block
      j1    <= j0;
      u1[0] <= j0.cu;
      v1[0] <= j0.cv;
      u1[1] <= inck(j0.cu, j0.mw, 3'd1);
      u1[2] <= j0.k == K_EWA ? inck(j0.cu, j0.mw, 3'd2) : j0.cu;
      u1[3] <= inck(j0.cu, j0.mw, j0.k == K_EWA ? 3'd3 : 3'd1);
      v1[1] <= j0.k == K_EWA ? j0.cv : inc(j0.cv, j0.mh);
      j2    <= j1;
      lj2   <= lj1;
      for (int i = 0; i < 4; i++) begin
        u2[i] <= UW'(wu[i][XW-1:0]);
        f2[i] <= wu[i][XW] || wv[i>>1][XW];
      end
      for (int i = 0; i < 2; i++) vt2[i] <= wv[i][XW-1:0];
      j3  <= j2;
      f3  <= f2;
      vt3 <= vo2;
      ad3 <= lj2.addr;
      sd3 <= lj2.stride;
      for (int i = 0; i < 4; i++) u3[i] <= u2[i] + (j2.lod == 0 ? UW'(cfg[j2.un].orgx) : '0);
      for (int i = 0; i < 2; i++) vs3[i] <= tl_row(cfg[j2.un].tl, vo2[i]);
      j4  <= j3;
      f4  <= f3;
      vt4 <= vt3;
      ad4 <= ad3;
      u4  <= u3;
      for (int i = 0; i < 2; i++) rp4[i] <= 32'(vs3[i]) * sd3;
      j5  <= j4;
      f5  <= f4;
      vt5 <= vt4;
      for (int i = 0; i < 2; i++) ra5[i] <= ad4 + rp4[i];
      for (int i = 0; i < 4; i++) begin
        uo5[i] <= tl_ofs(cfg[j4.un].tl, vt4[i>>1][2:0], 35'(u4[i]) << cfg[j4.un].fmt.l2bpp);
      end
      j6  <= j5;
      f6  <= f5;
      vt6 <= vt5;
      for (int i = 0; i < 4; i++) begin
        la6[i] <= ba[i][34:COW];
        lo6[i] <= ba[i][COW-1:0];
      end
    end

  // ==== cache ====================================================================================
  // Neighbouring rows and neighbouring lines use different banks, so a footprint of 4 x 1
  // or 2 x 2 texels never conflicts.  Row bits are mixed into the set index because rows
  // of an image are usually a power of two apart.
  logic [3:0][    2:0] cb;  // bank
  logic [3:0][CSW-1:0] cs;  // set
  logic [3:0][   31:0] cl;  // line address for the set
  tag_t ct, ctq;  // tag into and out of the cache
  logic c_vo, t_ce, c_fin, c_b;  // output valid, taken, last pass; busy
  logic [3:0]       c_lv;  // lanes of this pass
  logic [3:0][31:0] c_q;  // texels

  always_comb begin
    for (int i = 0; i < 4; i++) begin
      cb[i] = {1'b0, vt6[i>>1][0], la6[i][0]};
      cl[i] = tl_line(cfg[j6.un].tl, 32'(la6[i]), 11 - COW);
      for (int b = 0; b < CSW; b++) cs[i][b] = cl[i][1+b] ^ vt6[i>>1][CSW-b];
    end
    ct = '{un: j6.un, k: j6.k, last: j6.last, use_: j6.lv, fill: f6, w: j6.w};
  end

  // The cut keeps the cache's ready, which depends on the addresses, out of the stages in front.
  typedef struct packed {
    logic [3:0]          lv;
    logic [3:0][CAW-1:0] la;
    logic [3:0][2:0]     lb;
    logic [3:0][CSW-1:0] ls;
    logic [3:0][COW-1:0] lo;
    tag_t                t;
  } cj_t;

  cj_t kd, k;
  assign kd = '{lv: j6.lv & ~f6, la: la6, lb: cb, ls: cs, lo: lo6, t: ct};

  vg_cut #(
    .W($bits(cj_t))
  ) u_k (
    .clk,
    .rst_n,
    .vi(jvo),
    .ri(c_ri),
    .d (kd),
    .vo(k_v),
    .ro(k_r),
    .q (k)
  );

  vg_cache #(
    .LANES(4),
    .BW   (2),
    .SW   (CSW),
    .WAYS (CWAYS),
    .LINE (CLINE),
    .DEPTH(128),
    .T    ($bits(tag_t))
  ) u_c (
    .clk,
    .rst_n,
    .inval (go),
    .enable(cache_en),
    .vi    (k_v),
    .ri    (k_r),
    .lv    (k.lv),
    .la    (k.la),
    .lb    (k.lb),
    .ls    (k.ls),
    .lo    (k.lo),
    .ti    (k.t),
    .rq_v,
    .rq_r,
    .rq_a,
    .rs_v,
    .rs_r,
    .rs_d,
    .vo    (c_vo),
    .ro    (t_ce),
    .lvo   (c_lv),
    .q     (c_q),
    .fin   (c_fin),
    .to    (ctq),
    .busy  (c_b),
    .n_hit,
    .n_miss,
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

  assign bsy[6] = c_b;

  // ==== texel colour (unpack, premultiply) and weights ===========================================
  localparam int FL = 7;
  logic f_v, f_b;  // valid, busy
  logic [FL:0] fv;  // stage is valid
  logic        f_o;  // result leaves the accumulator
  vg_vpipe #(FL) u_fv (
    .clk,
    .rst_n,
    .ce  (t_ce),
    .vi  (c_vo),
    .vo  (f_v),
    .busy(f_b),
    .v   (fv)
  );
  col_t [3:0] c1, c3;  // unpacked, premultiplied
  tag_t g1t, g2t, g3t;  // tag in the stages
  logic [3:0] l1, l2, l3;  // lanes of the pass
  logic [6:1] la_;  // last pass of the pixel
  logic [6:1] fun;  // unit
  for (genvar i = 0; i < 4; i++) begin : g_pm
    vg_premul u_p (
      .clk,
      .ce(t_ce),
      .en(!cfg[g1t.un].fmt.cs.pre),
      .d (c1[i]),
      .q (c3[i])
    );
  end
  // Elliptical weight exp(-5Q): table and linear interpolation.
  logic        [3:0][ROM_EWA_AW+ROM_EWA_DW-1:0] rom;
  logic        [3:0][           ROM_EWA_AW-1:0] base2;
  logic        [3:0][                     20:0] fr1;
  logic signed [3:0][          ROM_EWA_DW+21:0] sf2;
  logic        [3:0][                UF+UF+1:0] bl2;  // bilinear weights
  logic        [3:0][                   2*UF:0] w3;  // weight of the lane
  logic [UF:0] bfu, bfv, bgu, bgv;  // stage 1: weights of the two columns, the two rows
  // lanes served by this pass: fill lanes count with the final one
  logic [3:0][3:0][CF+2*UF+3:0] p5;  // weight x channel, two clocks; the two top bits are 0
  logic [3:0][2*UF:0] w4, w5;
  logic [3:0][CF+2*UF+3:0] s6, acc;  // sum of the lanes, of the passes
  logic [2*UF+2:0] sw6, sacc;  // the same for the weights
  function automatic logic [CF:0] ch(input col_t c, input int k);
    return k == 0 ? c.r : k == 1 ? c.g : k == 2 ? c.b : c.a;
  endfunction

  for (genvar i = 0; i < 4; i++) begin : g_wl
    for (genvar k = 0; k < 4; k++) begin : g_wc
      vg_mul #(
        .AW(CF + 2),
        .BW(2 * UF + 2),
        .CH(UF + 1)
      ) u_wc (
        .clk,
        .ce(t_ce),
        .a ({1'b0, ch(g3t.fill[i] ? fillc[g3t.un] : c3[i], k)}),
        .b ({1'b0, w3[i]}),
        .p (p5[i][k])
      );
    end
  end

  always_ff @(posedge clk)
    if (t_ce) begin
      bfu <= (UF + 1)'(ctq.w[0][UF-1:0]);
      bfv <= (UF + 1)'(ctq.w[1][UF-1:0]);
      bgu <= (UF + 1)'(1 << UF) - (UF + 1)'(ctq.w[0][UF-1:0]);
      bgv <= (UF + 1)'(1 << UF) - (UF + 1)'(ctq.w[1][UF-1:0]);
      for (int i = 0; i < 4; i++) c1[i] <= unpack(c_q[i], cfg[ctq.un].fmt);
      g1t      <= ctq;
      l1       <= c_lv | (c_fin ? ctq.use_ & ctq.fill : 4'd0);
      la_[1]   <= c_fin && ctq.last;
      fun[1]   <= ctq.un;
      g2t      <= g1t;
      l2       <= l1;
      g3t      <= g2t;
      l3       <= l2;
      la_[6:2] <= la_[5:1];
      fun[6:2] <= fun[5:1];
      for (int i = 0; i < 4; i++) begin
        rom[i] <= ROM_EWA[ctq.w[i][29:21]];
        fr1[i] <= ctq.w[i][20:0];
        base2[i] <= rom[i][ROM_EWA_DW +: ROM_EWA_AW];
        // verilog_format: off
        sf2[i] <= (ROM_EWA_DW+22)'($signed(rom[i][ROM_EWA_DW-1:0])) *
            (ROM_EWA_DW+22)'($signed({1'b0, fr1[i]}));
        // verilog_format: on
        bl2[i] <= (2*UF+2)'(i[0] ? bfu : bgu) * (2*UF+2)'(i[1] ? bfv : bgv);
        // verilog_format: off
        w3[i] <= !l2[i] ? '0 : g2t.k == K_NEAR ? (2*UF+1)'(1) << (2 * UF) :
            g2t.k == K_LIN ? (2*UF+1)'(bl2[i]) :
            (2*UF+1)'($signed({1'b0, base2[i]}) - (ROM_EWA_AW+1)'($signed(sf2[i]) >>> 21));
        // verilog_format: on
        w4[i] <= w3[i];
        w5[i] <= w4[i];
      end
      for (int k = 0; k < 4; k++) begin
        s6[k] <= p5[0][k] + p5[1][k] + p5[2][k] + p5[3][k];
      end
      sw6 <= (2*UF+3)'(w5[0]) + (2*UF+3)'(w5[1]) + (2*UF+3)'(w5[2]) + (2*UF+3)'(w5[3]);
    end

  // ==== accumulate the passes of a pixel, normalise ==============================================
  logic f7;  // a pixel is complete
  logic [3:0][CF+2*UF+3:0] r7, rnd;  // sum of the pixel; .. plus half the weight
  logic [2*UF+2:0] sw7, sw8;  // its weight; .. at least 1
  logic un7, un8;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      acc       <= '0;
      sacc      <= '0;
      {f_o, f7} <= '0;
    end else if (t_ce) begin
      {f_o, f7} <= {f7, fv[6] && la_[6]};
      if (fv[6]) begin
        if (la_[6]) begin
          acc  <= '0;
          sacc <= '0;
        end else begin
          for (int k = 0; k < 4; k++) acc[k] <= acc[k] + s6[k];
          sacc <= sacc + sw6;
        end
      end
    end

  always_ff @(posedge clk)
    if (t_ce) begin
      for (int k = 0; k < 4; k++) begin
        r7[k]  <= acc[k] + s6[k];
        rnd[k] <= sw7 == 0 ? '0 : r7[k] + (CF + 2 * UF + 4)'(sw7 >> 1);
      end
      sw7 <= sacc + sw6;
      sw8 <= sw7 == 0 ? (2 * UF + 3)'(1) : sw7;
      un7 <= fun[6];
      un8 <= un7;
    end

  // The enable drives every register from the unpacking to here, so it is the ready of this cut: a
  // register, with no logic before it.
  logic a7_v, a7_r, a7_un;  // sum in the cut: valid, taken; unit
  logic [     3:0][CF+2*UF+3:0] a7_n;
  logic [2*UF+2:0]              a7_w;
  vg_cut #(
    .W(4 * (CF + 2 * UF + 4) + 2 * UF + 3 + 1)
  ) u_acc (
    .clk,
    .rst_n,
    .vi(f_o),
    .ri(t_ce),
    .d ({rnd, sw8, un8}),
    .vo(a7_v),
    .ro(a7_r),
    .q ({a7_n, a7_w, a7_un})
  );

  logic n_v, n_r, n_un, n_b;
  logic o_v, o_r;  // colour in front of the cut
  col_t             o_q;
  logic [3:0][CF:0] nq;
  logic [3:0] novf, ninx;

  // Elliptical filter: divide by the sum of the weights.  The others have weight 1.0.
  vg_div_bank #(
    .NW (CF + 2 * UF + 4),
    .DW (2 * UF + 3),
    .QW (CF + 1),
    .C  (4),
    .U  (AU),
    .BPS(2)
  ) u_nd (
    .clk,
    .rst_n,
    .vi  (a7_v && any_ewa),
    .ri  (n_r),
    .num (a7_n),
    .den (a7_w),
    .ti  (a7_un),
    .vo  (n_v),
    .ro  (o_r),
    .q   (nq),
    .ovf (novf),
    .inex(ninx),
    .to  (n_un),
    .busy(n_b)
  );

  assign a7_r   = any_ewa ? n_r : o_r;
  assign bsy[7] = f_b || f7 || f_o || a7_v || n_b || vo;
  function automatic chan_t top(input logic [CF:0] a);
    return a > ONE ? ONE : a;
  endfunction
  assign o_v = any_ewa ? n_v : a7_v;
  assign o_q = any_ewa ?
      '{r: top(nq[0]), g: top(nq[1]), b: top(nq[2]), a: top(nq[3])} :
      '{
          r: top((CF + 1)'(a7_n[0] >> (2 * UF))),
          g: top((CF + 1)'(a7_n[1] >> (2 * UF))),
          b: top((CF + 1)'(a7_n[2] >> (2 * UF))),
          a: top((CF + 1)'(a7_n[3] >> (2 * UF)))
      };

  vg_cut #(
    .W(1 + $bits(col_t))
  ) u_out (
    .clk,
    .rst_n,
    .vi(o_v),
    .ri(o_r),
    .d ({any_ewa ? n_un : a7_un, o_q}),
    .vo,
    .ro,
    .q ({uno, q})
  );

  wire unused = &{1'b0, av, gv, jv, fv, f_v, d_b, sc_v[1], sc_r[1], sc_o, sc_x, sv_t, novf, ninx,
      scv, yg.nr, yg.e.ok, yg.e.us, yg.e.vs, w.bu, w.nc};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_go, go |-> busy == 0 && !vi, "a draw starts before the end of the last one")
  `VG_CHK(a_stable, busy != 0 |-> $stable({en, cfg, lvl, m, cache_en}), "a register changes")
  `VG_CHK(a_unit, vi |-> en[un], "a pixel for a unit that is not used")
  `VG_HOLD(a_out, vo, ro, ({uno, q}))
  `VG_BALANCE(a_pixels, ck_px, vi && ri, vo && ro, busy == 0)
  `VG_CHK(a_range, vo |-> col_ok(q), "colour larger than 1.0")
  // coordinates, filter shape
  `VG_CHK(a_w, b_v |-> b_c.w != 0, "denominator is 0")
  `VG_CHK(a_engine, st_go && !st_run |-> e_ri[0], "an engine is still busy")
  `VG_CHK(a_level, i_v && is_ewa[i_s.un] |-> i_s.e.lv == 0 || i_s.e.lv < cfg[i_s.un].levels,
          "a mip level that does not exist")
  `VG_CHK(a_scale, scp_v |-> nu3[SN+1:SN] == 0 && nv3[SN+1:SN] == 0 && dw3 != 0 && dh3 != 0,
          "operands of the divider")
  `VG_CHK(a_scale_q, sc_v[0] |-> sc_v[1] && sc_o == 0, "a scaled coordinate overflows")
  // footprint
  `VG_CHK(a_box, t_v && k0 == K_EWA && !none |-> eu2 - eu1 < 30'sd512 && ev2 - ev1 < 30'sd512,
          "the footprint is too large")
  `VG_CHK(a_first, gv[1] && ew1 && g1.nc != 0 |-> fits((128'(bu1) <<< 24) - 128'(u01) + 128'(HF), OW
                   ) && fits((128'(bv1) <<< 24) - 128'(v01) + 128'(HF), OW),
          "distance to the centre overflows")
  `VG_CHK(a_rows, y_v && !z_r && r_ce && yg.k == K_EWA |-> fits(128'(y_E) + (128'(y_D) <<< 24), EW
                  ) && fits(128'(y_D) + (128'($signed(yg.e.c)) <<< 25), DW1 - 24) && fits(
                  128'(y_X) + (128'($signed(yg.e.b)) <<< 24), DQW), "the quadratic form overflows")
  `VG_CHK(a_rows_n, y_v |-> y_nr != 0, "a row too many")
  `VG_CHK(a_start, y_v && r_ce && yg.k == K_EWA && yg.nc != 0 |-> fits(128'(y_E) >>> 48, 52
                   ) && fits(((128'(yd) <<< 1) + 128'(yd)) + 6 * 128'(ya) + 128'(yq), 52),
          "Q of a row overflows")
  for (genvar i = 0; i < 4; i++) begin : g_ck
    `VG_CHK(a_step, w_step && !w_rend |-> fits(128'($signed(qk[i])) + 128'($signed(sk[i])), 52),
            "Q of a column overflows")
    // texels lie inside of the level, or show the fill colour
    `VG_CHK(a_texel, jv[2] && j2.lv[i] && !f2[i] |-> u2[i] < UW'(lj2.w) && vt2[i>>1] < lj2.h,
            "a texel outside of the image")
    `VG_CHK(a_weight, fv[3] && !l3[i] |-> w3[i] == 0, "weight of an unused lane")
  end
  `VG_CHK(a_period_u, w_act && w.mw != 0 |-> w_cu >= 0 && w_cu < BW'(w.mw),
          "a column outside of the period")
  `VG_CHK(a_period_v, w_act && w.mh != 0 |-> w.cv >= 0 && w.cv < BW'(w.mh),
          "a row outside of the period")
  `VG_CHK(a_one, w_act && !w_ewa |-> w_nc == 9'd1 && w.last, "a pixel with too many jobs")
  // sums of weights and colours
  `VG_CHK(a_sum_w, fv[6] |-> ufits(128'(sacc) + 128'(sw6), 2 * UF + 3), "sum of weights overflows")
  for (genvar k = 0; k < 4; k++) begin : g_ck_c
    `VG_CHK(a_sum_c, fv[6] |-> ufits(128'(acc[k]) + 128'(s6[k]), CF + 2 * UF + 4),
            "sum of colours overflows")
    `VG_CHK(a_round, f7 |-> ufits(128'(r7[k]) + 128'(sw7 >> 1), CF + 2 * UF + 4),
            "rounding overflows")
  end
  `VG_CHK(a_unity, f7 && !is_ewa[un7] |-> sw7 == (2 * UF + 3)'(1) << (2 * UF),
          "weights of a pixel are not 1.0 together")
  `VG_CHK(a_norm, n_v |-> novf == 0, "a colour is larger than its weight")
`endif
endmodule
