//==================================================================================================
// File    : vg_tex.sv
// Project : OpenVG 1.1 accelerator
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

module vg_tex
  import vg_pkg::*;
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
  input logic clk,
  input logic rst_n,
  // control
  input logic                            go,        // registers below are valid; forget old data
  input logic [1:0]                      en,        // units used by this draw (0 image, 1 pattern)
  input tex_t [1:0]                      cfg,       // texture units
  input level_t [1:0][MAX_MIP-1:0]       lvl,       // mip levels
  input logic signed [1:0][8:0][MF+28:0] m,         // surface -> texel matrices, S.MF
  input col_t [1:0]                      fillc,     // tile fill colours, premultiplied
  input logic                            cache_en,  // texture cache on
  // pixels
  input  logic          vi,
  output logic          ri,
  input  logic          un,  // texture unit
  input  logic [XW-1:0] x,   // pixel
  input  logic [XW-1:0] y,
  // memory
  output logic           rq_v,
  input  logic           rq_r,
  output logic [CAW-1:0] rq_a,  // byte address / CLINE
  input  logic           rs_v,
  output logic           rs_r,
  input  logic [CDW-1:0] rs_d,
  // colours, in the order of the pixels
  output logic       vo,
  input  logic       ro,
  output logic       uno,    // texture unit
  output col_t       q,      // premultiplied, encoded as fmt.cs | PRE
  output logic       busy,   // pixels inside
  output logic [3:0] n_hit,  // cache look-ups in this clock
  output logic [3:0] n_miss,
  // SRAM: cache tags (write enable per way)
  output logic [4-1:0][CWAYS-1:0]          ct_we,
  output logic [4-1:0][CSW-1:0]            ct_wa,
  output logic [4-1:0][CAW-1:0]            ct_wd,
  output logic [4-1:0]                     ct_re,
  output logic [4-1:0][CSW-1:0]            ct_ra,
  input  logic [4-1:0][CWAYS-1:0][CAW-1:0] ct_rd,
  // SRAM: cache lines
  output logic [4-1:0]           cd_we,
  output logic [4-1:0][CRAW-1:0] cd_wa,
  output logic [CDW-1:0]         cd_wd,
  output logic [4-1:0]           cd_re,
  output logic [4-1:0][CRAW-1:0] cd_ra,
  input  logic [4-1:0][CDW-1:0]  cd_rd
);

  localparam int CO = UF + 29;  // S.UF coordinate
  localparam int WW = MF + 32;  // S.MF sums
  // filter: nearest, bilinear, elliptical
  typedef enum logic [1:0] { K_NEAR, K_LIN, K_EWA } kind_e;
  // unit uses the elliptical filter
  wire [1:0] is_ewa = {en[1] && cfg[1].quality[1], en[0] && cfg[0].quality[1]};
  wire       any_ewa = |is_ewa;
  // some unit is projective
  wire any_proj = (en[0] && cfg[0].proj) || (en[1] && cfg[1].proj);
  // .. and uses the elliptical filter
  wire        any_pe = (is_ewa[0] && cfg[0].proj) || (is_ewa[1] && cfg[1].proj);
  logic [7:0] bsy;  // busy, one bit per section
  assign busy = bsy != 0;

  // ==== coordinates: (u, v, w) = M * (x + 1/2, y + 1/2, 1) =======================================
  logic       a_ce, a_v, a_b, a1_un, a2_un;  // enable, valid, busy; unit in stages 1, 2
  logic [2:0] av;
  vg_vpipe #(2) u_av (.clk, .rst_n, .ce(a_ce), .vi, .vo(a_v), .busy(a_b), .v(av));
  assign ri = a_ce;
  logic signed [2:0][WW+1:0] pa, pb;  // products with x, y
  logic signed [2:0][WW-1:0] s2;      // u, v, w
  // 2x + 1, 2y + 1
  wire signed [XW+1:0] x2 = $signed({1'b0, x, 1'b1}), y2 = $signed({1'b0, y, 1'b1});

  always_ff @(posedge clk)
    if (a_ce) begin
      for (int r = 0; r < 3; r++) begin
        pa[r] <= (WW+2)'($signed(m[un][3*r])) * (WW+2)'(x2);
        pb[r] <= (WW+2)'($signed(m[un][3*r+1])) * (WW+2)'(y2);
        s2[r] <= WW'(
            ($signed(pa[r]) + $signed(pb[r]) + ((WW+2)'($signed(m[a1_un][3*r+2])) <<< 1)) >>> 1);
      end
      a1_un <= un;
      a2_un <= a1_un;
    end

  // ==== projective divide, floor(u * 2^UF / w); affine units divide by 1.0 =======================
  typedef struct packed {
    logic                 un;
    logic signed [CO-1:0] u, v;
    logic signed [WW-1:0] w;
  } c_t;

  c_t                    a_c, d_c, b_c;  // coordinates: affine; from the divider; the ones used
  logic                  d_v, d_r, d_o, d_b, b_v, b_r;
  logic signed [WW-1:0]  w1;                   // denominator, never 0
  logic [1:0]            dsg, dsq, dov, dinx;  // sign in, sign out, overflow, inexact
  logic [1:0][WW+UF-1:0] dnum;
  logic [1:0][CO-2:0]    dqq;

  // Quotient with sign, rounded down.
  function automatic logic signed [CO-1:0] flr(input logic [CO-2:0] mq, input logic neg, inx, ov);
    return !neg ? $signed({1'b0, mq}) : ov || (&mq) ? -$signed({1'b0, mq}) :
        -$signed({1'b0, mq}) - CO'(inx);
  endfunction

  always_comb begin
    w1 = !cfg[a2_un].proj ? WW'(1) << MF : s2[2] == 0 ? WW'(1) : $signed(s2[2]);
    for (int i = 0; i < 2; i++) begin
      dsg[i] = (s2[i][WW-1] ^ w1[WW-1]) && s2[i] != 0;
      dnum[i] = (WW+UF)'(s2[i][WW-1] ? WW'(-s2[i]) : s2[i]) << UF;
    end
    a_c.un = a2_un;
    a_c.w = w1;
    a_c.u = CO'(satw(128'($signed(s2[0]) >>> (MF - UF)), CO));
    a_c.v = CO'(satw(128'($signed(s2[1]) >>> (MF - UF)), CO));
    d_c.u = flr(dqq[0], dsq[0], dinx[0], dov[0]);
    d_c.v = flr(dqq[1], dsq[1], dinx[1], dov[1]);
  end

  vg_div_bank #(.NW(WW+UF), .DW(WW), .QW(CO-1), .C(2), .T(WW+3), .U(PU), .BPS(2)) u_pd (
    .clk,
    .rst_n,
    .vi   (a_v && any_proj),
    .ri   (d_r),
    .num  (dnum),
    .den  (w1[WW-1] ? WW'(-w1) : w1),
    .ti   ({dsg, a2_un, w1}),
    .vo   (d_v),
    .ro   (d_o),
    .q    (dqq),
    .ovf  (dov),
    .inex (dinx),
    .to   ({dsq, d_c.un, d_c.w}),
    .busy (d_b)
  );

  assign b_v = any_proj ? d_v : a_v;
  assign b_c = any_proj ? d_c : a_c;
  assign d_o = b_r;
  assign a_ce = !a_v || (any_proj ? d_r : b_r);
  assign bsy[0] = a_b || d_b;

  // ==== EWA shape: once per draw, or per pixel when a texture is projective ======================
  ewa_t [1:0]    ew;                      // shapes of affine textures
  logic [1:0]    ew_need;                 // still to be computed
  ewa_t [EU-1:0] ee;                      // results of the engines
  logic [EU-1:0] e_vi, e_ri, e_vo, e_ro;  // handshakes of the engines
  c_t [EU-1:0]   e_c;                     // pixel in the engine
  localparam int EPW = EU > 1 ? $clog2(EU) : 1;
  logic [EPW-1:0] ewp, erp;                      // engine for the next pixel, with the oldest pixel
  wire            st_u = !ew_need[0];               // unit of the per-draw computation
  wire            st_go = ew_need != 0 && !any_pe;  // a per-draw computation is due
  logic           st_run;                           // .. is running
  c_t             e_in;                             // input of the engines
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
      .vi     (e_vi[i]),
      .ri     (e_ri[i]),
      .byp    (!is_ewa[e_in.un]),
      .proj   (cfg[e_in.un].proj),
      .dm ({m[e_in.un][4][MF+14:0], m[e_in.un][1][MF+14:0], m[e_in.un][3][MF+14:0],
          m[e_in.un][0][MF+14:0]}),
      .pm     ({m[e_in.un][7][MF+14:0], m[e_in.un][6][MF+14:0]}),
      .u      (e_in.u),
      .v      (e_in.v),
      .w      (e_in.w),
      .levels (cfg[iu].levels),
      .lvl    (lvl[iu]),
      .vo     (e_vo[i]),
      .ro     (e_ro[i]),
      .e      (ee[i])
    );

    always_ff @(posedge clk)
      if (e_vi[i] && e_ri[i]) e_c[i] <= e_in;
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      ew_need <= '0;
      st_run <= 1'b0;
      ewp <= '0;
      erp <= '0;
    end else begin
      if (go) ew_need <= is_ewa;  // is_ewa is stable at go
      else if (any_pe) ew_need <= '0;
      if (st_go && !st_run) st_run <= 1'b1;
      if (st_run && e_vo[0]) begin
        st_run <= 1'b0;
        ew_need[st_u] <= 1'b0;
      end
      if (any_pe && b_v && b_r) ewp <= einc(ewp);
      if (any_pe && e_vo[erp] && e_ro[erp]) erp <= einc(erp);
    end

  always_ff @(posedge clk)
    if (st_run && e_vo[0]) ew[st_u] <= ee[0];

  // Pixel with its filter shape; i_e: from an engine, i_s: the one used.
  typedef struct packed { logic un; logic signed [CO-1:0] u, v; ewa_t e; } i_t;
  i_t   i_s, i_e;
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
    for (int i = 0; i < EU; i++)
      if (!e_ri[i]) e_any = 1'b1;
  end

  assign bsy[1] = e_any;

  // ==== scale to the mip level: U0 = u * w[lv] / w[0] ============================================
  localparam int SW = CO + 8;  // S.24
  // u, v: S.24 for EWA, else S.UF
  typedef struct packed { logic un; logic signed [SW-1:0] u, v; ewa_t e; } s_t;
  // some pixel may need scaling
  wire any_sc = any_pe || (is_ewa[0] && ew[0].lv != 0) || (is_ewa[1] && ew[1].lv != 0);
  // t_n: not scaled, t_d: from the dividers, t_s: the one used
  s_t            t_n, t_d, t_s;
  logic [SW-1:0] mu, mv;  // |u|, |v|
  logic [1:0]    ssg, ssq, sc_v, sc_r, sc_b, sc_o, sc_x;
  logic [SW-2:0] squ, sqv;
  logic          t_v, t_r;  // t_s valid, ready
  // elliptical filter; .. on a smaller mip level
  wire                 i_ew = is_ewa[i_s.un], i_lv = i_ew && i_s.e.lv != 0;
  wire signed [SW-1:0] iu8 = i_ew ? SW'($signed(i_s.u)) <<< 8 : SW'($signed(i_s.u)),
      iv8 = i_ew ? SW'($signed(i_s.v)) <<< 8 : SW'($signed(i_s.v));
  // level 0, level used
  wire level_t l0 = lvl[i_s.un][0], ln = lvl[i_s.un][i_s.e.lv];
  assign mu = iu8 < 0 ? -iu8 : iu8;
  assign mv = iv8 < 0 ? -iv8 : iv8;
  assign ssg = {iv8 < 0, iu8 < 0};

  vg_div_bank #(.NW(SW+XW), .DW(XW), .QW(SW-1), .T(3 + $bits(ewa_t)), .U(SU), .BPS(2)) u_su (
    .clk,
    .rst_n,
    .vi   (i_v && any_sc),
    .ri   (sc_r[0]),
    .num  ((SW+XW)'(mu) * (SW+XW)'(i_lv ? ln.w : XW'(1))),
    .den  (i_lv ? l0.w : XW'(1)),
    .ti   ({ssg, i_s.un, i_s.e}),
    .vo   (sc_v[0]),
    .ro   (t_r),
    .q    (squ),
    .ovf  (sc_o[0]),
    .inex (sc_x[0]),
    .to   ({ssq, t_d.un, t_d.e}),
    .busy (sc_b[0])
  );

  logic sv_t;

  vg_div_bank #(.NW(SW+XW), .DW(XW), .QW(SW-1), .U(SU), .BPS(2)) u_sv (
    .clk,
    .rst_n,
    .vi   (i_v && any_sc),
    .ri   (sc_r[1]),
    .num  ((SW+XW)'(mv) * (SW+XW)'(i_lv ? ln.h : XW'(1))),
    .den  (i_lv ? l0.h : XW'(1)),
    .ti   (1'b0),
    .vo   (sc_v[1]),
    .ro   (t_r),
    .q    (sqv),
    .ovf  (sc_o[1]),
    .inex (sc_x[1]),
    .to   (sv_t),
    .busy (sc_b[1])
  );

  assign t_d.u = ssq[0] ? -$signed({1'b0, squ}) : $signed({1'b0, squ});
  assign t_d.v = ssq[1] ? -$signed({1'b0, sqv}) : $signed({1'b0, sqv});
  assign t_n = '{un: i_s.un, u: iu8, v: iv8, e: i_s.e};
  assign t_s = any_sc ? t_d : t_n;
  assign t_v = any_sc ? sc_v[0] : i_v;
  assign i_r = any_sc ? sc_r[0] : t_r;
  assign bsy[2] = |sc_b;

  // ==== footprint: base texel, rows, columns, start values of the quadratic form =================
  localparam int BW                 = 30, OW = 34, EW = 104, DW1 = 96, DQW = 72;
  localparam int MOD_LAT            = BW / 2 + 2, GL = MOD_LAT + 1;  // stages of this section
  localparam logic signed [SW:0] HF = (SW+1)'(1) <<< 23;

  typedef struct packed {
    logic          un;
    kind_e         k;
    logic [UF-1:0] fu, fv;
    logic [8:0]    nc, nr;
    ewa_t          e;
  } g_t;

  logic        g_ce, g_v, g_b;  // enable, valid, busy
  logic [GL:0] gv;
  vg_vpipe #(GL) u_gv (.clk, .rst_n, .ce(g_ce), .vi(t_v), .vo(g_v), .busy(g_b), .v(gv));
  assign t_r = g_ce;
  assign bsy[3] = g_b;
  g_t                   g1, gz;              // first and last stage of the section
  logic signed [BW-1:0] bu1, bv1, mbu, mbv;  // base texel; after the modulo
  logic signed [SW-1:0] u01, v01;
  logic                 ew1;
  // filter of the pixel
  wire kind_e k0 = cfg[t_s.un].quality == 0 ? K_NEAR : cfg[t_s.un].quality == 1 ? K_LIN : K_EWA;
  wire signed [SW:0] usx = (SW+1)'(t_s.e.us) <<< (24 - EF), vsx = (SW+1)'(t_s.e.vs) <<< (24 - EF);
  wire signed [SW:0] tu = (SW+1)'(t_s.u), tv = (SW+1)'(t_s.v);
  // bilinear
  wire signed [SW:0] ul = tu - (SW+1)'(1 << (UF - 1)), vl = tv - (SW+1)'(1 << (UF - 1));
  // ellipse: columns eu1 .. eu2 - 1, rows ev1 .. ev2 - 1
  wire signed [BW-1:0] eu1 = BW'((tu - usx + HF) >>> 24), eu2 = BW'((tu + usx + HF) >>> 24);
  wire signed [BW-1:0] ev1 = BW'((tv - vsx + HF) >>> 24), ev2 = BW'((tv + vsx + HF) >>> 24);
  wire                 none = !t_s.e.ok || eu2 <= eu1 || ev2 <= ev1;  // footprint is empty

  always_ff @(posedge clk)
    if (g_ce) begin
      g1.un <= t_s.un;
      g1.k <= k0;
      g1.e <= t_s.e;
      ew1 <= k0 == K_EWA;
      g1.fu <= ul[UF-1:0];
      g1.fv <= vl[UF-1:0];
      g1.nc <= k0 != K_EWA ? 9'd1 : none ? '0 : 9'(eu2 - eu1);
      g1.nr <= k0 != K_EWA || none ? 9'd1 : 9'(ev2 - ev1);
      bu1 <= k0 == K_EWA ? eu1 : BW'((k0 == K_LIN ? ul : tu) >>> UF);
      bv1 <= k0 == K_EWA ? ev1 : BW'((k0 == K_LIN ? vl : tv) >>> UF);
      u01 <= t_s.u;
      v01 <= t_s.v;
    end

  wire tex_t   gc1 = cfg[g1.un];
  wire level_t gl1 = lvl[g1.un][ew1 ? g1.e.lv : 4'd0];
  // period of repeat and reflect, in texels
  wire [15:0] mw = gc1.tiling[0] ? {gl1.w, 1'b0} : {1'b0, gl1.w},
      mh = gc1.tiling[0] ? {gl1.h, 1'b0} : {1'b0, gl1.h};
  vg_mod #(.NW(BW), .DW(16)) u_mu (.clk, .ce(g_ce), .byp(!gc1.tiling[1]), .a(bu1), .m(mw), .r(mbu));
  vg_mod #(.NW(BW), .DW(16)) u_mv (.clk, .ce(g_ce), .byp(!gc1.tiling[1]), .a(bv1), .m(mh), .r(mbv));
  vg_dly #(.W($bits(g_t)), .N(MOD_LAT)) u_gd (.clk, .rst_n, .ce(g_ce), .d(g1), .q(gz));
  // Q(U,V) = A U^2 + B U V + C V^2 at the first texel; forward differences for the rows
  logic signed [OW-1:0]   U2, V2, U3, V3;
  logic signed [2*OW-1:0] uu3, uv3, vv3;
  logic signed [OW+1:0]   uh3, vh3;
  ewa_t                   e2, e3;
  logic signed [EW-1:0]   q4a, q4b, q4c, q5, qz;
  logic signed [DW1-25:0] d4a, d4b, d5, dz;
  logic signed [DQW-1:0]  x4a, x4b, x5, xz;

  always_ff @(posedge clk)
    if (g_ce) begin
      U2 <= OW'(((SW+1)'(bu1) <<< 24) - (SW+1)'(u01) + HF);
      V2 <= OW'(((SW+1)'(bv1) <<< 24) - (SW+1)'(v01) + HF);
      e2 <= g1.e;
      uu3 <= (2*OW)'(U2) * (2*OW)'(U2);
      uv3 <= (2*OW)'(U2) * (2*OW)'(V2);
      vv3 <= (2*OW)'(V2) * (2*OW)'(V2);
      uh3 <= ((OW+2)'(U2) <<< 1) + (OW+2)'(1 << 24);
      vh3 <= ((OW+2)'(V2) <<< 1) + (OW+2)'(1 << 24);
      U3 <= U2;
      V3 <= V2;
      e3 <= e2;
      q4a <= EW'(uu3) * EW'(e3.a);
      q4b <= EW'(uv3) * EW'(e3.b);
      q4c <= EW'(vv3) * EW'(e3.c);
      d4a <= (DW1-24)'(vh3) * (DW1-24)'(e3.c);
      d4b <= (DW1-24)'(U3) * (DW1-24)'(e3.b);
      x4a <= DQW'(uh3) * DQW'(e3.a);
      x4b <= DQW'(V3) * DQW'(e3.b);
      q5 <= q4a + q4b + q4c;
      d5 <= d4a + d4b;
      x5 <= x4a + x4b;
    end

  vg_dly #(.W(EW + DW1 - 24 + DQW), .N(GL - 5)) u_qd (
    .clk,
    .rst_n,
    .ce (g_ce),
    .d  ({q5, d5, x5}),
    .q  ({qz, dz, xz})
  );

  // ==== walk the footprint =======================================================================
  typedef struct packed {
    logic                 un;
    kind_e                k;
    logic                 last;
    logic [3:0]           lv;  // lanes used
    logic [3:0]           lod;
    logic signed [BW-1:0] cu, cv;
    logic [15:0]          mw, mh;  // repeat period, 0 when not periodic
    logic [3:0][29:0]     w;       // EWA: Q per lane; bilinear: fu, fv in lane 0
  } j_t;

  localparam logic signed [51:0] Q1 = 52'sd1 <<< 30;
  logic                    w_act;             // w is valid
  g_t                      w;                 // pixel being walked
  logic signed [BW-1:0]    w_bu, w_cu, w_cv;  // first column; current column, row
  logic signed [EW-1:0]    w_E;               // Q at the start of the next row
  logic signed [DW1-25:0]  w_D;               // .. its step from row to row
  logic signed [DQW-1:0]   w_X;               // .. step along the next row
  logic signed [51:0]      w_Q, w_DQ;         // Q at the current texel, step to the next
  logic [8:0]              w_nc, w_nr;        // columns, rows left
  logic [15:0]             w_mw, w_mh;        // repeat periods
  j_t                      j0;                // job of this clock
  logic                    j_ce;              // address stages advance
  logic signed [3:0][51:0] qk;                // Q of four neighbours
  logic [3:0]              in;                // .. inside the ellipse
  // Next texel; jumps to 0 at the end of the period.
  function automatic logic signed [BW-1:0] inc(input logic signed [BW-1:0] c, input logic [15:0] p);
    return p != 0 && c + 1'b1 == BW'($signed({1'b0, p})) ? '0 : c + 1'b1;
  endfunction
  wire signed [51:0] w_A = 52'(w.e.a);
  wire signed [51:0] dq3 = w_DQ + (w_A <<< 2) + (w_A <<< 1);

  always_comb begin
    qk[0] = w_Q;
    qk[1] = w_Q + w_DQ;
    qk[2] = w_Q + (w_DQ <<< 1) + (w_A <<< 1);
    qk[3] = w_Q + (w_DQ <<< 1) + w_DQ + (w_A <<< 2) + (w_A <<< 1);
    for (int i = 0; i < 4; i++) in[i] = 9'(i) < w_nc && $signed(qk[i]) >= 0 && $signed(qk[i]) < Q1;
  end

  wire w_ewa = w.k == K_EWA;
  // rest of the row is outside
  wire w_rend = !w_ewa || w_nc <= 9'd4 || ($signed(qk[3]) >= Q1 && dq3 >= 0);
  wire w_last = w_rend && w_nr == 9'd1;                  // last job of the pixel
  wire w_emit = w_act && (!w_ewa || in != 0 || w_last);  // the job is sent; empty ones are left out
  wire w_step = w_act && (!w_emit || j_ce);              // go on to the next job
  wire w_free = !w_act || (w_step && w_last);            // take the next pixel
  assign g_ce = !g_v || w_free;
  wire tex_t   gcz = cfg[gz.un];
  wire level_t glz = lvl[gz.un][gz.k == K_EWA ? gz.e.lv : 4'd0];

  always_comb begin
    j0 = '0;
    j0.un = w.un;
    j0.k = w.k;
    j0.last = w_last;
    j0.lod = w_ewa ? w.e.lv : 4'd0;
    j0.cu = w_cu;
    j0.cv = w_cv;
    j0.mw = w_mw;
    j0.mh = w_mh;
    unique case (w.k)
      K_NEAR: j0.lv = 4'b0001;
      K_LIN: begin
        j0.lv = {w.fu != 0 && w.fv != 0, w.fv != 0, w.fu != 0, 1'b1};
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
    else if (w_free) w_act <= g_v;

  always_ff @(posedge clk)
    if (w_free) begin
      w <= gz;
      w_bu <= mbu;
      w_cu <= mbu;
      w_cv <= mbv;
      w_nc <= gz.nc;
      w_nr <= gz.nr;
      w_mw <= !gcz.tiling[1] ? '0 : gcz.tiling[0] ? {glz.w, 1'b0} : {1'b0, glz.w};
      w_mh <= !gcz.tiling[1] ? '0 : gcz.tiling[0] ? {glz.h, 1'b0} : {1'b0, glz.h};
      w_Q <= 52'(qz >>> 48);
      w_DQ <= 52'(xz >>> 24);
      w_E <= qz + (EW'(dz) <<< 24);
      w_D <= dz + ((DW1-24)'(gz.e.c) <<< 25);
      w_X <= xz + (DQW'(gz.e.b) <<< 24);
    end else if (w_step) begin
      if (w_rend) begin
        w_nr <= w_nr - 1'b1;
        w_nc <= w.nc;
        w_cu <= w_bu;
        w_cv <= inc(w_cv, w_mh);
        w_Q <= 52'(w_E >>> 48);
        w_DQ <= 52'(w_X >>> 24);
        w_E <= w_E + (EW'(w_D) <<< 24);
        w_D <= w_D + ((DW1-24)'(w.e.c) <<< 25);
        w_X <= w_X + (DQW'(w.e.b) <<< 24);
      end else begin
        w_nc <= w_nc - 9'd4;
        w_cu <= inc(inc(inc(inc(w_cu, w_mw), w_mw), w_mw), w_mw);
        w_Q <= w_Q + (w_DQ <<< 2) + (w_A <<< 3) + (w_A <<< 2);
        w_DQ <= w_DQ + (w_A <<< 3);
      end
    end

  assign bsy[4] = w_act;

  // ==== lanes: wrap, row address, bit address ====================================================
  localparam int UW = 24;  // texel position including the image offset

  typedef struct packed {
    logic             un;
    kind_e            k;
    logic             last;
    logic [3:0]       use_, fill;  // lanes used; lanes that show the fill colour
    logic [3:0][29:0] w;
  } tag_t;

  logic [4:0] jv;
  logic       jvo, jb, c_ri;
  vg_vpipe #(4) u_jv (.clk, .rst_n, .ce(j_ce), .vi(w_emit), .vo(jvo), .busy(jb), .v(jv));
  assign j_ce = !jvo || c_ri;
  assign bsy[5] = jb;
  j_t                        j1, j2, j3, j4;  // job in the stages
  logic signed [3:0][BW-1:0] u1;              // 1: lane positions
  logic signed [1:0][BW-1:0] v1;
  logic [3:0][UW-1:0]        u2, u3;  // 2: after tiling; 3: + image offset
  logic [1:0][XW-1:0]        vt2, vt3, vt4;
  logic [3:0]                f2, f3, f4;  // lane shows the fill colour
  logic [1:0][31:0]          ra3;         // 3: row address
  logic [3:0][CAW-1:0]       la4;         // line, bit offset in the line
  logic [3:0][COW-1:0]       lo4;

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

  wire level_t      lj1 = lvl[j1.un][j1.lod], lj2 = lvl[j2.un][j2.lod];
  logic [3:0][XW:0] wu;
  logic [1:0][XW:0] wv;

  always_comb begin
    for (int i = 0; i < 4; i++) wu[i] = wrap(u1[i], cfg[j1.un].tiling, lj1.w);
    for (int i = 0; i < 2; i++) wv[i] = wrap(v1[i], cfg[j1.un].tiling, lj1.h);
  end

  logic [3:0][34:0] ba;  // bit address of each texel
  always_comb
    for (int i = 0; i < 4; i++)
      ba[i] = {ra3[i >> 1], 3'b000} + (35'(u3[i]) << cfg[j3.un].fmt.l2bpp);

  always_ff @(posedge clk)
    if (j_ce) begin
      // lanes 0..3: a run of 4 texels (EWA) or a 2 x 2 block
      j1 <= j0;
      u1[0] <= j0.cu;
      v1[0] <= j0.cv;
      u1[1] <= inc(j0.cu, j0.mw);
      u1[2] <= j0.k == K_EWA ? inc(inc(j0.cu, j0.mw), j0.mw) : j0.cu;
      u1[3] <= j0.k == K_EWA ? inc(inc(inc(j0.cu, j0.mw), j0.mw), j0.mw) : inc(j0.cu, j0.mw);
      v1[1] <= j0.k == K_EWA ? j0.cv : inc(j0.cv, j0.mh);
      j2 <= j1;
      for (int i = 0; i < 4; i++) begin
        u2[i] <= UW'(wu[i][XW-1:0]);
        f2[i] <= wu[i][XW] || wv[i >> 1][XW];
      end
      for (int i = 0; i < 2; i++) vt2[i] <= wv[i][XW-1:0];
      j3 <= j2;
      f3 <= f2;
      vt3 <= vt2;
      for (int i = 0; i < 4; i++) u3[i] <= u2[i] + (j2.lod == 0 ? UW'(cfg[j2.un].orgx) : '0);
      for (int i = 0; i < 2; i++) ra3[i] <= lj2.addr + 32'(vt2[i]) * lj2.stride;
      j4 <= j3;
      f4 <= f3;
      vt4 <= vt3;
      for (int i = 0; i < 4; i++) begin
        la4[i] <= ba[i][34:COW];
        lo4[i] <= ba[i][COW-1:0];
      end
    end

  // ==== cache ====================================================================================
  // Neighbouring rows and neighbouring lines use different banks, so a footprint of 4 x 1
  // or 2 x 2 texels never conflicts.  Row bits are mixed into the set index because rows
  // of an image are usually a power of two apart.
  logic [3:0][2:0]     cb;                      // bank
  logic [3:0][CSW-1:0] cs;                      // set
  tag_t                ct, ctq;                 // tag into and out of the cache
  logic                c_vo, t_ce, c_fin, c_b;  // output valid, taken, last pass; busy
  logic [3:0]          c_lv;                    // lanes of this pass
  logic [3:0][31:0]    c_q;                     // texels

  always_comb begin
    for (int i = 0; i < 4; i++) begin
      cb[i] = {1'b0, vt4[i >> 1][0], la4[i][0]};
      for (int b = 0; b < CSW; b++) cs[i][b] = la4[i][1 + b] ^ vt4[i >> 1][CSW - b];
    end
    ct = '{un: j4.un, k: j4.k, last: j4.last, use_: j4.lv, fill: f4, w: j4.w};
  end

  vg_cache #(
    .LANES (4),
    .BW    (2),
    .SW    (CSW),
    .WAYS  (CWAYS),
    .LINE  (CLINE),
    .DEPTH (128),
    .T     ($bits(tag_t))
  ) u_c (
    .clk,
    .rst_n,
    .inval  (go),
    .enable (cache_en),
    .vi     (jvo),
    .ri     (c_ri),
    .lv     (j4.lv & ~f4),
    .la     (la4),
    .lb     (cb),
    .ls     (cs),
    .lo     (lo4),
    .ti     (ct),
    .rq_v,
    .rq_r,
    .rq_a,
    .rs_v,
    .rs_r,
    .rs_d,
    .vo     (c_vo),
    .ro     (t_ce),
    .lvo    (c_lv),
    .q      (c_q),
    .fin    (c_fin),
    .to     (ctq),
    .busy   (c_b),
    .n_hit,
    .n_miss,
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

  assign bsy[6] = c_b;

  // ==== texel colour (unpack, premultiply) and weights ===========================================
  localparam int FL = 6;
  logic        f_v, f_b;  // valid, busy
  logic [FL:0] fv;        // stage is valid
  logic        f_o;       // result leaves the accumulator
  vg_vpipe #(FL) u_fv (.clk, .rst_n, .ce(t_ce), .vi(c_vo), .vo(f_v), .busy(f_b), .v(fv));
  col_t [3:0] c1, c3;         // unpacked, premultiplied
  tag_t       g1t, g2t, g3t;  // tag in the stages
  logic [3:0] l1, l2, l3;     // lanes of the pass
  logic [5:1] la_;            // last pass of the pixel
  logic [5:1] fun;            // unit
  for (genvar i = 0; i < 4; i++) begin : g_pm
    vg_premul u_p (.clk, .ce(t_ce), .en(!cfg[g1t.un].fmt.cs.pre), .d(c1[i]), .q(c3[i]));
  end
  // Elliptical weight exp(-5Q): table and linear interpolation.
  logic [3:0][ROM_EWA_AW+ROM_EWA_DW-1:0] rom;
  logic [3:0][ROM_EWA_AW-1:0]            base2;
  logic [3:0][20:0]                      fr1;
  logic signed [3:0][ROM_EWA_DW+21:0]    sf2;
  logic [3:0][UF+UF+1:0]                 bl2;  // bilinear weights
  logic [3:0][2*UF:0]                    w3;   // weight of the lane
  wire [UF:0] bfu = (UF+1)'(g1t.w[0][UF-1:0]), bfv = (UF+1)'(g1t.w[1][UF-1:0]),
      bgu = (UF+1)'(1 << UF) - bfu, bgv = (UF+1)'(1 << UF) - bfv;
  // lanes served by this pass: fill lanes count with the final one
  logic [3:0][3:0][CF+2*UF+1:0] p4;  // weight x channel
  logic [3:0][2*UF:0]           w4;
  logic [3:0][CF+2*UF+3:0]      s5, acc;    // sum of the lanes, of the passes
  logic [2*UF+2:0]              sw5, sacc;  // the same for the weights
  function automatic logic [CF:0] ch(input col_t c, input int k);
    return k == 0 ? c.r : k == 1 ? c.g : k == 2 ? c.b : c.a;
  endfunction

  always_ff @(posedge clk)
    if (t_ce) begin
      for (int i = 0; i < 4; i++) c1[i] <= unpack(c_q[i], cfg[ctq.un].fmt);
      g1t <= ctq;
      l1 <= c_lv | (c_fin ? ctq.use_ & ctq.fill : 4'd0);
      la_[1] <= c_fin && ctq.last;
      fun[1] <= ctq.un;
      g2t <= g1t;
      l2 <= l1;
      g3t <= g2t;
      l3 <= l2;
      la_[5:2] <= la_[4:1];
      fun[5:2] <= fun[4:1];
      for (int i = 0; i < 4; i++) begin
        rom[i] <= ROM_EWA[ctq.w[i][29:21]];
        fr1[i] <= ctq.w[i][20:0];
        base2[i] <= rom[i][ROM_EWA_DW +: ROM_EWA_AW];
        sf2[i] <= (ROM_EWA_DW+22)'($signed(rom[i][ROM_EWA_DW-1:0])) *
            (ROM_EWA_DW+22)'($signed({1'b0, fr1[i]}));
        bl2[i] <= (2*UF+2)'(i[0] ? bfu : bgu) * (2*UF+2)'(i[1] ? bfv : bgv);
        w3[i] <= !l2[i] ? '0 : g2t.k == K_NEAR ? (2*UF+1)'(1) << (2 * UF) :
            g2t.k == K_LIN ? (2*UF+1)'(bl2[i]) :
            (2*UF+1)'($signed({1'b0, base2[i]}) - (ROM_EWA_AW+1)'($signed(sf2[i]) >>> 21));
        w4[i] <= w3[i];
        for (int k = 0; k < 4; k++)
          p4[i][k] <=
              (CF+2*UF+2)'(ch(g3t.fill[i] ? fillc[g3t.un] : c3[i], k)) * (CF+2*UF+2)'(w3[i]);
      end
      for (int k = 0; k < 4; k++)
        s5[k] <= (CF+2*UF+4)'(p4[0][k]) + (CF+2*UF+4)'(p4[1][k]) + (CF+2*UF+4)'(p4[2][k]) +
            (CF+2*UF+4)'(p4[3][k]);
      sw5 <= (2*UF+3)'(w4[0]) + (2*UF+3)'(w4[1]) + (2*UF+3)'(w4[2]) + (2*UF+3)'(w4[3]);
    end

  // ==== accumulate the passes of a pixel, normalise ==============================================
  logic [3:0][CF+2*UF+3:0] r6;   // sum of the pixel
  logic [2*UF+2:0]         sw6;  // its weight
  logic                    un6;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      acc <= '0;
      sacc <= '0;
      f_o <= 1'b0;
    end else if (t_ce) begin
      f_o <= fv[5] && la_[5];
      if (fv[5]) begin
        if (la_[5]) begin
          acc <= '0;
          sacc <= '0;
        end else begin
          for (int k = 0; k < 4; k++) acc[k] <= acc[k] + s5[k];
          sacc <= sacc + sw5;
        end
      end
    end

  always_ff @(posedge clk)
    if (t_ce) begin
      for (int k = 0; k < 4; k++) r6[k] <= acc[k] + s5[k];
      sw6 <= sacc + sw5;
      un6 <= fun[5];
    end

  logic                    n_v, n_r, n_un, n_b;
  logic [3:0][CF+2*UF+3:0] rnd;  // sum + half the weight
  logic [3:0][CF:0]        nq;
  logic [3:0]              novf, ninx;
  always_comb
    for (int k = 0; k < 4; k++) rnd[k] = sw6 == 0 ? '0 : r6[k] + (CF+2*UF+4)'(sw6 >> 1);

  // Elliptical filter: divide by the sum of the weights.  The others have weight 1.0.
  vg_div_bank #(.NW(CF+2*UF+4), .DW(2*UF+3), .QW(CF+1), .C(4), .U(AU), .BPS(2)) u_nd (
    .clk,
    .rst_n,
    .vi   (f_o && any_ewa),
    .ri   (n_r),
    .num  (rnd),
    .den  (sw6 == 0 ? (2*UF+3)'(1) : sw6),
    .ti   (un6),
    .vo   (n_v),
    .ro,
    .q    (nq),
    .ovf  (novf),
    .inex (ninx),
    .to   (n_un),
    .busy (n_b)
  );

  assign t_ce = !f_o || (any_ewa ? n_r : ro);
  assign bsy[7] = f_b || f_o || n_b;
  function automatic chan_t top(input logic [CF:0] a);
    return a > ONE ? ONE : a;
  endfunction
  assign vo = any_ewa ? n_v : f_o;
  assign uno = any_ewa ? n_un : un6;
  assign q = any_ewa ? '{r: top(nq[0]), g: top(nq[1]), b: top(nq[2]), a: top(nq[3])} :
      '{r: top((CF+1)'(rnd[0] >> (2*UF))), g: top((CF+1)'(rnd[1] >> (2*UF))),
      b: top((CF+1)'(rnd[2] >> (2*UF))), a: top((CF+1)'(rnd[3] >> (2*UF)))};
  wire unused =
      &{1'b0, av, gv, jv, fv, f_v, d_b, sc_v[1], sc_r[1], sc_o, sc_x, sv_t, novf, ninx, w.nr};
endmodule
