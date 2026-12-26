//==================================================================================================
// File    : vg_grad.sv
// Project : Tessara-VG
// Module  : vg_grad
// Purpose : Gradient position and filter width
// Used by : vg_shade in vg_pixel.sv
// C model : grad_linear(), grad_radial() in sw/cmodel/vg_core.c
//
// Linear gradients produce one position per clock.  Radial gradients need two roots and two
// divisions per pixel; they run on banks of iterative units (about one pixel per 20 / RU clocks).
//
// Radial: with p the position, f the focus and d = p - f, both relative to the circle,
//   cr = p x f,  q = d.d - cr^2,  s = sqrt(q),  g = (f.d + s) * gd
// and rho = length of the gradient of g.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_grad
  import vg_pkg::*, vg_rom_pkg::*;
#(
  parameter int RU = 10  // iterative units per root
) (
  // clock and reset
  input  logic                           clk,
  input  logic                           rst_n,
  // state of the draw
  input  logic                           radial,
  input  logic signed [    5:0][MF+28:0] gm,      // GX GY G0 GHX GHY GH0, S.MF
  input  logic signed [   31:0]          rho_l,   // linear: filter width, S.GF
  input  logic signed [ RF+1:0]          fx,      // focus, S.RF
  input  logic signed [ RF+1:0]          fy,
  input  logic signed [RF+10:0]          gd,      // 1 / (1 - fx^2 - fy^2), S.RF
  // pixels
  input  logic                           vi,
  output logic                           ri,
  input  logic        [ XW-1:0]          x,
  input  logic        [ XW-1:0]          y,
  // position and filter width, S.GF
  output logic                           vo,
  input  logic                           ro,
  output logic signed [GF+31:0]          g,
  output logic signed [GF+33:0]          rho,
  output logic                           busy     // pixels inside
);

  localparam int S  = MF - RF;
  localparam int PW = RF + 17, DW = PW + 1;  // position; position minus focus
  localparam int KW = MF + 15 - S;           // matrix element, S.RF
  localparam int CW = PW + 4;                // cross product, S.RF
  localparam int NW = 2 * RF + 40;           // S.2RF
  localparam int TQ = RF + 19;               // quotient magnitude
  localparam int SR = 32 + (NW - 63) / 2;    // root bits

  // values that depend on the draw only
  // gx, gy: matrix, S.RF; gc = g x f; fc = g . f
  logic signed [1:0][KW-1:0] gx, gy;
  logic signed [1:0][KW+3:0] gc, fc;

  logic signed [1:0][KW+RF+1:0] gxy, gyx, gxx, gyy;  // products

  always_ff @(posedge clk)
    for (int i = 0; i < 2; i++) begin
      gx[i]  <= KW'($signed(gm[i]) >>> S);
      gy[i]  <= KW'($signed(gm[3+i]) >>> S);
      gxy[i] <= (KW + RF + 2)'($signed(gx[i])) * (KW + RF + 2)'(fy);
      gyx[i] <= (KW + RF + 2)'($signed(gy[i])) * (KW + RF + 2)'(fx);
      gxx[i] <= (KW + RF + 2)'($signed(gx[i])) * (KW + RF + 2)'(fx);
      gyy[i] <= (KW + RF + 2)'($signed(gy[i])) * (KW + RF + 2)'(fy);
      gc[i]  <= (KW + 4)'((90'($signed(gxy[i])) - 90'($signed(gyx[i]))) >>> RF);
      fc[i]  <= (KW + 4)'((90'($signed(gxx[i])) + 90'($signed(gyy[i]))) >>> RF);
    end

  // ---- 1..2: v = (g0 * (2x+1) + g1 * (2y+1) + 2 * g2) for both rows -----------------------------
  localparam int VX = MF + 34;
  logic       ce;  // stages 1..9 advance
  logic [2:0] v;  // stages 1, 2 valid
  logic [7:0] vr;  // stages 3..9 valid
  logic pbusy, rbusy, pv2, pvo;  // busy; valid after stage 2, after stage 9
  vg_vpipe #(2) u_v (
    .clk,
    .rst_n,
    .ce,
    .vi,
    .vo  (pv2),
    .busy(pbusy),
    .v
  );
  // radial only
  vg_vpipe #(7) u_vr (
    .clk,
    .rst_n,
    .ce,
    .vi  (pv2 && radial),
    .vo  (pvo),
    .busy(rbusy),
    .v   (vr)
  );
  assign ri = ce;
  // 2x + 1, 2y + 1
  wire signed [XW+1:0] x2 = $signed({1'b0, x, 1'b1}), y2 = $signed({1'b0, y, 1'b1});
  logic signed [1:0][VX-1:0] ta, tb, vs;

  // ---- 3..9: focus-relative position, cross and dot products ------------------------------------
  // the number behind a name is the stage; products of 40 bits and more take two stages
  logic signed [PW-1:0] px, py;  // 3 position p
  logic signed [DW-1:0] dx, dy;  // 4 d = p - f
  logic signed [PW+RF+1:0] cp4, cq4;  // 4 px fy, py fx
  logic signed [PW+RF+2:0] crp5;  // 5 p x f before scaling
  logic signed [DW+RF+1:0] fx5, fy5;  // 5 fx dx, fy dy
  logic signed [CW-1:0] cr6;  // 6 p x f
  logic signed [2*DW-1:0] xx6, yy6;  // 6 dx^2, dy^2
  logic signed [DW+RF+2:0] fdp6;  // 6 f . d before scaling
  logic signed [1:0][DW+KW-1:0] nx6, ny6;  // 6 d . g, by component
  logic signed [NW-1:0] sq7, sq8, q;  // 7 d . d; 9 q
  logic signed [CW+1:0] fd7, fd8, fd;  // 7 f . d
  logic signed [1:0][NW-1:0] na7, na8, n;  // 7 d . g; 9 derivatives of q / 2
  logic signed [2*CW-1:0]            cc8;  // 8 cr^2
  logic signed [     1:0][CW+KW+3:0] gc8;  // 8 gc cr
  vg_mul #(
    .AW(DW),
    .BW(DW)
  ) u_xx (
    .clk,
    .ce,
    .a(dx),
    .b(dx),
    .p(xx6)
  );
  vg_mul #(
    .AW(DW),
    .BW(DW)
  ) u_yy (
    .clk,
    .ce,
    .a(dy),
    .b(dy),
    .p(yy6)
  );
  vg_mul #(
    .AW(CW),
    .BW(CW)
  ) u_cc (
    .clk,
    .ce,
    .a(cr6),
    .b(cr6),
    .p(cc8)
  );
  for (genvar i = 0; i < 2; i++) begin : g_d
    vg_mul #(
      .AW(DW),
      .BW(KW)
    ) u_nx (
      .clk,
      .ce,
      .a(dx),
      .b(gx[i]),
      .p(nx6[i])
    );
    vg_mul #(
      .AW(DW),
      .BW(KW)
    ) u_ny (
      .clk,
      .ce,
      .a(dy),
      .b(gy[i]),
      .p(ny6[i])
    );
    vg_mul #(
      .AW(CW),
      .BW(KW + 4)
    ) u_gc (
      .clk,
      .ce,
      .a(cr6),
      .b(gc[i]),
      .p(gc8[i])
    );
  end

  always_ff @(posedge clk)
    if (ce) begin
      for (int r = 0; r < 2; r++) begin
        ta[r] <= VX'($signed(gm[3*r])) * VX'(x2);
        tb[r] <= VX'($signed(gm[3*r+1])) * VX'(y2);
        vs[r] <= $signed(ta[r]) + $signed(tb[r]) + (VX'($signed(gm[3*r+2])) <<< 1);
      end
      px   <= PW'(satw(128'($signed(vs[0]) >>> (1 + S)), PW));
      py   <= PW'(satw(128'($signed(vs[1]) >>> (1 + S)), PW));
      dx   <= DW'(px) - DW'(fx);
      dy   <= DW'(py) - DW'(fy);
      cp4  <= (PW + RF + 2)'(px) * (PW + RF + 2)'(fy);
      cq4  <= (PW + RF + 2)'(py) * (PW + RF + 2)'(fx);
      crp5 <= (PW + RF + 3)'(cp4) - (PW + RF + 3)'(cq4);
      fx5  <= (DW + RF + 2)'(fx) * (DW + RF + 2)'(dx);
      fy5  <= (DW + RF + 2)'(fy) * (DW + RF + 2)'(dy);
      cr6  <= CW'(crp5 >>> RF);
      fdp6 <= (DW + RF + 3)'(fx5) + (DW + RF + 3)'(fy5);
      sq7  <= NW'(xx6) + NW'(yy6);
      fd7  <= (CW + 2)'(fdp6 >>> RF);
      sq8  <= sq7;
      fd8  <= fd7;
      q    <= sq8 - NW'(cc8);
      fd   <= fd8;
      for (int i = 0; i < 2; i++) begin
        na7[i] <= NW'($signed(nx6[i])) + NW'($signed(ny6[i]));
        na8[i] <= na7[i];
        n[i]   <= $signed(na8[i]) - NW'($signed(gc8[i]));
      end
    end

  // ---- linear: straight out after stage 2 -------------------------------------------------------
  wire signed [GF+31:0] gl = (GF + 32)'(($signed(vs[0]) + VX'(1 << (MF - GF))) >>> (MF - GF + 1));

  // ---- s = sqrt(q) ------------------------------------------------------------------------------
  localparam int T1W = CW + 2 + 2 * NW;
  logic s1_r, s1_v, s1_o, s1_b, d_r, d_v, d_o, d_b, s2_r, s2_b, s2_v;
  logic [T1W-1:0] s1_t;  // tag: {fd, n}
  logic [ SR-1:0] s;  // root
  wire  [ NW-1:0] qp = q > 0 ? $unsigned(q) : '0;

  vg_sqrt_bank #(
    .NW(NW),
    .T (T1W),
    .U (RU)
  ) u_s1 (
    .clk,
    .rst_n,
    .vi  (pvo),
    .ri  (s1_r),
    .a   (qp),
    .ti  ({fd, n}),
    .vo  (s1_v),
    .ro  (s1_o),
    .r   (s),
    .to  (s1_t),
    .busy(s1_b)
  );

  // ---- n / s ------------------------------------------------------------------------------------
  wire signed [CW+1:0] fd2 = s1_t[2*NW+:CW+2];
  logic [1:0] sg, sgq, ovf, inex;
  logic [1:0][NW-1:0] nm;
  logic [1:0][TQ-1:0] qq;
  logic signed [CW+2:0] gs, gsq;  // fd + s
  logic z, zq;  // s is 0: no derivative

  always_comb begin
    for (int i = 0; i < 2; i++) begin
      sg[i] = s1_t[i*NW+NW-1];
      nm[i] = sg[i] ? -s1_t[i*NW+:NW] : s1_t[i*NW+:NW];
    end
    z  = s == 0;
    gs = (CW + 3)'(fd2) + $signed((CW + 3)'(s));
  end

  // a register in front of the dividers
  logic n_v, n_r;
  logic [   1:0][NW-1:0] nq;  // numerators
  logic [SR-1:0]         dq;  // denominator
  logic [CW+5:0]         tq;  // z, sg, gs
  assign s1_o = !n_v || n_r;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) n_v <= 1'b0;
    else if (s1_o) n_v <= s1_v;

  always_ff @(posedge clk)
    if (s1_o) begin
      nq <= nm;
      dq <= z ? SR'(1) : s;
      tq <= {z, sg, gs};
    end

  vg_div_bank #(
    .NW (NW),
    .DW (SR),
    .QW (TQ),
    .C  (2),
    .T  (CW + 6),
    .U  (RU + 1),
    .BPS(2)
  ) u_d (
    .clk,
    .rst_n,
    .vi  (n_v),
    .ri  (n_r),
    .num (nq),
    .den (dq),
    .ti  (tq),
    .vo  (d_v),
    .ro  (d_o),
    .q   (qq),
    .ovf,
    .inex,
    .to  ({zq, sgq, gsq}),
    .busy(d_b)
  );

  // ---- scale by g_d, square, root ---------------------------------------------------------------
  logic ce2, zo;  // stages advance; s was 0
  logic [6:1] zw;  // .. in the stages
  logic [6:0] w;
  logic wo, wb;
  vg_vpipe #(6) u_w (
    .clk,
    .rst_n,
    .ce  (ce2),
    .vi  (d_v),
    .vo  (wo),
    .busy(wb),
    .v   (w)
  );
  assign ce2 = !wo || s2_r;
  assign d_o = ce2;
  localparam int TW = GF + 17, GW = GF + 31, SW = KW + 6;
  logic signed [       1:0][    SW-1:0] ts1;  // 1 derivatives of g before scaling
  logic signed [    CW+2:0]             gs1;  // 1 fd + s
  logic signed [       1:0][SW+RF+10:0] tm3;  // 3 times g_d
  logic signed [CW+RF+13:0]             gm3;
  logic signed [       1:0][    TW-1:0] t4;  // 4 derivatives, S.GF
  logic signed [GW-1:0] g4, g5, g6;  // 4 g
  logic [     1:0][2*TW-1:0] tt5;  // 5 squares
  logic [2*TW-1:0]           sum;  // 6 squared length
  for (genvar i = 0; i < 2; i++) begin : g_t
    vg_mul #(
      .AW(SW),
      .BW(RF + 11)
    ) u_t (
      .clk,
      .ce(ce2),
      .a (ts1[i]),
      .b (gd),
      .p (tm3[i])
    );
  end
  vg_mul #(
    .AW(CW + 3),
    .BW(RF + 11)
  ) u_g (
    .clk,
    .ce(ce2),
    .a (gs1),
    .b (gd),
    .p (gm3)
  );

  always_ff @(posedge clk)
    if (ce2) begin
      for (int i = 0; i < 2; i++) begin
        // verilog_format: off
        ts1[i] <= SW'($signed(fc[i])) +
            (sgq[i] ? -$signed(SW'({1'b0, qq[i]})) : $signed(SW'({1'b0, qq[i]})));
        // verilog_format: on
        t4[i] <= TW'(satw(128'($signed(tm3[i]) >>> (2 * RF - GF)), TW));
        tt5[i] <= (2*TW)'((2*TW)'($signed(t4[i])) * (2*TW)'($signed(t4[i])));
      end
      gs1 <= gsq;
      g4  <= GW'(satw(128'(gm3 >>> (2 * RF - GF)), GW));
      g5  <= g4;
      g6  <= g5;
      sum <= tt5[0] + tt5[1];
      zw  <= {zw[5:1], zq};
    end

  localparam int S2 = 32 + (2 * TW - 63) / 2;
  logic        [S2-1:0] rr;  // rho
  logic signed [GW-1:0] go;  // g, delayed
  logic                 s2_o;

  vg_sqrt_bank #(
    .NW(2 * TW),
    .T (GW + 1),
    .U (RU)
  ) u_s2 (
    .clk,
    .rst_n,
    .vi  (wo),
    .ri  (s2_r),
    .a   (sum),
    .ti  ({zw[6], g6}),
    .vo  (s2_v),
    .ro  (s2_o),
    .r   (rr),
    .to  ({zo, go}),
    .busy(s2_b)
  );

  // linear: vs of stage 2 is held in a register while the output is not taken
  logic                  lv;
  logic signed [GF+31:0] lg;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) lv <= 1'b0;
    else if (ce) lv <= pv2 && !radial;
  always_ff @(posedge clk) if (ce) lg <= gl;
  assign ce   = radial ? !pvo || s1_r : !lv || ro;
  assign s2_o = ro;
  assign vo   = radial ? s2_v : lv;
  assign g    = radial ? (GF + 32)'(go) : lg;
  assign rho  = radial ? (zo ? '0 : $signed((GF + 34)'(rr))) : (GF + 34)'(rho_l);
  assign busy = lv || pbusy || rbusy || s1_b || n_v || d_b || wb || s2_b;
  assign d_r  = 1'b0;
  wire unused = &{1'b0, d_r, v, vr, w, ovf, inex};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_stable, busy |-> $stable({radial, gm, rho_l, fx, fy, gd}), "a register changes")
  `VG_HOLD(a_out, vo, ro, ({g, rho}))
  `VG_BALANCE(a_pixels, ck_px, vi && ri, vo && ro, !busy)
  // sums and casts keep all their bits
  for (genvar i = 0; i < 2; i++) begin : g_ck
    `VG_CHK(a_pos,
            v[1] |-> fits(
                128'($signed(ta[i])) + 128'($signed(tb[i])) + (128'($signed(gm[3*i+2])) <<< 1), VX
            ),
            "position overflows")
    `VG_CHK(a_const,
            busy && radial |-> fits(
                128'($signed(gm[i])) >>> S, KW
            ) && fits(
                128'($signed(gm[3+i])) >>> S, KW
            ),
            "a matrix element overflows")
    `VG_CHK(a_dot, vr[4] |-> fits(128'($signed(nx6[i])) + 128'($signed(ny6[i])), NW),
            "a product overflows")
    `VG_CHK(a_diff, vr[6] |-> fits(128'($signed(na8[i])) - 128'($signed(gc8[i])), NW),
            "a difference overflows")
  end
  `VG_CHK(a_linear, pv2 && !radial |-> fits(
                    (128'($signed(vs[0])) + (128'sd1 <<< (MF - GF))) >>> (MF - GF + 1), GF + 32),
          "linear position overflows")
  `VG_CHK(a_cross, vr[3] |-> fits(128'(crp5) >>> RF, CW), "cross product overflows")
  `VG_CHK(a_focus, vr[4] |-> fits(128'(fdp6) >>> RF, CW + 2), "dot product overflows")
  `VG_CHK(a_square, vr[6] |-> fits(128'(sq8) - 128'(cc8), NW), "a square overflows")
  `VG_CHK(a_root, s1_v |-> z == (s == 0) && fits(128'(fd2) + 128'(s), CW + 3), "sum with the root")
  `VG_CHK(a_divisor, n_v |-> dq != 0, "division by 0")
  `VG_CHK(a_width, vo |-> rho >= 0 || !radial, "a negative filter width")
`endif
endmodule
