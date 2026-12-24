//==================================================================================================
// File    : vg_grad.sv
// Project : OpenVG 1.1 accelerator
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

module vg_grad
  import vg_pkg::*;
#(
  parameter int RU = 10  // iterative units per root
) (
  // clock and reset
  input logic clk,
  input logic rst_n,
  // state of the draw
  input logic                       radial,
  input logic signed [5:0][MF+28:0] gm,     // GX GY G0 GHX GHY GH0, S.MF
  input logic signed [31:0]         rho_l,  // linear: filter width, S.GF
  input logic signed [RF+1:0]       fx,     // focus, S.RF
  input logic signed [RF+1:0]       fy,
  input logic signed [RF+10:0]      gd,  // 1 / (1 - fx^2 - fy^2), S.RF
  // pixels
  input  logic          vi,
  output logic          ri,
  input  logic [XW-1:0] x,
  input  logic [XW-1:0] y,
  // position and filter width, S.GF
  output logic                  vo,
  input  logic                  ro,
  output logic signed [GF+31:0] g,
  output logic signed [GF+33:0] rho,
  output logic                  busy  // pixels inside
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

  always_ff @(posedge clk)
    for (int i = 0; i < 2; i++) begin
      gx[i] <= KW'($signed(gm[i]) >>> S);
      gy[i] <= KW'($signed(gm[3+i]) >>> S);
      gc[i] <= (KW+4)'((90'($signed(gx[i])) * 90'(fy) - 90'($signed(gy[i])) * 90'(fx)) >>> RF);
      fc[i] <= (KW+4)'((90'($signed(gx[i])) * 90'(fx) + 90'($signed(gy[i])) * 90'(fy)) >>> RF);
    end

  // ---- 1..2: v = (g0 * (2x+1) + g1 * (2y+1) + 2 * g2) for both rows -----------------------------
  localparam int VX = MF + 34;
  logic       ce;                      // stages 1..6 advance
  logic [2:0] v;                       // stages 1, 2 valid
  logic [4:0] vr;                      // stages 3..6 valid
  logic       pbusy, rbusy, pv2, pvo;  // busy; valid after stage 2, after stage 6
  vg_vpipe #(2) u_v (.clk, .rst_n, .ce, .vi, .vo(pv2), .busy(pbusy), .v);
  // radial only
  vg_vpipe #(4) u_vr (.clk, .rst_n, .ce, .vi(pv2 && radial), .vo(pvo), .busy(rbusy), .v(vr));
  assign ri = ce;
  // 2x + 1, 2y + 1
  wire signed [XW+1:0]       x2 = $signed({1'b0, x, 1'b1}), y2 = $signed({1'b0, y, 1'b1});
  logic signed [1:0][VX-1:0] ta, tb, vs;

  // ---- 3..6: focus-relative position, cross and dot products ------------------------------------
  logic signed [PW-1:0]      px, py;    // position p
  logic signed [DW-1:0]      dx, dy;    // d = p - f
  logic signed [79:0]        crp, fdp;  // p x f, f . d before scaling
  logic signed [CW-1:0]      cr;        // p x f
  logic signed [NW-1:0]      sq, q;     // d . d, q
  logic signed [CW+1:0]      fd;        // f . d
  logic signed [1:0][NW-1:0] na, n;     // derivatives of q / 2

  always_ff @(posedge clk)
    if (ce) begin
      for (int r = 0; r < 2; r++) begin
        ta[r] <= VX'($signed(gm[3*r])) * VX'(x2);
        tb[r] <= VX'($signed(gm[3*r+1])) * VX'(y2);
        vs[r] <= $signed(ta[r]) + $signed(tb[r]) + (VX'($signed(gm[3*r+2])) <<< 1);
      end
      px <= PW'(satw(128'($signed(vs[0]) >>> (1 + S)), PW));
      py <= PW'(satw(128'($signed(vs[1]) >>> (1 + S)), PW));
      dx <= DW'(px) - DW'(fx);
      dy <= DW'(py) - DW'(fy);
      crp <= 80'(px) * 80'(fy) - 80'(py) * 80'(fx);
      cr <= CW'(crp >>> RF);
      sq <= NW'(dx) * NW'(dx) + NW'(dy) * NW'(dy);
      fdp <= 80'(fx) * 80'(dx) + 80'(fy) * 80'(dy);
      q <= sq - NW'(cr) * NW'(cr);
      fd <= (CW+2)'(fdp >>> RF);
      for (int i = 0; i < 2; i++) begin
        na[i] <= NW'(dx) * NW'($signed(gx[i])) + NW'(dy) * NW'($signed(gy[i]));
        n[i] <= $signed(na[i]) - NW'($signed(gc[i])) * NW'(cr);
      end
    end

  // ---- linear: straight out after stage 2 -------------------------------------------------------
  wire signed [GF+31:0] gl = (GF+32)'(($signed(vs[0]) + VX'(1 << (MF - GF))) >>> (MF - GF + 1));

  // ---- s = sqrt(q) ------------------------------------------------------------------------------
  localparam int T1W = CW + 2 + 2 * NW;
  logic           s1_r, s1_v, s1_o, s1_b, d_r, d_v, d_o, d_b, s2_r, s2_b, s2_v;
  logic [T1W-1:0] s1_t;  // tag: {fd, n}
  logic [SR-1:0]  s;     // root
  wire [NW-1:0]   qp = q > 0 ? $unsigned(q) : '0;

  vg_sqrt_bank #(.NW(NW), .T(T1W), .U(RU)) u_s1 (
    .clk,
    .rst_n,
    .vi   (pvo),
    .ri   (s1_r),
    .a    (qp),
    .ti   ({fd, n}),
    .vo   (s1_v),
    .ro   (s1_o),
    .r    (s),
    .to   (s1_t),
    .busy (s1_b)
  );

  // ---- n / s ------------------------------------------------------------------------------------
  wire signed [CW+1:0]  fd2 = s1_t[2*NW +: CW+2];
  logic [1:0]           sg, sgq, ovf, inex;
  logic [1:0][NW-1:0]   nm;
  logic [1:0][TQ-1:0]   qq;
  logic signed [CW+2:0] gs, gsq;  // fd + s
  logic                 z, zq;    // s is 0: no derivative

  always_comb begin
    for (int i = 0; i < 2; i++) begin
      sg[i] = s1_t[i*NW + NW-1];
      nm[i] = sg[i] ? -s1_t[i*NW +: NW] : s1_t[i*NW +: NW];
    end
    z = s == 0;
    gs = (CW+3)'(fd2) + $signed((CW+3)'(s));
  end

  vg_div_bank #(.NW(NW), .DW(SR), .QW(TQ), .C(2), .T(CW+6), .U(RU + 1), .BPS(2)) u_d (
    .clk,
    .rst_n,
    .vi   (s1_v),
    .ri   (s1_o),
    .num  (nm),
    .den  (z ? SR'(1) : s),
    .ti   ({z, sg, gs}),
    .vo   (d_v),
    .ro   (d_o),
    .q    (qq),
    .ovf,
    .inex,
    .to   ({zq, sgq, gsq}),
    .busy (d_b)
  );

  // ---- scale by g_d, square, root ---------------------------------------------------------------
  logic       ce2, z1, z2, z3, zo;  // stages advance; s was 0
  logic [3:0] w;
  logic       wo, wb;
  vg_vpipe #(3) u_w (.clk, .rst_n, .ce(ce2), .vi(d_v), .vo(wo), .busy(wb), .v(w));
  assign ce2 = !wo || s2_r;
  assign d_o = ce2;
  localparam int TW = GF + 17, GW = GF + 31, MW = 84;
  logic signed [1:0][MW-1:0] tm;  // derivatives of g, before scaling
  logic signed [MW-1:0]      gm1;
  logic signed [1:0][TW-1:0] t2;      // .. S.GF
  logic signed [GW-1:0]      g2, g3;  // g
  logic [2*TW-1:0]           sum;     // squared length

  always_ff @(posedge clk)
    if (ce2) begin
      for (int i = 0; i < 2; i++) begin
        tm[i] <=
            (MW'($signed(fc[i])) + (sgq[i] ? -$signed(MW'(qq[i])) : $signed(MW'(qq[i])))) * MW'(gd);
        t2[i] <= TW'(satw(128'($signed(tm[i]) >>> (2 * RF - GF)), TW));
      end
      gm1 <= MW'(gsq) * MW'(gd);
      z1 <= zq;
      g2 <= GW'(satw(128'(gm1 >>> (2 * RF - GF)), GW));
      z2 <= z1;
      sum <= (2*TW)'((2*TW)'($signed(t2[0])) * (2*TW)'($signed(t2[0]))) +
          (2*TW)'((2*TW)'($signed(t2[1])) * (2*TW)'($signed(t2[1])));
      g3 <= g2;
      z3 <= z2;
    end

  localparam int S2 = 32 + (2 * TW - 63) / 2;
  logic [S2-1:0]        rr;  // rho
  logic signed [GW-1:0] go;  // g, delayed
  logic                 s2_o;

  vg_sqrt_bank #(.NW(2*TW), .T(GW+1), .U(RU)) u_s2 (
    .clk,
    .rst_n,
    .vi   (wo),
    .ri   (s2_r),
    .a    (sum),
    .ti   ({z3, g3}),
    .vo   (s2_v),
    .ro   (s2_o),
    .r    (rr),
    .to   ({zo, go}),
    .busy (s2_b)
  );

  // linear: vs of stage 2 is held in a register while the output is not taken
  logic                  lv;
  logic signed [GF+31:0] lg;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) lv <= 1'b0;
    else if (ce) lv <= pv2 && !radial;
  always_ff @(posedge clk)
    if (ce) lg <= gl;
  assign ce = radial ? !pvo || s1_r : !lv || ro;
  assign s2_o = ro;
  assign vo = radial ? s2_v : lv;
  assign g = radial ? (GF+32)'(go) : lg;
  assign rho = radial ? (zo ? '0 : $signed((GF+34)'(rr))) : (GF+34)'(rho_l);
  assign busy = lv || pbusy || rbusy || s1_b || d_b || wb || s2_b;
  assign d_r = 1'b0;
  wire unused = &{1'b0, d_r, v, vr, w, ovf, inex};
endmodule
