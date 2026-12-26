//==================================================================================================
// File    : vg_ewa.sv
// Project : Tessara-VG
// Module  : vg_ewa_setup
// Purpose : Set-up of the elliptical filter
// Used by : vg_tex
// C model : ewa_setup() in sw/cmodel/vg_core.c
//
// A sequencer around one four-channel divider and two square-root units.  An affine texture needs
// it once per draw; a projective one once per pixel, so the texture unit can hold several of these
// engines.
//
// States:
//   S_P1, S_P2, S_PD, S_PW    projective: derivatives of u and v at this pixel
//   S_N1                      affine: derivatives = matrix elements
//   S_N2 .. S_N4              axes of the pixel's footprint, squared lengths
//   S_LV                      next mip level while the shorter axis is longer than 3 texels
//   S_L0 .. S_C0              axes on that level
//   S_C1 .. S_C3W             axes longer than 100 texels are shortened
//   S_A1 .. S_A6              quadratic form A U^2 + B U V + C V^2, size of the bounding box
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_ewa_setup
  import vg_pkg::*, vg_rom_pkg::*;
(
  // clock and reset
  input  logic                               clk,
  input  logic                               rst_n,
  // request
  input  logic                               vi,
  output logic                               ri,
  input  logic                               byp,     // nothing to do, keep the order only
  input  logic                               proj,    // the matrix is projective
  input  logic signed [        3:0][MF+14:0] dm,      // m[0] m[3] m[1] m[4]
  input  logic signed [        1:0][MF+14:0] pm,      // m[6] m[7]
  input  logic signed [    UF+28:0]          u,       // position, only used if projective
  input  logic signed [    UF+28:0]          v,
  input  logic signed [    MF+31:0]          w,       // denominator at the pixel
  input  logic        [        3:0]          levels,  // mip levels present
  input  level_t      [MAX_MIP-1:0]          lvl,     // must stay stable until vo
  // filter shape
  output logic                               vo,
  input  logic                               ro,
  output ewa_t                               e
);

  // ..B: second clock of a product, or its sum
  typedef enum logic [5:0] {
    S_IDLE,
    S_P1,
    S_P1B,
    S_P2,
    S_PD,
    S_PW,
    S_N1,
    S_N2,
    S_N3,
    S_N3B,
    S_N4,
    S_LV,
    S_L0,
    S_L0W,
    S_L1,
    S_L1W,
    S_C0,
    S_C0B,
    S_C1,
    S_C1W,
    S_C2,
    S_C2W,
    S_C3,
    S_C3W,
    S_A1,
    S_A1B,
    S_A2,
    S_A3,
    S_A3B,
    S_A4,
    S_A5,
    S_A6,
    S_DONE
  } st_e;
  st_e st;
  localparam int MW = MF + 15, CO = UF + 29, WW = MF + 32, QW = 34;
  logic signed [3:0][MW-1:0] m_q;
  logic signed [1:0][MW-1:0] p_q;
  logic signed [CO-1:0] u_q, v_q;
  logic signed [WW-1:0]            w_q;
  logic signed [   3:0][MW+CO-1:0] pr;  // products of the quotient rule
  logic signed [   3:0][     63:0] nn;  // numerators
  logic signed [   3:0][     32:0] n;  // derivatives, S.EF: ux vx uy vy
  logic signed [   3:0][     30:0] d;  // axes of the footprint
  logic [61:0] sq0, sq1, mn;  // squared lengths, the smaller one
  logic [3:0] lv;  // mip level
  logic ov0, ov1, prj;  // axis is too long
  localparam logic [47:0] LIM2 = 48'd10000 << (2 * EF);  // (100 texels)^2
  localparam logic [22:0] LIM  = 23'd100 << EF;          // 100 texels
  localparam logic [47:0] E1   = 48'd1 << (2 * EF);      // 1.0
  logic signed [62:0] p0, p1, p2;  // sums of products of the axes
  logic signed [49:0] A, B, C;  // coefficients before scaling
  logic signed [99:0] ac, b2, F;  // A C, B^2; A C - B^2 / 4
  logic signed [3:0][61:0] dd;  // squares of the axes
  logic signed [61:0] d01, d23;  // their mixed products

  for (genvar i = 0; i < 4; i++) begin : g_pr
    vg_mul #(
      .AW(MW),
      .BW(CO)
    ) u_p (
      .clk,
      .ce(1'b1),
      .a (p_q[i>>1]),
      .b (i % 2 != 0 ? v_q : u_q),
      .p (pr[i])
    );
  end
  vg_mul #(
    .AW(50),
    .BW(50)
  ) u_ac (
    .clk,
    .ce(1'b1),
    .a (A),
    .b (C),
    .p (ac)
  );
  vg_mul #(
    .AW(50),
    .BW(50)
  ) u_b2 (
    .clk,
    .ce(1'b1),
    .a (B),
    .b (B),
    .p (b2)
  );

  // ---- divider: |num| / den, signs kept aside ---------------------------------------------------
  // divider: output valid; the others are not used
  logic dv_v, dv_r, dv_o, dv_b, dv_t;
  logic [ 3:0][79:0] num;
  logic [59:0]       den;
  logic [3:0] sg_q, dovf, dinex;  // signs, kept until the quotients arrive
  logic [3:0][QW-1:0] dq;  // quotients
  // States that start a division.  Its operands pass two registers: products, magnitudes.
  wire                dgo = st inside {S_PD, S_L0, S_L1, S_C2, S_C3, S_A5};
  logic dgo1, dgo2;
  logic signed [3:0][79:0] nx, nx1;  // numerators with sign
  logic signed [60:0] dx, dx1;  // denominator
  logic [XW-1:0] lw0, lh0, lw, lh;  // sizes of level 0 and of level lv

  vg_div_bank #(
    .NW (80),
    .DW (60),
    .QW (QW),
    .C  (4),
    .BPS(2)
  ) u_d (
    .clk,
    .rst_n,
    .vi  (dgo2),
    .ri  (dv_r),
    .num,
    .den,
    .ti  (1'b0),
    .vo  (dv_v),
    .ro  (1'b1),
    .q   (dq),
    .ovf (dovf),
    .inex(dinex),
    .to  (dv_t),
    .busy(dv_b)
  );

  assign dv_o = &{1'b0, dv_r, dv_b, dv_t, dinex};

  // ---- roots ------------------------------------------------------------------------------------
  logic r0_v, r1_v, r0_r, r1_r, r0_b, r1_b, r0_t, r1_t;
  logic [31:0] r0, r1, rt0, rt1;  // roots; kept
  logic [ 1:0] rdone;  // root has arrived
  wire         big = sq0 > 62'(LIM2) || sq1 > 62'(LIM2);  // some axis is too long
  wire         rgo = (st == S_C1 && big) || st == S_A3;
  wire  [63:0] ra0 = st == S_C1 ? 64'(sq0) : 64'(C), ra1 = st == S_C1 ? 64'(sq1) : 64'(A);

  vg_sqrt_bank #(
    .NW(64)
  ) u_r0 (
    .clk,
    .rst_n,
    .vi  (rgo),
    .ri  (r0_r),
    .a   (ra0),
    .ti  (1'b0),
    .vo  (r0_v),
    .ro  (1'b1),
    .r   (r0),
    .to  (r0_t),
    .busy(r0_b)
  );

  vg_sqrt_bank #(
    .NW(64)
  ) u_r1 (
    .clk,
    .rst_n,
    .vi  (rgo),
    .ri  (r1_r),
    .a   (ra1),
    .ti  (1'b0),
    .vo  (r1_v),
    .ro  (1'b1),
    .r   (r1),
    .to  (r1_t),
    .busy(r1_b)
  );

  function automatic logic [79:0] mag(input logic signed [79:0] x);
    return x < 0 ? -x : x;
  endfunction
  function automatic logic signed [63:0] div4(input logic signed [63:0] x);  // x / 4 towards zero
    return (x + (x < 0 ? 64'sd3 : 64'sd0)) >>> 2;
  endfunction

  always_comb begin  // divider operands
    nx = '0;
    dx = 61'sd1;
    unique case (st)
      S_PD: begin
        for (int i = 0; i < 4; i++) nx[i] = 80'($signed(nn[i])) <<< EF;
        dx = 61'(w_q);
      end
      S_L0: begin
        for (int i = 0; i < 2; i++) nx[i] = 80'(47'($signed(d[i])) * 47'($signed({1'b0, lw})));
        dx = 61'(lw0);
      end
      S_L1: begin
        for (int i = 2; i < 4; i++) nx[i] = 80'(47'($signed(d[i])) * 47'($signed({1'b0, lh})));
        dx = 61'(lh0);
      end
      S_C2: begin
        for (int i = 0; i < 2; i++) nx[i] = 80'(54'($signed(d[i])) * 54'($signed({1'b0, LIM})));
        dx = 61'(rt0);
      end
      S_C3: begin
        for (int i = 2; i < 4; i++) nx[i] = 80'(54'($signed(d[i])) * 54'($signed({1'b0, LIM})));
        dx = 61'(rt1);
      end
      S_A5: begin
        nx[0] = 80'(A) <<< (54 - 2 * EF);
        nx[1] = 80'(B) <<< (54 - 2 * EF);
        nx[2] = 80'(C) <<< (54 - 2 * EF);
        dx    = 61'({1'b0, 60'(F >>> (4 * EF - 24))});
      end
      default: ;
    endcase
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {dgo1, dgo2} <= '0;
    else {dgo1, dgo2} <= {dgo, dgo1};

  always_ff @(posedge clk) begin
    lw0 <= lvl[0].w;
    lh0 <= lvl[0].h;
    lw  <= lvl[lv].w;
    lh  <= lvl[lv].h;
    nx1 <= nx;
    dx1 <= dx;
    for (int i = 0; i < 4; i++) num[i] <= mag(nx1[i]);
    den <= dx1 < 0 ? 60'(-dx1) : 60'(dx1);
    if (dgo1) for (int i = 0; i < 4; i++) sg_q[i] <= nx1[i][79] ^ dx1[60];
  end

  // Quotient with its sign.
  function automatic logic signed [QW:0] sgn(input logic [QW-1:0] q, input logic s);
    return s ? -$signed({1'b0, q}) : $signed({1'b0, q});
  endfunction

  assign ri = st == S_IDLE;
  assign vo = st == S_DONE;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) st <= S_IDLE;
    else
      unique case (st)
        S_IDLE: if (vi) st <= byp ? S_DONE : proj ? S_P1 : S_N1;
        S_P1: st <= S_P1B;
        S_P1B: st <= S_P2;
        S_P2: st <= S_PD;
        S_PD: st <= S_PW;
        S_PW: if (dv_v) st <= S_N2;
        S_N1: st <= S_N2;
        S_N2: st <= S_N3;
        S_N3: st <= S_N3B;
        S_N3B: st <= S_N4;
        S_N4: st <= S_LV;
        S_LV: if (!(mn > 62'(48'd9 << (2 * EF)) && lv + 4'd1 < levels)) st <= lv != 0 ? S_L0 : S_C1;
        S_L0: st <= S_L0W;
        S_L0W: if (dv_v) st <= S_L1;
        S_L1: st <= S_L1W;
        S_L1W: if (dv_v) st <= S_C0;
        S_C0: st <= S_C0B;
        S_C0B: st <= S_C1;
        S_C1: st <= S_C1W;
        S_C1W:
        if (!ov0 && !ov1) st <= S_A1;
        else if (&rdone) st <= ov0 ? S_C2 : S_C3;
        S_C2: st <= S_C2W;
        S_C2W: if (dv_v) st <= ov1 ? S_C3 : S_A1;
        S_C3: st <= S_C3W;
        S_C3W: if (dv_v) st <= S_A1;
        S_A1: st <= S_A1B;
        S_A1B: st <= S_A2;
        // roots of S_C1 may still run
        S_A2: if (!r0_b && !r1_b) st <= S_A3;
        S_A3: st <= S_A3B;
        S_A3B: st <= S_A4;
        S_A4: st <= S_A5;
        S_A5: st <= S_A6;
        // the roots are ready by then
        S_A6: if (dv_v) st <= S_DONE;
        S_DONE: if (ro) st <= S_IDLE;
        default: st <= S_IDLE;
      endcase

  always_ff @(posedge clk) begin
    for (int i = 0; i < 4; i++) dd[i] <= 62'($signed(d[i])) * 62'($signed(d[i]));
    d01 <= 62'($signed(d[0])) * 62'($signed(d[1]));
    d23 <= 62'($signed(d[2])) * 62'($signed(d[3]));
    if (rgo) rdone <= '0;
    if (r0_v) begin
      rt0      <= r0;
      rdone[0] <= 1'b1;
    end
    if (r1_v) begin
      rt1      <= r1;
      rdone[1] <= 1'b1;
    end
    unique case (st)
      S_IDLE: begin
        m_q <= dm;
        p_q <= pm;
        u_q <= u;
        v_q <= v;
        w_q <= w;
        prj <= proj;
        lv  <= '0;
      end
      S_P2: for (int i = 0; i < 4; i++) nn[i] <= 64'($signed(m_q[i])) - 64'($signed(pr[i]) >>> UF);
      S_PW: for (int i = 0; i < 4; i++) n[i] <= 33'(satw(128'(sgn(dq[i], sg_q[i])), EF + 17));
      S_N1:
      for (int i = 0; i < 4; i++) begin
        n[i] <=
            33'(($signed({m_q[i][MW-1], m_q[i]}) + (MW + 1)'(1 << (MF - EF - 1))) >>> (MF - EF));
      end
      S_N2:
      for (int i = 0; i < 4; i++) begin
        d[i] <= 31'(satw(128'(div4(64'($signed(n[i])) * 64'sd5)), EF + 15));
      end
      S_N3B, S_C0B: begin
        sq0 <= dd[0] + dd[1];
        sq1 <= dd[2] + dd[3];
      end
      S_N4: mn <= sq0 < sq1 ? sq0 : sq1;
      S_LV:
      if (mn > 62'(48'd9 << (2 * EF)) && lv + 4'd1 < levels) begin
        lv <= lv + 1'b1;
        mn <= mn >> 2;
      end
      S_C1: begin
        ov0 <= sq0 > 62'(LIM2);
        ov1 <= sq1 > 62'(LIM2);
      end
      S_L0W, S_C2W: if (dv_v) for (int i = 0; i < 2; i++) d[i] <= 31'(sgn(dq[i], sg_q[i]));
      S_L1W, S_C3W: if (dv_v) for (int i = 2; i < 4; i++) d[i] <= 31'(sgn(dq[i], sg_q[i]));
      S_A1B: begin
        p0 <= 63'($signed(dd[1])) + 63'($signed(dd[3]));
        p1 <= 63'(d01) + 63'(d23);
        p2 <= 63'($signed(dd[0])) + 63'($signed(dd[2]));
      end
      S_A2: begin
        A <= 50'(div4((64'(p0) + 64'(E1)) * 64'sd5));
        C <= 50'(div4((64'(p2) + 64'(E1)) * 64'sd5));
        B <= 50'(div4(64'(p1) * -64'sd10));
      end
      S_A4: F <= ac - (b2 >>> 2);
      S_A5: e.ok <= F > 0 && (F >>> (4 * EF - 24)) > 0;
      S_A6: begin
        e.a  <= 33'(dq[0]);
        e.b  <= 34'(sgn(dq[1], sg_q[1]));
        e.c  <= 33'(dq[2]);
        e.lv <= lv;
        e.us <= 25'(rt0);
        e.vs <= 25'(rt1);
      end
      default: ;
    endcase
  end

  wire unused = &{1'b0, dv_o, dovf, prj, r0_r, r1_r, r0_t, r1_t};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_st, st <= S_DONE, "illegal state")
  `VG_HOLD(a_out, vo, ro, e)
  `VG_CHK(a_div, dgo2 |-> dv_r && (den != 0 || !e.ok), "division by 0, or by a busy unit")
  `VG_CHK(a_root, rgo |-> r0_r && r1_r, "a root in a busy unit")
  `VG_CHK(a_ready, st == S_A6 && dv_v |-> &rdone, "the size of the box is not ready")
  `VG_CHK(a_level, st != S_IDLE && lv != 0 |-> lv < levels, "a mip level that does not exist")
  `VG_CHK(a_w, vi && ri && !byp && proj |-> w != 0, "denominator is 0")
  for (genvar i = 0; i < 4; i++) begin : g_ck
    `VG_CHK(a_num, st == S_P2 |-> fits(128'($signed(m_q[i])) - (128'($signed(pr[i])) >>> UF), 64),
            "a derivative overflows")
    `VG_CHK(a_axis,
            dv_v && (i < 2 ? st inside {S_L0W, S_C2W} : st inside {S_L1W, S_C3W}) |->
            !dovf[i] && fits(
                128'(sgn(dq[i], sg_q[i])), 31
            ),
            "an axis overflows")
  end
  // a coefficient enlarged by 5 / 4
  function automatic logic ck_big(input logic signed [63:0] a, input logic signed [63:0] f);
    return !fits(128'(div4(a * f)), 50);
  endfunction
  `VG_CHK(a_form, st == S_A2 |-> !ck_big(64'(p0) + 64'(E1), 64'sd5) && !ck_big(
                  64'(p2) + 64'(E1), 64'sd5) && !ck_big(64'(p1), -64'sd10),
          "a coefficient overflows")
  wire ck_ok = st == S_A6 && dv_v && e.ok;
  `VG_CHK(a_scale,
          ck_ok |-> dovf[2:0] == 0 && dq[0] >> 32 == 0 && dq[1] >> 33 == 0 && dq[2] >> 32 == 0,
          "a scaled coefficient overflows")
  `VG_CHK(a_box, st == S_A6 && dv_v && e.ok |-> rt0 < 32'(1) << 25 && rt1 < 32'(1) << 25,
          "size of the box overflows")
`endif
endmodule
