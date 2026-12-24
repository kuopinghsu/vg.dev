// vg_ramp.sv - colour ramp: stop table set-up and ramp_color() of the C core.
//
// The C core integrates the ramp over [g - rho/2, g + rho/2] by visiting every stop
// interval.  Each interval contributes a rounded integer, so the contributions of whole
// intervals can be summed once per draw (cum); a pixel then needs only the two intervals
// that hold the end points.  They are found by a pipelined binary search.
module vg_ramp import vg_pkg::*; #(parameter int N = MAX_STOPS) (
  input  logic clk, rst_n,
  // raw stop registers: float offset, r, g, b, a; bit 32: an 8-bit colour code instead of a float
  input  logic rw_we, input logic [8:0] rw_n, input logic [2:0] rw_k, input logic [32:0] rw_d,
  input  logic set_go, output logic set_busy, input logic [8:0] n_stops, input logic pre, input logic [1:0] spread,
  input  logic vi, output logic ri, input logic signed [GF+31:0] g, input logic signed [GF+33:0] rho,
  output logic vo, input logic ro, output col_t q, output logic busy);

  localparam int IW = $clog2(N);                             // stop index
  typedef logic [GF:0] ofs_t;                                // U1.GF
  localparam ofs_t G1 = ofs_t'(1) << GF;
  localparam int CMW = GF + CF + 1;                          // integral of the ramp over [0,1]
  typedef logic [CMW-1:0] cum_t;
  typedef struct packed {                                    // stop interval i
    ofs_t o0, o1;                                            // offsets of stops i and i+1
    logic [2*GF:0] inv;                                      // 2^(2GF) / (o1 - o0)
    chan_t [3:0] c0, w1;                                     // colour at the start; interpolated at the end
    logic signed [3:0][CF+1:0] dc;                           // colour difference
    cum_t [3:0] s0, s1;                                      // integral from 0 to o0, o1
  } ent_t;

  // ---- set-up ---------------------------------------------------------------------------------
  logic [32:0] raw [N * 8];                                  // written by the bus, 5 of 8 words used
  logic [32:0] raw_q;
  logic [IW+2:0] raw_a;
  always_ff @(posedge clk) begin
    if (rw_we) raw[{rw_n[IW-1:0], rw_k}] <= rw_d;
    raw_q <= raw[raw_a];
  end
  typedef enum logic [2:0] { U_IDLE, U_READ, U_PRE, U_DIV, U_LERP, U_AREA, U_SUM, U_LAST } ust_e;
  ust_e us;
  logic [IW-1:0] un;                                         // stop being read
  logic [2:0] uk;
  ofs_t uo, uo_p;
  chan_t [3:0] uc, uc_p, uw;                                 // r g b a in 0 1 2 3; previous stop; end value
  logic [2*GF:0] uinv;
  cum_t [3:0] acc, area;
  ent_t u_ent;
  logic u_we;
  logic [IW-1:0] u_wa;
  ofs_t of_first, of_last;
  chan_t [3:0] c_first, c_last;
  logic dv_r, dv_v, dv_o, dv_x, dv_b;
  logic [1:0] dv_u;
  logic [0:0][2*GF:0] dv_q;
  wire ofs_t ud = uo - uo_p;
  vg_div_bank #(.NW(2*GF+1), .DW(GF+1), .QW(2*GF+1), .BPS(2)) u_inv (.clk, .rst_n, .vi(us == U_DIV && ud != 0 && !dv_b && !dv_v), .ri(dv_r),
    .num((2*GF+1)'(1) << (2 * GF)), .den(ud), .ti(1'b0), .vo(dv_v), .ro(1'b1), .q(dv_q), .ovf(dv_o), .inex(dv_x), .to(dv_u[0]), .busy(dv_b));
  assign dv_u[1] = 1'b0;
  assign raw_a = {un, uk};
  wire signed [63:0] fx = f2x(raw_q[31:0], uk == 1 ? GF : CF);     // uk runs one ahead of the word in raw_q
  function automatic chan_t lerp(input chan_t c, input logic signed [CF+1:0] d, input logic [GF:0] t);
    return chan_t'($signed({2'b0, c}) + (CF+3)'((45'(d) * 45'($signed({1'b0, t})) + 45'(1 << (GF - 1))) >>> GF));
  endfunction
  function automatic chan_t cmul(input chan_t a, input chan_t b);
    return chan_t'(((2*CF+2)'(a) * (2*CF+2)'(b) + (2*CF+2)'(ONE >> 1)) >> CF);
  endfunction
  function automatic logic signed [CF+1:0] diff(input chan_t a, input chan_t b);
    return $signed({1'b0, a}) - $signed({1'b0, b});
  endfunction
  wire [2*GF+GF+1:0] ut = (3*GF+2)'(ud) * (3*GF+2)'(uinv);
  assign set_busy = us != U_IDLE;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin us <= U_IDLE; un <= '0; uk <= '0; end
    else unique case (us)
      U_IDLE: if (set_go) begin us <= U_READ; un <= '0; uk <= '0; end
      U_READ: if (uk == 3'd5) begin uk <= '0; us <= U_PRE; end else uk <= uk + 1'b1;
      U_PRE:  begin un <= un + 1'b1; us <= un == 0 ? U_READ : U_DIV; end
      U_DIV:  if (ud == 0 || dv_v) us <= U_LERP;
      U_LERP: us <= U_AREA;
      U_AREA: us <= U_SUM;
      U_SUM:  us <= un == n_stops[IW-1:0] ? U_LAST : U_READ;
      default: us <= U_IDLE;
    endcase
  always_ff @(posedge clk) begin
    u_we <= 1'b0;
    unique case (us)
      U_IDLE: if (set_go) acc <= '0;
      U_READ: begin
        if (uk == 3'd0) begin uo_p <= uo; uc_p <= uc; end
        if (uk == 3'd1) uo <= fx < 0 ? '0 : fx > 64'(G1) ? G1 : ofs_t'(fx);
        if (uk >= 3'd2) uc[2'(uk - 3'd2)] <= raw_q[32] ? pack2c(raw_q[7:0]) : clamp1(fx);
      end
      U_PRE: if (pre) for (int k = 0; k < 3; k++) uc[k] <= cmul(uc[k], uc[3]);
      U_DIV: uinv <= ud == 0 ? '0 : dv_q[0];
      U_LERP: for (int k = 0; k < 4; k++) uw[k] <= lerp(uc_p[k], diff(uc[k], uc_p[k]), (GF+1)'(ut >> GF));
      U_AREA: for (int k = 0; k < 4; k++) area[k] <= cum_t'(((CMW+1)'(ud) * (CMW+1)'({1'b0, uc_p[k]} + {1'b0, uw[k]})) >> 1);
      U_SUM: begin
        u_we <= 1'b1; u_wa <= un - IW'(2);
        u_ent.o0 <= uo_p; u_ent.o1 <= uo; u_ent.inv <= uinv; u_ent.c0 <= uc_p; u_ent.w1 <= uw;
        for (int k = 0; k < 4; k++) begin
          u_ent.dc[k] <= diff(uc[k], uc_p[k]); u_ent.s0[k] <= acc[k]; u_ent.s1[k] <= acc[k] + area[k];
          acc[k] <= acc[k] + area[k];
        end
        if (un == IW'(2)) begin of_first <= uo_p; c_first <= uc_p; end
      end
      default: begin                                         // the last stop: an empty interval
        u_we <= 1'b1; u_wa <= un - 1'b1; of_last <= uo; c_last <= uc;
        u_ent <= '{o0: uo, o1: uo, inv: '0, c0: uc, w1: uc, dc: '0, s0: acc, s1: acc};
      end
    endcase
  end
  ent_t tab [N];
  always_ff @(posedge clk) if (u_we) tab[u_wa] <= u_ent;

  // ---- lookup pipeline ---------------------------------------------------------------------------
  localparam int SR = IW;                                    // search stages
  localparam int DVS = CF / DIV_BPS;
  localparam int T0 = 3, T1 = T0 + SR, TD = T1 + 6, TQ = TD + DVS, NP = TQ + 5;
  logic ce;
  logic [NP:0] v;
  vg_vpipe #(NP) u_v (.clk, .rst_n, .ce, .vi, .vo, .busy, .v);
  assign ce = !vo || ro;
  assign ri = ce;
  localparam int HW = GF + 34;
  localparam logic signed [HW-1:0] GS = HW'(1) <<< GF;       // 1.0, signed
  typedef logic [GF+15:0] rho_t;                             // up to 2^15
  typedef logic [GF+15:0] len_t;
  // 1: end points   2: positions inside the ramp   3: clamp to the first and last stop
  logic signed [HW-1:0] lo1, hi1, g1;
  rho_t rho1;
  logic pt1;
  wire signed [HW-1:0] rs = HW'(rho);
  wire rho_t rc = rs > (HW'(1) << (GF + 15)) ? rho_t'(1) << (GF + 15) : rho_t'(rs);
  typedef struct packed {
    logic pt, sa, sb;                                        // point sample; integral runs to the end of the ramp
    rho_t rho;
    len_t n0, n1;                                            // pad: length before 0, after 1; else: n0 = periods
  } sd_t;
  sd_t  d2, d3, dT, dU;
  ofs_t xa2, xb2, xa3, xb3;
  logic pad, refl, low3;
  assign pad = spread == 0;
  assign refl = spread[1];
  function automatic ofs_t clip(input logic signed [HW-1:0] a);
    return a < 0 ? '0 : a > GS ? G1 : ofs_t'(a);
  endfunction
  wire [HW-GF-1:0] li = lo1[HW-1:GF], hn = hi1[HW-1:GF];
  wire [HW-GF-1:0] np = hn + 1'b1 - li;                      // periods touched
  wire ofs_t lf = {1'b0, lo1[GF-1:0]}, hf = {1'b0, hi1[GF-1:0]};
  wire ofs_t gm = refl && g1[GF] ? G1 - {1'b0, g1[GF-1:0]} : {1'b0, g1[GF-1:0]};
  always_ff @(posedge clk) if (ce) begin
    if (vi) begin
      pt1 <= rs <= 0; rho1 <= rs <= 0 ? '0 : rc; g1 <= HW'(g);
      lo1 <= HW'(g) - $signed(HW'(rc >> 1)); hi1 <= HW'(g) - $signed(HW'(rc >> 1)) + $signed(HW'(rc));
    end
    if (v[1]) begin
      d2.pt <= pt1; d2.rho <= rho1;
      d2.sa <= pad || (refl && li[0]); d2.sb <= !pad && !(refl && hn[0]);
      if (pad) begin
        d2.n0 <= lo1 < 0 ? len_t'((hi1 < 0 ? hi1 : '0) - lo1) : '0;
        d2.n1 <= hi1 > GS ? len_t'(hi1 - (lo1 > GS ? lo1 : GS)) : '0;
      end else begin d2.n0 <= len_t'(np); d2.n1 <= '0; end
      xa2 <= pt1 ? (pad ? clip(g1) : gm) : pad ? clip(lo1) : refl && li[0] ? G1 - lf : lf;
      xb2 <= pad ? clip(hi1) : refl && hn[0] ? G1 - hf : hf;
    end
    if (v[2]) begin
      d3 <= d2; low3 <= xa2 < of_first;
      xa3 <= xa2 < of_first ? of_first : xa2 > of_last ? of_last : xa2;
      xb3 <= xb2 < of_first ? of_first : xb2 > of_last ? of_last : xb2;
    end
  end
  // binary search: largest i with ofs[i] <= x.  Stage s tests bit SR-1-s; its keys are the
  // offsets of the stops whose index has that bit as the lowest one.
  ofs_t xa [SR+1], xb [SR+1];
  logic [IW-1:0] ia [SR+1], ib [SR+1];
  assign xa[0] = xa3; assign xb[0] = xb3; assign ia[0] = '0; assign ib[0] = '0;
  wire [IW-1:0] kn = un - 1'b1;                              // stop held in uo while us == U_DIV .. U_SUM, U_PRE + 1
  for (genvar s = 0; s < SR; s++) begin : g_s
    localparam int B = SR - 1 - s;
    ofs_t key [1 << s];
    wire [IW-1:0] ca = ia[s] | (IW'(1) << B), cb = ib[s] | (IW'(1) << B);
    wire [IW-1:0] ka = ia[s] >> (B + 1), kb = ib[s] >> (B + 1), kw = kn >> (B + 1);
    always_ff @(posedge clk) begin
      if (us == U_SUM && kn[B] && (kn & ((IW'(1) << B) - 1'b1)) == 0) key[kw[(s == 0 ? 0 : s - 1):0]] <= uo;
      if (ce && v[T0 + s]) begin
        ia[s+1] <= {1'b0, ca} < (IW+1)'(n_stops) && key[ka[(s == 0 ? 0 : s - 1):0]] <= xa[s] ? ca : ia[s];
        ib[s+1] <= {1'b0, cb} < (IW+1)'(n_stops) && key[kb[(s == 0 ? 0 : s - 1):0]] <= xb[s] ? cb : ib[s];
        xa[s+1] <= xa[s]; xb[s+1] <= xb[s];
      end
    end
  end
  logic lowT;
  vg_dly #($bits(sd_t) + 1, T1 - T0 + 3) u_d1 (.clk, .rst_n, .ce, .d({low3, d3}), .q({lowT, dT}));      // aligned with stage T1 + 3
  // T1+1: table   +2: t   +3: colour at the end points   +4: partial areas   +5: integrals   +6: total
  ent_t ea, eb, ea2, eb2, ea3, eb3;
  ofs_t xa4, xb4, xa5, xb5, xa6, xb6;
  logic same4, same5, same6, last4, last5, last6;
  logic [GF:0] ta, tb;
  chan_t [3:0] va, vb, pc7;
  cum_t [3:0] pa, pb;                                        // partial interval areas
  cum_t [3:0] fa, fb;
  logic same7;
  logic signed [3:0][GF+CF+17:0] ga, gb, bs, bs2, tot;
  sd_t  d7, d8;
  logic pt7;
  wire [3*GF+1:0] tma = (3*GF+2)'(xa4 - ea.o0) * (3*GF+2)'(ea.inv), tmb = (3*GF+2)'(xb4 - eb.o0) * (3*GF+2)'(eb.inv);
  localparam int AW = GF + CF + 18;
  always_ff @(posedge clk) if (ce) begin
    if (v[T1]) begin
      ea <= tab[ia[SR]]; eb <= tab[ib[SR]]; xa4 <= xa[SR]; xb4 <= xb[SR];
      same4 <= ia[SR] == ib[SR]; last4 <= {1'b0, ia[SR]} + 1'b1 == (IW+1)'(n_stops);
    end
    if (v[T1+1]) begin
      ta <= (GF+1)'(tma >> GF); tb <= (GF+1)'(tmb >> GF);
      ea2 <= ea; eb2 <= eb; xa5 <= xa4; xb5 <= xb4; same5 <= same4; last5 <= last4;
    end
    if (v[T1+2]) begin
      for (int k = 0; k < 4; k++) begin va[k] <= lerp(ea2.c0[k], ea2.dc[k], ta); vb[k] <= lerp(eb2.c0[k], eb2.dc[k], tb); end
      ea3 <= ea2; eb3 <= eb2; xa6 <= xa5; xb6 <= xb5; same6 <= same5; last6 <= last5;
    end
    if (v[T1+3]) begin
      for (int k = 0; k < 4; k++) begin
        // from the start of the interval to x, or from x to its end; pad with both ends in one interval: a..b
        pa[k] <= cum_t'((pad && same6 ? (CMW+1)'(xb6 - xa6) * (CMW+1)'({1'b0, va[k]} + {1'b0, vb[k]})
                       : dT.sa ? (CMW+1)'(ea3.o1 - xa6) * (CMW+1)'({1'b0, va[k]} + {1'b0, ea3.w1[k]})
                               : (CMW+1)'(xa6 - ea3.o0) * (CMW+1)'({1'b0, va[k]} + {1'b0, ea3.c0[k]})) >> 1);
        pb[k] <= cum_t'((dT.sb ? (CMW+1)'(eb3.o1 - xb6) * (CMW+1)'({1'b0, vb[k]} + {1'b0, eb3.w1[k]})
                               : (CMW+1)'(xb6 - eb3.o0) * (CMW+1)'({1'b0, vb[k]} + {1'b0, eb3.c0[k]})) >> 1);
        fa[k] <= dT.sa ? acc[k] - ea3.s1[k] : ea3.s0[k];     // whole intervals after, before the end point
        fb[k] <= dT.sb ? acc[k] - eb3.s1[k] : eb3.s0[k];
        pc7[k] <= lowT || last6 ? c_last[k] : va[k];
        ga[k] <= pad ? AW'(dT.n0) * AW'(c_first[k]) : AW'(dT.n0) * AW'(acc[k]);
        gb[k] <= AW'(dT.n1) * AW'(c_last[k]);
      end
      d7 <= dT; same7 <= same6; pt7 <= dT.pt;
    end
    if (v[T1+4]) begin
      for (int k = 0; k < 4; k++) begin
        bs[k]  <= ga[k] + gb[k];
        bs2[k] <= pt7 ? AW'(pc7[k]) : pad ? (same7 ? AW'(pa[k]) : AW'(pa[k]) + AW'(fa[k]) + AW'(pb[k]) + AW'(fb[k]) - AW'(acc[k]))
                                          : -(AW'(pa[k]) + AW'(fa[k]) + AW'(pb[k]) + AW'(fb[k]));
      end
      d8 <= d7;
    end
    if (v[T1+5]) begin
      for (int k = 0; k < 4; k++) tot[k] <= d8.pt ? bs2[k] : bs[k] + bs2[k];
      dU <= d8;
    end
  end
  // average = total / rho, saturated to 1.0; a point sample passes through
  typedef struct packed { logic pt; rho_t rho; logic [3:0] z, one; logic [3:0][GF+16:0] rem; logic [3:0][CF-1:0] q; } dv_t;
  dv_t dv [DVS+1];
  function automatic dv_t dstep(input dv_t x);
    dv_t r;
    logic [GF+16:0] t;
    r = x;
    if (!x.pt)
      for (int c = 0; c < 4; c++)
        for (int b = 0; b < DIV_BPS; b++) begin
          t = {r.rem[c][GF+15:0], r.q[c][CF-1]};
          r.q[c] = {r.q[c][CF-2:0], t >= {1'b0, x.rho}};
          r.rem[c] = t >= {1'b0, x.rho} ? t - {1'b0, x.rho} : t;
        end
    return r;
  endfunction
  logic [3:0][AW:0] num;
  always_comb for (int k = 0; k < 4; k++) num[k] = (AW+1)'($unsigned(tot[k])) + (AW+1)'(dU.rho >> 1);
  always_ff @(posedge clk) if (ce) begin
    if (v[TD]) begin
      dv[0].pt <= dU.pt; dv[0].rho <= dU.rho;
      for (int k = 0; k < 4; k++) begin
        dv[0].z[k]   <= $signed(tot[k]) <= 0;
        dv[0].one[k] <= (num[k] >> CF) >= (AW+1)'(dU.rho);
        dv[0].rem[k] <= dU.pt ? (GF+17)'(tot[k]) : (GF+17)'(num[k] >> CF);
        dv[0].q[k]   <= CF'(num[k]);
      end
    end
    for (int s = 0; s < DVS; s++) if (v[TD + 1 + s]) dv[s+1] <= dstep(dv[s]);
  end
  // wide filters fade to the average colour
  dv_t dz;
  assign dz = dv[DVS];
  chan_t [3:0] a0;
  always_comb for (int k = 0; k < 4; k++) a0[k] = dz.pt ? chan_t'(dz.rem[k]) : dz.z[k] ? '0 : dz.one[k] ? ONE : chan_t'(dz.q[k]);
  logic [3:0][2*GF+2:0] m1, m2;
  logic fade, pt_a, pt_b;
  logic [3:0][GF+2:0] ms;
  always_comb for (int k = 0; k < 4; k++) ms[k] = (GF+3)'((m1[k] + m2[k] + (2*GF+3)'(G1 >> 1)) >> GF);
  chan_t [3:0] a1, a2;
  col_t a3;
  wire [GF+16:0] ra2 = {dz.rho, 1'b0} - (GF+17)'(G1);
  wire ofs_t ra = ra2 > (GF+17)'(G1) ? G1 : ofs_t'(ra2);
  always_ff @(posedge clk) if (ce) begin
    if (v[TQ+1]) begin
      fade <= !dz.pt && !pad && dz.rho >= (rho_t'(G1) >> 1); a1 <= a0; pt_a <= dz.pt;
      for (int k = 0; k < 4; k++) begin
        m1[k] <= (2*GF+3)'(acc[k] >> GF) * (2*GF+3)'(ra); m2[k] <= (2*GF+3)'(a0[k]) * (2*GF+3)'(G1 - ra);
      end
    end
    if (v[TQ+2]) begin
      for (int k = 0; k < 4; k++) a2[k] <= fade ? clamp1(64'(ms[k])) : a1[k];
      pt_b <= pt_a;
    end
  end
  always_comb begin
    a3 = '{r: a2[0], g: a2[1], b: a2[2], a: a2[3]};
    if (pre && !pt_b) begin
      if (a3.r > a3.a) a3.r = a3.a;
      if (a3.g > a3.a) a3.g = a3.a;
      if (a3.b > a3.a) a3.b = a3.a;
    end
  end
  vg_premul u_pre (.clk, .ce, .en(!pre), .d(a3), .q);
  wire unused = &{1'b0, dv_u, dv_o, dv_x, dv_r, v[NP:TQ+3], rw_n};
endmodule
