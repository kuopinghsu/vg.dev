//==================================================================================================
// File    : vg_ramp.sv
// Project : Tessara-VG
// Module  : vg_ramp
// Purpose : Colour ramp: stop table set-up and colour look-up
// Used by : vg_shade in vg_pixel.sv
// C model : ramp_setup(), ramp_color(), ramp_integrate(), ramp_lerp() in sw/cmodel/vg_core.c
//
// The C core integrates the ramp over [g - rho/2, g + rho/2] by visiting every stop interval.
// Each interval contributes a rounded integer, so the contributions of whole intervals can be
// summed once per draw (s0, s1); a pixel then needs only the two intervals that hold the end
// points.  They are found by a pipelined binary search.
//
// Look-up pipeline, one colour per clock:
//   1..3    end points, spread mode, clamp to the first and last stop
//   T0..T1  binary search, one bit of the stop index per stage
//   ..TD    read the two intervals, partial areas, total
//   ..TQ    total / rho
//   ..NP    fade to the average colour for wide filters, premultiply
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_ramp
  import vg_pkg::*, vg_rom_pkg::*;
#(
  parameter int N = MAX_STOPS  // stops, maximum
) (
  // clock and reset
  input  logic                                       clk,
  input  logic                                       rst_n,
  // raw stop registers
  input  logic                                       rw_we,
  input  logic        [          8:0]                rw_n,      // stop
  input  logic        [          2:0]                rw_k,      // 0 offset, 1..4 r g b a
  input  logic        [         32:0]                rw_d,      // float; bit 32: 8-bit colour code
  // set-up
  input  logic                                       set_go,    // build the interval table
  output logic                                       set_busy,  // .. is being built
  input  logic        [          8:0]                n_stops,   // stops in use
  input  logic                                       pre,       // premultiply before interpolation
  input  logic        [          1:0]                spread,    // 0 pad, 1 repeat, 2 reflect
  // positions
  input  logic                                       vi,
  output logic                                       ri,
  input  logic signed [      GF+31:0]                g,         // position, S.GF
  input  logic signed [      GF+33:0]                rho,       // filter width, S.GF
  // colours, premultiplied
  output logic                                       vo,
  input  logic                                       ro,
  output col_t                                       q,
  output logic                                       busy,      // positions inside
  // SRAM: raw stops, 8 words per stop
  output logic                                       stp_we,
  output logic        [$clog2(N)+2:0]                stp_wa,
  output logic        [         32:0]                stp_wd,
  output logic                                       stp_re,
  output logic        [$clog2(N)+2:0]                stp_ra,
  input  logic        [         32:0]                stp_rd,
  // SRAM: stop intervals, two copies with the same contents for the two end points
  output logic                                       rmp_we,
  output logic        [$clog2(N)-1:0]                rmp_wa,
  output logic        [   RAMP_W-1:0]                rmp_wd,
  output logic                                       rmp_re,
  output logic        [          1:0][$clog2(N)-1:0] rmp_ra,
  input  logic        [          1:0][   RAMP_W-1:0] rmp_rd
);

  localparam int IW = $clog2(N);  // stop index
  typedef logic [GF:0] ofs_t;  // U1.GF
  localparam ofs_t G1 = ofs_t'(1) << GF;
  localparam int CMW = GF + CF + 1;  // integral of the ramp over [0,1]
  typedef logic [CMW-1:0] cum_t;

  typedef struct packed {  // stop interval i
    ofs_t                      o0,  o1;  // offsets of stops i and i+1
    logic [2*GF:0]             inv;      // 2^(2GF) / (o1 - o0)
    chan_t [3:0]               c0,  w1;  // colour at the start; interpolated at the end
    logic signed [3:0][CF+1:0] dc;       // colour difference
    cum_t [3:0]                s0,  s1;  // integral from 0 to o0, o1
  } ent_t;

  // ---- set-up -----------------------------------------------------------------------------------
  wire [32:0] raw_q = stp_rd;  // written by the bus, 5 of 8 words used
  assign stp_we = rw_we;
  assign stp_wa = {rw_n[IW-1:0], rw_k};
  assign stp_wd = rw_d;
  // U_READ  five words of stop un            U_LERP  colour at the end of the interval
  // U_PRE   premultiply                     U_AREA  area below the ramp
  // U_DIV   1 / length of the interval      U_SUM   write the interval, add up the areas
  // U_LAST  add an empty interval at the last stop
  typedef enum logic [2:0] {
    U_IDLE,
    U_READ,
    U_PRE,
    U_DIV,
    U_LERP,
    U_AREA,
    U_SUM,
    U_LAST
  } ust_e;
  ust_e          us;  // state
  logic [IW-1:0] un;  // stop being read
  logic [   2:0] uk;  // word of the stop
  ofs_t uo, uo_p;  // offset of this stop, of the one before
  chan_t [3:0] uc, uc_p, uw;  // r g b a in 0 1 2 3; previous stop; end value
  logic [2*GF:0] uinv;  // 1 / length
  // integral so far (at the end: of the whole ramp); of the interval
  cum_t [3:0] acc, area;
  ent_t          u_ent;  // interval to write
  logic          u_we;  // .. write it
  logic [IW-1:0] u_wa;  // .. address
  ofs_t of_first, of_last;  // first and last offset
  chan_t [3:0] c_first, c_last;  // first and last colour
  logic dv_r, dv_v, dv_o, dv_x, dv_b;
  logic [1:0]         dv_u;
  logic [0:0][2*GF:0] dv_q;
  ofs_t               ud;  // length of the interval; stable long before it is used
  always_ff @(posedge clk) ud <= uo - uo_p;

  vg_div_bank #(
    .NW (2 * GF + 1),
    .DW (GF + 1),
    .QW (2 * GF + 1),
    .BPS(2)
  ) u_inv (
    .clk,
    .rst_n,
    .vi  (us == U_DIV && ud != 0 && !dv_b && !dv_v),
    .ri  (dv_r),
    .num ((2 * GF + 1)'(1) << (2 * GF)),
    .den (ud),
    .ti  (1'b0),
    .vo  (dv_v),
    .ro  (1'b1),
    .q   (dv_q),
    .ovf (dv_o),
    .inex(dv_x),
    .to  (dv_u[0]),
    .busy(dv_b)
  );

  assign dv_u[1] = 1'b0;
  assign stp_re  = us != U_IDLE;
  assign stp_ra  = {un, uk};
  // uk runs one ahead of the word in raw_q; the word passes two registers: raw, magnitude
  logic [32:0] rq1;
  logic [2:0] uk1, uk2;
  mag_t  mg2;  // magnitude of a float
  logic  code2;  // it is an 8-bit code
  chan_t cc2;  // .. its value

  always_ff @(posedge clk) begin
    rq1   <= raw_q;
    uk1   <= uk;
    uk2   <= uk1;
    mg2   <= f2m(rq1[31:0], uk1 == 1 ? GF : CF);
    code2 <= rq1[32];
    cc2   <= pack2c(rq1[7:0]);
  end

  // Clamp to 0 .. lim.
  function automatic logic [31:0] mclamp(input mag_t a, input logic [31:0] lim);
    return a.neg ? '0 : a.m > 62'(lim) ? lim : 32'(a.m);
  endfunction

  // c + d * t in two steps: d * t; sum
  typedef logic signed [44:0] lp_t;
  function automatic lp_t lerp_p(input logic signed [CF+1:0] d, input logic [GF:0] t);
    return 45'(d) * 45'($signed({1'b0, t}));
  endfunction
  function automatic chan_t lerp_s(input chan_t c, input lp_t p);
    return chan_t'($signed({2'b0, c}) + (CF + 3)'((p + 45'(1 << (GF - 1))) >>> GF));
  endfunction

  // a * b
  function automatic chan_t cmul(input chan_t a, input chan_t b);
    return chan_t'(((2 * CF + 2)'(a) * (2 * CF + 2)'(b) + (2 * CF + 2)'(ONE >> 1)) >> CF);
  endfunction
  // a - b, signed
  function automatic logic signed [CF+1:0] diff(input chan_t a, input chan_t b);
    return $signed({1'b0, a}) - $signed({1'b0, b});
  endfunction
  logic signed [3*GF+3:0]         ut;  // ud * uinv, two clocks
  lp_t         [     3:0]         ulp;  // steps of the end colour, of the area
  logic        [     3:0][CF+1:0] usm;

  vg_mul #(
    .AW(2 * GF + 2),
    .BW(GF + 2)
  ) u_ut (
    .clk,
    .ce(1'b1),
    .a ({1'b0, uinv}),
    .b ({1'b0, ud}),
    .p (ut)
  );

  assign set_busy = us != U_IDLE;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      us <= U_IDLE;
      un <= '0;
      uk <= '0;
    end else
      unique case (us)
        U_IDLE:
        if (set_go) begin
          us <= U_READ;
          un <= '0;
          uk <= '0;
        end
        U_READ:
        if (uk == 3'd7) begin
          uk <= '0;
          us <= U_PRE;
        end else uk <= uk + 1'b1;
        U_PRE: begin
          un <= un + 1'b1;
          us <= un == 0 ? U_READ : U_DIV;
        end
        U_DIV:   if (ud == 0 || dv_v) us <= U_LERP;
        U_LERP: begin  // 0, 1 t   2 product   3 sum
          uk <= uk == 3'd3 ? '0 : uk + 1'b1;
          if (uk == 3'd3) us <= U_AREA;
        end
        U_AREA: begin
          uk <= uk == 3'd1 ? '0 : uk + 1'b1;
          if (uk == 3'd1) us <= U_SUM;
        end
        U_SUM:   us <= un == n_stops[IW-1:0] ? U_LAST : U_READ;
        default: us <= U_IDLE;
      endcase

  always_ff @(posedge clk) begin
    u_we <= 1'b0;
    unique case (us)
      U_IDLE: if (set_go) acc <= '0;
      U_READ: begin
        if (uk == 3'd0) begin
          uo_p <= uo;
          uc_p <= uc;
        end
        if (uk2 == 3'd1) uo <= ofs_t'(mclamp(mg2, 32'(G1)));
        if (uk2 inside {[3'd2 : 3'd5]})
          uc[2'(uk2-3'd2)] <= code2 ? cc2 : chan_t'(mclamp(mg2, 32'(ONE)));
      end
      U_PRE:  if (pre) for (int k = 0; k < 3; k++) uc[k] <= cmul(uc[k], uc[3]);
      U_DIV:  uinv <= ud == 0 ? '0 : dv_q[0];
      U_LERP:
      for (int k = 0; k < 4; k++) begin
        ulp[k] <= lerp_p(diff(uc[k], uc_p[k]), (GF + 1)'(ut >>> GF));
        uw[k]  <= lerp_s(uc_p[k], ulp[k]);
      end
      U_AREA:
      for (int k = 0; k < 4; k++) begin
        usm[k]  <= (CF + 2)'(uc_p[k]) + (CF + 2)'(uw[k]);
        area[k] <= cum_t'(((CMW + 1)'(ud) * (CMW + 1)'(usm[k])) >> 1);
      end
      U_SUM: begin
        u_we      <= 1'b1;
        u_wa      <= un - IW'(2);
        u_ent.o0  <= uo_p;
        u_ent.o1  <= uo;
        u_ent.inv <= uinv;
        u_ent.c0  <= uc_p;
        u_ent.w1  <= uw;
        for (int k = 0; k < 4; k++) begin
          u_ent.dc[k] <= diff(uc[k], uc_p[k]);
          u_ent.s0[k] <= acc[k];
          u_ent.s1[k] <= acc[k] + area[k];
          acc[k]      <= acc[k] + area[k];
        end
        if (un == IW'(2)) begin
          of_first <= uo_p;
          c_first  <= uc_p;
        end
      end
      default: begin  // the last stop: an empty interval
        u_we    <= 1'b1;
        u_wa    <= un - 1'b1;
        of_last <= uo;
        c_last  <= uc;
        u_ent   <= '{o0: uo, o1: uo, inv: '0, c0: uc, w1: uc, dc: '0, s0: acc, s1: acc};
      end
    endcase
  end

  assign rmp_we = u_we;
  assign rmp_wa = u_wa;
  assign rmp_wd = u_ent;
  // RAMP_W = $bits(ent_t): lint reports a difference.  Don't test it with a generate `if`,
  // because Verilator 5.047 then loses the sign of the casts in vg_color_xform.

  // ---- lookup pipeline --------------------------------------------------------------------------
  localparam int SR = IW;  // search stages
  localparam int DVS = CF / DIV_BPS;  // stages of the divider
  localparam int T0 = 3, TR = T0 + SR;  // the search begins; the table is read
  localparam int T1 = TR + 1, TD = T1 + 12, TQ = TD + DVS, NP = TQ + 7;
  logic        ce;  // the pipeline advances
  logic [NP:0] v;  // stage is valid
  vg_vpipe #(NP) u_v (
    .clk,
    .rst_n,
    .ce,
    .vi,
    .vo,
    .busy,
    .v
  );
  assign ce = !vo || ro;
  assign ri = ce;
  localparam int                   HW = GF + 34;
  localparam logic signed [HW-1:0] GS = HW'(1) <<< GF;  // 1.0, signed
  typedef logic [GF+15:0] rho_t;  // up to 2^15
  typedef logic [GF+15:0] len_t;
  // 1: end points   2: positions inside the ramp   3: clamp to the first and last stop
  logic signed [HW-1:0] lo1, hi1, g1;  // ends of the filter, its centre
  rho_t                rho1;  // its width
  logic                pt1;  // no width: point sample
  wire signed [HW-1:0] rs = HW'(rho);
  wire rho_t           rc = rs > (HW'(1) << (GF + 15)) ? rho_t'(1) << (GF + 15) : rho_t'(rs);

  typedef struct packed {
    logic pt,  sa, sb;  // point sample; integral runs to the end of the ramp
    rho_t rho;
    len_t n0,  n1;      // pad: length before 0, after 1; else: n0 = periods
  } sd_t;

  sd_t d2, d3;
  ofs_t xa2, xb2, xa3, xb3;  // end points inside the ramp
  logic pad, refl, low3;  // spread modes; point is before the first stop
  assign pad  = spread == 0;
  assign refl = spread[1];
  // Clamp to 0..1.0.
  function automatic ofs_t clip(input logic signed [HW-1:0] a);
    return a < 0 ? '0 : a > GS ? G1 : ofs_t'(a);
  endfunction
  // period (integer part) of the end points
  wire       [HW-GF-1:0] li = lo1[HW-1:GF], hn = hi1[HW-1:GF];
  wire       [HW-GF-1:0] np = hn + 1'b1 - li;  // periods touched
  // position inside the period; gm: the centre, mirrored in odd periods when reflecting
  wire ofs_t             lf = {1'b0, lo1[GF-1:0]}, hf = {1'b0, hi1[GF-1:0]};
  wire ofs_t             gm = refl && g1[GF] ? G1 - {1'b0, g1[GF-1:0]} : {1'b0, g1[GF-1:0]};

  always_ff @(posedge clk)
    if (ce) begin
      if (vi) begin
        pt1  <= rs <= 0;
        rho1 <= rs <= 0 ? '0 : rc;
        g1   <= HW'(g);
        lo1  <= HW'(g) - $signed(HW'(rc >> 1));
        hi1  <= HW'(g) - $signed(HW'(rc >> 1)) + $signed(HW'(rc));
      end
      if (v[1]) begin
        d2.pt  <= pt1;
        d2.rho <= rho1;
        d2.sa  <= pad || (refl && li[0]);
        d2.sb  <= !pad && !(refl && hn[0]);
        if (pad) begin
          d2.n0 <= lo1 < 0 ? len_t'((hi1 < 0 ? hi1 : '0) - lo1) : '0;
          d2.n1 <= hi1 > GS ? len_t'(hi1 - (lo1 > GS ? lo1 : GS)) : '0;
        end else begin
          d2.n0 <= len_t'(np);
          d2.n1 <= '0;
        end
        xa2 <= pt1 ? (pad ? clip(g1) : gm) : pad ? clip(lo1) : refl && li[0] ? G1 - lf : lf;
        xb2 <= pad ? clip(hi1) : refl && hn[0] ? G1 - hf : hf;
      end
      if (v[2]) begin
        d3   <= d2;
        low3 <= xa2 < of_first;
        xa3  <= xa2 < of_first ? of_first : xa2 > of_last ? of_last : xa2;
        xb3  <= xb2 < of_first ? of_first : xb2 > of_last ? of_last : xb2;
      end
    end

  // binary search: largest i with ofs[i] <= x.  Stage s tests bit SR-1-s; its keys are the
  // offsets of the stops whose index has that bit as the lowest one.
  ofs_t xa[SR+1], xb[SR+1];  // end points in the search stages
  logic [IW-1:0] ia[SR+1], ib[SR+1];  // index found so far
  assign xa[0] = xa3;
  assign xb[0] = xb3;
  assign ia[0] = '0;
  assign ib[0] = '0;
  wire [IW-1:0] kn = un - 1'b1;  // stop held in uo while us == U_DIV .. U_SUM, U_PRE + 1
  for (genvar s = 0; s < SR; s++) begin : g_s
    localparam int B = SR - 1 - s;
    ofs_t          key                                                              [1 << s];
    wire  [IW-1:0] ca = ia[s] | (IW'(1) << B), cb = ib[s] | (IW'(1) << B);
    wire  [IW-1:0] ka = ia[s] >> (B + 1), kb = ib[s] >> (B + 1), kw = kn >> (B + 1);

    always_ff @(posedge clk) begin
      if (us == U_SUM && kn[B] && (kn & ((IW'(1) << B) - 1'b1)) == 0)
        key[kw[(s == 0 ? 0 : s - 1):0]] <= uo;
      if (ce && v[T0+s]) begin
        ia[s+1] <= {1'b0, ca} < (IW+1)'(n_stops) && key[ka[(s == 0 ? 0 : s - 1):0]] <= xa[s] ? ca :
            ia[s];
        ib[s+1] <= {1'b0, cb} < (IW+1)'(n_stops) && key[kb[(s == 0 ? 0 : s - 1):0]] <= xb[s] ? cb :
            ib[s];
        xa[s+1] <= xa[s];
        xb[s+1] <= xb[s];
      end
    end
  end
  // Stages behind the search, relative to T1.  Names with a number: valid in that stage.
  //   0      entry of the table arrives           6      sum of the colours at both sides
  //   1      distance to the start                7      partial areas; 7, 8 areas outside
  //   2, 3   t; what the integral needs           8, 9   sums
  //   4, 5   colour at the end points             10     total    11  rounding
  localparam int AW = GF + CF + 18;
  typedef logic signed [AW-1:0] aw_t;

  // one end point
  typedef struct packed {
    chan_t [3:0]               c0;  // colour at the start
    logic signed [3:0][CF+1:0] dc;  // colour difference
  } cl_t;

  assign rmp_re = ce && v[TR];
  assign rmp_ra = {ib[SR], ia[SR]};
  ent_t ea, eb;  // entries, straight from the SRAMs into registers
  ofs_t xr, yr;  // end points while the table is read
  logic samer, lastr;
  ent_t e2a, e2b;
  ofs_t xa1, xb1, xa2t, xb2t, da2, db2;  // end points, distance to the start
  logic same1, last1, same2, last2;  // both ends in one interval; last stop
  sd_t dA, dB, dC, dU;  // in stages 2, 7, 9, 11
  logic lowA;
  vg_dly #($bits(
      sd_t
  ) + 1, T1 - T0 + 2) u_d1 (
    .clk,
    .rst_n,
    .ce,
    .d({low3, d3}),
    .q({lowA, dA})
  );
  vg_dly #($bits(
      sd_t
  ), 5) u_d2 (
    .clk,
    .rst_n,
    .ce,
    .d(dA),
    .q(dB)
  );
  vg_dly #($bits(
      sd_t
  ), 2) u_d3 (
    .clk,
    .rst_n,
    .ce,
    .d(dB),
    .q(dC)
  );
  vg_dly #($bits(
      sd_t
  ), 2) u_d4 (
    .clk,
    .rst_n,
    .ce,
    .d(dC),
    .q(dU)
  );

  always_ff @(posedge clk)
    if (ce) begin
      if (v[TR]) begin
        xr    <= xa[SR];
        yr    <= xb[SR];
        samer <= ia[SR] == ib[SR];
        lastr <= {1'b0, ia[SR]} + 1'b1 == (IW + 1)'(n_stops);
      end
      if (v[T1]) begin
        ea    <= rmp_rd[0];
        eb    <= rmp_rd[1];
        xa1   <= xr;
        xb1   <= yr;
        same1 <= samer;
        last1 <= lastr;
      end
      if (v[T1+1]) begin
        e2a   <= ea;
        e2b   <= eb;
        da2   <= xa1 - ea.o0;
        db2   <= xb1 - eb.o0;
        xa2t  <= xa1;
        xb2t  <= xb1;
        same2 <= same1;
        last2 <= last1;
      end
    end

  // t: position inside the interval, 0..1.0
  logic signed [3*GF+3:0] tma, tmb;

  vg_mul #(
    .AW(2 * GF + 2),
    .BW(GF + 2)
  ) u_ta (
    .clk,
    .ce,
    .a({1'b0, e2a.inv}),
    .b({1'b0, da2}),
    .p(tma)
  );

  vg_mul #(
    .AW(2 * GF + 2),
    .BW(GF + 2)
  ) u_tb (
    .clk,
    .ce,
    .a({1'b0, e2b.inv}),
    .b({1'b0, db2}),
    .p(tmb)
  );

  // Partial area: from the start of the interval to x, or from x to its end; pad with both ends
  // in one interval (jn): from a to b.  f: whole intervals before, or after, the end point.
  logic jn3, pc3;  // jn; a point sample takes the last colour
  ofs_t la3, lb3;  // length of the partial area
  cum_t [3:0] fa3, fb3;
  chan_t [3:0] cea3, ceb3;  // colour at its other end
  cl_t ca3, cb3, ca4, cb4, ca5, cb5;
  lp_t [3:0] lpa, lpb;
  chan_t [3:0] va, vb;  // 6: colour at the end points

  always_ff @(posedge clk)
    if (ce) begin
      if (v[T1+2]) begin
        jn3  <= pad && same2;
        pc3  <= lowA || last2;
        la3  <= pad && same2 ? xb2t - xa2t : dA.sa ? e2a.o1 - xa2t : da2;
        lb3  <= dA.sb ? e2b.o1 - xb2t : db2;
        ca3  <= '{c0: e2a.c0, dc: e2a.dc};
        cb3  <= '{c0: e2b.c0, dc: e2b.dc};
        cea3 <= dA.sa ? e2a.w1 : e2a.c0;
        ceb3 <= dA.sb ? e2b.w1 : e2b.c0;
        for (int k = 0; k < 4; k++) begin
          fa3[k] <= dA.sa ? acc[k] - e2a.s1[k] : e2a.s0[k];
          fb3[k] <= dA.sb ? acc[k] - e2b.s1[k] : e2b.s0[k];
        end
      end
      ca4 <= ca3;
      cb4 <= cb3;
      ca5 <= ca4;
      cb5 <= cb4;
      for (int k = 0; k < 4; k++) begin
        lpa[k] <= lerp_p(ca4.dc[k], (GF + 1)'(tma >>> GF));
        lpb[k] <= lerp_p(cb4.dc[k], (GF + 1)'(tmb >>> GF));
        va[k]  <= lerp_s(ca5.c0[k], lpa[k]);
        vb[k]  <= lerp_s(cb5.c0[k], lpb[k]);
      end
    end

  logic jn6, pc6, jn8;
  chan_t [3:0] cea6, ceb6, pt7, pt9;  // .. colour of a point sample
  ofs_t la7, lb7;
  cum_t [3:0] fa8, fb8, pa, pb;
  logic [3:0][CF+1:0] sma, smb;  // 7: sum of the colours at both ends
  aw_t [3:0] s1a, s1b, bs, bs2, tot, tot1;
  // 9: areas outside the ramp, whole periods
  logic signed [3:0][CMW+GF+17:0] ga;
  logic signed [3:0][ CF+GF+18:0] gb;

  vg_dly #(2 + 8 * (CF + 1), 3) u_l6 (
    .clk,
    .rst_n,
    .ce,
    .d({jn3, pc3, cea3, ceb3}),
    .q({jn6, pc6, cea6, ceb6})
  );

  vg_dly #(2 * (GF + 1), 4) u_l7 (
    .clk,
    .rst_n,
    .ce,
    .d({la3, lb3}),
    .q({la7, lb7})
  );
  vg_dly #(8 * CMW, 5) u_l8 (
    .clk,
    .rst_n,
    .ce,
    .d({fa3, fb3}),
    .q({fa8, fb8})
  );
  vg_dly #(1, 2) u_j8 (
    .clk,
    .rst_n,
    .ce,
    .d(jn6),
    .q(jn8)
  );
  vg_dly #(4 * (CF + 1), 2) u_p9 (
    .clk,
    .rst_n,
    .ce,
    .d(pt7),
    .q(pt9)
  );
  for (genvar k = 0; k < 4; k++) begin : g_o
    wire cum_t pk = pad ? cum_t'(c_first[k]) : acc[k];

    vg_mul #(
      .AW(CMW + 1),
      .BW(GF + 17),
      .CH(19)
    ) u_ga (
      .clk,
      .ce,
      .a({1'b0, pk}),
      .b({1'b0, dB.n0}),
      .p(ga[k])
    );

    vg_mul #(
      .AW(CF + 2),
      .BW(GF + 17),
      .CH(19)
    ) u_gb (
      .clk,
      .ce,
      .a({1'b0, c_last[k]}),
      .b({1'b0, dB.n1}),
      .p(gb[k])
    );
  end

  always_ff @(posedge clk)
    if (ce)
      for (int k = 0; k < 4; k++) begin
        sma[k] <= (CF + 2)'(va[k]) + (CF + 2)'(jn6 ? vb[k] : cea6[k]);
        smb[k] <= (CF + 2)'(vb[k]) + (CF + 2)'(ceb6[k]);
        pt7[k] <= pc6 ? c_last[k] : va[k];
        pa[k]  <= cum_t'(((CMW + 1)'(la7) * (CMW + 1)'(sma[k])) >> 1);
        pb[k]  <= cum_t'(((CMW + 1)'(lb7) * (CMW + 1)'(smb[k])) >> 1);
        s1a[k] <= AW'(pa[k]) + (jn8 ? '0 : AW'(fa8[k]));
        s1b[k] <= jn8 ? '0 : AW'(pb[k]) + AW'(fb8[k]) - (pad ? AW'(acc[k]) : '0);
        bs[k]  <= dC.pt ? '0 : AW'(ga[k]) + AW'(gb[k]);
        bs2[k] <= dC.pt ? AW'(pt9[k]) : pad ? s1a[k] + s1b[k] : -s1a[k] - s1b[k];
        tot[k] <= bs[k] + bs2[k];
      end

  // average = total / rho, saturated to 1.0; a point sample passes through
  typedef struct packed {
    logic                pt;
    rho_t                rho;
    logic [3:0]          z,   one;  // result is 0; result is 1.0
    logic [3:0][GF+16:0] rem;
    logic [3:0][CF-1:0]  q;
  } dv_t;

  dv_t dv[DVS+1];

  // DIV_BPS quotient bits of all channels.
  function automatic dv_t dstep(input dv_t x);
    dv_t            r;
    logic [GF+16:0] t;
    r = x;
    if (!x.pt)
      for (int c = 0; c < 4; c++) begin
        for (int b = 0; b < DIV_BPS; b++) begin
          t        = {r.rem[c][GF+15:0], r.q[c][CF-1]};
          r.q[c]   = {r.q[c][CF-2:0], t >= {1'b0, x.rho}};
          r.rem[c] = t >= {1'b0, x.rho} ? t - {1'b0, x.rho} : t;
        end
      end
    return r;
  endfunction

  logic [3:0][AW:0] num;  // total + rho / 2
  sd_t              dV;  // aligned with it

  always_ff @(posedge clk)
    if (ce) begin
      dV   <= dU;
      tot1 <= tot;
      for (int k = 0; k < 4; k++) num[k] <= (AW + 1)'($unsigned(tot[k])) + (AW + 1)'(dU.rho >> 1);
    end

  always_ff @(posedge clk)
    if (ce) begin
      if (v[TD]) begin
        dv[0].pt  <= dV.pt;
        dv[0].rho <= dV.rho;
        for (int k = 0; k < 4; k++) begin
          dv[0].z[k]   <= $signed(tot1[k]) <= 0;
          dv[0].one[k] <= (num[k] >> CF) >= (AW + 1)'(dV.rho);
          dv[0].rem[k] <= dV.pt ? (GF + 17)'(tot1[k]) : (GF + 17)'(num[k] >> CF);
          dv[0].q[k]   <= CF'(num[k]);
        end
      end
      for (int s = 0; s < DVS; s++) begin
        if (v[TD+1+s]) dv[s+1] <= dstep(dv[s]);
      end
    end

  // wide filters fade to the average colour
  dv_t dz;
  assign dz = dv[DVS];
  chan_t [3:0] a0;  // average colour under the filter
  always_comb
    for (int k = 0; k < 4; k++) begin
      a0[k] = dz.pt ? chan_t'(dz.rem[k]) : dz.z[k] ? '0 : dz.one[k] ? ONE : chan_t'(dz.q[k]);
    end
  logic [3:0][2*GF+2:0] m1, m2;
  logic fade, pt_a, pt_b;  // mix with the average of the whole ramp; point sample
  logic [3:0][GF+2:0] ms;
  always_comb
    for (int k = 0; k < 4; k++) ms[k] = (GF + 3)'((m1[k] + m2[k] + (2 * GF + 3)'(G1 >> 1)) >> GF);
  chan_t [3:0] a1, a2;
  col_t a3, a4;
  wire [GF+16:0] ra2 = {dz.rho, 1'b0} - (GF + 17)'(G1);
  ofs_t ra, rn;  // weight of the average; 1.0 - ra
  chan_t [3:0] ab;
  logic fade1, pt_1;

  // repeat and reflect: from half a period on, fade to the average of the ramp
  always_ff @(posedge clk)
    if (ce) begin
      fade1 <= !dz.pt && !pad && dz.rho >= (rho_t'(G1) >> 1);
      ra    <= ra2 > (GF + 17)'(G1) ? G1 : ofs_t'(ra2);
      rn    <= ra2 > (GF + 17)'(G1) ? '0 : G1 - ofs_t'(ra2);
      ab    <= a0;
      pt_1  <= dz.pt;
      fade  <= fade1;
      a1    <= ab;
      pt_a  <= pt_1;
      for (int k = 0; k < 4; k++) begin
        m1[k] <= (2 * GF + 3)'(acc[k] >> GF) * (2 * GF + 3)'(ra);
        m2[k] <= (2 * GF + 3)'(ab[k]) * (2 * GF + 3)'(rn);
        a2[k] <= fade ? clamp1(64'(ms[k])) : a1[k];
      end
      pt_b <= pt_a;
      a4   <= a3;
    end

  // rounding must not make a channel larger than alpha
  always_comb begin
    a3 = '{r: a2[0], g: a2[1], b: a2[2], a: a2[3]};
    if (pre && !pt_b) begin
      if (a3.r > a3.a) a3.r = a3.a;
      if (a3.g > a3.a) a3.g = a3.a;
      if (a3.b > a3.a) a3.b = a3.a;
    end
  end

  vg_premul u_pre (
    .clk,
    .ce,
    .en(!pre),
    .d (a4),
    .q
  );
  wire unused = &{1'b0, dv_u, dv_o, dv_x, dv_r, v[NP:TQ+1], v[TD-1:T1+3], rw_n};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  // table
  `VG_CHK(a_set, set_go |-> !set_busy && !busy, "the table is built while it is used")
  `VG_CHK(a_use, vi |-> !set_busy, "a look-up before the table is complete")
  `VG_CHK(a_write, rw_we |-> !set_busy && int'(rw_n) < N, "a stop is written while it is read")
  `VG_CHK(a_read, us == U_READ |-> int'(un) < N, "a stop behind the last one is used")
  `VG_CHK(a_stops, set_busy || busy |-> $stable({n_stops, pre})
                   && n_stops >= 2 && int'(n_stops) <= N, "number of stops")
  `VG_CHK(a_color,
          us == U_DIV |-> uc[0] <= ONE && uc[1] <= ONE && uc[2] <= ONE && uc[3] <= ONE && uo <= G1,
          "a stop is out of range")
  `VG_CHK(a_div, us == U_DIV && dv_v |-> !dv_o, "length of an interval")
  `VG_WARN(w_order, us == U_DIV |-> uo >= uo_p, "the stops are not in order")
  logic ck_ord;  // the stops of the table are in order
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) ck_ord <= 1'b1;
    else if (set_go) ck_ord <= 1'b1;
    else if (us == U_DIV && uo < uo_p) ck_ord <= 1'b0;
  for (genvar k = 0; k < 4; k++) begin : g_ck
    `VG_CHK(a_area,
            us == U_SUM && ck_ord |-> uw[k] <= ONE && ufits(128'(acc[k]) + 128'(area[k]), CMW),
            "the integral overflows")
    `VG_CHK(a_rest, v[T1+2] && ck_ord && dA.sa |-> acc[k] >= e2a.s1[k], "rest of the integral")
    `VG_CHK(a_total, v[TD] && dV.pt |-> $signed(tot1[k]) >= 0 && $signed(tot1[k]) <= AW'(ONE),
            "colour of a point sample")
    `VG_CHK(a_quot, v[TQ+1] && !dz.pt && !dz.z[k] && !dz.one[k] |-> dz.rem[k] < (GF + 17)'(dz.rho),
            "remainder of the average")
  end
  // look-up
  `VG_CHK(a_index,
          v[TR] |-> {1'b0, ia[SR]} < (IW + 1)'(n_stops) && {1'b0, ib[SR]} < (IW + 1)'(n_stops),
          "a stop behind the last one")
  logic [1:0][IW-1:0] ck_ir, ck_i1;  // the two intervals, with xr/yr and with xa1/xb1
  always_ff @(posedge clk)
    if (ce) begin
      if (v[TR]) ck_ir <= {ib[SR], ia[SR]};
      if (v[T1]) ck_i1 <= ck_ir;
    end
  `VG_CHK(
      a_same,
      v[T1+1] |-> same1 == (ck_i1[0] == ck_i1[1]) && last1 == (int'(ck_i1[0]) == int'(n_stops) - 1),
      "wrong decision between one interval, two, and the last stop")
  `VG_CHK(a_found, v[T1+1] && ck_ord |-> xa1 >= ea.o0 && xb1 >= eb.o0 && (last1 || xa1 < ea.o1),
          "position outside of its interval")
  localparam logic signed [3*GF+3:0] CK_ONE = (3 * GF + 4)'(G1);
  `VG_CHK(a_ta, v[T1+4] && ck_ord |-> tma >= 0 && (tma >>> GF) <= CK_ONE,
          "position inside of the first interval")
  `VG_CHK(a_tb, v[T1+4] && ck_ord |-> tmb >= 0 && (tmb >>> GF) <= CK_ONE,
          "position inside of the last interval")
  `VG_CHK(a_length, v[T1+2] && ck_ord && pad && same2 |-> xb2t >= xa2t, "a negative length")
  `VG_CHK(a_length_a, v[T1+2] && ck_ord && dA.sa |-> e2a.o1 >= xa2t, "a negative length")
  `VG_CHK(a_length_b, v[T1+2] && ck_ord && dA.sb |-> e2b.o1 >= xb2t, "a negative length")
  `VG_CHK(a_rho, v[TD] |-> dV.pt || dV.rho != 0, "division by 0")
  `VG_HOLD(a_out, vo, ro, q)
  `VG_CHK(a_range, vo |-> col_ok(q), "colour larger than 1.0")
  `VG_BALANCE(a_jobs, ck_job, vi && ri, vo && ro, !busy)
`endif
endmodule
