//==================================================================================================
// File    : vg_color.sv
// Project : Tessara-VG
// Contains: vg_premul, vg_unpremul, vg_gamma_inv, vg_gamma_fwd, vg_luma, vg_convert, vg_color_xform
// Purpose : Pipelined colour blocks
// Used by : vg_pixel, vg_ramp, vg_tex, vg_rop
// C model : convert(), color_transform() and their helpers in sw/cmodel/vg_core.c
//
// Premultiply, unpremultiply, sRGB, luminance, colour-space conversion and the OpenVG colour
// transform.  All accept one colour per enabled clock (ce) and have a fixed latency, given in
// vg_pkg; valid bits are kept by the caller.
//==================================================================================================

// Colour times alpha, rounded; latency PRE_LAT.  en = 0: the colour passes unchanged.
// The product is spread over both stages: colour times the halves of alpha; sum and rounding.
`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_premul
  import vg_pkg::*, vg_rom_pkg::*;
(
  input  logic clk,
  input  logic ce,
  input  logic en,   // 0: pass
  input  col_t d,
  output col_t q
);
  localparam int H = (CF + 1) / 2;  // bits of the lower half
  logic       [2:0][    CF+H:0] pl;  // products with the lower half
  logic       [2:0][2*CF+1-H:0] ph;  // .. with the upper half
  chan_t                        a;
  chan_t      [2:0]             c;
  wire chan_t                   m = en ? d.a : ONE;
  assign c = {d.r, d.g, d.b};

  // sum of the partial products, rounded
  function automatic chan_t total(input logic [CF+H:0] l, input logic [2*CF+1-H:0] h);
    return chan_t'(({h, H'(0)} + (2 * CF + 2)'(l) + (2 * CF + 2)'(ONE >> 1)) >> CF);
  endfunction

  always_ff @(posedge clk)
    if (ce) begin
      for (int i = 0; i < 3; i++) begin
        pl[i] <= (CF + H + 1)'(c[i]) * (CF + H + 1)'(m[H-1:0]);
        ph[i] <= (2 * CF + 2 - H)'(c[i]) * (2 * CF + 2 - H)'(m[CF:H]);
      end
      a <= d.a;
      q <= '{r: total(pl[2], ph[2]), g: total(pl[1], ph[1]), b: total(pl[0], ph[0]), a: a};
    end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  // colours in range stay in range; with the product no channel is larger than alpha
  logic [2:1] ck_ok, ck_en;  // in the stages: input in range, en
  initial ck_ok = '0;
  always_ff @(posedge clk)
    if (ce) begin
      ck_ok <= {ck_ok[1], col_ok(d)};
      ck_en <= {ck_en[1], en};
    end
  `VG_CHK_NR(a_range, ck_ok[2] |-> col_ok(q) && (!ck_en[2] || pre_ok(q)), "colour out of range")
`endif
endmodule

// c / a for three channels, latency UNP_LAT: restoring division, DIV_BPS quotient bits per stage.
module vg_unpremul
  import vg_pkg::*, vg_rom_pkg::*;
(
  input  logic clk,
  input  logic ce,
  input  logic en,   // 0: pass
  input  col_t d,
  output col_t q
);
  localparam int NS = CF / DIV_BPS;

  typedef struct packed {
    logic               byp, zero;  // pass the input; alpha is zero
    logic [2:0]         one;        // c >= a: result is 1.0
    chan_t              a;
    chan_t [2:0]        rem;        // partial remainder, or the input when byp
    logic [2:0][CF-1:0] q;
  } st_t;

  st_t s[NS+1];

  // Stage k: the next DIV_BPS quotient bits of all channels.
  function automatic st_t step(input st_t x, input int k);
    st_t           r;
    logic [CF+1:0] t;
    r = x;
    if (!x.byp)
      for (int c = 0; c < 3; c++) begin
        for (int b = 0; b < DIV_BPS; b++) begin
          t = {r.rem[c], x.a[CF-k*DIV_BPS-b]};  // next bit of a >> 1: rounding term
          if (t >= {1'b0, x.a}) begin
            r.rem[c] = chan_t'(t - {1'b0, x.a});
            r.q[c]   = {r.q[c][CF-2:0], 1'b1};
          end else begin
            r.rem[c] = chan_t'(t);
            r.q[c]   = {r.q[c][CF-2:0], 1'b0};
          end
        end
      end
    return r;
  endfunction

  always_ff @(posedge clk)
    if (ce) begin
      s[0].byp  <= !en || d.a == ONE;
      s[0].zero <= d.a == 0;
      s[0].one  <= {d.r >= d.a, d.g >= d.a, d.b >= d.a};
      s[0].a    <= d.a;
      s[0].rem  <= {d.r, d.g, d.b};
      s[0].q    <= '0;
      for (int k = 0; k < NS; k++) s[k+1] <= step(s[k], k);
    end

  // Result of a channel, with the cases that need no division.
  function automatic chan_t sel(input st_t x, input int c);
    return x.byp ? x.rem[c] : x.zero ? '0 : x.one[c] ? ONE : chan_t'(x.q[c]);
  endfunction
  assign q = {sel(s[NS], 2), sel(s[NS], 1), sel(s[NS], 0), s[NS].a};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  logic [NS+1:0] ck_ok;  // the input was in range, for each stage
  initial ck_ok = '0;
  always_ff @(posedge clk) if (ce) ck_ok <= {ck_ok[NS:0], col_ok(d)};
  `VG_CHK_NR(a_range, ck_ok[NS] |-> col_ok(q), "colour out of range")
  for (genvar c = 0; c < 3; c++) begin : g_ck
    `VG_CHK_NR(a_rest,
               ck_ok[NS] && !s[NS].byp && !s[NS].zero && !s[NS].one[c] |-> s[NS].rem[c] < s[NS].a,
               "remainder of the division")
  end
`endif
endmodule

// sRGB -> linear, one channel, latency INV_LAT: a line near 0, else table and interpolation.
module vg_gamma_inv
  import vg_pkg::*, vg_rom_pkg::*;
(
  input  logic  clk,
  input  logic  ce,
  input  logic  en,   // 0: pass
  input  chan_t c,
  output chan_t q
);
  localparam int G = 24 - CF;  // the tables have 24 fraction bits
  logic byp1, byp2, lin1, lin2;  // pass the input; below the knee
  chan_t c1, c2;
  logic [ROM_INV_AW+ROM_INV_DW-1:0] rom;
  logic [23:0] v1, base2;
  logic signed [40:0]               p2;
  wire [23:0]                       v = 24'(c) << G;
  // verilog_format: off
  wire signed [40:0]                pr = lin1 ? 41'(v1) * 41'(Q_INV_SLOPE) :
      41'($signed(rom[ROM_INV_DW-1:0])) * 41'($signed({1'b0, v1[13:0]}));
  // verilog_format: on
  wire signed [40:0] sh = lin2 ? p2 >>> 24 : p2 >>> 14;
  wire signed [25:0] sum = 26'($signed({2'b0, base2})) + 26'(sh) + 26'(1 << (G - 1));

  always_ff @(posedge clk)
    if (ce) begin
      byp1  <= !en || c >= ONE;
      c1    <= c;
      v1    <= v;
      lin1  <= v <= 24'(Q_INV_KNEE);
      rom   <= ROM_INV[v[23:14]];
      byp2  <= byp1;
      c2    <= c1;
      lin2  <= lin1;
      p2    <= pr;
      base2 <= lin1 ? '0 : rom[ROM_INV_DW+:24];
      q     <= byp2 ? c2 : clamp1(64'(sum >>> G));
    end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  logic [3:1] ck_ok;
  initial ck_ok = '0;
  always_ff @(posedge clk) if (ce) ck_ok <= {ck_ok[2:1], c <= ONE};
  `VG_CHK_NR(a_sum, ck_ok[2] && !byp2 |-> sum >= 0, "a negative value")
  `VG_CHK_NR(a_range, ck_ok[3] |-> q <= ONE, "value out of range")
`endif
endmodule

// linear -> sRGB, one channel, latency FWD_LAT.  The table has one row per octave below 1.0.
module vg_gamma_fwd
  import vg_pkg::*, vg_rom_pkg::*;
(
  input  logic  clk,
  input  logic  ce,
  input  logic  en,   // 0: pass
  input  chan_t c,
  output chan_t q
);
  localparam int G = 24 - CF;  // the tables have 24 fraction bits
  logic [3:0] byp;  // pass the input
  logic lin1, lin2, lin3;  // below the knee
  chan_t c1, c2, c3;
  logic [23:0] v1, base3;
  logic [3:0] k, k1;  // octave: position of the leading one
  logic        [                     22:0] n2;  // mantissa below the leading one
  logic        [ROM_FWD_AW+ROM_FWD_DW-1:0] rom;
  logic        [                     15:0] v2;
  logic signed [                     44:0] p3;
  wire         [                     23:0] v = 24'(c) << G;

  always_comb begin
    k = 4'd9;
    for (int i = 9; i >= 0; i--) begin
      if (v[23-i]) k = 4'(i);
    end
  end

  wire        [23:0] nrm = v1 << k1;
  wire signed [44:0] sh = lin3 ? p3 >>> 24 : p3 >>> 16;
  wire signed [25:0] sum = 26'($signed({2'b0, base3})) + 26'(sh) + 26'(1 << (G - 1));

  always_ff @(posedge clk)
    if (ce) begin
      byp <= {byp[2:0], !en || c >= ONE};
      c1 <= c;
      v1 <= v;
      k1 <= k;
      lin1 <= v <= 24'(Q_FWD_KNEE);
      c2 <= c1;
      lin2 <= lin1;
      v2 <= v1[15:0];
      n2 <= nrm[22:0];
      rom <= ROM_FWD[{k1, nrm[22:16]}];
      c3 <= c2;
      lin3 <= lin2;
      base3 <= lin2 ? '0 : rom[ROM_FWD_DW +: 24];
      // verilog_format: off
      p3 <= lin2 ? 45'(v2) * 45'(Q_FWD_SLOPE) :
          45'($signed(rom[ROM_FWD_DW-1:0])) * 45'($signed({1'b0, n2[15:0]}));
      // verilog_format: on
      q <= byp[2] ? c3 : clamp1(64'(sum >>> G));
    end

  wire unused = &{1'b0, byp[3], n2[22:16]};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  logic [4:1] ck_ok;
  initial ck_ok = '0;
  always_ff @(posedge clk) if (ce) ck_ok <= {ck_ok[3:1], c <= ONE};
  `VG_CHK_NR(a_sum, ck_ok[3] && !byp[2] |-> sum >= 0, "a negative value")
  `VG_CHK_NR(a_range, ck_ok[4] |-> q <= ONE, "value out of range")
`endif
endmodule

// Luminance of a linear colour (0.2126 R + 0.7152 G + 0.0722 B), latency LUM_LAT.
module vg_luma
  import vg_pkg::*, vg_rom_pkg::*;
(
  input  logic  clk,
  input  logic  ce,
  input  col_t  d,
  output chan_t q
);
  logic [47:0] r, g, b;
  wire [47:0] s = r + g + b + 48'(1 << 23);

  always_ff @(posedge clk)
    if (ce) begin
      r <= 48'(d.r) * 48'(Q_LUM_R);
      g <= 48'(d.g) * 48'(Q_LUM_G);
      b <= 48'(d.b) * 48'(Q_LUM_B);
      q <= clamp1(64'(s >> 24));
    end
endmodule

// Colour-space conversion, convert() of the C core.  from/to are constant during a draw.  Stages
// that a user of the block never needs are left out by the HAS_ parameters; latency conv_lat().
// Order: unpremultiply, to linear, luminance, to sRGB, premultiply.
module vg_convert
  import vg_pkg::*, vg_rom_pkg::*;
#(
  parameter bit HAS_INV = 1,  // has the sRGB -> linear stage
  parameter bit HAS_LUM = 1,  // has the luminance stage
  parameter bit HAS_FWD = 1   // has the linear -> sRGB stage
) (
  input  logic clk,
  input  logic rst_n,
  input  logic ce,
  input  cs_t  from,   // encoding of d
  input  cs_t  to,     // encoding of q
  input  col_t d,
  output col_t q
);
  wire diff = from != to, conv = from.srgb != to.srgb || from.lum != to.lum;
  wire tolum = conv && to.lum && !from.lum;  // colour to luminance
  wire en_u = diff && from.pre;  // unpremultiply
  wire en_i = conv && from.srgb && (!to.srgb || tolum);  // to linear light
  wire en_f = conv && to.srgb && (!from.srgb || tolum);  // to sRGB
  wire en_p = diff && to.pre;  // premultiply
  wire rep = conv && (from.lum || to.lum);  // copy one channel to all three
  col_t u, i, l, f;  // after unpremultiply, inverse gamma, luminance, forward gamma
  vg_unpremul u_unp (
    .clk,
    .ce,
    .en(en_u),
    .d,
    .q (u)
  );
  if (HAS_INV) begin : g_inv
    vg_gamma_inv r (
      .clk,
      .ce,
      .en(en_i),
      .c (u.r),
      .q (i.r)
    );
    vg_gamma_inv g (
      .clk,
      .ce,
      .en(en_i),
      .c (u.g),
      .q (i.g)
    );
    vg_gamma_inv b (
      .clk,
      .ce,
      .en(en_i),
      .c (u.b),
      .q (i.b)
    );
    vg_dly #(CF + 1, INV_LAT) a (
      .clk,
      .rst_n,
      .ce,
      .d(u.a),
      .q(i.a)
    );
  end else begin : g_ninv
    assign i = u;
    wire unused = en_i;
  end
  if (HAS_LUM) begin : g_lum
    chan_t y;
    col_t  t;
    vg_luma u_l (
      .clk,
      .ce,
      .d(i),
      .q(y)
    );
    vg_dly #(4 * (CF + 1), LUM_LAT) c (
      .clk,
      .rst_n,
      .ce,
      .d(i),
      .q(t)
    );
    wire chan_t s = tolum ? y : t.r;
    assign l = rep ? {s, s, s, t.a} : t;
  end else begin : g_nlum
    assign l = rep ? {i.r, i.r, i.r, i.a} : i;
    wire unused = tolum;
  end
  if (HAS_FWD) begin : g_fwd
    vg_gamma_fwd r (
      .clk,
      .ce,
      .en(en_f),
      .c (l.r),
      .q (f.r)
    );
    vg_gamma_fwd g (
      .clk,
      .ce,
      .en(en_f),
      .c (l.g),
      .q (f.g)
    );
    vg_gamma_fwd b (
      .clk,
      .ce,
      .en(en_f),
      .c (l.b),
      .q (f.b)
    );
    vg_dly #(CF + 1, FWD_LAT) a (
      .clk,
      .rst_n,
      .ce,
      .d(l.a),
      .q(f.a)
    );
  end else begin : g_nfwd
    assign f = l;
    wire unused = en_f;
  end
  vg_premul u_pre (
    .clk,
    .ce,
    .en(en_p),
    .d (f),
    .q
  );
  wire unused_rst = &{1'b0, rst_n};
endmodule

// OpenVG colour transform on a premultiplied colour, latency XFORM_LAT:
// unpremultiply, scale and bias each channel, clamp, premultiply.
module vg_color_xform
  import vg_pkg::*, vg_rom_pkg::*;
(
  input  logic                      clk,
  input  logic                      ce,
  input  logic                      en,     // 0: pass
  input  logic signed [3:0][  23:0] scale,  // S.16, r g b a in 0 1 2 3
  input  logic signed [3:0][CF+1:0] bias,   // S.CF
  input  col_t                      d,
  output col_t                      q
);
  col_t u, t;
  logic signed [3:0][46:0] p;
  vg_unpremul u_unp (
    .clk,
    .ce,
    .en,
    .d,
    .q(u)
  );
  chan_t [3:0] c, o;  // r g b a in 0 1 2 3
  col_t u1;
  assign c = {u.a, u.b, u.g, u.r};
  always_comb
    for (int i = 0; i < 4; i++) o[i] = clamp1(64'($signed(p[i]) >>> 16) + 64'($signed(bias[i])));

  always_ff @(posedge clk)
    if (ce) begin
      for (int i = 0; i < 4; i++) p[i] <= 47'($signed({1'b0, c[i]})) * 47'($signed(scale[i]));
      u1 <= u;
      t  <= en ? {o[0], o[1], o[2], o[3]} : u1;
    end

  vg_premul u_pre (
    .clk,
    .ce,
    .en,
    .d(t),
    .q
  );
endmodule
