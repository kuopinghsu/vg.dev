//==================================================================================================
// File    : vg_lib.sv
// Project : OpenVG 1.1 accelerator
// Contains: vg_fifo, vg_dly, vg_vpipe, vg_div_bank, vg_sqrt_bank, vg_mod
// Purpose : Small building blocks: FIFO, delay line, divider and root banks
// C model : integer division and sqrtw() in sw/cmodel/vg_core.c
//
// The memories in this file are read in the same clock (FIFO) or are one word shorter than
// their delay (delay line).  They are built from registers and stay inside the core; memories
// for SRAM macros are in vg_sram.
//==================================================================================================

// First-word-fall-through FIFO: q is valid as soon as vo is 1.  D is a power of two.
// A full FIFO takes no word, even when one leaves in the same clock.
module vg_fifo #(
  parameter int W = 8,  // bits per word
  parameter int D = 8   // words
) (
  input  logic               clk,
  input  logic               rst_n,
  input  logic               clr,  // empty the FIFO
  input  logic               vi,   // write side
  output logic               ri,
  input  logic [W-1:0]       d,
  output logic               vo,  // read side
  input  logic               ro,
  output logic [W-1:0]       q,
  output logic [$clog2(D):0] cnt  // words inside
);
  localparam int AW = $clog2(D);
  logic [W-1:0]  mem [D];
  logic [AW-1:0] wp, rp;  // next word to write, to read
  assign ri = cnt != (AW+1)'(D);
  assign vo = cnt != 0;
  assign q = mem[rp];
  wire push = vi && ri, pop = vo && ro;
  always_ff @(posedge clk)
    if (push) mem[wp] <= d;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      wp <= '0;
      rp <= '0;
      cnt <= '0;
    end else if (clr) begin
      wp <= '0;
      rp <= '0;
      cnt <= '0;
    end else if (push || pop) begin
      if (push) wp <= wp + 1'b1;
      if (pop) rp <= rp + 1'b1;
      cnt <= cnt + (AW+1)'(push) - (AW+1)'(pop);
    end
endmodule

// Delay by N enabled clocks: a circular buffer plus an output register.
module vg_dly #(
  parameter int W = 8,  // bits per word
  parameter int N = 1   // delay in enabled clocks, 0: a wire
) (
  input  logic         clk,
  input  logic         rst_n,
  input  logic         ce,  // clock enable
  input  logic [W-1:0] d,
  output logic [W-1:0] q
);
  if (N == 0) begin : g_wire
    assign q = d;
    wire unused = &{1'b0, clk, rst_n, ce};
  end else if (N == 1) begin : g_reg
    always_ff @(posedge clk)
      if (ce) q <= d;
    wire unused = &{1'b0, rst_n};
  end else begin : g_ram
    localparam int M = N - 1, AW = M > 1 ? $clog2(M) : 1;
    logic [W-1:0]  mem [M];
    logic [AW-1:0] p;  // oldest word: read, then overwritten

    always_ff @(posedge clk)
      if (ce) begin
        q <= mem[p];
        mem[p] <= d;
      end

    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n) p <= '0;
      else if (ce) p <= p == AW'(M - 1) ? '0 : p + 1'b1;
  end
endmodule

// Valid bits of an N-stage pipeline.  busy: something is inside.
module vg_vpipe #(
  parameter int N = 1  // stages
) (
  input  logic       clk,
  input  logic       rst_n,
  input  logic       ce,
  input  logic       vi,
  output logic       vo,
  output logic       busy,
  output logic [N:0] v  // v[k]: stage k holds valid data, v[0] = vi
);
  logic [N:1] s;
  assign v = {s, vi};
  assign vo = s[N];
  assign busy = |s;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) s <= '0;
    else if (ce) s <= v[N-1:0];
endmodule

// Unsigned division num / den by U iterative units used in turn, results in order.
// The quotient has QW bits; ovf is set (q all ones) when it does not fit.  den != 0.
// Throughput: one division per ceil((ITER+2)/U) clocks, ITER = ceil(QW/BPS).
// C divisions sharing one denominator are done together; T is a tag that travels along.
module vg_div_bank #(
  parameter int NW  = 32,  // bits of the numerator
  parameter int DW  = 16,  // bits of the denominator
  parameter int QW  = 16,  // bits of the quotient
  parameter int C   = 1,   // divisions with a common denominator
  parameter int T   = 1,   // bits of the tag
  parameter int U   = 1,   // iterative units
  parameter int BPS = 1    // quotient bits per clock
) (
  input  logic                 clk,
  input  logic                 rst_n,
  input  logic                 vi,
  output logic                 ri,
  input  logic [C-1:0][NW-1:0] num,
  input  logic [DW-1:0]        den,
  input  logic [T-1:0]         ti,
  output logic                 vo,
  input  logic                 ro,
  output logic [C-1:0][QW-1:0] q,     // quotient, rounded down
  output logic [C-1:0]         ovf,   // quotient did not fit
  output logic [C-1:0]         inex,  // remainder is not zero
  output logic [T-1:0]         to,
  output logic                 busy
);
  localparam int ITER = (QW + BPS - 1) / BPS, QX = ITER * BPS;  // quotient bits produced
  localparam int PW   = NW > QX + DW ? NW : QX + DW;            // padded numerator
  localparam int UW   = U > 1 ? $clog2(U) : 1, CW = $clog2(ITER + 1);

  typedef struct packed {
    logic [DW-1:0]        den;
    logic [C-1:0][DW:0]   rem;  // partial remainder
    logic [C-1:0][QX-1:0] q;    // numerator bits out, quotient bits in
    logic [C-1:0]         ovf;
    logic [T-1:0]         t;
  } st_t;

  st_t           s [U];   // one division per unit
  logic [U-1:0]  act;     // unit in use
  logic [CW-1:0] n [U];   // clocks left
  logic [UW-1:0] wp, rp;  // unit for the next input, next output
  function automatic logic [UW-1:0] inc(input logic [UW-1:0] p);
    return p == UW'(U - 1) ? '0 : p + 1'b1;
  endfunction
  assign ri = !act[wp];
  assign vo = act[rp] && n[rp] == 0;
  assign busy = |act;
  assign to = s[rp].t;
  for (genvar c = 0; c < C; c++) begin : g_out
    wire big = s[rp].ovf[c] || (QX > QW && |(s[rp].q[c] >> QW));
    assign ovf[c] = big;
    assign q[c] = big ? '1 : QW'(s[rp].q[c]);
    assign inex[c] = s[rp].rem[c] != 0;
  end

  // First state: the upper part of the numerator is the first remainder.
  function automatic st_t load(input logic [C-1:0][NW-1:0] a, input logic [DW-1:0] b,
      input logic [T-1:0] t);
    st_t           r;
    logic [PW-1:0] p;
    r.den = b;
    r.t = t;
    for (int c = 0; c < C; c++) begin
      p = PW'(a[c]);
      r.ovf[c] = (p >> QX) >= PW'(b);
      r.rem[c] = (DW+1)'(p >> QX);
      r.q[c] = QX'(p);
    end
    return r;
  endfunction

  // One clock of restoring division: BPS times shift, compare, subtract.
  function automatic st_t step(input st_t x);
    st_t         r;
    logic [DW:0] t;
    r = x;
    for (int c = 0; c < C; c++)
      for (int b = 0; b < BPS; b++) begin
        t = {r.rem[c][DW-1:0], r.q[c][QX-1]};
        if (t >= {1'b0, r.den}) begin
          r.rem[c] = t - {1'b0, r.den};
          r.q[c] = {r.q[c][QX-2:0], 1'b1};
        end else begin
          r.rem[c] = t;
          r.q[c] = {r.q[c][QX-2:0], 1'b0};
        end
      end
    return r;
  endfunction

  always_ff @(posedge clk) begin
    for (int i = 0; i < U; i++)
      if (act[i] && n[i] != 0) s[i] <= step(s[i]);
    if (vi && ri) s[wp] <= load(num, den, ti);
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      act <= '0;
      wp <= '0;
      rp <= '0;
      for (int i = 0; i < U; i++) n[i] <= '0;
    end else begin
      for (int i = 0; i < U; i++)
        if (act[i] && n[i] != 0) n[i] <= n[i] - 1'b1;
      if (vo && ro) begin
        act[rp] <= 1'b0;
        rp <= inc(rp);
      end
      if (vi && ri) begin
        act[wp] <= 1'b1;
        n[wp] <= CW'(ITER);
        wp <= inc(wp);
      end
    end
endmodule

// sqrtw() of the C core: shift an NW-bit value right by an even amount until it fits
// 64 bits, take the integer root (2 result bits per clock), shift back.  U units in turn.
module vg_sqrt_bank #(
  parameter int NW = 64,                                 // bits of the operand
  parameter int T  = 1,                                  // bits of the tag
  parameter int U  = 1,                                  // iterative units
  parameter int RW = 32 + (NW > 64 ? (NW - 63) / 2 : 0)  // bits of the root
) (
  input  logic          clk,
  input  logic          rst_n,
  input  logic          vi,
  output logic          ri,
  input  logic [NW-1:0] a,
  input  logic [T-1:0]  ti,
  output logic          vo,
  input  logic          ro,
  output logic [RW-1:0] r,
  output logic [T-1:0]  to,
  output logic          busy
);
  localparam int UW = U > 1 ? $clog2(U) : 1, SW = 6;

  // rem <= 2 * root
  typedef struct packed {
    logic [63:0]   a;     // operand bits not used yet
    logic [32:0]   rem;   // remainder
    logic [31:0]   root;  // root so far
    logic [SW-1:0] sh;    // half the shift, undone at the output
    logic [T-1:0]  t;
  } st_t;

  st_t           s [U];   // one root per unit
  logic [U-1:0]  act;     // unit in use
  logic [4:0]    n [U];   // clocks left
  logic [UW-1:0] wp, rp;  // unit for the next input, next output
  function automatic logic [UW-1:0] inc(input logic [UW-1:0] p);
    return p == UW'(U - 1) ? '0 : p + 1'b1;
  endfunction
  assign ri = !act[wp];
  assign vo = act[rp] && n[rp] == 0;
  assign busy = |act;
  assign to = s[rp].t;
  assign r = RW'(s[rp].root) << s[rp].sh;

  // Find the smallest even shift that makes the operand fit 64 bits.
  function automatic st_t load(input logic [NW-1:0] v, input logic [T-1:0] t);
    st_t x;
    x = '0;
    x.t = t;
    for (int k = 0; 64 + 2 * k < NW; k++)
      if (|(v >> (64 + 2 * k))) x.sh = SW'(k + 1);
    x.a = 64'(v >> {x.sh, 1'b0});
    return x;
  endfunction

  // One clock: two result bits, digit by digit.
  function automatic st_t step(input st_t i);
    st_t         x;
    logic [34:0] tr, td;
    x = i;
    for (int k = 0; k < 2; k++) begin
      tr = {x.rem, x.a[63:62]};
      td = {1'b0, x.root, 2'b01};
      x.a = x.a << 2;
      if (tr >= td) begin
        x.rem = 33'(tr - td);
        x.root = {x.root[30:0], 1'b1};
      end else begin
        x.rem = 33'(tr);
        x.root = {x.root[30:0], 1'b0};
      end
    end
    return x;
  endfunction

  always_ff @(posedge clk) begin
    for (int i = 0; i < U; i++)
      if (act[i] && n[i] != 0) s[i] <= step(s[i]);
    if (vi && ri) s[wp] <= load(a, ti);
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      act <= '0;
      wp <= '0;
      rp <= '0;
      for (int i = 0; i < U; i++) n[i] <= '0;
    end else begin
      for (int i = 0; i < U; i++)
        if (act[i] && n[i] != 0) n[i] <= n[i] - 1'b1;
      if (vo && ro) begin
        act[rp] <= 1'b0;
        rp <= inc(rp);
      end
      if (vi && ri) begin
        act[wp] <= 1'b1;
        n[wp] <= 5'd16;
        wp <= inc(wp);
      end
    end
endmodule

// Signed a mod m (result 0 .. m-1), one per enabled clock; byp passes a through.
module vg_mod #(
  parameter int NW  = 30,           // bits of a and r
  parameter int DW  = 16,           // bits of m
  parameter int BPS = 2,            // numerator bits per stage
  parameter int LAT = NW / BPS + 2  // latency
) (
  input  logic                 clk,
  input  logic                 ce,
  input  logic                 byp,  // r = a
  input  logic signed [NW-1:0] a,
  input  logic [DW-1:0]        m,
  output logic signed [NW-1:0] r
);
  localparam int NS = NW / BPS;

  typedef struct packed {
    logic          byp, neg;  // pass a; a was negative
    logic [DW-1:0] m;
    logic [DW:0]   rem;  // remainder so far
    logic [NW-1:0] a;    // numerator bits left, or a itself with byp
  } st_t;

  st_t s [NS+1];

  // One stage of restoring division; the quotient is not kept.
  function automatic st_t step(input st_t i);
    st_t         o;
    logic [DW:0] t;
    o = i;
    if (!i.byp)
      for (int b = 0; b < BPS; b++) begin
        t = {o.rem[DW-1:0], o.a[NW-1]};
        o.a = o.a << 1;
        o.rem = t >= {1'b0, i.m} ? t - {1'b0, i.m} : t;
      end
    return o;
  endfunction

  // A negative a leaves |a| mod m; m minus that is the wanted remainder.
  wire [DW:0] back = {1'b0, s[NS].m} - s[NS].rem;

  always_ff @(posedge clk)
    if (ce) begin
      s[0] <= '{byp: byp, neg: a[NW-1] && !byp, m: m, rem: '0, a: a[NW-1] && !byp ? -a : a};
      for (int k = 0; k < NS; k++) s[k+1] <= step(s[k]);
      r <= s[NS].byp ? $signed(s[NS].a) :
          $signed(NW'(s[NS].neg && s[NS].rem != 0 ? back : s[NS].rem));
    end
endmodule
