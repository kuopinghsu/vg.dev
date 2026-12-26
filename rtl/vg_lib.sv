//==================================================================================================
// File    : vg_lib.sv
// Project : Tessara-VG
// Contains: vg_fifo, vg_cut, vg_copy, vg_dly, vg_vpipe, vg_mul, vg_div_bank, vg_sqrt_bank, vg_mod
// Purpose : Small building blocks: FIFO, cut, delay line, multiplier, divider and root banks
// C model : integer division and sqrtw() in sw/cmodel/vg_core.c
//
// The memories in this file are read in the same clock (FIFO) or are one word shorter than
// their delay (delay line).  They are built from registers and stay inside the core; memories
// for SRAM macros are in vg_sram.
//==================================================================================================

// First-word-fall-through FIFO: q is valid as soon as vo is 1.  D is a power of two.
// A full FIFO takes no word, even when one leaves in the same clock.
`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_fifo #(
  parameter int W = 8,  // bits per word
  parameter int D = 8   // words
) (
  input  logic               clk,
  input  logic               rst_n,
  input  logic               clr,    // empty the FIFO
  input  logic               vi,     // write side
  output logic               ri,
  input  logic [      W-1:0] d,
  output logic               vo,     // read side
  input  logic               ro,
  output logic [      W-1:0] q,
  output logic [$clog2(D):0] cnt     // words inside
);
  localparam int AW = $clog2(D);
  // The word at the head is in a register: q has no memory behind it.  A word that finds the FIFO
  // empty goes straight there, so it is at the output in the next clock.
  logic [W-1:0] mem[D];
  logic [AW-1:0] wp, rp;  // next word to write, to read
  assign ri = cnt != (AW + 1)'(D);
  wire push = vi && ri, pop = vo && ro;
  wire more = cnt > (AW + 1)'(1);  // the memory holds words
  wire next = !vo || pop;  // the output register takes a word
  wire skip = next && !more;  // .. from the input, if there is one
  always_ff @(posedge clk) begin
    if (push) mem[wp] <= d;
    if (next) q <= more ? mem[rp] : d;
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      wp  <= '0;
      rp  <= '0;
      cnt <= '0;
      vo  <= 1'b0;
    end else if (clr) begin
      wp  <= '0;
      rp  <= '0;
      cnt <= '0;
      vo  <= 1'b0;
    end else begin
      if (push && !skip) wp <= wp + 1'b1;
      if (next && more) rp <= rp + 1'b1;
      if (next) vo <= more || push;
      if (push || pop) cnt <= cnt + (AW + 1)'(push) - (AW + 1)'(pop);
    end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  if (D < 2 || (D & (D - 1)) != 0) begin : g_err
    $error("vg_fifo: D must be a power of 2");
  end
  `VG_CHK(a_level, cnt <= (AW + 1)'(D), "more words than places")
  `VG_CHK(a_valid, vo == (cnt != 0), "output valid and level disagree")
  `VG_CHK(a_pointer, AW'(wp - rp) == AW'(cnt - (AW + 1)'(vo)), "pointers and level disagree")
  `VG_HOLD(a_out, vo && !clr, ro, q)
  // every word comes out once, in order
  logic [W-1:0] ck_m[D];
  logic [AW-1:0] ck_w, ck_r;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {ck_w, ck_r} <= '0;
    else if (clr) {ck_w, ck_r} <= '0;
    else begin
      if (push) ck_m[ck_w] <= d;
      ck_w <= ck_w + AW'(push);
      ck_r <= ck_r + AW'(pop);
    end
  `VG_CHK(a_data, pop && !clr |-> q == ck_m[ck_r], "a word is lost, doubled or changed")
`endif
endmodule

// Pipeline cut: a register for data and valid, and another one for ready.  Two words fit, so a
// word can pass in every clock although ri does not depend on ro.
module vg_cut #(
  parameter int W = 8  // bits per word
) (
  input  logic         clk,
  input  logic         rst_n,
  input  logic         vi,     // input side
  output logic         ri,
  input  logic [W-1:0] d,
  output logic         vo,     // output side
  input  logic         ro,
  output logic [W-1:0] q
);
  logic [W-1:0] e;  // word that arrived while the output was not taken
  logic         full;  // .. it is valid
  assign ri = !full;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      vo   <= 1'b0;
      full <= 1'b0;
    end else if (!vo || ro) begin
      vo   <= vi || full;
      full <= 1'b0;
    end else if (vi) full <= 1'b1;

  always_ff @(posedge clk) begin
    if (!vo || ro) q <= full ? e : d;
    if (!full) e <= d;
  end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_full, full |-> vo, "the second word is there without the first one")
  `VG_HOLD(a_out, vo, ro, q)
  // every word comes out once, in order
  logic [W-1:0] ck_m[4];
  logic [1:0] ck_w, ck_r;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {ck_w, ck_r} <= '0;
    else begin
      if (vi && ri) ck_m[ck_w] <= d;
      ck_w <= ck_w + 2'(vi && ri);
      ck_r <= ck_r + 2'(vo && ro);
    end
  `VG_CHK(a_level, 2'(ck_w - ck_r) == 2'(vo) + 2'(full), "a word is lost or doubled")
  `VG_CHK(a_data, vo |-> q == ck_m[ck_r], "a word has changed")
`endif
endmodule

// Copy of a register word that changes rarely.  The load signal has a flip-flop of its own here,
// close to the word: one flip-flop for thousands of bits all over the chip would be too slow.  q
// changes two clocks after ld; d must be constant until then.
module vg_copy #(
  parameter int W = 8  // bits
) (
  input  logic         clk,
  input  logic         ld,   // copy d
  input  logic [W-1:0] d,
  output logic [W-1:0] q
);
  logic ld_q;
  always_ff @(posedge clk) begin
    ld_q <= ld;
    if (ld_q) q <= d;
  end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK_NR(a_stable, ld |=> $stable(d), "the source changes while it is copied")
`endif
endmodule

// Delay by N enabled clocks: a circular buffer plus an output register.
module vg_dly #(
  parameter int W = 8,  // bits per word
  parameter int N = 1   // delay in enabled clocks, 0: a wire
) (
  input  logic         clk,
  input  logic         rst_n,
  input  logic         ce,     // clock enable
  input  logic [W-1:0] d,
  output logic [W-1:0] q
);
  if (N == 0) begin : g_wire
    assign q = d;
    wire unused = &{1'b0, clk, rst_n, ce};
  end else if (N == 1) begin : g_reg
    always_ff @(posedge clk) if (ce) q <= d;
    wire unused = &{1'b0, rst_n};
  end else begin : g_ram
    localparam int M = N - 1, AW = M > 1 ? $clog2(M) : 1;
    logic [ W-1:0] mem                                       [M];
    logic [AW-1:0] p;  // oldest word: read, then overwritten

    always_ff @(posedge clk)
      if (ce) begin
        q      <= mem[p];
        mem[p] <= d;
      end

    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n) p <= '0;
      else if (ce) p <= p == AW'(M - 1) ? '0 : p + 1'b1;
  end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  if (N > 2) begin : g_chk
    `VG_CHK(a_pointer, int'(g_ram.p) < N - 1, "pointer behind the last word")
  end
  // the parity of every word, N enabled clocks later
  if (N > 0) begin : g_chk_d
    logic [N-1:0] ck_p, ck_n;  // parities; stage has been filled
    always_ff @(posedge clk) if (ce) ck_p <= N'({ck_p, ^d});
    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n) ck_n <= '0;
      else if (ce) ck_n <= N'({ck_n, 1'b1});
    `VG_CHK(a_data, ck_n[N-1] |-> ^q == ck_p[N-1], "a word comes at the wrong time")
  end
`endif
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
  output logic [N:0] v       // v[k]: stage k holds valid data, v[0] = vi
);
  logic [N:1] s;
  assign v    = {s, vi};
  assign vo   = s[N];
  assign busy = |s;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) s <= '0;
    else if (ce) s <= v[N-1:0];
endmodule

// Signed multiplier with a latency of two enabled clocks, for products too wide for one clock.
//   clock 1  a times each CH-bit part of b
//   clock 2  sum of the partial products
// Connect the wider operand to a.  Unsigned operands need a zero as their top bit.
module vg_mul #(
  parameter int AW = 32,  // bits of a
  parameter int BW = 32,  // bits of b
  parameter int CH = 17   // bits of b per partial product
) (
  input  logic                    clk,
  input  logic                    ce,   // clock enable
  input  logic signed [   AW-1:0] a,
  input  logic signed [   BW-1:0] b,
  output logic signed [AW+BW-1:0] p
);
  localparam int N = (BW + CH - 1) / CH;  // parts of b
  wire signed  [ N*CH-1:0]          bx = (N * CH)'(b);
  logic signed [    N-1:0][AW+CH:0] pp;  // partial products
  logic signed [AW+BW-1:0]          sum;

  always_ff @(posedge clk)
    if (ce) begin
      // only the top part of b has a sign
      for (int i = 0; i < N; i++) begin
        // verilog_format: off
        pp[i] <= (AW+CH+1)'(a) * (AW+CH+1)'($signed({i == N - 1 && bx[N*CH-1], bx[i*CH +: CH]}));
      end
        // verilog_format: on
      p <= sum;
    end

  always_comb begin
    sum = '0;
    for (int i = 0; i < N; i++) sum = sum + ((AW + BW)'($signed(pp[i])) <<< (i * CH));
  end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  // the product, two enabled clocks later
  logic signed [AW+BW-1:0] ck_p1, ck_p2;
  logic [1:0] ck_v;  // the first products are complete
  initial ck_v = '0;
  always_ff @(posedge clk)
    if (ce) begin
      ck_p1 <= (AW + BW)'(a) * (AW + BW)'(b);
      ck_p2 <= ck_p1;
      ck_v  <= {ck_v[0], 1'b1};
    end
  `VG_CHK_NR(a_product, ck_v[1] |-> p == ck_p2, "wrong product")
`endif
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
  input  logic                  clk,
  input  logic                  rst_n,
  input  logic                  vi,
  output logic                  ri,
  input  logic [ C-1:0][NW-1:0] num,
  input  logic [DW-1:0]         den,
  input  logic [ T-1:0]         ti,
  output logic                  vo,
  input  logic                  ro,
  output logic [ C-1:0][QW-1:0] q,      // quotient, rounded down
  output logic [ C-1:0]         ovf,    // quotient did not fit
  output logic [ C-1:0]         inex,   // remainder is not zero
  output logic [ T-1:0]         to,
  output logic                  busy
);
  localparam int ITER = (QW + BPS - 1) / BPS, QX = ITER * BPS;         // quotient bits produced
  localparam int PW   = NW > QX + DW ? NW : QX + DW;                   // padded numerator
  localparam int UW   = U > 1 ? $clog2(U) : 1, CW = $clog2(ITER + 1);

  typedef struct packed {
    logic [DW-1:0]        den;
    logic [C-1:0][DW:0]   rem;  // partial remainder
    logic [C-1:0][QX-1:0] q;    // numerator bits out, quotient bits in
    logic [C-1:0]         ovf;
    logic [T-1:0]         t;
  } st_t;

  st_t           s                   [U];  // one division per unit
  logic [ U-1:0] act;  // unit in use
  logic [CW-1:0] n                   [U];  // clocks left
  logic [UW-1:0] wp, rp;  // unit for the next input, next output
  function automatic logic [UW-1:0] inc(input logic [UW-1:0] p);
    return p == UW'(U - 1) ? '0 : p + 1'b1;
  endfunction
  assign ri   = !act[wp];
  assign busy = |act || vo;

  // The result goes into a register: the choice of the unit takes a good part of a clock.
  wire take = act[rp] && n[rp] == 0 && (!vo || ro);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) vo <= 1'b0;
    else if (!vo || ro) vo <= take;

  always_ff @(posedge clk) if (take) to <= s[rp].t;
  for (genvar c = 0; c < C; c++) begin : g_out
    wire big = s[rp].ovf[c] || (QX > QW && |(s[rp].q[c] >> QW));
    always_ff @(posedge clk)
      if (take) begin
        ovf[c]  <= big;
        q[c]    <= big ? '1 : QW'(s[rp].q[c]);
        inex[c] <= s[rp].rem[c] != 0;
      end
  end

  // First state: the upper part of the numerator is the first remainder.
  function automatic st_t load(input logic [C-1:0][NW-1:0] a, input logic [DW-1:0] b,
                               input logic [T-1:0] t);
    st_t           r;
    logic [PW-1:0] p;
    r.den = b;
    r.t   = t;
    for (int c = 0; c < C; c++) begin
      p        = PW'(a[c]);
      r.ovf[c] = (p >> QX) >= PW'(b);
      r.rem[c] = (DW + 1)'(p >> QX);
      r.q[c]   = QX'(p);
    end
    return r;
  endfunction

  // One clock of restoring division: BPS times shift, compare, subtract.
  function automatic st_t step(input st_t x);
    st_t         r;
    logic [DW:0] t;
    r = x;
    for (int c = 0; c < C; c++) begin
      for (int b = 0; b < BPS; b++) begin
        t = {r.rem[c][DW-1:0], r.q[c][QX-1]};
        if (t >= {1'b0, r.den}) begin
          r.rem[c] = t - {1'b0, r.den};
          r.q[c]   = {r.q[c][QX-2:0], 1'b1};
        end else begin
          r.rem[c] = t;
          r.q[c]   = {r.q[c][QX-2:0], 1'b0};
        end
      end
    end
    return r;
  endfunction

  always_ff @(posedge clk) begin
    for (int i = 0; i < U; i++) begin
      if (act[i] && n[i] != 0) s[i] <= step(s[i]);
    end
    if (vi && ri) s[wp] <= load(num, den, ti);
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      act <= '0;
      wp  <= '0;
      rp  <= '0;
      for (int i = 0; i < U; i++) n[i] <= '0;
    end else begin
      for (int i = 0; i < U; i++) begin
        if (act[i] && n[i] != 0) n[i] <= n[i] - 1'b1;
      end
      if (take) begin
        act[rp] <= 1'b0;
        rp      <= inc(rp);
      end
      if (vi && ri) begin
        act[wp] <= 1'b1;
        n[wp]   <= CW'(ITER);
        wp      <= inc(wp);
      end
    end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  // num = q * den + rest with 0 <= rest < den, for every division with den != 0
  localparam int XW = (NW > QW + DW ? NW : QW + DW) + 1;
  logic [C-1:0][NW-1:0] ck_n[U], ck_no;
  logic [DW-1:0] ck_d[U], ck_do;
  logic [T-1:0] ck_t[U], ck_to;
  logic [C-1:0] ck_ok;
  always_ff @(posedge clk) begin
    if (vi && ri) begin
      ck_n[wp] <= num;
      ck_d[wp] <= den;
      ck_t[wp] <= ti;
    end
    if (take) begin
      ck_no <= ck_n[rp];
      ck_do <= ck_d[rp];
      ck_to <= ck_t[rp];
    end
  end
  always_comb
    for (int c = 0; c < C; c++) begin
      logic [XW-1:0] m;
      m = XW'(q[c]) * XW'(ck_do);
      if (ck_do == 0) ck_ok[c] = 1'b1;
      else if (ovf[c]) ck_ok[c] = (XW'(ck_no[c]) >> QW) >= XW'(ck_do) && q[c] == '1;
      else
        ck_ok[c] = m <= XW'(ck_no[c]) && XW'(ck_no[c]) - m < XW'(ck_do) &&
            inex[c] == (XW'(ck_no[c]) != m);
    end
  `VG_CHK(a_quotient, vo |-> &ck_ok, "wrong quotient, rest or overflow flag")
  `VG_CHK(a_tag, vo |-> to == ck_to, "result and tag do not belong together")
  `VG_HOLD(a_out, vo, ro, ({q, ovf, inex, to}))
  `VG_CHK(a_unit, act[rp] || act == 0, "results leave out of order")
  `VG_BALANCE(a_jobs, ck_jobs, vi && ri, vo && ro, !busy)
`endif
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
  input  logic [ T-1:0] ti,
  output logic          vo,
  input  logic          ro,
  output logic [RW-1:0] r,
  output logic [ T-1:0] to,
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

  st_t          s                   [U];  // one root per unit
  logic [U-1:0] act;  // unit in use
  logic [  4:0] n                   [U];  // clocks left
  logic [UW-1:0] wp, rp;  // unit for the next input, next output
  function automatic logic [UW-1:0] inc(input logic [UW-1:0] p);
    return p == UW'(U - 1) ? '0 : p + 1'b1;
  endfunction
  assign ri   = !act[wp];
  assign busy = |act || vo;

  // the result goes into a register
  wire take = act[rp] && n[rp] == 0 && (!vo || ro);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) vo <= 1'b0;
    else if (!vo || ro) vo <= take;

  always_ff @(posedge clk)
    if (take) begin
      to <= s[rp].t;
      r  <= RW'(s[rp].root) << s[rp].sh;
    end

  // Find the smallest even shift that makes the operand fit 64 bits.
  function automatic st_t load(input logic [NW-1:0] v, input logic [T-1:0] t);
    st_t x;
    x   = '0;
    x.t = t;
    for (int k = 0; 64 + 2 * k < NW; k++) begin
      if (|(v >> (64 + 2 * k))) x.sh = SW'(k + 1);
    end
    x.a = 64'(v >> {x.sh, 1'b0});
    return x;
  endfunction

  // One clock: two result bits, digit by digit.
  function automatic st_t step(input st_t i);
    st_t x;
    logic [34:0] tr, td;
    x = i;
    for (int k = 0; k < 2; k++) begin
      tr  = {x.rem, x.a[63:62]};
      td  = {1'b0, x.root, 2'b01};
      x.a = x.a << 2;
      if (tr >= td) begin
        x.rem  = 33'(tr - td);
        x.root = {x.root[30:0], 1'b1};
      end else begin
        x.rem  = 33'(tr);
        x.root = {x.root[30:0], 1'b0};
      end
    end
    return x;
  endfunction

  always_ff @(posedge clk) begin
    for (int i = 0; i < U; i++) begin
      if (act[i] && n[i] != 0) s[i] <= step(s[i]);
    end
    if (vi && ri) s[wp] <= load(a, ti);
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      act <= '0;
      wp  <= '0;
      rp  <= '0;
      for (int i = 0; i < U; i++) n[i] <= '0;
    end else begin
      for (int i = 0; i < U; i++) begin
        if (act[i] && n[i] != 0) n[i] <= n[i] - 1'b1;
      end
      if (take) begin
        act[rp] <= 1'b0;
        rp      <= inc(rp);
      end
      if (vi && ri) begin
        act[wp] <= 1'b1;
        n[wp]   <= 5'd16;
        wp      <= inc(wp);
      end
    end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  // root^2 <= a < (root + 1)^2, for the operand without the bits shifted out
  logic [NW-1:0] ck_a[U], ck_ao;
  logic [T-1:0] ck_t[U], ck_to;
  logic [SW-1:0] ck_sh;
  logic [63:0] ck_v, ck_q;
  logic [31:0] ck_r;
  always_ff @(posedge clk) begin
    if (vi && ri) begin
      ck_a[wp] <= a;
      ck_t[wp] <= ti;
    end
    if (take) begin
      ck_ao <= ck_a[rp];
      ck_to <= ck_t[rp];
    end
  end
  always_comb begin
    ck_sh = '0;
    for (int k = 0; 64 + 2 * k < NW; k++) if (|(ck_ao >> (64 + 2 * k))) ck_sh = SW'(k + 1);
    ck_v = 64'(ck_ao >> {ck_sh, 1'b0});
    ck_r = 32'(r >> ck_sh);
    ck_q = 64'(ck_r) * 64'(ck_r);
  end
  `VG_CHK(a_root, vo |-> ck_q <= ck_v && ck_v - ck_q <= {31'd0, ck_r, 1'b0}, "wrong root")
  `VG_CHK(a_shift, vo |-> r == RW'(ck_r) << ck_sh, "root shifted by a wrong distance")
  `VG_CHK(a_tag, vo |-> to == ck_to, "result and tag do not belong together")
  `VG_HOLD(a_out, vo, ro, ({r, to}))
  `VG_CHK(a_unit, act[rp] || act == 0, "results leave out of order")
  `VG_BALANCE(a_jobs, ck_jobs, vi && ri, vo && ro, !busy)
`endif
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
  input  logic        [DW-1:0] m,
  output logic signed [NW-1:0] r
);
  localparam int NS = NW / BPS;

  typedef struct packed {
    logic          byp, neg;  // pass a; a was negative
    logic [DW-1:0] m;
    logic [DW:0]   rem;       // remainder so far
    logic [NW-1:0] a;         // numerator bits left, or a itself with byp
  } st_t;

  st_t s[NS+1];

  // One stage of restoring division; the quotient is not kept.
  function automatic st_t step(input st_t i);
    st_t         o;
    logic [DW:0] t;
    o = i;
    if (!i.byp)
      for (int b = 0; b < BPS; b++) begin
        t     = {o.rem[DW-1:0], o.a[NW-1]};
        o.a   = o.a << 1;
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
      // verilog_format: off
      r <= s[NS].byp ? $signed(s[NS].a) :
          $signed(NW'(s[NS].neg && s[NS].rem != 0 ? back : s[NS].rem));
      // verilog_format: on
    end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK_NR(a_rest, !s[NS].byp && s[NS].m != 0 |-> s[NS].rem < {1'b0, s[NS].m},
             "the remainder is not smaller than the divisor")
`endif
endmodule
