//==================================================================================================
// File    : vg_rop.sv
// Project : OpenVG 1.1 accelerator
// Module  : vg_rop
// Purpose : Blending and the destination line cache
// Used by : vg_core
// C model : blend(), pixel() in sw/cmodel/vg_core.c
//
// Operations arrive as "items m of memory line la get source colour s"; an item is a pixel or,
// on a multisampled surface, a sample.  N line slots are used as a ring; a slot is written back
// when it is the oldest and the ring fills up, or at the end of the draw.  Reads are requested
// when the operation enters and arrive while it waits in a FIFO, as in the texture cache.  The
// line RAM has two banks (even and odd slots), so that a line can arrive while the results for
// the previous one are written.
//
//   op -> find slot, request line -> FIFO -> fill, read RAM -> one job per value -> blend pipe
//                                              ^                                       |
//                                              +--------------- results ---------------+
//
// Items of one operation that hold the same destination value give the same result, so they are
// blended once.  Operations that do not depend on the destination (op.nf) are blended once and
// need no read; if a later operation needs the line, the bytes not yet written are filled in from
// memory.
//
// Pixels of one shape never overlap.  An operation waits when its line still has unfinished
// operations of an older shape.
//==================================================================================================

module vg_rop
  import vg_pkg::*;
#(
  parameter int N     = 32,  // line slots (a power of 2)
  parameter int DEPTH = 128  // operations that can wait for their line
) (
  // clock and reset
  input logic clk,
  input logic rst_n,
  // state of the draw
  input draw_t cfg,
  input logic  sink,  // target is the coverage buffer: OR instead of blend
  // operations
  input  logic i_v,
  output logic i_r,
  input  op_t  i,
  // end of the draw
  input  logic flush,  // write everything back
  output logic idle,   // no operation and no line left
  // memory: read lines
  output logic           rq_v,
  input  logic           rq_r,
  output logic [LAW-1:0] rq_a,
  input  logic           rs_v,
  output logic           rs_r,
  input  logic [LW-1:0]  rs_d,
  // memory: write lines
  output logic              wq_v,
  input  logic              wq_r,
  output logic [LAW-1:0]    wq_a,
  output logic [LW-1:0]     wq_d,
  output logic [LINE_B-1:0] wq_s,
  input  logic              w_done,  // a line has reached the memory
  // SRAM: two banks of N/2 lines, write enable per bit
  output logic [1:0]                dst_we,
  output logic [1:0][$clog2(N)-2:0] dst_wa,
  output logic [1:0][LW-1:0]        dst_wm,
  output logic [1:0][LW-1:0]        dst_wd,
  output logic                      dst_re,
  output logic [$clog2(N)-2:0]      dst_ra,
  input  logic [1:0][LW-1:0]        dst_rd
);

  // NO: writes in flight
  localparam int SW = $clog2(N), CW = $clog2(DEPTH) + 3, NO = 16, OW = $clog2(NO);
  typedef logic [SW-1:0] slot_t;
  wire [2:0] l2 = sink ? 3'd5 : cfg.sfmt.l2bpp;  // log2 of the bits per item

  // ==== slots ====================================================================================
  logic [N-1:0]      sv, sft;  // in use; complete, or read on its way
  logic [LAW-1:0]    sla [N];  // line address
  logic [7:0]        ssh [N];  // shape of the last operation
  logic [CW-1:0]     inf [N];  // unfinished operations
  logic [LINE_B-1:0] sdb [N];  // bytes written
  slot_t             ap, ep;   // next slot to use; oldest slot, next to write back
  logic [SW:0]       used;     // slots in use
  // lines on their way to memory: a read must not overtake them
  logic [LAW-1:0] ola [NO];  // line address
  logic [NO-1:0]  ov;        // entry in use
  logic [OW-1:0]  owp, orp;  // next entry; oldest entry

  logic [N-1:0] hv;          // slot holds the line of i
  logic         hit, wbusy;  // some slot does; the line is on its way to memory
  slot_t        hs;          // that slot

  always_comb begin
    hs = '0;
    wbusy = 1'b0;
    for (int k = 0; k < N; k++) begin
      hv[k] = sv[k] && sla[k] == i.la;
      if (hv[k]) hs |= slot_t'(k);
    end
    hit = |hv;
    for (int k = 0; k < NO; k++)
      if (ov[k] && ola[k] == i.la) wbusy = 1'b1;
  end

  logic f_r, go;                            // FIFO has room; i is accepted
  wire  need = !i.nf && !(hit && sft[hs]);  // the line must be read
  // Accepted when the slot has no unfinished operation of another shape, or a slot is free.
  wire ok = i_v && f_r && (hit ? inf[hs] == 0 || ssh[hs] == i.sh : used != (SW+1)'(N));
  assign rq_v = ok && need && !wbusy;
  assign rq_a = i.la;
  assign go = ok && (!need || (!wbusy && rq_r));
  assign i_r = go;
  wire slot_t cs = hit ? hs : ap;  // slot of i

  // ==== write-back ===============================================================================
  // RAM output holds: a line to write; data of an operation
  logic              q_ev, q_op, q_go, ev_go;
  logic [LAW-1:0]    q_la;  // line to write: address
  logic [LINE_B-1:0] q_db;  // .. and bytes to write
  // Write back the oldest slot when it has no unfinished operations and room is needed.
  wire ev_ok = sv[ep] && inf[ep] == 0 && (flush || used >= (SW+1)'(N - 4)) &&
      !(go && hit && hs == ep) && !ov[owp];
  wire q_ev_r = !wq_v || wq_r;
  wire q_free = q_ev ? q_ev_r : !q_op || q_go;
  assign ev_go = ev_ok && q_free;
  wire ev_dirty = sdb[ep] != 0;  // slot was written

  // ==== operations waiting for their line ========================================================
  typedef struct packed {  // what is left of op_t
    logic [2:0]  grp;
    logic        nf;
    logic [63:0] m;
    logic [WF:0] cov;
    col_t        s;
    chan_t [2:0] a;
  } oq_t;

  typedef struct packed { oq_t o; slot_t s; logic fill; } e_t;
  e_t h, h2, qo, fin;  // FIFO head; reading the RAM; RAM output; FIFO input
  assign fin.o = '{grp: i.grp, nf: i.nf, m: i.m, cov: i.cov, s: i.s, a: i.a};
  assign fin.s = cs;
  assign fin.fill = need;
  logic                   h_v, h_r, h2_v;
  logic [$clog2(DEPTH):0] fcnt;

  vg_fifo #(.W($bits(e_t)), .D(DEPTH)) u_f (
    .clk,
    .rst_n,
    .clr (1'b0),
    .vi  (go),
    .ri  (f_r),
    .d   (fin),
    .vo  (h_v),
    .ro  (h_r),
    .q   (h),
    .cnt (fcnt)
  );

  // result of the blend pipe
  typedef struct packed {
    slot_t       s;
    logic [2:0]  grp;
    logic [63:0] m;
    logic        last;
  } rt_t;

  logic        b_v;                                // result valid
  rt_t         b_t;                                // where it goes
  logic [31:0] b_d;                                // pixel value
  wire         clash = b_v && b_t.s[0] == h.s[0];  // results go first
  // the line has arrived and goes into the RAM
  wire fill_go = h_v && h.fill && rs_v && !clash;
  assign rs_r = h_v && h.fill && !clash && (!h2_v || rd2);
  wire  h_ok = !h.fill || fill_go;
  logic rd2;  // h2 reads the RAM
  // not while results are written to the same line: an SRAM may not return the other bits then
  wire same = b_v && b_t.s == h2.s && !h2.o.nf;
  assign rd2 = h2_v && q_free && !ev_go && !same;
  assign h_r = h_ok && (!h2_v || rd2);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      h2_v <= 1'b0;
      q_op <= 1'b0;
      q_ev <= 1'b0;
    end else begin
      if (!h2_v || rd2) h2_v <= h_v && h_ok;
      if (q_free) begin
        q_op <= rd2;
        q_ev <= ev_go && ev_dirty;
      end
    end

  always_ff @(posedge clk) begin
    if (!h2_v || rd2) h2 <= h;
    if (rd2) qo <= h2;
    if (ev_go) begin
      q_la <= sla[ep];
      q_db <= sdb[ep];
    end
  end

  // ==== line RAM: two banks, each with one read port and one write port with bit enables =========
  logic [LW-1:0]     q, wm, wd, fm;
  logic [LINE_B-1:0] rdb;  // bytes covered by a result

  always_comb begin
    logic [LW-1:0]     m;
    logic [LINE_B-1:0] kb;
    m = '0;
    rdb = '0;
    kb = sdb[h.s];
    unique case (l2)
      3'd5: begin
        for (int k = 0; k < 16; k++) m[32*k +: 32] = {32{b_t.m[k]}};
      end
      3'd4: begin
        for (int k = 0; k < 32; k++) m[16*k +: 16] = {16{b_t.m[k]}};
      end
      3'd3: begin
        for (int k = 0; k < 64; k++) m[8*k +: 8] = {8{b_t.m[k]}};
      end
      3'd2: begin
        for (int k = 0; k < 64; k++) m[{b_t.grp[0], 6'(k), 2'd0} +: 4] = {4{b_t.m[k]}};
      end
      default: m[{b_t.grp, 6'd0} +: 64] = b_t.m;
    endcase
    for (int k = 0; k < LINE_B; k++) rdb[k] = |m[8*k +: 8];
    wm = m;
    wd = l2 == 3'd5 ? {16{b_d}} : l2 == 3'd4 ? {32{b_d[15:0]}} : l2 == 3'd3 ? {64{b_d[7:0]}} :
        l2 == 3'd2 ? {128{b_d[3:0]}} : {512{b_d[0]}};
    for (int k = 0; k < LINE_B; k++) fm[8*k +: 8] = {8{!kb[k]}};
  end

  wire slot_t ra = ev_go ? ep : h2.s;
  logic       rb;
  for (genvar k = 0; k < 2; k++) begin : g_bank
    wire bw = b_v && b_t.s[0] == 1'(k), fw = rs_v && rs_r && h.s[0] == 1'(k);
    assign dst_we[k] = bw || fw;
    assign dst_wa[k] = bw ? b_t.s[SW-1:1] : h.s[SW-1:1];
    assign dst_wm[k] = bw ? wm : fm;
    assign dst_wd[k] = bw ? wd : rs_d;
  end
  assign dst_re = rd2 || ev_go;
  assign dst_ra = ra[SW-1:1];
  always_ff @(posedge clk)
    if (dst_re) rb <= ra[0];
  assign q = dst_rd[rb];

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      sv <= '0;
      sft <= '0;
      ap <= '0;
      ep <= '0;
      used <= '0;
      ov <= '0;
      owp <= '0;
      orp <= '0;
      for (int k = 0; k < N; k++) begin
        inf[k] <= '0;
        sdb[k] <= '0;
      end
    end else begin
      used <= used + (SW+1)'(go && !hit) - (SW+1)'(ev_go);
      for (int k = 0; k < N; k++) begin
        inf[k] <=
            inf[k] + CW'(go && cs == slot_t'(k)) - CW'(b_v && b_t.last && b_t.s == slot_t'(k));
        if (go && !hit && ap == slot_t'(k)) sdb[k] <= '0;
        else if (b_v && b_t.s == slot_t'(k)) sdb[k] <= sdb[k] | rdb;
      end
      if (go) begin
        if (!hit) begin
          sv[ap] <= 1'b1;
          sft[ap] <= need;
          ap <= ap + 1'b1;
        end else if (need) sft[hs] <= 1'b1;
      end
      if (ev_go) begin
        sv[ep] <= 1'b0;
        ep <= ep + 1'b1;
        if (ev_dirty) begin
          ov[owp] <= 1'b1;
          owp <= owp + 1'b1;
        end
      end
      if (w_done) begin
        ov[orp] <= 1'b0;
        orp <= orp + 1'b1;
      end
    end

  always_ff @(posedge clk) begin
    if (go) begin
      ssh[cs] <= i.sh;
      if (!hit) sla[ap] <= i.la;
    end
    if (ev_go && ev_dirty) ola[owp] <= sla[ep];
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) wq_v <= 1'b0;
    else if (q_ev_r) wq_v <= q_ev;

  always_ff @(posedge clk)
    if (q_ev && q_ev_r) begin
      wq_a <= q_la;
      wq_d <= q;
      wq_s <= q_db;
    end

  // ==== one blend job per distinct destination value =============================================
  logic          l_v;     // l is valid
  e_t            l;       // operation being split into jobs
  logic [LW-1:0] ld;      // its destination items, from bit 0
  logic [63:0]   pm, eq;  // items left; items equal to the first one
  logic [31:0]   v0;      // value of the first item left
  logic [5:0]    fi;      // first item left

  // First item left, and all items with the same value; op.nf: all items.
  always_comb begin
    fi = '0;
    for (int k = 63; k >= 0; k--)
      if (pm[k]) fi = 6'(k);
    eq = '0;
    unique case (l2)
      3'd5: begin
        v0 = ld[{fi[3:0], 5'd0} +: 32];
        for (int k = 0; k < 16; k++) eq[k] = ld[32*k +: 32] == v0;
      end
      3'd4: begin
        v0 = 32'(ld[{fi[4:0], 4'd0} +: 16]);
        for (int k = 0; k < 32; k++) eq[k] = ld[16*k +: 16] == v0[15:0];
      end
      3'd3: begin
        v0 = 32'(ld[{fi, 3'd0} +: 8]);
        for (int k = 0; k < 64; k++) eq[k] = ld[8*k +: 8] == v0[7:0];
      end
      3'd2: begin
        v0 = 32'(ld[{1'b0, fi, 2'd0} +: 4]);
        for (int k = 0; k < 64; k++) eq[k] = ld[4*k +: 4] == v0[3:0];
      end
      default: begin
        v0 = 32'(ld[{3'd0, fi}]);
        for (int k = 0; k < 64; k++) eq[k] = ld[k] == v0[0];
      end
    endcase
    if (l.o.nf) eq = '1;
  end

  wire [63:0] pr = pm & ~eq;     // items left after this job
  wire        l_last = pr == 0;  // this is the last job of the operation
  assign q_go = !l_v || l_last;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) l_v <= 1'b0;
    else if (q_go) l_v <= q_op;

  always_ff @(posedge clk)
    if (q_go) begin
      l <= qo;
      pm <= qo.o.m;
      ld <= l2 == 3'd2 ? LW'(q[{qo.o.grp[0], 8'd0} +: 256]) :
          l2 < 3'd2 ? LW'(q[{qo.o.grp, 6'd0} +: 64]) : q;
    end else pm <= pr;

  // ==== blend pipe: no stalls ====================================================================
  // L1: to linear light, L2: back to the surface encoding
  localparam int L1 = conv_lat(1'b1, 1'b0, 1'b0), L2 = conv_lat(1'b0, 1'b0, 1'b1);
  localparam int BL = 1 + PRE_LAT + 2 + L1 + 2 + L2 + 1;  // stages
  logic [BL:0] bv;
  logic        bb;
  rt_t         l_t;
  assign l_t.s = l.s;
  assign l_t.grp = l.o.grp;
  assign l_t.m = pm & eq;
  assign l_t.last = l_last;
  vg_vpipe #(BL) u_bv (.clk, .rst_n, .ce(1'b1), .vi(l_v), .vo(b_v), .busy(bb), .v(bv));
  vg_dly #(.W($bits(rt_t)), .N(BL)) u_bt (.clk, .rst_n, .ce(1'b1), .d(l_t), .q(b_t));
  // 1: unpack   2..3: premultiply
  col_t        d1, d3, s3;  // destination after stages 1, 3; source at stage 3
  chan_t [2:0] a3;          // source alpha per channel at stage 3
  logic [31:0] or1, orz;    // sink mode: old mask OR new mask
  vg_dly #(.W(32), .N(BL - 2)) u_or (.clk, .rst_n, .ce(1'b1), .d(or1), .q(orz));

  always_ff @(posedge clk) begin
    d1 <= unpack(v0, cfg.sfmt);
    or1 <= v0 | l.o.s[31:0];
  end

  vg_premul u_dp (.clk, .ce(1'b1), .en(!cfg.sfmt.cs.pre), .d(d1), .q(d3));

  vg_dly #(.W($bits(col_t) + 3*(CF+1)), .N(1 + PRE_LAT)) u_sd (
    .clk,
    .rst_n,
    .ce (1'b1),
    .d  ({l.o.s, l.o.a}),
    .q  ({s3, a3})
  );

  // 4: products   5: sum
  // Product with the rounding constant; the caller drops CF bits.
  function automatic logic [2*CF+1:0] mul(input chan_t a, input chan_t b);
    return (2*CF+2)'(a) * (2*CF+2)'(b) + (2*CF+2)'(ONE >> 1);
  endfunction

  function automatic chan_t f1(input chan_t d, input chan_t da);  // factor of s
    unique case (cfg.blend)
      BL_SRC_IN:   return da;
      BL_MULTIPLY: return ONE - da + d;
      default:     return ONE - da;
    endcase
  endfunction

  function automatic chan_t f2(input chan_t s, input chan_t a);  // factor of d
    unique case (cfg.blend)
      BL_DST_IN: return a;
      BL_SCREEN: return ONE - s;
      default:   return ONE - a;
    endcase
  endfunction

  // Blend equation of one channel; t1 = s * f1, t2 = d * f2.
  function automatic chan_t comb(input chan_t s, input chan_t d, input chan_t t1, input chan_t t2);
    logic [CF+1:0] x, y, r;
    x = (CF+2)'(s) + (CF+2)'(t2);
    y = (CF+2)'(d) + (CF+2)'(t1);
    unique case (cfg.blend)
      BL_SRC:                 r = (CF+2)'(s);
      BL_SRC_OVER, BL_SCREEN: r = x;
      BL_DST_OVER:            r = y;
      BL_SRC_IN:              r = (CF+2)'(t1);
      BL_DST_IN:              r = (CF+2)'(t2);
      BL_MULTIPLY:            r = (CF+2)'(t1) + (CF+2)'(t2);
      BL_DARKEN:              r = x < y ? x : y;
      BL_LIGHTEN:             r = x > y ? x : y;
      default:                r = (CF+2)'(s) + (CF+2)'(d);
    endcase
    return r > (CF+2)'(ONE) ? ONE : chan_t'(r);
  endfunction

  logic [2:0][2*CF+1:0] p1, p2;  // s * f1, d * f2: r g b in 2 1 0
  logic [2*CF+1:0]      pa;      // product for the result alpha
  // source, destination at stage 4; blended colour and destination at 5
  col_t       s4, d4, r5, d5;
  wire chan_t ta = chan_t'(pa >> CF);
  // alpha of the result, before clamping
  wire [CF+1:0] aw = cfg.blend == BL_SRC ? (CF+2)'(s4.a) : cfg.blend == BL_SRC_IN ||
      cfg.blend == BL_DST_IN ? (CF+2)'(ta) :
      cfg.blend == BL_ADDITIVE ? (CF+2)'(s4.a) + (CF+2)'(d4.a) : (CF+2)'(s4.a) + (CF+2)'(ta);

  always_ff @(posedge clk) begin
    p1 <= {mul(s3.r, f1(d3.r, d3.a)), mul(s3.g, f1(d3.g, d3.a)), mul(s3.b, f1(d3.b, d3.a))};
    p2 <= {mul(d3.r, f2(s3.r, a3[2])), mul(d3.g, f2(s3.g, a3[1])), mul(d3.b, f2(s3.b, a3[0]))};
    pa <= mul(d3.a, cfg.blend == BL_SRC_IN || cfg.blend == BL_DST_IN ? s3.a : ONE - s3.a);
    s4 <= s3;
    d4 <= d3;
    r5.r <= comb(s4.r, d4.r, chan_t'(p1[2] >> CF), chan_t'(p2[2] >> CF));
    r5.g <= comb(s4.g, d4.g, chan_t'(p1[1] >> CF), chan_t'(p2[1] >> CF));
    r5.b <= comb(s4.b, d4.b, chan_t'(p1[0] >> CF), chan_t'(p2[0] >> CF));
    r5.a <= aw > (CF+2)'(ONE) ? ONE : chan_t'(aw);
    d5 <= d4;
  end

  // coverage in linear light (one sample per pixel only)
  cs_t cp, cl, cm;  // surface encoding, premultiplied; .. linear; the one used for coverage

  always_comb begin
    cp = cfg.sfmt.cs;
    cp.pre = 1'b1;
    cl = cp;
    cl.srgb = 1'b0;
    cm = cfg.ns == 1 ? cl : cp;
  end

  // result, destination in linear light; mixed; in the surface encoding
  col_t        r6, d6, r8, r9;
  logic [WF:0] c6;  // coverage

  vg_convert #(.HAS_LUM(0), .HAS_FWD(0)) u_cr (
    .clk,
    .rst_n,
    .ce   (1'b1),
    .from (cp),
    .to   (cm),
    .d    (r5),
    .q    (r6)
  );

  vg_convert #(.HAS_LUM(0), .HAS_FWD(0)) u_cd (
    .clk,
    .rst_n,
    .ce   (1'b1),
    .from (cp),
    .to   (cm),
    .d    (d5),
    .q    (d6)
  );

  vg_dly #(.W(WF + 1), .N(1 + PRE_LAT + 2 + L1)) u_cc (
    .clk,
    .rst_n,
    .ce (1'b1),
    .d  (l.o.cov),
    .q  (c6)
  );

  // 7: products   8: result = r * cov + d * (1 - cov)
  localparam int MW = CF + WF + 3;
  logic [3:0][MW-1:0] m7r, m7d;
  wire [WF:0]         cc = cfg.ns == 1 ? c6 : WONE;
  function automatic chan_t lerp(input logic [MW-1:0] a, input logic [MW-1:0] b);
    return chan_t'((a + b + MW'(WONE >> 1)) >> WF);
  endfunction

  always_ff @(posedge clk) begin
    m7r <= {MW'(r6.r) * MW'(cc), MW'(r6.g) * MW'(cc), MW'(r6.b) * MW'(cc), MW'(r6.a) * MW'(cc)};
    m7d <= {MW'(d6.r) * MW'(WONE - cc), MW'(d6.g) * MW'(WONE - cc), MW'(d6.b) * MW'(WONE - cc),
        MW'(d6.a) * MW'(WONE - cc)};
    r8 <= {lerp(m7r[3], m7d[3]), lerp(m7r[2], m7d[2]), lerp(m7r[1], m7d[1]), lerp(m7r[0], m7d[0])};
  end

  vg_convert #(.HAS_INV(0), .HAS_LUM(0)) u_co (
    .clk,
    .rst_n,
    .ce   (1'b1),
    .from (cm),
    .to   (cfg.sfmt.cs),
    .d    (r8),
    .q    (r9)
  );

  always_ff @(posedge clk) b_d <= sink ? orz : pack(r9, cfg.sfmt);

  assign idle = used == 0 && !i_v && !h_v && !h2_v && !q_op && !q_ev && !l_v && !bb && !wq_v &&
      ov == 0;
  wire unused = &{1'b0, fcnt, bv};
endmodule
