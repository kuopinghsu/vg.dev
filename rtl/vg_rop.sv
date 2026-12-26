//==================================================================================================
// File    : vg_rop.sv
// Project : Tessara-VG
// Module  : vg_rop
// Purpose : Blending and the destination line cache
// Used by : vg_core
// C model : blend(), pixel() in sw/cmodel/vg_core.c
//
// Operations arrive as "items m of memory line la get source colour s"; an item is a pixel or,
// on a multisampled surface, a sample.  N line slots are used as a ring; a slot is written back
// when it is the oldest and the ring fills up, or at the end of the draw.  Reads are requested
// when the operation enters and arrive while it waits in a FIFO, as in the texture cache.  They are
// stored on arrival, whatever the operation at the head of the FIFO does.  The line RAM has two
// banks (even and odd slots), so that a line can arrive while the results for the previous one are
// written.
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
// operations of an older shape.  Operations of one shape that follow each other on a line share one
// read of the RAM; the line is written back after the last of them.
//
// Coverage buffer (sink): an operation writes only the bits it sets.  It needs neither the old
// value nor the result of an older shape, so it never waits for one, and all its items are one job.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_rop
  import vg_pkg::*, vg_rom_pkg::*;
#(
  parameter int N     = 32,  // line slots (a power of 2)
  parameter int DEPTH = 128  // operations that can wait for their line
) (
  // clock and reset
  input  logic                                 clk,
  input  logic                                 rst_n,
  // state of the draw
  input  draw_t                                cfg,
  input  logic                                 c_sink,  // coverage buffer: OR instead of blend
  // operations
  input  logic                                 i_v,
  output logic                                 i_r,
  input  op_t                                  i,
  // end of the draw
  input  logic                                 flush,   // write everything back
  output logic                                 idle,    // no operation and no line left
  // memory: read lines
  output logic                                 rq_v,
  input  logic                                 rq_r,
  output logic  [      LAW-1:0]                rq_a,
  input  logic                                 rs_v,
  output logic                                 rs_r,
  input  logic  [       LW-1:0]                rs_d,
  // memory: write lines
  output logic                                 wq_v,
  input  logic                                 wq_r,
  output logic  [      LAW-1:0]                wq_a,
  output logic  [       LW-1:0]                wq_d,
  output logic  [   LINE_B-1:0]                wq_s,
  input  logic                                 w_done,  // a line has reached the memory
  // SRAM: two banks of N/2 lines, write enable per bit
  output logic  [          1:0]                dst_we,
  output logic  [          1:0][$clog2(N)-2:0] dst_wa,
  output logic  [          1:0][       LW-1:0] dst_wm,
  output logic  [          1:0][       LW-1:0] dst_wd,
  output logic                                 dst_re,
  output logic  [$clog2(N)-2:0]                dst_ra,
  input  logic  [          1:0][       LW-1:0] dst_rd
);

  // NO: writes in flight
  localparam int SW = $clog2(N), CW = $clog2(DEPTH) + 3, NO = 16, OW = $clog2(NO);
  typedef logic [SW-1:0] slot_t;
  // The state of the draw changes only while this unit is idle.
  logic       sink;
  logic [2:0] l2;  // log2 of the bits per item
  always_ff @(posedge clk) begin
    sink <= c_sink;
    l2   <= c_sink ? 3'd5 : cfg.sfmt.l2bpp;
  end

  // ==== slots ====================================================================================
  logic [N-1:0] sv, sft;  // in use; complete, or read on its way
  logic [   LAW-1:0] sla   [N];  // line address
  logic [       7:0] ssh   [N];  // shape of the last operation
  logic [    CW-1:0] n_open[N];  // unfinished operations
  logic [LINE_B-1:0] sdb   [N];  // bytes written
  slot_t ap, ep;  // next slot to use; oldest slot, next to write back
  logic [   SW:0] used;  // slots in use
  // lines on their way to memory: a read must not overtake them
  logic [LAW-1:0] ola                   [NO];  // line address
  logic [ NO-1:0] ov;  // entry in use
  logic [OW-1:0] owp, orp;  // next entry; oldest entry

  // ---- lookup: a compares the line address with all slots, p decides ----------------------------
  op_t a, p;
  logic a_v, p_v, a_r;
  logic [N-1:0] am, hv, hv_n, i0;  // slot holds the line of a, of p; slot has nothing to finish
  logic [NO-1:0] ab, wb;  // the line of a, of p is on its way to memory
  logic  hit;  // some slot holds the line of p
  slot_t hs;  // that slot
  logic f_r, go;  // FIFO has room; p is accepted
  logic ev_go, ev_dirty;  // slot ep is given back; it was written

  vg_cut #(
    .W($bits(op_t))
  ) u_in (
    .clk,
    .rst_n,
    .vi(i_v),
    .ri(i_r),
    .d (i),
    .vo(a_v),
    .ro(a_r),
    .q (a)
  );

  assign a_r = !p_v || go;
  assign hit = |hv;

  always_comb begin
    hs = '0;
    for (int k = 0; k < N; k++) begin
      am[k] = sv[k] && sla[k] == a.la;
      i0[k] = n_open[k] == 0;
      if (hv[k]) hs |= slot_t'(k);
      // changes of the slots in this clock: ep is free, ap gets the line of p
      hv_n[k] = (am[k] && !(ev_go && ep == slot_t'(k))) ||
          (go && !hit && ap == slot_t'(k) && p.la == a.la);
    end
    for (int k = 0; k < NO; k++) ab[k] = ov[k] && ola[k] == a.la;
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) p_v <= 1'b0;
    else if (a_r) p_v <= a_v;

  always_ff @(posedge clk) begin
    if (a_r) begin
      p  <= a;
      hv <= hv_n;  // a waiting p keeps its slot: see ev_ok
    end
    for (int k = 0; k < NO; k++) begin
      wb[k] <= ((a_r ? ab[k] : wb[k]) && !(w_done && orp == OW'(k))) ||
          (a_r && ev_go && ev_dirty && owp == OW'(k) && am[ep]);
    end
  end

  logic [N-1:0] shm;  // last operation of the slot has the shape of p
  always_comb for (int k = 0; k < N; k++) shm[k] = ssh[k] == p.sh;
  wire need = !p.nf && (hv & sft) == 0;  // the line must be read
  // Accepted when the slot has no unfinished operation of another shape, or a slot is free.
  wire ok = p_v && f_r && (hit ? sink || (hv & (i0 | shm)) != 0 : used != (SW + 1)'(N));
  assign rq_v = ok && need && wb == 0;
  assign rq_a = p.la;
  assign go   = ok && (!need || (wb == 0 && rq_r));
  wire slot_t         cs = hit ? hs : ap;  // slot of p
  wire logic  [N-1:0] csv = hit ? hv : N'(1) << ap;  // .. one-hot

  // ==== write-back ===============================================================================
  // RAM output holds: a line to write; data of an operation
  logic q_ev, q_op, q_r;  // the cut behind it takes the operation
  logic       [   LAW-1:0] q_la;  // line to write: address
  logic       [LINE_B-1:0] q_db;  // .. and bytes to write
  // Write back the oldest slot when it has no unfinished operations and room is needed.
  // ev_q was decided one clock ago, for this slot.
  logic                    ev_q;
  wire slot_t              ep1 = ep + 1'b1;
  logic                    q_use;  // an operation is about to use the RAM output again
  wire                     ev_ok = ev_q && !(p_v && hv[ep]) && !q_use;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) ev_q <= 1'b0;
    else if (ev_go)
      ev_q <= sv[ep1] && i0[ep1] && (flush || used > (SW+1)'(N - 4)) && !ov[owp + 1'b1] &&
          !(go && csv[ep1]);
    else
      ev_q <= sv[ep] && i0[ep] && (flush || used >= (SW+1)'(N - 4)) && !ov[owp] && !(go && csv[ep]);

  wire q_ev_r = !wq_v || wq_r;
  wire q_free = q_ev ? q_ev_r : !q_op || q_r;
  assign ev_go    = ev_ok && q_free;
  assign ev_dirty = sdb[ep] != 0;

  logic [N-1:0] prev;  // slot of the last accepted operation, one-hot
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) prev <= '0;
    else if (go) prev <= csv;

  // ==== operations waiting for their line ========================================================
  typedef struct packed {  // what is left of op_t
    logic [2:0]  grp;
    logic        nf;
    logic [63:0] m;
    logic [WF:0] cov;
    col_t        s;
    chan_t [2:0] a;
  } oq_t;

  // again: the operation before it had the same line and shape
  typedef struct packed {
    oq_t   o;
    slot_t s;
    logic  fill, again;
  } e_t;
  e_t h, h2, qo, fin;  // FIFO head; reading the RAM; RAM output; FIFO input
  assign fin.o     = '{grp: p.grp, nf: p.nf, m: p.m, cov: p.cov, s: p.s, a: p.a};
  assign fin.s     = cs;
  assign fin.fill  = need;
  assign fin.again = !need && (hv & shm & prev) != 0;
  logic h_v, h_r, h2_v;
  logic [$clog2(DEPTH):0] fcnt;

  vg_fifo #(
    .W($bits(e_t)),
    .D(DEPTH)
  ) u_f (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (go),
    .ri (f_r),
    .d  (fin),
    .vo (h_v),
    .ro (h_r),
    .q  (h),
    .cnt(fcnt)
  );

  // result of the blend pipe
  typedef struct packed {
    slot_t       s;
    logic [2:0]  grp;
    logic [63:0] m;
    logic        last;
  } rt_t;

  logic         b_v;  // result valid
  rt_t          b_t;  // where it goes
  logic  [31:0] b_d;  // pixel value
  logic         rd2;  // h2 reads the RAM

  // Lines from memory go into the RAM as soon as its write port is free, in the order of the
  // requests; the operation that asked for the line may still be far behind the head of the FIFO.
  slot_t        fs;  // slot of the next line
  logic         fs_v;  // a line is on its way
  logic         fs_ri;  // always 1: a slot asks for one line at most
  logic  [SW:0] fs_n;  // lines on their way
  logic  [SW:0] fdone;  // lines in the RAM whose operation is still in the FIFO
  logic         fdone_v;  // .. there are some
  wire          clash = b_v && b_t.s[0] == fs[0];  // results go first
  wire          fill_go = fs_v && rs_v && !clash;
  wire          fill_use = h_v && h.fill && h_r;
  assign rs_r = fs_v && !clash;

  vg_fifo #(
    .W(SW),
    .D(N)
  ) u_fs (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (go && need),
    .ri (fs_ri),
    .d  (cs),
    .vo (fs_v),
    .ro (fill_go),
    .q  (fs),
    .cnt(fs_n)
  );

  wire [SW:0] fdone_n = fdone + (SW + 1)'(fill_go) - (SW + 1)'(fill_use);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      fdone   <= '0;
      fdone_v <= 1'b0;
    end else begin
      fdone   <= fdone_n;
      fdone_v <= fdone_n != 0;
    end
  wire  h_ok = !h.fill || fdone_v;
  // not while results are written to the same line: an SRAM may not return the other bits then
  wire  same = b_v && b_t.s == h2.s;
  // Pixels of one shape never overlap, so the next operation of a shape on a line may use the line
  // as the one before has read it: no result since then belongs to its pixels.
  logic q_ok;  // the RAM output holds the line of the last operation
  wire  keep = h2.again && q_ok;
  assign rd2   = h2_v && q_free && !ev_go && (keep || !same || h2.o.nf || sink);
  assign h_r   = h_ok && (!h2_v || rd2);
  assign q_use = h2_v && keep;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) q_ok <= 1'b0;
    else if (ev_go) q_ok <= 1'b0;
    else if (rd2 && !keep) q_ok <= !same && !(fs_v && fs == h2.s);  // it isn't written now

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
  logic [LW-1:0] q, wm, wd, fm;
  logic [LINE_B-1:0] rdb;  // bytes covered by a result

  always_comb begin
    logic [    LW-1:0] m;
    logic [LINE_B-1:0] kb;
    m   = '0;
    rdb = '0;
    kb  = sdb[fs];
    unique case (l2)
      3'd5: begin
        for (int k = 0; k < 16; k++) m[32*k+:32] = b_t.m[k] ? b_d | {32{!sink}} : '0;
      end
      3'd4: begin
        for (int k = 0; k < 32; k++) m[16*k+:16] = {16{b_t.m[k]}};
      end
      3'd3: begin
        for (int k = 0; k < 64; k++) m[8*k+:8] = {8{b_t.m[k]}};
      end
      3'd2: begin
        for (int k = 0; k < 128; k++) m[4*k+:4] = {4{b_t.grp[0] == 1'(k >> 6) && b_t.m[k%64]}};
      end
      default: begin
        for (int k = 0; k < 8; k++) m[64*k+:64] = b_t.grp == 3'(k) ? b_t.m : '0;
      end
    endcase
    for (int k = 0; k < LINE_B; k++) rdb[k] = |m[8*k+:8];
    wm = m;
    wd = l2 == 3'd5 ? {16{b_d}} : l2 == 3'd4 ? {32{b_d[15:0]}} : l2 == 3'd3 ? {64{b_d[7:0]}} :
        l2 == 3'd2 ? {128{b_d[3:0]}} : {512{b_d[0]}};
    for (int k = 0; k < LINE_B; k++) fm[8*k+:8] = {8{!kb[k]}};
  end

  wire slot_t ra = ev_go ? ep : h2.s;
  logic       rb;
  for (genvar k = 0; k < 2; k++) begin : g_bank
    wire bw = b_v && b_t.s[0] == 1'(k), fw = fill_go && fs[0] == 1'(k);
    assign dst_we[k] = bw || fw;
    assign dst_wa[k] = bw ? b_t.s[SW-1:1] : fs[SW-1:1];
    assign dst_wm[k] = bw ? wm : fm;
    assign dst_wd[k] = bw ? wd : rs_d;
  end
  assign dst_re = (rd2 && !keep) || ev_go;
  assign dst_ra = ra[SW-1:1];
  always_ff @(posedge clk) if (dst_re) rb <= ra[0];
  assign q = dst_rd[rb];

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      sv   <= '0;
      sft  <= '0;
      ap   <= '0;
      ep   <= '0;
      used <= '0;
      ov   <= '0;
      owp  <= '0;
      orp  <= '0;
      for (int k = 0; k < N; k++) begin
        n_open[k] <= '0;
        sdb[k]    <= '0;
      end
    end else begin
      used <= used + (SW + 1)'(go && !hit) - (SW + 1)'(ev_go);
      for (int k = 0; k < N; k++) begin
        n_open[k] <= n_open[k] + CW'(go && csv[k]) - CW'(b_v && b_t.last && b_t.s == slot_t'(k));
        if (go && !hit && ap == slot_t'(k)) sdb[k] <= '0;
        else if (b_v && b_t.s == slot_t'(k)) sdb[k] <= sdb[k] | rdb;
      end
      if (go) begin
        if (!hit) begin
          sv[ap]  <= 1'b1;
          sft[ap] <= need;
          ap      <= ap + 1'b1;
        end else if (need) sft[cs] <= 1'b1;
      end
      if (ev_go) begin
        sv[ep] <= 1'b0;
        ep     <= ep + 1'b1;
        if (ev_dirty) begin
          ov[owp] <= 1'b1;
          owp     <= owp + 1'b1;
        end
      end
      if (w_done) begin
        ov[orp] <= 1'b0;
        orp     <= orp + 1'b1;
      end
    end

  always_ff @(posedge clk) begin
    if (go) begin
      ssh[cs] <= p.sh;
      if (!hit) sla[ap] <= p.la;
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
  // Two operations take turns in a ring of two stages: x finds the first item left and its value,
  // l compares all items with it.  An operation with items left goes round again.
  e_t s;  // next operation
  logic [LW-1:0] sd, sa;  // its line; .. the part it needs, from bit 0
  logic s_v, q_go;  // it is valid, goes into the ring
  assign sa = l2 == 3'd2 ? LW'(q[{qo.o.grp[0], 8'd0} +: 256]) :
      l2 < 3'd2 ? LW'(q[{qo.o.grp, 6'd0} +: 64]) : q;
  vg_cut #(
    .W($bits(e_t) + LW)
  ) u_s (
    .clk,
    .rst_n,
    .vi(q_op),
    .ri(q_r),
    .d ({qo, sa}),
    .vo(s_v),
    .ro(q_go),
    .q ({s, sd})
  );

  logic x_v, l_v;  // stage valid
  e_t x, l;  // operation being split into jobs
  logic [LW-1:0] xd, ld;  // its destination items, from bit 0
  logic [63:0] xm, pm, eq;  // items left; items equal to the first one
  logic [31:0] xv, v0;  // value of the first item left
  logic [5:0] fi;  // first item left

  always_comb begin
    fi = '0;
    for (int k = 63; k >= 0; k--) begin
      if (xm[k]) fi = 6'(k);
    end
    unique case (l2)
      3'd5:    xv = xd[{fi[3:0], 5'd0} +: 32];
      3'd4:    xv = 32'(xd[{fi[4:0], 4'd0} +: 16]);
      3'd3:    xv = 32'(xd[{fi, 3'd0} +: 8]);
      3'd2:    xv = 32'(xd[{1'b0, fi, 2'd0} +: 4]);
      default: xv = 32'(xd[{3'd0, fi}]);
    endcase
  end

  // All items with the same value; op.nf, sink: all items.
  always_comb begin
    eq = '0;
    unique case (l2)
      3'd5: for (int k = 0; k < 16; k++) eq[k] = ld[32*k+:32] == v0;
      3'd4: for (int k = 0; k < 32; k++) eq[k] = ld[16*k+:16] == v0[15:0];
      3'd3: for (int k = 0; k < 64; k++) eq[k] = ld[8*k+:8] == v0[7:0];
      3'd2: for (int k = 0; k < 64; k++) eq[k] = ld[4*k+:4] == v0[3:0];
      default: for (int k = 0; k < 64; k++) eq[k] = ld[k] == v0[0];
    endcase
    if (l.o.nf || sink) eq = '1;
  end

  wire [63:0] pr = pm & ~eq;  // items left after this job
  wire        l_last = pr == 0;  // this is the last job of the operation
  assign q_go = !l_v || l_last;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {x_v, l_v} <= '0;
    else {x_v, l_v} <= {!q_go || s_v, x_v};

  always_ff @(posedge clk) begin
    if (q_go) begin
      x  <= s;
      xm <= s.o.m;
      xd <= sd;
    end else begin
      x  <= l;
      xm <= pr;
      xd <= ld;
    end
    l  <= x;
    pm <= xm;
    ld <= xd;
    v0 <= xv;
  end

  // ==== blend pipe: no stalls ====================================================================
  // L1: to linear light, L2: back to the surface encoding
  localparam int L1 = conv_lat(1'b1, 1'b0, 1'b0), L2 = conv_lat(1'b0, 1'b0, 1'b1);
  localparam int BL = 1 + PRE_LAT + 3 + L1 + 2 + L2 + 1;  // stages
  logic [BL:0] bv;
  logic        bb;
  rt_t         l_t;
  assign l_t.s    = l.s;
  assign l_t.grp  = l.o.grp;
  assign l_t.m    = pm & eq;
  assign l_t.last = l_last;
  vg_vpipe #(BL) u_bv (
    .clk,
    .rst_n,
    .ce  (1'b1),
    .vi  (l_v),
    .vo  (b_v),
    .busy(bb),
    .v   (bv)
  );
  vg_dly #(
    .W($bits(rt_t)),
    .N(BL)
  ) u_bt (
    .clk,
    .rst_n,
    .ce(1'b1),
    .d (l_t),
    .q (b_t)
  );
  // 1: unpack   2..3: premultiply   4: factors
  col_t d1, d3, s3;  // destination after stages 1, 3; source at stage 3
  chan_t [2:0] a3;  // source alpha per channel at stage 3
  logic [31:0] or1, orz;  // sink mode: bits to set
  vg_dly #(
    .W(32),
    .N(BL - 2)
  ) u_or (
    .clk,
    .rst_n,
    .ce(1'b1),
    .d (or1),
    .q (orz)
  );

  always_ff @(posedge clk) begin
    d1  <= unpack(v0, cfg.sfmt);
    or1 <= l.o.s[31:0];
  end

  vg_premul u_dp (
    .clk,
    .ce(1'b1),
    .en(!cfg.sfmt.cs.pre),
    .d (d1),
    .q (d3)
  );

  vg_dly #(
    .W($bits(col_t) + 3 * (CF + 1)),
    .N(1 + PRE_LAT)
  ) u_sd (
    .clk,
    .rst_n,
    .ce(1'b1),
    .d ({l.o.s, l.o.a}),
    .q ({s3, a3})
  );

  // 5: products   6: sum
  // Product with the rounding constant; the caller drops CF bits.
  function automatic logic [2*CF+1:0] mul(input chan_t a, input chan_t b);
    return (2 * CF + 2)'(a) * (2 * CF + 2)'(b) + (2 * CF + 2)'(ONE >> 1);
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
    x = (CF + 2)'(s) + (CF + 2)'(t2);
    y = (CF + 2)'(d) + (CF + 2)'(t1);
    unique case (cfg.blend)
      BL_SRC:                 r = (CF + 2)'(s);
      BL_SRC_OVER, BL_SCREEN: r = x;
      BL_DST_OVER:            r = y;
      BL_SRC_IN:              r = (CF + 2)'(t1);
      BL_DST_IN:              r = (CF + 2)'(t2);
      BL_MULTIPLY:            r = (CF + 2)'(t1) + (CF + 2)'(t2);
      BL_DARKEN:              r = x < y ? x : y;
      BL_LIGHTEN:             r = x > y ? x : y;
      default:                r = (CF + 2)'(s) + (CF + 2)'(d);
    endcase
    return r > (CF + 2)'(ONE) ? ONE : chan_t'(r);
  endfunction

  logic [2:0][2*CF+1:0] p1, p2;  // s * f1, d * f2: r g b in 2 1 0
  logic [2*CF+1:0] pa;  // product for the result alpha
  chan_t [2:0] f1f, f2f;  // f1, f2
  chan_t fa;  // .. for the result alpha
  // source, destination at stages 4, 5; blended colour and destination at 6
  col_t sf, df, s4, d4, r5, d5;
  wire chan_t ta = chan_t'(pa >> CF);
  // alpha of the result, before clamping
  wire [CF+1:0] aw = cfg.blend == BL_SRC ? (CF+2)'(s4.a) : cfg.blend == BL_SRC_IN ||
      cfg.blend == BL_DST_IN ? (CF+2)'(ta) :
      cfg.blend == BL_ADDITIVE ? (CF+2)'(s4.a) + (CF+2)'(d4.a) : (CF+2)'(s4.a) + (CF+2)'(ta);

  always_ff @(posedge clk) begin
    f1f  <= {f1(d3.r, d3.a), f1(d3.g, d3.a), f1(d3.b, d3.a)};
    f2f  <= {f2(s3.r, a3[2]), f2(s3.g, a3[1]), f2(s3.b, a3[0])};
    fa   <= cfg.blend == BL_SRC_IN || cfg.blend == BL_DST_IN ? s3.a : ONE - s3.a;
    sf   <= s3;
    df   <= d3;
    p1   <= {mul(sf.r, f1f[2]), mul(sf.g, f1f[1]), mul(sf.b, f1f[0])};
    p2   <= {mul(df.r, f2f[2]), mul(df.g, f2f[1]), mul(df.b, f2f[0])};
    pa   <= mul(df.a, fa);
    s4   <= sf;
    d4   <= df;
    r5.r <= comb(s4.r, d4.r, chan_t'(p1[2] >> CF), chan_t'(p2[2] >> CF));
    r5.g <= comb(s4.g, d4.g, chan_t'(p1[1] >> CF), chan_t'(p2[1] >> CF));
    r5.b <= comb(s4.b, d4.b, chan_t'(p1[0] >> CF), chan_t'(p2[0] >> CF));
    r5.a <= aw > (CF + 2)'(ONE) ? ONE : chan_t'(aw);
    d5   <= d4;
  end

  // coverage in linear light (one sample per pixel only)
  cs_t cp, cl, cm;  // surface encoding, premultiplied; .. linear; the one used for coverage

  always_comb begin
    cp      = cfg.sfmt.cs;
    cp.pre  = 1'b1;
    cl      = cp;
    cl.srgb = 1'b0;
    cm      = cfg.ns == 1 ? cl : cp;
  end

  // result, destination in linear light; mixed; in the surface encoding
  col_t r6, d6, r8, r9;
  logic [WF:0] c1, n1, cc, nc;  // coverage, 1.0 - coverage; .. aligned with r6, d6

  vg_convert #(
    .HAS_LUM(0),
    .HAS_FWD(0)
  ) u_cr (
    .clk,
    .rst_n,
    .ce  (1'b1),
    .from(cp),
    .to  (cm),
    .d   (r5),
    .q   (r6)
  );

  vg_convert #(
    .HAS_LUM(0),
    .HAS_FWD(0)
  ) u_cd (
    .clk,
    .rst_n,
    .ce  (1'b1),
    .from(cp),
    .to  (cm),
    .d   (d5),
    .q   (d6)
  );

  always_ff @(posedge clk) begin
    c1 <= cfg.ns == 1 ? l.o.cov : WONE;
    n1 <= cfg.ns == 1 ? WONE - l.o.cov : '0;
  end

  vg_dly #(
    .W(2 * (WF + 1)),
    .N(PRE_LAT + 3 + L1)
  ) u_cc (
    .clk,
    .rst_n,
    .ce(1'b1),
    .d ({c1, n1}),
    .q ({cc, nc})
  );

  // products; result = r * cov + d * (1 - cov)
  localparam int MW = CF + WF + 3;
  logic [3:0][MW-1:0] m7r, m7d;
  function automatic chan_t lerp(input logic [MW-1:0] a, input logic [MW-1:0] b);
    return chan_t'((a + b + MW'(WONE >> 1)) >> WF);
  endfunction

  always_ff @(posedge clk) begin
    m7r <= {MW'(r6.r) * MW'(cc), MW'(r6.g) * MW'(cc), MW'(r6.b) * MW'(cc), MW'(r6.a) * MW'(cc)};
    m7d <= {MW'(d6.r) * MW'(nc), MW'(d6.g) * MW'(nc), MW'(d6.b) * MW'(nc), MW'(d6.a) * MW'(nc)};
    r8  <= {lerp(m7r[3], m7d[3]), lerp(m7r[2], m7d[2]), lerp(m7r[1], m7d[1]), lerp(m7r[0], m7d[0])};
  end

  vg_convert #(
    .HAS_INV(0),
    .HAS_LUM(0)
  ) u_co (
    .clk,
    .rst_n,
    .ce  (1'b1),
    .from(cm),
    .to  (cfg.sfmt.cs),
    .d   (r8),
    .q   (r9)
  );

  always_ff @(posedge clk) b_d <= sink ? orz : pack(r9, cfg.sfmt);

  assign idle = used == 0 && !i_v && !a_v && !p_v && !h_v && !h2_v && !q_op && !q_ev && !s_v &&
      !x_v && !l_v && !bb && !wq_v && ov == 0;
  wire unused = &{1'b0, fcnt, bv, fs_ri, fs_n};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  localparam int CK6 = 1 + PRE_LAT + 3, CK8 = CK6 + L1;  // stages of r5, r6
  `VG_CHK(a_idle, !idle |-> $stable(c_sink) && $stable(cfg.sfmt), "the state of the draw changes")
  // operations
  `VG_CHK(a_op, i_v |-> i.m != 0 && i.cov <= WONE, "an operation without items, or its coverage")
  `VG_CHK(a_color, i_v && !c_sink |-> col_ok(i.s
                   ) && i.a[0] <= ONE && i.a[1] <= ONE && i.a[2] <= ONE,
          "a colour is larger than 1.0")
  `VG_HOLD(a_in, i_v, i_r, i)
  `VG_HOLD(a_rq, rq_v, rq_r, rq_a)
  `VG_HOLD(a_wq, wq_v, wq_r, ({wq_a, wq_d, wq_s}))
  // slots
  logic [ N-1:0] ck_la;  // slots with the line of p
  logic [NO-1:0] ck_o;  // writes on their way with the line of p
  always_comb begin
    for (int k = 0; k < N; k++) ck_la[k] = sv[k] && sla[k] == p.la;
    for (int k = 0; k < NO; k++) ck_o[k] = ov[k] && ola[k] == p.la;
  end
  `VG_CHK(a_used, used == (SW + 1)'($countones(sv)), "number of slots in use")
  `VG_CHK(a_ring, slot_t'(used) == slot_t'(ap - ep), "slots are not used in order")
  `VG_CHK(a_slot, p_v |-> hv == ck_la && $onehot0(hv), "slot of a line is not right")
  `VG_CHK(a_alloc, go && !hit |-> !sv[ap], "a slot in use is taken")
  `VG_CHK(a_free, ev_go |-> sv[ep] && n_open[ep] == 0 && !(go && csv[ep]),
          "a slot with open operations is given back")
  `VG_CHK(a_order, rq_v |-> ck_o == 0, "a read overtakes the write of the same line")
  `VG_CHK(a_out, ev_go && ev_dirty |-> !ov[owp], "too many writes on their way")
  `VG_CHK(a_done, w_done |-> ov[orp], "a write is reported that was not sent")
  `VG_CHK(a_wbytes, wq_v |-> wq_s != 0, "a write without bytes")
  for (genvar k = 0; k < N; k++) begin : g_ck
    `VG_CHK(a_open, b_v && b_t.last && b_t.s == slot_t'(k) |-> n_open[k] != 0 && sv[k],
            "an operation ends that is not open")
    `VG_CHK(a_over, go && csv[k] |-> n_open[k] != '1, "counter of open operations overflows")
  end
  // lines from memory
  `VG_CHK(a_want, go && need |-> fs_ri, "slot of a line is lost")
  `VG_CHK(a_fill, fs_v |-> sv[fs], "a line for a free slot")
  `VG_CHK(a_fdone, (fill_use |-> fdone != 0) and fdone <= (SW + 1)'(N), "lines read and used")
  `VG_CHK(a_bank, !(b_v && fill_go && b_t.s[0] == fs[0]), "two writes on one port")
  `VG_CHK(a_read, rd2 |-> !ev_go, "two reads on one port")
  // jobs
  `VG_CHK(a_job, l_v |-> l_t.m != 0, "a job without items")
  `VG_CHK(a_result, b_v |-> sv[b_t.s] && b_t.m != 0, "a result for a free slot")
  `VG_CHK(a_item, l_v && l2 == 3'd5 |-> pm[63:16] == 0, "an item behind the end of the line")
  `VG_CHK(a_item2, l_v && l2 == 3'd4 |-> pm[63:32] == 0, "an item behind the end of the line")
  `VG_BALANCE(a_ops, ck_op, i_v && i_r, b_v && b_t.last, idle)
  `VG_BALANCE(a_items, ck_item, i_v && i_r ? $countones(i.m) : 0, b_v ? $countones(b_t.m) : 0, idle)
  // values in the blend pipe
  `VG_CHK(a_mult, bv[1+PRE_LAT] && !sink && cfg.blend == BL_MULTIPLY |-> pre_ok(d3),
          "factor 1 - alpha + colour is larger than 1.0")
  `VG_CHK(a_v3, bv[1+PRE_LAT] && !sink |-> col_ok(d3) && col_ok(s3), "input larger than 1.0")
  `VG_CHK(a_v6, bv[CK6] && !sink |-> col_ok(r5) && col_ok(d5), "blended value larger than 1.0")
  `VG_CHK(a_v8, bv[CK8] && !sink |-> col_ok(r6) && col_ok(d6), "linear value larger than 1.0")
  `VG_CHK(a_weight, bv[CK8] && !sink |-> cc <= WONE && nc <= WONE && cc + nc == WONE,
          "weights of source and destination")
  `VG_CHK(a_v10, bv[CK8+2] && !sink |-> col_ok(r8), "mixed value larger than 1.0")
  `VG_CHK(a_v12, bv[CK8+2+L2] && !sink |-> col_ok(r9), "result larger than 1.0")
`endif
endmodule
