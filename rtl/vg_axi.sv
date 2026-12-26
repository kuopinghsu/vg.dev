//==================================================================================================
// File    : vg_axi.sv
// Project : Tessara-VG
// Module  : vg_axi
// Purpose : Memory interface: line requests of all units onto one 128-bit AXI4 master
// Used by : vg_core
//
// Reads: one INCR burst per line, one AXI ID per client; the line size is a parameter of each
// client (RB: 16, 32, 64 or 128 bytes).  A request is sent only when the client's response FIFO
// has room for it, so the read channel never blocks and a stalled client cannot hold up another
// one.  Writes: a line becomes one burst that covers only the beats with enabled bytes.
//
// FIFOs: read requests (RQD), read data per client (RD), write addresses and data (WQD).
// Every AXI output comes from a FIFO; no input reaches an output in the same clock.
//
//   rq_* -> round robin -> request FIFO -> AR        R -> beats to lines -> FIFO per client -> rs_*
//   wq_* -> round robin -+-> address FIFO -> AW      B -> lines on their way per client -> w_done
//                        +-> data FIFO -> W
//
// An error response (SLVERR, DECERR) gives a pulse on err.  While halt is 1 no new transaction
// starts; what is already in the FIFOs is finished, as AXI demands, until quiet is 1.
// Data of different IDs may be interleaved.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_axi
  import vg_pkg::*;
#(
  parameter int                 NR  = 6,            // read clients
  parameter int                 NW  = 3,            // write clients
  parameter int                 DW  = 512,          // bits of the longest read line
  parameter int                 RQD = 4,            // read request FIFO: entries (a power of 2)
  parameter int                 WQD = 16,           // write FIFOs: lines (a power of 2)
  // per client: lines in flight (a power of 2, up to 128)
  parameter logic [NR-1:0][7:0] RD  = {NR{8'd16}},
  parameter logic [NR-1:0][7:0] RB  = {NR{8'd64}}   // per client: bytes per line
) (
  // clock and reset
  input  logic                      clk,
  input  logic                      rst_n,
  // read clients: request, response
  input  logic [NR-1:0]             rq_v,
  output logic [NR-1:0]             rq_r,
  input  logic [NR-1:0][      27:0] rq_a,       // address / 16
  output logic [NR-1:0]             rs_v,
  input  logic [NR-1:0]             rs_r,
  output logic [NR-1:0][    DW-1:0] rs_d,       // line, in the lower bits
  output logic [NR-1:0]             r_idle,     // nothing of this client is on its way
  // write clients
  input  logic [NW-1:0]             wq_v,
  output logic [NW-1:0]             wq_r,
  input  logic [NW-1:0][   LAW-1:0] wq_a,       // address / 64
  input  logic [NW-1:0][    LW-1:0] wq_d,       // line
  input  logic [NW-1:0][LINE_B-1:0] wq_s,       // byte enables
  output logic [NW-1:0]             w_done,     // a line of this client is in memory (in order)
  output logic [NW-1:0]             w_idle,     // nothing of this client is on its way
  output logic                      busy,       // something is on its way
  // error handling
  input  logic                      halt,       // start no new transaction
  output logic                      err,        // pulse: error response, one clock after it
  output logic                      quiet,      // no transaction is open or waiting in a FIFO
  // AXI4 master: read address
  output logic                      m_arvalid,
  input  logic                      m_arready,
  output logic [  31:0]             m_araddr,
  output logic [   3:0]             m_arid,     // number of the client
  output logic [   7:0]             m_arlen,    // beats - 1
  output logic [   2:0]             m_arsize,   // 16 bytes per beat
  output logic [   1:0]             m_arburst,  // INCR
  // AXI4 master: read data
  input  logic                      m_rvalid,
  output logic                      m_rready,   // always 1
  input  logic [ 127:0]             m_rdata,
  input  logic [   3:0]             m_rid,
  input  logic                      m_rlast,
  input  logic [   1:0]             m_rresp,
  // AXI4 master: write address
  output logic                      m_awvalid,
  input  logic                      m_awready,
  output logic [  31:0]             m_awaddr,
  output logic [   3:0]             m_awid,     // number of the client
  output logic [   7:0]             m_awlen,    // beats - 1
  output logic [   2:0]             m_awsize,
  output logic [   1:0]             m_awburst,
  // AXI4 master: write data
  output logic                      m_wvalid,
  input  logic                      m_wready,
  output logic [ 127:0]             m_wdata,
  output logic [  15:0]             m_wstrb,
  output logic                      m_wlast,
  // AXI4 master: write response
  input  logic                      m_bvalid,
  output logic                      m_bready,   // always 1
  input  logic [   3:0]             m_bid,
  input  logic [   1:0]             m_bresp
);

  localparam int RAW = $clog2(NR), WAW = NW > 1 ? $clog2(NW) : 1, CW = 8;
  assign m_arsize  = 3'd4;
  assign m_arburst = 2'b01;
  assign m_awsize  = 3'd4;
  assign m_awburst = 2'b01;

  // ---- read requests, round robin ---------------------------------------------------------------
  logic [CW-1:0] cr[NR];  // free places in the response FIFO
  logic [RAW-1:0] rrp, rs;  // client with the highest priority; client chosen
  logic                 rany;  // some client can send a request
  logic                 ar_r;  // request FIFO has room
  logic [$clog2(RQD):0] rc;
  typedef struct packed {
    logic [3:0]  id;
    logic [27:0] a;
    logic [3:0]  n;
  } ar_t;  // n: beats - 1
  ar_t ri, ro;  // into and out of the FIFO

  // Cuts between the clients and the choice: a client's ready does not depend on the others.
  logic [NR-1:0] qv, qr;
  logic [NR-1:0][27:0] qa;
  for (genvar i = 0; i < NR; i++) begin : g_rq
    vg_cut #(28) u_q (
      .clk,
      .rst_n,
      .vi(rq_v[i]),
      .ri(rq_r[i]),
      .d (rq_a[i]),
      .vo(qv[i]),
      .ro(qr[i]),
      .q (qa[i])
    );
  end

  always_comb begin
    rany = 1'b0;
    rs   = '0;
    // The loop runs downwards, so the client next to rrp wins.
    for (int k = NR - 1; k >= 0; k--) begin
      int i;
      i = (int'(rrp) + k) % NR;
      if (qv[i] && cr[i] != 0 && !halt) begin
        rany = 1'b1;
        rs   = RAW'(i);
      end
    end
    qr = '0;
    if (rany && ar_r) qr[rs] = 1'b1;
    ri = '{id: 4'(rs), a: qa[rs], n: 4'((RB[rs] >> 4) - 8'd1)};
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) rrp <= '0;
    else if (ar_r && rany) rrp <= rs == RAW'(NR - 1) ? '0 : rs + 1'b1;

  vg_fifo #(
    .W($bits(ar_t)),
    .D(RQD)
  ) u_rq (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (rany),
    .ri (ar_r),
    .d  (ri),
    .vo (m_arvalid),
    .ro (m_arready),
    .q  (ro),
    .cnt(rc)
  );

  assign m_araddr = {ro.a, 4'd0};
  assign m_arid   = ro.id;
  assign m_arlen  = {4'd0, ro.n};

  // ---- read data: beats to lines ----------------------------------------------------------------
  assign m_rready = 1'b1;
  logic [NR-1:0] fbusy;
  logic [NR-1:0] rlast;  // last beat of a line of this client
  for (genvar i = 0; i < NR; i++) begin : g_rd
    localparam int LB = int'(RB[i]), NB = LB / 16;  // bytes, beats per line
    logic [NB-1:0][127:0] beat;  // the last beat goes straight into the FIFO
    logic [   2:0]        n;  // beats so far
    logic [CW-1:0]        cnt;
    logic                 full_ok;
    localparam int D = int'(RD[i]);
    logic [$clog2(D):0] fc;
    assign cnt = CW'(fc);
    wire                    mine = m_rvalid && m_rid == 4'(i);
    wire                    last = n == 3'(NB - 1);
    logic [  NB-1:0][127:0] ld;
    logic [LB*8-1:0]        lq;

    always_comb begin
      ld       = beat;
      ld[NB-1] = m_rdata;
    end

    vg_fifo #(
      .W(LB * 8),
      .D(D)
    ) u_f (
      .clk,
      .rst_n,
      .clr(1'b0),
      .vi (mine && last),
      .ri (full_ok),
      .d  (ld),
      .vo (rs_v[i]),
      .ro (rs_r[i]),
      .q  (lq),
      .cnt(fc)
    );

    assign rs_d[i] = DW'(lq);
    always_ff @(posedge clk)
      for (int k = 0; k < NB; k++) begin
        if (mine && n == 3'(k)) beat[k] <= m_rdata;
      end

    // A place is reserved with the request and free again when the client takes the line.
    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n) begin
        n     <= '0;
        cr[i] <= CW'(D);
      end else begin
        if (mine) n <= last ? '0 : n + 1'b1;
        cr[i] <= cr[i] - CW'(qv[i] && qr[i]) + CW'(rs_v[i] && rs_r[i]);
      end

    assign fbusy[i] = cr[i] != CW'(D);
    assign rlast[i] = mine && last;
    wire unused = &{1'b0, cnt, full_ok, beat[NB-1]};
  end

  // ---- writes -----------------------------------------------------------------------------------
  // Into the address FIFO: client, line, first and last beat to write.
  typedef struct packed {
    logic [3:0]     id;
    logic [LAW-1:0] a;
    logic [1:0]     b0, b1;
  } aw_t;

  typedef struct packed {
    logic [LW-1:0]     d;
    logic [LINE_B-1:0] s;
    logic [1:0]        b0, b1;  // first and last beat
  } wd_t;

  logic [7:0] wn[NW];  // lines on their way, up to 255
  logic [WAW-1:0] wrp, wn_s, ws;  // client with the highest priority; next one; client chosen
  logic wany, wgo, af_r, wf_r, wf_v, wf_ro, af_v;
  aw_t ai, ao;
  wd_t di, dout;
  logic [$clog2(WQD):0] ac, wc;
  logic [3:0] bt;  // beats with enabled bytes

  // The client is chosen one clock before its line is taken (wgo, ws): a line needs up to four
  // clocks on the bus, so a client that gets a turn every other clock loses nothing, and ready does
  // not depend on the valid signals of the others.  A client holds its line until it is taken.
  always_comb begin
    wany = 1'b0;
    wn_s = '0;
    for (int k = NW - 1; k >= 0; k--) begin
      int i;
      i = (int'(wrp) + k) % NW;
      if (wq_v[i] && !(wgo && ws == WAW'(i)) && !(&wn[i]) && !halt) begin
        wany = 1'b1;
        wn_s = WAW'(i);
      end
    end
    // a place must be free behind the line that is taken now
    if (int'(ac) + int'(wgo) >= WQD || int'(wc) + int'(wgo) >= WQD) wany = 1'b0;
    wq_r = '0;
    if (wgo) wq_r[ws] = 1'b1;
    // the first and the last beat that must be written
    for (int i = 0; i < 4; i++) bt[i] = wq_s[ws][16*i+:16] != 0;
    di.d  = wq_d[ws];
    di.s  = wq_s[ws];
    di.b0 = bt[0] ? 2'd0 : bt[1] ? 2'd1 : bt[2] ? 2'd2 : 2'd3;
    di.b1 = bt[3] ? 2'd3 : bt[2] ? 2'd2 : bt[1] ? 2'd1 : 2'd0;
    // nothing enabled: one empty beat
    if (bt == 0) begin
      di.b0 = 2'd0;
      di.b1 = 2'd0;
    end
    ai = '{id: 4'(ws), a: wq_a[ws], b0: di.b0, b1: di.b1};
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      wgo <= 1'b0;
      ws  <= '0;
      wrp <= '0;
    end else begin
      wgo <= wany;
      if (wany) begin
        ws  <= wn_s;
        wrp <= wn_s == WAW'(NW - 1) ? '0 : wn_s + 1'b1;
      end
    end

  vg_fifo #(
    .W($bits(aw_t)),
    .D(WQD)
  ) u_af (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (wgo),
    .ri (af_r),
    .d  (ai),
    .vo (af_v),
    .ro (m_awready),
    .q  (ao),
    .cnt(ac)
  );

  vg_fifo #(
    .W($bits(wd_t)),
    .D(WQD)
  ) u_wf (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (wgo),
    .ri (wf_r),
    .d  (di),
    .vo (wf_v),
    .ro (wf_ro),
    .q  (dout),
    .cnt(wc)
  );

  assign m_awvalid = af_v;
  assign m_awaddr  = {ao.a, ao.b0, 4'd0};
  assign m_awid    = ao.id;
  assign m_awlen   = 8'(ao.b1 - ao.b0);
  logic [1:0] wb;  // beats sent
  // beat of the line on the bus
  wire  [1:0] wi = dout.b0 + wb;
  assign m_wvalid = wf_v;
  assign m_wdata  = dout.d[wi*128+:128];
  assign m_wstrb  = dout.s[wi*16+:16];
  assign m_wlast  = wi == dout.b1;
  assign wf_ro    = m_wready && m_wlast;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) wb <= '0;
    else if (m_wvalid && m_wready) wb <= m_wlast ? '0 : wb + 1'b1;

  // ---- write responses --------------------------------------------------------------------------
  assign m_bready = 1'b1;

  always_comb for (int i = 0; i < NW; i++) w_idle[i] = wn[i] == 0;

  // The response is registered first: it comes from the pins, and its users are far away.
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      w_done <= '0;
      for (int i = 0; i < NW; i++) wn[i] <= '0;
    end else
      for (int i = 0; i < NW; i++) begin
        w_done[i] <= m_bvalid && m_bid == 4'(i);
        wn[i]     <= wn[i] + 8'(wq_v[i] && wq_r[i]) - 8'(w_done[i]);
      end

  assign r_idle = ~(fbusy | qv);
  assign busy   = !(&r_idle) || !(&w_idle);

  // ---- errors -----------------------------------------------------------------------------------
  logic [CW+RAW-1:0] rn;  // lines requested, but not completely received

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      rn  <= '0;
      err <= 1'b0;
    end else begin
      rn  <= rn + (CW + RAW)'(rany && ar_r) - (CW + RAW)'(|rlast);
      err <= (m_rvalid && m_rresp[1]) || (m_bvalid && m_bresp[1]);  // SLVERR, DECERR
    end

  assign quiet = rn == 0 && &w_idle;
  wire unused = &{1'b0, rc, af_r, wf_r, m_rlast, m_rresp[0], m_bresp[0]};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  // ---- clients ----------------------------------------------------------------------------------
  for (genvar i = 0; i < NR; i++) begin : g_ck_r
    localparam int B = int'(RB[i]) / 16;  // beats per line
    `VG_HOLD(a_rq, rq_v[i], rq_r[i], rq_a[i])
    `VG_CHK(a_align, rq_v[i] |-> (rq_a[i] & 28'(B - 1)) == 0, "address inside a line")
    `VG_CHK(a_credit, cr[i] <= CW'(RD[i]), "more free places than the FIFO has")
    `VG_CHK(a_room, g_rd[i].mine && g_rd[i].last |-> g_rd[i].full_ok, "no room for a line")
    // memory: beats of an ID come only after its request, with the last one marked
    logic signed [15:0] ck_b;  // beats still to come
    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n) ck_b <= '0;
      else
        ck_b <= ck_b + (m_arvalid && m_arready && m_arid == 4'(i) ? 16'(B) : 16'd0) -
            16'(g_rd[i].mine);
    `VG_CHK(a_rdata, g_rd[i].mine |-> ck_b > 0, "read data that nobody has asked for")
    `VG_CHK(a_rlast, g_rd[i].mine |-> m_rlast == g_rd[i].last, "RLAST on a wrong beat")
    `VG_CHK(a_line, ck_b == 0 |-> g_rd[i].n == 0, "a line is incomplete")
    `VG_BALANCE(a_lines, ck_l, rq_v[i] && rq_r[i], rs_v[i] && rs_r[i], r_idle[i])
  end
  for (genvar i = 0; i < NW; i++) begin : g_ck_w
    `VG_HOLD(a_wq, wq_v[i], wq_r[i], ({wq_a[i], wq_d[i], wq_s[i]}))
    `VG_CHK(a_done, w_done[i] |-> wn[i] != 0, "a line is reported twice")
    `VG_CHK(a_over, wq_v[i] && wq_r[i] |-> wn[i] != 8'hFF, "too many lines on their way")
    `VG_BALANCE(a_lines, ck_l, wq_v[i] && wq_r[i], w_done[i], w_idle[i])
    logic signed [15:0] ck_b;  // addresses accepted, response still to come
    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n) ck_b <= '0;
      else
        ck_b <= ck_b + 16'(m_awvalid && m_awready && m_awid == 4'(i)) -
            16'(m_bvalid && m_bid == 4'(i));
    `VG_CHK(a_resp, m_bvalid && m_bid == 4'(i) |-> ck_b > 0, "write response without a request")
  end
  `VG_CHK(a_grant_r, $onehot0(qr) && (qr & ~qv) == 0, "a request is taken that is not there")
  `VG_CHK(a_grant_w, $onehot0(wq_r) && (wq_r & ~wq_v) == 0, "a line is taken that is not there")
  `VG_CHK(a_push_w, wgo |-> af_r && wf_r, "no room for a line to write")
  // ---- AXI4, this side --------------------------------------------------------------------------
  `VG_HOLD(a_ar, m_arvalid, m_arready, ({m_araddr, m_arid, m_arlen}))
  `VG_HOLD(a_aw, m_awvalid, m_awready, ({m_awaddr, m_awid, m_awlen}))
  `VG_HOLD(a_w, m_wvalid, m_wready, ({m_wdata, m_wstrb, m_wlast}))
  `VG_CHK(a_arid, m_arvalid |-> int'(m_arid) < NR, "unknown ID")
  `VG_CHK(a_awid, m_awvalid |-> int'(m_awid) < NW, "unknown ID")
  `VG_CHK(a_arlen, m_arvalid |-> m_arlen inside {8'd0, 8'd1, 8'd3, 8'd7}, "burst length")
  `VG_CHK(a_awlen, m_awvalid |-> m_awlen <= 8'd3, "burst length")
  `VG_CHK(a_ar4k, m_arvalid |-> 13'(m_araddr[11:0]) + {1'b0, m_arlen + 8'd1, 4'd0} <= 13'h1000,
          "burst crosses a 4 KB boundary")
  `VG_CHK(a_aw4k, m_awvalid |-> 13'(m_awaddr[11:0]) + {1'b0, m_awlen + 8'd1, 4'd0} <= 13'h1000,
          "burst crosses a 4 KB boundary")
  `VG_CHK(a_awpos, m_awvalid |-> ao.b1 >= ao.b0, "a line without beats")
  `VG_CHK(a_empty, $fell(rst_n) || $past(!rst_n) |-> !m_arvalid && !m_awvalid && !m_wvalid,
          "valid right after reset")
  // the bursts on W have the lengths of those on AW, in the same order
  logic [7:0] ck_len[256];
  logic [7:0] ck_ai, ck_wi, ck_bi;  // bursts: addresses, data, responses
  logic [7:0] ck_wb;  // beats of this burst
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {ck_ai, ck_wi, ck_bi, ck_wb} <= '0;
    else begin
      if (wgo) ck_len[ck_ai] <= 8'(ai.b1 - ai.b0);
      ck_ai <= ck_ai + 8'(wgo);
      ck_bi <= ck_bi + 8'(m_bvalid);
      if (m_wvalid && m_wready) begin
        ck_wb <= m_wlast ? '0 : ck_wb + 1'b1;
        ck_wi <= ck_wi + 8'(m_wlast);
      end
    end
  `VG_CHK(a_wlast, m_wvalid |-> m_wlast == (ck_wb == ck_len[ck_wi]), "WLAST on a wrong beat")
  // ---- AXI4, the memory -------------------------------------------------------------------------
  `VG_CHK(a_rid, m_rvalid |-> int'(m_rid) < NR, "memory: unknown RID")
  `VG_CHK(a_bid, m_bvalid |-> int'(m_bid) < NW, "memory: unknown BID")
  `VG_CHK(a_early, m_bvalid |-> ck_bi != ck_wi, "memory: response before the last beat")
  `VG_CHK(a_resp, !(m_rvalid && m_rresp == 2'b01) && !(m_bvalid && m_bresp == 2'b01),
          "memory: EXOKAY without an exclusive access")
  // ---- stop after an error ----------------------------------------------------------------------
  `VG_CHK(a_halt, halt |-> !rany && !wany, "a transaction starts after an error")
  `VG_CHK(a_count, rlast != 0 |-> rn != 0, "more lines than requests")
  `VG_CHK(a_quiet, quiet && !wgo |-> !m_arvalid && !m_awvalid && !m_wvalid, "not quiet yet")
  `VG_CHK(a_stays, halt && quiet && !wgo |=> !halt || quiet, "a transaction appears while stopped")
`endif
endmodule
