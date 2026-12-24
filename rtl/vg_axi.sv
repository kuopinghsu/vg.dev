//==================================================================================================
// File    : vg_axi.sv
// Project : OpenVG 1.1 accelerator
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
// An error response (SLVERR, DECERR) gives a pulse on err.  While halt is 1 no request is taken
// from a client; what is already in the FIFOs is finished, as AXI demands, until quiet is 1.
// Data of different IDs may be interleaved.
//==================================================================================================

module vg_axi
  import vg_pkg::*;
#(
  parameter int NR  = 6,    // read clients
  parameter int NW  = 3,    // write clients
  parameter int DW  = 512,  // bits of the longest read line
  parameter int RQD = 4,    // read request FIFO: entries (a power of 2)
  parameter int WQD = 16,   // write FIFOs: lines (a power of 2)
  // per client: lines in flight (a power of 2, up to 128)
  parameter logic [NR-1:0][7:0] RD = {NR{8'd16}},
  parameter logic [NR-1:0][7:0] RB = {NR{8'd64}}  // per client: bytes per line
) (
  // clock and reset
  input logic clk,
  input logic rst_n,
  // read clients: request, response
  input  logic [NR-1:0]         rq_v,
  output logic [NR-1:0]         rq_r,
  input  logic [NR-1:0][27:0]   rq_a,  // address / 16
  output logic [NR-1:0]         rs_v,
  input  logic [NR-1:0]         rs_r,
  output logic [NR-1:0][DW-1:0] rs_d,  // line, in the lower bits
  // write clients
  input  logic [NW-1:0]             wq_v,
  output logic [NW-1:0]             wq_r,
  input  logic [NW-1:0][LAW-1:0]    wq_a,    // address / 64
  input  logic [NW-1:0][LW-1:0]     wq_d,    // line
  input  logic [NW-1:0][LINE_B-1:0] wq_s,    // byte enables
  output logic [NW-1:0]             w_done,  // a line of this client is in memory (in order)
  output logic [NW-1:0]             w_idle,  // nothing of this client is on its way
  output logic                      busy,    // something is on its way
  // error handling
  input  logic halt,   // take no request
  output logic err,    // pulse: error response, one clock after it
  output logic quiet,  // no transaction is open or waiting in a FIFO
  // AXI4 master: read address
  output logic        m_arvalid,
  input  logic        m_arready,
  output logic [31:0] m_araddr,
  output logic [3:0]  m_arid,     // number of the client
  output logic [7:0]  m_arlen,    // beats - 1
  output logic [2:0]  m_arsize,   // 16 bytes per beat
  output logic [1:0]  m_arburst,  // INCR
  // AXI4 master: read data
  input  logic         m_rvalid,
  output logic         m_rready,  // always 1
  input  logic [127:0] m_rdata,
  input  logic [3:0]   m_rid,
  input  logic         m_rlast,
  input  logic [1:0]   m_rresp,
  // AXI4 master: write address
  output logic        m_awvalid,
  input  logic        m_awready,
  output logic [31:0] m_awaddr,
  output logic [3:0]  m_awid,   // number of the client
  output logic [7:0]  m_awlen,  // beats - 1
  output logic [2:0]  m_awsize,
  output logic [1:0]  m_awburst,
  // AXI4 master: write data
  output logic         m_wvalid,
  input  logic         m_wready,
  output logic [127:0] m_wdata,
  output logic [15:0]  m_wstrb,
  output logic         m_wlast,
  // AXI4 master: write response
  input  logic       m_bvalid,
  output logic       m_bready,  // always 1
  input  logic [3:0] m_bid,
  input  logic [1:0] m_bresp
);

  localparam int RAW = $clog2(NR), WAW = NW > 1 ? $clog2(NW) : 1, CW = 8;
  assign m_arsize = 3'd4;
  assign m_arburst = 2'b01;
  assign m_awsize = 3'd4;
  assign m_awburst = 2'b01;

  // ---- read requests, round robin ---------------------------------------------------------------
  logic [CW-1:0]        cr [NR];  // free places in the response FIFO
  logic [RAW-1:0]       rrp, rs;  // client with the highest priority; client chosen
  logic                 rany;     // some client can send a request
  logic                 ar_r;     // request FIFO has room
  logic [$clog2(RQD):0] rc;
  typedef struct packed { logic [3:0] id; logic [27:0] a; logic [3:0] n; } ar_t;  // n: beats - 1
  ar_t ri, ro;                                                           // into and out of the FIFO

  always_comb begin
    rany = 1'b0;
    rs = '0;
    // The loop runs downwards, so the client next to rrp wins.
    for (int k = NR - 1; k >= 0; k--) begin
      int i;
      i = (int'(rrp) + k) % NR;
      if (rq_v[i] && cr[i] != 0 && !halt) begin
        rany = 1'b1;
        rs = RAW'(i);
      end
    end
    rq_r = '0;
    if (rany && ar_r) rq_r[rs] = 1'b1;
    ri = '{id: 4'(rs), a: rq_a[rs], n: 4'((RB[rs] >> 4) - 8'd1)};
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) rrp <= '0;
    else if (ar_r && rany) rrp <= rs == RAW'(NR - 1) ? '0 : rs + 1'b1;

  vg_fifo #(.W($bits(ar_t)), .D(RQD)) u_rq (
    .clk,
    .rst_n,
    .clr (1'b0),
    .vi  (rany),
    .ri  (ar_r),
    .d   (ri),
    .vo  (m_arvalid),
    .ro  (m_arready),
    .q   (ro),
    .cnt (rc)
  );

  assign m_araddr = {ro.a, 4'd0};
  assign m_arid = ro.id;
  assign m_arlen = {4'd0, ro.n};

  // ---- read data: beats to lines ----------------------------------------------------------------
  assign m_rready = 1'b1;
  logic [NR-1:0] fbusy;
  logic [NR-1:0] rlast;  // last beat of a line of this client
  for (genvar i = 0; i < NR; i++) begin : g_rd
    localparam int LB = int'(RB[i]), NB = LB / 16;  // bytes, beats per line
    logic [NB-1:0][127:0] beat;                     // the last beat goes straight into the FIFO
    logic [2:0]           n;                        // beats so far
    logic [CW-1:0]        cnt;
    logic                 full_ok;
    localparam int D = int'(RD[i]);
    logic [$clog2(D):0] fc;
    assign cnt = CW'(fc);
    wire                  mine = m_rvalid && m_rid == 4'(i);
    wire                  last = n == 3'(NB - 1);
    logic [NB-1:0][127:0] ld;
    logic [LB*8-1:0]      lq;

    always_comb begin
      ld = beat;
      ld[NB-1] = m_rdata;
    end

    vg_fifo #(.W(LB * 8), .D(D)) u_f (
      .clk,
      .rst_n,
      .clr (1'b0),
      .vi  (mine && last),
      .ri  (full_ok),
      .d   (ld),
      .vo  (rs_v[i]),
      .ro  (rs_r[i]),
      .q   (lq),
      .cnt (fc)
    );

    assign rs_d[i] = DW'(lq);
    always_ff @(posedge clk)
      for (int k = 0; k < NB; k++)
        if (mine && n == 3'(k)) beat[k] <= m_rdata;

    // A place is reserved with the request and free again when the client takes the line.
    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n) begin
        n <= '0;
        cr[i] <= CW'(D);
      end else begin
        if (mine) n <= last ? '0 : n + 1'b1;
        cr[i] <= cr[i] - CW'(rq_v[i] && rq_r[i]) + CW'(rs_v[i] && rs_r[i]);
      end

    assign fbusy[i] = cr[i] != CW'(D);
    assign rlast[i] = mine && last;
    wire unused = &{1'b0, cnt, full_ok, beat[NB-1]};
  end

  // ---- writes -----------------------------------------------------------------------------------
  // Into the address FIFO: client, line, first and last beat to write.
  typedef struct packed { logic [3:0] id; logic [LAW-1:0] a; logic [1:0] b0, b1; } aw_t;

  typedef struct packed {
    logic [LW-1:0]     d;
    logic [LINE_B-1:0] s;
    logic [1:0]        b0, b1;  // first and last beat
  } wd_t;

  logic [7:0]           wn [NW];  // lines on their way, up to 255
  logic [WAW-1:0]       wrp, ws;  // client with the highest priority; client chosen
  logic                 wany, af_r, wf_r, wf_v, wf_ro, af_v;
  aw_t                  ai, ao;
  wd_t                  di, dout;
  logic [$clog2(WQD):0] ac, wc;
  logic [3:0]           bt;  // beats with enabled bytes

  always_comb begin
    wany = 1'b0;
    ws = '0;
    // Choose a client, then find the first and the last beat that must be written.
    for (int k = NW - 1; k >= 0; k--) begin
      int i;
      i = (int'(wrp) + k) % NW;
      if (wq_v[i] && !(&wn[i]) && !halt) begin
        wany = 1'b1;
        ws = WAW'(i);
      end
    end
    wq_r = '0;
    if (wany && af_r && wf_r) wq_r[ws] = 1'b1;
    for (int i = 0; i < 4; i++) bt[i] = wq_s[ws][16*i +: 16] != 0;
    di.d = wq_d[ws];
    di.s = wq_s[ws];
    di.b0 = bt[0] ? 2'd0 : bt[1] ? 2'd1 : bt[2] ? 2'd2 : 2'd3;
    di.b1 = bt[3] ? 2'd3 : bt[2] ? 2'd2 : bt[1] ? 2'd1 : 2'd0;
    // nothing enabled: one empty beat
    if (bt == 0) begin
      di.b0 = 2'd0;
      di.b1 = 2'd0;
    end
    ai = '{id: 4'(ws), a: wq_a[ws], b0: di.b0, b1: di.b1};
  end

  wire wgo = wany && af_r && wf_r;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) wrp <= '0;
    else if (wgo) wrp <= ws == WAW'(NW - 1) ? '0 : ws + 1'b1;

  vg_fifo #(.W($bits(aw_t)), .D(WQD)) u_af (
    .clk,
    .rst_n,
    .clr (1'b0),
    .vi  (wgo),
    .ri  (af_r),
    .d   (ai),
    .vo  (af_v),
    .ro  (m_awready),
    .q   (ao),
    .cnt (ac)
  );

  vg_fifo #(.W($bits(wd_t)), .D(WQD)) u_wf (
    .clk,
    .rst_n,
    .clr (1'b0),
    .vi  (wgo),
    .ri  (wf_r),
    .d   (di),
    .vo  (wf_v),
    .ro  (wf_ro),
    .q   (dout),
    .cnt (wc)
  );

  assign m_awvalid = af_v;
  assign m_awaddr = {ao.a, ao.b0, 4'd0};
  assign m_awid = ao.id;
  assign m_awlen = 8'(ao.b1 - ao.b0);
  logic [1:0] wb;  // beats sent
  // beat of the line on the bus
  wire [1:0] wi = dout.b0 + wb;
  assign m_wvalid = wf_v;
  assign m_wdata = dout.d[wi * 128 +: 128];
  assign m_wstrb = dout.s[wi * 16 +: 16];
  assign m_wlast = wi == dout.b1;
  assign wf_ro = m_wready && m_wlast;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) wb <= '0;
    else if (m_wvalid && m_wready) wb <= m_wlast ? '0 : wb + 1'b1;

  // ---- write responses --------------------------------------------------------------------------
  assign m_bready = 1'b1;

  always_comb
    for (int i = 0; i < NW; i++) begin
      w_done[i] = m_bvalid && m_bid == 4'(i);
      w_idle[i] = wn[i] == 0;
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n)
      for (int i = 0; i < NW; i++) wn[i] <= '0;
    else
      for (int i = 0; i < NW; i++) wn[i] <= wn[i] + 8'(wq_v[i] && wq_r[i]) - 8'(w_done[i]);

  assign busy = |fbusy || !(&w_idle);

  // ---- errors -----------------------------------------------------------------------------------
  logic [CW+RAW-1:0] rn;  // lines requested, but not completely received

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      rn <= '0;
      err <= 1'b0;
    end else begin
      rn <= rn + (CW+RAW)'(rany && ar_r) - (CW+RAW)'(|rlast);
      err <= (m_rvalid && m_rresp[1]) || (m_bvalid && m_bresp[1]);  // SLVERR, DECERR
    end

  assign quiet = rn == 0 && &w_idle;
  wire unused = &{1'b0, rc, ac, wc, m_rlast, m_rresp[0], m_bresp[0]};
endmodule
