// vg_mem.sv - memory hub: line requests of all units onto one 128-bit AXI4 master.
//
// Reads: 64-byte INCR bursts, one AXI ID per client.  A request is sent only when the
// client's response FIFO has room for it, so the read channel never blocks and a stalled
// client cannot hold up another one.  Writes: a line becomes one burst that covers only
// the beats with enabled bytes.
module vg_mem import vg_pkg::*; #(parameter int NR = 6, NW = 3, parameter logic [NR-1:0][6:0] RD = {NR{7'd16}}) (   // RD: lines in flight per read client, a power of 2 up to 64
  input  logic clk, rst_n,
  input  logic [NR-1:0] rq_v, output logic [NR-1:0] rq_r, input logic [NR-1:0][LAW-1:0] rq_a,
  output logic [NR-1:0] rs_v, input logic [NR-1:0] rs_r, output logic [NR-1:0][LW-1:0] rs_d,
  input  logic [NW-1:0] wq_v, output logic [NW-1:0] wq_r, input logic [NW-1:0][LAW-1:0] wq_a,
  input  logic [NW-1:0][LW-1:0] wq_d, input logic [NW-1:0][LINE_B-1:0] wq_s,
  output logic [NW-1:0] w_done,                              // a line of this client is in memory (in order)
  output logic [NW-1:0] w_idle,                              // nothing of this client is on its way
  output logic busy,
  // AXI4 master
  output logic m_arvalid, input logic m_arready, output logic [31:0] m_araddr, output logic [3:0] m_arid, output logic [7:0] m_arlen,
  output logic [2:0] m_arsize, output logic [1:0] m_arburst,
  input  logic m_rvalid, output logic m_rready, input logic [127:0] m_rdata, input logic [3:0] m_rid, input logic m_rlast, input logic [1:0] m_rresp,
  output logic m_awvalid, input logic m_awready, output logic [31:0] m_awaddr, output logic [3:0] m_awid, output logic [7:0] m_awlen,
  output logic [2:0] m_awsize, output logic [1:0] m_awburst,
  output logic m_wvalid, input logic m_wready, output logic [127:0] m_wdata, output logic [15:0] m_wstrb, output logic m_wlast,
  input  logic m_bvalid, output logic m_bready, input logic [3:0] m_bid, input logic [1:0] m_bresp);

  localparam int RAW = $clog2(NR), WAW = NW > 1 ? $clog2(NW) : 1, CW = 7;
  assign m_arsize = 3'd4; assign m_arburst = 2'b01; assign m_arlen = 8'd3;
  assign m_awsize = 3'd4; assign m_awburst = 2'b01;

  // ---- read requests, round robin --------------------------------------------------------------
  logic [CW-1:0] cr [NR];                                    // free places in the response FIFO
  logic [RAW-1:0] rrp, rs;
  logic rany;
  wire ar_r = !m_arvalid || m_arready;
  always_comb begin
    rany = 1'b0; rs = '0;
    for (int k = NR - 1; k >= 0; k--) begin
      int i;
      i = (int'(rrp) + k) % NR;
      if (rq_v[i] && cr[i] != 0) begin rany = 1'b1; rs = RAW'(i); end
    end
    rq_r = '0;
    if (rany && ar_r) rq_r[rs] = 1'b1;
  end
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin m_arvalid <= 1'b0; rrp <= '0; end
    else if (ar_r) begin
      m_arvalid <= rany;
      if (rany) rrp <= rs == RAW'(NR - 1) ? '0 : rs + 1'b1;
    end
  always_ff @(posedge clk) if (ar_r && rany) begin m_araddr <= {rq_a[rs], 6'd0}; m_arid <= 4'(rs); end

  // ---- read data: 4 beats make a line -------------------------------------------------------------
  assign m_rready = 1'b1;
  logic [NR-1:0] fbusy;
  for (genvar i = 0; i < NR; i++) begin : g_rd
    logic [2:0][127:0] beat;
    logic [1:0] n;
    logic [CW-1:0] cnt;
    logic full_ok;
    localparam int D = int'(RD[i]);
    logic [$clog2(D):0] fc;
    assign cnt = CW'(fc);
    wire mine = m_rvalid && m_rid == 4'(i);
    vg_fifo #(.W(LW), .D(D)) u_f (.clk, .rst_n, .clr(1'b0), .vi(mine && n == 2'd3), .ri(full_ok), .d({m_rdata, beat}),
      .vo(rs_v[i]), .ro(rs_r[i]), .q(rs_d[i]), .cnt(fc));
    always_ff @(posedge clk) if (mine && n != 2'd3) beat[n] <= m_rdata;
    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n) begin n <= '0; cr[i] <= CW'(D); end
      else begin
        if (mine) n <= n + 1'b1;
        cr[i] <= cr[i] - CW'(rq_v[i] && rq_r[i]) + CW'(rs_v[i] && rs_r[i]);
      end
    assign fbusy[i] = cr[i] != CW'(D);
    wire unused = &{1'b0, cnt, full_ok};
  end

  // ---- writes ---------------------------------------------------------------------------------------
  typedef struct packed { logic [3:0] id; logic [LAW-1:0] a; logic [1:0] b0, b1; } aw_t;
  typedef struct packed { logic [LW-1:0] d; logic [LINE_B-1:0] s; logic [1:0] b0, b1; } wd_t;
  logic [WAW-1:0] wrp, ws;
  logic wany, af_r, wf_r, wf_v, wf_ro, af_v;
  aw_t ai, ao;
  wd_t di, dout;
  logic [2:0] ac, wc;
  logic [3:0] bt;
  always_comb begin
    wany = 1'b0; ws = '0;
    for (int k = NW - 1; k >= 0; k--) begin
      int i;
      i = (int'(wrp) + k) % NW;
      if (wq_v[i]) begin wany = 1'b1; ws = WAW'(i); end
    end
    wq_r = '0;
    if (wany && af_r && wf_r) wq_r[ws] = 1'b1;
    for (int i = 0; i < 4; i++) bt[i] = wq_s[ws][16*i +: 16] != 0;
    di.d = wq_d[ws]; di.s = wq_s[ws];
    di.b0 = bt[0] ? 2'd0 : bt[1] ? 2'd1 : bt[2] ? 2'd2 : 2'd3;
    di.b1 = bt[3] ? 2'd3 : bt[2] ? 2'd2 : bt[1] ? 2'd1 : 2'd0;
    if (bt == 0) begin di.b0 = 2'd0; di.b1 = 2'd0; end       // nothing enabled: one empty beat
    ai = '{id: 4'(ws), a: wq_a[ws], b0: di.b0, b1: di.b1};
  end
  wire wgo = wany && af_r && wf_r;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) wrp <= '0; else if (wgo) wrp <= ws == WAW'(NW - 1) ? '0 : ws + 1'b1;
  vg_fifo #(.W($bits(aw_t)), .D(4)) u_af (.clk, .rst_n, .clr(1'b0), .vi(wgo), .ri(af_r), .d(ai), .vo(af_v), .ro(m_awready), .q(ao), .cnt(ac));
  vg_fifo #(.W($bits(wd_t)), .D(4)) u_wf (.clk, .rst_n, .clr(1'b0), .vi(wgo), .ri(wf_r), .d(di), .vo(wf_v), .ro(wf_ro), .q(dout), .cnt(wc));
  assign m_awvalid = af_v;
  assign m_awaddr  = {ao.a, ao.b0, 4'd0};
  assign m_awid    = ao.id;
  assign m_awlen   = 8'(ao.b1 - ao.b0);
  logic [1:0] wb;                                            // beats sent
  wire [1:0] wi = dout.b0 + wb;
  assign m_wvalid = wf_v;
  assign m_wdata  = dout.d[wi * 128 +: 128];
  assign m_wstrb  = dout.s[wi * 16 +: 16];
  assign m_wlast  = wi == dout.b1;
  assign wf_ro    = m_wready && m_wlast;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) wb <= '0; else if (m_wvalid && m_wready) wb <= m_wlast ? '0 : wb + 1'b1;

  assign m_bready = 1'b1;
  logic [7:0] wn [NW];                                       // lines on their way
  always_comb
    for (int i = 0; i < NW; i++) begin w_done[i] = m_bvalid && m_bid == 4'(i); w_idle[i] = wn[i] == 0; end
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) for (int i = 0; i < NW; i++) wn[i] <= '0;
    else for (int i = 0; i < NW; i++) wn[i] <= wn[i] + 8'(wq_v[i] && wq_r[i]) - 8'(w_done[i]);
  assign busy = |fbusy || !(&w_idle);
  wire unused = &{1'b0, ac, wc, m_rlast, m_rresp, m_bresp};
endmodule
