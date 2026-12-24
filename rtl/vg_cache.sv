// vg_cache.sv - read-only, non-blocking line cache for texels and mask samples.
//
// Size: 2^BW banks x 2^SW sets x WAYS ways x 64 bytes (default 16 KB), LRU replacement.
//
// A job reads up to LANES 32-bit words.  All tags are looked up and updated when the job
// enters; missing lines are requested from memory at once and the job waits in a FIFO.
// Lines come back in request order and are written into the data RAM when the job that
// asked for them reaches the head of the FIFO, so older jobs still find the lines they
// hit.  Memory latency is hidden as long as the FIFO holds enough jobs.
//
// Each bank delivers one line per clock.  Lanes that need two different lines of one bank
// are served by extra passes; `fin` is set on the final pass of a job.
module vg_cache import vg_pkg::*; #(parameter int LANES = 4, BW = 2, SW = 4, WAYS = 4, DEPTH = 64, T = 1) (
  input  logic clk, rst_n, inval,                            // inval: forget everything (idle only)
  input  logic enable,                                       // 0: every access misses (for measurements)
  input  logic vi, output logic ri,
  input  logic [LANES-1:0] lv,                               // lane used
  input  logic [LANES-1:0][LAW-1:0] la,                      // line address
  input  logic [LANES-1:0][BW:0] lb,                         // bank (upper bit unused, 0)
  input  logic [LANES-1:0][SW-1:0] ls,                       // set
  input  logic [LANES-1:0][8:0] lo,                          // bit offset inside the line
  input  logic [T-1:0] ti,
  output logic rq_v, input logic rq_r, output logic [LAW-1:0] rq_a,
  input  logic rs_v, output logic rs_r, input logic [LW-1:0] rs_d,
  output logic vo, input logic ro, output logic [LANES-1:0] lvo, output logic [LANES-1:0][31:0] q,
  output logic fin, output logic [T-1:0] to, output logic busy,
  output logic [3:0] n_hit, n_miss);                         // line look-ups in this clock

  localparam int NB = 1 << BW, NS = 1 << SW, WW = $clog2(WAYS);
  typedef struct packed {
    logic [LANES-1:0]          lv;
    logic [LANES-1:0][BW:0]    lb;
    logic [LANES-1:0][8:0]     lo;
    logic [NB-1:0]             bv, miss;                     // bank read; line comes from memory
    logic [NB-1:0][SW+WW-1:0]  ba;                           // RAM address
    logic                      fin;
    logic [T-1:0]              t;
  } ent_t;

  // ---- tag look-up: one pass per clock ----------------------------------------------------------
  logic [LAW-1:0]  tag [NB][NS][WAYS];
  logic [NS-1:0][WAYS-1:0] val [NB];
  logic [WW-1:0]   age [NB][NS][WAYS];                       // 0: most recently used
  logic [LANES-1:0] left;                                    // lanes of the job not served yet
  logic part;                                                // the job was split
  wire [LANES-1:0] todo = part ? left : lv;
  logic [LANES-1:0] take;
  logic [NB-1:0] b_v, b_hit;
  logic [NB-1:0][LAW-1:0] b_la;
  logic [NB-1:0][SW-1:0] b_s;
  logic [NB-1:0][WW-1:0] b_w;
  always_comb begin
    take = '0; b_v = '0; b_hit = '0; b_la = '0; b_s = '0; b_w = '0;
    for (int l = 0; l < LANES; l++)
      for (int b = 0; b < NB; b++)
        if (todo[l] && lb[l] == (BW+1)'(b)) begin
          if (!b_v[b]) begin b_v[b] = 1'b1; b_la[b] = la[l]; b_s[b] = ls[l]; take[l] = 1'b1; end
          else if (b_la[b] == la[l]) take[l] = 1'b1;
        end
    for (int b = 0; b < NB; b++) begin
      for (int w = 0; w < WAYS; w++) if (age[b][b_s[b]][w] == WW'(WAYS - 1)) b_w[b] = WW'(w);        // oldest
      for (int w = 0; w < WAYS; w++)
        if (enable && val[b][b_s[b]][w] && tag[b][b_s[b]][w] == b_la[b]) begin b_hit[b] = 1'b1; b_w[b] = WW'(w); end
    end
  end
  wire done = (todo & ~take) == 0;
  logic p_v, p_r;
  wire  go = vi && p_r;
  assign ri = p_r && done;
  always_comb begin
    n_hit = '0; n_miss = '0;
    for (int b = 0; b < NB; b++) if (go && b_v[b]) begin
      if (b_hit[b]) n_hit = n_hit + 1'b1; else n_miss = n_miss + 1'b1;
    end
  end
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      part <= 1'b0; left <= '0;
      for (int b = 0; b < NB; b++) begin
        val[b] <= '0;
        for (int s = 0; s < NS; s++) for (int w = 0; w < WAYS; w++) age[b][s][w] <= WW'(w);
      end
    end else begin
      if (go) begin part <= !done; left <= todo & ~take; end
      for (int b = 0; b < NB; b++) begin
        if (inval) val[b] <= '0;
        else if (go && b_v[b]) begin
          val[b][b_s[b]][b_w[b]] <= 1'b1;
          for (int w = 0; w < WAYS; w++)
            if (WW'(w) == b_w[b]) age[b][b_s[b]][w] <= '0;
            else if (age[b][b_s[b]][w] < age[b][b_s[b]][b_w[b]]) age[b][b_s[b]][w] <= age[b][b_s[b]][w] + 1'b1;
        end
      end
    end
  always_ff @(posedge clk)
    for (int b = 0; b < NB; b++) if (go && b_v[b]) tag[b][b_s[b]][b_w[b]] <= b_la[b];

  // ---- send the misses, one per clock, then queue the job -------------------------------------------
  ent_t p;
  logic [NB-1:0] p_m;                                        // misses still to send
  logic [NB-1:0][LAW-1:0] p_la;
  logic f_r;
  logic [NB-1:0] p_one;
  assign p_one = p_m & (~p_m + 1'b1);
  wire p_more = (p_m & ~p_one) != 0;
  assign rq_v = p_v && p_m != 0 && (p_more || f_r);
  always_comb begin
    rq_a = '0;
    for (int b = 0; b < NB; b++) if (p_one[b]) rq_a |= p_la[b];
  end
  wire p_go = p_v && f_r && !p_more && (p_m == 0 || rq_r);
  assign p_r = !p_v || p_go;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) p_v <= 1'b0; else if (p_r) p_v <= vi;
  always_ff @(posedge clk)
    if (go) begin
      p.lv <= take; p.lb <= lb; p.lo <= lo; p.bv <= b_v; p.miss <= b_v & ~b_hit; p.fin <= done; p.t <= ti;
      for (int b = 0; b < NB; b++) p.ba[b] <= {b_s[b], b_w[b]};
      p_m <= b_v & ~b_hit; p_la <= b_la;
    end else if (rq_v && rq_r) p_m <= p_m & ~p_one;

  ent_t h;
  logic h_v, h_r;
  logic [$clog2(DEPTH):0] cnt;
  vg_fifo #(.W($bits(ent_t)), .D(DEPTH)) u_f (.clk, .rst_n, .clr(1'b0), .vi(p_go), .ri(f_r), .d(p), .vo(h_v), .ro(h_r), .q(h), .cnt);

  // ---- fill, one line per clock, then read ------------------------------------------------------------
  logic [NB-1:0] h_done;                                     // lines already written
  wire [NB-1:0] h_m = h.miss & ~h_done, h_one = h_m & (~h_m + 1'b1);
  assign rs_r = h_v && h_m != 0 && (!r_v || ce);             // the job ahead must have read its lines
  wire fill = rs_v && rs_r;
  logic r_v, ce;
  wire h_ok = (h_m & ~h_one) == 0 && (h_m == 0 || fill);     // complete after this clock
  assign h_r = h_ok && (!r_v || ce);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) h_done <= '0;
    else if (h_v && h_r) h_done <= '0;
    else if (fill) h_done <= h_done | h_one;
  ent_t r, s;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) r_v <= 1'b0; else if (!r_v || ce) r_v <= h_v && h_ok;
  always_ff @(posedge clk) if (!r_v || ce) r <= h;
  logic [LW-1:0] bq [NB];
  for (genvar b = 0; b < NB; b++) begin : g_b
    vg_ram #(.W(LW), .D(NS * WAYS)) u_d (.clk, .we(fill && h_one[b]), .wa(h.ba[b]), .wd(rs_d),
      .re(ce && r_v && r.bv[b]), .ra(r.ba[b]), .rd(bq[b]));
  end
  // ---- select the bank, then the word ------------------------------------------------------------------
  logic [2:0] v;
  logic pb;
  vg_vpipe #(2) u_v (.clk, .rst_n, .ce, .vi(r_v), .vo, .busy(pb), .v);
  assign ce = !vo || ro;
  always_ff @(posedge clk) if (ce) begin
    s <= r;
    for (int l = 0; l < LANES; l++) begin
      logic [LW-1:0] ln;
      ln = '0;
      for (int b = 0; b < NB; b++) if (s.lb[l] == (BW+1)'(b)) ln |= bq[b];
      q[l] <= 32'(ln[{s.lo[l][8:5], 5'd0} +: 32] >> s.lo[l][4:0]);
    end
    lvo <= s.lv; fin <= s.fin; to <= s.t;
  end
  assign busy = p_v || h_v || r_v || pb;
  wire unused = &{1'b0, cnt, v, s.bv, s.miss, s.ba};
endmodule
