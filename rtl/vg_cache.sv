//==================================================================================================
// File    : vg_cache.sv
// Project : Tessara-VG
// Module  : vg_cache
// Purpose : Read-only, non-blocking line cache for texels and mask samples
// Used by : vg_tex (4 banks), vg_mask in vg_pixel.sv (1 bank)
//
// Size: 2^BW banks x 2^SW sets x WAYS ways x LINE bytes, LRU replacement.
// WAYS: 1, 2, 4, 8, ..; LINE: 16, 32, 64 or 128; SW >= 1.
//
// A job reads up to LANES 32-bit words.  All tags are looked up and updated when the job enters;
// missing lines are requested from memory at once and the job waits in a FIFO.  Lines come back
// in request order and are written into the data RAM when the job that asked for them reaches
// the head of the FIFO, so older jobs still find the lines they hit.  Memory latency is hidden
// as long as the FIFO holds enough jobs.  A job is queued after its last request, so memory must
// take 2^BW requests without a line being fetched.
//
// Each bank delivers one line per clock.  Lanes that need two different lines of one bank are
// served by extra passes; fin is set on the final pass of a job.
//
// Stages:  1 choose a line per bank, read the tags    2 compare, update tags and ages
//          3 send the misses, queue the job           4 fill, read the data RAM
//          5 select bank and word
//
// Tags and data are in SRAMs outside of this module (ports t_* and d_*), one read and one write
// port each: data is valid one clock after re and stays until the next re.  A word is never read
// and written in the same clock, or the data read then is not used.  Valid bits and ages are
// registers, because a draw forgets all lines in one clock.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_cache
  import vg_pkg::*;
#(
  parameter  int LANES = 4,                 // words per job
  parameter  int BW    = 2,                 // log2 of the banks
  parameter  int SW    = 4,                 // log2 of the sets per bank
  parameter  int WAYS  = 4,                 // ways
  parameter  int LINE  = 64,                // bytes per line
  parameter  int DEPTH = 64,                // jobs that can wait for memory
  parameter  int T     = 1,                 // bits of the tag that travels along
  localparam int NB    = 1 << BW,           // banks
  localparam int WL    = $clog2(WAYS),      // log2 of the ways
  localparam int OW    = $clog2(LINE) + 3,  // bits of a bit offset in a line
  localparam int AW    = 35 - OW,           // bits of a line address
  localparam int DW    = LINE * 8,          // bits per line
  localparam int RAW   = SW + WL            // bits of a data RAM address: {set, way}
) (
  // clock, reset, control
  input  logic                               clk,
  input  logic                               rst_n,
  input  logic                               inval,   // forget everything (idle only)
  input  logic                               enable,  // 0: every access misses (for measurements)
  // jobs
  input  logic                               vi,
  output logic                               ri,
  input  logic [LANES-1:0]                   lv,      // lane used
  input  logic [LANES-1:0][  AW-1:0]         la,      // line address: byte address / LINE
  input  logic [LANES-1:0][    BW:0]         lb,      // bank (upper bit unused, 0)
  input  logic [LANES-1:0][  SW-1:0]         ls,      // set
  input  logic [LANES-1:0][  OW-1:0]         lo,      // bit offset inside the line
  input  logic [    T-1:0]                   ti,      // tag, passed along
  // memory: line requests, lines in the same order
  output logic                               rq_v,
  input  logic                               rq_r,
  output logic [   AW-1:0]                   rq_a,    // line address
  input  logic                               rs_v,
  output logic                               rs_r,
  input  logic [   DW-1:0]                   rs_d,
  // results, one pass of a job per clock
  output logic                               vo,
  input  logic                               ro,
  output logic [LANES-1:0]                   lvo,     // lanes served by this pass
  output logic [LANES-1:0][    31:0]         q,       // words, shifted: bit offset lo is bit 0
  output logic                               fin,     // last pass of the job
  output logic [    T-1:0]                   to,
  output logic                               busy,    // some stage is in use
  output logic [      3:0]                   n_hit,   // line look-ups in this clock: hits
  output logic [      3:0]                   n_miss,  // .. and misses
  // tag SRAM: per bank 2^SW words of WAYS tags, one write enable per way
  output logic [   NB-1:0][WAYS-1:0]         t_we,
  output logic [   NB-1:0][  SW-1:0]         t_wa,
  output logic [   NB-1:0][  AW-1:0]         t_wd,
  output logic [   NB-1:0]                   t_re,
  output logic [   NB-1:0][  SW-1:0]         t_ra,
  input  logic [   NB-1:0][WAYS-1:0][AW-1:0] t_rd,
  // data SRAM: per bank 2^SW x WAYS lines; the line written is the same for all banks
  output logic [   NB-1:0]                   d_we,
  output logic [   NB-1:0][ RAW-1:0]         d_wa,
  output logic [   DW-1:0]                   d_wd,
  output logic [   NB-1:0]                   d_re,
  output logic [   NB-1:0][ RAW-1:0]         d_ra,
  input  logic [   NB-1:0][  DW-1:0]         d_rd
);

  localparam int NS = 1 << SW, WW = WAYS > 1 ? WL : 1;

  typedef struct packed {
    logic [LANES-1:0]         lv;         // lanes served by this pass
    logic [LANES-1:0][BW:0]   lb;         // bank per lane
    logic [LANES-1:0][OW-1:0] lo;         // bit offset per lane
    logic [NB-1:0]            bv,  miss;  // bank read; line comes from memory
    logic [NB-1:0][RAW-1:0]   ba;         // RAM address
    logic                     fin;        // last pass
    logic [T-1:0]             t;          // ti of the job
  } ent_t;

  // ---- 1: one line per bank, read the tags; one pass per clock ----------------------------------
  logic [LANES-1:0]         left;  // lanes of the job not served yet
  logic                     part;  // the job was split
  wire  [LANES-1:0]         todo = part ? left : lv;
  logic [LANES-1:0]         take;  // lanes served by this pass
  logic [   NB-1:0]         b_v;  // bank read
  logic [   NB-1:0][AW-1:0] b_la;  // line wanted from the bank
  logic [   NB-1:0][SW-1:0] b_s;  // its set

  // The first unserved lane of a bank chooses the line; lanes with the same line join it.
  always_comb begin
    take = '0;
    b_v  = '0;
    b_la = '0;
    b_s  = '0;
    for (int l = 0; l < LANES; l++) begin
      for (int b = 0; b < NB; b++) begin
        if (todo[l] && lb[l] == (BW + 1)'(b)) begin
          if (!b_v[b]) begin
            b_v[b]  = 1'b1;
            b_la[b] = la[l];
            b_s[b]  = ls[l];
            take[l] = 1'b1;
          end else if (b_la[b] == la[l]) take[l] = 1'b1;
        end
      end
    end
  end

  wire done = (todo & ~take) == 0;
  logic a_v, a_r;
  wire go = vi && a_r;
  assign ri = a_r && done;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      part <= 1'b0;
      left <= '0;
    end else if (go) begin
      part <= !done;
      left <= todo & ~take;
    end

  always_comb
    for (int b = 0; b < NB; b++) begin
      t_re[b] = go && b_v[b];
      t_ra[b] = b_s[b];
    end

  // ---- 2: compare, choose the way, update tags and ages -----------------------------------------
  logic [NS-1:0][WAYS-1:0] val  [NB];  // line valid
  logic [WW-1:0]           age  [NB]                [NS][WAYS];  // 0: most recently used
  ent_t                    a;
  logic [NB-1:0][  AW-1:0] a_la;
  logic [NB-1:0][  SW-1:0] a_s;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) a_v <= 1'b0;
    else if (a_r) a_v <= vi;

  always_ff @(posedge clk)
    if (go) begin
      a.lv   <= take;
      a.lb   <= lb;
      a.lo   <= lo;
      a.bv   <= b_v;
      a.fin  <= done;
      a.t    <= ti;
      a.miss <= '0;
      a.ba   <= '0;
      a_la   <= b_la;
      a_s    <= b_s;
    end

  // the tags read are out of date when the job ahead changed the same set in that clock
  logic [NB-1:0] fw;  // use fw_d instead of the SRAM output
  logic [NB-1:0][WAYS-1:0][AW-1:0] fw_d, tq;
  logic [NB-1:0]         b_hit;  // line is in the cache
  logic [NB-1:0][WW-1:0] b_w;  // its way, or the way to replace

  always_comb begin
    b_hit = '0;
    b_w   = '0;
    // tq: tags of the set; compare, and take the oldest way on a miss
    for (int b = 0; b < NB; b++) begin
      tq[b] = fw[b] ? fw_d[b] : t_rd[b];
      // oldest
      for (int w = 0; w < WAYS; w++) begin
        if (age[b][a_s[b]][w] == WW'(WAYS - 1)) b_w[b] = WW'(w);
      end
      for (int w = 0; w < WAYS; w++) begin
        if (enable && val[b][a_s[b]][w] && tq[b][w] == a_la[b]) begin
          b_hit[b] = 1'b1;
          b_w[b]   = WW'(w);
        end
      end
    end
  end

  logic p_v, p_r;
  wire a_go = a_v && p_r;
  assign a_r = !a_v || a_go;

  always_comb begin
    n_hit  = '0;
    n_miss = '0;
    // a miss writes its tag at once: later jobs hit the line while it is on its way
    for (int b = 0; b < NB; b++) begin
      if (a_go && a.bv[b]) begin
        if (b_hit[b]) n_hit = n_hit + 1'b1;
        else n_miss = n_miss + 1'b1;
      end
      t_wa[b] = a_s[b];
      t_wd[b] = a_la[b];
      for (int w = 0; w < WAYS; w++) t_we[b][w] = a_go && a.bv[b] && !b_hit[b] && b_w[b] == WW'(w);
    end
  end

  always_ff @(posedge clk)
    for (int b = 0; b < NB; b++) begin
      if (t_re[b]) begin
        fw[b] <= t_we[b] != 0 && t_wa[b] == t_ra[b];
        for (int w = 0; w < WAYS; w++) fw_d[b][w] <= t_we[b][w] ? t_wd[b] : tq[b][w];
      end
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n)
      for (int b = 0; b < NB; b++) begin
        val[b] <= '0;
        for (int s = 0; s < NS; s++) begin
          for (int w = 0; w < WAYS; w++) age[b][s][w] <= WW'(w);
        end
      end
    else
      // the way used becomes the youngest; ways that were younger get one older
      for (
          int b = 0; b < NB; b++
      ) begin
        if (inval) val[b] <= '0;
        else if (a_go && a.bv[b]) begin
          val[b][a_s[b]][b_w[b]] <= 1'b1;
          for (int w = 0; w < WAYS; w++) begin
            if (WW'(w) == b_w[b]) age[b][a_s[b]][w] <= '0;
            else if (age[b][a_s[b]][w] < age[b][a_s[b]][b_w[b]])
              age[b][a_s[b]][w] <= age[b][a_s[b]][w] + 1'b1;
          end
        end
      end

  // ---- 3: send the misses, one per clock, then queue the job ------------------------------------
  ent_t                  p;
  logic [NB-1:0]         p_m;  // misses still to send
  logic [NB-1:0][AW-1:0] p_la;
  logic                  f_r;
  logic [NB-1:0]         p_one;  // miss sent in this clock
  assign p_one = p_m & (~p_m + 1'b1);
  wire p_more = (p_m & ~p_one) != 0;  // .. and it is not the last one
  assign rq_v = p_v && p_m != 0 && (p_more || f_r);

  always_comb begin
    rq_a = '0;
    for (int b = 0; b < NB; b++) begin
      if (p_one[b]) rq_a |= p_la[b];
    end
  end

  wire p_go = p_v && f_r && !p_more && (p_m == 0 || rq_r);
  // the job moves on with its last request
  assign p_r = !p_v || p_go;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) p_v <= 1'b0;
    else if (p_r) p_v <= a_v;

  always_ff @(posedge clk)
    if (a_go) begin
      p      <= a;
      p.miss <= a.bv & ~b_hit;
      for (int b = 0; b < NB; b++) p.ba[b] <= RAW'((32'(a_s[b]) << WL) | 32'(b_w[b]));
      p_m  <= a.bv & ~b_hit;
      p_la <= a_la;
    end else if (rq_v && rq_r) p_m <= p_m & ~p_one;

  ent_t h;
  logic h_v, h_r;  // job at the head of the FIFO
  logic [$clog2(DEPTH):0] cnt;

  vg_fifo #(
    .W($bits(ent_t)),
    .D(DEPTH)
  ) u_f (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (p_go),
    .ri (f_r),
    .d  (p),
    .vo (h_v),
    .ro (h_r),
    .q  (h),
    .cnt
  );

  // ---- 4: fill, one line per clock, then read ---------------------------------------------------
  ent_t r, s;
  logic r_v, ce;
  logic [NB-1:0] h_done;  // lines already written
  wire  [NB-1:0] h_m = h.miss & ~h_done, h_one = h_m & (~h_m + 1'b1);
  logic          clash;  // the job ahead reads the very line to be replaced

  // the read of the job ahead must be over before its line is replaced
  always_comb begin
    clash = 1'b0;
    for (int b = 0; b < NB; b++) begin
      if (r_v && r.bv[b] && h_one[b] && r.ba[b] == h.ba[b]) clash = 1'b1;
    end
  end

  // the job ahead must have read its lines
  assign rs_r = h_v && h_m != 0 && (!r_v || ce) && !clash;
  wire fill = rs_v && rs_r;
  wire h_ok = (h_m & ~h_one) == 0 && (h_m == 0 || fill);  // complete after this clock
  assign h_r = h_ok && (!r_v || ce);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) h_done <= '0;
    else if (h_v && h_r) h_done <= '0;
    else if (fill) h_done <= h_done | h_one;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) r_v <= 1'b0;
    else if (!r_v || ce) r_v <= h_v && h_ok;
  always_ff @(posedge clk) if (!r_v || ce) r <= h;
  assign d_wd = rs_d;

  always_comb
    for (int b = 0; b < NB; b++) begin
      d_we[b] = fill && h_one[b];
      d_wa[b] = h.ba[b];
      d_re[b] = ce && r_v && r.bv[b];
      d_ra[b] = r.ba[b];
    end

  // ---- 5: select the bank, then the word --------------------------------------------------------
  logic [2:0] v;
  logic       pb;
  vg_vpipe #(2) u_v (
    .clk,
    .rst_n,
    .ce,
    .vi  (r_v),
    .vo,
    .busy(pb),
    .v
  );
  assign ce = !vo || ro;

  always_ff @(posedge clk)
    if (ce) begin
      s <= r;
      for (int l = 0; l < LANES; l++) begin
        logic [DW-1:0] ln;
        ln = '0;
        for (int b = 0; b < NB; b++) begin
          if (s.lb[l] == (BW + 1)'(b)) ln |= d_rd[b];
        end
        q[l] <= 32'(ln[{s.lo[l][OW-1:5], 5'd0}+:32] >> s.lo[l][4:0]);
      end
      lvo <= s.lv;
      fin <= s.fin;
      to  <= s.t;
    end

  assign busy = a_v || p_v || h_v || r_v || pb;
  wire unused = &{1'b0, cnt, v, s.bv, s.miss, s.ba, a.miss, a.ba};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  for (genvar b = 0; b < NB; b++) begin : g_ck
    logic [WAYS-1:0] ck_hit, ck_age;  // ways with the line wanted; ages that occur in the set
    always_comb begin
      ck_age = '0;
      for (int w = 0; w < WAYS; w++) begin
        ck_hit[w]                 = val[b][a_s[b]][w] && tq[b][w] == a_la[b];
        ck_age[age[b][a_s[b]][w]] = 1'b1;
      end
    end
    `VG_CHK(a_once, a_v && a.bv[b] && enable |-> $onehot0(ck_hit), "a line is in two ways")
    `VG_CHK(a_age, a_v && a.bv[b] |-> &ck_age, "two ways of a set have the same age")
    `VG_CHK(a_tag, $onehot0(t_we[b]), "more than one tag is written")
    `VG_CHK(a_port, d_we[b] && d_re[b] |-> d_wa[b] != d_ra[b], "a line is read and written at once")
  end
  // The line that a job reads is the one it wants.  Lines come in the order of the requests; ck_j
  // holds the lines wanted by the jobs in the FIFO, ck_q the lines requested.
  localparam int CK_J = $clog2(DEPTH) + 1, CK_Q = CK_J + BW + 1;
  logic [NB-1:0][AW-1:0] ck_j[1<<CK_J];
  logic [AW-1:0]         ck_q[1<<CK_Q];
  logic [CK_J-1:0] ck_jw, ck_jr;
  logic [CK_Q-1:0] ck_qw, ck_qr;
  logic [NB-1:0][AW-1:0] ck_want;  // lines of the job that reads now
  always_ff @(posedge clk) begin
    if (p_go) ck_j[ck_jw] <= p_la;
    if (rq_v && rq_r) ck_q[ck_qw] <= rq_a;
    if (h_v && h_r) ck_want <= ck_j[ck_jr];
  end
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {ck_jw, ck_jr, ck_qw, ck_qr} <= '0;
    else begin
      ck_jw <= ck_jw + CK_J'(p_go);
      ck_jr <= ck_jr + CK_J'(h_v && h_r);
      ck_qw <= ck_qw + CK_Q'(rq_v && rq_r);
      ck_qr <= ck_qr + CK_Q'(fill);
    end
  for (genvar b = 0; b < NB; b++) begin : g_ck_b
    logic [(1<<RAW)-1:0] ck_ok;  // filled since the lines were forgotten
    logic [AW-1:0] ck_la[1<<RAW];  // with this line
    always_ff @(posedge clk) if (d_we[b]) ck_la[d_wa[b]] <= ck_q[ck_qr];
    always_ff @(posedge clk or negedge rst_n)
      if (!rst_n) ck_ok <= '0;
      else if (inval) ck_ok <= '0;
      else if (d_we[b]) ck_ok[d_wa[b]] <= 1'b1;
    `VG_CHK(a_line, d_re[b] |-> ck_ok[d_ra[b]] && ck_la[d_ra[b]] == ck_want[b],
            "a job reads another line than it wants")
  end
  for (genvar l = 0; l < LANES; l++) begin : g_ck_l
    `VG_CHK(a_bank, vi && lv[l] |-> lb[l] < (BW + 1)'(NB), "unknown bank")
  end
  `VG_HOLD(a_in, vi, ri, ({lv, la, lb, ls, lo, ti}))
  `VG_HOLD(a_rq, rq_v, rq_r, rq_a)
  `VG_HOLD(a_out, vo, ro, ({lvo, q, fin, to}))
  `VG_CHK(a_pass, go && todo != 0 |-> take != 0, "a pass that serves no lane")
  `VG_CHK(a_lanes, go |-> (take & ~todo) == 0, "a lane is served that is not left")
  `VG_CHK(a_inval, inval |-> !busy, "lines are forgotten while jobs use them")
  `VG_CHK(a_enable, busy |-> $stable(enable), "the cache is switched while jobs use it")
  `VG_CHK(a_answer, fill |-> ck_line > 0, "a line that nobody has asked for")
  `VG_CHK(a_room, p_go |-> f_r, "a job is lost")
  `VG_BALANCE(a_lines, ck_line, rq_v && rq_r, fill, !busy)
  `VG_BALANCE(a_jobs, ck_job, vi && ri, vo && ro && fin, !busy)
`endif
endmodule
