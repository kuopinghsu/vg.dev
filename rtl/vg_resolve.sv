// vg_resolve.sv - turns the coverage buffer into chunks and clears it (vgc_resolve()).
module vg_resolve import vg_pkg::*; (
  input  logic clk, rst_n, start, input draw_t cfg,
  input  logic [XW-1:0] cx0, cy0, cx1, cy1,                  // area that may hold coverage
  output logic rq_v, input logic rq_r, output logic [LAW-1:0] rq_a, input logic rs_v, output logic rs_r, input logic [LW-1:0] rs_d,
  output logic wq_v, input logic wq_r, output logic [LAW-1:0] wq_a, output logic [LW-1:0] wq_d, output logic [LINE_B-1:0] wq_s, input logic w_idle,
  output logic o_v, input logic o_r, output chunk_t o_c, output logic busy);
  // ---- requests: lines of one row after the other -----------------------------------------------
  typedef struct packed { logic [LAW-1:0] la; logic [15:0] m; logic [XW-1:0] y; logic signed [XW+1:0] x; } r_t;    // x: pixel of word 0
  logic run, rowv;                                           // rows left; row address valid
  logic [XW-1:0] y;
  logic signed [XW+1:0] x;
  logic [31:0] ra;                                           // byte address of pixel (0, y)
  logic mv, mr, h_v, h_r;
  r_t mi, h;
  logic [4:0] cnt;
  wire [31:0] fa = ra + 32'({x, 2'b00});                   // word at x
  wire [3:0]  w0 = fa[5:2];
  wire signed [XW+1:0] xb = x - (XW+2)'($signed({1'b0, w0}));
  always_comb begin
    mi.la = fa[31:6]; mi.y = y; mi.x = xb;
    for (int k = 0; k < 16; k++) mi.m[k] = xb + (XW+2)'(k) >= x && xb + (XW+2)'(k) < $signed({2'b00, cx1});
  end
  assign mv = run && rowv && rq_r;
  assign rq_v = run && rowv && mr;
  assign rq_a = mi.la;
  wire go = rq_v && rq_r;
  wire signed [XW+1:0] xn = xb + (XW+2)'(16);
  wire eol = xn >= $signed({2'b00, cx1});
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin run <= 1'b0; rowv <= 1'b0; end
    else if (start) begin run <= cx0 < cx1 && cy0 < cy1; rowv <= 1'b0; end
    else if (run) begin
      if (!rowv) rowv <= 1'b1;
      else if (go && eol) begin rowv <= 1'b0; if (y + 1'b1 >= cy1) run <= 1'b0; end
    end
  always_ff @(posedge clk)
    if (start) begin y <= cy0; x <= $signed({2'b00, cx0}); end
    else if (run) begin
      if (!rowv) ra <= cfg.cov_addr + 32'(y) * 32'({cfg.w, 2'b00});
      else if (go) begin x <= eol ? $signed({2'b00, cx0}) : xn; if (eol) y <= y + 1'b1; end
    end
  vg_fifo #(.W($bits(r_t)), .D(16)) u_f (.clk, .rst_n, .clr(1'b0), .vi(mv), .ri(mr), .d(mi), .vo(h_v), .ro(h_r), .q(h), .cnt);

  // ---- words with equal masks leave together ----------------------------------------------------------
  logic a_v;
  r_t a;
  logic [15:0] nz, eq, nzi;
  logic [LW-1:0] d;
  logic [3:0] fi;
  logic [31:0] v;
  logic [5:0] pc;
  always_comb begin
    for (int k = 0; k < 16; k++) nzi[k] = h.m[k] && rs_d[32*k +: 32] != 0;
    fi = '0;
    for (int k = 15; k >= 0; k--) if (nz[k]) fi = 4'(k);
    v = d[{fi, 5'd0} +: 32];
    for (int k = 0; k < 16; k++) eq[k] = nz[k] && d[32*k +: 32] == v;
    pc = '0;
    for (int k = 0; k < 32; k++) pc += 6'(v[k]);
  end
  wire a_done = nz == 0 || (o_r && (nz & ~eq) == 0);
  wire wfree = !wq_v || wq_r;
  wire take = h_v && rs_v && (!a_v || a_done) && wfree;
  assign h_r = take;
  assign rs_r = h_v && (!a_v || a_done) && wfree;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin a_v <= 1'b0; wq_v <= 1'b0; end
    else begin
      if (!a_v || a_done) a_v <= take;
      if (wfree) wq_v <= take && nzi != 0;
    end
  always_ff @(posedge clk) begin
    if (take) begin
      a <= h; d <= rs_d; nz <= nzi; wq_a <= h.la;
      for (int k = 0; k < 16; k++) wq_s[4*k +: 4] <= {4{nzi[k]}};
    end else if (a_v && o_r) nz <= nz & ~eq;
  end
  assign wq_d = '0;
  assign o_v = a_v && nz != 0;
  assign o_c = '{x: XW'(a.x + (XW+2)'($signed({1'b0, fi}))), y: a.y, px: 64'(eq >> fi), smp: v,
                 cov: cfg.smp_n == 6'd1 ? (WF+1)'(pc) << WF : cfg.smp_n == 6'd4 ? (WF+1)'(pc) << (WF - 2) : cfg.smp_n == 6'd8 ? (WF+1)'(pc) << (WF - 3) : (WF+1)'(pc) << (WF - 5)};
  assign busy = run || h_v || a_v || wq_v || !w_idle;
  wire unused = &{1'b0, cnt, a.la, a.m};
endmodule
