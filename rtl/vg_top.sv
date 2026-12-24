// vg_top.sv - OpenVG accelerator: AXI4-Lite registers, AXI4 master, one interrupt.
//
//   registers -> front end -> edge store -> rasteriser -+-> dispatch -> mask -> shade -> split -> blend -> memory
//                                       coverage resolve +
module vg_top import vg_pkg::*; #(parameter int EAW = 12, LANES = 16, CSW = 4, CWAYS = 4) (
  input  logic clk, rst_n,
  input  logic s_awvalid, output logic s_awready, input logic [14:0] s_awaddr,
  input  logic s_wvalid, output logic s_wready, input logic [31:0] s_wdata, input logic [3:0] s_wstrb,    // whole words only
  output logic s_bvalid, input logic s_bready, output logic [1:0] s_bresp,
  input  logic s_arvalid, output logic s_arready, input logic [14:0] s_araddr,
  output logic s_rvalid, input logic s_rready, output logic [31:0] s_rdata, output logic [1:0] s_rresp,
  output logic irq,
  output logic m_arvalid, input logic m_arready, output logic [31:0] m_araddr, output logic [3:0] m_arid, output logic [7:0] m_arlen,
  output logic [2:0] m_arsize, output logic [1:0] m_arburst,
  input  logic m_rvalid, output logic m_rready, input logic [127:0] m_rdata, input logic [3:0] m_rid, input logic m_rlast, input logic [1:0] m_rresp,
  output logic m_awvalid, input logic m_awready, output logic [31:0] m_awaddr, output logic [3:0] m_awid, output logic [7:0] m_awlen,
  output logic [2:0] m_awsize, output logic [1:0] m_awburst,
  output logic m_wvalid, input logic m_wready, output logic [127:0] m_wdata, output logic [15:0] m_wstrb, output logic m_wlast,
  input  logic m_bvalid, output logic m_bready, input logic [3:0] m_bid, input logic [1:0] m_bresp);

  // ==== AXI4-Lite slave ================================================================================
  logic wr_v, wr_r;
  logic [31:0] rd_d;
  logic rpend;
  assign wr_v = s_awvalid && s_wvalid && (!s_bvalid || s_bready);
  assign s_awready = wr_v && wr_r;
  assign s_wready  = wr_v && wr_r;
  assign s_bresp = 2'b00; assign s_rresp = 2'b00;
  assign s_arready = init_done && !rpend && !s_rvalid;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin s_bvalid <= 1'b0; s_rvalid <= 1'b0; rpend <= 1'b0; end
    else begin
      if (wr_v && wr_r) s_bvalid <= 1'b1; else if (s_bready) s_bvalid <= 1'b0;
      rpend <= s_arvalid && s_arready;
      if (rpend) s_rvalid <= 1'b1; else if (s_rready) s_rvalid <= 1'b0;
    end
  always_ff @(posedge clk) if (rpend) s_rdata <= rd_d;

  // ==== registers =======================================================================================
  draw_t cfg;
  logic [5:0][31:0] mtx;
  logic [31:0] p_scale, p_bias, n_edges;
  logic [31:0][3:0][XW-1:0] rect;
  logic signed [5:0][MF+28:0] gm;
  logic signed [31:0] g_rho;
  logic signed [RF+1:0] g_fx, g_fy;
  logic signed [RF+10:0] g_d;
  col_t solid_raw, solid;
  logic signed [3:0][23:0] xf_s;
  logic signed [3:0][CF+1:0] xf_b;
  tex_t [1:0] tcfg;
  level_t [1:0][MAX_MIP-1:0] tlvl;
  logic signed [1:0][8:0][MF+28:0] tm;
  col_t [1:0] tfill_raw, tfill;
  logic rw_we, ramp_dirty, ramp_go, ramp_busy, ramp_done, cache_en, go_path, go_clear, go_resolve, busy, done, err, init_done;
  logic [8:0] rw_n;
  logic [2:0] rw_k;
  logic [32:0] rw_d;
  logic [3:0] n_hit, n_miss;
  vg_regs u_regs (.clk, .rst_n, .wr_v, .wr_r, .wr_a(s_awaddr), .wr_d(s_wdata), .rd_a(s_araddr), .rd_d, .init_done, .cfg, .mtx, .p_scale, .p_bias, .rect, .gm, .g_rho, .g_fx, .g_fy, .g_d,
    .solid_raw, .xf_s, .xf_b, .tcfg, .tlvl, .tm, .tfill_raw, .rw_we, .rw_n, .rw_k, .rw_d, .ramp_dirty, .ramp_done, .cache_en, .go_path, .go_clear, .go_resolve,
    .busy, .done, .err, .n_edges(resolving ? 32'd0 : n_edges), .n_hit, .n_miss, .irq);

  // ==== memory clients =====================================================================================
  localparam int R_PATH = 0, R_EDGE = 1, R_COV = 2, R_MASK = 3, R_TEX = 4, R_DST = 5, NR = 6;
  localparam int W_EDGE = 0, W_COV = 1, W_DST = 2, NW = 3;
  logic [NR-1:0] rq_v, rq_r, rs_v, rs_r;
  logic [NR-1:0][LAW-1:0] rq_a;
  logic [NR-1:0][LW-1:0] rs_d;
  logic [NW-1:0] wq_v, wq_r, w_done, w_idle;
  logic [NW-1:0][LAW-1:0] wq_a;
  logic [NW-1:0][LW-1:0] wq_d;
  logic [NW-1:0][LINE_B-1:0] wq_s;
  logic mem_busy;
  vg_mem #(.NR(NR), .NW(NW), .RD({7'd16, 7'd32, 7'd4, 7'd4, 7'd16, 7'd4})) u_mem (.clk, .rst_n, .rq_v, .rq_r, .rq_a, .rs_v, .rs_r, .rs_d, .wq_v, .wq_r, .wq_a, .wq_d, .wq_s, .w_done, .w_idle, .busy(mem_busy),
    .m_arvalid, .m_arready, .m_araddr, .m_arid, .m_arlen, .m_arsize, .m_arburst, .m_rvalid, .m_rready, .m_rdata, .m_rid, .m_rlast, .m_rresp,
    .m_awvalid, .m_awready, .m_awaddr, .m_awid, .m_awlen, .m_awsize, .m_awburst, .m_wvalid, .m_wready, .m_wdata, .m_wstrb, .m_wlast, .m_bvalid, .m_bready, .m_bid, .m_bresp);

  // ==== control ===============================================================================================
  typedef enum logic [2:0] { C_IDLE, C_START, C_RUN, C_FLUSH, C_END } ctl_e;
  ctl_e cs;
  logic clearing, resolving, start, src_done, front_busy, pix_busy, rop_idle, t_done;
  logic ready;                                               // set-up complete
  wire sink = cfg.sink && !resolving;
  assign start = cs == C_START;
  assign busy  = cs != C_IDLE || go_path || go_clear || go_resolve;
  assign done  = cs == C_END;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin cs <= C_IDLE; clearing <= 1'b0; resolving <= 1'b0; src_done <= 1'b0; end
    else unique case (cs)
      C_IDLE:  if (go_path || go_clear || go_resolve) begin clearing <= go_clear; resolving <= go_resolve; cs <= C_START; end
      C_START: begin src_done <= resolving; cs <= C_RUN; end
      C_RUN: begin
        if (t_done) src_done <= 1'b1;
        if (src_done && ready && !front_busy && !pix_busy) cs <= C_FLUSH;
      end
      C_FLUSH: if (rop_idle && !mem_busy) cs <= C_END;
      default: cs <= C_IDLE;
    endcase

  // ---- set-up: ramp table, fill colours, solid paint, constant source colour ------------------------------------
  typedef enum logic [2:0] { U_IDLE, U_RAMP, U_FILL0, U_FILL1, U_SOLID, U_SRC, U_WAIT } ust_e;
  ust_e us;
  logic su, su_v, su_vo, su_sent, cs_v;
  col_t su_d, su_q, src, sh_s;
  cs_t  su_to;
  chan_t [2:0] srca, sh_a;
  logic sh_v, sh_r, sh_pr;
  wire grad = cfg.paint == PT_LINEAR || cfg.paint == PT_RADIAL;
  wire src_const = !cfg.image_en && cfg.paint == PT_SOLID;
  wire need_su = us == U_FILL0 ? cfg.image_en : us == U_FILL1 ? cfg.paint == PT_PATTERN : us == U_SOLID && cfg.paint == PT_SOLID;
  assign su    = us == U_FILL0 || us == U_FILL1 || us == U_SOLID;
  assign su_v  = su && need_su && !su_sent;
  assign su_d  = us == U_FILL0 ? tfill_raw[0] : us == U_FILL1 ? tfill_raw[1] : solid_raw;
  always_comb begin
    su_to = us == U_FILL0 ? tcfg[0].fmt.cs : us == U_FILL1 ? tcfg[1].fmt.cs : '{lum: 1'b0, pre: 1'b1, srgb: 1'b1};
    su_to.pre = 1'b1;
  end
  assign ready = us == U_IDLE && cs == C_RUN;
  assign ramp_go = us == U_RAMP && grad && ramp_dirty && !su_sent;
  assign ramp_done = us == U_WAIT && !ramp_busy && grad;     // the table matches the registers
  assign cs_v = us == U_SRC && !su_sent && src_const;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin us <= U_IDLE; su_sent <= 1'b0; end
    else unique case (us)
      U_IDLE:  if (start) begin us <= U_RAMP; su_sent <= 1'b0; end
      U_RAMP:  us <= U_FILL0;
      U_FILL0: if (!need_su || su_vo) begin us <= U_FILL1; su_sent <= 1'b0; end else su_sent <= 1'b1;
      U_FILL1: if (!need_su || su_vo) begin us <= U_SOLID; su_sent <= 1'b0; end else su_sent <= 1'b1;
      U_SOLID: if (!need_su || su_vo) begin us <= U_SRC; su_sent <= 1'b0; end else su_sent <= 1'b1;
      U_SRC:   if (!src_const || sh_v) begin us <= U_WAIT; su_sent <= 1'b0; end else su_sent <= 1'b1;
      default: if (!ramp_busy) us <= U_IDLE;
    endcase
  always_ff @(posedge clk) begin
    if (su_vo && us == U_FILL0) tfill[0] <= su_q;
    if (su_vo && us == U_FILL1) tfill[1] <= su_q;
    if (su_vo && us == U_SOLID) solid <= su_q;
    if (us == U_SRC && sh_v) begin src <= sh_s; srca <= sh_a; end
  end

  // ==== geometry =====================================================================================================
  logic e_v, e_r, e_line, e_end, e_last, bad, fe_busy, t_busy, ras_busy, t_err, bb_v;
  logic signed [VW-1:0] ex0, ey0, ex1, ey1;
  vg_fe u_fe (.clk, .rst_n, .start(start && !resolving), .clear(clearing), .path_addr(cfg.path_addr), .path_words(cfg.path_words), .w(cfg.w), .h(cfg.h), .mtx, .scale(p_scale), .bias(p_bias),
    .rq_v(rq_v[R_PATH]), .rq_r(rq_r[R_PATH]), .rq_a(rq_a[R_PATH]), .rs_v(rs_v[R_PATH]), .rs_r(rs_r[R_PATH]), .rs_d(rs_d[R_PATH]),
    .e_v, .e_r, .e_x0(ex0), .e_y0(ey0), .e_x1(ex1), .e_y1(ey1), .e_line, .e_end, .e_last, .bad, .busy(fe_busy));
  logic j_v, j_r, j_tile, j_first, rc_v, rc_r, vc_v, vc_r, c_v, c_r, rv_busy;
  edge_t j_e;
  logic [XW-1:0] j_y, j_x, xs, xe, ys, ye;
  logic [2:0] j_g;
  logic [7:0] shp;
  chunk_t rc, vc, c;
  vg_tiler #(.EAW(EAW), .LANES(LANES)) u_til (.clk, .rst_n, .start(start && !resolving), .cfg, .i_v(e_v), .i_r(e_r), .i_x0(ex0), .i_y0(ey0), .i_x1(ex1), .i_y1(ey1), .i_line(e_line), .i_end(e_end), .i_last(e_last),
    .wq_v(wq_v[W_EDGE]), .wq_r(wq_r[W_EDGE]), .wq_a(wq_a[W_EDGE]), .wq_d(wq_d[W_EDGE]), .wq_s(wq_s[W_EDGE]), .w_idle(w_idle[W_EDGE]),
    .rq_v(rq_v[R_EDGE]), .rq_r(rq_r[R_EDGE]), .rq_a(rq_a[R_EDGE]), .rs_v(rs_v[R_EDGE]), .rs_r(rs_r[R_EDGE]), .rs_d(rs_d[R_EDGE]),
    .j_v, .j_r, .j_tile, .j_e, .j_y, .j_g, .j_x, .j_first, .xs, .xe, .ys, .ye, .bb_v, .sh(shp), .ras_busy, .done(t_done), .err(t_err), .n_edges, .busy(t_busy));
  vg_raster #(.LANES(LANES)) u_ras (.clk, .rst_n, .cfg, .rect, .j_v, .j_r, .j_tile, .j_e, .j_y, .j_g, .j_x, .j_first, .xs, .xe, .o_v(rc_v), .o_r(rc_r), .o_c(rc), .busy(ras_busy));
  assign err = !resolving && (bad || t_err);

  // area of the coverage buffer that may be non-zero
  logic [XW-1:0] cx0, cy0, cx1, cy1;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin cx0 <= '1; cy0 <= '1; cx1 <= '0; cy1 <= '0; end
    else if (done && resolving) begin cx0 <= '1; cy0 <= '1; cx1 <= '0; cy1 <= '0; end
    else if (bb_v && sink) begin
      if (xs < cx0) cx0 <= xs;
      if (ys < cy0) cy0 <= ys;
      if (xe > cx1) cx1 <= xe;
      if (ye > cy1) cy1 <= ye;
    end
  vg_resolve u_res (.clk, .rst_n, .start(start && resolving), .cfg, .cx0, .cy0, .cx1, .cy1,
    .rq_v(rq_v[R_COV]), .rq_r(rq_r[R_COV]), .rq_a(rq_a[R_COV]), .rs_v(rs_v[R_COV]), .rs_r(rs_r[R_COV]), .rs_d(rs_d[R_COV]),
    .wq_v(wq_v[W_COV]), .wq_r(wq_r[W_COV]), .wq_a(wq_a[W_COV]), .wq_d(wq_d[W_COV]), .wq_s(wq_s[W_COV]), .w_idle(w_idle[W_COV]), .o_v(vc_v), .o_r(vc_r), .o_c(vc), .busy(rv_busy));
  assign c_v = resolving ? vc_v : rc_v;
  assign c = resolving ? vc : rc;
  assign vc_r = resolving && c_r;
  assign rc_r = !resolving && c_r;
  assign front_busy = fe_busy || t_busy || ras_busy || rv_busy;

  // ==== pixels ===========================================================================================================
  logic dp_v, dp_r, dx_v, dx_r, mx_v, mx_r, sp_v, sp_r, op_v, op_r, d_b, m_b, s_b, k_b;
  piece_t dp, sp;
  pix_t dx, mx, sh_o;
  op_t op;
  wire fast = sink || (src_const && !cfg.mask_en);
  vg_dispatch u_dsp (.clk, .rst_n, .cfg, .sink, .fast, .ready, .src, .srca, .c_v, .c_r, .c, .c_sh(shp), .p_v(dp_v), .p_r(dp_r), .p(dp), .x_v(dx_v), .x_r(dx_r), .x(dx), .busy(d_b));
  vg_mask u_msk (.clk, .rst_n, .go(start), .cfg, .i_v(dx_v), .i_r(dx_r), .i(dx), .rq_v(rq_v[R_MASK]), .rq_r(rq_r[R_MASK]), .rq_a(rq_a[R_MASK]), .rs_v(rs_v[R_MASK]), .rs_r(rs_r[R_MASK]), .rs_d(rs_d[R_MASK]),
    .o_v(mx_v), .o_r(mx_r), .o(mx), .busy(m_b));
  vg_shade #(.CSW(CSW), .CWAYS(CWAYS)) u_shd (.clk, .rst_n, .go(start), .cache_en, .cfg, .gm, .g_rho, .g_fx, .g_fy, .g_d, .rw_we, .rw_n, .rw_k, .rw_d, .ramp_go, .ramp_busy,
    .tcfg, .tlvl, .tm, .tfill, .solid, .xf_s, .xf_b, .su, .su_v, .su_d, .su_from('{lum: 1'b0, pre: 1'b0, srgb: 1'b1}), .su_to, .su_q, .su_vo, .cs_v,
    .i_v(mx_v), .i_r(mx_r), .i(mx), .rq_v(rq_v[R_TEX]), .rq_r(rq_r[R_TEX]), .rq_a(rq_a[R_TEX]), .rs_v(rs_v[R_TEX]), .rs_r(rs_r[R_TEX]), .rs_d(rs_d[R_TEX]),
    .o_v(sh_v), .o_r(sh_r), .o(sh_o), .o_s(sh_s), .o_a(sh_a), .busy(s_b), .n_hit, .n_miss);
  assign sh_r = us == U_SRC || (!fast && sp_r);
  assign sh_pr = sh_v && us != U_SRC;
  always_comb begin
    if (fast) sp = dp;
    else begin
      sp.sh = sh_o.sh; sp.y = sh_o.y; sp.cov = sh_o.cov; sp.s = sh_s; sp.a = sh_a;
      sp.it = cfg.ns == 1 ? (XW+5)'(sh_o.x) : cfg.ns == 4 ? {3'd0, sh_o.x, 2'd0} : {sh_o.x, 5'd0};
      sp.m = cfg.ns == 1 ? 64'd1 : cfg.ns == 4 ? 64'(sh_o.smp[3:0]) : 64'(sh_o.smp);
    end
  end
  assign sp_v = fast ? dp_v : sh_pr;
  assign dp_r = fast && sp_r;
  vg_split u_spl (.clk, .rst_n, .cfg, .sink, .p_v(sp_v), .p_r(sp_r), .p(sp), .o_v(op_v), .o_r(op_r), .o(op), .busy(k_b));
  assign pix_busy = c_v || d_b || m_b || s_b || k_b;
  vg_rop u_rop (.clk, .rst_n, .cfg, .sink, .i_v(op_v), .i_r(op_r), .i(op), .flush(cs == C_FLUSH), .idle(rop_idle),
    .rq_v(rq_v[R_DST]), .rq_r(rq_r[R_DST]), .rq_a(rq_a[R_DST]), .rs_v(rs_v[R_DST]), .rs_r(rs_r[R_DST]), .rs_d(rs_d[R_DST]),
    .wq_v(wq_v[W_DST]), .wq_r(wq_r[W_DST]), .wq_a(wq_a[W_DST]), .wq_d(wq_d[W_DST]), .wq_s(wq_s[W_DST]), .w_done(w_done[W_DST]));
  wire unused = &{1'b0, s_wstrb, w_done[1:0], w_idle[2]};
endmodule
