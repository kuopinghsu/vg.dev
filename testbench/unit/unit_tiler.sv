// Edge store, tile walker and rasteriser together.
module unit_tiler import vg_pkg::*; #(parameter int EAW = 12, LANES = 16) (
  input  logic clk, rst_n, start,
  input  logic [14:0] w, h, input logic [5:0] ns, smp_n, sc_n, input logic [1:0] pat, input logic [13:0] smp_r, input logic sink, even_odd, sc_en,
  input  logic [31:0][3:0][14:0] rect,
  input  logic i_v, output logic i_r, input logic signed [VW-1:0] i_x0, i_y0, i_x1, i_y1, input logic i_line, i_end, i_last,
  output logic wq_v, input logic wq_r, output logic [LAW-1:0] wq_a, output logic [LW-1:0] wq_d, input logic w_idle,
  output logic rq_v, input logic rq_r, output logic [LAW-1:0] rq_a, input logic rs_v, output logic rs_r, input logic [LW-1:0] rs_d,
  output logic o_v, input logic o_r, output logic [14:0] o_x, o_y, output logic [63:0] o_px, output logic [31:0] o_smp, output logic [16:0] o_cov, output logic [7:0] o_sh,
  output logic done, err, busy, output logic [31:0] n_edges,
  output logic a_some, output logic [14:0] a_x0, a_y0, a_x1, a_y1);
  draw_t cfg;
  always_comb begin
    cfg = '0; cfg.w = w; cfg.h = h; cfg.ns = ns; cfg.smp_n = smp_n; cfg.pat = pat; cfg.smp_r = smp_r; cfg.sink = sink; cfg.even_odd = even_odd;
    cfg.sc_en = sc_en; cfg.sc_n = sc_n; cfg.ebuf_addr = 32'h0010_0000;
  end
  logic jv, jr, jt, jf, tb, rb, bb; edge_t je; logic [XW-1:0] jy, jx, xs, xe, ys, ye; logic [2:0] jg; logic [63:0] ws;
  chunk_t c;
  logic jn; logic [5:0] j0, j1;
  localparam int LKW = EAW + 9;
  logic edg_we, edg_re, lnk_we, lnk_re;
  logic [EAW-1:0] edg_wa, edg_ra, lnk_wa, lnk_ra;
  logic [EDGE_W-1:0] edg_wd, edg_rd;
  logic [LKW-1:0] lnk_wd, lnk_rd;
  logic [1:0][NSMP-1:0] wnd_we, wnd_re;
  logic [1:0][NSMP-1:0][8:0] wnd_wa, wnd_ra;
  logic [1:0][NSMP-1:0][15:0] wnd_wd, wnd_rd;
  vg_sram #(.W(EDGE_W), .D(1 << EAW)) u_e (.clk, .we(edg_we), .wa(edg_wa), .wm('1), .wd(edg_wd), .re(edg_re), .ra(edg_ra), .rd(edg_rd));
  vg_sram #(.W(LKW), .D(1 << EAW)) u_l (.clk, .we(lnk_we), .wa(lnk_wa), .wm('1), .wd(lnk_wd), .re(lnk_re), .ra(lnk_ra), .rd(lnk_rd));
  for (genvar b = 0; b < 2; b++) for (genvar s = 0; s < NSMP; s++)
    vg_sram #(.W(16), .D(512)) u_w (.clk, .we(wnd_we[b][s]), .wa(wnd_wa[b][s]), .wm('1), .wd(wnd_wd[b][s]), .re(wnd_re[b][s]), .ra(wnd_ra[b][s]), .rd(wnd_rd[b][s]));
  // The edge buffer in memory is granted after a random time, as if another tiler had used it.
  logic       m_need, m_ok;
  logic [9:0] lf;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      lf <= 10'd1;
      m_ok <= 1'b0;
    end else begin
      lf <= {lf[8:0], lf[9] ^ lf[6]};
      m_ok <= m_need && (m_ok || lf[5:0] == 0);
    end

  area_t ar; logic ab;       // the area comes 9 clocks after start; the edges begin later
  vg_area #(1) u_a (.clk, .rst_n, .start, .t(1'b0), .busy(ab), .w, .h, .sc_en, .sc_n, .rect, .ar);
  assign {a_some, a_x0, a_y0, a_x1, a_y1} = ar;
  vg_tiler #(EAW, LANES) u_t (.clk, .rst_n, .start, .cfg, .ar, .i_v, .i_r, .i_x0, .i_y0, .i_x1, .i_y1, .i_line, .i_end, .i_last,
    .m_need, .m_ok, .wq_v, .wq_r, .wq_a, .wq_d, .wq_s(ws), .w_idle, .rq_v, .rq_r, .rq_a, .rs_v, .rs_r, .rs_d,
    .j_v(jv), .j_r(jr), .j_tile(jt), .j_e(je), .j_y(jy), .j_g(jg), .j_x(jx), .j_first(jf), .j_c0(j0), .j_c1(j1), .j_new(jn), .xs, .xe, .ys, .ye, .bb_v(bb), .done, .err, .n_edges, .busy(tb),
    .edg_we, .edg_wa, .edg_wd, .edg_re, .edg_ra, .edg_rd, .lnk_we, .lnk_wa, .lnk_wd, .lnk_re, .lnk_ra, .lnk_rd);
  vg_raster #(LANES) u_r (.clk, .rst_n, .cfg, .rect, .j_v(jv), .j_r(jr), .j_tile(jt), .j_e(je), .j_y(jy), .j_g(jg), .j_x(jx), .j_first(jf),
    .j_c0(j0), .j_c1(j1), .j_new(jn), .o_v, .o_r, .o_c(c), .busy(rb), .wnd_we, .wnd_wa, .wnd_wd, .wnd_re, .wnd_ra, .wnd_rd);
  assign {o_sh, o_x, o_y, o_px, o_smp, o_cov} = c;
  assign busy = tb || rb;
`ifdef DBG
  int cy = 0, dn = 0;
  always @(posedge clk) begin
    cy <= cy + 1; if (start) dn <= dn + 1;
    if (dn == `DBG + 1) begin
      if (jv && jr) $display("%0d job tile %b x %0d y %0d g %0d e %0d,%0d-%0d,%0d", cy, jt, jx, jy, jg, je.x0 >>> 13, je.y0 >>> 13, je.x1 >>> 13, je.y1 >>> 13);
      if (u_t.push_t || u_t.push_b) $display("%0d st %0d b %0d push t %b b %b id %0d t %0d t1 %0d", cy, u_t.st, u_t.b, u_t.push_t, u_t.push_b, u_t.pid, u_t.pt, u_t.l_wd.t1);
      if (u_t.dr_v || u_t.set_dir) $display("%0d q in dr %b dir %b cid %0d dto %0d", cy, u_t.dr_v, u_t.set_dir, u_t.c_id, u_t.dto.id);
    end
  end
`endif
endmodule
