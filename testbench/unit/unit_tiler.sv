// Edge store, tile walker and rasteriser together.
module unit_tiler import vg_pkg::*; #(parameter int EAW = 12, LANES = 16) (
  input  logic clk, rst_n, start,
  input  logic [14:0] w, h, input logic [5:0] ns, smp_n, sc_n, input logic [1:0] pat, input logic [13:0] smp_r, input logic sink, even_odd, sc_en,
  input  logic [31:0][3:0][14:0] rect,
  input  logic i_v, output logic i_r, input logic signed [VW-1:0] i_x0, i_y0, i_x1, i_y1, input logic i_line, i_end, i_last,
  output logic wq_v, input logic wq_r, output logic [LAW-1:0] wq_a, output logic [LW-1:0] wq_d, input logic w_idle,
  output logic rq_v, input logic rq_r, output logic [LAW-1:0] rq_a, input logic rs_v, output logic rs_r, input logic [LW-1:0] rs_d,
  output logic o_v, input logic o_r, output logic [14:0] o_x, o_y, output logic [63:0] o_px, output logic [31:0] o_smp, output logic [16:0] o_cov,
  output logic done, err, busy, output logic [31:0] n_edges);
  draw_t cfg;
  always_comb begin
    cfg = '0; cfg.w = w; cfg.h = h; cfg.ns = ns; cfg.smp_n = smp_n; cfg.pat = pat; cfg.smp_r = smp_r; cfg.sink = sink; cfg.even_odd = even_odd;
    cfg.sc_en = sc_en; cfg.sc_n = sc_n; cfg.ebuf_addr = 32'h0010_0000;
  end
  logic jv, jr, jt, jf, tb, rb, bb; edge_t je; logic [XW-1:0] jy, jx, xs, xe, ys, ye; logic [2:0] jg; logic [63:0] ws;
  chunk_t c;
  logic [7:0] sh;
  vg_tiler #(EAW, LANES) u_t (.clk, .rst_n, .start, .cfg, .i_v, .i_r, .i_x0, .i_y0, .i_x1, .i_y1, .i_line, .i_end, .i_last,
    .wq_v, .wq_r, .wq_a, .wq_d, .wq_s(ws), .w_idle, .rq_v, .rq_r, .rq_a, .rs_v, .rs_r, .rs_d,
    .j_v(jv), .j_r(jr), .j_tile(jt), .j_e(je), .j_y(jy), .j_g(jg), .j_x(jx), .j_first(jf), .xs, .xe, .ys, .ye, .bb_v(bb), .sh, .ras_busy(rb), .done, .err, .n_edges, .busy(tb));
  vg_raster #(LANES) u_r (.clk, .rst_n, .cfg, .rect, .j_v(jv), .j_r(jr), .j_tile(jt), .j_e(je), .j_y(jy), .j_g(jg), .j_x(jx), .j_first(jf),
    .xs, .xe, .o_v, .o_r, .o_c(c), .busy(rb));
  assign {o_x, o_y, o_px, o_smp, o_cov} = c;
  assign busy = tb || rb;
`ifdef DBG
  int cy = 0, sh = 0;
  always @(posedge clk) begin
    cy <= cy + 1; if (start) sh <= sh + 1;
    if (sh == `DBG + 1) begin
      if (jv && jr) $display("%0d job tile %b x %0d y %0d g %0d e %0d,%0d-%0d,%0d", cy, jt, jx, jy, jg, je.x0 >>> 13, je.y0 >>> 13, je.x1 >>> 13, je.y1 >>> 13);
      if (u_t.push_t || u_t.push_b) $display("%0d st %0d b %0d push t %b b %b id %0d t %0d t1 %0d", cy, u_t.st, u_t.b, u_t.push_t, u_t.push_b, u_t.pid, u_t.pt, u_t.l_wd.t1);
      if (u_t.dr_v || u_t.set_dir) $display("%0d q in dr %b dir %b cid %0d dto %0d", cy, u_t.dr_v, u_t.set_dir, u_t.c_id, u_t.dto.id);
    end
  end
`endif
endmodule
