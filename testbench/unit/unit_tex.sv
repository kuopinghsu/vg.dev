// Texture unit with a small configuration bus.
module unit_tex import vg_pkg::*; (
  input logic clk, rst_n, go, input logic [1:0] en, input logic cache_en,
  input logic we, input logic un_w, input logic [3:0] kind, idx, input logic [63:0] wd,
  input logic vi, output logic ri, input logic un, input logic [14:0] x, y,
  output logic rq_v, input logic rq_r, output logic [25:0] rq_a, input logic rs_v, output logic rs_r, input logic [511:0] rs_d,
  output logic vo, input logic ro, output logic uno, output logic [20:0] r, g, b, a, output logic busy, output logic [3:0] n_hit, n_miss);
  tex_t [1:0] cfg; level_t [1:0][MAX_MIP-1:0] lvl; logic signed [1:0][8:0][MF+28:0] m; col_t [1:0] fillc;
  col_t q;
  assign {r, g, b, a} = q;
  always_ff @(posedge clk) if (we)
    case (kind)
      0: cfg[un_w].fmt <= fmt_decode(wd[31:0], wd[63:32]);
      1: begin cfg[un_w].orgx <= wd[31:0]; {cfg[un_w].proj, cfg[un_w].levels, cfg[un_w].quality, cfg[un_w].tiling} <= wd[40:32]; end
      2: m[un_w][idx] <= wd[MF+28:0];
      3: {lvl[un_w][idx].stride, lvl[un_w][idx].addr} <= wd;
      4: begin lvl[un_w][idx].w <= wd[14:0]; lvl[un_w][idx].h <= wd[46:32]; end
      5: if (idx[0]) {fillc[un_w].b, fillc[un_w].a} <= wd[41:0]; else {fillc[un_w].r, fillc[un_w].g} <= wd[41:0];
      default: ;
    endcase
  vg_tex u_t (.*);
`ifdef DBG
  int hc = 0;
  always @(posedge clk) begin
    hc <= vo && ro || go ? 0 : hc + 1;
    if (hc == 20000) $display("bsy %b w_act %b nc %0d nr %0d g_v %b t_v %b i_v %b b_v %b d_v %b a_v %b ewp %0d erp %0d e_ri %b e_vo %b st0 %0d st1 %0d", u_t.bsy, u_t.w_act, u_t.w_nc, u_t.w_nr,
      u_t.g_v, u_t.t_v, u_t.i_v, u_t.b_v, u_t.d_v, u_t.a_v, u_t.ewp, u_t.erp, u_t.e_ri, u_t.e_vo, u_t.g_e[0].u_e.st, u_t.g_e[1].u_e.st);
  end
`endif
endmodule
