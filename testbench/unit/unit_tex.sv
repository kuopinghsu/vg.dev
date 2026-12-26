// Texture unit with its cache SRAMs and a small configuration bus.
module unit_tex import vg_pkg::*; #(parameter int CSW = 4, CWAYS = 4, CLINE = 64) (
  input logic clk, rst_n, go, input logic [1:0] en, input logic cache_en,
  input logic we, input logic un_w, input logic [3:0] kind, idx, input logic [63:0] wd,
  input logic vi, output logic ri, input logic un, input logic [14:0] x, y,
  output logic rq_v, input logic rq_r, output logic [31:0] rq_b, output logic [7:0] line, input logic rs_v, output logic rs_r, input logic [1023:0] rs_w,
  output logic vo, input logic ro, output logic uno, output logic [20:0] r, g, b, a, output logic busy, output logic [3:0] n_hit, n_miss);
  tex_t [1:0] cfg; level_t [1:0][MAX_MIP-1:0] lvl; logic signed [1:0][8:0][MF+28:0] m; col_t [1:0] fillc;
  col_t q;
  assign {r, g, b, a} = q;
  always_ff @(posedge clk) if (we)
    case (kind)
      0: cfg[un_w].fmt <= fmt_decode(wd[31:0], wd[63:32]);
      1: begin cfg[un_w].orgx <= wd[31:0]; {cfg[un_w].orgy, cfg[un_w].tl, cfg[un_w].proj, cfg[un_w].levels, cfg[un_w].quality, cfg[un_w].tiling} <= wd[44:32]; end
      2: m[un_w][idx] <= wd[MF+28:0];
      3: {lvl[un_w][idx].stride, lvl[un_w][idx].addr} <= wd;
      4: begin lvl[un_w][idx].w <= wd[14:0]; lvl[un_w][idx].h <= wd[46:32]; end
      5: if (idx[0]) {fillc[un_w].b, fillc[un_w].a} <= wd[41:0]; else {fillc[un_w].r, fillc[un_w].g} <= wd[41:0];
      default: ;
    endcase
  localparam int CAW = 32 - $clog2(CLINE), CRAW = CSW + $clog2(CWAYS), CDW = CLINE * 8;
  logic [CAW-1:0] rq_a;
  wire [CDW-1:0] rs_d = CDW'(rs_w);
  assign rq_b = 32'(rq_a) * CLINE;                           // byte address
  assign line = 8'(CLINE);
  logic [3:0][CWAYS-1:0] ct_we; logic [3:0][CSW-1:0] ct_wa, ct_ra; logic [3:0][CAW-1:0] ct_wd; logic [3:0] ct_re, cd_we, cd_re; logic [3:0][CWAYS-1:0][CAW-1:0] ct_rd;
  logic [3:0][CRAW-1:0] cd_wa, cd_ra; logic [CDW-1:0] cd_wd; logic [3:0][CDW-1:0] cd_rd;
  for (genvar i = 0; i < 4; i++) begin : g_c
    logic [CWAYS-1:0][CAW-1:0] wm;
    always_comb for (int w = 0; w < CWAYS; w++) wm[w] = {CAW{ct_we[i][w]}};
    vg_sram #(.W(CWAYS * CAW), .D(1 << CSW), .MASK(1'b1)) u_ct (.clk, .we(|ct_we[i]), .wa(ct_wa[i]), .wm, .wd({CWAYS{ct_wd[i]}}), .re(ct_re[i]), .ra(ct_ra[i]), .rd(ct_rd[i]));
    vg_sram #(.W(CDW), .D(1 << CRAW)) u_cd (.clk, .we(cd_we[i]), .wa(cd_wa[i]), .wm('1), .wd(cd_wd), .re(cd_re[i]), .ra(cd_ra[i]), .rd(cd_rd[i]));
  end
  logic [7:0] bsy;
  assign busy = |bsy;
  vg_tex #(.CSW(CSW), .CWAYS(CWAYS), .CLINE(CLINE)) u_t (.busy(bsy), .*);
`ifdef DBG
  int hc = 0;
  always @(posedge clk) begin
    hc <= vo && ro || go ? 0 : hc + 1;
    if (hc == 20000) $display("bsy %b w_act %b nc %0d nr %0d g_v %b t_v %b i_v %b b_v %b d_v %b a_v %b ewp %0d erp %0d e_ri %b e_vo %b st0 %0d st1 %0d", u_t.bsy, u_t.w_act, u_t.w_nc, u_t.w_nr,
      u_t.g_v, u_t.t_v, u_t.i_v, u_t.b_v, u_t.d_v, u_t.a_v, u_t.ewp, u_t.erp, u_t.e_ri, u_t.e_vo, u_t.g_e[0].u_e.st, u_t.g_e[1].u_e.st);
  end
`endif
endmodule
