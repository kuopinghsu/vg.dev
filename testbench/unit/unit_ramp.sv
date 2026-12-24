// Colour ramp with its SRAMs.
module unit_ramp import vg_pkg::*; (
  input  logic clk, rst_n,
  input  logic rw_we, input logic [8:0] rw_n, input logic [2:0] rw_k, input logic [32:0] rw_d,
  input  logic set_go, output logic set_busy, input logic [8:0] n_stops, input logic pre, input logic [1:0] spread,
  input  logic vi, output logic ri, input logic signed [GF+31:0] g, input logic signed [GF+33:0] rho,
  output logic vo, input logic ro, output col_t q, output logic busy);
  logic stp_we, stp_re, rmp_we, rmp_re;
  logic [11:0] stp_wa, stp_ra;
  logic [32:0] stp_wd, stp_rd;
  logic [8:0] rmp_wa;
  logic [1:0][8:0] rmp_ra;
  logic [RAMP_W-1:0] rmp_wd;
  logic [1:0][RAMP_W-1:0] rmp_rd;
  vg_ramp u_r (.*);
  vg_sram #(.W(33), .D(8 * MAX_STOPS)) u_s (.clk, .we(stp_we), .wa(stp_wa), .wm('1), .wd(stp_wd), .re(stp_re), .ra(stp_ra), .rd(stp_rd));
  for (genvar k = 0; k < 2; k++)
    vg_sram #(.W(RAMP_W), .D(MAX_STOPS)) u_t (.clk, .we(rmp_we), .wa(rmp_wa), .wm('1), .wd(rmp_wd), .re(rmp_re), .ra(rmp_ra[k]), .rd(rmp_rd[k]));
endmodule
