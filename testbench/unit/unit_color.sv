// Colour blocks side by side, driven by unit_color.cpp.
module unit_color import vg_pkg::*; (
  input logic clk, rst_n, ce,
  input logic [2:0] from, to,
  input logic [20:0] r, g, b, a,
  input logic [31:0] pixbits, pixshift, raw,
  input logic [23:0] sc0, sc1, sc2, sc3, input logic [21:0] bi0, bi1, bi2, bi3,
  output logic [20:0] cr, cg, cb, ca, xr, xg, xb, xa, ur, ug, ub, ua, output logic [31:0] pk,
  output int lat_conv, lat_x,
  // dividers and roots
  input logic dv, input logic [79:0] dn, input logic [40:0] dd, input logic [101:0] sa, input logic oready,
  output logic dr, dvo, output logic [51:0] dq, output logic dovf, dinex, output logic sr, svo, output logic [51:0] sq);
  col_t d, c, x, u;
  fmt_t f;
  assign d = {r, g, b, a};
  assign f = fmt_decode(pixbits, pixshift);
  assign lat_conv = conv_lat(1, 1, 1);
  assign lat_x = XFORM_LAT;
  vg_convert u_c (.clk, .rst_n, .ce, .from, .to, .d, .q(c));
  vg_color_xform u_x (.clk, .ce, .en(1'b1), .scale({sc3, sc2, sc1, sc0}), .bias({bi3, bi2, bi1, bi0}), .d, .q(x));
  assign {cr, cg, cb, ca} = c;
  assign {xr, xg, xb, xa} = x;
  assign u = unpack(raw, f);
  assign {ur, ug, ub, ua} = u;
  assign pk = pack(d, f);
  logic t0, t1, b0, b1;
  assign sq[51] = 1'b0;
  vg_div_bank #(.NW(80), .DW(41), .QW(52), .U(5), .BPS(1)) u_d (.clk, .rst_n, .vi(dv && sr), .ri(dr), .num(dn), .den(dd), .ti(1'b0),
    .vo(dvo), .ro(oready && svo), .q(dq), .ovf(dovf), .inex(dinex), .to(t0), .busy(b0));
  vg_sqrt_bank #(.NW(102), .U(5)) u_s (.clk, .rst_n, .vi(dv && dr), .ri(sr), .a(sa), .ti(1'b0),
    .vo(svo), .ro(oready && dvo), .r(sq[50:0]), .to(t1), .busy(b1));
endmodule
