//==================================================================================================
// File    : vg_ram_bb.sv
// Project : Tessara-VG
// Purpose : Ports of the cells that synthesis takes from a library: SRAM macros of macros.txt,
//           clock gate and latch of the Nangate library
//==================================================================================================

module vg_ram_64x128 (
  input  logic         clk0, csb0,
  input  logic [5:0]   addr0,
  input  logic [127:0] din0,
  input  logic         clk1, csb1,
  input  logic [5:0]   addr1,
  output logic [127:0] dout1
);
endmodule

module vg_ram_256x32 (
  input  logic        clk0, csb0,
  input  logic [7:0]  addr0,
  input  logic [31:0] din0,
  input  logic        clk1, csb1,
  input  logic [7:0]  addr1,
  output logic [31:0] dout1
);
endmodule

module vg_ram_512x16 (
  input  logic        clk0, csb0,
  input  logic [8:0]  addr0,
  input  logic [15:0] din0,
  input  logic        clk1, csb1,
  input  logic [8:0]  addr1,
  output logic [15:0] dout1
);
endmodule

module vg_ram_512x32 (
  input  logic        clk0, csb0,
  input  logic [8:0]  addr0,
  input  logic [31:0] din0,
  input  logic        clk1, csb1,
  input  logic [8:0]  addr1,
  output logic [31:0] dout1
);
endmodule

module vg_ram_1024x32 (
  input  logic        clk0, csb0,
  input  logic [9:0]  addr0,
  input  logic [31:0] din0,
  input  logic        clk1, csb1,
  input  logic [9:0]  addr1,
  output logic [31:0] dout1
);
endmodule

module CLKGATE_X1 (
  input  logic CK, E,
  output logic GCK
);
endmodule

module DLH_X1 (
  input  logic G, D,
  output logic Q
);
endmodule
