//==================================================================================================
// File    : unit_mul.sv
// Project : Tessara-VG
// Purpose : Test wrapper: vg_mul in all operand sizes the core uses, next to a * b
//==================================================================================================
module unit_mul (
  input  logic         clk,
  input  logic         ce,
  input  logic [127:0] a,
  input  logic [127:0] b,
  output logic [31:0]  bad  // one bit per size: the product differs
);
  localparam int N              = 12;
  localparam int SA [N] = '{21, 33, 34, 50, 51, 54, 57, 62, 66, 68, 72, 84};
  localparam int SB [N] = '{21, 33, 34, 50, 25, 27, 17, 41, 33, 34, 18, 33};
  assign bad[31:N] = '0;
  for (genvar i = 0; i < N; i++) begin : g_s
    localparam int AW = SA[i], BW = SB[i];
    logic signed [AW+BW-1:0] p, r1, r2;
    vg_mul #(.AW(AW), .BW(BW)) u (.clk, .ce, .a(a[AW-1:0]), .b(b[BW-1:0]), .p);
    always_ff @(posedge clk)
      if (ce) begin
        r1 <= (AW+BW)'($signed(a[AW-1:0])) * (AW+BW)'($signed(b[BW-1:0]));
        r2 <= r1;
      end
    assign bad[i] = p != r2;
  end
endmodule
