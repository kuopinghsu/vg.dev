// Technology map: memories with one write port become latches with a clock gate per word.
//
//   word:   E = write enable and address     CK = clk     ->  GCK opens the latches of the word
//   data:   one register for all words, loaded with the same clock edge
//
//   clk     __/~~~\___/~~~\___    edge 0 takes address, enable and data; the latches of the word are
//             0       1           transparent while clk is high, so the new word can be read right
//                                 after edge 0, as from a flip-flop, and is kept from the falling edge
//
// A bit takes 2.7 um2 instead of 6.4 (flip-flop and enable).  synth.py selects the
// memories; run bmuxmap afterwards.
(* techmap_celltype = "$mem_v2" *)
module _mem_latch (RD_CLK, RD_EN, RD_ARST, RD_SRST, RD_ADDR, RD_DATA, WR_CLK, WR_EN, WR_ADDR, WR_DATA);
  parameter MEMID = "";
  parameter signed SIZE = 4;
  parameter signed OFFSET = 0;
  parameter signed ABITS = 2;
  parameter signed WIDTH = 8;
  parameter signed INIT = 1'bx;
  parameter signed RD_PORTS = 1;
  parameter RD_CLK_ENABLE = 1'b0;
  parameter RD_CLK_POLARITY = 1'b0;
  parameter RD_TRANSPARENCY_MASK = 1'b0;
  parameter RD_COLLISION_X_MASK = 1'b0;
  parameter RD_WIDE_CONTINUATION = 1'b0;
  parameter RD_CE_OVER_SRST = 1'b0;
  parameter RD_ARST_VALUE = 1'b0;
  parameter RD_SRST_VALUE = 1'b0;
  parameter RD_INIT_VALUE = 1'b0;
  parameter signed WR_PORTS = 1;
  parameter WR_CLK_ENABLE = 1'b1;
  parameter WR_CLK_POLARITY = 1'b1;
  parameter WR_PRIORITY_MASK = 1'b0;
  parameter WR_WIDE_CONTINUATION = 1'b0;

  input  [RD_PORTS-1:0]       RD_CLK, RD_EN, RD_ARST, RD_SRST;
  input  [RD_PORTS*ABITS-1:0] RD_ADDR;
  output [RD_PORTS*WIDTH-1:0] RD_DATA;
  input  [WR_PORTS-1:0]       WR_CLK;
  input  [WR_PORTS*WIDTH-1:0] WR_EN, WR_DATA;
  input  [WR_PORTS*ABITS-1:0] WR_ADDR;

  // one enable for all bits of a word?
  parameter _TECHMAP_BITS_CONNMAP_ = 0;
  parameter [WR_PORTS*WIDTH*_TECHMAP_BITS_CONNMAP_-1:0] _TECHMAP_CONNMAP_WR_EN_ = 0;
  localparam same = _TECHMAP_CONNMAP_WR_EN_ ===
      {WR_PORTS*WIDTH{_TECHMAP_CONNMAP_WR_EN_[_TECHMAP_BITS_CONNMAP_-1:0]}};

  wire _TECHMAP_FAIL_ = WR_PORTS != 1 || SIZE < 4 || WIDTH < 8 || OFFSET != 0 || RD_PORTS > 3 ||
      |RD_CLK_ENABLE || WR_CLK_ENABLE !== 1'b1 || WR_CLK_POLARITY !== 1'b1 || INIT !== {SIZE*WIDTH{1'bx}} || !same;

  // data of the word being written
  wire [WIDTH-1:0] d;
  \$dffe #(.WIDTH(WIDTH), .CLK_POLARITY(1'b1), .EN_POLARITY(1'b1)) u_d (
    .CLK(WR_CLK[0]), .EN(WR_EN[0]), .D(WR_DATA), .Q(d));

  // buffers: one for 32 words, and in large memories one for eight of these
  localparam NL = (SIZE + 31) / 32, NM = (NL + 7) / 8;
  wire [NL*WIDTH-1:0] dl;
  wire [NM*WIDTH-1:0] dm;
  genvar b, i;
  generate
    for (b = 0; b < WIDTH; b = b + 1) begin : g_b
      for (i = 0; i < NM; i = i + 1) begin : g_m
        if (NM > 1) BUF_X8 u_m (.A(d[b]), .Z(dm[i*WIDTH + b]));
        else assign dm[i*WIDTH + b] = d[b];
      end
      for (i = 0; i < NL; i = i + 1) begin : g_l
        if (NL > 1) BUF_X4 u_l (.A(dm[(i/8)*WIDTH + b]), .Z(dl[i*WIDTH + b]));
        else assign dl[i*WIDTH + b] = dm[b];
      end
    end
  endgenerate

  // one-hot: the word that is written
  localparam N = 1 << ABITS;
  wire [N-1:0] we = {{N-1{1'b0}}, WR_EN[0]} << WR_ADDR;
  wire [N*WIDTH-1:0] q;

  genvar w, p;
  generate
    for (w = 0; w < N; w = w + 1) begin : g_w
      if (w < SIZE) begin : g_l
        wire g;
        CLKGATE_X1 u_g (.CK(WR_CLK[0]), .E(we[w]), .GCK(g));
        \$dlatch #(.WIDTH(WIDTH), .EN_POLARITY(1'b1)) u_l (.EN(g), .D(dl[(w/32)*WIDTH +: WIDTH]), .Q(q[w*WIDTH +: WIDTH]));
      end else begin : g_x
        assign q[w*WIDTH +: WIDTH] = {WIDTH{1'bx}};
      end
    end
    for (p = 0; p < RD_PORTS; p = p + 1) begin : g_r
      \$bmux #(.WIDTH(WIDTH), .S_WIDTH(ABITS)) u_r (
        .A(q), .S(RD_ADDR[p*ABITS +: ABITS]), .Y(RD_DATA[p*WIDTH +: WIDTH]));
    end
  endgenerate
endmodule
