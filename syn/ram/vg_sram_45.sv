//==================================================================================================
// File    : vg_sram_45.sv
// Project : Tessara-VG
// Module  : vg_sram (for synthesis; replaces rtl/vg_sram.sv), vg_ram_bank
// Purpose : SRAMs of vg_top built from the OpenRAM macros of macros.txt
//
//   memories with a write mask or up to 32 words    latches: OpenRAM has no mask per bit
//   others                                          banks of macros, all of the same width;
//                                                   words and bits left over are latches
//
// An OpenRAM macro takes the read address with the rising edge of its clock, drives the data
// after the falling one, and drops it with the next rising edge: the sense amplifiers work only
// while the clock is low.  (The Liberty file does not say so.)  A latch keeps the data.
//
//   ADDR_LATE = 0, macro on the inverted clock     ADDR_LATE = 1, macro on the core clock
//     clk     __/~~~\___/~~~\___                    clk     __/~~~\___/~~~\___/~~~
//     address   <0----->                            address   <0----->
//     macro         takes it                        macro              takes it
//     data              <0-->                       data                   <0-->
//     latch             open  closed                latch                  open closed
//
//   0: the address has half a clock, the data arrive at the beginning of the next one
//   1: the address has a whole clock, the data arrive after half of the next one
// With 0 and several banks every macro has its own latch, and the bank is chosen behind them: the
// data must reach the latch in half a clock, and the way from the farthest bank takes most of it.
// Writes happen while clk is low, reads while it is high (0) or before the next write (1), so a
// word can be read one clock after it was written.
//==================================================================================================

module vg_sram #(
  parameter  int W    = 8,         // bits per word
  parameter  int D    = 16,        // words
  parameter  bit MASK = 1'b0,      // 1: write enable per bit (wm)
  parameter  bit ADDR_LATE = 1'b0,  // see above
  localparam int AW   = $clog2(D)  // bits of an address
) (
  input  logic          clk,  // both ports
  input  logic          we,   // write enable
  input  logic [AW-1:0] wa,   // write address
  input  logic [W-1:0]  wm,   // bits to write
  input  logic [W-1:0]  wd,   // write data
  input  logic          re,   // read enable
  input  logic [AW-1:0] ra,   // read address
  output logic [W-1:0]  rd    // read data, registered
);
  if (MASK || D <= 32) begin : g_ff
    // ---- latches, see mem_latch.v; bits that are not written get their old value ----
    logic [W-1:0] mem [D];

    always_ff @(posedge clk) begin
      if (we) mem[wa] <= MASK ? (mem[wa] & ~wm) | (wd & wm) : wd;
      if (re) rd <= mem[ra];
    end
  end else begin : g_ram
    // ---- macros ----
    localparam int KD   = D >= 1024 ? 1024 : D >= 512 ? 512 : D >= 256 ? 256 : 64;  // words
    localparam int KW   = KD == 64 ? 128 : KD == 512 && W <= 16 ? 16 : 32;          // bits
    localparam int KA   = $clog2(KD);
    localparam int NB   = D / KD;                           // banks
    localparam int XD   = D - NB * KD;                      // words left over
    localparam int XB   = W % KW <= 2 ? W % KW : 0;         // bits left over
    localparam int NC   = (W - XB + KW - 1) / KW;           // macros side by side
    localparam int SW   = NB + (XD > 0 ? 1 : 0);            // sources of the read data
    localparam int XA   = XD > 1 ? $clog2(XD) : 1;
    logic [SW-1:0]        sel, sel_q;  // source of the word; one-hot
    logic [SW-1:0][W-1:0] q;
    logic [W-1:0]         now;
    localparam int NO = (W + 31) / 32;
    localparam bit LB = !ADDR_LATE && SW > 1;  // a latch at every bank
    wire unused = &{1'b0, wm};

    for (genvar b = 0; b < NB; b++) begin : g_b
      wire wb = we && (wa >> KA) == AW'(b);
      assign sel[b] = (ra >> KA) == AW'(b);
      for (genvar c = 0; c < NC; c++) begin : g_c
        localparam int LO = c * KW, N = W - XB - LO < KW ? W - XB - LO : KW;  // bits used
        logic [KW-1:0] kq;
        vg_ram_bank #(.W(KW), .D(KD), .INV(!ADDR_LATE)) u_k (
          .clk,
          .we (wb),
          .wa (wa[KA-1:0]),
          .wd (KW'(wd[LO +: N])),
          .re (re && (ADDR_LATE || sel[b])),  // a late address: read all banks, choose behind them
          .ra (ra[KA-1:0]),
          .rd (kq)
        );
        if (LB) begin : g_lb
          localparam int NG = (N + 31) / 32;
          logic [NG-1:0] open;  // the latch passes the data; one signal for 32 bits
          logic [N-1:0]  l;
          for (genvar o = 0; o < NG; o++) begin : g_o
            CLKGATE_X1 u_g (.CK(clk), .E(re && sel[b]), .GCK(open[o]));
          end
          for (genvar i = 0; i < N; i++) begin : g_l
            DLH_X1 u_l (.G(open[i / 32]), .D(kq[i]), .Q(l[i]));
          end
          assign q[b][LO +: N] = l;
        end else begin : g_nlb
          assign q[b][LO +: N] = kq[N-1:0];
        end
      end
      if (XB > 0) begin : g_x
        // left-over bits of this bank
        logic [XB-1:0]         mem [KD];
        logic [XB-1:0]         r;
        always_ff @(posedge clk) begin
          if (wb) mem[wa[KA-1:0]] <= wd[W-1 -: XB];
          if (re && sel[b]) r <= mem[ra[KA-1:0]];
        end
        assign q[b][W-1 -: XB] = r;
      end
    end
    if (XD > 0) begin : g_w
      // left-over words
      logic [W-1:0] mem [XD];
      logic [W-1:0] r;
      assign sel[NB] = (ra >> KA) == AW'(NB);
      always_ff @(posedge clk) begin
        if (we && (wa >> KA) == AW'(NB)) mem[wa[XA-1:0]] <= wd;
        if (re && sel[NB]) r <= mem[ra[XA-1:0]];
      end
      assign q[NB] = r;
    end

    always_ff @(posedge clk) if (re) sel_q <= sel;

    always_comb begin
      now = '0;
      for (int b = 0; b < SW; b++) now |= q[b] & {W{sel_q[b]}};
    end

    if (LB) begin : g_nq
      assign rd = now;
    end else begin : g_lq
      logic [NO-1:0] open;  // the latch passes the data; one signal for 32 bits
      if (ADDR_LATE) begin : g_late  // second half of the clock behind re
        logic re_q;
        always_ff @(posedge clk) re_q <= re;
        assign open = {NO{!clk && re_q}};
      end else begin : g_early  // first half
        for (genvar o = 0; o < NO; o++) begin : g_o
          CLKGATE_X1 u_g (.CK(clk), .E(re), .GCK(open[o]));
        end
      end
      for (genvar i = 0; i < W; i++) begin : g_q
        // A cell, not always_latch: synthesis would use "now && open" as data, a race when it closes.
        DLH_X1 u_l (.G(open[i / 32]), .D(now[i]), .Q(rd[i]));
      end
    end
  end
endmodule

// One macro with positive enables.
module vg_ram_bank #(
  parameter  int W  = 32,
  parameter  int D  = 512,
  parameter  bit INV = 1'b1,  // read port on the inverted clock
  localparam int AW = $clog2(D)
) (
  input  logic          clk,
  input  logic          we,
  input  logic [AW-1:0] wa,
  input  logic [W-1:0]  wd,
  input  logic          re,
  input  logic [AW-1:0] ra,
  output logic [W-1:0]  rd
);
  wire nclk = INV ? !clk : clk;
  if (D == 64) begin : g_64
    vg_ram_64x128 u (.clk0(clk), .csb0(!we), .addr0(wa), .din0(wd), .clk1(nclk), .csb1(!re), .addr1(ra), .dout1(rd));
  end else if (D == 256) begin : g_256
    vg_ram_256x32 u (.clk0(clk), .csb0(!we), .addr0(wa), .din0(wd), .clk1(nclk), .csb1(!re), .addr1(ra), .dout1(rd));
  end else if (D == 512 && W == 16) begin : g_512x16
    vg_ram_512x16 u (.clk0(clk), .csb0(!we), .addr0(wa), .din0(wd), .clk1(nclk), .csb1(!re), .addr1(ra), .dout1(rd));
  end else if (D == 512) begin : g_512
    vg_ram_512x32 u (.clk0(clk), .csb0(!we), .addr0(wa), .din0(wd), .clk1(nclk), .csb1(!re), .addr1(ra), .dout1(rd));
  end else begin : g_1024
    vg_ram_1024x32 u (.clk0(clk), .csb0(!we), .addr0(wa), .din0(wd), .clk1(nclk), .csb1(!re), .addr1(ra), .dout1(rd));
  end
endmodule
