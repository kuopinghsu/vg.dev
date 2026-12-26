//==================================================================================================
// File    : vg_top.sv
// Project : Tessara-VG
// Module  : vg_top
// Purpose : OpenVG accelerator with its SRAMs and reset synchroniser
// Contains: vg_core, vg_rst_sync, one vg_sram for every memory
//
// This is the block to integrate: AXI4-Lite registers, AXI4 master, one interrupt.  For silicon
// replace vg_sram by the macros of the process; for macros outside of the block use vg_core
// directly.
//
// One clock domain.  All inputs but rst_n are synchronous to clk.  rst_n may change at any time;
// vg_rst_sync releases the core RST_STAGES clocks later.
//==================================================================================================

module vg_top
  import vg_pkg::*;
#(
  parameter int EAW = 12,  // edge store: 2^EAW edges
  parameter int LANES = 16,  // samples tested per clock: 8, 16, 32
  parameter int TILERS = 2,  // 2: the front end works one operation ahead; 1: it doesn't
  // texture cache, 4 banks
  parameter int TC_SIZE = 16384,  // bytes, a power of 2
  parameter int TC_WAYS = 4,  // ways: 1, 2, 4, 8, 16
  parameter int TC_LINE = 64,  // bytes per line: 16, 32, 64, 128
  // mask cache, 1 bank
  parameter int MC_SIZE = 1024,  // bytes, a power of 2
  parameter int MC_WAYS = 2,  // ways
  parameter int MC_LINE = 64,  // bytes per line
  // FIFOs of the memory interface, powers of 2
  parameter int TC_RD = 2048 / TC_LINE,  // texture lines in flight, 4 to 128
  parameter int DST_RD = 16,  // destination lines in flight, 2 to 128
  parameter int RQD = 4,  // read requests
  parameter int WQD = 16,  // lines to write, 2 to 128
  // reset
  parameter int RST_STAGES = 2,  // flip-flops of the reset synchroniser, at least 2
  // derived: SRAM sizes
  localparam int TC_SW = $clog2(TC_SIZE / (4 * TC_WAYS * TC_LINE)),  // log2 of the sets per bank
  localparam int TC_AW = 32 - $clog2(TC_LINE),  // bits of a line address (tag)
  localparam int TC_RAW = TC_SW + $clog2(TC_WAYS),  // address bits of a line SRAM
  localparam int TC_DW = 8 * TC_LINE,  // bits per line
  localparam int MC_SW = $clog2(MC_SIZE / (MC_WAYS * MC_LINE)),  // the same for the mask cache
  localparam int MC_AW = 32 - $clog2(MC_LINE),
  localparam int MC_RAW = MC_SW + $clog2(MC_WAYS),
  localparam int MC_DW = 8 * MC_LINE,
  // link: valid, edge number, last tile column
  localparam int LKW = EAW + 1 + $clog2(MAX_DIM / TILE_W)
) (
  // clock and reset
  input  logic         clk,        // all flip-flops use the rising edge
  input  logic         rst_n,      // active low, asynchronous; may be released at any time
  // AXI4-Lite slave: write address and data are taken in the same clock
  input  logic         s_awvalid,
  output logic         s_awready,
  input  logic [ 14:0] s_awaddr,   // byte address, whole words only
  input  logic         s_wvalid,
  output logic         s_wready,
  input  logic [ 31:0] s_wdata,
  input  logic [  3:0] s_wstrb,    // not used: every write is a whole word
  output logic         s_bvalid,
  input  logic         s_bready,
  output logic [  1:0] s_bresp,    // always OKAY
  // AXI4-Lite slave: one read at a time
  input  logic         s_arvalid,
  output logic         s_arready,
  input  logic [ 14:0] s_araddr,   // byte address
  output logic         s_rvalid,
  input  logic         s_rready,
  output logic [ 31:0] s_rdata,
  output logic [  1:0] s_rresp,    // always OKAY
  // interrupt, level, high while an enabled bit of IRQ_STATUS is set
  output logic         irq,
  // AXI4 master, 128 bits, INCR bursts of 1 to 8 beats: read address
  output logic         m_arvalid,
  input  logic         m_arready,
  output logic [ 31:0] m_araddr,
  output logic [  3:0] m_arid,     // client number, 0 to 5
  output logic [  7:0] m_arlen,    // beats - 1
  output logic [  2:0] m_arsize,   // always 16 bytes per beat
  output logic [  1:0] m_arburst,  // always INCR
  // AXI4 master: read data; data of different IDs may be interleaved
  input  logic         m_rvalid,
  output logic         m_rready,   // always 1
  input  logic [127:0] m_rdata,
  input  logic [  3:0] m_rid,
  input  logic         m_rlast,
  input  logic [  1:0] m_rresp,    // not used
  // AXI4 master: write address, bursts of 1 to 4 beats
  output logic         m_awvalid,
  input  logic         m_awready,
  output logic [ 31:0] m_awaddr,
  output logic [  3:0] m_awid,     // client number, 0 to 2
  output logic [  7:0] m_awlen,    // beats - 1
  output logic [  2:0] m_awsize,   // always 16 bytes per beat
  output logic [  1:0] m_awburst,  // always INCR
  // AXI4 master: write data
  output logic         m_wvalid,
  input  logic         m_wready,
  output logic [127:0] m_wdata,
  output logic [ 15:0] m_wstrb,
  output logic         m_wlast,
  // AXI4 master: write response
  input  logic         m_bvalid,
  output logic         m_bready,   // always 1
  input  logic [  3:0] m_bid,
  input  logic [  1:0] m_bresp     // not used
);

  // ---- SRAM signals: we wa wd write, re ra rd read ----------------------------------------------
  // texture cache tags
  logic [        3:0][TC_WAYS-1:0]            tct_we;
  logic [        3:0][  TC_SW-1:0]            tct_wa;
  logic [        3:0][  TC_AW-1:0]            tct_wd;
  logic [        3:0]                         tct_re;
  logic [        3:0][  TC_SW-1:0]            tct_ra;
  logic [        3:0][TC_WAYS-1:0][TC_AW-1:0] tct_rd;
  // texture cache lines
  logic [        3:0]                         tcd_we;
  logic [        3:0][ TC_RAW-1:0]            tcd_wa;
  logic [  TC_DW-1:0]                         tcd_wd;
  logic [        3:0]                         tcd_re;
  logic [        3:0][ TC_RAW-1:0]            tcd_ra;
  logic [        3:0][  TC_DW-1:0]            tcd_rd;
  // mask cache tags
  logic [MC_WAYS-1:0]                         mct_we;
  logic [  MC_SW-1:0]                         mct_wa;
  logic [  MC_AW-1:0]                         mct_wd;
  logic                                       mct_re;
  logic [  MC_SW-1:0]                         mct_ra;
  logic [MC_WAYS-1:0][  MC_AW-1:0]            mct_rd;
  // mask cache lines
  logic                                       mcd_we;
  logic [ MC_RAW-1:0]                         mcd_wa;
  logic [  MC_DW-1:0]                         mcd_wd;
  logic                                       mcd_re;
  logic [ MC_RAW-1:0]                         mcd_ra;
  logic [  MC_DW-1:0]                         mcd_rd;
  // edges
  logic [ TILERS-1:0]                         edg_we;
  logic [ TILERS-1:0][    EAW-1:0]            edg_wa;
  logic [ TILERS-1:0][ EDGE_W-1:0]            edg_wd;
  logic [ TILERS-1:0]                         edg_re;
  logic [ TILERS-1:0][    EAW-1:0]            edg_ra;
  logic [ TILERS-1:0][ EDGE_W-1:0]            edg_rd;
  // links of the edge lists
  logic [ TILERS-1:0]                         lnk_we;
  logic [ TILERS-1:0][    EAW-1:0]            lnk_wa;
  logic [ TILERS-1:0][    LKW-1:0]            lnk_wd;
  logic [ TILERS-1:0]                         lnk_re;
  logic [ TILERS-1:0][    EAW-1:0]            lnk_ra;
  logic [ TILERS-1:0][    LKW-1:0]            lnk_rd;
  // winding deltas
  logic [        1:0][   NSMP-1:0]            wnd_we;
  logic [        1:0][   NSMP-1:0][      8:0] wnd_wa;
  logic [        1:0][   NSMP-1:0][     15:0] wnd_wd;
  logic [        1:0][   NSMP-1:0]            wnd_re;
  logic [        1:0][   NSMP-1:0][      8:0] wnd_ra;
  logic [        1:0][   NSMP-1:0][     15:0] wnd_rd;
  // gradient stops as written
  logic                                       stp_we;
  logic [       11:0]                         stp_wa;
  logic [       32:0]                         stp_wd;
  logic                                       stp_re;
  logic [       11:0]                         stp_ra;
  logic [       32:0]                         stp_rd;
  // gradient intervals
  logic                                       rmp_we;
  logic [        8:0]                         rmp_wa;
  logic [ RAMP_W-1:0]                         rmp_wd;
  logic                                       rmp_re;
  logic [        1:0][        8:0]            rmp_ra;
  logic [        1:0][ RAMP_W-1:0]            rmp_rd;
  // destination lines, wm: bits to write
  logic [        1:0]                         dst_we;
  logic [        1:0][        3:0]            dst_wa;
  logic [        1:0][     LW-1:0]            dst_wm;
  logic [        1:0][     LW-1:0]            dst_wd;
  logic                                       dst_re;
  logic [        3:0]                         dst_ra;
  logic [        1:0][     LW-1:0]            dst_rd;
  // copy of the registers
  logic                                       reg_we;
  logic [       10:0]                         reg_wa;
  logic [       31:0]                         reg_wd;
  logic                                       reg_re;
  logic [       10:0]                         reg_ra;
  logic [       31:0]                         reg_rd;

  // ---- reset ------------------------------------------------------------------------------------
  logic                                       core_rst_n;

  vg_rst_sync #(
    .STAGES(RST_STAGES)
  ) u_rst (
    .clk,
    .arst_n(rst_n),
    .rst_n (core_rst_n)
  );

  // ---- the core ---------------------------------------------------------------------------------
  vg_core #(
    .EAW    (EAW),
    .LANES  (LANES),
    .TILERS (TILERS),
    .TC_SIZE(TC_SIZE),
    .TC_WAYS(TC_WAYS),
    .TC_LINE(TC_LINE),
    .MC_SIZE(MC_SIZE),
    .MC_WAYS(MC_WAYS),
    .MC_LINE(MC_LINE),
    .TC_RD  (TC_RD),
    .DST_RD (DST_RD),
    .RQD    (RQD),
    .WQD    (WQD)
  ) u_core (
    .clk,
    .rst_n(core_rst_n),
    .s_awvalid,
    .s_awready,
    .s_awaddr,
    .s_wvalid,
    .s_wready,
    .s_wdata,
    .s_wstrb,
    .s_bvalid,
    .s_bready,
    .s_bresp,
    .s_arvalid,
    .s_arready,
    .s_araddr,
    .s_rvalid,
    .s_rready,
    .s_rdata,
    .s_rresp,
    .irq,
    .m_arvalid,
    .m_arready,
    .m_araddr,
    .m_arid,
    .m_arlen,
    .m_arsize,
    .m_arburst,
    .m_rvalid,
    .m_rready,
    .m_rdata,
    .m_rid,
    .m_rlast,
    .m_rresp,
    .m_awvalid,
    .m_awready,
    .m_awaddr,
    .m_awid,
    .m_awlen,
    .m_awsize,
    .m_awburst,
    .m_wvalid,
    .m_wready,
    .m_wdata,
    .m_wstrb,
    .m_wlast,
    .m_bvalid,
    .m_bready,
    .m_bid,
    .m_bresp,
    .tct_we,
    .tct_wa,
    .tct_wd,
    .tct_re,
    .tct_ra,
    .tct_rd,
    .tcd_we,
    .tcd_wa,
    .tcd_wd,
    .tcd_re,
    .tcd_ra,
    .tcd_rd,
    .mct_we,
    .mct_wa,
    .mct_wd,
    .mct_re,
    .mct_ra,
    .mct_rd,
    .mcd_we,
    .mcd_wa,
    .mcd_wd,
    .mcd_re,
    .mcd_ra,
    .mcd_rd,
    .edg_we,
    .edg_wa,
    .edg_wd,
    .edg_re,
    .edg_ra,
    .edg_rd,
    .lnk_we,
    .lnk_wa,
    .lnk_wd,
    .lnk_re,
    .lnk_ra,
    .lnk_rd,
    .wnd_we,
    .wnd_wa,
    .wnd_wd,
    .wnd_re,
    .wnd_ra,
    .wnd_rd,
    .stp_we,
    .stp_wa,
    .stp_wd,
    .stp_re,
    .stp_ra,
    .stp_rd,
    .rmp_we,
    .rmp_wa,
    .rmp_wd,
    .rmp_re,
    .rmp_ra,
    .rmp_rd,
    .dst_we,
    .dst_wa,
    .dst_wm,
    .dst_wd,
    .dst_re,
    .dst_ra,
    .dst_rd,
    .reg_we,
    .reg_wa,
    .reg_wd,
    .reg_re,
    .reg_ra,
    .reg_rd
  );

  // ==== caches ===================================================================================
  for (genvar b = 0; b < 4; b++) begin : g_tc
    logic [TC_WAYS-1:0][TC_AW-1:0] wm;  // one enable per way -> one per bit
    always_comb for (int w = 0; w < TC_WAYS; w++) wm[w] = {TC_AW{tct_we[b][w]}};

    vg_sram #(
      .W   (TC_WAYS * TC_AW),
      .D   (1 << TC_SW),
      .MASK(1'b1)
    ) u_tag (
      .clk,
      .we(|tct_we[b]),
      .wa(tct_wa[b]),
      .wm,
      .wd({TC_WAYS{tct_wd[b]}}),
      .re(tct_re[b]),
      .ra(tct_ra[b]),
      .rd(tct_rd[b])
    );

    vg_sram #(
      .W(TC_DW),
      .D(1 << TC_RAW)
    ) u_line (
      .clk,
      .we(tcd_we[b]),
      .wa(tcd_wa[b]),
      .wm('1),
      .wd(tcd_wd),
      .re(tcd_re[b]),
      .ra(tcd_ra[b]),
      .rd(tcd_rd[b])
    );
  end
  logic [MC_WAYS-1:0][MC_AW-1:0] mct_wm;  // one enable per way -> one per bit
  always_comb for (int w = 0; w < MC_WAYS; w++) mct_wm[w] = {MC_AW{mct_we[w]}};

  vg_sram #(
    .W   (MC_WAYS * MC_AW),
    .D   (1 << MC_SW),
    .MASK(1'b1)
  ) u_mtag (
    .clk,
    .we(|mct_we),
    .wa(mct_wa),
    .wm(mct_wm),
    .wd({MC_WAYS{mct_wd}}),
    .re(mct_re),
    .ra(mct_ra),
    .rd(mct_rd)
  );

  vg_sram #(
    .W(MC_DW),
    .D(1 << MC_RAW)
  ) u_mline (
    .clk,
    .we(mcd_we),
    .wa(mcd_wa),
    .wm('1),
    .wd(mcd_wd),
    .re(mcd_re),
    .ra(mcd_ra),
    .rd(mcd_rd)
  );

  // ==== edges and winding numbers ================================================================
  // edge store: edges and links
  for (genvar t = 0; t < TILERS; t++) begin : g_edg
    vg_sram #(
      .W(EDGE_W),
      .D(1 << EAW)
    ) u_edge (
      .clk,
      .we(edg_we[t]),
      .wa(edg_wa[t]),
      .wm('1),
      .wd(edg_wd[t]),
      .re(edg_re[t]),
      .ra(edg_ra[t]),
      .rd(edg_rd[t])
    );

    vg_sram #(
      .W        (LKW),
      .D        (1 << EAW),
      .ADDR_LATE(1'b1)
    ) u_link (
      .clk,
      .we(lnk_we[t]),
      .wa(lnk_wa[t]),
      .wm('1),
      .wd(lnk_wd[t]),
      .re(lnk_re[t]),
      .ra(lnk_ra[t]),
      .rd(lnk_rd[t])
    );
  end

  // winding deltas: one SRAM per buffer and sample
  for (genvar b = 0; b < 2; b++) begin : g_wb
    for (genvar s = 0; s < NSMP; s++) begin : g_ws
      vg_sram #(
        .W(16),
        .D(512)
      ) u_wnd (
        .clk,
        .we(wnd_we[b][s]),
        .wa(wnd_wa[b][s]),
        .wm('1),
        .wd(wnd_wd[b][s]),
        .re(wnd_re[b][s]),
        .ra(wnd_ra[b][s]),
        .rd(wnd_rd[b][s])
      );
    end
  end

  // ==== gradients, destination lines, registers ==================================================
  // gradient stops as written by the bus
  vg_sram #(
    .W(33),
    .D(8 * MAX_STOPS)
  ) u_stop (
    .clk,
    .we(stp_we),
    .wa(stp_wa),
    .wm('1),
    .wd(stp_wd),
    .re(stp_re),
    .ra(stp_ra),
    .rd(stp_rd)
  );

  // two copies of the gradient intervals; two banks of destination lines
  for (genvar k = 0; k < 2; k++) begin : g_2
    vg_sram #(
      .W        (RAMP_W),
      .D        (MAX_STOPS),
      .ADDR_LATE(1'b1)
    ) u_ramp (
      .clk,
      .we(rmp_we),
      .wa(rmp_wa),
      .wm('1),
      .wd(rmp_wd),
      .re(rmp_re),
      .ra(rmp_ra[k]),
      .rd(rmp_rd[k])
    );

    vg_sram #(
      .W   (LW),
      .D   (16),
      .MASK(1'b1)
    ) u_dst (
      .clk,
      .we(dst_we[k]),
      .wa(dst_wa[k]),
      .wm(dst_wm[k]),
      .wd(dst_wd[k]),
      .re(dst_re),
      .ra(dst_ra),
      .rd(dst_rd[k])
    );
  end

  // registers for reading back
  vg_sram #(
    .W(32),
    .D(2048)
  ) u_copy (
    .clk,
    .we(reg_we),
    .wa(reg_wa),
    .wm('1),
    .wd(reg_wd),
    .re(reg_re),
    .ra(reg_ra),
    .rd(reg_rd)
  );
endmodule
