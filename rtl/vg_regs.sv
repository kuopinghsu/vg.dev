//==================================================================================================
// File    : vg_regs.sv
// Project : Tessara-VG
// Module  : vg_regs
// Purpose : Register file
// Used by : vg_core
// C model : setup(), tex_setup() in sw/cmodel/vg_core.c; register map: sw/driver/vg_reg.h
//
// Floating-point registers are converted to the fixed-point formats of the core while they are
// written, by one converter in the write path; a draw starts without a conversion pass.
//
// Writes come from software or from a command list (vg_list).  A start command locks the registers
// of the operation until the core has copied them (rel, see vg_ctl); a write that comes earlier
// waits.  The registers for control, interrupts, lists and counters are never locked.
//
// The commands go_* leave GO_LAT clocks after the last register has changed: the paths from the
// configuration (cfg .. tfill_raw) to the copies in vg_ctx may take GO_LAT clocks.
//
// Most registers read back as written, from a copy in an SRAM (reg_*).  Status, interrupts,
// version and counters are read from flip-flops.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_regs
  import vg_pkg::*, vg_rom_pkg::*;
(
  // clock and reset
  input  logic                                        clk,
  input  logic                                        rst_n,
  // write port of software
  input  logic                                        sw_v,
  output logic                                        sw_r,
  input  logic        [   14:0]                       sw_a,        // byte address
  input  logic        [   31:0]                       sw_d,
  // write port of the command list; software goes first
  input  logic                                        ls_v,
  output logic                                        ls_r,
  input  logic        [   14:0]                       ls_a,
  input  logic        [   31:0]                       ls_d,
  // read port, data one clock after rd_v
  input  logic                                        rd_v,
  input  logic        [   14:0]                       rd_a,
  output logic        [   31:0]                       rd_d,
  // low for 2048 clocks after reset, while the copy is initialised
  output logic                                        init_done,
  // a write of software has not taken effect yet; reads must wait
  output logic                                        wr_pend,
  // decoded state
  output draw_t                                       cfg,         // configuration of the draw
  output logic        [    5:0][       31:0]          mtx,         // path matrix, IEEE single
  output logic        [   31:0]                       p_scale,     // path scale, IEEE single
  output logic        [   31:0]                       p_bias,      // path bias, IEEE single
  output logic        [   31:0][        3:0][ XW-1:0] rect,        // scissor: x0 y0 x1 y1 in 0..3
  output logic signed [    5:0][    MF+28:0]          gm,          // gradient matrix, S.MF
  output logic signed [   31:0]                       g_rho,       // linear: filter width, S.GF
  output logic signed [ RF+1:0]                       g_fx,        // radial: focus, S.RF
  output logic signed [ RF+1:0]                       g_fy,
  output logic signed [RF+10:0]                       g_d,         // 1 / (1 - fx^2 - fy^2), S.RF
  output col_t                                        solid_raw,   // paint, not premultiplied
  output logic signed [    3:0][       23:0]          xf_s,        // colour transform scale, S.16
  output logic signed [    3:0][     CF+1:0]          xf_b,        // .. bias, S.CF
  output tex_t        [    1:0]                       tcfg,        // texture units
  output level_t      [    1:0][MAX_MIP-1:0]          tlvl,        // mip levels
  output logic signed [    1:0][        8:0][MF+28:0] tm,          // surface -> texel, S.MF
  output col_t        [    1:0]                       tfill_raw,   // tile fill colours
  // gradient stops, to the table in vg_ramp
  output logic                                        rw_we,
  output logic        [    8:0]                       rw_n,        // stop
  output logic        [    2:0]                       rw_k,        // 0 offset, 1..4 r g b a
  output logic        [   32:0]                       rw_d,        // float; bit 32: 8-bit code
  output logic                                        ramp_dirty,  // table is older than a stop
  input  logic                                        ramp_done,   // table is up to date
  output logic                                        cache_en,    // texture cache on
  // one-clock commands
  output logic                                        go_path,     // draw the path
  output logic                                        go_clear,    // fill the scissor area
  output logic                                        go_resolve,  // paint the coverage buffer
  input  logic                                        rel,         // registers have been copied
  // command list
  output logic                                        list_go,     // start
  output logic        [   31:0]                       list_addr,
  output logic        [   31:0]                       list_n,      // number of entries
  input  logic                                        list_busy,   // entries are left
  // state of the core
  input  logic                                        busy,        // an operation waits or runs
  input  logic                                        busy_f,      // .. front part not finished
  input  logic                                        busy_b,      // .. it is in the back part
  input  logic                                        done,        // pulse: draw finished
  input  logic                                        err,         // it failed, valid with done
  input  logic                                        bus_err,     // .. by an AXI error response
  input  logic        [   31:0]                       n_edges,     // its edges, valid with done
  input  logic        [    3:0]                       n_hit,       // texture hits in this clock
  input  logic        [    3:0]                       n_miss,
  output logic                                        irq,         // interrupt
  // SRAM: copy of the registers
  output logic                                        reg_we,
  output logic        [   10:0]                       reg_wa,
  output logic        [   31:0]                       reg_wd,
  output logic                                        reg_re,
  output logic        [   10:0]                       reg_ra,
  input  logic        [   31:0]                       reg_rd
);

  localparam int GO_LAT = 4;

  // ---- write pipeline ---------------------------------------------------------------------------
  //   1 format   2 shift distance   3 shift   4 round   5 saturate   6 sign   7 store
  localparam int WS = 7;
  logic [WS:1] v, crc;  // the stage holds a write; .. to a packed ramp colour
  logic        [WS:1]       vl;  // .. from the command list
  logic                     list_run;  // a command list is in work
  logic                     lock;  // the registers belong to an operation that has been started
  logic                     go_way;  // its start command is in the write pipeline
  logic        [WS:1][14:0] a;  // byte address
  logic        [WS:1][31:0] d;  // data as written
  logic signed [63:0]       x2;  // fixed-point value
  logic        [ 2:0]       pk;  // packed ramp colour: components left
  logic        [31:0]       pk_d;  // the packed colour
  logic        [ 3:0]       pk_n;  // its stop
  logic        [ 2:0]       go_p;  // a command is on its way
  wire                      v2 = v[WS];
  wire         [14:0]       a2 = a[WS];
  wire         [31:0]       d2 = d[WS];

  // Registers of an operation: all but control, list (0x280) and counters (0x300).
  function automatic logic of_op(input logic [14:0] b);
    return b >= 15'h020 && b[14:4] != 11'h028 && b[14:8] != 7'h03;
  endfunction
  // Commands that start an operation, see go_c below.
  function automatic logic is_start(input logic [14:0] b, input logic [31:0] w);
    return (b == 15'h000 && (w[0] || w[3])) || (b == 15'h110 && w[0]) || b == 15'h278;
  endfunction
  function automatic logic is_crc(input logic [14:0] b);  // CRAMP_COLOR(n)
    return b >= 15'h140 && b < 15'h1C0 && b[2];
  endfunction

  // A packed ramp colour takes four extra clocks, one per component.  Every port has its own test
  // for locked registers, so the ready signals don't wait for the choice between the ports.
  wire rdy = init_done && pk == 0 && crc == 0;
  assign sw_r = rdy && !(lock && (of_op(sw_a) || is_start(sw_a, sw_d)));
  assign ls_r = rdy && !sw_v && !(lock && (of_op(ls_a) || is_start(ls_a, ls_d)));

  // the write that enters the pipeline
  wire        wr_go = sw_v ? sw_r : ls_v && ls_r;
  wire [14:0] wr_a = sw_v ? sw_a : ls_a;
  wire [31:0] wr_d = sw_v ? sw_d : ls_d;

  // From a register, because a read of the copy depends on it; it falls one clock late.
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) wr_pend <= 1'b0;
    else wr_pend <= (sw_v && sw_r) || (v & ~vl) != 0 || (go_p != 0 && !list_run);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      lock   <= 1'b0;
      go_way <= 1'b0;
    end else if (wr_go && is_start(wr_a, wr_d)) begin
      lock   <= 1'b1;
      go_way <= 1'b1;
    end else begin
      if (go_path || go_clear || go_resolve) go_way <= 1'b0;
      if (rel && !go_way) lock <= 1'b0;
    end

  // Address decoder, one stage ahead: a flip-flop per register, set while its write is in the last
  // stage.  So the long wires to the registers, all over the chip, start at a flip-flop.
  // Indexed by the byte address; bits without a register are never read.
  logic [1023:0]         hit;  // 0x0000..0x03FF
  logic [   1:0][1023:0] t_hit;  // texture unit: 0x1000..0x13FF, 0x1400..0x17FF
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      hit   <= '0;
      t_hit <= '0;
    end else begin
      hit <= v[WS-1] && a[WS-1][14:10] == 5'd0 ? 1024'(1) << a[WS-1][9:0] : '0;
      for (int u = 0; u < 2; u++) begin
        t_hit[u] <= v[WS-1] && a[WS-1][14:10] == {4'd2, 1'(u)} ? 1024'(1) << a[WS-1][9:0] : '0;
      end
    end

  // Float -> fixed point, as f2x() and satw() or clamp1() do it.
  logic [5:0] fr1, fr2, n1, n2;  // fraction bits, width of the result
  logic cl1, cl2;  // clamp to 0..1.0 instead

  always_comb begin
    logic [9:0] o;
    o   = a[1][9:0];
    fr1 = 6'(CF);
    n1  = 6'd2;
    cl1 = 1'b0;
    if (a[1][14:11] == 4'd2) begin  // 0x1000: texture units
      if (o >= 10'h020 && o < 10'h044) begin
        fr1 = 6'(MF);
        n1  = o == 10'h028 || o == 10'h034 || o == 10'h040 ? 6'(MF + 29) : 6'(MF + 15);
      end else cl1 = 1'b1;
    end else
      unique case (a[1]) inside
        15'h124, 15'h128, 15'h13C, 15'h1C4: begin  // GRAD_GX GY GHX GHY
          fr1 = 6'(MF);
          n1  = 6'(MF + 15);
        end
        15'h12C, 15'h1C8: begin  // GRAD_G0 GH0
          fr1 = 6'(MF);
          n1  = 6'(MF + 29);
        end
        15'h130: begin  // GRAD_RHO
          fr1 = 6'(GF);
          n1  = 6'd32;
        end
        15'h134: begin  // GRAD_D
          fr1 = 6'(RF);
          n1  = 6'(RF + 11);
        end
        15'h1CC, 15'h1D0: begin  // GRAD_FX FY
          fr1 = 6'(RF);
          n1  = 6'(RF + 2);
        end
        [15'h214 : 15'h223]: cl1 = 1'b1;  // FILL_COLOR_R_F .. A_F
        [15'h234 : 15'h243]: begin  // COLOR_XFORM_0..3: scale
          fr1 = 6'd16;
          n1  = 6'd24;
        end
        [15'h244 : 15'h253]: n1 = 6'(CF + 2);  // COLOR_XFORM_4..7: bias
        default:             ;
      endcase
  end

  logic signed [9:0] sh3;  // shift to the left
  logic z3, inf3;  // zero, infinite
  logic [62:0] m4;  // magnitude; bit 0: the bit to round with
  logic [61:0] m5, m6, lim5;
  logic ng4, ng5, ng6;  // sign
  logic cl3, cl4, cl5;
  logic [5:0] n3, n4;
  wire        [23:0] mt3 = {1'b1, d[3][22:0]};
  wire signed [ 9:0] rs3 = -10'sd1 - sh3;  // to the right, up to the bit to round with

  always_ff @(posedge clk) begin
    {fr2, n2, cl2} <= {fr1, n1, cl1};
    // 3
    sh3            <= 10'($signed({2'b0, d[2][30:23]})) - 10'sd150 + 10'($signed({1'b0, fr2}));
    z3             <= d[2][30:23] == 0;
    inf3           <= d[2][30:23] == 8'hFF;
    {n3, cl3}      <= {n2, cl2};
    // 4
    if (z3) m4 <= '0;
    else if (inf3 || sh3 > 10'sd38) m4 <= {62'h3FFF_FFFF_FFFF_FFFF, 1'b0};
    else if (sh3 >= 0) m4 <= {38'd0, mt3, 1'b0} << sh3[5:0];
    else if (rs3 > 10'sd24) m4 <= '0;
    else m4 <= 63'(mt3 >> rs3[4:0]);
    {n4, cl4, ng4} <= {n3, cl3, d[3][31]};
    // 5
    m5             <= m4[62:1] + 62'(m4[0]);
    for (int i = 0; i < 62; i++) lim5[i] <= i < int'(n4) - 1;
    {cl5, ng5} <= {cl4, ng4};
    // 6
    if (cl5) m6 <= ng5 ? '0 : m5[61:CF] != 0 ? 62'(ONE) : m5;
    else m6 <= (m5 & ~lim5) != 0 ? lim5 : m5;
    ng6 <= ng5;
    // 7
    x2  <= ng6 ? -$signed(64'(m6)) : $signed(64'(m6));
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      v   <= '0;
      vl  <= '0;
      crc <= '0;
      pk  <= '0;
    end else begin
      v   <= {v[WS-1:1], wr_go};
      vl  <= {vl[WS-1:1], !sw_v};
      crc <= {crc[WS-1:1], wr_go && is_crc(wr_a)};
      if (crc[WS]) pk <= 3'd4;
      else if (pk != 0) pk <= pk - 1'b1;
    end

  always_ff @(posedge clk) begin
    a <= {a[WS-1:1], wr_a};
    d <= {d[WS-1:1], wr_d};
    if (v2) begin
      pk_d <= d2;
      pk_n <= 4'((a2 - 15'h140) >> 3);
    end
  end

  // ---- ramp stops go to the table in vg_ramp ----------------------------------------------------
  wire [14:0] ro = a2 - 15'h2000, co = a2 - 15'h140;  // offset in RAMP_STOP, in CRAMP
  // write to RAMP_STOP; write to CRAMP_OFFSET
  wire        w_stop = v2 && a2 >= 15'h2000, w_cro = v2 && a2 >= 15'h140 && a2 < 15'h1C0 && !a2[2];

  // Registered: the table is far away.  A draw starts many clocks later (GO_LAT).
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) rw_we <= 1'b0;
    else rw_we <= (w_stop && ro[4:2] < 3'd5 && ro[14:5] < 10'(MAX_STOPS)) || w_cro || pk != 0;

  always_ff @(posedge clk) begin
    rw_n <= pk != 0 ? 9'(pk_n) : w_stop ? ro[13:5] : 9'(co[6:3]);
    rw_k <= pk != 0 ? 3'd5 - pk : w_stop ? ro[4:2] : 3'd0;  // components in the order r g b a
    rw_d <= pk != 0 ? {1'b1, 24'd0, pk_d[8*5'(pk-3'd1)+:8]} : {1'b0, d2};
  end

  // ---- plain registers --------------------------------------------------------------------------
  logic [2:0] layout;  // buffers stored in tiles: surface, coverage buffer, mask layer
  logic [31:0]
      surf_addr,
      surf_stride,
      surf_w,
      surf_h,
      pixbits,
      pixshift,
      samples,
      aa,
      fill_rule,
      blend,
      sc_count;
  logic [31:0]
      mask_addr,
      mask_stride,
      mask_bits,
      path_addr,
      path_size,
      grad_type,
      spread,
      ramp_n,
      image_mode,
      cov_addr,
      ebuf_addr;
  logic sc_en, sinkr, mask_en, xform_en, image_en, ramp_pre;
  logic [31:0] irq_st, irq_en, p_cyc, p_edge, p_hit, p_miss;  // IRQ_STATUS, IRQ_ENABLE, counters
  logic st_err, st_bus;  // error bits of STATUS
  typedef struct packed {logic path, clear, resolve;} cmd_t;
  cmd_t go_c;  // command written

  // End of an operation, one clock later: these signals come from units far away.  STATUS stays
  // busy for this clock, so the error bits are valid when it says ready.
  logic end_v, end_err, end_bus;
  logic [31:0] end_n;  // edges
  wire running = busy || end_v || list_run;
  logic rel_q;  // rel, one clock later
  logic first;  // no operation has ended since the core was idle
  logic [31:0] list_pos;  // entries of the list taken so far
  // The list has ended when its last operation has.
  wire list_end = list_run && !list_go && !list_busy && v == 0 && !go_way && !busy && !end_v;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) end_v <= 1'b0;
    else end_v <= done;
  always_ff @(posedge clk) begin
    end_err <= err;
    end_bus <= bus_err;
    end_n   <= n_edges;
  end

  // Events.  End of an operation: error, bus error, BE_DONE, DONE; registers free: FE_DONE; end of
  // a list: LIST_DONE.
  wire [31:0] irq_new = (end_v ? {end_err, end_bus, 30'd5} : '0) |
      {28'd0, list_end, 1'b0, rel_q, 1'b0};

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      surf_addr   <= '0;
      surf_stride <= '0;
      layout      <= '0;
      surf_w      <= '0;
      surf_h      <= '0;
      pixbits     <= 32'h0150_8888;
      pixshift    <= 32'h0008_1018;
      samples     <= 32'd1;
      aa          <= 32'd2;
      fill_rule   <= '0;
      blend       <= 32'd1;
      sc_count    <= 32'd1;
      sc_en       <= 1'b0;
      sinkr       <= 1'b0;
      mask_addr   <= '0;
      mask_stride <= '0;
      mask_bits   <= 32'd8;
      mask_en     <= 1'b0;
      path_addr   <= '0;
      path_size   <= '0;
      grad_type   <= '0;
      spread      <= '0;
      ramp_n      <= 32'd2;
      ramp_pre    <= 1'b0;
      image_mode  <= '0;
      image_en    <= 1'b0;
      cov_addr    <= '0;
      ebuf_addr   <= '0;
      xform_en    <= 1'b0;
      mtx         <= {32'd0, 32'h3F80_0000, 32'd0, 32'd0, 32'd0, 32'h3F80_0000};
      p_scale     <= 32'h3F80_0000;
      p_bias      <= '0;
      irq_st      <= '0;
      irq_en      <= '0;
      p_cyc       <= '0;
      p_edge      <= '0;
      p_hit       <= '0;
      p_miss      <= '0;
      st_err      <= 1'b0;
      st_bus      <= 1'b0;
      ramp_dirty  <= 1'b1;
      cache_en    <= 1'b1;
      go_c        <= '0;
      rel_q       <= 1'b0;
      first       <= 1'b1;
      list_go     <= 1'b0;
      list_run    <= 1'b0;
      list_addr   <= '0;
      list_n      <= '0;
      list_pos    <= '0;
    end else begin
      go_c    <= '0;
      rel_q   <= rel;
      list_go <= 1'b0;
      if (!running) first <= 1'b1;
      else if (end_v) first <= 1'b0;
      if (list_end) list_run <= 1'b0;
      if (list_go) list_pos <= '0;
      else if (wr_go && !sw_v) list_pos <= list_pos + 1'b1;
      if (busy) p_cyc <= p_cyc + 1'b1;
      p_hit  <= p_hit + 32'(n_hit);
      p_miss <= p_miss + 32'(n_miss);
      if (end_v) begin
        p_edge <= p_edge + end_n;
        st_err <= end_err || (st_err && !first);
        st_bus <= end_bus || (st_bus && !first);
      end
      irq_st <= irq_st | irq_new;
      if (ramp_done) ramp_dirty <= 1'b0;
      if (rw_we) ramp_dirty <= 1'b1;
      if (end_v && end_bus) ramp_dirty <= 1'b1;  // the table may be incomplete
      // IRQ_STATUS, IRQ_ENABLE: stored early, so that irq falls soon after it has been cleared.
      // An event in this very clock is not lost.
      if (v[2] && a[2] == 15'h008) irq_st <= (irq_st & ~d[2]) | irq_new;
      if (v[2] && a[2] == 15'h00C) irq_en <= d[2];
      if (hit['h000]) begin  // CTRL
        go_c.clear <= d2[3];
        go_c.path  <= d2[0] && !d2[3];
      end
      if (hit['h110]) go_c.path <= d2[0];  // PATH_KICK
      if (hit['h278]) go_c.resolve <= 1'b1;  // COV_RESOLVE
      if (hit['h020]) surf_addr <= d2;  // SURF_ADDR
      if (hit['h024]) surf_stride <= d2;  // SURF_STRIDE
      if (hit['h034]) layout <= d2[2:0];  // SURF_LAYOUT
      if (hit['h028]) surf_w <= d2;  // SURF_WIDTH
      if (hit['h02C]) surf_h <= d2;  // SURF_HEIGHT
      if (hit['h050]) sc_en <= d2[0];  // SCISSOR_EN
      if (hit['h054]) sc_count <= d2;  // SCISSOR_COUNT
      if (hit['h060]) mtx[0] <= d2;  // MATRIX_SX
      if (hit['h064]) mtx[1] <= d2;  // MATRIX_SHX
      if (hit['h068]) mtx[2] <= d2;  // MATRIX_TX
      if (hit['h06C]) mtx[3] <= d2;  // MATRIX_SHY
      if (hit['h070]) mtx[4] <= d2;  // MATRIX_SY
      if (hit['h074]) mtx[5] <= d2;  // MATRIX_TY
      if (hit['h080]) fill_rule <= d2;  // FILL_RULE
      if (hit['h088]) blend <= d2;  // BLEND_MODE
      if (hit['h08C]) image_mode <= d2;  // IMAGE_MODE
      if (hit['h100]) path_addr <= d2;  // PATH_ADDR
      if (hit['h104]) path_size <= d2;  // PATH_SIZE
      if (hit['h108]) p_scale <= d2;  // PATH_SCALE
      if (hit['h10C]) p_bias <= d2;  // PATH_BIAS
      if (hit['h120]) grad_type <= d2;  // GRAD_TYPE
      if (hit['h138]) spread <= d2;  // GRAD_SPREAD
      if (hit['h1C0]) begin  // CRAMP_COUNT
        ramp_n     <= d2;
        ramp_dirty <= 1'b1;
      end
      if (hit['h1E8]) image_en <= d2[0];  // IMAGE_EN
      if (hit['h1F0]) mask_addr <= d2;  // MASK_ADDR
      if (hit['h1F4]) mask_stride <= d2;  // MASK_STRIDE
      if (hit['h1F8]) mask_en <= d2[0];  // MASK_EN
      if (hit['h1FC]) mask_bits <= d2;  // MASK_BITS
      if (hit['h204]) ebuf_addr <= d2;  // TILE_LIST_ADDR
      if (hit['h210]) aa <= d2;  // AA_SAMPLES
      if (hit['h224]) pixbits <= d2;  // SURF_PIXBITS
      if (hit['h228]) pixshift <= d2;  // SURF_PIXSHIFT
      if (hit['h22C]) samples <= d2;  // SURF_SAMPLES
      if (hit['h230]) xform_en <= d2[0];  // COLOR_XFORM_EN
      if (hit['h254]) begin  // RAMP_PREMULT
        ramp_pre   <= d2[0];
        ramp_dirty <= 1'b1;
      end
      if (hit['h270]) cov_addr <= d2;  // COV_ADDR
      if (hit['h274]) sinkr <= d2[0];  // RASTER_SINK
      if (hit['h280]) list_addr <= d2;  // LIST_ADDR
      if (hit['h284]) list_n <= d2;  // LIST_SIZE
      if (hit['h288] && !list_run) begin  // LIST_KICK
        list_go  <= 1'b1;
        list_run <= 1'b1;
      end
      if (hit['h300]) p_cyc <= d2;  // PERF_CYCLES
      if (hit['h304]) p_edge <= d2;  // PERF_EDGES
      if (hit['h308]) p_hit <= d2;  // PERF_CACHE_HIT
      if (hit['h30C]) p_miss <= d2;  // PERF_CACHE_MISS
      if (hit['h310]) cache_en <= !d2[0];  // debug: texture cache off
    end

  assign irq = |(irq_st & irq_en);

  // the commands wait until the configuration has settled
  localparam int GP = GO_LAT + 1;
  cmd_t [GP:1] go_q;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) go_q <= '0;
    else go_q <= {go_q[GP-1:1], go_c};
  assign {go_path, go_clear, go_resolve} = go_q[GP];

  always_comb begin
    go_p = go_c;
    for (int i = 1; i < GP; i++) go_p |= go_q[i];
  end

  // ---- converted registers ----------------------------------------------------------------------
  // Stage 2 -> register: fixed-point values, texture units.  Address 0x1000 + unit * 0x400.
  localparam logic [31:0] XR = 32'd16384;
  // TEX_LEVELS in its range, made one stage earlier; valid with d2
  logic [ 3:0] lv2;
  wire  [31:0] d1 = d[WS-1];
  always_ff @(posedge clk)
    // verilog_format: off
    lv2 <= $signed(d1) < 1 ? 4'd1 : d1 > 32'(MAX_MIP) ? 4'(MAX_MIP) : d1[3:0];
    // verilog_format: on

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      solid_raw <= '{r: '0, g: '0, b: '0, a: ONE};
      xf_s      <= '0;
      xf_b      <= '0;
      gm        <= '0;
      g_rho     <= '0;
      g_fx      <= '0;
      g_fy      <= '0;
      g_d       <= '0;
      for (int u = 0; u < 2; u++) begin
        tcfg[u]        <= '0;
        tcfg[u].levels <= 4'd1;
        tm[u]          <= '0;
        tfill_raw[u]   <= '0;
        tlvl[u]        <= '0;
        tm[u][0]       <= (MF + 29)'(1) << MF;
        tm[u][4]       <= (MF + 29)'(1) << MF;
        tm[u][8]       <= (MF + 29)'(1) << MF;
      end
    end else begin
      if (hit['h0A0])  // FILL_COLOR
        solid_raw <= '{
            r: pack2c(d2[31:24]),
            g: pack2c(d2[23:16]),
            b: pack2c(d2[15:8]),
            a: pack2c(d2[7:0])
        };
      if (hit['h214]) solid_raw.r <= chan_t'(x2);  // FILL_COLOR_R_F
      if (hit['h218]) solid_raw.g <= chan_t'(x2);  // FILL_COLOR_G_F
      if (hit['h21C]) solid_raw.b <= chan_t'(x2);  // FILL_COLOR_B_F
      if (hit['h220]) solid_raw.a <= chan_t'(x2);  // FILL_COLOR_A_F
      for (int i = 0; i < 4; i++) begin
        if (hit['h234+4*i]) xf_s[i] <= 24'(x2);  // COLOR_XFORM_0..3
        if (hit['h244+4*i]) xf_b[i] <= (CF + 2)'(x2);  // COLOR_XFORM_4..7
      end
      if (hit['h124]) gm[0] <= (MF + 29)'(x2);  // GRAD_GX
      if (hit['h128]) gm[1] <= (MF + 29)'(x2);  // GRAD_GY
      if (hit['h12C]) gm[2] <= (MF + 29)'(x2);  // GRAD_G0
      if (hit['h13C]) gm[3] <= (MF + 29)'(x2);  // GRAD_GHX
      if (hit['h1C4]) gm[4] <= (MF + 29)'(x2);  // GRAD_GHY
      if (hit['h1C8]) gm[5] <= (MF + 29)'(x2);  // GRAD_GH0
      if (hit['h130]) g_rho <= 32'(x2);  // GRAD_RHO
      if (hit['h134]) g_d <= (RF + 11)'(x2);  // GRAD_D
      if (hit['h1CC]) g_fx <= (RF + 2)'(x2);  // GRAD_FX
      if (hit['h1D0]) g_fy <= (RF + 2)'(x2);  // GRAD_FY
      for (int u = 0; u < 2; u++) begin
        if (t_hit[u]['h000]) begin  // TEX_PIXBITS
          tcfg[u].fmt.rb    <= d2[3:0];
          tcfg[u].fmt.gb    <= d2[7:4];
          tcfg[u].fmt.bb    <= d2[11:8];
          tcfg[u].fmt.ab    <= d2[15:12];
          tcfg[u].fmt.lb    <= d2[19:16];
          tcfg[u].fmt.l2bpp <= d2[22:20];
          tcfg[u].fmt.cs    <= d2[26:24];
        end
        if (t_hit[u]['h004]) begin  // TEX_PIXSHIFT
          tcfg[u].fmt.rs <= d2[4:0];
          tcfg[u].fmt.gs <= d2[12:8];
          tcfg[u].fmt.bs <= d2[20:16];
          tcfg[u].fmt.as <= d2[28:24];
        end
        if (t_hit[u]['h008]) tcfg[u].orgx <= d2;  // TEX_ORG_X
        if (t_hit[u]['h00C]) tcfg[u].orgy <= d2[2:0];  // TEX_ORG_Y
        if (t_hit[u]['h010]) tcfg[u].tiling <= d2[1:0];  // TEX_TILING
        if (t_hit[u]['h014]) tcfg[u].quality <= d2[1:0];  // TEX_QUALITY
        if (t_hit[u]['h018]) tcfg[u].levels <= lv2;  // TEX_LEVELS
        if (t_hit[u]['h01C]) tcfg[u].tl <= d2[0];  // TEX_LAYOUT
        for (int i = 0; i < 9; i++) begin
          if (t_hit[u]['h020+4*i]) tm[u][i] <= (MF + 29)'(x2);  // TEX_MATRIX
        end
        if (t_hit[u]['h044]) tcfg[u].proj <= d2[0];  // TEX_PROJ
        if (t_hit[u]['h048]) tfill_raw[u].r <= chan_t'(x2);  // TEX_FILL: r g b a
        if (t_hit[u]['h04C]) tfill_raw[u].g <= chan_t'(x2);
        if (t_hit[u]['h050]) tfill_raw[u].b <= chan_t'(x2);
        if (t_hit[u]['h054]) tfill_raw[u].a <= chan_t'(x2);
        // TEX_LV: address, stride, width, height of a mip level
        for (int l = 0; l < MAX_MIP; l++) begin
          if (t_hit[u]['h100+16*l]) tlvl[u][l].addr <= d2;
          if (t_hit[u]['h104+16*l]) tlvl[u][l].stride <= d2;
          if (t_hit[u]['h108+16*l]) tlvl[u][l].w <= d2[XW-1:0];
          if (t_hit[u]['h10C+16*l]) tlvl[u][l].h <= d2[XW-1:0];
        end
      end
    end

  // ---- scissor rectangles: stored as clamped corners --------------------------------------------
  // 0x600: all rectangles, 0x040: rectangle 0
  logic       s_w;  // write to one of them, in the last stage
  logic [5:0] si;  // {rectangle, axis}
  logic [31:0] s_pos[64], s_len[64];  // {rectangle, axis}
  wire [14:0] a1 = a[WS-1];
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) s_w <= 1'b0;
    else s_w <= v[WS-1] && ((a1 >= 15'h600 && a1 < 15'h800) || (a1 >= 15'h040 && a1 < 15'h050));
  always_ff @(posedge clk) si <= {a1[10:9] == 2'b11 ? a1[8:4] : 5'd0, a1[2]};
  // Clamp to 0..16384.
  function automatic logic [XW-1:0] cl(input logic signed [33:0] v);
    return v < 0 ? '0 : v > $signed(34'(XR)) ? XW'(XR) : XW'(v);
  endfunction

  // 1: corner and size after this write   2: other corner   3: clamp   4: rect
  logic signed [33:0] pos1, len1, pos2, end2;
  logic no2;  // empty
  logic [XW-1:0] c3, e3;
  logic [3:1]      sv;
  logic [3:1][5:0] sk;  // {rectangle, axis}

  always_ff @(posedge clk) begin
    pos1 <= 34'($signed(a2[3] ? s_pos[si] : d2));
    len1 <= 34'($signed(a2[3] ? d2 : s_len[si]));
    pos2 <= pos1;
    end2 <= pos1 + len1;
    no2  <= len1 <= 0;
    c3   <= cl(pos2);
    e3   <= no2 ? '0 : cl(end2);
    sk   <= {sk[2:1], si};
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      rect <= '0;
      sv   <= '0;
      for (int k = 0; k < 64; k++) begin
        s_pos[k] <= '0;
        s_len[k] <= '0;
      end
    end else begin
      sv <= {sv[2:1], s_w};
      if (s_w) begin
        if (a2[3]) s_len[si] <= d2;
        else s_pos[si] <= d2;
      end
      if (sv[3]) begin
        rect[sk[3][5:1]][{1'b0, sk[3][0]}] <= c3;
        rect[sk[3][5:1]][{1'b1, sk[3][0]}] <= e3;
      end
    end

  // ---- decoded configuration --------------------------------------------------------------------
  draw_t cfg_c;
  always_ff @(posedge clk) cfg <= cfg_c;

  // Values out of range behave as in the C core.
  always_comb begin
    cfg_c             = '0;
    cfg_c.w           = surf_w > 32'(MAX_DIM) ? XW'(MAX_DIM) : XW'(surf_w);
    cfg_c.h           = surf_h > 32'(MAX_DIM) ? XW'(MAX_DIM) : XW'(surf_h);
    cfg_c.surf_addr   = surf_addr;
    cfg_c.surf_stride = surf_stride;
    cfg_c.surf_tl     = layout[0];
    cfg_c.cov_tl      = layout[1];
    cfg_c.mask_tl     = layout[2];
    // rows of the coverage buffer: 4 bytes per pixel, in the tiled layout whole tiles
    cfg_c.cov_stride  = {cfg_c.w, 2'd0};
    if (layout[1]) cfg_c.cov_stride = {(XW - 6)'((cfg_c.w + XW'(63)) >> 6), 8'd0};
    cfg_c.sfmt     = fmt_decode(pixbits, pixshift);
    cfg_c.sink     = sinkr;
    cfg_c.even_odd = fill_rule == 32'd1;
    cfg_c.blend    = blend < 32'd10 ? blend_e'(blend[3:0]) : BL_OTHER;
    cfg_c.sc_en    = sc_en;
    cfg_c.sc_n     = sc_count > 32'd32 ? 6'd32 : 6'(sc_count);
    if (samples == 32'd32) begin
      cfg_c.ns    = 6'd32;
      cfg_c.pat   = 2'd2;
      cfg_c.smp_n = 6'd32;
      cfg_c.smp_r = (VF + 1)'(SMP_MS32_R);
    end else if (samples == 32'd4) begin
      cfg_c.ns    = 6'd4;
      cfg_c.pat   = 2'd1;
      cfg_c.smp_n = 6'd4;
      cfg_c.smp_r = (VF + 1)'(SMP_MS4_R);
    end else begin
      cfg_c.ns = 6'd1;
      if (aa == 32'd0) begin
        cfg_c.pat   = 2'd0;
        cfg_c.smp_n = 6'd1;
        cfg_c.smp_r = '0;
      end else if (aa == 32'd1) begin
        cfg_c.pat   = 2'd1;
        cfg_c.smp_n = 6'd8;
        cfg_c.smp_r = (VF + 1)'(SMP_FASTER_R);
      end else begin
        cfg_c.pat   = 2'd3;
        cfg_c.smp_n = 6'd32;
        cfg_c.smp_r = (VF + 1)'(SMP_BETTER_R);
      end
    end
    cfg_c.mask_en = mask_en;
    cfg_c.mask_l2 = mask_bits == 32'd1 ? 2'd0 : mask_bits == 32'd4 ? 2'd2 : 2'd3;
    cfg_c.mask_addr = mask_addr;
    cfg_c.mask_stride = mask_stride;
    cfg_c.path_addr = path_addr;
    cfg_c.path_words = path_size[31:2];
    cfg_c.cov_addr = cov_addr;
    cfg_c.ebuf_addr = ebuf_addr;
    cfg_c.xform_en = xform_en;
    cfg_c.image_en = image_en;
    cfg_c.image_mode = imode_e'(image_mode[1:0]);
    cfg_c.paint = paint_e'(grad_type[1:0]);
    cfg_c.spread = spread[1:0];
    cfg_c.ramp_pre = ramp_pre;
    cfg_c.ramp_n = $signed(ramp_n) < 2 ? 9'd2 :
        ramp_n > 32'(MAX_STOPS) ? 9'(MAX_STOPS) : 9'(ramp_n);
  end

  // ---- read back: a copy of what was written, status and counters -------------------------------
  // The copy is a RAM without reset: after reset a counter writes the reset values.
  logic [11:0] ic;  // initialisation counter
  logic [31:0] rv;
  assign init_done = ic[11];
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) ic <= '0;
    else if (!init_done) ic <= ic + 1'b1;

  // reset values that are not 0
  always_comb
    unique case ({
      2'b00, ic[10:0], 2'b00
    })
      15'h060, 15'h070, 15'h108, 15'h220: rv = 32'h3F80_0000;
      15'h1020, 15'h1030, 15'h1040, 15'h1420, 15'h1430, 15'h1440: rv = 32'h3F80_0000;
      15'h054, 15'h088, 15'h22C, 15'h1018, 15'h1418: rv = 32'd1;
      15'h1C0, 15'h210: rv = 32'd2;
      15'h1FC: rv = 32'd8;  // MASK_BITS
      15'h224: rv = 32'h0150_8888;  // SURF_PIXBITS
      15'h228: rv = 32'h0008_1018;  // SURF_PIXSHIFT
      default: rv = '0;
    endcase

  logic [31:0] sq;  // data that does not come from the SRAM
  logic        sel;  // 1: sq, 0: SRAM
  assign reg_we = !init_done || (wr_go && wr_a[14:13] == 0);
  assign reg_wa = !init_done ? ic[10:0] : wr_a[12:2];
  assign reg_wd = !init_done ? rv : wr_d;
  assign reg_re = rd_v;
  assign reg_ra = rd_a[12:2];

  always_ff @(posedge clk)
    if (rd_v) begin
      sel <= 1'b1;
      unique case (rd_a)
        // STATUS; the error bits tell about all operations since the core was idle, and are 0
        // while it is running
        15'h004:
        sq <= {
          st_err && !running, st_bus && !running, 25'd0, list_run, lock, busy_b, busy_f, !running
        };
        15'h008: sq <= irq_st;  // IRQ_STATUS
        15'h00C: sq <= irq_en;  // IRQ_ENABLE
        15'h014: sq <= 32'h0001_0200;  // VERSION
        15'h28C: sq <= list_pos;  // LIST_POS
        15'h300: sq <= p_cyc;  // PERF_CYCLES
        15'h304: sq <= p_edge;  // PERF_EDGES
        15'h308: sq <= p_hit;  // PERF_CACHE_HIT
        15'h30C: sq <= p_miss;  // PERF_CACHE_MISS
        default:  // written in this very clock: the new value
        if (rd_a[14:13] != 0) sq <= '0;
        else begin
          sq  <= wr_d;
          sel <= reg_we && reg_wa == reg_ra;
        end
      endcase
    end

  assign rd_d = sel ? sq : reg_rd;

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  localparam int CK_W = $bits(draw_t);
  `VG_CHK(a_init, wr_go |-> init_done, "a write before the end of the initialisation")
  `VG_CHK(a_read, rd_v |-> init_done && !wr_pend, "a read before the last write has taken effect")
  `VG_CHK(a_lost, pk != 0 |-> !w_stop && !w_cro, "a write to the ramp is lost")
  // commands
  `VG_CHK(a_go, $onehot0(go_c) && $onehot0({go_path, go_clear, go_resolve}), "two commands at once")
  `VG_CHK(a_lock, go_c != 0 || go_path || go_clear || go_resolve |-> lock && go_way,
          "a command without its registers")
  `VG_CHK(a_settled, go_path || go_clear || go_resolve |-> $stable
                     ({cfg, mtx, p_scale, p_bias, rect}), "the registers have not settled")
  `VG_CHK(a_frozen, lock && !go_way |-> $stable({cfg, mtx, p_scale, p_bias, rect, gm, g_rho, g_fx,
                                                 g_fy, g_d, solid_raw, xf_s, xf_b, tcfg, tlvl, tm,
                                                 tfill_raw}),
          "a register changes while the core uses it")
  `VG_CHK(a_free, !busy && !end_v && !go_way && !rel && !rel_q |-> !lock,
          "the registers stay locked")
  // command list
  `VG_CHK(a_list_go, list_go |-> list_run && !list_busy, "a list starts while another one is read")
  `VG_CHK(a_list_n, list_run && !list_go |-> list_pos <= list_n, "an entry too many")
  // float -> fixed point: the value has the width of its register
  logic [5:0] ck_n5, ck_n6, ck_n7;
  logic ck_c6, ck_c7;
  always_ff @(posedge clk) begin
    ck_n5 <= n4;
    ck_n6 <= ck_n5;
    ck_n7 <= ck_n6;
    ck_c6 <= cl5;
    ck_c7 <= ck_c6;
  end
  `VG_CHK(a_fixed, v[WS] |-> ck_c7 ? x2 >= 0 && x2 <= 64'(ONE) : fits(128'(x2), 32'(ck_n7)),
          "a value is wider than its register")
  // decoded values
  `VG_CHK(a_size, cfg.w <= XW'(MAX_DIM) && cfg.h <= XW'(MAX_DIM) && cfg.sfmt.l2bpp <= 3'd5,
          "size or format of the surface")
  `VG_CHK(a_count,
          init_done |-> cfg.sc_n <= 6'd32 && cfg.ramp_n >= 9'd2 && int'(cfg.ramp_n) <= MAX_STOPS,
          "number of rectangles or stops")
  `VG_CHK(a_samples, init_done |-> cfg.smp_n inside {6'd1, 6'd4, 6'd8, 6'd32}, "number of samples")
  for (genvar k = 0; k < 32; k++) begin : g_ck
    `VG_CHK(a_rect,
            rect[k][0] <= XW'(XR) && rect[k][1] <= XW'(XR) && rect[k][2] <= XW'(XR) &&
            rect[k][3] <= XW'(XR),
            "a rectangle is out of range")
  end
  for (genvar u = 0; u < 2; u++) begin : g_ck_t
    `VG_CHK(a_levels, tcfg[u].levels >= 4'd1 && int'(tcfg[u].levels) <= MAX_MIP, "mip levels")
  end
  // interrupts: no event is lost
  `VG_CHK(a_irq_done, end_v |=> irq_st[0] && irq_st[2], "end of an operation is lost")
  `VG_CHK(a_irq_rel, rel_q |=> irq_st[1], "release of the registers is lost")
  `VG_CHK(a_irq_list, list_end |=> irq_st[3], "end of a list is lost")
  `VG_CHK(a_irq_err, end_v && end_bus |=> irq_st[30] && irq_st[31], "a bus error is lost")
`endif
endmodule
