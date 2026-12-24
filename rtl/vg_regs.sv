//==================================================================================================
// File    : vg_regs.sv
// Project : OpenVG 1.1 accelerator
// Module  : vg_regs
// Purpose : Register file
// Used by : vg_core
// C model : setup(), tex_setup() in sw/cmodel/vg_core.c; register map: sw/driver/vg_reg.h
//
// Floating-point registers are converted to the fixed-point formats of the core while they are
// written, by one converter in the write path; a draw starts without a conversion pass.
// Registers must not be written while the core is busy.
//
// Most registers read back as written, from a copy in an SRAM (reg_*).  Status, interrupts,
// version and counters are read from flip-flops.
//==================================================================================================

module vg_regs
  import vg_pkg::*;
(
  // clock and reset
  input logic clk,
  input logic rst_n,
  // write port
  input  logic        wr_v,
  output logic        wr_r,
  input  logic [14:0] wr_a,  // byte address
  input  logic [31:0] wr_d,
  // read port, data one clock after rd_v
  input  logic        rd_v,
  input  logic [14:0] rd_a,
  output logic [31:0] rd_d,
  output logic        init_done,  // low for 2048 clocks after reset, while the copy is initialised
  output logic        wr_pend,    // a write has not taken effect yet; reads must wait
  // decoded state
  output draw_t                           cfg,      // configuration of the draw
  output logic [5:0][31:0]                mtx,      // path matrix, IEEE single
  output logic [31:0]                     p_scale,  // path scale, IEEE single
  output logic [31:0]                     p_bias,   // path bias, IEEE single
  output logic [31:0][3:0][XW-1:0]        rect,     // scissor rectangles: x0 y0 x1 y1 in 0 1 2 3
  output logic signed [5:0][MF+28:0]      gm,       // gradient matrix, S.MF
  output logic signed [31:0]              g_rho,    // linear: filter width, S.GF
  output logic signed [RF+1:0]            g_fx,     // radial: focus, S.RF
  output logic signed [RF+1:0]            g_fy,
  output logic signed [RF+10:0]           g_d,        // radial: 1 / (1 - fx^2 - fy^2), S.RF
  output col_t                            solid_raw,  // solid paint, not premultiplied
  output logic signed [3:0][23:0]         xf_s,       // colour transform: scale, S.16
  output logic signed [3:0][CF+1:0]       xf_b,       // .. bias, S.CF
  output tex_t [1:0]                      tcfg,       // texture units
  output level_t [1:0][MAX_MIP-1:0]       tlvl,       // mip levels
  output logic signed [1:0][8:0][MF+28:0] tm,         // surface -> texel matrices, S.MF
  output col_t [1:0]                      tfill_raw,  // tile fill colours
  // gradient stops, to the table in vg_ramp
  output logic        rw_we,
  output logic [8:0]  rw_n,        // stop
  output logic [2:0]  rw_k,        // 0 offset, 1..4 r g b a
  output logic [32:0] rw_d,        // value; bit 32: an 8-bit code, not a float
  output logic        ramp_dirty,  // a stop changed since the table was built
  input  logic        ramp_done,   // table is up to date
  output logic        cache_en,    // texture cache on
  // one-clock commands
  output logic go_path,     // draw the path
  output logic go_clear,    // fill the scissor area
  output logic go_resolve,  // paint the coverage buffer
  // state of the core
  input  logic        busy,
  input  logic        done,     // pulse: draw finished
  input  logic        err,      // the draw failed, valid with done
  input  logic        bus_err,  // .. because of an AXI error response, valid with done
  input  logic [31:0] n_edges,  // edges of the draw, valid with done
  input  logic [3:0]  n_hit,    // texture cache hits in this clock
  input  logic [3:0]  n_miss,
  output logic        irq,  // interrupt
  // SRAM: copy of the registers
  output logic        reg_we,
  output logic [10:0] reg_wa,
  output logic [31:0] reg_wd,
  output logic        reg_re,
  output logic [10:0] reg_ra,
  input  logic [31:0] reg_rd
);

  // ---- write pipeline: 1 take, 2 convert, 3 store -----------------------------------------------
  logic               v1, v2;  // stage 1, 2 hold a write
  logic [14:0]        a1, a2;  // byte address
  logic [31:0]        d1, d2;  // data as written
  logic signed [63:0] x1, x2;  // fixed-point value
  logic [2:0]         pk;      // packed ramp colour: components left
  // A packed ramp colour takes four extra clocks, one per component.
  assign wr_pend = v1 || v2;
  assign wr_r = init_done && pk == 0 && !(v1 && is_crc(a1)) && !(v2 && is_crc(a2));
  function automatic logic is_crc(input logic [14:0] a);  // CRAMP_COLOR(n)
    return a >= 15'h140 && a < 15'h1C0 && a[2];
  endfunction

  // Stage 1: float -> fixed point.  The address selects format and range.
  always_comb begin
    logic [9:0] o;
    o = a1[9:0];
    x1 = '0;
    if (a1[14:11] == 4'd2) begin  // 0x1000: texture units
      if (o >= 10'h020 && o < 10'h044)
        x1 = satw(128'(f2x(d1, MF)),
            o == 10'h028 || o == 10'h034 || o == 10'h040 ? MF + 29 : MF + 15);
      else x1 = 64'(clamp1(f2x(d1, CF)));
    end else
      unique case (a1) inside
        // GRAD_GX GY GHX GHY
        15'h124, 15'h128, 15'h13C, 15'h1C4: x1 = satw(128'(f2x(d1, MF)), MF + 15);
        15'h12C, 15'h1C8: x1 = satw(128'(f2x(d1, MF)), MF + 29);  // GRAD_G0 GH0
        15'h130: x1 = satw(128'(f2x(d1, GF)), 32);                // GRAD_RHO
        15'h134: x1 = satw(128'(f2x(d1, RF)), RF + 11);           // GRAD_D
        15'h1CC, 15'h1D0: x1 = satw(128'(f2x(d1, RF)), RF + 2);   // GRAD_FX FY
        [15'h214:15'h223]: x1 = 64'(clamp1(f2x(d1, CF)));         // FILL_COLOR_R_F .. A_F
        [15'h234:15'h243]: x1 = satw(128'(f2x(d1, 16)), 24);      // COLOR_XFORM_0..3: scale
        [15'h244:15'h253]: x1 = satw(128'(f2x(d1, CF)), CF + 2);  // COLOR_XFORM_4..7: bias
        default: ;
      endcase
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      v1 <= 1'b0;
      v2 <= 1'b0;
      pk <= '0;
    end else begin
      v1 <= wr_v && wr_r;
      v2 <= v1;
      if (v2 && is_crc(a2)) pk <= 3'd4;
      else if (pk != 0) pk <= pk - 1'b1;
    end

  logic [31:0] pk_d;  // the packed colour
  logic [3:0]  pk_n;  // its stop

  always_ff @(posedge clk) begin
    a1 <= wr_a;
    d1 <= wr_d;
    a2 <= a1;
    d2 <= d1;
    x2 <= x1;
    if (v2) begin
      pk_d <= d2;
      pk_n <= 4'((a2 - 15'h140) >> 3);
    end
  end

  // ---- ramp stops go to the table in vg_ramp ----------------------------------------------------
  wire [14:0] ro = a2 - 15'h2000, co = a2 - 15'h140;  // offset in RAMP_STOP, in CRAMP
  // write to RAMP_STOP; write to CRAMP_OFFSET
  wire w_stop = v2 && a2 >= 15'h2000, w_cro = v2 && a2 >= 15'h140 && a2 < 15'h1C0 && !a2[2];

  always_comb begin
    rw_we = (w_stop && ro[4:2] < 3'd5 && ro[14:5] < 10'(MAX_STOPS)) || w_cro || pk != 0;
    rw_n = pk != 0 ? 9'(pk_n) : w_stop ? ro[13:5] : 9'(co[6:3]);
    rw_k = pk != 0 ? 3'd5 - pk : w_stop ? ro[4:2] : 3'd0;  // components in the order r g b a
    rw_d = pk != 0 ? {1'b1, 24'd0, pk_d[8 * 5'(pk - 3'd1) +: 8]} : {1'b0, d2};
  end

  // ---- plain registers --------------------------------------------------------------------------
  logic [31:0] surf_addr, surf_stride, surf_w, surf_h, pixbits, pixshift, samples, aa, fill_rule,
      blend, sc_count;
  logic [31:0] mask_addr, mask_stride, mask_bits, path_addr, path_size, grad_type, spread, ramp_n,
      image_mode, cov_addr, ebuf_addr;
  logic        sc_en, sinkr, mask_en, xform_en, image_en, ramp_pre;
  logic [31:0] irq_st, irq_en, p_cyc, p_edge, p_hit, p_miss;  // IRQ_STATUS, IRQ_ENABLE, counters
  logic        st_err, st_bus;                                // error bits of STATUS

  // events at the end of an operation: error, bus error, done of all units
  wire [31:0] irq_new = {err, bus_err, 27'd0, 3'b111};

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      surf_addr <= '0;
      surf_stride <= '0;
      surf_w <= '0;
      surf_h <= '0;
      pixbits <= 32'h0150_8888;
      pixshift <= 32'h0008_1018;
      samples <= 32'd1;
      aa <= 32'd2;
      fill_rule <= '0;
      blend <= 32'd1;
      sc_count <= 32'd1;
      sc_en <= 1'b0;
      sinkr <= 1'b0;
      mask_addr <= '0;
      mask_stride <= '0;
      mask_bits <= 32'd8;
      mask_en <= 1'b0;
      path_addr <= '0;
      path_size <= '0;
      grad_type <= '0;
      spread <= '0;
      ramp_n <= 32'd2;
      ramp_pre <= 1'b0;
      image_mode <= '0;
      image_en <= 1'b0;
      cov_addr <= '0;
      ebuf_addr <= '0;
      xform_en <= 1'b0;
      mtx <= {32'd0, 32'h3F80_0000, 32'd0, 32'd0, 32'd0, 32'h3F80_0000};
      p_scale <= 32'h3F80_0000;
      p_bias <= '0;
      irq_st <= '0;
      irq_en <= '0;
      p_cyc <= '0;
      p_edge <= '0;
      p_hit <= '0;
      p_miss <= '0;
      st_err <= 1'b0;
      st_bus <= 1'b0;
      ramp_dirty <= 1'b1;
      cache_en <= 1'b1;
      go_path <= 1'b0;
      go_clear <= 1'b0;
      go_resolve <= 1'b0;
    end else begin
      go_path <= 1'b0;
      go_clear <= 1'b0;
      go_resolve <= 1'b0;
      if (busy) p_cyc <= p_cyc + 1'b1;
      p_hit <= p_hit + 32'(n_hit);
      p_miss <= p_miss + 32'(n_miss);
      if (done) begin
        p_edge <= p_edge + n_edges;
        st_err <= err;
        st_bus <= bus_err;
        irq_st <= irq_st | irq_new;
      end
      if (ramp_done) ramp_dirty <= 1'b0;
      if (rw_we) ramp_dirty <= 1'b1;
      if (done && bus_err) ramp_dirty <= 1'b1;  // the table may be incomplete
      if (v2)
        unique case (a2)
          15'h000: begin  // CTRL
            go_clear <= d2[3];
            go_path <= d2[0] && !d2[3];
          end
          15'h110: go_path <= d2[0];    // PATH_KICK
          15'h278: go_resolve <= 1'b1;  // COV_RESOLVE
          // IRQ_STATUS; an event in this very clock is not lost
          15'h008: irq_st <= (irq_st & ~d2) | (done ? irq_new : '0);
          15'h00C: irq_en <= d2;       // IRQ_ENABLE
          15'h020: surf_addr <= d2;    // SURF_ADDR
          15'h024: surf_stride <= d2;  // SURF_STRIDE
          15'h028: surf_w <= d2;       // SURF_WIDTH
          15'h02C: surf_h <= d2;       // SURF_HEIGHT
          15'h050: sc_en <= d2[0];     // SCISSOR_EN
          15'h054: sc_count <= d2;     // SCISSOR_COUNT
          15'h060: mtx[0] <= d2;       // MATRIX_SX
          15'h064: mtx[1] <= d2;       // MATRIX_SHX
          15'h068: mtx[2] <= d2;       // MATRIX_TX
          15'h06C: mtx[3] <= d2;       // MATRIX_SHY
          15'h070: mtx[4] <= d2;       // MATRIX_SY
          15'h074: mtx[5] <= d2;       // MATRIX_TY
          15'h080: fill_rule <= d2;    // FILL_RULE
          15'h088: blend <= d2;        // BLEND_MODE
          15'h08C: image_mode <= d2;   // IMAGE_MODE
          15'h100: path_addr <= d2;    // PATH_ADDR
          15'h104: path_size <= d2;    // PATH_SIZE
          15'h108: p_scale <= d2;      // PATH_SCALE
          15'h10C: p_bias <= d2;       // PATH_BIAS
          15'h120: grad_type <= d2;    // GRAD_TYPE
          15'h138: spread <= d2;       // GRAD_SPREAD
          15'h1C0: begin               // CRAMP_COUNT
            ramp_n <= d2;
            ramp_dirty <= 1'b1;
          end
          15'h1E8: image_en <= d2[0];  // IMAGE_EN
          15'h1F0: mask_addr <= d2;    // MASK_ADDR
          15'h1F4: mask_stride <= d2;  // MASK_STRIDE
          15'h1F8: mask_en <= d2[0];   // MASK_EN
          15'h1FC: mask_bits <= d2;    // MASK_BITS
          15'h204: ebuf_addr <= d2;    // TILE_LIST_ADDR
          15'h210: aa <= d2;           // AA_SAMPLES
          15'h224: pixbits <= d2;      // SURF_PIXBITS
          15'h228: pixshift <= d2;     // SURF_PIXSHIFT
          15'h22C: samples <= d2;      // SURF_SAMPLES
          15'h230: xform_en <= d2[0];  // COLOR_XFORM_EN
          15'h254: begin               // RAMP_PREMULT
            ramp_pre <= d2[0];
            ramp_dirty <= 1'b1;
          end
          15'h270: cov_addr <= d2;      // COV_ADDR
          15'h274: sinkr <= d2[0];      // RASTER_SINK
          15'h300: p_cyc <= d2;         // PERF_CYCLES
          15'h304: p_edge <= d2;        // PERF_EDGES
          15'h308: p_hit <= d2;         // PERF_CACHE_HIT
          15'h30C: p_miss <= d2;        // PERF_CACHE_MISS
          15'h310: cache_en <= !d2[0];  // debug: texture cache off
          default: ;
        endcase
    end

  assign irq = |(irq_st & irq_en);

  // ---- converted registers ----------------------------------------------------------------------
  // Stage 2 -> register: fixed-point values, texture units.  Address 0x1000 + unit * 0x400.
  localparam logic [31:0] XR = 32'd16384;
  wire       t_w = v2 && a2[14:11] == 4'd2, tu = a2[10];  // write to a texture unit; its number
  wire [9:0] to = a2[9:0];
  wire [3:0] tl = to[7:4];  // mip level

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      solid_raw <= '{r: '0, g: '0, b: '0, a: ONE};
      xf_s <= '0;
      xf_b <= '0;
      gm <= '0;
      g_rho <= '0;
      g_fx <= '0;
      g_fy <= '0;
      g_d <= '0;
      for (int u = 0; u < 2; u++) begin
        tcfg[u] <= '0;
        tcfg[u].levels <= 4'd1;
        tm[u] <= '0;
        tfill_raw[u] <= '0;
        tlvl[u] <= '0;
        tm[u][0] <= (MF+29)'(1) << MF;
        tm[u][4] <= (MF+29)'(1) << MF;
        tm[u][8] <= (MF+29)'(1) << MF;
      end
    end else if (v2) begin
      unique case (a2) inside
        15'h0A0:  // FILL_COLOR
          solid_raw <= '{r: pack2c(d2[31:24]), g: pack2c(d2[23:16]), b: pack2c(d2[15:8]),
              a: pack2c(d2[7:0])};
        15'h214:           solid_raw.r <= chan_t'(x2);                    // FILL_COLOR_R_F
        15'h218:           solid_raw.g <= chan_t'(x2);                    // FILL_COLOR_G_F
        15'h21C:           solid_raw.b <= chan_t'(x2);                    // FILL_COLOR_B_F
        15'h220:           solid_raw.a <= chan_t'(x2);                    // FILL_COLOR_A_F
        [15'h234:15'h243]: xf_s[2'((a2 - 15'h234) >> 2)] <= 24'(x2);      // COLOR_XFORM_0..3
        [15'h244:15'h253]: xf_b[2'((a2 - 15'h244) >> 2)] <= (CF+2)'(x2);  // COLOR_XFORM_4..7
        15'h124:           gm[0] <= (MF+29)'(x2);                         // GRAD_GX
        15'h128:           gm[1] <= (MF+29)'(x2);                         // GRAD_GY
        15'h12C:           gm[2] <= (MF+29)'(x2);                         // GRAD_G0
        15'h13C:           gm[3] <= (MF+29)'(x2);                         // GRAD_GHX
        15'h1C4:           gm[4] <= (MF+29)'(x2);                         // GRAD_GHY
        15'h1C8:           gm[5] <= (MF+29)'(x2);                         // GRAD_GH0
        15'h130:           g_rho <= 32'(x2);                              // GRAD_RHO
        15'h134:           g_d <= (RF+11)'(x2);                           // GRAD_D
        15'h1CC:           g_fx <= (RF+2)'(x2);                           // GRAD_FX
        15'h1D0:           g_fy <= (RF+2)'(x2);                           // GRAD_FY
        default: ;
      endcase
      if (t_w) begin
        unique case (to) inside
          10'h000: begin  // TEX_PIXBITS
            tcfg[tu].fmt.rb <= d2[3:0];
            tcfg[tu].fmt.gb <= d2[7:4];
            tcfg[tu].fmt.bb <= d2[11:8];
            tcfg[tu].fmt.ab <= d2[15:12];
            tcfg[tu].fmt.lb <= d2[19:16];
            tcfg[tu].fmt.l2bpp <= d2[22:20];
            tcfg[tu].fmt.cs <= d2[26:24];
          end
          10'h004: begin  // TEX_PIXSHIFT
            tcfg[tu].fmt.rs <= d2[4:0];
            tcfg[tu].fmt.gs <= d2[12:8];
            tcfg[tu].fmt.bs <= d2[20:16];
            tcfg[tu].fmt.as <= d2[28:24];
          end
          10'h008: tcfg[tu].orgx <= d2;          // TEX_ORG_X
          10'h010: tcfg[tu].tiling <= d2[1:0];   // TEX_TILING
          10'h014: tcfg[tu].quality <= d2[1:0];  // TEX_QUALITY
          10'h018:                               // TEX_LEVELS
            tcfg[tu].levels <= $signed(d2) < 1 ? 4'd1 : d2 > 32'(MAX_MIP) ? 4'(MAX_MIP) : d2[3:0];
          [10'h020:10'h043]: tm[tu][4'((to - 10'h020) >> 2)] <= (MF+29)'(x2);  // TEX_MATRIX
          10'h044:           tcfg[tu].proj <= d2[0];                           // TEX_PROJ
          10'h048:           tfill_raw[tu].r <= chan_t'(x2);                   // TEX_FILL: r g b a
          10'h04C:           tfill_raw[tu].g <= chan_t'(x2);
          10'h050:           tfill_raw[tu].b <= chan_t'(x2);
          10'h054:           tfill_raw[tu].a <= chan_t'(x2);
          default: ;
        endcase
        // TEX_LV: address, stride, width, height of a mip level
        if (to[9:8] == 2'd1 && tl < 4'(MAX_MIP))
          unique case (to[3:2])
            2'd0:    tlvl[tu][tl].addr <= d2;
            2'd1:    tlvl[tu][tl].stride <= d2;
            2'd2:    tlvl[tu][tl].w <= d2[XW-1:0];
            default: tlvl[tu][tl].h <= d2[XW-1:0];
          endcase
      end
    end

  // ---- scissor rectangles: stored as clamped corners --------------------------------------------
  // 0x600: all rectangles, 0x040: rectangle 0
  wire         s_w = v2 && ((a2 >= 15'h600 && a2 < 15'h800) || (a2 >= 15'h040 && a2 < 15'h050));
  wire [4:0]   sn = a2[10:9] == 2'b11 ? a2[8:4] : 5'd0;  // rectangle
  logic [31:0] s_pos [64], s_len [64];                   // {rect, axis}
  wire [5:0]   si = {sn, a2[2]};                         // {rectangle, axis}
  // corner and size after this write
  wire signed [33:0] pos = 34'($signed(a2[3] ? s_pos[si] : d2)),
      len = 34'($signed(a2[3] ? d2 : s_len[si]));
  // Clamp to 0..16384.
  function automatic logic [XW-1:0] cl(input logic signed [33:0] v);
    return v < 0 ? '0 : v > $signed(34'(XR)) ? XW'(XR) : XW'(v);
  endfunction

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      rect <= '0;
      for (int k = 0; k < 64; k++) begin
        s_pos[k] <= '0;
        s_len[k] <= '0;
      end
    end else if (s_w) begin
      if (a2[3]) s_len[si] <= d2;
      else s_pos[si] <= d2;
      rect[sn][{1'b0, a2[2]}] <= cl(pos);
      rect[sn][{1'b1, a2[2]}] <= len <= 0 ? '0 : cl(pos + len);
    end

  // ---- decoded configuration --------------------------------------------------------------------
  // Values out of range behave as in the C core.
  always_comb begin
    cfg = '0;
    cfg.w = surf_w > 32'(MAX_DIM) ? XW'(MAX_DIM) : XW'(surf_w);
    cfg.h = surf_h > 32'(MAX_DIM) ? XW'(MAX_DIM) : XW'(surf_h);
    cfg.surf_addr = surf_addr;
    cfg.surf_stride = surf_stride;
    cfg.sfmt = fmt_decode(pixbits, pixshift);
    cfg.sink = sinkr;
    cfg.even_odd = fill_rule == 32'd1;
    cfg.blend = blend < 32'd10 ? blend_e'(blend[3:0]) : BL_OTHER;
    cfg.sc_en = sc_en;
    cfg.sc_n = sc_count > 32'd32 ? 6'd32 : 6'(sc_count);
    if (samples == 32'd32) begin
      cfg.ns = 6'd32;
      cfg.pat = 2'd2;
      cfg.smp_n = 6'd32;
      cfg.smp_r = (VF+1)'(SMP_MS32_R);
    end else if (samples == 32'd4) begin
      cfg.ns = 6'd4;
      cfg.pat = 2'd1;
      cfg.smp_n = 6'd4;
      cfg.smp_r = (VF+1)'(SMP_MS4_R);
    end else begin
      cfg.ns = 6'd1;
      if (aa == 32'd0) begin
        cfg.pat = 2'd0;
        cfg.smp_n = 6'd1;
        cfg.smp_r = '0;
      end else if (aa == 32'd1) begin
        cfg.pat = 2'd1;
        cfg.smp_n = 6'd8;
        cfg.smp_r = (VF+1)'(SMP_FASTER_R);
      end else begin
        cfg.pat = 2'd3;
        cfg.smp_n = 6'd32;
        cfg.smp_r = (VF+1)'(SMP_BETTER_R);
      end
    end
    cfg.mask_en = mask_en;
    cfg.mask_l2 = mask_bits == 32'd1 ? 2'd0 : mask_bits == 32'd4 ? 2'd2 : 2'd3;
    cfg.mask_addr = mask_addr;
    cfg.mask_stride = mask_stride;
    cfg.path_addr = path_addr;
    cfg.path_words = path_size[31:2];
    cfg.cov_addr = cov_addr;
    cfg.ebuf_addr = ebuf_addr;
    cfg.xform_en = xform_en;
    cfg.image_en = image_en;
    cfg.image_mode = imode_e'(image_mode[1:0]);
    cfg.paint = paint_e'(grad_type[1:0]);
    cfg.spread = spread[1:0];
    cfg.ramp_pre = ramp_pre;
    cfg.ramp_n = $signed(ramp_n) < 2 ? 9'd2 : ramp_n > 32'(MAX_STOPS) ? 9'(MAX_STOPS) : 9'(ramp_n);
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
    unique case ({2'b00, ic[10:0], 2'b00})
      15'h060, 15'h070, 15'h108, 15'h220: rv = 32'h3F80_0000;
      15'h1020, 15'h1030, 15'h1040, 15'h1420, 15'h1430, 15'h1440: rv = 32'h3F80_0000;
      15'h054, 15'h088, 15'h22C, 15'h1018, 15'h1418: rv = 32'd1;
      15'h1C0, 15'h210: rv = 32'd2;
      15'h1FC: rv = 32'd8;          // MASK_BITS
      15'h224: rv = 32'h0150_8888;  // SURF_PIXBITS
      15'h228: rv = 32'h0008_1018;  // SURF_PIXSHIFT
      default: rv = '0;
    endcase

  logic [31:0] sq;   // data that does not come from the SRAM
  logic        sel;  // 1: sq, 0: SRAM
  assign reg_we = !init_done || (wr_v && wr_r && wr_a[14:13] == 0);
  assign reg_wa = !init_done ? ic[10:0] : wr_a[12:2];
  assign reg_wd = !init_done ? rv : wr_d;
  assign reg_re = rd_v;
  assign reg_ra = rd_a[12:2];

  always_ff @(posedge clk)
    if (rd_v) begin
      sel <= 1'b1;
      unique case (rd_a)
        // STATUS; the error bits belong to the last operation and are 0 while one is running
        15'h004: sq <= {st_err && !busy, st_bus && !busy, 27'd0, busy, busy, !busy};
        15'h008: sq <= irq_st;         // IRQ_STATUS
        15'h00C: sq <= irq_en;         // IRQ_ENABLE
        15'h014: sq <= 32'h0001_0100;  // VERSION
        15'h300: sq <= p_cyc;          // PERF_CYCLES
        15'h304: sq <= p_edge;         // PERF_EDGES
        15'h308: sq <= p_hit;          // PERF_CACHE_HIT
        15'h30C: sq <= p_miss;         // PERF_CACHE_MISS
        default:                       // written in this very clock: the new value
          if (rd_a[14:13] != 0) sq <= '0;
          else begin
            sq <= wr_d;
            sel <= reg_we && reg_wa == reg_ra;
          end
      endcase
    end

  assign rd_d = sel ? sq : reg_rd;
endmodule
