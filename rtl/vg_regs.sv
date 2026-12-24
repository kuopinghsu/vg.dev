// vg_regs.sv - register file (map: sw/driver/vg_reg.h).
//
// Floating-point registers are converted to the fixed-point formats of the core while
// they are written, by one converter in the write path; a draw starts without a
// conversion pass.  Registers must not be written while the core is busy.
module vg_regs import vg_pkg::*; (
  input  logic clk, rst_n,
  input  logic wr_v, output logic wr_r, input logic [14:0] wr_a, input logic [31:0] wr_d,
  input  logic [14:0] rd_a, output logic [31:0] rd_d,        // one clock
  output logic init_done,                                    // low for 2048 clocks after reset
  // decoded state
  output draw_t cfg, output logic [5:0][31:0] mtx, output logic [31:0] p_scale, p_bias,
  output logic [31:0][3:0][XW-1:0] rect,
  output logic signed [5:0][MF+28:0] gm, output logic signed [31:0] g_rho, output logic signed [RF+1:0] g_fx, g_fy, output logic signed [RF+10:0] g_d,
  output col_t solid_raw, output logic signed [3:0][23:0] xf_s, output logic signed [3:0][CF+1:0] xf_b,
  output tex_t [1:0] tcfg, output level_t [1:0][MAX_MIP-1:0] tlvl, output logic signed [1:0][8:0][MF+28:0] tm, output col_t [1:0] tfill_raw,
  output logic rw_we, output logic [8:0] rw_n, output logic [2:0] rw_k, output logic [32:0] rw_d,
  output logic ramp_dirty, input logic ramp_done,
  output logic cache_en,
  output logic go_path, go_clear, go_resolve,                // one-clock commands
  input  logic busy, done, input logic err, input logic [31:0] n_edges, input logic [3:0] n_hit, n_miss,
  output logic irq);

  // ---- write pipeline: 1 take, 2 convert, 3 store --------------------------------------------------
  logic v1, v2;
  logic [14:0] a1, a2;
  logic [31:0] d1, d2;
  logic signed [63:0] x1, x2;                                // fixed-point value
  logic [2:0] pk;                                            // packed ramp colour: components left
  assign wr_r = init_done && pk == 0 && !(v1 && is_crc(a1)) && !(v2 && is_crc(a2));
  function automatic logic is_crc(input logic [14:0] a);     // CRAMP_COLOR(n)
    return a >= 15'h140 && a < 15'h1C0 && a[2];
  endfunction
  always_comb begin
    logic [9:0] o;
    o = a1[9:0];
    x1 = '0;
    if (a1[14:11] == 4'd2) begin                             // 0x1000: texture units
      if (o >= 10'h020 && o < 10'h044) x1 = satw(128'(f2x(d1, MF)), o == 10'h028 || o == 10'h034 || o == 10'h040 ? MF + 29 : MF + 15);
      else x1 = 64'(clamp1(f2x(d1, CF)));
    end else unique case (a1) inside
      15'h124, 15'h128, 15'h13C, 15'h1C4: x1 = satw(128'(f2x(d1, MF)), MF + 15);
      15'h12C, 15'h1C8:                   x1 = satw(128'(f2x(d1, MF)), MF + 29);
      15'h130:                            x1 = satw(128'(f2x(d1, GF)), 32);
      15'h134:                            x1 = satw(128'(f2x(d1, RF)), RF + 11);
      15'h1CC, 15'h1D0:                   x1 = satw(128'(f2x(d1, RF)), RF + 2);
      [15'h214:15'h223]:                  x1 = 64'(clamp1(f2x(d1, CF)));
      [15'h234:15'h243]:                  x1 = satw(128'(f2x(d1, 16)), 24);
      [15'h244:15'h253]:                  x1 = satw(128'(f2x(d1, CF)), CF + 2);
      default: ;
    endcase
  end
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin v1 <= 1'b0; v2 <= 1'b0; pk <= '0; end
    else begin
      v1 <= wr_v && wr_r; v2 <= v1;
      if (v2 && is_crc(a2)) pk <= 3'd4; else if (pk != 0) pk <= pk - 1'b1;
    end
  logic [31:0] pk_d;
  logic [3:0] pk_n;
  always_ff @(posedge clk) begin
    a1 <= wr_a; d1 <= wr_d;
    a2 <= a1; d2 <= d1; x2 <= x1;
    if (v2) begin pk_d <= d2; pk_n <= 4'((a2 - 15'h140) >> 3); end
  end

  // ---- ramp stops go to the table in vg_ramp ---------------------------------------------------------
  wire [14:0] ro = a2 - 15'h2000, co = a2 - 15'h140;
  wire w_stop = v2 && a2 >= 15'h2000, w_cro = v2 && a2 >= 15'h140 && a2 < 15'h1C0 && !a2[2];
  always_comb begin
    rw_we = (w_stop && ro[4:2] < 3'd5 && ro[14:5] < 10'(MAX_STOPS)) || w_cro || pk != 0;
    rw_n = pk != 0 ? 9'(pk_n) : w_stop ? ro[13:5] : 9'(co[6:3]);
    rw_k = pk != 0 ? 3'd5 - pk : w_stop ? ro[4:2] : 3'd0;    // components in the order r g b a
    rw_d = pk != 0 ? {1'b1, 24'd0, pk_d[8 * 5'(pk - 3'd1) +: 8]} : {1'b0, d2};
  end

  // ---- plain registers ------------------------------------------------------------------------------------
  logic [31:0] surf_addr, surf_stride, surf_w, surf_h, pixbits, pixshift, samples, aa, fill_rule, blend, sc_count;
  logic [31:0] mask_addr, mask_stride, mask_bits, path_addr, path_size, grad_type, spread, ramp_n, image_mode, cov_addr, ebuf_addr;
  logic sc_en, sinkr, mask_en, xform_en, image_en, ramp_pre;
  logic [31:0] irq_st, irq_en, p_cyc, p_edge, p_hit, p_miss;
  logic st_err;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      surf_addr <= '0; surf_stride <= '0; surf_w <= '0; surf_h <= '0; pixbits <= 32'h0150_8888; pixshift <= 32'h0008_1018; samples <= 32'd1; aa <= 32'd2;
      fill_rule <= '0; blend <= 32'd1; sc_count <= 32'd1; sc_en <= 1'b0; sinkr <= 1'b0; mask_addr <= '0; mask_stride <= '0; mask_bits <= 32'd8; mask_en <= 1'b0;
      path_addr <= '0; path_size <= '0; grad_type <= '0; spread <= '0; ramp_n <= 32'd2; ramp_pre <= 1'b0; image_mode <= '0; image_en <= 1'b0; cov_addr <= '0; ebuf_addr <= '0;
      xform_en <= 1'b0; mtx <= {32'd0, 32'h3F80_0000, 32'd0, 32'd0, 32'd0, 32'h3F80_0000}; p_scale <= 32'h3F80_0000; p_bias <= '0;
      irq_st <= '0; irq_en <= '0; p_cyc <= '0; p_edge <= '0; p_hit <= '0; p_miss <= '0; st_err <= 1'b0; ramp_dirty <= 1'b1; cache_en <= 1'b1;
      go_path <= 1'b0; go_clear <= 1'b0; go_resolve <= 1'b0;
    end else begin
      go_path <= 1'b0; go_clear <= 1'b0; go_resolve <= 1'b0;
      if (busy) p_cyc <= p_cyc + 1'b1;
      p_hit <= p_hit + 32'(n_hit); p_miss <= p_miss + 32'(n_miss);
      if (done) begin p_edge <= p_edge + n_edges; st_err <= err; irq_st <= irq_st | {err, 28'd0, 3'b111}; end
      if (ramp_done) ramp_dirty <= 1'b0;
      if (rw_we) ramp_dirty <= 1'b1;
      if (v2) unique case (a2)
        15'h000: begin go_clear <= d2[3]; go_path <= d2[0] && !d2[3]; end
        15'h110: go_path <= d2[0];
        15'h278: go_resolve <= 1'b1;
        15'h008: irq_st <= irq_st & ~d2;
        15'h00C: irq_en <= d2;
        15'h020: surf_addr <= d2;
        15'h024: surf_stride <= d2;
        15'h028: surf_w <= d2;
        15'h02C: surf_h <= d2;
        15'h050: sc_en <= d2[0];
        15'h054: sc_count <= d2;
        15'h060: mtx[0] <= d2;
        15'h064: mtx[1] <= d2;
        15'h068: mtx[2] <= d2;
        15'h06C: mtx[3] <= d2;
        15'h070: mtx[4] <= d2;
        15'h074: mtx[5] <= d2;
        15'h080: fill_rule <= d2;
        15'h088: blend <= d2;
        15'h08C: image_mode <= d2;
        15'h100: path_addr <= d2;
        15'h104: path_size <= d2;
        15'h108: p_scale <= d2;
        15'h10C: p_bias <= d2;
        15'h120: grad_type <= d2;
        15'h138: spread <= d2;
        15'h1C0: begin ramp_n <= d2; ramp_dirty <= 1'b1; end
        15'h1E8: image_en <= d2[0];
        15'h1F0: mask_addr <= d2;
        15'h1F4: mask_stride <= d2;
        15'h1F8: mask_en <= d2[0];
        15'h1FC: mask_bits <= d2;
        15'h204: ebuf_addr <= d2;
        15'h210: aa <= d2;
        15'h224: pixbits <= d2;
        15'h228: pixshift <= d2;
        15'h22C: samples <= d2;
        15'h230: xform_en <= d2[0];
        15'h254: begin ramp_pre <= d2[0]; ramp_dirty <= 1'b1; end
        15'h270: cov_addr <= d2;
        15'h274: sinkr <= d2[0];
        15'h300: p_cyc <= d2;
        15'h304: p_edge <= d2;
        15'h308: p_hit <= d2;
        15'h30C: p_miss <= d2;
        15'h310: cache_en <= !d2[0];
        default: ;
      endcase
    end
  assign irq = |(irq_st & irq_en);

  // ---- converted registers ------------------------------------------------------------------------------------
  localparam logic [31:0] XR = 32'd16384;
  wire t_w = v2 && a2[14:11] == 4'd2, tu = a2[10];
  wire [9:0] to = a2[9:0];
  wire [3:0] tl = to[7:4];
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      solid_raw <= '{r: '0, g: '0, b: '0, a: ONE}; xf_s <= '0; xf_b <= '0; gm <= '0; g_rho <= '0; g_fx <= '0; g_fy <= '0; g_d <= '0;
      for (int u = 0; u < 2; u++) begin
        tcfg[u] <= '0; tcfg[u].levels <= 4'd1; tm[u] <= '0; tfill_raw[u] <= '0; tlvl[u] <= '0;
        tm[u][0] <= (MF+29)'(1) << MF; tm[u][4] <= (MF+29)'(1) << MF; tm[u][8] <= (MF+29)'(1) << MF;
      end
    end else if (v2) begin
      unique case (a2) inside
        15'h0A0: solid_raw <= '{r: pack2c(d2[31:24]), g: pack2c(d2[23:16]), b: pack2c(d2[15:8]), a: pack2c(d2[7:0])};
        15'h214: solid_raw.r <= chan_t'(x2);
        15'h218: solid_raw.g <= chan_t'(x2);
        15'h21C: solid_raw.b <= chan_t'(x2);
        15'h220: solid_raw.a <= chan_t'(x2);
        [15'h234:15'h243]: xf_s[2'((a2 - 15'h234) >> 2)] <= 24'(x2);
        [15'h244:15'h253]: xf_b[2'((a2 - 15'h244) >> 2)] <= (CF+2)'(x2);
        15'h124: gm[0] <= (MF+29)'(x2);
        15'h128: gm[1] <= (MF+29)'(x2);
        15'h12C: gm[2] <= (MF+29)'(x2);
        15'h13C: gm[3] <= (MF+29)'(x2);
        15'h1C4: gm[4] <= (MF+29)'(x2);
        15'h1C8: gm[5] <= (MF+29)'(x2);
        15'h130: g_rho <= 32'(x2);
        15'h134: g_d <= (RF+11)'(x2);
        15'h1CC: g_fx <= (RF+2)'(x2);
        15'h1D0: g_fy <= (RF+2)'(x2);
        default: ;
      endcase
      if (t_w) begin
        unique case (to) inside
          10'h000: begin
            tcfg[tu].fmt.rb <= d2[3:0]; tcfg[tu].fmt.gb <= d2[7:4]; tcfg[tu].fmt.bb <= d2[11:8]; tcfg[tu].fmt.ab <= d2[15:12];
            tcfg[tu].fmt.lb <= d2[19:16]; tcfg[tu].fmt.l2bpp <= d2[22:20]; tcfg[tu].fmt.cs <= d2[26:24];
          end
          10'h004: begin tcfg[tu].fmt.rs <= d2[4:0]; tcfg[tu].fmt.gs <= d2[12:8]; tcfg[tu].fmt.bs <= d2[20:16]; tcfg[tu].fmt.as <= d2[28:24]; end
          10'h008: tcfg[tu].orgx <= d2;
          10'h010: tcfg[tu].tiling <= d2[1:0];
          10'h014: tcfg[tu].quality <= d2[1:0];
          10'h018: tcfg[tu].levels <= $signed(d2) < 1 ? 4'd1 : d2 > 32'(MAX_MIP) ? 4'(MAX_MIP) : d2[3:0];
          [10'h020:10'h043]: tm[tu][4'((to - 10'h020) >> 2)] <= (MF+29)'(x2);
          10'h044: tcfg[tu].proj <= d2[0];
          10'h048: tfill_raw[tu].r <= chan_t'(x2);
          10'h04C: tfill_raw[tu].g <= chan_t'(x2);
          10'h050: tfill_raw[tu].b <= chan_t'(x2);
          10'h054: tfill_raw[tu].a <= chan_t'(x2);
          default: ;
        endcase
        if (to[9:8] == 2'd1 && tl < 4'(MAX_MIP))
          unique case (to[3:2])
            2'd0: tlvl[tu][tl].addr   <= d2;
            2'd1: tlvl[tu][tl].stride <= d2;
            2'd2: tlvl[tu][tl].w      <= d2[XW-1:0];
            default: tlvl[tu][tl].h   <= d2[XW-1:0];
          endcase
      end
    end

  // ---- scissor rectangles: stored as clamped corners -------------------------------------------------------------
  wire s_w = v2 && ((a2 >= 15'h600 && a2 < 15'h800) || (a2 >= 15'h040 && a2 < 15'h050));
  wire [4:0] sn = a2[10:9] == 2'b11 ? a2[8:4] : 5'd0;
  logic [31:0] s_pos [64], s_len [64];                       // {rect, axis}
  wire [5:0]  si = {sn, a2[2]};
  wire signed [33:0] pos = 34'($signed(a2[3] ? s_pos[si] : d2)), len = 34'($signed(a2[3] ? d2 : s_len[si]));
  function automatic logic [XW-1:0] cl(input logic signed [33:0] v);
    return v < 0 ? '0 : v > $signed(34'(XR)) ? XW'(XR) : XW'(v);
  endfunction
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin rect <= '0; for (int k = 0; k < 64; k++) begin s_pos[k] <= '0; s_len[k] <= '0; end end
    else if (s_w) begin
      if (a2[3]) s_len[si] <= d2; else s_pos[si] <= d2;
      rect[sn][{1'b0, a2[2]}] <= cl(pos);
      rect[sn][{1'b1, a2[2]}] <= len <= 0 ? '0 : cl(pos + len);
    end

  // ---- decoded configuration --------------------------------------------------------------------------------------------
  always_comb begin
    cfg = '0;
    cfg.w = surf_w > 32'(MAX_DIM) ? XW'(MAX_DIM) : XW'(surf_w); cfg.h = surf_h > 32'(MAX_DIM) ? XW'(MAX_DIM) : XW'(surf_h);
    cfg.surf_addr = surf_addr; cfg.surf_stride = surf_stride;
    cfg.sfmt = fmt_decode(pixbits, pixshift);
    cfg.sink = sinkr; cfg.even_odd = fill_rule == 32'd1;
    cfg.blend = blend < 32'd10 ? blend_e'(blend[3:0]) : BL_OTHER;
    cfg.sc_en = sc_en; cfg.sc_n = sc_count > 32'd32 ? 6'd32 : 6'(sc_count);
    if (samples == 32'd32)     begin cfg.ns = 6'd32; cfg.pat = 2'd2; cfg.smp_n = 6'd32; cfg.smp_r = (VF+1)'(SMP_MS32_R); end
    else if (samples == 32'd4) begin cfg.ns = 6'd4;  cfg.pat = 2'd1; cfg.smp_n = 6'd4;  cfg.smp_r = (VF+1)'(SMP_MS4_R); end
    else begin
      cfg.ns = 6'd1;
      if (aa == 32'd0)      begin cfg.pat = 2'd0; cfg.smp_n = 6'd1; cfg.smp_r = '0; end
      else if (aa == 32'd1) begin cfg.pat = 2'd1; cfg.smp_n = 6'd8; cfg.smp_r = (VF+1)'(SMP_FASTER_R); end
      else                  begin cfg.pat = 2'd3; cfg.smp_n = 6'd32; cfg.smp_r = (VF+1)'(SMP_BETTER_R); end
    end
    cfg.mask_en = mask_en; cfg.mask_l2 = mask_bits == 32'd1 ? 2'd0 : mask_bits == 32'd4 ? 2'd2 : 2'd3;
    cfg.mask_addr = mask_addr; cfg.mask_stride = mask_stride;
    cfg.path_addr = path_addr; cfg.path_words = path_size[31:2]; cfg.cov_addr = cov_addr; cfg.ebuf_addr = ebuf_addr;
    cfg.xform_en = xform_en; cfg.image_en = image_en; cfg.image_mode = imode_e'(image_mode[1:0]);
    cfg.paint = paint_e'(grad_type[1:0]); cfg.spread = spread[1:0]; cfg.ramp_pre = ramp_pre;
    cfg.ramp_n = $signed(ramp_n) < 2 ? 9'd2 : ramp_n > 32'(MAX_STOPS) ? 9'(MAX_STOPS) : 9'(ramp_n);
  end

  // ---- read back: a copy of what was written, status and counters -----------------------------------------------------------
  // The copy is a RAM without reset: after reset a counter writes the reset values.
  logic [31:0] copy [2048];
  logic [11:0] ic;
  logic [31:0] rv;
  assign init_done = ic[11];
  always_ff @(posedge clk or negedge rst_n) if (!rst_n) ic <= '0; else if (!init_done) ic <= ic + 1'b1;
  always_comb
    unique case ({2'b00, ic[10:0], 2'b00})
      15'h060, 15'h070, 15'h108, 15'h220: rv = 32'h3F80_0000;
      15'h1020, 15'h1030, 15'h1040, 15'h1420, 15'h1430, 15'h1440: rv = 32'h3F80_0000;
      15'h054, 15'h088, 15'h22C, 15'h1018, 15'h1418: rv = 32'd1;
      15'h1C0, 15'h210: rv = 32'd2;
      15'h1FC: rv = 32'd8;
      15'h224: rv = 32'h0150_8888;
      15'h228: rv = 32'h0008_1018;
      default: rv = '0;
    endcase
  logic [31:0] cq, sq;
  logic sel;
  always_ff @(posedge clk) begin
    if (!init_done) copy[ic[10:0]] <= rv;
    else if (wr_v && wr_r && wr_a[14:13] == 0) copy[wr_a[12:2]] <= wr_d;
    cq <= copy[rd_a[12:2]];
    sel <= 1'b1;
    unique case (rd_a)
      15'h004: sq <= {st_err, 28'd0, busy, busy, !busy};
      15'h008: sq <= irq_st;
      15'h00C: sq <= irq_en;
      15'h014: sq <= 32'h0001_0100;
      15'h300: sq <= p_cyc;
      15'h304: sq <= p_edge;
      15'h308: sq <= p_hit;
      15'h30C: sq <= p_miss;
      default: begin sq <= '0; sel <= rd_a[14:13] != 0; end
    endcase
  end
  assign rd_d = sel ? sq : cq;
endmodule
