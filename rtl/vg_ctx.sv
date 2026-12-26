//==================================================================================================
// File    : vg_ctx.sv
// Project : Tessara-VG
// Module  : vg_ctx
// Purpose : Copies of the configuration, one for each part of the core that works on an operation
// Used by : vg_core
// C model : none
//
// Software writes the registers of the next operation while this one is drawn.  So an operation
// takes its configuration along: vg_ctl gives ld_f when the front part starts and ld_b when the
// back part starts.  Each copy holds only what its user needs.
//
// A copy changes two clocks after its ld and settles for four more before its user starts (LAT in
// vg_ctl), so the paths from here may take four clocks, like those from the registers.
//==================================================================================================

module vg_ctx
  import vg_pkg::*;
#(
  parameter  int NT = 2,                       // tilers
  localparam int TW = NT > 1 ? $clog2(NT) : 1
) (
  // clock
  input  logic             clk,
  // registers
  input  state_t           r,
  // copy them
  input  logic             ld_f,  // for vg_fe and tiler ft
  input  logic    [TW-1:0] ft,
  input  logic             ld_b,  // for the back part
  // copies
  output fe_cfg_t          f,     // vg_fe
  output draw_t   [NT-1:0] t,     // tilers
  output state_t           b      // back part
);

  typedef struct packed {  // what vg_tiler needs of draw_t
    logic [5:0]  ns;
    logic        sink;
    logic [1:0]  pat;
    logic [5:0]  smp_n;
    logic [VF:0] smp_r;
    logic [31:0] ebuf_addr;
  } til_cfg_t;

  // ---- front part -------------------------------------------------------------------------------
  fe_cfg_t           cf;
  til_cfg_t          ct;
  til_cfg_t [NT-1:0] ct_q;
  assign cf = '{
          path_addr: r.cfg.path_addr,
          path_words: r.cfg.path_words,
          w: r.cfg.w,
          h: r.cfg.h,
          mtx: r.mtx,
          scale: r.p_scale,
          bias: r.p_bias
      };
  assign ct = '{
          ns: r.cfg.ns,
          sink: r.cfg.sink,
          pat: r.cfg.pat,
          smp_n: r.cfg.smp_n,
          smp_r: r.cfg.smp_r,
          ebuf_addr: r.cfg.ebuf_addr
      };

  vg_copy #(
    .W($bits(fe_cfg_t))
  ) u_fe (
    .clk,
    .ld(ld_f),
    .d (cf),
    .q (f)
  );
  for (genvar i = 0; i < NT; i++) begin : g_til
    vg_copy #(
      .W($bits(til_cfg_t))
    ) u_til (
      .clk,
      .ld(ld_f && ft == TW'(i)),
      .d (ct),
      .q (ct_q[i])
    );
  end

  // ---- back part, one copy for each unit --------------------------------------------------------
  localparam int GRAD_W = $bits(r.gm) + $bits(r.g_rho) + 2 * $bits(r.g_fx) + $bits(r.g_d);
  localparam int COL_W  = $bits(col_t) + $bits(r.xf_s) + $bits(r.xf_b);
  localparam int TEX_W  = $bits(tex_t) + $bits(r.tm) / 2 + $bits(col_t);
  localparam int LV_W   = MAX_MIP * $bits(level_t);
  state_t cb;
  vg_copy #(
    .W($bits(draw_t))
  ) u_cfg (
    .clk,
    .ld(ld_b),
    .d (r.cfg),
    .q (cb.cfg)
  );
  vg_copy #(
    .W($bits(r.rect))
  ) u_rect (
    .clk,
    .ld(ld_b),
    .d (r.rect),
    .q (cb.rect)
  );
  vg_copy #(
    .W(GRAD_W)
  ) u_grad (
    .clk,
    .ld(ld_b),
    .d ({r.gm, r.g_rho, r.g_fx, r.g_fy, r.g_d}),
    .q ({cb.gm, cb.g_rho, cb.g_fx, cb.g_fy, cb.g_d})
  );
  vg_copy #(
    .W(COL_W)
  ) u_col (
    .clk,
    .ld(ld_b),
    .d ({r.solid_raw, r.xf_s, r.xf_b}),
    .q ({cb.solid_raw, cb.xf_s, cb.xf_b})
  );
  for (genvar u = 0; u < 2; u++) begin : g_tex
    vg_copy #(
      .W(TEX_W)
    ) u_tex (
      .clk,
      .ld(ld_b),
      .d ({r.tcfg[u], r.tm[u], r.tfill_raw[u]}),
      .q ({cb.tcfg[u], cb.tm[u], cb.tfill_raw[u]})
    );
    vg_copy #(
      .W(LV_W)
    ) u_lvl (
      .clk,
      .ld(ld_b),
      .d (r.tlvl[u]),
      .q (cb.tlvl[u])
    );
  end
  vg_copy #(
    .W(1)
  ) u_on (
    .clk,
    .ld(ld_b),
    .d (r.cache_en),
    .q (cb.cache_en)
  );
  assign cb.mtx     = '0;
  assign cb.p_scale = '0;
  assign cb.p_bias  = '0;

  // Fields that a part doesn't use are 0, so no flip-flops are left for them.
  always_comb begin
    for (int i = 0; i < NT; i++) begin
      t[i]           = '0;
      t[i].ns        = ct_q[i].ns;
      t[i].sink      = ct_q[i].sink;
      t[i].pat       = ct_q[i].pat;
      t[i].smp_n     = ct_q[i].smp_n;
      t[i].smp_r     = ct_q[i].smp_r;
      t[i].ebuf_addr = ct_q[i].ebuf_addr;
    end
    b                = cb;
    b.cfg.path_addr  = '0;
    b.cfg.path_words = '0;
    b.cfg.ebuf_addr  = '0;
  end
endmodule
