//==================================================================================================
// File    : vg_ctl.sv
// Project : Tessara-VG
// Module  : vg_ctl
// Purpose : Control: order of the operations, start and end, errors
// Used by : vg_core
// C model : none; the C core does one operation after the other
//
// An operation has two parts.  The front part (vg_fe and one vg_tiler) reads the path and sorts its
// edges, the back part (all other units) draws.  The front part of an operation may run while the
// back part of the one before is still busy.  A resolve has no front part.
//
//   registers --> waiting (q) --+--> front (fs), tiler ft --+
//                               |                           | edges
//                               +--> back (cs), tiler bt <--+
//
// At most one operation waits.  It holds the registers until both parts have copied what they need
// (ld_f, ld_b) and the set-up of the back part is complete; then rel lets software write the
// registers of the next operation.  With two tilers they take turns, so the front part finds a free
// one while the other still feeds the rasteriser.  Back parts never overlap: an operation is in
// memory before the next one starts to draw.
//
// AXI error response: every operation that has started is given up.  No new transactions; when the
// open ones are finished, all units are reset, and one end of operation with an error is reported.
//==================================================================================================

`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_ctl #(
  parameter  int NT = 2,                       // tilers: 1 or 2
  localparam int TW = NT > 1 ? $clog2(NT) : 1
) (
  // clock and reset
  input  logic          clk,
  input  logic          rst_n,
  // commands, one clock each; only while no operation waits
  input  logic          go_path,
  input  logic          go_clear,
  input  logic          go_resolve,
  output logic          rel,         // pulse: the registers may change
  // front part
  output logic          ld_f,        // copy the registers for vg_fe and tiler ft
  output logic [TW-1:0] ft,          // tiler of the front part
  output logic          clear_f,     // the operation fills the scissor area; valid with ld_f
  output logic          start_f,     // start vg_fe and tiler ft
  input  logic          fe_busy,
  input  logic          fe_bad,      // error in the path, constant after the end of vg_fe
  input  logic [NT-1:0] t_busy,
  input  logic [NT-1:0] t_done,      // pulse: all shapes of the draw have left the tiler
  input  logic [NT-1:0] t_err,       // too many edges
  // back part
  output logic          ld_b,        // copy the registers for the back part
  output logic          start_b,     // start the back part
  output logic          run_b,       // drawing
  output logic          resolving,   // the back part is a resolve
  output logic          attach,      // the rasteriser gets the edges of tiler bt
  output logic [TW-1:0] bt,          // tiler of the back part
  output logic          flush,       // write the cached lines back
  input  logic          ready,       // set-up complete, first valid in the second clock of run_b
  input  logic          ras_busy,    // rasteriser and the way to it, resolve unit
  input  logic          pix_busy,    // a unit behind them
  input  logic          rop_busy,    // pixel cache
  input  logic          memb_busy,   // memory traffic of the back part
  // memory
  input  logic          mem_err,     // pulse: AXI error response
  input  logic          mem_quiet,   // no open transaction
  input  logic          mem_busy,    // any memory traffic
  output logic          halt,        // start no new transactions
  output logic          unit_rst_n,  // reset of all units: a flip-flop, so it has no glitches
  // state
  output logic          busy,        // an operation waits or runs
  output logic          busy_f,      // .. its front part is not finished
  output logic          busy_b,      // .. in the back part
  output logic          done,        // pulse: end of an operation
  output logic          err,         // it failed, valid with done
  output logic          bus_err      // .. because of an AXI error response, valid with done
);

  // Copies of the configuration may take this many clocks to the units (multicycle paths).
  localparam int LAT = 4;
  typedef logic [TW-1:0] ti_t;

  // back part
  // C_IDLE   wait for an operation
  // C_LOAD   the copy of the registers settles
  // C_START  one clock: start the set-up, the resolve unit, forget cached lines
  // C_RUN    until the operation has left every unit in front of vg_rop
  // C_FLUSH  vg_rop writes its lines back; wait until they are in memory
  // C_END    one clock: interrupt, counters
  // After an AXI error response, from any state:
  // C_STOP   no new transactions; wait until the open ones are finished
  // C_RESET  one clock: reset all units except the registers
  // C_CLEAR  until all units are idle again (512 clocks: winding SRAMs), then C_END
  typedef enum logic [3:0] {
    C_IDLE,
    C_LOAD,
    C_START,
    C_RUN,
    C_FLUSH,
    C_END,
    C_STOP,
    C_RESET,
    C_CLEAR
  } ctl_e;
  // front part: wait; the copy settles; vg_fe reads the path
  typedef enum logic [1:0] {
    F_IDLE,
    F_LOAD,
    F_RUN
  } fst_e;
  ctl_e cs;
  fst_e fs;

  // ---- operation that waits ---------------------------------------------------------------------
  logic q_v, q_f;  // there is one; its front part has started, or it has none
  logic q_clear, q_res;  // kind
  ti_t           q_t;  // its tiler
  ti_t           nt;  // next tiler
  logic [NT-1:0] t_own;  // the tiler belongs to an operation that is not finished
  logic          held;  // the operation in the back part still needs the registers
  wire           go = go_path || go_clear || go_resolve;
  // Not in C_END after a bus error: the operation that waits is given up in this clock.
  wire           f_go = fs == F_IDLE && q_v && !q_f && !t_own[nt] && !halt && !bus_err;
  wire           b_go = cs == C_IDLE && q_v && q_f && !held && !halt;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      q_v     <= 1'b0;
      q_f     <= 1'b0;
      q_clear <= 1'b0;
      q_res   <= 1'b0;
      q_t     <= '0;
      held    <= 1'b0;
      rel     <= 1'b0;
    end else begin
      rel <= 1'b0;
      if (f_go) begin
        q_f <= 1'b1;
        q_t <= nt;
      end
      if (b_go) begin
        q_v  <= 1'b0;
        held <= 1'b1;
      end
      if (held && cs == C_RUN && ready) begin
        held <= 1'b0;
        rel  <= 1'b1;
      end
      if (cs == C_END && bus_err) begin  // everything is given up
        q_v  <= 1'b0;
        held <= 1'b0;
        rel  <= !go;  // a new operation keeps the registers
      end
      if (go) begin
        q_v     <= 1'b1;
        q_f     <= go_resolve;
        q_clear <= go_clear;
        q_res   <= go_resolve;
      end
    end

  // ---- front part -------------------------------------------------------------------------------
  logic [   2:0] fc;  // clocks to wait
  logic [NT-1:0] t_fin;  // the tiler has sent all edges of its operation
  logic [NT-1:0] t_bad;  // .. and the path was bad
  logic fe_q, bad_q;  // from vg_fe, one clock later

  always_ff @(posedge clk) begin
    fe_q  <= fe_busy;
    bad_q <= fe_bad;
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      fs      <= F_IDLE;
      fc      <= '0;
      ft      <= '0;
      nt      <= '0;
      ld_f    <= 1'b0;
      clear_f <= 1'b0;
      start_f <= 1'b0;
      t_own   <= '0;
      t_fin   <= '0;
      t_bad   <= '0;
    end else begin
      ld_f    <= 1'b0;
      start_f <= 1'b0;
      for (int t = 0; t < NT; t++) if (t_done[t]) t_fin[t] <= 1'b1;
      unique case (fs)
        F_IDLE:
        if (f_go) begin
          fs        <= F_LOAD;
          fc        <= 3'(LAT);
          ld_f      <= 1'b1;
          clear_f   <= q_clear;
          ft        <= nt;
          t_own[nt] <= 1'b1;
          t_fin[nt] <= 1'b0;
          t_bad[nt] <= 1'b0;
          nt        <= NT > 1 ? ~nt : '0;
        end
        F_LOAD:
        if (fc != 0) fc <= fc - 1'b1;
        else begin
          fs      <= F_RUN;
          start_f <= 1'b1;
          fc      <= 3'd3;  // until busy can be seen here
        end
        default:
        if (fc != 0) fc <= fc - 1'b1;
        else if (!fe_q) begin
          t_bad[ft] <= bad_q;
          fs        <= F_IDLE;
        end
      endcase
      if (cs == C_END && !resolving) t_own[bt] <= 1'b0;
      if (cs == C_RESET) fs <= F_IDLE;
      if (cs == C_END && bus_err) t_own <= '0;
    end

  // ---- back part --------------------------------------------------------------------------------
  // Has everything finished?  The flags come from all over the chip, so the answer takes two
  // clocks: a register for every flag, then one for the result.  All flags are equally late, so
  // nothing on its way from one unit to the next is missed.  What has finished stays finished.
  logic [2:0] bc;  // clocks to wait
  logic run_q, flush_q, clear_q;  // state
  logic front_q;  // vg_fe or the tiler works for this operation
  logic all_q;  // vg_fe or any tiler is busy
  logic ras_q, pix_q, back_q, mem_q;
  logic fin_run, fin_flush, fin_clear;  // C_RUN, C_FLUSH, C_CLEAR has finished

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      {run_q, flush_q, clear_q}       <= '0;
      {fin_run, fin_flush, fin_clear} <= '0;
    end else begin
      run_q     <= cs == C_RUN && ready && (resolving || t_fin[bt]);
      flush_q   <= cs == C_FLUSH;
      clear_q   <= cs == C_CLEAR;
      fin_run   <= run_q && !front_q && !ras_q && !pix_q;
      fin_flush <= flush_q && !back_q;
      fin_clear <= clear_q && !all_q && !ras_q && !pix_q && !back_q && !mem_q;
    end
  always_ff @(posedge clk) begin
    front_q <= !resolving && ((fs != F_IDLE && ft == bt) || t_busy[bt]);
    all_q   <= fe_busy || |t_busy;
    ras_q   <= ras_busy;
    pix_q   <= pix_busy;
    back_q  <= rop_busy || memb_busy;
    mem_q   <= mem_busy;
  end

  assign start_b = cs == C_START;
  assign run_b   = cs == C_RUN;
  assign flush   = cs == C_FLUSH;
  assign done    = cs == C_END;
  assign err     = bus_err || (!resolving && (t_bad[bt] || t_err[bt]));
  assign halt    = mem_err || cs inside {C_STOP, C_RESET, C_CLEAR};
  assign busy    = go || q_v || fs != F_IDLE || cs != C_IDLE;
  assign busy_f  = go || q_v || fs != F_IDLE;
  assign busy_b  = cs != C_IDLE;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) unit_rst_n <= 1'b0;
    else unit_rst_n <= cs != C_RESET;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      cs        <= C_IDLE;
      bc        <= '0;
      ld_b      <= 1'b0;
      bt        <= '0;
      resolving <= 1'b0;
      attach    <= 1'b0;
      bus_err   <= 1'b0;
    end else begin
      ld_b <= 1'b0;
      if (mem_err && !(cs inside {C_STOP, C_RESET, C_CLEAR})) begin
        cs      <= C_STOP;
        attach  <= 1'b0;
        bus_err <= 1'b1;
      end else
        unique case (cs)
          C_IDLE:
          if (b_go) begin
            cs        <= C_LOAD;
            bc        <= 3'(LAT);
            ld_b      <= 1'b1;
            bt        <= q_t;
            resolving <= q_res;
          end
          C_LOAD:  if (bc != 0) bc <= bc - 1'b1;
 else cs <= C_START;
          C_START: begin
            cs     <= C_RUN;
            attach <= !resolving;
          end
          C_RUN:
          if (fin_run) begin
            cs     <= C_FLUSH;
            attach <= 1'b0;
          end
          C_FLUSH: if (fin_flush) cs <= C_END;
          C_STOP:  if (mem_quiet) cs <= C_RESET;
          C_RESET: cs <= C_CLEAR;
          C_CLEAR: if (fin_clear) cs <= C_END;
          default: begin  // C_END
            cs      <= C_IDLE;
            bus_err <= 1'b0;
          end
        endcase
    end

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_cs,
          cs inside {C_IDLE, C_LOAD, C_START, C_RUN, C_FLUSH, C_END, C_STOP, C_RESET, C_CLEAR},
          "illegal state of the back part")
  `VG_CHK(a_fs, fs inside {F_IDLE, F_LOAD, F_RUN}, "illegal state of the front part")
  // commands
  `VG_CHK(a_go, $onehot0({go_path, go_clear, go_resolve}), "two commands at once")
  `VG_CHK(a_go_free, go |-> !q_v, "a command while an operation waits")
  `VG_CHK(a_go_held, go |-> !held || cs == C_END, "a command while the registers are in use")
  wire [6:0] ck_pulse = {go, ld_f, start_f, ld_b, start_b, rel, done};
  `VG_CHK(a_pulse, 1'b1 |=> (ck_pulse & $past(ck_pulse)) == 0, "a pulse is longer than one clock")
  // the copies of the registers have settled when a part starts
  `VG_CHK(a_load_f, start_f |-> $past(ld_f, LAT + 1), "front part: started at a wrong time")
  `VG_CHK(a_load_b, start_b |-> $past(ld_b, LAT + 1), "back part: started at a wrong time")
  `VG_CHK(a_regs_f, ld_f |-> $past(q_v), "front part without an operation")
  `VG_CHK(a_regs_b, ld_b |-> held, "back part: the registers may already have changed")
  `VG_CHK(a_rel, rel |-> $past(held || (cs == C_END && bus_err)), "registers released twice")
  // who uses what
  `VG_CHK(a_start_f, start_f |-> t_own[ft] && !fe_busy && !t_busy[ft],
          "front part starts with a busy unit")
  `VG_CHK(a_start_b, start_b |-> !ras_busy && !pix_busy && !rop_busy && !memb_busy,
          "back part starts with a busy unit")
  `VG_CHK(a_attach, attach |-> t_own[bt] && !resolving && cs == C_RUN,
          "the rasteriser is connected to a foreign tiler")
  `VG_CHK(a_flush, cs == C_FLUSH |-> !ras_busy && !pix_busy, "lines are written back too early")
  `VG_CHK(a_end, done && !bus_err |-> !ras_busy && !pix_busy && !rop_busy && !memb_busy,
          "an operation ends with a busy unit")
  for (genvar t = 0; t < NT; t++) begin : g_ck
    `VG_CHK(a_done, t_done[t] |-> t_own[t] && !t_fin[t], "a tiler ends without an operation")
    `VG_CHK(a_busy, t_busy[t] |-> t_own[t] || halt || bus_err, "a free tiler works")
  end
  // bus error
  `VG_CHK(a_err, mem_err && !(cs inside {C_STOP, C_RESET, C_CLEAR}) |=> cs == C_STOP,
          "the core goes on after a bus error")
  `VG_CHK(a_reset, cs == C_RESET |-> $past(mem_quiet), "units are reset with open transactions")
  `VG_CHK(a_quiet, cs inside {C_RESET, C_CLEAR} |-> mem_quiet, "a transaction after a bus error")
  logic [11:0] ck_wait;  // clocks in C_CLEAR
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) ck_wait <= '0;
    else ck_wait <= cs == C_CLEAR ? ck_wait + 1'b1 : '0;
  `VG_CHK(a_clear, ck_wait < 12'd2000, "a unit stays busy after its reset")
  // every operation ends once; a bus error ends all that have started
  logic [7:0] ck_ops;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) ck_ops <= '0;
    else ck_ops <= (done && bus_err ? 8'd0 : ck_ops - 8'(done)) + 8'(go);
  `VG_CHK(a_ops, done && !bus_err |-> ck_ops != 0, "end of an operation that has not started")
  `VG_CHK(a_ops_n, ck_ops <= 8'(NT + 1), "more operations than places")
  `VG_CHK(a_ops_z, !busy |-> ck_ops == 0, "an operation has not ended")
  `VG_CHK(a_ops_q, !busy |-> t_own == 0 && !held, "a finished operation still owns a unit")
`endif
endmodule
