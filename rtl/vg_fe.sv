//==================================================================================================
// File    : vg_fe.sv
// Project : Tessara-VG
// Contains: vg_path_fetch, vg_fe
// Purpose : Path front end: command fetch, number conversion, transform, flattening
// Used by : vg_core
// C model : path_run(), xform(), curve(), arc(), cordic(), line() in sw/cmodel/vg_core.c
//
//   vg_path_fetch  memory lines -> 32-bit words
//   vg_fe          parse -> convert -> resolve -> transform -> segments -> edges
//
//   parse      word stream -> tokens: command words and their arguments
//   convert    IEEE single -> fixed point, path scale and bias                      8 stages
//   resolve    relative -> absolute coordinates, control points of smooth curves
//   transform  user -> surface coordinates                                          8 stages
//   segments   lines pass, curves by forward differences, arcs by CORDIC
//
// Stages are connected by valid/ready; a line costs one clock (one more if it is relative), a curve
// one clock per segment (1 to 256, depending on how much it bends) and a few more.
//==================================================================================================

// Streams 32-bit words from memory, starting at a word-aligned byte address.  Up to three words of
// one memory line leave per clock.
`ifdef VG_ASSERT
`include "vg_assert.svh"
`endif

module vg_path_fetch
  import vg_pkg::*;
#(
  parameter int LINES = 4  // lines in flight
) (
  // clock and reset
  input  logic                 clk,
  input  logic                 rst_n,
  // control
  input  logic                 start,   // take addr and words
  input  logic [   31:0]       addr,    // first word, byte address
  input  logic [   29:0]       words,   // number of words
  // memory
  output logic                 rq_v,
  input  logic                 rq_r,
  output logic [LAW-1:0]       rq_a,
  input  logic                 rs_v,
  output logic                 rs_r,
  input  logic [ LW-1:0]       rs_d,
  // words
  output logic [    1:0]       w_n,     // words at the output, 0 .. 3
  input  logic [    1:0]       w_t,     // .. taken in this clock
  output logic [    2:0][31:0] w_d,
  output logic [   29:0]       w_left,  // words not delivered yet, these included
  output logic                 busy     // lines still to request or on their way
);
  localparam int CW = $clog2(LINES) + 1;
  logic [LAW-1:0] la;  // next line to request
  logic [   26:0] nl;  // lines still to request
  logic [CW-1:0] credit, fc;  // lines that may be requested; FIFO level (not used)
  logic [3:0] ix;  // word inside the line
  logic lv, lr;  // line at the FIFO output
  logic [LW-1:0] ld;

  vg_fifo #(LW, LINES) u_f (
    .clk,
    .rst_n,
    .clr(1'b0),
    .vi (rs_v),
    .ri (rs_r),
    .d  (rs_d),
    .vo (lv),
    .ro (lr),
    .q  (ld),
    .cnt(fc)
  );

  assign rq_v = nl != 0 && credit != 0;
  assign rq_a = la;
  wire [4:0] in_line = 5'd16 - {1'b0, ix};  // words left in this line

  always_comb begin
    w_n = !lv ? 2'd0 : in_line < 5'd3 ? in_line[1:0] : 2'd3;
    if (lv && w_left < 30'd3 && w_left[1:0] < w_n) w_n = w_left[1:0];
  end

  for (genvar k = 0; k < 3; k++) begin : g_word
    wire [3:0] i = ix + 4'(k);  // wraps around only for words that don't count
    assign w_d[k] = ld[{i, 5'd0}+:32];
  end

  // after the last word (or an early stop) the remaining lines are thrown away
  assign lr   = w_left == 0 || (w_t != 0 && (5'(w_t) == in_line || w_left == 30'(w_t)));
  assign busy = nl != 0 || credit != CW'(LINES);
  // words from the start of the first line, + 15
  wire [30:0] span = {1'b0, words} + 31'(addr[5:2]) + 31'd15;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      la     <= '0;
      nl     <= '0;
      credit <= CW'(LINES);
      ix     <= '0;
      w_left <= '0;
    end else if (start) begin
      la     <= addr[31:6];
      nl     <= words == 0 ? '0 : span[30:4];
      ix     <= addr[5:2];
      w_left <= words;
    end else begin
      if (rq_v && rq_r) begin
        la <= la + 1'b1;
        nl <= nl - 1'b1;
      end
      credit <= credit - CW'(rq_v && rq_r) + CW'(lv && lr);
      ix     <= ix + 4'(w_t);
      w_left <= w_left - 30'(w_t);
    end

  wire unused = &{1'b0, fc, addr[1:0]};

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_start, start |-> !busy && w_left == 0, "a path starts before the end of the last one")
  `VG_CHK(a_take, w_t <= w_n && 30'(w_t) <= w_left, "more words are taken than there are")
  `VG_CHK(a_credit, credit <= CW'(LINES), "more free lines than there are")
  `VG_CHK(a_room, rs_v |-> rs_r && credit != CW'(LINES), "a line that nobody has asked for")
  `VG_CHK(a_line, 5'(w_t) <= in_line, "words behind the end of the line")
  `VG_HOLD(a_rq, rq_v, rq_r, rq_a)
  `VG_BALANCE(a_lines, ck_line, rq_v && rq_r, lv && lr, !busy)
`endif
endmodule

module vg_fe
  import vg_pkg::*, vg_rom_pkg::*;
(
  // clock and reset
  input  logic                        clk,
  input  logic                        rst_n,
  // control
  input  logic                        start,
  input  logic                        clear,       // two edges around the surface, no path
  input  logic        [   31:0]       path_addr,   // path in memory
  input  logic        [   29:0]       path_words,  // its length in 32-bit words
  input  logic        [ XW-1:0]       w,           // surface size
  input  logic        [ XW-1:0]       h,
  input  logic        [    5:0][31:0] mtx,         // sx shx tx shy sy ty, IEEE single
  input  logic        [   31:0]       scale,       // path scale, IEEE single; 0 means 1.0
  input  logic        [   31:0]       bias,        // path bias, IEEE single
  // memory: path data
  output logic                        rq_v,
  input  logic                        rq_r,
  output logic        [LAW-1:0]       rq_a,
  input  logic                        rs_v,
  output logic                        rs_r,
  input  logic        [ LW-1:0]       rs_d,
  // edges, not yet normalised
  output logic                        e_v,
  input  logic                        e_r,
  output logic signed [ VW-1:0]       e_x0,
  output logic signed [ VW-1:0]       e_y0,
  output logic signed [ VW-1:0]       e_x1,
  output logic signed [ VW-1:0]       e_y1,
  output logic                        e_line,      // there is an edge; 0: only e_end, e_last count
  output logic                        e_end,       // shape complete
  output logic                        e_last,      // draw complete
  output logic                        bad,         // illegal or incomplete command; path ends there
  output logic                        busy         // a path is being read or drawn
);

  localparam int UW = PF + 31;  // user-space coordinate
  localparam int SW = AF + 33;  // surface-space coordinate
  typedef logic signed [UW-1:0] uc_t;
  typedef logic signed [SW-1:0] sc_t;
  typedef logic signed [VW-1:0] vx_t;
  // Command codes: bits 4:1 of the command word; C_END is made here.
  typedef enum logic [3:0] {
    C_CLOSE,
    C_MOVE,
    C_LINE,
    C_HLINE,
    C_VLINE,
    C_QUAD,
    C_CUBIC,
    C_SQUAD,
    C_SCUBIC,
    C_ARC    = 4'd13,
    C_FLUSH  = 4'd14,
    C_END    = 4'd15
  } op_e;

  // ---- fetch and parse --------------------------------------------------------------------------
  logic [1:0] fn, ft;  // words at the output of the reader, words taken
  logic              fbusy;  // reader is busy
  logic [ 2:0][31:0] fd;  // words
  logic [29:0]       fl;  // words left
  logic              fstop;  // illegal command in this clock

  vg_path_fetch u_fetch (
    .clk,
    .rst_n,
    .start (start && !clear),
    .addr  (path_addr),
    .words (path_words),
    .rq_v,
    .rq_r,
    .rq_a,
    .rs_v,
    .rs_r,
    .rs_d,
    .w_n   (fn),
    .w_t   (ft),
    .w_d   (fd),
    .w_left(fl),
    .busy  (fbusy)
  );

  // Arguments of a command, in words.
  function automatic logic [3:0] nw(input logic [3:0] op);
    case (op)
      4'd1, 4'd2, 4'd7: return 4'd2;
      4'd3, 4'd4:       return 4'd1;
      4'd5, 4'd8:       return 4'd4;
      4'd6:             return 4'd6;
      4'd13:            return 4'd10;
      default:          return 4'd0;  // close, flush; anything else is an error
    endcase
  endfunction

  // A token is a command word, arguments of a command, or both.
  typedef struct packed {
    logic       cmd;  // it starts a command
    op_e        op;
    logic       rel;
    logic [3:0] ix;   // first argument
    logic [1:0] nv;   // number of arguments, 0 .. 2
    logic       fin;  // it completes the command
  } tok_t;

  logic run, ended;  // a path is being read; END token sent
  op_e  op_q;  // current command
  logic rel_q;  // .. is relative
  logic [3:0] left, ix;  // arguments left; index of the next one
  tok_t a_t;  // token of this clock
  logic a_v, b_ce;  // it is valid; conversion stages advance
  logic [1:0][31:0] a_w;  // its arguments
  logic [1:0]       a_n;  // words of the token
  wire  [3:0]       op_f = fd[0][4:1];  // command in the word
  wire  [3:0]       nw_f = nw(op_f);  // .. its arguments
  // bits 7:5 must be 0, bits 31:8 are ignored
  wire              bad_op = fd[0][7:5] != 0 || op_f inside {4'd9, 4'd10, 4'd11, 4'd12, 4'd15};
  wire              short_c = fl - 1'b1 < 30'(nw_f);  // path ends inside this command

  // Next token: arguments, end of the path, or a command with its first two arguments (or all, if
  // it has fewer).  At the end of a memory line a token may get fewer arguments.
  always_comb begin
    a_t   = '0;
    a_v   = 1'b0;
    a_n   = '0;
    a_w   = fd[1:0];
    fstop = 1'b0;
    if (run && !ended) begin
      if (left != 0) begin
        a_v = fn != 0;
        a_n = left == 1 || fn == 2'd1 ? 2'd1 : 2'd2;
        a_t = '{cmd: 1'b0, op: op_q, rel: rel_q, ix: ix, nv: a_n, fin: left == 4'(a_n)};
      end else if (fl == 0) begin
        a_v = 1'b1;
        a_t = '{cmd: 1'b1, op: C_END, rel: 1'b0, ix: '0, nv: '0, fin: 1'b1};
      end else if (fn != 0) begin
        a_v = 1'b1;
        a_w = fd[2:1];
        a_n = 2'd1;
        if (bad_op || short_c) begin
          a_t   = '{cmd: 1'b1, op: C_END, rel: 1'b0, ix: '0, nv: '0, fin: 1'b1};
          fstop = 1'b1;
        end else begin
          a_t     = '{cmd: 1'b1, op: op_e'(op_f), rel: fd[0][0], ix: '0, nv: '0, fin: 1'b0};
          a_t.nv  = nw_f == 0 || fn == 2'd1 ? 2'd0 : nw_f == 1 || fn == 2'd2 ? 2'd1 : 2'd2;
          a_t.fin = nw_f == 4'(a_t.nv);
          a_n     = 2'd1 + a_t.nv;
        end
      end
    end
  end

  // a bad path stops the reader: remaining words are dropped once the END token is out
  assign ft = ended ? fn : b_ce && a_v ? a_n : 2'd0;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      run   <= 1'b0;
      ended <= 1'b0;
      left  <= '0;
      bad   <= 1'b0;
    end else if (start) begin
      run   <= !clear;
      ended <= 1'b0;
      left  <= '0;
      bad   <= 1'b0;
    end else if (run) begin
      if (a_v && b_ce) begin
        if (a_t.cmd) begin
          left <= nw(a_t.op) - 4'(a_t.nv);
          if (a_t.op == C_END) ended <= 1'b1;
          if (fstop) bad <= 1'b1;
        end else left <= left - 4'(a_t.nv);
      end
      if (ended && !fbusy && fl == 0) run <= 1'b0;
    end

  always_ff @(posedge clk)
    if (a_v && b_ce) begin
      if (a_t.cmd) begin
        op_q  <= a_t.op;
        rel_q <= a_t.rel;
      end
      ix <= a_t.ix + 4'(a_t.nv);
    end

  // ---- float -> S30.PF, path scale and bias -----------------------------------------------------
  // Saturating sum of two coordinates.
  function automatic uc_t uadd(input uc_t a, input uc_t b);
    return uc_t'(satw(128'(a) + 128'(b), UW));
  endfunction
  localparam int PW = 77;  // product of a coordinate and a 24-bit mantissa

  // Coordinate x float.  The float is constant during the draw and decoded once.
  typedef struct packed {
    logic signed [24:0] m;     // mantissa with sign
    logic               big;   // the result always saturates, except for 0
    logic               zero;  // the result is always 0
    logic               rnd;   // right shift by amt + 1 with rounding, else left shift by amt
    logic [6:0]         amt;
  } fac_t;

  function automatic fac_t fdec(input logic [31:0] u);
    fac_t f;
    int   sh;
    sh     = int'(u[30:23]) - 150;
    f.m    = u[30:23] == 0 ? '0 : u[31] ? -$signed({2'b01, u[22:0]}) : $signed({2'b01, u[22:0]});
    f.big  = sh > 38;
    f.zero = sh < -PW;
    f.rnd  = sh < 0;
    f.amt  = sh < 0 ? 7'(-sh - 1) : 7'(sh);
    return f;
  endfunction

  // First step after the product with the mantissa: shift.
  typedef struct packed {
    logic                big, rnd;
    logic signed [127:0] t;
  } sh_t;

  function automatic sh_t fsh(input logic signed [PW-1:0] p, input fac_t f);
    sh_t r;
    r.big = f.big;
    r.rnd = f.rnd;
    r.t   = f.big ? 128'(p) : f.zero ? '0 : f.rnd ? 128'(p >>> f.amt) : 128'(p) <<< f.amt;
    return r;
  endfunction

  // Second step: round, saturate to n bits.
  function automatic logic signed [63:0] fsat(input sh_t a, input int n);
    logic signed [PW+1:0] h;
    logic signed [  63:0] lim;
    h   = ((PW + 2)'(a.t) + (PW + 2)'(1)) >>> 1;
    lim = (64'sd1 <<< (n - 1)) - 64'sd1;
    if (a.big) return a.t == 0 ? '0 : a.t < 0 ? -lim : lim;
    return satw(a.rnd ? 128'(h) : a.t, n);
  endfunction

  // Constants of the draw, valid a few clocks after start; the first point comes much later.
  fac_t fsc, fm0, fm1, fm3, fm4;  // path scale, matrix
  logic scale_1;  // path scale is 1.0
  mag_t bias_m, tx_m, ty_m;
  uc_t bias_x;  // path bias, fixed point
  logic signed [63:0] txw, tyw;  // translation, not saturated
  sc_t tx, ty;  // origin of the path on the surface

  always_ff @(posedge clk) begin
    fsc     <= fdec(scale == 0 ? 32'h3F800000 : scale);
    scale_1 <= scale == 0 || scale == 32'h3F800000;
    fm0     <= fdec(mtx[0]);
    fm1     <= fdec(mtx[1]);
    fm3     <= fdec(mtx[3]);
    fm4     <= fdec(mtx[4]);
    bias_m  <= f2m(bias, PF);
    bias_x  <= uc_t'(m2x(bias_m, UW));
    tx_m    <= f2m(mtx[2], AF);
    ty_m    <= f2m(mtx[5], AF);
    txw     <= m2x(tx_m, 63);
    tyw     <= m2x(ty_m, 63);
    tx      <= sc_t'(satw(128'(txw), SW));
    ty      <= sc_t'(satw(128'(tyw), SW));
  end

  // Two arguments side by side.
  // stages: 0 word   1, 2 float -> fixed   3, 4 product   5, 6 shift   7 bias
  localparam int BN = 8;
  tok_t bt[BN];  // token in each stage
  logic [BN-1:0] bv;  // stage is valid
  logic [31:0] bw[BN][2];  // words as read: arc angles are integers
  mag_t b1[2];
  uc_t b2[2], b3[2], b4[2], b5[2], b6[2];  // coordinate after each stage
  uc_t                  bz                            [2];  // .. after the last one
  logic signed [PW-2:0] bp                            [2];  // product
  sh_t                  bs                            [2];
  logic                 c_r;  // next section is ready
  assign b_ce = c_r || !bv[BN-1];
  // arc arguments ignore scale and bias
  wire arc5 = bt[5].op == C_ARC, arc6 = bt[6].op == C_ARC;
  for (genvar k = 0; k < 2; k++) begin : g_arg
    vg_mul #(
      .AW(UW),
      .BW(25),
      .CH(13)
    ) u_bp (
      .clk,
      .ce(b_ce),
      .a (b2[k]),
      .b (fsc.m),
      .p (bp[k])
    );

    always_ff @(posedge clk)
      if (b_ce) begin
        bw[0][k] <= a_w[k];
        for (int i = 1; i < BN; i++) bw[i][k] <= bw[i-1][k];
        b1[k] <= f2m(bw[0][k], PF);
        b2[k] <= uc_t'(m2x(b1[k], UW));
        b3[k] <= b2[k];
        b4[k] <= b3[k];
        b5[k] <= b4[k];
        bs[k] <= fsh(PW'(bp[k]), fsc);
        b6[k] <= scale_1 || arc5 ? b5[k] : uc_t'(fsat(bs[k], UW));
        bz[k] <= arc6 ? b6[k] : uadd(b6[k], bias_x);
      end
  end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) bv <= '0;
    else if (b_ce) bv <= {bv[BN-2:0], a_v};

  always_ff @(posedge clk)
    if (b_ce) begin
      bt[0] <= a_t;
      for (int i = 1; i < BN; i++) bt[i] <= bt[i-1];
    end

  // ---- resolve relative and smooth commands, issue points ---------------------------------------
  // point n of a command
  typedef struct packed {
    op_e        op;
    logic [1:0] n;
    logic       fin, tr, pt;  // last point; add the translation; x, y are used
    uc_t        x,   y;
  } pj_t;

  uc_t v[6];  // coordinates of the command
  uc_t ex, ey, ox, oy, px, py, sx, sy;  // arc end; current, control and start point
  logic signed [31:0] a0, da;  // arc: first angle, sweep
  op_e        c_op;  // command being collected or issued
  logic       ex_v;  // command complete, points being issued
  logic [1:0] ex_n;  // point being issued
  pj_t        d_j;  // .. and its data
  logic       d_r;  // next section is ready
  tok_t       ct;  // token after conversion
  assign ct = bt[BN-1];

  function automatic logic [1:0] npt(input op_e o);  // points - 1
    case (o)
      C_QUAD, C_SQUAD:   return 2'd1;
      C_CUBIC, C_SCUBIC: return 2'd2;
      C_ARC:             return 2'd3;
      default:           return 2'd0;
    endcase
  endfunction

  // First control point of a smooth curve: p mirrored at o.
  function automatic uc_t mirror(input uc_t o, input uc_t p);
    return uc_t'(satw(128'(o) * 2 - 128'(p), UW));
  endfunction
  wire ex_last = ex_n == npt(c_op);

  // Choose the point; H and V lines take one coordinate from the current point.
  always_comb begin
    d_j = '{op: c_op, n: ex_n, fin: ex_last, tr: 1'b1, pt: 1'b1, x: v[0], y: v[1]};
    unique case (c_op)
      C_HLINE:        d_j.y = oy;
      C_VLINE: begin
        d_j.x = ox;
        d_j.y = v[0];
      end
      C_QUAD:
      if (ex_n == 1) begin
        d_j.x = v[2];
        d_j.y = v[3];
      end
      C_SQUAD:
      if (ex_n == 0) begin
        d_j.x = mirror(ox, px);
        d_j.y = mirror(oy, py);
      end
      C_CUBIC:
      if (ex_n == 1) begin
        d_j.x = v[2];
        d_j.y = v[3];
      end else if (ex_n == 2) begin
        d_j.x = v[4];
        d_j.y = v[5];
      end
      C_SCUBIC:
      if (ex_n == 0) begin
        d_j.x = mirror(ox, px);
        d_j.y = mirror(oy, py);
      end else if (ex_n == 2) begin
        d_j.x = v[2];
        d_j.y = v[3];
      end
      C_ARC: begin
        d_j.tr = ex_n == 3;
        if (ex_n == 1) begin
          d_j.x = v[2];
          d_j.y = v[3];
        end else if (ex_n == 2) begin
          d_j.x = v[4];
          d_j.y = v[5];
        end else if (ex_n == 3) begin
          d_j.x = ex;
          d_j.y = ey;
        end
      end
      C_MOVE, C_LINE: ;
      default:        d_j.pt = 1'b0;
    endcase
  end

  // The arguments of a relative command need the current point, which moves when the last point of
  // the command before leaves.
  assign c_r = !ex_v || (d_r && ex_last && !(ct.rel && ct.nv != 0));
  wire c_acc = bv[BN-1] && c_r;  // a token is taken
  logic [1:0][3:0] cix;  // numbers of its arguments
  uc_t cv_rel[2];  // .. relative to the current point, if the command is

  always_comb
    for (int k = 0; k < 2; k++) begin
      cix[k]    = ct.ix + 4'(k);
      cv_rel[k] = ct.rel ? uadd(bz[k], ct.op == C_VLINE || cix[k][0] ? oy : ox) : bz[k];
    end

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      ex_v <= 1'b0;
      ex_n <= '0;
    end else begin
      if (ex_v && d_r) begin
        ex_n <= ex_last ? '0 : ex_n + 1'b1;
        if (ex_last) ex_v <= 1'b0;
      end
      if (c_acc && ct.fin) ex_v <= 1'b1;
    end

  // Collect the arguments; when points leave, keep current point, control point and start point.
  always_ff @(posedge clk)
    if (start) begin
      ox <= '0;
      oy <= '0;
      px <= '0;
      py <= '0;
      sx <= '0;
      sy <= '0;
    end else begin
      if (c_acc) begin
        if (ct.cmd) c_op <= ct.op;
        for (int k = 0; k < 2; k++) begin
          if (2'(k) < ct.nv)
            unique case (cix[k])
              4'd6:    a0 <= bw[BN-1][k];
              4'd7:    da <= bw[BN-1][k];
              4'd8:    ex <= bz[k];
              4'd9:    ey <= bz[k];
              default: v[cix[k][2:0]] <= cv_rel[k];
            endcase
        end
      end
      if (ex_v && d_r) begin  // control point, current point
        if (c_op == C_CLOSE) begin
          ox <= sx;
          px <= sx;
          oy <= sy;
          py <= sy;
        end else if (d_j.pt) begin
          if (ex_last) begin
            ox <= d_j.x;
            oy <= d_j.y;
          end
          if (c_op inside {C_QUAD, C_SQUAD, C_CUBIC, C_SCUBIC} ? ex_n == npt(
                  c_op
              ) - 1'b1 : ex_last) begin
            px <= d_j.x;
            py <= d_j.y;
          end
          if (c_op == C_MOVE) begin
            sx <= d_j.x;
            sy <= d_j.y;
          end
        end
      end
    end

  // ---- user -> surface transform: one point per clock -------------------------------------------
  // stages: 0 point   1, 2 products   3, 4 shifts   5 sums   6 saturation   7 vertex
  localparam int DN = 8;
  logic [DN-1:0] dv;  // stage is valid
  pj_t           dj                    [DN];  // point in each stage
  logic signed [PW-2:0] p0, p1, p3, p4;  // sx x, shx y, shy x, sy y
  sh_t s0, s1, s3, s4;
  logic signed [63:0] q0, q1, q3, q4;
  logic signed [65:0] dsx, dsy;  // sums
  sc_t d6x, d6y;
  sc_t dx, dy;  // point on the surface
  vx_t dvx, dvy;  // .. rounded to a vertex
  logic signed [31:0] da0[DN], dda[DN];
  logic s_r;  // segment generator takes the point
  wire  d_ce = s_r || !dv[DN-1];
  assign d_r = d_ce;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) dv <= '0;
    else if (d_ce) dv <= {dv[DN-2:0], ex_v};

  vg_mul #(
    .AW(UW),
    .BW(25),
    .CH(13)
  ) u_p0 (
    .clk,
    .ce(d_ce),
    .a (dj[0].x),
    .b (fm0.m),
    .p (p0)
  );
  vg_mul #(
    .AW(UW),
    .BW(25),
    .CH(13)
  ) u_p1 (
    .clk,
    .ce(d_ce),
    .a (dj[0].y),
    .b (fm1.m),
    .p (p1)
  );
  vg_mul #(
    .AW(UW),
    .BW(25),
    .CH(13)
  ) u_p3 (
    .clk,
    .ce(d_ce),
    .a (dj[0].x),
    .b (fm3.m),
    .p (p3)
  );
  vg_mul #(
    .AW(UW),
    .BW(25),
    .CH(13)
  ) u_p4 (
    .clk,
    .ce(d_ce),
    .a (dj[0].y),
    .b (fm4.m),
    .p (p4)
  );

  // Surface coordinate -> vertex, rounded.
  function automatic vx_t to_vtx(input logic signed [63:0] a);
    logic signed [63:0] r;
    r = (a + (64'sd1 <<< (AF - VF - 1))) >>> (AF - VF);
    return vx_t'(satw(128'(r), VW));
  endfunction

  always_ff @(posedge clk)
    if (d_ce) begin
      dj[0]  <= d_j;
      da0[0] <= a0;
      dda[0] <= da;
      for (int i = 1; i < DN; i++) begin
        dj[i]  <= dj[i-1];
        da0[i] <= da0[i-1];
        dda[i] <= dda[i-1];
      end
      s0  <= fsh(PW'(p0), fm0);
      s1  <= fsh(PW'(p1), fm1);
      s3  <= fsh(PW'(p3), fm3);
      s4  <= fsh(PW'(p4), fm4);
      q0  <= fsat(s0, 63);
      q1  <= fsat(s1, 63);
      q3  <= fsat(s3, 63);
      q4  <= fsat(s4, 63);
      dsx <= 66'(q0) + 66'(q1) + (dj[4].tr ? 66'(txw) : '0);
      dsy <= 66'(q3) + 66'(q4) + (dj[4].tr ? 66'(tyw) : '0);
      d6x <= sc_t'(satw(128'(dsx), SW));
      d6y <= sc_t'(satw(128'(dsy), SW));
      dx  <= d6x;
      dy  <= d6y;
      dvx <= to_vtx(64'(d6x));
      dvy <= to_vtx(64'(d6y));
    end

  // ---- segment generator ------------------------------------------------------------------------
  // widths of the forward differences
  localparam int F0 = AF + 60, F1 = AF + 61, F2 = AF + 48;
  // S_IDLE   take points; lines and closing edges leave at once
  // S_FD     curve: number of segments, forward differences
  // S_CURVE  one segment per clock
  // S_CEND   last segment, to the exact end point
  // S_APRE   arc: number of segments, first angle
  // S_ARC    one angle per clock into the CORDIC pipeline
  // S_AEND   wait for the pipeline, then the exact end point
  // S_CLR    clear: left and right side of the surface
  typedef enum logic [2:0] {
    S_IDLE,
    S_FD,
    S_CURVE,
    S_CEND,
    S_APRE,
    S_ARC,
    S_AEND,
    S_CLR
  } sst_e;
  sst_e st;
  sc_t ptx[3], pty[3];  // o is the current point
  sc_t cx, cy;  // current point
  vx_t penx, peny, begx, begy;  // vertices: current point, sub-path start
  logic [7:0] seg;  // segment, or step of a set-up
  // segments of this curve: 2^sl, seg_log2() of the C core
  localparam int BW = SW + 30;
  logic [BW-1:0] bend;  // how far the curve is from its chord
  logic [   3:0] sl;
  wire  [   3:0] sh = 4'd8 - sl;  // log2 of the step in t, unit 1/256
  wire           last_seg = seg == 8'((9'd1 << sl) - 9'd1);

  // Four times the bend needs twice the segments.
  function automatic logic [3:0] seg_log2(input logic [BW-1:0] b);
    logic [3:0] l;
    l = '0;
    for (int k = 0; k < 8; k++) begin
      if (b > BW'(1) << (AF - CURVE_TOL + 2 * k)) l = 4'(k + 1);
    end
    return l;
  endfunction

  logic signed [F0-1:0] f0[2];  // position, x and y
  logic signed [F1-1:0] f1[2];  // first difference
  logic signed [F2-1:0] f2[2], f3[2];
  logic [4:0] ini;  // clocks after start
  wire        first = ini[4];  // tx, ty are valid: pen to the origin
  // vertex output: line from the pen to (ax,ay), then the pen moves to (bx,by)
  logic o_v, o_line, o_end, o_last;  // valid; there is a line; shape, draw complete
  vx_t ax, ay, bx, by;  // end of the line; new pen position
  logic o_ce;  // output register is free
  logic e1_v, e1_r;  // .. valid; the output cut has room
  pj_t sj;  // point at the end of the transform
  assign sj   = dj[DN-1];
  assign o_ce = !e1_v || e1_r;

  // forward differences: a curve is a + c1 t + c2 t^2 + c3 t^3, scaled by 2^24, t = i/2^sl
  logic signed [SW+4:0] k1[2], k2[2], k3[2];
  sc_t ka[2];  // a: start point, x and y

  always_ff @(posedge clk)
    if (o_ce && dv[DN-1] && s_r) begin
      for (int k = 0; k < 2; k++) begin
        logic signed [SW+4:0] a, b, d, e;
        a = (SW + 5)'(k != 0 ? cy : cx);
        b = (SW + 5)'(k != 0 ? pty[0] : ptx[0]);
        e = (SW + 5)'(k != 0 ? dy : dx);
        d = sj.n == 1 ? e : (SW + 5)'(k != 0 ? pty[1] : ptx[1]);
        ka[k] <= k != 0 ? cy : cx;
        if (sj.op inside {C_QUAD, C_SQUAD}) begin
          k1[k] <= 2 * (b - a);
          k2[k] <= a - 2 * b + d;
          k3[k] <= '0;
        end else begin
          k1[k] <= 3 * (b - a);
          k2[k] <= 3 * (a - 2 * b + d);
          k3[k] <= e - a + 3 * (b - d);
        end
      end
    end

  // The larger one of the second derivatives at both ends (halved), in two steps.
  logic [1:0][SW+7:0] bu, bm;  // |c2|; larger one
  logic signed [1:0][SW+7:0] be;  // c2 + 3 c3

  function automatic logic [SW+7:0] larger(input logic [SW+7:0] u, input logic signed [SW+7:0] v);
    logic [SW+7:0] a;
    a = v < 0 ? -v : v;
    return u > a ? u : a;
  endfunction

  // set-up of the forward differences: shifted coefficients
  logic signed [F1-1:0] g1[2], g2[2], g3[2];  // parts of the first difference
  logic signed [F2-1:0] g4[2], g5[2];  // .. of the second; third difference

  wire vx_t cvx = to_vtx(
      64'((f0[0] + F0'(1 << 23)) >>> 24)
  ), cvy = to_vtx(
      64'((f0[1] + F0'(1 << 23)) >>> 24)
  );

  // arcs: angle -> CORDIC pipeline (2 steps per stage) -> point
  localparam int CN = TF / 2;
  logic [39:0] ang, ada;  // angle, step; unit 2^-40 turn
  logic [SW:0] arx, ary;  // extent of the ellipse
  logic [11:0] at;  // angle, 2^-10 turn, rounded up
  logic [26:0] at2;

  // |a| + |b|
  function automatic logic [SW:0] sum_abs(input sc_t a, input sc_t b);
    return (a < 0 ? (SW+1)'(-(SW+1)'(a)) : (SW+1)'(a)) +
        (b < 0 ? (SW+1)'(-(SW+1)'(b)) : (SW+1)'(b));
  endfunction

  logic                 arc_v;  // an angle enters the pipeline
  logic        [CN+5:0] cv;  // stage is valid
  logic signed [  40:0] ca                                     [CN+1];  // angle left
  logic signed [TF+1:0] cxx[CN+1], cyy[CN+1];  // vector
  logic [1:0] cq[CN+1];  // quadrant
  logic signed [TF+1:0] cn, nn, cs, sn;  // cosine, sine; registered
  logic signed [SW+TF+1:0] mxu, mxv, myu, myv;  // U cos, V sin
  logic signed [SW:0] cpx, cpy;  // current point + centre
  logic signed [63:0] asx, asy;  // point before rounding
  logic        [   SW:0] arm;  // larger extent
  logic signed [SW+29:0] arp;  // .. times the square of the angle
  vx_t avx, avy;  // point on the arc
  // nearest multiple of a quarter turn; the CORDIC does the rest, -1/8 .. 1/8 turn
  wire [ 1:0] quad = 2'((ang + (40'd1 << 37)) >> 38);
  wire [39:0] ang_q = ang - {quad, 38'd0};
  assign arc_v = st == S_ARC && seg != 0;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) cv <= '0;
    else if (o_ce) cv <= {cv[CN+4:0], arc_v};
  wire arc_busy = |cv;
  vg_mul #(
    .AW(SW),
    .BW(TF + 2),
    .CH(12)
  ) u_xu (
    .clk,
    .ce(o_ce),
    .a (ptx[1]),
    .b (cs),
    .p (mxu)
  );
  vg_mul #(
    .AW(SW),
    .BW(TF + 2),
    .CH(12)
  ) u_xv (
    .clk,
    .ce(o_ce),
    .a (ptx[2]),
    .b (sn),
    .p (mxv)
  );
  vg_mul #(
    .AW(SW),
    .BW(TF + 2),
    .CH(12)
  ) u_yu (
    .clk,
    .ce(o_ce),
    .a (pty[1]),
    .b (cs),
    .p (myu)
  );
  vg_mul #(
    .AW(SW),
    .BW(TF + 2),
    .CH(12)
  ) u_yv (
    .clk,
    .ce(o_ce),
    .a (pty[2]),
    .b (sn),
    .p (myv)
  );

  vg_mul #(
    .AW(SW + 2),
    .BW(28),
    .CH(14)
  ) u_ar (
    .clk,
    .ce(o_ce),
    .a ({1'b0, arm}),
    .b ({1'b0, at2}),
    .p (arp)
  );

  always_ff @(posedge clk)
    if (o_ce && (arc_v || arc_busy)) begin
      ca[0]  <= 41'($signed({ang_q[39], ang_q}));
      cq[0]  <= quad;
      cxx[0] <= CORDIC_K;
      cyy[0] <= '0;
      for (int s = 0; s < CN; s++) begin
        logic signed [40:0] z;
        logic signed [TF+1:0] x, y, tx1, ty1;
        z = ca[s];
        x = cxx[s];
        y = cyy[s];
        for (int j = 2 * s; j < 2 * s + 2; j++) begin
          tx1 = y >>> j;
          ty1 = x >>> j;
          if (z >= 0) begin
            x = x - tx1;
            y = y + ty1;
            z = z - ROM_ATAN[j];
          end else begin
            x = x + tx1;
            y = y - ty1;
            z = z + ROM_ATAN[j];
          end
        end
        ca[s+1]  <= z;
        cxx[s+1] <= x;
        cyy[s+1] <= y;
        cq[s+1]  <= cq[s];
      end
      cs  <= cn;
      sn  <= nn;
      asx <= 64'(cpx) + 64'(((SW + TF + 3)'(mxu) + (SW + TF + 3)'(mxv)) >>> TF);
      asy <= 64'(cpy) + 64'(((SW + TF + 3)'(myu) + (SW + TF + 3)'(myv)) >>> TF);
      avx <= to_vtx(asx);
      avy <= to_vtx(asy);
    end

  // rotate back by the quadrant
  always_comb
    unique case (cq[CN])
      2'd0: begin
        cn = cxx[CN];
        nn = cyy[CN];
      end
      2'd1: begin
        cn = -cyy[CN];
        nn = cxx[CN];
      end
      2'd2: begin
        cn = -cxx[CN];
        nn = -cyy[CN];
      end
      default: begin
        cn = cyy[CN];
        nn = -cxx[CN];
      end
    endcase

  sc_t endx, endy;  // end point of a curve or arc, kept until the last segment
  vx_t endvx, endvy;  // .. rounded
  sc_t sbx, sby;  // start point of the shape

  // Vertex output of this clock.
  always_comb begin
    o_v    = 1'b0;
    o_line = 1'b1;
    o_end  = 1'b0;
    o_last = 1'b0;
    ax     = dvx;
    ay     = dvy;
    bx     = dvx;
    by     = dvy;
    unique case (st)
      S_IDLE:
      if (dv[DN-1])
        unique case (sj.op)
          C_CLOSE, C_FLUSH, C_END: begin
            o_v    = 1'b1;
            ax     = begx;
            ay     = begy;
            bx     = begx;
            by     = begy;
            o_end  = sj.op != C_CLOSE;
            o_last = sj.op == C_END;
          end
          C_MOVE: begin
            o_v = 1'b1;
            ax  = begx;
            ay  = begy;
          end
          C_LINE, C_HLINE, C_VLINE: o_v = 1'b1;
          default: ;
        endcase
      S_CURVE: begin
        o_v = 1'b1;
        ax  = cvx;
        ay  = cvy;
        bx  = cvx;
        by  = cvy;
      end
      S_CEND, S_AEND: begin  // last segment ends exactly at the end point
        o_v = st == S_CEND || !arc_busy;
        ax  = endvx;
        ay  = endvy;
        bx  = endvx;
        by  = endvy;
      end
      default: ;
    endcase
    if (cv[CN+5]) begin
      o_v = 1'b1;
      ax  = avx;
      ay  = avy;
      bx  = avx;
      by  = avy;
    end
  end

  assign s_r = o_ce && st == S_IDLE;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) st <= S_IDLE;
    else if (start) st <= clear ? S_CLR : S_IDLE;
    else if (o_ce)
      unique case (st)
        S_IDLE:
        if (dv[DN-1] && sj.fin) begin
          if (sj.op inside {C_QUAD, C_SQUAD, C_CUBIC, C_SCUBIC}) st <= S_FD;
          else if (sj.op == C_ARC) st <= S_APRE;
        end
        S_FD: if (seg == 6) st <= sl == 0 ? S_CEND : S_CURVE;
        S_CURVE: if (last_seg) st <= S_CEND;
        S_APRE: if (seg == 6) st <= sl == 0 ? S_AEND : S_ARC;
        S_CEND: st <= S_IDLE;
        S_ARC: if (last_seg) st <= S_AEND;
        S_AEND: if (!arc_busy) st <= S_IDLE;
        S_CLR: if (seg == 2) st <= S_IDLE;
        default: st <= S_IDLE;
      endcase

  always_ff @(posedge clk)
    if (start) seg <= '0;
    else if (first) begin
      if (st == S_CLR && o_ce) seg <= seg + 1'b1;
      cx   <= tx;
      cy   <= ty;
      penx <= to_vtx(64'(tx));
      peny <= to_vtx(64'(ty));
      begx <= to_vtx(64'(tx));
      begy <= to_vtx(64'(ty));
    end else if (o_ce) begin
      if (o_v) begin
        penx <= bx;
        peny <= by;
      end
      unique case (st)
        S_IDLE:
        if (dv[DN-1]) begin
          seg <= '0;
          if (!sj.fin) begin
            ptx[sj.n] <= dx;
            pty[sj.n] <= dy;
          end
          unique case (sj.op)
            C_CLOSE, C_FLUSH, C_END: begin
              cx <= sbx;
              cy <= sby;
            end
            C_MOVE: begin
              cx   <= dx;
              cy   <= dy;
              begx <= dvx;
              begy <= dvy;
            end
            C_LINE, C_HLINE, C_VLINE: begin
              cx <= dx;
              cy <= dy;
            end
            default:
            if (sj.fin) begin
              endx  <= dx;
              endy  <= dy;
              endvx <= dvx;
              endvy <= dvy;
              ang   <= {da0[DN-1][29:0], 10'd0};
              ada   <= {{8{dda[DN-1][31]}}, dda[DN-1]};
            end
          endcase
        end
        // 0, 1, 2 bend   3 number of segments   4, 5 forward differences   6 first segment
        S_FD: begin
          seg <= seg == 6 ? 8'd1 : seg + 1'b1;
          for (int k = 0; k < 2; k++) begin
            bu[k] <= k2[k] < 0 ? -(SW + 8)'(k2[k]) : (SW + 8)'(k2[k]);
            be[k] <= (SW + 8)'(k2[k]) + 3 * (SW + 8)'(k3[k]);
            bm[k] <= larger(bu[k], be[k]);
          end
          bend <= (BW'(bm[0]) + BW'(bm[1]) + BW'(3)) >> 2;
          if (seg == 3) sl <= seg_log2(bend);
          for (int k = 0; k < 2; k++) begin
            g1[k] <= (F1'(k1[k]) <<< 16) <<< sh;
            g2[k] <= (F1'(k2[k]) <<< 8) <<< (2 * 5'(sh));
            g3[k] <= F1'(k3[k]) <<< (3 * 5'(sh));
            g4[k] <= (F2'(k2[k]) <<< 9) <<< (2 * 5'(sh));
            g5[k] <= (6 * F2'(k3[k])) <<< (3 * 5'(sh));
            if (seg == 5) begin
              f0[k] <= F0'(ka[k]) <<< 24;
              f1[k] <= g1[k] + g2[k] + g3[k];
              f2[k] <= g4[k] + g5[k];
              f3[k] <= g5[k];
            end else if (seg == 6) begin
              f0[k] <= f0[k] + F0'(f1[k]);
              f1[k] <= f1[k] + F1'(f2[k]);
              f2[k] <= f2[k] + f3[k];
            end
          end
        end
        S_CURVE: begin
          seg <= seg + 1'b1;
          for (int k = 0; k < 2; k++) begin
            f0[k] <= f0[k] + F0'(f1[k]);
            f1[k] <= f1[k] + F1'(f2[k]);
            f2[k] <= f2[k] + f3[k];
          end
        end
        S_CEND: begin
          cx <= endx;
          cy <= endy;
        end
        // 0, 1 extent, angle squared   2, 3 product   4, 5 number of segments   6 step
        S_APRE: begin
          seg  <= seg == 6 ? 8'd1 : seg + 1'b1;
          arx  <= sum_abs(ptx[1], ptx[2]);
          ary  <= sum_abs(pty[1], pty[2]);
          cpx  <= (SW + 1)'(cx) + (SW + 1)'(ptx[0]);
          cpy  <= (SW + 1)'(cy) + (SW + 1)'(pty[0]);
          at   <= 12'((ada[39] ? 40'(-ada) : ada) >> 20) + 1'b1;
          at2  <= 27'(at) * 27'(at) * 27'd5;
          arm  <= arx > ary ? arx : ary;
          bend <= BW'(arp >>> 20);
          if (seg == 5) sl <= seg_log2(bend);
          if (seg == 6) begin
            ang <= ang + ((ada << 2) << sh);
            ada <= (ada << 2) << sh;
          end
        end
        S_ARC: begin
          seg <= seg + 1'b1;
          ang <= ang + ada;
        end
        S_AEND:  ;
        S_CLR:   seg <= seg + 1'b1;
        default: ;
      endcase
      if (st == S_AEND && !arc_busy) begin
        cx <= endx;
        cy <= endy;
      end
    end

  // sub-path start at full precision
  always_ff @(posedge clk)
    if (first) begin
      sbx <= tx;
      sby <= ty;
    end else if (s_r && dv[DN-1] && sj.op == C_MOVE) begin
      sbx <= dx;
      sby <= dy;
    end

  // ---- edge output ------------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) ini <= '0;
    else ini <= {ini[3:0], start};

  typedef struct packed {
    vx_t  x0,   y0,  x1,   y1;
    logic line, fin, last;
  } eo_t;
  eo_t e1;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) e1_v <= 1'b0;
    else if (start) e1_v <= 1'b0;
    else if (o_ce) e1_v <= o_v || (st == S_CLR && seg < 2);

  vg_cut #(
    .W($bits(eo_t))
  ) u_eo (
    .clk,
    .rst_n,
    .vi(e1_v),
    .ri(e1_r),
    .d (e1),
    .vo(e_v),
    .ro(e_r),
    .q ({e_x0, e_y0, e_x1, e_y1, e_line, e_end, e_last})
  );

  always_ff @(posedge clk)
    if (o_ce) begin
      if (st == S_CLR) begin  // the two sides of the surface
        e1.x0   <= seg == 0 ? '0 : VW'({w, {VF{1'b0}}});
        e1.x1   <= seg == 0 ? '0 : VW'({w, {VF{1'b0}}});
        e1.y0   <= seg == 0 ? '0 : VW'({h, {VF{1'b0}}});
        e1.y1   <= seg == 0 ? VW'({h, {VF{1'b0}}}) : '0;
        e1.line <= 1'b1;
        e1.fin  <= seg == 1;
        e1.last <= seg == 1;
      end else begin
        e1.x0   <= penx;
        e1.y0   <= peny;
        e1.x1   <= ax;
        e1.y1   <= ay;
        e1.line <= o_line;
        e1.fin  <= o_end;
        e1.last <= o_last;
      end
    end

  assign busy = run || |bv || ex_v || |dv || st != S_IDLE || e1_v || e_v || |ini;

`ifdef VG_ASSERT
  // ---- checks: see vg_assert.svh ----------------------------------------------------------------
  `VG_CHK(a_start, start |-> !busy, "a path starts before the end of the last one")
  `VG_CHK(a_stable, busy |-> $stable({mtx, scale, bias, w, h}), "a register changes")
  // commands
  `VG_CHK(a_token, a_v |-> a_n <= fn, "a token has more words than there are")
  `VG_CHK(a_args, a_v && !a_t.cmd |-> 4'(a_t.nv) <= left && a_t.nv != 0, "too many arguments")
  `VG_CHK(a_op, bv[BN-1] |-> !(ct.op inside {4'd9, 4'd10, 4'd11, 4'd12}) && ct.ix + 4'(ct.nv) <= nw(
                ct.op), "illegal command, or argument of it")
  `VG_CHK(a_fin, bv[BN-1] |-> ct.fin == (ct.ix + 4'(ct.nv) == nw(ct.op)), "end of a command")
  `VG_CHK(a_same, c_acc && !ct.cmd |-> ct.op == c_op, "arguments of another command")
  logic [3:0] ck_ix;  // next argument of the command
  always_ff @(posedge clk) if (c_acc) ck_ix <= ct.ix + 4'(ct.nv);
  `VG_CHK(a_order, c_acc |-> ct.ix == (ct.cmd ? 4'd0 : ck_ix), "an argument is lost")
  `VG_CHK(a_point, ex_v |-> ex_n <= npt(c_op), "a point too many")
  `VG_BALANCE(a_cmds, ck_cmd, c_acc && ct.fin, ex_v && d_r && ex_last, !busy)
  `VG_BALANCE(a_points, ck_pt, ex_v && d_r, dv[DN-1] && s_r, !busy)
  // curves: forward differences keep all their bits
  `VG_CHK(a_segs, st inside {S_CURVE, S_ARC, S_CEND, S_AEND} |-> sl <= 4'd8, "too many segments")
  for (genvar k = 0; k < 2; k++) begin : g_ck
    `VG_CHK(a_fd5,
            st == S_FD && seg == 5 |->
            128'(g1[k]) == 128'(k1[k]) <<< (16 + 32'(sh)) &&
            128'(g2[k]) == 128'(k2[k]) <<< (8 + 2 * 32'(sh)) &&
            128'(g3[k]) == 128'(k3[k]) <<< (3 * 32'(sh)) &&
            128'(g4[k]) == 128'(k2[k]) <<< (9 + 2 * 32'(sh)) &&
            128'(g5[k]) == (128'(k3[k]) * 6) <<< (3 * 32'(sh)) &&
            fits(
                128'(g1[k]) + 128'(g2[k]) + 128'(g3[k]), F1
            ) && fits(
                128'(g4[k]) + 128'(g5[k]), F2
            ),
            "a forward difference overflows")
    `VG_CHK(a_fd6,
            sl != 0 && ((st == S_FD && seg == 6) || (st == S_CURVE && !last_seg)) |-> fits(
                128'(f0[k]) + 128'(f1[k]), F0
            ) && fits(
                128'(f1[k]) + 128'(f2[k]), F1
            ) && fits(
                128'(f2[k]) + 128'(f3[k]), F2
            ),
            "a forward difference overflows")
  end
  // arcs: sin^2 + cos^2 = 1
  wire signed [127:0] ck_r = 128'(cs) * 128'(cs) + 128'(sn) * 128'(sn) - (128'sd1 <<< (2 * TF));
  `VG_CHK(a_circle, cv[CN+1] |-> ck_r < (128'sd1 <<< (TF + 6)) && ck_r > -(128'sd1 <<< (TF + 6)),
          "a point is not on the circle")
  `VG_CHK(a_sweep, st == S_APRE && seg == 1 |-> (ada[39] ? 40'(-ada) : ada) >> 20 <= 40'd2048,
          "sweep of an arc is too large")
  `VG_BALANCE(a_arcs, ck_arc, o_ce && arc_v, o_ce && cv[CN+5], !busy)
  // edges: a word with e_last ends the draw, there is one per start
  `VG_HOLD(a_edge, e_v && !start, e_r, ({e_x0, e_y0, e_x1, e_y1, e_line, e_end, e_last}))
  `VG_CHK(a_last, e_v && e_last |-> e_end, "the draw ends inside a shape")
  localparam logic signed [VW-1:0] CK_MIN = {1'b1, {VW - 1{1'b0}}};
  `VG_CHK(a_range, e_v |-> e_x0 != CK_MIN && e_y0 != CK_MIN && e_x1 != CK_MIN && e_y1 != CK_MIN,
          "a coordinate is not saturated")
  logic ck_open;  // the last edge has not left
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) ck_open <= 1'b0;
    else if (start) ck_open <= 1'b1;
    else if (e_v && e_r && e_last) ck_open <= 1'b0;
  `VG_CHK(a_after, e_v |-> ck_open, "an edge after the last one")
  `VG_CHK(a_end, !busy |-> !ck_open, "the end of the draw is missing")
`endif
endmodule
