//==================================================================================================
// File    : vg_fe.sv
// Project : OpenVG 1.1 accelerator
// Contains: vg_path_fetch, vg_fe
// Purpose : Path front end: command fetch, number conversion, transform, flattening
// Used by : vg_core
// C model : path_run(), xform(), curve(), arc(), cordic(), line() in sw/cmodel/vg_core.c
//
//   vg_path_fetch  memory lines -> 32-bit words
//   vg_fe          parse -> convert -> resolve -> transform -> segments -> edges
//
//   parse      word stream -> tokens: command words and their arguments
//   convert    IEEE single -> fixed point, path scale and bias                      4 stages
//   resolve    relative -> absolute coordinates, control points of smooth curves
//   transform  user -> surface coordinates                                          3 stages
//   segments   lines pass, curves by forward differences, arcs by CORDIC
//
// Stages are connected by valid/ready; a line costs 3-4 clocks, a curve one clock per segment
// (1 to 256, depending on how much it bends) and a few more.
//==================================================================================================

// Streams 32-bit words from memory, starting at a word-aligned byte address.
module vg_path_fetch
  import vg_pkg::*;
#(
  parameter int LINES = 4  // lines in flight
) (
  // clock and reset
  input logic clk,
  input logic rst_n,
  // control
  input logic        start,  // take addr and words
  input logic [31:0] addr,   // first word, byte address
  input logic [29:0] words,  // number of words
  // memory
  output logic           rq_v,
  input  logic           rq_r,
  output logic [LAW-1:0] rq_a,
  input  logic           rs_v,
  output logic           rs_r,
  input  logic [LW-1:0]  rs_d,
  // words
  output logic        w_v,
  input  logic        w_r,
  output logic [31:0] w_d,
  output logic [29:0] w_left,  // words not delivered yet, this one included
  output logic        busy     // lines still to request or on their way
);
  localparam int CW = $clog2(LINES) + 1;
  logic [LAW-1:0] la;          // next line to request
  logic [26:0]    nl;          // lines still to request
  logic [CW-1:0]  credit, fc;  // lines that may be requested; FIFO level (not used)
  logic [3:0]     ix;          // word inside the line
  logic           lv, lr;      // line at the FIFO output
  logic [LW-1:0]  ld;

  vg_fifo #(LW, LINES) u_f (
    .clk,
    .rst_n,
    .clr (1'b0),
    .vi  (rs_v),
    .ri  (rs_r),
    .d   (rs_d),
    .vo  (lv),
    .ro  (lr),
    .q   (ld),
    .cnt (fc)
  );

  assign rq_v = nl != 0 && credit != 0;
  assign rq_a = la;
  assign w_v = lv && w_left != 0;
  assign w_d = ld[ix * 32 +: 32];
  // after the last word (or an early stop) the remaining lines are thrown away
  assign lr = w_left == 0 || (w_r && (ix == 4'd15 || w_left == 1));
  assign busy = nl != 0 || credit != CW'(LINES);
  // words from the start of the first line, + 15
  wire [30:0] span = {1'b0, words} + 31'(addr[5:2]) + 31'd15;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      la <= '0;
      nl <= '0;
      credit <= CW'(LINES);
      ix <= '0;
      w_left <= '0;
    end else if (start) begin
      la <= addr[31:6];
      nl <= words == 0 ? '0 : span[30:4];
      ix <= addr[5:2];
      w_left <= words;
    end else begin
      if (rq_v && rq_r) begin
        la <= la + 1'b1;
        nl <= nl - 1'b1;
      end
      credit <= credit - CW'(rq_v && rq_r) + CW'(lv && lr);
      if (w_v && w_r) begin
        ix <= ix + 1'b1;
        w_left <= w_left - 1'b1;
      end
    end

  wire unused = &{1'b0, fc, addr[1:0]};
endmodule

module vg_fe
  import vg_pkg::*;
(
  // clock and reset
  input logic clk,
  input logic rst_n,
  // control
  input logic             start,
  input logic             clear,       // draw the whole surface, no path
  input logic [31:0]      path_addr,   // path in memory
  input logic [29:0]      path_words,  // its length in 32-bit words
  input logic [XW-1:0]    w,           // surface size
  input logic [XW-1:0]    h,
  input logic [5:0][31:0] mtx,    // sx shx tx shy sy ty, IEEE single
  input logic [31:0]      scale,  // path scale, IEEE single; 0 means 1.0
  input logic [31:0]      bias,   // path bias, IEEE single
  // memory: path data
  output logic           rq_v,
  input  logic           rq_r,
  output logic [LAW-1:0] rq_a,
  input  logic           rs_v,
  output logic           rs_r,
  input  logic [LW-1:0]  rs_d,
  // edges, not yet normalised
  output logic                 e_v,
  input  logic                 e_r,
  output logic signed [VW-1:0] e_x0,
  output logic signed [VW-1:0] e_y0,
  output logic signed [VW-1:0] e_x1,
  output logic signed [VW-1:0] e_y1,
  output logic                 e_line,  // there is an edge; 0: only e_end, e_last count
  output logic                 e_end,   // shape complete
  output logic                 e_last,  // draw complete
  output logic                 bad,     // illegal or incomplete command; the path ends there
  output logic                 busy     // a path is being read or drawn
);

  localparam int UW = PF + 31;  // user-space coordinate
  localparam int SW = AF + 33;  // surface-space coordinate
  typedef logic signed [UW-1:0] uc_t;
  typedef logic signed [SW-1:0] sc_t;
  typedef logic signed [VW-1:0] vx_t;
  // Command codes: bits 4:1 of the command word; C_END is made here.
  typedef enum logic [3:0] { C_CLOSE, C_MOVE, C_LINE, C_HLINE, C_VLINE, C_QUAD, C_CUBIC, C_SQUAD,
      C_SCUBIC, C_ARC = 4'd13, C_FLUSH = 4'd14, C_END = 4'd15 } op_e;

  // ---- fetch and parse --------------------------------------------------------------------------
  logic        fv, fr, fbusy;  // word stream: valid, ready, busy
  logic [31:0] fd;             // word
  logic [29:0] fl;             // words left
  logic        fstop;          // illegal command in this clock

  vg_path_fetch u_fetch (
    .clk,
    .rst_n,
    .start  (start && !clear),
    .addr   (path_addr),
    .words  (path_words),
    .rq_v,
    .rq_r,
    .rq_a,
    .rs_v,
    .rs_r,
    .rs_d,
    .w_v    (fv),
    .w_r    (fr),
    .w_d    (fd),
    .w_left (fl),
    .busy   (fbusy)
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

  // fin: last word of the command
  typedef struct packed {
    // A token is a command word (cmd = 1) or argument ix of a command.
    logic       cmd;
    op_e        op;
    logic       rel;
    logic [3:0] ix;
    logic       fin;
  } tok_t;

  logic       run, ended;      // a path is being read; END token sent
  op_e        op_q;            // current command
  logic       rel_q;           // .. is relative
  logic [3:0] left, ix;        // arguments left; index of the next one
  tok_t       a_t;             // token of this clock
  logic       a_v, b_ce;       // it is valid; conversion stages advance
  wire [3:0]  op_f = fd[4:1];  // command in the word
  // bits 7:5 must be 0, bits 31:8 are ignored
  wire bad_op = fd[7:5] != 0 || op_f inside {4'd9, 4'd10, 4'd11, 4'd12, 4'd15};
  wire short_c = fl - 1'b1 < 30'(nw(op_f));  // path ends inside this command

  // Next token: argument, end of the path, or command.
  always_comb begin
    a_t = '0;
    a_v = 1'b0;
    fstop = 1'b0;
    if (run && !ended) begin
      if (left != 0) begin
        a_v = fv;
        a_t = '{cmd: 1'b0, op: op_q, rel: rel_q, ix: ix, fin: left == 1};
      end else if (fl == 0) begin
        a_v = 1'b1;
        a_t = '{cmd: 1'b1, op: C_END, rel: 1'b0, ix: '0, fin: 1'b1};
      end else if (fv) begin
        a_v = 1'b1;
        if (bad_op || short_c) begin
          a_t = '{cmd: 1'b1, op: C_END, rel: 1'b0, ix: '0, fin: 1'b1};
          fstop = 1'b1;
        end else a_t = '{cmd: 1'b1, op: op_e'(op_f), rel: fd[0], ix: '0, fin: nw(op_f) == 0};
      end
    end
  end

  // a bad path stops the reader: remaining words are dropped once the END token is out
  assign fr = ended || (b_ce && run && fl != 0);

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      run <= 1'b0;
      ended <= 1'b0;
      left <= '0;
      bad <= 1'b0;
    end else if (start) begin
      run <= !clear;
      ended <= 1'b0;
      left <= '0;
      bad <= 1'b0;
    end else if (run) begin
      if (a_v && b_ce) begin
        if (a_t.cmd) begin
          left <= nw(a_t.op);
          if (a_t.op == C_END) ended <= 1'b1;
          if (fstop) bad <= 1'b1;
        end else left <= left - 1'b1;
      end
      if (ended && !fbusy && fl == 0) run <= 1'b0;
    end

  always_ff @(posedge clk)
    if (a_v && b_ce) begin
      if (a_t.cmd) begin
        op_q <= a_t.op;
        rel_q <= a_t.rel;
        ix <= '0;
      end else ix <= ix + 1'b1;
    end

  // ---- float -> S30.PF, path scale and bias -----------------------------------------------------
  // Saturating sum of two coordinates.
  function automatic uc_t uadd(input uc_t a, input uc_t b);
    return uc_t'(satw(128'(a) + 128'(b), UW));
  endfunction
  localparam int PW = 77;  // product of a coordinate and a 24-bit mantissa

  // Coordinate x float, in two steps: product with the mantissa, then shift by the exponent.
  function automatic logic signed [PW-1:0] mulf_p(input uc_t x, input logic [31:0] u);
    if (u[30:23] == 0) return '0;
    return u[31] ? -(PW'(x) * PW'($signed({1'b0, 1'b1, u[22:0]}))) :
        PW'(x) * PW'($signed({1'b0, 1'b1, u[22:0]}));
  endfunction

  // fx == fo
  function automatic logic signed [63:0] mulf_s(input logic signed [PW-1:0] p, input logic [7:0] e);
    int sh;
    sh = int'(e) - 150;
    if (p == 0) return '0;
    if (sh > 38) return p < 0 ? -((64'sd1 <<< 62) - 64'sd1) : (64'sd1 <<< 62) - 64'sd1;
    if (sh >= 0) return satw(128'(p) <<< sh, 63);
    if (sh < -PW) return '0;
    return satw((128'(p) + (128'sd1 <<< (-sh - 1))) >>> (-sh), 63);
  endfunction

  uc_t         bias_x;   // path bias, fixed point
  logic [31:0] scale_x;  // path scale, still a float
  logic        scale_1;  // path scale is 1.0
  sc_t         tx, ty;   // origin of the path on the surface

  // constant during the draw
  always_ff @(posedge clk)
    if (start) begin
      bias_x <= uc_t'(satw(128'(f2x(bias, PF)), UW));
      scale_x <= scale == 0 ? 32'h3F800000 : scale;
      scale_1 <= scale == 0 || scale == 32'h3F800000;
    end

  logic signed [63:0] txw, tyw;  // translation, not saturated

  always_ff @(posedge clk)
    if (start) begin
      txw <= f2x(mtx[2], AF);
      tyw <= f2x(mtx[5], AF);
    end

  localparam int BN = 4;                 // stages: float -> fixed, product, shift, bias
  tok_t                 bt [BN];         // token in each stage
  logic [BN-1:0]        bv;              // stage is valid
  logic [31:0]          bw [BN];         // word as read: arc angles are integers
  uc_t                  b0, b1, b2, b3;  // coordinate after each stage
  logic signed [PW-1:0] bp;              // product
  logic                 c_r;             // next section is ready
  assign b_ce = c_r || !bv[BN-1];
  wire arc1 = bt[1].op == C_ARC, arc2 = bt[2].op == C_ARC;  // arc arguments ignore scale and bias
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) bv <= '0;
    else if (b_ce) bv <= {bv[BN-2:0], a_v};

  always_ff @(posedge clk)
    if (b_ce) begin
      bt[0] <= a_t;
      bw[0] <= fd;
      for (int i = 1; i < BN; i++) begin
        bt[i] <= bt[i-1];
        bw[i] <= bw[i-1];
      end
      if (a_v) b0 <= uc_t'(satw(128'(f2x(fd, PF)), UW));
      if (bv[0]) begin
        b1 <= b0;
        bp <= mulf_p(b0, scale_x);
      end
      if (bv[1]) b2 <= scale_1 || arc1 ? b1 : uc_t'(satw(128'(mulf_s(bp, scale_x[30:23])), UW));
      if (bv[2]) b3 <= arc2 ? b2 : uadd(b2, bias_x);
    end

  // ---- resolve relative and smooth commands, issue points ---------------------------------------
  // point n of a command
  typedef struct packed {
    op_e        op;
    logic [1:0] n;
    logic       fin, tr, pt;  // last point; add the translation; x, y are used
    uc_t        x, y;
  } pj_t;

  uc_t                v [6];                           // coordinates of the command
  uc_t                ex, ey, ox, oy, px, py, sx, sy;  // arc end; current, control and start point
  logic signed [31:0] a0, da;                          // arc: first angle, sweep
  op_e                c_op;                            // command being collected or issued
  logic               c_rel, ex_v;                     // command complete, points being issued
  logic [1:0]         ex_n;                            // point being issued
  pj_t                d_j;                             // .. and its data
  logic               d_r;                             // next section is ready
  tok_t               ct;                              // token after conversion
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
      C_HLINE: d_j.y = oy;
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

  assign c_r = !ex_v || (d_r && ex_last);
  wire c_acc = bv[BN-1] && c_r;  // a token is taken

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
        if (ct.cmd) begin
          c_op <= ct.op;
          c_rel <= ct.rel;
        end else if (ct.ix < 6)
          v[ct.ix[2:0]] <= c_rel ? uadd(b3, ct.op == C_VLINE || ct.ix[0] ? oy : ox) : b3;
        else if (ct.ix == 6) a0 <= bw[BN-1];
        else if (ct.ix == 7) da <= bw[BN-1];
        else if (ct.ix == 8) ex <= b3;
        else ey <= b3;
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
          if (c_op inside {C_QUAD, C_SQUAD, C_CUBIC, C_SCUBIC} ? ex_n == npt(c_op) - 1'b1 :
              ex_last) begin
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
  localparam int DN = 3;                 // stages: products, shifts, sums
  logic [DN-1:0]        dv;              // stage is valid
  pj_t                  dj [DN];         // point in each stage
  logic signed [PW-1:0] p0, p1, p3, p4;  // sx x, shx y, shy x, sy y
  logic signed [63:0]   q0, q1, q3, q4;
  sc_t                  dx, dy;  // point on the surface
  logic signed [31:0]   da0 [DN], dda [DN];
  logic                 s_r;  // segment generator takes the point
  wire                  d_ce = s_r || !dv[DN-1];
  assign d_r = d_ce;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) dv <= '0;
    else if (d_ce) dv <= {dv[DN-2:0], ex_v};

  always_ff @(posedge clk)
    if (d_ce) begin
      dj[0] <= d_j;
      da0[0] <= a0;
      dda[0] <= da;
      for (int i = 1; i < DN; i++) begin
        dj[i] <= dj[i-1];
        da0[i] <= da0[i-1];
        dda[i] <= dda[i-1];
      end
      if (ex_v) begin
        p0 <= mulf_p(d_j.x, mtx[0]);
        p1 <= mulf_p(d_j.y, mtx[1]);
        p3 <= mulf_p(d_j.x, mtx[3]);
        p4 <= mulf_p(d_j.y, mtx[4]);
      end
      if (dv[0]) begin
        q0 <= mulf_s(p0, mtx[0][30:23]);
        q1 <= mulf_s(p1, mtx[1][30:23]);
        q3 <= mulf_s(p3, mtx[3][30:23]);
        q4 <= mulf_s(p4, mtx[4][30:23]);
      end
      if (dv[1]) begin
        dx <= sc_t'(satw(128'(q0) + 128'(q1) + (dj[1].tr ? 128'(txw) : '0), SW));
        dy <= sc_t'(satw(128'(q3) + 128'(q4) + (dj[1].tr ? 128'(tyw) : '0), SW));
      end
    end

  // origin in surface space: start value of the current point
  assign tx = sc_t'(satw(128'(txw), SW));
  assign ty = sc_t'(satw(128'(tyw), SW));

  // ---- segment generator ------------------------------------------------------------------------
  // Surface coordinate -> vertex, rounded.
  function automatic vx_t to_vtx(input logic signed [63:0] a);
    logic signed [63:0] r;
    r = (a + (64'sd1 <<< (AF - VF - 1))) >>> (AF - VF);
    return vx_t'(satw(128'(r), VW));
  endfunction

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
  typedef enum logic [2:0] { S_IDLE, S_FD, S_CURVE, S_CEND, S_APRE, S_ARC, S_AEND, S_CLR } sst_e;
  sst_e       st;
  sc_t        ptx [3], pty [3];        // o is the current point
  sc_t        cx, cy;                  // current point
  vx_t        penx, peny, begx, begy;  // vertices: current point, sub-path start
  logic [7:0] seg;                     // segment, or step of a set-up
  // segments of this curve: 2^sl, seg_log2() of the C core
  localparam int BW = SW + 30;
  logic [BW-1:0] bend;  // how far the curve is from its chord
  logic [3:0]    sl;
  wire [3:0]     sh = 4'd8 - sl;  // log2 of the step in t, unit 1/256
  wire           last_seg = seg == 8'((9'd1 << sl) - 9'd1);

  // Four times the bend needs twice the segments.
  function automatic logic [3:0] seg_log2(input logic [BW-1:0] b);
    logic [3:0] l;
    l = '0;
    for (int k = 0; k < 8; k++)
      if (b > BW'(1) << (AF - CURVE_TOL + 2 * k)) l = 4'(k + 1);
    return l;
  endfunction

  logic signed [F0-1:0] f0 [2];  // position, x and y
  logic signed [F1-1:0] f1 [2];  // first difference
  logic signed [F2-1:0] f2 [2], f3 [2];
  logic                 first;  // begin of a draw: pen at the origin
  // vertex output: line from the pen to (ax,ay), then the pen moves to (bx,by)
  logic o_v, o_line, o_end, o_last;  // valid; there is a line; shape, draw complete
  vx_t  ax, ay, bx, by;              // end of the line; new pen position
  logic o_ce;                        // output register is free
  pj_t  sj;                          // point at the end of the transform
  assign sj = dj[DN-1];
  assign o_ce = !e_v || e_r;
  wire vx_t dvx = to_vtx(64'(dx)), dvy = to_vtx(64'(dy));

  // forward differences: a curve is a + c1 t + c2 t^2 + c3 t^3, scaled by 2^24, t = i/2^sl
  logic signed [SW+4:0] k1 [2], k2 [2], k3 [2];
  sc_t                  ka [2];  // a: start point, x and y

  always_ff @(posedge clk)
    if (o_ce && dv[DN-1] && s_r) begin
      for (int k = 0; k < 2; k++) begin
        logic signed [SW+4:0] a, b, d, e;
        a = (SW+5)'(k != 0 ? cy : cx);
        b = (SW+5)'(k != 0 ? pty[0] : ptx[0]);
        e = (SW+5)'(k != 0 ? dy : dx);
        d = sj.n == 1 ? e : (SW+5)'(k != 0 ? pty[1] : ptx[1]);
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

  // The larger one of the second derivatives at both ends (halved).
  function automatic logic [SW+7:0] bend_of(input logic signed [SW+4:0] c2,
      input logic signed [SW+4:0] c3);
    logic signed [SW+7:0] u, v;
    u = (SW+8)'(c2);
    v = (SW+8)'(c2) + 3 * (SW+8)'(c3);
    if (u < 0) u = -u;
    if (v < 0) v = -v;
    return u > v ? u : v;
  endfunction

  wire vx_t cvx = to_vtx(64'((f0[0] + F0'(1 << 23)) >>> 24)),
      cvy = to_vtx(64'((f0[1] + F0'(1 << 23)) >>> 24));

  // arcs: angle -> CORDIC pipeline (2 steps per stage) -> point
  localparam int CN = TF / 2;
  logic [39:0] ang, ada;  // angle, step; unit 2^-40 turn
  logic [SW:0] arx, ary;  // extent of the ellipse
  logic [11:0] at;        // angle, 2^-10 turn, rounded up
  logic [26:0] at2;

  // |a| + |b|
  function automatic logic [SW:0] sum_abs(input sc_t a, input sc_t b);
    return (a < 0 ? (SW+1)'(-(SW+1)'(a)) : (SW+1)'(a)) +
        (b < 0 ? (SW+1)'(-(SW+1)'(b)) : (SW+1)'(b));
  endfunction

  logic                 arc_v;                   // an angle enters the pipeline
  logic [CN+2:0]        cv;                      // stage is valid
  logic signed [40:0]   ca [CN+1];               // angle left
  logic signed [TF+1:0] cxx [CN+1], cyy [CN+1];  // vector
  logic [1:0]           cq [CN+1];               // quadrant
  logic signed [TF+1:0] cs, sn;                  // cosine, sine
  logic signed [79:0]   mxu, mxv, myu, myv;      // U cos, V sin
  vx_t                  avx, avy;                // point on the arc
  // nearest multiple of a quarter turn; the CORDIC does the rest, -1/8 .. 1/8 turn
  wire [1:0]  quad = 2'((ang + (40'd1 << 37)) >> 38);
  wire [39:0] ang_q = ang - {quad, 38'd0};
  assign arc_v = st == S_ARC && seg != 0;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) cv <= '0;
    else if (o_ce) cv <= {cv[CN+1:0], arc_v};
  wire arc_busy = |cv;

  always_ff @(posedge clk)
    if (o_ce && (arc_v || arc_busy)) begin
      ca[0] <= 41'($signed({ang_q[39], ang_q}));
      cq[0] <= quad;
      cxx[0] <= CORDIC_K;
      cyy[0] <= '0;
      for (int s = 0; s < CN; s++) begin
        logic signed [40:0]   z;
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
        ca[s+1] <= z;
        cxx[s+1] <= x;
        cyy[s+1] <= y;
        cq[s+1] <= cq[s];
      end
      mxu <= 80'(ptx[1]) * 80'(cs);
      mxv <= 80'(ptx[2]) * 80'(sn);
      myu <= 80'(pty[1]) * 80'(cs);
      myv <= 80'(pty[2]) * 80'(sn);
      avx <= to_vtx(64'(cx) + 64'(ptx[0]) + 64'((mxu + mxv) >>> TF));
      avy <= to_vtx(64'(cy) + 64'(pty[0]) + 64'((myu + myv) >>> TF));
    end

  // rotate back by the quadrant
  always_comb
    unique case (cq[CN])
      2'd0: begin
        cs = cxx[CN];
        sn = cyy[CN];
      end
      2'd1: begin
        cs = -cyy[CN];
        sn = cxx[CN];
      end
      2'd2: begin
        cs = -cxx[CN];
        sn = -cyy[CN];
      end
      default: begin
        cs = cyy[CN];
        sn = -cxx[CN];
      end
    endcase

  // Vertex output of this clock.
  always_comb begin
    o_v = 1'b0;
    o_line = 1'b1;
    o_end = 1'b0;
    o_last = 1'b0;
    ax = dvx;
    ay = dvy;
    bx = dvx;
    by = dvy;
    unique case (st)
      S_IDLE:
        if (dv[DN-1])
          unique case (sj.op)
            C_CLOSE, C_FLUSH, C_END: begin
              o_v = 1'b1;
              ax = begx;
              ay = begy;
              bx = begx;
              by = begy;
              o_end = sj.op != C_CLOSE;
              o_last = sj.op == C_END;
            end
            C_MOVE: begin
              o_v = 1'b1;
              ax = begx;
              ay = begy;
            end
            C_LINE, C_HLINE, C_VLINE: o_v = 1'b1;
            default: ;
          endcase
      S_CURVE: begin
        o_v = 1'b1;
        ax = cvx;
        ay = cvy;
        bx = cvx;
        by = cvy;
      end
      S_CEND, S_AEND: begin  // last segment ends exactly at the end point
        o_v = st == S_CEND || !arc_busy;
        ax = to_vtx(64'(endx));
        ay = to_vtx(64'(endy));
        bx = ax;
        by = ay;
      end
      default: ;
    endcase
    if (cv[CN+2]) begin
      o_v = 1'b1;
      ax = avx;
      ay = avy;
      bx = avx;
      by = avy;
    end
  end

  assign s_r = o_ce && st == S_IDLE;
  // the end point of a curve or arc is kept until the last segment
  sc_t endx, endy;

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
        S_FD:
          if (seg == 3) st <= sl == 0 ? S_CEND : S_CURVE;
        S_CURVE:
          if (last_seg) st <= S_CEND;
        S_APRE:
          if (seg == 4) st <= sl == 0 ? S_AEND : S_ARC;
        S_CEND: st <= S_IDLE;
        S_ARC:
          if (last_seg) st <= S_AEND;
        S_AEND:
          if (!arc_busy) st <= S_IDLE;
        S_CLR:
          if (seg == 2) st <= S_IDLE;
        default: st <= S_IDLE;
      endcase

  always_ff @(posedge clk)
    if (start) begin
      seg <= '0;
      first <= 1'b1;
    end else if (o_ce) begin
      first <= 1'b0;
      if (first) begin
        cx <= tx;
        cy <= ty;
        penx <= to_vtx(64'(tx));
        peny <= to_vtx(64'(ty));
        begx <= to_vtx(64'(tx));
        begy <= to_vtx(64'(ty));
      end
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
                cx <= dx;
                cy <= dy;
                begx <= dvx;
                begy <= dvy;
              end
              C_LINE, C_HLINE, C_VLINE: begin
                cx <= dx;
                cy <= dy;
              end
              default:
                if (sj.fin) begin
                  endx <= dx;
                  endy <= dy;
                  ang <= {da0[DN-1][29:0], 10'd0};
                  ada <= {{8{dda[DN-1][31]}}, dda[DN-1]};
                end
            endcase
          end
        S_FD: begin
          seg <= seg == 3 ? 8'd1 : seg + 1'b1;
          bend <= (BW'(bend_of(k2[0], k3[0])) + BW'(bend_of(k2[1], k3[1])) + BW'(3)) >> 2;
          if (seg == 1) sl <= seg_log2(bend);
          for (int k = 0; k < 2; k++)
            if (seg == 2) begin
              f0[k] <= F0'(ka[k]) <<< 24;
              f1[k] <= ((F1'(k1[k]) <<< 16) <<< sh) + ((F1'(k2[k]) <<< 8) <<< (2 * 5'(sh))) +
                  (F1'(k3[k]) <<< (3 * 5'(sh)));
              f2[k] <= ((F2'(k2[k]) <<< 9) <<< (2 * 5'(sh))) + ((6 * F2'(k3[k])) <<< (3 * 5'(sh)));
              f3[k] <= (6 * F2'(k3[k])) <<< (3 * 5'(sh));
            end else if (seg == 3) begin
              f0[k] <= f0[k] + F0'(f1[k]);
              f1[k] <= f1[k] + F1'(f2[k]);
              f2[k] <= f2[k] + f3[k];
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
        S_APRE: begin  // number of segments, step
          seg <= seg == 4 ? 8'd1 : seg + 1'b1;
          arx <= sum_abs(ptx[1], ptx[2]);
          ary <= sum_abs(pty[1], pty[2]);
          at <= 12'((ada[39] ? 40'(-ada) : ada) >> 20) + 1'b1;
          at2 <= 27'(at) * 27'(at) * 27'd5;
          bend <= BW'(((SW+28)'(arx > ary ? arx : ary) * (SW+28)'(at2)) >> 20);
          if (seg == 3) sl <= seg_log2(bend);
          if (seg == 4) begin
            ang <= ang + ((ada << 2) << sh);
            ada <= (ada << 2) << sh;
          end
        end
        S_ARC: begin
          seg <= seg + 1'b1;
          ang <= ang + ada;
        end
        S_AEND: ;
        S_CLR:   seg <= seg + 1'b1;
        default: ;
      endcase
      if (st == S_AEND && !arc_busy) begin
        cx <= endx;
        cy <= endy;
      end
    end

  // sub-path start at full precision
  sc_t sbx, sby;

  always_ff @(posedge clk)
    if (o_ce && first) begin
      sbx <= tx;
      sby <= ty;
    end else if (s_r && dv[DN-1] && sj.op == C_MOVE) begin
      sbx <= dx;
      sby <= dy;
    end

  // ---- edge output ------------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) e_v <= 1'b0;
    else if (start) e_v <= 1'b0;
    else if (o_ce) e_v <= o_v || (st == S_CLR && seg < 2);

  always_ff @(posedge clk)
    if (o_ce) begin
      if (st == S_CLR) begin  // the two sides of the surface
        e_x0 <= seg == 0 ? '0 : VW'({w, {VF{1'b0}}});
        e_x1 <= seg == 0 ? '0 : VW'({w, {VF{1'b0}}});
        e_y0 <= seg == 0 ? '0 : VW'({h, {VF{1'b0}}});
        e_y1 <= seg == 0 ? VW'({h, {VF{1'b0}}}) : '0;
        e_line <= 1'b1;
        e_end <= seg == 1;
        e_last <= seg == 1;
      end else begin
        e_x0 <= penx;
        e_y0 <= peny;
        e_x1 <= ax;
        e_y1 <= ay;
        e_line <= o_line;
        e_end <= o_end;
        e_last <= o_last;
      end
    end

  assign busy = run || |bv || ex_v || |dv || st != S_IDLE || e_v;
  wire unused = &{1'b0, bw[BN-1][0]};
endmodule
