//==================================================================================================
// File    : vg_assert.svh
// Project : Tessara-VG
// Purpose : Macros for the checks at the end of most modules (simulation only)
//
// The checks exist only if VG_ASSERT is defined, as all testbenches do.  Without it a module has no
// line more, so synthesis sees the same logic.  A check that fails prints its path, the
// message and the time, and stops the simulation.
//
// Names of the checks:  a_*  assertion   w_*  warning: legal, but probably not wanted
// Names of their logic: ck_*
//
// Kinds of checks:
//   protocol      a valid word stays until it is taken; AXI rules on both sides of the port
//   pipeline      words leave in the order in which they came, with their data; no stage loses one
//   completeness  what goes in comes out: a balance of edges, pixels, items, lines, operations
//   range         counters, pointers, states, colours, weights, coordinates, addresses
//   overflow      a sum, product or cast that drops bits has nothing in them; no counter wraps
//==================================================================================================
`ifndef VG_ASSERT_SVH
`define VG_ASSERT_SVH

// E holds in every clock outside of reset.
`define VG_CHK(N, E, M) \
  N: assert property (@(posedge clk) disable iff (!rst_n) E) else $error("%m: %s", M);

// The same for a module without reset.
`define VG_CHK_NR(N, E, M) \
  N: assert property (@(posedge clk) E) else $error("%m: %s", M);

`define VG_WARN(N, E, M) \
  N: assert property (@(posedge clk) disable iff (!rst_n) E) else $warning("%m: %s", M);

// Stream: a word that is not taken stays, unchanged.
`define VG_HOLD(N, V, R, D) \
  N``_v: assert property (@(posedge clk) disable iff (!rst_n) (V) && !(R) |=> (V)) \
      else $error("%m: valid falls before the word is taken"); \
  N``_d: assert property (@(posedge clk) disable iff (!rst_n) (V) && !(R) |=> $stable(D)) \
      else $error("%m: a waiting word changes");

// Balance S of what came in (I) and what went out (O): never below 0, and 0 when all is quiet (Q).
`define VG_BALANCE(N, S, I, O, Q) \
  logic signed [47:0] S; \
  always_ff @(posedge clk or negedge rst_n) \
    if (!rst_n) S <= '0; \
    else S <= S + 48'(I) - 48'(O); \
  N``_n: assert property (@(posedge clk) disable iff (!rst_n) S >= 0) \
      else $error("%m: more came out than went in (%0d)", S); \
  N``_z: assert property (@(posedge clk) disable iff (!rst_n) (Q) |-> S == 0) \
      else $error("%m: %0d are missing at the end", S);

`endif
