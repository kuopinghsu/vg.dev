// Reset synchroniser: reset is asserted without a clock and released by the second rising edge,
// whatever the phase of the clock in which the input changes.
#include "Vvg_rst_sync.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
int main()
{
    VerilatedContext ctx; Vvg_rst_sync t(&ctx);
    long n = 0, bad = 0;
    auto edge = [&](int c) { t.clk = c; t.eval(); };
    auto want = [&](int v, const char *what) { n++; if (t.rst_n != v) { if (bad++ < 10) printf("%s: rst_n is %d\n", what, t.rst_n); } };
    t.clk = 0; t.arst_n = 1; t.eval();
    t.arst_n = 0; t.eval(); want(0, "power-up, no clock yet");
    srand(1);
    for (int i = 0; i < 20000; i++) {
        int c = t.clk;                                        // released with the clock low or high
        for (int k = rand() % 6; k > 0; k--) { edge(c ^= 1); want(0, "in reset"); }
        t.arst_n = 1; t.eval(); want(0, "just released");
        int up = 0;
        for (int k = 0, m = rand() % 10; k < m; k++) {        // m < 4: reset returns before the core has left it
            edge(c ^= 1); up += c;
            want(up >= 2, "after the release");
        }
        t.arst_n = 0; t.eval(); want(0, "asserted between two edges");
    }
    printf("%ld checks, %ld wrong\n", n, bad);
    return bad != 0;
}
