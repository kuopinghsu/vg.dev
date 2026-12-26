// Two-stage multiplier: equal to a * b in every size, with random clock enables.
#include "Vunit_mul.h"
#include "verilated.h"
#include <cstdio>
#include <random>
int main()
{
    VerilatedContext ctx; Vunit_mul t(&ctx);
    std::mt19937 g(1);
    const long N = 400000; long bad = 0;
    auto put = [&](VlWide<4> &w) {
        unsigned k = g() % 8, bit = g() % 128;                       // random, extremes, single bits
        for (int i = 0; i < 4; i++) {
            uint32_t one = i == int(bit / 32) ? 1u << bit % 32 : 0;
            w[i] = k == 0 ? 0u : k == 1 ? ~0u : k == 2 ? one : k == 3 ? ~one : k == 4 ? one - (int(bit / 32) >= i) : g();
        }
    };
    for (long n = 0; n < N; n++) {
        t.clk = 0; t.ce = g() % 4 != 0; put(t.a); put(t.b); t.eval();
        t.clk = 1; t.eval();
        if (n > 20 && t.bad) { if (bad++ < 5) printf("clock %ld: sizes %08x differ\n", n, t.bad); }
    }
    printf("%ld clocks, 12 sizes, %ld wrong\n", N, bad);
    return bad != 0;
}
