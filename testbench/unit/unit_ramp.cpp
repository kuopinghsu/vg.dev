// Colour ramp: random stops, positions and filter widths against ramp_color() of vg_core.c.
#include "Vunit_ramp.h"
#include "core_shim.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <algorithm>
static uint64_t S = 88172645463325252ull;
static uint64_t rnd() { S ^= S << 13; S ^= S >> 7; S ^= S << 17; return S; }
static uint32_t fb(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float u01() { return (float)(rnd() & 0xFFFFFF) / 16777215.0f; }
struct exp_t { uint32_t c[4]; int64_t g, rho; };
int main(int argc, char **argv)
{
    VerilatedContext ctx; Vunit_ramp t(&ctx);
    long n = argc > 1 ? atol(argv[1]) : 1500000, bad = 0, seen = 0, stalls = 0, setc = 0;
    auto tick = [&] { t.clk = 0; t.eval(); t.clk = 1; t.eval(); };
    t.rst_n = 0; t.vi = 0; t.ro = 1; t.set_go = 0; t.rw_we = 0; tick(); tick(); t.rst_n = 1;
    std::deque<exp_t> q; int ns = 0, pre = 0, spread = 0;
    for (long i = 0; i < n; i++) {
        if (i % 3000 == 0) {
            t.vi = 0; t.ro = 0; t.eval();
            for (int k = 0; k < 400 && !q.empty(); k++) { t.ro = 0; t.clk = 0; t.eval(); if (t.vo) q.pop_front(); t.ro = 1; t.eval(); t.clk = 1; t.eval(); }
            if (!q.empty()) { printf("lost %zu results\n", q.size()); return 1; }
            for (int k = 0; k < 100; k++) { t.ro = 1; tick(); }
            ns = rnd() % 4 ? 2 + rnd() % 8 : 2 + rnd() % 257; pre = rnd() & 1; spread = rnd() % 3;
            static uint32_t st[258][5]; static float o[258];
            for (int k = 0; k < ns; k++) o[k] = rnd() % 6 == 0 && k ? o[k - 1] : u01();
            std::sort(o, o + ns); if (rnd() % 4) { o[0] = 0; o[ns - 1] = 1; }
            for (int k = 0; k < ns; k++) { st[k][0] = fb(o[k]); for (int j = 1; j < 5; j++) st[k][j] = fb(rnd() % 4 ? u01() : (float)(rnd() & 1)); }
            shim_ramp_setup(st, ns, pre, spread);
            t.n_stops = ns; t.pre = pre; t.spread = spread;
            for (int k = 0; k < ns; k++) for (int j = 0; j < 5; j++) { t.rw_we = 1; t.rw_n = k; t.rw_k = j; t.rw_d = st[k][j]; tick(); }
            t.rw_we = 0; t.set_go = 1; tick(); t.set_go = 0; int w = 0; while (t.set_busy && w++ < 100000) tick(); setc += w;
        }
        int64_t g, rho; int sh = rnd() % 20;
        g = (int64_t)(rnd() & ((1ull << 22) - 1)) - (1 << 20); if (sh < 3) g = (int64_t)rnd() >> (13 + rnd() % 40); if (sh == 4) g = (int64_t)(rnd() % 5) << 19;
        int k = rnd() % 6; rho = k == 0 ? 0 : k == 1 ? (int64_t)(rnd() % 3000) : k == 2 ? (int64_t)(rnd() % (3 << 20)) : k == 3 ? (int64_t)(rnd() >> (11 + rnd() % 40)) : k == 4 ? -(int64_t)(rnd() % 1000) : (int64_t)(rnd() % 100000);
        t.vi = rnd() % 8 != 0; t.ro = rnd() % 8 != 0; t.g = g & ((1ull << 52) - 1); t.rho = rho & ((1ull << 54) - 1);
        t.clk = 0; t.eval();
        if (t.vo && t.ro) {
            exp_t e = q.front(); q.pop_front(); seen++;
            uint32_t r[4]; for (int j = 0; j < 4; j++) { int p = 63 - 21 * j; uint64_t w = (uint64_t)t.q[p / 32] | (uint64_t)(p / 32 < 2 ? t.q[p / 32 + 1] : 0) << 32; r[j] = (uint32_t)(w >> (p % 32)) & 0x1FFFFF; }
            if (memcmp(r, e.c, 16)) if (bad++ < 6) printf("n %d pre %d spread %d g %lld rho %lld: C %x %x %x %x RTL %x %x %x %x\n", ns, pre, spread, (long long)e.g, (long long)e.rho, e.c[0], e.c[1], e.c[2], e.c[3], r[0], r[1], r[2], r[3]);
        }
        if (t.vi && t.ri) { exp_t e; e.g = g; e.rho = rho; shim_ramp(g, rho, e.c); q.push_back(e); } else stalls++;
        t.clk = 1; t.eval();
    }
    printf("ramp: %ld lookups, %ld set-up clocks, %ld mismatches\n", seen, setc, bad);
    return bad != 0;
}
