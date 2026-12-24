// Gradient coordinates against grad_linear() and grad_radial() of vg_core.c.
#include "Vvg_grad.h"
#include "core_shim.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
static uint64_t S = 88172645463325252ull;
static uint64_t rnd() { S ^= S << 13; S ^= S >> 7; S ^= S << 17; return S; }
static uint32_t fb(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float u01() { return (float)(rnd() & 0xFFFFFF) / 16777216.0f; }
static float sg(float s) { return (u01() * 2 - 1) * s; }
int main(int argc, char **argv)
{
    VerilatedContext ctx; Vvg_grad t(&ctx);
    long n = argc > 1 ? atol(argv[1]) : 3000000, bad = 0, seen[2] = { 0, 0 }, clk[2] = { 0, 0 };
    auto tick = [&] { t.clk = 0; t.eval(); t.clk = 1; t.eval(); };
    t.rst_n = 0; t.vi = 0; t.ro = 1; tick(); tick(); t.rst_n = 1;
    std::deque<std::pair<int64_t, int64_t>> q; int radial = 0, slow = 0;
    for (long i = 0; i < n; i++) {
        if (i % 4000 == 0) {
            t.vi = 0; t.ro = 1;
            for (int k = 0; k < 2000 && !q.empty(); k++) { t.clk = 0; t.eval(); if (t.vo) q.pop_front(); t.clk = 1; t.eval(); }
            if (!q.empty() || t.busy) { printf("lost %zu results, busy %d\n", q.size(), t.busy); return 1; }
            uint32_t k[10]; int64_t o[10]; float sc = powf(2.0f, sg(rnd() % 4 ? 8 : 20)); radial = rnd() % 3 != 0; slow = rnd() & 1;
            float a = sg(0.95f), b = sg(0.95f); if (rnd() % 3 == 0) a = b = 0; float l = sqrtf(a * a + b * b); if (l > 0.99f) { a *= 0.98f / l; b *= 0.98f / l; }
            for (int j = 0; j < 6; j++) k[j] = fb(j % 3 == 2 ? sg(3) * sc * 200 : sg(1) * sc);
            k[6] = fb(fabsf(sg(4) * sc)); k[7] = fb(a); k[8] = fb(b); k[9] = fb(1.0f / (1 - a * a - b * b));
            if (rnd() % 40 == 0) for (int j = 0; j < 10; j++) if (rnd() % 3 == 0) k[j] = (uint32_t)rnd();
            shim_grad_setup(k, o);
            t.radial = radial; memset(&t.gm, 0, sizeof t.gm); int p = 0;
            for (int j = 0; j < 6; j++) for (int m = 0; m < 57; m++, p++) if (o[j] >> m & 1) t.gm[p / 32] |= 1u << (p % 32);
            t.rho_l = (uint32_t)o[6]; t.fx = o[7] & 0xFFFFFF; t.fy = o[8] & 0xFFFFFF; t.gd = o[9] & ((1ull << 33) - 1);
            for (int j = 0; j < 4; j++) tick();
        }
        int x = rnd() % (rnd() % 4 ? 800 : 16384), y = rnd() % (rnd() % 4 ? 600 : 16384);
        t.vi = slow ? rnd() % 8 != 0 : 1; t.ro = slow ? rnd() % 4 != 0 : 1; t.x = x; t.y = y;
        t.clk = 0; t.eval(); clk[radial]++;
        if (t.vo && t.ro) {
            auto e = q.front(); q.pop_front(); seen[radial]++;
            int64_t g = (int64_t)(t.g << 12) >> 12, r = (int64_t)(t.rho << 10) >> 10;
            if (g != e.first || r != e.second) if (bad++ < 6) printf("radial %d: C g %lld rho %lld RTL g %lld rho %lld\n", radial, (long long)e.first, (long long)e.second, (long long)g, (long long)r);
        }
        if (t.vi && t.ri) { int64_t g, r; shim_grad(radial, x, y, &g, &r); q.push_back({ g, r }); }
        t.clk = 1; t.eval();
    }
    printf("gradient: %ld linear (%.2f clk/px), %ld radial (%.2f clk/px), %ld mismatches\n", seen[0], (double)clk[0] / seen[0], seen[1], (double)clk[1] / seen[1], bad);
    return bad != 0;
}
