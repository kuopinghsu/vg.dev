// Random shapes: covered pixels, sample masks and coverage compared with vg_core.c.
#include "Vunit_tiler.h"
#include "core_shim.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <vector>
static uint64_t S = 88172645463325252ull;
static uint32_t rnd() { S ^= S << 13; S ^= S >> 7; S ^= S << 17; return (uint32_t)(S >> 11); }
typedef std::map<uint32_t, std::pair<uint32_t, uint32_t>> pix_t;
static void cap(void *u, int x, int y, uint32_t m, uint32_t cov) { (*(pix_t *)u)[(uint32_t)y << 16 | (uint32_t)x] = { m, cov }; }
int main(int argc, char **argv)
{
    VerilatedContext ctx; Vunit_tiler t(&ctx);
    long n = argc > 1 ? atol(argv[1]) : 1500, big = argc > 2 ? atol(argv[2]) : 0, bad = 0, edges = 0, cyc = 0, px = 0, spill = 0, dup = 0;
    static const int VF = 13;
    t.rst_n = 0; t.start = 0; t.i_v = 0; t.clk = 0; t.eval(); t.clk = 1; t.eval(); t.rst_n = 1; 
    std::vector<uint32_t> ram; std::deque<std::pair<long, uint32_t>> rq;
    if (getenv("SEED")) S += strtoull(getenv("SEED"), 0, 0) * 77777;
    for (long i = 0; i < n; i++) {
        shim_ras_t r; memset(&r, 0, sizeof r);
        r.w = 1 + rnd() % (rnd() % 4 ? 200 : 900); r.h = 1 + rnd() % (rnd() % 4 ? 100 : 400); r.ns = (int[]){ 1, 1, 4, 32 }[rnd() % 4]; r.aa = rnd() % 3;
        r.sink = rnd() % 3 == 0; r.even_odd = rnd() & 1; r.scissor_n = rnd() % 3 ? -1 : rnd() % 8 == 0 ? 0 : 1 + rnd() % 32;
        for (int k = 0; k < 32; k++) { r.rect[k][0] = (int)(rnd() % 300) - 50; r.rect[k][1] = (int)(rnd() % 200) - 50; r.rect[k][2] = (int)(rnd() % 120) - 5; r.rect[k][3] = (int)(rnd() % 60) - 3; }
        std::vector<int32_t> e; int kind = rnd() % 6, ne = big ? big + rnd() % big : kind < 4 ? 1 + rnd() % 30 : 100 + rnd() % 900;
        auto pt = [&](int32_t *p) { int o = rnd() % 5 == 0 ? 400 : 0; p[0] = (int32_t)((int64_t)(rnd() % ((r.w + 2 * o + 4) << 8)) * 32) - ((o + 2) << VF); p[1] = (int32_t)((int64_t)(rnd() % ((r.h + 2 * o + 4) << 8)) * 32) - ((o + 2) << VF);
            if (rnd() % 4 == 0) { p[0] = p[0] >> VF << VF; p[1] = p[1] >> VF << VF; } };
        int32_t a[2], b[2], f[2]; pt(a); f[0] = a[0]; f[1] = a[1];
        for (int k = 0; k < ne; k++) {
            if (kind == 4 || kind == 5) { b[0] = a[0] + (int)(rnd() % 40000) - 20000; b[1] = a[1] + (int)(rnd() % 40000) - 20000; if (kind == 5 && rnd() % 50 == 0) pt(b); }
            else pt(b);
            if (k == ne - 1 && rnd() % 5) { b[0] = f[0]; b[1] = f[1]; }
            e.insert(e.end(), { a[0], a[1], b[0], b[1] }); a[0] = b[0]; a[1] = b[1];
        }
        pix_t c, q; int smp_n, smp_r;
        shim_raster(&r, e.data(), ne, cap, &c, &smp_n, &smp_r);
        t.w = r.w; t.h = r.h; t.ns = r.ns; t.smp_n = smp_n; t.smp_r = smp_r; t.pat = r.ns == 32 ? 2 : r.ns == 4 ? 1 : r.aa == 0 ? 0 : r.aa == 1 ? 1 : 3;
        t.sink = r.sink; t.even_odd = r.even_odd; t.sc_en = r.scissor_n >= 0; t.sc_n = r.scissor_n < 0 ? 0 : r.scissor_n;
        unsigned long pos = 0; memset(&t.rect, 0, sizeof t.rect);
        for (int k = 0; k < 32; k++) for (int j = 0; j < 4; j++) { int64_t v = j < 2 ? r.rect[k][j] : (int64_t)r.rect[k][j - 2] + r.rect[k][j]; if (r.rect[k][2] <= 0 || r.rect[k][3] <= 0) v = 0;
            v = v < 0 ? 0 : v > 16384 ? 16384 : v; for (int m = 0; m < 15; m++, pos++) if (v >> m & 1) t.rect[pos / 32] |= 1u << (pos % 32); }
        bool done = false; size_t k = 0; t.start = 1; int stall = rnd() % 3, wpend = 0; bool sp = false; long quiet = 0;
        for (long g = 0; g < 80000000 && quiet < 4; g++, cyc++) {
            t.clk = 0;
            t.i_v = k < (size_t)ne && !t.start && rnd() % 8 != 0; t.i_line = 1; t.i_end = t.i_last = k == (size_t)ne - 1;
            if (k < (size_t)ne) { t.i_x0 = e[4 * k] & 0x7FFFFFFF; t.i_y0 = e[4 * k + 1] & 0x7FFFFFFF; t.i_x1 = e[4 * k + 2] & 0x7FFFFFFF; t.i_y1 = e[4 * k + 3] & 0x7FFFFFFF; }
            t.o_r = !stall || rnd() % (stall + 1) == 0; t.wq_r = rnd() % 4 != 0; t.rq_r = rnd() % 4 != 0; t.w_idle = wpend == 0;
            t.rs_v = !rq.empty() && rq.front().first <= cyc;
            if (t.rs_v) for (int j = 0; j < 16; j++) t.rs_d[j] = ram[(rq.front().second - 0x4000) * 16 + j];
            t.eval();
            bool ia = t.i_v && t.i_r, wa = t.wq_v && t.wq_r, ra = t.rq_v && t.rq_r, rs = t.rs_v && t.rs_r; uint32_t raddr = t.rq_a;
            if (wa) { size_t o = (t.wq_a - 0x4000) * 16; if (ram.size() < o + 16) ram.resize(o + 4096); for (int j = 0; j < 16; j++) ram[o + j] = t.wq_d[j]; wpend = 5; sp = true; } else if (wpend) wpend--;
            if (t.o_v && t.o_r) for (int j = 0; j < 64; j++) if (t.o_px >> j & 1) { auto &z = q[(uint32_t)t.o_y << 16 | (uint32_t)(t.o_x + j)]; if (z.first) dup++; z = { t.o_smp, t.o_cov }; }
            if (t.done) done = true;
            quiet = done && !t.busy ? quiet + 1 : 0;
            t.clk = 1; t.eval(); t.start = 0;
            if (ia) k++; if (rs) rq.pop_front(); if (ra) rq.push_back({ cyc + 20, raddr });
        }
        spill += sp; edges += ne; px += (long)c.size();
        if (r.ns > 1 || r.sink) for (auto *z : { &c, &q }) for (auto &v : *z) v.second.second = 0;       // coverage is not used there
        if (!done || c != q || dup) if (bad++ < 6) {
            printf("shape %ld: %dx%d ns %d aa %d sink %d eo %d sc %d, %d edges kind %d spilled %d: done %d, pixels C %zu RTL %zu dup %ld\n", i, r.w, r.h, r.ns, r.aa, r.sink, r.even_odd, r.scissor_n, ne, kind, sp, done, c.size(), q.size(), dup);
            int sh = 0; for (auto &v : c) if (!q.count(v.first) || q[v.first] != v.second) { printf("  (%d,%d) C %08x/%x RTL %08x/%x\n", v.first & 0xFFFF, v.first >> 16, v.second.first, v.second.second, q[v.first].first, q[v.first].second);
                if (smp_n == 1 && !sh) for (int k = 0; k < ne; k++) { int X = v.first & 0xFFFF, Y = v.first >> 16; if (shim_first_px(&e[4 * k], Y * 8192 + 4096, 0) == X)
                    printf("    edge %d: %.3f %.3f - %.3f %.3f\n", k, e[4*k] / 8192., e[4*k+1] / 8192., e[4*k+2] / 8192., e[4*k+3] / 8192.); }
                if (++sh == 3) break; }
            if (!sh) for (auto &v : q) if (!c.count(v.first)) { printf("  (%d,%d) extra %08x\n", v.first & 0xFFFF, v.first >> 16, v.second.first); break; }
            dup = 0;
            if (!done) return 1;
        }
    }
    printf("rasteriser: %ld shapes (%ld spilled), %ld edges, %ld pixels, %ld clocks, %ld mismatches\n", n, spill, edges, px, cyc, bad);
    return bad != 0;
}
