// Random draws of 1 to 16 shapes, often as small as the pieces of a stroke: covered pixels, sample masks and coverage of every shape compared
// with vg_core.c.  The memory answers after 5 to 125 clocks, not evenly.
// Then four draws around the limit of 262144 edges per shape: one more, and nothing of the draw appears.
// Last a clear of 20x20 pixels on a surface of 4000x4000: the time must not depend on the surface.
#include "Vunit_tiler.h"
#include "core_shim.h"
#include <algorithm>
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
    long n = argc > 1 ? atol(argv[1]) : 1500, big = argc > 2 ? atol(argv[2]) : 0, bad = 0, edges = 0, cyc = 0, px = 0, spill = 0, dup = 0; uint8_t sh0 = 0;
    static const int VF = 13;
    t.rst_n = 0; t.start = 0; t.i_v = 0; t.clk = 0; t.eval(); t.clk = 1; t.eval(); t.rst_n = 1; 
    std::vector<uint32_t> ram; std::deque<std::pair<long, uint32_t>> rq;
    if (getenv("SEED")) S += strtoull(getenv("SEED"), 0, 0) * 77777;
    static const int MAXE = 262144;
    for (long i = 0; i < n + 5; i++) {
        const bool small = i == n + 4;
        const int lim = i < n || small ? 0 : MAXE - 1 + (int)(i - n);      // edges of the first shape
        shim_ras_t r; memset(&r, 0, sizeof r);
        r.w = 1 + rnd() % (rnd() % 4 ? 200 : 900); r.h = 1 + rnd() % (rnd() % 4 ? 100 : 400); r.ns = (int[]){ 1, 1, 4, 32 }[rnd() % 4]; r.aa = rnd() % 3;
        r.sink = rnd() % 3 == 0; r.even_odd = rnd() & 1; r.scissor_n = rnd() % 2 ? -1 : rnd() % 8 == 0 ? 0 : 1 + rnd() % (rnd() % 2 ? 3 : 32);
        for (int k = 0; k < 32; k++) { r.rect[k][0] = (int)(rnd() % 300) - 50; r.rect[k][1] = (int)(rnd() % 200) - 50; r.rect[k][2] = (int)(rnd() % 120) - 5; r.rect[k][3] = (int)(rnd() % 60) - 3; }
        int ns = 1 + (rnd() % 2 ? rnd() % (big ? 4 : 16) : 0), smp_n, smp_r; std::vector<int32_t> es[16]; std::vector<int> fin; pix_t cs[16], qs[16]; int kind = 0; if (lim) { ns = 2; r.scissor_n = -1; }
        if (small) { r.w = r.h = 4000; r.scissor_n = ns = 1; r.rect[0][0] = r.rect[0][1] = 3000; r.rect[0][2] = r.rect[0][3] = 20; }
          // fin: number of edges up to the end of a shape
        std::vector<int32_t> flat;
        for (int m = 0; m < ns; m++) {
        std::vector<int32_t> &e = es[m]; kind = rnd() % (ns > 4 ? 12 : 7); int ne = big ? big + rnd() % big : kind >= 6 ? 3 + rnd() % 5 : kind < 4 ? 1 + rnd() % 30 : 100 + rnd() % 900;
        auto pt = [&](int32_t *p) { int o = rnd() % 5 == 0 ? 400 : 0; p[0] = (int32_t)((int64_t)(rnd() % ((r.w + 2 * o + 4) << 8)) * 32) - ((o + 2) << VF); p[1] = (int32_t)((int64_t)(rnd() % ((r.h + 2 * o + 4) << 8)) * 32) - ((o + 2) << VF);
            if (rnd() % 4 == 0) { p[0] = p[0] >> VF << VF; p[1] = p[1] >> VF << VF; } };
        int32_t a[2], b[2], f[2]; pt(a); f[0] = a[0]; f[1] = a[1];
        for (int k = 0; k < ne; k++) {
            if (kind >= 6) { b[0] = f[0] + (int)(rnd() % 80000) - 40000; b[1] = f[1] + (int)(rnd() % 80000) - 40000; }
            else if (kind == 4 || kind == 5) { b[0] = a[0] + (int)(rnd() % 40000) - 20000; b[1] = a[1] + (int)(rnd() % 40000) - 20000; if (kind == 5 && rnd() % 50 == 0) pt(b); }
            else pt(b);
            if (k == ne - 1 && rnd() % 5) { b[0] = f[0]; b[1] = f[1]; }
            e.insert(e.end(), { a[0], a[1], b[0], b[1] }); a[0] = b[0]; a[1] = b[1];
        }
        if (lim) {              // the whole surface; all other edges are above it: counted, never stored
            const int32_t W = r.w * 8192, H = r.h * 8192;
            e = { 0, 0, 0, H, W, H, W, 0 }; ne = m ? 2 : lim;
            for (int k = 2; k < ne; k++) e.insert(e.end(), { 0, k & 1 ? -90000 : -80000, 0, k & 1 ? -80000 : -90000 });
        }
        if (small) { e = { 0, 0, 0, r.h * 8192, r.w * 8192, r.h * 8192, r.w * 8192, 0 }; ne = 2; }
        shim_raster(&r, e.data(), ne, cap, &cs[m], &smp_n, &smp_r);
        if (lim > MAXE) cs[m].clear();                            // the core drops all shapes of the draw
        flat.insert(flat.end(), e.begin(), e.end()); fin.push_back((int)flat.size() / 4 - 1);
        }
        const std::vector<int32_t> &e = flat; const int ne = (int)flat.size() / 4; size_t cur = 0;
        t.w = r.w; t.h = r.h; t.ns = r.ns; t.smp_n = smp_n; t.smp_r = smp_r; t.pat = r.ns == 32 ? 2 : r.ns == 4 ? 1 : r.aa == 0 ? 0 : r.aa == 1 ? 1 : 3;
        t.sink = r.sink; t.even_odd = r.even_odd; t.sc_en = r.scissor_n >= 0; t.sc_n = r.scissor_n < 0 ? 0 : r.scissor_n;
        unsigned long pos = 0; memset(&t.rect, 0, sizeof t.rect);
        for (int k = 0; k < 32; k++) for (int j = 0; j < 4; j++) { int64_t v = j < 2 ? r.rect[k][j] : r.rect[k][j] <= 0 ? 0 : (int64_t)r.rect[k][j - 2] + r.rect[k][j];      // like vg_regs
            v = v < 0 ? 0 : v > 16384 ? 16384 : v; for (int m = 0; m < 15; m++, pos++) if (v >> m & 1) t.rect[pos / 32] |= 1u << (pos % 32); }
        std::vector<int> em; for (int m = 0; m < ns; m++) if (!cs[m].empty()) em.push_back(m);     // only shapes with pixels are counted
        bool done = false, over = false, err = false, waits = false; long late = 0; size_t k = 0; t.start = 1; int stall = rnd() % 3, wpend = 0; bool sp = false; long quiet = 0, took = cyc; const int lat = 5 + (int)(rnd() % 4) * 40;
        for (long g = 0; g < 80000000 && quiet < 40; g++, cyc++) {
            t.clk = 0;
            t.i_v = k < (size_t)ne && g > 7 && (waits || rnd() % 8 != 0);      /* an edge that waits stays */ t.i_line = 1; t.i_end = k == (size_t)fin[cur]; t.i_last = k == (size_t)ne - 1;
            if (k < (size_t)ne) { t.i_x0 = e[4 * k] & 0x7FFFFFFF; t.i_y0 = e[4 * k + 1] & 0x7FFFFFFF; t.i_x1 = e[4 * k + 2] & 0x7FFFFFFF; t.i_y1 = e[4 * k + 3] & 0x7FFFFFFF; }
            t.o_r = !stall || rnd() % (stall + 1) == 0; t.wq_r = rnd() % 4 != 0; t.rq_r = rnd() % 4 != 0; t.w_idle = wpend == 0;
            t.rs_v = !rq.empty() && rq.front().first <= cyc;
            if (t.rs_v) for (int j = 0; j < 16; j++) t.rs_d[j] = ram[(rq.front().second - 0x4000) * 16 + j];
            t.eval();
            bool ia = t.i_v && t.i_r, wa = t.wq_v && t.wq_r, ra = t.rq_v && t.rq_r, rs = t.rs_v && t.rs_r; uint32_t raddr = t.rq_a; waits = t.i_v && !ia;
            if (wa) { size_t o = (t.wq_a - 0x4000) * 16; if (ram.size() < o + 16) ram.resize(o + 4096); for (int j = 0; j < 16; j++) ram[o + j] = t.wq_d[j]; wpend = lat; sp = true; } else if (wpend) wpend--;
            if (over && t.o_v) late++;              // busy fell too early: the core would have finished
            if (done && !t.busy) over = true;
            if (t.o_v && t.o_r) for (int j = 0; j < 64; j++) if (t.o_px >> j & 1) { size_t nr = (uint8_t)(t.o_sh - sh0 - 1); if (nr >= em.size()) { dup++; break; } auto &z = qs[em[nr]][(uint32_t)t.o_y << 16 | (uint32_t)(t.o_x + j)]; if (z.first) dup++; z = { t.o_smp, t.o_cov }; }
            if (t.done) done = true;
            quiet = done && !t.busy ? quiet + 1 : 0;
            t.clk = 1; t.eval(); t.start = 0; if (t.err) err = true;
            if (ia) { if (k == (size_t)fin[cur]) cur++; k++; } if (rs) rq.pop_front(); if (ra) { long at = cyc + lat + (rnd() % 4 == 0 ? rnd() % 9 : 0); rq.push_back({ rq.empty() ? at : std::max(at, rq.back().first), raddr }); }
        }
        took = cyc - took;
        int64_t ar[4] = { 1 << 20, 1 << 20, 0, 0 };            // the area, from the rectangles as software writes them
        if (r.scissor_n < 0) { ar[0] = ar[1] = 0; ar[2] = r.w; ar[3] = r.h; }
        for (int k = 0; k < r.scissor_n; k++) { const int32_t *z = r.rect[k]; if (z[2] <= 0 || z[3] <= 0 || z[0] + z[2] <= 0 || z[1] + z[3] <= 0) continue;
            for (int j = 0; j < 2; j++) { ar[j] = std::min(ar[j], (int64_t)std::max(z[j], 0)); ar[j + 2] = std::max(ar[j + 2], (int64_t)z[j] + z[j + 2]); } }
        ar[2] = std::min(ar[2], (int64_t)r.w); ar[3] = std::min(ar[3], (int64_t)r.h);
        const bool some = ar[0] < ar[2] && ar[1] < ar[3];
        if (some != t.a_some || (some && (ar[0] != t.a_x0 || ar[1] != t.a_y0 || ar[2] != t.a_x1 || ar[3] != t.a_y1)))
            if (bad++ < 6) printf("draw %ld: area %d,%d to %d,%d (%d) instead of %d,%d to %d,%d (%d)\n", i, t.a_x0, t.a_y0, t.a_x1, t.a_y1, t.a_some, (int)ar[0], (int)ar[1], (int)ar[2], (int)ar[3], some);
        if (small && took > 400) { bad++; printf("a clear of 20x20 pixels takes %ld clocks\n", took); }
        if (err != (lim > MAXE)) { bad++; printf("draw %ld, first shape with %d edges: error flag %d\n", i, lim, err); }
        spill += sp; edges += ne; sh0 = (uint8_t)(sh0 + em.size());
        for (int m = 0; m < ns; m++) {
        pix_t &c = cs[m], &q = qs[m]; const std::vector<int32_t> &e = es[m]; const int ne = (int)e.size() / 4; px += (long)c.size();
        if (r.ns > 1 || r.sink) for (auto *z : { &c, &q }) for (auto &v : *z) v.second.second = 0;       // coverage is not used there
        if (!done || c != q || dup || late) if (bad++ < 6) {
            printf("draw %ld shape %d of %d: %dx%d ns %d aa %d sink %d eo %d sc %d, %d edges kind %d spilled %d: done %d, %ld words after busy, pixels C %zu RTL %zu dup %ld\n", i, m + 1, ns, r.w, r.h, r.ns, r.aa, r.sink, r.even_odd, r.scissor_n, ne, kind, sp, done, late, c.size(), q.size(), dup);
            int sh = 0; for (auto &v : c) if (!q.count(v.first) || q[v.first] != v.second) { printf("  (%d,%d) C %08x/%x RTL %08x/%x\n", v.first & 0xFFFF, v.first >> 16, v.second.first, v.second.second, q[v.first].first, q[v.first].second);
                if (smp_n == 1 && !sh) for (int k = 0; k < ne; k++) { int X = v.first & 0xFFFF, Y = v.first >> 16; if (shim_first_px(&e[4 * k], Y * 8192 + 4096, 0) == X)
                    printf("    edge %d: %.3f %.3f - %.3f %.3f\n", k, e[4*k] / 8192., e[4*k+1] / 8192., e[4*k+2] / 8192., e[4*k+3] / 8192.); }
                if (++sh == 3) break; }
            if (!sh) for (auto &v : q) if (!c.count(v.first)) { printf("  (%d,%d) extra %08x\n", v.first & 0xFFFF, v.first >> 16, v.second.first); break; }
            dup = 0;
            if (!done) return 1;
        }
        }
    }
    printf("rasteriser: %ld draws (%ld spilled), %ld edges, %ld pixels, %ld clocks, %ld mismatches\n", n + 5, spill, edges, px, cyc, bad);
    return bad != 0;
}
