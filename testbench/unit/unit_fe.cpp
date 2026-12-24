// Path front end: random paths, edge lists compared with vg_core.c.
#include "Vvg_fe.h"
#include "core_shim.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>
static uint64_t S = 88172645463325252ull;
static uint32_t rnd() { S ^= S << 13; S ^= S >> 7; S ^= S << 17; return (uint32_t)(S >> 11); }
static uint32_t fb(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float uni(float a, float b) { return a + (b - a) * (float)(rnd() & 0xFFFFFF) / 16777216.0f; }
struct edge { int32_t x0, y0, x1, y1, dir; bool operator==(const edge &o) const { return !memcmp(this, &o, sizeof(o)); } };
typedef std::vector<std::vector<edge>> shapes;
static void cap(void *u, const int32_t *e, int n) { ((shapes *)u)->push_back(std::vector<edge>((const edge *)e, (const edge *)e + n)); }
int main(int argc, char **argv)
{
    VerilatedContext ctx; Vvg_fe t(&ctx);
    long n = argc > 1 ? atol(argv[1]) : 6000, bad = 0, edges = 0, cyc = 0, tot = 0;
    if (getenv("SEED")) S += strtoull(getenv("SEED"), 0, 0) * 77777;
    static const int nw[16] = { 0, 2, 2, 1, 1, 4, 6, 2, 4, 5, 5, 5, 5, 10, 0, 0 };
    t.rst_n = 0; t.start = 0; t.clk = 0; t.eval(); t.clk = 1; t.eval(); t.rst_n = 1;
    std::deque<std::pair<long, uint32_t>> mem;
    for (long i = 0; i < n; i++) {
        std::vector<uint32_t> p;
        int cmds = 1 + rnd() % 12, wild = rnd() % 8 == 0;
        float range = wild ? 1e7f : rnd() % 3 ? 200.0f : 3000.0f;
        for (int k = 0; k < cmds; k++) {
            int op = rnd() % 40 == 0 ? rnd() % 16 : (int[]){ 0, 1, 2, 2, 2, 3, 4, 5, 6, 7, 8, 13, 14 }[rnd() % 13];
            // bits 31:8 are ignored; bits 7:5 make the command illegal
            p.push_back(op << 1 | (rnd() & 1) | (rnd() % 4 == 0 ? rnd() << 8 : 0) | (rnd() % 60 == 0 ? (rnd() & 7) << 5 : 0));
            for (int w = 0; w < nw[op]; w++)
                p.push_back(op == 13 && (w == 6 || w == 7) ? rnd() : wild && rnd() % 8 == 0 ? rnd() : fb(rnd() % 6 == 0 ? (float)(int)(rnd() % 100) : uni(-range / 4, range)));
        }
        if (rnd() % 10 == 0 && p.size() > 1) p.pop_back();
        uint32_t m[6]; for (int k = 0; k < 6; k++) m[k] = k == 0 || k == 4 ? fb(uni(-2, 2)) : k == 2 || k == 5 ? fb(uni(-100, 100)) : rnd() % 2 ? 0 : fb(uni(-1, 1));
        if (wild) for (int k = 0; k < 6; k++) if (rnd() % 6 == 0) m[k] = rnd();
        uint32_t scale = rnd() % 3 ? (rnd() % 2 ? 0 : fb(1.0f)) : fb(uni(-2, 2)), bias = rnd() % 3 ? 0 : fb(uni(-50, 50));
        shapes c, r; r.emplace_back();
        int err = shim_path(p.data(), (uint32_t)p.size(), m, scale, bias, cap, &c);
        uint32_t base = (rnd() % 16) * 4;
        std::vector<uint32_t> ram((p.size() + 48), 0xDEADBEEF); memcpy(ram.data() + base / 4, p.data(), p.size() * 4);
        t.path_addr = base; t.path_words = p.size(); t.scale = scale; t.bias = bias; for (int k = 0; k < 6; k++) t.mtx[k] = m[k];
        int stall = rnd() % 3, lat = rnd() % 60; bool done = false;
        t.start = 1; long c0 = cyc;
        for (long g = 0; !done && g < 200000; g++, cyc++) {
            t.clk = 0; t.rq_r = rnd() % 4 != 0; t.e_r = !stall || rnd() % (stall + 1) == 0;
            t.rs_v = !mem.empty() && mem.front().first <= cyc;
            if (t.rs_v) for (int k = 0; k < 16; k++) t.rs_d[k] = mem.front().second * 16 + k < ram.size() ? ram[mem.front().second * 16 + k] : 0xBADBAD;
            t.eval();
            bool rq = t.rq_v && t.rq_r, rs = t.rs_v && t.rs_r; uint32_t ra = t.rq_a;
            if (t.e_v && t.e_r) {
                if (t.e_line) { int32_t x0 = (int32_t)(t.e_x0 << 1) >> 1, y0 = (int32_t)(t.e_y0 << 1) >> 1, x1 = (int32_t)(t.e_x1 << 1) >> 1, y1 = (int32_t)(t.e_y1 << 1) >> 1;
                    if (y0 < y1) r.back().push_back({ x0, y0, x1, y1, 1 }); else if (y0 > y1) r.back().push_back({ x1, y1, x0, y0, -1 }); }
                if (t.e_last) done = true; else if (t.e_end) r.emplace_back();
            }
            t.clk = 1; t.eval(); t.start = 0;
            if (rs) mem.pop_front();
            if (rq) mem.push_back({ cyc + 1 + lat, ra });
        }
        tot += cyc - c0;
        for (int g = 0; g < 400 && (t.busy || !mem.empty()); g++, cyc++) { t.clk = 0; t.rq_r = 1; t.rs_v = !mem.empty(); t.eval(); bool rs = t.rs_v && t.rs_r, rq = t.rq_v; t.clk = 1; t.eval(); if (rs) mem.pop_front(); if (rq) mem.push_back({ 0, 0 }); }
        for (auto &s : c) edges += (long)s.size();
        if (!done || t.busy || c != r || (bool)(err & 1) != (bool)t.bad) if (bad++ < 5) {
            printf("path %ld: done %d busy %d, shapes C %zu RTL %zu, bad C %d RTL %d\n", i, done, t.busy, c.size(), r.size(), err, t.bad);
            for (size_t s = 0; s < c.size() && s < r.size(); s++) if (c[s] != r[s]) { printf("  shape %zu: edges C %zu RTL %zu\n", s, c[s].size(), r[s].size());
                for (size_t e = 0; e < c[s].size() && e < r[s].size(); e++) if (!(c[s][e] == r[s][e])) { edge a = c[s][e], b = r[s][e];
                    printf("  edge %zu C %d %d %d %d %d, RTL %d %d %d %d %d\n", e, a.x0, a.y0, a.x1, a.y1, a.dir, b.x0, b.y0, b.x1, b.y1, b.dir); break; } break; }
            printf("  cmds:"); for (size_t w = 0; w < p.size() && w < 30; w++) printf(" %x", p[w]); printf("\n");
        }
    }
    printf("front end: %ld paths, %ld edges, %ld clocks, %ld mismatches\n", n, edges, tot, bad);
    return bad != 0;
}
