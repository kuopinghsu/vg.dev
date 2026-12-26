// Texture unit against tex_sample() of vg_core.c: random images, formats, matrices, qualities, tilings.
#include "Vunit_tex.h"
#include "core_shim.h"
#include "vg_reg.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>
static uint64_t S = 88172645463325252ull;
static uint64_t rnd() { S ^= S << 13; S ^= S >> 7; S ^= S << 17; return S; }
static uint32_t fb(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float u01() { return (float)(rnd() & 0xFFFFFF) / 16777216.0f; }
static float sg(float s) { return (u01() * 2 - 1) * s; }
struct exp_t { int un, x, y; uint32_t c[4]; };
int main(int argc, char **argv)
{
    VerilatedContext ctx; Vunit_tex t(&ctx);
    long n = argc > 1 ? atol(argv[1]) : 1500, bad = 0; int only = argc > 2 ? atoi(argv[2]) : -1;
    if (getenv("SEED")) S += strtoull(getenv("SEED"), 0, 0) * 77777;
    long seen[4] = { 0 }, clk[4] = { 0 }, hit[4] = { 0 }, miss[4] = { 0 };
    static uint8_t mem[1 << 22]; for (auto &b : mem) b = (uint8_t)rnd();
    auto tick = [&] { t.clk = 0; t.eval(); t.clk = 1; t.eval(); };
    t.rst_n = 0; t.vi = 0; t.ro = 1; t.we = 0; t.go = 0; t.rs_v = 0; t.rq_r = 1; t.cache_en = 1; tick(); tick(); t.rst_n = 1;
    long cyc = 0;
    static const uint32_t fm[][2] = {
        { VG_PIXBITS(8,8,8,8,0,5,VG_PIX_SRGB), VG_PIXSHIFT(24,16,8,0) }, { VG_PIXBITS(8,8,8,8,0,5,VG_PIX_SRGB|VG_PIX_PRE), VG_PIXSHIFT(16,8,0,24) },
        { VG_PIXBITS(8,8,8,0,0,5,VG_PIX_SRGB), VG_PIXSHIFT(24,16,8,0) }, { VG_PIXBITS(5,6,5,0,0,4,VG_PIX_SRGB), VG_PIXSHIFT(11,5,0,0) },
        { VG_PIXBITS(4,4,4,4,0,4,0), VG_PIXSHIFT(12,8,4,0) }, { VG_PIXBITS(0,0,0,0,8,3,VG_PIX_SRGB|VG_PIX_LUM), 0 }, { VG_PIXBITS(0,0,0,8,0,3,0), 0 },
        { VG_PIXBITS(0,0,0,0,1,0,VG_PIX_LUM), 0 }, { VG_PIXBITS(0,0,0,4,0,2,0), 0 }, { VG_PIXBITS(0,0,0,1,0,0,0), 0 }, { VG_PIXBITS(5,5,5,1,0,4,VG_PIX_SRGB), VG_PIXSHIFT(11,6,1,0) } };
    for (long i = 0; i < n; i++) {
        int en = 1 + rnd() % 3, q = only >= 0 ? only : rnd() % 3, big = rnd() % 4 == 0; static uint32_t r[2][128]; bool pj = false; int kinds = 0;
        for (int u = 0; u < 2; u++) {
            memset(r[u], 0, sizeof r[u]); uint32_t *p = r[u]; int f = rnd() % 11, l2 = fm[f][0] >> 20 & 7;
            int w = 1 + rnd() % (big ? 400 : 60), h = 1 + rnd() % (big ? 300 : 60), org = rnd() % 3 ? 0 : rnd() % 40; if (rnd() & 1) { w = 1 << rnd() % (big ? 9 : 7); h = 1 << rnd() % (big ? 9 : 7); }
            p[VG_TEX_PIXBITS / 4] = fm[f][0]; p[VG_TEX_PIXSHIFT / 4] = fm[f][1]; p[VG_TEX_ORG_X / 4] = org; p[VG_TEX_TILING / 4] = rnd() & 3;
            int tl = rnd() % 3 == 0, oy = rnd() % 3 ? 0 : rnd() % 8; p[VG_TEX_LAYOUT / 4] = tl; p[VG_TEX_ORG_Y / 4] = oy;
            int qu = only >= 0 ? only : rnd() % 4 ? q : rnd() % 3; p[VG_TEX_QUALITY / 4] = qu; if (en >> u & 1) kinds |= 1 << qu;
            int lv = qu == 2 ? 1 + rnd() % 8 : 1; p[VG_TEX_LEVELS / 4] = lv;
            for (int l = 0; l < lv; l++) {
                int lw = w >> l ? w >> l : 1, lh = h >> l ? h >> l : 1, st = (((lw + (l ? 0 : org)) << l2) + 31) / 32 * 4 + 4 * (rnd() % 3); uint32_t a = 4 * (rnd() % 1000) + 200000u * (l > 3 ? 3 : l) + 1600000u * u;
                if (l == 0 && (long)st * h > 700000) st = 700000 / h & ~3;
                if (tl) { st = (int)VG_TILED_STRIDE(((size_t)(lw + (l ? 0 : org)) << l2) / 8 + 1) + 256 * (rnd() % 2); a = (a + 2047) & ~2047u; }
                else if (rnd() % 4 == 0) { a += st * (lh - 1 + oy); st = -st; }   // upside down: row 0, behind the offset, is the last one
                p[VG_TEX_LV(l, 0) / 4] = a; p[VG_TEX_LV(l, 1) / 4] = st; p[VG_TEX_LV(l, 2) / 4] = lw; p[VG_TEX_LV(l, 3) / 4] = lh;
            }
            float sc = powf(2.0f, sg(rnd() % 3 ? 1 : 3)), an = rnd() % 3 ? 0 : sg(3.2f), sx = sc * (rnd() % 4 ? 1 : 1 + u01() * 4), tx = sg(200), ty = sg(200);
            if (rnd() % 3 == 0) { sc = sx = 1; tx = floorf(tx); ty = floorf(ty); }
            float M[9] = { sx * cosf(an), -sc * sinf(an), tx, sx * sinf(an), sc * cosf(an), ty, 0, 0, 1 };
            if (rnd() % 4 == 0) { M[6] = sg(0.004f); M[7] = sg(0.004f); M[8] = 1 + sg(0.5f); p[VG_TEX_PROJ / 4] = 1; if (en >> u & 1) pj = true; }
            for (int k = 0; k < 9; k++) p[VG_TEX_MATRIX(k) / 4] = fb(M[k]);
            for (int k = 0; k < 4; k++) p[VG_TEX_FILL(k) / 4] = fb(u01());
            shim_tex_t o; shim_tex_setup(u, p, mem, &o);
            auto wr = [&](int k, int x, uint64_t d) { t.we = 1; t.un_w = u; t.kind = k; t.idx = x; t.wd = d; tick(); t.we = 0; };
            wr(0, 0, (uint64_t)fm[f][1] << 32 | fm[f][0]); wr(1, 0, (uint64_t)((uint32_t)oy << 10 | (uint32_t)tl << 9 | (p[VG_TEX_PROJ / 4] & 1) << 8 | (uint32_t)o.levels << 4 | (uint32_t)qu << 2 | p[VG_TEX_TILING / 4]) << 32 | (uint32_t)org);
            for (int k = 0; k < 9; k++) wr(2, k, (uint64_t)o.m[k]);
            for (int l = 0; l < lv; l++) { wr(3, l, (uint64_t)p[VG_TEX_LV(l, 1) / 4] << 32 | p[VG_TEX_LV(l, 0) / 4]); wr(4, l, (uint64_t)p[VG_TEX_LV(l, 3) / 4] << 32 | p[VG_TEX_LV(l, 2) / 4]); }
            wr(5, 0, (uint64_t)o.fill[0] << 21 | o.fill[1]); wr(5, 1, (uint64_t)o.fill[2] << 21 | o.fill[3]);
        }
        t.en = en; t.cache_en = rnd() % 10 != 0; t.go = 1; tick(); t.go = 0;
        std::deque<exp_t> eq; std::deque<std::pair<long, uint32_t>> rq;
        int np = only < 0 && q == 2 ? 200 : 600, x0 = rnd() % 300, y0 = rnd() % 300, wd = 8 + rnd() % 60, slow = rnd() % 3 == 0, lat = 10 + rnd() % 60; long done = 0, sent = 0, total = np * (en == 3 ? 2 : 1), c0 = cyc, hh = 0, mm = 0;
        for (long guard = 0; done < total && guard < 60000; guard++, cyc++) {
            int px = (int)(sent / (en == 3 ? 2 : 1)), un = en == 3 ? (int)(sent & 1) ^ 1 : en >> 1, x = x0 + px % wd, y = y0 + px / wd;
            t.clk = 0; t.vi = sent < total && (!slow || rnd() % 4 != 0); t.un = un; t.x = x; t.y = y; t.ro = !slow || rnd() % 3 != 0; t.rq_r = !slow || rnd() % 3 != 0;
            t.rs_v = !rq.empty() && rq.front().first <= cyc && (!slow || rnd() % 4 != 0);
            if (t.rs_v) memcpy(&t.rs_w, mem + rq.front().second, t.line);
            t.eval(); hh += t.n_hit; mm += t.n_miss;
            bool rs = t.rs_v && t.rs_r, ra = t.rq_v && t.rq_r; uint32_t ad = t.rq_b;
            if (ra && (size_t)ad >= sizeof mem) { printf("draw %ld: read outside memory, address %x\n", i, ad); return 1; }
            if (t.vo && t.ro) {
                exp_t e = eq.front(); eq.pop_front(); done++; guard = 0; uint32_t c[4] = { t.r, t.g, t.b, t.a };
                if (e.un != t.uno || memcmp(c, e.c, 16)) if (bad++ < 8) {
                    uint32_t *p = r[e.un]; printf("draw %ld en %d unit %d/%d (%d,%d) q %d til %d lv %d proj %d %dx%d: C %x %x %x %x RTL %x %x %x %x\n", i, en, e.un, t.uno, e.x, e.y, p[VG_TEX_QUALITY / 4], p[VG_TEX_TILING / 4], p[VG_TEX_LEVELS / 4], p[VG_TEX_PROJ / 4],
                        p[VG_TEX_LV(0, 2) / 4], p[VG_TEX_LV(0, 3) / 4], e.c[0], e.c[1], e.c[2], e.c[3], c[0], c[1], c[2], c[3]); }
            }
            if (t.vi && t.ri) { exp_t e; e.un = un; e.x = x; e.y = y; shim_tex(un, x, y, e.c); eq.push_back(e); sent++; }
            t.clk = 1; t.eval();
            if (rs) rq.pop_front(); if (ra) rq.push_back({ cyc + lat, ad });
        }
        if (done < total) { printf("draw %ld en %d: hangs after %ld of %ld\n", i, en, done, total); for (int u = 0; u < 2; u++) { uint32_t *p = r[u]; printf("  unit %d q %d til %d lv %d proj %d %dx%d\n", u, p[VG_TEX_QUALITY / 4], p[VG_TEX_TILING / 4], p[VG_TEX_LEVELS / 4], p[VG_TEX_PROJ / 4], p[VG_TEX_LV(0, 2) / 4], p[VG_TEX_LV(0, 3) / 4]); } printf("  sent %ld busy %d ri %d rq_v %d rs_r %d rs_v %d vo %d slow %d\n", sent, t.busy, t.ri, t.rq_v, t.rs_r, t.rs_v, t.vo, slow); return 1; }
        for (int k = 0; k < 40 && t.busy; k++) { tick(); cyc++; } if (t.busy) { printf("draw %ld: still busy\n", i); return 1; }
        int cl = pj ? 3 : kinds == 1 ? 0 : kinds == 2 ? 1 : 2; if (!slow && t.cache_en) { seen[cl] += total; clk[cl] += cyc - c0; hit[cl] += hh; miss[cl] += mm; }
    }
    static const char *nm[4] = { "nearest", "bilinear", "EWA", "projective" };
    for (int k = 0; k < 4; k++) if (seen[k]) printf("  %-10s %7ld samples, %.2f clk each, hit rate %.1f %%\n", nm[k], seen[k], (double)clk[k] / seen[k], 100.0 * hit[k] / (hit[k] + miss[k]));
    printf("texture: %ld draws, %ld mismatches\n", n, bad);
    return bad != 0;
}
