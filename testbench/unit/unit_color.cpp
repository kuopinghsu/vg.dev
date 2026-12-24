// Random and corner-case check of the colour blocks against vg_core.c.
#include "Vunit_color.h"
#include "core_shim.h"
#include <deque>
#include <cstdio>
#include <cstdlib>
static uint64_t S = 88172645463325252ull;
static uint64_t rnd() { S ^= S << 13; S ^= S >> 7; S ^= S << 17; return S; }
static uint32_t chan() {
    switch (rnd() % 8) { case 0: return 0; case 1: return 1u << 20; case 2: return rnd() % 64; case 3: return (1u << 20) - rnd() % 64;
    case 4: return rnd() % 70000; default: return rnd() % ((1u << 20) + 1); }
}
struct exp_t { uint32_t c[4], x[4]; };
int main(int argc, char **argv)
{
    VerilatedContext ctx; Vunit_color t(&ctx);
    long n = argc > 1 ? atol(argv[1]) : 2000000, bad = 0, checked = 0;
    auto tick = [&] { t.clk = 0; t.eval(); t.clk = 1; t.eval(); };
    t.rst_n = 0; t.ce = 1; t.dv = 0; tick(); tick(); t.rst_n = 1; t.eval();
    std::deque<exp_t> q; 
    static const int bits[9] = { 0, 1, 2, 3, 4, 5, 6, 7, 8 };
    struct dv_t { unsigned __int128 num; uint64_t den; unsigned __int128 a; }; std::deque<dv_t> dq;
    for (long i = 0; i < n; i++) {
        if (i % 4096 == 0) {            // new static configuration: drain first
            t.dv = 0; t.oready = 0; for (int k = 0; k < 64; k++) { t.ce = 1; tick(); if ((long)q.size() > 0) q.clear(); }
            t.from = rnd() & 7; t.to = rnd() & 7;
            t.sc0 = rnd() & 0xFFFFFF; t.sc1 = rnd() & 0x3FFFF; t.sc2 = -(int)(rnd() & 0x3FFFF) & 0xFFFFFF; t.sc3 = rnd() & 0x1FFFF;
            t.bi0 = rnd() & 0x3FFFFF; t.bi1 = rnd() & 0x7FFFF; t.bi2 = 0; t.bi3 = rnd() & 0xFFFF;
        }
        t.r = chan(); t.g = chan(); t.b = chan(); t.a = chan();
        if (rnd() % 3 == 0) { t.r = t.r > t.a ? t.a : t.r; t.g = t.g > t.a ? t.a : t.g; }
        int nb[5]; for (int k = 0; k < 5; k++) nb[k] = bits[rnd() % 9];
        if (rnd() % 4) nb[4] = 0;
        uint32_t flags = (uint32_t)(rnd() & 7) << 24;
        t.pixbits = nb[0] | nb[1] << 4 | nb[2] << 8 | nb[3] << 12 | nb[4] << 16 | flags;
        t.pixshift = (uint32_t)(rnd() % 25) | (uint32_t)(rnd() % 25) << 8 | (uint32_t)(rnd() % 25) << 16 | (uint32_t)(rnd() % 25) << 24;
        t.raw = (uint32_t)rnd();
        t.eval();
        uint32_t in[4] = { t.r, t.g, t.b, t.a }, u[4], p;
        shim_unpack(t.raw, t.pixbits, t.pixshift, u); p = shim_pack(in, t.pixbits, t.pixshift);
        if (u[0] != t.ur || u[1] != t.ug || u[2] != t.ub || u[3] != t.ua || p != t.pk) if (bad++ < 5)
            printf("unpack/pack bits %08x raw %08x: C %x %x %x %x / %08x, RTL %x %x %x %x / %08x\n", t.pixbits, t.raw, u[0], u[1], u[2], u[3], p, t.ur, t.ug, t.ub, t.ua, t.pk);
        exp_t e; int32_t sc[4] = { (int32_t)(t.sc0 << 8) >> 8, (int32_t)(t.sc1 << 8) >> 8, (int32_t)(t.sc2 << 8) >> 8, (int32_t)(t.sc3 << 8) >> 8 };
        int32_t bi[4] = { (int32_t)(t.bi0 << 10) >> 10, (int32_t)(t.bi1 << 10) >> 10, (int32_t)(t.bi2 << 10) >> 10, (int32_t)(t.bi3 << 10) >> 10 };
        shim_convert(in, (uint32_t)t.from << 24, (uint32_t)t.to << 24, e.c);
        shim_xform(in, sc, bi, e.x);
        t.ce = rnd() % 8 != 0;
        if (t.ce) q.push_back(e);
        // dividers
        int nbits = 1 + rnd() % 80, dbits = 1 + rnd() % 41, abits = 1 + rnd() % 102;
        unsigned __int128 num = ((unsigned __int128)rnd() << 64 | rnd()) & (((unsigned __int128)1 << nbits) - 1), a = ((unsigned __int128)rnd() << 64 | rnd()) & (((unsigned __int128)1 << abits) - 1);
        uint64_t den = (rnd() & ((1ull << dbits) - 1)) | 1ull << (dbits - 1);
        t.dv = rnd() % 3 != 0; t.oready = rnd() % 2;
        t.dn[0] = (uint32_t)num; t.dn[1] = (uint32_t)(num >> 32); t.dn[2] = (uint32_t)(num >> 64); t.dd = den;
        for (int k = 0; k < 4; k++) t.sa[k] = (uint32_t)(a >> (32 * k));
        t.clk = 0; t.eval();
        if (t.dv && t.dr && t.sr) dq.push_back({ num, den, a });
        if (t.oready && t.dvo && t.svo) {
            dv_t v = dq.front(); dq.pop_front();
            unsigned __int128 qq = v.num / v.den; bool ov = qq >> 52 != 0; uint64_t root = shim_sqrtw(v.a);
            if (ov != t.dovf || (!ov && ((uint64_t)qq != t.dq || t.dinex != (qq * v.den != v.num))) || root != t.sq) if (bad++ < 5) printf("div %llx/%llx: C ov %d q %llx, RTL ov %d q %llx inex %d; root C %llx RTL %llx\n", (unsigned long long)v.num, (unsigned long long)v.den, ov, (unsigned long long)qq, t.dovf, (unsigned long long)t.dq, t.dinex, (unsigned long long)root, (unsigned long long)t.sq);
            checked++;
        }
        t.clk = 1; t.eval();
        int lat = t.lat_conv, lx = t.lat_x;
        if ((int)q.size() >= lat && t.ce) {
            exp_t &c = q[q.size() - lat], &x = q[q.size() - lx];
            if (c.c[0] != t.cr || c.c[1] != t.cg || c.c[2] != t.cb || c.c[3] != t.ca) if (bad++ < 5)
                printf("convert %d->%d: C %x %x %x %x, RTL %x %x %x %x\n", t.from, t.to, c.c[0], c.c[1], c.c[2], c.c[3], t.cr, t.cg, t.cb, t.ca);
            if (x.x[0] != t.xr || x.x[1] != t.xg || x.x[2] != t.xb || x.x[3] != t.xa) if (bad++ < 5)
                printf("xform: C %x %x %x %x, RTL %x %x %x %x\n", x.x[0], x.x[1], x.x[2], x.x[3], t.xr, t.xg, t.xb, t.xa);
            while ((int)q.size() > lat) q.pop_front();
        }
    }
    printf("colour blocks: %ld vectors, %ld divisions/roots, %ld mismatches\n", n, checked, bad);
    return bad != 0;
}
