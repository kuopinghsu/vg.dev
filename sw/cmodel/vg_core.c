/*
 * vg_core.c - integer-only model of the Tessara-VG core.
 *
 * Blocks, in pipeline order:
 *   path front end   float->fixed, transform, curve and arc flattening
 *   edge set-up      edge list, bounding box
 *   tile binner      edge IDs per 64x8 tile, two passes over the edge list
 *   rasteriser       winding deltas per sample, prefix sum along x
 *   paint            solid, linear, radial, pattern; colour ramp
 *   pixel pipe       image modes, colour transform, blend, mask, coverage
 *
 * See vg_core.h for the rules this file must follow.
 */
#include "vg_core.h"
#include "vg_core_rom.h"

typedef __int128           s128;    /* wide accumulators; widths noted at use */
typedef unsigned __int128  u128;

#define ONE    (1 << VG_CF)
#define VONE   (1 << VG_VF)
#define WONE   (1 << VG_WF)
#define GONE   (1 << VG_GF)
#define EF     VG_EF
#define MF     VG_MF
#define PF     VG_PF
#define TF     VG_TF
#define UW     (PF + 31)           /* width of a user-space coordinate */
#define SRGB   VG_PIX_SRGB
#define PRE    VG_PIX_PRE
#define LUM    VG_PIX_LUM

static inline int32_t imin(int32_t a, int32_t b) { return a < b ? a : b; }
static inline int32_t imax(int32_t a, int32_t b) { return a > b ? a : b; }
static inline int32_t clamp1(int64_t v) { return v < 0 ? 0 : v > ONE ? ONE : (int32_t)v; }
/* Saturate to a signed field of n bits (symmetric), n <= 64. */
static inline int64_t sat(s128 v, int n)
{
    const int64_t lim = (int64_t)(((uint64_t)1 << (n - 1)) - 1);
    return v > lim ? lim : v < -lim ? -lim : (int64_t)v;
}

/* SIG(n, v): the signal v fits a signed field of n bits, sign included.  These
 * are the register and bus widths for the RTL.  "make width-check" runs the CTS and
 * records the widest value seen at every SIG and reports any that is exceeded. */
#ifdef VG_WIDTH_CHECK
void vg_width_seen(const char *name, int line, int bits, s128 v);
#define SIG(n, v) (vg_width_seen(#v, __LINE__, (n), (v)), (v))
#else
#define SIG(n, v) (v)
#endif

/* Trace points for the RTL tests: every finished edge list, every covered pixel. */
#ifndef VG_SHAPE_HOOK
#define VG_SHAPE_HOOK(c) ((void)0)
#endif
#ifndef VG_PIXEL_HOOK
#define VG_PIXEL_HOOK(c, x, y, m, cov) ((void)0)
#endif

/* ---- number conversion -------------------------------------------------- */

/* IEEE-754 single -> S.frac, round to nearest, saturate.  One shifter. */
static int64_t f2x(uint32_t u, int frac)
{
    int      e = (int)(u >> 23 & 0xFF);
    int64_t  m = (int64_t)(u & 0x7FFFFF) | 0x800000;
    if (e == 0) return 0;
    int sh = e - 150 + frac;
    if (e == 255 || sh > 38) m = ((int64_t)1 << 62) - 1;
    else if (sh >= 0)   m <<= sh;
    else if (sh < -25)  m = 0;
    else                m = (m + ((int64_t)1 << (-sh - 1))) >> -sh;
    return u >> 31 ? -m : m;
}

/* x (S.fx) times the float u, result in S.fo: 24-bit multiplier + shifter. */
static int64_t mulf(int64_t x, uint32_t u, int fx, int fo)
{
    int     e = (int)(u >> 23 & 0xFF);
    int64_t m = (int64_t)(u & 0x7FFFFF) | 0x800000;
    if (e == 0 || x == 0) return 0;
    if (u >> 31) m = -m;
    s128 p = SIG(88, (s128)x * m);
    int sh = e - 150 - fx + fo;
    if (sh >= 0) return sat(sh > 38 ? (p > 0 ? (s128)1 << 100 : -((s128)1 << 100)) : p * ((s128)1 << sh), 63);
    if (sh < -100) return 0;
    return sat((p + ((s128)1 << (-sh - 1))) >> -sh, 63);
}

/* floor(sqrt(v)): non-restoring root, 32 iterations. */
static uint32_t isqrt64(uint64_t v)
{
    uint64_t r = 0, b = (uint64_t)1 << 62;
    while (b > v) b >>= 2;
    for (; b; b >>= 2) {
        if (v >= r + b) { v -= r + b; r = (r >> 1) + b; }
        else r >>= 1;
    }
    return (uint32_t)r;
}

/* sqrt of a wide value: normalise to 64 bits, take the root, scale back. */
static int64_t sqrtw(u128 v)
{
    int s = 0;
    while (v >> 64) { v >>= 2; s++; }           /* priority encoder in RTL */
    return (int64_t)isqrt64((uint64_t)v) << s;
}

/* ---- colour arithmetic --------------------------------------------------- */

static inline int32_t cmul(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b + (ONE >> 1)) >> VG_CF);
}

static inline int32_t cdiv(int32_t c, int32_t a)        /* c/a, c <= a */
{
    if (a == ONE) return c;
    if (a <= 0) return 0;
    return clamp1((((int64_t)c << VG_CF) + (a >> 1)) / a);
}

#define Q24(x1e7) ((int64_t)(((x1e7) * (1LL << 24) + 5000000LL) / 10000000LL))

static int32_t gamma_fwd(int32_t c)                     /* linear -> sRGB */
{
    int64_t v = (int64_t)c << (24 - VG_CF);             /* U1.24 */
    if (v >= 1 << 24) return ONE;
    if (v <= Q24(30400)) v = (v * Q24(129200000)) >> 24;
    else {
        int k = 0;
        while (!(v >> (23 - k))) k++;                   /* leading one, k <= 9 */
        int64_t f = v - ((int64_t)1 << (23 - k));       /* 23-k bits */
        int     sh = 23 - k - 7, i = (int)(f >> sh);
        int64_t r = f - ((int64_t)i << sh);
        const int32_t *t = &rom_gamma[k * 129 + i];
        v = t[0] + (((t[1] - t[0]) * r) >> sh);
    }
    return clamp1((v + (1 << (23 - VG_CF))) >> (24 - VG_CF));
}

static int32_t gamma_inv(int32_t c)                     /* sRGB -> linear */
{
    int64_t v = (int64_t)c << (24 - VG_CF);
    if (v >= 1 << 24) return ONE;
    if (v <= Q24(392800)) v = (v * Q24(773994)) >> 24;  /* 1/12.92 */
    else {
        int     i = (int)(v >> 14);
        int64_t r = v & 0x3FFF;
        v = rom_degamma[i] + ((((int64_t)rom_degamma[i + 1] - rom_degamma[i]) * r) >> 14);
    }
    return clamp1((v + (1 << (23 - VG_CF))) >> (24 - VG_CF));
}

static int32_t luma(int32_t r, int32_t g, int32_t b)
{
    return clamp1((r * Q24(2126000) + g * Q24(7152000) + b * Q24(722000) + (1 << 23)) >> 24);
}

static void premul(vgc_col_t *c)
{
    if (c->f & PRE) return;
    c->r = cmul(c->r, c->a); c->g = cmul(c->g, c->a); c->b = cmul(c->b, c->a);
    c->f |= PRE;
}

static void unpremul(vgc_col_t *c)
{
    if (!(c->f & PRE)) return;
    c->r = cdiv(c->r, c->a); c->g = cdiv(c->g, c->a); c->b = cdiv(c->b, c->a);
    c->f &= ~PRE;
}

static void convert(vgc_col_t *c, uint32_t out)
{
    uint32_t in = c->f;
    if (in == out) return;
    unpremul(c);
    if ((in ^ out) & (SRGB | LUM)) {
        if (in & LUM) {                         /* one channel */
            if (!(in & SRGB) && (out & SRGB))      c->r = gamma_fwd(c->r);
            else if ((in & SRGB) && !(out & SRGB)) c->r = gamma_inv(c->r);
            c->g = c->b = c->r;
        } else if (out & LUM) {
            if (in & SRGB) { c->r = gamma_inv(c->r); c->g = gamma_inv(c->g); c->b = gamma_inv(c->b); }
            c->r = luma(c->r, c->g, c->b);
            if (out & SRGB) c->r = gamma_fwd(c->r);
            c->g = c->b = c->r;
        } else if (out & SRGB) {
            c->r = gamma_fwd(c->r); c->g = gamma_fwd(c->g); c->b = gamma_fwd(c->b);
        } else {
            c->r = gamma_inv(c->r); c->g = gamma_inv(c->g); c->b = gamma_inv(c->b);
        }
    }
    c->f = out & ~PRE;
    if (out & PRE) premul(c);
}

/* ---- pixel formats and memory access ------------------------------------- */

static void fmt_decode(vgc_fmt_t *f, uint32_t bits, uint32_t shift)
{
    f->rb = bits & 15; f->gb = bits >> 4 & 15; f->bb = bits >> 8 & 15;
    f->ab = bits >> 12 & 15; f->lb = bits >> 16 & 15; f->l2bpp = bits >> 20 & 7;
    f->f = bits & (SRGB | PRE | LUM);
    f->rs = shift & 31; f->gs = shift >> 8 & 31; f->bs = shift >> 16 & 31; f->as = shift >> 24 & 31;
}

static inline uint32_t mem_rd(const uint8_t *row, int x, int l2bpp)
{
    switch (l2bpp) {
    case 5:  return ((const uint32_t *)row)[x];
    case 4:  return ((const uint16_t *)row)[x];
    case 3:  return row[x];
    case 2:  return row[x >> 1] >> ((x & 1) << 2) & 0xF;
    default: return row[x >> 3] >> (x & 7) & 1;
    }
}

/* Where row y starts, for mem_rd() and mem_wr() of item *x.  In the tiled layout it is the
 * part of the row inside one tile, and *x becomes the position in it (VG_REG_SURF_LAYOUT). */
static inline int64_t row_ofs(int tiled, int64_t stride, int y, int l2bpp, int *x)
{
    if (!tiled) return y * stride;
    int64_t bit = (int64_t)*x << l2bpp;
    *x = (int)(bit & 2047) >> l2bpp;
    return VG_TILED_OFFSET(stride, bit >> 11 << 8, y);
}

static inline uint32_t *cov_word(const vg_core_t *c, int x, int y)
{
    int64_t o = row_ofs(c->cov_tiled, c->cov_tiled ? VG_TILED_STRIDE(c->w * 4) : (uint32_t)c->w * 4, y, 5, &x);
    return c->cov + o / 4 + x;
}

static inline void mem_wr(uint8_t *row, int x, int l2bpp, uint32_t v)
{
    int s;
    switch (l2bpp) {
    case 5:  ((uint32_t *)row)[x] = v; break;
    case 4:  ((uint16_t *)row)[x] = (uint16_t)v; break;
    case 3:  row[x] = (uint8_t)v; break;
    case 2:  s = (x & 1) << 2; row[x >> 1] = (uint8_t)((row[x >> 1] & ~(0xF << s)) | v << s); break;
    default: s = x & 7; row[x >> 3] = (uint8_t)((row[x >> 3] & ~(1 << s)) | v << s); break;
    }
}

/* n-bit code -> U1.CF: multiplication by a constant per n in RTL. */
static inline int32_t code2c(uint32_t v, int n)
{
    int32_t m = (1 << n) - 1;
    return ((int64_t)(v & (uint32_t)m) * (2 * ONE) + m) / (2 * m);
}

/* U1.CF -> n-bit code, round half up.  RND_EPS lifts values that are exactly
 * half way in decimal (0.1, 0.3, 0.7..) but fall short after quantisation. */
#define RND_EPS (1 << (VG_CF - 12))
static inline uint32_t c2code(int32_t c, int n)
{
    int32_t m = (1 << n) - 1;
    return (uint32_t)imin((int32_t)(((int64_t)c * m + ONE / 2 + RND_EPS) >> VG_CF), m);
}

static void unpack(vgc_col_t *c, uint32_t v, const vgc_fmt_t *f)
{
    c->f = f->f;
    if (f->lb) { c->r = c->g = c->b = code2c(v, f->lb); c->a = ONE; return; }
    c->r = f->rb ? code2c(v >> f->rs, f->rb) : ONE;
    c->g = f->gb ? code2c(v >> f->gs, f->gb) : ONE;
    c->b = f->bb ? code2c(v >> f->bs, f->bb) : ONE;
    c->a = f->ab ? code2c(v >> f->as, f->ab) : ONE;
    if (c->f & PRE) { c->r = imin(c->r, c->a); c->g = imin(c->g, c->a); c->b = imin(c->b, c->a); }
}

static uint32_t pack(const vgc_col_t *c, const vgc_fmt_t *f)
{
    if (f->lb) return c2code(c->r, f->lb);
    return (f->rb ? c2code(c->r, f->rb) << f->rs : 0) | (f->gb ? c2code(c->g, f->gb) << f->gs : 0) |
           (f->bb ? c2code(c->b, f->bb) << f->bs : 0) | (f->ab ? c2code(c->a, f->ab) << f->as : 0);
}

/* ---- texture unit -------------------------------------------------------- */

static int modp(int a, int m) { int r = a % m; return r < 0 ? r + m : r; }

static void texel(const vgc_tex_t *t, int u, int v, int level, vgc_col_t *c)
{
    const vgc_level_t *l = &t->lv[level];
    switch (t->tiling) {
    case 0:                                             /* fill */
        if (u < 0 || v < 0 || u >= l->w || v >= l->h) { *c = t->fill; return; }
        break;
    case 1:                                             /* pad */
        u = imin(imax(u, 0), l->w - 1); v = imin(imax(v, 0), l->h - 1); break;
    case 2:                                             /* repeat */
        u = modp(u, l->w); v = modp(v, l->h); break;
    default:                                            /* reflect */
        u = modp(u, 2 * l->w); v = modp(v, 2 * l->h);
        if (u >= l->w) u = 2 * l->w - 1 - u;
        if (v >= l->h) v = 2 * l->h - 1 - v;
        break;
    }
    if (!level) { u += t->orgx; v += t->orgy; }
    int64_t o = row_ofs(t->tiled, l->stride, v, t->fmt.l2bpp, &u);
    unpack(c, mem_rd(l->base + o, u, t->fmt.l2bpp), &t->fmt);
    premul(c);
}

/* Elliptical filter set-up for one position.  All lengths are S.EF texels. */
static void ewa_setup(vgc_tex_t *t, int64_t u, int64_t v, int64_t w)
{
    static const int px[4] = { 0, 3, 1, 4 };            /* dU/dx dV/dx dU/dy dV/dy */
    int64_t d[4];
    for (int i = 0; i < 4; i++) {
        int col = i >> 1;
        int64_t n = t->m[px[i]];
        if (t->proj) {
            int64_t p = i & 1 ? v : u;                  /* S.UF */
            n -= (int64_t)(((s128)p * t->m[6 + col]) >> VG_UF);
            n = w ? sat((s128)n * (1 << EF) / w, 63) : 0;
        } else n = (n + ((int64_t)1 << (MF - EF) >> 1)) >> (MF - EF);
        n = sat(n, EF + 17) * 5 / 4;                    /* pixel filter radius 1.25 */
        d[i] = sat(n, EF + 15);
    }
    int64_t ax1 = d[0] * d[0] + d[1] * d[1], ax2 = d[2] * d[2] + d[3] * d[3];
    int64_t mn = ax1 < ax2 ? ax1 : ax2;                 /* S.2EF */
    int lv = 0;
    while (mn > (int64_t)9 << 2 * EF && lv < t->levels - 1) { lv++; mn >>= 2; }
    t->ewa_level = lv;
    if (lv) {
        d[0] = d[0] * t->lv[lv].w / t->lv[0].w; d[1] = d[1] * t->lv[lv].w / t->lv[0].w;
        d[2] = d[2] * t->lv[lv].h / t->lv[0].h; d[3] = d[3] * t->lv[lv].h / t->lv[0].h;
    }
    const int64_t lim = 100 << EF;                      /* bounds the filter footprint */
    for (int i = 0; i < 4; i += 2) {
        int64_t sq = d[i] * d[i] + d[i + 1] * d[i + 1];
        if (sq > lim * lim) {
            int64_t len = isqrt64((uint64_t)sq);
            d[i] = d[i] * lim / len; d[i + 1] = d[i + 1] * lim / len;
        }
    }
    const int64_t one = (int64_t)1 << 2 * EF;
    int64_t A = (d[1] * d[1] + d[3] * d[3] + one) * 5 / 4;          /* S.2EF, 16 integer bits */
    int64_t B = -2 * (d[0] * d[1] + d[2] * d[3]) * 5 / 4;
    int64_t C = (d[0] * d[0] + d[2] * d[2] + one) * 5 / 4;
    t->ewa_usize = (int32_t)isqrt64((uint64_t)C);                   /* U.EF */
    t->ewa_vsize = (int32_t)isqrt64((uint64_t)A);
    s128 F = (s128)SIG(2 * EF + 17, A) * SIG(2 * EF + 17, C) - (((s128)SIG(2 * EF + 18, B) * B) >> 2);     /* S.4EF */
    t->ewa_ok = F > 0;
    if (!t->ewa_ok) return;
    int64_t Fq = (int64_t)(F >> (4 * EF - 24));                               /* S.24 */
    if (Fq <= 0) { t->ewa_ok = 0; return; }
    t->ewa_a = SIG(33, (int64_t)((s128)A * ((int64_t)1 << (54 - 2 * EF)) / Fq));                     /* S.30 */
    t->ewa_b = SIG(34, (int64_t)((s128)B * ((int64_t)1 << (54 - 2 * EF)) / Fq));
    t->ewa_c = SIG(33, (int64_t)((s128)C * ((int64_t)1 << (54 - 2 * EF)) / Fq));
}

/* Sample at the centre of pixel (x,y); the result is premultiplied. */
static void tex_sample(vgc_tex_t *t, int x, int y, vgc_col_t *out)
{
    int64_t X = 2 * (int64_t)x + 1, Y = 2 * (int64_t)y + 1, u, v, w = 0;
    u = (t->m[0] * X + t->m[1] * Y + 2 * t->m[2]) >> 1;             /* S.MF */
    v = (t->m[3] * X + t->m[4] * Y + 2 * t->m[5]) >> 1;
    if (t->proj) {
        w = (t->m[6] * X + t->m[7] * Y + 2 * t->m[8]) >> 1;
        if (w == 0) w = 1;
        s128 nu = (s128)u * (1 << VG_UF), nv = (s128)v * (1 << VG_UF);
        s128 qu = nu / w, qv = nv / w;                              /* floor division */
        if (qu * w != nu && (nu < 0) != (w < 0)) qu--;
        if (qv * w != nv && (nv < 0) != (w < 0)) qv--;
        u = sat(qu, VG_UF + 29); v = sat(qv, VG_UF + 29);
    } else { u >>= MF - VG_UF; v >>= MF - VG_UF; }
    u = sat(u, VG_UF + 29); v = sat(v, VG_UF + 29);

    if (t->quality == 0) { texel(t, (int)(u >> VG_UF), (int)(v >> VG_UF), 0, out); return; }

    if (t->quality == 1) {
        u -= 1 << (VG_UF - 1); v -= 1 << (VG_UF - 1);
        int iu = (int)(u >> VG_UF), iv = (int)(v >> VG_UF);
        int64_t fu = u & ((1 << VG_UF) - 1), fv = v & ((1 << VG_UF) - 1), o = 1 << VG_UF;
        int64_t w4[4] = { (o - fu) * (o - fv), fu * (o - fv), (o - fu) * fv, fu * fv };
        vgc_col_t c; int64_t r = 0, g = 0, b = 0, a = 0;
        for (int i = 0; i < 4; i++) {
            if (!w4[i]) continue;
            int64_t wt = w4[i] >> (2 * VG_UF - 32 > 0 ? 2 * VG_UF - 32 : 0);
            texel(t, iu + (i & 1), iv + (i >> 1), 0, &c);
            r += c.r * wt; g += c.g * wt; b += c.b * wt; a += c.a * wt;
        }
        int s = 2 * VG_UF > 32 ? 32 : 2 * VG_UF; int64_t h = (int64_t)1 << (s - 1);
        out->r = clamp1((r + h) >> s); out->g = clamp1((g + h) >> s);
        out->b = clamp1((b + h) >> s); out->a = clamp1((a + h) >> s);
        out->f = t->fmt.f | PRE;
        return;
    }

    if (!t->ewa_valid) { ewa_setup(t, u, v, w); t->ewa_valid = !t->proj; }
    out->r = out->g = out->b = out->a = 0; out->f = t->fmt.f | PRE;
    if (!t->ewa_ok) return;
    int lv = t->ewa_level;
    int64_t U0 = u * ((int64_t)1 << (32 - VG_UF)) >> 8, V0 = v * ((int64_t)1 << (32 - VG_UF)) >> 8;       /* S.24 */
    if (lv) { U0 = U0 * t->lv[lv].w / t->lv[0].w; V0 = V0 * t->lv[lv].h / t->lv[0].h; }
    int64_t us = (int64_t)t->ewa_usize << (24 - EF), vs = (int64_t)t->ewa_vsize << (24 - EF), hf = 1 << 23;
    int u1 = (int)((U0 - us + hf) >> 24), u2 = (int)((U0 + us + hf) >> 24);
    int v1 = (int)((V0 - vs + hf) >> 24), v2 = (int)((V0 + vs + hf) >> 24);
    int64_t A = t->ewa_a, B = t->ewa_b, C = t->ewa_c, sum = 0, r = 0, g = 0, b = 0, a = 0;
    int64_t U = (int64_t)u1 * (1 << 24) - U0 + hf;                              /* S.24 */
    const int64_t q1 = (int64_t)1 << 30;
    for (int j = v1; j < v2; j++) {                                         /* <= 2*112 rows */
        int64_t V = (int64_t)j * (1 << 24) - V0 + hf;
        int64_t DQ = SIG(42, (int64_t)(((s128)A * (2 * SIG(33, U) + (1 << 24)) + (s128)B * SIG(33, V)) >> 24));
        int64_t Q  = SIG(50, (int64_t)(((s128)C * V * V + (s128)B * U * V + (s128)A * U * U) >> 48));
        for (int i = u1; i < u2; i++) {
            if (Q >= 0 && Q < q1) {
                int     k = (int)(Q >> 21);
                int64_t f = Q & ((1 << 21) - 1);
                int64_t wt = rom_ewa[k] - ((((int64_t)rom_ewa[k] - rom_ewa[k + 1]) * f) >> 21);
                vgc_col_t p;
                texel(t, i, j, lv, &p);
                r += wt * p.r; g += wt * p.g; b += wt * p.b; a += wt * p.a; sum += wt;
            }
            Q += DQ; DQ += 2 * A;
        }
    }
    if (!SIG(33, sum)) return;
    out->r = clamp1((SIG(33 + VG_CF, r) + sum / 2) / sum); out->g = clamp1((g + sum / 2) / sum);
    out->b = clamp1((b + sum / 2) / sum); out->a = clamp1((a + sum / 2) / sum);
}

/* ---- gradients ----------------------------------------------------------- */

/* Colour at offset p inside stop interval i. */
static void ramp_lerp(const vg_core_t *c, int i, int32_t p, int32_t v[4])
{
    const vgc_stop_t *s = &c->ramp[i];
    int64_t t = ((p - s->ofs) * s->inv) >> 20;                  /* U1.20 */
    v[0] = s[0].c.r + (int32_t)(((s[1].c.r - s[0].c.r) * t + (1 << 19)) >> 20);
    v[1] = s[0].c.g + (int32_t)(((s[1].c.g - s[0].c.g) * t + (1 << 19)) >> 20);
    v[2] = s[0].c.b + (int32_t)(((s[1].c.b - s[0].c.b) * t + (1 << 19)) >> 20);
    v[3] = s[0].c.a + (int32_t)(((s[1].c.a - s[0].c.a) * t + (1 << 19)) >> 20);
}

/* acc += sign * integral of the ramp over [a,b]; acc is S.(GF+CF).
 * One stop interval per clock, at most VG_MAX_RAMP_STOPS. */
static void ramp_integrate(const vg_core_t *c, int32_t a, int32_t b, int sign, int64_t acc[4])
{
    for (int i = 0; i < c->ramp_n - 1; i++) {
        int32_t s = imax(a, c->ramp[i].ofs), e = imin(b, c->ramp[i + 1].ofs), v[4], w[4];
        if (s >= e) continue;
        ramp_lerp(c, i, s, v); ramp_lerp(c, i, e, w);
        for (int k = 0; k < 4; k++) acc[k] += sign * (((int64_t)(e - s) * ((int64_t)v[k] + w[k])) >> 1);
    }
}

static void ramp_color(const vg_core_t *c, int64_t g, int64_t rho, vgc_col_t *out)
{
    int64_t acc[4] = { 0, 0, 0, 0 };
    const int32_t frac = GONE - 1;
    int32_t v[4];
    out->f = c->ramp_fmt;
    if (rho > (int64_t)GONE << 15) rho = (int64_t)GONE << 15;
    if (rho <= 0) {                                             /* point sample */
        int32_t p;
        if (c->spread == 0) p = g < 0 ? 0 : g > GONE ? GONE : (int32_t)g;
        else if (c->spread == 1) p = (int32_t)(g & frac);
        else { p = (int32_t)(g & (2 * (int64_t)GONE - 1)); if (p >= GONE) p = 2 * GONE - p; }
        int i = 0, n = c->ramp_n - 1;
        while (i < n && !(p >= c->ramp[i].ofs && p < c->ramp[i + 1].ofs)) i++;
        if (i == n) *out = c->ramp[n].c;
        else { ramp_lerp(c, i, p, v); out->r = v[0]; out->g = v[1]; out->b = v[2]; out->a = v[3]; }
        out->f = c->ramp_fmt;
        return;
    }
    int64_t lo = g - (rho >> 1), hi = lo + rho;
    if (c->spread == 0) {
        const vgc_col_t *f = &c->ramp[0].c, *l = &c->ramp[c->ramp_n - 1].c;
        int64_t n0 = lo < 0 ? (hi < 0 ? hi : 0) - lo : 0;
        int64_t n1 = hi > GONE ? hi - (lo > GONE ? lo : GONE) : 0;
        acc[0] = n0 * f->r + n1 * l->r; acc[1] = n0 * f->g + n1 * l->g;
        acc[2] = n0 * f->b + n1 * l->b; acc[3] = n0 * f->a + n1 * l->a;
        int32_t a = lo < 0 ? 0 : lo > GONE ? GONE : (int32_t)lo, b = hi < 0 ? 0 : hi > GONE ? GONE : (int32_t)hi;
        ramp_integrate(c, a, b, 1, acc);
    } else {
        int64_t li = lo >> VG_GF, hin = hi >> VG_GF, n = hin + 1 - li;
        int32_t lf = (int32_t)(lo & frac), hf = (int32_t)(hi & frac);
        for (int k = 0; k < 4; k++) acc[k] = n * c->ramp_avg[k];
        if (c->spread == 2 && (li & 1))  ramp_integrate(c, GONE - lf, GONE, -1, acc);
        else                             ramp_integrate(c, 0, lf, -1, acc);
        if (c->spread == 2 && (hin & 1)) ramp_integrate(c, 0, GONE - hf, -1, acc);
        else                             ramp_integrate(c, hf, GONE, -1, acc);
    }
    for (int k = 0; k < 4; k++) v[k] = SIG(VG_GF + VG_CF + 18, acc[k]) <= 0 ? 0 : clamp1((acc[k] + rho / 2) / rho);
    if (c->spread && rho >= GONE / 2) {                         /* fade to the average */
        int64_t ra = 2 * rho - GONE; if (ra > GONE) ra = GONE;
        for (int k = 0; k < 4; k++) {
            int64_t av = c->ramp_avg[k] >> VG_GF;
            v[k] = clamp1((av * ra + v[k] * (GONE - ra) + GONE / 2) >> VG_GF);
        }
    }
    out->r = v[0]; out->g = v[1]; out->b = v[2]; out->a = v[3];
    if (out->f & PRE) { out->r = imin(out->r, out->a); out->g = imin(out->g, out->a); out->b = imin(out->b, out->a); }
}

static void grad_linear(const vg_core_t *c, int x, int y, int64_t *g, int64_t *rho)
{
    int64_t v = (c->g[0] * (2 * x + 1) + c->g[1] * (2 * y + 1) + 2 * c->g[2]) >> 1;     /* S.MF */
    *g = (v + ((int64_t)1 << (MF - VG_GF) >> 1)) >> (MF - VG_GF);
    *rho = c->g_rho;
}

/* Two-point radial gradient in units of the radius, centre at the origin. */
static void grad_radial(const vg_core_t *c, int x, int y, int64_t *g, int64_t *rho)
{
    const int S = MF - VG_RF;                   /* positions saturate at 2^16 radii */
    int64_t px = sat((c->g[0] * (2 * x + 1) + c->g[1] * (2 * y + 1) + 2 * c->g[2]) >> (1 + S), VG_RF + 17);
    int64_t py = sat((c->g[3] * (2 * x + 1) + c->g[4] * (2 * y + 1) + 2 * c->g[5]) >> (1 + S), VG_RF + 17);
    int64_t fx = c->g_fx, fy = c->g_fy, dx = px - fx, dy = py - fy;                     /* S.RF */
    int64_t cr = (int64_t)(((s128)px * fy - (s128)py * fx) >> VG_RF);
    s128 q = (s128)dx * dx + (s128)dy * dy - (s128)cr * cr;                             /* S.2RF */
    int64_t s = q > 0 ? SIG(VG_RF + 19, sqrtw((u128)SIG(2 * VG_RF + 37, q))) : 0;
    int64_t fd = (int64_t)(((s128)fx * dx + (s128)fy * dy) >> VG_RF);
    *g = sat(((s128)(fd + s) * c->g_d) >> (2 * VG_RF - VG_GF), VG_GF + 31);
    *rho = 0;
    if (s == 0) return;
    s128 sum = 0;
    for (int i = 0; i < 2; i++) {
        int64_t gx = c->g[i] >> S, gy = c->g[3 + i] >> S;                               /* d(px,py)/dx */
        int64_t gc = (int64_t)(((s128)gx * fy - (s128)gy * fx) >> VG_RF);
        s128 n = (s128)dx * gx + (s128)dy * gy - (s128)gc * cr;                         /* S.2RF */
        /* rho is limited to 2^15 later and g_d >= 1, so larger terms may saturate early */
        int64_t t = (int64_t)(((s128)fx * gx + (s128)fy * gy) >> VG_RF) + sat(SIG(2 * VG_RF + 36, n) / s, VG_RF + 20);
        t = sat(((s128)t * c->g_d) >> (2 * VG_RF - VG_GF), VG_GF + 17);                        /* S.GF */
        sum += (s128)t * t;
    }
    *rho = sqrtw((u128)sum);
}

/* ---- pixel pipe ---------------------------------------------------------- */

static void color_transform(const vg_core_t *c, vgc_col_t *s)
{
    if (!c->xform_en) return;
    unpremul(s);
    s->f &= ~LUM;
    s->r = clamp1(((s->r * c->xform[0]) >> 16) + c->xform[4]);
    s->g = clamp1(((s->g * c->xform[1]) >> 16) + c->xform[5]);
    s->b = clamp1(((s->b * c->xform[2]) >> 16) + c->xform[6]);
    s->a = clamp1(((s->a * c->xform[3]) >> 16) + c->xform[7]);
    premul(s);
}

/* Paint, image and colour transform: everything before the destination. */
static void shade(vg_core_t *c, int x, int y, vgc_col_t *s, int32_t *ar, int32_t *ag, int32_t *ab)
{
    uint32_t dst = c->sfmt.f | PRE;
    int need_paint = !(c->image_en && c->image_mode == 0);
    if (need_paint) {
        int64_t g, rho;
        switch (c->paint) {
        case VG_GRAD_LINEAR: grad_linear(c, x, y, &g, &rho); ramp_color(c, g, rho, s); premul(s); break;
        case VG_GRAD_RADIAL: grad_radial(c, x, y, &g, &rho); ramp_color(c, g, rho, s); premul(s); break;
        case VG_GRAD_PATTERN: tex_sample(&c->tex[VG_TEX_PATTERN], x, y, s); break;
        default: *s = c->solid; break;
        }
    }
    if (!c->image_en) color_transform(c, s);
    else {
        vgc_col_t im;
        tex_sample(&c->tex[VG_TEX_IMAGE], x, y, &im);
        if (c->image_mode == 2) {                               /* stencil */
            if ((dst & LUM) && !(im.f & LUM))
                im.r = im.g = im.b = imin(luma(im.r, im.g, im.b), im.a);
            color_transform(c, s);
            convert(s, dst);
            *ar = cmul(s->a, im.r); *ag = cmul(s->a, im.g); *ab = cmul(s->a, im.b);
            s->r = cmul(s->r, im.r); s->g = cmul(s->g, im.g); s->b = cmul(s->b, im.b);
            s->a = cmul(s->a, im.a);
            return;
        }
        if (c->image_mode == 1) {                               /* multiply */
            if (!(s->f & LUM) && (im.f & LUM)) convert(&im, im.f & ~LUM);
            im.r = cmul(im.r, s->r); im.g = cmul(im.g, s->g); im.b = cmul(im.b, s->b); im.a = cmul(im.a, s->a);
        }
        *s = im;
        color_transform(c, s);
    }
    *ar = *ag = *ab = s->a;
    convert(s, dst);
}

static inline int32_t blend1(int mode, int32_t s, int32_t a, int32_t d, int32_t da)
{
    switch (mode) {
    case VG_REG_BLEND_SRC:      return s;
    case VG_REG_BLEND_SRC_OVER: return s + cmul(d, ONE - a);
    case VG_REG_BLEND_DST_OVER: return cmul(s, ONE - da) + d;
    case VG_REG_BLEND_SRC_IN:   return cmul(s, da);
    case VG_REG_BLEND_DST_IN:   return cmul(d, a);
    case VG_REG_BLEND_MULTIPLY: return cmul(s, ONE - da + d) + cmul(d, ONE - a);
    case VG_REG_BLEND_SCREEN:   return s + cmul(d, ONE - s);
    case VG_REG_BLEND_DARKEN:   return imin(s + cmul(d, ONE - a), d + cmul(s, ONE - da));
    case VG_REG_BLEND_LIGHTEN:  return imax(s + cmul(d, ONE - a), d + cmul(s, ONE - da));
    default:                    return s + d;                   /* additive */
    }
}

static void blend(int mode, const vgc_col_t *s, int32_t ar, int32_t ag, int32_t ab,
                  const vgc_col_t *d, vgc_col_t *r)
{
    int32_t a;
    r->f = d->f;
    switch (mode) {
    case VG_REG_BLEND_SRC:      a = s->a; break;
    case VG_REG_BLEND_SRC_IN:
    case VG_REG_BLEND_DST_IN:   a = cmul(s->a, d->a); break;
    case VG_REG_BLEND_ADDITIVE: a = s->a + d->a; break;
    default:                    a = s->a + cmul(d->a, ONE - s->a); break;
    }
    r->a = clamp1(a);
    r->r = clamp1(blend1(mode, s->r, ar, d->r, d->a));
    r->g = clamp1(blend1(mode, s->g, ag, d->g, d->a));
    r->b = clamp1(blend1(mode, s->b, ab, d->b, d->a));
}

/* One covered pixel: cov is U1.16 coverage, smask the covered samples. */
static void pixel(vg_core_t *c, int x, int y, uint32_t cov, uint32_t smask)
{
    vgc_col_t s, d, r;
    int32_t ar, ag, ab;

    if (c->mask_en) {
        int mi = x * c->ns;
        const uint8_t *m = c->mask + row_ofs(c->mask_tiled, c->mask_stride, y, c->ns == 1 ? c->mask_l2 : 0, &mi);
        if (c->ns == 1) {
            uint32_t mx = (1u << (1 << c->mask_l2)) - 1, v = mem_rd(m, mi, c->mask_l2);
            cov = (uint32_t)(((uint64_t)cov * v + mx / 2) / mx);
            if (!v || !cov) return;
        } else {
            uint32_t v = 0;
            for (int i = 0; i < c->ns; i++) v |= mem_rd(m, mi + i, 0) << i;
            smask &= v;
            if (!smask) return;
        }
    }
    if (c->src_const) { s = c->src; ar = c->sar; ag = c->sag; ab = c->sab; }
    else { shade(c, x, y, &s, &ar, &ag, &ab); c->memo = 0; }

    for (int i = 0; i < c->ns; i++) {
        if (c->ns > 1 && !(smask >> i & 1)) continue;
        int sx = x * c->ns + i;
        uint8_t *row = c->surf + row_ofs(c->surf_tiled, c->surf_stride, y, c->sfmt.l2bpp, &sx);
        uint32_t raw = mem_rd(row, sx, c->sfmt.l2bpp), out;
        if (c->memo && raw == c->memo_d && cov == c->memo_cov) out = c->memo_out;
        else {
            unpack(&d, raw, &c->sfmt);
            premul(&d);
            blend(c->blend, &s, ar, ag, ab, &d, &r);
            if (c->ns == 1) {                           /* coverage is applied in linear light */
                uint32_t aa = (c->sfmt.f & LUM) | PRE;
                convert(&r, aa); convert(&d, aa);
                int64_t n = WONE - (int64_t)cov;
                r.r = (int32_t)((r.r * (int64_t)cov + d.r * n + WONE / 2) >> VG_WF);
                r.g = (int32_t)((r.g * (int64_t)cov + d.g * n + WONE / 2) >> VG_WF);
                r.b = (int32_t)((r.b * (int64_t)cov + d.b * n + WONE / 2) >> VG_WF);
                r.a = (int32_t)((r.a * (int64_t)cov + d.a * n + WONE / 2) >> VG_WF);
            }
            convert(&r, c->sfmt.f);
            out = pack(&r, &c->sfmt);
            c->memo = 1; c->memo_d = raw; c->memo_cov = cov; c->memo_out = out;
        }
        mem_wr(row, sx, c->sfmt.l2bpp, out);
    }
}

/* ---- rasteriser ---------------------------------------------------------- */

static void add_edge(vg_core_t *c, int32_t x0, int32_t y0, int32_t x1, int32_t y1)
{
    if (y0 == y1) return;
    if (c->n_edge >= VG_MAX_EDGES) { c->error |= VGC_EDGE_OVERFLOW; return; }
    c->bx0 = imin(c->bx0, imin(x0, x1)); c->bx1 = imax(c->bx1, imax(x0, x1));
    c->by0 = imin(c->by0, imin(y0, y1)); c->by1 = imax(c->by1, imax(y0, y1));
    vgc_edge_t *e = &c->edge[c->n_edge++];
    if (y0 < y1) { e->x0 = x0; e->y0 = y0; e->x1 = x1; e->y1 = y1; e->dir = 1; }
    else         { e->x0 = x1; e->y0 = y1; e->x1 = x0; e->y1 = y0; e->dir = -1; }
}

static void shape_reset(vg_core_t *c)
{
    c->n_edge = 0;
    c->bx0 = c->by0 = INT32_MAX; c->bx1 = c->by1 = INT32_MIN;
}

/* First pixel whose sample (offset ox) is on or right of the edge at height sy:
 *   smallest px with (px*VONE + VONE/2 + ox - x0)*dy >= (sy - y0)*dx
 * The numerator fits 2*(VI+VF+1)+1 bits; RTL uses a restoring divider that
 * produces log2(width)+1 quotient bits. */
static inline int64_t first_px(const vgc_edge_t *e, int32_t sy, int32_t ox)
{
    int64_t dy = SIG(VG_VI + VG_VF + 2, (int64_t)e->y1 - e->y0), dx = SIG(VG_VI + VG_VF + 2, (int64_t)e->x1 - e->x0);
    int64_t n = SIG(2 * (VG_VI + VG_VF) + 3, ((int64_t)e->x0 - VONE / 2 - ox) * dy + ((int64_t)sy - e->y0) * dx);
    int64_t d = dy << VG_VF, q = SIG(VG_VI + 2, n / d);
    return q + (n > 0 && q * d != n);
}

/* Bit mask of the pixels of a tile row that pass the scissor test. */
static uint64_t scissor_row(const vg_core_t *c, int x, int y)
{
    if (c->scissor_n < 0) return ~(uint64_t)0;
    uint64_t m = 0;
    for (int i = 0; i < c->scissor_n; i++) {
        const int32_t *r = c->scis[i];
        if (r[2] <= 0 || r[3] <= 0 || y < r[1] || y >= (int64_t)r[1] + r[3]) continue;
        int64_t a = (int64_t)r[0] - x, b = a + r[2];
        if (a < 0) a = 0;
        if (b > 64) b = 64;
        if (a < b) m |= (b - a == 64 ? ~(uint64_t)0 : (((uint64_t)1 << (b - a)) - 1)) << a;
    }
    return m;
}

static void emit(vg_core_t *c, int x, int y, uint32_t m, uint32_t cov)
{
    VG_PIXEL_HOOK(c, x, y, m, cov);
    if (c->sink) *cov_word(c, x, y) |= m;
    else pixel(c, x, y, cov, m);
}

static uint32_t coverage(const vg_core_t *c, uint32_t m)
{
    uint32_t s = 0;
    if (!c->gaussian) return (uint32_t)__builtin_popcount(m) * (WONE / (uint32_t)c->smp_n);
    for (int i = 0; i < c->smp_n; i++) if (m >> i & 1) s += (uint32_t)c->sw[i];
    return s;
}

/* Rasterise one 64x8 tile.  ids==0: the edges 0..n-1 are used directly.
 * carry[] holds the winding at the left border, i.e. everything to the left; tx0 is the first tile. */
static void tile(vg_core_t *c, int tx, int ty, int tx0, const uint32_t *ids, uint32_t n,
                 int xs, int xe, int ys, int ye)
{
    int X = tx * VG_TILE_W, rule = c->even_odd ? 1 : -1;
    int y0 = imax(ty * VG_TILE_H, ys), y1 = imin((ty + 1) * VG_TILE_H, ye);
    for (int y = y0; y < y1; y++) {
        uint64_t touched = 0;
        int32_t yc = y * VONE + VONE / 2;
        for (uint32_t i = 0; i < n; i++) {
            const vgc_edge_t *e = &c->edge[ids ? ids[i] : i];
            if (yc + c->smp_r < e->y0 || yc - c->smp_r >= e->y1) continue;
            for (int s = 0; s < c->smp_n; s++) {
                int32_t sy = yc + c->sy[s];
                if (sy < e->y0 || sy >= e->y1) continue;
                int64_t p = first_px(e, sy, c->sx[s]) - X;
                if (p < 0) { if (tx != tx0) continue; p = 0; }      /* counted by the tile it crosses */
                if (p >= VG_TILE_W) continue;
                c->delta[p][s] = (int16_t)(c->delta[p][s] + e->dir);
                touched |= (uint64_t)1 << p;
            }
        }
        int16_t *w = c->carry[y - ty * VG_TILE_H];
        uint64_t vis = 0;
        uint32_t m = 0, cov = 0;
        for (int p = 0; p < VG_TILE_W; p++) {
            if (touched >> p & 1)
                for (int s = 0; s < c->smp_n; s++) { w[s] = (int16_t)(w[s] + c->delta[p][s]); c->delta[p][s] = 0; }
            if (p == 0 || (touched >> p & 1)) {
                m = 0;
                for (int s = 0; s < c->smp_n; s++) m |= (uint32_t)((w[s] & rule) != 0) << s;
                cov = m ? coverage(c, m) : 0;
            }
            if (p == 0) vis = scissor_row(c, X, y);
            if (m && (vis >> p & 1) && X + p >= xs && X + p < xe) emit(c, X + p, y, m, cov);
        }
    }
}

/* Range of tile columns, first to last, that edge e can cross inside tile row ty.  Left of the first
 * one it counts for that one. */
static int edge_cols(const vg_core_t *c, const vgc_edge_t *e, int ty, int first, int last, int *t0, int *t1)
{
    int64_t xa = e->x0, xb = e->x1;
    int64_t dy = (int64_t)e->y1 - e->y0, dx = xb - xa;
    if ((imax(e->x0, e->x1) - imin(e->x0, e->x1)) >> VG_VF > VG_TILE_W) {   /* clip to the row */
        int64_t ya = (int64_t)(ty * VG_TILE_H - 1) * VONE, yb = (int64_t)((ty + 1) * VG_TILE_H + 1) * VONE;
        if (ya > e->y0) xa = e->x0 + dx * (ya - e->y0) / dy;
        if (yb < e->y1) xb = e->x0 + dx * (yb - e->y0) / dy;
    }
    int64_t lo = ((xa < xb ? xa : xb) >> VG_VF) - 2, hi = ((xa > xb ? xa : xb) >> VG_VF) + 3;
    (void)c;
    lo = lo < 0 ? 0 : lo / VG_TILE_W; hi = hi < 0 ? 0 : hi / VG_TILE_W;
    if (lo > last) return 0;
    *t0 = lo < first ? first : (int)lo; *t1 = hi < first ? first : hi > last ? last : (int)hi;
    return 1;
}

/* Rasterise the collected edges, then start a new shape. */
static int shape_fill(vg_core_t *c)
{
    VG_SHAPE_HOOK(c);
    if (!c->n_edge || (c->error & VGC_EDGE_OVERFLOW)) { shape_reset(c); return VGC_OK; }
    /* Pixel range.  Samples reach up to 0.75 pixel from the centre, so a fill also touches
     * the pixel before its first one.  Stroke pieces (sink) stay tight, like the reference.
     * Nothing outside the area of the operation is visited. */
    int pre = !c->sink;
    int xs = imax(c->ax0, (c->bx0 >> VG_VF) - pre), xe = imin(c->ax1, imax((c->bx1 >> VG_VF) + 1, pre));
    int ys = imax(c->ay0, (c->by0 >> VG_VF) - pre), ye = imin(c->ay1, imax((c->by1 >> VG_VF) + 1, pre));
    if (xs < xe && ys < ye) {
        int tx0 = xs / VG_TILE_W, tx1 = (xe - 1) / VG_TILE_W, ty0 = ys / VG_TILE_H, ty1 = (ye - 1) / VG_TILE_H;
        int nx = tx1 - tx0 + 1, ny = ty1 - ty0 + 1, direct = c->n_edge <= VG_DIRECT;
        if (!direct) {
            /* pass 1: count, pass 2: store */
            uint32_t *h = c->tile_head, nt = (uint32_t)(nx * ny), sum = 0;
            for (uint32_t i = 0; i <= nt; i++) h[i] = 0;
            for (int pass = 0; pass < 2; pass++) {
                for (uint32_t i = 0; i < c->n_edge; i++) {
                    const vgc_edge_t *e = &c->edge[i];
                    int a = imax(((e->y0 - VONE) >> VG_VF) / VG_TILE_H, ty0);
                    int b = imin(((e->y1 + VONE) >> VG_VF) / VG_TILE_H, ty1), t0, t1;
                    if (e->y1 + VONE < 0) continue;
                    for (int ty = a; ty <= b; ty++) {
                        if (!edge_cols(c, e, ty, tx0, tx1, &t0, &t1)) continue;
                        for (int tx = t0; tx <= t1; tx++) {
                            uint32_t *q = &h[(ty - ty0) * nx + tx - tx0];
                            if (pass) c->tile_ids[--*q] = i;
                            else ++*q;
                        }
                    }
                }
                if (!pass) {
                    for (uint32_t i = 0; i < nt; i++) { sum += h[i]; h[i] = sum; }
                    h[nt] = sum;
                    if (sum > c->tile_ids_cap) { c->tile_ids_need = sum; return VGC_NEED_IDS; }
                }
            }
        }
        for (int ty = ty0; ty <= ty1; ty++) {
            for (int i = 0; i < VG_TILE_H; i++)
                for (int s = 0; s < VG_MAX_SMP; s++) c->carry[i][s] = 0;
            for (int tx = tx0; tx <= tx1; tx++) {
                const uint32_t *h = &c->tile_head[(ty - ty0) * nx + tx - tx0];
                if (direct) tile(c, tx, ty, tx0, 0, c->n_edge, xs, xe, ys, ye);
                else        tile(c, tx, ty, tx0, c->tile_ids + h[0], h[1] - h[0], xs, xe, ys, ye);
            }
        }
        if (c->sink) {
            c->cx0 = imin(c->cx0, xs); c->cy0 = imin(c->cy0, ys);
            c->cx1 = imax(c->cx1, xe); c->cy1 = imax(c->cy1, ye);
        }
    }
    c->perf_edges += c->n_edge;
    shape_reset(c);
    return VGC_OK;
}

/* ---- path front end ------------------------------------------------------ */

typedef struct { int64_t x, y; } pt_t;          /* surface space, S.AF */

static int32_t to_vtx(int64_t v)
{
    v = (v + ((int64_t)1 << (VG_AF - VG_VF - 1))) >> (VG_AF - VG_VF);
    return (int32_t)sat(v, VG_VI + VG_VF + 1);
}

static pt_t xform(const vg_core_t *c, int64_t x, int64_t y, int trans)     /* x,y: S30.PF user space */
{
    const uint32_t *m = &c->rf[VG_REG_MATRIX_SX / 4];
    pt_t p;
    p.x = sat((s128)mulf(x, m[0], PF, VG_AF) + mulf(y, m[1], PF, VG_AF) + (trans ? f2x(m[2], VG_AF) : 0), VG_AF + 33);
    p.y = sat((s128)mulf(x, m[3], PF, VG_AF) + mulf(y, m[4], PF, VG_AF) + (trans ? f2x(m[5], VG_AF) : 0), VG_AF + 33);
    return p;
}

static void line(vg_core_t *c, pt_t a, pt_t b)
{
    add_edge(c, to_vtx(a.x), to_vtx(a.y), to_vtx(b.x), to_vtx(b.y));
}

static inline s128 abs128(s128 v) { return v < 0 ? -v : v; }

/* log2 of the number of segments; bend / 4^l bounds the distance between the curve
 * and its chords. */
static int seg_log2(s128 bend)
{
    int l = 0;
    for (int k = 0; k < 8; k++) l += bend > (s128)1 << (VG_AF - VG_CURVE_TOL + 2 * k);
    return l;
}

/* Bezier flattening by exact forward differences.  Positions are kept scaled
 * by 2^24 (72-bit accumulators), so only the final shift rounds.
 * a + c1 t + c2 t^2 + c3 t^3 at t = i / 2^l: a subset of the points for 256 segments. */
static void curve(vg_core_t *c, const pt_t *p, int deg)
{
    s128 f[2][4], c1[2], c2[2], c3[2], bend = 0;
    for (int k = 0; k < 2; k++) {
        s128 a = k ? p[0].y : p[0].x, b = k ? p[1].y : p[1].x, d = k ? p[2].y : p[2].x;
        if (deg == 2) { c1[k] = 2 * (b - a); c2[k] = a - 2 * b + d; c3[k] = 0; }
        else {
            s128 e = k ? p[3].y : p[3].x;
            c1[k] = 3 * (b - a); c2[k] = 3 * (a - 2 * b + d); c3[k] = e - a + 3 * (b - d);
        }
        f[k][0] = a * (1 << 24);
        /* the second derivative is largest at one of the ends */
        s128 u = abs128(c2[k]), v = abs128(c2[k] + 3 * c3[k]);
        bend += u > v ? u : v;
    }
    int l = seg_log2((bend + 3) >> 2), h = 8 - l;
    for (int k = 0; k < 2; k++) {
        f[k][1] = c1[k] * (1 << (16 + h)) + c2[k] * (1 << (8 + 2 * h)) + c3[k] * (1 << 3 * h);
        f[k][2] = c2[k] * (1 << (9 + 2 * h)) + 6 * c3[k] * (1 << 3 * h);
        f[k][3] = 6 * c3[k] * (1 << 3 * h);
    }
    pt_t q = p[0];
    for (int i = 1; i < 1 << l; i++) {
        pt_t n;
        for (int k = 0; k < 2; k++) {
            f[k][0] = SIG(VG_AF + 60, f[k][0] + f[k][1]);
            f[k][1] = SIG(VG_AF + 61, f[k][1] + f[k][2]);
            f[k][2] = SIG(VG_AF + 48, f[k][2] + f[k][3]);
        }
        n.x = (int64_t)((f[0][0] + (1 << 23)) >> 24); n.y = (int64_t)((f[1][0] + (1 << 23)) >> 24);
        line(c, q, n); q = n;
    }
    line(c, q, p[deg]);
}

/* cos/sin of a (2^-40 turn), S1.TF: quadrant reduction + TF CORDIC steps. */
static void cordic(int64_t a, int64_t *cs, int64_t *sn)
{
    const int64_t turn = (int64_t)1 << 40;
    a &= turn - 1;
    int quad = (int)((a + (turn >> 3)) >> 38) & 3;
    a -= (int64_t)quad << 38;
    if (a > turn >> 1) a -= turn;
    int64_t x = ROM_CORDIC_K >> (34 - TF), y = 0;
    for (int i = 0; i < TF; i++) {
        int64_t dx = y >> i, dy = x >> i;
        if (a >= 0) { x -= dx; y += dy; a -= rom_atan[i]; }
        else        { x += dx; y -= dy; a += rom_atan[i]; }
    }
    switch (quad) {
    case 0:  *cs = x;  *sn = y;  break;
    case 1:  *cs = -y; *sn = x;  break;
    case 2:  *cs = -x; *sn = -y; break;
    default: *cs = y;  *sn = -x; break;
    }
}

static void arc(vg_core_t *c, pt_t cur, pt_t C, pt_t U, pt_t V, int32_t a0, int32_t da, pt_t end)
{
    /* bend: 5 r da^2 >= r (2 pi da)^2 / 8, da rounded up to 2^-10 turn */
    pt_t q = cur;
    s128 rx = abs128(U.x) + abs128(V.x), ry = abs128(U.y) + abs128(V.y);
    int32_t t = (int32_t)((da < 0 ? -(int64_t)da : da) >> 20) + 1;
    int l = seg_log2((rx > ry ? rx : ry) * (5 * t * t) >> 20), h = 8 - l;
    for (int i = 1; i < 1 << l; i++) {
        int64_t cs, sn;
        pt_t n;
        cordic((int64_t)a0 * (1 << 10) + (int64_t)da * (i << h) * 4, &cs, &sn);
        n.x = cur.x + C.x + (int64_t)(((s128)U.x * cs + (s128)V.x * sn) >> TF);
        n.y = cur.y + C.y + (int64_t)(((s128)U.y * cs + (s128)V.y * sn) >> TF);
        line(c, q, n); q = n;
    }
    line(c, q, end);
}

/* User-space coordinates are S30.PF; sums saturate. */
static inline int64_t uadd(int64_t a, int64_t b) { return sat((s128)a + b, UW); }
static inline int64_t mirror(int64_t o, int64_t p) { return sat((s128)2 * o - p, UW); }

static int path_run(vg_core_t *c)
{
    static const uint8_t nw[16] = { 0, 2, 2, 1, 1, 4, 6, 2, 4, 5, 5, 5, 5, 10, 0, 0 };
    const uint32_t *w = (const uint32_t *)c->path, *end = w + c->path_size / 4;
    uint32_t scale = c->rf[VG_REG_PATH_SCALE / 4];                              /* 0 means 1.0 */
    int64_t bias = sat(f2x(c->rf[VG_REG_PATH_BIAS / 4], PF), UW);
    int64_t ox = c->fe.ox, oy = c->fe.oy, sx = c->fe.sx, sy = c->fe.sy, px = c->fe.px, py = c->fe.py;
    pt_t o = { c->fe.cx, c->fe.cy }, s = { c->fe.mx, c->fe.my };
    if (scale == 0) scale = 0x3F800000;
    w += c->fe.pos;

    while (w < end) {
        uint32_t cmd = *w++ & 0xFF, rel = cmd & 1, op = cmd >> 1 & 15;
        int64_t v[6];
        if (w + nw[op] > end) { c->error |= VGC_BAD_PATH; break; }
        for (int i = 0; i < nw[op] && i < 6; i++) {
            v[i] = sat(f2x(w[i], PF), UW);
            if (op != VG_PATH_CMD_ARC_PARAM >> 1) {
                if (scale != 0x3F800000) v[i] = sat(mulf(v[i], scale, PF, PF), UW);
                v[i] = uadd(v[i], bias);
            }
        }
        pt_t p[4];
        p[0] = o;
        if (rel && op != VG_PATH_CMD_HLINE_TO >> 1 && op != VG_PATH_CMD_VLINE_TO >> 1)
            for (int i = 0; i < nw[op] && i < 6; i += 2) { v[i] = uadd(v[i], ox); v[i + 1] = uadd(v[i + 1], oy); }
        switch (cmd & ~1u) {
        case VG_PATH_CMD_CLOSE_PATH:
            line(c, o, s); o = s; ox = px = sx; oy = py = sy; break;
        case VG_PATH_CMD_MOVE_TO:
            line(c, o, s);
            ox = px = sx = v[0]; oy = py = sy = v[1];
            o = s = xform(c, ox, oy, 1); break;
        case VG_PATH_CMD_HLINE_TO:
        case VG_PATH_CMD_VLINE_TO:
        case VG_PATH_CMD_LINE_TO:
            if ((cmd & ~1u) == VG_PATH_CMD_HLINE_TO)      ox = rel ? uadd(v[0], ox) : v[0];
            else if ((cmd & ~1u) == VG_PATH_CMD_VLINE_TO) oy = rel ? uadd(v[0], oy) : v[0];
            else { ox = v[0]; oy = v[1]; }
            px = ox; py = oy;
            p[1] = xform(c, ox, oy, 1); line(c, o, p[1]); o = p[1]; break;
        case VG_PATH_CMD_QUAD_TO:
            px = v[0]; py = v[1]; ox = v[2]; oy = v[3];
            p[1] = xform(c, px, py, 1); p[2] = xform(c, ox, oy, 1); curve(c, p, 2); o = p[2]; break;
        case VG_PATH_CMD_SQUAD_TO:
            px = mirror(ox, px); py = mirror(oy, py); ox = v[0]; oy = v[1];
            p[1] = xform(c, px, py, 1); p[2] = xform(c, ox, oy, 1); curve(c, p, 2); o = p[2]; break;
        case VG_PATH_CMD_CUBIC_TO:
            p[1] = xform(c, v[0], v[1], 1);
            px = v[2]; py = v[3]; ox = v[4]; oy = v[5];
            p[2] = xform(c, px, py, 1); p[3] = xform(c, ox, oy, 1); curve(c, p, 3); o = p[3]; break;
        case VG_PATH_CMD_SCUBIC_TO:
            p[1] = xform(c, mirror(ox, px), mirror(oy, py), 1);
            px = v[0]; py = v[1]; ox = v[2]; oy = v[3];
            p[2] = xform(c, px, py, 1); p[3] = xform(c, ox, oy, 1); curve(c, p, 3); o = p[3]; break;
        case VG_PATH_CMD_ARC_PARAM:
            ox = px = sat(f2x(w[8], PF), UW); oy = py = sat(f2x(w[9], PF), UW);
            p[1] = xform(c, ox, oy, 1);
            arc(c, o, xform(c, v[0], v[1], 0), xform(c, v[2], v[3], 0), xform(c, v[4], v[5], 0),
                (int32_t)w[6], (int32_t)w[7], p[1]);
            o = p[1]; break;
        case VG_PATH_CMD_FLUSH: {
            line(c, o, s);
            o = s;
            if (shape_fill(c)) {                /* tile lists do not fit: stop here */
                c->fe.pos = (uint32_t)(w - (const uint32_t *)c->path);
                c->fe.ox = ox; c->fe.oy = oy; c->fe.sx = sx; c->fe.sy = sy; c->fe.px = px; c->fe.py = py;
                c->fe.cx = o.x; c->fe.cy = o.y; c->fe.mx = s.x; c->fe.my = s.y;
                return VGC_NEED_IDS;
            }
            break; }
        default:
            c->error |= VGC_BAD_PATH; w = end; continue;
        }
        w += nw[op];
    }
    line(c, o, s);
    c->fe.pos = c->path_size / 4;               /* nothing left after this shape */
    c->fe.cx = c->fe.mx = s.x; c->fe.cy = c->fe.my = s.y;
    return shape_fill(c);
}

/* ---- per-draw set-up ------------------------------------------------------ */

static void samples(vg_core_t *c, const int32_t *x, const int32_t *y, const int32_t *w, int n)
{
    const int s = 16 - VG_VF, h = s ? 1 << (s - 1) : 0;
    int32_t sum = 0;
    c->smp_n = n; c->smp_r = 0; c->gaussian = w != 0;
    for (int i = 0; i < n; i++) {
        c->sx[i] = (x[i] + h) >> s; c->sy[i] = (y[i] + h) >> s;
        c->sw[i] = 0;
        if (w) {                                /* round the running sum: the total stays exactly 1.0 */
            int32_t a = sum;
            sum += w[i];
            c->sw[i] = (int32_t)((((int64_t)sum << VG_WF) + 32768) >> 16) - (int32_t)((((int64_t)a << VG_WF) + 32768) >> 16);
        }
        c->smp_r = imax(c->smp_r, imax(c->sy[i], -c->sy[i]));
    }
}

/* Float register -> S.frac, saturated to n bits. */
static int64_t reg_f(const vg_core_t *c, uint32_t o, int frac, int n) { return sat(f2x(c->rf[o / 4], frac), n); }

static void tex_setup(vg_core_t *c, int u)
{
    vgc_tex_t *t = &c->tex[u];
    const uint32_t *r = &c->rf[VG_REG_TEX(u, 0) / 4];
    fmt_decode(&t->fmt, r[VG_TEX_PIXBITS / 4], r[VG_TEX_PIXSHIFT / 4]);
    t->orgx = (int)r[VG_TEX_ORG_X / 4]; t->orgy = (int)(r[VG_TEX_ORG_Y / 4] & 7);
    t->tiled = (int)(r[VG_TEX_LAYOUT / 4] & 1);
    t->tiling = (int)(r[VG_TEX_TILING / 4] & 3);
    t->quality = (int)(r[VG_TEX_QUALITY / 4] & 3);
    t->levels = imin(imax((int)r[VG_TEX_LEVELS / 4], 1), VG_MAX_MIP);
    t->proj = r[VG_TEX_PROJ / 4] & 1;
    for (int i = 0; i < 9; i++) t->m[i] = sat(f2x(r[VG_TEX_MATRIX(i) / 4], MF), MF + (i % 3 == 2 ? 29 : 15));     /* S.MF */
    for (int l = 0; l < t->levels; l++) {
        const uint32_t *q = &r[VG_TEX_LV(l, 0) / 4];
        t->lv[l].base = c->tex_ptr[u][l]; t->lv[l].stride = (int32_t)q[1];
        t->lv[l].w = (int32_t)q[2]; t->lv[l].h = (int32_t)q[3];
    }
    t->fill.r = clamp1(f2x(r[VG_TEX_FILL(0) / 4], VG_CF)); t->fill.g = clamp1(f2x(r[VG_TEX_FILL(1) / 4], VG_CF));
    t->fill.b = clamp1(f2x(r[VG_TEX_FILL(2) / 4], VG_CF)); t->fill.a = clamp1(f2x(r[VG_TEX_FILL(3) / 4], VG_CF));
    t->fill.f = SRGB;
    convert(&t->fill, t->fmt.f); premul(&t->fill);
    t->ewa_valid = 0;
}

static void ramp_setup(vg_core_t *c)
{
    c->ramp_n = imin(imax((int)c->rf[VG_REG_CRAMP_COUNT / 4], 2), VG_MAX_RAMP_STOPS);
    c->ramp_fmt = SRGB | (c->rf[VG_REG_RAMP_PREMULT / 4] & 1 ? PRE : 0);
    for (int i = 0; i < c->ramp_n; i++) {
        vgc_stop_t *s = &c->ramp[i];
        s->ofs = (int32_t)reg_f(c, VG_REG_RAMP_STOP(i, 0), VG_GF, VG_GF + 2);
        s->ofs = imin(imax(s->ofs, 0), GONE);
        s->c.r = clamp1(reg_f(c, VG_REG_RAMP_STOP(i, 1), VG_CF, VG_CF + 2)); s->c.g = clamp1(reg_f(c, VG_REG_RAMP_STOP(i, 2), VG_CF, VG_CF + 2));
        s->c.b = clamp1(reg_f(c, VG_REG_RAMP_STOP(i, 3), VG_CF, VG_CF + 2)); s->c.a = clamp1(reg_f(c, VG_REG_RAMP_STOP(i, 4), VG_CF, VG_CF + 2));
        s->c.f = SRGB;
        if (c->ramp_fmt & PRE) premul(&s->c);
    }
    for (int i = 0; i < c->ramp_n - 1; i++) {
        int32_t d = c->ramp[i + 1].ofs - c->ramp[i].ofs;
        c->ramp[i].inv = d > 0 ? ((int64_t)1 << 40) / d : 0;
    }
    for (int k = 0; k < 4; k++) c->ramp_avg[k] = 0;
    ramp_integrate(c, 0, GONE, 1, c->ramp_avg);
}

/* The part of the surface that the operation can draw to: the smallest rectangle around all scissor
 * rectangles, cut to the surface.  Empty ones and those left of or above the surface don't count. */
static void area_setup(vg_core_t *c)
{
    int64_t x0 = 0, y0 = 0, x1 = VG_MAX_DIM, y1 = VG_MAX_DIM;
    if (c->scissor_n >= 0) {
        x0 = y0 = VG_MAX_DIM; x1 = y1 = 0;
        for (int i = 0; i < c->scissor_n; i++) {
            const int32_t *r = c->scis[i];
            int64_t a = r[0], b = r[1], e = a + r[2], f = b + r[3];
            if (r[2] <= 0 || r[3] <= 0 || e <= 0 || f <= 0 || a >= VG_MAX_DIM || b >= VG_MAX_DIM) continue;
            if (a < x0) x0 = a < 0 ? 0 : a;
            if (b < y0) y0 = b < 0 ? 0 : b;
            if (e > x1) x1 = e;
            if (f > y1) y1 = f;
        }
    }
    c->ax0 = (int)x0; c->ax1 = x1 < c->w ? (int)x1 : c->w;
    c->ay0 = (int)y0; c->ay1 = y1 < c->h ? (int)y1 : c->h;
}

static void setup(vg_core_t *c)
{
    const uint32_t *r = c->rf;
    c->error = 0; c->memo = 0; c->perf_edges = 0;
    c->w = imin((int)r[VG_REG_SURF_WIDTH / 4], VG_MAX_DIM); c->h = imin((int)r[VG_REG_SURF_HEIGHT / 4], VG_MAX_DIM);
    fmt_decode(&c->sfmt, r[VG_REG_SURF_PIXBITS / 4], r[VG_REG_SURF_PIXSHIFT / 4]);
    c->surf_tiled = (r[VG_REG_SURF_LAYOUT / 4] & VG_LAYOUT_SURF) != 0;
    c->cov_tiled = (r[VG_REG_SURF_LAYOUT / 4] & VG_LAYOUT_COV) != 0;
    c->mask_tiled = (r[VG_REG_SURF_LAYOUT / 4] & VG_LAYOUT_MASK) != 0;
    c->ns = (int)r[VG_REG_SURF_SAMPLES / 4];
    c->sink = (int)r[VG_REG_RASTER_SINK / 4] & 1;
    c->even_odd = r[VG_REG_FILL_RULE / 4] == VG_REG_FILL_EVEN_ODD;
    c->blend = (int)r[VG_REG_BLEND_MODE / 4];
    c->scissor_n = r[VG_REG_SCISSOR_EN / 4] & 1 ? imin((int)r[VG_REG_SCISSOR_COUNT / 4], VG_MAX_SCISSOR) : -1;
    for (int i = 0; i < VG_MAX_SCISSOR; i++)
        for (int k = 0; k < 4; k++) c->scis[i][k] = (int32_t)r[VG_REG_SCISSOR_RECT(i, k) / 4];
    area_setup(c);

    if (c->ns == 32)     samples(c, rom_smp_ms32_x, rom_smp_ms32_y, 0, 32);
    else if (c->ns == 4) samples(c, rom_smp_ms4_x, rom_smp_ms4_y, 0, 4);
    else {
        static const int32_t zero[1] = { 0 };
        c->ns = 1;
        if (r[VG_REG_AA_SAMPLES / 4] == VG_AA_NONE)    samples(c, zero, zero, 0, 1);
        else if (r[VG_REG_AA_SAMPLES / 4] == VG_AA_4X) samples(c, rom_smp_faster_x, rom_smp_faster_y, 0, 8);
        else samples(c, rom_smp_better_x, rom_smp_better_y, rom_smp_better_w, 32);
    }
    c->mask_en = r[VG_REG_MASK_EN / 4] & 1 && c->mask;
    c->mask_l2 = r[VG_REG_MASK_BITS / 4] == 1 ? 0 : r[VG_REG_MASK_BITS / 4] == 4 ? 2 : 3;
    c->xform_en = r[VG_REG_COLOR_XFORM_EN / 4] & 1;
    for (int i = 0; i < 8; i++) c->xform[i] = reg_f(c, VG_REG_COLOR_XFORM_0 + 4 * i, i < 4 ? 16 : VG_CF, i < 4 ? 24 : VG_CF + 2);

    c->paint = (int)r[VG_REG_GRAD_TYPE / 4];
    c->spread = (int)r[VG_REG_GRAD_SPREAD / 4];
    c->solid.r = clamp1(reg_f(c, VG_REG_FILL_COLOR_R_F, VG_CF, VG_CF + 2)); c->solid.g = clamp1(reg_f(c, VG_REG_FILL_COLOR_G_F, VG_CF, VG_CF + 2));
    c->solid.b = clamp1(reg_f(c, VG_REG_FILL_COLOR_B_F, VG_CF, VG_CF + 2)); c->solid.a = clamp1(reg_f(c, VG_REG_FILL_COLOR_A_F, VG_CF, VG_CF + 2));
    c->solid.f = SRGB;
    premul(&c->solid);
    if (c->paint == VG_GRAD_LINEAR || c->paint == VG_GRAD_RADIAL) {
        static const uint16_t gr[6] = { VG_REG_GRAD_GX, VG_REG_GRAD_GY, VG_REG_GRAD_G0,
                                        VG_REG_GRAD_GHX, VG_REG_GRAD_GHY, VG_REG_GRAD_GH0 };
        ramp_setup(c);
        for (int i = 0; i < 6; i++) c->g[i] = reg_f(c, gr[i], MF, MF + (i % 3 == 2 ? 29 : 15));     /* S.MF */
        c->g_rho = (int32_t)reg_f(c, VG_REG_GRAD_RHO, VG_GF, 32);
        c->g_fx = (int32_t)reg_f(c, VG_REG_GRAD_FX, VG_RF, VG_RF + 2); c->g_fy = (int32_t)reg_f(c, VG_REG_GRAD_FY, VG_RF, VG_RF + 2);
        c->g_d = reg_f(c, VG_REG_GRAD_D, VG_RF, VG_RF + 11);
    }
    c->image_en = r[VG_REG_IMAGE_EN / 4] & 1; c->image_mode = (int)r[VG_REG_IMAGE_MODE / 4];
    if (c->image_en) tex_setup(c, VG_TEX_IMAGE);
    if (c->paint == VG_GRAD_PATTERN) tex_setup(c, VG_TEX_PATTERN);

    c->src_const = 0;
    if (!c->image_en && c->paint == VG_GRAD_NONE) {
        shade(c, 0, 0, &c->src, &c->sar, &c->sag, &c->sab);
        c->src_const = 1;
    }
}

int vgc_draw(vg_core_t *c)
{
    setup(c);
    shape_reset(c);
    pt_t o = xform(c, 0, 0, 1);
    c->fe.pos = 0;
    c->fe.ox = c->fe.oy = c->fe.sx = c->fe.sy = c->fe.px = c->fe.py = 0;
    c->fe.cx = c->fe.mx = o.x; c->fe.cy = c->fe.my = o.y;
    int e = path_run(c);
    return e | (int)c->error;
}

/* Fill the surface inside the scissor rectangles; no path is fetched. */
int vgc_clear(vg_core_t *c)
{
    setup(c);
    shape_reset(c);
    add_edge(c, 0, 0, 0, c->h * VONE);
    add_edge(c, c->w * VONE, c->h * VONE, c->w * VONE, 0);
    return shape_fill(c) | (int)c->error;
}

int vgc_resume(vg_core_t *c)
{
    int e = shape_fill(c);
    if (!e) e = path_run(c);
    return e | (int)c->error;
}

int vgc_resolve(vg_core_t *c)
{
    setup(c);
    for (int y = c->cy0; y < c->cy1; y++)
        for (int x = c->cx0; x < c->cx1; x++) {
            uint32_t *p = cov_word(c, x, y), m = *p;
            if (!m) continue;
            *p = 0;                             /* read and clear */
            pixel(c, x, y, (uint32_t)__builtin_popcount(m) * (WONE / (uint32_t)c->smp_n), m);
        }
    c->cx0 = c->cy0 = INT32_MAX; c->cx1 = c->cy1 = 0;
    return VGC_OK;
}
