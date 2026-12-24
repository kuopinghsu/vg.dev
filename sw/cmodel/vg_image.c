/*
 * vg_image.c - driver-side colours, pixel formats, images and surfaces.
 * See vg_image.h.
 */
#include "vg_image.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static int imin(int a, int b) { return a < b ? a : b; }
static int imax(int a, int b) { return a > b ? a : b; }
static int addsat(int a, int b) { long long r = (long long)a + b; return r > INT32_MAX ? INT32_MAX : (int)r; }
static int posmod(int a, int b) { int r = a % b; return r < 0 ? r + b : r; }

/* =========================================================================
 * Colours
 * ========================================================================= */
static float clampf(float v, float hi) { return v != v || v < 0.f ? 0.f : v > hi ? hi : v; }

void vgi_clamp(vgi_color_t *c)
{
    c->a = clampf(c->a, 1.f);
    float u = c->f & VGI_PRE ? c->a : 1.f;
    c->r = clampf(c->r, u); c->g = clampf(c->g, u); c->b = clampf(c->b, u);
}

static float to_srgb(float c)
{
    return c <= 0.00304f ? c * 12.92f : 1.0556f * (float)pow(c, 1.0f / 2.4f) - 0.0556f;
}

static float to_linear(float c)
{
    return c <= 0.03928f ? c / 12.92f : (float)pow((c + 0.0556f) / 1.0556f, 2.4f);
}

void vgi_premultiply(vgi_color_t *c)
{
    if (c->f & VGI_PRE) return;
    c->r *= c->a; c->g *= c->a; c->b *= c->a;
    c->f |= VGI_PRE;
}

void vgi_unpremultiply(vgi_color_t *c)
{
    if (!(c->f & VGI_PRE)) return;
    float o = c->a != 0.f ? 1.0f / c->a : 0.f;
    c->r *= o; c->g *= o; c->b *= o;
    c->f &= ~(unsigned)VGI_PRE;
}

void vgi_convert(vgi_color_t *c, unsigned f)
{
    if (c->f == f) return;
    vgi_unpremultiply(c);
    unsigned in = c->f & (VGI_SRGB | VGI_LUM), out = f & (VGI_SRGB | VGI_LUM);
    if (in != out) {
        if ((out & VGI_LUM) && !(in & VGI_LUM)) {           /* RGB -> luminance is linear */
            if (in & VGI_SRGB) { c->r = to_linear(c->r); c->g = to_linear(c->g); c->b = to_linear(c->b); }
            float l = 0.2126f * c->r + 0.7152f * c->g + 0.0722f * c->b;
            c->r = c->g = c->b = out & VGI_SRGB ? to_srgb(l) : l;
        } else if ((in ^ out) & VGI_SRGB) {
            float (*fn)(float) = out & VGI_SRGB ? to_srgb : to_linear;
            c->r = fn(c->r);
            if (in & VGI_LUM) c->g = c->b = c->r;
            else { c->g = fn(c->g); c->b = fn(c->b); }
        }
    }
    c->f = f & ~(unsigned)VGI_PRE;
    if (f & VGI_PRE) vgi_premultiply(c);
}

static float code_to_float(uint32_t v, int bits)
{
    uint32_t m = (1u << bits) - 1;
    return (float)(v & m) / (float)m;
}

static uint32_t float_to_code(float c, int bits)
{
    int m = (1 << bits) - 1;
    return (uint32_t)imin(imax((int)floor(c * (float)m + 0.5f), 0), m);
}

void vgi_unpack(vgi_color_t *c, uint32_t v, const vgi_desc_t *d)
{
    c->f = d->f;
    if (d->lb) {
        c->r = c->g = c->b = code_to_float(v, d->lb);
        c->a = 1.f;
        return;
    }
    c->r = d->rb ? code_to_float(v >> d->rs, d->rb) : 1.f;
    c->g = d->gb ? code_to_float(v >> d->gs, d->gb) : 1.f;
    c->b = d->bb ? code_to_float(v >> d->bs, d->bb) : 1.f;
    c->a = d->ab ? code_to_float(v >> d->as, d->ab) : 1.f;
    if (d->f & VGI_PRE) { c->r = fminf(c->r, c->a); c->g = fminf(c->g, c->a); c->b = fminf(c->b, c->a); }
}

uint32_t vgi_pack(const vgi_color_t *c, const vgi_desc_t *d)
{
    if (d->lb) return float_to_code(c->r, d->lb);
    return (d->rb ? float_to_code(c->r, d->rb) << d->rs : 0) | (d->gb ? float_to_code(c->g, d->gb) << d->gs : 0) |
           (d->bb ? float_to_code(c->b, d->bb) << d->bs : 0) | (d->ab ? float_to_code(c->a, d->ab) << d->as : 0);
}

/* =========================================================================
 * Formats
 * ========================================================================= */
int vgi_format_ok(int f) { return f >= VG_sRGBX_8888 && f <= VG_lABGR_8888_PRE; }

/* VGImageFormat = base format (bits 0-3) + channel order (bit 6: alpha first,
 * bit 7: BGR). */
void vgi_format_desc(vgi_desc_t *d, int format)
{
    static const struct { uint8_t rb, gb, bb, ab, lb, bpp, f; } t[15] = {
        { 8, 8, 8, 0, 0, 32, VGI_SRGB }, { 8, 8, 8, 8, 0, 32, VGI_SRGB }, { 8, 8, 8, 8, 0, 32, VGI_SRGB | VGI_PRE },
        { 5, 6, 5, 0, 0, 16, VGI_SRGB }, { 5, 5, 5, 1, 0, 16, VGI_SRGB }, { 4, 4, 4, 4, 0, 16, VGI_SRGB },
        { 0, 0, 0, 0, 8, 8, VGI_SRGB | VGI_LUM },
        { 8, 8, 8, 0, 0, 32, 0 }, { 8, 8, 8, 8, 0, 32, 0 }, { 8, 8, 8, 8, 0, 32, VGI_PRE },
        { 0, 0, 0, 0, 8, 8, VGI_LUM }, { 0, 0, 0, 8, 0, 8, 0 }, { 0, 0, 0, 0, 1, 1, VGI_LUM },
        { 0, 0, 0, 1, 0, 1, 0 }, { 0, 0, 0, 4, 0, 4, 0 },
    };
    int b = format & 15;
    memset(d, 0, sizeof *d);
    if (b > 14) b = 0;
    d->rb = t[b].rb; d->gb = t[b].gb; d->bb = t[b].bb; d->ab = t[b].ab; d->lb = t[b].lb;
    d->bpp = t[b].bpp; d->f = t[b].f; d->format = format;
    if (!d->rb) return;                                     /* single channel: shift 0 */
    int afirst = format >> 6 & 1, bgr = format >> 7 & 1;
    int ab = d->ab ? d->ab : d->bpp - d->rb - d->gb - d->bb;/* X channel of the 32-bit formats */
    int p = afirst ? 0 : ab, first = bgr ? d->rb : d->bb;   /* lowest colour channel */
    d->as = afirst && d->ab ? d->rb + d->gb + d->bb : 0;
    d->gs = p + first;
    if (bgr) { d->rs = p; d->bs = p + first + d->gb; } else { d->bs = p; d->rs = p + first + d->gb; }
}

void vgi_surface_desc(vgi_desc_t *d, int r, int g, int b, int a, int l, int bpp, unsigned f)
{
    memset(d, 0, sizeof *d);
    d->rb = r; d->gb = g; d->bb = b; d->ab = a; d->lb = l;
    d->bs = b ? a : 0; d->gs = g ? a + b : 0; d->rs = r ? a + b + g : 0;
    d->bpp = bpp; d->format = -1;
    d->f = (l ? VGI_LUM : 0) | f;
}

void vgi_desc_regs(const vgi_desc_t *d, uint32_t *bits, uint32_t *shift)
{
    int l2 = 0;
    while ((1 << l2) < d->bpp) l2++;
    *bits = (uint32_t)(d->rb | d->gb << 4 | d->bb << 8 | d->ab << 12 | d->lb << 16 | l2 << 20) | d->f << 24;
    *shift = (uint32_t)(d->rs | d->gs << 8 | d->bs << 16) | (uint32_t)d->as << 24;
}

/* =========================================================================
 * Images
 * ========================================================================= */
vgi_image_t *vgi_image_new(const vgi_desc_t *d, int w, int h, unsigned quality)
{
    vgi_image_t *im = calloc(1, sizeof *im);
    vgi_store_t *st = calloc(1, sizeof *st);
    int stride = (int)(((long long)w * d->bpp + 7) / 8);
    if (im && st) st->data = calloc((size_t)stride * (size_t)h + 1, 1);
    if (!im || !st || !st->data) { free(im); free(st); return NULL; }
    st->refs = 1; st->version = 1;
    im->refs = 1; im->d = *d; im->w = w; im->h = h;
    im->stride = stride; im->quality = quality; im->store = st;
    return im;
}

vgi_image_t *vgi_image_child(vgi_image_t *p, int x, int y, int w, int h)
{
    vgi_image_t *im = calloc(1, sizeof *im);
    if (!im) return NULL;
    im->refs = 1; im->d = p->d; im->w = w; im->h = h;
    im->stride = p->stride; im->quality = p->quality; im->ox = p->ox + x; im->oy = p->oy + y;
    im->store = p->store; im->store->refs++;
    im->parent = p; p->refs++;
    return im;
}

/* Application memory as an image, for the duration of one call. */
void vgi_image_wrap(vgi_image_t *im, vgi_store_t *st, const vgi_desc_t *d, int w, int h, int stride, void *data)
{
    memset(im, 0, sizeof *im);
    st->data = data; st->refs = 1; st->version = 1;
    im->d = *d; im->w = w; im->h = h; im->stride = stride; im->store = st;
}

static void drop_mips(vgi_image_t *im)
{
    for (int i = 0; i < im->nmip; i++) vgi_image_unref(im->mip[i]);
    im->nmip = 0; im->mip_version = 0;
}

void vgi_image_unref(vgi_image_t *im)
{
    while (im && --im->refs == 0) {
        vgi_image_t *p = im->parent;
        drop_mips(im);
        if (--im->store->refs == 0) { free(im->store->data); free(im->store); }
        free(im);
        im = p;
    }
}

int vgi_image_overlaps(const vgi_image_t *a, const vgi_image_t *b)
{
    return a->store == b->store && a->ox < b->ox + b->w && b->ox < a->ox + a->w &&
           a->oy < b->oy + b->h && b->oy < a->oy + a->h;
}

const uint8_t *vgi_image_row0(const vgi_image_t *im) { return im->store->data + (long)im->oy * im->stride; }

static uint32_t raw_read(const vgi_image_t *im, int x, int y)
{
    const uint8_t *row = im->store->data + (long)(y + im->oy) * im->stride;
    x += im->ox;
    switch (im->d.bpp) {
    case 32: { uint32_t v; memcpy(&v, row + 4L * x, 4); return v; }
    case 16: { uint16_t v; memcpy(&v, row + 2L * x, 2); return v; }
    case 8:  return row[x];
    case 4:  return row[x >> 1] >> ((x & 1) << 2) & 15;
    default: return row[x >> 3] >> (x & 7) & 1;
    }
}

static void raw_write(vgi_image_t *im, int x, int y, uint32_t v)
{
    uint8_t *row = im->store->data + (long)(y + im->oy) * im->stride;
    x += im->ox;
    switch (im->d.bpp) {
    case 32: memcpy(row + 4L * x, &v, 4); break;
    case 16: { uint16_t s = (uint16_t)v; memcpy(row + 2L * x, &s, 2); break; }
    case 8:  row[x] = (uint8_t)v; break;
    case 4:  { int s = (x & 1) << 2; row[x >> 1] = (uint8_t)((row[x >> 1] & ~(15 << s)) | v << s); break; }
    default: { int s = x & 7; row[x >> 3] = (uint8_t)((row[x >> 3] & ~(1 << s)) | v << s); break; }
    }
}

/* n equal pixels: whole bytes at once where the format allows it */
static void raw_fill(vgi_image_t *im, int x, int y, int n, uint32_t v)
{
    int per = im->d.bpp < 8 ? 8 / im->d.bpp : 1;                /* pixels per byte */
    if (im->d.bpp <= 8) {
        for (; n > 0 && (x + im->ox) % per; x++, n--) raw_write(im, x, y, v);
        uint32_t b = im->d.bpp == 1 ? v * 255 : im->d.bpp == 4 ? v * 17 : v;
        memset(im->store->data + (long)(y + im->oy) * im->stride + (x + im->ox) / per, (int)b, (size_t)(n / per));
        x += n / per * per; n %= per;
    }
    for (int i = 0; i < n; i++) raw_write(im, x + i, y, v);
}

void vgi_image_read(const vgi_image_t *im, int x, int y, vgi_color_t *c) { vgi_unpack(c, raw_read(im, x, y), &im->d); }

void vgi_image_write(vgi_image_t *im, int x, int y, const vgi_color_t *c)
{
    raw_write(im, x, y, vgi_pack(c, &im->d));
    im->store->version++;
}

/* Clip (x,y,w,h) to (0,0,W,H).  Returns 0 when nothing is left. */
static int clip(int *x, int *y, int *w, int *h, int W, int H)
{
    int x1 = imin(addsat(*x, *w), W), y1 = imin(addsat(*y, *h), H);
    *x = imax(*x, 0); *y = imax(*y, 0);
    *w = x1 - *x; *h = y1 - *y;
    return *w > 0 && *h > 0;
}

/* Clip a copy rectangle against its source and destination. */
static int clip_copy(int *sx, int *sy, int *dx, int *dy, int *w, int *h, int sw, int sh, int dw, int dh)
{
    long long s, e, d;
#define AXIS(S, D, N, SN, DN) \
    s = *S; d = *D; e = s + *N; \
    if (s < 0) { d -= s; s = 0; } \
    if (e > SN) e = SN; \
    if (d < 0) { s -= d; d = 0; } \
    if (d + (e - s) > DN) e = s + DN - d; \
    if (e <= s) return 0; \
    *S = (int)s; *D = (int)d; *N = (int)(e - s);
    AXIS(sx, dx, w, sw, dw)
    AXIS(sy, dy, h, sh, dh)
#undef AXIS
    return 1;
}

static uint32_t clear_code(const vgi_desc_t *d, const float rgba[4])
{
    vgi_color_t c = { rgba[0], rgba[1], rgba[2], rgba[3], VGI_SRGB };
    vgi_clamp(&c);
    vgi_convert(&c, d->f);
    return vgi_pack(&c, d);
}

void vgi_image_clear(vgi_image_t *im, const float rgba[4], int x, int y, int w, int h)
{
    if (!clip(&x, &y, &w, &h, im->w, im->h)) return;
    uint32_t v = clear_code(&im->d, rgba);
    for (int j = 0; j < h; j++) raw_fill(im, x, y + j, w, v);
    im->store->version++;
}

/* Convert packed pixels, remembering the last one: images have long runs. */
typedef struct { uint32_t in, out; int valid; } pix_cache_t;

static uint32_t convert_code(pix_cache_t *pc, uint32_t v, const vgi_desc_t *s, const vgi_desc_t *d)
{
    if (!pc->valid || pc->in != v) {
        vgi_color_t c;
        vgi_unpack(&c, v, s);
        vgi_convert(&c, d->f);
        pc->in = v; pc->out = vgi_pack(&c, d); pc->valid = 1;
    }
    return pc->out;
}

static float dither1(float c, int bits, float m)
{
    float n = (float)((1 << bits) - 1), fc = c * n, ic = (float)floor(fc);
    if (fc - ic > m) ic += 1.0f;
    return fminf(ic / n, 1.0f);
}

void vgi_image_blit(vgi_image_t *dst, const vgi_image_t *src, int sx, int sy, int dx, int dy, int w, int h, int dither)
{
    static const float mat[16] = { 0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5 };
    if (!clip_copy(&sx, &sy, &dx, &dy, &w, &h, src->w, src->h, dst->w, dst->h)) return;
    /* source and destination may overlap: read everything first */
    uint32_t *tmp = malloc(4 * (size_t)w * (size_t)h);
    if (!tmp) return;
    pix_cache_t pc = { 0, 0, 0 };
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            uint32_t v = raw_read(src, sx + i, sy + j);
            if (!dither) { tmp[(size_t)j * w + i] = convert_code(&pc, v, &src->d, &dst->d); continue; }
            vgi_color_t c;
            vgi_unpack(&c, v, &src->d);
            vgi_convert(&c, dst->d.f);
            float m = mat[(j & 3) * 4 + (i & 3)] / 16.0f;
            const vgi_desc_t *d = &dst->d;
            int rb = d->lb ? d->lb : d->rb, gb = d->lb ? d->lb : d->gb, bb = d->lb ? d->lb : d->bb;
            if (rb) c.r = dither1(c.r, rb, m);
            if (gb) c.g = dither1(c.g, gb, m);
            if (bb) c.b = dither1(c.b, bb, m);
            if (d->ab) c.a = dither1(c.a, d->ab, m);
            tmp[(size_t)j * w + i] = vgi_pack(&c, d);
        }
    }
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) raw_write(dst, dx + i, dy + j, tmp[(size_t)j * w + i]);
    dst->store->version++;
    free(tmp);
}

/* Box-filtered mip-map chain, down to 1x1. */
int vgi_image_mips(vgi_image_t *im)
{
    if (im->mip_version == im->store->version) return 1;
    drop_mips(im);
    unsigned pf = im->d.f | VGI_PRE;
    const vgi_image_t *prev = im;
    while ((prev->w > 1 || prev->h > 1) && im->nmip < 15) {
        int nw = (prev->w + 1) / 2, nh = (prev->h + 1) / 2;
        vgi_image_t *n = vgi_image_new(&im->d, nw, nh, im->quality);
        if (!n) { drop_mips(im); return 0; }
        for (int j = 0; j < nh; j++) {
            int sv = (int)floor((float)j / (float)nh * prev->h), ev = (int)ceil((float)(j + 1) / (float)nh * prev->h);
            for (int i = 0; i < nw; i++) {
                int su = (int)floor((float)i / (float)nw * prev->w), eu = (int)ceil((float)(i + 1) / (float)nw * prev->w);
                vgi_color_t c = { 0, 0, 0, 0, pf };
                int cnt = 0;
                for (int y = sv; y < ev; y++)
                    for (int x = su; x < eu; x++, cnt++) {
                        vgi_color_t p;
                        vgi_image_read(prev, x, y, &p);
                        vgi_convert(&p, pf);
                        c.r += p.r; c.g += p.g; c.b += p.b; c.a += p.a;
                    }
                float k = 1.0f / cnt;
                c.r *= k; c.g *= k; c.b *= k; c.a *= k;
                vgi_convert(&c, im->d.f);
                vgi_image_write(n, i, j, &c);
            }
        }
        im->mip[im->nmip++] = n;
        prev = n;
    }
    im->mip_version = im->store->version;
    return 1;
}

/* =========================================================================
 * Filters
 * ========================================================================= */
static unsigned proc_format(int lin, int pre) { return (lin ? 0u : VGI_SRGB) | (pre ? VGI_PRE : 0u); }

static void write_filtered(vgi_image_t *im, int x, int y, vgi_color_t f, unsigned mask)
{
    vgi_color_t d;
    vgi_clamp(&f);
    vgi_convert(&f, im->d.f & (VGI_SRGB | VGI_LUM));
    if (im->d.f & VGI_LUM) d = f;
    else {
        vgi_image_read(im, x, y, &d);
        vgi_unpremultiply(&d);
        if (mask & VG_RED)   d.r = f.r;
        if (mask & VG_GREEN) d.g = f.g;
        if (mask & VG_BLUE)  d.b = f.b;
        if (mask & VG_ALPHA) d.a = f.a;
    }
    if (im->d.f & VGI_PRE) vgi_premultiply(&d);
    vgi_image_write(im, x, y, &d);
}

static vgi_color_t *load_all(const vgi_image_t *s, unsigned pf)
{
    vgi_color_t *t = malloc(sizeof *t * (size_t)s->w * (size_t)s->h);
    if (!t) return NULL;
    for (int j = 0; j < s->h; j++)
        for (int i = 0; i < s->w; i++) {
            vgi_color_t *c = &t[(size_t)j * s->w + i];
            vgi_image_read(s, i, j, c);
            vgi_convert(c, pf);
        }
    return t;
}

static const vgi_color_t *tiled(const vgi_color_t *im, int x, int y, int w, int h, int tiling, const vgi_color_t *edge)
{
    if (x < 0 || x >= w || y < 0 || y >= h) {
        switch (tiling) {
        case VG_TILE_FILL: return edge;
        case VG_TILE_PAD:  x = imin(imax(x, 0), w - 1); y = imin(imax(y, 0), h - 1); break;
        case VG_TILE_REPEAT: x = posmod(x, w); y = posmod(y, h); break;
        default:
            x = posmod(x, w * 2); y = posmod(y, h * 2);
            if (x >= w) x = w * 2 - 1 - x;
            if (y >= h) y = h * 2 - 1 - y;
            break;
        }
    }
    return &im[(size_t)y * w + x];
}

static void acc(vgi_color_t *s, float k, const vgi_color_t *c)
{
    s->r += k * c->r; s->g += k * c->g; s->b += k * c->b; s->a += k * c->a;
}

static void scale_bias(vgi_color_t *s, float k, float b)
{
    s->r *= k; s->g *= k; s->b *= k; s->a *= k;
    s->r += b; s->g += b; s->b += b; s->a += b;
}

static vgi_color_t edge_color(const float e[4], unsigned pf)
{
    vgi_color_t c = { e[0], e[1], e[2], e[3], VGI_SRGB };
    vgi_clamp(&c);
    vgi_convert(&c, pf);
    return c;
}

void vgi_color_matrix(vgi_image_t *d, const vgi_image_t *s, const float m[20], int lin, int pre, unsigned mask)
{
    unsigned pf = proc_format(lin, pre);
    int w = imin(d->w, s->w), h = imin(d->h, s->h);
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            vgi_color_t c, o;
            vgi_image_read(s, i, j, &c);
            vgi_convert(&c, pf);
            o.r = m[0] * c.r + m[4] * c.g + m[8]  * c.b + m[12] * c.a + m[16];
            o.g = m[1] * c.r + m[5] * c.g + m[9]  * c.b + m[13] * c.a + m[17];
            o.b = m[2] * c.r + m[6] * c.g + m[10] * c.b + m[14] * c.a + m[18];
            o.a = m[3] * c.r + m[7] * c.g + m[11] * c.b + m[15] * c.a + m[19];
            o.f = pf;
            write_filtered(d, i, j, o, mask);
        }
}

int vgi_convolve(vgi_image_t *d, const vgi_image_t *s, int kw, int kh, int shx, int shy, const int16_t *k,
                 float scale, float bias, int tiling, const float e[4], int lin, int pre, unsigned mask)
{
    unsigned pf = proc_format(lin, pre);
    int w = imin(d->w, s->w), h = imin(d->h, s->h);
    vgi_color_t edge = edge_color(e, pf), *t = load_all(s, pf);
    if (!t) return 0;
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            vgi_color_t sum = { 0, 0, 0, 0, pf };
            for (int kj = 0; kj < kh; kj++)
                for (int ki = 0; ki < kw; ki++)
                    acc(&sum, (float)k[(kw - ki - 1) * kh + (kh - kj - 1)],
                        tiled(t, i + ki - shx, j + kj - shy, s->w, s->h, tiling, &edge));
            scale_bias(&sum, scale, bias);
            write_filtered(d, i, j, sum, mask);
        }
    free(t);
    return 1;
}

/* Two passes with float kernels.  `edge_x` is what lies outside after pass 1. */
static int two_pass(vgi_image_t *d, const vgi_image_t *s, const float *kx, int kw, int shx, float sx,
                    const float *ky, int kh, int shy, float scale, float bias, int tiling,
                    const vgi_color_t *edge, const vgi_color_t *edge_x, unsigned pf, unsigned mask)
{
    int w = imin(d->w, s->w), h = imin(d->h, s->h);
    vgi_color_t *t = load_all(s, pf), *t2 = malloc(sizeof *t2 * (size_t)w * (size_t)s->h);
    if (!t || !t2) { free(t); free(t2); return 0; }
    for (int j = 0; j < s->h; j++)
        for (int i = 0; i < w; i++) {
            vgi_color_t sum = { 0, 0, 0, 0, pf };
            for (int ki = 0; ki < kw; ki++)
                acc(&sum, kx[kw - ki - 1], tiled(t, i + ki - shx, j, s->w, s->h, tiling, edge));
            if (sx != 1.0f) scale_bias(&sum, sx, 0.f);
            t2[(size_t)j * w + i] = sum;
        }
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            vgi_color_t sum = { 0, 0, 0, 0, pf };
            for (int kj = 0; kj < kh; kj++)
                acc(&sum, ky[kh - kj - 1], tiled(t2, i, j + kj - shy, w, s->h, tiling, edge_x));
            scale_bias(&sum, scale, bias);
            write_filtered(d, i, j, sum, mask);
        }
    free(t); free(t2);
    return 1;
}

int vgi_separable(vgi_image_t *d, const vgi_image_t *s, int kw, int kh, int shx, int shy, const int16_t *kx,
                  const int16_t *ky, float scale, float bias, int tiling, const float e[4], int lin, int pre, unsigned mask)
{
    unsigned pf = proc_format(lin, pre);
    float *f = malloc(sizeof(float) * (size_t)(kw + kh));
    if (!f) return 0;
    vgi_color_t edge = edge_color(e, pf), ex = { 0, 0, 0, 0, pf };
    for (int i = 0; i < kw; i++) { f[i] = kx[i]; acc(&ex, f[i], &edge); }
    for (int i = 0; i < kh; i++) f[kw + i] = ky[i];
    int r = two_pass(d, s, f, kw, shx, 1.0f, f + kw, kh, shy, scale, bias, tiling, &edge, &ex, pf, mask);
    free(f);
    return r;
}

int vgi_gaussian(vgi_image_t *d, const vgi_image_t *s, float sx, float sy, int tiling, const float e[4],
                 int lin, int pre, unsigned mask)
{
    unsigned pf = proc_format(lin, pre);
    int nx = (int)(sx * 4.0f + 1.0f), ny = (int)(sy * 4.0f + 1.0f), kw = 2 * nx + 1, kh = 2 * ny + 1;
    float *f = malloc(sizeof(float) * (size_t)(kw + kh)), kxs = 0.f, kys = 0.f;
    if (!f) return 0;
    float ex = -1.0f / (2.0f * sx * sx), ey = -1.0f / (2.0f * sy * sy);
    for (int i = 0; i < kw; i++) { float x = (float)(i - nx); kxs += f[i] = (float)exp(x * x * ex); }
    for (int i = 0; i < kh; i++) { float y = (float)(i - ny); kys += f[kw + i] = (float)exp(y * y * ey); }
    vgi_color_t edge = edge_color(e, pf);
    int r = two_pass(d, s, f, kw, nx, 1.0f / kxs, f + kw, kh, ny, 1.0f / kys, 0.f, tiling, &edge, &edge, pf, mask);
    free(f);
    return r;
}

void vgi_lookup(vgi_image_t *d, const vgi_image_t *s, const uint8_t *const lut[4], int olin, int opre, int lin, int pre, unsigned mask)
{
    unsigned pf = proc_format(lin, pre), of = proc_format(olin, opre);
    int w = imin(d->w, s->w), h = imin(d->h, s->h);
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            vgi_color_t c, o;
            vgi_image_read(s, i, j, &c);
            vgi_convert(&c, pf);
            o.r = lut[0][float_to_code(c.r, 8)] / 255.0f;
            o.g = lut[1][float_to_code(c.g, 8)] / 255.0f;
            o.b = lut[2][float_to_code(c.b, 8)] / 255.0f;
            o.a = lut[3][float_to_code(c.a, 8)] / 255.0f;
            o.f = of;
            write_filtered(d, i, j, o, mask);
        }
}

void vgi_lookup_single(vgi_image_t *d, const vgi_image_t *s, const uint32_t *lut, int channel, int olin, int opre,
                       int lin, int pre, unsigned mask)
{
    unsigned pf = proc_format(lin, pre), of = proc_format(olin, opre);
    int w = imin(d->w, s->w), h = imin(d->h, s->h);
    if (s->d.lb) channel = VG_RED;
    else if (!s->d.rb) channel = VG_ALPHA;
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            vgi_color_t c, o;
            vgi_image_read(s, i, j, &c);
            vgi_convert(&c, pf);
            float v = channel == VG_RED ? c.r : channel == VG_GREEN ? c.g : channel == VG_BLUE ? c.b : c.a;
            uint32_t l = lut[float_to_code(v, 8)];
            o.r = (l >> 24) / 255.0f; o.g = (l >> 16 & 255) / 255.0f;
            o.b = (l >> 8 & 255) / 255.0f; o.a = (l & 255) / 255.0f;
            o.f = of;
            write_filtered(d, i, j, o, mask);
        }
}

/* =========================================================================
 * Surfaces
 * ========================================================================= */
int vgi_surface_init(vgi_surface_t *s, const vgi_desc_t *d, int w, int h, int ns)
{
    s->img = vgi_image_new(d, w * ns, h, 0);
    s->w = w; s->h = h; s->ns = ns;
    return s->img != NULL;
}

void vgi_surface_free(vgi_surface_t *s) { if (s->img) vgi_image_unref(s->img); s->img = NULL; }

/* Mark which of the pixels x..x+w-1 of row y are inside the scissor. */
static void scissor_row(vgi_scissor_t sc, int y, int x, int w, uint8_t *in)
{
    if (sc.n < 0) { memset(in, 1, (size_t)w); return; }
    memset(in, 0, (size_t)w);
    for (int i = 0; i < sc.n; i++) {
        const VGint *r = sc.r + 4 * i;
        if (r[2] <= 0 || r[3] <= 0 || y < r[1] || y >= addsat(r[1], r[3])) continue;
        int a = imax(r[0], x), b = imin(addsat(r[0], r[2]), x + w);
        if (a < b) memset(in + (a - x), 1, (size_t)(b - a));
    }
}

void vgi_surface_clear(vgi_surface_t *s, const float rgba[4], int x, int y, int w, int h, vgi_scissor_t sc)
{
    if (!clip(&x, &y, &w, &h, s->w, s->h)) return;
    uint32_t v = clear_code(&s->img->d, rgba);
    uint8_t *in = malloc((size_t)w);
    if (!in) return;
    for (int j = y; j < y + h; j++) {
        scissor_row(sc, j, x, w, in);
        for (int i = 0, e; i < w; i = e) {
            for (e = i + 1; e < w && in[e] == in[i]; e++) { }
            if (in[i]) raw_fill(s->img, (x + i) * s->ns, j, (e - i) * s->ns, v);
        }
    }
    free(in);
}

void vgi_surface_put(vgi_surface_t *s, const vgi_image_t *src, int sx, int sy, int dx, int dy, int w, int h, vgi_scissor_t sc)
{
    if (!clip_copy(&sx, &sy, &dx, &dy, &w, &h, src->w, src->h, s->w, s->h)) return;
    uint8_t *in = malloc((size_t)w);
    if (!in) return;
    pix_cache_t pc = { 0, 0, 0 };
    for (int j = 0; j < h; j++) {
        scissor_row(sc, dy + j, dx, w, in);
        for (int i = 0; i < w; i++) {
            if (!in[i]) continue;
            uint32_t v = convert_code(&pc, raw_read(src, sx + i, sy + j), &src->d, &s->img->d);
            for (int k = 0; k < s->ns; k++) raw_write(s->img, (dx + i) * s->ns + k, dy + j, v);
        }
    }
    free(in);
}

/* Average of the samples of one pixel, in linear premultiplied space. */
static void resolve(const vgi_surface_t *s, int x, int y, vgi_color_t *out)
{
    if (s->ns == 1) { vgi_image_read(s->img, x, y, out); return; }
    unsigned f = (s->img->d.f & VGI_LUM) | VGI_PRE;
    vgi_color_t sum = { 0, 0, 0, 0, f }, c = { 0, 0, 0, 0, f };
    uint32_t last = 0;
    for (int k = 0; k < s->ns; k++) {
        uint32_t v = raw_read(s->img, x * s->ns + k, y);
        if (!k || v != last) { vgi_unpack(&c, v, &s->img->d); vgi_convert(&c, f); last = v; }
        sum.r += c.r; sum.g += c.g; sum.b += c.b; sum.a += c.a;
    }
    float o = 1.0f / s->ns;
    sum.r *= o; sum.g *= o; sum.b *= o; sum.a *= o;
    *out = sum;
}

void vgi_surface_get(vgi_image_t *dst, const vgi_surface_t *s, int sx, int sy, int dx, int dy, int w, int h)
{
    if (!clip_copy(&sx, &sy, &dx, &dy, &w, &h, s->w, s->h, dst->w, dst->h)) return;
    pix_cache_t pc = { 0, 0, 0 };
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            if (s->ns == 1) {
                raw_write(dst, dx + i, dy + j, convert_code(&pc, raw_read(s->img, sx + i, sy + j), &s->img->d, &dst->d));
                continue;
            }
            vgi_color_t c;
            resolve(s, sx + i, sy + j, &c);
            vgi_convert(&c, dst->d.f);
            raw_write(dst, dx + i, dy + j, vgi_pack(&c, &dst->d));
        }
    dst->store->version++;
}

/* Copy between surfaces with the same sample count; may overlap. */
int vgi_surface_copy(vgi_surface_t *d, const vgi_surface_t *s, int sx, int sy, int dx, int dy, int w, int h, vgi_scissor_t sc)
{
    if (!clip_copy(&sx, &sy, &dx, &dy, &w, &h, s->w, s->h, d->w, d->h)) return 1;
    int ns = d->ns;
    uint32_t *t = malloc(4 * (size_t)w * (size_t)h * (size_t)ns);
    uint8_t *in = malloc((size_t)w);
    if (!t || !in) { free(t); free(in); return 0; }
    pix_cache_t pc = { 0, 0, 0 };
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w * ns; i++)
            t[(size_t)j * (w * ns) + i] = convert_code(&pc, raw_read(s->img, sx * ns + i, sy + j), &s->img->d, &d->img->d);
    for (int j = 0; j < h; j++) {
        scissor_row(sc, dy + j, dx, w, in);
        for (int i = 0; i < w; i++)
            if (in[i]) for (int k = 0; k < ns; k++)
                raw_write(d->img, (dx + i) * ns + k, dy + j, t[(size_t)j * (w * ns) + i * ns + k]);
    }
    free(t); free(in);
    return 1;
}

/* =========================================================================
 * Masks
 * ========================================================================= */
static float mask_value(const vgi_image_t *im, int x, int y)
{
    vgi_color_t c;
    vgi_image_read(im, x, y, &c);
    return !im->d.lb && im->d.ab ? c.a : c.r;
}

static uint32_t mask_code(const vgi_image_t *im, float v)
{
    vgi_color_t c = { v, v, v, v, im->d.f };
    return vgi_pack(&c, &im->d);
}

void vgi_mask(vgi_surface_t *m, const vgi_image_t *img, const vgi_surface_t *src, VGMaskOperation op, int x, int y, int w, int h)
{
    int ns = m->ns;
    if (op == VG_CLEAR_MASK || op == VG_FILL_MASK) {
        if (!clip(&x, &y, &w, &h, m->w, m->h)) return;
        uint32_t v = mask_code(m->img, op == VG_FILL_MASK ? 1.f : 0.f);
        for (int j = 0; j < h; j++) raw_fill(m->img, x * ns, y + j, w * ns, v);
        return;
    }
    int sx = 0, sy = 0, sw = img ? img->w : src->w, sh = img ? img->h : src->h;
    if (!clip_copy(&sx, &sy, &x, &y, &w, &h, sw, sh, m->w, m->h)) return;
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w * ns; i++) {
            /* an image supplies one value per pixel, a surface one per sample */
            float a = img ? mask_value(img, sx + i / ns, sy + j) : mask_value(src->img, sx * ns + i, sy + j);
            float p = op == VG_SET_MASK ? 0.f : mask_value(m->img, x * ns + i, y + j);
            if (ns > 1) { a = a > 0.5f ? 1.f : 0.f; p = p > 0.5f ? 1.f : 0.f; }
            switch (op) {
            case VG_UNION_MASK:     a = 1.0f - (1.0f - a) * (1.0f - p); break;
            case VG_INTERSECT_MASK: a = a * p; break;
            case VG_SUBTRACT_MASK:  a = p * (1.0f - a); break;
            default: break;
            }
            raw_write(m->img, x * ns + i, y + j, ns > 1 ? a > 0.5f : mask_code(m->img, a));
        }
}
