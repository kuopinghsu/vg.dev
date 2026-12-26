/*
 * vg_path.c - driver-side path objects.  See vg_path.h.
 */
#include "vg_path.h"
#include "vg_reg.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI_F       3.141592654f
#define SEGS       256              /* line segments per curve, as VG_CURVE_SEG */
#define MERGE_TOL  (1.0f / 1024.0f) /* pixels a merged stroke piece may be off, as VG_CURVE_TOL */
#define COS_5DEG   0.99619470f      /* body() cuts a piece that turns by more than 5 degrees */

float vgp_input(float f)
{
    if (f != f) return 0.f;
    return f > FLT_MAX ? FLT_MAX : f < -FLT_MAX ? -FLT_MAX : f;
}

int vgp_seg_coords(int seg)
{
    static const uint8_t n[13] = { 0, 2, 2, 1, 1, 4, 6, 2, 4, 5, 5, 5, 5 };
    int s = (seg & 0x1e) >> 1;
    return s < 13 ? n[s] : 0;
}

int vgp_type_size(VGPathDatatype t) { return t == VG_PATH_DATATYPE_S_8 ? 1 : t == VG_PATH_DATATYPE_S_16 ? 2 : 4; }

/* =========================================================================
 * 2-D vectors
 * ========================================================================= */
typedef struct { float x, y; } v2;

static inline v2 V(float x, float y) { v2 r = { x, y }; return r; }
static inline v2 add(v2 a, v2 b) { return V(a.x + b.x, a.y + b.y); }
static inline v2 sub(v2 a, v2 b) { return V(a.x - b.x, a.y - b.y); }
static inline v2 mul(v2 a, float f) { return V(a.x * f, a.y * f); }
static inline v2 neg(v2 a) { return V(-a.x, -a.y); }
static inline float dot(v2 a, v2 b) { return a.x * b.x + a.y * b.y; }
static inline int eq(v2 a, v2 b) { return a.x == b.x && a.y == b.y; }
static inline int zero(v2 a) { return a.x == 0.f && a.y == 0.f; }
static inline float len(v2 a) { return (float)sqrt((double)a.x * a.x + (double)a.y * a.y); }
static inline v2 perp(v2 a, int cw) { return cw ? V(a.y, -a.x) : V(-a.y, a.x); }
static inline v2 norm(v2 a)
{
    double l = (double)a.x * a.x + (double)a.y * a.y;
    if (l != 0.0) l = 1.0 / sqrt(l);
    return V((float)(a.x * l), (float)(a.y * l));
}
static inline float fmax2(float a, float b) { return a > b ? a : b; }
static inline float fmin2(float a, float b) { return a < b ? a : b; }
static inline float clampf(float v, float lo, float hi) { return v != v || v < lo ? lo : v > hi ? hi : v; }

/* m: column-major 3x3 */
static inline v2 xf(const float *m, v2 p) { return V(p.x * m[0] + p.y * m[3] + m[6], p.x * m[1] + p.y * m[4] + m[7]); }
static inline v2 xft(const float *m, v2 p) { return V(p.x * m[0] + p.y * m[3], p.x * m[1] + p.y * m[4]); }

/* Unit vector half way between u0 and u1, going in the given direction. */
static v2 half_dir(v2 u0, v2 u1, int cw)
{
    v2 u = mul(add(u0, u1), 0.5f), n0 = perp(u0, 0);
    if (dot(u, u) > 0.25f) { if (dot(n0, u1) < 0.f) u = neg(u); }
    else u = mul(add(n0, perp(u1, 1)), 0.5f);
    return norm(cw ? neg(u) : u);
}

/* Unit vector half way between u0 and u1 along the shorter way. */
static v2 half_short(v2 u0, v2 u1)
{
    v2 u = mul(add(u0, u1), 0.5f);
    if (dot(u, u) < 0.25f) {
        v2 n1 = perp(u1, 1);
        u = mul(add(perp(u0, 0), n1), 0.5f);
        if (dot(n1, u0) < 0.f) u = neg(u);
    }
    return norm(u);
}

/* Interpolate unit vectors by bisection.  dir: 0 ccw, 1 cw, 2 shorter way. */
static v2 circ_lerp(v2 u0, v2 u1, float t, int dir)
{
    float l0 = 0.f, l1 = 1.f;
    for (int i = 0; i < 18; i++) {
        v2 n = dir == 2 ? half_short(u0, u1) : half_dir(u0, u1, dir);
        float l = 0.5f * (l0 + l1);
        if (t < l) { u1 = n; l1 = l; } else { u0 = n; l0 = l; }
    }
    return u0;
}

/* =========================================================================
 * Storage
 * ========================================================================= */
vgp_path_t *vgp_new(VGPathDatatype type, float scale, float bias, VGbitfield caps)
{
    vgp_path_t *p = calloc(1, sizeof *p);
    if (!p) return NULL;
    p->refs = 1;
    p->type = type; p->scale = scale; p->bias = bias; p->caps = caps;
    return p;
}

void vgp_unref(vgp_path_t *p)
{
    if (!p || --p->refs) return;
    free(p->seg); free(p->data); free(p);
}

static int reserve(vgp_path_t *p, int nseg, int ncoord)
{
    if (p->nseg + nseg > p->seg_cap) {
        int c = (p->nseg + nseg) * 3 / 2 + 16;
        uint8_t *q = realloc(p->seg, (size_t)c);
        if (!q) return 0;
        p->seg = q; p->seg_cap = c;
    }
    if (p->ncoord + ncoord > p->data_cap) {
        int c = (p->ncoord + ncoord) * 3 / 2 + 16;
        uint8_t *q = realloc(p->data, (size_t)c * (size_t)vgp_type_size(p->type));
        if (!q) return 0;
        p->data = q; p->data_cap = c;
    }
    return 1;
}

static float get(const vgp_path_t *p, int i)
{
    switch (p->type) {
    case VG_PATH_DATATYPE_S_8:  return (float)((const int8_t *)p->data)[i] * p->scale + p->bias;
    case VG_PATH_DATATYPE_S_16: return (float)((const int16_t *)(const void *)p->data)[i] * p->scale + p->bias;
    case VG_PATH_DATATYPE_S_32: return (float)((const int32_t *)(const void *)p->data)[i] * p->scale + p->bias;
    default:                    return ((const float *)(const void *)p->data)[i] * p->scale + p->bias;
    }
}

static v2 get2(const vgp_path_t *p, int i) { return V(get(p, i), get(p, i + 1)); }

/* Nearest integer, saturating.  Narrower types then keep the low bits. */
int32_t vgp_round(float f)
{
    double d = floor(f + 0.5f);
    return d != d ? 0 : d > INT32_MAX ? INT32_MAX : d < INT32_MIN ? INT32_MIN : (int32_t)d;
}

/* Store one coordinate at the end; room has been reserved. */
static void push(vgp_path_t *p, float c)
{
    int i = p->ncoord++;
    c -= p->bias;
    c /= p->scale;
    switch (p->type) {
    case VG_PATH_DATATYPE_S_8:  ((int8_t *)p->data)[i] = (int8_t)vgp_round(c); break;
    case VG_PATH_DATATYPE_S_16: ((int16_t *)(void *)p->data)[i] = (int16_t)vgp_round(c); break;
    case VG_PATH_DATATYPE_S_32: ((int32_t *)(void *)p->data)[i] = vgp_round(c); break;
    default:                    ((float *)(void *)p->data)[i] = c; break;
    }
}

static void push2(vgp_path_t *p, v2 c) { push(p, c.x); push(p, c.y); }

static int count(const uint8_t *seg, int n)
{
    int c = 0;
    for (int i = 0; i < n; i++) c += vgp_seg_coords(seg[i]);
    return c;
}

static void copy_coords(vgp_path_t *p, int at, int n, const void *src)
{
    if (!n) return;
    if (p->type == VG_PATH_DATATYPE_F) {
        for (int i = 0; i < n; i++) ((float *)(void *)p->data)[at + i] = vgp_input(((const float *)src)[i]);
    } else {
        size_t b = (size_t)vgp_type_size(p->type);
        memmove(p->data + (size_t)at * b, src, (size_t)n * b);
    }
}

int vgp_append_data(vgp_path_t *p, int n, const uint8_t *seg, const void *data)
{
    int nc = count(seg, n);
    if (!reserve(p, n, nc)) return 0;
    memcpy(p->seg + p->nseg, seg, (size_t)n);
    copy_coords(p, p->ncoord, nc, data);
    p->nseg += n; p->ncoord += nc;
    return 1;
}

int vgp_append(vgp_path_t *dst, const vgp_path_t *src)
{
    int ns = src->nseg, nc = src->ncoord;       /* dst may be src */
    if (!reserve(dst, ns, nc)) return 0;
    memcpy(dst->seg + dst->nseg, src->seg, (size_t)ns);
    for (int i = 0; i < nc; i++) push(dst, get(src, i));
    dst->nseg += ns;
    return 1;
}

void vgp_modify(vgp_path_t *p, int start, int n, const void *data)
{
    copy_coords(p, count(p->seg, start), count(p->seg + start, n), data);
}

/* =========================================================================
 * Transform and interpolate
 * ========================================================================= */

/* Image of an ellipse under m: new radii and rotation. */
static void transform_ellipse(const float *m, float *rh, float *rv, float *rot)
{
    float r = *rot * PI_F / 180.0f, c = (float)cos(r), s = (float)sin(r);
    v2 a = xft(m, V(c * *rh, s * *rh)), b = xft(m, V(-s * *rv, c * *rv));
    v2 p = a, q = V(b.y, -b.x);
    int swapped = dot(p, p) < dot(q, q);
    if (swapped) { v2 t = p; p = q; q = t; }
    v2 h = mul(add(p, q), 0.5f), hp = mul(sub(p, q), 0.5f);
    float hl = len(h), hpl = len(hp);
    *rh = hl + hpl; *rv = hl - hpl;
    h = add(mul(h, hpl), mul(hp, hl));
    if (dot(h, h) == 0.f) r = 0.f;
    else {
        h = norm(h);
        r = (float)acos(h.x);
        if (h.y < 0.f) r = 2.0f * PI_F - r;
    }
    if (swapped) r += PI_F * 0.5f;
    *rot = r * 180.0f / PI_F;
}

int vgp_transform(vgp_path_t *dst, const vgp_path_t *src, const float m[9])
{
    int ns = src->nseg, i = 0;                  /* dst may be src */
    if (!ns) return 1;
    if (!reserve(dst, ns, src->ncoord * 2)) return 0;
    int mirror = m[0] * (m[4] * m[8] - m[5] * m[7]) + m[3] * (m[2] * m[7] - m[1] * m[8]) + m[6] * (m[1] * m[5] - m[2] * m[4]) < 0;
    v2 s = V(0, 0), o = V(0, 0), c;
    for (int k = 0; k < ns; k++) {
        int seg = src->seg[k] & 0x1e, rel = src->seg[k] & 1, n = vgp_seg_coords(seg);
        v2 (*T)(const float *, v2) = rel ? xft : xf;
        switch (seg) {
        case VG_CLOSE_PATH: o = s; break;
        case VG_HLINE_TO:
        case VG_VLINE_TO: {
            float v = get(src, i);
            c = seg == VG_HLINE_TO ? V(v, rel ? 0.f : o.y) : V(rel ? 0.f : o.x, v);
            push2(dst, T(m, c));
            o = rel ? add(c, o) : c;
            seg = VG_LINE_TO;
            break;
        }
        case VG_SCCWARC_TO: case VG_SCWARC_TO: case VG_LCCWARC_TO: case VG_LCWARC_TO: {
            float rh = get(src, i), rv = get(src, i + 1), rot = get(src, i + 2);
            c = get2(src, i + 3);
            transform_ellipse(m, &rh, &rv, &rot);
            push(dst, rh); push(dst, rv); push(dst, rot);
            push2(dst, T(m, c));
            o = rel ? add(c, o) : c;
            if (mirror) seg = seg == VG_SCCWARC_TO ? VG_SCWARC_TO : seg == VG_SCWARC_TO ? VG_SCCWARC_TO :
                              seg == VG_LCCWARC_TO ? VG_LCWARC_TO : VG_LCCWARC_TO;
            break;
        }
        default:                                /* point lists; the last point is the end point */
            for (int j = 0; j < n; j += 2) { c = get2(src, i + j); push2(dst, T(m, c)); }
            o = rel ? add(c, o) : c;
            if (seg == VG_MOVE_TO) s = o;
            break;
        }
        dst->seg[dst->nseg++] = (uint8_t)(seg | rel);
        i += n;
    }
    return 1;
}

/* Rewrite a path with absolute MOVE, LINE, CUBIC, arc and CLOSE segments. */
static int normalize(vgp_path_t *d, const vgp_path_t *src)
{
    if (!reserve(d, src->nseg, src->nseg * 6)) return 0;
    v2 s = V(0, 0), o = V(0, 0), p = V(0, 0);
    int i = 0;
    for (int k = 0; k < src->nseg; k++) {
        int seg = src->seg[k] & 0x1e, rel = src->seg[k] & 1;
        v2 base = rel ? o : V(0, 0), c0, c1, c2;
        switch (seg) {
        case VG_CLOSE_PATH: p = o = s; break;
        case VG_MOVE_TO:
        case VG_LINE_TO:
            c0 = get2(src, i);
            if (rel) c0 = add(c0, o);
            push2(d, c0);
            p = o = c0;
            if (seg == VG_MOVE_TO) s = c0;
            break;
        case VG_HLINE_TO:
        case VG_VLINE_TO:
            c0 = o;
            if (seg == VG_HLINE_TO) c0.x = rel ? get(src, i) + o.x : get(src, i);
            else c0.y = rel ? get(src, i) + o.y : get(src, i);
            push2(d, c0);
            p = o = c0;
            seg = VG_LINE_TO;
            break;
        case VG_QUAD_TO:
        case VG_SQUAD_TO:
            if (seg == VG_QUAD_TO) { c0 = add(get2(src, i), base); c1 = add(get2(src, i + 2), base); }
            else { c0 = sub(mul(o, 2.0f), p); c1 = add(get2(src, i), base); }
            push2(d, mul(add(o, mul(c0, 2.0f)), 1.0f / 3.0f));
            push2(d, mul(add(c1, mul(c0, 2.0f)), 1.0f / 3.0f));
            push2(d, c1);
            p = c0; o = c1;
            seg = VG_CUBIC_TO;
            break;
        case VG_CUBIC_TO:
        case VG_SCUBIC_TO:
            if (seg == VG_CUBIC_TO) { c0 = add(get2(src, i), base); c1 = add(get2(src, i + 2), base); c2 = add(get2(src, i + 4), base); }
            else { c0 = sub(mul(o, 2.0f), p); c1 = add(get2(src, i), base); c2 = add(get2(src, i + 2), base); }
            push2(d, c0); push2(d, c1); push2(d, c2);
            p = c1; o = c2;
            seg = VG_CUBIC_TO;
            break;
        default:
            for (int j = 0; j < 3; j++) push(d, get(src, i + j));
            c0 = add(get2(src, i + 3), base);
            push2(d, c0);
            p = o = c0;
            break;
        }
        d->seg[d->nseg++] = (uint8_t)seg;
        i += vgp_seg_coords(src->seg[k]);
    }
    return 1;
}

static int is_arc(int seg) { return seg >= VG_SCCWARC_TO && seg <= VG_LCWARC_TO; }

int vgp_interpolate(vgp_path_t *dst, const vgp_path_t *a, const vgp_path_t *b, float t)
{
    if (!a->nseg || a->nseg != b->nseg) return -1;
    vgp_path_t *s = vgp_new(VG_PATH_DATATYPE_F, 1.f, 0.f, 0), *e = vgp_new(VG_PATH_DATATYPE_F, 1.f, 0.f, 0);
    int r = s && e && normalize(s, a) && normalize(e, b);
    if (r) {
        for (int i = 0; i < s->nseg; i++)
            if (s->seg[i] != e->seg[i] && !(is_arc(s->seg[i]) && is_arc(e->seg[i]))) r = -1;
        if (s->ncoord != e->ncoord) r = -1;
    }
    if (r == 1 && (r = reserve(dst, s->nseg, s->ncoord)) != 0) {
        for (int i = 0; i < s->nseg; i++) dst->seg[dst->nseg++] = t < 0.5f ? s->seg[i] : e->seg[i];
        for (int i = 0; i < s->ncoord; i++) push(dst, get(s, i) * (1.0f - t) + get(e, i) * t);
    }
    vgp_unref(s); vgp_unref(e);
    return r;
}

/* =========================================================================
 * Tessellation
 * ========================================================================= */
enum { F_START_SEG = 1, F_END_SEG = 2, F_START_SUB = 4, F_END_SUB = 8, F_CLOSE = 16, F_IMPLICIT = 32 };

typedef struct { v2 p, t; float len; unsigned f; } vtx_t;

typedef struct {
    vtx_t *v; int n, cap, oom;
    int    in_seg;                  /* vertices of the current segment so far */
    int  (*range)[2];               /* first and last vertex of every segment */
    v2     min, max;
} tess_t;

static void tess_free(tess_t *t) { free(t->v); free(t->range); }

static void vertex(tess_t *t, v2 p, v2 tan, float l, unsigned f)
{
    if (t->n == t->cap) {
        int c = t->cap ? t->cap * 2 : 1024;
        vtx_t *q = realloc(t->v, sizeof *q * (size_t)c);
        if (!q) { t->oom = 1; return; }
        t->v = q; t->cap = c;
    }
    t->v[t->n++] = (vtx_t){ p, tan, l, f };
    t->in_seg++;
    t->min.x = fmin2(t->min.x, p.x); t->min.y = fmin2(t->min.y, p.y);
    t->max.x = fmax2(t->max.x, p.x); t->max.y = fmax2(t->max.y, p.y);
}

static void edge(tess_t *t, v2 p0, v2 p1, v2 t0, v2 t1, unsigned f0, unsigned f1)
{
    float l = 0.f;
    if (!t->in_seg) {
        if (t->n) l = t->v[t->n - 1].len;
        vertex(t, p0, t0, l, f0);
    }
    if (t->oom) return;
    if (!(f1 & F_IMPLICIT)) l = fmin2(t->v[t->n - 1].len + len(sub(p1, p0)), FLT_MAX);
    vertex(t, p1, t1, l, f1);
}

static void end_path(tess_t *t, v2 p0, v2 p1, int geom, unsigned f)
{
    t->in_seg = 0;
    if (!geom) {                                /* a point: caps in both directions */
        v2 d = V(1.f, 0.f);
        edge(t, p0, p1, d, d, F_START_SEG | F_START_SUB, F_END_SEG | F_END_SUB);
        t->in_seg = 0;
        edge(t, p0, p1, neg(d), neg(d), F_IMPLICIT | F_START_SEG, F_IMPLICIT | F_END_SEG);
        return;
    }
    if (t->oom) return;
    t->v[t->n - 1].f |= F_END_SUB;
    v2 d = norm(sub(p1, p0));
    if (zero(d)) d = t->v[t->n - 1].t;
    edge(t, p0, p1, d, d, f | F_START_SEG, f | F_END_SEG);
}

static int seg_line(tess_t *t, v2 p0, v2 p1, unsigned f)
{
    if (eq(p0, p1)) return 0;
    v2 d = norm(sub(p1, p0));
    t->in_seg = 0;
    edge(t, p0, p1, d, d, f, F_END_SEG);
    return 1;
}

static int seg_quad(tess_t *t, v2 p0, v2 p1, v2 p2, unsigned f)
{
    if (eq(p0, p1) && eq(p0, p2)) return 0;
    v2 in = norm(eq(p0, p1) ? sub(p2, p0) : sub(p1, p0)), out = norm(eq(p1, p2) ? sub(p2, p0) : sub(p2, p1));
    v2 pp = p0, tp = in;
    t->in_seg = 0;
    for (int i = 1; i < SEGS; i++) {
        float a = (float)i / (float)SEGS, u = 1.0f - a;
        v2 pn = add(add(mul(p0, u * u), mul(p1, 2.0f * a * u)), mul(p2, a * a));
        v2 tn = norm(add(add(mul(p0, -1.0f + a), mul(p1, 1.0f - 2.0f * a)), mul(p2, a)));
        if (zero(tn)) tn = tp;
        edge(t, pp, pn, tp, tn, f, 0);
        pp = pn; tp = tn; f = 0;
    }
    edge(t, pp, p2, tp, out, f, F_END_SEG);
    return 1;
}

static int seg_cubic(tess_t *t, v2 p0, v2 p1, v2 p2, v2 p3, unsigned f)
{
    if (eq(p0, p1) && eq(p0, p2) && eq(p0, p3)) return 0;
    v2 in = norm(sub(p1, p0)), out = norm(sub(p3, p2));
    if (eq(p0, p1)) in = norm(eq(p1, p2) ? sub(p3, p0) : sub(p2, p0));
    if (eq(p2, p3)) out = norm(eq(p1, p2) ? sub(p3, p0) : sub(p3, p1));
    v2 pp = p0, tp = in;
    t->in_seg = 0;
    for (int i = 1; i < SEGS; i++) {
        float a = (float)i / (float)SEGS;
        v2 pn = add(add(add(mul(p0, 1.0f - 3.0f * a + 3.0f * a * a - a * a * a), mul(p1, 3.0f * a - 6.0f * a * a + 3.0f * a * a * a)),
                        mul(p2, 3.0f * a * a - 3.0f * a * a * a)), mul(p3, a * a * a));
        v2 tn = add(add(add(mul(p0, -3.0f + 6.0f * a - 3.0f * a * a), mul(p1, 3.0f - 12.0f * a + 9.0f * a * a)),
                        mul(p2, 6.0f * a - 9.0f * a * a)), mul(p3, 3.0f * a * a));
        tn = norm(tn);
        if (zero(tn)) tn = tp;
        edge(t, pp, pn, tp, tn, f, 0);
        pp = pn; tp = tn; f = 0;
    }
    edge(t, pp, p3, tp, out, f, F_END_SEG);
    return 1;
}

static void ellipse(float m[9], float rh, float rv, float rot)
{
    float c = (float)cos(rot), s = (float)sin(rot);
    m[0] = c * rh; m[1] = s * rh; m[2] = 0; m[3] = -s * rv; m[4] = c * rv; m[5] = 0; m[6] = 0; m[7] = 0; m[8] = 1;
}

static v2 to_unit(const float m[9], v2 p)       /* inverse of a 2x2 matrix */
{
    float d = 1.0f / (m[0] * m[4] - m[3] * m[1]);
    return V(p.x * (d * m[4]) + p.y * (d * -m[3]), p.x * (d * -m[1]) + p.y * (d * m[0]));
}

/* Centre parametrisation of an arc from (0,0) to p1.  Returns 0 for a line. */
static int arc_setup(float rh, float rv, float rot, v2 p1, int seg, v2 *u0, v2 *u1, float m[9])
{
    rh = fabsf(rh); rv = fabsf(rv);
    if (rh == 0.f || rv == 0.f || zero(p1)) return 0;
    rot = rot * PI_F / 180.0f;
    ellipse(m, rh, rv, rot);
    if (m[0] * m[4] - m[3] * m[1] == 0.f) return 0;
    *u0 = V(0, 0); *u1 = to_unit(m, p1);
    v2 d = sub(*u0, *u1);
    float l2 = dot(d, d);
    if (!(l2 > 0.f)) return 0;
    float disc = 1.0f / l2 - 0.25f;
    if (disc < 0.f) {                           /* radii too small: scale up */
        float l = (float)sqrt(l2);
        ellipse(m, rh * (0.5f * l), rv * (0.5f * l), rot);
        *u1 = to_unit(m, p1);
        d = sub(*u0, *u1);
        l2 = dot(d, d);
        if (!(l2 > 0.f)) return 0;
        disc = fmax2(0.f, 1.0f / l2 - 0.25f);
    }
    if (eq(*u0, *u1)) return 0;
    v2 mid = mul(add(*u0, *u1), 0.5f), sp = perp(mul(d, (float)sqrt(disc)), 1);
    v2 c = seg == VG_SCWARC_TO || seg == VG_LCCWARC_TO ? sub(mid, sp) : add(mid, sp);
    *u0 = sub(*u0, c); *u1 = sub(*u1, c);
    if (eq(*u0, *u1) || zero(*u0) || zero(*u1)) return 0;
    c = xf(m, c);
    m[6] = c.x; m[7] = c.y;
    return 1;
}

/* The same arc as a command for the core: centre, two axes, start angle, sweep, end point. */
static int arc_words(uint32_t w[11], float rh, float rv, float rot, v2 end, v2 rel, int seg)
{
    const double turn = 6.283185307179586;
    v2 u0, u1;
    float m[9];
    w[0] = VG_PATH_CMD_LINE_TO;
    if (!arc_setup(rh, rv, rot, rel, seg, &u0, &u1, m)) { memcpy(w + 1, &end, 8); return 3; }
    double a = atan2(u0.y, u0.x), d = atan2(u1.y, u1.x) - a;
    if (seg == VG_SCCWARC_TO || seg == VG_LCCWARC_TO) { if (d <= 0) d += turn; }
    else if (d >= 0) d -= turn;
    float f[6] = { m[6], m[7], m[0], m[1], m[3], m[4] };
    int32_t t[2] = { (int32_t)floor(a / turn * 1073741824.0 + 0.5), (int32_t)floor(d / turn * 1073741824.0 + 0.5) };
    w[0] = VG_PATH_CMD_ARC_PARAM;
    memcpy(w + 1, f, 24);
    memcpy(w + 7, t, 8);
    memcpy(w + 9, &end, 8);
    return 11;
}

static int seg_arc(tess_t *t, v2 p0, float rh, float rv, float rot, v2 p1, v2 p1r, int seg, unsigned f)
{
    v2 u0, u1;
    float m[9];
    int cw = seg == VG_SCWARC_TO || seg == VG_LCWARC_TO;
    if (eq(p0, p1)) return 0;
    t->in_seg = 0;
    if (!arc_setup(rh, rv, rot, p1r, seg, &u0, &u1, m)) {
        v2 d = norm(p1r);
        edge(t, p0, p1, d, d, f, F_END_SEG);
        return 1;
    }
    v2 pp = p0, tp = norm(xft(m, perp(u0, cw))), out = norm(xft(m, perp(u1, cw)));
    for (int i = 1; i < SEGS; i++) {
        v2 u = circ_lerp(u0, u1, (float)i / (float)SEGS, cw), pn = add(xf(m, u), p0), tn = norm(xft(m, perp(u, cw)));
        if (zero(tn)) tn = tp;
        edge(t, pp, pn, tp, tn, f, 0);
        pp = pn; tp = tn; f = 0;
    }
    edge(t, pp, p1, tp, out, f, F_END_SEG);
    return 1;
}

static int tessellate(tess_t *t, const vgp_path_t *q)
{
    memset(t, 0, sizeof *t);
    t->min = V(FLT_MAX, FLT_MAX); t->max = V(-FLT_MAX, -FLT_MAX);
    t->range = malloc(sizeof *t->range * (size_t)(q->nseg + 1));
    if (!t->range) return 0;
    v2 s = V(0, 0), o = V(0, 0), p = V(0, 0), c0, c1, c2;
    int geom = 0, prev = VG_MOVE_TO, i = 0;
    for (int k = 0; k < q->nseg && !t->oom; k++) {
        int seg = q->seg[k] & 0x1e, rel = q->seg[k] & 1, first = t->n;
        unsigned f = F_START_SEG | (geom ? 0 : F_START_SUB);
        switch (seg) {
        case VG_CLOSE_PATH:
            end_path(t, o, s, geom, F_CLOSE);
            p = o = s; geom = 0;
            break;
        case VG_MOVE_TO:
            c0 = get2(q, i);
            if (rel) c0 = add(c0, o);
            if (prev != VG_MOVE_TO && prev != VG_CLOSE_PATH) end_path(t, o, s, geom, F_IMPLICIT);
            s = p = o = c0; geom = 0;
            break;
        case VG_LINE_TO: case VG_HLINE_TO: case VG_VLINE_TO:
            if (seg == VG_LINE_TO) { c0 = get2(q, i); if (rel) c0 = add(c0, o); }
            else if (seg == VG_HLINE_TO) { c0 = V(get(q, i), o.y); if (rel) c0.x += o.x; }
            else { c0 = V(o.x, get(q, i)); if (rel) c0.y += o.y; }
            geom |= seg_line(t, o, c0, f);
            p = o = c0;
            break;
        case VG_QUAD_TO: case VG_SQUAD_TO:
            if (seg == VG_QUAD_TO) { c0 = get2(q, i); c1 = get2(q, i + 2); if (rel) { c0 = add(c0, o); c1 = add(c1, o); } }
            else { c0 = sub(mul(o, 2.0f), p); c1 = get2(q, i); if (rel) c1 = add(c1, o); }
            geom |= seg_quad(t, o, c0, c1, f);
            p = c0; o = c1;
            break;
        case VG_CUBIC_TO: case VG_SCUBIC_TO: {
            int j = seg == VG_CUBIC_TO ? 2 : 0;
            c1 = get2(q, i + j); c2 = get2(q, i + j + 2);
            if (j) { c0 = get2(q, i); if (rel) c0 = add(c0, o); } else c0 = sub(mul(o, 2.0f), p);
            if (rel) { c1 = add(c1, o); c2 = add(c2, o); }
            geom |= seg_cubic(t, o, c0, c1, c2, f);
            p = c1; o = c2;
            break;
        }
        default:
            c0 = c1 = get2(q, i + 3);
            if (rel) c0 = add(c0, o); else c1 = sub(c1, o);
            geom |= seg_arc(t, o, get(q, i), get(q, i + 1), get(q, i + 2), c0, c1, seg, f);
            p = o = c0;
            break;
        }
        t->range[k][0] = t->n > first ? first : t->n - 1;
        t->range[k][1] = t->n - 1;
        prev = seg;
        i += vgp_seg_coords(seg);
    }
    if (prev != VG_MOVE_TO && prev != VG_CLOSE_PATH && !t->oom) end_path(t, o, s, geom, F_IMPLICIT);
    if (t->oom) { tess_free(t); return 0; }
    return 1;
}

/* =========================================================================
 * Measuring
 * ========================================================================= */
int vgp_length(const vgp_path_t *p, int start, int n, float *out)
{
    tess_t t;
    if (!tessellate(&t, p)) return 0;
    int a = t.range[start][0], b = t.range[start + n - 1][1];
    *out = t.n ? (b >= 0 ? t.v[b].len : 0.f) - (a >= 0 ? t.v[a].len : 0.f) : 0.f;
    tess_free(&t);
    return 1;
}

int vgp_point(const vgp_path_t *q, int start, int n, float dist, float pt[2], float tan[2])
{
    tess_t t;
    v2 p = V(0, 0), d = V(1, 0);
    if (!tessellate(&t, q)) return 0;
    while (n && (q->seg[start] & 0x1e) == VG_MOVE_TO) { start++; n--; }
    while (n && (q->seg[start + n - 1] & 0x1e) == VG_MOVE_TO) n--;
    if (t.n && n) {
        int a = t.range[start][0], b = t.range[start + n - 1][1];
        if (a < 0) a = 0;
        if (a >= b) p = t.v[a].p;
        else {
            dist += t.v[a].len;
            if (dist <= t.v[a].len) { p = t.v[a].p; d = t.v[a].t; }
            else if (dist >= t.v[b].len) { p = t.v[b].p; d = t.v[b].t; }
            else for (int i = a; i < b; i++) {
                const vtx_t *v0 = &t.v[i], *v1 = v0 + 1;
                if (dist >= v0->len && dist < v1->len && !(v1->f & F_START_SEG)) {
                    float r = (dist - v0->len) / (v1->len - v0->len);
                    p = add(mul(v0->p, 1.0f - r), mul(v1->p, r));
                    d = add(mul(v0->t, 1.0f - r), mul(v1->t, r));
                    break;
                }
            }
        }
    }
    d = norm(d);
    pt[0] = p.x; pt[1] = p.y; tan[0] = d.x; tan[1] = d.y;
    tess_free(&t);
    return 1;
}

int vgp_bounds(const vgp_path_t *p, float min[2], float max[2])
{
    tess_t t;
    if (!tessellate(&t, p)) return 0;
    min[0] = min[1] = 0.f; max[0] = max[1] = -1.f;
    if (t.n) { min[0] = t.min.x; min[1] = t.min.y; max[0] = t.max.x; max[1] = t.max.y; }
    tess_free(&t);
    return 1;
}

/* =========================================================================
 * Core command stream
 * ========================================================================= */
static uint32_t *room(vgp_stream_t *s, size_t n)
{
    if (s->n + n > s->cap) {
        size_t c = (s->n + n) * 2 + 256;
        uint32_t *q = s->oom ? NULL : realloc(s->w, c * 4);
        if (!q) { s->oom = 1; return NULL; }
        s->w = q; s->cap = c;
    }
    uint32_t *r = s->w + s->n;
    s->n += n;
    return r;
}

static void cmd(vgp_stream_t *s, uint32_t op, const float *v, int n)
{
    uint32_t *w = room(s, (size_t)n + 1);
    if (!w) return;
    w[0] = op;
    if (n) memcpy(w + 1, v, 4 * (size_t)n);
}

static float peak(float m, v2 p) { return fmaxf(m, fmaxf(fabsf(p.x), fabsf(p.y))); }

/* The core reads coordinates as S31.32.  Paths outside [1, 2^28) are scaled by
 * a power of two, which is exact; the caller puts it back into the matrix. */
static int normalise(vgp_stream_t *st, float m)
{
    int e;
    if (!(m > 0.f) || (m >= 1.f && m < 268435456.f)) return 0;
    frexpf(m, &e);
    e -= 28;
    for (size_t i = 0; i < st->n;) {
        uint32_t op = st->w[i] & 0x1e;
        int n = op == VG_PATH_CMD_ARC_PARAM ? 10 : op == VG_PATH_CMD_FLUSH ? 0 : vgp_seg_coords((int)op);
        for (int k = 1; k <= n; k++) {
            float v;
            if (op == VG_PATH_CMD_ARC_PARAM && (k == 7 || k == 8)) continue;    /* angles */
            memcpy(&v, &st->w[i + (size_t)k], 4);
            v = ldexpf(v, -e);
            memcpy(&st->w[i + (size_t)k], &v, 4);
        }
        i += 1 + (size_t)n;
    }
    return e;
}

int vgp_fill_stream(const vgp_path_t *q, vgp_stream_t *st, int *exp)
{
    v2 s = V(0, 0), o = V(0, 0), p = V(0, 0), c;    /* sub-path start, current point, last control point */
    int i = 0;
    float m = 0.f;
    for (int k = 0; k < q->nseg; k++) {
        int seg = q->seg[k] & 0x1e, rel = q->seg[k] & 1, n = vgp_seg_coords(seg);
        float v[6];
        for (int j = 0; j < n; j++) v[j] = get(q, i + j);
        i += n;
        if (is_arc(seg)) {
            c = V(v[3], v[4]);
            v2 e = rel ? add(c, o) : c, r = rel ? c : sub(c, o);
            uint32_t w[11];
            int len = arc_words(w, v[0], v[1], v[2], e, r, seg);
            uint32_t *d = room(st, (size_t)len);
            if (d) memcpy(d, w, 4 * (size_t)len);
            for (int j = 1; j < 7 && len == 11; j++) {
                float t;
                memcpy(&t, &w[j], 4);
                m = fmaxf(m, fabsf(t));
            }
            o = p = e;
            m = peak(m, o);
            continue;
        }
        cmd(st, (uint32_t)(seg | rel), v, n);
        /* follow the path: arcs need the current point, scaling the largest one */
        c = o;
        if (seg == VG_CLOSE_PATH) o = s;
        else if (seg == VG_HLINE_TO) o.x = rel ? o.x + v[0] : v[0];
        else if (seg == VG_VLINE_TO) o.y = rel ? o.y + v[0] : v[0];
        else { o = V(v[n - 2], v[n - 1]); if (rel) o = add(o, c); }
        if (seg == VG_MOVE_TO) s = o;
        if (seg == VG_SQUAD_TO) p = V(2.f * c.x - p.x, 2.f * c.y - p.y);
        else if (n >= 4) { p = V(v[n - 4], v[n - 3]); if (rel) p = add(p, c); }
        else p = o;
        m = peak(peak(m, o), p);
        if (seg == VG_CUBIC_TO) m = peak(m, rel ? add(V(v[0], v[1]), c) : V(v[0], v[1]));
    }
    *exp = st->oom ? 0 : normalise(st, m);
    return !st->oom;
}

/* =========================================================================
 * Stroking
 * ========================================================================= */
typedef struct { v2 p, t, ccw, cw; float len; unsigned f; int in; } sv_t;

typedef struct { vgp_stream_t *s; const float *m; float w; int first; } pen_t;

static void poly_begin(pen_t *k) { k->first = 1; }
static void poly_pt(pen_t *k, v2 p)             /* p in surface space */
{
    float v[2] = { p.x, p.y };
    cmd(k->s, k->first ? VG_PATH_CMD_MOVE_TO : VG_PATH_CMD_LINE_TO, v, 2);
    k->first = 0;
}
static void poly_end(pen_t *k) { cmd(k->s, VG_PATH_CMD_CLOSE_PATH, NULL, 0); cmd(k->s, VG_PATH_CMD_FLUSH, NULL, 0); }

static v2 offset(v2 dir, int cw, float w) { return mul(mul(norm(perp(dir, cw)), w), 0.5f); }

static void set_sides(sv_t *v, float w)
{
    v->ccw = add(v->p, offset(v->t, 0, w));
    v->cw = add(v->p, offset(v->t, 1, w));
}

/* -------------------------------------------------------------------------
 * Fewer pieces for a stroked curve
 *
 * Every piece between two vertices is a shape of its own for the core, with a
 * fixed cost of some 60 clocks, and SEGS pieces are far more than most curves
 * need.  So vertices inside a curve are left out where one larger piece draws
 * the same as the small ones:
 * - both sides stay within MERGE_TOL pixels,
 * - the piece turns by at most 5 degrees,
 * - all the small pieces touch the same pixels.  The core, like the reference,
 *   evaluates a stroke piece only in the pixels of its bounding box although the
 *   samples of a pixel reach further.  A piece with a larger box gives the
 *   pixels next to the stroke more coverage than the reference.
 * The lengths of the remaining vertices are those of the fine subdivision, so
 * dashes keep their places.
 * ------------------------------------------------------------------------- */
typedef struct { v2 ccw, cw; } sides_t;         /* in surface space */

static int near_line(v2 p, v2 a, v2 b)          /* p is within MERGE_TOL of the line from a to b */
{
    v2 d = sub(b, a), e = sub(p, a);
    float l = dot(d, d);
    e = sub(e, mul(d, l > 0.f ? clampf(dot(e, d) / l, 0.f, 1.f) : 0.f));
    return dot(e, e) <= MERGE_TOL * MERGE_TOL;
}

static void pixel_box(const sides_t *o, float r[4])     /* pixels of the piece from o[0] to o[1] */
{
    r[0] = floorf(fmin2(fmin2(o[0].ccw.x, o[0].cw.x), fmin2(o[1].ccw.x, o[1].cw.x)));
    r[1] = floorf(fmin2(fmin2(o[0].ccw.y, o[0].cw.y), fmin2(o[1].ccw.y, o[1].cw.y)));
    r[2] = floorf(fmax2(fmax2(o[0].ccw.x, o[0].cw.x), fmax2(o[1].ccw.x, o[1].cw.x)));
    r[3] = floorf(fmax2(fmax2(o[0].ccw.y, o[0].cw.y), fmax2(o[1].ccw.y, o[1].cw.y)));
}

static int one_piece(const vtx_t *v, const sides_t *o, int n)   /* can one piece go from vertex 0 to n? */
{
    float r[4], q[4];
    pixel_box(o, r);
    for (int i = 1; i <= n; i++) {              /* written so that NaN means no */
        if (!(dot(v[0].t, v[i].t) >= COS_5DEG)) return 0;
        if (i == n) break;
        if (!near_line(o[i].ccw, o[0].ccw, o[n].ccw) || !near_line(o[i].cw, o[0].cw, o[n].cw)) return 0;
        pixel_box(o + i, q);
        if (!(q[0] == r[0] && q[1] == r[1] && q[2] == r[2] && q[3] == r[3])) return 0;
    }
    return 1;
}

static void merge_pieces(tess_t *t, const float *m, float w)
{
    sides_t *o = malloc(sizeof *o * (size_t)(t->n + 1));
    int n = 0;
    if (!o) return;                             /* the stroke is right without it */
    for (int i = 0; i < t->n; i++) {
        v2 d = offset(t->v[i].t, 0, w);
        o[i].ccw = xf(m, add(t->v[i].p, d)); o[i].cw = xf(m, sub(t->v[i].p, d));
    }
    for (int i = 0; i < t->n;) {
        const vtx_t *v = &t->v[i];
        int left = 1, s = 1;                    /* vertices up to the end of the curve; to the next one kept */
        while (i + left < t->n && v[left].f == 0) left++;
        if (i + left >= t->n) left = t->n - 1 - i;
        while (2 * s <= left && one_piece(v, o + i, 2 * s)) s *= 2;
        for (int k = s / 2; k; k /= 2) if (s + k <= left && one_piece(v, o + i, s + k)) s += k;
        t->v[n++] = *v;
        i += s;
    }
    t->n = n;
    free(o);
}

static float angle_deg(v2 a, v2 b) { return (float)acos(clampf(dot(a, b), -1.0f, 1.0f)) * 180.0f / PI_F; }

static void body(pen_t *k, const sv_t *v0, const sv_t *v1)
{
    v2 pc = xf(k->m, v0->ccw), pw = xf(k->m, v0->cw), p = xf(k->m, v0->p);
    int n = (int)ceil(angle_deg(v0->t, v1->t) / 5.0f);
    if (n < 1) n = 1;
    for (int j = 1; j <= n; j++) {
        v2 nc, nw, np;
        if (j < n) {
            float t = (float)j / (float)n;
            v2 pos = add(mul(v0->p, 1.0f - t), mul(v1->p, t)), nr = offset(circ_lerp(v0->t, v1->t, t, 2), 0, k->w);
            nc = xf(k->m, add(pos, nr)); nw = xf(k->m, sub(pos, nr)); np = xf(k->m, pos);
        } else { nc = xf(k->m, v1->ccw); nw = xf(k->m, v1->cw); np = xf(k->m, v1->p); }
        poly_begin(k);
        poly_pt(k, p); poly_pt(k, pc); poly_pt(k, nc); poly_pt(k, np); poly_pt(k, nw); poly_pt(k, pw);
        poly_end(k);
        pc = nc; pw = nw; p = np;
    }
}

static void cap(pen_t *k, const sv_t *v, VGCapStyle style)
{
    if (style == VG_CAP_BUTT) return;
    poly_begin(k);
    poly_pt(k, xf(k->m, v->p));
    poly_pt(k, xf(k->m, v->ccw));
    if (style == VG_CAP_ROUND) {
        const int n = 36;
        float step = 1.0f / n, t = step;
        v2 u0 = norm(sub(v->ccw, v->p)), u1 = norm(sub(v->cw, v->p));
        for (int j = 1; j < n; j++, t += step)
            poly_pt(k, xf(k->m, add(v->p, mul(mul(circ_lerp(u0, u1, t, 1), k->w), 0.5f))));
    } else {
        v2 e = mul(mul(norm(v->t), k->w), 0.5f);
        poly_pt(k, xf(k->m, add(v->ccw, e)));
        poly_pt(k, xf(k->m, add(v->cw, e)));
    }
    poly_pt(k, xf(k->m, v->cw));
    poly_end(k);
}

static void cap_start(pen_t *k, const sv_t *v, VGCapStyle style)
{
    sv_t r = *v;
    r.t = neg(r.t); r.ccw = v->cw; r.cw = v->ccw;
    cap(k, &r, style);
}

static void join(pen_t *k, const sv_t *v0, const sv_t *v1, VGJoinStyle style, float limit)
{
    int cw = !(dot(sub(v1->ccw, v0->ccw), v0->t) > 0.f);    /* the outer side */
    v2 s, e, st, et, m;
    poly_begin(k);
    if (!cw) { s = xf(k->m, v0->ccw); e = xf(k->m, v1->ccw); st = v0->t; et = v1->t; m = v0->ccw; poly_pt(k, xf(k->m, v0->p)); }
    else { s = xf(k->m, v1->cw); e = xf(k->m, v0->cw); st = v1->t; et = v0->t; m = v0->cw; poly_pt(k, xf(k->m, v0->p)); poly_pt(k, xf(k->m, v1->p)); }
    poly_pt(k, s);
    if (style == VG_JOIN_MITER) {
        float th = (float)acos(clampf(dot(v0->t, neg(v1->t)), -1.0f, 1.0f)), r = 1.0f / (float)sin(th * 0.5f);
        if (r < limit) {
            float l = fmin2((float)cos(th * 0.5f) * r * (k->w * 0.5f), FLT_MAX);
            poly_pt(k, xf(k->m, add(m, mul(v0->t, l))));
        }
    } else if (style == VG_JOIN_ROUND) {
        int n = (int)ceil(angle_deg(st, et) / 5.0f);
        float step = n ? 1.0f / n : 0.f, t = step;
        for (int j = 1; j < n; j++, t += step) {
            v2 pos = add(mul(v0->p, 1.0f - t), mul(v1->p, t));
            poly_pt(k, xf(k->m, add(pos, offset(circ_lerp(st, et, t, 1), cw, k->w))));
        }
    }
    poly_pt(k, e);
    if (!cw) poly_pt(k, xf(k->m, v1->p));
    poly_end(k);
}

int vgp_stroke_stream(const vgp_path_t *q, const float m[9], const vgp_stroke_t *k, vgp_stream_t *st)
{
    tess_t t;
    if (!tessellate(&t, q)) return 0;
    merge_pieces(&t, m, k->width);
    pen_t pen = { st, m, k->width, 1 };
    float limit = fmax2(k->miter, 1.0f), total = 0.f, next = 0.f;
    int nd = k->ndash & ~1, d = 0, on = 1, ok = 1;
    for (int i = 0; i < nd; i++) total += fmax2(k->dash[i], 0.f);
    int dashing = nd && total != 0.f;
    total = fmin2(total, FLT_MAX);
    sv_t v0, v1, vs;
    memset(&v0, 0, sizeof v0); vs = v0;
    for (int i = 0; i < t.n && ok && !st->oom; i++) {
        const vtx_t *v = &t.v[i];
        v1.p = v->p; v1.t = v->t; v1.len = v->len; v1.f = v->f;
        set_sides(&v1, k->width);
        v1.in = dashing ? on : 1;
        if (v->f & F_START_SEG) {
            if (v->f & F_START_SUB) {
                if (dashing && (k->phase_reset || i == 0)) {
                    float ph = (float)fmod(k->phase, total);
                    if (ph != ph) ph = 0.f;
                    if (ph < 0.f) ph += total;
                    d = 0; on = 1;
                    next = v1.len - ph;
                    for (;;) {
                        next += fmax2(k->dash[d], 0.f);
                        if (next >= v1.len) break;
                        on = d & 1;
                        d = (d + 1) % nd;
                    }
                    v1.in = on;
                }
                vs = v1;
            } else if (v->f & F_IMPLICIT) {
                if (v0.in) cap(&pen, &v0, k->cap);
                if (vs.in) cap_start(&pen, &vs, k->cap);
            } else if (v0.in) join(&pen, &v0, &v1, k->join, limit);
        } else if (!(v->f & F_IMPLICIT)) {
            if (dashing) {
                sv_t pd = v0;
                int stops = 0;
                if (next + 10000.0f * total < v1.len) { ok = 0; break; }    /* too many dashes */
                while (next < v1.len || (next <= v1.len && k->dash[(d + 1) % nd] == 0.f)) {
                    float el = v1.len - v0.len, r = el > 0.f ? (next - v0.len) / el : 0.f;
                    sv_t x;
                    memset(&x, 0, sizeof x);
                    x.p = add(mul(v0.p, 1.0f - r), mul(v1.p, r));
                    x.t = circ_lerp(v0.t, v1.t, r, 2);
                    set_sides(&x, k->width);
                    if (on) {
                        if (stops) cap_start(&pen, &pd, k->cap);
                        body(&pen, &pd, &x);
                        cap(&pen, &x, k->cap);
                    }
                    pd = x;
                    on = d & 1;
                    d = (d + 1) % nd;
                    next += fmax2(k->dash[d], 0.f);
                    stops++;
                }
                if (on) {
                    if (stops) cap_start(&pen, &pd, k->cap);
                    body(&pen, &pd, &v1);
                }
                v1.in = on;
            } else body(&pen, &v0, &v1);
        }
        if ((v->f & F_END_SEG) && (v->f & F_CLOSE)) {
            if (v1.in && vs.in) join(&pen, &v1, &vs, k->join, limit);
            else {
                if (v1.in) cap(&pen, &v1, k->cap);
                if (vs.in) cap_start(&pen, &vs, k->cap);
            }
        }
        v0 = v1;
    }
    tess_free(&t);
    return ok && !st->oom;
}
