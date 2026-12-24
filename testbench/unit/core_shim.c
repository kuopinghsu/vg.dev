static void shape_hook(void *c);
#define VG_SHAPE_HOOK(c) shape_hook(c)
static void pixel_hook(void *c, int x, int y, unsigned m, unsigned cov);
#define VG_PIXEL_HOOK(c, x, y, m, cov) pixel_hook(c, x, y, m, cov)
#include "vg_core.c"
#include "core_shim.h"
#include <stdlib.h>
#include <string.h>
static vgc_col_t in(const uint32_t c[4], uint32_t f) { vgc_col_t x = { (int32_t)c[0], (int32_t)c[1], (int32_t)c[2], (int32_t)c[3], f }; return x; }
static void out(const vgc_col_t *x, uint32_t o[4]) { o[0] = (uint32_t)x->r; o[1] = (uint32_t)x->g; o[2] = (uint32_t)x->b; o[3] = (uint32_t)x->a; }
void shim_unpack(uint32_t raw, uint32_t bits, uint32_t shift, uint32_t o[4]) { vgc_fmt_t f; vgc_col_t c; fmt_decode(&f, bits, shift); unpack(&c, raw, &f); out(&c, o); }
uint32_t shim_pack(const uint32_t c[4], uint32_t bits, uint32_t shift) { vgc_fmt_t f; vgc_col_t x = in(c, 0); fmt_decode(&f, bits, shift); return pack(&x, &f); }
void shim_convert(const uint32_t c[4], uint32_t from, uint32_t to, uint32_t o[4]) { vgc_col_t x = in(c, from); convert(&x, to); out(&x, o); }
void shim_xform(const uint32_t c[4], const int32_t s[4], const int32_t b[4], uint32_t o[4])
{
    static vg_core_t k; vgc_col_t x = in(c, PRE);
    k.xform_en = 1; for (int i = 0; i < 4; i++) { k.xform[i] = s[i]; k.xform[4 + i] = b[i]; }
    color_transform(&k, &x); out(&x, o);
}
uint64_t shim_sqrtw(unsigned __int128 v) { return (uint64_t)sqrtw(v); }

static shim_edge_fn hook_fn; static void *hook_u;
static void shape_hook(void *p) { vg_core_t *c = p; if (hook_fn) hook_fn(hook_u, (const int32_t *)c->edge, (int)c->n_edge); }
int shim_path(const uint32_t *path, uint32_t words, const uint32_t mtx[6], uint32_t scale, uint32_t bias, shim_edge_fn emit, void *u)
{
    static vg_core_t c; static vgc_edge_t e[VG_MAX_EDGES];
    c.edge = e; c.path = (const uint8_t *)path; c.path_size = words * 4;
    for (int i = 0; i < 6; i++) c.rf[VG_REG_MATRIX_SX / 4 + i] = mtx[i];
    c.rf[VG_REG_PATH_SCALE / 4] = scale; c.rf[VG_REG_PATH_BIAS / 4] = bias;
    c.rf[VG_REG_SCISSOR_EN / 4] = 1; c.rf[VG_REG_SCISSOR_COUNT / 4] = 0;            /* draw nothing */
    hook_fn = emit; hook_u = u;
    int r = vgc_draw(&c);
    hook_fn = 0;
    return r;
}

static shim_pix_fn pix_fn; static void *pix_u;
static void pixel_hook(void *c, int x, int y, unsigned m, unsigned cov) { if (pix_fn) pix_fn(pix_u, x, y, m, cov); }
void shim_raster(const shim_ras_t *r, const int32_t *e, int n, shim_pix_fn pix, void *u, int *smp_n, int *smp_r)
{
    static vg_core_t c; static vgc_edge_t ed[VG_MAX_EDGES]; static uint32_t head[(VG_MAX_DIM / 64) * (VG_MAX_DIM / 8) + 2]; static uint32_t *ids; static uint32_t cap; static uint8_t surf[1 << 24];
    c.edge = ed; c.tile_head = head;
    c.rf[VG_REG_SURF_WIDTH / 4] = r->w; c.rf[VG_REG_SURF_HEIGHT / 4] = r->h; c.rf[VG_REG_SURF_SAMPLES / 4] = r->ns; c.rf[VG_REG_AA_SAMPLES / 4] = r->aa;
    c.rf[VG_REG_FILL_RULE / 4] = r->even_odd; c.rf[VG_REG_RASTER_SINK / 4] = r->sink;
    c.rf[VG_REG_SCISSOR_EN / 4] = r->scissor_n >= 0; c.rf[VG_REG_SCISSOR_COUNT / 4] = r->scissor_n;
    memcpy(&c.rf[VG_REG_SCISSOR_RECT(0, 0) / 4], r->rect, sizeof(r->rect));
    c.rf[VG_REG_SURF_PIXBITS / 4] = VG_PIXBITS(0, 0, 0, 1, 0, 0, 0); c.surf = surf; c.surf_stride = 0; c.rf[VG_REG_BLEND_MODE / 4] = 0;
    static uint32_t *cov; static size_t covn; if (r->sink && covn < (size_t)r->w * r->h) { free(cov); covn = (size_t)r->w * r->h; cov = calloc(covn, 4); } c.cov = cov;
    pix_fn = pix; pix_u = u;
    setup(&c); shape_reset(&c);
    for (int i = 0; i < n; i++) add_edge(&c, e[4 * i], e[4 * i + 1], e[4 * i + 2], e[4 * i + 3]);
    c.tile_ids = ids; c.tile_ids_cap = cap;
    while (shape_fill(&c) == VGC_NEED_IDS) { cap = c.tile_ids_need; ids = realloc(ids, 4ull * cap); c.tile_ids = ids; c.tile_ids_cap = cap; }
    pix_fn = 0; *smp_n = c.smp_n; *smp_r = c.smp_r;
}
int64_t shim_first_px(const int32_t e[4], int32_t sy, int32_t ox)
{
    vgc_edge_t x = { e[0], e[1], e[2], e[3], 1 };
    if (e[1] > e[3]) { x.x0 = e[2]; x.y0 = e[3]; x.x1 = e[0]; x.y1 = e[1]; }
    if (sy < x.y0 || sy >= x.y1) return -1000000;
    return first_px(&x, sy, ox);
}
static vg_core_t rc;
void shim_ramp_setup(const uint32_t (*stops)[5], int n, int pre, int spread)
{
    rc.rf[VG_REG_CRAMP_COUNT / 4] = n; rc.rf[VG_REG_RAMP_PREMULT / 4] = pre; rc.spread = spread;
    for (int i = 0; i < n; i++) for (int k = 0; k < 5; k++) rc.rf[VG_REG_RAMP_STOP(i, k) / 4] = stops[i][k];
    ramp_setup(&rc);
}
void shim_ramp(int64_t g, int64_t rho, uint32_t o[4]) { vgc_col_t c; ramp_color(&rc, g, rho, &c); premul(&c); out(&c, o); }
/* Gradient coordinates: k = {GX GY G0 GHX GHY GH0 RHO FX FY D} as float bits; the converted values go to o[10]. */
void shim_grad_setup(const uint32_t k[10], int64_t o[10])
{
    static const uint16_t gr[6] = { VG_REG_GRAD_GX, VG_REG_GRAD_GY, VG_REG_GRAD_G0, VG_REG_GRAD_GHX, VG_REG_GRAD_GHY, VG_REG_GRAD_GH0 };
    for (int i = 0; i < 6; i++) { rc.rf[gr[i] / 4] = k[i]; o[i] = rc.g[i] = reg_f(&rc, gr[i], MF, MF + (i % 3 == 2 ? 29 : 15)); }
    rc.rf[VG_REG_GRAD_RHO / 4] = k[6]; rc.rf[VG_REG_GRAD_FX / 4] = k[7]; rc.rf[VG_REG_GRAD_FY / 4] = k[8]; rc.rf[VG_REG_GRAD_D / 4] = k[9];
    o[6] = rc.g_rho = (int32_t)reg_f(&rc, VG_REG_GRAD_RHO, VG_GF, 32);
    o[7] = rc.g_fx = (int32_t)reg_f(&rc, VG_REG_GRAD_FX, VG_RF, VG_RF + 2); o[8] = rc.g_fy = (int32_t)reg_f(&rc, VG_REG_GRAD_FY, VG_RF, VG_RF + 2);
    o[9] = rc.g_d = reg_f(&rc, VG_REG_GRAD_D, VG_RF, VG_RF + 11);
}
void shim_grad(int radial, int x, int y, int64_t *g, int64_t *rho) { if (radial) grad_radial(&rc, x, y, g, rho); else grad_linear(&rc, x, y, g, rho); }
/* Texture sampling.  r = registers of the unit (VG_REG_TEX(u,0)..), base = address 0 of the test memory. */
void shim_tex_setup(int u, const uint32_t *r, const uint8_t *base, shim_tex_t *o)
{
    memcpy(&rc.rf[VG_REG_TEX(u, 0) / 4], r, 0x200);
    for (int l = 0; l < VG_MAX_MIP; l++) rc.tex_ptr[u][l] = base + r[VG_TEX_LV(l, 0) / 4];
    tex_setup(&rc, u);
    vgc_tex_t *t = &rc.tex[u];
    memcpy(o->m, t->m, sizeof o->m); o->fill[0] = t->fill.r; o->fill[1] = t->fill.g; o->fill[2] = t->fill.b; o->fill[3] = t->fill.a; o->levels = t->levels;
}
void shim_tex(int u, int x, int y, uint32_t o[4]) { vgc_col_t c; tex_sample(&rc.tex[u], x, y, &c); out(&c, o); }
