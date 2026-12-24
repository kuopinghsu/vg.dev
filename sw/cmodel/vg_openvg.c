/*
 * vg_openvg.c - EGL 1.4, OpenVG 1.1 and VGU 1.1 on top of the accelerator C-model.
 *
 * This is the driver: it checks arguments, keeps the API state and objects, and
 * turns every draw into register writes and a command stream for the core
 * (vg_core.c, through vg_cmodel.c).  All pixels that vgDrawPath, vgDrawImage,
 * vgDrawGlyph(s) and vgRenderToMask produce come from the core.  Transfers,
 * filters and mask arithmetic (vg_image.c), path editing and stroking
 * (vg_path.c) run on the host and are not part of the RTL.
 *
 * Not supported: window and pixmap surfaces, more than one thread.
 */
#include <VG/openvg.h>
#include <VG/vgu.h>
#include <EGL/egl.h>

#include "vg_cmodel.h"
#include "vg_image.h"
#include "vg_path.h"
#include "vg_setup.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define PI_F                3.141592654f
#define MAX_IMAGE_DIM       16384
#define MAX_DASH            256
#define MAX_STOPS           256
#define MAX_KERNEL          256
#define MAX_SCISSOR_RECTS   256         /* the core holds VG_MAX_SCISSOR at a time */
#define MAX_GAUSS_STD       16.0f
#define ALL_MODES           (VG_FILL_PATH | VG_STROKE_PATH)

/* =========================================================================
 * Objects
 * ========================================================================= */
typedef struct {
    int   refs;
    VGint type, spread, premult, tiling;
    float in_color[4], color[4];                /* as given / as used */
    float in_lin[4], lin[4], in_rad[5], rad[5];
    int   n_in, n_stop;
    float in_stop[MAX_STOPS][5];
    float stop[VG_MAX_RAMP_STOPS][5];
    vgi_image_t *pattern;
} paint_t;

typedef struct { VGuint index; vgp_path_t *path; vgi_image_t *image; float org[2], esc[2]; } glyph_t;
typedef struct { int refs; glyph_t *g; int n, cap; } font_t;

enum { O_PATH, O_IMAGE, O_PAINT, O_FONT, O_MASK, O_KINDS };

typedef struct { void *p; const void *owner; } entry_t;
typedef struct { entry_t *e; int n, cap; } list_t;
typedef struct { int refs; list_t obj[O_KINDS]; } share_t;      /* shared between contexts */

typedef struct {
    int           refs;
    vg_cmodel_t   cm;
    vgi_surface_t color, mask;                  /* mask.img is NULL without a mask buffer */
    int           config, largest;
} surf_t;

typedef struct {
    int      refs, config;
    share_t *sh;
    surf_t  *surf;                              /* set while current */
    VGErrorCode error;

    VGint matrix_mode, fill_rule, image_quality, rendering_quality, blend_mode, image_mode;
    VGint color_transform, cap_style, join_style, dash_phase_reset, masking, scissoring;
    VGint pixel_layout, filter_linear, filter_premult, filter_mask;
    float line_width, miter_limit, dash_phase;  /* as given; vgp_input() when used */
    float xform[8], tile_fill[4], clear_color[4], glyph_origin[2];
    float dash[MAX_DASH]; int n_dash;
    VGint scissor[MAX_SCISSOR_RECTS * 4]; int n_scissor;
    float m_path[9], m_image[9], m_fill[9], m_stroke[9], m_glyph[9];   /* column-major */
    paint_t *fill, *stroke;
} ctx_t;

static ctx_t *g_ctx;
static EGLint g_egl_err = EGL_SUCCESS;

#define CTX(ret)            ctx_t *c = g_ctx; if (!c) return ret
#define FAIL(cond, err, ret) do { if (cond) { set_err(c, err); return ret; } } while (0)
#define ILLEGAL             VG_ILLEGAL_ARGUMENT_ERROR
#define ALIGNED(p, n)       (((uintptr_t)(p) & ((n) - 1)) == 0)

static void set_err(ctx_t *c, VGErrorCode e) { if (c->error == VG_NO_ERROR) c->error = e; }

static int list_find(const list_t *l, const void *p)
{
    for (int i = 0; p && i < l->n; i++) if (l->e[i].p == p) return i;
    return -1;
}

static int list_add(list_t *l, void *p, const void *owner)
{
    if (l->n == l->cap) {
        int cap = l->cap ? l->cap * 2 : 32;
        entry_t *e = realloc(l->e, sizeof *e * (size_t)cap);
        if (!e) return 0;
        l->e = e; l->cap = cap;
    }
    l->e[l->n++] = (entry_t){ p, owner };
    return 1;
}

static void list_del(list_t *l, int i) { l->e[i] = l->e[--l->n]; }

static void paint_unref(paint_t *p)
{
    if (!p || --p->refs) return;
    if (p->pattern) { p->pattern->inuse--; vgi_image_unref(p->pattern); }
    free(p);
}

static void glyph_drop(glyph_t *g)
{
    if (g->path) vgp_unref(g->path);
    if (g->image) { g->image->inuse--; vgi_image_unref(g->image); }
    g->path = NULL; g->image = NULL;
}

static void obj_unref(int kind, void *p)
{
    switch (kind) {
    case O_PATH:  vgp_unref(p); break;
    case O_IMAGE: vgi_image_unref(p); break;
    case O_PAINT: paint_unref(p); break;
    case O_MASK:  vgi_surface_free(p); free(p); break;
    default: {
        font_t *f = p;
        for (int i = 0; i < f->n; i++) glyph_drop(&f->g[i]);
        free(f->g); free(f);
        break;
    }
    }
}

static void *obj(const ctx_t *c, int kind, VGHandle h)
{
    return list_find(&c->sh->obj[kind], (void *)h) >= 0 ? (void *)h : NULL;
}

/* Register a new object; p may be NULL when its creation failed. */
static VGHandle obj_new(ctx_t *c, int kind, void *p)
{
    if (p && list_add(&c->sh->obj[kind], p, c)) return (VGHandle)p;
    if (p) obj_unref(kind, p);
    set_err(c, VG_OUT_OF_MEMORY_ERROR);
    return VG_INVALID_HANDLE;
}

static void obj_destroy(ctx_t *c, int kind, VGHandle h)
{
    int i = list_find(&c->sh->obj[kind], (void *)h);
    if (i < 0) { set_err(c, VG_BAD_HANDLE_ERROR); return; }
    list_del(&c->sh->obj[kind], i);
    obj_unref(kind, (void *)h);
}

/* True while an image is the render target of the current surface. */
static int image_busy(const ctx_t *c, const vgi_image_t *im)
{
    return c->surf && c->surf->color.img->store == im->store;
}

/* =========================================================================
 * Matrices (column-major, as in the API)
 * ========================================================================= */
static void m_id(float *m) { static const float id[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 }; memcpy(m, id, sizeof id); }
static void m_affine(float *m) { m[2] = 0.f; m[5] = 0.f; m[8] = 1.f; }
static int  m_is_affine(const float *m) { return m[2] == 0.f && m[5] == 0.f && m[8] == 1.f; }

static void m_mul(float *r, const float *a, const float *b)     /* r = a * b; r may be a or b */
{
    float t[9];
    for (int k = 0; k < 3; k++)
        for (int i = 0; i < 3; i++) t[k * 3 + i] = a[i] * b[k * 3] + a[3 + i] * b[k * 3 + 1] + a[6 + i] * b[k * 3 + 2];
    memcpy(r, t, sizeof t);
}

static int m_invert(float *m)                   /* 0 and unchanged when singular */
{
    int aff = m_is_affine(m);
    float a = m[4] * m[8] - m[5] * m[7], b = m[2] * m[7] - m[1] * m[8], e = m[1] * m[5] - m[2] * m[4];
    float d = m[0] * a + m[3] * b + m[6] * e;
    if (d == 0.f) return 0;
    d = 1.0f / d;
    float t[9] = { d * a, d * b, d * e,
                   d * (m[5] * m[6] - m[3] * m[8]), d * (m[0] * m[8] - m[2] * m[6]), d * (m[2] * m[3] - m[0] * m[5]),
                   d * (m[3] * m[7] - m[4] * m[6]), d * (m[1] * m[6] - m[0] * m[7]), d * (m[0] * m[4] - m[1] * m[3]) };
    if (aff) m_affine(t);
    memcpy(m, t, sizeof t);
    return 1;
}

/* =========================================================================
 * EGL
 * ========================================================================= */
#define EGL_RET(err, ret)       do { g_egl_err = (err); return ret; } while (0)
#define EGL_FAIL(cond, err, ret) do { if (cond) EGL_RET(err, ret); } while (0)
#define THE_DISPLAY             ((EGLDisplay)1)
#define DPY(ret)                EGL_FAIL(d != THE_DISPLAY || !g_init, EGL_NOT_INITIALIZED, ret)

typedef struct {
    int r, g, b, a, l;          /* channel bits */
    int bpp;                    /* bits per sample in memory */
    int samples;                /* 1, 4 or 32 */
    int mask;                   /* bits per mask sample */
    int id;
} config_t;

static const config_t g_configs[] = {
    /*  R   G   B   A   L  bpp  s  M  ID */
    {   8,  8,  8,  8,  0, 32,  1, 8,  1 },  /* RGB888, A8 */
    {   8,  8,  8,  0,  0, 32,  1, 8,  2 },  /* RGB888 */
    {   5,  5,  5,  1,  0, 16,  1, 4,  3 },  /* RGB555, A1 */
    {   5,  6,  5,  0,  0, 16,  1, 4,  4 },  /* RGB565 */
    {   4,  4,  4,  4,  0, 16,  1, 4,  5 },  /* RGB444, A4 */
    {   0,  0,  0,  8,  0,  8,  1, 8,  6 },  /* A8 */
    {   0,  0,  0,  4,  0,  4,  1, 4,  7 },  /* A4 */
    {   0,  0,  0,  1,  0,  1,  1, 1,  8 },  /* A1 */
    {   0,  0,  0,  0,  8,  8,  1, 8,  9 },  /* L8 */
    {   0,  0,  0,  0,  1,  1,  1, 1, 10 },  /* L1 */
    {   8,  8,  8,  8,  0, 32,  4, 1, 11 },  /* RGB888, A8, 4xMSAA */
    {   8,  8,  8,  0,  0, 32,  4, 1, 12 },  /* RGB888, 4xMSAA */
    {   5,  5,  5,  1,  0, 16,  4, 1, 13 },  /* RGB555, A1, 4xMSAA */
    {   5,  6,  5,  0,  0, 16,  4, 1, 14 },  /* RGB565, 4xMSAA */
    {   4,  4,  4,  4,  0, 16,  4, 1, 15 },  /* RGB444, A4, 4xMSAA */
    {   0,  0,  0,  8,  0,  8,  4, 1, 16 },  /* A8, 4xMSAA */
    {   0,  0,  0,  4,  0,  4,  4, 1, 17 },  /* A4, 4xMSAA */
    {   0,  0,  0,  1,  0,  1,  4, 1, 18 },  /* A1, 4xMSAA */
    {   0,  0,  0,  0,  8,  8,  4, 1, 19 },  /* L8, 4xMSAA */
    {   0,  0,  0,  0,  1,  1,  4, 1, 20 },  /* L1, 4xMSAA */
    {   8,  8,  8,  8,  0, 32, 32, 1, 21 },  /* RGB888, A8, 32xMSAA */
    {   8,  8,  8,  0,  0, 32, 32, 1, 22 },  /* RGB888, 32xMSAA */
    {   5,  5,  5,  1,  0, 16, 32, 1, 23 },  /* RGB555, A1, 32xMSAA */
    {   5,  6,  5,  0,  0, 16, 32, 1, 24 },  /* RGB565, 32xMSAA */
    {   4,  4,  4,  4,  0, 16, 32, 1, 25 },  /* RGB444, A4, 32xMSAA */
    {   0,  0,  0,  8,  0,  8, 32, 1, 26 },  /* A8, 32xMSAA */
    {   0,  0,  0,  4,  0,  4, 32, 1, 27 },  /* A4, 32xMSAA */
    {   0,  0,  0,  1,  0,  1, 32, 1, 28 },  /* A1, 32xMSAA */
    {   0,  0,  0,  0,  8,  8, 32, 1, 29 },  /* L8, 32xMSAA */
    {   0,  0,  0,  0,  1,  1, 32, 1, 30 },  /* L1, 32xMSAA */

    /* Configs without mask (mask=0) */
    {   8,  8,  8,  8,  0, 32,  1, 0, 31 },  /* RGB888, A8 */
    {   8,  8,  8,  0,  0, 32,  1, 0, 32 },  /* RGB888 */
    {   5,  5,  5,  1,  0, 16,  1, 0, 33 },  /* RGB555, A1 */
    {   5,  6,  5,  0,  0, 16,  1, 0, 34 },  /* RGB565 */
    {   4,  4,  4,  4,  0, 16,  1, 0, 35 },  /* RGB444, A4 */
    {   0,  0,  0,  8,  0,  8,  1, 0, 36 },  /* A8 */
    {   0,  0,  0,  4,  0,  4,  1, 0, 37 },  /* A4 */
    {   0,  0,  0,  1,  0,  1,  1, 0, 38 },  /* A1 */
    {   0,  0,  0,  0,  8,  8,  1, 0, 39 },  /* L8 */
    {   0,  0,  0,  0,  1,  1,  1, 0, 40 },  /* L1 */
    {   8,  8,  8,  8,  0, 32,  4, 0, 41 },  /* RGB888, A8, 4xMSAA */
    {   8,  8,  8,  0,  0, 32,  4, 0, 42 },  /* RGB888, 4xMSAA */
    {   5,  5,  5,  1,  0, 16,  4, 0, 43 },  /* RGB555, A1, 4xMSAA */
    {   5,  6,  5,  0,  0, 16,  4, 0, 44 },  /* RGB565, 4xMSAA */
    {   4,  4,  4,  4,  0, 16,  4, 0, 45 },  /* RGB444, A4, 4xMSAA */
    {   0,  0,  0,  8,  0,  8,  4, 0, 46 },  /* A8, 4xMSAA */
    {   0,  0,  0,  4,  0,  4,  4, 0, 47 },  /* A4, 4xMSAA */
    {   0,  0,  0,  1,  0,  1,  4, 0, 48 },  /* A1, 4xMSAA */
    {   0,  0,  0,  0,  8,  8,  4, 0, 49 },  /* L8, 4xMSAA */
    {   0,  0,  0,  0,  1,  1,  4, 0, 50 },  /* L1, 4xMSAA */
    {   8,  8,  8,  8,  0, 32, 32, 0, 51 },  /* RGB888, A8, 32xMSAA */
    {   8,  8,  8,  0,  0, 32, 32, 0, 52 },  /* RGB888, 32xMSAA */
    {   5,  5,  5,  1,  0, 16, 32, 0, 53 },  /* RGB555, A1, 32xMSAA */
    {   5,  6,  5,  0,  0, 16, 32, 0, 54 },  /* RGB565, 32xMSAA */
    {   4,  4,  4,  4,  0, 16, 32, 0, 55 },  /* RGB444, A4, 32xMSAA */
    {   0,  0,  0,  8,  0,  8, 32, 0, 56 },  /* A8, 32xMSAA */
    {   0,  0,  0,  4,  0,  4, 32, 0, 57 },  /* A4, 32xMSAA */
    {   0,  0,  0,  1,  0,  1, 32, 0, 58 },  /* A1, 32xMSAA */
    {   0,  0,  0,  0,  8,  8, 32, 0, 59 },  /* L8, 32xMSAA */
    {   0,  0,  0,  0,  1,  1, 32, 0, 60 },  /* L1, 32xMSAA */
};
#define NUM_CONFIGS ((int)(sizeof g_configs / sizeof g_configs[0]))

static int g_init;
static list_t g_ctxs, g_surfs;

static const config_t *config_get(EGLConfig cfg)
{
    intptr_t i = (intptr_t)cfg;
    return i >= 1 && i <= NUM_CONFIGS ? &g_configs[i - 1] : NULL;
}

static void surf_unref(surf_t *s)
{
    if (!s || --s->refs) return;
    vg_cmodel_destroy(s->cm);
    vgi_surface_free(&s->color);
    vgi_surface_free(&s->mask);
    free(s);
}

static void ctx_unref(ctx_t *c)
{
    if (!c || --c->refs) return;
    paint_unref(c->fill); paint_unref(c->stroke);
    for (int k = 0; k < O_KINDS; k++) {
        list_t *l = &c->sh->obj[k];
        for (int i = l->n - 1; i >= 0; i--)
            if (l->e[i].owner == c) { void *p = l->e[i].p; list_del(l, i); obj_unref(k, p); }
    }
    if (--c->sh->refs == 0) {
        for (int k = 0; k < O_KINDS; k++) free(c->sh->obj[k].e);
        free(c->sh);
    }
    free(c);
}

EGLint eglGetError(void) { return g_egl_err; }
EGLDisplay eglGetDisplay(EGLNativeDisplayType id) { (void)id; return THE_DISPLAY; }

EGLBoolean eglInitialize(EGLDisplay d, EGLint *major, EGLint *minor)
{
    EGL_FAIL(d != THE_DISPLAY, EGL_BAD_DISPLAY, EGL_FALSE);
    g_init = 1;
    if (major) *major = 1;
    if (minor) *minor = 4;
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

EGLBoolean eglTerminate(EGLDisplay d)
{
    EGL_FAIL(d != THE_DISPLAY, EGL_BAD_DISPLAY, EGL_FALSE);
    while (g_ctxs.n) { ctx_t *c = g_ctxs.e[0].p; list_del(&g_ctxs, 0); ctx_unref(c); }
    while (g_surfs.n) { surf_t *s = g_surfs.e[0].p; list_del(&g_surfs, 0); surf_unref(s); }
    g_init = 0;
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

const char *eglQueryString(EGLDisplay d, EGLint name)
{
    DPY(NULL);
    g_egl_err = EGL_SUCCESS;
    switch (name) {
    case EGL_VENDOR:      return "cmodel";
    case EGL_VERSION:     return "1.4 cmodel";
    case EGL_EXTENSIONS:  return "";
    case EGL_CLIENT_APIS: return "OpenVG";
    default: EGL_RET(EGL_BAD_PARAMETER, NULL);
    }
}

EGLBoolean eglBindAPI(EGLenum api) { EGL_FAIL(api != EGL_OPENVG_API, EGL_BAD_PARAMETER, EGL_FALSE); EGL_RET(EGL_SUCCESS, EGL_TRUE); }
EGLenum eglQueryAPI(void) { return EGL_OPENVG_API; }

EGLBoolean eglGetConfigs(EGLDisplay d, EGLConfig *configs, EGLint size, EGLint *num)
{
    DPY(EGL_FALSE);
    EGL_FAIL(!num, EGL_BAD_PARAMETER, EGL_FALSE);
    *num = !configs || size > NUM_CONFIGS ? NUM_CONFIGS : size;
    for (int i = 0; configs && i < *num; i++) configs[i] = (EGLConfig)(intptr_t)(i + 1);
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

static int config_attr(const config_t *k, EGLint attr, EGLint *v)
{
    switch (attr) {
    case EGL_CONFIG_ID:         *v = k->id; break;
    case EGL_RED_SIZE:          *v = k->r; break;
    case EGL_GREEN_SIZE:        *v = k->g; break;
    case EGL_BLUE_SIZE:         *v = k->b; break;
    case EGL_ALPHA_SIZE:        *v = k->a; break;
    case EGL_LUMINANCE_SIZE:    *v = k->l; break;
    case EGL_BUFFER_SIZE:       *v = k->r + k->g + k->b + k->a + k->l; break;
    case EGL_ALPHA_MASK_SIZE:   *v = k->mask; break;
    case EGL_SAMPLE_BUFFERS:    *v = k->samples > 1; break;
    case EGL_SAMPLES:           *v = k->samples > 1 ? k->samples : 0; break;
    case EGL_COLOR_BUFFER_TYPE: *v = k->r ? EGL_RGB_BUFFER : EGL_LUMINANCE_BUFFER; break;
    case EGL_SURFACE_TYPE:      *v = EGL_PBUFFER_BIT | EGL_VG_COLORSPACE_LINEAR_BIT | EGL_VG_ALPHA_FORMAT_PRE_BIT; break;
    case EGL_RENDERABLE_TYPE:
    case EGL_CONFORMANT:        *v = EGL_OPENVG_BIT; break;
    case EGL_MAX_PBUFFER_WIDTH:
    case EGL_MAX_PBUFFER_HEIGHT: *v = MAX_IMAGE_DIM; break;
    case EGL_MAX_PBUFFER_PIXELS: *v = MAX_IMAGE_DIM * MAX_IMAGE_DIM; break;
    case EGL_MAX_SWAP_INTERVAL:
    case EGL_MIN_SWAP_INTERVAL: *v = 1; break;
    case EGL_CONFIG_CAVEAT:
    case EGL_NATIVE_VISUAL_TYPE:
    case EGL_TRANSPARENT_TYPE:  *v = EGL_NONE; break;
    case EGL_BIND_TO_TEXTURE_RGB:
    case EGL_BIND_TO_TEXTURE_RGBA:
    case EGL_DEPTH_SIZE:
    case EGL_LEVEL:
    case EGL_NATIVE_RENDERABLE:
    case EGL_NATIVE_VISUAL_ID:
    case EGL_STENCIL_SIZE:
    case EGL_TRANSPARENT_RED_VALUE:
    case EGL_TRANSPARENT_GREEN_VALUE:
    case EGL_TRANSPARENT_BLUE_VALUE: *v = 0; break;
    default: return 0;
    }
    return 1;
}

EGLBoolean eglGetConfigAttrib(EGLDisplay d, EGLConfig cfg, EGLint attr, EGLint *value)
{
    DPY(EGL_FALSE);
    EGL_FAIL(!config_get(cfg), EGL_BAD_CONFIG, EGL_FALSE);
    EGL_FAIL(!value, EGL_BAD_PARAMETER, EGL_FALSE);
    EGL_FAIL(!config_attr(config_get(cfg), attr, value), EGL_BAD_ATTRIBUTE, EGL_FALSE);
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

EGLBoolean eglChooseConfig(EGLDisplay d, const EGLint *attr, EGLConfig *configs, EGLint size, EGLint *num)
{
    DPY(EGL_FALSE);
    EGL_FAIL(!num, EGL_BAD_PARAMETER, EGL_FALSE);
    if (!configs) { *num = NUM_CONFIGS; EGL_RET(EGL_SUCCESS, EGL_TRUE); }
    *num = 0;
    for (const EGLint *a = attr; a && *a != EGL_NONE; a += 2) {     /* an ID overrides everything else */
        if (a[0] != EGL_CONFIG_ID || a[1] == EGL_DONT_CARE) continue;
        for (int i = 0; i < NUM_CONFIGS && size > 0; i++)
            if (g_configs[i].id == a[1]) { configs[0] = (EGLConfig)(intptr_t)(i + 1); *num = 1; }
        EGL_RET(EGL_SUCCESS, EGL_TRUE);
    }
    int key[NUM_CONFIGS], id[NUM_CONFIGS], n = 0;
    for (int i = 0; i < NUM_CONFIGS; i++) {
        const config_t *k = &g_configs[i];
        int ok = 1, bits = 0, type = EGL_RGB_BUFFER;
        for (const EGLint *a = attr; a && *a != EGL_NONE; a += 2) {
            EGLint want = a[1], have;
            EGL_FAIL(!config_attr(k, a[0], &have), EGL_BAD_ATTRIBUTE, EGL_FALSE);
            if (a[0] == EGL_SAMPLES) have = k->samples;         /* asking for 1 sample accepts a plain surface */
            switch (a[0]) {
            case EGL_RED_SIZE: case EGL_GREEN_SIZE: case EGL_BLUE_SIZE: case EGL_ALPHA_SIZE: case EGL_LUMINANCE_SIZE:
                if (want != 0 && want != EGL_DONT_CARE) bits += have;
                /* fall through */
            case EGL_BUFFER_SIZE: case EGL_ALPHA_MASK_SIZE: case EGL_SAMPLES: case EGL_SAMPLE_BUFFERS:
            case EGL_DEPTH_SIZE: case EGL_STENCIL_SIZE:
                if (want != EGL_DONT_CARE && have < want) ok = 0;
                break;
            case EGL_COLOR_BUFFER_TYPE:
                EGL_FAIL(want != EGL_RGB_BUFFER && want != EGL_LUMINANCE_BUFFER && want != EGL_DONT_CARE, EGL_BAD_ATTRIBUTE, EGL_FALSE);
                type = want;
                break;
            case EGL_RENDERABLE_TYPE: if (!(want & EGL_OPENVG_BIT)) ok = 0; break;
            case EGL_LEVEL: case EGL_NATIVE_RENDERABLE: case EGL_CONFIG_CAVEAT:
            case EGL_NATIVE_VISUAL_TYPE: case EGL_MAX_SWAP_INTERVAL: case EGL_MIN_SWAP_INTERVAL:
            case EGL_BIND_TO_TEXTURE_RGB: case EGL_BIND_TO_TEXTURE_RGBA:
                if (want != EGL_DONT_CARE && have != want) ok = 0;
                break;
            default: break;                             /* does not take part in the selection */
            }
        }
        /* alpha-only configs count as either buffer type */
        if (type == EGL_RGB_BUFFER && k->l) ok = 0;
        if (type == EGL_LUMINANCE_BUFFER && k->r) ok = 0;
        if (!ok) continue;
        int s = k->id + ((32 - bits) << 4), j = n++;        /* most requested bits first, then by ID */
        for (; j > 0 && key[j - 1] > s; j--) { key[j] = key[j - 1]; id[j] = id[j - 1]; }
        key[j] = s; id[j] = i + 1;
    }
    *num = n < size ? n : size;
    for (int i = 0; i < *num; i++) configs[i] = (EGLConfig)(intptr_t)id[i];
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

/* Finish a surface whose colour buffer is set; takes over s. */
static EGLSurface surf_new(surf_t *s, const config_t *k)
{
    static const float one[4] = { 1, 1, 1, 1 };
    s->refs = 1; s->config = k->id;
    s->cm = vg_cmodel_create(1, 1);             /* its own frame buffer is not used */
    int ok = s->cm && s->color.img;
    if (ok && k->mask) {
        vgi_desc_t d;
        vgi_format_desc(&d, k->mask == 8 ? VG_A_8 : k->mask == 4 ? VG_A_4 : VG_A_1);
        ok = vgi_surface_init(&s->mask, &d, s->color.w, s->color.h, s->color.ns);
        if (ok) vgi_surface_clear(&s->mask, one, 0, 0, s->mask.w, s->mask.h, (vgi_scissor_t){ 0, -1 });
    }
    if (!ok || !list_add(&g_surfs, s, 0)) { surf_unref(s); EGL_RET(EGL_BAD_ALLOC, EGL_NO_SURFACE); }
    EGL_RET(EGL_SUCCESS, (EGLSurface)s);
}

EGLSurface eglCreatePbufferSurface(EGLDisplay d, EGLConfig cfg, const EGLint *attr)
{
    DPY(EGL_NO_SURFACE);
    const config_t *k = config_get(cfg);
    EGL_FAIL(!k, EGL_BAD_CONFIG, EGL_NO_SURFACE);
    int w = 0, h = 0, largest = 0;
    unsigned f = VGI_SRGB;
    for (; attr && *attr != EGL_NONE; attr += 2) {
        switch (attr[0]) {
        case EGL_WIDTH:           w = attr[1]; break;
        case EGL_HEIGHT:          h = attr[1]; break;
        case EGL_LARGEST_PBUFFER: largest = attr[1] != 0; break;
        case EGL_VG_COLORSPACE:   if (attr[1] == EGL_VG_COLORSPACE_LINEAR) f &= ~(unsigned)VGI_SRGB; break;
        case EGL_VG_ALPHA_FORMAT: if (attr[1] == EGL_VG_ALPHA_FORMAT_PRE) f |= VGI_PRE; break;
        default: EGL_RET(EGL_BAD_ATTRIBUTE, EGL_NO_SURFACE);
        }
    }
    EGL_FAIL(w <= 0 || h <= 0, EGL_BAD_ATTRIBUTE, EGL_NO_SURFACE);
    EGL_FAIL(w > MAX_IMAGE_DIM || h > MAX_IMAGE_DIM, EGL_BAD_ALLOC, EGL_NO_SURFACE);
    surf_t *s = calloc(1, sizeof *s);
    EGL_FAIL(!s, EGL_BAD_ALLOC, EGL_NO_SURFACE);
    vgi_desc_t desc;
    vgi_surface_desc(&desc, k->r, k->g, k->b, k->a, k->l, k->bpp, f);
    s->largest = largest;
    vgi_surface_init(&s->color, &desc, w, h, k->samples);
    return surf_new(s, k);
}

EGLSurface eglCreatePbufferFromClientBuffer(EGLDisplay d, EGLenum type, EGLClientBuffer buf, EGLConfig cfg, const EGLint *attr)
{
    DPY(EGL_NO_SURFACE);
    EGL_FAIL(type != EGL_OPENVG_IMAGE || !buf, EGL_BAD_PARAMETER, EGL_NO_SURFACE);
    vgi_image_t *im = (vgi_image_t *)buf;
    const config_t *k = config_get(cfg);
    EGL_FAIL(im->inuse, EGL_BAD_ACCESS, EGL_NO_SURFACE);
    EGL_FAIL(!k, EGL_BAD_CONFIG, EGL_NO_SURFACE);
    EGL_FAIL(attr && *attr != EGL_NONE, EGL_BAD_ATTRIBUTE, EGL_NO_SURFACE);
    /* the core addresses whole bytes, so a sub-byte child image must start on one */
    EGL_FAIL(im->d.rb != k->r || im->d.gb != k->g || im->d.bb != k->b || im->d.ab != k->a || im->d.lb != k->l ||
             k->samples != 1 || (im->ox * im->d.bpp & 7), EGL_BAD_MATCH, EGL_NO_SURFACE);
    surf_t *s = calloc(1, sizeof *s);
    EGL_FAIL(!s, EGL_BAD_ALLOC, EGL_NO_SURFACE);
    im->refs++;
    s->color = (vgi_surface_t){ im, im->w, im->h, 1 };
    return surf_new(s, k);
}

EGLBoolean eglDestroySurface(EGLDisplay d, EGLSurface surface)
{
    DPY(EGL_FALSE);
    int i = list_find(&g_surfs, surface);
    EGL_FAIL(i < 0, EGL_BAD_SURFACE, EGL_FALSE);
    list_del(&g_surfs, i);
    surf_unref(surface);
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

EGLBoolean eglSurfaceAttrib(EGLDisplay d, EGLSurface surface, EGLint attr, EGLint value)
{
    (void)attr; (void)value;
    DPY(EGL_FALSE);
    EGL_FAIL(list_find(&g_surfs, surface) < 0, EGL_BAD_SURFACE, EGL_FALSE);
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

EGLBoolean eglQuerySurface(EGLDisplay d, EGLSurface surface, EGLint attr, EGLint *v)
{
    DPY(EGL_FALSE);
    const surf_t *s = surface;
    EGL_FAIL(list_find(&g_surfs, surface) < 0, EGL_BAD_SURFACE, EGL_FALSE);
    EGL_FAIL(!v, EGL_BAD_PARAMETER, EGL_FALSE);
    switch (attr) {
    case EGL_WIDTH:  *v = s->color.w; break;
    case EGL_HEIGHT: *v = s->color.h; break;
    case EGL_CONFIG_ID: *v = s->config; break;
    case EGL_VG_ALPHA_FORMAT: *v = s->color.img->d.f & VGI_PRE ? EGL_VG_ALPHA_FORMAT_PRE : EGL_VG_ALPHA_FORMAT_NONPRE; break;
    case EGL_VG_COLORSPACE:   *v = s->color.img->d.f & VGI_SRGB ? EGL_VG_COLORSPACE_sRGB : EGL_VG_COLORSPACE_LINEAR; break;
    case EGL_LARGEST_PBUFFER: *v = s->largest; break;
    case EGL_RENDER_BUFFER:   *v = EGL_BACK_BUFFER; break;
    case EGL_SWAP_BEHAVIOR:   *v = EGL_BUFFER_PRESERVED; break;
    case EGL_MIPMAP_TEXTURE:
    case EGL_MIPMAP_LEVEL:    *v = 0; break;
    case EGL_TEXTURE_FORMAT:
    case EGL_TEXTURE_TARGET:  *v = EGL_NO_TEXTURE; break;
    case EGL_HORIZONTAL_RESOLUTION:
    case EGL_VERTICAL_RESOLUTION:
    case EGL_PIXEL_ASPECT_RATIO: *v = EGL_UNKNOWN; break;
    default: EGL_RET(EGL_BAD_ATTRIBUTE, EGL_FALSE);
    }
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

EGLContext eglCreateContext(EGLDisplay d, EGLConfig cfg, EGLContext share, const EGLint *attr)
{
    (void)attr;
    DPY(EGL_NO_CONTEXT);
    EGL_FAIL(!config_get(cfg), EGL_BAD_CONFIG, EGL_NO_CONTEXT);
    EGL_FAIL(share && list_find(&g_ctxs, share) < 0, EGL_BAD_CONTEXT, EGL_NO_CONTEXT);
    ctx_t *c = calloc(1, sizeof *c);
    share_t *sh = share ? ((ctx_t *)share)->sh : calloc(1, sizeof *sh);
    if (!c || !sh || !list_add(&g_ctxs, c, 0)) {
        free(c);
        if (!share) free(sh);
        EGL_RET(EGL_BAD_ALLOC, EGL_NO_CONTEXT);
    }
    sh->refs++;
    c->sh = sh; c->refs = 1; c->config = config_get(cfg)->id; c->error = VG_NO_ERROR;
    c->matrix_mode = VG_MATRIX_PATH_USER_TO_SURFACE;
    c->fill_rule = VG_EVEN_ODD;
    c->image_quality = VG_IMAGE_QUALITY_FASTER;
    c->rendering_quality = VG_RENDERING_QUALITY_BETTER;
    c->blend_mode = VG_BLEND_SRC_OVER;
    c->image_mode = VG_DRAW_IMAGE_NORMAL;
    c->cap_style = VG_CAP_BUTT; c->join_style = VG_JOIN_MITER;
    c->line_width = 1.f; c->miter_limit = 4.f;
    c->pixel_layout = VG_PIXEL_LAYOUT_UNKNOWN;
    c->filter_mask = VG_RED | VG_GREEN | VG_BLUE | VG_ALPHA;
    for (int i = 0; i < 4; i++) c->xform[i] = 1.f;
    m_id(c->m_path); m_id(c->m_image); m_id(c->m_fill); m_id(c->m_stroke); m_id(c->m_glyph);
    EGL_RET(EGL_SUCCESS, (EGLContext)c);
}

EGLBoolean eglDestroyContext(EGLDisplay d, EGLContext ctx)
{
    DPY(EGL_FALSE);
    int i = list_find(&g_ctxs, ctx);
    EGL_FAIL(i < 0, EGL_BAD_CONTEXT, EGL_FALSE);
    list_del(&g_ctxs, i);
    ctx_unref(ctx);
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

/* Binding keeps the state of the context; the defaults are set at creation. */
EGLBoolean eglMakeCurrent(EGLDisplay d, EGLSurface draw, EGLSurface read, EGLContext ctx)
{
    ctx_t *c = ctx, *pc = g_ctx;
    surf_t *s = draw;
    if (ctx != EGL_NO_CONTEXT || draw != EGL_NO_SURFACE || read != EGL_NO_SURFACE) DPY(EGL_FALSE);
    EGL_FAIL(ctx != EGL_NO_CONTEXT && list_find(&g_ctxs, ctx) < 0, EGL_BAD_CONTEXT, EGL_FALSE);
    EGL_FAIL(draw != EGL_NO_SURFACE && list_find(&g_surfs, draw) < 0, EGL_BAD_SURFACE, EGL_FALSE);
    EGL_FAIL(read != EGL_NO_SURFACE && list_find(&g_surfs, read) < 0, EGL_BAD_SURFACE, EGL_FALSE);
    EGL_FAIL(draw != read || !draw != !ctx, EGL_BAD_MATCH, EGL_FALSE);
    if (c) {
        EGL_FAIL(s->color.img->inuse, EGL_BAD_ACCESS, EGL_FALSE);
        EGL_FAIL(s->config != c->config, EGL_BAD_MATCH, EGL_FALSE);
        c->refs++; s->refs++;
    }
    g_ctx = NULL;
    if (pc) { surf_t *ps = pc->surf; pc->surf = NULL; surf_unref(ps); ctx_unref(pc); }
    if (c) { c->surf = s; g_ctx = c; }
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

EGLContext eglGetCurrentContext(void) { EGL_RET(EGL_SUCCESS, g_ctx ? (EGLContext)g_ctx : EGL_NO_CONTEXT); }
EGLDisplay eglGetCurrentDisplay(void) { EGL_RET(EGL_SUCCESS, g_ctx ? THE_DISPLAY : EGL_NO_DISPLAY); }

EGLSurface eglGetCurrentSurface(EGLint which)
{
    EGL_FAIL(which != EGL_READ && which != EGL_DRAW, EGL_BAD_PARAMETER, EGL_NO_SURFACE);
    EGL_RET(EGL_SUCCESS, g_ctx ? (EGLSurface)g_ctx->surf : EGL_NO_SURFACE);
}

EGLBoolean eglQueryContext(EGLDisplay d, EGLContext ctx, EGLint attr, EGLint *v)
{
    DPY(EGL_FALSE);
    EGL_FAIL(list_find(&g_ctxs, ctx) < 0, EGL_BAD_CONTEXT, EGL_FALSE);
    EGL_FAIL(attr != EGL_CONFIG_ID && attr != EGL_CONTEXT_CLIENT_TYPE, EGL_BAD_ATTRIBUTE, EGL_FALSE);
    EGL_FAIL(!v, EGL_BAD_PARAMETER, EGL_FALSE);
    *v = attr == EGL_CONFIG_ID ? ((ctx_t *)ctx)->config : EGL_OPENVG_API;
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

EGLBoolean eglSwapBuffers(EGLDisplay d, EGLSurface surface)
{
    DPY(EGL_FALSE);
    EGL_FAIL(list_find(&g_surfs, surface) < 0, EGL_BAD_SURFACE, EGL_FALSE);
    EGL_RET(EGL_SUCCESS, EGL_TRUE);
}

EGLBoolean eglSwapInterval(EGLDisplay d, EGLint interval) { (void)interval; DPY(EGL_FALSE); EGL_RET(EGL_SUCCESS, EGL_TRUE); }
EGLBoolean eglReleaseThread(void) { eglMakeCurrent(THE_DISPLAY, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT); return EGL_TRUE; }
EGLBoolean eglWaitClient(void) { return EGL_TRUE; }
EGLBoolean eglWaitGL(void) { return EGL_TRUE; }
EGLBoolean eglWaitNative(EGLint engine) { (void)engine; return EGL_TRUE; }
EGLBoolean eglCopyBuffers(EGLDisplay d, EGLSurface s, EGLNativePixmapType t)
{ (void)s; (void)t; DPY(EGL_FALSE); EGL_RET(EGL_BAD_NATIVE_PIXMAP, EGL_FALSE); }
EGLSurface eglCreateWindowSurface(EGLDisplay d, EGLConfig k, EGLNativeWindowType w, const EGLint *a)
{ (void)k; (void)w; (void)a; DPY(EGL_NO_SURFACE); EGL_RET(EGL_BAD_NATIVE_WINDOW, EGL_NO_SURFACE); }
EGLSurface eglCreatePixmapSurface(EGLDisplay d, EGLConfig k, EGLNativePixmapType p, const EGLint *a)
{ (void)k; (void)p; (void)a; DPY(EGL_NO_SURFACE); EGL_RET(EGL_BAD_NATIVE_PIXMAP, EGL_NO_SURFACE); }
void (*eglGetProcAddress(const char *name))(void) { (void)name; return NULL; }

/* =========================================================================
 * Errors and queries
 * ========================================================================= */
VGErrorCode vgGetError(void)
{
    CTX(VG_NO_CONTEXT_ERROR);
    VGErrorCode e = c->error;
    c->error = VG_NO_ERROR;
    return e;
}

void vgFlush(void)  { }                         /* every call completes before it returns */
void vgFinish(void) { }

const VGubyte *vgGetString(VGStringID name)
{
    CTX(NULL);
    switch (name) {
    case VG_VENDOR:     return (const VGubyte *)"cmodel";
    case VG_RENDERER:   return (const VGubyte *)"VG cmodel";
    case VG_VERSION:    return (const VGubyte *)"1.1";
    case VG_EXTENSIONS: return (const VGubyte *)"";
    default: return NULL;
    }
}

VGHardwareQueryResult vgHardwareQuery(VGHardwareQueryType key, VGint setting)
{
    CTX(VG_HARDWARE_UNACCELERATED);
    int ok = key == VG_IMAGE_FORMAT_QUERY ? vgi_format_ok(setting) :
             key == VG_PATH_DATATYPE_QUERY && setting >= VG_PATH_DATATYPE_S_8 && setting <= VG_PATH_DATATYPE_F;
    FAIL(!ok, ILLEGAL, VG_HARDWARE_UNACCELERATED);
    return VG_HARDWARE_ACCELERATED;
}

/* =========================================================================
 * Parameter conversion
 * ========================================================================= */
static int f2i(float v)                         /* floor, saturating */
{
    double d = floor(v);
    return d != d ? 0 : d > INT32_MAX ? INT32_MAX : d < INT32_MIN ? INT32_MIN : (int)d;
}

static int   arg_i(const void *v, int floats, int i) { return floats ? f2i(((const VGfloat *)v)[i]) : ((const VGint *)v)[i]; }
static float arg_f(const void *v, int floats, int i) { return floats ? ((const VGfloat *)v)[i] : (float)((const VGint *)v)[i]; }

/* A queried value: n numbers, floats at f or ints at i. */
typedef struct { int n; const float *f; const VGint *i; VGint tmp; float ftmp; } val_t;

static void put_vals(ctx_t *c, const val_t *q, int count, void *out, int floats)
{
    FAIL(count > q->n, ILLEGAL, );
    for (int k = 0; k < count; k++) {
        if (floats) ((VGfloat *)out)[k] = q->f ? q->f[k] : (float)q->i[k];
        else        ((VGint *)out)[k] = q->f ? f2i(q->f[k]) : q->i[k];
    }
}

/* =========================================================================
 * Context parameters
 * ========================================================================= */
static int is_vector(VGint t)
{
    return t == VG_SCISSOR_RECTS || t == VG_STROKE_DASH_PATTERN || t == VG_TILE_FILL_COLOR || t == VG_CLEAR_COLOR;
}

/* Integer parameters and their range.  BOOL: any value, stored as 0 or 1. */
enum { RANGE, BOOL, ANY };
static VGint *ctx_int(ctx_t *c, VGint type, int *kind, int *lo, int *hi)
{
    static const struct { VGint type; int kind, lo, hi; size_t off; } t[] = {
        { VG_MATRIX_MODE, RANGE, VG_MATRIX_PATH_USER_TO_SURFACE, VG_MATRIX_GLYPH_USER_TO_SURFACE, offsetof(ctx_t, matrix_mode) },
        { VG_FILL_RULE, RANGE, VG_EVEN_ODD, VG_NON_ZERO, offsetof(ctx_t, fill_rule) },
        { VG_IMAGE_QUALITY, RANGE, VG_IMAGE_QUALITY_NONANTIALIASED, VG_IMAGE_QUALITY_BETTER, offsetof(ctx_t, image_quality) },
        { VG_RENDERING_QUALITY, RANGE, VG_RENDERING_QUALITY_NONANTIALIASED, VG_RENDERING_QUALITY_BETTER, offsetof(ctx_t, rendering_quality) },
        { VG_BLEND_MODE, RANGE, VG_BLEND_SRC, VG_BLEND_ADDITIVE, offsetof(ctx_t, blend_mode) },
        { VG_IMAGE_MODE, RANGE, VG_DRAW_IMAGE_NORMAL, VG_DRAW_IMAGE_STENCIL, offsetof(ctx_t, image_mode) },
        { VG_STROKE_CAP_STYLE, RANGE, VG_CAP_BUTT, VG_CAP_SQUARE, offsetof(ctx_t, cap_style) },
        { VG_STROKE_JOIN_STYLE, RANGE, VG_JOIN_MITER, VG_JOIN_BEVEL, offsetof(ctx_t, join_style) },
        { VG_PIXEL_LAYOUT, RANGE, VG_PIXEL_LAYOUT_UNKNOWN, VG_PIXEL_LAYOUT_BGR_HORIZONTAL, offsetof(ctx_t, pixel_layout) },
        { VG_COLOR_TRANSFORM, BOOL, 0, 0, offsetof(ctx_t, color_transform) },
        { VG_STROKE_DASH_PHASE_RESET, BOOL, 0, 0, offsetof(ctx_t, dash_phase_reset) },
        { VG_MASKING, BOOL, 0, 0, offsetof(ctx_t, masking) },
        { VG_SCISSORING, BOOL, 0, 0, offsetof(ctx_t, scissoring) },
        { VG_FILTER_FORMAT_LINEAR, BOOL, 0, 0, offsetof(ctx_t, filter_linear) },
        { VG_FILTER_FORMAT_PREMULTIPLIED, BOOL, 0, 0, offsetof(ctx_t, filter_premult) },
        { VG_FILTER_CHANNEL_MASK, ANY, 0, 0, offsetof(ctx_t, filter_mask) },
    };
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++)
        if (t[i].type == type) {
            *kind = t[i].kind; *lo = t[i].lo; *hi = t[i].hi;
            return (VGint *)(void *)((char *)c + t[i].off);
        }
    return NULL;
}

/* Float parameters with a fixed number of components. */
static float *ctx_float(ctx_t *c, VGint type, int *n)
{
    switch (type) {
    case VG_STROKE_LINE_WIDTH:      *n = 1; return &c->line_width;
    case VG_STROKE_MITER_LIMIT:     *n = 1; return &c->miter_limit;
    case VG_STROKE_DASH_PHASE:      *n = 1; return &c->dash_phase;
    case VG_COLOR_TRANSFORM_VALUES: *n = 8; return c->xform;
    case VG_TILE_FILL_COLOR:        *n = 4; return c->tile_fill;
    case VG_CLEAR_COLOR:            *n = 4; return c->clear_color;
    case VG_GLYPH_ORIGIN:           *n = 2; return c->glyph_origin;
    default: return NULL;
    }
}

static int query(ctx_t *c, VGint type, val_t *q)
{
    int kind, lo, hi;
    *q = (val_t){ .n = 1 };
    if ((q->i = ctx_int(c, type, &kind, &lo, &hi)) || (q->f = ctx_float(c, type, &q->n))) return 1;
    q->i = &q->tmp;
    switch (type) {
    case VG_SCISSOR_RECTS:              q->i = c->scissor; q->n = c->n_scissor * 4; break;
    case VG_STROKE_DASH_PATTERN:        q->f = c->dash; q->n = c->n_dash; break;
    case VG_SCREEN_LAYOUT:              q->tmp = VG_PIXEL_LAYOUT_UNKNOWN; break;
    case VG_MAX_SCISSOR_RECTS:          q->tmp = MAX_SCISSOR_RECTS; break;
    case VG_MAX_DASH_COUNT:             q->tmp = MAX_DASH; break;
    case VG_MAX_KERNEL_SIZE:
    case VG_MAX_SEPARABLE_KERNEL_SIZE:  q->tmp = MAX_KERNEL; break;
    case VG_MAX_COLOR_RAMP_STOPS:       q->tmp = MAX_STOPS; break;
    case VG_MAX_IMAGE_WIDTH:
    case VG_MAX_IMAGE_HEIGHT:           q->tmp = MAX_IMAGE_DIM; break;
    case VG_MAX_IMAGE_PIXELS:           q->tmp = MAX_IMAGE_DIM * MAX_IMAGE_DIM; break;
    case VG_MAX_IMAGE_BYTES:            q->tmp = MAX_IMAGE_DIM * MAX_IMAGE_DIM * 4; break;
    case VG_MAX_FLOAT:                  q->ftmp = FLT_MAX; q->f = &q->ftmp; break;
    case VG_MAX_GAUSSIAN_STD_DEVIATION: q->ftmp = MAX_GAUSS_STD; q->f = &q->ftmp; break;
    default: return 0;
    }
    return 1;
}

static void set_vals(ctx_t *c, VGint type, int count, const void *v, int floats)
{
    int kind, lo, hi, n;
    VGint *ip = ctx_int(c, type, &kind, &lo, &hi);
    float *fp = ip ? NULL : ctx_float(c, type, &n);
    val_t q;
    if (ip) {
        FAIL(count != 1, ILLEGAL, );
        int x = arg_i(v, floats, 0);
        FAIL(kind == RANGE && (x < lo || x > hi), ILLEGAL, );
        *ip = kind == BOOL ? x != 0 : x;
    } else if (fp) {
        FAIL(count != n, ILLEGAL, );
        for (int i = 0; i < n; i++) fp[i] = arg_f(v, floats, i);
    } else if (type == VG_SCISSOR_RECTS) {
        FAIL(count & 3, ILLEGAL, );
        c->n_scissor = (count < MAX_SCISSOR_RECTS * 4 ? count : MAX_SCISSOR_RECTS * 4) / 4;
        for (int i = 0; i < c->n_scissor * 4; i++) c->scissor[i] = arg_i(v, floats, i);
    } else if (type == VG_STROKE_DASH_PATTERN) {
        c->n_dash = count < MAX_DASH ? count : MAX_DASH;
        for (int i = 0; i < c->n_dash; i++) c->dash[i] = arg_f(v, floats, i);
    } else {
        FAIL(!query(c, type, &q) || count != 1, ILLEGAL, );     /* read-only: no effect */
    }
}

void vgSetf(VGParamType type, VGfloat v) { CTX(); FAIL(is_vector(type), ILLEGAL, ); set_vals(c, type, 1, &v, 1); }
void vgSeti(VGParamType type, VGint v)   { CTX(); FAIL(is_vector(type), ILLEGAL, ); set_vals(c, type, 1, &v, 0); }

void vgSetfv(VGParamType type, VGint count, const VGfloat *v)
{
    CTX();
    FAIL(count < 0 || (!v && count > 0) || !ALIGNED(v, 4), ILLEGAL, );
    set_vals(c, type, count, v, 1);
}

void vgSetiv(VGParamType type, VGint count, const VGint *v)
{
    CTX();
    FAIL(count < 0 || (!v && count > 0) || !ALIGNED(v, 4), ILLEGAL, );
    set_vals(c, type, count, v, 0);
}

static void get_vals(ctx_t *c, VGint type, int count, void *v, int floats)
{
    val_t q;
    FAIL(!query(c, type, &q), ILLEGAL, );
    put_vals(c, &q, count, v, floats);
}

VGfloat vgGetf(VGParamType type) { VGfloat v = 0.f; CTX(v); FAIL(is_vector(type), ILLEGAL, v); get_vals(c, type, 1, &v, 1); return v; }
VGint   vgGeti(VGParamType type) { VGint v = 0;     CTX(v); FAIL(is_vector(type), ILLEGAL, v); get_vals(c, type, 1, &v, 0); return v; }
void vgGetfv(VGParamType type, VGint count, VGfloat *v) { CTX(); FAIL(count <= 0 || !v || !ALIGNED(v, 4), ILLEGAL, ); get_vals(c, type, count, v, 1); }
void vgGetiv(VGParamType type, VGint count, VGint *v)   { CTX(); FAIL(count <= 0 || !v || !ALIGNED(v, 4), ILLEGAL, ); get_vals(c, type, count, v, 0); }

VGint vgGetVectorSize(VGParamType type)
{
    val_t q;
    CTX(0);
    FAIL(!query(c, type, &q), ILLEGAL, 0);
    return q.n;
}

/* =========================================================================
 * Object parameters
 * ========================================================================= */
static void set_ramp(paint_t *p, int count, const void *v, int floats)
{
    static const float dflt[2][5] = { { 0, 0, 0, 0, 1 }, { 1, 1, 1, 1, 1 } };
    float prev = -FLT_MAX;
    int valid = 1, n = 0;
    p->n_in = count / 5 < MAX_STOPS ? count / 5 : MAX_STOPS;
    for (int i = 0; i < p->n_in; i++) {
        float *s = p->in_stop[i];
        for (int k = 0; k < 5; k++) s[k] = arg_f(v, floats, i * 5 + k);
        if (s[0] < prev) valid = 0;             /* decreasing: the whole ramp is ignored */
        if (s[0] >= 0.f && s[0] <= 1.f) {
            for (int rep = !n && s[0] > 0.f; rep >= 0; rep--, n++) {    /* repeat the first stop at 0 */
                vgi_color_t q = { s[1], s[2], s[3], s[4], 0 };
                vgi_clamp(&q);
                float t[5] = { rep ? 0.f : s[0], q.r, q.g, q.b, q.a };
                memcpy(p->stop[n], t, sizeof t);
            }
        }
        prev = s[0];
    }
    if (n && p->stop[n - 1][0] < 1.f) { memcpy(p->stop[n], p->stop[n - 1], sizeof p->stop[0]); p->stop[n++][0] = 1.f; }
    if (!valid || !n) { memcpy(p->stop, dflt, sizeof dflt); n = 2; }
    p->n_stop = n;
}

static void set_floats(float *in, float *use, int n, const void *v, int floats)
{
    for (int i = 0; i < n; i++) { in[i] = arg_f(v, floats, i); use[i] = vgp_input(in[i]); }
}

static void set_paint(ctx_t *c, paint_t *p, VGint type, int count, const void *v, int floats)
{
    int x = count ? arg_i(v, floats, 0) : 0;
#define ENUM(field, lo, hi) FAIL(count != 1 || x < (int)(lo) || x > (int)(hi), ILLEGAL, ); p->field = x; break
    switch (type) {
    case VG_PAINT_TYPE:                   ENUM(type, VG_PAINT_TYPE_COLOR, VG_PAINT_TYPE_PATTERN);
    case VG_PAINT_COLOR_RAMP_SPREAD_MODE: ENUM(spread, VG_COLOR_RAMP_SPREAD_PAD, VG_COLOR_RAMP_SPREAD_REFLECT);
    case VG_PAINT_PATTERN_TILING_MODE:    ENUM(tiling, VG_TILE_FILL, VG_TILE_REFLECT);
    case VG_PAINT_COLOR_RAMP_PREMULTIPLIED: FAIL(count != 1, ILLEGAL, ); p->premult = x != 0; break;
    case VG_PAINT_COLOR:           FAIL(count != 4, ILLEGAL, ); set_floats(p->in_color, p->color, 4, v, floats); break;
    case VG_PAINT_LINEAR_GRADIENT: FAIL(count != 4, ILLEGAL, ); set_floats(p->in_lin, p->lin, 4, v, floats); break;
    case VG_PAINT_RADIAL_GRADIENT: FAIL(count != 5, ILLEGAL, ); set_floats(p->in_rad, p->rad, 5, v, floats); break;
    case VG_PAINT_COLOR_RAMP_STOPS: FAIL(count % 5, ILLEGAL, ); set_ramp(p, count, v, floats); break;
    default: set_err(c, ILLEGAL); break;
    }
#undef ENUM
}

static int obj_query(const void *o, int kind, VGint type, val_t *q)
{
    *q = (val_t){ .n = 1 };
    q->i = &q->tmp;
#define I(x) q->tmp = (VGint)(x); return 1
#define F(x, k) q->f = (x); q->n = (k); return 1
    if (kind == O_IMAGE) {
        const vgi_image_t *im = o;
        switch (type) {
        case VG_IMAGE_FORMAT: I(im->d.format);
        case VG_IMAGE_WIDTH:  I(im->w);
        case VG_IMAGE_HEIGHT: I(im->h);
        }
    } else if (kind == O_PATH) {
        const vgp_path_t *p = o;
        switch (type) {
        case VG_PATH_FORMAT:       I(VG_PATH_FORMAT_STANDARD);
        case VG_PATH_DATATYPE:     I(p->type);
        case VG_PATH_SCALE:        F(&p->scale, 1);
        case VG_PATH_BIAS:         F(&p->bias, 1);
        case VG_PATH_NUM_SEGMENTS: I(p->nseg);
        case VG_PATH_NUM_COORDS:   I(p->ncoord);
        }
    } else if (kind == O_FONT) {
        if (type == VG_FONT_NUM_GLYPHS) { I(((const font_t *)o)->n); }
    } else if (kind == O_PAINT) {
        const paint_t *p = o;
        switch (type) {
        case VG_PAINT_TYPE:                     I(p->type);
        case VG_PAINT_COLOR_RAMP_SPREAD_MODE:   I(p->spread);
        case VG_PAINT_COLOR_RAMP_PREMULTIPLIED: I(p->premult);
        case VG_PAINT_PATTERN_TILING_MODE:      I(p->tiling);
        case VG_PAINT_COLOR:                    F(p->in_color, 4);
        case VG_PAINT_LINEAR_GRADIENT:          F(p->in_lin, 4);
        case VG_PAINT_RADIAL_GRADIENT:          F(p->in_rad, 5);
        case VG_PAINT_COLOR_RAMP_STOPS:         F(p->in_stop[0], p->n_in * 5);
        }
    }
#undef I
#undef F
    return 0;
}

static int obj_kind(const ctx_t *c, VGHandle h)
{
    for (int k = 0; k < O_KINDS; k++) if (obj(c, k, h)) return k;
    return -1;
}

static int paint_vector(VGint t)
{
    return t == VG_PAINT_COLOR || t == VG_PAINT_COLOR_RAMP_STOPS || t == VG_PAINT_LINEAR_GRADIENT || t == VG_PAINT_RADIAL_GRADIENT;
}

static void obj_set(VGHandle h, VGint type, int count, const void *v, int floats, int scalar)
{
    CTX();
    FAIL(count < 0 || (!v && count > 0) || !ALIGNED(v, 4), ILLEGAL, );
    int k = obj_kind(c, h);
    val_t q;
    FAIL(k < 0, VG_BAD_HANDLE_ERROR, );
    FAIL(scalar && paint_vector(type), ILLEGAL, );
    if (k == O_PAINT) set_paint(c, (paint_t *)h, type, count, v, floats);
    else FAIL(!obj_query((void *)h, k, type, &q), ILLEGAL, );   /* read-only: no effect */
}

static void obj_get(VGHandle h, VGint type, int count, void *v, int floats, int scalar)
{
    CTX();
    FAIL(count <= 0 || !v || !ALIGNED(v, 4) || (scalar && paint_vector(type)), ILLEGAL, );
    int k = obj_kind(c, h);
    val_t q;
    FAIL(k < 0 || k == O_MASK, VG_BAD_HANDLE_ERROR, );
    FAIL(!obj_query((void *)h, k, type, &q), ILLEGAL, );
    put_vals(c, &q, count, v, floats);
}

void vgSetParameterf(VGHandle h, VGint type, VGfloat v) { obj_set(h, type, 1, &v, 1, 1); }
void vgSetParameteri(VGHandle h, VGint type, VGint v)   { obj_set(h, type, 1, &v, 0, 1); }
void vgSetParameterfv(VGHandle h, VGint type, VGint n, const VGfloat *v) { obj_set(h, type, n, v, 1, 0); }
void vgSetParameteriv(VGHandle h, VGint type, VGint n, const VGint *v)   { obj_set(h, type, n, v, 0, 0); }
VGfloat vgGetParameterf(VGHandle h, VGint type) { VGfloat v = 0.f; obj_get(h, type, 1, &v, 1, 1); return v; }
VGint   vgGetParameteri(VGHandle h, VGint type) { VGint v = 0;     obj_get(h, type, 1, &v, 0, 1); return v; }
void vgGetParameterfv(VGHandle h, VGint type, VGint n, VGfloat *v) { obj_get(h, type, n, v, 1, 0); }
void vgGetParameteriv(VGHandle h, VGint type, VGint n, VGint *v)   { obj_get(h, type, n, v, 0, 0); }

VGint vgGetParameterVectorSize(VGHandle h, VGint type)
{
    CTX(0);
    int k = obj_kind(c, h);
    val_t q;
    FAIL(k < 0 || k == O_MASK, VG_BAD_HANDLE_ERROR, 0);
    FAIL(!obj_query((void *)h, k, type, &q), ILLEGAL, 0);
    return q.n;
}

/* =========================================================================
 * Matrices
 * ========================================================================= */
static float *cur_matrix(ctx_t *c)
{
    switch (c->matrix_mode) {
    case VG_MATRIX_PATH_USER_TO_SURFACE:  return c->m_path;
    case VG_MATRIX_IMAGE_USER_TO_SURFACE: return c->m_image;
    case VG_MATRIX_FILL_PAINT_TO_USER:    return c->m_fill;
    case VG_MATRIX_STROKE_PAINT_TO_USER:  return c->m_stroke;
    default:                              return c->m_glyph;
    }
}

/* Only the image matrix may be projective. */
static void mult(ctx_t *c, const float n[9])
{
    float *m = cur_matrix(c);
    m_mul(m, m, n);
    if (c->matrix_mode != VG_MATRIX_IMAGE_USER_TO_SURFACE) m_affine(m);
}

static void get_matrix_arg(const ctx_t *c, float *d, const VGfloat *m)
{
    for (int i = 0; i < 9; i++) d[i] = vgp_input(m[i]);
    if (c->matrix_mode != VG_MATRIX_IMAGE_USER_TO_SURFACE) m_affine(d);
}

void vgLoadIdentity(void) { CTX(); m_id(cur_matrix(c)); }
void vgLoadMatrix(const VGfloat *m) { CTX(); FAIL(!m || !ALIGNED(m, 4), ILLEGAL, ); get_matrix_arg(c, cur_matrix(c), m); }
void vgGetMatrix(VGfloat *m) { CTX(); FAIL(!m || !ALIGNED(m, 4), ILLEGAL, ); memcpy(m, cur_matrix(c), 9 * sizeof *m); }

void vgMultMatrix(const VGfloat *m)
{
    CTX();
    FAIL(!m || !ALIGNED(m, 4), ILLEGAL, );
    float n[9];
    get_matrix_arg(c, n, m);
    mult(c, n);
}

void vgTranslate(VGfloat x, VGfloat y) { CTX(); float n[9] = { 1, 0, 0, 0, 1, 0, vgp_input(x), vgp_input(y), 1 }; mult(c, n); }
void vgScale(VGfloat x, VGfloat y)     { CTX(); float n[9] = { vgp_input(x), 0, 0, 0, vgp_input(y), 0, 0, 0, 1 }; mult(c, n); }
void vgShear(VGfloat x, VGfloat y)     { CTX(); float n[9] = { 1, vgp_input(y), 0, vgp_input(x), 1, 0, 0, 0, 1 }; mult(c, n); }

void vgRotate(VGfloat angle)
{
    CTX();
    float a = vgp_input(angle) * PI_F / 180.0f, k = (float)cos(a), s = (float)sin(a);
    float n[9] = { k, s, 0, -s, k, 0, 0, 0, 1 };
    mult(c, n);
}

/* =========================================================================
 * Programming the core
 * ========================================================================= */
static void wr(void *cm, uint32_t reg, uint32_t v) { vg_cmodel_reg_write(cm, reg, v); }
static void wrf(vg_cmodel_t cm, uint32_t reg, float f) { vg_setup_f(wr, cm, reg, f); }

static void prog_matrix(vg_cmodel_t cm, const float *m)
{
    static const uint16_t reg[6] = { VG_REG_MATRIX_SX, VG_REG_MATRIX_SHX, VG_REG_MATRIX_TX,
                                     VG_REG_MATRIX_SHY, VG_REG_MATRIX_SY, VG_REG_MATRIX_TY };
    static const uint8_t at[6] = { 0, 3, 6, 1, 4, 7 };
    static const float id[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    if (!m) m = id;
    for (int i = 0; i < 6; i++) wrf(cm, reg[i], m[at[i]]);
}

/* Render target and mask.  A NULL mask turns masking off. */
static void prog_target(const ctx_t *c, vg_cmodel_t cm, const vgi_surface_t *t, const vgi_surface_t *mask)
{
    uint32_t bits, shift;
    vgi_desc_regs(&t->img->d, &bits, &shift);
    wr(cm, VG_REG_SURF_WIDTH, (uint32_t)t->w);
    wr(cm, VG_REG_SURF_HEIGHT, (uint32_t)t->h);
    wr(cm, VG_REG_SURF_PIXBITS, bits);
    wr(cm, VG_REG_SURF_PIXSHIFT, shift);
    wr(cm, VG_REG_SURF_SAMPLES, (uint32_t)t->ns);
    vg_cmodel_set_surface_ptr(cm, (uint8_t *)vgi_image_row0(t->img) + t->img->ox * t->img->d.bpp / 8, t->img->stride);
    wr(cm, VG_REG_AA_SAMPLES, c->rendering_quality == VG_RENDERING_QUALITY_NONANTIALIASED ? VG_AA_NONE :
                              c->rendering_quality == VG_RENDERING_QUALITY_FASTER ? VG_AA_4X : VG_AA_8X);
    wr(cm, VG_REG_MASK_EN, mask != NULL);
    if (mask) {
        wr(cm, VG_REG_MASK_BITS, (uint32_t)mask->img->d.bpp);
        vg_cmodel_set_mask_ptr(cm, vgi_image_row0(mask->img), mask->img->stride);
    }
}

/* Bind an image to a texture unit.  m: surface to image.  0: out of memory. */
static int prog_texture(const ctx_t *c, vg_cmodel_t cm, int u, vgi_image_t *im, const float *m, VGint tiling)
{
    unsigned q = im->quality & (unsigned)c->image_quality;
    int mode = q & VG_IMAGE_QUALITY_BETTER ? 2 : q & VG_IMAGE_QUALITY_FASTER ? 1 : 0, n = 0;
    uint32_t bits, shift;
    if (mode == 2) {
        if (!vgi_image_mips(im)) return 0;
        n = im->nmip < VG_MAX_MIP - 1 ? im->nmip : VG_MAX_MIP - 1;
    }
    vgi_desc_regs(&im->d, &bits, &shift);
    wr(cm, VG_REG_TEX(u, VG_TEX_PIXBITS), bits);
    wr(cm, VG_REG_TEX(u, VG_TEX_PIXSHIFT), shift);
    wr(cm, VG_REG_TEX(u, VG_TEX_ORG_X), (uint32_t)im->ox);
    wr(cm, VG_REG_TEX(u, VG_TEX_TILING), (uint32_t)(tiling - VG_TILE_FILL));
    wr(cm, VG_REG_TEX(u, VG_TEX_QUALITY), (uint32_t)mode);
    wr(cm, VG_REG_TEX(u, VG_TEX_LEVELS), (uint32_t)(1 + n));
    for (int i = 0; i < 9; i++) wrf(cm, VG_REG_TEX(u, VG_TEX_MATRIX(i)), m[i % 3 * 3 + i / 3]);
    wr(cm, VG_REG_TEX(u, VG_TEX_PROJ), !m_is_affine(m));
    for (int i = 0; i < 4; i++) wrf(cm, VG_REG_TEX(u, VG_TEX_FILL(i)), vgp_input(c->tile_fill[i]));
    for (int l = 0; l <= n; l++) {
        const vgi_image_t *k = l ? im->mip[l - 1] : im;
        vg_cmodel_set_tex_level(cm, u, l, vgi_image_row0(k), k->stride, (uint32_t)k->w, (uint32_t)k->h);
    }
    return 1;
}

/* m: surface to paint, affine.  A NULL paint is opaque black. */
static int prog_paint(const ctx_t *c, vg_cmodel_t cm, const paint_t *p, const float *m)
{
    static const float black[4] = { 0, 0, 0, 1 };
    const float *col = p ? p->color : black;
    VGint type = p ? p->type : VG_PAINT_TYPE_COLOR;
    float a[6];
    if (m) { a[0] = m[0]; a[1] = m[3]; a[2] = m[6]; a[3] = m[1]; a[4] = m[4]; a[5] = m[7]; }
    if (type == VG_PAINT_TYPE_PATTERN && p->pattern) {
        wr(cm, VG_REG_GRAD_TYPE, VG_GRAD_PATTERN);
        return prog_texture(c, cm, VG_TEX_PATTERN, p->pattern, m, p->tiling);
    }
    if (type == VG_PAINT_TYPE_LINEAR_GRADIENT || type == VG_PAINT_TYPE_RADIAL_GRADIENT) {
        if (type == VG_PAINT_TYPE_LINEAR_GRADIENT) vg_setup_linear(wr, cm, a, p->lin[0], p->lin[1], p->lin[2], p->lin[3]);
        else vg_setup_radial(wr, cm, a, p->rad[0], p->rad[1], p->rad[2], p->rad[3], p->rad[4]);
        wr(cm, VG_REG_GRAD_SPREAD, (uint32_t)(p->spread - VG_COLOR_RAMP_SPREAD_PAD));
        wr(cm, VG_REG_RAMP_PREMULT, (uint32_t)p->premult);
        wr(cm, VG_REG_CRAMP_COUNT, (uint32_t)p->n_stop);
        for (int i = 0; i < p->n_stop; i++)
            for (int k = 0; k < 5; k++) wrf(cm, VG_REG_RAMP_STOP(i, k), p->stop[i][k]);
        return 1;
    }
    wr(cm, VG_REG_GRAD_TYPE, VG_GRAD_NONE);
    for (int i = 0; i < 4; i++) wrf(cm, VG_REG_FILL_COLOR_R_F + 4 * (uint32_t)i, col[i]);
    return 1;
}

static void prog_blend(const ctx_t *c, vg_cmodel_t cm, VGint mode, int xform)
{
    wr(cm, VG_REG_BLEND_MODE, (uint32_t)(mode - VG_BLEND_SRC));
    wr(cm, VG_REG_COLOR_XFORM_EN, (uint32_t)xform);
    for (int i = 0; xform && i < 8; i++) {
        float lim = i < 4 ? 127.f : 1.f, v = vgp_input(c->xform[i]);
        wrf(cm, VG_REG_COLOR_XFORM_0 + 4 * (uint32_t)i, v < -lim ? -lim : v > lim ? lim : v);
    }
}

/* ---- scissor ------------------------------------------------------------ */

typedef struct { VGint *r; int n, on; } scis_t;

static int cmp_int(const void *a, const void *b) { VGint x = *(const VGint *)a, y = *(const VGint *)b; return (x > y) - (x < y); }

/* The core holds VG_MAX_SCISSOR rectangles.  A longer list is replaced by
 * rectangles that do not overlap, so that they can be drawn a batch at a time
 * without touching a pixel twice. */
static int scissor_list(const ctx_t *c, int W, int H, scis_t *s)
{
    s->on = c->scissoring; s->n = c->scissoring ? c->n_scissor : 0; s->r = NULL;
    if (!s->n) return 1;
    VGint q[MAX_SCISSOR_RECTS][4], ys[MAX_SCISSOR_RECTS * 2], (*x)[2];
    int n = 0, ny = 0, cap = MAX_SCISSOR_RECTS;
    for (int i = 0; i < s->n; i++) {            /* clip, x1/y1 exclusive */
        const VGint *r = c->scissor + 4 * i;
        if (r[2] <= 0 || r[3] <= 0) continue;
        long long x1 = (long long)r[0] + r[2], y1 = (long long)r[1] + r[3];
        q[n][0] = r[0] > 0 ? r[0] : 0; q[n][1] = r[1] > 0 ? r[1] : 0;
        q[n][2] = x1 < W ? (int)x1 : W; q[n][3] = y1 < H ? (int)y1 : H;
        if (q[n][0] >= q[n][2] || q[n][1] >= q[n][3]) continue;
        ys[ny++] = q[n][1]; ys[ny++] = q[n][3]; n++;
    }
    s->n = 0;
    s->r = malloc(sizeof(VGint) * 4 * (size_t)cap);
    if (!s->r) return 0;
    if (n <= VG_MAX_SCISSOR) {
        for (; s->n < n; s->n++) {
            VGint *d = s->r + 4 * s->n;
            d[0] = q[s->n][0]; d[1] = q[s->n][1]; d[2] = q[s->n][2] - d[0]; d[3] = q[s->n][3] - d[1];
        }
        return 1;
    }
    x = malloc(sizeof *x * (size_t)n);
    if (!x) return 0;
    qsort(ys, (size_t)ny, sizeof ys[0], cmp_int);
    for (int b = 0; b + 1 < ny; b++) {          /* bands between edges, merged spans in each */
        int k = 0;
        if (ys[b] == ys[b + 1]) continue;
        for (int i = 0; i < n; i++)
            if (q[i][1] <= ys[b] && q[i][3] >= ys[b + 1]) { x[k][0] = q[i][0]; x[k++][1] = q[i][2]; }
        qsort(x, (size_t)k, sizeof *x, cmp_int);
        for (int i = 0; i < k;) {
            int a = x[i][0], e = x[i][1];
            for (i++; i < k && x[i][0] <= e; i++) if (x[i][1] > e) e = x[i][1];
            if (s->n == cap) {
                VGint *t = realloc(s->r, sizeof(VGint) * 4 * (size_t)(cap *= 2));
                if (!t) { free(x); return 0; }
                s->r = t;
            }
            VGint *d = s->r + 4 * s->n++;
            d[0] = a; d[1] = ys[b]; d[2] = e - a; d[3] = ys[b + 1] - ys[b];
        }
    }
    free(x);
    return 1;
}

/* Run a command stream.  via_cov: collect sample masks first, then paint once. */
static int run(const ctx_t *c, vg_cmodel_t cm, const vgi_surface_t *t, const vgp_stream_t *st, int via_cov)
{
    scis_t s;
    int ok = scissor_list(c, t->w, t->h, &s) && !st->oom;
    vg_cmodel_set_path_ptr(cm, st->w, (uint32_t)(st->n * 4));
    wr(cm, VG_REG_SCISSOR_EN, (uint32_t)s.on);
    wr(cm, VG_REG_RASTER_SINK, (uint32_t)via_cov);
    for (int i = 0; ok && (i < s.n || (!i && !s.on)); i += VG_MAX_SCISSOR) {
        int n = s.n - i < VG_MAX_SCISSOR ? s.n - i : VG_MAX_SCISSOR;
        wr(cm, VG_REG_SCISSOR_COUNT, (uint32_t)n);
        for (int k = 0; k < n * 4; k++) wr(cm, VG_REG_SCISSOR_RECT(k / 4, k % 4), (uint32_t)s.r[i * 4 + k]);
        wr(cm, VG_REG_CTRL, VG_CTRL_START);
        if (vg_cmodel_reg_read(cm, VG_REG_STATUS) & VG_STATUS_ERROR) ok = 0;
        if (via_cov) wr(cm, VG_REG_COV_RESOLVE, 1);
    }
    free(s.r);
    return ok;
}

/* ---- draws -------------------------------------------------------------- */

static int run_fill(const ctx_t *c, vg_cmodel_t cm, const vgi_surface_t *t, const vgp_path_t *p, const float *m)
{
    vgp_stream_t st = { 0 };
    float um[9];
    int e, ok = vgp_fill_stream(p, &st, &e);
    for (int i = 0; i < 9; i++) um[i] = i < 6 ? ldexpf(m[i], e) : m[i];
    prog_matrix(cm, um);
    wr(cm, VG_REG_FILL_RULE, c->fill_rule == VG_EVEN_ODD ? VG_REG_FILL_EVEN_ODD : VG_REG_FILL_NON_ZERO);
    ok = ok && run(c, cm, t, &st, 0);
    free(st.w);
    return ok;
}

static int run_stroke(const ctx_t *c, vg_cmodel_t cm, const vgi_surface_t *t, const vgp_path_t *p, const float *m)
{
    float dash[MAX_DASH];
    vgp_stream_t st = { 0 };
    for (int i = 0; i < c->n_dash; i++) dash[i] = vgp_input(c->dash[i]);
    vgp_stroke_t k = { vgp_input(c->line_width), vgp_input(c->miter_limit), vgp_input(c->dash_phase), c->dash_phase_reset,
                       (VGCapStyle)c->cap_style, (VGJoinStyle)c->join_style, dash, c->n_dash };
    int ok = vgp_stroke_stream(p, m, &k, &st);
    prog_matrix(cm, NULL);                      /* already in surface space */
    wr(cm, VG_REG_FILL_RULE, VG_REG_FILL_NON_ZERO);
    ok = ok && run(c, cm, t, &st, 1);
    free(st.w);
    return ok;
}

static const vgi_surface_t *draw_mask(const ctx_t *c)
{
    return c->masking && c->surf->mask.img ? &c->surf->mask : NULL;
}

/* 0: there is no surface to draw on. */
static int draw_path(ctx_t *c, const vgp_path_t *p, const float *user2surf, VGbitfield modes)
{
    if (!c->surf) return 0;
    vg_cmodel_t cm = c->surf->cm;
    float m[9], s2p[9];
    memcpy(m, user2surf, sizeof m);
    m_affine(m);
    prog_target(c, cm, &c->surf->color, draw_mask(c));
    prog_blend(c, cm, c->blend_mode, c->color_transform);
    wr(cm, VG_REG_IMAGE_EN, 0);
    for (int pass = 0; pass < 2; pass++) {
        if (!(modes & (pass ? VG_STROKE_PATH : VG_FILL_PATH)) || (pass && !(vgp_input(c->line_width) > 0.f))) continue;
        m_mul(s2p, m, pass ? c->m_stroke : c->m_fill);
        if (!m_invert(s2p)) continue;
        m_affine(s2p);
        int ok = prog_paint(c, cm, pass ? c->stroke : c->fill, s2p) &&
                 (pass ? run_stroke : run_fill)(c, cm, &c->surf->color, p, m);
        if (!ok) { set_err(c, VG_OUT_OF_MEMORY_ERROR); break; }
    }
    return 1;
}

/* 0: no surface, or a corner is behind the viewer. */
static int draw_image(ctx_t *c, vgi_image_t *im, const float *m)
{
    if (!c->surf) return 0;
    const float cx[4] = { 0, 0, (float)im->w, (float)im->w }, cy[4] = { 0, (float)im->h, (float)im->h, 0 };
    uint32_t w[13], *q = w;
    float s2i[9], s2p[9];
    for (int i = 0; i < 4; i++) {
        float z = m[2] * cx[i] + m[5] * cy[i] + m[8];
        if (!(z > 0.f)) return 0;
        float v[2] = { (m[0] * cx[i] + m[3] * cy[i] + m[6]) * (1.0f / z), (m[1] * cx[i] + m[4] * cy[i] + m[7]) * (1.0f / z) };
        *q++ = i ? VG_PATH_CMD_LINE_TO : VG_PATH_CMD_MOVE_TO;
        memcpy(q, v, 8);
        q += 2;
    }
    *q = VG_PATH_CMD_CLOSE_PATH;
    vg_cmodel_t cm = c->surf->cm;
    memcpy(s2i, m, sizeof s2i);
    m_mul(s2p, m, c->m_fill);
    if (!m_invert(s2i) || !m_invert(s2p)) return 1;
    int mode = m_is_affine(s2p) ? c->image_mode - VG_DRAW_IMAGE_NORMAL : 0;     /* paint needs an affine matrix */
    m_affine(s2p);
    prog_target(c, cm, &c->surf->color, draw_mask(c));
    prog_blend(c, cm, c->blend_mode, c->color_transform);
    prog_matrix(cm, NULL);
    wr(cm, VG_REG_FILL_RULE, VG_REG_FILL_EVEN_ODD);
    wr(cm, VG_REG_IMAGE_EN, 1);
    wr(cm, VG_REG_IMAGE_MODE, (uint32_t)mode);
    vgp_stream_t st = { w, 13, 13, 0 };
    int ok = prog_paint(c, cm, mode ? c->fill : NULL, s2p) &&
             prog_texture(c, cm, VG_TEX_IMAGE, im, s2i, VG_TILE_PAD) && run(c, cm, &c->surf->color, &st, 0);
    if (!ok) set_err(c, VG_OUT_OF_MEMORY_ERROR);
    return 1;
}

/* =========================================================================
 * Masks and clearing
 * ========================================================================= */
static vgi_scissor_t scissor_of(const ctx_t *c) { return (vgi_scissor_t){ c->scissor, c->scissoring ? c->n_scissor : -1 }; }

void vgMask(VGHandle mask, VGMaskOperation op, VGint x, VGint y, VGint w, VGint h)
{
    CTX();
    vgi_image_t *im = obj(c, O_IMAGE, mask);
    vgi_surface_t *layer = im ? NULL : obj(c, O_MASK, mask);
    int uses = op != VG_CLEAR_MASK && op != VG_FILL_MASK;
    FAIL(uses && !im && !layer, VG_BAD_HANDLE_ERROR, );
    FAIL(uses && im && image_busy(c, im), VG_IMAGE_IN_USE_ERROR, );
    FAIL(op < VG_CLEAR_MASK || op > VG_SUBTRACT_MASK || w <= 0 || h <= 0, ILLEGAL, );
    if (!c->surf) return;
    FAIL(layer && layer->ns != c->surf->color.ns, ILLEGAL, );
    if (c->surf->mask.img) vgi_mask(&c->surf->mask, im, layer, op, x, y, w, h);
}

void vgRenderToMask(VGPath path, VGbitfield modes, VGMaskOperation op)
{
    static const float zero[4] = { 0, 0, 0, 0 };
    CTX();
    const vgp_path_t *p = obj(c, O_PATH, path);
    FAIL(!p, VG_BAD_HANDLE_ERROR, );
    FAIL(!modes || (modes & ~(VGbitfield)ALL_MODES) || op < VG_CLEAR_MASK || op > VG_SUBTRACT_MASK, ILLEGAL, );
    if (!c->surf || !c->surf->mask.img) return;
    vgi_surface_t *mask = &c->surf->mask, t;
    if (op == VG_CLEAR_MASK || op == VG_FILL_MASK) { vgi_mask(mask, NULL, NULL, op, 0, 0, mask->w, mask->h); return; }
    vgi_desc_t d;
    vgi_format_desc(&d, VG_A_8);
    if (!vgi_surface_init(&t, &d, mask->w, mask->h, mask->ns)) { set_err(c, VG_OUT_OF_MEMORY_ERROR); return; }
    vg_cmodel_t cm = c->surf->cm;
    float m[9];
    memcpy(m, c->m_path, sizeof m);
    m_affine(m);
    prog_target(c, cm, &t, NULL);
    prog_blend(c, cm, VG_BLEND_SRC, 0);
    wr(cm, VG_REG_IMAGE_EN, 0);
    prog_paint(c, cm, NULL, NULL);
    for (int pass = 0; pass < 2; pass++) {
        if (!(modes & (pass ? VG_STROKE_PATH : VG_FILL_PATH)) || (pass && !(vgp_input(c->line_width) > 0.f))) continue;
        vgi_surface_clear(&t, zero, 0, 0, t.w, t.h, (vgi_scissor_t){ 0, -1 });
        if (!(pass ? run_stroke : run_fill)(c, cm, &t, p, m)) { set_err(c, VG_OUT_OF_MEMORY_ERROR); break; }
        vgi_mask(mask, NULL, &t, op, 0, 0, t.w, t.h);
    }
    vgi_surface_free(&t);
}

VGMaskLayer vgCreateMaskLayer(VGint w, VGint h)
{
    static const float one[4] = { 1, 1, 1, 1 };
    CTX(VG_INVALID_HANDLE);
    FAIL(w <= 0 || h <= 0 || w > MAX_IMAGE_DIM || h > MAX_IMAGE_DIM, ILLEGAL, VG_INVALID_HANDLE);
    if (!c->surf || !c->surf->mask.img) return VG_INVALID_HANDLE;
    vgi_desc_t d;
    vgi_format_desc(&d, VG_A_8);
    vgi_surface_t *s = calloc(1, sizeof *s);
    if (s && !vgi_surface_init(s, &d, w, h, c->surf->color.ns)) { free(s); s = NULL; }
    if (s) vgi_surface_clear(s, one, 0, 0, w, h, (vgi_scissor_t){ 0, -1 });
    return obj_new(c, O_MASK, s);
}

void vgDestroyMaskLayer(VGMaskLayer h) { CTX(); obj_destroy(c, O_MASK, h); }

void vgFillMaskLayer(VGMaskLayer layer, VGint x, VGint y, VGint w, VGint h, VGfloat v)
{
    CTX();
    vgi_surface_t *s = obj(c, O_MASK, layer);
    const float col[4] = { 1, 1, 1, v };
    FAIL(!s, VG_BAD_HANDLE_ERROR, );
    FAIL(v < 0.f || v > 1.f || w <= 0 || h <= 0 || x < 0 || y < 0 || x > s->w - w || y > s->h - h, ILLEGAL, );
    vgi_surface_clear(s, col, x, y, w, h, (vgi_scissor_t){ 0, -1 });
}

void vgCopyMask(VGMaskLayer layer, VGint dx, VGint dy, VGint sx, VGint sy, VGint w, VGint h)
{
    CTX();
    vgi_surface_t *s = obj(c, O_MASK, layer);
    FAIL(!s, VG_BAD_HANDLE_ERROR, );
    if (!c->surf || !c->surf->mask.img) return;
    FAIL(w <= 0 || h <= 0 || s->ns != c->surf->mask.ns, ILLEGAL, );
    FAIL(!vgi_surface_copy(s, &c->surf->mask, sx, sy, dx, dy, w, h, (vgi_scissor_t){ 0, -1 }), VG_OUT_OF_MEMORY_ERROR, );
}

static void clear_arg(const ctx_t *c, float v[4]) { for (int i = 0; i < 4; i++) v[i] = vgp_input(c->clear_color[i]); }

void vgClear(VGint x, VGint y, VGint w, VGint h)
{
    CTX();
    float v[4];
    FAIL(w <= 0 || h <= 0, ILLEGAL, );
    clear_arg(c, v);
    if (c->surf) vgi_surface_clear(&c->surf->color, v, x, y, w, h, scissor_of(c));
}

/* =========================================================================
 * Paths
 * ========================================================================= */
#define PATH(p, h, ret)      vgp_path_t *p = obj(c, O_PATH, h); FAIL(!p, VG_BAD_HANDLE_ERROR, ret)
#define CAP(p, bits, ret)    FAIL(!((p)->caps & (VGbitfield)(bits)), VG_PATH_CAPABILITY_ERROR, ret)
#define OOM(ok)              FAIL(!(ok), VG_OUT_OF_MEMORY_ERROR, )

VGPath vgCreatePath(VGint format, VGPathDatatype type, VGfloat scale, VGfloat bias, VGint seg_hint, VGint coord_hint, VGbitfield caps)
{
    (void)seg_hint; (void)coord_hint;
    CTX(VG_INVALID_HANDLE);
    FAIL(format != VG_PATH_FORMAT_STANDARD, VG_UNSUPPORTED_PATH_FORMAT_ERROR, VG_INVALID_HANDLE);
    scale = vgp_input(scale);
    FAIL(type < VG_PATH_DATATYPE_S_8 || type > VG_PATH_DATATYPE_F || scale == 0.f, ILLEGAL, VG_INVALID_HANDLE);
    return obj_new(c, O_PATH, vgp_new(type, scale, vgp_input(bias), caps & VG_PATH_CAPABILITY_ALL));
}

void vgClearPath(VGPath path, VGbitfield caps)
{
    CTX();
    PATH(p, path, );
    p->nseg = p->ncoord = 0;
    p->caps = caps & VG_PATH_CAPABILITY_ALL;
}

void vgDestroyPath(VGPath h) { CTX(); obj_destroy(c, O_PATH, h); }
void vgRemovePathCapabilities(VGPath h, VGbitfield caps) { CTX(); PATH(p, h, ); p->caps &= ~caps; }
VGbitfield vgGetPathCapabilities(VGPath h) { CTX(0); PATH(p, h, 0); return p->caps; }

void vgAppendPathData(VGPath dst, VGint n, const VGubyte *seg, const void *data)
{
    CTX();
    PATH(p, dst, );
    CAP(p, VG_PATH_CAPABILITY_APPEND_TO, );
    FAIL(n <= 0 || !seg || !data || !ALIGNED(data, (uintptr_t)vgp_type_size(p->type)), ILLEGAL, );
    for (int i = 0; i < n; i++) FAIL((seg[i] & 0x1e) > VG_LCWARC_TO, ILLEGAL, );
    OOM(vgp_append_data(p, n, seg, data));
}

/* A segment range of a path; the sum must not overflow. */
static int bad_range(const vgp_path_t *p, int start, int n) { return start < 0 || n <= 0 || (long long)start + n > p->nseg; }

void vgModifyPathCoords(VGPath dst, VGint start, VGint n, const void *data)
{
    CTX();
    PATH(p, dst, );
    CAP(p, VG_PATH_CAPABILITY_MODIFY, );
    FAIL(!data || bad_range(p, start, n) || !ALIGNED(data, (uintptr_t)vgp_type_size(p->type)), ILLEGAL, );
    vgp_modify(p, start, n, data);
}

void vgAppendPath(VGPath dst, VGPath src)
{
    CTX();
    PATH(d, dst, ); PATH(s, src, );
    CAP(d, VG_PATH_CAPABILITY_APPEND_TO, ); CAP(s, VG_PATH_CAPABILITY_APPEND_FROM, );
    OOM(vgp_append(d, s));
}

void vgTransformPath(VGPath dst, VGPath src)
{
    CTX();
    PATH(d, dst, ); PATH(s, src, );
    CAP(d, VG_PATH_CAPABILITY_TRANSFORM_TO, ); CAP(s, VG_PATH_CAPABILITY_TRANSFORM_FROM, );
    OOM(vgp_transform(d, s, c->m_path));
}

VGboolean vgInterpolatePath(VGPath dst, VGPath start, VGPath end, VGfloat amount)
{
    CTX(VG_FALSE);
    PATH(d, dst, VG_FALSE); PATH(s, start, VG_FALSE); PATH(e, end, VG_FALSE);
    CAP(d, VG_PATH_CAPABILITY_INTERPOLATE_TO, VG_FALSE);
    CAP(s, VG_PATH_CAPABILITY_INTERPOLATE_FROM, VG_FALSE); CAP(e, VG_PATH_CAPABILITY_INTERPOLATE_FROM, VG_FALSE);
    int r = vgp_interpolate(d, s, e, vgp_input(amount));
    FAIL(!r, VG_OUT_OF_MEMORY_ERROR, VG_FALSE);
    return r > 0 ? VG_TRUE : VG_FALSE;
}

void vgDrawPath(VGPath path, VGbitfield modes)
{
    CTX();
    PATH(p, path, );
    FAIL(!modes || (modes & ~(VGbitfield)ALL_MODES), ILLEGAL, );
    draw_path(c, p, c->m_path, modes);
}

VGfloat vgPathLength(VGPath path, VGint start, VGint n)
{
    float len = -1.f;
    CTX(len);
    PATH(p, path, len);
    CAP(p, VG_PATH_CAPABILITY_PATH_LENGTH, len);
    FAIL(bad_range(p, start, n), ILLEGAL, len);
    if (!vgp_length(p, start, n, &len)) set_err(c, VG_OUT_OF_MEMORY_ERROR);
    return len;
}

void vgPointAlongPath(VGPath path, VGint start, VGint n, VGfloat dist, VGfloat *x, VGfloat *y, VGfloat *tx, VGfloat *ty)
{
    float p[2], t[2];
    CTX();
    PATH(q, path, );
    if (x && y) CAP(q, VG_PATH_CAPABILITY_POINT_ALONG_PATH, );
    if (tx && ty) CAP(q, VG_PATH_CAPABILITY_TANGENT_ALONG_PATH, );
    FAIL(bad_range(q, start, n) || !ALIGNED(x, 4) || !ALIGNED(y, 4) || !ALIGNED(tx, 4) || !ALIGNED(ty, 4), ILLEGAL, );
    OOM(vgp_point(q, start, n, dist, p, t));
    if (x && y) { *x = p[0]; *y = p[1]; }
    if (tx && ty) { *tx = t[0]; *ty = t[1]; }
}

static void bounds(VGPath path, VGfloat *x, VGfloat *y, VGfloat *w, VGfloat *h, int transformed)
{
    float a[2], b[2];
    CTX();
    PATH(p, path, );
    CAP(p, transformed ? VG_PATH_CAPABILITY_PATH_TRANSFORMED_BOUNDS : VG_PATH_CAPABILITY_PATH_BOUNDS, );
    FAIL(!x || !y || !w || !h || !ALIGNED(x, 4) || !ALIGNED(y, 4) || !ALIGNED(w, 4) || !ALIGNED(h, 4), ILLEGAL, );
    OOM(vgp_bounds(p, a, b));
    if (transformed && a[0] <= b[0]) {          /* bounds of the transformed box */
        const float *m = c->m_path;
        float lo[2] = { FLT_MAX, FLT_MAX }, hi[2] = { -FLT_MAX, -FLT_MAX };
        for (int i = 0; i < 4; i++) {
            float px = i & 1 ? b[0] : a[0], py = i & 2 ? b[1] : a[1];
            for (int k = 0; k < 2; k++) {
                float v = m[k] * px + m[3 + k] * py + m[6 + k];
                lo[k] = fminf(lo[k], v); hi[k] = fmaxf(hi[k], v);
            }
        }
        memcpy(a, lo, sizeof a); memcpy(b, hi, sizeof b);
    }
    *x = a[0]; *y = a[1]; *w = b[0] - a[0]; *h = b[1] - a[1];
}

void vgPathBounds(VGPath p, VGfloat *x, VGfloat *y, VGfloat *w, VGfloat *h) { bounds(p, x, y, w, h, 0); }
void vgPathTransformedBounds(VGPath p, VGfloat *x, VGfloat *y, VGfloat *w, VGfloat *h) { bounds(p, x, y, w, h, 1); }

/* =========================================================================
 * Paint
 * ========================================================================= */
#define PAINT(p, h, ret) paint_t *p = obj(c, O_PAINT, h); FAIL(!p, VG_BAD_HANDLE_ERROR, ret)

VGPaint vgCreatePaint(void)
{
    CTX(VG_INVALID_HANDLE);
    paint_t *p = calloc(1, sizeof *p);
    if (p) {
        p->refs = 1;
        p->type = VG_PAINT_TYPE_COLOR; p->spread = VG_COLOR_RAMP_SPREAD_PAD; p->tiling = VG_TILE_FILL; p->premult = 1;
        p->color[3] = p->in_color[3] = 1.f;
        p->lin[2] = p->in_lin[2] = 1.f;
        p->rad[4] = p->in_rad[4] = 1.f;
        set_ramp(p, 0, NULL, 1);
    }
    return obj_new(c, O_PAINT, p);
}

void vgDestroyPaint(VGPaint h) { CTX(); obj_destroy(c, O_PAINT, h); }

void vgSetPaint(VGPaint h, VGbitfield modes)
{
    CTX();
    paint_t *p = obj(c, O_PAINT, h);
    FAIL(h != VG_INVALID_HANDLE && !p, VG_BAD_HANDLE_ERROR, );
    FAIL(!modes || (modes & ~(VGbitfield)ALL_MODES), ILLEGAL, );
    if (modes & VG_FILL_PATH)   { if (p) p->refs++; paint_unref(c->fill); c->fill = p; }
    if (modes & VG_STROKE_PATH) { if (p) p->refs++; paint_unref(c->stroke); c->stroke = p; }
}

VGPaint vgGetPaint(VGPaintMode mode)
{
    CTX(VG_INVALID_HANDLE);
    FAIL(mode != VG_FILL_PATH && mode != VG_STROKE_PATH, ILLEGAL, VG_INVALID_HANDLE);
    return (VGPaint)(mode == VG_FILL_PATH ? c->fill : c->stroke);
}

void vgSetColor(VGPaint h, VGuint rgba)
{
    CTX();
    PAINT(p, h, );
    for (int i = 0; i < 4; i++) p->color[i] = p->in_color[i] = (float)(rgba >> (24 - 8 * i) & 255) / 255.0f;
}

VGuint vgGetColor(VGPaint h)
{
    CTX(0);
    PAINT(p, h, 0);
    vgi_desc_t d;
    vgi_format_desc(&d, VG_sRGBA_8888);
    vgi_color_t k = { p->in_color[0], p->in_color[1], p->in_color[2], p->in_color[3], VGI_SRGB };
    return vgi_pack(&k, &d);
}

void vgPaintPattern(VGPaint h, VGImage pattern)
{
    CTX();
    PAINT(p, h, );
    vgi_image_t *im = obj(c, O_IMAGE, pattern);
    FAIL(pattern != VG_INVALID_HANDLE && !im, VG_BAD_HANDLE_ERROR, );
    FAIL(im && image_busy(c, im), VG_IMAGE_IN_USE_ERROR, );
    if (im) { im->refs++; im->inuse++; }
    if (p->pattern) { p->pattern->inuse--; vgi_image_unref(p->pattern); }
    p->pattern = im;
}

/* =========================================================================
 * Images
 * ========================================================================= */
#define IMAGE(p, h, ret) \
    vgi_image_t *p = obj(c, O_IMAGE, h); \
    FAIL(!p, VG_BAD_HANDLE_ERROR, ret); \
    FAIL(image_busy(c, p), VG_IMAGE_IN_USE_ERROR, ret)

VGImage vgCreateImage(VGImageFormat format, VGint w, VGint h, VGbitfield quality)
{
    const VGbitfield all = VG_IMAGE_QUALITY_NONANTIALIASED | VG_IMAGE_QUALITY_FASTER | VG_IMAGE_QUALITY_BETTER;
    CTX(VG_INVALID_HANDLE);
    FAIL(!vgi_format_ok((int)format), VG_UNSUPPORTED_IMAGE_FORMAT_ERROR, VG_INVALID_HANDLE);
    FAIL(w <= 0 || h <= 0 || !quality || (quality & ~all) || w > MAX_IMAGE_DIM || h > MAX_IMAGE_DIM, ILLEGAL, VG_INVALID_HANDLE);
    vgi_desc_t d;
    vgi_format_desc(&d, (int)format);
    return obj_new(c, O_IMAGE, vgi_image_new(&d, w, h, quality));
}

void vgDestroyImage(VGImage h) { CTX(); obj_destroy(c, O_IMAGE, h); }

void vgClearImage(VGImage h, VGint x, VGint y, VGint width, VGint height)
{
    CTX();
    IMAGE(im, h, );
    float v[4];
    FAIL(width <= 0 || height <= 0, ILLEGAL, );
    clear_arg(c, v);
    vgi_image_clear(im, v, x, y, width, height);
}

/* Application pixels as an image; sets the error and returns 0 if not usable. */
static int wrap(ctx_t *c, vgi_image_t *im, vgi_store_t *st, const void *data, int stride, VGImageFormat f, int w, int h)
{
    vgi_desc_t d;
    FAIL(!vgi_format_ok((int)f), VG_UNSUPPORTED_IMAGE_FORMAT_ERROR, 0);
    vgi_format_desc(&d, (int)f);
    FAIL(!data || (d.bpp > 8 && !ALIGNED(data, (uintptr_t)d.bpp / 8)) || w <= 0 || h <= 0, ILLEGAL, 0);
    vgi_image_wrap(im, st, &d, w, h, stride, (void *)(uintptr_t)data);
    return 1;
}

void vgImageSubData(VGImage dst, const void *data, VGint stride, VGImageFormat f, VGint x, VGint y, VGint w, VGint h)
{
    vgi_image_t a; vgi_store_t st;
    CTX();
    IMAGE(im, dst, );
    if (wrap(c, &a, &st, data, stride, f, w, h)) vgi_image_blit(im, &a, 0, 0, x, y, w, h, 0);
}

void vgGetImageSubData(VGImage src, void *data, VGint stride, VGImageFormat f, VGint x, VGint y, VGint w, VGint h)
{
    vgi_image_t a; vgi_store_t st;
    CTX();
    IMAGE(im, src, );
    if (wrap(c, &a, &st, data, stride, f, w, h)) vgi_image_blit(&a, im, x, y, 0, 0, w, h, 0);
}

VGImage vgChildImage(VGImage parent, VGint x, VGint y, VGint w, VGint h)
{
    CTX(VG_INVALID_HANDLE);
    IMAGE(p, parent, VG_INVALID_HANDLE);
    FAIL(x < 0 || y < 0 || w <= 0 || h <= 0 || x >= p->w || y >= p->h || w > p->w - x || h > p->h - y, ILLEGAL, VG_INVALID_HANDLE);
    return obj_new(c, O_IMAGE, vgi_image_child(p, x, y, w, h));
}

/* The closest ancestor that has not been destroyed, or the image itself. */
VGImage vgGetParent(VGImage h)
{
    CTX(VG_INVALID_HANDLE);
    vgi_image_t *im = obj(c, O_IMAGE, h);
    FAIL(!im, VG_BAD_HANDLE_ERROR, VG_INVALID_HANDLE);
    for (vgi_image_t *p = im->parent; p; p = p->parent) if (obj(c, O_IMAGE, (VGHandle)p)) return (VGImage)p;
    return h;
}

void vgCopyImage(VGImage dst, VGint dx, VGint dy, VGImage src, VGint sx, VGint sy, VGint w, VGint h, VGboolean dither)
{
    CTX();
    FAIL(!obj(c, O_IMAGE, dst) || !obj(c, O_IMAGE, src), VG_BAD_HANDLE_ERROR, );
    IMAGE(d, dst, ); IMAGE(s, src, );
    FAIL(w <= 0 || h <= 0, ILLEGAL, );
    vgi_image_blit(d, s, sx, sy, dx, dy, w, h, dither != VG_FALSE);
}

void vgDrawImage(VGImage h) { CTX(); IMAGE(im, h, ); draw_image(c, im, c->m_image); }

void vgSetPixels(VGint dx, VGint dy, VGImage src, VGint sx, VGint sy, VGint w, VGint h)
{
    CTX();
    IMAGE(im, src, );
    FAIL(w <= 0 || h <= 0, ILLEGAL, );
    if (c->surf) vgi_surface_put(&c->surf->color, im, sx, sy, dx, dy, w, h, scissor_of(c));
}

void vgWritePixels(const void *data, VGint stride, VGImageFormat f, VGint dx, VGint dy, VGint w, VGint h)
{
    vgi_image_t a; vgi_store_t st;
    CTX();
    if (wrap(c, &a, &st, data, stride, f, w, h) && c->surf)
        vgi_surface_put(&c->surf->color, &a, 0, 0, dx, dy, w, h, scissor_of(c));
}

void vgGetPixels(VGImage dst, VGint dx, VGint dy, VGint sx, VGint sy, VGint w, VGint h)
{
    CTX();
    IMAGE(im, dst, );
    FAIL(w <= 0 || h <= 0, ILLEGAL, );
    if (c->surf) vgi_surface_get(im, &c->surf->color, sx, sy, dx, dy, w, h);
}

void vgReadPixels(void *data, VGint stride, VGImageFormat f, VGint sx, VGint sy, VGint w, VGint h)
{
    vgi_image_t a; vgi_store_t st;
    CTX();
    if (wrap(c, &a, &st, data, stride, f, w, h) && c->surf) vgi_surface_get(&a, &c->surf->color, sx, sy, 0, 0, w, h);
}

void vgCopyPixels(VGint dx, VGint dy, VGint sx, VGint sy, VGint w, VGint h)
{
    CTX();
    FAIL(w <= 0 || h <= 0, ILLEGAL, );
    if (c->surf) vgi_surface_copy(&c->surf->color, &c->surf->color, sx, sy, dx, dy, w, h, scissor_of(c));
}

/* =========================================================================
 * Filters
 * ========================================================================= */
#define FILTER_ARGS() \
    CTX(); \
    FAIL(!obj(c, O_IMAGE, dst) || !obj(c, O_IMAGE, src), VG_BAD_HANDLE_ERROR, ); \
    IMAGE(d, dst, ); IMAGE(s, src, ); \
    FAIL(vgi_image_overlaps(d, s), ILLEGAL, ); \
    float edge[4]; \
    for (int i_ = 0; i_ < 4; i_++) edge[i_] = vgp_input(c->tile_fill[i_]); \
    const int lin = c->filter_linear, pre = c->filter_premult; \
    const unsigned mask = (unsigned)c->filter_mask & (VG_RED | VG_GREEN | VG_BLUE | VG_ALPHA); \
    (void)edge
#define BAD_TILING(t) ((t) < VG_TILE_FILL || (t) > VG_TILE_REFLECT)
#define BAD_KERNEL(n) ((n) <= 0 || (n) > MAX_KERNEL)

void vgColorMatrix(VGImage dst, VGImage src, const VGfloat *m)
{
    float k[20];
    FILTER_ARGS();
    FAIL(!m || !ALIGNED(m, 4), ILLEGAL, );
    for (int i = 0; i < 20; i++) k[i] = vgp_input(m[i]);
    vgi_color_matrix(d, s, k, lin, pre, mask);
}

void vgConvolve(VGImage dst, VGImage src, VGint kw, VGint kh, VGint shx, VGint shy, const VGshort *k,
                VGfloat scale, VGfloat bias, VGTilingMode tiling)
{
    FILTER_ARGS();
    FAIL(!k || !ALIGNED(k, 2) || BAD_KERNEL(kw) || BAD_KERNEL(kh) || BAD_TILING(tiling), ILLEGAL, );
    vgi_convolve(d, s, kw, kh, shx, shy, k, vgp_input(scale), vgp_input(bias), (int)tiling, edge, lin, pre, mask);
}

void vgSeparableConvolve(VGImage dst, VGImage src, VGint kw, VGint kh, VGint shx, VGint shy, const VGshort *kx,
                         const VGshort *ky, VGfloat scale, VGfloat bias, VGTilingMode tiling)
{
    FILTER_ARGS();
    FAIL(!kx || !ky || !ALIGNED(kx, 2) || !ALIGNED(ky, 2) || BAD_KERNEL(kw) || BAD_KERNEL(kh) || BAD_TILING(tiling), ILLEGAL, );
    vgi_separable(d, s, kw, kh, shx, shy, kx, ky, vgp_input(scale), vgp_input(bias), (int)tiling, edge, lin, pre, mask);
}

void vgGaussianBlur(VGImage dst, VGImage src, VGfloat sx, VGfloat sy, VGTilingMode tiling)
{
    FILTER_ARGS();
    sx = vgp_input(sx); sy = vgp_input(sy);
    FAIL(sx <= 0.f || sy <= 0.f || sx > MAX_GAUSS_STD || sy > MAX_GAUSS_STD || BAD_TILING(tiling), ILLEGAL, );
    vgi_gaussian(d, s, sx, sy, (int)tiling, edge, lin, pre, mask);
}

void vgLookup(VGImage dst, VGImage src, const VGubyte *r, const VGubyte *g, const VGubyte *b, const VGubyte *a,
              VGboolean out_lin, VGboolean out_pre)
{
    FILTER_ARGS();
    FAIL(!r || !g || !b || !a, ILLEGAL, );
    const uint8_t *const lut[4] = { r, g, b, a };
    vgi_lookup(d, s, lut, out_lin != 0, out_pre != 0, lin, pre, mask);
}

void vgLookupSingle(VGImage dst, VGImage src, const VGuint *lut, VGImageChannel ch, VGboolean out_lin, VGboolean out_pre)
{
    FILTER_ARGS();
    /* the channel only matters for images that have more than one */
    FAIL(!lut || !ALIGNED(lut, 4) || (s->d.rb && ch != VG_RED && ch != VG_GREEN && ch != VG_BLUE && ch != VG_ALPHA), ILLEGAL, );
    vgi_lookup_single(d, s, lut, (int)ch, out_lin != 0, out_pre != 0, lin, pre, mask);
}

/* =========================================================================
 * Fonts
 * ========================================================================= */
#define FONT(f, h, ret) font_t *f = obj(c, O_FONT, h); FAIL(!f, VG_BAD_HANDLE_ERROR, ret)

VGFont vgCreateFont(VGint hint)
{
    CTX(VG_INVALID_HANDLE);
    FAIL(hint < 0, ILLEGAL, VG_INVALID_HANDLE);
    return obj_new(c, O_FONT, calloc(1, sizeof(font_t)));
}

void vgDestroyFont(VGFont h) { CTX(); obj_destroy(c, O_FONT, h); }

static glyph_t *glyph_find(const font_t *f, VGuint index)
{
    for (int i = 0; i < f->n; i++) if (f->g[i].index == index) return &f->g[i];
    return NULL;
}

/* Takes its own references; the previous glyph with this index is replaced. */
static void glyph_set(ctx_t *c, font_t *f, VGuint index, vgp_path_t *p, vgi_image_t *im, const VGfloat *org, const VGfloat *esc)
{
    glyph_t *g = glyph_find(f, index);
    if (!g) {
        if (f->n == f->cap) {
            int cap = f->cap ? f->cap * 2 : 64;
            glyph_t *t = realloc(f->g, sizeof *t * (size_t)cap);
            FAIL(!t, VG_OUT_OF_MEMORY_ERROR, );
            f->g = t; f->cap = cap;
        }
        g = &f->g[f->n++];
        *g = (glyph_t){ .index = index };
    }
    if (p) p->refs++;
    if (im) { im->refs++; im->inuse++; }
    glyph_drop(g);
    g->path = p; g->image = im;
    for (int i = 0; i < 2; i++) { g->org[i] = vgp_input(org[i]); g->esc[i] = vgp_input(esc[i]); }
}

void vgSetGlyphToPath(VGFont font, VGuint index, VGPath path, VGboolean hinted, VGfloat org[2], VGfloat esc[2])
{
    (void)hinted;
    CTX();
    FONT(f, font, );
    vgp_path_t *p = obj(c, O_PATH, path);
    FAIL(path != VG_INVALID_HANDLE && !p, VG_BAD_HANDLE_ERROR, );
    FAIL(!org || !esc || !ALIGNED(org, 4) || !ALIGNED(esc, 4), ILLEGAL, );
    glyph_set(c, f, index, p, NULL, org, esc);
}

void vgSetGlyphToImage(VGFont font, VGuint index, VGImage image, VGfloat org[2], VGfloat esc[2])
{
    CTX();
    FONT(f, font, );
    vgi_image_t *im = obj(c, O_IMAGE, image);
    FAIL(image != VG_INVALID_HANDLE && !im, VG_BAD_HANDLE_ERROR, );
    FAIL(im && image_busy(c, im), VG_IMAGE_IN_USE_ERROR, );
    FAIL(!org || !esc || !ALIGNED(org, 4) || !ALIGNED(esc, 4), ILLEGAL, );
    glyph_set(c, f, index, NULL, im, org, esc);
}

void vgClearGlyph(VGFont font, VGuint index)
{
    CTX();
    FONT(f, font, );
    glyph_t *g = glyph_find(f, index);
    FAIL(!g, ILLEGAL, );
    glyph_drop(g);
    *g = f->g[--f->n];
}

/* Draw one glyph and advance the origin.  0: nothing could be drawn. */
static int glyph_draw(ctx_t *c, const glyph_t *g, VGbitfield modes, float ax, float ay)
{
    float *o = c->glyph_origin;
    const float org[2] = { vgp_input(o[0]), vgp_input(o[1]) };
    if (modes) {
        float m[9], t[9] = { 1, 0, 0, 0, 1, 0, org[0] - g->org[0], org[1] - g->org[1], 1 };
        m_mul(m, c->m_glyph, t);
        m_affine(m);
        if (g->image ? !draw_image(c, g->image, m) : g->path ? !draw_path(c, g->path, m, modes) : 0) return 0;
    }
    o[0] = org[0] + g->esc[0] + ax;
    o[1] = org[1] + g->esc[1] + ay;
    return 1;
}

void vgDrawGlyph(VGFont font, VGuint index, VGbitfield modes, VGboolean hinting)
{
    (void)hinting;
    CTX();
    FONT(f, font, );
    FAIL(modes & ~(VGbitfield)ALL_MODES, ILLEGAL, );
    const glyph_t *g = glyph_find(f, index);
    FAIL(!g, ILLEGAL, );
    glyph_draw(c, g, modes, 0.f, 0.f);
}

void vgDrawGlyphs(VGFont font, VGint n, VGuint *index, VGfloat *ax, VGfloat *ay, VGbitfield modes, VGboolean hinting)
{
    (void)hinting;
    CTX();
    FONT(f, font, );
    FAIL(!index || !ALIGNED(index, 4) || n <= 0 || !ALIGNED(ax, 4) || !ALIGNED(ay, 4) || (modes & ~(VGbitfield)ALL_MODES), ILLEGAL, );
    for (int i = 0; i < n; i++) FAIL(!glyph_find(f, index[i]), ILLEGAL, );
    for (int i = 0; i < n; i++)
        if (!glyph_draw(c, glyph_find(f, index[i]), modes, ax ? vgp_input(ax[i]) : 0.f, ay ? vgp_input(ay[i]) : 0.f)) return;
}

/* =========================================================================
 * VGU
 * ========================================================================= */
static void vgu_append(VGPath path, int nseg, const VGubyte *seg, int n, const VGfloat *v)
{
    int32_t buf[26];                            /* large enough for every caller */
    VGPathDatatype type = (VGPathDatatype)vgGetParameteri(path, VG_PATH_DATATYPE);
    VGfloat scale = vgGetParameterf(path, VG_PATH_SCALE), bias = vgGetParameterf(path, VG_PATH_BIAS);
    for (int i = 0; i < n; i++) {
        float f = (v[i] - bias) / scale;
        switch (type) {
        case VG_PATH_DATATYPE_S_8:  ((int8_t *)buf)[i] = (int8_t)vgp_round(f); break;
        case VG_PATH_DATATYPE_S_16: ((int16_t *)(void *)buf)[i] = (int16_t)vgp_round(f); break;
        case VG_PATH_DATATYPE_S_32: buf[i] = vgp_round(f); break;
        default: memcpy(&buf[i], &f, 4); break;
        }
    }
    vgAppendPathData(path, nseg, seg, buf);
}

static VGUErrorCode vgu_error(void)
{
    VGErrorCode e = vgGetError();
    return e == VG_BAD_HANDLE_ERROR ? VGU_BAD_HANDLE_ERROR :
           e == VG_PATH_CAPABILITY_ERROR ? VGU_PATH_CAPABILITY_ERROR : VGU_NO_ERROR;
}

VGUErrorCode vguLine(VGPath path, VGfloat x0, VGfloat y0, VGfloat x1, VGfloat y1)
{
    static const VGubyte seg[2] = { VG_MOVE_TO_ABS, VG_LINE_TO_ABS };
    const VGfloat v[4] = { x0, y0, x1, y1 };
    vgGetError();                               /* only errors from here on are reported */
    vgu_append(path, 2, seg, 4, v);
    return vgu_error();
}

VGUErrorCode vguPolygon(VGPath path, const VGfloat *pts, VGint count, VGboolean closed)
{
    static const VGubyte seg[3] = { VG_MOVE_TO_ABS, VG_LINE_TO_ABS, VG_CLOSE_PATH };
    vgGetError();
    if (!pts || !ALIGNED(pts, 4) || count <= 0) return VGU_ILLEGAL_ARGUMENT_ERROR;
    for (int i = 0; i < count; i++) vgu_append(path, 1, seg + (i > 0), 2, pts + 2 * i);
    if (closed) vgu_append(path, 1, seg + 2, 0, pts);
    return vgu_error();
}

VGUErrorCode vguRect(VGPath path, VGfloat x, VGfloat y, VGfloat w, VGfloat h)
{
    static const VGubyte seg[5] = { VG_MOVE_TO_ABS, VG_HLINE_TO_ABS, VG_VLINE_TO_ABS, VG_HLINE_TO_ABS, VG_CLOSE_PATH };
    const VGfloat v[5] = { x, y, x + w, y + h, x };
    vgGetError();
    if (w <= 0 || h <= 0) return VGU_ILLEGAL_ARGUMENT_ERROR;
    vgu_append(path, 5, seg, 5, v);
    return vgu_error();
}

VGUErrorCode vguRoundRect(VGPath path, VGfloat x, VGfloat y, VGfloat w, VGfloat h, VGfloat aw, VGfloat ah)
{
    static const VGubyte seg[10] = { VG_MOVE_TO_ABS, VG_HLINE_TO_ABS, VG_SCCWARC_TO_ABS, VG_VLINE_TO_ABS, VG_SCCWARC_TO_ABS,
                                     VG_HLINE_TO_ABS, VG_SCCWARC_TO_ABS, VG_VLINE_TO_ABS, VG_SCCWARC_TO_ABS, VG_CLOSE_PATH };
    vgGetError();
    if (w <= 0 || h <= 0) return VGU_ILLEGAL_ARGUMENT_ERROR;
    aw = aw < 0.f ? 0.f : aw > w ? w : aw;
    ah = ah < 0.f ? 0.f : ah > h ? h : ah;
    const VGfloat a = aw / 2, b = ah / 2;
    const VGfloat v[26] = { x + a, y, x + w - a, a, b, 0, x + w, y + b, y + h - b, a, b, 0, x + w - a, y + h,
                            x + a, a, b, 0, x, y + h - b, y + b, a, b, 0, x + a, y };
    vgu_append(path, 10, seg, 26, v);
    return vgu_error();
}

VGUErrorCode vguEllipse(VGPath path, VGfloat cx, VGfloat cy, VGfloat w, VGfloat h)
{
    static const VGubyte seg[4] = { VG_MOVE_TO_ABS, VG_SCCWARC_TO_ABS, VG_SCCWARC_TO_ABS, VG_CLOSE_PATH };
    const VGfloat v[12] = { cx + w / 2, cy, w / 2, h / 2, 0, cx - w / 2, cy, w / 2, h / 2, 0, cx + w / 2, cy };
    vgGetError();
    if (w <= 0 || h <= 0) return VGU_ILLEGAL_ARGUMENT_ERROR;
    vgu_append(path, 4, seg, 12, v);
    return vgu_error();
}

VGUErrorCode vguArc(VGPath path, VGfloat x, VGfloat y, VGfloat w, VGfloat h, VGfloat start, VGfloat extent, VGUArcType type)
{
    vgGetError();
    if ((type != VGU_ARC_OPEN && type != VGU_ARC_CHORD && type != VGU_ARC_PIE) || w <= 0.f || h <= 0.f)
        return VGU_ILLEGAL_ARGUMENT_ERROR;
    start = start * PI_F / 180.0f; extent = extent * PI_F / 180.0f;
    w = w / 2.0f; h = h / 2.0f;
    const float end = start + extent, step = extent >= 0.f ? PI_F : -PI_F;
    const VGubyte arc = extent >= 0.f ? VG_SCCWARC_TO_ABS : VG_SCWARC_TO_ABS;
    static const VGubyte seg[3] = { VG_MOVE_TO_ABS, VG_LINE_TO_ABS, VG_CLOSE_PATH };
    VGfloat v[5] = { x + w * (VGfloat)cos(start), y + h * (VGfloat)sin(start) };
    const VGfloat centre[2] = { x, y };
    vgu_append(path, 1, seg, 2, v);
    v[0] = w; v[1] = h; v[2] = 0.f;
    /* half turns, then the rest; the test on a + step ends the loop for huge angles */
    for (float a = start + step; (step > 0 ? a < end : a > end) && a + step != a; a += step) {
        v[3] = x + w * (VGfloat)cos(a); v[4] = y + h * (VGfloat)sin(a);
        vgu_append(path, 1, &arc, 5, v);
    }
    v[3] = x + w * (VGfloat)cos(end); v[4] = y + h * (VGfloat)sin(end);
    vgu_append(path, 1, &arc, 5, v);
    if (type == VGU_ARC_PIE) vgu_append(path, 1, seg + 1, 2, centre);
    if (type != VGU_ARC_OPEN) vgu_append(path, 1, seg + 2, 0, v);
    return vgu_error();
}

VGUErrorCode vguComputeWarpSquareToQuad(VGfloat dx0, VGfloat dy0, VGfloat dx1, VGfloat dy1, VGfloat dx2, VGfloat dy2,
                                        VGfloat dx3, VGfloat dy3, VGfloat *m)
{
    if (!m || !ALIGNED(m, 4)) return VGU_ILLEGAL_ARGUMENT_ERROR;
    float ax = dx1 - dx3, ay = dy1 - dy3, bx = dx2 - dx3, by = dy2 - dy3, det = ax * by - bx * ay;
    if (det == 0.f) return VGU_BAD_WARP_ERROR;
    float sx = dx0 - dx1 + dx3 - dx2, sy = dy0 - dy1 + dy3 - dy2;
    if (sx == 0.f && sy == 0.f) {               /* parallelogram: affine */
        const VGfloat t[9] = { dx1 - dx0, dy1 - dy0, 0, dx3 - dx1, dy3 - dy1, 0, dx0, dy0, 1 };
        memcpy(m, t, sizeof t);
        return VGU_NO_ERROR;
    }
    float o = 1.0f / det, g = (sx * by - bx * sy) * o, h = (ax * sy - sx * ay) * o;
    const VGfloat t[9] = { dx1 - dx0 + g * dx1, dy1 - dy0 + g * dy1, g, dx2 - dx0 + h * dx2, dy2 - dy0 + h * dy2, h, dx0, dy0, 1 };
    memcpy(m, t, sizeof t);
    return VGU_NO_ERROR;
}

VGUErrorCode vguComputeWarpQuadToSquare(VGfloat sx0, VGfloat sy0, VGfloat sx1, VGfloat sy1, VGfloat sx2, VGfloat sy2,
                                        VGfloat sx3, VGfloat sy3, VGfloat *m)
{
    VGfloat t[9];
    if (!m || !ALIGNED(m, 4)) return VGU_ILLEGAL_ARGUMENT_ERROR;
    if (vguComputeWarpSquareToQuad(sx0, sy0, sx1, sy1, sx2, sy2, sx3, sy3, t) != VGU_NO_ERROR || !m_invert(t))
        return VGU_BAD_WARP_ERROR;
    memcpy(m, t, sizeof t);
    return VGU_NO_ERROR;
}

VGUErrorCode vguComputeWarpQuadToQuad(VGfloat dx0, VGfloat dy0, VGfloat dx1, VGfloat dy1, VGfloat dx2, VGfloat dy2,
                                      VGfloat dx3, VGfloat dy3, VGfloat sx0, VGfloat sy0, VGfloat sx1, VGfloat sy1,
                                      VGfloat sx2, VGfloat sy2, VGfloat sx3, VGfloat sy3, VGfloat *m)
{
    VGfloat a[9], b[9];
    if (!m || !ALIGNED(m, 4)) return VGU_ILLEGAL_ARGUMENT_ERROR;
    if (vguComputeWarpQuadToSquare(sx0, sy0, sx1, sy1, sx2, sy2, sx3, sy3, a) != VGU_NO_ERROR ||
        vguComputeWarpSquareToQuad(dx0, dy0, dx1, dy1, dx2, dy2, dx3, dy3, b) != VGU_NO_ERROR) return VGU_BAD_WARP_ERROR;
    m_mul(m, b, a);
    return VGU_NO_ERROR;
}
