/*
 * vg_ft.c - FreeType adapter, see vg_ft.h.
 */
#include "vg_ft.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* An outline on its way into the path: FreeType calls the functions below for each piece. */
typedef struct {
    vg_ft_path_t *p;
    float         x, y;         /* pen */
    FT_Vector     cur;          /* current point, 1/64 pixel, y upwards */
    uint32_t      edges;
    int           full;         /* the path has no room left */
} emit_t;

/* n words, or NULL if they do not fit */
static uint32_t *room(emit_t *e, size_t n)
{
    vg_ft_path_t *p = e->p;
    if (p->max - p->words < n) {
        e->full = 1;
        return NULL;
    }
    uint32_t *w = p->buf + p->words;
    p->words += n;
    return w;
}

/* Command with one point, given in 1/64 pixel.  Not 0 ends FT_Outline_Decompose(). */
static int point(emit_t *e, uint32_t cmd, float x, float y)
{
    uint32_t *w = room(e, 3);
    if (!w)
        return 1;
    float px = e->x + x / 64, py = e->y - y / 64;
    w[0] = cmd;
    memcpy(&w[1], &px, 4);
    memcpy(&w[2], &py, 4);
    e->edges++;                 /* a move counts for the line that closes the contour */
    return 0;
}

static int move_to(const FT_Vector *to, void *user)
{
    emit_t *e = (emit_t *)user;
    e->cur = *to;
    return point(e, VG_PATH_CMD_MOVE_TO, (float)to->x, (float)to->y);
}

static int line_to(const FT_Vector *to, void *user)
{
    emit_t *e = (emit_t *)user;
    e->cur = *to;
    return point(e, VG_PATH_CMD_LINE_TO, (float)to->x, (float)to->y);
}

/* Length of a - 2 b + c in pixels: how much a curve bends */
static float bend(const FT_Vector *a, const FT_Vector *b, const FT_Vector *c)
{
    float x = (float)a->x - 2 * (float)b->x + (float)c->x, y = (float)a->y - 2 * (float)b->y + (float)c->y;
    return sqrtf(x * x + y * y) / 64;
}

/* Lines for a curve: with n equal steps it is at most d2 / (8 n^2) away, d2 = its second derivative */
static int steps(const emit_t *e, float d2)
{
    float n = ceilf(sqrtf(d2 / (8 * e->p->tolerance)));
    return n < 1 ? 1 : n > 1024 ? 1024 : (int)n;
}

static int conic_to(const FT_Vector *c, const FT_Vector *to, void *user)
{
    emit_t *e = (emit_t *)user;
    FT_Vector a = e->cur;
    int n = steps(e, 2 * bend(&a, c, to));
    for (int i = 1; i < n; i++) {
        float t = (float)i / (float)n, s = 1 - t, k0 = s * s, k1 = 2 * s * t, k2 = t * t;
        if (point(e, VG_PATH_CMD_LINE_TO, k0 * (float)a.x + k1 * (float)c->x + k2 * (float)to->x,
                  k0 * (float)a.y + k1 * (float)c->y + k2 * (float)to->y))
            return 1;
    }
    return line_to(to, user);
}

static int cubic_to(const FT_Vector *c, const FT_Vector *d, const FT_Vector *to, void *user)
{
    emit_t *e = (emit_t *)user;
    FT_Vector a = e->cur;
    int n = steps(e, 6 * fmaxf(bend(&a, c, d), bend(c, d, to)));
    for (int i = 1; i < n; i++) {
        float t = (float)i / (float)n, s = 1 - t;
        float k0 = s * s * s, k1 = 3 * s * s * t, k2 = 3 * s * t * t, k3 = t * t * t;
        if (point(e, VG_PATH_CMD_LINE_TO,
                  k0 * (float)a.x + k1 * (float)c->x + k2 * (float)d->x + k3 * (float)to->x,
                  k0 * (float)a.y + k1 * (float)c->y + k2 * (float)d->y + k3 * (float)to->y))
            return 1;
    }
    return line_to(to, user);
}

void vg_ft_begin(vg_ft_path_t *p, void *buf, size_t bytes, float tolerance)
{
    memset(p, 0, sizeof *p);
    p->buf       = (uint32_t *)buf;
    p->max       = bytes / 4;
    p->tolerance = tolerance > 0 ? tolerance : VG_FT_TOLERANCE;
}

vg_drv_err_t vg_ft_add_outline(vg_ft_path_t *p, const FT_Outline *outline, float x, float y)
{
    static const FT_Outline_Funcs funcs = { move_to, line_to, conic_to, cubic_to, 0, 0 };
    if (!p || !outline)
        return VG_DRV_BAD_HANDLE;
    if (outline->n_contours <= 0)
        return VG_DRV_OK;

    uint32_t rule = outline->flags & FT_OUTLINE_EVEN_ODD_FILL ? VG_REG_FILL_EVEN_ODD : VG_REG_FILL_NON_ZERO;
    if (p->glyphs && rule != p->fill_rule)
        return VG_DRV_UNSUPPORTED;

    emit_t e = { p, x, y, { 0, 0 }, 0, 0 };
    size_t start = p->words;
    FT_Error err = FT_Outline_Decompose((FT_Outline *)outline, &funcs, &e);
    /* The next glyph is a shape of its own.  In one shape with this one, the core would have to go
     * through the edges of both for every row, which takes many times longer. */
    uint32_t *end = err ? NULL : room(&e, 1);
    if (!end) {
        p->words = start;
        return e.full ? VG_DRV_OUT_OF_MEMORY : VG_DRV_ILLEGAL_ARG;
    }
    *end = VG_PATH_CMD_FLUSH;
    p->fill_rule = rule;
    p->glyphs++;
    if (e.edges > p->edges)
        p->edges = e.edges;
    return VG_DRV_OK;
}

/* Next character of a text that ends with 0; U+FFFD for a byte that does not belong there */
static FT_ULong next_char(const unsigned char **s)
{
    static const FT_ULong least[4] = { 0, 0x80, 0x800, 0x10000 };
    const unsigned char *c = *s;
    int more = c[0] < 0x80 ? 0 : (c[0] & 0xE0) == 0xC0 ? 1 : (c[0] & 0xF0) == 0xE0 ? 2 : (c[0] & 0xF8) == 0xF0 ? 3 : -1;
    FT_ULong u = more == 0 ? c[0] : more > 0 ? c[0] & (0x3Fu >> more) : 0;
    for (int i = 1; i <= more; i++) {
        if ((c[i] & 0xC0) != 0x80) {
            more = -1;
            break;
        }
        u = u << 6 | (c[i] & 0x3F);
    }
    if (more < 0 || u < least[more] || u > 0x10FFFF || (u >= 0xD800 && u < 0xE000)) {
        *s = c + 1;
        return 0xFFFD;
    }
    *s = c + 1 + more;
    return u;
}

/* =========================================================================
 * Glyph cache: path data with the pen at 0, 0
 * ========================================================================= */
typedef struct {
    FT_Face  face;              /* what the outline depends on */
    FT_Fixed sx, sy;
    FT_UInt  index;
    FT_Int32 flags;
    float    tolerance;
    FT_Pos   advance;           /* 1/64 pixel */
    size_t   start, words;      /* in data; 0 words: no outline, like a space */
    uint32_t fill_rule, edges;
    int      used;
} entry_t;

struct vg_ft_cache {
    uint32_t *data;
    size_t    max, words;
    entry_t  *entry;            /* hash table, the number of places is a power of two */
    size_t    places, count;
    uint32_t  hits, misses;
};

vg_ft_cache_t vg_ft_cache_new(size_t bytes)
{
    vg_ft_cache_t c = (vg_ft_cache_t)calloc(1, sizeof *c);
    if (!c)
        return NULL;
    /* a place for every 256 bytes: more than there will be glyphs, so searches are short */
    for (c->places = 64; c->places < bytes / 256; c->places *= 2)
        ;
    c->max   = bytes / 4;
    c->data  = (uint32_t *)malloc(c->max ? c->max * 4 : 4);
    c->entry = (entry_t *)calloc(c->places, sizeof *c->entry);
    if (!c->data || !c->entry) {
        vg_ft_cache_free(c);
        return NULL;
    }
    return c;
}

void vg_ft_cache_free(vg_ft_cache_t c)
{
    if (!c)
        return;
    free(c->data);
    free(c->entry);
    free(c);
}

void vg_ft_cache_clear(vg_ft_cache_t c)
{
    if (!c)
        return;
    memset(c->entry, 0, c->places * sizeof *c->entry);
    c->count = c->words = 0;
}

void vg_ft_cache_stats(vg_ft_cache_t c, uint32_t *hits, uint32_t *misses)
{
    if (hits)
        *hits = c ? c->hits : 0;
    if (misses)
        *misses = c ? c->misses : 0;
}

void vg_ft_use_cache(vg_ft_path_t *p, vg_ft_cache_t cache)
{
    p->cache = cache;
}

/* Place of the glyph k, or the free one where it belongs */
static entry_t *find(vg_ft_cache_t c, const entry_t *k)
{
    uint32_t h = (uint32_t)((uintptr_t)k->face >> 4);
    h = (h ^ (uint32_t)k->sx) * 0x9E3779B1u;
    h = (h ^ h >> 15 ^ (uint32_t)k->sy) * 0x9E3779B1u;
    h = (h ^ h >> 15 ^ k->index) * 0x9E3779B1u;
    h = (h ^ h >> 15 ^ (uint32_t)k->flags) * 0x9E3779B1u;
    for (size_t i = h ^ h >> 15; ; i++) {
        entry_t *e = &c->entry[i & (c->places - 1)];
        if (!e->used || (e->face == k->face && e->sx == k->sx && e->sy == k->sy && e->index == k->index &&
                         e->flags == k->flags && e->tolerance == k->tolerance))
            return e;
    }
}

/* Load a glyph and add its outline to the path */
static vg_drv_err_t load(vg_ft_path_t *p, FT_Face face, FT_UInt index, FT_Int32 flags, float x, float y)
{
    if (FT_Load_Glyph(face, index, flags))
        return VG_DRV_ILLEGAL_ARG;
    if (face->glyph->format != FT_GLYPH_FORMAT_OUTLINE)
        return VG_DRV_UNSUPPORTED;
    return vg_ft_add_outline(p, &face->glyph->outline, x, y);
}

/* The same through the cache.  *found is NULL if the glyph is too large for it; then nothing is added. */
static vg_drv_err_t cached(vg_ft_path_t *p, FT_Face face, FT_UInt index, FT_Int32 flags, float x, float y, const entry_t **found)
{
    vg_ft_cache_t c = p->cache;
    entry_t k;
    memset(&k, 0, sizeof k);
    k.face  = face;
    k.sx    = face->size ? face->size->metrics.x_scale : 0;
    k.sy    = face->size ? face->size->metrics.y_scale : 0;
    k.index = index;
    k.flags = flags;
    k.tolerance = p->tolerance;

    *found = NULL;
    entry_t *e = find(c, &k);
    if (!e->used) {
        c->misses++;
        for (int again = 0; ; again = 1) {
            vg_ft_path_t q;
            if (c->count >= c->places / 4 * 3)
                vg_ft_cache_clear(c);
            vg_ft_begin(&q, c->data + c->words, (c->max - c->words) * 4, p->tolerance);
            vg_drv_err_t err = load(&q, face, index, flags, 0, 0);
            if (err == VG_DRV_OUT_OF_MEMORY) {
                if (again)
                    return VG_DRV_OK;
                vg_ft_cache_clear(c);
                continue;
            }
            if (err)
                return err;
            k.advance   = face->glyph->advance.x;
            k.start     = c->words;
            k.words     = q.words;
            k.fill_rule = q.fill_rule;
            k.edges     = q.edges;
            k.used      = 1;
            e  = find(c, &k);           /* the table may have been cleared */
            *e = k;
            c->words += q.words;
            c->count++;
            break;
        }
    } else {
        c->hits++;
    }
    *found = e;
    if (!e->words)
        return VG_DRV_OK;

    if (p->glyphs && e->fill_rule != p->fill_rule)
        return VG_DRV_UNSUPPORTED;
    if (p->max - p->words < e->words)
        return VG_DRV_OUT_OF_MEMORY;
    const uint32_t *from = c->data + e->start;
    uint32_t *to = p->buf + p->words;
    size_t i = 0;
    for (; i + 3 <= e->words; i += 3) {     /* a command and a point each */
        float v[2];
        memcpy(v, &from[i + 1], 8);
        v[0] += x;
        v[1] += y;
        to[i] = from[i];
        memcpy(&to[i + 1], v, 8);
    }
    to[i] = from[i];                        /* the end of the shape */
    p->words += e->words;
    p->fill_rule = e->fill_rule;
    p->glyphs++;
    if (e->edges > p->edges)
        p->edges = e->edges;
    return VG_DRV_OK;
}

vg_drv_err_t vg_ft_add_text(vg_ft_path_t *p, FT_Face face, const char *utf8, float *x, float y, FT_Int32 flags)
{
    if (!p || !face || !utf8 || !x)
        return VG_DRV_BAD_HANDLE;

    vg_ft_path_t before = *p;
    float pen = *x;
    FT_UInt last = 0;
    /* an outline, neither a bitmap out of the font nor one drawn by FreeType */
    flags = (flags | FT_LOAD_NO_BITMAP) & ~FT_LOAD_RENDER;
    for (const unsigned char *s = (const unsigned char *)utf8; *s; ) {
        FT_UInt g = FT_Get_Char_Index(face, next_char(&s));
        const entry_t *e = NULL;
        vg_drv_err_t err = VG_DRV_OK;
        FT_Vector k;
        if (last && g && FT_HAS_KERNING(face) &&
            !FT_Get_Kerning(face, last, g, flags & FT_LOAD_NO_HINTING ? FT_KERNING_UNFITTED : FT_KERNING_DEFAULT, &k))
            pen += (float)k.x / 64;
        if (p->cache)
            err = cached(p, face, g, flags, pen, y, &e);
        if (!err && !e)
            err = load(p, face, g, flags, pen, y);
        if (err) {
            *p = before;
            return err;
        }
        pen += (float)(e ? e->advance : face->glyph->advance.x) / 64;
        last = g;
    }
    *x = pen;
    return VG_DRV_OK;
}

vg_draw_desc_t vg_ft_desc(uint32_t rgba)
{
    vg_draw_desc_t d;
    memset(&d, 0, sizeof d);
    d.sx = d.sy = 1;
    d.fill_paint.type       = VG_DRV_PAINT_FLAT;
    d.fill_paint.flat_color = rgba;
    d.blend_mode            = VG_REG_BLEND_SRC_OVER;
    d.aa_mode               = VG_AA_4X;
    return d;
}

vg_drv_err_t vg_ft_draw(vg_ctx_t ctx, const vg_ft_path_t *p, uintptr_t bus_addr, const vg_draw_desc_t *desc)
{
    if (!ctx || !p || !desc)
        return VG_DRV_BAD_HANDLE;
    if (!p->words)
        return VG_DRV_OK;
    vg_draw_desc_t d = *desc;
    d.fill_rule     = p->fill_rule;
    d.path_bus_addr = bus_addr;
    d.path_buf_size = (uint32_t)(p->words * 4);
    d.path_scale    = 1;
    d.path_bias     = 0;
    return vg_drv_draw_path(ctx, &d);
}
