/*
 * freetype/test_adapter.c - what vg_ft.h and vg_ft_render.h promise, without the core.
 *
 *   test_adapter FONT
 */
#include "vg_ft_render.h"
#include FT_GLYPH_H
#include FT_RENDER_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int bad;
static void expect(int ok, const char *what) { printf("%-72s %s\n", what, ok ? "ok" : "WRONG"); bad += !ok; }

static uint64_t S = 88172645463325252ull;
static int pick(int n) { S ^= S << 13; S ^= S >> 7; S ^= S << 17; return (int)((uint32_t)(S >> 11) % (uint32_t)n); }

static float word(const vg_ft_path_t *p, size_t i) { float f; memcpy(&f, &p->buf[i], 4); return f; }

/* Greatest distance of the points of a curve from the lines in the path */
static double distance(const vg_ft_path_t *p, const FT_Vector *v, int cubic)
{
    double worst = 0;
    for (int i = 0; i <= 400; i++) {
        double t = i / 400.0, s = 1 - t, x, y, best = 1e30;
        if (cubic) {
            double k[4] = { s * s * s, 3 * s * s * t, 3 * s * t * t, t * t * t };
            x = y = 0;
            for (int j = 0; j < 4; j++) { x += k[j] * v[j].x / 64; y -= k[j] * v[j].y / 64; }
        } else {
            x = (s * s * v[0].x + 2 * s * t * v[1].x + t * t * v[2].x) / 64;
            y = -(s * s * v[0].y + 2 * s * t * v[1].y + t * t * v[2].y) / 64;
        }
        for (size_t w = 0; w + 6 <= p->words - 1; w += 3) {
            double ax = word(p, w + 1), ay = word(p, w + 2), dx = word(p, w + 4) - ax, dy = word(p, w + 5) - ay;
            double l = dx * dx + dy * dy, u = l > 0 ? ((x - ax) * dx + (y - ay) * dy) / l : 0;
            u = u < 0 ? 0 : u > 1 ? 1 : u;
            double d = hypot(ax + u * dx - x, ay + u * dy - y);
            if (d < best) best = d;
        }
        if (best > worst) worst = best;
    }
    return worst;
}

/* ---- Glyph cache: the same path as without it, whatever its size ------------------------------------------ */
static void test_cache(FT_Face face, const char *font)
{
    static uint32_t a[1 << 16], b[1 << 16];
    static const size_t sizes[] = { 0, 100, 1500, 6000, 1 << 22 };
    static const FT_Int32 flags[] = { FT_LOAD_DEFAULT, FT_LOAD_NO_HINTING, FT_LOAD_TARGET_LIGHT, FT_LOAD_DEFAULT | FT_LOAD_RENDER };
    uint32_t hits, misses;
    int ok = 1;
    char s[120];
    for (int k = 0; k < 5; k++) {
        vg_ft_cache_t c = vg_ft_cache_new(sizes[k]);
        for (int i = 0; i < 400; i++) {
            char t[24];
            int n = pick(20);
            for (int j = 0; j < n; j++) t[j] = (char)(32 + pick(95));
            t[n] = 0;
            float x = (float)pick(10000) / 16 - 100, y = (float)pick(10000) / 7, u = x, tol = pick(2) ? 0 : 0.25f;
            FT_Int32 f = flags[pick(4)];
            vg_ft_path_t p, q;
            size_t room = pick(4) ? sizeof a : (size_t)pick(3000);      /* some do not fit */
            FT_Set_Pixel_Sizes(face, 0, (FT_UInt)(10 + 7 * pick(3)));
            vg_ft_begin(&p, a, room, tol);
            vg_ft_begin(&q, b, room, tol);
            vg_ft_use_cache(&q, c);
            vg_drv_err_t e = vg_ft_add_text(&p, face, t, &x, y, f), g = vg_ft_add_text(&q, face, t, &u, y, f);
            ok &= e == g && x == u && p.words == q.words && !memcmp(a, b, p.words * 4) && p.glyphs == q.glyphs && p.edges == q.edges && p.fill_rule == q.fill_rule;
        }
        vg_ft_cache_stats(c, &hits, &misses);
        if (k == 0) ok &= hits < misses;                /* only spaces fit into a cache without memory */
        if (k == 4) ok &= hits > 1000 && misses <= 95 * 3 * 3 * 2;      /* characters, sizes, flags, tolerances */
        vg_ft_cache_free(c);
    }
    snprintf(s, sizeof s, "cache: 5 sizes x 400 texts, same bytes as without (largest: %u hits, %u loads)", (unsigned)hits, (unsigned)misses);
    expect(ok, s);

    vg_ft_cache_t c = vg_ft_cache_new(1 << 16);
    vg_ft_path_t p, q;
    FT_Matrix slant = { 0x10000, 0x5000, 0, 0x10000 };
    float x = 0, u = 0;
    vg_ft_begin(&p, a, sizeof a, 0); vg_ft_use_cache(&p, c);
    ok = !vg_ft_add_text(&p, face, "slant", &x, 0, 0);
    FT_Set_Transform(face, &slant, NULL);
    vg_ft_cache_clear(c);
    x = 0;
    vg_ft_begin(&p, a, sizeof a, 0); vg_ft_use_cache(&p, c);
    vg_ft_begin(&q, b, sizeof b, 0);
    ok &= !vg_ft_add_text(&p, face, "slant", &x, 0, 0) && !vg_ft_add_text(&q, face, "slant", &u, 0, 0) && p.words == q.words && !memcmp(a, b, p.words * 4);
    FT_Set_Transform(face, NULL, NULL);
    vg_ft_cache_free(c);
    vg_ft_cache_free(NULL);
    expect(ok, "cache: vg_ft_cache_clear() after FT_Set_Transform()");

    /* One character in many sizes, from two faces that differ in the slant only: a small table is then full of
     * glyphs that differ in one part of the key, and the search often passes by the others.  Asked for again at
     * once, a glyph must be there. */
    FT_Face second;
    if (FT_New_Face(face->glyph->library, font, 0, &second)) { expect(0, "second face"); return; }
    FT_Set_Transform(second, &slant, NULL);
    c = vg_ft_cache_new(1 << 14);
    ok = 1;
    for (int i = 0; i < 6000; i++) {
        FT_Face f = pick(2) ? face : second;
        const char *t = pick(2) ? "l" : "i";
        uint32_t h0, h1, m0, m1;
        FT_Set_Pixel_Sizes(f, 0, (FT_UInt)(8 + pick(20)));
        for (int again = 0; again < 2; again++) {
            x = u = 0;
            vg_ft_begin(&p, a, sizeof a, 0);
            vg_ft_begin(&q, b, sizeof b, 0);
            vg_ft_use_cache(&q, c);
            vg_ft_cache_stats(c, &h0, &m0);
            ok &= !vg_ft_add_text(&p, f, t, &x, 0, FT_LOAD_NO_HINTING) && !vg_ft_add_text(&q, f, t, &u, 0, FT_LOAD_NO_HINTING);
            vg_ft_cache_stats(c, &h1, &m1);
            ok &= x == u && p.words == q.words && !memcmp(a, b, p.words * 4) && (!again || (h1 == h0 + 1 && m1 == m0));
        }
    }
    vg_ft_cache_free(c);
    FT_Done_Face(second);
    expect(ok, "cache: 80 glyphs that differ in face, size or letter only, found again");
}

/* ---- Renderer module on a device that only takes notes ------------------------------------------------- */
static uint32_t regs[0x1000 / 4], shadow[0x1000 / 4], glyph_mem[1 << 14] __attribute__((aligned(64))), own_list[1 << 10] __attribute__((aligned(64)));
static uint32_t ran[8];                         /* addresses of the lists in the order in which they ran */
static int runs, paint;
static vg_drv_err_t answer;
#define GLYPH_BUS 0x10000u
#define OWN_BUS   0x80000u
static vg_drv_err_t device(vg_ctx_t ctx, void *user)
{
    (void)ctx; (void)user;
    if (!regs[VG_REG_LIST_KICK / 4]) return VG_DRV_OK;
    regs[VG_REG_LIST_KICK / 4] = 0;
    uint32_t bus = regs[VG_REG_LIST_ADDR / 4], *l = bus == GLYPH_BUS ? glyph_mem : own_list;
    if (runs < 8) ran[runs] = bus;
    runs++;
    for (uint32_t i = 0; i < regs[VG_REG_LIST_SIZE / 4]; i++) {
        shadow[l[2 * i] / 4] = l[2 * i + 1];
        if (l[2 * i] == VG_REG_PATH_KICK && paint)  /* "draws": the whole bitmap in one value */
            memset((uint8_t *)glyph_mem + (shadow[VG_REG_SURF_ADDR / 4] - GLYPH_BUS), paint, shadow[VG_REG_SURF_WIDTH / 4] * shadow[VG_REG_SURF_HEIGHT / 4]);
    }
    return bus == GLYPH_BUS ? answer : VG_DRV_OK;
}

/* Two rendered glyphs.  0: the same bitmap, so FreeType made both; 1: the size and place are the same, all bytes of g
 * are those of the device, in memory of FreeType; -1: neither */
static int compare(FT_GlyphSlot g, FT_GlyphSlot h)
{
    if (g->format != h->format || g->bitmap_left != h->bitmap_left || g->bitmap_top != h->bitmap_top || g->bitmap.width != h->bitmap.width ||
        g->bitmap.rows != h->bitmap.rows || g->bitmap.pitch != h->bitmap.pitch || g->bitmap.pixel_mode != h->bitmap.pixel_mode || g->bitmap.num_grays != h->bitmap.num_grays) return -1;
    size_t n = g->bitmap.rows * (size_t)abs(g->bitmap.pitch), same = 0;
    if (!n || !memcmp(g->bitmap.buffer, h->bitmap.buffer, n)) return 0;
    for (size_t i = 0; i < n; i++) same += g->bitmap.buffer[i] == paint;
    int ours = g->bitmap.buffer >= (uint8_t *)glyph_mem && g->bitmap.buffer < (uint8_t *)glyph_mem + sizeof glyph_mem;
    return same == n && !ours ? 1 : -1;
}

/* Render the same glyph in both libraries and compare */
static int whose(FT_Face face, FT_Face plain, int ch, FT_Render_Mode mode)
{
    if (FT_Load_Char(face, (FT_ULong)ch, FT_LOAD_NO_BITMAP) || FT_Load_Char(plain, (FT_ULong)ch, FT_LOAD_NO_BITMAP)) return -1;
    if (FT_Render_Glyph(face->glyph, mode) || FT_Render_Glyph(plain->glyph, mode)) return -1;
    return compare(face->glyph, plain->glyph);
}

/* The same with an outline of n points in a zigzag, 20 pixels wide and high */
static int whose_zigzag(FT_Face face, FT_Face plain, int n)
{
    static FT_Vector v[5000];
    static unsigned char tags[5000];
    FT_Face f[2] = { face, plain };
    for (int i = 0; i < n; i++) {
        v[i].x = 1280 * i / n;
        v[i].y = i % 2 ? 1280 : 0;
        tags[i] = FT_CURVE_TAG_ON;
    }
    for (int k = 0; k < 2; k++) {
        if (FT_Load_Char(f[k], 'A', FT_LOAD_NO_BITMAP)) return -1;
        FT_Outline was = f[k]->glyph->outline, *o = &f[k]->glyph->outline;
        o->n_contours = 1;
        o->n_points = (short)n;
        o->points = v;
        o->tags = (void *)tags;
        o->contours[0] = (short)(n - 1);
        FT_Error err = FT_Render_Glyph(f[k]->glyph, FT_RENDER_MODE_NORMAL);
        f[k]->glyph->outline = was;
        if (err) return -1;
    }
    return compare(face->glyph, plain->glyph);
}

/* Least x, least y, greatest x, greatest y of a path of moves and lines */
static void extent(const uint32_t *w, size_t words, float *box)
{
    box[0] = box[1] = 1e9f;
    box[2] = box[3] = -1e9f;
    for (size_t i = 0; i + 3 <= words; i += 3) {
        float v[2];
        memcpy(v, &w[i + 1], 8);
        for (int k = 0; k < 2; k++) {
            box[k] = fminf(box[k], v[k]);
            box[k + 2] = fmaxf(box[k + 2], v[k]);
        }
    }
}

/* The renderer interface has an origin.  FreeType's public functions never use it, so call both modules directly:
 * a module begins with a pointer to its class. */
static int origin(FT_Library lib, FT_Library other, FT_Face face, FT_Face plain)
{
    static uint32_t want[1 << 14];
    FT_Module core = FT_Get_Module(lib, "vg-core"), smooth = FT_Get_Module(other, "smooth");
    if (!core || !smooth) return 0;
    int ok = 1;
    for (int i = 0; i < 200; i++) {
        FT_Vector o = { pick(2000) - 1000, pick(2000) - 1000 };
        FT_ULong ch = (FT_ULong)('A' + pick(26));
        if (FT_Load_Char(face, ch, FT_LOAD_NO_BITMAP) || FT_Load_Char(plain, ch, FT_LOAD_NO_BITMAP)) return 0;
        ok &= !(*(const FT_Renderer_Class **)core)->render_glyph((FT_Renderer)core, face->glyph, FT_RENDER_MODE_NORMAL, &o);
        ok &= !(*(const FT_Renderer_Class **)smooth)->render_glyph((FT_Renderer)smooth, plain->glyph, FT_RENDER_MODE_NORMAL, &o);
        ok &= compare(face->glyph, plain->glyph) == 1;
        /* The path that the core got lies where the moved outline does.  Not the same numbers: FreeType rounds
         * points between two curves towards 0, so a move can shift them by 1/64 pixel. */
        vg_ft_path_t p;
        FT_Outline_Translate(&face->glyph->outline, o.x, o.y);
        vg_ft_begin(&p, want, sizeof want, 0);
        ok &= !vg_ft_add_outline(&p, &face->glyph->outline, (float)-face->glyph->bitmap_left, (float)face->glyph->bitmap_top);
        float a[4], b[4];
        extent(glyph_mem + (shadow[VG_REG_PATH_ADDR / 4] - GLYPH_BUS) / 4, shadow[VG_REG_PATH_SIZE / 4] / 4, a);
        extent(want, p.words, b);
        for (int k = 0; k < 4; k++) ok &= fabsf(a[k] - b[k]) < 1.0f / 32;
    }
    return ok;
}

static void test_renderer(FT_Library lib, FT_Face face, const char *font)
{
    FT_Library other;
    FT_Face plain;
    vg_ctx_t ctx = vg_drv_init(regs);
    vg_ft_render_t r = { ctx, glyph_mem, GLYPH_BUS, sizeof glyph_mem, device, NULL };
    if (FT_Init_FreeType(&other) || FT_New_Face(other, font, 0, &plain)) { expect(0, "second library"); return; }
    FT_Set_Pixel_Sizes(face, 0, 30);
    FT_Set_Pixel_Sizes(plain, 0, 30);
    vg_ft_render_t wrong = r;
    wrong.bus_addr += 4;
    int ok = vg_ft_render_install(lib, &wrong) && !vg_ft_render_count(lib) && !vg_ft_render_install(lib, &r) && vg_ft_render_install(lib, &r);
    expect(ok, "renderer: installs once, and only with aligned memory");

    vg_surface_t mine = { 0x40000000, 4096, 1000, 700, VG_DRV_FMT_BGRA8888, 0 }, now;
    vg_drv_set_surface(ctx, &mine);
    paint = 77;
    ok = 1;
    for (int ch = 33; ch < 127; ch++) ok &= whose(face, plain, ch, ch % 2 ? FT_RENDER_MODE_NORMAL : FT_RENDER_MODE_LIGHT) == 1;
    ok &= vg_ft_render_count(lib) == 94 && runs == 94;
    expect(ok, "renderer: all printable characters, size and place as FreeType's");
    vg_drv_get_surface(ctx, &now);
    ok = !memcmp(&now, &mine, sizeof now) && shadow[VG_REG_SURF_ADDR / 4] == 0x40000000 && shadow[VG_REG_SURF_WIDTH / 4] == 1000 && shadow[VG_REG_SURF_HEIGHT / 4] == 700 &&
         shadow[VG_REG_SURF_STRIDE / 4] == 4096 && shadow[VG_REG_SURF_FORMAT / 4] == VG_FMT_BGRA8888 && shadow[VG_REG_SCISSOR_EN / 4] == 0;
    expect(ok, "renderer: puts the render target of the program back");

    uint32_t count_before;
    FT_Glyph a, b;
    FT_Vector shift = { 37, 21 };
    ok = !FT_Load_Char(face, 'R', 0) && !FT_Get_Glyph(face->glyph, &a) && !FT_Load_Char(plain, 'R', 0) && !FT_Get_Glyph(plain->glyph, &b) &&
         !FT_Glyph_To_Bitmap(&a, FT_RENDER_MODE_NORMAL, &shift, 1) && !FT_Glyph_To_Bitmap(&b, FT_RENDER_MODE_NORMAL, &shift, 1);
    if (ok) {
        FT_BitmapGlyph x = (FT_BitmapGlyph)a, y = (FT_BitmapGlyph)b;
        ok = x->left == y->left && x->top == y->top && x->bitmap.width == y->bitmap.width && x->bitmap.rows == y->bitmap.rows && x->bitmap.buffer[0] == 77;
        FT_Done_Glyph(a);
        FT_Done_Glyph(b);
    }
    expect(ok, "renderer: FT_Glyph_To_Bitmap() with a shift");

    ok = origin(lib, other, face, plain);
    expect(ok, "renderer: called with an origin, 200 times");

    count_before = vg_ft_render_count(lib);
    ok = whose_zigzag(face, plain, 4000) == 1 && whose_zigzag(face, plain, 4200) == 0 && vg_ft_render_count(lib) == count_before + 1;
    expect(ok, "renderer: more than 4096 lines come from FreeType");

    /* a list of the program is in work: it must run before that of the glyph */
    runs = 0;
    vg_drv_list_begin(ctx, own_list, OWN_BUS, sizeof own_list);
    vg_drv_clear(ctx, 0, 0, 10, 10, 0);
    vg_drv_list_end(ctx);
    ok = whose(face, plain, 'A', FT_RENDER_MODE_NORMAL) == 1 && runs == 2 && ran[0] == OWN_BUS && ran[1] == GLYPH_BUS;
    expect(ok, "renderer: waits for a list of the program that is in work");

    /* what FreeType does itself */
    runs = 0;
    uint32_t count = vg_ft_render_count(lib);
    vg_drv_list_begin(ctx, own_list, OWN_BUS, sizeof own_list);
    vg_drv_clear(ctx, 0, 0, 10, 10, 0);
    ok = whose(face, plain, 'B', FT_RENDER_MODE_NORMAL) == 0 && runs == 0;
    ok &= !vg_drv_list_end(ctx) && !device(ctx, NULL) && runs == 1 && ran[0] == OWN_BUS && regs[VG_REG_LIST_SIZE / 4] > 5;
    expect(ok, "renderer: leaves an open list of the program alone, FreeType draws");
    ok = whose(face, plain, 'C', FT_RENDER_MODE_MONO) == 0 && whose(face, plain, 'C', FT_RENDER_MODE_LCD) == 0 && whose(face, plain, 'C', FT_RENDER_MODE_LCD_V) == 0 &&
         whose(face, plain, ' ', FT_RENDER_MODE_NORMAL) == 0;
    expect(ok, "renderer: mono, LCD and empty glyphs come from FreeType");
    answer = VG_DRV_HW_ERROR;
    ok = whose(face, plain, 'D', FT_RENDER_MODE_NORMAL) == 0;
    answer = VG_DRV_TIMEOUT;
    ok &= whose(face, plain, 'E', FT_RENDER_MODE_NORMAL) == 0;
    answer = VG_DRV_OK;
    ok &= whose(face, plain, 'F', FT_RENDER_MODE_NORMAL) == 1;
    expect(ok, "renderer: after an error or a timeout FreeType draws the glyph");
    FT_Set_Pixel_Sizes(face, 0, 400);
    FT_Set_Pixel_Sizes(plain, 0, 400);
    ok = whose(face, plain, 'W', FT_RENDER_MODE_NORMAL) == 0;
    expect(ok, "renderer: a glyph too large for the memory comes from FreeType");
    FT_Set_Pixel_Sizes(face, 0, 30);
    FT_Set_Pixel_Sizes(plain, 0, 30);
    static unsigned char x[40 * 40], y[40 * 40];
    FT_Bitmap bx = { 40, 40, 40, x, 256, FT_PIXEL_MODE_GRAY, 0, NULL }, by = bx;
    by.buffer = y;
    ok = !FT_Load_Char(face, 'G', 0) && !FT_Outline_Get_Bitmap(lib, &face->glyph->outline, &bx) && !FT_Load_Char(plain, 'G', 0) &&
         !FT_Outline_Get_Bitmap(other, &plain->glyph->outline, &by) && !memcmp(x, y, sizeof x);
    int inked = 0;
    for (size_t i = 0; i < sizeof x; i++)
        inked += x[i] != 0;
    expect(ok && inked > 100 && vg_ft_render_count(lib) == count + 1, "renderer: FT_Outline_Get_Bitmap() stays with FreeType");

    ok = !vg_ft_render_remove(lib) && vg_ft_render_remove(lib) && !vg_ft_render_count(lib) && whose(face, plain, 'H', FT_RENDER_MODE_NORMAL) == 0 &&
         !vg_ft_render_install(lib, &r) && whose(face, plain, 'H', FT_RENDER_MODE_NORMAL) == 1;
    expect(ok, "renderer: removed and installed again");
    vg_drv_release(ctx);
    FT_Done_Face(plain);
    FT_Done_FreeType(other);        /* the module in lib goes with FT_Done_FreeType(lib) */
}

int main(int argc, char **argv)
{
    static uint32_t a[1 << 16], b[1 << 16];
    FT_Library lib;
    FT_Face face;
    vg_ft_path_t p, q;
    if (argc < 2 || FT_Init_FreeType(&lib) || FT_New_Face(lib, argv[1], 0, &face) || FT_Set_Pixel_Sizes(face, 0, 20)) {
        fprintf(stderr, "usage: %s FONT\n", argv[0]);
        return 2;
    }
    for (int c = 'A'; c <= 'Z'; c++) {
        if (!FT_Get_Char_Index(face, c)) {
            fprintf(stderr, "%s has no Latin letters, which this test needs\n", argv[1]);
            return 2;
        }
    }

    /* curves: random ones, three tolerances */
    for (int cubic = 0; cubic < 2; cubic++) {
        double most = 0;
        long lines = 0;
        for (int i = 0; i < 3000; i++) {
            float tol = i % 3 == 0 ? 1.0f / 16 : i % 3 == 1 ? 0.25f : 0.01f;
            FT_Vector v[4];
            unsigned char tags[4] = { FT_CURVE_TAG_ON, cubic ? FT_CURVE_TAG_CUBIC : FT_CURVE_TAG_CONIC, FT_CURVE_TAG_CUBIC, FT_CURVE_TAG_ON };
            int range = 1 << (6 + pick(8)), n = cubic ? 4 : 3;
            for (int j = 0; j < 4; j++) { v[j].x = pick(range) - range / 2; v[j].y = pick(range) - range / 2; }
            if (!cubic) tags[2] = FT_CURVE_TAG_ON;
            FT_Outline o;
            memset(&o, 0, sizeof o);
            o.n_contours = 1; o.n_points = (short)n; o.points = v; o.tags = (void *)tags;
            short last = (short)(n - 1);
            o.contours = (void *)&last;
            vg_ft_begin(&p, a, sizeof a, tol);
            if (vg_ft_add_outline(&p, &o, 0, 0)) { most = 1e9; break; }
            double d = distance(&p, v, cubic) / tol;
            if (d > most) most = d;
            lines += p.edges;
        }
        char s[80];
        snprintf(s, sizeof s, "3000 %s curves: at most %.2f of the tolerance away, %ld lines", cubic ? "cubic" : "quadratic", most, lines / 3000);
        expect(most <= 1.01 && most > 0.5, s);
    }

    /* text is the same as its glyphs one by one, at the same places */
    const char *t = "Wave AV, \xC3\xA9t\xC3\xA9 \xE2\x82\xAC";
    static const FT_ULong chars[] = { 'W','a','v','e',' ','A','V',',',' ', 0xE9, 't', 0xE9, ' ', 0x20AC };
    float x = 3.5f, pen = 3.5f;
    vg_ft_begin(&p, a, sizeof a, 0);
    vg_ft_begin(&q, b, sizeof b, 0);
    int err = vg_ft_add_text(&p, face, t, &x, 40.25f, FT_LOAD_DEFAULT);
    FT_UInt before = 0;
    for (int i = 0; i < 14; i++) {
        FT_UInt g = FT_Get_Char_Index(face, chars[i]);
        FT_Vector k = { 0, 0 };
        if (before && g && FT_HAS_KERNING(face)) FT_Get_Kerning(face, before, g, FT_KERNING_DEFAULT, &k);
        pen += (float)k.x / 64;
        err |= FT_Load_Glyph(face, g, FT_LOAD_NO_BITMAP) || vg_ft_add_outline(&q, &face->glyph->outline, pen, 40.25f);
        pen += (float)face->glyph->advance.x / 64;
        before = g;
    }
    expect(!err && x == pen && p.words == q.words && !memcmp(a, b, p.words * 4) && p.glyphs == 11 && q.glyphs == 11, "text equals its glyphs one by one");

    /* every size of buffer that is too small: nothing changes, nothing behind the end is written */
    size_t need = p.words;
    int ok = 1;
    for (size_t n = 0; n <= need; n++) {
        for (size_t i = 0; i < need + 8; i++) b[i] = 0xABABABAB;
        vg_ft_begin(&q, b, n * 4, 0);
        float z = 3.5f;
        vg_ft_path_t was = q;
        vg_drv_err_t e = vg_ft_add_text(&q, face, t, &z, 40.25f, FT_LOAD_DEFAULT);
        if (n < need) ok &= e == VG_DRV_OUT_OF_MEMORY && z == 3.5f && !memcmp(&was, &q, sizeof q);
        else ok &= e == VG_DRV_OK && q.words == need;
        for (size_t i = n; i < need + 8; i++) ok &= b[i] == 0xABABABAB;
    }
    for (size_t n = 0; n < 40; n++) {           /* the same for a single outline behind another one */
        FT_Load_Char(face, 'l', FT_LOAD_DEFAULT);
        vg_ft_begin(&q, b, sizeof b, 0);
        ok &= !vg_ft_add_outline(&q, &face->glyph->outline, 1, 2);
        q.max = q.words + n;
        FT_Load_Char(face, 'O', FT_LOAD_DEFAULT);
        vg_ft_path_t was = q;
        ok &= vg_ft_add_outline(&q, &face->glyph->outline, 1, 2) == VG_DRV_OUT_OF_MEMORY && !memcmp(&was, &q, sizeof q);
    }
    expect(ok, "a buffer that is too small: error, path unchanged, nothing written behind it");

    /* UTF-8: every character of the font by its code, and damaged text */
    FT_UInt g;
    long count = 0;
    ok = 1;
    for (FT_ULong c = FT_Get_First_Char(face, &g); g; c = FT_Get_Next_Char(face, c, &g)) {
        char s[5] = { 0 };
        if (!c || (c >= 0xD800 && c < 0xE000)) continue;
        if (c < 0x80) s[0] = (char)c;
        else if (c < 0x800) { s[0] = (char)(0xC0 | c >> 6); s[1] = (char)(0x80 | (c & 63)); }
        else if (c < 0x10000) { s[0] = (char)(0xE0 | c >> 12); s[1] = (char)(0x80 | (c >> 6 & 63)); s[2] = (char)(0x80 | (c & 63)); }
        else { s[0] = (char)(0xF0 | c >> 18); s[1] = (char)(0x80 | (c >> 12 & 63)); s[2] = (char)(0x80 | (c >> 6 & 63)); s[3] = (char)(0x80 | (c & 63)); }
        x = 0;
        vg_ft_begin(&p, a, sizeof a, 0);
        vg_ft_begin(&q, b, sizeof b, 0);
        ok &= !vg_ft_add_text(&p, face, s, &x, 0, FT_LOAD_NO_HINTING);
        ok &= !FT_Load_Glyph(face, g, FT_LOAD_NO_HINTING | FT_LOAD_NO_BITMAP) && !vg_ft_add_outline(&q, &face->glyph->outline, 0, 0);
        ok &= p.words == q.words && !memcmp(a, b, p.words * 4) && x == (float)face->glyph->advance.x / 64;
        count++;
    }
    char s[80];
    snprintf(s, sizeof s, "UTF-8: all %ld characters of the font", count);
    expect(ok && count > 90, s);
    static const struct { const char *text; int shown; } damaged[] = {
        { "\x80", 1 }, { "\xC3", 1 }, { "\xE2\x82", 2 }, { "\xF0\x9F\x98", 3 }, { "\xC0\x80", 2 }, { "\xE0\x80\x80", 3 },
        { "\xED\xA0\x80", 3 }, { "\xF4\x90\x80\x80", 4 }, { "\xFF\xFE", 2 }, { "\xC3g", 2 },
    };
    ok = 1;
    for (int i = 0; i < 10; i++) {
        char *heap = strdup(damaged[i].text);           /* a read behind its end is found by the sanitiser */
        float w = 0, r = 0;
        vg_ft_begin(&p, a, sizeof a, 0);
        ok &= !vg_ft_add_text(&p, face, heap, &w, 0, FT_LOAD_NO_HINTING);
        for (int j = 0; j < damaged[i].shown; j++) {
            FT_UInt u = FT_Get_Char_Index(face, i == 9 && j == 1 ? 'g' : 0xFFFD);
            ok &= !FT_Load_Glyph(face, u, FT_LOAD_NO_HINTING);
            r += (float)face->glyph->advance.x / 64;
        }
        ok &= w == r;
        free(heap);
    }
    expect(ok, "damaged UTF-8: one U+FFFD for every byte that does not belong there");

    /* the rest */
    x = 1;
    vg_ft_begin(&p, a, sizeof a, 0);
    ok = !vg_ft_add_text(&p, face, "", &x, 0, 0) && x == 1 && !vg_ft_add_text(&p, face, "  ", &x, 0, 0) && x > 1 && !p.words && !p.glyphs;
    expect(ok, "empty text and spaces: no path, the pen moves");
    ok = !FT_Load_Char(face, 'O', FT_LOAD_NO_BITMAP) && !vg_ft_add_outline(&p, &face->glyph->outline, 0, 0);
    q = p;
    face->glyph->outline.flags ^= FT_OUTLINE_EVEN_ODD_FILL;
    ok &= vg_ft_add_outline(&p, &face->glyph->outline, 0, 0) == VG_DRV_UNSUPPORTED && !memcmp(&p, &q, sizeof p);
    vg_ft_begin(&p, a, sizeof a, 0);
    ok &= !vg_ft_add_outline(&p, &face->glyph->outline, 0, 0) && p.fill_rule != q.fill_rule;
    expect(ok, "another fill rule needs another path");

    /* the draw: registers as the core needs them */
    static uint32_t mmio[0x1000 / 4];
    vg_ctx_t ctx = vg_drv_init(mmio);
    vg_draw_desc_t d = vg_ft_desc(0x11223344);
    ok = !vg_ft_draw(ctx, &p, 0x1000, &d) && mmio[VG_REG_PATH_ADDR / 4] == 0x1000 && mmio[VG_REG_PATH_SIZE / 4] == p.words * 4 &&
         mmio[VG_REG_FILL_RULE / 4] == p.fill_rule && mmio[VG_REG_FILL_COLOR / 4] == 0x11223344 && mmio[VG_REG_PATH_KICK / 4] == 1;
    mmio[VG_REG_PATH_KICK / 4] = 0;
    vg_ft_begin(&p, a, sizeof a, 0);
    ok &= !vg_ft_draw(ctx, &p, 0x1000, &d) && mmio[VG_REG_PATH_KICK / 4] == 0;
    expect(ok, "draw: address, size, fill rule, colour; an empty path starts nothing");
    vg_drv_release(ctx);
    test_cache(face, argv[1]);
    test_renderer(lib, face, argv[1]);
    FT_Done_Face(face);
    FT_Done_FreeType(lib);
    return bad != 0;
}
