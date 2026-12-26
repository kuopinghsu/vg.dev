/*
 * freetype/main.c - text from a font file, drawn by the core through the FreeType adapter (vg_ft.h).
 *
 *   freetype FONT [PICTURE.ppm]
 *
 * First a picture: lines of text in several sizes, a heading with a gradient, and one word drawn
 * many times with other matrices.  Everything is one command list made by the driver.
 *
 * Then a page of text, drawn several times with a glyph cache.
 *
 * Then the core as FreeType's renderer (vg_ft_render.h), with FreeType's own bitmap cache on top.
 *
 * Checks: the printable ASCII characters as 8-bit glyph bitmaps, drawn by the core and by FreeType's own
 * rasteriser.  The bytes differ a little (see vg_ft.h), the shapes must not.
 *
 * The device is the C model, or the RTL if the program is linked with it (make rtl-freetype).
 */
#include "vg_cmodel.h"
#include "vg_ft_render.h"
#include FT_CACHE_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* ---- The board: memory on a bus, and the registers of the core --------------------------------------- */
#define W 640
#define H 480
#define BUS 0x40000000u         /* bus address of the memory */
enum { LIST = 0, GLYPH = 1 << 16, PATHS = 2 << 16, EDGES = 1 << 20, SURF = EDGES + (4 << 20), SIZE = SURF + W * H * 4 };
static uint8_t mem[SIZE] __attribute__((aligned(64)));
static uint32_t mmio[0x1000 / 4];
static vg_cmodel_t core;
static vg_ctx_t drv;

static void *at(void *user, uint32_t a) { (void)user; return a - BUS < SIZE ? mem + (a - BUS) : NULL; }

static void check(int err, const char *what)
{
    if (!err) return;
    fprintf(stderr, "%s: error %d\n", what, err);
    exit(1);
}

/* Wait for the core.  On a real board the driver writes to the core itself, and this is vg_drv_finish() or
 * a wait for the interrupt; here the start of the list has to be passed on to the model. */
static vg_drv_err_t finish(vg_ctx_t ctx, void *user)
{
    (void)user;
    if (mmio[VG_REG_LIST_KICK / 4]) {
        mmio[VG_REG_LIST_KICK / 4] = 0;
        vg_cmodel_reg_write(core, VG_REG_LIST_ADDR, mmio[VG_REG_LIST_ADDR / 4]);
        vg_cmodel_reg_write(core, VG_REG_LIST_SIZE, mmio[VG_REG_LIST_SIZE / 4]);
        vg_cmodel_reg_write(core, VG_REG_LIST_KICK, 1);
        mmio[VG_REG_STATUS / 4] = vg_cmodel_reg_read(core, VG_REG_STATUS);
    }
    return vg_drv_finish(ctx, 1000);
}

/* A list of operations */
static uint32_t used;                           /* of the memory for paths */
static void begin(uint32_t stride, vg_drv_fmt_t format)
{
    vg_surface_t s = { BUS + SURF, stride, W, H, format, 0 };
    used = PATHS;
    check(vg_drv_list_begin(drv, (uint32_t *)(mem + LIST), BUS + LIST, GLYPH - LIST), "vg_drv_list_begin");
    check(vg_drv_set_surface(drv, &s), "vg_drv_set_surface");
    vg_drv_write_reg(drv, VG_REG_TILE_LIST_ADDR, BUS + EDGES);
}
static void end(void)
{
    check(vg_drv_list_end(drv), "vg_drv_list_end");
    check(finish(drv, NULL), "finish");
}

/* ---- Text ---------------------------------------------------------------------------------------------- */
static FT_Face face;

/* Paths lie one behind the other in memory until their list is done. */
static void path_begin(vg_ft_path_t *p) { vg_ft_begin(p, mem + used, EDGES - used, 0); }
static uint32_t path_end(const vg_ft_path_t *p) { uint32_t a = BUS + used; used += (uint32_t)p->words * 4; return a; }

static float text(const char *s, int size, float x, float y, const vg_draw_desc_t *d)
{
    vg_ft_path_t p;
    path_begin(&p);
    check(FT_Set_Pixel_Sizes(face, 0, (FT_UInt)size), "FT_Set_Pixel_Sizes");
    check(vg_ft_add_text(&p, face, s, &x, y, FT_LOAD_DEFAULT), "vg_ft_add_text");
    check(vg_ft_draw(drv, &p, path_end(&p), d), "vg_ft_draw");
    return x;
}

static void picture(const char *file)
{
    begin(W * 4, VG_DRV_FMT_RGBA8888);
    vg_drv_clear(drv, 0, 0, W, H, 0xFFFFFFFF);

    vg_draw_desc_t d = vg_ft_desc(0);           /* a gradient instead of a colour */
    d.fill_paint.type = VG_DRV_PAINT_LINEAR;
    d.fill_paint.x0 = 20; d.fill_paint.x1 = 560;
    d.fill_paint.num_stops = 3;
    d.fill_paint.stops[0].rgba = 0x0B4F9EFF;
    d.fill_paint.stops[1].rgba = 0xB0217AFF; d.fill_paint.stops[1].offset = 0.5f;
    d.fill_paint.stops[2].rgba = 0xE07010FF; d.fill_paint.stops[2].offset = 1;
    text("FreeType to OpenVG", 60, 20, 70, &d);

    static const int sizes[] = { 10, 12, 14, 16, 20, 24, 32 };
    float y = 86;
    for (int i = 0; i < 7; i++) {
        char s[80];
        y += (float)sizes[i] * 1.4f;
        snprintf(s, sizeof s, "%d px: The quick brown fox jumps", sizes[i]);
        d = vg_ft_desc(0x202020FF);
        text(s, sizes[i], 20, y, &d);
    }
    d = vg_ft_desc(0x006644FF);
    text("Gr\xC3\xBC\xC3\x9F" "e, \xCE\x9A\xCE\xB1\xCE\xBB\xCE\xB7\xCE\xBC\xCE\xAD\xCF\x81\xCE\xB1, "
         "\xD0\x9F\xD1\x80\xD0\xB8\xD0\xB2\xD0\xB5\xD1\x82", 24, 20, y + 44, &d);

    /* One path, many draws: only the matrix and the colour change, FreeType is not asked again */
    vg_ft_path_t p;
    float x = 30;
    path_begin(&p);
    check(FT_Set_Pixel_Sizes(face, 0, 22), "FT_Set_Pixel_Sizes");
    check(vg_ft_add_text(&p, face, "rotation", &x, 7, FT_LOAD_NO_HINTING), "vg_ft_add_text");
    uint32_t bus = path_end(&p);
    for (int i = 0; i < 12; i++) {
        float a = (float)i * 0.5235988f, c = cosf(a), s = sinf(a);
        d = vg_ft_desc(i % 3 == 0 ? 0xC02020C0 : i % 3 == 1 ? 0x2060C0C0 : 0x209040C0);
        d.sx = c; d.shx = -s; d.tx = 510;
        d.shy = s; d.sy = c;  d.ty = 350;
        check(vg_ft_draw(drv, &p, bus, &d), "vg_ft_draw");
    }
    end();

    FILE *f = fopen(file, "wb");
    if (!f) { perror(file); exit(1); }
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (int i = 0; i < W * H; i++) {
        uint32_t v;
        memcpy(&v, mem + SURF + 4 * i, 4);
        fputc((int)(v >> 24), f); fputc((int)(v >> 16 & 255), f); fputc((int)(v >> 8 & 255), f);
    }
    fclose(f);
    printf("%s: %u entries in the command list, %u bytes of paths\n", file, (unsigned)mmio[VG_REG_LIST_SIZE / 4], (unsigned)(used - PATHS));
}

/* ---- A page of text with a glyph cache ---------------------------------------------------------------- */
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec * 1e6 + (double)t.tv_nsec / 1e3; }

static int cache(void)
{
    static uint8_t first[W * H * 4];
    vg_ft_cache_t c = vg_ft_cache_new(1 << 20);
    uint32_t hits, misses, glyphs = 0;
    double us[3] = { 0 };
    int bad = 0;
    if (!c) return 1;
    for (int frame = 0; frame < 3; frame++) {       /* frame 0 without the cache, 1 fills it, 2 uses it */
        begin(W * 4, VG_DRV_FMT_RGBA8888);
        vg_drv_clear(drv, 0, 0, W, H, 0xFFFFFFFF);
        vg_ft_path_t p;
        path_begin(&p);
        vg_ft_use_cache(&p, frame ? c : NULL);
        check(FT_Set_Pixel_Sizes(face, 0, 14), "FT_Set_Pixel_Sizes");
        double t = now();
        for (int i = 0; i < 12; i++) {
            float x = 12.25f;
            check(vg_ft_add_text(&p, face, "The core fills this text from outlines that wait in the cache; FreeType is idle.", &x, 24 + 19 * (float)i, FT_LOAD_DEFAULT), "vg_ft_add_text");
        }
        us[frame] = now() - t;
        glyphs = (uint32_t)p.glyphs;
        vg_draw_desc_t d = vg_ft_desc(0x101040FF);
        check(vg_ft_draw(drv, &p, path_end(&p), &d), "vg_ft_draw");
        end();
        if (!frame) memcpy(first, mem + SURF, sizeof first);
        bad |= memcmp(first, mem + SURF, sizeof first) != 0;
    }
    vg_ft_cache_stats(c, &hits, &misses);
    printf("glyph cache: %u glyphs per page, %u loaded, %u found; processor time per glyph %.2f us without, %.2f us with it; "
           "pictures %s\n", (unsigned)glyphs, (unsigned)misses, (unsigned)hits, us[0] / glyphs, us[2] / glyphs, bad ? "DIFFER" : "equal");
    vg_ft_cache_free(c);
    return bad || misses > 40;
}

/* ---- The core as FreeType's renderer, under FreeType's own cache --------------------------------------- */
static const char *font;
static FT_Error request(FTC_FaceID id, FT_Library lib, FT_Pointer user, FT_Face *f) { (void)user; return FT_New_Face(lib, (const char *)id, 0, f); }

static int renderer(FT_Library lib)
{
    vg_ft_render_t r = { drv, mem + GLYPH, BUS + GLYPH, PATHS - GLYPH, finish, NULL };
    static uint8_t own[128][64 * 64];
    int size[128][5], bad = 0;
    double mean = 0;
    long pixels = 0;
    check(FT_Set_Pixel_Sizes(face, 0, 24), "FT_Set_Pixel_Sizes");
    for (int core_draws = 0; core_draws < 2; core_draws++) {
        if (core_draws) check(vg_ft_render_install(lib, &r), "vg_ft_render_install");
        for (int ch = 32; ch < 127; ch++) {
            check(FT_Load_Char(face, (FT_ULong)ch, FT_LOAD_RENDER), "FT_Load_Char");
            FT_GlyphSlot g = face->glyph;
            int s[5] = { (int)g->bitmap.width, (int)g->bitmap.rows, g->bitmap.pitch, g->bitmap_left, g->bitmap_top };
            if (s[0] > 64 || s[1] > 64) return 1;
            if (!core_draws) memcpy(size[ch], s, sizeof s);
            else bad |= memcmp(size[ch], s, sizeof s) != 0;
            for (int i = 0; i < s[0] * s[1] && !bad; i++) {
                int v = g->bitmap.buffer[i];
                if (!core_draws) own[ch][i] = (uint8_t)v;
                else { mean += abs(v - own[ch][i]); pixels += v || own[ch][i]; }
            }
        }
    }
    unsigned alone = vg_ft_render_count(lib);

    FTC_Manager m;
    FTC_SBitCache c;
    FTC_SBit b;
    FTC_ScalerRec scaler = { (FTC_FaceID)font, 0, 20, 1, 0, 0 };
    check(FTC_Manager_New(lib, 0, 0, 0, request, NULL, &m), "FTC_Manager_New");
    check(FTC_SBitCache_New(m, &c), "FTC_SBitCache_New");
    unsigned asked = 0, shown = 0;
    for (int round = 0; round < 10; round++)
        for (int ch = 33; ch < 127; ch++, asked++) {
            check(FTC_SBitCache_LookupScaler(c, &scaler, FT_LOAD_DEFAULT, FT_Get_Char_Index(face, (FT_ULong)ch), &b, NULL), "FTC_SBitCache_LookupScaler");
            shown += b->buffer != NULL;
        }
    unsigned drawn = vg_ft_render_count(lib) - alone;
    FTC_Manager_Done(m);
    check(vg_ft_render_remove(lib), "vg_ft_render_remove");
    mean /= pixels ? (double)pixels : 1;
    int ok = !bad && alone == 94 && drawn == 94 && shown == asked && mean < 20;
    printf("renderer module: %u glyphs drawn by the core, sizes and places %s, mean difference %.1f; "
           "FreeType's cache: %u glyphs asked for, %u drawn by the core%s\n", alone, bad ? "DIFFER" : "as FreeType's", mean, asked, drawn, ok ? "" : "  WRONG");
    return !ok;
}

/* ---- The same glyphs from the core and from FreeType ------------------------------------------------- */
static int bitmaps(int size, uint32_t aa)
{
    static uint8_t ref[W * H];
    memset(ref, 0, sizeof ref);
    check(FT_Set_Pixel_Sizes(face, 0, (FT_UInt)size), "FT_Set_Pixel_Sizes");
    begin(W, VG_DRV_FMT_A8);
    vg_drv_clear(drv, 0, 0, W, H, 0);
    vg_ft_path_t p;
    path_begin(&p);
    int x = size / 2, y = size * 5 / 4, count = 0;
    for (int ch = 33; ch < 127; ch++) {
        if (x + size * 3 / 2 > W) { x = size / 2; y += size * 3 / 2; }
        if (y + size / 2 > H) break;
        check(FT_Load_Char(face, (FT_ULong)ch, FT_LOAD_DEFAULT | FT_LOAD_NO_BITMAP), "FT_Load_Char");
        FT_GlyphSlot g = face->glyph;
        check(vg_ft_add_outline(&p, &g->outline, (float)x, (float)y), "vg_ft_add_outline");
        check(FT_Render_Glyph(g, FT_RENDER_MODE_NORMAL), "FT_Render_Glyph");
        for (int j = 0; j < (int)g->bitmap.rows; j++)
            for (int i = 0; i < (int)g->bitmap.width; i++) {
                int px = x + g->bitmap_left + i, py = y - g->bitmap_top + j;
                if (px >= 0 && px < W && py >= 0 && py < H) ref[py * W + px] |= g->bitmap.buffer[j * g->bitmap.pitch + i];
            }
        x += size * 3 / 2;
        count++;
    }
    vg_draw_desc_t d = vg_ft_desc(0xFFFFFFFF);  /* the A8 surface keeps the alpha: the coverage */
    d.aa_mode = aa;
    check(vg_ft_draw(drv, &p, path_end(&p), &d), "vg_ft_draw");
    end();

    const uint8_t *got = mem + SURF;
    long n = 0, diff = 0, a = 0, b = 0;
    int worst = 0;
    for (int i = 0; i < W * H; i++) {
        int e = abs(got[i] - ref[i]);
        n += got[i] || ref[i]; diff += e; a += got[i]; b += ref[i];
        if (e > worst) worst = e;
    }
    double mean = n ? (double)diff / (double)n : 255, ink = b ? 100.0 * (double)a / (double)b - 100 : 100;
    int ok = count && mean < 20 && fabs(ink) < 3;
    printf("%3d px, %2d samples: %2d glyphs, %4u bytes of path each; difference from FreeType's 0..255: "
           "mean %4.1f, greatest %3d, sum of all %+.1f %%%s\n", size, aa == VG_AA_8X ? 32 : 8, count,
           (unsigned)(p.words * 4 / (size_t)(count ? count : 1)), mean, worst, ink, ok ? "" : "  TOO MUCH");
    return !ok;
}

int main(int argc, char **argv)
{
    FT_Library lib;
    int bad = 0;
    if (argc < 2) { fprintf(stderr, "usage: %s FONT [PICTURE.ppm]\n", argv[0]); return 2; }
    check(FT_Init_FreeType(&lib), "FT_Init_FreeType");
    check(FT_New_Face(lib, argv[1], 0, &face), argv[1]);
    core = vg_cmodel_create(W, H);
    vg_cmodel_set_bus(core, at, NULL);
    drv = vg_drv_init(mmio);
    if (!core || !drv) return 1;

    font = argv[1];
    picture(argc > 2 ? argv[2] : "freetype.ppm");
    bad += cache();
    bad += renderer(lib);
    static const int sizes[] = { 12, 16, 24, 48 };
    for (int i = 0; i < 4; i++) { bad += bitmaps(sizes[i], VG_AA_4X); bad += bitmaps(sizes[i], VG_AA_8X); }

    vg_drv_release(drv);
    vg_cmodel_destroy(core);
    FT_Done_Face(face);
    FT_Done_FreeType(lib);
    return bad != 0;
}
