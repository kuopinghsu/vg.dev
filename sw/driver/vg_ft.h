/*
 * vg_ft.h - FreeType adapter: draws glyph outlines with the core instead of FreeType's rasteriser.
 *
 * FreeType reads the font, hints and scales the outlines on the processor as usual.  The adapter
 * turns them into path data; the core fills them and blends them into any surface, or draws them
 * into a VG_DRV_FMT_A8 surface that holds glyph bitmaps for later.
 *
 *     vg_ft_path_t p;
 *     float x = 20, y = 100;                               // pen on the baseline, y grows downwards
 *     vg_ft_begin(&p, buf, sizeof buf, 0);
 *     vg_ft_add_text(&p, face, "Hello", &x, y, FT_LOAD_DEFAULT);
 *     vg_draw_desc_t d = vg_ft_desc(0x000000FF);           // black
 *     vg_ft_draw(ctx, &p, buf_bus_addr, &d);
 *
 * One path holds any number of glyphs, and one draw paints them all in order.  With a glyph cache
 * (vg_ft_cache_new()) a glyph is loaded, hinted and cut into lines only once.
 *
 * Programs that ask FreeType for bitmaps need no change: see vg_ft_render.h.
 *
 * Differences from FT_Render_Glyph():
 *   - The core takes 8 or 32 samples per pixel, FreeType the exact area, so the bytes are not the same.
 *   - There is no LCD mode.
 *   - On an sRGB surface the core blends in linear light.  Programs that blend the stored values instead
 *     get heavier dark text on a light ground.  A VG_DRV_FMT_A8 surface holds the plain coverage.
 *
 * Compile vg_ft.c with the flags of `pkg-config --cflags freetype2`.
 */
#ifndef VG_FT_H
#define VG_FT_H

#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_OUTLINE_H
#include "vg_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Greatest distance in pixels between a curve and the lines that replace it.  The core can divide
 * curves itself, but to 1/1024 pixel, which makes many more edges than text needs. */
#define VG_FT_TOLERANCE (1.0f / 16)

typedef struct vg_ft_cache *vg_ft_cache_t;

/* Path data of glyphs.  The fields are for reading only. */
typedef struct {
    uint32_t *buf;
    size_t    words, max;   /* used, available: 4 bytes each                                   */
    float     tolerance;
    int       glyphs;       /* glyphs with an outline; a space has none                        */
    uint32_t  fill_rule;    /* of all glyphs                                                   */
    uint32_t  edges;        /* lines of the largest glyph.  More than the core's edge store has
                             * (4096): set VG_REG_TILE_LIST_ADDR to a buffer of 4 MiB          */
    vg_ft_cache_t cache;    /* or NULL                                                         */
} vg_ft_path_t;

/**
 * vg_ft_begin - Start an empty path.
 * @buf:       DMA-coherent memory, a multiple of 4.  Text at 16 pixels takes about 400 bytes per glyph.
 * @tolerance: in pixels, 0 for VG_FT_TOLERANCE.  Divide it by the scale if the draw enlarges the path.
 */
void vg_ft_begin(vg_ft_path_t *p, void *buf, size_t bytes, float tolerance);

/**
 * vg_ft_add_outline - Add one outline, such as &face->glyph->outline.
 * @x, @y: pen position in pixels, y downwards.  Fractions are kept, there is no rounding.
 * Returns VG_DRV_OUT_OF_MEMORY if it does not fit, VG_DRV_UNSUPPORTED if its fill rule is not that of
 * the glyphs in front of it.  In both cases the path is unchanged: draw it, begin a new one, try again.
 */
vg_drv_err_t vg_ft_add_outline(vg_ft_path_t *p, const FT_Outline *outline, float x, float y);

/**
 * vg_ft_add_text - Load the glyphs of a line of text and add them.
 * @face:  with its size set
 * @utf8:  text up to the 0; bytes that are not UTF-8 show as U+FFFD
 * @x:     pen position in pixels; moves behind the text
 * @flags: FT_LOAD_* for FT_Load_Glyph()
 * Uses the advance widths and the kern table of the font.  For anything beyond that (ligatures, Arabic,
 * GPOS kerning) let a shaping library place the glyphs and call vg_ft_add_outline() for each.
 * Returns what vg_ft_add_outline() returns, VG_DRV_UNSUPPORTED also for a glyph that is a bitmap, and
 * VG_DRV_ILLEGAL_ARG if FreeType cannot load one.  On an error the path and x are unchanged.
 */
vg_drv_err_t vg_ft_add_text(vg_ft_path_t *p, FT_Face face, const char *utf8, float *x, float y, FT_Int32 flags);

/**
 * vg_ft_cache_new - Make a cache of outlines that are ready for the core.
 * @bytes: ordinary memory for it.  A glyph at 16 pixels takes about 400 bytes.
 *
 * It keeps outlines and not bitmaps because the core fills a glyph in half the time that it needs to copy
 * one, and because an outline suits every position, colour and matrix.  Glyphs differ by face, size, load
 * flags and tolerance.  If the cache is full, it starts again from empty.
 * Returns NULL if there is no memory.
 */
vg_ft_cache_t vg_ft_cache_new(size_t bytes);
void          vg_ft_cache_free(vg_ft_cache_t cache);

/**
 * vg_ft_cache_clear - Forget all glyphs.
 * Needed after FT_Done_Face(), as a new face can get the same address, and after everything else that
 * changes the outlines of a face, such as FT_Set_Transform() or other coordinates of a variable font.
 */
void vg_ft_cache_clear(vg_ft_cache_t cache);

/**
 * vg_ft_cache_stats - Glyphs found and glyphs loaded since vg_ft_cache_new().
 */
void vg_ft_cache_stats(vg_ft_cache_t cache, uint32_t *hits, uint32_t *misses);

/**
 * vg_ft_use_cache - Let vg_ft_add_text() take its glyphs from a cache, or from FreeType again (NULL).
 * Call it behind vg_ft_begin().  The path is the same with and without a cache, byte for byte.
 */
void vg_ft_use_cache(vg_ft_path_t *p, vg_ft_cache_t cache);

/**
 * vg_ft_desc - A draw in one colour, blended over the surface, not transformed.
 * Change the fields to draw with a gradient, a pattern, a mask or a matrix.  The edges have 8 samples:
 * the filter of VG_AA_8X, with 32, is wider than a pixel and blurs the stems that hinting has made sharp.
 */
vg_draw_desc_t vg_ft_desc(uint32_t rgba);

/**
 * vg_ft_draw - Draw the path; does nothing if it is empty.
 * @bus_addr: bus address of the path's buffer.  It must stay unchanged until the draw is done.
 * @desc:     path and fill rule in it are ignored.
 */
vg_drv_err_t vg_ft_draw(vg_ctx_t ctx, const vg_ft_path_t *p, uintptr_t bus_addr, const vg_draw_desc_t *desc);

#ifdef __cplusplus
}
#endif

#endif /* VG_FT_H */
