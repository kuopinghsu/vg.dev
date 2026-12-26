/*
 * vg_ft_render.h - the core as a renderer module of FreeType.
 *
 * After vg_ft_render_install() FreeType lets the core turn outlines into bitmaps: FT_Render_Glyph(),
 * FT_LOAD_RENDER, FT_Glyph_To_Bitmap(), and FreeType's own caches (FTC_SBitCache_Lookup() and
 * FTC_ImageCache with bitmaps), which then ask the core only for glyphs that they don't hold.  Programs
 * need no change.  The bitmaps have the same size and position as FreeType's own; the bytes differ a
 * little, see vg_ft.h.
 *
 * The core does FT_RENDER_MODE_NORMAL and _LIGHT.  FreeType goes on doing the other modes, FT_Outline_*
 * functions, and every glyph that the core cannot take: too large for the memory, more than 4096 lines,
 * a command list of the program is open, or the core reports an error.
 *
 * Every glyph is a start of its own, and the processor waits for it.  Text that goes straight to the
 * screen is faster with vg_ft_add_text(), which draws any number of glyphs with one start.
 */
#ifndef VG_FT_RENDER_H
#define VG_FT_RENDER_H

#include "vg_ft.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    vg_ctx_t  ctx;
    void     *mem;          /* DMA-coherent memory for a glyph: its path, its bitmap, 2 KB of commands   */
    uintptr_t bus_addr;     /* its bus address, a multiple of 64                                          */
    size_t    bytes;        /* its size; 64 KB is enough for most glyphs up to 200 pixels                */

    /* Waits until the core is idle, before and after each glyph.  NULL: vg_drv_finish() with a limit of
     * 1 s, which polls */
    vg_drv_err_t (*finish)(vg_ctx_t ctx, void *user);
    void        *user;
} vg_ft_render_t;

/**
 * vg_ft_render_install - Put the core in front of FreeType's own rasterisers.
 * @config: copied.  The context and the memory must live until the module is removed.
 *
 * Between two glyphs the program can draw with the same context: the render target is put back after
 * each one.  Like vg_drv_clear() it switches the scissor off.
 * As with every other use of the context, only one thread at a time may draw.
 */
FT_Error vg_ft_render_install(FT_Library library, const vg_ft_render_t *config);

/**
 * vg_ft_render_remove - Take the module out again.  FT_Done_FreeType() does it too.
 */
FT_Error vg_ft_render_remove(FT_Library library);

/**
 * vg_ft_render_count - Glyphs that the core has drawn since the module was installed.
 */
uint32_t vg_ft_render_count(FT_Library library);

#ifdef __cplusplus
}
#endif

#endif /* VG_FT_RENDER_H */
