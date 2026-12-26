/*
 * vg_ft_render.c - the core as a renderer module of FreeType, see vg_ft_render.h.
 *
 * Uses the public headers of FreeType only.  A module returns Cannot_Render_Glyph for what it does not
 * do, and FreeType then asks the next renderer, in the end its own rasteriser.
 */
#include "vg_ft_render.h"

#include FT_MODULE_H
#include FT_RENDER_H
#include FT_BITMAP_H
#include FT_ERRORS_H

#include <stdlib.h>
#include <string.h>

#define NAME      "vg-core"
#define LIST_SIZE 2048          /* command list: about 90 entries of 8 bytes */
#define MAX_EDGES 4096          /* edge store of the core with its default parameters */

/* The installed modules.  FreeType hands a renderer to the functions below, but its fields are private. */
typedef struct node {
    FT_Module      module;
    vg_ft_render_t config;
    uint32_t       count;
    struct node   *next;
} node_t;
static node_t *nodes;

static node_t *node_of(FT_Module module)
{
    node_t *n = nodes;
    while (n && n->module != module)
        n = n->next;
    return n;
}

static void module_done(FT_Module module)
{
    for (node_t **n = &nodes; *n; n = &(*n)->next)
        if ((*n)->module == module) {
            node_t *gone = *n;
            *n = gone->next;
            free(gone);
            return;
        }
}

static vg_drv_err_t wait_idle(const vg_ft_render_t *c)
{
    return c->finish ? c->finish(c->ctx, c->user) : vg_drv_finish(c->ctx, 1000);
}

/* Path, clear and draw of one glyph into a w x h bitmap; left and top: its place in pixels, y upwards */
static vg_drv_err_t draw(const vg_ft_render_t *c, const FT_Outline *outline, long left, long top,
                         uint32_t w, uint32_t h, const FT_Vector *origin)
{
    uint32_t bitmap = (w * h + 63) & ~63u;      /* behind the commands; the path follows */
    if (c->bytes < LIST_SIZE + (size_t)bitmap)
        return VG_DRV_OUT_OF_MEMORY;
    uint8_t *mem = (uint8_t *)c->mem;
    size_t at = LIST_SIZE + bitmap;

    vg_ft_path_t p;
    vg_ft_begin(&p, mem + at, c->bytes - at, 0);
    vg_drv_err_t err = vg_ft_add_outline(&p, outline, (float)(origin ? origin->x : 0) / 64 - (float)left,
                                         (float)top - (float)(origin ? origin->y : 0) / 64);
    if (err)
        return err;
    if (p.edges > MAX_EDGES)
        return VG_DRV_UNSUPPORTED;

    vg_surface_t before, s;
    memset(&s, 0, sizeof s);
    s.bus_addr = c->bus_addr + LIST_SIZE;
    s.stride   = s.width = w;                   /* no gap between the rows, like FreeType's bitmaps */
    s.height   = h;
    s.format   = VG_DRV_FMT_A8;
    vg_draw_desc_t d = vg_ft_desc(0xFFFFFFFFu); /* an A8 surface keeps alpha: the coverage */

    vg_drv_get_surface(c->ctx, &before);
    err = vg_drv_list_begin(c->ctx, (uint32_t *)c->mem, c->bus_addr, LIST_SIZE);
    if (err)
        return err;                             /* the program is filling a list of its own */
    err = vg_drv_set_surface(c->ctx, &s);
    if (!err)
        err = vg_drv_clear(c->ctx, 0, 0, (int)w, (int)h, 0);
    if (!err)
        err = vg_ft_draw(c->ctx, &p, c->bus_addr + at, &d);
    if (before.width)
        vg_drv_set_surface(c->ctx, &before);
    /* The core ignores the start of a list while another one is in work.  An error of what the program drew
     * before is not one of this glyph, but without an idle core there is no glyph. */
    vg_drv_err_t end = wait_idle(c);
    if (end == VG_DRV_HW_ERROR)
        end = VG_DRV_OK;
    if (end) {
        vg_drv_list_cancel(c->ctx);
        return end;
    }
    end = vg_drv_list_end(c->ctx);
    if (!end)
        end = wait_idle(c);
    return err ? err : end;
}

static FT_Error render(FT_Renderer renderer, FT_GlyphSlot slot, FT_Render_Mode mode, const FT_Vector *origin)
{
    node_t *n = node_of((FT_Module)renderer);
    if (slot->format != FT_GLYPH_FORMAT_OUTLINE)
        return FT_Err_Invalid_Argument;
    /* a bitmap that belongs to the slot already would be freed together with ours */
    if (!n || (mode != FT_RENDER_MODE_NORMAL && mode != FT_RENDER_MODE_LIGHT) || slot->bitmap.buffer ||
        slot->outline.n_contours <= 0)
        return FT_Err_Cannot_Render_Glyph;

    /* the pixels that the outline can touch, as FreeType computes them */
    FT_BBox b;
    FT_Outline_Get_CBox(&slot->outline, &b);
    long ox = origin ? origin->x : 0, oy = origin ? origin->y : 0;
    long left = (b.xMin + ox) >> 6, right = (b.xMax + ox + 63) >> 6;
    long bottom = (b.yMin + oy) >> 6, top = (b.yMax + oy + 63) >> 6;
    if (left >= right || bottom >= top || right - left > 4096 || top - bottom > 4096 || left < -32768 || right > 32767 ||
        bottom < -32768 || top > 32767)
        return FT_Err_Cannot_Render_Glyph;
    uint32_t w = (uint32_t)(right - left), h = (uint32_t)(top - bottom);
    if (draw(&n->config, &slot->outline, left, top, w, h, origin))
        return FT_Err_Cannot_Render_Glyph;

    FT_Bitmap was = slot->bitmap;
    slot->bitmap.rows       = h;
    slot->bitmap.width      = w;
    slot->bitmap.pitch      = (int)w;
    slot->bitmap.buffer     = (unsigned char *)n->config.mem + LIST_SIZE;
    slot->bitmap.num_grays  = 256;
    slot->bitmap.pixel_mode = FT_PIXEL_MODE_GRAY;
    slot->format = FT_GLYPH_FORMAT_BITMAP;
    FT_Error err = FT_GlyphSlot_Own_Bitmap(slot);       /* a copy in FreeType's own memory */
    if (err) {
        slot->bitmap = was;
        slot->format = FT_GLYPH_FORMAT_OUTLINE;
        return err;
    }
    slot->bitmap_left = (FT_Int)left;
    slot->bitmap_top  = (FT_Int)top;
    n->count++;
    return FT_Err_Ok;
}

static FT_Error transform(FT_Renderer renderer, FT_GlyphSlot slot, const FT_Matrix *matrix, const FT_Vector *delta)
{
    (void)renderer;
    if (slot->format != FT_GLYPH_FORMAT_OUTLINE)
        return FT_Err_Invalid_Argument;
    if (matrix)
        FT_Outline_Transform(&slot->outline, matrix);
    if (delta)
        FT_Outline_Translate(&slot->outline, delta->x, delta->y);
    return FT_Err_Ok;
}

static void get_cbox(FT_Renderer renderer, FT_GlyphSlot slot, FT_BBox *cbox)
{
    (void)renderer;
    memset(cbox, 0, sizeof *cbox);
    if (slot->format == FT_GLYPH_FORMAT_OUTLINE)
        FT_Outline_Get_CBox(&slot->outline, cbox);
}

static FT_Error set_mode(FT_Renderer renderer, FT_ULong tag, FT_Pointer value)
{
    (void)renderer; (void)tag; (void)value;
    return FT_Err_Ok;
}

/* FT_Outline_Render() and FT_Outline_Get_Bitmap() call the raster of a renderer directly, with bitmaps and
 * callbacks of the program.  Those stay with FreeType. */
static int raster_new(void *memory, FT_Raster *raster) { (void)memory; *raster = NULL; return 0; }
static void raster_reset(FT_Raster raster, unsigned char *pool, unsigned long size) { (void)raster; (void)pool; (void)size; }
static int raster_mode(FT_Raster raster, unsigned long mode, void *args) { (void)raster; (void)mode; (void)args; return 0; }
static int raster_render(FT_Raster raster, const FT_Raster_Params *params) { (void)raster; (void)params; return FT_Err_Cannot_Render_Glyph; }
static void raster_done(FT_Raster raster) { (void)raster; }

static const FT_Raster_Funcs raster = {
    FT_GLYPH_FORMAT_OUTLINE, raster_new, raster_reset, raster_mode, raster_render, raster_done
};

static const FT_Renderer_Class renderer_class = {
    /* FreeType's record of a renderer lies at the beginning of the module and is private, so there is
     * no name for its size: this is more than enough, 1 KB instead of about 150 bytes */
    { FT_MODULE_RENDERER, 1024, NAME, 0x10000L, 0x20000L, NULL, NULL, module_done, NULL },
    FT_GLYPH_FORMAT_OUTLINE, render, transform, get_cbox, set_mode, &raster
};

FT_Error vg_ft_render_install(FT_Library library, const vg_ft_render_t *config)
{
    if (!library || !config || !config->ctx || !config->mem || config->bus_addr % 64)
        return FT_Err_Invalid_Argument;
    if (FT_Get_Module(library, NAME))
        return FT_Err_Lower_Module_Version;     /* what FreeType says to the same module again */
    node_t *n = (node_t *)calloc(1, sizeof *n);
    if (!n)
        return FT_Err_Out_Of_Memory;
    FT_Error err = FT_Add_Module(library, &renderer_class.root);
    if (err) {
        free(n);
        return err;
    }
    n->module = FT_Get_Module(library, NAME);
    n->config = *config;
    n->next   = nodes;
    nodes     = n;
    return FT_Set_Renderer(library, (FT_Renderer)n->module, 0, NULL);   /* the first one to be asked */
}

FT_Error vg_ft_render_remove(FT_Library library)
{
    FT_Module m = library ? FT_Get_Module(library, NAME) : NULL;
    return m ? FT_Remove_Module(library, m) : FT_Err_Invalid_Argument;
}

uint32_t vg_ft_render_count(FT_Library library)
{
    node_t *n = library ? node_of(FT_Get_Module(library, NAME)) : NULL;
    return n ? n->count : 0;
}
