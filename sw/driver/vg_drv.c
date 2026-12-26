/*
 * OpenVG 1.1 Hardware Accelerator Driver Implementation
 */
#include "vg_drv.h"
#include "vg_reg.h"
#include "vg_setup.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>

/* =========================================================================
 * Internal helpers
 * ========================================================================= */

/* Portable float<->uint32 type-pun (avoids strict-aliasing UB) */
static inline uint32_t float_to_u32(float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

/* Context structure */
struct vg_ctx {
    volatile uint32_t *base;
    vg_surface_t       surface;
    /* command list, see vg_drv_list_begin() */
    uint32_t          *list;        /* NULL: writes go to the hardware */
    uint32_t           list_bus;
    size_t             list_n, list_max;    /* entries */
    vg_surface_t       list_surface;        /* render target when it began */
};

static inline void reg_write(vg_ctx_t ctx, uint32_t offset, uint32_t val)
{
    if (ctx->list) {                /* an entry: register, value */
        if (ctx->list_n < ctx->list_max) {
            ctx->list[2 * ctx->list_n]     = offset;
            ctx->list[2 * ctx->list_n + 1] = val;
        }
        ctx->list_n++;
        return;
    }
    ctx->base[offset / 4] = val;
}

static inline uint32_t reg_read(vg_ctx_t ctx, uint32_t offset)
{
    return ctx->base[offset / 4];
}

static inline void reg_write_f(vg_ctx_t ctx, uint32_t offset, float val)
{
    reg_write(ctx, offset, float_to_u32(val));
}

/* Register-write callback for the vg_setup.h helpers */
static void setup_wr(void *ctx, uint32_t reg, uint32_t val)
{
    reg_write((vg_ctx_t)ctx, reg, val);
}

/* =========================================================================
 * Public API
 * ========================================================================= */

vg_ctx_t vg_drv_init(volatile uint32_t *base)
{
    if (!base)
        return NULL;

    vg_ctx_t ctx = (vg_ctx_t)calloc(1, sizeof(struct vg_ctx));
    if (!ctx)
        return NULL;

    ctx->base = base;

    /* Soft reset then enable FE+BE */
    reg_write(ctx, VG_REG_SOFT_RESET, 1);
    reg_write(ctx, VG_REG_CTRL, VG_CTRL_FE_EN | VG_CTRL_BE_EN | VG_CTRL_TEX_EN);

    return ctx;
}

void vg_drv_release(vg_ctx_t ctx)
{
    if (!ctx)
        return;
    ctx->list = NULL;               /* an open list never starts; this write is for the hardware */
    reg_write(ctx, VG_REG_CTRL, 0);
    free(ctx);
}

/* What the tiled layout demands of a buffer. */
static int layout_ok(int tiled, uintptr_t addr, uint32_t stride)
{
    return !tiled || (addr % VG_TILED_ALIGN == 0 && stride % 256 == 0 && (int32_t)stride > 0);
}

vg_drv_err_t vg_drv_set_surface(vg_ctx_t ctx, const vg_surface_t *surf)
{
    if (!ctx || !surf)
        return VG_DRV_BAD_HANDLE;
    if (!layout_ok(surf->tiled, surf->bus_addr, surf->stride))
        return VG_DRV_ILLEGAL_ARG;

    uint32_t bits, shift;
    if (!vg_setup_format((uint32_t)surf->format, &bits, &shift))
        return VG_DRV_UNSUPPORTED;

    ctx->surface = *surf;

    reg_write(ctx, VG_REG_SURF_ADDR,   (uint32_t)surf->bus_addr);
    reg_write(ctx, VG_REG_SURF_STRIDE, surf->stride);
    reg_write(ctx, VG_REG_SURF_WIDTH,  surf->width);
    reg_write(ctx, VG_REG_SURF_HEIGHT, surf->height);
    reg_write(ctx, VG_REG_SURF_FORMAT, (uint32_t)surf->format);
    reg_write(ctx, VG_REG_SURF_LAYOUT, surf->tiled ? VG_LAYOUT_SURF : 0);
    reg_write(ctx, VG_REG_SURF_PIXBITS,  bits);
    reg_write(ctx, VG_REG_SURF_PIXSHIFT, shift);
    reg_write(ctx, VG_REG_SURF_SAMPLES,  1);

    return VG_DRV_OK;
}

vg_drv_err_t vg_drv_get_surface(vg_ctx_t ctx, vg_surface_t *surf)
{
    if (!ctx || !surf)
        return VG_DRV_BAD_HANDLE;
    *surf = ctx->surface;
    return VG_DRV_OK;
}

vg_drv_err_t vg_drv_clear(vg_ctx_t ctx,
                           int x, int y, int width, int height,
                           uint32_t rgba)
{
    if (!ctx)
        return VG_DRV_BAD_HANDLE;
    if (width <= 0 || height <= 0)
        return VG_DRV_ILLEGAL_ARG;

    /* Scissor to the clear rectangle */
    reg_write(ctx, VG_REG_SCISSOR_X,  (uint32_t)x);
    reg_write(ctx, VG_REG_SCISSOR_Y,  (uint32_t)y);
    reg_write(ctx, VG_REG_SCISSOR_W,  (uint32_t)width);
    reg_write(ctx, VG_REG_SCISSOR_H,  (uint32_t)height);
    reg_write(ctx, VG_REG_SCISSOR_EN, 1);

    /* The core fills the scissor rectangle without fetching a path */
    reg_write(ctx, VG_REG_FILL_COLOR,  rgba);
    reg_write(ctx, VG_REG_BLEND_MODE,  VG_REG_BLEND_SRC);
    reg_write(ctx, VG_REG_GRAD_TYPE,   VG_GRAD_NONE);
    reg_write(ctx, VG_REG_IMAGE_EN,    0);
    reg_write(ctx, VG_REG_MASK_EN,     0);
    reg_write(ctx, VG_REG_COLOR_XFORM_EN, 0);
    reg_write(ctx, VG_REG_RASTER_SINK, 0);
    reg_write(ctx, VG_REG_AA_SAMPLES,  VG_AA_NONE);
    reg_write(ctx, VG_REG_CTRL,
              VG_CTRL_FE_EN | VG_CTRL_BE_EN | VG_CTRL_TEX_EN | VG_CTRL_CLEAR);
    reg_write(ctx, VG_REG_SCISSOR_EN, 0);

    return VG_DRV_OK;
}

/* --- programme paint registers --- */
static void program_paint(vg_ctx_t ctx, const vg_paint_desc_t *p)
{
    reg_write(ctx, VG_REG_GRAD_TYPE, (uint32_t)p->type);

    if (p->type == VG_DRV_PAINT_FLAT) {
        reg_write(ctx, VG_REG_FILL_COLOR, p->flat_color);
    } else {
        /* Gradient points are given in surface space.  For a radial gradient
         * (x0,y0) is the centre and (x1,y1) the focal point. */
        static const float surf2paint[6] = { 1, 0, 0, 0, 1, 0 };
        if (p->type == VG_DRV_PAINT_RADIAL)
            vg_setup_radial(setup_wr, ctx, surf2paint, p->x0, p->y0, p->x1, p->y1, p->r);
        else
            vg_setup_linear(setup_wr, ctx, surf2paint, p->x0, p->y0, p->x1, p->y1);
        reg_write(ctx, VG_REG_GRAD_SPREAD, p->spread);
        reg_write(ctx, VG_REG_CRAMP_COUNT, (uint32_t)p->num_stops);
        for (int i = 0; i < p->num_stops && i < 16; i++) {
            reg_write_f(ctx, VG_REG_CRAMP_OFFSET(i), p->stops[i].offset);
            reg_write  (ctx, VG_REG_CRAMP_COLOR(i),  p->stops[i].rgba);
        }
    }
}

vg_drv_err_t vg_drv_draw_path(vg_ctx_t ctx, const vg_draw_desc_t *desc)
{
    if (!ctx || !desc)
        return VG_DRV_BAD_HANDLE;
    /* Strokes are converted to polygons by the caller (see vg_openvg.c) and
     * drawn with RASTER_SINK / COV_RESOLVE; the core has no stroker. */
    if (desc->enabled_stroke)
        return VG_DRV_UNSUPPORTED;
    if ((desc->tex_bus_addr && !layout_ok(desc->tex_tiled, desc->tex_bus_addr, desc->tex_stride)) ||
        (desc->mask_enable && !layout_ok(desc->mask_tiled, desc->mask_bus_addr, desc->mask_stride)))
        return VG_DRV_ILLEGAL_ARG;

    /* --- Transformation matrix --- */
    reg_write_f(ctx, VG_REG_MATRIX_SX,  desc->sx);
    reg_write_f(ctx, VG_REG_MATRIX_SHX, desc->shx);
    reg_write_f(ctx, VG_REG_MATRIX_TX,  desc->tx);
    reg_write_f(ctx, VG_REG_MATRIX_SHY, desc->shy);
    reg_write_f(ctx, VG_REG_MATRIX_SY,  desc->sy);
    reg_write_f(ctx, VG_REG_MATRIX_TY,  desc->ty);

    /* --- Fill --- */
    reg_write(ctx, VG_REG_FILL_RULE, desc->fill_rule);
    program_paint(ctx, &desc->fill_paint);

    /* --- Blend / AA --- */
    reg_write(ctx, VG_REG_BLEND_MODE,    desc->blend_mode);
    reg_write(ctx, VG_REG_AA_SAMPLES,    desc->aa_mode);

    /* --- Optional pattern texture: repeated, 1:1 in surface space --- */
    if (desc->tex_bus_addr) {
        uint32_t bits, shift, t = VG_TEX_PATTERN;
        if (!vg_setup_format((uint32_t)desc->tex_format, &bits, &shift))
            return VG_DRV_UNSUPPORTED;
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_PIXBITS),  bits);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_PIXSHIFT), shift);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_ORG_X),    0);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_ORG_Y),    0);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_LAYOUT),   desc->tex_tiled != 0);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_TILING),   2);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_QUALITY),  0);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_LEVELS),   1);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_PROJ),     0);
        for (int i = 0; i < 9; i++)
            reg_write_f(ctx, VG_REG_TEX(t, VG_TEX_MATRIX(i)), i % 4 == 0 ? 1.0f : 0.0f);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_LV(0, 0)), (uint32_t)desc->tex_bus_addr);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_LV(0, 1)), desc->tex_stride);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_LV(0, 2)), desc->tex_width);
        reg_write(ctx, VG_REG_TEX(t, VG_TEX_LV(0, 3)), desc->tex_height);
        reg_write(ctx, VG_REG_GRAD_TYPE, VG_GRAD_PATTERN);
    }

    /* --- Optional mask --- */
    if (desc->mask_enable && desc->mask_bus_addr) {
        reg_write(ctx, VG_REG_MASK_ADDR,   (uint32_t)desc->mask_bus_addr);
        reg_write(ctx, VG_REG_MASK_STRIDE, desc->mask_stride);
        reg_write(ctx, VG_REG_SURF_LAYOUT, (ctx->surface.tiled ? VG_LAYOUT_SURF : 0) |
                                           (desc->mask_tiled ? VG_LAYOUT_MASK : 0));
        reg_write(ctx, VG_REG_MASK_EN,     1);
    } else {
        reg_write(ctx, VG_REG_MASK_EN, 0);
    }

    /* --- Path DMA --- */
    if (!desc->path_bus_addr)
        return VG_DRV_ILLEGAL_ARG;
    reg_write  (ctx, VG_REG_IMAGE_EN,    0);
    reg_write  (ctx, VG_REG_RASTER_SINK, 0);
    reg_write  (ctx, VG_REG_PATH_ADDR,   (uint32_t)desc->path_bus_addr);
    reg_write  (ctx, VG_REG_PATH_SIZE,   desc->path_buf_size);
    reg_write_f(ctx, VG_REG_PATH_SCALE,  desc->path_scale == 0.0f ? 1.0f : desc->path_scale);
    reg_write_f(ctx, VG_REG_PATH_BIAS,   desc->path_bias);
    reg_write  (ctx, VG_REG_PATH_KICK,   1);    /* starts the draw */

    return VG_DRV_OK;
}

vg_drv_err_t vg_drv_list_begin(vg_ctx_t ctx, uint32_t *buf, uintptr_t bus_addr, size_t bytes)
{
    if (!ctx)
        return VG_DRV_BAD_HANDLE;
    if (!buf || (bus_addr & 63) || ctx->list)
        return VG_DRV_ILLEGAL_ARG;

    ctx->list     = buf;
    ctx->list_bus = (uint32_t)bus_addr;
    ctx->list_n   = 0;
    ctx->list_max = bytes / 8;
    ctx->list_surface = ctx->surface;
    return VG_DRV_OK;
}

/* The open list is given up: the core keeps the render target it had in front of the list. */
static void list_drop(vg_ctx_t ctx)
{
    ctx->list = NULL;
    ctx->surface = ctx->list_surface;
}

vg_drv_err_t vg_drv_list_end(vg_ctx_t ctx)
{
    if (!ctx)
        return VG_DRV_BAD_HANDLE;
    if (!ctx->list)
        return VG_DRV_ILLEGAL_ARG;

    if (ctx->list_n > ctx->list_max) {
        list_drop(ctx);
        return VG_DRV_OUT_OF_MEMORY;
    }
    ctx->list = NULL;
    reg_write(ctx, VG_REG_LIST_ADDR, ctx->list_bus);
    reg_write(ctx, VG_REG_LIST_SIZE, (uint32_t)ctx->list_n);
    reg_write(ctx, VG_REG_LIST_KICK, 1);
    return VG_DRV_OK;
}

vg_drv_err_t vg_drv_list_cancel(vg_ctx_t ctx)
{
    if (!ctx)
        return VG_DRV_BAD_HANDLE;
    if (!ctx->list)
        return VG_DRV_ILLEGAL_ARG;
    list_drop(ctx);
    return VG_DRV_OK;
}

vg_drv_err_t vg_drv_flush(vg_ctx_t ctx)
{
    if (!ctx)
        return VG_DRV_BAD_HANDLE;
    if (ctx->list)                  /* the list starts at vg_drv_list_end() */
        return VG_DRV_OK;
    /* CTRL reads back as written: a start command in it must not be repeated */
    uint32_t ctrl = reg_read(ctx, VG_REG_CTRL) & ~(VG_CTRL_START | VG_CTRL_CLEAR);
    reg_write(ctx, VG_REG_CTRL, ctrl | VG_CTRL_FLUSH);
    return VG_DRV_OK;
}

vg_drv_err_t vg_drv_finish(vg_ctx_t ctx, uint32_t timeout_ms)
{
    if (!ctx)
        return VG_DRV_BAD_HANDLE;

    /* Simple polling loop; replace with interrupt-based wait on a real OS */
    uint32_t retries = (timeout_ms == 0) ? 0xFFFFFFFFu : (timeout_ms * 1000u);
    for (uint32_t i = 0; i < retries; i++) {
        uint32_t status = reg_read(ctx, VG_REG_STATUS);
        if (status & VG_STATUS_ERROR)
            return VG_DRV_HW_ERROR;
        if (status & VG_STATUS_IDLE)
            return VG_DRV_OK;
    }
    return VG_DRV_TIMEOUT;
}

uint32_t vg_drv_read_reg(vg_ctx_t ctx, uint32_t offset)
{
    return reg_read(ctx, offset);
}

void vg_drv_write_reg(vg_ctx_t ctx, uint32_t offset, uint32_t val)
{
    reg_write(ctx, offset, val);
}
