/*
 * vg_cmodel.c - host side of the Tessara-VG C-model.
 *
 * Everything the hardware does is in vg_core.c, which is integer-only and is
 * the reference for the RTL.  This file supplies what surrounds the core on a
 * real system: the register bus, external memory (allocated here) and the
 * default frame buffer.
 */
#include "vg_cmodel.h"
#include "vg_core.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

struct vg_cmodel {
    vg_core_t core;
    uint32_t *fb;               /* default surface, RGBA8888, row 0 first */
    uint32_t  fb_w, fb_h;
    uint32_t *cov;              /* coverage buffer allocated here */
    size_t    cov_size;         /* .. its bytes */
    void   *(*at)(void *, uint32_t);    /* bus address -> host address, see vg_cmodel_set_bus() */
    void     *at_user;
    int       in_list, list_err;        /* a command list is running; one of its operations failed */
};

#define F_ONE 0x3F800000u       /* 1.0f */

static uint32_t f_bits(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

static void rf_write(struct vg_cmodel *cm, uint32_t off, uint32_t v)
{
    if (off / 4 < sizeof(cm->core.rf) / 4) cm->core.rf[off / 4] = v;
}

static uint32_t rf_read(struct vg_cmodel *cm, uint32_t off)
{
    return off / 4 < sizeof(cm->core.rf) / 4 ? cm->core.rf[off / 4] : 0;
}

static void finish(struct vg_cmodel *cm, int err)
{
    rf_write(cm, VG_REG_PERF_EDGES, rf_read(cm, VG_REG_PERF_EDGES) + cm->core.perf_edges);
    if (err) cm->list_err = 1;
    rf_write(cm, VG_REG_STATUS, VG_STATUS_IDLE | (err ? VG_STATUS_ERROR : 0));
    rf_write(cm, VG_REG_IRQ_STATUS, rf_read(cm, VG_REG_IRQ_STATUS) | VG_IRQ_DONE | VG_IRQ_FE_DONE |
             VG_IRQ_BE_DONE | (err ? VG_IRQ_ERROR : 0));
}

/* Coverage buffer for the surface: that of the program (COV_ADDR), or one from here that grows with the
 * surface.  Coverage that was not resolved before it grew is lost. */
static int cov_ready(struct vg_cmodel *cm)
{
    vg_core_t *c = &cm->core;
    if (c->cov && c->cov != cm->cov) return 1;
    uint32_t w = rf_read(cm, VG_REG_SURF_WIDTH), h = rf_read(cm, VG_REG_SURF_HEIGHT);
    if (w > VG_MAX_DIM) w = VG_MAX_DIM;             /* as the core does */
    if (h > VG_MAX_DIM) h = VG_MAX_DIM;
    size_t n = VG_TILED_SIZE(VG_TILED_STRIDE(4 * w), h);        /* enough for both layouts */
    if (!cm->cov || n > cm->cov_size) {
        uint32_t *p = calloc(n ? n : 1, 1);
        if (!p) return 0;
        free(cm->cov);
        cm->cov = p;
        cm->cov_size = n;
    }
    c->cov = cm->cov;
    return 1;
}

/* External memory for the edge and coverage buffers, allocated on first use. */
static int mem_ready(struct vg_cmodel *cm)
{
    vg_core_t *c = &cm->core;
    if (!c->edge) c->edge = malloc(sizeof(vgc_edge_t) * VG_MAX_EDGES);
    if (!c->tile_head)
        c->tile_head = malloc(4 * ((size_t)(VG_MAX_DIM / VG_TILE_W) * (VG_MAX_DIM / VG_TILE_H) + 2));
    return c->edge && c->tile_head && (!rf_read(cm, VG_REG_RASTER_SINK) || cov_ready(cm));
}

/* The tile-list buffer is enlarged when the core reports that it is too small,
 * as a driver would do on the corresponding interrupt. */
int vg_cmodel_run(vg_cmodel_t cm)
{
    if (!cm || !mem_ready(cm)) return -1;
    vg_core_t *c = &cm->core;
    int e = vgc_draw(c);
    while (e & VGC_NEED_IDS) {
        uint32_t *p = realloc(c->tile_ids, 4 * (size_t)c->tile_ids_need);
        if (!p) { finish(cm, 1); return -1; }
        c->tile_ids = p; c->tile_ids_cap = c->tile_ids_need;
        e = vgc_resume(c);
    }
    finish(cm, e);
    return e;
}

vg_cmodel_t vg_cmodel_create(uint32_t fb_width, uint32_t fb_height)
{
    if (!fb_width || !fb_height || fb_width > VG_MAX_DIM || fb_height > VG_MAX_DIM) return NULL;
    struct vg_cmodel *cm = calloc(1, sizeof(*cm));
    if (!cm) return NULL;
    cm->fb_w = fb_width; cm->fb_h = fb_height;
    cm->fb = calloc((size_t)fb_width * fb_height, 4);
    if (!cm->fb) { free(cm); return NULL; }
    cm->core.cx0 = cm->core.cy0 = INT32_MAX;
    vg_cmodel_set_surface_ptr(cm, cm->fb, (int32_t)fb_width * 4);

    rf_write(cm, VG_REG_STATUS, VG_STATUS_IDLE);
    rf_write(cm, VG_REG_SURF_WIDTH,  fb_width);
    rf_write(cm, VG_REG_SURF_HEIGHT, fb_height);
    rf_write(cm, VG_REG_SURF_PIXBITS, VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB));
    rf_write(cm, VG_REG_SURF_PIXSHIFT, VG_PIXSHIFT(24, 16, 8, 0));
    rf_write(cm, VG_REG_SURF_SAMPLES, 1);
    rf_write(cm, VG_REG_SCISSOR_COUNT, 1);
    rf_write(cm, VG_REG_MASK_BITS, 8);
    rf_write(cm, VG_REG_MATRIX_SX, F_ONE);
    rf_write(cm, VG_REG_MATRIX_SY, F_ONE);
    rf_write(cm, VG_REG_PATH_SCALE, F_ONE);
    rf_write(cm, VG_REG_BLEND_MODE, VG_REG_BLEND_SRC_OVER);
    rf_write(cm, VG_REG_FILL_COLOR_A_F, F_ONE);
    rf_write(cm, VG_REG_AA_SAMPLES, VG_AA_8X);
    rf_write(cm, VG_REG_CRAMP_COUNT, 2);
    for (int u = 0; u < 2; u++) {
        rf_write(cm, VG_REG_TEX(u, VG_TEX_MATRIX(0)), F_ONE);
        rf_write(cm, VG_REG_TEX(u, VG_TEX_MATRIX(4)), F_ONE);
        rf_write(cm, VG_REG_TEX(u, VG_TEX_MATRIX(8)), F_ONE);
        rf_write(cm, VG_REG_TEX(u, VG_TEX_LEVELS), 1);
    }
    return cm;
}

void vg_cmodel_destroy(vg_cmodel_t cm)
{
    if (!cm) return;
    free(cm->core.edge);
    free(cm->core.tile_head);
    free(cm->core.tile_ids);
    free(cm->cov);
    free(cm->fb);
    free(cm);
}

/* =========================================================================
 * Register access
 * ========================================================================= */

/* A packed RGBA8888 write updates the full-precision colour registers. */
static void write_packed(struct vg_cmodel *cm, uint32_t reg, uint32_t v)
{
    for (int k = 0; k < 4; k++) rf_write(cm, reg + 4 * k, f_bits((float)(v >> (24 - 8 * k) & 255) / 255.0f));
}

void vg_cmodel_set_bus(vg_cmodel_t cm, void *(*at)(void *user, uint32_t addr), void *user)
{
    if (!cm) return;
    cm->at = at;
    cm->at_user = user;
}

/* With a bus: the registers that the pointers of the core stand for. */
static void write_pointer(struct vg_cmodel *cm, uint32_t offset, uint32_t val)
{
    vg_core_t *c = &cm->core;
    switch (offset) {
    case VG_REG_SURF_ADDR:   c->surf = cm->at(cm->at_user, val); return;
    case VG_REG_SURF_STRIDE: c->surf_stride = (int32_t)val; return;
    case VG_REG_PATH_ADDR:   c->path = cm->at(cm->at_user, val); return;
    case VG_REG_PATH_SIZE:   c->path_size = val; return;
    case VG_REG_MASK_ADDR:   c->mask = cm->at(cm->at_user, val); return;
    case VG_REG_MASK_STRIDE: c->mask_stride = (int32_t)val; return;
    case VG_REG_COV_ADDR:    c->cov = cm->at(cm->at_user, val); return;
    }
    for (int u = 0; u < 2; u++)
        for (int l = 0; l < VG_MAX_MIP; l++)
            if (offset == VG_REG_TEX(u, VG_TEX_LV(l, 0))) c->tex_ptr[u][l] = cm->at(cm->at_user, val);
}

/* Command list: the same writes, one after the other, read in lines of 64 bytes.  A line without memory
 * behind it is a bus error, which ends the list as in hardware. */
static void run_list(struct vg_cmodel *cm)
{
    uint32_t n = rf_read(cm, VG_REG_LIST_SIZE), addr = rf_read(cm, VG_REG_LIST_ADDR) & ~63u;
    const uint32_t *e = NULL;
    int bus_err = 0;
    cm->in_list = 1;
    cm->list_err = 0;
    rf_write(cm, VG_REG_LIST_POS, 0);
    for (uint32_t i = 0; i < n; i++) {
        if (i % 8 == 0) {
            e = cm->at ? cm->at(cm->at_user, addr + 8 * i) : NULL;
            if (!e) { bus_err = 1; break; }
        }
        rf_write(cm, VG_REG_LIST_POS, i + 1);
        vg_cmodel_reg_write(cm, e[i % 8 * 2] & 0x7FFF, e[i % 8 * 2 + 1]);
    }
    cm->in_list = 0;
    rf_write(cm, VG_REG_STATUS, VG_STATUS_IDLE | (cm->list_err || bus_err ? VG_STATUS_ERROR : 0) | (bus_err ? VG_STATUS_BUS_ERROR : 0));
    rf_write(cm, VG_REG_IRQ_STATUS, rf_read(cm, VG_REG_IRQ_STATUS) | VG_IRQ_LIST_DONE |
             (bus_err ? VG_IRQ_DONE | VG_IRQ_FE_DONE | VG_IRQ_BE_DONE | VG_IRQ_ERROR | VG_IRQ_BUS_ERROR : 0));
}

void vg_cmodel_reg_write(vg_cmodel_t cm, uint32_t offset, uint32_t val)
{
    if (!cm) return;
    if (offset == VG_REG_IRQ_STATUS) {              /* write 1 to clear */
        rf_write(cm, offset, rf_read(cm, offset) & ~val);
        return;
    }
    if (offset == VG_REG_LIST_KICK) {
        if (!cm->in_list) run_list(cm);
        return;
    }
    rf_write(cm, offset, val);
    if (cm->at) write_pointer(cm, offset, val);
    if (offset == VG_REG_CTRL && (val & VG_CTRL_CLEAR)) {
        if (mem_ready(cm)) finish(cm, vgc_clear(&cm->core));
    } else if (offset == VG_REG_PATH_KICK || offset == VG_REG_CTRL) {
        if (val & VG_CTRL_START) vg_cmodel_run(cm);
    } else if (offset == VG_REG_COV_RESOLVE) {
        if (cm->core.cov && cov_ready(cm)) finish(cm, vgc_resolve(&cm->core));
    } else if (offset == VG_REG_FILL_COLOR) {
        write_packed(cm, VG_REG_FILL_COLOR_R_F, val);
    } else if (offset >= VG_REG_CRAMP_OFFSET(0) && offset <= VG_REG_CRAMP_COLOR(15)) {
        int i = (int)(offset - VG_REG_CRAMP_OFFSET(0)) / 8;
        if (offset == VG_REG_CRAMP_OFFSET(i)) rf_write(cm, VG_REG_RAMP_STOP(i, 0), val);
        else write_packed(cm, VG_REG_RAMP_STOP(i, 1), val);
    } else if (offset >= VG_REG_SCISSOR_X && offset <= VG_REG_SCISSOR_H) {
        rf_write(cm, VG_REG_SCISSOR_RECT(0, (offset - VG_REG_SCISSOR_X) / 4), val);
    }
}

uint32_t vg_cmodel_reg_read(vg_cmodel_t cm, uint32_t offset)
{
    return cm ? rf_read(cm, offset) : 0;
}

/* =========================================================================
 * Memory pointers (bus addresses in hardware)
 * ========================================================================= */
void vg_cmodel_set_path_ptr(vg_cmodel_t cm, const void *ptr, uint32_t size)
{
    if (!cm) return;
    cm->core.path = ptr;
    cm->core.path_size = size;
    rf_write(cm, VG_REG_PATH_SIZE, size);
}

void vg_cmodel_set_surface_ptr(vg_cmodel_t cm, void *row0, int32_t stride)
{
    if (!cm) return;
    cm->core.surf = row0;
    cm->core.surf_stride = stride;
    rf_write(cm, VG_REG_SURF_STRIDE, (uint32_t)stride);
}

void vg_cmodel_set_mask_ptr(vg_cmodel_t cm, const void *row0, int32_t stride)
{
    if (!cm) return;
    cm->core.mask = row0;
    cm->core.mask_stride = stride;
    rf_write(cm, VG_REG_MASK_STRIDE, (uint32_t)stride);
}

void vg_cmodel_set_tex_level(vg_cmodel_t cm, int unit, int level, const void *row0,
                             int32_t stride, uint32_t w, uint32_t h)
{
    if (!cm || unit < 0 || unit > 1 || level < 0 || level >= VG_MAX_MIP) return;
    cm->core.tex_ptr[unit][level] = row0;
    rf_write(cm, VG_REG_TEX(unit, VG_TEX_LV(level, 1)), (uint32_t)stride);
    rf_write(cm, VG_REG_TEX(unit, VG_TEX_LV(level, 2)), w);
    rf_write(cm, VG_REG_TEX(unit, VG_TEX_LV(level, 3)), h);
}

/* Convenience for simple tests: R,G,B,A byte order, repeated, 1:1 in surface space. */
void vg_cmodel_set_image_ptr(vg_cmodel_t cm, const void *ptr, uint32_t stride, uint32_t w, uint32_t h)
{
    vg_cmodel_set_tex_level(cm, VG_TEX_PATTERN, 0, ptr, (int32_t)stride, w, h);
    vg_cmodel_reg_write(cm, VG_REG_TEX(VG_TEX_PATTERN, VG_TEX_PIXBITS), VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB));
    vg_cmodel_reg_write(cm, VG_REG_TEX(VG_TEX_PATTERN, VG_TEX_PIXSHIFT), VG_PIXSHIFT(0, 8, 16, 24));
    vg_cmodel_reg_write(cm, VG_REG_TEX(VG_TEX_PATTERN, VG_TEX_TILING), 2);
}

/* =========================================================================
 * Frame buffer access
 * ========================================================================= */
uint32_t *vg_cmodel_get_fb_rw(vg_cmodel_t cm, uint32_t *out_w, uint32_t *out_h)
{
    if (!cm) return NULL;
    if (out_w) *out_w = cm->fb_w;
    if (out_h) *out_h = cm->fb_h;
    return cm->fb;
}

const uint32_t *vg_cmodel_get_framebuffer(vg_cmodel_t cm, uint32_t *out_w, uint32_t *out_h)
{
    return vg_cmodel_get_fb_rw(cm, out_w, out_h);
}

int vg_cmodel_save_ppm(vg_cmodel_t cm, const char *filename)
{
    if (!cm || !filename) return -1;
    FILE *fp = fopen(filename, "wb");
    if (!fp) return -1;
    fprintf(fp, "P6\n%u %u\n255\n", cm->fb_w, cm->fb_h);
    for (size_t i = 0; i < (size_t)cm->fb_w * cm->fb_h; i++) {
        uint32_t c = cm->fb[i];
        uint8_t rgb[3] = { (uint8_t)(c >> 24), (uint8_t)(c >> 16), (uint8_t)(c >> 8) };
        fwrite(rgb, 1, 3, fp);
    }
    fclose(fp);
    return 0;
}
