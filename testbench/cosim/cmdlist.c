/*
 * cmdlist.c - command lists made by the driver, drawn by the C model and by the RTL.
 *
 *   cmdlist LISTS [SEED]
 *
 * vg_drv.c writes random clears and draws into a command list.  One C model runs the list,
 * a second one gets the same register writes one by one; the pictures must be equal.
 * Behind both is the RTL (vg_sim.cpp), which is compared with the C core.
 * In front of that: lists that are given up, lists without memory, and coverage on surfaces that grow.
 */
#include "vg_cmodel.h"
#include "vg_drv.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define W 200
#define H 150
#define BUS 0x40000000u                     /* bus address of the memory */
enum { LIST = 0, PATHS = 1 << 18, TEX = 1 << 19, SURF = 1 << 20, SIZE = SURF + 1024 * (H + 7) };
static uint8_t mem[2][SIZE] __attribute__((aligned(VG_TILED_ALIGN)));
static uint64_t S = 88172645463325252ull;
static int pick(int n) { S ^= S << 13; S ^= S >> 7; S ^= S << 17; return (int)((uint32_t)(S >> 11) % (uint32_t)n); }
static float uni(float a, float b) { return a + (b - a) * (float)pick(1 << 20) / (float)(1 << 20); }
static uint32_t rgba(void) { return (uint32_t)pick(1 << 24) << 8 | (pick(2) ? 255u : (uint32_t)pick(256)); }
static void *at(void *m, uint32_t a) { return a - BUS < SIZE ? (uint8_t *)m + (a - BUS) : NULL; }

/* path: a few triangles and curves; returns its size in bytes */
static uint32_t path(uint32_t *p)
{
    uint32_t n = 0;
#define XY() do { float x = uni(-20, W + 20), y = uni(-20, H + 20); memcpy(&p[n++], &x, 4); memcpy(&p[n++], &y, 4); } while (0)
    for (int k = 1 + pick(4); k > 0; k--) {
        p[n++] = VG_PATH_CMD_MOVE_TO; XY();
        for (int i = 1 + pick(4); i > 0; i--) if (pick(2)) { p[n++] = VG_PATH_CMD_LINE_TO; XY(); } else { p[n++] = VG_PATH_CMD_QUAD_TO; XY(); XY(); }
        p[n++] = VG_PATH_CMD_CLOSE_PATH;
    }
    return n * 4;
}

static void paint(vg_paint_desc_t *p)
{
    p->type = (vg_drv_paint_type_t)pick(3);
    p->flat_color = rgba();
    p->x0 = p->x1 = uni(0, W); p->y0 = p->y1 = uni(0, H); p->x1 += uni(5, 40); p->y1 += uni(5, 40); p->r = uni(60, 120);
    p->num_stops = 2 + pick(5); p->spread = (uint32_t)pick(3);
    for (int i = 0; i < p->num_stops; i++) { p->stops[i].offset = (float)i / (float)(p->num_stops - 1); p->stops[i].rgba = rgba(); }
}

static int wrong;
static void expect(int ok, const char *what) { if (!ok) { printf("WRONG: %s\n", what); wrong++; } }

/* What the driver does with a list that never starts. */
static void test_dropped(void)
{
    static uint32_t mmio[0x5000 / 4], list[256];
    vg_ctx_t drv = vg_drv_init(mmio);
    vg_surface_t a = { BUS + SURF, 1024, W, H, VG_DRV_FMT_RGBA8888, 1 }, b = { BUS + SURF, W * 4, W, H, VG_DRV_FMT_RGBA8888, 0 }, s;
    vg_drv_set_surface(drv, &a);
    vg_drv_list_begin(drv, list, BUS, sizeof list);
    vg_drv_set_surface(drv, &b);
    vg_drv_get_surface(drv, &s);
    expect(!s.tiled, "render target inside a list");
    vg_drv_list_cancel(drv);
    vg_drv_get_surface(drv, &s);
    expect(s.tiled && s.stride == 1024 && mmio[VG_REG_SURF_STRIDE / 4] == 1024, "render target after a cancelled list");
    vg_drv_list_begin(drv, list, BUS, 16);
    vg_drv_set_surface(drv, &b);
    expect(vg_drv_list_end(drv) == VG_DRV_OUT_OF_MEMORY && !mmio[VG_REG_LIST_KICK / 4], "a list that is too long");
    vg_drv_get_surface(drv, &s);
    expect(s.tiled && s.stride == 1024, "render target after a list that is too long");
    vg_drv_list_begin(drv, list, BUS, sizeof list);
    vg_drv_set_surface(drv, &b);
    vg_drv_list_end(drv);
    vg_drv_get_surface(drv, &s);
    expect(!s.tiled, "render target after a list");
    vg_drv_list_begin(drv, list, BUS, sizeof list);
    expect(mmio[VG_REG_CTRL / 4] != 0, "the core is switched on");
    vg_drv_release(drv);
    expect(mmio[VG_REG_CTRL / 4] == 0, "vg_drv_release() with an open list");
}

/* Lists that lie outside of the memory, or partly. */
static void test_unmapped(void)
{
    const uint32_t all = VG_IRQ_LIST_DONE | VG_IRQ_DONE | VG_IRQ_FE_DONE | VG_IRQ_BE_DONE, err = all | VG_IRQ_ERROR | VG_IRQ_BUS_ERROR;
    vg_cmodel_t cm = vg_cmodel_create(W, H);
    vg_cmodel_set_bus(cm, at, mem[0]);
    uint32_t *end = (uint32_t *)(mem[0] + SIZE - 64);
    for (int i = 0; i < 8; i++) { end[2 * i] = VG_REG_FILL_RULE; end[2 * i + 1] = 1; }
    static const struct { uint32_t addr, n, pos; } t[] = { { 0, 4, 0 }, { BUS + SIZE - 64, 1000, 8 }, { BUS + SIZE - 64, 8, 8 }, { 0, 0, 0 } };
    for (int i = 0; i < 4; i++) {
        vg_cmodel_reg_write(cm, VG_REG_IRQ_STATUS, ~0u);
        vg_cmodel_reg_write(cm, VG_REG_LIST_ADDR, t[i].addr);
        vg_cmodel_reg_write(cm, VG_REG_LIST_SIZE, t[i].n);
        vg_cmodel_reg_write(cm, VG_REG_LIST_KICK, 1);
        uint32_t s = vg_cmodel_reg_read(cm, VG_REG_STATUS), q = vg_cmodel_reg_read(cm, VG_REG_IRQ_STATUS);
        expect(s == (i < 2 ? VG_STATUS_IDLE | VG_STATUS_ERROR | VG_STATUS_BUS_ERROR : VG_STATUS_IDLE) && q == (i < 2 ? err : VG_IRQ_LIST_DONE) &&
               vg_cmodel_reg_read(cm, VG_REG_LIST_POS) == t[i].pos, "status after a list outside of the memory, or at its end");
    }
    vg_cmodel_destroy(cm);
    memset(end, 0, 64);
}

/* Coverage without COV_ADDR on surfaces of different size: the picture must be that of a new C model. */
static void test_coverage(void)
{
    static const int size[] = { 64, 1000, 300, 1200 };
    static uint32_t pic[2][1200 * 1200], sq[] = { VG_PATH_CMD_MOVE_TO, 0, 0, VG_PATH_CMD_HLINE_TO, 0, VG_PATH_CMD_VLINE_TO, 0, VG_PATH_CMD_HLINE_TO, 0, VG_PATH_CMD_CLOSE_PATH };
    vg_cmodel_t one = vg_cmodel_create(W, H);
    for (int k = 0; k < 4; k++) {
        float lo = 3.5f, hi = (float)size[k] - 2.25f;
        memcpy(&sq[1], &lo, 4); memcpy(&sq[2], &lo, 4); memcpy(&sq[4], &hi, 4); memcpy(&sq[6], &hi, 4); memcpy(&sq[8], &lo, 4);
        for (int i = 0; i < 2; i++) {
            vg_cmodel_t cm = i ? vg_cmodel_create(W, H) : one;
            memset(pic[i], 0, sizeof pic[i]);
            vg_cmodel_set_surface_ptr(cm, pic[i], size[k] * 4);
            vg_cmodel_set_path_ptr(cm, sq, sizeof sq);
            vg_cmodel_reg_write(cm, VG_REG_SURF_WIDTH, (uint32_t)size[k]);
            vg_cmodel_reg_write(cm, VG_REG_SURF_HEIGHT, (uint32_t)size[k]);
            vg_cmodel_reg_write(cm, VG_REG_FILL_COLOR, 0x3366CCFF);
            vg_cmodel_reg_write(cm, VG_REG_RASTER_SINK, 1);
            vg_cmodel_reg_write(cm, VG_REG_PATH_KICK, 1);
            vg_cmodel_reg_write(cm, VG_REG_RASTER_SINK, 0);
            vg_cmodel_reg_write(cm, VG_REG_COV_RESOLVE, 1);
            if (i) vg_cmodel_destroy(cm);
        }
        expect(!memcmp(pic[0], pic[1], sizeof pic[0]) && pic[0][size[k] * (size[k] / 2) + size[k] / 2], "coverage on a surface of another size");
    }
    vg_cmodel_destroy(one);
}

int main(int argc, char **argv)
{
    test_dropped();
    test_unmapped();
    test_coverage();
    int lists = argc > 1 ? atoi(argv[1]) : 10, bad = 0;
    long draws = 0, entries = 0;
    for (int i = argc > 2 ? 13 * atoi(argv[2]) + 1 : 0; i > 0; i--) pick(2);
    static uint32_t mmio[0x5000 / 4];           /* the driver's registers: only the start of the list goes there */
    vg_ctx_t drv = vg_drv_init(mmio);
    vg_cmodel_t cm[2] = { vg_cmodel_create(W, H), vg_cmodel_create(W, H) };
    for (int i = 0; i < 2; i++) vg_cmodel_set_bus(cm[i], at, mem[i]);
    for (int i = 0; i < 64 * 64 * 4; i++) mem[0][TEX + i] = (uint8_t)pick(256);
    for (int l = 0; l < lists; l++) {
        uint32_t *list = (uint32_t *)(mem[0] + LIST), used = PATHS;
        int tiled = pick(2);
        vg_surface_t s = { BUS + SURF, tiled ? 1024 : W * 4, W, H, VG_DRV_FMT_RGBA8888, tiled };
        if (vg_drv_list_begin(drv, list, BUS + LIST, PATHS - LIST) || vg_drv_set_surface(drv, &s)) return 2;
        for (int i = 1 + pick(20); i > 0; i--, draws++) {
            if (pick(6) == 0) { vg_drv_clear(drv, pick(W), pick(H), 1 + pick(W), 1 + pick(H), rgba()); continue; }
            vg_draw_desc_t d;
            memset(&d, 0, sizeof d);
            d.sx = uni(0.5f, 1.5f); d.sy = uni(0.5f, 1.5f); d.shx = uni(-0.3f, 0.3f);
            paint(&d.fill_paint);
            d.fill_rule = (uint32_t)pick(2); d.blend_mode = pick(3) ? VG_REG_BLEND_SRC_OVER : VG_REG_BLEND_SRC; d.aa_mode = (uint32_t)pick(3);
            if (pick(5) == 0) { d.tex_bus_addr = BUS + TEX; d.tex_stride = 256; d.tex_width = d.tex_height = 64; d.tex_format = VG_DRV_FMT_RGBA8888; d.tex_tiled = pick(2); }
            d.path_bus_addr = BUS + used;
            d.path_buf_size = path((uint32_t *)(mem[0] + used));
            used += (d.path_buf_size + 63) & ~63u;
            if (vg_drv_draw_path(drv, &d)) return 2;
        }
        if (vg_drv_list_end(drv) || mmio[VG_REG_LIST_KICK / 4] != 1) return 2;
        uint32_t n = mmio[VG_REG_LIST_SIZE / 4];
        entries += n;
        memcpy(mem[1], mem[0], SURF);
        vg_cmodel_reg_write(cm[0], VG_REG_IRQ_STATUS, ~0u);
        vg_cmodel_reg_write(cm[0], VG_REG_LIST_ADDR, mmio[VG_REG_LIST_ADDR / 4]);
        vg_cmodel_reg_write(cm[0], VG_REG_LIST_SIZE, n);
        vg_cmodel_reg_write(cm[0], VG_REG_LIST_KICK, 1);
        for (uint32_t i = 0; i < n; i++) vg_cmodel_reg_write(cm[1], list[2 * i], list[2 * i + 1]);
        int ok = vg_cmodel_reg_read(cm[0], VG_REG_STATUS) == VG_STATUS_IDLE && vg_cmodel_reg_read(cm[0], VG_REG_LIST_POS) == n &&
                 vg_cmodel_reg_read(cm[0], VG_REG_IRQ_STATUS) == (VG_IRQ_LIST_DONE | VG_IRQ_DONE | VG_IRQ_FE_DONE | VG_IRQ_BE_DONE);
        if (!ok || memcmp(mem[0] + SURF, mem[1] + SURF, SIZE - SURF)) { printf("list %d: %s\n", l, ok ? "pictures differ" : "wrong status"); bad++; }
    }
    int set = 0;
    for (int i = 0; i < SIZE - SURF; i++) set += mem[0][SURF + i] != 0;
    printf("%d lists, %ld operations, %ld entries, %d lists wrong%s\n", lists, draws, entries, bad, set ? "" : ", the picture is EMPTY");
    vg_drv_release(drv);
    for (int i = 0; i < 2; i++) vg_cmodel_destroy(cm[i]);
    if (wrong) printf("%d other checks wrong\n", wrong);
    return bad != 0 || !set || wrong;
}
