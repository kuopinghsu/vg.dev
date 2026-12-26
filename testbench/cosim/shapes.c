/*
 * shapes.c - many shapes in one draw, drawn by the RTL and by the C core.
 *
 *   shapes
 *
 * The blend unit lets operations of one shape pass each other and tells shapes apart by a
 * number modulo 256.  Here 254 to 256 shapes that draw nothing lie between two that overlap, and
 * a slow image filter keeps both in the pipeline at the same time.  vg_sim.cpp does the comparison.
 */
#include "vg_core.h"
#include <string.h>

enum { W = 64, H = 8, T = 256 };
static vg_core_t c;
static uint32_t surf[W * H], tex[2 * T * T], path[8192];
static uint8_t mask[W * H];
static uint32_t n;                                  /* words in path */
static void wr(uint32_t a, uint32_t v) { c.rf[a / 4] = v; }
static void wf(uint32_t a, float f) { uint32_t u; memcpy(&u, &f, 4); wr(a, u); }
static void put(uint32_t cmd, float a) { path[n++] = cmd; memcpy(&path[n++], &a, 4); }

static void rect(float x, float y, float w, float h)
{
    put(VG_PATH_CMD_MOVE_TO, x); memcpy(&path[n++], &y, 4);
    put(VG_PATH_CMD_HLINE_TO, x + w); put(VG_PATH_CMD_VLINE_TO, y + h); put(VG_PATH_CMD_HLINE_TO, x);
    path[n++] = VG_PATH_CMD_CLOSE_PATH;
}

int main(void)
{
    static const float m[9] = { 2.819f, -1.026f, -48, 1.026f, 2.819f, 84, 0, 0, 1 };        /* 3 texels per pixel */
    for (int i = 0; i < 2 * T * T; i++) tex[i] = (uint32_t)i * 2654435761u >> 3 & 0x3F3F3F3F;
    memset(mask, 255, sizeof mask); mask[2 * W + 5] = 0;
    c.cx0 = c.cy0 = INT32_MAX;
    c.surf = (uint8_t *)surf; c.surf_stride = W * 4; c.mask = mask; c.mask_stride = W; c.path = (const uint8_t *)path;
    wr(VG_REG_SURF_WIDTH, W); wr(VG_REG_SURF_HEIGHT, H); wr(VG_REG_SURF_SAMPLES, 1); wr(VG_REG_MASK_BITS, 8);
    wr(VG_REG_SURF_PIXBITS, VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB)); wr(VG_REG_SURF_PIXSHIFT, VG_PIXSHIFT(24, 16, 8, 0));
    wr(VG_REG_BLEND_MODE, VG_REG_BLEND_SRC_OVER); wr(VG_REG_AA_SAMPLES, VG_AA_NONE); wr(VG_REG_CRAMP_COUNT, 2);
    wf(VG_REG_MATRIX_SX, 1); wf(VG_REG_MATRIX_SY, 1); wf(VG_REG_PATH_SCALE, 1);
    wr(VG_REG_IMAGE_EN, 1);
    for (int i = 0; i < 9; i++) wf(VG_REG_TEX(0, VG_TEX_MATRIX(i)), m[i]);
    wr(VG_REG_TEX(0, VG_TEX_PIXBITS), VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB));
    wr(VG_REG_TEX(0, VG_TEX_PIXSHIFT), VG_PIXSHIFT(24, 16, 8, 0));
    wr(VG_REG_TEX(0, VG_TEX_TILING), 2); wr(VG_REG_TEX(0, VG_TEX_QUALITY), 2);
    uint32_t *p = tex, lv = 0;
    for (uint32_t s = T; s; p += s * s, s /= 2, lv++) {
        c.tex_ptr[0][lv] = (const uint8_t *)p;
        wr(VG_REG_TEX(0, VG_TEX_LV(lv, 1)), s * 4);
        wr(VG_REG_TEX(0, VG_TEX_LV(lv, 2)), s); wr(VG_REG_TEX(0, VG_TEX_LV(lv, 3)), s);
    }
    wr(VG_REG_TEX(0, VG_TEX_LEVELS), lv);
    for (int kind = 0; kind < 4; kind++) for (int gap = 254; gap <= 256; gap++) {
        n = 0;
        rect(0, 0, W, H);
        for (int i = 0; i < gap; i++) {
            path[n++] = VG_PATH_CMD_FLUSH;
            switch (kind) {
            case 0: path[n++] = VG_PATH_CMD_MOVE_TO; path[n++] = 0; path[n++] = 0; break;           /* no edges */
            case 1: rect(-40, 2, 3, 3); break;              /* outside of the surface */
            case 2: rect(5.6f, 2.3f, 0.3f, 0.4f); break;    /* between the samples */
            default: rect(5, 2, 1, 1);                      /* hidden by the mask */
            }
        }
        path[n++] = VG_PATH_CMD_FLUSH;
        rect(W - 2, H - 1, 2, 1);
        wr(VG_REG_MASK_EN, kind == 3);
        for (uint32_t i = 0; i < W * H; i++) surf[i] = i * 2654435761u;
        c.path_size = n * 4;
        vgc_draw(&c);
    }
    return 0;
}
