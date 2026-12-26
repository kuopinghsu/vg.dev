/*
 * perf.c - clocks per pixel of typical drawing jobs on the RTL.
 *
 *   perf [FIRST [COUNT]]         (which jobs; default all)
 *
 * One rectangle of 256x192 pixels per job, RGBA8888 surface unless noted, then small operations on that surface; perf_big (-DPERF_BIG): 1920x128
 * pixels and an image of 1024x1024, for pictures with rows as long as on a screen.  Counters come
 * from the PERF registers.  Environment: see vg_sim.cpp (VG_SIM_NOCACHE, VG_SIM_LATENCY).
 */
#include "vg_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef PERF_BIG
enum { W = 1920, H = 128, TW = 1024, TH = 1024 };
#define ALIGN _Alignas(64)                        /* rows begin with a memory line, like tiles */
#else
enum { W = 256, H = 192, TW = 256, TH = 256 };
#define ALIGN
#endif
uint64_t vg_sim_tex_bytes(void);                  /* read by the texture unit so far, vg_sim.cpp */
static vg_core_t c;
static ALIGN uint32_t surf[W * H * 4], tex[TW * TH * 2], path_buf[16];
static ALIGN uint8_t mask[W * H];
static void wr(uint32_t a, uint32_t v) { c.rf[a / 4] = v; }
static void wf(uint32_t a, float f) { uint32_t u; memcpy(&u, &f, 4); wr(a, u); }

typedef struct {
    const char *name;
    int paint, image, quality, ns, mask;    /* paint: VG_GRAD_*; image: 1 = unit 0 instead of paint */
    float alpha, scale, angle, persp;       /* scale: texels per pixel */
} job_t;
static const job_t jobs[] = {
    { "solid, opaque",                    0, 0, 0, 1, 0, 1.0f, 1, 0, 0 },
    { "solid, translucent",               0, 0, 0, 1, 0, 0.5f, 1, 0, 0 },
    { "solid, 4 samples per pixel",       0, 0, 0, 4, 0, 1.0f, 1, 0, 0 },
    { "solid through a mask",             0, 0, 0, 1, 1, 1.0f, 1, 0, 0 },
    { "linear gradient",                  1, 0, 0, 1, 0, 1.0f, 1, 0, 0 },
    { "radial gradient",                  2, 0, 0, 1, 0, 1.0f, 1, 0, 0 },
    { "image 1:1, nearest",               0, 1, 0, 1, 0, 1.0f, 1, 0, 0 },
    { "image 1:1, bilinear",              0, 1, 1, 1, 0, 1.0f, 1, 0, 0 },
    { "image rotated 30, bilinear",       0, 1, 1, 1, 0, 1.0f, 1, 30, 0 },
    { "image rotated 90, bilinear",       0, 1, 1, 1, 0, 1.0f, 1, 90, 0 },
    { "image enlarged 4x, bilinear",      0, 1, 1, 1, 0, 1.0f, 0.25f, 0, 0 },
    { "image reduced 2x, bilinear",       0, 1, 1, 1, 0, 1.0f, 2, 20, 0 },
    { "image rotated 30, best (EWA)",     0, 1, 2, 1, 0, 1.0f, 1, 30, 0 },
    { "image reduced 3x, best (EWA)",     0, 1, 2, 1, 0, 1.0f, 3, 20, 0 },
    { "image in perspective, bilinear",   0, 1, 1, 1, 0, 1.0f, 1, 20, 0.0015f },
    { "pattern paint, bilinear",          3, 0, 1, 1, 0, 1.0f, 1, 10, 0 },
};

static void texture(int u, const job_t *j)
{
    float a = j->angle * 3.14159265f / 180, k = j->scale, m[9] = { cosf(a) * k, -sinf(a) * k, 0, sinf(a) * k, cosf(a) * k, 0, j->persp, 0, 1 };
    m[2] = TW / 2 - m[0] * W / 2 - m[1] * H / 2; m[5] = TH / 2 - m[3] * W / 2 - m[4] * H / 2;
    for (int i = 0; i < 9; i++) wf(VG_REG_TEX(u, VG_TEX_MATRIX(i)), m[i]);
    wr(VG_REG_TEX(u, VG_TEX_PROJ), j->persp != 0);
    wr(VG_REG_TEX(u, VG_TEX_PIXBITS), VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB)); wr(VG_REG_TEX(u, VG_TEX_PIXSHIFT), VG_PIXSHIFT(24, 16, 8, 0));
    wr(VG_REG_TEX(u, VG_TEX_TILING), 2); wr(VG_REG_TEX(u, VG_TEX_QUALITY), (uint32_t)j->quality);
    int n = 0;
    uint32_t *p = tex;
    for (int w = TW, h = TH; ; w /= 2, h /= 2) {
        c.tex_ptr[u][n] = (const uint8_t *)p;
        wr(VG_REG_TEX(u, VG_TEX_LV(n, 1)), (uint32_t)w * 4); wr(VG_REG_TEX(u, VG_TEX_LV(n, 2)), (uint32_t)w); wr(VG_REG_TEX(u, VG_TEX_LV(n, 3)), (uint32_t)h);
        p += w * h; n++;
        if (j->quality != 2 || w == 1) break;
    }
    wr(VG_REG_TEX(u, VG_TEX_LEVELS), (uint32_t)n);
}

int main(int argc, char **argv)
{
    int first = argc > 1 ? atoi(argv[1]) : 0, count = argc > 2 ? atoi(argv[2]) : 99, n = (int)(sizeof jobs / sizeof jobs[0]);
    uint32_t s = 1;
    for (int i = 0; i < TW * TH * 2; i++) { s = s * 1664525u + 1013904223u; tex[i] = (s >> 8 & 0x3F3F3F3F) + (uint32_t)(i / 7 * 0x01020300) ; }
    for (int i = 0; i < W * H; i++) { s = s * 1664525u + 1013904223u; mask[i] = (uint8_t)(s >> 24); }
    c.cx0 = c.cy0 = INT32_MAX;
    for (int i = first; i < n && i < first + count; i++) {
        const job_t *j = &jobs[i];
        c.surf = (uint8_t *)surf; c.surf_stride = W * 4 * j->ns;
        for (int k = 0; k < W * H * 4; k++) surf[k] = (uint32_t)k * 2654435761u;
        wr(VG_REG_SURF_WIDTH, W); wr(VG_REG_SURF_HEIGHT, H); wr(VG_REG_SURF_SAMPLES, (uint32_t)j->ns);
        wr(VG_REG_SURF_PIXBITS, VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB)); wr(VG_REG_SURF_PIXSHIFT, VG_PIXSHIFT(24, 16, 8, 0));
        wr(VG_REG_BLEND_MODE, VG_REG_BLEND_SRC_OVER); wr(VG_REG_AA_SAMPLES, VG_AA_NONE); wr(VG_REG_CRAMP_COUNT, 3);
        for (int k = 0; k < 3; k++) { wf(VG_REG_RAMP_STOP(k, 0), k * 0.5f); for (int m = 1; m < 5; m++) wf(VG_REG_RAMP_STOP(k, m), m == 4 ? 1 : (float)((k * m) % 3) / 2); }
        wf(VG_REG_FILL_COLOR_R_F, 0.8f); wf(VG_REG_FILL_COLOR_G_F, 0.3f); wf(VG_REG_FILL_COLOR_B_F, 0.1f); wf(VG_REG_FILL_COLOR_A_F, j->alpha);
        wr(VG_REG_GRAD_TYPE, (uint32_t)j->paint); wr(VG_REG_IMAGE_EN, (uint32_t)j->image); wr(VG_REG_IMAGE_MODE, 0);
        wf(VG_REG_GRAD_GX, 1.0f / W); wf(VG_REG_GRAD_GY, 0.3f / W); wf(VG_REG_GRAD_G0, j->paint == 2 ? -0.5f : 0);
        wf(VG_REG_GRAD_GHY, 1.0f / W); wf(VG_REG_GRAD_GH0, -0.4f); wf(VG_REG_GRAD_RHO, 1.0f / W); wf(VG_REG_GRAD_FX, 0.2f); wf(VG_REG_GRAD_FY, 0.1f); wf(VG_REG_GRAD_D, 1 / (1 - 0.05f));
        wr(VG_REG_MASK_EN, (uint32_t)j->mask); wr(VG_REG_MASK_BITS, 8); c.mask = mask; c.mask_stride = W;
        if (j->image) texture(0, j);
        if (j->paint == VG_GRAD_PATTERN) texture(1, j);
        wf(VG_REG_MATRIX_SX, 1); wf(VG_REG_MATRIX_SY, 1); wf(VG_REG_PATH_SCALE, 1);
        float r[4] = { 0, 0, W, H };
        int k = 0;
        path_buf[k++] = VG_PATH_CMD_MOVE_TO; memcpy(&path_buf[k++], &r[0], 4); memcpy(&path_buf[k++], &r[1], 4);
        path_buf[k++] = VG_PATH_CMD_HLINE_TO; memcpy(&path_buf[k++], &r[2], 4);
        path_buf[k++] = VG_PATH_CMD_VLINE_TO; memcpy(&path_buf[k++], &r[3], 4);
        path_buf[k++] = VG_PATH_CMD_HLINE_TO; memcpy(&path_buf[k++], &r[0], 4);
        path_buf[k++] = VG_PATH_CMD_CLOSE_PATH;
        c.path = (const uint8_t *)path_buf; c.path_size = (uint32_t)k * 4;
        wr(VG_REG_PERF_CYCLES, 0); wr(VG_REG_PERF_CACHE_HIT, 0); wr(VG_REG_PERF_CACHE_MISS, 0);
        uint64_t tb = vg_sim_tex_bytes();
        vgc_draw(&c);
        uint32_t cyc = c.rf[VG_REG_PERF_CYCLES / 4], hit = c.rf[VG_REG_PERF_CACHE_HIT / 4], miss = c.rf[VG_REG_PERF_CACHE_MISS / 4];
        printf("%-34s %9u clocks  %6.2f clocks/pixel", j->name, cyc, (double)cyc / (W * H));
        tb = vg_sim_tex_bytes() - tb;
        if (hit + miss) printf("  hits %6.2f %%  %6.1f texture bytes/pixel", 100.0 * hit / (hit + miss), (double)tb / (W * H));
        printf("\n");
        fflush(stdout);
    }
    /* operations that the scissor limits: their time must depend on its size, not on the surface */
    static const struct { const char *name; int clear, size; } small[] = {
        { "clear, whole surface", 1, 0 }, { "clear, 16x16 pixels", 1, 16 }, { "clear, 1x1 pixel", 1, 1 }, { "whole surface, scissor 16x16", 0, 16 },
    };
    for (int i = n; i < n + (int)(sizeof small / sizeof small[0]) && i < first + count; i++) {
        if (i < first) continue;
        int s = small[i - n].size;
        wr(VG_REG_SURF_WIDTH, W); wr(VG_REG_SURF_HEIGHT, H); wr(VG_REG_SURF_SAMPLES, 1); c.surf = (uint8_t *)surf; c.surf_stride = W * 4;
        wr(VG_REG_SURF_PIXBITS, VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB)); wr(VG_REG_SURF_PIXSHIFT, VG_PIXSHIFT(24, 16, 8, 0));
        wr(VG_REG_BLEND_MODE, VG_REG_BLEND_SRC); wr(VG_REG_AA_SAMPLES, VG_AA_NONE); wr(VG_REG_GRAD_TYPE, 0); wr(VG_REG_IMAGE_EN, 0); wr(VG_REG_MASK_EN, 0);
        wf(VG_REG_FILL_COLOR_R_F, 0.5f); wf(VG_REG_FILL_COLOR_G_F, 0.5f); wf(VG_REG_FILL_COLOR_B_F, 0.5f); wf(VG_REG_FILL_COLOR_A_F, 1);
        wr(VG_REG_SCISSOR_EN, s != 0); wr(VG_REG_SCISSOR_COUNT, 1);
        wr(VG_REG_SCISSOR_RECT(0, 0), W / 2 + 8); wr(VG_REG_SCISSOR_RECT(0, 1), H / 2 + 4); wr(VG_REG_SCISSOR_RECT(0, 2), (uint32_t)s); wr(VG_REG_SCISSOR_RECT(0, 3), (uint32_t)s);
        if (!small[i - n].clear) {
            const float r[4] = { 0, 0, W, H };
            int k = 0;
            path_buf[k++] = VG_PATH_CMD_MOVE_TO; memcpy(&path_buf[k++], &r[0], 4); memcpy(&path_buf[k++], &r[1], 4);
            path_buf[k++] = VG_PATH_CMD_HLINE_TO; memcpy(&path_buf[k++], &r[2], 4);
            path_buf[k++] = VG_PATH_CMD_VLINE_TO; memcpy(&path_buf[k++], &r[3], 4);
            path_buf[k++] = VG_PATH_CMD_HLINE_TO; memcpy(&path_buf[k++], &r[0], 4);
            path_buf[k++] = VG_PATH_CMD_CLOSE_PATH;
            wf(VG_REG_MATRIX_SX, 1); wf(VG_REG_MATRIX_SY, 1); wf(VG_REG_PATH_SCALE, 1);
            c.path = (const uint8_t *)path_buf; c.path_size = (uint32_t)k * 4;
        }
        wr(VG_REG_PERF_CYCLES, 0);
        if (small[i - n].clear) vgc_clear(&c);
        else vgc_draw(&c);
        printf("%-34s %9u clocks\n", small[i - n].name, c.rf[VG_REG_PERF_CYCLES / 4]);
    }
    return 0;
}
