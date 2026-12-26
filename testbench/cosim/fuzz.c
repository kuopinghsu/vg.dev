/*
 * fuzz.c - random register settings, drawn by the RTL and by the C core.
 *
 *   fuzz DRAWS [SEED]
 *
 * Fills in vg_core_t directly and so reaches settings that the OpenVG layer rarely or
 * never uses together: every pixel format, 1/4/32 samples, all blend modes, masks of all
 * depths, scissor lists, colour transforms, all image modes, coverage buffer, clears,
 * negative strides, extreme matrices, buffers in rows and in tiles.  vg_sim.cpp does the comparison.
 */
#include "vg_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t S = 88172645463325252ull;
static uint32_t rnd(void) { S ^= S << 13; S ^= S >> 7; S ^= S << 17; return (uint32_t)(S >> 11); }
static int pick(int n) { return (int)(rnd() % (uint32_t)n); }
static float uni(float a, float b) { return a + (b - a) * (float)(rnd() & 0xFFFFFF) / 16777216.0f; }
static vg_core_t c;
static void wr(uint32_t a, uint32_t v) { c.rf[a / 4] = v; }
static void wf(uint32_t a, float f) { uint32_t u; memcpy(&u, &f, 4); wr(a, u); }

/* a random pixel format; returns log2 of its bits per pixel */
static int format(uint32_t *bits, uint32_t *shift, int surface)
{
    static const uint8_t f[][10] = {                /* r g b a l, shifts, log2 bpp */
        { 8, 8, 8, 8, 0, 24, 16, 8, 0, 5 }, { 8, 8, 8, 8, 0, 0, 8, 16, 24, 5 }, { 8, 8, 8, 0, 0, 24, 16, 8, 0, 5 }, { 8, 8, 8, 8, 0, 16, 8, 0, 24, 5 },
        { 5, 6, 5, 0, 0, 11, 5, 0, 0, 4 }, { 5, 5, 5, 1, 0, 11, 6, 1, 0, 4 }, { 4, 4, 4, 4, 0, 12, 8, 4, 0, 4 }, { 1, 5, 5, 5, 0, 15, 10, 5, 0, 4 },
        { 0, 0, 0, 0, 8, 0, 0, 0, 0, 3 }, { 0, 0, 0, 8, 0, 0, 0, 0, 0, 3 }, { 0, 0, 0, 4, 0, 0, 0, 0, 0, 2 }, { 0, 0, 0, 1, 0, 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 1, 0, 0, 0, 0, 0 } };
    int k = surface ? (pick(3) ? pick(4) : pick(13)) : pick(13);
    const uint8_t *p = f[k];
    uint32_t fl = (pick(2) ? VG_PIX_SRGB : 0) | (pick(2) ? VG_PIX_PRE : 0) | (p[4] ? VG_PIX_LUM : 0);
    if (p[3] == 0 || !(p[0] | p[4])) fl &= ~VG_PIX_PRE;
    *bits = p[0] | p[1] << 4 | p[2] << 8 | p[3] << 12 | p[4] << 16 | (uint32_t)p[9] << 20 | fl;
    *shift = p[5] | p[6] << 8 | p[7] << 16 | (uint32_t)p[8] << 24;
    return p[9];
}

/* zeros on a border that the tiled layout needs */
static void *aligned(size_t n)
{
    void *p;
    if (posix_memalign(&p, 4096, n)) exit(2);
    return memset(p, 0, n);
}

/* rows (or tiles) in a buffer filled with noise, blocks or one value; returns row 0 */
static uint8_t *rows(size_t row_bytes, int h, int32_t *stride, void **mem, int align, int tiled)
{
    size_t st = tiled ? VG_TILED_STRIDE(row_bytes) + 256 * pick(3) : (row_bytes + align - 1) / align * align + align * pick(4), off = tiled ? 0 : align * pick(16);
    size_t n = tiled ? VG_TILED_SIZE(st, h) : off + st * h + 64;
    uint8_t *m = *mem = aligned(n), v = (uint8_t)rnd();
    int kind = pick(4), cell = 1 + pick(12);
    for (size_t i = 0; i < n; i++) {
        if (kind == 0 || (kind == 1 && i % (size_t)(cell * 4) == 0) || (kind == 2 && pick(20) == 0)) v = (uint8_t)rnd();
        m[i] = kind == 2 && pick(4) ? (uint8_t)(v ? 255 : 0) : v;
    }
    if (pick(4) == 0 && !tiled) { *stride = -(int32_t)st; return m + off + st * (h - 1); }
    *stride = (int32_t)st;
    return m + off;
}

static uint32_t path_buf[4096];
static uint32_t path(int w, int h, int close_up)
{
    uint32_t n = 0;
    int shapes = pick(8) ? 1 : 1 + pick(5);
    float s = pick(6) ? 1.0f : 0.02f;
#define PUT(f) do { float v_ = (f); memcpy(&path_buf[n++], &v_, 4); } while (0)
#define P() do { PUT(uni(-0.2f, 1.2f) * w * s); PUT(uni(-0.2f, 1.2f) * h * s); } while (0)
    if (s != 1.0f) { wf(VG_REG_MATRIX_SX, 50); wf(VG_REG_MATRIX_SY, 50); }
    for (int k = 0; k < shapes; k++) {
        int m = close_up ? 1 : 1 + pick(8);
        for (int i = 0; i < m; i++) {
            if (pick(3) == 0) {                                     /* rectangle, often on pixel borders */
                float x = (float)pick(w) * s, y = (float)pick(h) * s, a = (float)(1 + pick(w)) * s, b = (float)(1 + pick(h)) * s;
                path_buf[n++] = VG_PATH_CMD_MOVE_TO; PUT(x); PUT(y);
                path_buf[n++] = VG_PATH_CMD_HLINE_TO; PUT(x + a);
                path_buf[n++] = VG_PATH_CMD_VLINE_TO; PUT(y + b);
                path_buf[n++] = VG_PATH_CMD_HLINE_TO; PUT(x);
            } else {
                path_buf[n++] = VG_PATH_CMD_MOVE_TO; P();
                for (int j = 0, e = 1 + pick(6); j < e; j++) switch (pick(4)) {
                    case 0: path_buf[n++] = VG_PATH_CMD_CUBIC_TO; P(); P(); P(); break;
                    case 1: path_buf[n++] = VG_PATH_CMD_QUAD_TO; P(); P(); break;
                    default: path_buf[n++] = VG_PATH_CMD_LINE_TO; P();
                }
            }
            path_buf[n++] = VG_PATH_CMD_CLOSE_PATH;
        }
        if (pick(40) == 0)                                          /* illegal: the path ends here */
            path_buf[n++] = pick(2) ? VG_PATH_CMD_LINE_TO | 0x20u << pick(3) : 0x12u + 2 * (uint32_t)pick(4);
        if (k < shapes - 1) path_buf[n++] = VG_PATH_CMD_FLUSH;
    }
    return n * 4;
}

/* returns the greatest number of texels per pixel */
static float matrix(int u, int w, int h, int tw, int th)
{
    int far = pick(8) == 0;                                     /* strongly reduced: the last mip-map levels */
    float a = uni(-3.2f, 3.2f), k = expf(far ? uni(2, 3.5f) : uni(-2.2f, 2.0f)), l = pick(3) ? k : expf(uni(-2.2f, 2.0f)), m[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    if (pick(3)) { m[0] = cosf(a) * k; m[1] = -sinf(a) * l; m[3] = sinf(a) * k; m[4] = cosf(a) * l; }
    m[2] = tw / 2.0f - m[0] * w / 2 - m[1] * h / 2 + uni(-9, 9) * (float)pick(2); m[5] = th / 2.0f - m[3] * w / 2 - m[4] * h / 2 + uni(-9, 9) * (float)pick(2);
    int proj = pick(4) == 0;
    if (proj) { m[6] = uni(-1, 1) / w; m[7] = uni(-1, 1) / h; }
    for (int i = 0; i < 9; i++) wf(VG_REG_TEX(u, VG_TEX_MATRIX(i)), m[i]);
    wr(VG_REG_TEX(u, VG_TEX_PROJ), (uint32_t)proj);
    return k > l ? k : l;
}

static void *texture(int u, int w, int h, void *old)
{
    void *mem;
    uint32_t b, s;
    int l2 = format(&b, &s, 0), tw = 1 + pick(120), th = 1 + pick(120), ti = pick(3) == 0;
    int ox = l2 < 3 && pick(3) == 0 ? pick(9) : ti && pick(2) ? pick(99) : 0, oy = pick(ti ? 2 : 9) == 0 ? pick(8) : 0;
    int bytes = l2 > 3 ? 1 << (l2 - 3) : 1;
    int32_t st;
    free(old);
    wr(VG_REG_TEX(u, VG_TEX_PIXBITS), b); wr(VG_REG_TEX(u, VG_TEX_PIXSHIFT), s); wr(VG_REG_TEX(u, VG_TEX_ORG_X), (uint32_t)ox);
    wr(VG_REG_TEX(u, VG_TEX_ORG_Y), (uint32_t)oy | (rnd() & 8)); wr(VG_REG_TEX(u, VG_TEX_LAYOUT), (uint32_t)ti);
    wr(VG_REG_TEX(u, VG_TEX_TILING), rnd() & 3);
    int q = pick(3), n = q == 2 ? 1 : 1;
    wr(VG_REG_TEX(u, VG_TEX_QUALITY), (uint32_t)q);
    for (int i = 0; i < 4; i++) wf(VG_REG_TEX(u, VG_TEX_FILL(i)), uni(-0.1f, 1.1f));
    float reach = matrix(u, w, h, tw, th);
    /* mip-map levels share one noisy buffer: only the addressing matters here */
    c.tex_ptr[u][0] = rows((((size_t)tw + ox) * (1u << l2) + 7) / 8, th + oy, &st, &mem, bytes, ti);
    for (int x = tw, y = th; ; n++) {
        wr(VG_REG_TEX(u, VG_TEX_LV(n - 1, 1)), (uint32_t)st); wr(VG_REG_TEX(u, VG_TEX_LV(n - 1, 2)), (uint32_t)x); wr(VG_REG_TEX(u, VG_TEX_LV(n - 1, 3)), (uint32_t)y);
        c.tex_ptr[u][n - 1] = c.tex_ptr[u][0];
        if (q != 2 || (x == 1 && y == 1) || n == VG_MAX_MIP || (pick(4) == 0 && reach < 8 << (n - 1))) break;   /* not too few levels: the filter would read thousands of texels per pixel */
        x = (x + 1) / 2; y = (y + 1) / 2;
    }
    wr(VG_REG_TEX(u, VG_TEX_LEVELS), (uint32_t)n);
    return mem;
}

int main(int argc, char **argv)
{
    long n = argc > 1 ? atol(argv[1]) : 1000;
    if (argc > 2) for (long i = 0, k = atol(argv[2]) * 97 + 1; i < k; i++) S = S * 6364136223846793005ull + 1442695040888963407ull;
    void *smem = 0, *mmem = 0, *tmem[2] = { 0, 0 };
    int w = 0, h = 0, ns = 1, lay = 0, alias = getenv("VG_SIM_ALIAS") && atoi(getenv("VG_SIM_ALIAS"));
    c.cx0 = c.cy0 = INT32_MAX;
    for (long i = 0; i < n; i++) {
        uint32_t b, s;
        if (!c.surf || pick(6) == 0) {                              /* new surface */
            w = 1 + pick(pick(3) ? 100 : 400); h = 1 + pick(pick(3) ? 60 : 200);
            ns = (int[]){ 1, 1, 1, 4, 32 }[pick(5)];
            int l2 = format(&b, &s, 1);
            if (ns == 32) { w = 1 + w / 4; h = 1 + h / 2; }
            free(smem);
            lay = pick(3) ? 0 : pick(8);                            /* VG_LAYOUT_*; the mask's is chosen with it */
            c.surf = rows(((size_t)w * ns * (1u << l2) + 7) / 8, h, &c.surf_stride, &smem, l2 > 3 ? 1 << (l2 - 3) : 1, lay & VG_LAYOUT_SURF);
            wr(VG_REG_SURF_WIDTH, (uint32_t)w); wr(VG_REG_SURF_HEIGHT, (uint32_t)h); wr(VG_REG_SURF_SAMPLES, (uint32_t)ns);
            wr(VG_REG_SURF_PIXBITS, b); wr(VG_REG_SURF_PIXSHIFT, s); wr(VG_REG_SURF_STRIDE, (uint32_t)c.surf_stride);
            free(c.cov); c.cov = aligned(lay & VG_LAYOUT_COV ? VG_TILED_SIZE(VG_TILED_STRIDE(w * 4), h) : (size_t)w * h * 4);
            c.mask = 0;
        }
        wr(VG_REG_AA_SAMPLES, (uint32_t)pick(3)); wr(VG_REG_FILL_RULE, rnd() & 1); wr(VG_REG_BLEND_MODE, (uint32_t)(pick(3) ? pick(10) : pick(2)));
        int few = pick(2);                              /* few and small rectangles: the area to draw to is small too */
        wr(VG_REG_SCISSOR_EN, pick(3) == 0); wr(VG_REG_SCISSOR_COUNT, (uint32_t)pick(few ? 4 : 33));
        for (int k = 0; k < 32; k++) {
            wr(VG_REG_SCISSOR_RECT(k, 0), (uint32_t)(pick(w + 20) - 10)); wr(VG_REG_SCISSOR_RECT(k, 1), (uint32_t)(pick(h + 20) - 10));
            wr(VG_REG_SCISSOR_RECT(k, 2), (uint32_t)(pick(few && w > 12 ? 12 : w) - 1)); wr(VG_REG_SCISSOR_RECT(k, 3), (uint32_t)(pick(few && h > 12 ? 12 : h) - 1));
        }
        if (pick(4) == 0 || !c.mask) {
            static const int mb[] = { 1, 4, 8 };
            int m = mb[pick(3)];
            free(mmem);
            lay = (lay & ~VG_LAYOUT_MASK) | (pick(3) ? 0 : VG_LAYOUT_MASK);
            wr(VG_REG_MASK_BITS, (uint32_t)m);
            c.mask = rows((size_t)(w * (ns > 1 ? ns : m) + 7) / 8, h, &c.mask_stride, &mmem, 4, lay & VG_LAYOUT_MASK);
        }
        wr(VG_REG_SURF_LAYOUT, (uint32_t)lay);
        wr(VG_REG_MASK_EN, pick(3) == 0);
        wr(VG_REG_COLOR_XFORM_EN, pick(4) == 0);
        for (int k = 0; k < 8; k++) wf(VG_REG_COLOR_XFORM_0 + 4 * (uint32_t)k, k < 4 ? (pick(4) ? uni(-1, 2) : uni(-127, 127)) : uni(-1, 1));
        int pack = alias && pick(4);                            /* colours that fit the packed registers */
        for (int k = 0; k < 4; k++) wf(VG_REG_FILL_COLOR_R_F + 4 * (uint32_t)k, pack ? (float)pick(256) / 255.0f : pick(4) ? uni(-0.1f, 1.1f) : (float)pick(2));
        if (pick(2)) wf(VG_REG_FILL_COLOR_A_F, 1);

        int paint = pick(2) ? 0 : pick(4);
        wr(VG_REG_GRAD_TYPE, (uint32_t)paint); wr(VG_REG_GRAD_SPREAD, (uint32_t)pick(3));
        if (paint == VG_GRAD_LINEAR || paint == VG_GRAD_RADIAL) {
            float a = uni(-3.2f, 3.2f), k = expf(pick(6) ? uni(-1.5f, 2) : uni(2, 7)) / (float)w;   /* now and then a tiny circle */
            wf(VG_REG_GRAD_GX, cosf(a) * k); wf(VG_REG_GRAD_GY, sinf(a) * k); wf(VG_REG_GRAD_G0, uni(-0.7f, 0.7f));
            wf(VG_REG_GRAD_GHX, -sinf(a) * k); wf(VG_REG_GRAD_GHY, cosf(a) * k); wf(VG_REG_GRAD_GH0, uni(-0.7f, 0.7f));
            wf(VG_REG_GRAD_RHO, pick(5) ? k : 0);
            float fx = uni(-0.7f, 0.7f), fy = uni(-0.7f, 0.7f);
            wf(VG_REG_GRAD_FX, fx); wf(VG_REG_GRAD_FY, fy); wf(VG_REG_GRAD_D, 1 / (1 - fx * fx - fy * fy));
        }
        if (pick(3) == 0) {                                     /* also before draws that do not use it */
            int st = 2 + pick(pick(10) ? 8 : pack ? 15 : 250);
            float o = 0;
            wr(VG_REG_CRAMP_COUNT, (uint32_t)st); wr(VG_REG_RAMP_PREMULT, rnd() & 1);
            for (int j = 0; j < st; j++) {
                o = j == 0 ? 0 : j == st - 1 ? 1 : pick(8) ? uni(o, o + 3 * (1 - o) / (float)st) : o;
                wf(VG_REG_RAMP_STOP(j, 0), o);
                for (int m = 1; m < 5; m++) wf(VG_REG_RAMP_STOP(j, m), pack ? (float)pick(256) / 255.0f : uni(0, 1));
            }
        }
        if (c.rf[VG_REG_CRAMP_COUNT / 4] < 2) wr(VG_REG_CRAMP_COUNT, 2);
        int im = pick(4) == 0;
        wr(VG_REG_IMAGE_EN, (uint32_t)im); wr(VG_REG_IMAGE_MODE, (uint32_t)pick(3));
        if (im) tmem[0] = texture(0, w, h, tmem[0]);
        if (paint == VG_GRAD_PATTERN) tmem[1] = texture(1, w, h, tmem[1]);

        for (int k = 0; k < 6; k++) wf(VG_REG_MATRIX_SX + 4 * (uint32_t)k, k == 0 || k == 4 ? 1 : 0);
        if (pick(4) == 0) { wf(VG_REG_MATRIX_SHX, uni(-1, 1)); wf(VG_REG_MATRIX_SHY, uni(-1, 1)); wf(VG_REG_MATRIX_TX, uni(-9, 9)); }
        wf(VG_REG_PATH_SCALE, 1); wf(VG_REG_PATH_BIAS, 0);
        c.path = (const uint8_t *)path_buf;
        c.path_size = path(w, h, 0);
        wr(VG_REG_RASTER_SINK, pick(8) == 0);
        if (pick(20) == 0) vgc_clear(&c); else vgc_draw(&c);
        if (c.rf[VG_REG_RASTER_SINK / 4]) {
            if (pick(2)) { c.path_size = path(w, h, 0); vgc_draw(&c); }
            wr(VG_REG_RASTER_SINK, 0);
            vgc_resolve(&c);
        }
    }
    printf("%ld draws\n", n);
    return 0;
}
