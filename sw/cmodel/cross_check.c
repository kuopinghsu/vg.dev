/*
 * cross_check.c - random scenes, drawn through the OpenVG API.
 *
 *   cross_check OUT SCENES [SAMPLES [FIRST]]
 *
 * The same file is linked once with the reference implementation and once with
 * the C-model; cross_check.py compares the two outputs.  It covers cases that
 * the CTS leaves out, e.g. rotated and perspective images at the best quality.
 * OUT receives, for each scene, one byte for its kind and SIZE*SIZE RGBA pixels.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <VG/openvg.h>
#include <VG/vgu.h>
#include <EGL/egl.h>

#define SIZE 96

static uint32_t g_seed;
static uint32_t rnd(void) { g_seed = g_seed * 1664525u + 1013904223u; return g_seed >> 8; }
static int pick(int n) { return (int)(rnd() % (uint32_t)n); }
static float uni(float a, float b) { return a + (b - a) * (float)rnd() / 16777216.0f; }

static VGPaint paint_color(void)
{
    VGPaint p = vgCreatePaint();
    float c[4] = { uni(0, 1), uni(0, 1), uni(0, 1), pick(2) ? 1.0f : uni(0, 1) };
    vgSetParameterfv(p, VG_PAINT_COLOR, 4, c);
    return p;
}

static VGPaint paint_gradient(int radial)
{
    VGPaint p = vgCreatePaint();
    float s[25], g[5], o = 0;
    int n = 2 + pick(4);
    for (int i = 0; i < n; i++) {
        s[5 * i] = i == 0 ? 0.0f : i == n - 1 ? 1.0f : (o = uni(o, 1.0f));
        for (int k = 1; k < 5; k++) s[5 * i + k] = uni(0, 1);
    }
    for (int i = 0; i < 4; i++) g[i] = uni(0, SIZE);
    vgSetParameteri(p, VG_PAINT_TYPE, radial ? VG_PAINT_TYPE_RADIAL_GRADIENT : VG_PAINT_TYPE_LINEAR_GRADIENT);
    vgSetParameterfv(p, VG_PAINT_COLOR_RAMP_STOPS, 5 * n, s);
    vgSetParameteri(p, VG_PAINT_COLOR_RAMP_SPREAD_MODE, VG_COLOR_RAMP_SPREAD_PAD + pick(3));
    vgSetParameteri(p, VG_PAINT_COLOR_RAMP_PREMULTIPLIED, pick(2));
    if (radial) {
        g[4] = uni(10, 60);
        g[2] = g[0] + uni(-0.6f, 0.6f) * g[4]; g[3] = g[1] + uni(-0.6f, 0.6f) * g[4];
        vgSetParameterfv(p, VG_PAINT_RADIAL_GRADIENT, 5, g);
    } else vgSetParameterfv(p, VG_PAINT_LINEAR_GRADIENT, 4, g);
    return p;
}

static VGImage image(int w, int h)
{
    static const VGImageFormat f[] = { VG_sRGBA_8888, VG_sRGBA_8888_PRE, VG_lRGBA_8888, VG_sRGB_565, VG_sL_8, VG_sRGBX_8888 };
    VGImage im = vgCreateImage(f[pick(6)], w, h, VG_IMAGE_QUALITY_NONANTIALIASED | VG_IMAGE_QUALITY_FASTER | VG_IMAGE_QUALITY_BETTER);
    uint32_t *d = malloc((size_t)(w * h) * 4);
    int cell = 1 + pick(6);
    uint32_t a = rnd() << 8 | 0xff, b = rnd() << 8 | (pick(2) ? 0xff : 0x80);
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) d[y * w + x] = pick(8) == 0 ? rnd() << 8 | 0xff : ((x / cell + y / cell) & 1) ? a : b;
    vgImageSubData(im, d, w * 4, VG_sRGBA_8888, 0, 0, w, h);
    free(d);
    return im;
}

static VGPath path(void)
{
    static const VGubyte seg[] = { VG_LINE_TO_ABS, VG_LINE_TO_ABS, VG_QUAD_TO_ABS, VG_CUBIC_TO_ABS, VG_SCUBIC_TO_ABS, VG_SQUAD_TO_ABS,
                                   VG_HLINE_TO_ABS, VG_VLINE_TO_ABS, VG_SCCWARC_TO_ABS, VG_LCWARC_TO_ABS, VG_CLOSE_PATH };
    static const int cnt[] = { 2, 2, 4, 6, 4, 2, 1, 1, 5, 5, 0 };
    VGPath p = vgCreatePath(VG_PATH_FORMAT_STANDARD, VG_PATH_DATATYPE_F, 1, 0, 0, 0, VG_PATH_CAPABILITY_ALL);
    VGubyte s[16];
    float c[80];
    int n = 3 + pick(8), k = 0;
    s[0] = VG_MOVE_TO_ABS; c[k++] = uni(5, 90); c[k++] = uni(5, 90);
    for (int i = 1; i < n; i++) {
        int t = pick(11);
        s[i] = seg[t];
        if (cnt[t] == 5) { c[k++] = uni(5, 40); c[k++] = uni(5, 40); c[k++] = uni(0, 360); c[k++] = uni(5, 90); c[k++] = uni(5, 90); }
        else for (int j = 0; j < cnt[t]; j++) c[k++] = uni(-10, 106);
    }
    vgAppendPathData(p, n, s, c);
    return p;
}

static void user_matrix(float s0, float s1)
{
    vgLoadIdentity();
    vgTranslate(SIZE / 2.0f, SIZE / 2.0f);
    vgRotate(uni(0, 360));
    if (pick(2)) vgShear(uni(-0.5f, 0.5f), uni(-0.5f, 0.5f));
    vgScale(uni(s0, s1), uni(s0, s1));
}

static const char *const kinds[] = { "fill", "stroke", "linear", "radial", "pattern", "image-near", "image-fast", "image-best", "perspective", "blend" };
#define KINDS 10

static void scene(int kind)
{
    static const VGRenderingQuality q[] = { VG_RENDERING_QUALITY_NONANTIALIASED, VG_RENDERING_QUALITY_FASTER, VG_RENDERING_QUALITY_BETTER };
    float bg[4] = { uni(0, 1), uni(0, 1), uni(0, 1), pick(2) ? 1.0f : uni(0, 1) };
    VGPaint pt = VG_INVALID_HANDLE;
    VGPath p = VG_INVALID_HANDLE;
    VGImage im = VG_INVALID_HANDLE;
    vgSetfv(VG_CLEAR_COLOR, 4, bg);
    vgClear(0, 0, SIZE, SIZE);
    vgSeti(VG_RENDERING_QUALITY, (VGint)q[pick(3)]);
    vgSeti(VG_FILL_RULE, pick(2) ? VG_EVEN_ODD : VG_NON_ZERO);
    vgSeti(VG_BLEND_MODE, kind == 9 ? VG_BLEND_SRC + pick(10) : VG_BLEND_SRC_OVER);
    vgSeti(VG_IMAGE_MODE, VG_DRAW_IMAGE_NORMAL);
    vgSeti(VG_MATRIX_MODE, VG_MATRIX_FILL_PAINT_TO_USER); vgLoadIdentity();
    vgSeti(VG_MATRIX_MODE, VG_MATRIX_PATH_USER_TO_SURFACE); vgLoadIdentity();
    if (kind >= 5 && kind <= 8) {
        int w = 16 + pick(80), h = 16 + pick(80);
        im = image(w, h);
        vgSeti(VG_IMAGE_QUALITY, kind == 5 ? VG_IMAGE_QUALITY_NONANTIALIASED : kind == 6 ? VG_IMAGE_QUALITY_FASTER :
                                 kind == 7 ? VG_IMAGE_QUALITY_BETTER : 1 << pick(3));
        vgSeti(VG_MATRIX_MODE, VG_MATRIX_IMAGE_USER_TO_SURFACE);
        user_matrix(0.15f, 1.8f);
        vgTranslate(-w / 2.0f, -h / 2.0f);
        if (kind == 8) {
            float m[9];
            vgGetMatrix(m);
            m[2] = uni(-0.004f, 0.004f); m[5] = uni(-0.004f, 0.004f);
            vgLoadMatrix(m);
        }
        vgDrawImage(im);
    } else {
        p = path();
        pt = kind == 2 ? paint_gradient(0) : kind == 3 ? paint_gradient(1) : paint_color();
        if (kind == 4) {
            float f[4] = { uni(0, 1), uni(0, 1), uni(0, 1), uni(0, 1) };
            im = image(8 + pick(40), 8 + pick(40));
            vgSetfv(VG_TILE_FILL_COLOR, 4, f);
            vgSeti(VG_IMAGE_QUALITY, 1 << pick(3));
            vgSetParameteri(pt, VG_PAINT_TYPE, VG_PAINT_TYPE_PATTERN);
            vgSetParameteri(pt, VG_PAINT_PATTERN_TILING_MODE, VG_TILE_FILL + pick(4));
            vgPaintPattern(pt, im);
        }
        if (kind >= 2 && kind <= 4) {
            vgSeti(VG_MATRIX_MODE, VG_MATRIX_FILL_PAINT_TO_USER);
            if (kind == 4 || pick(2)) user_matrix(0.3f, 2.0f);
        }
        vgSeti(VG_MATRIX_MODE, VG_MATRIX_PATH_USER_TO_SURFACE);
        if (pick(2)) { user_matrix(0.4f, 1.5f); vgTranslate(-SIZE / 2.0f, -SIZE / 2.0f); }
        if (kind == 1) {
            float d[4] = { uni(1, 20), uni(1, 20), uni(1, 20), uni(1, 20) };
            vgSetf(VG_STROKE_LINE_WIDTH, uni(0.5f, 14));
            vgSetf(VG_STROKE_MITER_LIMIT, uni(1, 8));
            vgSeti(VG_STROKE_CAP_STYLE, VG_CAP_BUTT + pick(3));
            vgSeti(VG_STROKE_JOIN_STYLE, VG_JOIN_MITER + pick(3));
            vgSetfv(VG_STROKE_DASH_PATTERN, pick(2) ? 4 : 0, d);
            vgSetf(VG_STROKE_DASH_PHASE, uni(-10, 10));
        }
        vgSetPaint(pt, VG_FILL_PATH | VG_STROKE_PATH);
        vgDrawPath(p, kind == 1 ? VG_STROKE_PATH : VG_FILL_PATH);
    }
    if (im) vgDestroyImage(im);
    if (p) vgDestroyPath(p);
    if (pt) vgDestroyPaint(pt);
}

int main(int argc, char **argv)
{
    int n = argc > 2 ? atoi(argv[2]) : 100, samples = argc > 3 ? atoi(argv[3]) : 1, first = argc > 4 ? atoi(argv[4]) : 0, bad = 0;
    EGLint want[] = { EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8, EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
                      EGL_SAMPLES, samples, EGL_NONE }, dim[] = { EGL_WIDTH, SIZE, EGL_HEIGHT, SIZE, EGL_NONE }, got = 0;
    static unsigned char px[SIZE * SIZE * 4];
    EGLDisplay d = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    EGLConfig cfg;
    FILE *f = argc > 1 ? fopen(argv[1], "wb") : 0;
    if (!f || !eglInitialize(d, 0, 0) || !eglBindAPI(EGL_OPENVG_API) || !eglChooseConfig(d, want, &cfg, 1, &got) || got != 1) return 2;
    eglGetConfigAttrib(d, cfg, EGL_CONFIG_ID, &got);
    EGLSurface s = eglCreatePbufferSurface(d, cfg, dim);
    EGLContext c = eglCreateContext(d, cfg, EGL_NO_CONTEXT, 0);
    if (!eglMakeCurrent(d, s, s, c)) return 2;
    for (int i = first; i < first + n; i++) {
        g_seed = (uint32_t)i * 7919u + 17u;
        rnd(); rnd();
        scene(i % KINDS);
        if (vgGetError() != VG_NO_ERROR) bad++;
        vgReadPixels(px, SIZE * 4, VG_sRGBA_8888, 0, 0, SIZE, SIZE);
        fputc(i % KINDS, f);
        fwrite(px, 1, sizeof px, f);
    }
    fclose(f);
    printf("%d scenes, config %d, %d API errors, kinds:", n, (int)got, bad);
    for (int i = 0; i < KINDS; i++) printf(" %s", kinds[i]);
    printf("\n");
    eglTerminate(d);
    return bad != 0;
}
