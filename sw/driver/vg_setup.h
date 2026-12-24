/*
 * vg_setup.h - values the driver derives once per draw for the core.
 *
 * The core evaluates paints and arcs in fixed point from coefficients that are
 * constant over a draw.  Working those out needs divisions, square roots and
 * trigonometry on user-supplied floats, which is driver work: it happens once
 * per draw, not once per pixel.
 */
#ifndef VG_SETUP_H
#define VG_SETUP_H

#include <math.h>
#include <stdint.h>
#include <string.h>
#include "vg_reg.h"

typedef void (*vg_setup_wr_t)(void *dev, uint32_t reg, uint32_t val);

static inline void vg_setup_f(vg_setup_wr_t wr, void *dev, uint32_t reg, float f)
{
    uint32_t u;
    memcpy(&u, &f, 4);
    wr(dev, reg, u);
}

/* Pixel format descriptor of a VG_FMT_* name.  Returns 0 if it is unknown. */
static inline int vg_setup_format(uint32_t fmt, uint32_t *bits, uint32_t *shift)
{
    switch (fmt) {
    case VG_FMT_RGBA8888: *bits = VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB); *shift = VG_PIXSHIFT(24, 16, 8, 0); return 1;
    case VG_FMT_RGBX8888: *bits = VG_PIXBITS(8, 8, 8, 0, 0, 5, VG_PIX_SRGB); *shift = VG_PIXSHIFT(24, 16, 8, 0); return 1;
    case VG_FMT_BGRA8888: *bits = VG_PIXBITS(8, 8, 8, 8, 0, 5, VG_PIX_SRGB); *shift = VG_PIXSHIFT(8, 16, 24, 0); return 1;
    case VG_FMT_RGB565:   *bits = VG_PIXBITS(5, 6, 5, 0, 0, 4, VG_PIX_SRGB); *shift = VG_PIXSHIFT(11, 5, 0, 0); return 1;
    case VG_FMT_RGBA4444: *bits = VG_PIXBITS(4, 4, 4, 4, 0, 4, VG_PIX_SRGB); *shift = VG_PIXSHIFT(12, 8, 4, 0); return 1;
    case VG_FMT_A8:       *bits = VG_PIXBITS(0, 0, 0, 8, 0, 3, 0);           *shift = 0; return 1;
    default: return 0;
    }
}

/* m: surface-to-paint matrix { sx, shx, tx, shy, sy, ty } */
static inline void vg_setup_linear(vg_setup_wr_t wr, void *dev, const float m[6],
                                   float x0, float y0, float x1, float y1)
{
    float ux = x1 - x0, uy = y1 - y0, usq = ux * ux + uy * uy;
    float gx = 0.f, gy = 0.f, g0 = 1.f, rho = 0.f;      /* degenerate: last stop */
    if (usq > 0.f) {
        double o = 1.0 / usq;
        gx = (float)(o * ((double)ux * m[0] + (double)uy * m[3]));
        gy = (float)(o * ((double)ux * m[1] + (double)uy * m[4]));
        g0 = (float)(o * ((double)ux * ((double)m[2] - x0) + (double)uy * ((double)m[5] - y0)));
        rho = sqrtf(gx * gx + gy * gy);
    }
    wr(dev, VG_REG_GRAD_TYPE, VG_GRAD_LINEAR);
    vg_setup_f(wr, dev, VG_REG_GRAD_GX, gx);
    vg_setup_f(wr, dev, VG_REG_GRAD_GY, gy);
    vg_setup_f(wr, dev, VG_REG_GRAD_G0, g0);
    vg_setup_f(wr, dev, VG_REG_GRAD_RHO, rho);
}

static inline void vg_setup_radial(vg_setup_wr_t wr, void *dev, const float m[6],
                                   float cx, float cy, float fx, float fy, float r)
{
    if (!(r > 0.f)) {                                   /* degenerate: last stop */
        const float id[6] = { 1, 0, 0, 0, 1, 0 };
        vg_setup_linear(wr, dev, id, 0, 0, 0, 0);
        return;
    }
    double o = 1.0 / r, ux = ((double)fx - cx) * o, uy = ((double)fy - cy) * o;
    double l = sqrt(ux * ux + uy * uy);
    if (l > 0.999) { ux *= 0.999 / l; uy *= 0.999 / l; } /* keep the focus inside */
    wr(dev, VG_REG_GRAD_TYPE, VG_GRAD_RADIAL);
    vg_setup_f(wr, dev, VG_REG_GRAD_GX,  (float)(m[0] * o));
    vg_setup_f(wr, dev, VG_REG_GRAD_GY,  (float)(m[1] * o));
    vg_setup_f(wr, dev, VG_REG_GRAD_G0,  (float)(((double)m[2] - cx) * o));
    vg_setup_f(wr, dev, VG_REG_GRAD_GHX, (float)(m[3] * o));
    vg_setup_f(wr, dev, VG_REG_GRAD_GHY, (float)(m[4] * o));
    vg_setup_f(wr, dev, VG_REG_GRAD_GH0, (float)(((double)m[5] - cy) * o));
    vg_setup_f(wr, dev, VG_REG_GRAD_FX,  (float)ux);
    vg_setup_f(wr, dev, VG_REG_GRAD_FY,  (float)uy);
    vg_setup_f(wr, dev, VG_REG_GRAD_D,   (float)(1.0 / (1.0 - ux * ux - uy * uy)));
}

/* Lower an end-point arc to VG_PATH_CMD_ARC_PARAM.
 * (x0,y0) start, (x1,y1) end, rot in degrees, ccw/large from the segment type.
 * out: the 11 words of the command.  Returns the number of words written; a
 * degenerate arc becomes a LINE_TO (3 words).  For code that feeds the core
 * directly; the OpenVG library uses arc_words() in vg_path.c, which repeats the
 * single-precision steps of the reference to land on the same pixels. */
static inline int vg_setup_arc(uint32_t out[11], float x0, float y0, float rh, float rv, float rot,
                               float x1, float y1, float dx1, float dy1, int large, int ccw)
{
    double a = fabs((double)rh), b = fabs((double)rv), ph = (double)rot * 0.017453292519943295;
    float v[2] = { x1, y1 };
    (void)x0; (void)y0;
    if (a > 0 && b > 0 && (dx1 != 0.f || dy1 != 0.f)) {
        double c = cos(ph), s = sin(ph);
        /* end point relative to the start point, on the unit circle */
        double ux = (dx1 * c + dy1 * s) / a, uy = (-dx1 * s + dy1 * c) / b;
        double l2 = ux * ux + uy * uy, k = 1.0 / l2 - 0.25;
        if (l2 > 0) {
            if (k < 0) { double g = 0.5 * sqrt(l2); a *= g; b *= g; ux /= g; uy /= g; k = 0; }
            k = sqrt(k);
            /* centre candidates: midpoint +- k * perpendicular */
            double sg = (large == ccw) ? 1.0 : -1.0;
            double cx = 0.5 * ux + sg * k * uy, cy = 0.5 * uy - sg * k * ux;
            double t0 = atan2(-cy, -cx), t1 = atan2(uy - cy, ux - cx), d = t1 - t0;
            const double tau = 6.283185307179586;
            if (ccw) { while (d <= 0) d += tau; } else { while (d >= 0) d -= tau; }
            float f[6] = { (float)(c * a * cx - s * b * cy), (float)(s * a * cx + c * b * cy),
                           (float)(c * a), (float)(s * a), (float)(-s * b), (float)(c * b) };
            int32_t t[2] = { (int32_t)floor(t0 / tau * 1073741824.0 + 0.5), (int32_t)floor(d / tau * 1073741824.0 + 0.5) };
            out[0] = VG_PATH_CMD_ARC_PARAM;
            memcpy(out + 1, f, 24);
            memcpy(out + 7, t, 8);
            memcpy(out + 9, v, 8);
            return 11;
        }
    }
    out[0] = VG_PATH_CMD_LINE_TO;
    memcpy(out + 1, v, 8);
    return 3;
}

#endif /* VG_SETUP_H */
