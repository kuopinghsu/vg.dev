/*
 * vg_core.h - integer-only model of the Tessara-VG core.
 *
 * vg_core.c is the reference for the RTL.  Rules for everything in that file
 * (checked by rtl_check.sh):
 *   - integers only: no float/double, no maths library
 *   - no dynamic memory: on-chip memories are fixed arrays in vg_core_t,
 *     everything else is addressed through the memory pointers below
 *   - every loop is bounded by a parameter in this file or by a register value
 *
 * Number formats are named Um.n / Sm.n: m integer bits, n fraction bits.
 */
#ifndef VG_CORE_H
#define VG_CORE_H

#include <stdint.h>
#include "vg_reg.h"

/* --- Number formats (synthesis parameters) --------------------------------
 * Fraction bits, chosen by measurement (-DVG_xx=n overrides one of them).
 * "Fails" and "passes" are the CTS result on configs 1, 6, 11 and 21 with only
 * this value changed; every value listed as passing scores 100 %.  The value
 * used is the smallest one after which neither the CTS pictures nor the random
 * scenes of cross_check.c get noticeably closer to the reference.
 *
 *         used  tried                    effect of fewer bits
 *   VF     13   8 .. 13 pass             edges move: 8 bits, 4x the visible differences
 *                                        (13 is the most that fits beside VI = 17)
 *   VI     17   16 fails (B10104)        range, not precision
 *   CF     20   13 .. 22 pass            1-level colour differences: 18 bits, 2x; 14 bits, 20x
 *   WF     16   8 .. 16 pass             1-level differences
 *   GF     20   14 .. 24 pass            1-level gradient differences
 *   RF     22   12 .. 22 pass            1-level radial gradient differences
 *   UF     16   8 .. 20 pass             12 bits, 4x the 1-level differences in images
 *   EF     16   the CTS passes with 1    the CTS has no rotated image in best quality;
 *                                        random scenes: 12 bits, 2x; 8 bits, 30x
 *   AF     20   14 .. 24 pass            no gain above 20
 *   PF     20   12 .. 32 pass            no gain above 20
 *   TF     22   18 .. 34 pass            no gain above 22
 *   MF     28   22 fails (K20104)        24 passes; no gain above 28
 *
 * Smallest area: VF 8, CF 14, WF 10, GF 16, RF 14, UF 8, EF 8, AF 16, PF 12,
 * TF 18, MF 24 together still pass, with about 5 times the pixel differences.
 *
 * The integer part of each signal is declared with SIG() in vg_core.c and
 * verified by "make width-check".  Limits: VI + VF <= 30, VF < AF, CF <= 23,
 * GF, RF, UF, EF < MF. */
#ifndef VG_VF
#define VG_VF        13         /* vertex / sample position                   */
#endif
#ifndef VG_VI
#define VG_VI        17         /* vertex integer bits: guard band +-131072 px*/
#endif
#ifndef VG_AF
#define VG_AF        20         /* path front-end accumulators                */
#endif
#ifndef VG_PF
#define VG_PF        20         /* user-space path coordinates, S30.PF        */
#endif
#ifndef VG_TF
#define VG_TF        22         /* sine / cosine for arcs; also CORDIC steps  */
#endif
#ifndef VG_MF
#define VG_MF        28         /* texture and gradient matrix registers      */
#endif
#ifndef VG_CF
#define VG_CF        20         /* colour; 1.0 is exactly 1 << CF             */
#endif
#ifndef VG_WF
#define VG_WF        16         /* coverage and filter weights                */
#endif
#ifndef VG_GF
#define VG_GF        20         /* gradient parameter                         */
#endif
#ifndef VG_RF
#define VG_RF        22         /* radial gradient coordinate                 */
#endif
#ifndef VG_UF
#define VG_UF        16         /* texel coordinate                           */
#endif
#ifndef VG_EF
#define VG_EF        16         /* EWA filter derivatives                     */
#endif
#if VG_VI + VG_VF > 30 || VG_VF >= VG_AF || VG_CF > 23 || VG_GF >= VG_MF || VG_RF >= VG_MF || VG_UF >= VG_MF || VG_EF >= VG_MF
#error "unsupported combination of number formats"
#endif

/* --- Structure sizes ----------------------------------------------------- */
#define VG_TILE_W    64         /* pixels evaluated from one delta buffer     */
#define VG_TILE_H    8          /* rows sharing one edge list                 */
#define VG_MAX_SMP   32         /* samples per pixel                          */
#define VG_DIRECT    32         /* edges held on chip; more go through binning */
#define VG_MAX_DIM   16384      /* surface width / height limit               */
#define VG_CURVE_SEG 256        /* most line segments per curve               */
/* A curve gets the smallest power of two of segments whose chords stay within
 * 2^-VG_CURVE_TOL pixels of it.  Measured over 1200 random scenes: 10 is as close to
 * the reference as always using 256 segments and saves 40 % of the edges of the
 * tiger; 8 triples the pixels that differ by more than one level. */
#ifndef VG_CURVE_TOL
#define VG_CURVE_TOL 10
#endif
#define VG_MAX_EDGES 262144     /* edges per shape                            */

typedef struct { int32_t x0, y0, x1, y1, dir; } vgc_edge_t;     /* y0 < y1    */
typedef struct { int32_t r, g, b, a; uint32_t f; } vgc_col_t;   /* f: VG_PIX_* */

typedef struct {                /* decoded pixel format */
    uint8_t  rb, gb, bb, ab, lb, rs, gs, bs, as, l2bpp;
    uint32_t f;
} vgc_fmt_t;

typedef struct { const uint8_t *base; int32_t stride, w, h; } vgc_level_t;

typedef struct {                /* texture unit, decoded once per draw */
    vgc_fmt_t   fmt;
    vgc_level_t lv[VG_MAX_MIP];
    int         levels, orgx, orgy, tiling, quality, proj;
    int         tiled;          /* memory layout, see VG_REG_SURF_LAYOUT      */
    int64_t     m[9];           /* S.MF */
    vgc_col_t   fill;
    int         ewa_valid;      /* filter shape is constant for affine maps */
    int         ewa_ok, ewa_level;
    int32_t     ewa_usize, ewa_vsize;   /* U.EF */
    int64_t     ewa_a, ewa_b, ewa_c;    /* S.30 */
} vgc_tex_t;

typedef struct { int32_t ofs; int64_t inv; vgc_col_t c; } vgc_stop_t;

typedef struct {
    /* ---- register file ---- */
    uint32_t rf[(0x2000 + VG_MAX_RAMP_STOPS * 32) / 4];

    /* ---- external memory (bus addresses in hardware) ---- */
    uint8_t        *surf;       /* row 0 of the surface                       */
    int32_t         surf_stride;/* bytes, may be negative                     */
    const uint8_t  *mask;
    int32_t         mask_stride;
    const uint8_t  *path;
    uint32_t        path_size;
    const uint8_t  *tex_ptr[2][VG_MAX_MIP];
    uint32_t       *cov;        /* width*height sample masks (more if tiled)  */
    vgc_edge_t     *edge;       /* VG_MAX_EDGES entries                       */
    uint32_t       *tile_head;  /* tiles+1 entries                            */
    uint32_t       *tile_ids;
    uint32_t        tile_ids_cap;
    uint32_t        tile_ids_need;  /* set when the ID list did not fit       */

    /* ---- per-draw state ---- */
    int      w, h, ns, smp_n, sink, even_odd, blend, scissor_n;
    int      surf_tiled, cov_tiled, mask_tiled;
    int32_t  scis[VG_MAX_SCISSOR][4];
    int      ax0, ay0, ax1, ay1;            /* area that all of them lie in: nothing else is visited */
    int32_t  sx[VG_MAX_SMP], sy[VG_MAX_SMP], sw[VG_MAX_SMP], smp_r;
    int      gaussian;
    vgc_fmt_t sfmt;
    int      mask_en, mask_l2;
    int      xform_en; int64_t xform[8];
    int      paint, spread, ramp_n, image_en, image_mode;
    int64_t  g[6]; int32_t g_rho, g_fx, g_fy; int64_t g_d;
    vgc_stop_t ramp[VG_MAX_RAMP_STOPS];
    int64_t  ramp_avg[4];
    uint32_t ramp_fmt;
    vgc_col_t solid;
    vgc_tex_t tex[2];
    int      src_const;         /* source colour does not depend on x,y       */
    vgc_col_t src; int32_t sar, sag, sab;
    int      memo; uint32_t memo_d, memo_cov, memo_out;

    /* ---- rasteriser ---- */
    uint32_t n_edge;
    int32_t  bx0, by0, bx1, by1;            /* bounding box of the shape      */
    int      cx0, cy0, cx1, cy1;            /* bounding box of coverage buffer */
    int16_t  delta[VG_TILE_W][VG_MAX_SMP];
    int16_t  carry[VG_TILE_H][VG_MAX_SMP];

    /* front-end registers: position in the path and current points (S30.PF user
     * space; cx/cy and mx/my are the current and sub-path start in surface space) */
    struct { uint32_t pos; int64_t ox, oy, sx, sy, px, py, cx, cy, mx, my; } fe;

    uint32_t error;
    uint32_t perf_edges;
} vg_core_t;

enum { VGC_OK = 0, VGC_BAD_PATH = 1, VGC_EDGE_OVERFLOW = 2, VGC_NEED_IDS = 4 };

/* Run the path in path/path_size.  Returns VGC_* flags.  VGC_NEED_IDS means the
 * core stopped before drawing a shape because the tile lists do not fit: provide
 * tile_ids_need entries and call vgc_resume(), which draws that shape and goes on
 * with the rest of the path.  It can happen again for a later, larger shape. */
int vgc_draw(vg_core_t *c);
int vgc_resume(vg_core_t *c);
int vgc_clear(vg_core_t *c);    /* fill the surface inside the scissor        */
int vgc_resolve(vg_core_t *c);  /* paint and clear the coverage buffer        */

#endif /* VG_CORE_H */
