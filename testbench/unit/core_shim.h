// Functions of vg_core.c made callable from the unit tests.
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void shim_unpack(uint32_t raw, uint32_t bits, uint32_t shift, uint32_t o[4]);
uint32_t shim_pack(const uint32_t c[4], uint32_t bits, uint32_t shift);
void shim_convert(const uint32_t c[4], uint32_t from, uint32_t to, uint32_t o[4]);
void shim_xform(const uint32_t c[4], const int32_t scale[4], const int32_t bias[4], uint32_t o[4]);
uint64_t shim_sqrtw(unsigned __int128 v);
#ifdef __cplusplus
}
#endif
#ifdef __cplusplus
extern "C" {
#endif
/* Run a path through the front end only.  Every shape's edges are handed to emit(); returns the error flags. */
typedef void (*shim_edge_fn)(void *u, const int32_t *e, int n);            /* e: x0 y0 x1 y1 dir, n edges */
int shim_path(const uint32_t *path, uint32_t words, const uint32_t mtx[6], uint32_t scale, uint32_t bias, shim_edge_fn emit, void *u);
#ifdef __cplusplus
}
#endif
#ifdef __cplusplus
extern "C" {
#endif
/* Rasterise one edge list; pix() receives every covered pixel. */
typedef struct { int w, h, ns, aa, sink, even_odd, scissor_n; int32_t rect[32][4]; } shim_ras_t;   /* scissor_n < 0: off */
typedef void (*shim_pix_fn)(void *u, int x, int y, uint32_t m, uint32_t cov);
void shim_ramp_setup(const uint32_t (*stops)[5], int n, int pre, int spread);
void shim_ramp(int64_t g, int64_t rho, uint32_t o[4]);
void shim_grad_setup(const uint32_t k[10], int64_t o[10]);
void shim_grad(int radial, int x, int y, int64_t *g, int64_t *rho);
typedef struct { int64_t m[9]; uint32_t fill[4]; int levels; } shim_tex_t;
void shim_tex_setup(int u, const uint32_t *r, const uint8_t *base, shim_tex_t *o);
void shim_tex(int u, int x, int y, uint32_t o[4]);
int64_t shim_first_px(const int32_t e[4], int32_t sy, int32_t ox);
void shim_raster(const shim_ras_t *r, const int32_t *e, int n, shim_pix_fn pix, void *u, int *smp_n, int *smp_r);
#ifdef __cplusplus
}
#endif
