/*
 * vg_image.h - driver-side colours, pixel formats, images and surfaces.
 *
 * This is software that runs on the host CPU: pixel transfers, masks, mip-maps
 * and the image filters.  It uses float freely and is not part of the RTL (see
 * vg_core.c for that).  Pixels are stored exactly as the core reads and writes
 * them, so drawing needs no conversion pass.
 */
#ifndef VG_IMAGE_H
#define VG_IMAGE_H

#include <VG/openvg.h>
#include <stdint.h>

/* Colour encoding flags; the same bits as VG_PIX_* >> 24 in vg_reg.h. */
enum { VGI_SRGB = 1, VGI_PRE = 2, VGI_LUM = 4 };

typedef struct { float r, g, b, a; unsigned f; } vgi_color_t;

typedef struct {
    int rb, gb, bb, ab, lb, rs, gs, bs, as;     /* channel bits and shifts */
    int bpp;
    unsigned f;                                 /* VGI_* */
    int format;                                 /* VGImageFormat, -1 for a surface */
} vgi_desc_t;

typedef struct { uint8_t *data; int refs; unsigned version; } vgi_store_t;

typedef struct vgi_image_s {
    int          refs;              /* handle, children, paints, glyphs */
    int          inuse;             /* paints and glyphs using it */
    struct vgi_image_s *parent;
    vgi_desc_t   d;
    int          w, h, stride, ox, oy;
    unsigned     quality;
    vgi_store_t *store;
    int          nmip;
    unsigned     mip_version;       /* store version the mip-maps were built from */
    struct vgi_image_s *mip[15];
} vgi_image_t;

/* A surface keeps `ns` samples per pixel side by side: sample s of pixel x is
 * at column x*ns+s.  Row 0 is OpenVG y = 0. */
typedef struct { vgi_image_t *img; int w, h, ns; } vgi_surface_t;

typedef struct { const VGint *r; int n; } vgi_scissor_t;    /* n < 0: disabled */

/* --- colours --- */
void     vgi_clamp(vgi_color_t *c);
void     vgi_convert(vgi_color_t *c, unsigned f);
void     vgi_premultiply(vgi_color_t *c);
void     vgi_unpremultiply(vgi_color_t *c);
void     vgi_unpack(vgi_color_t *c, uint32_t v, const vgi_desc_t *d);
uint32_t vgi_pack(const vgi_color_t *c, const vgi_desc_t *d);

/* --- formats --- */
int  vgi_format_ok(int f);
void vgi_format_desc(vgi_desc_t *d, int format);
void vgi_surface_desc(vgi_desc_t *d, int r, int g, int b, int a, int l, int bpp, unsigned f);
void vgi_desc_regs(const vgi_desc_t *d, uint32_t *bits, uint32_t *shift);

/* --- images --- */
vgi_image_t *vgi_image_new(const vgi_desc_t *d, int w, int h, unsigned quality);
vgi_image_t *vgi_image_child(vgi_image_t *p, int x, int y, int w, int h);
void vgi_image_wrap(vgi_image_t *im, vgi_store_t *st, const vgi_desc_t *d, int w, int h, int stride, void *data);
void vgi_image_unref(vgi_image_t *im);
int  vgi_image_overlaps(const vgi_image_t *a, const vgi_image_t *b);
int  vgi_image_mips(vgi_image_t *im);           /* 0 on allocation failure */
const uint8_t *vgi_image_row0(const vgi_image_t *im);
void vgi_image_read(const vgi_image_t *im, int x, int y, vgi_color_t *c);
void vgi_image_write(vgi_image_t *im, int x, int y, const vgi_color_t *c);
void vgi_image_clear(vgi_image_t *im, const float rgba[4], int x, int y, int w, int h);
void vgi_image_blit(vgi_image_t *dst, const vgi_image_t *src, int sx, int sy, int dx, int dy, int w, int h, int dither);

/* --- filters --- */
void vgi_color_matrix(vgi_image_t *d, const vgi_image_t *s, const float m[20], int lin, int pre, unsigned mask);
int  vgi_convolve(vgi_image_t *d, const vgi_image_t *s, int kw, int kh, int shx, int shy, const int16_t *k,
                  float scale, float bias, int tiling, const float edge[4], int lin, int pre, unsigned mask);
int  vgi_separable(vgi_image_t *d, const vgi_image_t *s, int kw, int kh, int shx, int shy, const int16_t *kx,
                   const int16_t *ky, float scale, float bias, int tiling, const float edge[4], int lin, int pre, unsigned mask);
int  vgi_gaussian(vgi_image_t *d, const vgi_image_t *s, float sx, float sy, int tiling, const float edge[4],
                  int lin, int pre, unsigned mask);
void vgi_lookup(vgi_image_t *d, const vgi_image_t *s, const uint8_t *const lut[4], int olin, int opre, int lin, int pre, unsigned mask);
void vgi_lookup_single(vgi_image_t *d, const vgi_image_t *s, const uint32_t *lut, int channel, int olin, int opre,
                       int lin, int pre, unsigned mask);

/* --- surfaces --- */
int  vgi_surface_init(vgi_surface_t *s, const vgi_desc_t *d, int w, int h, int ns);
void vgi_surface_free(vgi_surface_t *s);
void vgi_surface_clear(vgi_surface_t *s, const float rgba[4], int x, int y, int w, int h, vgi_scissor_t sc);
void vgi_surface_put(vgi_surface_t *s, const vgi_image_t *src, int sx, int sy, int dx, int dy, int w, int h, vgi_scissor_t sc);
void vgi_surface_get(vgi_image_t *dst, const vgi_surface_t *s, int sx, int sy, int dx, int dy, int w, int h);
int  vgi_surface_copy(vgi_surface_t *d, const vgi_surface_t *s, int sx, int sy, int dx, int dy, int w, int h, vgi_scissor_t sc);

/* --- masks: src is an image or a surface with the same sample count --- */
void vgi_mask(vgi_surface_t *m, const vgi_image_t *img, const vgi_surface_t *src, VGMaskOperation op, int x, int y, int w, int h);

#endif /* VG_IMAGE_H */
