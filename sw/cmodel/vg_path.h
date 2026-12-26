/*
 * vg_path.h - driver-side path objects.
 *
 * Path storage, editing and measuring, and the two lowering steps that prepare
 * work for the core: arcs become ARC_PARAM commands and strokes become small
 * polygons.  Host software (float); the core only sees the command stream.
 */
#ifndef VG_PATH_H
#define VG_PATH_H

#include <VG/openvg.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    int            refs;            /* handle and glyphs */
    VGPathDatatype type;
    float          scale, bias;
    VGbitfield     caps;
    uint8_t       *seg;  int nseg, seg_cap;
    uint8_t       *data; int ncoord, data_cap;      /* data_cap in coordinates */
} vgp_path_t;

typedef struct { uint32_t *w; size_t n, cap; int oom; } vgp_stream_t;   /* core command words */

typedef struct {
    float       width, miter, phase;
    int         phase_reset;
    VGCapStyle  cap;
    VGJoinStyle join;
    const float *dash; int ndash;
} vgp_stroke_t;

float       vgp_input(float f);                     /* NaN -> 0, +-inf -> +-max */
int         vgp_seg_coords(int seg);
int         vgp_type_size(VGPathDatatype t);
vgp_path_t *vgp_new(VGPathDatatype type, float scale, float bias, VGbitfield caps);
void        vgp_unref(vgp_path_t *p);
/* The functions below return 0 when memory runs out, unless noted. */
int32_t vgp_round(float f);
int  vgp_append_data(vgp_path_t *p, int n, const uint8_t *seg, const void *data);
int  vgp_append(vgp_path_t *dst, const vgp_path_t *src);
void vgp_modify(vgp_path_t *p, int start, int n, const void *data);
int  vgp_transform(vgp_path_t *dst, const vgp_path_t *src, const float m[9]);
int  vgp_interpolate(vgp_path_t *dst, const vgp_path_t *a, const vgp_path_t *b, float t);  /* -1: incompatible */
int  vgp_length(const vgp_path_t *p, int start, int n, float *len);
int  vgp_point(const vgp_path_t *p, int start, int n, float dist, float pt[2], float tan[2]);
int  vgp_bounds(const vgp_path_t *p, float min[2], float max[2]);
int  vgp_fill_stream(const vgp_path_t *p, vgp_stream_t *s, int *exp);   /* coordinates are scaled by 2^-exp */
/* Stroke outline in surface space (m: user to surface, column-major 3x3).
 * Every piece ends with FLUSH and is meant for the coverage buffer.  Curves get as many
 * pieces as their size and bend on the surface need, at most 256. */
int  vgp_stroke_stream(const vgp_path_t *p, const float m[9], const vgp_stroke_t *k, vgp_stream_t *s);

#endif /* VG_PATH_H */
