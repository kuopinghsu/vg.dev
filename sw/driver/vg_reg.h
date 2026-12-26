/*
 * OpenVG 1.1 Hardware Accelerator - Register Definitions
 *
 * This header defines the MMIO register map for the OpenVG hardware
 * accelerator. Both the driver and the C-model include this file.
 */
#ifndef VG_REG_H
#define VG_REG_H

#include <stdint.h>

/* =========================================================================
 * Base Address (to be overridden by platform HAL)
 * ========================================================================= */
#ifndef VG_BASE_ADDR
#define VG_BASE_ADDR    0x10000000UL
#endif

/* =========================================================================
 * Register Offsets
 * ========================================================================= */

/* --- Global Control & Status --- */
#define VG_REG_CTRL             0x000   /* Global Control Register           */
#define VG_REG_STATUS           0x004   /* Global Status Register            */
#define VG_REG_IRQ_STATUS       0x008   /* Interrupt Status (write-1-clear)  */
#define VG_REG_IRQ_ENABLE       0x00C   /* Interrupt Enable Mask             */
#define VG_REG_SOFT_RESET       0x010   /* Soft Reset (write 1 to reset)     */
#define VG_REG_VERSION          0x014   /* Hardware Version (read-only)      */

/* --- Surface Configuration --- */
#define VG_REG_SURF_ADDR        0x020   /* Frame Buffer Base Address         */
#define VG_REG_SURF_STRIDE      0x024   /* Frame Buffer Stride (bytes/row)   */
#define VG_REG_SURF_WIDTH       0x028   /* Surface Width  (pixels)           */
#define VG_REG_SURF_HEIGHT      0x02C   /* Surface Height (pixels)           */
#define VG_REG_SURF_FORMAT      0x030   /* Surface Pixel Format              */
#define VG_REG_SURF_LAYOUT      0x034   /* VG_LAYOUT_*: buffers stored in tiles */

/* --- Scissor / Viewport ---
 * Scissoring is the union of SCISSOR_COUNT rectangles held in on-chip RAM.
 * Enabled with a count of zero draws nothing.  SCISSOR_X..H alias rect 0. */
#define VG_REG_SCISSOR_X        0x040   /* Scissor rect 0 X origin           */
#define VG_REG_SCISSOR_Y        0x044   /* Scissor rect 0 Y origin           */
#define VG_REG_SCISSOR_W        0x048   /* Scissor rect 0 Width              */
#define VG_REG_SCISSOR_H        0x04C   /* Scissor rect 0 Height             */
#define VG_REG_SCISSOR_EN       0x050   /* Scissor Enable (bit 0)            */
#define VG_REG_SCISSOR_COUNT    0x054   /* Number of rects (reset value 1)   */
#define VG_MAX_SCISSOR          32
#define VG_REG_SCISSOR_RECT(n, k) (0x600 + (n) * 16 + (k) * 4) /* k: x,y,w,h */

/* --- Affine Transformation Matrix (User-to-Surface, 3x3 as 6 floats) ---
 *  [ sx  shx tx ]
 *  [ shy sy  ty ]
 *  [  0   0   1 ]
 */
#define VG_REG_MATRIX_SX        0x060   /* Scale X (IEEE 754 float)          */
#define VG_REG_MATRIX_SHX       0x064   /* Shear X                           */
#define VG_REG_MATRIX_TX        0x068   /* Translate X                       */
#define VG_REG_MATRIX_SHY       0x06C   /* Shear Y                           */
#define VG_REG_MATRIX_SY        0x070   /* Scale Y                           */
#define VG_REG_MATRIX_TY        0x074   /* Translate Y                       */

/* --- Fill Rule & Paint Mode --- */
#define VG_REG_FILL_RULE        0x080   /* 0=NON_ZERO, 1=EVEN_ODD            */
#define VG_REG_PAINT_MODE       0x084   /* Bit 0=Fill, Bit 1=Stroke          */
#define VG_REG_BLEND_MODE       0x088   /* VGBlendMode enum value            */
#define VG_REG_IMAGE_MODE       0x08C   /* VGImageMode enum value            */
#define VG_REG_RENDERING_QUAL   0x090   /* VGRenderingQuality enum value     */

/* --- Flat Color Paint --- */
#define VG_REG_FILL_COLOR       0x0A0   /* RGBA8888 fill colour              */
#define VG_REG_STROKE_COLOR     0x0A4   /* RGBA8888 stroke colour            */

/* --- Stroke Parameters ---
 * Reserved: the core has no stroker, the driver turns strokes into polygons. */
#define VG_REG_STROKE_WIDTH     0x0B0   /* Stroke line width (float)         */
#define VG_REG_STROKE_MITER     0x0B4   /* Miter limit (float)               */
#define VG_REG_STROKE_CAP       0x0B8   /* VGCapStyle  (0=Butt,1=Round,2=Sq) */
#define VG_REG_STROKE_JOIN      0x0BC   /* VGJoinStyle (0=Miter,1=Round,2=B) */
#define VG_REG_DASH_PHASE       0x0C0   /* Dash phase (float)                */
#define VG_REG_DASH_COUNT       0x0C4   /* Number of dash pattern entries    */
/* Dash pattern: 16 entries x 4 bytes each */
#define VG_REG_DASH_PATTERN(n)  (0x0D0 + ((n) & 0xF) * 4)  /* n: 0..15     */

/* --- Path DMA Descriptor --- */
#define VG_REG_PATH_ADDR        0x100   /* Path command buffer (bus addr)    */
#define VG_REG_PATH_SIZE        0x104   /* Path command buffer size (bytes)  */
#define VG_REG_PATH_SCALE       0x108   /* Path scale factor (float)         */
#define VG_REG_PATH_BIAS        0x10C   /* Path bias (float)                 */
#define VG_REG_PATH_KICK        0x110   /* Write any value to start FE       */

/* --- Gradient Paint ---
 * The core evaluates a gradient from coefficients that are constant over a
 * draw.  The driver derives them once per draw (vg_setup.h):
 *   linear : g = GX*x + GY*y + G0, filter width RHO
 *   radial : (px,py) = position relative to the centre, in units of the radius
 *            px = GX*x + GY*y + G0,  py = GHX*x + GHY*y + GH0
 *            (FX,FY) = focal point in the same units, D = 1/(1-FX^2-FY^2)
 */
#define VG_REG_GRAD_TYPE        0x120   /* 0=None 1=Linear 2=Radial 3=Pattern */
#define VG_REG_GRAD_GX          0x124   /* float                             */
#define VG_REG_GRAD_GY          0x128
#define VG_REG_GRAD_G0          0x12C
#define VG_REG_GRAD_RHO         0x130   /* linear only                       */
#define VG_REG_GRAD_D           0x134   /* radial only                       */
#define VG_REG_GRAD_SPREAD      0x138   /* VGColorRampSpreadMode             */
#define VG_REG_GRAD_GHX         0x13C   /* radial only                       */
/* Color ramp, first 16 stops with packed colours: offset(float)+RGBA8888.
 * The full table (VG_MAX_RAMP_STOPS) is at VG_REG_RAMP_STOP. */
#define VG_REG_CRAMP_OFFSET(n)  (0x140 + ((n) & 0xF) * 8)
#define VG_REG_CRAMP_COLOR(n)   (0x144 + ((n) & 0xF) * 8)
#define VG_REG_CRAMP_COUNT      0x1C0   /* Actual number of colour stops     */
#define VG_REG_GRAD_GHY         0x1C4   /* radial only                       */
#define VG_REG_GRAD_GH0         0x1C8
#define VG_REG_GRAD_FX          0x1CC
#define VG_REG_GRAD_FY          0x1D0
#define VG_MAX_RAMP_STOPS       258     /* 256 application stops + 2 implied */
#define VG_REG_RAMP_STOP(n, k)  (0x2000 + (n) * 32 + (k) * 4) /* float offset,r,g,b,a */

/* --- Pixel format descriptor (surface and textures) ---
 * BITS : [3:0] R bits [7:4] G [11:8] B [15:12] A [19:16] L
 *        [22:20] log2(bits per pixel)  [24] sRGB-encoded [25] premultiplied
 *        [26] luminance
 * SHIFT: [4:0] R shift [12:8] G [20:16] B [28:24] A                        */
#define VG_PIX_SRGB             (1u << 24)
#define VG_PIX_PRE              (1u << 25)
#define VG_PIX_LUM              (1u << 26)
#define VG_PIXBITS(r, g, b, a, l, log2bpp, flags) \
    ((uint32_t)(r) | (uint32_t)(g) << 4 | (uint32_t)(b) << 8 | (uint32_t)(a) << 12 | \
     (uint32_t)(l) << 16 | (uint32_t)(log2bpp) << 20 | (flags))
#define VG_PIXSHIFT(r, g, b, a) \
    ((uint32_t)(r) | (uint32_t)(g) << 8 | (uint32_t)(b) << 16 | (uint32_t)(a) << 24)

/* --- Tiled memory layout ---
 * By default a picture lies in memory row after row.  With its layout bit set it consists
 * of tiles of 256 bytes x 8 rows, whatever the pixel format: 64x8 pixels of 32 bits.  A tile
 * takes 2 KB without a gap, row after row, and the tiles follow each other in reading order.
 * Pixels that are close to each other are then in the same DRAM page.
 * The base address must be a multiple of 2048 and the stride a positive multiple of 256;
 * a picture takes stride * (height rounded up to 8) bytes.  Rows of the coverage buffer are
 * always as short as possible: 4 * width, or VG_TILED_STRIDE(4 * width) with tiles. */
#define VG_TILED_ALIGN          2048
#define VG_TILED_STRIDE(bytes)  (((uint32_t)(bytes) + 255) & ~255u)
#define VG_TILED_SIZE(stride, h) ((size_t)(stride) * (((size_t)(h) + 7) & ~(size_t)7))
/* byte xb of row y, from the base address */
#define VG_TILED_OFFSET(stride, xb, y) \
    (((int64_t)(y) >> 3) * 8 * (stride) + ((int64_t)(xb) >> 8) * 2048 + ((y) & 7) * 256 + ((xb) & 255))
/* VG_REG_SURF_LAYOUT */
#define VG_LAYOUT_SURF          (1u << 0)   /* the surface                    */
#define VG_LAYOUT_COV           (1u << 1)   /* the coverage buffer            */
#define VG_LAYOUT_MASK          (1u << 2)   /* the mask layer                 */

/* --- Texture units: 0 = drawn image, 1 = pattern paint --- */
#define VG_TEX_IMAGE            0
#define VG_TEX_PATTERN          1
#define VG_MAX_MIP              15
#define VG_REG_TEX(u, o)        (0x1000 + (u) * 0x400 + (o))
#define VG_TEX_PIXBITS          0x000
#define VG_TEX_PIXSHIFT         0x004
#define VG_TEX_ORG_X            0x008   /* pixel offset of the image inside its storage */
#define VG_TEX_ORG_Y            0x00C   /* row of the image inside its storage, 0 to 7 */
#define VG_TEX_TILING           0x010   /* 0=fill 1=pad 2=repeat 3=reflect   */
#define VG_TEX_QUALITY          0x014   /* 0=point 1=bilinear 2=EWA on mip-maps */
#define VG_TEX_LEVELS           0x018   /* number of valid levels (>= 1)     */
#define VG_TEX_LAYOUT           0x01C   /* bit 0: all levels are stored in tiles */
#define VG_TEX_MATRIX(i)        (0x020 + (i) * 4)  /* surface->texel, row-major 3x3 float */
#define VG_TEX_PROJ             0x044   /* 1 when row 2 of the matrix is not (0,0,1) */
#define VG_TEX_FILL(i)          (0x048 + (i) * 4)  /* tile fill colour, float sRGBA */
#define VG_TEX_LV(l, k)         (0x100 + (l) * 16 + (k) * 4) /* addr,stride,w,h */

/* --- Image drawing --- */
#define VG_REG_IMAGE_EN         0x1E8   /* 1: texture unit 0 is combined with paint */

/* --- Mask Layer --- */
#define VG_REG_MASK_ADDR        0x1F0   /* Mask layer base address           */
#define VG_REG_MASK_STRIDE      0x1F4   /* Mask stride (bytes/row)           */
#define VG_REG_MASK_EN          0x1F8   /* Mask enable (bit 0)               */
#define VG_REG_MASK_BITS        0x1FC   /* Bits per mask sample: 1, 4 or 8 (reset 8) */

/* --- Tile Engine --- (the tile size is a synthesis parameter: 64x8 pixels) */
#define VG_REG_TILE_LIST_ADDR   0x204   /* Global edge buffer base address   */
#define VG_REG_TILE_LIST_SIZE   0x208   /* Global edge buffer size (bytes)   */

/* --- Anti-Aliasing --- */
#define VG_REG_AA_SAMPLES       0x210   /* 0=1x1, 1=4x4, 2=8x8              */

/* --- High-precision solid paint (float RGBA) --- */
/* Same colour register as FILL_COLOR at full precision; the last write wins.
 * Colours are non-premultiplied sRGBA, like VG_PAINT_COLOR. */
#define VG_REG_FILL_COLOR_R_F   0x214   /* Fill color R (float)             */
#define VG_REG_FILL_COLOR_G_F   0x218   /* Fill color G (float)             */
#define VG_REG_FILL_COLOR_B_F   0x21C   /* Fill color B (float)             */
#define VG_REG_FILL_COLOR_A_F   0x220   /* Fill color A (float)             */

/* --- Surface pixel format, samples and coverage buffer --- */
#define VG_REG_SURF_PIXBITS     0x224   /* see "Pixel format descriptor"     */
#define VG_REG_SURF_PIXSHIFT    0x228
#define VG_REG_SURF_SAMPLES     0x22C   /* colour samples per pixel: 1, 4, 32 */
#define VG_REG_COV_ADDR         0x270   /* Coverage buffer, one 32-bit sample mask per pixel */
#define VG_REG_RASTER_SINK      0x274   /* 0=pixel pipe, 1=OR sample masks into coverage buffer */
#define VG_REG_COV_RESOLVE      0x278   /* write: paint and clear the coverage buffer */
#define VG_REG_COLOR_XFORM_EN   0x230   /* Apply post-sample color xform    */
#define VG_REG_COLOR_XFORM_0    0x234   /* scale R                          */
#define VG_REG_COLOR_XFORM_1    0x238   /* scale G                          */
#define VG_REG_COLOR_XFORM_2    0x23C   /* scale B                          */
#define VG_REG_COLOR_XFORM_3    0x240   /* scale A                          */
#define VG_REG_COLOR_XFORM_4    0x244   /* bias R                           */
#define VG_REG_COLOR_XFORM_5    0x248   /* bias G                           */
#define VG_REG_COLOR_XFORM_6    0x24C   /* bias B                           */
#define VG_REG_COLOR_XFORM_7    0x250   /* bias A                           */
#define VG_REG_RAMP_PREMULT     0x254   /* 1 when ramp is interpolated premultiplied */

/* --- Command List ---
 * Register writes that the core reads from memory by itself: LIST_SIZE entries of
 * two 32-bit words, register offset and value, at LIST_ADDR (a multiple of 64).
 * They take effect in order, like writes by software.  Operations are started by
 * writing CTRL, PATH_KICK or COV_RESOLVE as usual; the next entries wait until the
 * registers are free.  VG_IRQ_LIST_DONE comes when the last operation is complete.
 * A list must not write LIST_KICK. */
#define VG_REG_LIST_ADDR        0x280   /* First entry (bus addr)            */
#define VG_REG_LIST_SIZE        0x284   /* Number of entries                 */
#define VG_REG_LIST_KICK        0x288   /* Write any value to start          */
#define VG_REG_LIST_POS         0x28C   /* Entries taken so far (read-only)  */

/* --- Performance Counters (read-only) --- */
#define VG_REG_PERF_CYCLES      0x300   /* Total clock cycles                */
#define VG_REG_PERF_EDGES       0x304   /* Edges processed                   */
#define VG_REG_PERF_CACHE_HIT   0x308   /* Texture cache hit count           */
#define VG_REG_PERF_CACHE_MISS  0x30C   /* Texture cache miss count          */

/* =========================================================================
 * Register Field Definitions
 * ========================================================================= */

/* VG_REG_CTRL */
#define VG_CTRL_START           (1u << 0)   /* Start rendering                */
#define VG_CTRL_FLUSH           (1u << 1)   /* Flush pipeline                 */
#define VG_CTRL_ABORT           (1u << 2)   /* Abort current operation        */
#define VG_CTRL_CLEAR           (1u << 3)   /* Fill the scissor area, no path */
#define VG_CTRL_FE_EN           (1u << 4)   /* Front-End enable               */
#define VG_CTRL_BE_EN           (1u << 5)   /* Back-End enable                */
#define VG_CTRL_TEX_EN          (1u << 6)   /* Texture cache enable           */
#define VG_CTRL_MASK_EN         (1u << 7)   /* Mask engine enable             */

/* VG_REG_STATUS */
#define VG_STATUS_IDLE          (1u << 0)   /* 1 = accelerator is idle        */
#define VG_STATUS_FE_BUSY       (1u << 1)   /* Front-End busy                 */
#define VG_STATUS_BE_BUSY       (1u << 2)   /* Back-End busy                  */
#define VG_STATUS_REGS_BUSY     (1u << 3)   /* A write to an operation's registers would wait */
#define VG_STATUS_LIST_BUSY     (1u << 4)   /* A command list is in work      */
#define VG_STATUS_BUS_ERROR     (1u << 30)  /* .. caused by an AXI error response */
#define VG_STATUS_ERROR         (1u << 31)  /* An operation since the last idle state failed; 0 while busy */

/* VG_REG_IRQ_STATUS / VG_REG_IRQ_ENABLE */
#define VG_IRQ_DONE             (1u << 0)   /* Frame/path render complete     */
#define VG_IRQ_FE_DONE          (1u << 1)   /* Registers are free for the next operation */
#define VG_IRQ_BE_DONE          (1u << 2)   /* Back-End done                  */
#define VG_IRQ_LIST_DONE        (1u << 3)   /* Command list and all its operations done */
#define VG_IRQ_BUS_ERROR        (1u << 30)  /* Error caused by an AXI response, with VG_IRQ_ERROR */
#define VG_IRQ_ERROR            (1u << 31)  /* Error                          */

/* Pixel format names (VGImageFormat subset); vg_setup_format() in vg_setup.h
 * turns them into a pixel format descriptor. */
#define VG_FMT_RGBA8888         0x00
#define VG_FMT_RGBX8888         0x01
#define VG_FMT_BGRA8888         0x02
#define VG_FMT_RGB565           0x0E
#define VG_FMT_RGBA4444         0x10
#define VG_FMT_A8               0x14

/* VG_REG_FILL_RULE */
#define VG_REG_FILL_NON_ZERO    0
#define VG_REG_FILL_EVEN_ODD    1

/* VG_REG_BLEND_MODE */
#define VG_REG_BLEND_SRC        0
#define VG_REG_BLEND_SRC_OVER   1
#define VG_REG_BLEND_DST_OVER   2
#define VG_REG_BLEND_SRC_IN     3
#define VG_REG_BLEND_DST_IN     4
#define VG_REG_BLEND_MULTIPLY   5
#define VG_REG_BLEND_SCREEN     6
#define VG_REG_BLEND_DARKEN     7
#define VG_REG_BLEND_LIGHTEN    8
#define VG_REG_BLEND_ADDITIVE   9

/* VG_REG_STROKE_CAP */
#define VG_REG_CAP_BUTT         0
#define VG_REG_CAP_ROUND        1
#define VG_REG_CAP_SQUARE       2

/* VG_REG_STROKE_JOIN */
#define VG_REG_JOIN_MITER       0
#define VG_REG_JOIN_ROUND       1
#define VG_REG_JOIN_BEVEL       2

/* VG_REG_GRAD_TYPE */
#define VG_GRAD_NONE            0
#define VG_GRAD_LINEAR          1
#define VG_GRAD_RADIAL          2
#define VG_GRAD_PATTERN         3   /* Texture unit 1 is the paint    */

/* VG_REG_AA_SAMPLES */
#define VG_AA_NONE              0   /* 1x1  */
#define VG_AA_4X                1   /* 4x4  */
#define VG_AA_8X                2   /* 8x8  */

/* =========================================================================
 * Path Command Buffer Layout
 * =========================================================================
 * The path command buffer is a packed array written to system memory and
 * pointed to by VG_REG_PATH_ADDR.
 *
 * Each path command entry starts with a 32-bit header word:
 *   [31:8]  reserved
 *   [7:0]   VGPathSegment command code (from openvg.h / spec Table 6)
 *
 * Followed by coordinate data (float32) per segment type:
 *   MOVE_TO_ABS/REL   : x, y          (2 floats)
 *   LINE_TO_ABS/REL   : x, y
 *   HLINE_TO_ABS/REL  : x             (1 float)
 *   VLINE_TO_ABS/REL  : y
 *   QUAD_TO_ABS/REL   : x0,y0, x1,y1 (4 floats)
 *   CUBIC_TO_ABS/REL  : x0,y0, x1,y1, x2,y2 (6 floats)
 *   SCUBIC_TO_ABS/REL : x0,y0, x1,y1 (4 floats)
 *   SCCWARC/SCWARC/LCCWARC/LCWARC : rh,rv,rot,x,y (5 floats)
 *   CLOSE_PATH        : (no coords)
 *   ARC_PARAM         : see below (10 words)
 *   FLUSH             : (no coords)
 */

/* Path Segment Codes (matches VGPathSegment) */
#define VG_PATH_CMD_CLOSE_PATH  0x00
#define VG_PATH_CMD_MOVE_TO     0x02
#define VG_PATH_CMD_LINE_TO     0x04
#define VG_PATH_CMD_HLINE_TO    0x06
#define VG_PATH_CMD_VLINE_TO    0x08
#define VG_PATH_CMD_QUAD_TO     0x0A
#define VG_PATH_CMD_CUBIC_TO    0x0C
#define VG_PATH_CMD_SQUAD_TO    0x0E  /* Smooth quadratic (C0 smooth) - VG_SQUAD_TO */
#define VG_PATH_CMD_SCUBIC_TO   0x10  /* Smooth cubic (C1) - VG_SCUBIC_TO */
#define VG_PATH_CMD_SCCWARC_TO  0x12  /* Small counter-clockwise arc */
#define VG_PATH_CMD_SCWARC_TO   0x14  /* Small clockwise arc */
#define VG_PATH_CMD_LCCWARC_TO  0x16  /* Large counter-clockwise arc */
#define VG_PATH_CMD_LCWARC_TO   0x18  /* Large clockwise arc */
/* The core does not solve the arc end-point equations: the driver lowers the
 * four arc segments above to ARC_PARAM (vg_setup_arc() in vg_setup.h).  The arc is
 *   p(t) = current + C + U*cos(a0 + t*da) + V*sin(a0 + t*da),  t = 0..1
 * payload: Cx,Cy,Ux,Uy,Vx,Vy (float), a0, da (S1.30 turns), endx, endy (float,
 * absolute).
 * FLUSH rasterises the edges collected so far as an independent shape; stroke
 * pieces are accumulated in the coverage buffer this way. */
#define VG_PATH_CMD_ARC_PARAM   0x1A
#define VG_PATH_CMD_FLUSH       0x1C
/* OR with 1 for REL variant */
#define VG_PATH_REL             0x01

#endif /* VG_REG_H */
