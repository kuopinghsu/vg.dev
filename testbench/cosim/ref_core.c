/* The C core under other names, so that it can run next to the RTL. */
#define vgc_draw    ref_draw
#define vgc_resume  ref_resume
#define vgc_clear   ref_clear
#define vgc_resolve ref_resolve
unsigned long ref_pixels;                       /* pixels written since the program started */
#define VG_PIXEL_HOOK(c, x, y, m, cov) (ref_pixels++)
#include "vg_core.c"
