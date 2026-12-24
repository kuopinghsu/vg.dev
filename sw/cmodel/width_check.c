/*
 * width_check.c - measures the signal widths declared in vg_core.c.
 *
 * Link this with a vg_core.c compiled with -DVG_WIDTH_CHECK.  At exit it prints
 * every SIG() with its declared width, the width really needed, and OVERFLOW
 * where the declaration was exceeded, to the file named by VG_WIDTH_LOG or stderr.
 */
#include <stdio.h>
#include <stdlib.h>

#define MAX_LINE 4096
#define PER_LINE 4

typedef struct { const char *name; int bits, need; } site_t;
static site_t g_site[MAX_LINE][PER_LINE];

static void report(void)
{
    const char *path = getenv("VG_WIDTH_LOG");
    FILE *f = path ? fopen(path, "w") : stderr;
    if (!f) return;
    for (int l = 0; l < MAX_LINE; l++)
        for (int k = 0; k < PER_LINE && g_site[l][k].name; k++) {
            const site_t *s = &g_site[l][k];
            fprintf(f, "%d\t%d\t%d\t%s\t%s\n", l, s->bits, s->need, s->need > s->bits ? "OVERFLOW" : "ok", s->name);
        }
    if (path) fclose(f);
}

void vg_width_seen(const char *name, int line, int bits, __int128 v)
{
    static int started;
    if (!started) { started = 1; atexit(report); }
    site_t *s = g_site[line];
    int k = 0, n = 1;
    while (k < PER_LINE && s[k].name && s[k].name != name) k++;
    if (k == PER_LINE) return;
    if (v < 0) v = ~v;
    while (v) { v >>= 1; n++; }                 /* magnitude bits + sign */
    if (!s[k].name) { s[k].name = name; s[k].bits = bits; }
    if (n > s[k].need) s[k].need = n;
}
