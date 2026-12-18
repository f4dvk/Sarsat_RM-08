/*
 * diagflash.c -- temporary flash-write diagnostic (build E).
 *
 * A region of this radio's application flash keeps its OLD content across
 * reflashes (the launcher at ~0x08041000 never updates while the About
 * screen does). This screen dumps the first word of a dozen probe pages so
 * the photographed values can be diffed against the flashed image, mapping
 * exactly which pages are frozen.
 */
#include <stdio.h>
#include <stdint.h>
#include "core/graphics.h"
#include "ui/ui_theme.h"

void diag_drawFlash(void)
{
    static const uint32_t probes[12] = {
        0x0802E3D0,   /* aprs_parse       : known to update (MIC-E works)  */
        0x08035894,   /* ui_updateFSM     : nav, suspected frozen          */
        0x08037000,
        0x08039000,
        0x0803B000,
        0x0803D000,
        0x0803F000,
        0x08040000,
        0x08041000,   /* launcher page    : frozen                          */
        0x08042000,
        0x08048000,
        0x08060000,
    };

    gfx_clearScreen();

    char l[28];
    point_t p = {4, 10};
    snprintf(l, sizeof(l), "DIAG E %s", __TIME__);
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, th_rgb(0, 255, 120), "%s", l);

    for(unsigned i = 0; i < 12; i++)
    {
        uint32_t v = *(const volatile uint32_t *) probes[i];
        p.y = (int16_t) (20 + (int16_t) i * 9);
        gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, th_text, "%05lX %08lX",
                  (unsigned long) (probes[i] & 0xFFFFFu), (unsigned long) v);
    }
}
