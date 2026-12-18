/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_font.h -- anti-aliased text of the HUD screens: 4-bit alpha glyphs
 * (tools/fonts.py -> ui_fonts_data.h) blended over the framebuffer, with an
 * optional pre-blurred glow drawn underneath (neon halo).
 */
#ifndef UI_FONT_H
#define UI_FONT_H

#include <stdint.h>
#include "core/graphics.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint16_t off;        /* first byte in the bitmap                      */
    uint8_t  w, h;       /* ink box                                       */
    int8_t   xo, yo;     /* ink box from the pen, y from the baseline     */
    uint8_t  adv;        /* pen advance, 0 = glyph missing                */
}
aaglyph_t;

typedef struct
{
    const uint8_t   *bits;
    const aaglyph_t *glyph;
    const uint8_t   *glowBits;     /* NULL: no glow set                  */
    const aaglyph_t *glowGlyph;
    uint8_t          first, last;
    uint8_t          ascent;       /* baseline from the top of the line  */
    uint8_t          height;
}
aafont_t;

typedef enum { AA_FREQ = 0, AA_FREQS, AA_VAL, AA_TXT, AA_TINY, AA_TITLE } aaFontId_t;

const aafont_t *aa_font(aaFontId_t id);

/* Width of a string in pixels (pen advances). */
uint16_t aa_width(aaFontId_t id, const char *s);

/* Draw at pen x, baseline y; returns the pen x after the string. `fixed`
 * > 0 places every character in a cell of that width (tuning digits do not
 * move). */
int16_t aa_text(aaFontId_t id, int16_t x, int16_t y, color_t c, const char *s);
int16_t aa_textFixed(aaFontId_t id, int16_t x, int16_t y, color_t c, const char *s,
                     uint8_t fixed);

/* Same with a halo in `glow` underneath (pre-blurred set when the font has
 * one, else a soft 1 px outline). */
int16_t aa_glow(aaFontId_t id, int16_t x, int16_t y, color_t c, color_t glow,
                const char *s, uint8_t fixed);

/* Right aligned / centred helpers, y = baseline. */
void aa_textR(aaFontId_t id, int16_t xr, int16_t y, color_t c, const char *s);
void aa_textC(aaFontId_t id, int16_t xc, int16_t y, color_t c, const char *s);

/* Tinted 4-bit alpha bitmap (icons), w x h, alpha scale k/255. */
void aa_bitmap(int16_t x, int16_t y, uint8_t w, uint8_t h, const uint8_t *bits,
               color_t c, uint8_t k);

/* Text drawn somewhere else than on the screen (the SSTV picture): coverage
 * 0..15 of one row of a string, row 0 = top of the line, pen at x. Only the
 * points of the string are written, alpha[] has w entries. */
void aa_rowAlpha(aaFontId_t id, const char *s, int16_t x, int16_t row,
                 uint8_t *alpha, uint16_t w);

#ifdef __cplusplus
}
#endif

#endif /* UI_FONT_H */
