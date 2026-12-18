/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_font.c -- see ui_font.h.
 */
#include <stdbool.h>
#include <string.h>
#include "hwconfig.h"
#include "ui/ui_font.h"
#include "ui/ui_fonts_data.h"

/* RD-55 Pro: the drawing code is the bulk of a frame on this MCU, built for
 * speed while the rest of the firmware stays optimised for size */
#if defined(PLATFORM_RD55)
#pragma GCC optimize("O2")
#endif

static const aafont_t *const fontTable[] = { &AAF_FREQ, &AAF_FREQS, &AAF_VAL, &AAF_TXT, &AAF_TINY,
                                             &AAF_TITLE };

const aafont_t *aa_font(aaFontId_t id)
{
    return fontTable[(id <= AA_TITLE) ? id : AA_TXT];
}

static const aaglyph_t *glyphOf(const aafont_t *f, const aaglyph_t *set, char ch)
{
    uint8_t c = (uint8_t) ch;
    if((c < f->first) || (c > f->last)) return NULL;
    return &set[c - f->first];
}

static void blit(const uint8_t *bits, const aaglyph_t *g, int16_t x, int16_t y,
                 color_t c, uint8_t k)
{
    const uint8_t *p = bits + g->off;
    int16_t x0 = (int16_t) (x + g->xo), y0 = (int16_t) (y + g->yo);
    uint16_t i = 0;
    for(uint8_t r = 0; r < g->h; r++)
    {
        int16_t py = (int16_t) (y0 + r);
        for(uint8_t q = 0; q < g->w; q++, i++)
        {
            uint8_t v = (i & 1) ? (p[i >> 1] & 0x0F) : (p[i >> 1] >> 4);
            if(v == 0) continue;
            int16_t px = (int16_t) (x0 + q);
            if((px < 0) || (py < 0) || (px >= SCREEN_W) || (py >= SCREEN_H))
                continue;
            color_t cc = c;
            cc.alpha = (uint8_t) (((uint16_t) v * 17u * k) / 255u);
            point_t pt = {px, py};
            gfx_setPixel(pt, cc);
        }
    }
}

uint16_t aa_width(aaFontId_t id, const char *s)
{
    const aafont_t *f = aa_font(id);
    uint16_t w = 0;
    for(; *s; s++)
    {
        const aaglyph_t *g = glyphOf(f, f->glyph, *s);
        if(g != NULL) w += g->adv;
    }
    return w;
}

static int16_t draw(aaFontId_t id, int16_t x, int16_t y, color_t c, const char *s,
                    uint8_t fixed, bool glowSet, uint8_t k)
{
    const aafont_t *f = aa_font(id);
    const uint8_t   *bits = glowSet ? f->glowBits  : f->bits;
    const aaglyph_t *set  = glowSet ? f->glowGlyph : f->glyph;
    for(; *s; s++)
    {
        const aaglyph_t *g  = glyphOf(f, f->glyph, *s);
        const aaglyph_t *gd = glyphOf(f, set, *s);
        if((g == NULL) || (g->adv == 0)) continue;
        /* fixed pitch: centre the glyph in the cell, the point keeps its own width */
        int16_t cell = (fixed && (*s != '.')) ? fixed : g->adv;
        int16_t dx = (int16_t) ((cell - g->adv) / 2);
        if(gd->w != 0) blit(bits, gd, (int16_t) (x + dx), y, c, k);
        x = (int16_t) (x + cell);
    }
    return x;
}

int16_t aa_text(aaFontId_t id, int16_t x, int16_t y, color_t c, const char *s)
{
    return draw(id, x, y, c, s, 0, false, 255);
}

int16_t aa_textFixed(aaFontId_t id, int16_t x, int16_t y, color_t c, const char *s,
                     uint8_t fixed)
{
    return draw(id, x, y, c, s, fixed, false, 255);
}

int16_t aa_glow(aaFontId_t id, int16_t x, int16_t y, color_t c, color_t glow,
                const char *s, uint8_t fixed)
{
    const aafont_t *f = aa_font(id);
#ifdef CONFIG_FB_RGB332
    /* One byte per pixel: the soft halo cannot fade, it shows as a coloured
     * fringe around the glyphs (green around the frequency of the RD-55).
     * Plain glyphs. */
    (void) glow;
    return draw(id, x, y, c, s, fixed, false, 255);
#endif
    if(f->glowBits != NULL)
        draw(id, x, y, glow, s, fixed, true, 255);
    else
    {
        /* soft outline: the glyphs at +-1 px in the glow colour */
        static const int8_t off[8][2] = {{-1,0},{1,0},{0,-1},{0,1},{-1,-1},{1,-1},{-1,1},{1,1}};
        for(int i = 0; i < 8; i++)
            draw(id, (int16_t) (x + off[i][0]), (int16_t) (y + off[i][1]), glow, s, fixed,
                 false, (i < 4) ? 150 : 80);
    }
    return draw(id, x, y, c, s, fixed, false, 255);
}

void aa_textR(aaFontId_t id, int16_t xr, int16_t y, color_t c, const char *s)
{
    aa_text(id, (int16_t) (xr - aa_width(id, s)), y, c, s);
}

void aa_textC(aaFontId_t id, int16_t xc, int16_t y, color_t c, const char *s)
{
    aa_text(id, (int16_t) (xc - aa_width(id, s) / 2), y, c, s);
}

void aa_bitmap(int16_t x, int16_t y, uint8_t w, uint8_t h, const uint8_t *bits,
               color_t c, uint8_t k)
{
    aaglyph_t g = {0, w, h, 0, 0, w};
    blit(bits, &g, x, y, c, k);
}

void aa_rowAlpha(aaFontId_t id, const char *s, int16_t x, int16_t row,
                 uint8_t *alpha, uint16_t w)
{
    const aafont_t *f = aa_font(id);
    for(; *s; s++)
    {
        const aaglyph_t *g = glyphOf(f, f->glyph, *s);
        if((g == NULL) || (g->adv == 0)) continue;
        int16_t r = (int16_t) (row - (f->ascent + g->yo));
        if((r >= 0) && (r < g->h))
        {
            const uint8_t *p = f->bits + g->off;
            uint16_t i = (uint16_t) (r * g->w);
            for(uint8_t q = 0; q < g->w; q++, i++)
            {
                uint8_t v  = (i & 1) ? (p[i >> 1] & 0x0F) : (p[i >> 1] >> 4);
                int16_t px = (int16_t) (x + g->xo + q);
                if((v != 0) && (px >= 0) && (px < (int16_t) w) && (v > alpha[px]))
                    alpha[px] = v;
            }
        }
        x = (int16_t) (x + g->adv);
    }
}
