/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_theme.h -- "HUD" look shared by every screen of the DM-1701 firmware:
 * black background, dark navy panels with thin cyan edges and cut corners,
 * neon cyan accent, amber for values being edited, segmented gradient bars.
 */
#ifndef UI_THEME_H
#define UI_THEME_H

#include <stdint.h>
#include <stdbool.h>
#include "core/graphics.h"

#ifdef __cplusplus
extern "C" {
#endif

extern const color_t th_bg;        /* screen background            */
extern const color_t th_panel;     /* panel fill                   */
extern const color_t th_panel2;    /* selected row / raised panel  */
extern const color_t th_edge;      /* thin panel edges, separators */
extern const color_t th_accent;    /* neon cyan                    */
extern const color_t th_accentDim; /* cyan, inactive               */
extern const color_t th_amber;     /* edit / highlight             */
extern const color_t th_text;      /* main text                    */
extern const color_t th_dim;       /* secondary text               */
extern const color_t th_ok;        /* green                        */
extern const color_t th_warn;      /* yellow                       */
extern const color_t th_alert;     /* red                          */
extern const color_t th_tx;        /* magenta, transmission        */
extern const color_t th_none;      /* alpha 0: "no colour"         */

#define TH_STATUS_H   14          /* status bar height             */

/* Filled panel, optional 1 px edge (alpha 0 = none), optional cut corners. */
void th_panel_(int16_t x, int16_t y, uint16_t w, uint16_t h, color_t fill,
               color_t edge, bool chamfer);

/* Filled chip with centred text, returns the x after it. */
int16_t th_chip(int16_t x, int16_t y, uint16_t h, fontSize_t font, color_t bg,
                color_t fg, const char *text);

/* Outlined tag with text, returns the x after it. */
int16_t th_tag(int16_t x, int16_t y, uint16_t h, fontSize_t font, color_t edge,
               color_t fg, const char *text);

/* Text helpers, y = baseline. Right: x is the right edge. */
void th_textL(int16_t x, int16_t y, fontSize_t font, color_t c, const char *text);
void th_textR(int16_t xr, int16_t y, fontSize_t font, color_t c, const char *text);
void th_textC(int16_t xc, int16_t y, fontSize_t font, color_t c, const char *text);

/* Text with a neon halo (halo drawn at +-1 px, then the text). */
void th_glow(int16_t x, int16_t y, fontSize_t font, color_t halo, color_t c,
             const char *text);

/*
 * Screen colour: menu category or mode colour, used by the status bar chip
 * and band, the selected cell / tile, icons, page dots, scroll bar and hint
 * line. Reset to th_accent before each screen is drawn.
 */
void    th_setColor(color_t c);
void    th_resetColor(void);
void th_brackets(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t arm,
                 color_t c);
void th_compass(int16_t cx, int16_t cy, uint8_t r, uint16_t brg,
                uint32_t dist_m, color_t accent);
color_t th_color(void);

/* Colours of the six menu categories and of the six modes */
color_t th_catColor(uint8_t cat);
color_t th_modeColor(uint8_t kind);

/* Heat scale, k = 0..255: blue, cyan, green, yellow, orange, red. */
color_t th_heat(uint8_t k);

/* Icon cell in its own colour (category grid, mode launcher). */
void th_iconCellC(uint8_t index, bool sel, const uint32_t *a, const uint32_t *b,
                  const char *label, color_t c);

/* Meter gradient: cyan -> green -> yellow -> red over n segments. */
color_t th_meterColor(uint8_t i, uint8_t n);

/* Segmented bar of n segments, `lit` lit. gradient = meter colours, else c. */
void th_segBar(int16_t x, int16_t y, uint16_t w, uint16_t h, uint8_t n,
               uint8_t lit, bool gradient, color_t c);

/* Status bar: title chip (may be NULL), keypad lock, clock, battery. */
void th_statusBar(const char *title, bool locked);

/* Same, main screens: indigo -> teal gradient band, title chip in `chip`. */
void th_statusBarC(const char *title, color_t chip, bool locked);

/* Colour helpers */
color_t th_rgb(uint8_t r, uint8_t g, uint8_t b);
color_t th_mix(color_t a, color_t b, uint8_t k);    /* k/255 of b over a  */
color_t th_scale(color_t c, uint8_t k);             /* brightness k/255   */
color_t th_hue(uint16_t h);                         /* 0..359, saturated  */

/* Horizontal gradient rectangle, a at the left, b at the right. */
void th_hgrad(int16_t x, int16_t y, uint16_t w, uint16_t h, color_t a, color_t b);

/* Chip with a left-to-right gradient fill, returns the x after it. */
int16_t th_gchip(int16_t x, int16_t y, uint16_t h, fontSize_t font, color_t a,
                 color_t b, color_t fg, const char *text);

/* Bottom hint line. */
void th_hint(const char *left, const char *right);

/* Two-layer 24x24 icon (see ui_icons_data.h): layer a in ca, layer b in cb. */
void th_icon(int16_t x, int16_t y, const uint32_t *a, const uint32_t *b,
             color_t ca, color_t cb);

/* One cell of a 3 x 2 icon grid (index 0..5), selected or not. */
void th_iconCell(uint8_t index, bool sel, const uint32_t *a, const uint32_t *b,
                 const char *label);

/* Settings tile of the same grid: icon, label, value (amber when edited). */
void th_tile(uint8_t index, bool sel, bool edit, const uint32_t *a, const uint32_t *b,
             const char *label, const char *value);

/* Page dots of a paged grid, centred on the hint line. */
void th_pageDots(uint8_t page, uint8_t pages);

/* Vertical scroll indicator. */
void th_scrollbar(int16_t x, int16_t y, uint16_t h, uint8_t first,
                  uint8_t visible, uint8_t total);

#ifdef __cplusplus
}
#endif

#endif /* UI_THEME_H */
