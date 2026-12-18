/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_theme.c -- see ui_theme.h.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "ui/ui_theme.h"
#include "ui/ui_default.h"
#include "core/utils.h"
#include "core/state.h"
#include "hwconfig.h"

const color_t th_bg        = {  0,   0,   0, 255};
const color_t th_panel     = { 12,  24,  44, 255};
const color_t th_panel2    = { 26,  56,  96, 255};
const color_t th_edge      = {  0, 128, 170, 255};
const color_t th_accent    = {  0, 224, 255, 255};
const color_t th_accentDim = {  0, 160, 195, 255};
const color_t th_amber     = {255, 176,   0, 255};
const color_t th_text      = {240, 248, 255, 255};
const color_t th_dim       = {170, 196, 216, 255};
const color_t th_ok        = { 40, 240, 120, 255};
const color_t th_warn      = {255, 220,   0, 255};
const color_t th_alert     = {255,  56,  80, 255};
const color_t th_tx        = {255,  64, 200, 255};
const color_t th_none      = {  0,   0,   0,   0};

static color_t cur = {  0, 224, 255, 255};     /* screen colour */

void th_setColor(color_t c)  { cur = c; }
void th_resetColor(void)     { cur = th_accent; }
color_t th_color(void)       { return cur; }

color_t th_catColor(uint8_t cat)
{
    static const color_t cats[6] =
    {
        {  0, 224, 255, 255},   /* Channels: cyan     */
        { 40, 255, 120, 255},   /* Radio: green       */
        {255, 176,   0, 255},   /* Audio: amber       */
        {176, 128, 255, 255},   /* Display: violet    */
        {255,  64, 200, 255},   /* Modes: magenta     */
        {255, 110,  60, 255},   /* Service: orange    */
    };
    return cats[cat % 6];
}

color_t th_modeColor(uint8_t kind)
{
    static const color_t modes[8] =
    {
        {255,  90,  40, 255},   /* SARSAT: red orange */
        {255,  64, 200, 255},   /* APRS: magenta      */
        {255, 190,   0, 255},   /* POCSAG: amber      */
        { 40, 255, 140, 255},   /* Sonde: green       */
        {176, 128, 255, 255},   /* SSTV: violet       */
        {  0, 220, 255, 255},   /* ISM: cyan          */
        { 70, 140, 255, 255},   /* Marine: blue       */
        {255, 230,  60, 255},   /* ACARS: yellow      */
    };
    return modes[kind % 8];
}

color_t th_heat(uint8_t k)
{
    static const color_t st[6] =
    {
        { 40,  80, 255, 255}, {  0, 220, 255, 255}, { 40, 255, 110, 255},
        {255, 230,   0, 255}, {255, 130,   0, 255}, {255,  40,  70, 255},
    };
    uint16_t pos = (uint16_t) k * 5;          /* 0 .. 1275 */
    uint8_t  i   = (uint8_t) (pos / 255);
    if(i >= 5) return st[5];
    uint8_t  f   = (uint8_t) (pos % 255);
    color_t c;
    c.r = (uint8_t) ((st[i].r * (255 - f) + st[i + 1].r * f) / 255);
    c.g = (uint8_t) ((st[i].g * (255 - f) + st[i + 1].g * f) / 255);
    c.b = (uint8_t) ((st[i].b * (255 - f) + st[i + 1].b * f) / 255);
    c.alpha = 255;
    return c;
}

/* second icon layer: amber, white when the colour itself is amber-ish */
static color_t layerB(color_t c)
{
    if((c.r > 200) && (c.g > 120) && (c.b < 80)) return th_rgb(255, 255, 255);
    return th_amber;
}

static void pix(int16_t x, int16_t y, color_t c)
{
    if((x < 0) || (y < 0) || (x >= SCREEN_W) || (y >= SCREEN_H))
        return;
    point_t p = {x, y};
    gfx_setPixel(p, c);
}

void th_panel_(int16_t x, int16_t y, uint16_t w, uint16_t h, color_t fill,
               color_t edge, bool chamfer)
{
    point_t p = {x, y};
    gfx_drawRect(p, w, h, fill, true);
    if(edge.alpha != 0)
        gfx_drawRect(p, w, h, edge, false);

    if(chamfer && (w > 8) && (h > 6))
    {
        /* cut the top-left and bottom-right corners, HUD style */
        for(int i = 0; i < 3; i++)
            for(int j = 0; j < 3 - i; j++)
            {
                pix(x + i, y + j, th_bg);
                pix(x + w - 1 - i, y + h - 1 - j, th_bg);
            }
        if(edge.alpha != 0)
        {
            point_t a = {x, (int16_t) (y + 3)}, b = {(int16_t) (x + 3), y};
            gfx_drawLine(a, b, edge);
            point_t c = {(int16_t) (x + w - 4), (int16_t) (y + h - 1)};
            point_t d = {(int16_t) (x + w - 1), (int16_t) (y + h - 4)};
            gfx_drawLine(c, d, edge);
        }
    }
}

static int16_t textOffset(fontSize_t font, uint16_t h)
{
    /* baseline inside a box of height h, for the fonts used in chips */
    switch(font)
    {
        case FONT_SIZE_6PT:  return (int16_t) (h - (h - 8) / 2 - 1);
        case FONT_SIZE_8PT:  return (int16_t) (h - (h - 10) / 2 - 1);
        default:             return (int16_t) (h - 2);
    }
}

int16_t th_chip(int16_t x, int16_t y, uint16_t h, fontSize_t font, color_t bg,
                color_t fg, const char *text)
{
    uint16_t tw = gfx_getTextWidth(font, text);
    uint16_t w  = tw + 8;
    th_panel_(x, y, w, h, bg, th_none, false);
    /* soft corners */
    pix(x, y, th_bg); pix(x + w - 1, y, th_bg);
    pix(x, y + h - 1, th_bg); pix(x + w - 1, y + h - 1, th_bg);
    th_textL(x + 4, y + textOffset(font, h), font, fg, text);
    return x + w;
}

int16_t th_tag(int16_t x, int16_t y, uint16_t h, fontSize_t font, color_t edge,
               color_t fg, const char *text)
{
    uint16_t tw = gfx_getTextWidth(font, text);
    uint16_t w  = tw + 6;
    point_t p = {x, y};
    gfx_drawRect(p, w, h, edge, false);
    pix(x, y, th_bg); pix(x + w - 1, y, th_bg);
    pix(x, y + h - 1, th_bg); pix(x + w - 1, y + h - 1, th_bg);
    th_textL(x + 3, y + textOffset(font, h), font, fg, text);
    return x + w;
}

void th_textL(int16_t x, int16_t y, fontSize_t font, color_t c, const char *text)
{
    point_t p = {x, y};
    gfx_print(p, font, TEXT_ALIGN_LEFT, c, "%s", text);
}

void th_textR(int16_t xr, int16_t y, fontSize_t font, color_t c, const char *text)
{
    int16_t x = xr - (int16_t) gfx_getTextWidth(font, text);
    th_textL(x, y, font, c, text);
}

void th_textC(int16_t xc, int16_t y, fontSize_t font, color_t c, const char *text)
{
    int16_t x = xc - (int16_t) (gfx_getTextWidth(font, text) / 2);
    th_textL(x, y, font, c, text);
}

void th_glow(int16_t x, int16_t y, fontSize_t font, color_t halo, color_t c,
             const char *text)
{
    th_textL(x - 1, y, font, halo, text);
    th_textL(x + 1, y, font, halo, text);
    th_textL(x, y - 1, font, halo, text);
    th_textL(x, y + 1, font, halo, text);
    th_textL(x, y, font, c, text);
}

color_t th_meterColor(uint8_t i, uint8_t n)
{
    /* 0 .. 69 %: cyan to green, 70 .. 84 %: yellow, 85 .. 100 %: red */
    uint32_t pc = (n > 1) ? ((uint32_t) i * 100) / (n - 1) : 0;
    if(pc >= 85) return th_alert;
    if(pc >= 70) return th_warn;
    color_t c;
    c.r = 0;
    c.g = (uint8_t) (200 + (30 * pc) / 70);
    c.b = (uint8_t) (255 - (155 * pc) / 70);
    c.alpha = 255;
    return c;
}

void th_segBar(int16_t x, int16_t y, uint16_t w, uint16_t h, uint8_t n,
               uint8_t lit, bool gradient, color_t c)
{
    if(n == 0) return;
    uint16_t seg = w / n;
    if(seg < 2) seg = 2;
    for(uint8_t i = 0; i < n; i++)
    {
        point_t p = {(int16_t) (x + i * seg), y};
        color_t col = gradient ? th_meterColor(i, n) : c;
        if(i < lit)
            gfx_drawRect(p, seg - 1, h, col, true);
        else
        {
            gfx_drawRect(p, seg - 1, h, th_mix(th_bg, col, 45), true);
            /* faint marker of the unlit segment */
            point_t q = {(int16_t) (x + i * seg), (int16_t) (y + h - 1)};
            gfx_drawRect(q, seg - 1, 1, th_mix(th_bg, col, 110), true);
        }
    }
}

color_t th_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    color_t c = {r, g, b, 255};
    return c;
}

color_t th_mix(color_t a, color_t b, uint8_t k)
{
    color_t c;
    c.r = (uint8_t) ((a.r * (255 - k) + b.r * k) / 255);
    c.g = (uint8_t) ((a.g * (255 - k) + b.g * k) / 255);
    c.b = (uint8_t) ((a.b * (255 - k) + b.b * k) / 255);
    c.alpha = 255;
    return c;
}

color_t th_scale(color_t c, uint8_t k)
{
    return th_mix(th_bg, c, k);
}

color_t th_hue(uint16_t h)
{
    h %= 360;
    uint8_t f = (uint8_t) (((h % 60) * 255) / 60);
    switch(h / 60)
    {
        case 0:  return th_rgb(255, f, 0);
        case 1:  return th_rgb(255 - f, 255, 0);
        case 2:  return th_rgb(0, 255, f);
        case 3:  return th_rgb(0, 255 - f, 255);
        case 4:  return th_rgb(f, 0, 255);
        default: return th_rgb(255, 0, 255 - f);
    }
}

void th_hgrad(int16_t x, int16_t y, uint16_t w, uint16_t h, color_t a, color_t b)
{
    if(w == 0) return;
#ifdef CONFIG_FB_RGB332
    /* One byte per pixel: a filled gradient between two dark tints comes out
     * as a few steps of unrelated hues (a green block in the top bar of the
     * RD-55). Flat, in the first colour; the one pixel lines keep their
     * gradient, bright enough to step cleanly. */
    if(h > 1)
    {
        point_t p = {x, y};
        gfx_drawRect(p, w, h, a, true);
        return;
    }
#endif
    for(uint16_t i = 0; i < w; i++)
    {
        uint8_t k = (w > 1) ? (uint8_t) ((i * 255u) / (w - 1)) : 0;
        point_t p = {(int16_t) (x + i), y};
        gfx_drawRect(p, 1, h, th_mix(a, b, k), true);
    }
}

int16_t th_gchip(int16_t x, int16_t y, uint16_t h, fontSize_t font, color_t a,
                 color_t b, color_t fg, const char *text)
{
    uint16_t w = gfx_getTextWidth(font, text) + 8;
    th_hgrad(x, y, w, h, a, b);
    pix(x, y, th_bg); pix(x + w - 1, y, th_bg);
    pix(x, y + h - 1, th_bg); pix(x + w - 1, y + h - 1, th_bg);
    th_textL(x + 4, y + textOffset(font, h), font, fg, text);
    return x + w;
}

static void statusBar(const char *title, color_t chip, bool gradient, bool locked);

/*
 * Compass rose: circle with the cardinal letters, an arrow toward the
 * bearing of the received station (degrees true, north up), the distance
 * at the centre. Drawn by the APRS popup and the decoded-frame card.
 */
void th_compass(int16_t cx, int16_t cy, uint8_t r, uint16_t brg,
                uint32_t dist_m, color_t accent)
{
    point_t c = {cx, cy};
    gfx_drawCircle(c, r, th_mix(th_bg, accent, 150));

    /* cardinal letters just outside the circle (French: O for west) */
    th_textC(cx, (int16_t) (cy - r - 1), FONT_SIZE_5PT, th_dim, "N");
    th_textC(cx, (int16_t) (cy + r + 7), FONT_SIZE_5PT, th_dim, "S");
    th_textC((int16_t) (cx + r + 4), (int16_t) (cy + 3), FONT_SIZE_5PT, th_dim, "E");
    th_textC((int16_t) (cx - r - 4), (int16_t) (cy + 3), FONT_SIZE_5PT, th_dim, "O");

    /* arrow: centre toward the bearing, with a small head */
    float a  = (float) brg * 3.14159265f / 180.0f;
    float sa = sinf(a), ca = cosf(a);
    int16_t tx = (int16_t) (cx + (int) (sa * (float) (r - 2)));
    int16_t ty = (int16_t) (cy - (int) (ca * (float) (r - 2)));
    point_t t = {tx, ty};
    gfx_drawLine(c, t, accent);
    float hl = 5.0f;
    point_t h1 = {(int16_t) (tx - (int) (sinf(a - 0.5f) * hl)),
                  (int16_t) (ty + (int) (cosf(a - 0.5f) * hl))};
    point_t h2 = {(int16_t) (tx - (int) (sinf(a + 0.5f) * hl)),
                  (int16_t) (ty + (int) (cosf(a + 0.5f) * hl))};
    gfx_drawLine(t, h1, accent);
    gfx_drawLine(t, h2, accent);

    /* the distance in the middle, short */
    char d[8];
    if(dist_m < 1000)
        sniprintf(d, sizeof(d), "%um", (unsigned) dist_m);
    else if(dist_m < 10000)
        sniprintf(d, sizeof(d), "%u.%uk", (unsigned) (dist_m / 1000),
                  (unsigned) ((dist_m % 1000) / 100));
    else
        sniprintf(d, sizeof(d), "%uk", (unsigned) ((dist_m + 500) / 1000));
    th_textC(cx, (int16_t) (cy + 3), FONT_SIZE_5PT, th_text, d);
}

/* HUD corner brackets, as around the VFO frequency box */
void th_brackets(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t arm,
                 color_t c)
{
    point_t p;
    p.x = x0; p.y = y0;
    gfx_drawRect(p, (uint16_t) arm, 1, c, true);
    gfx_drawRect(p, 1, (uint16_t) arm, c, true);
    p.x = (int16_t) (x1 - arm + 1); p.y = y0;
    gfx_drawRect(p, (uint16_t) arm, 1, c, true);
    p.x = x1;
    gfx_drawRect(p, 1, (uint16_t) arm, c, true);
    p.x = x0; p.y = y1;
    gfx_drawRect(p, (uint16_t) arm, 1, c, true);
    p.x = x0; p.y = (int16_t) (y1 - arm + 1);
    gfx_drawRect(p, 1, (uint16_t) arm, c, true);
    p.x = (int16_t) (x1 - arm + 1); p.y = y1;
    gfx_drawRect(p, (uint16_t) arm, 1, c, true);
    p.x = x1; p.y = (int16_t) (y1 - arm + 1);
    gfx_drawRect(p, 1, (uint16_t) arm, c, true);
}

void th_statusBar(const char *title, bool locked)
{
    statusBar(title, cur, false, locked);
}

void th_statusBarC(const char *title, color_t chip, bool locked)
{
    statusBar(title, chip, true, locked);
}

static void statusBar(const char *title, color_t chip, bool gradient, bool locked)
{
    point_t p0 = {0, 0};
    (void) p0;
    if(gradient)
        th_hgrad(0, 0, SCREEN_W, TH_STATUS_H - 1, th_rgb(34, 14, 72), th_rgb(0, 46, 70));
    else
        /* band tinted with the screen colour, fading to the right */
        th_hgrad(0, 0, SCREEN_W, TH_STATUS_H - 1, th_mix(th_bg, chip, 80),
                 th_mix(th_bg, chip, 22));
    /* line under the bar: the screen colour fading into the edge colour */
    if(gradient)
        th_hgrad(0, TH_STATUS_H - 1, SCREEN_W, 1, th_rgb(255, 60, 170), th_accent);
    else
        th_hgrad(0, TH_STATUS_H - 1, SCREEN_W, 1, chip, th_mix(th_bg, chip, 70));

    int16_t x = 2;
    if((title != NULL) && (title[0] != '\0'))
        x = th_chip(x, 1, TH_STATUS_H - 3, FONT_SIZE_6PT, chip, th_bg, title) + 3;

    if(locked)
    {
        point_t lp = {x, 10};
        gfx_drawSymbol(lp, SYMBOLS_SIZE_6PT, TEXT_ALIGN_LEFT, th_amber, SYMBOL_LOCK);
        x += 11;
    }


    /* RM-08, a mobile: its supply voltage only, against the right edge
     * (user, 2026-12-14) */
    int16_t xr = (int16_t) (SCREEN_W - 3);
    {
        char v[10];
        snprintf(v, sizeof(v), "%u.%uV", last_state.v_bat / 1000,
                 (last_state.v_bat % 1000) / 100);
        int16_t vl = (int16_t) (xr - gfx_getTextWidth(FONT_SIZE_6PT, v));
        if(vl >= x + 1)
        {
            th_textR(xr, 10, FONT_SIZE_6PT, th_text, v);
            xr = vl;
        }
    }

#ifdef CONFIG_RTC
    /* clock after the title, only when it clears the battery text */
    char clk[12];
    datetime_t t = utcToLocalTime(last_state.time, last_state.settings.utc_timezone);
    snprintf(clk, sizeof(clk), "%02d:%02d", t.hour, t.minute);
    int16_t cw = (int16_t) gfx_getTextWidth(FONT_SIZE_6PT, clk);
    int16_t cx = (int16_t) (x + 3);
    if(cx + cw + 3 <= xr)
        th_textL(cx, 10, FONT_SIZE_6PT, th_rgb(225, 235, 255), clk);
#endif
}

void th_hint(const char *left, const char *right)
{
    th_hgrad(0, SCREEN_H - 12, SCREEN_W, 1, th_mix(th_bg, cur, 200),
             th_mix(th_bg, cur, 60));
    int16_t rw = 0;
    if(right != NULL)
    {
        rw = (int16_t) gfx_getTextWidth(FONT_SIZE_6PT, right) + 8;
        th_textR(SCREEN_W - 3, SCREEN_H - 2, FONT_SIZE_6PT, th_dim, right);
    }
    if(left != NULL)
    {
        /* shorten the left text until it clears the right one */
        char buf[40];
        snprintf(buf, sizeof(buf), "%s", left);
        size_t n = strlen(buf);
        while((n > 0) && (gfx_getTextWidth(FONT_SIZE_6PT, buf) > (uint16_t) (SCREEN_W - 6 - rw)))
            buf[--n] = '\0';
        th_textL(3, SCREEN_H - 2, FONT_SIZE_6PT, th_dim, buf);
    }
}

void th_icon(int16_t x, int16_t y, const uint32_t *a, const uint32_t *b,
             color_t ca, color_t cb)
{
    for(int r = 0; r < 24; r++)
    {
        uint32_t ra = a[r], rb = b[r];
        if((ra | rb) == 0) continue;
        for(int c = 0; c < 24; c++)
        {
            uint32_t bit = 1u << (23 - c);
            if(rb & bit)      pix(x + c, y + r, cb);
            else if(ra & bit) pix(x + c, y + r, ca);
        }
    }
}

/* 3 x 2 grid between the status bar and the hint line */
#define GRID_Y0   (TH_STATUS_H + 2)
#define GRID_W    (SCREEN_W / 3)
#define GRID_H    ((SCREEN_H - GRID_Y0 - 14) / 2)   /* 49 on the whole screen */
#define GRID_D    (49 - GRID_H)                     /* rows taken by Marg V   */

static void fitC(int16_t xc, int16_t y, fontSize_t font, color_t c, const char *text,
                 int16_t maxw);

#ifdef PLATFORM_RM08
#include "drivers/display/display_RM08.h"

static uint16_t c565(color_t c)
{
    return (uint16_t) (((c.r >> 3) << 11) | ((c.g >> 2) << 5) | (c.b >> 3));
}

/* RM-08: the tile, noted for the display driver */
static void rm08Tile(uint8_t index, bool sel, const uint32_t *a, const uint32_t *b,
                      color_t ca, color_t cb, const char *label, color_t cl,
                      const char *value, color_t cv, color_t frame)
{
    if(index >= 6) return;
    rm08Tile_t *t = &rm08_tiles[index];
    memset(t, 0, sizeof(*t));
    t->used = 1;
    t->sel  = sel ? 1 : 0;
    t->a = a; t->b = b;
    t->ca = c565(ca); t->cb = c565(cb);
    t->cl = c565(cl); t->cv = c565(cv);
    t->cp = c565(frame);
    t->cf = c565(th_mix(th_bg, frame, 70));
    snprintf(t->label, sizeof(t->label), "%s", label ? label : "");
    snprintf(t->value, sizeof(t->value), "%s", value ? value : "");
}
#endif

void th_iconCellC(uint8_t index, bool sel, const uint32_t *a, const uint32_t *b,
                  const char *label, color_t c)
{
    int16_t cx = (int16_t) ((index % 3) * GRID_W);
    int16_t cy = (int16_t) (GRID_Y0 + (index / 3) * GRID_H);

    color_t cb = layerB(c);
    #ifdef PLATFORM_RM08
    rm08Tile(index, sel, a, b, sel ? c : th_mix(th_bg, c, 175), sel ? cb : th_mix(th_bg, cb, 175),
              label, sel ? th_text : th_mix(th_bg, c, 215), NULL, th_text, c);
    #endif
    if(sel)
    {
        th_panel_(cx + 1, cy, GRID_W - 2, GRID_H - 2, th_mix(th_bg, c, 70), c, true);
        /* neon underline */
        point_t u = {(int16_t) (cx + GRID_W / 2 - 10), (int16_t) (cy + GRID_H - 5)};
        gfx_drawRect(u, 20, 1, c, true);
    }
    th_icon(cx + (GRID_W - 24) / 2, cy + 5 - GRID_D / 2, a, b,
            sel ? c : th_mix(th_bg, c, 175), sel ? cb : th_mix(th_bg, cb, 175));
    fitC(cx + GRID_W / 2, cy + 41 - GRID_D, FONT_SIZE_6PT, sel ? th_text : th_mix(th_bg, c, 215), label,
         GRID_W - 3);
}

void th_iconCell(uint8_t index, bool sel, const uint32_t *a, const uint32_t *b,
                 const char *label)
{
    th_iconCellC(index, sel, a, b, label, cur);
}

/*
 * Text centred on xc within maxw pixels: as is when it fits, else with the
 * letters 1 pixel closer, else cut (never drawn over the next tile or out of
 * the screen).
 */
static void fitC(int16_t xc, int16_t y, fontSize_t font, color_t c, const char *text,
                 int16_t maxw)
{
    char t[24];
    snprintf(t, sizeof(t), "%s", text);
    size_t n = strlen(t);
    if((int16_t) gfx_getTextWidth(font, t) <= maxw)
    {
        th_textC(xc, y, font, c, t);
        return;
    }
    /* condensed width: one pixel less between letters */
    while((n > 1) && ((int16_t) gfx_getTextWidth(font, t) - (int16_t) (n - 1) > maxw))
        t[--n] = '\0';
    int16_t x = (int16_t) (xc - ((int16_t) gfx_getTextWidth(font, t) - (int16_t) (n - 1)) / 2);
    for(size_t i = 0; i < n; i++)
    {
        char one[2] = {t[i], '\0'};
        th_textL(x, y, font, c, one);
        x = (int16_t) (x + (int16_t) gfx_getTextWidth(font, one) - 1);
    }
}

void th_tile(uint8_t index, bool sel, bool edit, const uint32_t *a, const uint32_t *b,
             const char *label, const char *value)
{
    int16_t cx = (int16_t) ((index % 3) * GRID_W);
    int16_t cy = (int16_t) (GRID_Y0 + (index / 3) * GRID_H);

    color_t cb = layerB(cur);
    #ifdef PLATFORM_RM08
    rm08Tile(index, sel, a, b, sel ? cur : th_mix(th_bg, cur, 175), sel ? cb : th_mix(th_bg, cb, 175),
              label, sel ? th_text : th_dim, value,
              edit && sel ? th_amber : sel ? cur : th_mix(th_bg, cur, 200), edit ? th_amber : cur);
    #endif
    if(sel)
        th_panel_(cx + 1, cy, GRID_W - 2, GRID_H - 2, th_mix(th_bg, edit ? th_amber : cur, 70),
                  edit ? th_amber : cur, true);
    th_icon(cx + (GRID_W - 24) / 2, cy + 3 - (GRID_D + 1) / 2, a, b,
            sel ? cur : th_mix(th_bg, cur, 175), sel ? cb : th_mix(th_bg, cb, 175));
    fitC(cx + GRID_W / 2, cy + 35 - GRID_D, FONT_SIZE_6PT, sel ? th_text : th_dim, label, GRID_W - 3);

    if((value != NULL) && (value[0] != '\0'))
        fitC(cx + GRID_W / 2, cy + 45 - GRID_D, FONT_SIZE_6PT,
             edit && sel ? th_amber : sel ? cur : th_mix(th_bg, cur, 200), value, GRID_W - 3);
}

void th_pageDots(uint8_t page, uint8_t pages)
{
    if(pages < 2) return;
    /* just above the hint line, right of the grid's bottom row */
    int16_t x = (int16_t) (SCREEN_W / 2 - (pages * 6) / 2);
    for(uint8_t p = 0; p < pages; p++)
    {
        point_t d = {(int16_t) (x + p * 6), (int16_t) (SCREEN_H - 15)};
        gfx_drawRect(d, 3, 3, (p == page) ? cur : th_mix(th_bg, cur, 90), true);
    }
}

void th_scrollbar(int16_t x, int16_t y, uint16_t h, uint8_t first,
                  uint8_t visible, uint8_t total)
{
    if((total <= visible) || (total == 0)) return;
    point_t t = {x, y};
    gfx_drawRect(t, 2, h, th_panel2, true);
    uint16_t th = (uint16_t) ((uint32_t) h * visible / total);
    if(th < 4) th = 4;
    uint16_t maxFirst = total - visible;
    uint16_t ty = y + (uint16_t) ((uint32_t) (h - th) * first / (maxFirst ? maxFirst : 1));
    point_t k = {x, (int16_t) ty};
    gfx_drawRect(k, 2, th, cur, true);
}
