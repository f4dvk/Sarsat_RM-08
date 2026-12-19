/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_decoder.c -- screens of the decoder modes, HUD theme:
 *
 *   launcher  : the modes, like the v6 F+7 list (F2 from the main screens)
 *   list view : frequency, RSSI and live decoder status, then the card of
 *               the selected entry (newest first) and the older ones below
 *   detail    : MENU, every line of the selected entry
 *   level     : 5, input level of the ADC tap and decoder audio gain
 *   SSTV      : the picture full screen, status chip on top (5 hides it)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ui/ui_default.h"
#include "ui/ui_theme.h"
#include "core/state.h"
#include "interfaces/delays.h"
#include "rtx/rtx.h"
#include "rtx/decoders.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/sstv_view.h"
#include "protocols/DECODERS/sstv_shots.h"
#include "protocols/DECODERS/dec_mem.h"
#include "ui/ui_icons_data.h"
#include "ui/ui_aprs.h"
#include "protocols/DECODERS/ismscan.h"

#define MHZ(x) ((uint32_t) ((x) * 1000000.0 + 0.5))

#ifdef PLATFORM_RM08
/*
 * RM-08: these screens are drawn again by the display driver, full screen
 * at the panel resolution (display_RM08.h). Each drawing function below
 * also describes what it shows; the SSTV picture and the ISM band scan stay
 * on the enlarged RD-55 screen.
 */
#include "drivers/display/display_RM08.h"
extern volatile uint8_t rm08_fbMode;
static const char *rdTitle = "";
static char        rdFreq[16];
static color_t     lineColor(uint8_t c);

static uint16_t rd565(color_t c)
{
    return (uint16_t) (((c.r >> 3) << 11) | ((c.g >> 2) << 5) | (c.b >> 3));
}

static rm08Dec_t *rdBegin(uint8_t view, bool header)
{
    rm08Dec_t *d = rm08_decBuf();
    memset(d, 0, sizeof(*d));
    d->view   = view;
    d->accent = rd565(th_color());
    d->selRow = 0xFF;
    snprintf(d->title, sizeof(d->title), "%s", rdTitle);
    if(header)
    {
        d->header = 1;
        /* the 1 key cuts the speaker in every decoder (user, 19/12/2026) */
        if(last_state.dec_mute)
            snprintf(d->title, sizeof(d->title), "%s  MUET", rdTitle);
        snprintf(d->freq, sizeof(d->freq), "%s", rdFreq);
        d->live.rssi    = (int16_t) last_state.rssi;
        d->live.carrier = rtx_rxSquelchOpen() ? 1 : 0;
    }
    rm08_fbMode = 4;
    return d;
}

static void rdHint(rm08Dec_t *d, const char *l, const char *r)
{
    snprintf(d->hintL, sizeof(d->hintL), "%s", (l != NULL) ? l : "");
    snprintf(d->hintR, sizeof(d->hintR), "%s", (r != NULL) ? r : "");
}

/* the card of an entry; ix, iy: where its APRS symbol is on the RD-55 screen */
static void rdCard(rm08Dec_t *d, const declog_entry_t *e, uint8_t kind, int16_t ix, int16_t iy)
{
    d->nlines = e->nlines;
    d->warn   = (e->color[0] == DL_WARN) ? 1 : 0;
    d->count  = e->count;
    d->hasGeo = e->hasGeo;
    d->brg    = e->brg;
    d->dist_m = e->dist_m;
    if(kind == DEC_APRS)
    {
        d->icon  = 1;
        d->iconX = (uint8_t) (ix - 1);
        d->iconY = (uint8_t) (iy - 1);
    }
    for(uint8_t i = 0; (i < e->nlines) && (i < RM08_DEC_LINES); i++)
    {
        uint8_t c = e->color[i];
        snprintf(d->line[i], sizeof(d->line[i]), "%s", e->line[i]);
        d->color[i] = rd565(lineColor(c));
        d->fmt[i]   = (c == DL_POS) ? 2 :
                      ((c == DL_ALT) || (c == DL_MOVE) || (c == DL_METEO) || (c == DL_TIME)) ? 1 : 0;
    }
    /* the receiver level when the frame was decoded, a line of the card
     * (it was only in the hint line, in small print -- user, 2026-12-06) */
    if((e->rssi != 0) && (d->nlines < RM08_DEC_LINES))
    {
        uint8_t i = d->nlines++;
        snprintf(d->line[i], sizeof(d->line[i]), "recu %d dBm", (int) e->rssi);
        d->color[i] = rd565(lineColor(DL_INFO));
        d->fmt[i]   = 1;
    }
}

/* a message under the header; listening: the marker and the input level */
static rm08Dec_t *rdMessage(const char *msg, color_t c, bool listening)
{
    rm08Dec_t *d = rdBegin(0, true);
    snprintf(d->msg, sizeof(d->msg), "%s", msg);
    d->msgColor = rd565(c);
    d->sweep    = listening ? 1 : 0;
    return d;
}
#endif

static const modeDef_t modeDefs[DEC_COUNT] =
{
    [DEC_SARSAT] = {"SARSAT",  "406 MHz beacons",   MHZ(400), MHZ(480), MHZ(406.025)},
    [DEC_APRS]   = {"APRS",    "AFSK 1200 AX.25",   MHZ(144), MHZ(146), MHZ(144.800)},
    [DEC_POCSAG] = {"POCSAG",  "pagers, also FLEX", 0,        0,        0},
    [DEC_SONDE]  = {"SONDE",   "RS41 M10 M20",      MHZ(400), MHZ(406.1), MHZ(403.000)},
    [DEC_SSTV]   = {"SSTV",    "images 17 modes",   0,        0,        0},
    [DEC_ISM]    = {"ISM 433", "remotes, sensors",  MHZ(433.05), MHZ(434.79), MHZ(433.920)},
    [DEC_MARINE] = {"MARINE",  "AIS  DSC  ATIS",    MHZ(156.0), MHZ(162.1), MHZ(161.975)},
    [DEC_ACARS]  = {"ACARS",   "air datalink",      MHZ(129.0), MHZ(137.0), MHZ(131.725)},
    [DEC_SATTLM] = {"TLM SAT", "AX.25 9k6 4k8 1k2", MHZ(135.0), MHZ(470.0), MHZ(437.000)},
};

const modeDef_t *_ui_modeDef(uint8_t kind)
{
    return &modeDefs[(kind < DEC_COUNT) ? kind : 0];
}

/* launcher cells: the decoder modes plus a trailing "history" cell */
#define LAUNCH_N   (DEC_COUNT + 1)

/* One snapshot of the results, refreshed at each redraw. On the heap, only
 * while the decoder screen is shown: on the RD-55 the VFO audio spectrum
 * holds ~6 KB of heap meanwhile (given back when a decoder mode starts), and
 * a static copy next to it plus the 10-item history left too little heap:
 * boot loop (user, 2026-11-28). */
static declog_t *snapP = NULL;
#define snap (*snapP)

void _ui_decoderRelease(void)
{
    free(snapP);
    snapP = NULL;
}

static void fmtFreq(uint32_t hz, char *buf, size_t len)
{
    snprintf(buf, len, "%lu.%03lu", (unsigned long) (hz / 1000000u),
             (unsigned long) ((hz % 1000000u) / 1000u));
}

static color_t lineColor(uint8_t c)
{
    switch(c)
    {
        case DL_TITLE: return th_color();
        case DL_POS:   return th_rgb( 40, 255,  40);     /* green  */
        case DL_INFO:  return th_text;
        case DL_WARN:  return th_rgb(255,  70,  50);     /* red    */
        case DL_DIM:   return th_dim;
        /* saturated: on the radio's LCD the pale shades all read as white */
        case DL_ALT:   return th_rgb( 70, 160, 255);     /* blue: cyan read like the green */
        case DL_MOVE:  return th_rgb(255, 176,   0);     /* amber  */
        case DL_METEO: return th_rgb(  0, 210, 255);     /* cyan (pink/mauve rejected, 2026-11-20) */
        case DL_TIME:  return th_rgb(205, 215, 230);     /* light grey: violet read as white */
        default:       return th_text;
    }
}

/* declog.c wraps the decoder texts on the width of the card, in the font
 * the card lines are drawn with (drawLine) */
uint16_t declog_textWidth(const char *s)
{
    return gfx_getTextWidth(FONT_SIZE_6PT, s);
}

/* Hint bar: the left text (level, position, age) kept whole, with the
 * longest of the key hints that still fits beside it (th_hint would cut the
 * left one instead: "-97dBm 1/" under "*chan MENU 5", C62 2026-11-30) */
static void hintFit(const char *left, const char *const *rights, int n)
{
    uint16_t lw = gfx_getTextWidth(FONT_SIZE_6PT, left);
    for(int i = 0; i < n; i++)
    {
        uint16_t rw = (uint16_t) (gfx_getTextWidth(FONT_SIZE_6PT, rights[i]) + 8);
        if(lw + rw <= SCREEN_W - 6)
        {
            th_hint(left, rights[i]);
            return;
        }
    }
    th_hint(left, NULL);
}

static void fmtAge(uint32_t ms, char *buf, size_t len)
{
    uint32_t s = ms / 1000;
    if(s < 60)        snprintf(buf, len, "%lus", (unsigned long) s);
    else if(s < 3600) snprintf(buf, len, "%lum", (unsigned long) (s / 60));
    else              snprintf(buf, len, "%luh", (unsigned long) (s / 3600));
}

/* day and month of a count of days since 1970 (H. Hinnant) */
static void civilDay(uint32_t days, unsigned *d, unsigned *m)
{
    uint32_t z   = days + 719468u;
    uint32_t era = z / 146097u;
    uint32_t doe = z - era * 146097u;
    uint32_t yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    uint32_t doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    uint32_t mp  = (5u * doy + 2u) / 153u;
    *d = doy - (153u * mp + 2u) / 5u + 1u;
    *m = (mp < 10u) ? mp + 3u : mp - 9u;
}

/*
 * When an entry was received. Once the GPS gave the time (declog.h): its
 * local time (Display -> UTC offset), "HH:MM" today, otherwise its date,
 * "dd/mm HH:MM" when the buffer has room (12) else "dd/mm" -- a stored frame
 * read before the GPS time is back counts as another day. Without a time:
 * its age, "mem" for a stored frame.
 */
static void fmtWhen(const declog_entry_t *e, char *buf, size_t len)
{
    uint32_t u = declog_entryUtc(e);
    if(u == 0)
    {
        if(e->tick == 0) snprintf(buf, len, "mem");
        else             fmtAge((uint32_t) getTick() - e->tick, buf, len);
        return;
    }

    int32_t  tz  = (int32_t) state.settings.utc_timezone * 1800;
    uint32_t lt  = (uint32_t) ((int32_t) u + tz);
    uint32_t now = declog_utcNow();
    unsigned hh  = (unsigned) ((lt / 3600u) % 24u), mm = (unsigned) ((lt / 60u) % 60u);

    if((now != 0) && ((lt / 86400u) == ((uint32_t) ((int32_t) now + tz) / 86400u)))
    {
        snprintf(buf, len, "%02u:%02u", hh, mm);
        return;
    }
    unsigned d, m;
    civilDay(lt / 86400u, &d, &m);
    if(len >= 12) snprintf(buf, len, "%02u/%02u %02u:%02u", d, m, hh, mm);
    else          snprintf(buf, len, "%02u/%02u", d, m);
}

static void histAge(const declog_histItem_t *it, char *buf, size_t len)
{
    fmtWhen(&it->e, buf, len);
}

/* ------------------------------------------------------------------------
 * Launcher
 * --------------------------------------------------------------------- */

void _ui_drawLauncher(ui_state_t *ui)
{
    static const uint32_t *const ia[DEC_COUNT] = { icon_sarsat_a, icon_aprs_a, icon_pocsag_a,
                                                   icon_sonde_a, icon_sstv_a, icon_ism_a,
                                                   icon_radio_a, icon_acars_a,
                                                   icon_sattlm_a };
    static const uint32_t *const ib[DEC_COUNT] = { icon_sarsat_b, icon_aprs_b, icon_pocsag_b,
                                                   icon_sonde_b, icon_sstv_b, icon_ism_b,
                                                   icon_radio_b, icon_acars_b,
                                                   icon_sattlm_b };
    gfx_clearScreen();
    bool onHist = (ui->dec_cursor >= DEC_COUNT);
    th_setColor(onHist ? th_rgb(120, 180, 255) : th_modeColor(ui->dec_cursor));
    th_statusBar("MODES", false);
    /* six cells per page; a last cell (index DEC_COUNT) is the history */
    uint8_t page  = (uint8_t) (ui->dec_cursor / 6);
    uint8_t pages = (uint8_t) ((LAUNCH_N + 5) / 6);
    for(uint8_t k = (uint8_t) (page * 6); (k < LAUNCH_N) && (k < page * 6 + 6); k++)
    {
        bool isHist = (k == DEC_COUNT);
        th_iconCellC((uint8_t) (k - page * 6), k == ui->dec_cursor,
                     isHist ? icon_chlist_a : ia[k], isHist ? icon_chlist_b : ib[k],
                     isHist ? "HISTO" : modeDefs[k].name,
                     isHist ? th_rgb(120, 180, 255) : th_modeColor(k));
    }
    th_pageDots(page, pages);

    if(onHist)
    {
        th_hint("dernieres trames", "10");
        return;
    }
    const modeDef_t *m = &modeDefs[ui->dec_cursor];
    char f[16];
    if(m->def) fmtFreq(m->def, f, sizeof(f));
    else       snprintf(f, sizeof(f), "VFO");
    th_hint(m->descr, f);
}

/* ------------------------------------------------------------------------
 * Decoder screens
 * --------------------------------------------------------------------- */

#define HDR_BASE   26
#define STAT_BASE  36
#define BODY_Y     40
#define BODY_BOT   (SCREEN_H - 13)

static uint32_t hdrFreq = 0;      /* frequency shown instead of the channel (ISM scan) */
static const char *hdrEntry = NULL;   /* frequency being typed (#), shown instead */

static void drawHeader(const modeDef_t *m)
{
    if(last_state.dec_mute)
    {
        char t[24];
        snprintf(t, sizeof(t), "%s  MUET", m->name);
        th_statusBar(t, false);
    }
    else th_statusBar(m->name, false);

    /* HUD frame around the header (frequency, status, RSSI), in the mode
     * colour, like the VFO frequency box (user request 2026-11-19) */
    th_brackets(2, TH_STATUS_H + 1, SCREEN_W - 3, BODY_Y - 2, 6,
                th_mix(th_bg, th_color(), 210));

    char f[16];
    if(hdrEntry != NULL) snprintf(f, sizeof(f), "%s", hdrEntry);
    else fmtFreq(hdrFreq ? hdrFreq : last_state.channel.rx_frequency, f, sizeof(f));
    th_textL(7, HDR_BASE, FONT_SIZE_8PT, th_amber, f);
    #ifdef PLATFORM_RM08
    snprintf(rdFreq, sizeof(rdFreq), "%s", f);
    #endif
    int16_t xe = (int16_t) (7 + gfx_getTextWidth(FONT_SIZE_8PT, f) + 3);

    /* carrier dot + RSSI with a 6 segment bar; with Marg H, "MHz" then the
     * dot give way to the RSSI */
    char r[12];
    snprintf(r, sizeof(r), "%d", (int) last_state.rssi);
    int16_t rl = (int16_t) (SCREEN_W - 38 - gfx_getTextWidth(FONT_SIZE_6PT, r));
    int16_t mw = (int16_t) gfx_getTextWidth(FONT_SIZE_6PT, "MHz");
    bool showDot = (xe + mw + 3 <= SCREEN_W - 67);
    if(xe + mw + 2 <= (showDot ? SCREEN_W - 67 : rl))
        th_textL(xe, HDR_BASE, FONT_SIZE_6PT, th_dim, "MHz");

    bool carrier = rtx_rxSquelchOpen();
    point_t dot = {SCREEN_W - 64, HDR_BASE - 4};
    if(showDot)
    {
        gfx_drawCircle(dot, 2, carrier ? th_ok : th_edge);
        if(carrier)
        {
            point_t d2 = {(int16_t) (dot.x - 1), (int16_t) (dot.y - 1)};
            gfx_drawRect(d2, 3, 3, th_ok, true);
        }
    }
    th_textR(SCREEN_W - 38, HDR_BASE, FONT_SIZE_6PT, (carrier && !showDot) ? th_ok : th_text, r);
    int rssi = (int) last_state.rssi;
    int lit = (rssi + 127) / 10;
    if(lit < 0) lit = 0;
    if(lit > 6) lit = 6;
    th_segBar(SCREEN_W - 36, HDR_BASE - 7, 29, 6, 6, (uint8_t) lit, true, th_color());

    /* live decoder status */
    th_textL(7, STAT_BASE, FONT_SIZE_6PT, th_dim, snap.status);
}

static void drawListening(void)
{
    /* sweeping marker, so that the screen shows it is alive */
    uint32_t t = (uint32_t) (getTick() / 60) % 40;
    int16_t w = SCREEN_W - 40;
    point_t a = {20, 72};
    gfx_drawRect(a, w, 1, th_edge, true);
    point_t b = {(int16_t) (20 + (w - 12) * (int32_t) (t < 20 ? t : 40 - t) / 20), 71};
    gfx_drawRect(b, 12, 3, th_color(), true);
    th_textC(SCREEN_W / 2, 64, FONT_SIZE_8PT, th_text, "LISTENING");

    /* input level, the operator sees the tap is alive */
    th_textL(20, 92, FONT_SIZE_6PT, th_dim, "input");
    uint8_t lit = (uint8_t) ((snap.rms * 12) / 400);
    if(lit > 12) lit = 12;
    th_segBar(54, 85, SCREEN_W - 74, 7, 12, lit, true, th_color());
}

/*
 * Card title: a band in the mode colour (the alert colour for a warning
 * title) with the text in white on it, in the large font, the small one
 * when it does not fit. x0..x1: the band, y: the text baseline.
 */
static void drawTitle(int16_t x, int16_t y, int16_t xMax, const declog_entry_t *e)
{
    /* commercial-set style (user photo, 2026-11-20): the origin of the frame
     * centred in white on a uniform dark navy band, the same for every mode
     * (the mode-tinted mauve and the left tab were rejected, 2026-11-20);
     * a warning title gets a dark red band instead */
    color_t c = (e->color[0] == DL_WARN) ? th_rgb(130, 24, 24) : th_rgb(18, 44, 96);
    int16_t x0 = (int16_t) (x - 3), x1 = (int16_t) (SCREEN_W - 5);
    point_t b = {x0, (int16_t) (y - 11)};
    gfx_drawRect(b, (uint16_t) (x1 - x0 + 1), 14, c, true);

    fontSize_t f = FONT_SIZE_8PT;
    if((int16_t) (x + gfx_getTextWidth(FONT_SIZE_8PT, e->line[0])) > xMax) f = FONT_SIZE_6PT;
    th_textC((int16_t) ((x + xMax) / 2), y, f, th_rgb(255, 255, 255), e->line[0]);
}

/* a data line: a small marker in the colour of its category, then the text */
static void drawLine(int16_t x, int16_t y, uint8_t color, const char *text)
{
    color_t c = lineColor(color);
    /* no marker block at the start of the line (user request 2026-11-20):
     * the category speaks through the colour of its values alone */
    if((color != DL_POS) && (color != DL_ALT) && (color != DL_MOVE) && (color != DL_METEO) &&
       (color != DL_TIME))
    {
        th_textL((int16_t) (x + 1), y, FONT_SIZE_6PT, c, text);
        return;
    }

    /*
     * A line of data: the words without a digit are labels ("alt", "vs",
     * "hdg", "RH", "sats"...), drawn in grey; the values keep the colour of
     * the category. A label in front of a value gets a colon ("alt: 20996m"),
     * and a position (two numbers) its "lat:" / "lon:" labels. When the line
     * would not fit, the colons go first, then the position labels.
     */
    typedef struct { const char *s; uint8_t n; bool value; uint8_t gap; } tok_t;
    tok_t tk[10];
    int nt = 0;
    const char *p = text;
    while((*p != '\0') && (nt < 10))
    {
        tok_t *t = &tk[nt];
        t->s = p; t->n = 0; t->value = false; t->gap = 0;
        while((*p != '\0') && (*p != ' '))
        {
            if((*p >= '0') && (*p <= '9')) t->value = true;
            p++; t->n++;
        }
        while(*p == ' ') { p++; t->gap++; }
        if(t->n > 0) nt++;
    }

    bool isPos = (color == DL_POS) && (nt == 2) && tk[0].value && tk[1].value;

    /* a single label/value pair becomes a table row, label at the left in
     * grey and the value pushed to the right edge (commercial-set style,
     * user photo of 2026-11-20) */
    if(!isPos && (nt == 2) && !tk[0].value && tk[1].value)
    {
        char w[DECLOG_CHARS];
        size_t n = tk[0].n;
        if(n > sizeof(w) - 1) n = sizeof(w) - 1;
        memcpy(w, tk[0].s, n); w[n] = '\0';
        th_textL((int16_t) (x + 1), y, FONT_SIZE_6PT, th_dim, w);
        n = tk[1].n;
        if(n > sizeof(w) - 1) n = sizeof(w) - 1;
        memcpy(w, tk[1].s, n); w[n] = '\0';
        th_textR(SCREEN_W - 7, y, FONT_SIZE_6PT, c, w);
        return;
    }

    const int16_t avail = (int16_t) (SCREEN_W - 6 - x);
    const int16_t wSp = (int16_t) gfx_getTextWidth(FONT_SIZE_6PT, " ");
    const int16_t wCol = (int16_t) gfx_getTextWidth(FONT_SIZE_6PT, ":");

    /* style 2: colons and lat: / lon:, 1: no colon, 0: the text as it is */
    for(int style = 2; style >= 0; style--)
    {
        int16_t px = (int16_t) (x + 1);
        for(int pass = 0; pass < 2; pass++)      /* measure, then draw */
        {
            px = (int16_t) (x + 1);
            for(int k = 0; k < nt; k++)
            {
                char w[DECLOG_CHARS];
                if(isPos && (style > 0))
                {
                    const char *lab = (k == 0) ? "lat" : "lon";
                    if(pass) th_textL(px, y, FONT_SIZE_6PT, th_dim, lab);
                    px = (int16_t) (px + gfx_getTextWidth(FONT_SIZE_6PT, lab));
                    if(style == 2)
                    {
                        if(pass) th_textL(px, y, FONT_SIZE_6PT, th_dim, ":");
                        px = (int16_t) (px + wCol);
                    }
                    px = (int16_t) (px + wSp);
                }
                size_t n = tk[k].n;
                if(n > sizeof(w) - 1) n = sizeof(w) - 1;
                memcpy(w, tk[k].s, n);
                w[n] = '\0';
                if(pass) th_textL(px, y, FONT_SIZE_6PT, tk[k].value ? c : th_dim, w);
                px = (int16_t) (px + gfx_getTextWidth(FONT_SIZE_6PT, w));
                /* a label in front of a value */
                if((style == 2) && !tk[k].value && (k + 1 < nt) && tk[k + 1].value)
                {
                    if(pass) th_textL(px, y, FONT_SIZE_6PT, th_dim, ":");
                    px = (int16_t) (px + wCol);
                }
                px = (int16_t) (px + wSp * tk[k].gap);
            }
            if(!pass && ((px - x) > avail) && (style > 0)) break;      /* too wide: next style */
            if(pass) return;
        }
    }
}

static void drawCard(ui_state_t *ui, const declog_entry_t *e, uint8_t kind, int16_t y,
                     int16_t maxH, bool flash, int16_t *used)
{
    int nl = e->nlines;
    /* APRS: station symbol at the top left, title and first line beside it */
    bool icon = (kind == DEC_APRS);
    /* title band (14 rows), 2 rows of air under its underline, the lines */
    int16_t h = 14 + (nl > 1 ? (nl - 1) * 10 : 0) + 5;
    if(icon && (h < 27)) h = 27;
    if(h > maxH)
    {
        nl = 1 + (maxH - 18) / 10;
        h  = 14 + (nl - 1) * 10 + 5;
    }
    th_panel_(2, y, SCREEN_W - 4, h, th_panel, flash ? th_amber : th_edge, true);
    if(icon) ui_aprsIcon(6, (int16_t) (y + 3), e, NULL);
    int16_t tx = icon ? 30 : 7;
    if(nl > 0)
        drawTitle(tx, (int16_t) (y + 12), (int16_t) (SCREEN_W - ((e->count > 1) ? 26 : 7)), e);
    for(int i = 1; i < nl; i++)
        drawLine((i == 1) ? tx : 7, (int16_t) (y + 12 + 4 + i * 10), e->color[i], e->line[i]);
    if(e->count > 1)
    {
        char c[8];
        snprintf(c, sizeof(c), "x%u", e->count);
        th_textR(SCREEN_W - 7, y + 11, FONT_SIZE_6PT, th_rgb(255, 255, 255), c);
    }
    (void) ui;
    *used = h;
}

static void drawList(ui_state_t *ui, bool flash)
{
    uint8_t n = snap.n;
    if(ui->dec_scroll >= n) ui->dec_scroll = (n > 0) ? n - 1 : 0;
    uint8_t sel = ui->dec_scroll;

    int16_t used = 0;
    drawCard(ui, &snap.e[sel], snap.kind, BODY_Y, BODY_BOT - BODY_Y, flash && (sel == 0), &used);

    /* the other entries, one line each */
    int16_t y = BODY_Y + used + 2;
    for(uint8_t i = 0; (i < n) && (y + 10 <= BODY_BOT); i++)
    {
        if(i == sel) continue;
        th_textL(7, y + 8, FONT_SIZE_6PT, th_dim, snap.e[i].line[0]);
        y += 10;
    }

    /* position, age and the receiver level when the entry was decoded */
    char l[32], age[8];
    fmtWhen(&snap.e[sel], age, sizeof(age));
    if(snap.e[sel].rssi != 0)
        snprintf(l, sizeof(l), "%ddBm %u/%u %s", (int) snap.e[sel].rssi, sel + 1, n, age);
    else
        snprintf(l, sizeof(l), "%u/%u  %s", sel + 1, n, age);
    static const char *const hIsm[]  = {"*scan MENU 5", "*scan MENU", "*scan"};
    static const char *const hChan[] = {"*chan MENU 5", "*ch MENU", "*ch"};
    static const char *const hDef[]  = {"MENU 5:lvl", "MENU 5", "MENU"};
    hintFit(l, (snap.kind == DEC_ISM) ? hIsm :
               ((snap.kind == DEC_MARINE) || (snap.kind == DEC_ACARS)) ? hChan : hDef, 3);
    #ifdef PLATFORM_RM08
    {
        rm08Dec_t *d = rdBegin(1, true);
        d->flash = (flash && (sel == 0)) ? 1 : 0;
        rdCard(d, &snap.e[sel], snap.kind, 6, BODY_Y + 3);
        for(uint8_t i = 0; (i < n) && (d->nrows < RM08_DEC_ROWS); i++)
        {
            if(i == sel) continue;
            snprintf(d->row[d->nrows], sizeof(d->row[0]), "%s", snap.e[i].line[0]);
            d->nrows++;
        }
        snprintf(d->status, sizeof(d->status), "%s", snap.status);
        rdHint(d, l, ((snap.kind == DEC_ISM) ? hIsm :
                      ((snap.kind == DEC_MARINE) || (snap.kind == DEC_ACARS)) ? hChan : hDef)[0]);
    }
    #endif
}

/* Full-screen card for one entry, reused by the live detail view and by the
 * cross-mode history. footL/footR are the two hint-bar texts. */
static void drawEntryDetail(const declog_entry_t *e, uint8_t kind,
                            const char *footL, const char *footR)
{
    int16_t y = TH_STATUS_H + 2;
    th_panel_(2, y, SCREEN_W - 4, BODY_BOT - y, th_panel, th_edge, true);
    bool icon = (kind == DEC_APRS);
    if(icon) ui_aprsIcon(6, (int16_t) (y + 3), e, NULL);
    int16_t tx = icon ? 30 : 7;
    if(e->nlines > 0)
        drawTitle(tx, (int16_t) (y + 13), (int16_t) (SCREEN_W - 7), e);
    /* the lines share the height of the panel under the title: a card of
     * five lines breathes (15 rows apart), a full one of seven still fits */
    int nl = e->nlines;
    int16_t ph = (int16_t) (BODY_BOT - y);
    int16_t pitch = (nl > 1) ? (int16_t) ((ph - 24) / (nl - 1)) : 11;
    if(pitch > 15) pitch = 15;
    if(pitch < 9)  pitch = 9;
    for(int i = 1; i < nl; i++)
    {
        int16_t ly = (int16_t) (y + 19 + i * pitch);
        if((i & 1) == 0)
        {
            /* alternate row shading, commercial-set table style */
            int16_t rh = pitch;
            if((int16_t) (ly - 8 + rh) > (int16_t) (BODY_BOT - 2))
                rh = (int16_t) (BODY_BOT - 2 - (ly - 8));
            if(rh > 0)
            {
                point_t r = {4, (int16_t) (ly - 8)};
                gfx_drawRect(r, SCREEN_W - 8, (uint16_t) rh,
                             th_mix(th_panel, th_text, 16), true);
            }
        }
        drawLine(7, ly, e->color[i], e->line[i]);
    }

    /* compass rose, over its own backdrop in the lower right corner:
     * bearing and distance of the station from here (the text line these
     * numbers used to make is gone) */
    if(e->hasGeo)
    {
        int16_t cx = SCREEN_W - 29, cy = (int16_t) (BODY_BOT - 27);
        point_t bg = {(int16_t) (cx - 24), (int16_t) (cy - 25)};
        gfx_drawRect(bg, 48, 50, th_panel, true);
        th_compass(cx, cy, 16, e->brg, e->dist_m, th_color());
    }

    th_hint(footL, footR);
    #ifdef PLATFORM_RM08
    {
        rm08Dec_t *d = rdBegin(2, false);
        rdCard(d, e, kind, 6, (int16_t) (y + 3));
        d->count = 0;                       /* in the hint line */
        rdHint(d, footL, footR);
    }
    #endif
}

static void drawDetail(ui_state_t *ui)
{
    uint8_t sel = (ui->dec_scroll < snap.n) ? ui->dec_scroll : 0;
    const declog_entry_t *e = &snap.e[sel];

    char l[36], age[8];
    fmtWhen(e, age, sizeof(age));
    if(e->rssi != 0)
        snprintf(l, sizeof(l), "%ddBm x%u %s", (int) e->rssi, e->count, age);
    else
        snprintf(l, sizeof(l), "#%lu  %s  x%u", (unsigned long) e->seq, age, e->count);
    drawEntryDetail(e, snap.kind, l, "EXIT");
}

static void drawLevel(void)
{
    int16_t y = BODY_Y + 2;
    char s[24];

    th_textL(4, y + 8, FONT_SIZE_6PT, th_dim, "rms");
    uint8_t lit = (uint8_t) ((snap.rms * 16) / 600);
    if(lit > 16) lit = 16;
    th_segBar(30, y + 1, SCREEN_W - 66, 7, 16, lit, true, th_color());
    snprintf(s, sizeof(s), "%u", snap.rms);
    th_textR(SCREEN_W - 4, y + 8, FONT_SIZE_6PT, th_text, s);
    y += 12;

    th_textL(4, y + 8, FONT_SIZE_6PT, th_dim, "peak");
    lit = (uint8_t) ((snap.peak * 16) / ADC_TAP_SWING);
    if(lit > 16) lit = 16;
    th_segBar(30, y + 1, SCREEN_W - 66, 7, 16, lit, true, th_color());
    snprintf(s, sizeof(s), "%u", snap.peak);
    th_textR(SCREEN_W - 4, y + 8, FONT_SIZE_6PT, th_text, s);
    y += 14;

    snprintf(s, sizeof(s), "dc %u", snap.dc);
    th_textL(4, y + 8, FONT_SIZE_6PT, th_text, s);
    snprintf(s, sizeof(s), "clip %u%%", snap.clip);
    th_textR(SCREEN_W - 4, y + 8, FONT_SIZE_6PT, snap.clip ? th_alert : th_text, s);
    y += 13;

    #ifdef PLATFORM_RM08
    uint8_t g = rm08_decGain(&last_state.settings, dec_rawTap(snap.kind));
    #else
    uint8_t g = last_state.settings.sarsat_gain;
    #endif
    snprintf(s, sizeof(s), "gain %u", g);
    th_textL(4, y + 9, FONT_SIZE_8PT, th_amber, s);
    th_segBar(58, y + 3, SCREEN_W - 62, 7, 15, g, false, th_amber);
    y += 15;

    const char *v; color_t c;
    int off = (int) snap.dc - ADC_TAP_REST;
    if(snap.clip > 0)               { v = "CLIPPING: lower gain";  c = th_alert; }
    else if((off > ADC_TAP_TOL) || (off < -ADC_TAP_TOL)) { v = "ADC bias, check tap"; c = th_alert; }
    else if(snap.rms < 40)          { v = "too weak: raise gain";  c = th_amber; }
    else                            { v = "OK level";              c = th_ok;    }
    th_textC(SCREEN_W / 2, y + 8, FONT_SIZE_6PT, c, v);
    th_hint("volume max, hiss", "^v:gain  5");
    #ifdef PLATFORM_RM08
    {
        rm08Dec_t *d = rdBegin(3, true);
        d->gain      = g;
        d->live.rms  = snap.rms;
        d->live.peak = snap.peak;
        d->live.dc   = snap.dc;
        d->live.clip = snap.clip;
        snprintf(d->status, sizeof(d->status), "%s", snap.status);
        rdHint(d, "volume au max, souffle", "haut/bas: gain   5");
    }
    #endif
}

static void drawSstv(ui_state_t *ui)
{
    const sstv_view_t *v = sstv_getView();
    if((v->pix != NULL) && (v->lines > 0))
    {
        point_t o = {0, 0};
#ifdef PLATFORM_RD55
        /* full colour, but for the rows of the status chip and the row of
         * the marker, which go through the palette of the framebuffer */
        int16_t mark = -1;
        if((ui->dec_view == 0) && v->inProgress && (v->srcHeight != 0))
            mark = (int16_t) (((uint32_t) (v->srcLine + 1) * SSTV_VIEW_H) / v->srcHeight);
        #ifdef PLATFORM_RM08
        /* the status is above the picture on the panel: no chip over it */
        gfx_drawImage565Direct(o, SSTV_VIEW_W, SSTV_VIEW_H, v->pix, mark);
        {
            fmtFreq(last_state.channel.rx_frequency, rdFreq, sizeof(rdFreq));
            rdTitle = "SSTV";
            rm08Dec_t *d = rdBegin(0, true);
            snprintf(d->status, sizeof(d->status), "%s", snap.status);
            if(v->inProgress && (v->srcHeight != 0))
            {
                d->sweep = 1;
                d->gain  = (uint8_t) (((uint32_t) (v->srcLine + 1) * 100u) / v->srcHeight);
            }
            rdHint(d, "OK: derniere image", "#:freq  EXIT");
            rm08_fbMode = 5;
        }
        if(v->inProgress && (v->srcHeight != 0))
        {
            uint32_t oy = ((uint32_t) (v->srcLine + 1) * SSTV_VIEW_H) / v->srcHeight;
            if(oy < SSTV_VIEW_H)
            {
                point_t m = {0, (int16_t) oy};
                gfx_drawRect(m, SSTV_VIEW_W, 1, th_amber, true);
            }
        }
        return;
        #else
        gfx_drawImage332Direct(o, SSTV_VIEW_W, SSTV_VIEW_H, v->pix,
                               (ui->dec_view == 0) ? 14 : 0, mark);
        #endif
#else
        gfx_drawImage565(o, SSTV_VIEW_W, SSTV_VIEW_H, v->pix);
#endif
        if(ui->dec_view == 0)
        {
            /* status chip over the picture */
            th_chip(2, 2, 11, FONT_SIZE_6PT, th_panel, th_color(), snap.status);
            if(v->inProgress && (v->srcHeight != 0))
            {
                uint32_t oy = ((uint32_t) (v->srcLine + 1) * SSTV_VIEW_H) / v->srcHeight;
                if(oy < SSTV_VIEW_H)
                {
                    point_t m = {0, (int16_t) oy};
                    gfx_drawRect(m, SSTV_VIEW_W, 1, th_amber, true);
                }
            }
        }
        return;
    }

    /* a picture is kept in the flash: the key that brings it back is worth
     * saying here, it was only on the screen that already showed one
     * (user, 19/12/2026) */
    bool kept = sstv_shotInfo(NULL);
    drawHeader(_ui_modeDef(DEC_SSTV));
    if(v->pix == NULL)
        th_textC(SCREEN_W / 2, 70, FONT_SIZE_8PT, th_alert, "Out of memory");
    else
        drawListening();
    th_hint(kept ? "OK: derniere image" : "Martin Scottie PD Robot", "OK");
    #ifdef PLATFORM_RM08
    {
        rdTitle = "SSTV";
        rm08Dec_t *d = (v->pix == NULL) ? rdMessage("Memoire insuffisante", th_alert, false)
                                         : rdMessage("EN ECOUTE", th_text, true);
        d->live.rms = snap.rms;
        snprintf(d->status, sizeof(d->status), "%s", snap.status);
        rdHint(d, kept ? "OK: derniere image" : "Martin Scottie PD Robot", "#:freq  EXIT");
    }
    #endif
}

/*
 * ISM band scan: band scope of the 433 and 868 MHz segments side by side
 * (peak hold dim, live level bright, one pixel per channel), cursor on the
 * channel tuned, magenta marks over the channels that gave valid frames,
 * sweep time or the channel the scan stopped on, the last valid frame.
 */
#define ISM_SCOPE_X0 4

static int16_t ismChX(int ch)
{
    if(ch < ISMSCAN_N433)
        return (int16_t) (ISM_SCOPE_X0 + ch);
    /* two blank columns as the break between the two bands */
    return (int16_t) (ISM_SCOPE_X0 + ISMSCAN_N433 + 2 + (ch - ISMSCAN_N433));
}

static void drawIsmScan(ui_state_t *ui, const ismscan_t *sc)
{
    (void) ui;
    const int16_t top = BODY_Y + 4, h = 30;              /* bars: top .. top+h */
    const int16_t base = top + h;
    static const color_t magenta = {255, 43, 214, 255};

    th_panel_(2, BODY_Y, SCREEN_W - 4, 52, th_panel, th_edge, true);
    for(int i = 0; i < ISMSCAN_N; i++)
    {
        int16_t x = ismChX(i);
        int pk = sc->peak[i], lv = sc->lvl[i];
        int hp = ((pk + 128) * h) / 80, hl = ((lv + 128) * h) / 80;
        if(hp < 0) hp = 0;
        if(hp > h) hp = h;
        if(hl < 0) hl = 0;
        if(hl > h) hl = h;
        if(hp > 0)
        {
            point_t p = {x, (int16_t) (base - hp)};
            gfx_drawRect(p, 1, (uint16_t) hp, th_mix(th_bg, th_color(), 170), true);
        }
        if(hl > 0)
        {
            point_t p = {x, (int16_t) (base - hl)};
            gfx_drawRect(p, 1, (uint16_t) hl, th_meterColor((uint8_t) ((hl * 12) / h), 13), true);
        }
        if(sc->hits[i] > 0)
        {
            point_t p = {x, (int16_t) (top - 3)};
            gfx_drawRect(p, 1, 2, magenta, true);
        }
    }
    /* separation of the two bands */
    point_t sep = {(int16_t) (ISM_SCOPE_X0 + ISMSCAN_N433 + 1), top};
    gfx_drawRect(sep, 1, (uint16_t) h, th_edge, true);
    /* channel tuned */
    point_t c = {(int16_t) (ismChX(sc->cur) - 1), (int16_t) (base + 1)};
    gfx_drawRect(c, 3, 2, sc->dwell ? th_amber : th_text, true);
    /* the usual 433.92 MHz channel */
    int16_t x92 = (int16_t) (ISM_SCOPE_X0 +
                             (433920000u - ISMSCAN_F0) / ISMSCAN_STEP);
    point_t t = {x92, (int16_t) (base + 3)};
    gfx_drawRect(t, 1, 2, th_dim, true);
    th_textL(4, base + 10, FONT_SIZE_5PT, th_dim, "433");
    th_textC((int16_t) (x92 + 1), base + 10, FONT_SIZE_5PT, th_dim, "433.92");
    th_textC((int16_t) (ismChX(ISMSCAN_N433) + 20), base + 10, FONT_SIZE_5PT,
             th_dim, "868");
    th_textR(SCREEN_W - 4, base + 10, FONT_SIZE_5PT, th_dim, "870");

    char s[32];
    int16_t y = BODY_Y + 62;
    if(sc->dwell)
    {
        uint32_t f = ismscan_freq(sc->cur);
        snprintf(s, sizeof(s), "STOP %lu.%03lu  %d dBm", (unsigned long) (f / 1000000u),
                 (unsigned long) ((f % 1000000u) / 1000u), (int) last_state.rssi);
        th_textL(4, y, FONT_SIZE_6PT, th_amber, s);
    }
    else
    {
        snprintf(s, sizeof(s), "SCAN  %u.%u s / sweep", sc->sweepMs / 1000, (sc->sweepMs % 1000) / 100);
        th_textL(4, y, FONT_SIZE_6PT, th_color(), s);
    }

    /* last valid frame */
    y += 11;
    if(snap.n > 0)
        th_textL(4, y, FONT_SIZE_6PT, th_text, snap.e[0].line[0]);
    if(sc->lastValid != 0)
    {
        snprintf(s, sizeof(s), "%lu.%03lu", (unsigned long) (sc->lastValid / 1000000u),
                 (unsigned long) ((sc->lastValid % 1000000u) / 1000u));
        th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, magenta, s);
    }
    th_hint("*:stop, keep last", "MENU 5");
}

/* ------------------------------------------------------------------------
 * Cross-mode history (the last frames, every decoder mixed)
 * --------------------------------------------------------------------- */

/*
 * A picture kept in the flash, looked at again from the history (its entry
 * carries sub = SSTV_HIST_SUB): the reduced copy is built in the decoders'
 * arena, which is free while no decoder runs, and given back as soon as
 * another entry is selected or the card is left.
 */
static sstv_pix_t *histImg = NULL;

#ifdef PLATFORM_RM08
/* The panel draws the picture straight from the flash, row by row, with no
 * buffer for the whole of it (the 40 KB of the arena are not free with the
 * receiver in FM: "Image effacee" while the picture was there, user,
 * 19/12/2026). Reading it takes 0.6 s: done twice -- the panel takes full
 * colour rows from the second frame only -- then left alone as long as the
 * rows stay on the panel. */
static uint8_t  histDrawn = 0;      /* times the picture was drawn         */
static uint32_t histDrawnTick = 0;  /* the entry it belongs to             */
#endif

static void histImgFree(void)
{
    dec_free(histImg);
    histImg = NULL;
    #ifdef PLATFORM_RM08
    histDrawn = 0;
    #endif
}

static const sstv_pix_t *histPicture(void)
{
    if(histImg != NULL) return histImg;
    sstv_pix_t *b = (sstv_pix_t *) dec_alloc(SSTV_VIEW_W * SSTV_VIEW_H * sizeof(sstv_pix_t));
    if(b != NULL)
    {
        if(sstv_shotInto(b)) { histImg = b; return histImg; }
        dec_free(b);
        return NULL;
    }
    /* no room: a decoder holds the arena. When it is the SSTV one, its own
     * buffer does the job. */
    {
        const sstv_view_t *v = sstv_getView();
        if((v != NULL) && (v->pix != NULL) && sstv_shotShow()) return v->pix;
    }
    return NULL;
}

static void drawHistImage(const declog_histItem_t *it, bool newest)
{
    sstv_shot_t s;
    char info[40];
    if(!sstv_shotInfo(&s))
    {
        s.mode[0] = '\0';
        s.srcW = s.srcH = 0;
    }
    snprintf(info, sizeof(info), "%s  %u x %u", (s.mode[0] != '\0') ? s.mode : "SSTV",
             (unsigned) s.srcW, (unsigned) s.srcH);

    /* one picture is kept: only the latest entry still has its picture */
    const char *why = newest ? "Image effacee" : "Remplacee par une plus recente";
    char age[12];
    histAge(it, age, sizeof(age));

    #ifdef PLATFORM_RM08
    if(newest && (s.srcW != 0))
    {
        /* first a frame that says it is loading -- reading the picture
         * takes most of a second and the radio looked frozen (user,
         * 19/12/2026) -- then the rows, sent to the panel as they are read:
         * that frame has put the panel in the picture layout, so they go
         * out in full colour at once and the flash is read a single time */
        bool ok = true;
        if(histDrawn == 0)
            th_textC(SCREEN_W / 2, SCREEN_H / 2, FONT_SIZE_8PT, th_text, "Chargement...");
        else if(histDrawn == 1)
        {
            static sstv_pix_t line[SSTV_VIEW_W];
            for(uint16_t oy = 0; oy < SSTV_VIEW_H; oy++)
            {
                if(!sstv_shotLine(&s, oy, line)) { ok = false; break; }
                gfx_drawRow565((int16_t) oy, line, SSTV_VIEW_W);
            }
        }
        if(ok)
        {
            /* the title has 110 points: the mode goes beside it */
            rdTitle = "IMAGE";
            rm08Dec_t *d = rdBegin(0, false);
            snprintf(d->freq, sizeof(d->freq), "%s", s.mode);
            snprintf(d->status, sizeof(d->status), "%u x %u", (unsigned) s.srcW,
                     (unsigned) s.srcH);
            rdHint(d, age, "EXIT: retour");
            rm08_fbMode = 5;
            if(histDrawn < 2) histDrawn++;
            histDrawnTick = it->e.tick;
            return;
        }
    }
    const sstv_pix_t *pix = NULL;
    #else
    const sstv_pix_t *pix = newest ? histPicture() : NULL;
    #endif

    if(pix == NULL)
    {
        histImgFree();
        gfx_clearScreen();
        th_setColor(th_modeColor(DEC_SSTV));
        th_statusBar("IMAGE SSTV", false);
        th_textC(SCREEN_W / 2, SCREEN_H / 2, FONT_SIZE_6PT, th_alert, why);
        th_hint(age, "EXIT");
        #ifdef PLATFORM_RM08
        {
            rdTitle = "IMAGE SSTV";
            rm08Dec_t *d = rdMessage(why, th_alert, false);
            snprintf(d->status, sizeof(d->status), "%s", info);
            rdHint(d, age, "EXIT");
        }
        #endif
        return;
    }

    point_t o = {0, 0};
#ifdef PLATFORM_RD55
    #ifdef PLATFORM_RM08
    gfx_drawImage565Direct(o, SSTV_VIEW_W, SSTV_VIEW_H, pix, -1);
    {
        rdTitle = "IMAGE SSTV";
        rm08Dec_t *d = rdBegin(0, false);
        snprintf(d->status, sizeof(d->status), "%s", info);
        rdHint(d, age, "EXIT: retour");
        rm08_fbMode = 5;
    }
    #else
    gfx_drawImage332Direct(o, SSTV_VIEW_W, SSTV_VIEW_H, pix, 14, -1);
    th_chip(2, 2, 11, FONT_SIZE_6PT, th_panel, th_color(), info);
    #endif
#else
    gfx_drawImage565(o, SSTV_VIEW_W, SSTV_VIEW_H, pix);
    th_chip(2, 2, 11, FONT_SIZE_6PT, th_panel, th_color(), info);
#endif
}

void _ui_drawHistory(ui_state_t *ui)
{
    uint8_t n = declog_histCount();

    #ifdef PLATFORM_RM08
    /* the picture is on the panel: nothing is drawn again while it stays */
    if(ui->hist_detail && (histDrawn >= 2))
    {
        static declog_histItem_t q;
        if(declog_histAt(ui->hist_sel, &q) && (q.kind == DEC_SSTV) &&
           (q.e.sub == SSTV_HIST_SUB) && (q.e.tick == histDrawnTick) &&
           !gfx_rowDirectStale(SSTV_VIEW_H / 2))
        {
            rm08_fbMode = 5;
            return;
        }
        histDrawn = 0;
    }
    #endif

    gfx_clearScreen();
    th_setColor(th_rgb(120, 180, 255));
    th_statusBar("HISTORIQUE", false);
    #ifdef PLATFORM_RM08
    rdTitle = "HISTORIQUE";
    #endif

    if(n == 0)
    {
        th_textC(SCREEN_W / 2, SCREEN_H / 2, FONT_SIZE_8PT, th_dim, "aucune trame");
        th_hint("", "EXIT");
        #ifdef PLATFORM_RM08
        {
            rm08Dec_t *d = rdBegin(0, false);
            snprintf(d->msg, sizeof(d->msg), "aucune trame");
            d->msgColor = rd565(th_dim);
            rdHint(d, "", "EXIT");
        }
        #endif
        return;
    }
    if(ui->hist_sel >= n) ui->hist_sel = (uint8_t) (n - 1);

    declog_histItem_t it;        /* one entry at a time: no full-list snapshot */

    /* full card of the selected frame */
    if(ui->hist_detail)
    {
        if(!declog_histAt(ui->hist_sel, &it)) return;
        if((it.kind == DEC_SSTV) && (it.e.sub == SSTV_HIST_SUB))
        {
            bool newest = true;
            static declog_histItem_t o;     /* not on the stack of the screen */
            for(uint8_t i = 0; i < ui->hist_sel; i++)
                if(declog_histAt(i, &o) && (o.kind == DEC_SSTV) &&
                   (o.e.sub == SSTV_HIST_SUB)) { newest = false; break; }
            drawHistImage(&it, newest);
            return;
        }
        histImgFree();                  /* another frame selected */
        char l[40], age[8];
        histAge(&it, age, sizeof(age));
        const char *mn = _ui_modeDef(it.kind)->name;
        if(it.e.rssi != 0)
            snprintf(l, sizeof(l), "%s %ddBm %s x%u", mn, (int) it.e.rssi, age, it.e.count);
        else
            snprintf(l, sizeof(l), "%s  %s  x%u", mn, age, it.e.count);
        drawEntryDetail(&it.e, it.kind, l, "EXIT");
        return;
    }

    histImgFree();                      /* back to the list */

    /* list: mode tag (its colour) + the title line, the selection on a band;
     * scrolled so that the selection stays in view (5 rows for 10 items) */
    const uint8_t rows = (uint8_t) ((BODY_BOT - (BODY_Y + 6) - 11) / 12 + 1);
    uint8_t first = (ui->hist_sel >= rows) ? (uint8_t) (ui->hist_sel - rows + 1) : 0;
    int16_t y = BODY_Y + 6;
    for(uint8_t i = first; (i < n) && (y + 11 <= BODY_BOT); i++)
    {
        if(!declog_histAt(i, &it)) break;
        bool sel = (i == ui->hist_sel);
        if(sel)
        {
            point_t r = {2, (int16_t) (y - 9)};
            gfx_drawRect(r, SCREEN_W - 4, 12, th_mix(th_panel, th_color(), 140), true);
        }
        color_t mc = (it.kind == DEC_APRS) ? th_rgb(40, 200, 90) : th_modeColor(it.kind);
        th_textL(5, y, FONT_SIZE_6PT, mc, _ui_modeDef(it.kind)->name);
        th_textL(52, y, FONT_SIZE_6PT, sel ? th_text : th_dim, it.e.line[0]);
        y = (int16_t) (y + 12);
    }

    char foot[28], age[12];
    if(declog_histAt(ui->hist_sel, &it))
    {
        histAge(&it, age, sizeof(age));
        snprintf(foot, sizeof(foot), "%u/%u  %s", ui->hist_sel + 1, n, age);
        th_hint(foot, "ENTER:voir");
    }
    #ifdef PLATFORM_RM08
    {
        /* the panel shows the ten frames at once */
        rm08Dec_t *d = rdBegin(4, false);
        for(uint8_t i = 0; (i < n) && (i < RM08_DEC_ROWS); i++)
        {
            if(!declog_histAt(i, &it)) break;
            color_t mc = (it.kind == DEC_APRS) ? th_rgb(40, 200, 90) : th_modeColor(it.kind);
            d->tagColor[i] = rd565(mc);
            snprintf(d->tag[i], sizeof(d->tag[i]), "%s", _ui_modeDef(it.kind)->name);
            snprintf(d->row[i], sizeof(d->row[i]), "%s", it.e.line[0]);
            d->nrows = (uint8_t) (i + 1);
        }
        d->selRow = ui->hist_sel;
        if(declog_histAt(ui->hist_sel, &it))
        {
            histAge(&it, age, sizeof(age));
            snprintf(foot, sizeof(foot), "%u/%u  %s", ui->hist_sel + 1, n, age);
            rdHint(d, foot, "MENU: voir");
        }
    }
    #endif
}

void _ui_drawDecoder(ui_state_t *ui)
{
    if(snapP == NULL) snapP = (declog_t *) malloc(sizeof(declog_t));
    if(snapP == NULL)
    {
        gfx_clearScreen();
        th_textC(SCREEN_W / 2, SCREEN_H / 2, FONT_SIZE_8PT, th_alert, "memoire pleine");
        return;                         /* tried again at the next redraw */
    }
    declog_get(&snap);
    gfx_clearScreen();
    th_setColor(th_modeColor(ui->dec_kind));

    long long now = getTick();
    if(snap.seq != ui->dec_seq)
    {
        ui->dec_seq = snap.seq;
        ui->dec_scroll = 0;                       /* show the newest entry */
        ui->sarsat_flash_until = now + 1000;
    }
    bool flash = (now < ui->sarsat_flash_until);

    #ifdef PLATFORM_RM08
    if((ui->dec_kind == DEC_SSTV) && !ui->dec_fin)      /* #: frequency entry below */
    #else
    if(ui->dec_kind == DEC_SSTV)
    #endif
    {
        drawSstv(ui);
        return;
    }

    const modeDef_t *m = _ui_modeDef(ui->dec_kind);
    #ifdef PLATFORM_RM08
    rdTitle = m->name;
    #endif

    if(ui->dec_view == 2 && snap.n > 0)
    {
        th_statusBar(m->name, false);
        drawDetail(ui);
        return;
    }

    /* ISM band scan */
    ismscan_t sc;
    hdrFreq = 0;
    if(ui->dec_kind == DEC_ISM)
    {
        ismscan_get(&sc);
        if(sc.active && (ui->dec_view == 0))
        {
            hdrFreq = ismscan_freq(sc.cur);
            drawHeader(m);
            hdrFreq = 0;
            drawIsmScan(ui, &sc);
            return;
        }
    }

    /* frequency entry (#): the digits typed, dashes for the rest */
    char ent[8];
    if(ui->dec_fin)
    {
        char d[6];
        for(uint8_t i = 0; i < 6; i++)
            d[i] = (i < ui->v6_ndigits) ? (char) ('0' + ui->v6_digits[i]) : '-';
        snprintf(ent, sizeof(ent), "%c%c%c.%c%c%c", d[0], d[1], d[2], d[3], d[4], d[5]);
        hdrEntry = ent;
    }
    drawHeader(m);
    hdrEntry = NULL;
    if(ui->dec_fin)
    {
        drawListening();
        th_hint("0-9 MHz.kHz MENU", "EXIT");
        #ifdef PLATFORM_RM08
        rdHint(rdMessage("Frequence MHz.kHz", th_text, false), "0-9   MENU: valider", "EXIT");
        #endif
        return;
    }
    if(snap.noMemory)
    {
        th_textC(SCREEN_W / 2, 74, FONT_SIZE_8PT, th_alert, "Out of memory");
        th_hint(NULL, "EXIT");
        #ifdef PLATFORM_RM08
        rdHint(rdMessage("Memoire insuffisante", th_alert, false), "", "EXIT");
        #endif
        return;
    }
    if(ui->dec_view == 1)
    {
        drawLevel();
        return;
    }
    if(snap.n == 0)
    {
        drawListening();
        static const char *const lIsm[]  = {"*:scan #:freq", "*:scan"};
        static const char *const lChan[] = {"*:chan #:freq", "*:chan"};
        static const char *const lDef[]  = {"#:freq 5:lvl", "#:freq"};
        hintFit(m->descr, (ui->dec_kind == DEC_ISM) ? lIsm :
                          ((ui->dec_kind == DEC_MARINE) || (ui->dec_kind == DEC_ACARS))
                                                       ? lChan : lDef, 2);
        #ifdef PLATFORM_RM08
        {
            rm08Dec_t *d = rdMessage("EN ECOUTE", th_text, true);
            d->live.rms = snap.rms;
            snprintf(d->status, sizeof(d->status), "%s", snap.status);
            rdHint(d, m->descr, ((ui->dec_kind == DEC_ISM) ? lIsm :
                                 ((ui->dec_kind == DEC_MARINE) || (ui->dec_kind == DEC_ACARS))
                                                              ? lChan : lDef)[0]);
        }
        #endif
        return;
    }
    drawList(ui, flash);
}
