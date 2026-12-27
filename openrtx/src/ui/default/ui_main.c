/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 project
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Main (VFO / memory) screen, "HUD" style: thin lines and corner brackets,
 * neon cyan / magenta on a dark navy background, anti-aliased fonts with a
 * glow (ui_font.h: Oxanium for the figures, Rajdhani for the text). Same
 * contents as the UV-K5 F4HWN v6 main screen, on the 160x128 display:
 *
 *   top bar  : VFO / MR n tab, mode and bandwidth, keypad lock, battery
 *   state    : RX / TX state, TX frequency when split, power, shift, tone
 *   frequency: big digits with a halo inside corner brackets, MHz, the
 *              channel name in MR
 *   data     : STEP / SQL / offset or bandwidth readouts; in DMR the PTT
 *              destination (talkgroup, private ID or contact), CC and TS,
 *              the caller in the state row and the own ID at the bottom
 *   signal   : S value and dBm, 22 slanted segments cyan -> magenta with a
 *              peak hold, S scale
 *   bottom   : background APRS tag and frames heard, clock
 *   popup    : last APRS frame heard in the background (ui.c _ui_aprsTick)
 */

#ifdef PLATFORM_RD55
#include "core/gps.h"
#include "drivers/NVM/nvmem_RD55.h"
#endif
#include "interfaces/platform.h"
#include "hwconfig.h"
#include "interfaces/cps_io.h"
#include "interfaces/delays.h"
#include <stdio.h>
#include <stdint.h>
#include "ui/ui_default.h"
#include "ui/ui_theme.h"
#include "ui/ui_font.h"
#include "ui/ui_aprs.h"
#include <string.h>
#include "ui/ui_strings.h"
#include "core/utils.h"
#include "core/dcs.h"
#include "ui/utils.h"
#include "rtx/rtx.h"
#include "rtx/aprstx.h"
#include "rtx/decoders.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/decoder.h"
#include "core/afspec.h"
#ifndef CONFIG_NO_DMR
#include "protocols/DMR/dmr_rx.h"
#include "protocols/DMR/ambe.h"
#endif

/* Layout (baselines unless noted) */
/* rows taken by the blank margin (Service -> Marg V): the lower parts of
 * the screen move up more, the spectrum loses a little height */
#define VD          (CONFIG_SCREEN_HEIGHT - SCREEN_H)
#define TOP_H        12     /* top bar height, line at y = TOP_H  */
#define STATE_Y     (23 - VD / 4)
#define FBOX_T      (26 - VD / 4)       /* frequency brackets, top / bottom  */
#define FBOX_B      (62 - VD / 4)
#define FLABEL_Y    (33 - VD / 4)
#define FREQ_Y      (59 - VD / 4)
#define DATA_Y      (76 - VD / 2)
#define SIG_Y       (92 - (3 * VD) / 4)
#define BAR_T       (96 - (3 * VD) / 4) /* bar top                           */
#define BAR_H         9
#define SCALE_Y     (114 - VD)
#define BOTLINE_Y   (116 - VD)
#define BOT_Y       (126 - VD)

#define SEGS         22     /* S1..S9 in half S units, +10..+40  */

/* Palette */
static const color_t c_bg     = {  0,   2,   8, 255};
static const color_t c_cyan   = {  0, 229, 255, 255};
static const color_t c_cyanD  = {  0, 150, 200, 255};
static const color_t c_cyanDD = {  0,  60,  90, 255};
static const color_t c_mag    = {255,  43, 214, 255};
static const color_t c_magD   = { 90,  14,  76, 255};
static const color_t c_white  = {232, 250, 255, 255};
static const color_t c_green  = {  0, 255, 160, 255};
static const color_t c_greenH = {  0,  90,  60, 255};
static const color_t c_amber  = {255, 184,   0, 255};
static const color_t c_red    = {255,  60,  80, 255};
static const color_t c_label  = {150, 195, 225, 255};
static const color_t c_violet = {180, 130, 255, 255};

/* ------------------------------------------------------------------------
 * Drawing helpers
 * --------------------------------------------------------------------- */

static void hline(int16_t x, int16_t y, int16_t w, color_t c)
{
    if(w <= 0) return;
    point_t p = {x, y};
    gfx_drawRect(p, (uint16_t) w, 1, c, true);
}

static void vline(int16_t x, int16_t y, int16_t h, color_t c)
{
    if(h <= 0) return;
    point_t p = {x, y};
    gfx_drawRect(p, 1, (uint16_t) h, c, true);
}

/* Parallelogram leaning right by `sl` pixels over its height */
static void slant(int16_t x, int16_t y, int16_t w, int16_t h, int16_t sl, color_t c,
                  bool fill)
{
    for(int16_t r = 0; r < h; r++)
    {
        int16_t o = (h > 1) ? (int16_t) ((sl * (h - 1 - r)) / (h - 1)) : 0;
        if(fill || (r == 0) || (r == h - 1))
            hline((int16_t) (x + o), (int16_t) (y + r), w, c);
        else
        {
            point_t a = {(int16_t) (x + o), (int16_t) (y + r)};
            point_t b = {(int16_t) (x + o + w - 1), (int16_t) (y + r)};
            gfx_setPixel(a, c);
            gfx_setPixel(b, c);
        }
    }
}

/* HUD corner brackets around a box */
static void brackets(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t arm, color_t c)
{
    hline(x0, y0, arm, c);
    vline(x0, y0, arm, c);
    hline((int16_t) (x1 - arm + 1), y0, arm, c);
    vline(x1, y0, arm, c);
    hline(x0, y1, arm, c);
    vline(x0, (int16_t) (y1 - arm + 1), arm, c);
    hline((int16_t) (x1 - arm + 1), y1, arm, c);
    vline(x1, (int16_t) (y1 - arm + 1), arm, c);
}

static color_t mix(color_t a, color_t b, uint8_t k)
{
    return th_mix(a, b, k);
}

/* ------------------------------------------------------------------------
 * Radio state
 * --------------------------------------------------------------------- */

void _ui_drawMainBackground()
{
}

void _ui_drawStatusBar(const char *title, bool locked)
{
    th_statusBar(title, locked);
}

const char* _ui_getToneEnabledString(bool tone_tx_enable, bool tone_rx_enable,
        bool use_abbreviation)
{
    const char *strings[2][4] = {
        {
            currentLanguage->None,
            currentLanguage->Encode,
            currentLanguage->Decode,
            currentLanguage->Both,
        }, {
            "N",
            "T",
            "R",
            "B"
        }
    };

    uint8_t index = (tone_rx_enable << 1) | (tone_tx_enable);
    return strings[use_abbreviation][index];
}

static bool isTransmitting(void)
{
    return (platform_getPttStatus() || last_state.tone_key) && (last_state.txDisable == false) &&
           (last_state.channel.rx_only == false);
}

/* Background APRS runs on this channel (same rule as threads.c) */
static bool aprsListening(void)
{
    freq_t f = last_state.channel.rx_frequency;
#ifdef PLATFORM_RD55
    return (last_state.settings.aprs_fm_off == 0) &&
           (last_state.channel.mode == OPMODE_FM) && cps_rd55_isAprsFreq(f);
#else
    return (last_state.settings.aprs_fm_off == 0) &&
           (last_state.channel.mode == OPMODE_FM) &&
           (f >= 144000000) && (f <= 148000000);
#endif
}

/* Colour of the band in use: VHF green, UHF violet, elsewhere orange */
static color_t bandColor(void)
{
    freq_t f = isTransmitting() ? last_state.channel.tx_frequency
                                : last_state.channel.rx_frequency;
    if(f < 300000000) return th_rgb( 60, 255, 150);
    if(f < 520000000) return th_rgb(190, 140, 255);
    return th_rgb(255, 160, 60);
}

static void fmtMHz(freq_t f, char *buf, size_t len)
{
    snprintf(buf, len, "%lu.%03lu", (unsigned long) (f / 1000000lu),
             (unsigned long) ((f % 1000000lu) / 1000));
}

/* ------------------------------------------------------------------------
 * Top bar
 * --------------------------------------------------------------------- */

static void drawTop(const char *tab, bool locked)
{
    /* band tinted with the band colour, fading to the right, bright line */
    color_t bc0 = bandColor();
#ifdef CONFIG_FB_RGB332
    /* plain background: the band colour stays on the line below and the tab */
    {
        point_t tp = {0, 0};
        gfx_drawRect(tp, SCREEN_W, TOP_H, c_bg, true);
    }
#else
    th_hgrad(0, 0, SCREEN_W, TOP_H, mix(c_bg, bc0, 75), c_bg);
#endif
    th_hgrad(0, TOP_H, SCREEN_W, 1, bc0, c_cyanDD);
    hline(70, TOP_H, 4, c_mag);

    /* tab: magenta slash then the name in the band colour */
    slant(1, 2, 3, 8, 2, c_mag, true);
    int16_t x = (int16_t) (aa_glow(AA_TXT, 7, 10, bc0, mix(c_bg, bc0, 90), tab, 0) + 6);

    /* mode and bandwidth */
    const char *mode = last_state.channel.am     ? "AM"
                     : last_state.channel.discri ? "DISC" : "FM";
    if(last_state.channel.mode == OPMODE_DECODER) mode = "DEC";
#ifndef CONFIG_NO_DMR
    else if(last_state.channel.mode == OPMODE_DMR)
    {
        /* DMR access mode: DMO plain "DMR" */
        static const char *const dm[4] = {"DMR", "DCDM", "SPLIT", "RPT"};
        mode = dm[last_state.dmr_mode & 0x03];
    }
#endif
    x = (int16_t) (aa_text(AA_TXT, x, 10, c_white, mode) + 3);
    if(last_state.channel.mode == OPMODE_FM)
        x = (int16_t) (aa_text(AA_TINY, x, 10,
                       (last_state.channel.bandwidth == BW_12_5) ? c_amber : c_violet,
                       (last_state.channel.bandwidth == BW_12_5) ? "12.5K" : "25K") + 4);

    /* side key MONITOR: squelch held open */
    if(last_state.monitor)
        x = (int16_t) (aa_text(AA_TINY, x, 10, c_amber, "MON") + 4);

    if(locked)
    {
        /* small padlock */
        point_t b = {(int16_t) (x + 1), 5};
        gfx_drawRect(b, 6, 5, c_amber, true);
        point_t s = {(int16_t) (x + 2), 2};
        gfx_drawRect(s, 4, 4, c_amber, false);
    }

    /* RM-08, a mobile: no supply voltage (its divider stops at 12 V, user
     * 2026-12-18: "enlever l'affichage de la tension") */
    return;
    /* battery: thin outline, 4 segments, voltage or charge before it */
    const int16_t bw = 18, bx = SCREEN_W - bw - 4, by = 3;
    point_t bp = {bx, by};
    gfx_drawRect(bp, bw, 6, c_label, false);
    vline((int16_t) (bx + bw), by + 2, 2, c_label);
    uint8_t charge = last_state.charge;
    uint8_t segs = (uint8_t) ((charge + 12) / 25);
    if(segs > 4) segs = 4;
    color_t bc = (charge <= 20) ? c_red : (charge <= 40) ? c_amber : c_green;
    for(uint8_t i = 0; i < 4; i++)
    {
        point_t s = {(int16_t) (bx + 2 + i * 4), (int16_t) (by + 2)};
        gfx_drawRect(s, 3, 2, (i < segs) ? bc : c_cyanDD, true);
    }
    /* charge always, in the gauge colour; voltage before it (BatTxt) */
    char pc[6];
    snprintf(pc, sizeof(pc), "%u%%", charge);
    int16_t xr = (int16_t) (bx - 3);
    aa_textR(AA_TINY, xr, 10, bc, pc);
    if(!last_state.settings.showBatteryIcon)
    {
        char v[10];
        snprintf(v, sizeof(v), "%u.%uV", last_state.v_bat / 1000, (last_state.v_bat % 1000) / 100);
        xr = (int16_t) (xr - aa_width(AA_TINY, pc) - 3);
        /* the voltage only where it clears the tab, mode and flags */
        int16_t xl = (int16_t) (locked ? x + 8 : x);
        if((xr - (int16_t) aa_width(AA_TINY, v)) > xl)
            aa_textR(AA_TINY, xr, 10, c_label, v);
    }
}

/* VFO tab: "VFO A" / "VFO B" (v6 A/B, ui_v6.c v6_vfoSwap); RM-08: A, B, C */
static const char *vfoTab(void)
{
    #ifdef PLATFORM_RM08
    static char tab[6] = "VFO A";
    tab[4] = (char) ('A' + ((last_state.settings.vfo_sel <= 2) ? last_state.settings.vfo_sel : 0));
    return tab;
    #else
    return last_state.settings.vfo_sel ? "VFO B" : "VFO A";
    #endif
}

void _ui_drawMainTop(ui_state_t * ui_state)
{
    drawTop(vfoTab(), ui_state->input_locked);
}

/* ------------------------------------------------------------------------
 * State row: RX / TX, split frequency, power, shift, tone
 * --------------------------------------------------------------------- */

static void drawState(const char *override, color_t ovColor)
{
    const int16_t x = 3;
    int16_t xs;                             /* end of the state text */
    if(override != NULL)
    {
        slant(x, STATE_Y - 7, 4, 7, 2, ovColor, true);
        xs = (int16_t) aa_text(AA_TXT, x + 8, STATE_Y, ovColor, override);
    }
    else if(isTransmitting())
    {
        slant(x, STATE_Y - 7, 4, 7, 2, c_mag, true);
        xs = (int16_t) aa_glow(AA_TXT, x + 8, STATE_Y, c_mag, c_magD, "TX", 0);
    }
    else if(rtx_rxSquelchOpen())
    {
        slant(x, STATE_Y - 7, 4, 7, 2, c_green, true);
        xs = (int16_t) aa_glow(AA_TXT, x + 8, STATE_Y, c_green, c_greenH, "RX", 0);
    }
    else
    {
        slant(x, STATE_Y - 7, 4, 7, 2, c_cyan, false);
        xs = (int16_t) aa_text(AA_TXT, x + 8, STATE_Y, c_cyan,
                               (last_state.channel.rx_only || last_state.txDisable) ? "RX ONLY" : "STBY");
    }

    /* DMR: the caller (last one heard, dim) takes the split frequency place */
#ifndef CONFIG_NO_DMR
    bool dmr = (override == NULL) && (last_state.channel.mode == OPMODE_DMR);
    dmrBrief_t db = {0};
    if(dmr) dmrrx_brief(&db);
    bool caller = dmr && !isTransmitting() && (db.srcId != 0);
#else
    bool caller = false;
#endif

    /* split: the other frequency, dim */
    freq_t rx = last_state.channel.rx_frequency, tx = last_state.channel.tx_frequency;
    if((override == NULL) && (tx != rx) && !caller)
    {
        char f[16], s[20];
        fmtMHz(isTransmitting() ? rx : tx, f, sizeof(f));
        snprintf(s, sizeof(s), "%s %s", isTransmitting() ? "RX" : "TX", f);
        aa_text(AA_TINY, 44, STATE_Y, c_label, s);
    }

    /* right: power, shift, tone, built right to left */
    int16_t xr = SCREEN_W - 3;
    uint32_t mw = last_state.channel.power;
    const char *pw = (mw >= 4000) ? "H" : (mw >= 2000) ? "M" : "L";
    color_t pc = (mw >= 4000) ? c_red : (mw >= 2000) ? c_amber : c_green;
    xr = (int16_t) (xr - aa_width(AA_TXT, pw));
    aa_text(AA_TXT, xr, STATE_Y, pc, pw);
    xr = (int16_t) (xr - aa_width(AA_TINY, "PWR") - 2);
    aa_text(AA_TINY, xr, STATE_Y, c_label, "PWR");
    xr -= 6;

    if(tx != rx)
    {
        const char *sh = (tx > rx) ? "+" : "-";
        xr = (int16_t) (xr - aa_width(AA_TXT, sh));
        aa_text(AA_TXT, xr, STATE_Y, c_mag, sh);
        xr -= 6;
    }

    if(last_state.channel.mode == OPMODE_FM)
    {
        const fmInfo_t *fm = &last_state.channel.fm;
        char t[20] = "";
        if(fm->txDcs || fm->rxDcs)
            dcs_selName(fm->txDcs ? fm->txDcs : fm->rxDcs, t, sizeof(t));
        else if(fm->txToneEn || fm->rxToneEn)
        {
            uint16_t tn = ctcss_tone[fm->txToneEn ? fm->txTone : fm->rxTone];
            const char *k = (fm->txToneEn && fm->rxToneEn) ? "CT" : fm->txToneEn ? "T" : "R";
            snprintf(t, sizeof(t), "%s %u.%u", k, tn / 10, tn % 10);
        }
        if(t[0] != '\0')
        {
            xr = (int16_t) (xr - aa_width(AA_TXT, t));
            /* keep clear of the split frequency */
            if(xr > ((tx != rx) ? 96 : 40)) aa_text(AA_TXT, xr, STATE_Y, c_amber, t);
        }
    }

#ifndef CONFIG_NO_DMR
    if(caller)
    {
        char s[24];
        int16_t xm = (xs + 6 > 44) ? (int16_t) (xs + 6) : 44;
        snprintf(s, sizeof(s), "%lu", (unsigned long) db.srcId);
        int16_t xe = (int16_t) aa_text(AA_TXT, xm, STATE_Y, db.inCall ? c_green : c_label, s);
        /* then its destination, when there is room */
        snprintf(s, sizeof(s), (db.flco == 3) ? ">%lu" : ">TG%lu", (unsigned long) db.dstId);
        if(xe + 3 + (int16_t) aa_width(AA_TINY, s) < xr - 3)
            aa_text(AA_TINY, (int16_t) (xe + 3), STATE_Y, db.inCall ? c_white : c_label, s);
    }
#else
    (void) caller;
    (void) xs;
#endif
}

/* ------------------------------------------------------------------------
 * Frequency
 * --------------------------------------------------------------------- */

/* Cell width of the digits: the widest digit of the font */
static uint8_t digitCell(aaFontId_t f)
{
    static uint8_t cell[2] = {0, 0};
    uint8_t i = (f == AA_FREQ) ? 0 : 1;
    if(cell[i] == 0)
    {
        char d[2] = {'0', 0};
        for(char c = '0'; c <= '9'; c++)
        {
            d[0] = c;
            uint16_t w = aa_width(f, d);
            if(w > cell[i]) cell[i] = (uint8_t) w;
        }
    }
    return cell[i];
}

static uint16_t fixedWidth(aaFontId_t f, const char *s)
{
    uint16_t w = 0;
    for(; *s; s++)
    {
        if(*s == '.') w += aa_width(f, ".");
        else          w += digitCell(f);
    }
    return w;
}

static void drawFreqBox(const char *label, color_t labelColor)
{
    /* faint scan lines inside the box, then the corner brackets */
    color_t bc = bandColor();
#ifndef CONFIG_FB_RGB332
    /* one byte per pixel: the palette has no tint that faint, the nearest
     * one draws plain stripes behind the frequency (user, 2026-11-18) */
    for(int16_t y = FBOX_T + 3; y < FBOX_B - 1; y += 3)
        hline(8, y, SCREEN_W - 16, mix(c_bg, bc, 22));
#endif
    brackets(2, FBOX_T, SCREEN_W - 3, FBOX_B, 7, mix(c_bg, bc, 210));
    if(label != NULL)
        aa_text(AA_TINY, 7, FLABEL_Y, labelColor, label);
    aa_textR(AA_TINY, SCREEN_W - 7, FLABEL_Y, bc, "MHz");
}

static void drawDigits(const char *main7, const char *small2, color_t c, color_t halo,
                       color_t cs)
{
    uint8_t  cb = digitCell(AA_FREQ), csw = digitCell(AA_FREQS);
    uint16_t w  = (uint16_t) (fixedWidth(AA_FREQ, main7) + 2 + fixedWidth(AA_FREQS, small2));
    int16_t  x  = (int16_t) ((SCREEN_W - w) / 2);
    x = aa_glow(AA_FREQ, x, FREQ_Y, c, halo, main7, cb);
    x += 2;
    aa_glow(AA_FREQS, x, FREQ_Y, cs, mix(c_bg, cs, 90), small2, csw);
}

void _ui_drawFrequency()
{
    freq_t freq = isTransmitting() ? last_state.channel.tx_frequency
                                   : last_state.channel.rx_frequency;
    char main7[12], small2[3];
    fmtMHz(freq, main7, sizeof(main7));
    snprintf(small2, sizeof(small2), "%02lu", (unsigned long) ((freq % 1000lu) / 10));
    if(isTransmitting())
        drawDigits(main7, small2, th_rgb(255, 200, 240), c_magD, c_mag);
    else
    {
        /* digits tinted with the band colour, halo and small digits in it */
        color_t bc = bandColor();
        drawDigits(main7, small2, mix(c_white, bc, 130), mix(c_bg, bc, 120), bc);
    }
}

/* ------------------------------------------------------------------------
 * Data strip: label / value readouts
 * --------------------------------------------------------------------- */

static int16_t readout(int16_t x, const char *label, const char *value, color_t c, bool sep)
{
    x = (int16_t) (aa_text(AA_TINY, x, DATA_Y, c_label, label) + 3);
    x = (int16_t) (aa_text(AA_TXT, x, DATA_Y, c, value) + 5);
    if(sep)
    {
        vline((int16_t) (x - 2), DATA_Y - 8, 9, c_cyanD);
        x += 4;
    }
    return x;
}

#ifndef CONFIG_NO_DMR
/* DMR: what the PTT sends to (contact, talkgroup or private ID) on the
 * left, colour code and timeslot on the right */
static void drawDmrData(void)
{
    char s[24];
    int16_t xr = SCREEN_W - 3;

    /* TS split: receive > transmit */
    if(last_state.dmr_mode == DMR_MODE_SPLIT)
        snprintf(s, sizeof(s), "%u>%u", last_state.dmr_rxts, last_state.dmr_ts);
    else
        snprintf(s, sizeof(s), "%u", last_state.dmr_ts);
    xr = (int16_t) (xr - aa_width(AA_TXT, s));
    aa_text(AA_TXT, xr, DATA_Y, c_cyan, s);
    xr = (int16_t) (xr - aa_width(AA_TINY, "TS") - 3);
    aa_text(AA_TINY, xr, DATA_Y, c_label, "TS");
    xr -= 5;
    vline(xr, DATA_Y - 8, 9, c_cyanD);
    xr -= 5;

    snprintf(s, sizeof(s), "%u", last_state.dmr_cc);
    xr = (int16_t) (xr - aa_width(AA_TXT, s));
    aa_text(AA_TXT, xr, DATA_Y, c_amber, s);
    xr = (int16_t) (xr - aa_width(AA_TINY, "CC") - 3);
    aa_text(AA_TINY, xr, DATA_Y, c_label, "CC");
    xr -= 5;
    vline(xr, DATA_Y - 8, 9, c_cyanD);
    xr -= 4;

    bool priv = last_state.dmr_priv;
    int16_t x = (int16_t) (aa_text(AA_TINY, 3, DATA_Y, c_label, priv ? "PC" : "TG") + 3);
    if(last_state.dmr_ct[0] != '\0')
        snprintf(s, sizeof(s), "%s", last_state.dmr_ct);
    else
        snprintf(s, sizeof(s), "%lu", (unsigned long) last_state.dmr_dst);
    size_t n = strlen(s);
    while((n > 1) && (x + (int16_t) aa_width(AA_TXT, s) > xr)) s[--n] = '\0';
    aa_text(AA_TXT, x, DATA_Y, priv ? c_violet : c_green, s);
}
#endif /* CONFIG_NO_DMR */

static void drawData(void)
{
    char s[20];

    if(last_state.channel.mode == OPMODE_DECODER)
    {
        aa_text(AA_TXT, 4, DATA_Y, c_amber, "DECODER   F2: MODES");
        return;
    }
#ifndef CONFIG_NO_DMR
    if(last_state.channel.mode == OPMODE_DMR)
    {
        drawDmrData();
        return;
    }
#endif

    uint32_t step = freq_steps[v6_stepIdx(&last_state)];   /* 26-30 MHz: their own */
    uint32_t c = (step % 1000) / 10;
    if(c == 0)           snprintf(s, sizeof(s), "%luK", (unsigned long) (step / 1000));
    else if(c % 10 == 0) snprintf(s, sizeof(s), "%lu.%luK", (unsigned long) (step / 1000), (unsigned long) (c / 10));
    else                 snprintf(s, sizeof(s), "%lu.%02luK", (unsigned long) (step / 1000), (unsigned long) c);
    int16_t x = readout(3, "STEP", s, c_amber, true);

    uint8_t sq = last_state.settings.sqlLevel;
    snprintf(s, sizeof(s), "%u", sq);
    x = readout(x, "SQL", s, (sq == 0) ? c_red : rtx_rxSquelchOpen() ? c_green : c_cyan, true);

    freq_t rx = last_state.channel.rx_frequency, tx = last_state.channel.tx_frequency;
    if(tx != rx)
    {
        uint32_t off = (tx > rx) ? (tx - rx) : (rx - tx);
        snprintf(s, sizeof(s), "%c%lu.%03lu", (tx > rx) ? '+' : '-',
                 (unsigned long) (off / 1000000u), (unsigned long) ((off % 1000000u) / 1000u));
        readout(x, "OFS", s, c_mag, false);
    }
    else
        readout(x, "BW", (last_state.channel.bandwidth == BW_12_5) ? "12.5K" : "25K",
                (last_state.channel.bandwidth == BW_12_5) ? c_amber : c_violet, false);
}

void _ui_drawBankChannel()
{
    drawData();
}

void _ui_drawModeInfo(ui_state_t* ui_state)
{
    (void) ui_state;
    drawData();
}

/* ------------------------------------------------------------------------
 * Signal: S value, dBm, slanted segment bar with a peak hold, scale
 * --------------------------------------------------------------------- */

/* cyan, green, yellow, orange, red along the bar */
static color_t segColor(uint8_t i)
{
    return th_heat((uint8_t) (51 + (i * 204u) / (SEGS - 1)));
}

static int16_t segX(uint8_t i)
{
    /* 6.5 px pitch on the whole screen width, less with a side margin */
    return (int16_t) (5 + (i * (SCREEN_W - 17)) / SEGS);
}

/* lit segments: S1..S9 in 3 dB steps (-141..-90), then +10..+40 */
static uint8_t segsOf(int rssi)
{
    uint8_t n = 0;
    for(uint8_t i = 0; i < SEGS; i++)
    {
        int thr = (i < 18) ? (-141 + 3 * i) : (-83 + 10 * (i - 18));
        if(rssi >= thr) n = (uint8_t) (i + 1);
    }
    return n;
}

static void drawBar(uint8_t lit, uint8_t peak, bool tx)
{
    for(uint8_t i = 0; i < SEGS; i++)
    {
        color_t c = tx ? c_mag : segColor(i);
        if(i < lit)
            slant(segX(i), BAR_T, 4, BAR_H, 2, c, true);
        else
            slant(segX(i), BAR_T, 4, BAR_H, 2, mix(c_bg, c, 95), false);
    }
    if(!tx && (peak > lit) && (peak > 0))
        slant(segX((uint8_t) (peak - 1)), BAR_T, 4, BAR_H, 2, c_white, false);
}

/*
 * Audio spectrum (Display -> Spectre) in place of the bar and its scale:
 * 51 bars of ~77 Hz from 0 to 4 kHz, heat colours from the bottom to the
 * top, peak marks, 1..4 kHz ticks. Fed with the squelch open or closed.
 */
#define SPEC_T    (99 - (3 * VD) / 4)   /* under the thin signal bar (y 95..97) */
#define SPEC_H    (16 - VD / 4)
#define SPEC_X     3
#define SPEC_P     3      /* bar pitch, 2 px bar + 1 px gap */

/* Thin segmented signal bar above the spectrum: the 22 segments of the
 * S-meter, 3 px high, unlit ones as a dim base line, peak mark in white */
static void drawThinBar(uint8_t lit, uint8_t peak)
{
    const int16_t y = SPEC_T - 4;
    for(uint8_t i = 0; i < SEGS; i++)
    {
        color_t c = segColor(i);
        int16_t x = segX(i);
        if(i < lit)
            for(int16_t r = 0; r < 3; r++) hline(x, (int16_t) (y + r), 5, c);
        else
            hline(x, (int16_t) (y + 2), 5, mix(c_bg, c, 80));
    }
    if((peak > lit) && (peak > 0))
        for(int16_t r = 0; r < 3; r++) hline(segX((uint8_t) (peak - 1)), (int16_t) (y + r), 5, c_white);
}

static void drawSpectrum(void)
{
    uint8_t  bars[AFSPEC_BARS], peaks[AFSPEC_BARS];
    uint16_t hz;
    afspec_get(bars, peaks, &hz);
    const bool clip = afspec_clipping();    /* the capture saturates: red */

    /* a side margin leaves room for fewer bars: the lowest ones go (below
     * ~300 Hz at most, CTCSS range, filtered out of the audio anyway) */
    int16_t nb = (int16_t) ((SCREEN_W - 2 * SPEC_X) / SPEC_P);
    if(nb > AFSPEC_BARS) nb = AFSPEC_BARS;
    const int16_t skip = (int16_t) (AFSPEC_BARS - nb);
    const int16_t x0   = (int16_t) (SPEC_X - skip * SPEC_P);    /* x of bar 0 */

    const int16_t base = SPEC_T + SPEC_H - 1;
    hline(SPEC_X - 1, (int16_t) (base + 1), (int16_t) (nb * SPEC_P + 1), c_cyanDD);

    /* kHz ticks and labels, behind the bars (bar b is centred on bin 3b + 2,
     * i.e. b + 2/3 bar widths); the last one sits at the right edge */
    const int16_t xEnd = (int16_t) (x0 + AFSPEC_BARS * SPEC_P - 1);
    for(int k = 1; k <= 4; k++)
    {
        int16_t x = (int16_t) (x0 + (SPEC_P * (k * 1000 - 2 * hz / 3)) / hz + 1);
        if(x < SPEC_X) continue;
        char l[4] = {(char) ('0' + k), 'k', 0, 0};
        if(x >= xEnd)
        {
            vline(xEnd, (int16_t) (base - 1), 3, c_cyanD);
            aa_textR(AA_TINY, (int16_t) (xEnd + 1), (int16_t) (SPEC_T + 6), mix(c_bg, c_label, 190), l);
            break;
        }
        vline(x, (int16_t) (base - 1), 3, c_cyanD);
        aa_text(AA_TINY, (int16_t) (x + 2), (int16_t) (SPEC_T + 6), mix(c_bg, c_label, 190), l);
    }

    for(uint8_t b = (uint8_t) skip; b < AFSPEC_BARS; b++)
    {
        int16_t x = (int16_t) (x0 + b * SPEC_P);
        int16_t h = (int16_t) ((bars[b] * SPEC_H + 127) / 255);
        /* the palette stops at orange: red means clipping, on the bars at
         * 3/4 of the height or more */
        const bool hot = clip && ((h * 4) >= (SPEC_H * 3));
        for(int16_t r = 0; r < h; r++)
        {
            color_t c = hot ? c_red : th_heat((uint8_t) ((r * 204) / (SPEC_H - 1)));
            hline(x, (int16_t) (base - r), 2, c);
        }
        int16_t ph = (int16_t) ((peaks[b] * SPEC_H + 127) / 255);
        if(ph > h + 1)
            hline(x, (int16_t) (base - ph + 1), 2, c_white);
    }
}

static void drawSignal(void)
{
    char s[16];

    if(isTransmitting())
    {
        aa_text(AA_TINY, 3, SIG_Y, c_label, "PWR");
        uint32_t mw = last_state.channel.power;
#if defined(RM08_TX_BENCH)
        /* RM-08 first transmissions: low power only, and the APC value on
         * the DAC (0: no power, the calibration was not read) */
        {
            uint8_t radio_rm08TxApc(void);
            snprintf(s, sizeof(s), "%c A%02X", (mw >= 4000) ? 'H' : (mw >= 2000) ? 'M' : 'L',
                     (unsigned) radio_rm08TxApc());
        }
#else
        /* into 50 ohms (user, 2026-12-18): VHF 25 / 10 / 5 W, UHF 22 / 10 /
         * 5 W (radio_RM08.c txApc) */
        if(last_state.channel.tx_frequency < 100000000)
            /* 26-30 MHz, 27 MHz output (radio_RM08.c LOWTX_) */
            snprintf(s, sizeof(s), "%s", (mw >= 4000) ? "7W" : (mw >= 2000) ? "2.5W" : "1W");
        else if(last_state.channel.tx_frequency < 300000000)
            snprintf(s, sizeof(s), "%s", (mw >= 4000) ? "25W" : (mw >= 2000) ? "10W" : "5W");
        else
            snprintf(s, sizeof(s), "%s", (mw >= 4000) ? "22W" : (mw >= 2000) ? "10W" : "5W");
#endif
        aa_glow(AA_VAL, 24, SIG_Y, c_mag, c_magD, s, 0);
        aa_textR(AA_TXT, SCREEN_W - 4, SIG_Y, c_mag, "TRANSMIT");
        uint8_t lit = (mw >= 4000) ? SEGS : (mw >= 2000) ? 14 : 7;
        drawBar(lit, 0, true);
        return;
    }

    /* as on the UV-K5: no signal shown while the squelch is closed */
    static uint8_t   peak  = 0;
    static long long peakT = 0;
    bool open = rtx_rxSquelchOpen();
    int16_t xr = (int16_t) (SCREEN_W - 4 - aa_width(AA_TINY, "dBm"));
    aa_text(AA_TINY, 3, SIG_Y, c_label, "SIG");
    aa_text(AA_TINY, xr, SIG_Y, c_label, "dBm");
    uint8_t lit = 0;

    if(open)
    {
        int rssi = (int) last_state.rssi;
        int sl = 0, over = 0;
        if(rssi >= -93)       { sl = 9; over = rssi + 93; if(over > 40) over = 40; }
        else if(rssi >= -141) sl = (rssi + 147) / 6;

        if(over >= 10) snprintf(s, sizeof(s), "S9+%d", over);
        else           snprintf(s, sizeof(s), "S%d", sl);
        lit = segsOf(rssi);
        color_t sc = (lit > 0) ? segColor((uint8_t) (lit - 1)) : c_cyanD;
        aa_glow(AA_VAL, 22, SIG_Y, sc, mix(c_bg, sc, 80), s, 0);

        int shown = (rssi > -53) ? -53 : rssi;
        snprintf(s, sizeof(s), "%d", shown);
        aa_textR(AA_VAL, (int16_t) (xr - 2), SIG_Y, c_white, s);
    }
    else
    {
        peak = 0;
        aa_text(AA_VAL, 22, SIG_Y, c_cyanD, "--");
        aa_textR(AA_VAL, (int16_t) (xr - 2), SIG_Y, c_cyanD, "---");
    }

    /* peak hold: drops one segment every 300 ms */
    long long now = getTick();
    if(lit >= peak)            { peak = lit; peakT = now; }
    else if(now - peakT > 300) { peak--;     peakT = now; }

    #ifdef PLATFORM_RM08
    /* RM-08: the audio spectrum is in the row of the VFO in use, in the
     * panel under this screen; the S-meter stays here */
    if(false)
    #else
    if((last_state.settings.afspec_off == 0) && (last_state.channel.mode == OPMODE_FM))
    #endif
    {
        drawThinBar(lit, peak);
        drawSpectrum();
        return;
    }
    drawBar(lit, peak, false);

    /* scale under the bar */
    static const char *const marks[] = {"1", "3", "5", "7", "9", "+10", "+40"};
    static const uint8_t pos[] = {0, 4, 8, 12, 16, 18, 21};
    for(int i = 0; i < 7; i++)
    {
        int16_t cx = (int16_t) (segX(pos[i]) + 3);
        color_t c = (pos[i] > 16) ? th_rgb(255, 80, 90) : c_label;
        if(i == 6) aa_textR(AA_TINY, SCREEN_W - 2, SCALE_Y, c, marks[i]);
        else       aa_textC(AA_TINY, cx, SCALE_Y, c, marks[i]);
    }
}

void _ui_drawMainBottom()
{
    drawSignal();
}

/* ------------------------------------------------------------------------
 * Bottom row: background APRS, clock
 * --------------------------------------------------------------------- */

static void drawBottom(const char *hintL, const char *hintR)
{
    th_hgrad(0, BOTLINE_Y, SCREEN_W, 1, c_cyanDD, bandColor());

    if(hintL != NULL)
    {
        aa_text(AA_TINY, 3, BOT_Y, c_amber, hintL);
        if(hintR != NULL) aa_textR(AA_TINY, SCREEN_W - 3, BOT_Y, c_label, hintR);
        return;
    }

#ifndef CONFIG_NO_DMR
    if(last_state.channel.mode == OPMODE_DMR)
    {
        /* own DMR ID, or why the PTT does not transmit */
        static const char *const txE[8] = {"", "NO DMR ID", "RX BUSY", "TX: CHIP SILENT",
                                           "TX TIME-OUT", "NO AMBE CODEC", "NO I2S CLOCK",
                                           "NO REPEATER"};
        dmrBrief_t db;
        dmrrx_brief(&db);
        char s[24];
        uint32_t id = dmr_cfgId(&last_state.settings);
        color_t  c  = c_amber;
        if(ambe_status() != AMBE_OK)
            snprintf(s, sizeof(s), "NO AMBE CODEC");
        else if(id == 0)
            snprintf(s, sizeof(s), "NO DMR ID (CHANNELS)");
        else if(db.rpt == 3)
        {
            snprintf(s, sizeof(s), "WAKING REPEATER");
            c = c_mag;
        }
        else if(db.txState != 0)
        {
            /* microphone level reaching the AMBE encoder */
            snprintf(s, sizeof(s), "TX MIC %u", db.txRms);
            c = c_mag;
        }
        else if(db.txErr != 0)
            snprintf(s, sizeof(s), "%s", txE[(db.txErr < 8) ? db.txErr : 0]);
        else
        {
            snprintf(s, sizeof(s), "ID %lu", (unsigned long) id);
            c = c_label;
        }
        int16_t xe = (int16_t) aa_text(AA_TINY, 3, BOT_Y, c, s);
        /* repeater mode: its timecode locked (an active repeater) or not */
        if(db.rpt == 1 || db.rpt == 2)
            aa_text(AA_TINY, (int16_t) (xe + 6), BOT_Y, (db.rpt == 2) ? c_green : c_cyanD,
                    (db.rpt == 2) ? "RPT SYNC" : "RPT --");
    }
    else if(aprsListening())
#else
    if(aprsListening())
#endif
    {
        declog_entry_t e;
        uint32_t total = 0;
        bool any = (declog_kind() == DEC_APRS) && declog_getTop(&e, &total);

        /* what the decoder sees: busy channel (bright mark), frames with a
         * bad CRC, or "NO DEC" when the capture is not running */
        bool run = false, busy = false;
        uint32_t pkt = 0, bad = 0;
        dec_aprs_stats(&run, &busy, &pkt, &bad);

        char s[24];
        if(!run) snprintf(s, sizeof(s), "APRS NODEC");
        else     snprintf(s, sizeof(s), "APRS %lu", (unsigned long) ((any) ? total : 0));
        slant(2, BOT_Y - 7, 3, 7, 2, busy ? c_mag : mix(c_bg, c_mag, 90), true);
        int16_t xe = aa_text(AA_TINY, 9, BOT_Y, run ? c_mag : c_red, s);

        /* real packets heard with a bad CRC (the capture level and timing
         * are in fmcap_getStats(), kept for diagnostics) */
        if(run && (bad > 0))
        {
            snprintf(s, sizeof(s), "%lu err", (unsigned long) bad);
            aa_text(AA_TINY, (int16_t) (xe + 6), BOT_Y, c_amber, s);
        }
    }

    int16_t xr = SCREEN_W - 3;
#ifdef CONFIG_RTC
    char clk[12];
    datetime_t t = utcToLocalTime(last_state.time, last_state.settings.utc_timezone);
    snprintf(clk, sizeof(clk), "%02d:%02d", t.hour, t.minute);
    aa_textR(AA_TINY, xr, BOT_Y, c_cyan, clk);
    xr = (int16_t) (xr - aa_width(AA_TINY, clk) - 6);
#elif defined(PLATFORM_RD55) && defined(CONFIG_GPS)
    /* GPS, bottom right (no clock on this radio): nothing when it is off,
     * "GPS" in red while it searches, green with the satellites used once it
     * has a fix */
    if(last_state.settings.gps_enabled)
    {
        uint8_t q = last_state.gps_data.fix_quality;
        if((q == FIX_QUALITY_NO_FIX) || (q == FIX_QUALITY_ESTIMATED))
            aa_textR(AA_TINY, SCREEN_W - 3, BOT_Y, c_red, "GPS");
        else
        {
            char g[10];
            snprintf(g, sizeof(g), "GPS %u", last_state.gps_data.satellites_tracked);
            aa_textR(AA_TINY, SCREEN_W - 3, BOT_Y, c_green, g);
        }
        xr = (int16_t) (xr - aa_width(AA_TINY, "GPS 00") - 6);
    }
#endif

    /* beacon on the timer: how long before the next frame goes out */
    uint32_t bcn = 0;
    if((last_state.channel.mode == OPMODE_FM) && aprstx_nextIn(&bcn))
    {
        char b[14];
        snprintf(b, sizeof(b), "BCN %lu:%02lu", (unsigned long) (bcn / 60),
                 (unsigned long) (bcn % 60));
        aa_textR(AA_TINY, xr, BOT_Y, (bcn <= 10) ? c_mag : c_label, b);
    }
}

/* ------------------------------------------------------------------------
 * APRS popup: last frame heard in the background
 * --------------------------------------------------------------------- */

static color_t popColor(uint8_t c)
{
    switch(c)
    {
        case DL_TITLE: return c_cyan;
        case DL_POS:   return c_green;
        case DL_INFO:  return th_rgb(255, 205, 90);
        case DL_WARN:  return c_red;
        case DL_DIM:   return c_label;
        case DL_ALT:   return th_rgb(70, 160, 255);
        case DL_MOVE:  return th_rgb(255, 176, 0);
        case DL_METEO: return th_rgb(255, 70, 170);
        case DL_TIME:  return th_rgb(205, 215, 230);
        default:       return c_white;
    }
}

/* Window shown while the 1750 Hz key transmits its tone (nothing is heard
 * in the speaker) */
static void drawTonePopup(void)
{
    if(!last_state.tone_key || !isTransmitting()) return;

    const int16_t w = 116, h = 44;
    const int16_t x = (int16_t) ((SCREEN_W - w) / 2), y = 42;
    point_t p = {x, y};
    color_t fill = {4, 8, 22, 255};
    gfx_drawRect(p, (uint16_t) w, (uint16_t) h, fill, true);
    th_hgrad(x, y, w, h, th_rgb(60, 30, 0), th_rgb(20, 8, 0));
    brackets(x, y, (int16_t) (x + w - 1), (int16_t) (y + h - 1), 8, c_amber);
    hline((int16_t) (x + 8), y, (int16_t) (w - 16), c_amber);
    hline((int16_t) (x + 8), (int16_t) (y + h - 1), (int16_t) (w - 16), c_amber);

    char t[12];
    snprintf(t, sizeof(t), "%d Hz", 1750 + (int) last_state.settings.tone_trim);
    int16_t tw = (int16_t) aa_width(AA_VAL, t);
    aa_glow(AA_VAL, (int16_t) (x + (w - tw) / 2), (int16_t) (y + 24), c_white,
            mix(c_bg, c_amber, 140), t, 0);
    const char *s2 = "TONE ON AIR";
    int16_t sw = (int16_t) aa_width(AA_TINY, s2);
    aa_text(AA_TINY, (int16_t) (x + (w - sw) / 2), (int16_t) (y + 37), c_amber, s2);
}

static void drawAprsPopup(ui_state_t *ui)
{
    long long now = getTick();
    if((ui->aprs_pop_until == 0) || (now >= ui->aprs_pop_until)) return;
    if(isTransmitting()) return;          /* the TX screen stays visible */

    declog_entry_t e;
    uint32_t total = 0;
    if(declog_kind() == DEC_APRS)
    {
        if(!declog_getTop(&e, &total)) return;
    }
    /* decoded beside another decoder: the frame put aside (the icon of the
     * RM-08 sheet is taken from this drawing) */
    else if(!declog_sideTop(DEC_APRS, &e, &total)) return;

    const int16_t x = 2, y = 25, w = SCREEN_W - 4, h = 89;

    /* panel: near opaque navy over the screen, magenta brackets */
    point_t p = {x, y};
    color_t fill = {4, 8, 22, 255};
    gfx_drawRect(p, (uint16_t) w, (uint16_t) h, fill, true);
#ifdef CONFIG_FB_RGB332
    /* one byte per pixel: the violet of the gradient has no blue left and
     * came out dark red; a navy that the format holds exactly */
    {
        point_t hp = {x, y};
        gfx_drawRect(hp, (uint16_t) w, 26, th_rgb(0, 0, 96), true);
    }
#else
    th_hgrad(x, y, w, 26, th_rgb(40, 8, 52), th_rgb(4, 20, 38));
#endif
    brackets(x, y, (int16_t) (x + w - 1), (int16_t) (y + h - 1), 8, c_mag);
    hline((int16_t) (x + 8), y, (int16_t) (w - 16), c_magD);
    hline((int16_t) (x + 8), (int16_t) (y + h - 1), (int16_t) (w - 16), c_magD);

    /* symbol icon, callsign, frame type */
    color_t ic;
    ui_aprsIcon((int16_t) (x + 5), (int16_t) (y + 3), &e, &ic);

    char call[DECLOG_CHARS + 4], kind[12] = "";
    snprintf(call, sizeof(call), "%s", (e.nlines > 0) ? e.line[0] : "APRS");
    /* the title line is "CALL       KIND": split it */
    char *sp = strchr(call, ' ');
    if(sp != NULL)
    {
        *sp = '\0';
        const char *k = sp + 1;
        while(*k == ' ') k++;
        snprintf(kind, sizeof(kind), "%s", k);
    }
    aa_glow(AA_VAL, (int16_t) (x + 30), (int16_t) (y + 14), c_white, mix(c_bg, ic, 110), call, 0);
    int16_t xk = (int16_t) (x + 30);
    if(kind[0] != '\0')
        xk = (int16_t) (aa_text(AA_TINY, xk, (int16_t) (y + 24), ic, kind) + 5);
    /* the digipeater repeated this frame: what is left of its path */
    if(ui->aprs_digi[0] != '\0')
    {
        char rp[20];
        snprintf(rp, sizeof(rp), "RPT %s", ui->aprs_digi);
        aa_text(AA_TINY, xk, (int16_t) (y + 24), c_green, rp);
    }
    if(e.count > 1)
    {
        char c[8];
        snprintf(c, sizeof(c), "x%u", e.count);
        aa_textR(AA_TXT, (int16_t) (x + w - 6), (int16_t) (y + 14), c_amber, c);
    }
    if(e.rssi != 0)
    {
        /* receiver level of the frame, under the repeat count */
        char r[12];
        snprintf(r, sizeof(r), "%d dBm", (int) e.rssi);
        aa_textR(AA_TINY, (int16_t) (x + w - 6), (int16_t) (y + 24), c_label, r);
    }
    th_hgrad((int16_t) (x + 4), (int16_t) (y + 27), (int16_t) (w - 8), 1, ic, c_bg);

    /* compass rose on the right: bearing of the station and its distance
     * from here (GPS fix, or the Lat/Lon of the APRS menu) */
    int16_t lw = (int16_t) (w - 12);
    if(e.hasGeo)
    {
        th_compass((int16_t) (x + w - 27), (int16_t) (y + 55), 17,
                   e.brg, e.dist_m, c_cyan);
        lw = (int16_t) (w - 62);
    }

    /* details */
    int16_t ly = (int16_t) (y + 39);
    for(uint8_t i = 1; (i < e.nlines) && (ly <= y + h - 12); i++, ly += 11)
    {
        char t[DECLOG_CHARS + 4];
        snprintf(t, sizeof(t), "%s", e.line[i]);
        size_t n = strlen(t);
        while((n > 1) && (aa_width(AA_TXT, t) > (uint16_t) lw))
            t[--n] = '\0';
        aa_text(AA_TXT, (int16_t) (x + 6), ly, popColor(e.color[i]), t);
    }

    /* countdown: slanted segments emptying, and the key hint */
    uint8_t idx = (last_state.settings.aprs_popup < APRS_POP_N) ? last_state.settings.aprs_popup : 0;
    long long full = 1000LL * (aprsPopTimes[idx] ? aprsPopTimes[idx] : 10);
    long long left = ui->aprs_pop_until - now;
    if(left > full) left = full;
    uint8_t n = (uint8_t) ((16 * left + full - 1) / full);
    for(uint8_t i = 0; i < 16; i++)
        slant((int16_t) (x + 6 + i * 5), (int16_t) (y + h - 8), 3, 4, 1,
              (i < n) ? mix(c_mag, c_cyan, (uint8_t) (i * 16)) : c_cyanDD, true);
    aa_textR(AA_TINY, (int16_t) (x + w - 6), (int16_t) (y + h - 3), c_label, "MENU LIST");
}

#ifdef PLATFORM_RM08
#include "drivers/display/display_RM08.h"
#include "rtx/sarsat_rx.h"

/* RM-08: the content of the APRS pop-up, for the full screen sheet of the
 * display driver; false when no pop-up is due */
bool ui_rm08Pop(ui_state_t *ui, rm08Pop_t *o)
{
    long long now = getTick();
    if((ui->aprs_pop_until == 0) || (now >= ui->aprs_pop_until)) return false;
    if(isTransmitting()) return false;

    declog_entry_t e;
    uint32_t total = 0;
    if(declog_kind() == DEC_APRS)
    {
        if(!declog_getTop(&e, &total)) return false;
    }
    /* decoded beside another decoder (kept on a VFO): the frame put aside */
    else if(!declog_sideTop(DEC_APRS, &e, &total)) return false;

    memset(o, 0, sizeof(*o));
    char t[DECLOG_CHARS + 4];
    snprintf(t, sizeof(t), "%s", (e.nlines > 0) ? e.line[0] : "APRS");
    char *sp = strchr(t, ' ');
    if(sp != NULL)
    {
        *sp = '\0';
        const char *k = sp + 1;
        while(*k == ' ') k++;
        snprintf(o->kind, sizeof(o->kind), "%s", k);
    }
    snprintf(o->call, sizeof(o->call), "%s", t);
    o->count  = e.count;
    o->rssi   = e.rssi;
    snprintf(o->digi, sizeof(o->digi), "%s", ui->aprs_digi);
    o->hasGeo = e.hasGeo;
    o->brg    = e.brg;
    o->dist_m = e.dist_m;
    for(uint8_t i = 1; (i < e.nlines) && (o->nlines < RM08_POP_LINES); i++)
    {
        color_t c = popColor(e.color[i] & 0x7F);
        snprintf(o->line[o->nlines], sizeof(o->line[0]), "%s", e.line[i]);
        o->color[o->nlines] = (uint16_t) (((c.r >> 3) << 11) | ((c.g >> 2) << 5) | (c.b >> 3));
        o->nlines++;
    }
    uint8_t idx = (last_state.settings.aprs_popup < APRS_POP_N) ? last_state.settings.aprs_popup : 0;
    long long full = 1000LL * (aprsPopTimes[idx] ? aprsPopTimes[idx] : 10);
    long long left = ui->aprs_pop_until - now;
    if(left > full) left = full;
    o->left = (uint8_t) ((16 * left + full - 1) / full);
    return true;
}

/* RM-08: the sheet of a frame of the decoder kept on a VFO (Display ->
 * DecPop), from the history: the frames of that decoder, newest first, *at
 * the one shown (brought back in the list), *skip its lines scrolled away
 * (a SARSAT report has more lines than the sheet: user, 20/12/2026), kept
 * within the frame. False when there is none. */
static declog_histItem_t dpIt;          /* 250 bytes: not on the stack */

static bool dpFetch(uint8_t kind, uint8_t at)
{
    uint8_t n = declog_histCount();
    for(uint8_t k = 0, j = 0; k < n; k++)
        if(declog_histAt(k, &dpIt) && (dpIt.kind == kind))
        {
            if(j == at) return true;
            j++;
        }
    return false;
}

/* the lines of the frame fetched, empty ones left out. The history keeps 8
 * lines; the newest SARSAT beacon is read in the report of the decoder,
 * which has them all (up to 14) */
#define DP_MAX 15
static const char *dpSrc[DP_MAX];
static uint8_t     dpCol[DP_MAX];
static uint8_t     dpN;

static void dpLines(uint8_t kind, uint8_t at)
{
    dpN = 0;
    if((kind == DEC_SARSAT) && (at == 0) && (dpIt.e.nlines > 0))
    {
        static sarsat_report_t rep;     /* ~450 bytes: not on the stack */
        sarsat_getReport(&rep);
        if((rep.nLines > 0) && (strncmp(dpIt.e.line[0], "ID ", 3) == 0) &&
           (strcmp(dpIt.e.line[0] + 3, rep.hexId) == 0))
        {
            dpSrc[0] = dpIt.e.line[0];
            dpCol[0] = dpIt.e.color[0] & 0x7F;
            dpN = 1;
            for(uint8_t i = 0; (i < rep.nLines) && (i < SARSAT_MAX_LINES) && (dpN < DP_MAX); i++)
            {
                const char *l = rep.lines[i];
                if((l[0] == '\0') || (strncmp(l, "ID ", 3) == 0)) continue;
                dpSrc[dpN] = l;
                dpCol[dpN] = ((strncmp(l, "Lat", 3) == 0) || (strncmp(l, "Lon", 3) == 0) ||
                              (strncmp(l, "Position", 8) == 0)) ? DL_POS : DL_TEXT;
                dpN++;
            }
            return;
        }
    }
    for(uint8_t i = 0; (i < dpIt.e.nlines) && (i < DECLOG_LINES) && (dpN < DP_MAX); i++)
    {
        if(dpIt.e.line[i][0] == '\0') continue;
        dpSrc[dpN] = dpIt.e.line[i];
        dpCol[dpN] = dpIt.e.color[i] & 0x7F;
        dpN++;
    }
}

/* The n-th SARSAT beacon of the history (1 = the latest), for the SARSAT
 * screen browsed with left / right; *total = how many there are. NULL when
 * there is none at that place. The entry stays valid until the next call. */
__attribute__((section(".coldtext"), noinline))
const declog_entry_t *ui_sarHist(uint8_t nth, uint8_t *total)
{
    uint8_t n = declog_histCount(), m = 0;
    for(uint8_t k = 0; k < n; k++)
        if(declog_histAt(k, &dpIt) && (dpIt.kind == DEC_SARSAT)) m++;
    if(total != NULL) *total = m;
    if((nth == 0) || (nth > m)) return NULL;
    return dpFetch(DEC_SARSAT, (uint8_t) (nth - 1)) ? &dpIt.e : NULL;
}

bool ui_rm08DecPop(rm08Pop_t *o, uint8_t kind, const char *name, uint8_t *at, uint8_t *skip,
                    uint8_t left)
{
    uint8_t n = declog_histCount(), m = 0;
    for(uint8_t k = 0; k < n; k++)
        if(declog_histAt(k, &dpIt) && (dpIt.kind == kind)) m++;
    if(m == 0) return false;
    if(*at >= m) { *at = (uint8_t) (m - 1); *skip = 0; }

    uint8_t vis = RM08_POP_LINES, more = 0;
    if(!dpFetch(kind, *at)) return false;
    dpLines(kind, *at);
    vis  = RM08_POP_LINES;          /* landscape: the compass sits beside the lines */
    more = (dpN > vis) ? (uint8_t) (dpN - vis) : 0;
    if(*skip > more) *skip = more;

    memset(o, 0, sizeof(*o));
    o->dec = 1;
    snprintf(o->call, sizeof(o->call), "%s", name);
    /* its place in the list; "+" while lines are left under the sheet */
    snprintf(o->kind, sizeof(o->kind), "%u/%u%s", (unsigned) (*at + 1), (unsigned) m,
             (*skip < more) ? "  +" : "");
    o->count  = dpIt.e.count;
    o->rssi   = dpIt.e.rssi;
    o->hasGeo = dpIt.e.hasGeo;
    o->brg    = dpIt.e.brg;
    o->dist_m = dpIt.e.dist_m;
    for(uint8_t i = *skip; (i < dpN) && (o->nlines < RM08_POP_LINES); i++)
    {
        color_t c = popColor(dpCol[i]);
        snprintf(o->line[o->nlines], sizeof(o->line[0]), "%s", dpSrc[i]);
        o->color[o->nlines] = (uint16_t) (((c.r >> 3) << 11) | ((c.g >> 2) << 5) | (c.b >> 3));
        o->nlines++;
    }
    o->left = left;
    return true;
}
#endif

/* ------------------------------------------------------------------------
 * Screens
 * --------------------------------------------------------------------- */

/*
 * Frequency entry (ui_v6.c): the digits typed so far in amber, dashes for
 * the rest, DDD.DDD then the two small digits that the step rounding fills.
 */
void _ui_drawVFOMiddleInput(ui_state_t* ui_state)
{
    char main7[8], small2[3];
    uint8_t n = ui_state->v6_ndigits;
    char d[6];
    for(uint8_t i = 0; i < 6; i++)
        d[i] = (i < n) ? (char) ('0' + ui_state->v6_digits[i]) : '-';
    snprintf(main7, sizeof(main7), "%c%c%c.%c%c%c", d[0], d[1], d[2], d[3], d[4], d[5]);
    snprintf(small2, sizeof(small2), "--");
    drawFreqBox("FREQ INPUT", c_amber);
    drawDigits(main7, small2, c_amber, th_rgb(90, 56, 0), mix(c_bg, c_amber, 140));

    /* the frequency the radio is tuned to while typing */
    char s[24], f[16];
    fmtMHz(last_state.channel.rx_frequency, f, sizeof(f));
    snprintf(s, sizeof(s), "RX %s", f);
    aa_text(AA_TXT, 4, DATA_Y, c_label, s);
    if(last_state.channel.tx_frequency != last_state.channel.rx_frequency)
    {
        fmtMHz(last_state.channel.tx_frequency, f, sizeof(f));
        snprintf(s, sizeof(s), "TX %s", f);
        aa_textR(AA_TXT, SCREEN_W - 4, DATA_Y, c_label, s);
    }
}

static void drawMain(ui_state_t *ui, bool memMode)
{
    gfx_fillScreen(c_bg);

    char tab[16], label[20];
    if(memMode)
    {
        /* the VFO this memory channel belongs to, then the channel */
        #ifdef PLATFORM_RM08
        snprintf(tab, sizeof(tab), "%c M%u", 'A' + ((last_state.settings.vfo_sel <= 2) ? last_state.settings.vfo_sel : 0),
        #else
        snprintf(tab, sizeof(tab), "%c M%u", last_state.settings.vfo_sel ? 'B' : 'A',
        #endif
                 last_state.channel_index + 1);
        snprintf(label, sizeof(label), "%.16s", last_state.channel.name);
    }
    else
    {
        snprintf(tab, sizeof(tab), "%s", vfoTab());
        snprintf(label, sizeof(label), "%s", isTransmitting() ? "TX FREQ" : "RX FREQ");
    }
    drawTop(tab, ui->input_locked);
    drawState(NULL, c_white);
    drawFreqBox(label, memMode ? c_amber : bandColor());
    #ifdef PLATFORM_RM08
    /* the VFOs are in the panel of the main screen (display_RM08.c) */
    if(false)
    #else
    if(!memMode)
    #endif
    {
        /* the other VFO, left of "MHz": its letter, then its frequency (and
         * DMR), or its memory channel when it was left in MR */
        const channel_t *o = &last_state.vfo_other.ch;
        char s[20];
        if(last_state.vfo_other.mr == 1)
            snprintf(s, sizeof(s), "%c M%u", last_state.settings.vfo_sel ? 'A' : 'B',
                     last_state.vfo_other.chan + 1);
        else
            snprintf(s, sizeof(s), "%c %lu.%04lu%s", last_state.settings.vfo_sel ? 'A' : 'B',
                     (unsigned long) (o->rx_frequency / 1000000lu),
                     (unsigned long) ((o->rx_frequency % 1000000lu) / 100),
                     (o->mode == OPMODE_DMR) ? " D" : "");
        int16_t xr = (int16_t) (SCREEN_W - 7 - aa_width(AA_TINY, "MHz") - 8);
        aa_textR(AA_TINY, xr, FLABEL_Y, c_cyanD, s);
    }
    _ui_drawFrequency();
    drawData();
    drawSignal();
    drawBottom(NULL, NULL);
    drawAprsPopup(ui);
    drawTonePopup();
}

void _ui_drawMainVFO(ui_state_t* ui_state)
{
    drawMain(ui_state, false);
}

void _ui_drawMainVFOInput(ui_state_t* ui_state)
{
    gfx_fillScreen(c_bg);
    drawTop(vfoTab(), ui_state->input_locked);
    drawState("ENTRY", c_amber);
    _ui_drawVFOMiddleInput(ui_state);
    drawSignal();
    drawBottom("0-9  EXIT:DEL", "MENU:OK");
}

void _ui_drawMainMEM(ui_state_t* ui_state)
{
    drawMain(ui_state, true);
}
