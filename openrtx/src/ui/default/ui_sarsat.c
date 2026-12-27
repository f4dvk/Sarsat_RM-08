/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_sarsat.c -- SARSAT 406 MHz beacon receiver screen, in the spirit of the
 * UV-K5 F4HWN v6 "SARSAT-RP" screen of the Sarsat_UV-K1-5_RP2040 project,
 * redrawn in colour for the 160x128 display of the DM-1701.
 *
 *   - text view  : decoded beacon lines (ID, protocol, country, position),
 *                  UP/DOWN scroll, header flashes on a fresh decode
 *   - level view : key 5, audio level telemetry and AF gain tuning (UP/DOWN)
 *   - notice     : SARSAT is a 406 MHz thing, refuse to start off the UHF band
 */
#include "ui/ui_theme.h"
#include "rtx/decoders.h"
#include <stdio.h>
#include <string.h>
#include "interfaces/platform.h"
#include "interfaces/delays.h"
#include "ui/ui_default.h"
#include "ui/ui_strings.h"
#include "rtx/rtx.h"
#include "rtx/sarsat_rx.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/aprs_parse.h"
#include "core/utils.h"
#ifdef PLATFORM_RM08
#include "drivers/display/display_RM08.h"
#endif

/* Header flash duration after a new decode, ms */
#define SARSAT_FLASH_MS   1000

static const uint16_t ROW_H = 10;   /* 6 pt text rows in the body */
#define BODY_FONT FONT_SIZE_6PT
static const uint16_t ROW_L = 12;   /* level view rows (6/8 pt mix) */

static void drawTopBar(const sarsat_report_t *rep, bool flash, const char *title)
{
    (void) rep;
    /* band in the SARSAT colour (amber flash on a new beacon) */
    color_t mc = th_modeColor(DEC_SARSAT);
    color_t fg = flash ? color_black : th_rgb(255, 210, 80);
    if(flash)
    {
        point_t p0 = {0, 0};
        gfx_drawRect(p0, SCREEN_W, layout.top_h, yellow_fab413, true);
    }
    else
        th_hgrad(0, 0, SCREEN_W, layout.top_h, th_mix(th_bg, mc, 110), th_mix(th_bg, mc, 30));
    th_hgrad(0, (int16_t) (layout.top_h - 1), SCREEN_W, 1, mc, th_mix(th_bg, mc, 60));

    /* HUD corner brackets on the band, as on the other mode screens */
    th_brackets(1, 0, SCREEN_W - 2, (int16_t) (layout.top_h - 1), 5,
                flash ? color_black : th_mix(th_bg, mc, 230));

    point_t tp = {layout.horizontal_pad, layout.top_pos.y};
    gfx_print(tp, layout.top_font, TEXT_ALIGN_LEFT, fg, "%s", title);

    /* RSSI of the receiver, dBm, right aligned (x = right margin), when it
     * clears the title (narrower screen with Marg H) */
    rssi_t rssi = last_state.rssi;
    char r[12];
    snprintf(r, sizeof(r), "%ddBm", (int) rssi);
    if(2 * layout.horizontal_pad + gfx_getTextWidth(layout.top_font, title) + 4 +
       gfx_getTextWidth(FONT_SIZE_6PT, r) <= (uint16_t) SCREEN_W)
    {
        point_t rp = {layout.horizontal_pad, layout.top_pos.y};
        gfx_print(rp, FONT_SIZE_6PT, TEXT_ALIGN_RIGHT, flash ? color_black : color_white,
                  "%s", r);
    }
}

static void drawHint(const char *hint)
{
    point_t hp = {0, SCREEN_H - 2};
    color_t mc = th_modeColor(DEC_SARSAT);
    th_hgrad(0, SCREEN_H - 11, SCREEN_W, 1, th_mix(th_bg, mc, 60), mc);
    gfx_print(hp, FONT_SIZE_6PT, TEXT_ALIGN_CENTER, th_dim, "%s", hint);
}

/* Level (meter) bar: `value` of `full` across the given width, segmented. */
static void drawMeter(point_t pos, uint16_t width, uint16_t height,
                      uint32_t value, uint32_t full, color_t fill)
{
    gfx_drawRect(pos, width, height, th_mix(th_bg, fill, 150), false);
    if(full == 0) return;
    uint32_t w = (uint32_t) (width - 2) * value / full;
    if(w > (uint32_t) (width - 2)) w = width - 2;
    if(w > 0)
    {
        point_t in = {pos.x + 1, pos.y + 1};
        gfx_drawRect(in, (uint16_t) w, height - 2, fill, true);
    }
}

static void drawLevelView(const sarsat_report_t *rep)
{
    static const char *const verdict[5] =
    {
        "OK reglage correct",
        "ECRETAGE: baisser gain",
        "polarisation ADC",
        "fort: risque ecretage",
        "trop faible: monter gain",
    };
    const sarsat_level_t *l = &rep->level;
    uint16_t y = layout.top_h + 2;
    point_t p;

    p.x = layout.horizontal_pad; p.y = y + ROW_H;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, color_cyan, "NIVEAU");
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_RIGHT, th_dim, "viser le souffle");
    y += ROW_H + 2;

    /* RMS bar: full scale ~ rms 4800, aim mid-scale on the hiss */
    p.y = y + ROW_L - 2;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, color_white, "rms");
    point_t bar = {layout.horizontal_pad + 22, y + 1};
    color_t fill = (l->verdict == SARSAT_LVL_OK) ? color_green :
                   (l->verdict == SARSAT_LVL_LOW) ? yellow_fab413 : color_red;
    drawMeter(bar, SCREEN_W - bar.x - layout.horizontal_pad - 36, ROW_L - 3,
              l->rms, 4800, fill);
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_RIGHT, color_white, "%u", l->rms);
    y += ROW_L;

    /* peak bar */
    p.y = y + ROW_L - 2;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, color_white, "pk");
    bar.y = y + 1;
    drawMeter(bar, SCREEN_W - bar.x - layout.horizontal_pad - 36, ROW_L - 3,
              l->peak, 32767, color_blue);
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_RIGHT, color_white, "%u", l->peak);
    y += ROW_L + 2;

    p.y = y + ROW_H;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, color_white, "dc %u", l->dc);
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_RIGHT,
              (l->clip_pct > 0) ? color_red : color_white, "clip %u%%", l->clip_pct);
    y += ROW_H;
    p.y = y + ROW_H;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, color_white,
              "adc %u-%u", l->raw_min, l->raw_max);
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_RIGHT, color_white,
              "souffle %u", l->noise_rms);
    y += ROW_H;
    p.y = y + ROW_H;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, color_white,
              "fenetre %u%%", l->quiet_pct);
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_RIGHT, th_dim, "vol. max");
    y += ROW_H + 3;

    /* AF gain of the AT1846S tap, 0..15 */
    p.y = y + ROW_L;
    gfx_print(p, FONT_SIZE_8PT, TEXT_ALIGN_LEFT, yellow_fab413, "Gain %u/15",
              last_state.settings.sarsat_gain);
    bar.x = SCREEN_W / 2 + 10; bar.y = y + 2;
    drawMeter(bar, SCREEN_W - bar.x - layout.horizontal_pad, ROW_L - 3,
              last_state.settings.sarsat_gain, 15, yellow_fab413);
    y += ROW_L + 3;

    p.y = y + ROW_H;
    uint8_t v = l->verdict < 5 ? l->verdict : 0;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_CENTER,
              (v == SARSAT_LVL_OK) ? color_green : (v == SARSAT_LVL_LOW) ? yellow_fab413 : color_red,
              "%s", verdict[v]);

    drawHint("5:texte   ^v:gain   EXIT");
}

static color_t lineColor(const char *s, uint8_t idx)
{
    if(idx == 0)                        return yellow_fab413;   /* 1G LONG ... */
    if(strncmp(s, "ID ", 3) == 0)       return color_white;
    if(strncmp(s, "BCH", 3) == 0)       return color_orange;
    if(strncmp(s, "Lat", 3) == 0)       return color_green;
    if(strncmp(s, "Lon", 3) == 0)       return color_green;
    if(strncmp(s, "base", 4) == 0)      return color_green;
    if(strncmp(s, "Position", 8) == 0)  return color_orange;
    if(strncmp(s, "Country", 7) == 0)   return color_cyan;
    return color_white;
}

static void drawTextView(const sarsat_report_t *rep, ui_state_t *ui_state)
{
    const uint16_t body_top = layout.top_h + 2;
    const uint16_t body_h   = SCREEN_H - 12 - body_top;
    const uint8_t  rows     = (uint8_t) (body_h / ROW_H);

    if(rep->nLines == 0)
    {
        point_t p = {0, body_top + 3 * ROW_H};
        gfx_print(p, FONT_SIZE_8PT, TEXT_ALIGN_CENTER, color_white, "En ecoute 406 MHz");
        p.y += ROW_H + 4;
        gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_CENTER, th_dim,
                  "%lu.%03lu MHz   gain %u",
                  (unsigned long) (last_state.channel.rx_frequency / 1000000),
                  (unsigned long) ((last_state.channel.rx_frequency % 1000000) / 1000),
                  last_state.settings.sarsat_gain);
        p.y += ROW_H + 6;
        /* live hiss meter so the operator sees the tap is alive */
        point_t bar = {layout.horizontal_pad + 30, p.y - ROW_H + 2};
        gfx_print((point_t){layout.horizontal_pad, p.y}, FONT_SIZE_6PT, TEXT_ALIGN_LEFT,
                  th_dim, "rms");
        drawMeter(bar, SCREEN_W - bar.x - layout.horizontal_pad, ROW_H - 2,
                  rep->level.rms, 4800,
                  (rep->level.verdict == SARSAT_LVL_OK) ? color_green : yellow_fab413);
        if(rep->nBchFail > 0 || rep->nNoSync > 0)
        {
            p.y += ROW_H + 4;
            gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_CENTER, th_dim,
                      "salves %lu  sans sync %lu  BCH KO %lu",
                      (unsigned long) (rep->nNoSync + rep->nBchFail),
                      (unsigned long) rep->nNoSync, (unsigned long) rep->nBchFail);
        }
        if(rep->noSecond)
        {
            p.y += ROW_H + 4;
            gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_CENTER, color_red,
                      "2e decodeur saute : memoire");
        }
        drawHint("5:niveau #:freq EXIT");
        return;
    }

    /* clamp the scroll so the last line can reach the bottom row */
    int max_scroll = (int) rep->nLines - rows;
    if(max_scroll < 0) max_scroll = 0;
    if(ui_state->sarsat_scroll > max_scroll) ui_state->sarsat_scroll = (uint8_t) max_scroll;

    point_t p = {layout.horizontal_pad, body_top + ROW_H - 1};
    for(uint8_t r = 0; r < rows; r++)
    {
        uint8_t li = ui_state->sarsat_scroll + r;
        if(li >= rep->nLines) break;
        gfx_print(p, BODY_FONT, TEXT_ALIGN_LEFT, lineColor(rep->lines[li], li),
                  "%s", rep->lines[li]);
        p.y += ROW_H;
    }

    /* scroll indicator at the right edge */
    if(rep->nLines > rows)
    {
        uint16_t track_h = body_h - 2;
        point_t tr = {SCREEN_W - 3, body_top};
        gfx_drawRect(tr, 2, track_h, color_dkgrey, true);
        uint16_t th = track_h * rows / rep->nLines;
        if(th < 4) th = 4;
        uint16_t ty = body_top + (track_h - th) * ui_state->sarsat_scroll / max_scroll;
        point_t th_p = {SCREEN_W - 3, ty};
        gfx_drawRect(th_p, 2, th, color_white, true);
    }

    char hint[48];
    char lv[10] = "";
    if(rep->rssi != 0) sniprintf(lv, sizeof(lv), "%ddBm ", (int) rep->rssi);   /* level of the decoded burst */
    sniprintf(hint, sizeof(hint), "#%lu %s%s%u-%u/%u 5:niv EXIT",
              (unsigned long) rep->nDecoded, rep->repeat ? "rep. " : "", lv,
              ui_state->sarsat_scroll + 1,
              (ui_state->sarsat_scroll + rows > rep->nLines) ? rep->nLines
                                                             : ui_state->sarsat_scroll + rows,
              rep->nLines);
    drawHint(hint);
}

void _ui_drawSarsat(ui_state_t *ui_state)
{
    sarsat_report_t rep;
    sarsat_getReport(&rep);

    long long now = getTick();

    /* fresh decode: jump to the top and flash the header for a second */
    if(rep.seq != ui_state->sarsat_seq)
    {
        ui_state->sarsat_seq = rep.seq;
        ui_state->sarsat_scroll = 0;
        ui_state->sarsat_hist   = 0;        /* a beacon comes in: it is shown */
        ui_state->sarsat_flash_until = now + SARSAT_FLASH_MS;
        if(!rep.repeat)
            ui_state->sarsat_view = 0;
    }
    bool flash = (now < ui_state->sarsat_flash_until);

    #ifdef PLATFORM_RM08
    {
        /* RM-08: this screen is drawn by the display driver, full screen */
        extern volatile uint8_t rm08_fbMode;
        rm08Sar_t sr;
        memset(&sr, 0, sizeof(sr));
        sr.view  = ui_state->sarsat_view;
        sr.flash = flash ? 1 : 0;
        sr.fin   = ui_state->dec_fin ? 1 : 0;
        sr.ndig  = ui_state->v6_ndigits;
        memcpy(sr.dig, ui_state->v6_digits, sizeof(sr.dig));
        sr.gain  = last_state.settings.sarsat_gain;
        /* the knob stops where the last line reaches the bottom of the
         * panel: the driver tells how far (rm08_sarMaxScroll) */
        if(ui_state->sarsat_scroll > rm08_sarMaxScroll)
            ui_state->sarsat_scroll = rm08_sarMaxScroll;
        sr.hist  = ui_state->sarsat_hist;
        sr.scroll = ui_state->sarsat_scroll;
        sr.rxHz  = last_state.channel.rx_frequency;
        sr.rssi  = (int16_t) last_state.rssi;
        {
            /* time of reception and, with a position of the radio (GPS
             * fix), bearing and distance of the beacon shown: the live one,
             * worked out again as the radio moves, or the one of the
             * history, as it was stored (user, 26/12/2026) */
            extern const declog_entry_t *ui_sarHist(uint8_t nth, uint8_t *total);
            const declog_entry_t *he = (sr.hist != 0) ? ui_sarHist(sr.hist, NULL) : NULL;
            uint32_t u = (he != NULL) ? declog_entryUtc(he) : ((rep.nLines > 0) ? rep.utc : 0);
            int32_t  hla, hlo;
            sr.tod = 0xFFFFFFFFu;
            if(u != 0)
                sr.tod = (uint32_t) ((int32_t) u + (int32_t) last_state.settings.utc_timezone * 1800)
                         % 86400u;
            if(he != NULL)
            {
                sr.hasGeo = he->hasGeo;
                sr.brg    = he->brg;
                sr.dist_m = he->dist_m;
            }
            else if((rep.nLines > 0) && rep.hasPosition && declog_herePos(&hla, &hlo))
            {
                uint32_t dm;
                uint16_t brg;
                if(aprs_geo(hla, hlo, rep.latE5, rep.lonE5, &dm, &brg))
                {
                    sr.hasGeo = 1;
                    sr.brg    = brg;
                    sr.dist_m = dm;
                }
            }
        }
        rm08_sarSet(&sr);
        rm08_fbMode = 3;
    }
    #endif

    gfx_clearScreen();

    /* frequency entry (#): the digits typed, dashes for the rest */
    if(ui_state->dec_fin)
    {
        char d[6], ent[16];
        for(uint8_t i = 0; i < 6; i++)
            d[i] = (i < ui_state->v6_ndigits) ? (char) ('0' + ui_state->v6_digits[i]) : '-';
        sniprintf(ent, sizeof(ent), "FREQ %c%c%c.%c%c%c", d[0], d[1], d[2], d[3], d[4], d[5]);
        drawTopBar(&rep, false, ent);
        point_t p = {0, SCREEN_H / 2};
        gfx_print(p, FONT_SIZE_8PT, TEXT_ALIGN_CENTER, color_white, "Frequence MHz.kHz");
        p.y += ROW_H + 4;
        gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_CENTER, th_dim, "400.000 - 480.000");
        drawHint("0-9  MENU:valider  EXIT");
        return;
    }

    /* the title tells the frequency when it is not the usual 406.025 */
    char title[16] = "SARSAT 406";
    uint32_t khz = (uint32_t) (last_state.channel.rx_frequency / 1000);
    if(khz != 406025)
        sniprintf(title, sizeof(title), "SAR %lu.%03lu", (unsigned long) (khz / 1000),
                  (unsigned long) (khz % 1000));
    drawTopBar(&rep, flash, title);

    if(rep.noMemory)
    {
        point_t p = {0, SCREEN_H / 2};
        gfx_print(p, FONT_SIZE_8PT, TEXT_ALIGN_CENTER, color_red, "Memoire insuffisante");
        drawHint("EXIT:quitter");
        return;
    }
    if(!rep.active)
    {
        point_t p = {0, SCREEN_H / 2};
        gfx_print(p, FONT_SIZE_8PT, TEXT_ALIGN_CENTER, yellow_fab413, "Demarrage capture...");
        drawHint("EXIT:quitter");
        return;
    }

    if(ui_state->sarsat_view == 1)
        drawLevelView(&rep);
    else
        drawTextView(&rep, ui_state);
}

void _ui_drawSarsatNoUhf(void)
{
    gfx_clearScreen();
    point_t p0 = {0, 0};
    gfx_drawRect(p0, SCREEN_W, layout.top_h, color_dkgrey, true);
    point_t tp = {layout.horizontal_pad, layout.top_pos.y};
    gfx_print(tp, layout.top_font, TEXT_ALIGN_LEFT, yellow_fab413, "SARSAT 406");

    point_t p = {0, layout.top_h + 3 * ROW_L};
    gfx_print(p, FONT_SIZE_8PT, TEXT_ALIGN_CENTER, color_red, "UHF seulement");
    p.y += ROW_L + 6;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_CENTER, color_white, "les balises sont a 406 MHz:");
    p.y += ROW_H + 2;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_CENTER, color_white, "regler le VFO d'abord");
    p.y += ROW_L + 4;
    gfx_print(p, FONT_SIZE_6PT, TEXT_ALIGN_CENTER, th_dim, "ex. 406.025 MHz");
    drawHint("une touche pour revenir");
}
