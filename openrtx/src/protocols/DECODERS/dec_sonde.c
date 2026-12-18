/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_sonde.c -- radiosonde plug-in, the chain of the Sarsat_UV-K1-5_RP2040
 * project: 4800 Bd demodulator + frame sync for the RS41 (de-whitening, CRC
 * blocks, ECEF position), and the sample-level M10/M20 receiver (header
 * correlation, fixed-rate integration, checksum, GPS + telemetry). One card
 * per sonde (key = serial number), updated every frame.
 */
#include "protocols/DECODERS/dec_mem.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/sonde_demod.h"
#include "protocols/DECODERS/sonde_sync.h"
#include "protocols/DECODERS/sonde_m10.h"

typedef struct
{
    sonde_demod_t  demod;
    sonde_sync_t   sync;
    sonde_m10_rx_t m10;
    dec_dc_t       dc;
    uint32_t       rs41Ok, rs41Bad, m10Hdr, m10Ok, m10Bad, blocks;
}
sonde_state_t;

static sonde_state_t *st     = NULL;
static int16_t       *m10buf = NULL;

static void pushRs41(const sonde_rs41_result_t *r)
{
    declog_entry_t e;
    declog_init(&e, dec_hash("RS41", 4, 0));
    declog_add(&e, DL_TITLE, "RS41");
    if(r->has_position)
    {
        char la[16], lo[16];
        declog_fmtDeg(la, sizeof(la), r->lat_e5);
        declog_fmtDeg(lo, sizeof(lo), r->lon_e5);
        declog_add(&e, DL_POS, "%s %s", la, lo);
        declog_add(&e, DL_ALT, "alt %ld m", (long) r->alt_m);
    }
    else
        declog_add(&e, DL_DIM, "position unknown");
    declog_add(&e, DL_DIM, "%d CRC blocks", r->n_blocks);
    declog_push(&e);
}

static void pushM10(const m10_gps_t *g)
{
    const char *type = (g->type == 0x20) ? "M20" : "M10";
    declog_entry_t e;
    declog_init(&e, g->sn[0] ? dec_hash(g->sn, strlen(g->sn), 0) : dec_hash(type, 3, 0));
    declog_add(&e, DL_TITLE, "%s %s", type, g->sn[0] ? g->sn : "");

    char la[16], lo[16];
    declog_fmtDeg(la, sizeof(la), g->lat_e5);
    declog_fmtDeg(lo, sizeof(lo), g->lon_e5);
    declog_add(&e, DL_POS, "%s %s", la, lo);

    /* one category per line, each in its colour: altitude and climb,
     * horizontal movement, weather, GPS */
    if(g->vh_dms != 0xFFFF)
    {
        int vv = g->vv_dms;
        declog_add(&e, DL_ALT, "alt %ldm  vs %s%d.%dm/s", (long) g->alt_m, (vv < 0) ? "-" : "+",
                   abs(vv) / 10, abs(vv) % 10);
        if(g->heading_deg != 0xFFFF)
            declog_add(&e, DL_MOVE, "hs %u.%um/s  hdg %03u", g->vh_dms / 10, g->vh_dms % 10,
                       g->heading_deg);
        else
            declog_add(&e, DL_MOVE, "hs %u.%u m/s", g->vh_dms / 10, g->vh_dms % 10);
    }
    else
    {
        declog_add(&e, DL_ALT, "alt %ldm", (long) g->alt_m);
        if(g->heading_deg != 0xFFFF) declog_add(&e, DL_MOVE, "hdg %03u", g->heading_deg);
    }

    if((g->temp_c10 != INT16_MIN) || (g->rh_pct != 255))
    {
        char t[12] = "", h[12] = "";
        if(g->temp_c10 != INT16_MIN)
            snprintf(t, sizeof(t), "%s%d.%dC  ", (g->temp_c10 < 0) ? "-" : "",
                     abs(g->temp_c10) / 10, abs(g->temp_c10) % 10);
        if(g->rh_pct != 255) snprintf(h, sizeof(h), "RH %u%%", g->rh_pct);
        declog_add(&e, DL_METEO, "%s%s", t, h);
    }

    if((g->hh != 255) || (g->sats != 255))
    {
        char t[16] = "", s2[12] = "";
        if(g->hh != 255) snprintf(t, sizeof(t), "GPS %02u:%02u:%02u  ", g->hh, g->mm, g->ss);
        if(g->sats != 255) snprintf(s2, sizeof(s2), "%u sats", g->sats);
        declog_add(&e, DL_TIME, "%s%s", t, s2);
    }
    if(g->fixed) declog_add(&e, DL_DIM, "%u bit(s) corrected", (unsigned) g->fixed);
    declog_push(&e);
}

static bool start(uint32_t rate)
{
    st = (sonde_state_t *) dec_alloc(sizeof(sonde_state_t));
    int cap = (int) (M10_RX_MAX_SYMBOLS * (rate / 9600.0f)) + M10_RX_PREROLL +
              M10_RX_OFFSET_FWD + 64;
    m10buf = (int16_t *) dec_alloc((size_t) cap * sizeof(int16_t));
    if((st == NULL) || (m10buf == NULL))
    {
        dec_free(st); st = NULL;
        dec_free(m10buf); m10buf = NULL;
        return false;
    }
    memset(st, 0, sizeof(*st));
    sonde_demod_init(&st->demod, (int) rate, 4800);
    sonde_sync_init(&st->sync);
    sonde_m10_rx_init(&st->m10, (float) rate, m10buf, cap);
    declog_status("RS41 / M10 / M20");
    return true;
}

static void feed(const int16_t *adc, size_t n)
{
    if(st == NULL) return;
    for(size_t i = 0; i < n; i++)
    {
        int32_t s = dec_sample(&st->dc, adc[i]);

        uint8_t bit;
        if(sonde_demod_sample(&st->demod, s, &bit))
        {
            sonde_rs41_result_t r;
            sonde_evt_t ev = sonde_sync_feed(&st->sync, bit, &r);
            if(ev == SONDE_EVT_RS41)
            {
                if(r.n_blocks > 0) { st->rs41Ok++; pushRs41(&r); }
                else                 st->rs41Bad++;
            }
            else if(ev == SONDE_EVT_M10)
                st->m10Hdr++;
        }

        m10_gps_t g;
        if(sonde_m10_rx_sample(&st->m10, s, &g))
        {
            if(g.has_position) { st->m10Ok++; pushM10(&g); }
            else                 st->m10Bad++;
        }
    }

    if((++st->blocks % 10) == 0)
    {
        char s[48];
        snprintf(s, sizeof(s), "RS41 %lu  M10 %lu/%lu",
                 (unsigned long) st->rs41Ok, (unsigned long) st->m10Ok,
                 (unsigned long) (st->m10Ok + st->m10Bad));
        declog_status(s);
    }
}

static void stop(void)
{
    dec_free(st);     st     = NULL;
    dec_free(m10buf); m10buf = NULL;
}

const decoder_t dec_sonde = { "SONDE", 48000, start, feed, stop };   /* M10: 32 kHz decodes nothing, 48 kHz = the reference */
