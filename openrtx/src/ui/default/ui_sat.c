/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_sat.c -- RM-08: the amateur satellites (Modes -> Satellites).
 *
 * The table comes from the phone application (tab Satellites): elements of
 * CelesTrak, frequencies of SatNOGS, chosen and edited there, sent over
 * Bluetooth (core/sattable.h). The station is where the GPS says, else the
 * Lat / Lon of the APRS menu; the time is the one of the GPS, or of the
 * phone (sent by the application at each connection).
 *
 * The list: every satellite with its next pass, those in view first, then
 * by time of rise (local time, Display -> Fuseau), with the highest
 * elevation of the pass. The passes are searched a few positions at each
 * tick (core/satorbit.h), the screen keeps its pace.
 *
 * One satellite (MENU on the list): its pass on a sky plot with the
 * satellite on it, azimuth, elevation and range, and the radio follows it:
 * the receiver on the downlink corrected for the Doppler shift, the
 * transmitter (PTT) on the uplink corrected so that the satellite hears it
 * on its frequency, with its CTCSS. The frequencies move by steps of
 * RETUNE_HZ, the chip only retuned (radio_rm08SatFine), never while
 * transmitting. The channel in use is given back on leaving, and it is the
 * one saved meanwhile (state.sat_prev).
 *
 * The level of the receiver (user, 2026-12-07: not as on the VFO screen): a
 * column right of the plot, on the scale of the S-meter, in grey while the
 * squelch is closed (the noise: a satellite under it shows), in colour when
 * it opens with the peak of the last seconds, and while transmitting the
 * drive of the power amplifier with the level L / M / H (the radio has no
 * power detector); and on the plot, the points of the pass where the
 * satellite was heard, in the colour of their level.
 *
 * Keys, list: up / down (knob) choose, MENU follow, EXIT leave. One
 * satellite: up / down its other transmitter; left / right a correction of
 * the receive frequency by 250 Hz, 0 back to none; 1 Doppler on / off; EXIT
 * back to the list.
 */
#ifdef PLATFORM_RM08

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "ui/ui_default.h"
#include "core/state.h"
#include "core/input.h"
#include "core/cps.h"
#include "core/gps.h"
#include "core/graphics.h"
#include "core/satorbit.h"
#include "core/sattable.h"
#include "interfaces/delays.h"
#include "interfaces/platform.h"
#include "interfaces/keyboard.h"
#include "rtx/rtx.h"
#include "drivers/display/display_RM08.h"
#include "protocols/DECODERS/declog.h"
#include "rtx/decoders.h"
#include "protocols/DECODERS/decoder.h"
#include "overlay_RM08.h"

extern volatile uint8_t rm08_fbMode;
extern void    radio_rm08SatFine(bool on);
extern uint8_t radio_rm08TxApc(void);

#define SPAN_S      (36.0 * 3600.0)     /* passes looked for, ahead          */
#define WORK_MS     12                  /* pass search at each tick          */
#define RETUNE_HZ   250                 /* the Doppler step that retunes     */
#define CORR_STEP   250
#define CORR_MAX    20000
#define C_SATACC    0x5D7F              /* accent of the screen: light blue  */
#define HEARD_MS    3000                /* a point of the heard trail        */
#define PEAK_HOLD   2000                /* the peak stays, then goes down    */
#define PEAK_FALL   150                 /*   a segment every PEAK_FALL ms    */
#define DBM_MS      400                 /* the figures, not faster           */

typedef struct
{
    satt_head_t h;
    sat_pass_t  p;
    int8_t      init;                   /* sat_init(): SAT_OK or an error    */
}
item_t;

static item_t   *items    = NULL;
static uint8_t   nItems   = 0;
static uint32_t  itemsGen = 0;
static uint32_t  made     = 0;
static uint8_t   order[SATT_MAX];
static uint8_t   cursor   = 0;          /* in order[]                        */
static uint8_t   scroll   = 0;
static uint32_t  selNorad = 0;
static uint8_t   rr       = 0;          /* the item the search works on      */
static uint8_t   workIdx  = 0xFF;
static sat_sgp4_t work;
static bool      fromMenu = false;
static bool      isOpen   = false;
static bool      ovReady  = false;      /* SGP4 and the plot in the RAM area */

/* the station */
static sat_obs_t obs;
static bool      obsOk  = false;
static bool      obsGps = false;
static int32_t   obsLat = 0, obsLon = 0;    /* 1e-5 degrees */
static long long obsAt  = -100000;

/* one satellite followed */
static bool       tracking = false;
static uint8_t    trIdx;
static sat_sgp4_t trS;
static int8_t     trInit;
static satt_tx_t  trTx[SATT_TX];
static uint8_t    trNtx, trSel;
/*
 * Decoder under the satellite: the pass is followed as usual (Doppler, fine
 * steps), and the decoder of the transmitter chosen runs at the same time,
 * its view in place of the sky plot -- the band at the top keeps the name of
 * the satellite and the frequency corrected, the rest of the landscape
 * screen belongs to the decoder (user, 19/12/2026). It needs the orbit code
 * in the flash, out of the RAM area the decoders share (overlay_RM08.h).
 */
static uint8_t    decOn = 0;        /* 1: the decoder has the screen        */
static int32_t    corrHz  = 0;
static bool       doppler = true;
static bool       canTx   = false;
static sat_look_t trLook;
static bool       trLookOk = false;
static uint32_t   wantRx, wantTx;
static uint8_t    npts;
static int16_t    ptAz[RM08_SAT_PTS];
static int8_t     ptEl[RM08_SAT_PTS];
static double     ptAos = 0, ptLos = 0;

/* the level: where the satellite was heard on this pass (hAos), the peak */
static uint8_t    hN = 0, hMax = 0;
static int16_t    hAz[RM08_SAT_HEARD];
static int8_t     hEl[RM08_SAT_HEARD];
static uint8_t    hLv[RM08_SAT_HEARD];
static uint16_t   hEvery = 1;           /* a point every HEARD_MS * hEvery   */
static long long  hAt    = 0;
static double     hAos   = 0;
static uint8_t    pk     = 0;
static long long  pkAt   = 0;
static char       shownRead[8], shownDbm[10];
static long long  shownAt = 0;

static rm08SatScr_t scr;

/* ------------------------------------------------------------------ */

static double nowUtc(void)
{
    uint64_t ms = declog_utcNowMs();
    return (ms == 0) ? 0.0 : (double) ms / 1000.0;
}

static bool gpsFix(void)
{
    uint8_t q = state.gps_data.fix_quality;
    return state.settings.gps_enabled && (q != FIX_QUALITY_NO_FIX) && (q != FIX_QUALITY_ESTIMATED) &&
           ((state.gps_data.latitude != 0) || (state.gps_data.longitude != 0));
}

static void passesRestart(double now)
{
    for(uint8_t i = 0; i < nItems; i++)
        if(items[i].init == SAT_OK) sat_passStart(&items[i].p, now, SPAN_S);
    ptAos = ptLos = 0;
    npts  = 0;
}

/* where the station is, looked at every 10 s: the passes again when it
 * moved by about 2 km */
static void obsUpdate(double now)
{
    long long t = getTick();
    if((t - obsAt) < 10000) return;
    obsAt = t;
    int32_t la, lo;
    if(!declog_herePos(&la, &lo))
    {
        obsOk = false;
        return;
    }
    bool gps = gpsFix();
    int32_t d = abs(la - obsLat) + abs(lo - obsLon);
    if(obsOk && (d < 2000)) { obsGps = gps; return; }
    double alt = gps ? (double) state.gps_data.altitude : 0.0;
    sat_obsSet(&obs, la / 1e5, lo / 1e5, alt);
    obsLat = la;
    obsLon = lo;
    obsGps = gps;
    obsOk  = true;
    if(now > 0.0) passesRestart(now);
}

static void trackStop(bool *sync_rtx);

/* the table, again when the application sent another one (the satellite
 * followed is left first: its number in the table may have changed) */
static void load(double now, bool *sync_rtx)
{
    uint32_t g = satt_gen();
    if((items != NULL) && (g == itemsGen)) return;
    if(tracking) trackStop(sync_rtx);
    itemsGen = g;
    free(items);
    items   = NULL;
    nItems  = 0;
    workIdx = 0xFF;
    rr      = 0;
    uint8_t n = satt_count(&made);
    if(n == 0) return;
    items = calloc(n, sizeof(item_t));
    if(items == NULL) return;
    for(uint8_t i = 0; i < n; i++)
    {
        item_t *it = &items[i];
        if(!satt_head(i, &it->h)) { it->init = SAT_E_ELEM; continue; }
        it->init = (int8_t) sat_init(&work, &it->h.el);
        if((it->init == SAT_OK) && (now > 0.0)) sat_passStart(&it->p, now, SPAN_S);
        else it->p.state = SAT_PS_START;
    }
    nItems = n;
}

static bool needWork(item_t *it, double now)
{
    if(it->init != SAT_OK) return false;
    sat_pass_t *p = &it->p;
    if((p->state == SAT_PS_DONE) && (now > p->los))
    {
        sat_passStart(p, now, SPAN_S);
        return true;
    }
    if((p->state == SAT_PS_NONE) && (now > p->from + 1800.0))
    {
        sat_passStart(p, now, SPAN_S);
        return true;
    }
    if((p->state == SAT_PS_START) && (p->from == 0.0))
    {
        sat_passStart(p, now, SPAN_S);
        return true;
    }
    return p->state < SAT_PS_DONE;
}

/* the passes, a few positions at a time */
static void search(double now)
{
    if(!obsOk || (now <= 0.0) || (nItems == 0)) return;
    long long t0 = getTick();
    uint8_t idle = 0;
    while((idle < nItems) && ((getTick() - t0) < WORK_MS))
    {
        if(rr >= nItems) rr = 0;
        item_t *it = &items[rr];
        if(!needWork(it, now))
        {
            rr = (uint8_t) ((rr + 1) % nItems);
            idle++;
            continue;
        }
        idle = 0;
        if(workIdx != rr)
        {
            (void) sat_init(&work, &it->h.el);
            workIdx = rr;
        }
        if(sat_passStep(&it->p, &work, &obs, 3)) rr = (uint8_t) ((rr + 1) % nItems);
    }
}

/* the list order: in view by set, then by rise, then the others */
static uint32_t sortKey(const item_t *it, double now)
{
    const sat_pass_t *p = &it->p;
    if(it->init != SAT_OK) return 0xF0000000u;
    if(p->state == SAT_PS_DONE)
    {
        if((p->aos <= now) && (now < p->los)) return (uint32_t) (p->los - now);
        double d = p->aos - now;
        return 0x10000000u + (uint32_t) ((d > 0.0) ? d : 0.0);
    }
    if(p->state == SAT_PS_NONE) return 0xD0000000u;
    if(p->state == SAT_PS_ERR)  return 0xE0000000u;
    return 0xC0000000u;
}

static void sortItems(double now)
{
    static uint32_t key[SATT_MAX];
    for(uint8_t i = 0; i < nItems; i++)
    {
        order[i] = i;
        key[i]   = sortKey(&items[i], now);
    }
    for(uint8_t i = 1; i < nItems; i++)
    {
        uint8_t  o = order[i];
        uint32_t k = key[i];
        int8_t   j = (int8_t) (i - 1);
        while((j >= 0) && (key[j] > k))
        {
            key[j + 1]   = key[j];
            order[j + 1] = order[j];
            j--;
        }
        key[j + 1]   = k;
        order[j + 1] = o;
    }
    /* the cursor stays on the same satellite */
    for(uint8_t i = 0; i < nItems; i++)
        if(items[order[i]].h.norad == selNorad) { cursor = i; break; }
    if(cursor >= nItems) cursor = 0;
    if(nItems > 0) selNorad = items[order[cursor]].h.norad;
}

/* ------------------------------------------------------------------ */
/* following one satellite                                             */

static bool txBand(uint32_t hz)
{
    return ((hz >= 136000000u) && (hz <= 174000000u)) || ((hz >= 400000000u) && (hz <= 520000000u));
}

static bool rxBand(uint32_t hz)
{
    return (hz >= 108000000u) && (hz <= 660000000u);
}

static uint8_t ctcssIndex(uint16_t dhz)
{
    uint8_t best = 0;
    int32_t bd   = 100000;
    for(uint8_t i = 0; i < CTCSS_FREQ_NUM; i++)
    {
        int32_t d = abs((int32_t) ctcss_tone[i] - (int32_t) dhz);
        if(d < bd) { bd = d; best = i; }
    }
    return best;
}

/* the frequencies for now, to 10 Hz */
static void dopplerNow(void)
{
    const satt_tx_t *t = &trTx[trSel];
    double rate = (doppler && trLookOk) ? trLook.rateKmS : 0.0;
    int32_t rx = (t->downHz != 0) ? (int32_t) sat_dopplerRx(t->downHz, rate) + corrHz : 0;
    wantRx = (uint32_t) (((rx + 5) / 10) * 10);
    wantTx = (t->upHz != 0) ? ((sat_dopplerTx(t->upHz, rate) + 5u) / 10u) * 10u : 0;
}

/* segments lit on the scale of the S-meter of the VFO screen: S1 to S9 in
 * half S units from -141 dBm, 3 dB a segment, S9 = -93 dBm at the 17th,
 * then S9 +10, +20, +30, +40 */
static uint8_t segsOf(int32_t dbm)
{
    uint8_t n = 0;
    for(uint8_t i = 0; i < RM08_SAT_SEGS; i++)
    {
        int32_t thr = (i < 18) ? (-141 + 3 * i) : (-83 + 10 * (i - 18));
        if(dbm >= thr) n = (uint8_t) (i + 1);
    }
    return n;
}

/* "S7", "S9+20" */
static void sReading(int32_t dbm, char *o, size_t n)
{
    if(dbm >= -83)
    {
        int32_t over = ((dbm + 93) / 10) * 10;
        snprintf(o, n, "S9+%ld", (long) ((over > 60) ? 60 : over));
        return;
    }
    int32_t s = (dbm + 141 + 6 * 1000) / 6 - 1000 + 1;     /* S1 at -141 dBm */
    if(s < 0) s = 0;
    if(s > 9) s = 9;
    snprintf(o, n, "S%ld", (long) s);
}

static void heardClear(void)
{
    hN     = 0;
    hMax   = 0;
    hEvery = 1;
    hAt    = getTick();
}

/* at each tick: the highest level heard, kept every HEARD_MS with the
 * position of the satellite; when the trail is full, a point out of two
 * goes (the stronger stays) and the pace halves */
static void heardTick(void)
{
    bool heard = trLookOk && (trLook.elDeg >= 0.0) && rtx_rxSquelchOpen() &&
                 !platform_getPttStatus();
    if(heard)
    {
        uint8_t l = segsOf(state.rssi);
        if(l == 0) l = 1;
        if(l > hMax) hMax = l;
    }
    long long t = getTick();
    if((t - hAt) < (long long) HEARD_MS * hEvery) return;
    hAt = t;
    if((hMax == 0) || !trLookOk) { hMax = 0; return; }
    if(hN >= RM08_SAT_HEARD)
    {
        for(uint8_t i = 0; i < RM08_SAT_HEARD / 2; i++)
        {
            uint8_t k = (uint8_t) (2 * i + ((hLv[2 * i + 1] > hLv[2 * i]) ? 1 : 0));
            hAz[i] = hAz[k];
            hEl[i] = hEl[k];
            hLv[i] = hLv[k];
        }
        hN = RM08_SAT_HEARD / 2;
        if(hEvery < 0x4000) hEvery = (uint16_t) (hEvery * 2);
    }
    hAz[hN] = (int16_t) (trLook.azDeg + 0.5);
    hEl[hN] = (int8_t) ((trLook.elDeg < 0.0) ? 0 : (trLook.elDeg + 0.5));
    hLv[hN] = hMax;
    hN++;
    hMax = 0;
}

/* the column of the level: segments now, the peak, and the figures (not
 * faster than DBM_MS, they would flicker) */
static void levelNow(void)
{
    long long t   = getTick();
    uint8_t   apc = radio_rm08TxApc();
    bool      tx  = (last_state.rtxStatus == RTX_TX) || (apc != 0);
    bool      on  = state.sat_on && tracking;
    bool      sql = rtx_rxSquelchOpen();
    int32_t   dbm = last_state.rssi;
    uint8_t   lit = segsOf(dbm);
    scr.rx  = !on ? 0 : (tx ? 3 : (sql ? 2 : 1));
    /* transmitting: the drive of the power amplifier (no power detector in
     * the radio), the full column at the largest value of the DAC (255):
     * how far the high power is from it shows (user, 2026-12-08) */
    if(scr.rx == 3) scr.lit = (uint8_t) (((uint32_t) apc * RM08_SAT_SEGS + 127u) / 255u);
    else            scr.lit = (scr.rx != 0) ? lit : 0;
    if(scr.rx != 2) pk = 0;
    else if(lit >= pk) { pk = lit; pkAt = t; }
    else if((t - pkAt) >= PEAK_HOLD) { pk--; pkAt = t - PEAK_HOLD + PEAK_FALL; }
    scr.peak = (pk > lit) ? pk : 0;
    if(((t - shownAt) >= DBM_MS) || (scr.rx == 0) || (scr.rx == 3) ||
       ((shownRead[0] == 'T') != (scr.rx == 3)))
    {
        shownAt = t;
        if(scr.rx == 0)      { shownRead[0] = '\0'; shownDbm[0] = '\0'; }
        else if(scr.rx == 3)
        {
            uint32_t p = state.channel.power;
            snprintf(shownRead, sizeof(shownRead), "TX");
            /* the power level (the column shows the drive) */
            if(apc == 0) snprintf(shownDbm, sizeof(shownDbm), "PWR --");
            else         snprintf(shownDbm, sizeof(shownDbm), "PWR %c",
                                  (p >= 4000) ? 'H' : ((p >= 2000) ? 'M' : 'L'));
        }
        else
        {
            sReading(dbm, shownRead, sizeof(shownRead));
            snprintf(shownDbm, sizeof(shownDbm), "%ld dBm", (long) dbm);
        }
    }
    memcpy(scr.sRead, shownRead, sizeof(scr.sRead));
    memcpy(scr.dbm, shownDbm, sizeof(scr.dbm));
    scr.nheard = hN;
    memcpy(scr.hAz, hAz, sizeof(hAz));
    memcpy(scr.hEl, hEl, sizeof(hEl));
    memcpy(scr.hLv, hLv, sizeof(hLv));
}

/* the channel for the transmitter chosen */
static void applyTx(bool *sync_rtx)
{
    const satt_tx_t *t = &trTx[trSel];
    dopplerNow();
    canTx = (t->upHz != 0) && txBand(wantTx);
    channel_t *c = &state.channel;
    c->mode         = decOn ? OPMODE_DECODER : OPMODE_FM;
    c->am           = 0;
    c->discri       = 0;
    c->bandwidth    = (t->flags & SATT_F_NARROW) ? BW_12_5 : BW_25;
    c->rx_only      = canTx ? 0 : 1;
    c->rx_frequency = wantRx;
    c->tx_frequency = canTx ? wantTx : wantRx;
    c->fm.rxToneEn  = 0;
    c->fm.rxDcs     = 0;
    c->fm.txDcs     = 0;
    c->fm.txToneEn  = (canTx && (t->ctcss != 0)) ? 1 : 0;
    c->fm.txTone    = (t->ctcss != 0) ? ctcssIndex(t->ctcss) : 0;
    state.txDisable = !canTx;
    *sync_rtx       = true;
}

/*
 * The decoder of the transmitter chosen: the one the application put in the
 * table (SATT_F_DEC), or, with an older table, the one its mode calls for.
 * 0xFF: nothing to decode on this transmitter.
 */
static void toFm(bool *sync_rtx);           /* defined below */

static uint16_t decBaud = 0;        /* rate asked of the telemetry decoder */

static uint8_t decKindOf(const satt_tx_t *t)
{
    decBaud = 0;
    switch(satt_dec(t))
    {
        case SATT_DEC_APRS:   return DEC_APRS;
        case SATT_DEC_SSTV:   return DEC_SSTV;
        case SATT_DEC_CW:     return 0xFF;    /* only on the HF screen */
        case SATT_DEC_TLM9K6: decBaud = 9600; return DEC_SATTLM;
        case SATT_DEC_TLM4K8: decBaud = 4800; return DEC_SATTLM;
        case SATT_DEC_TLM1K2: decBaud = 1200; return DEC_SATTLM;
        case SATT_DEC_OTHER:  return 0xFF;    /* BPSK, GMSK, LoRa: not here */
        default:              break;
    }
    /* table of an older application: by the mode. The telemetry of these
     * satellites is AFSK 1200 AX.25 as well, which the APRS decoder reads. */
    if((t->mode == SATT_M_APRS) || (t->mode == SATT_M_DATA)) return DEC_APRS;
    return 0xFF;
}

static void decStart(bool *sync_rtx)
{
    if(decOn || !tracking) return;
    uint8_t kind = decKindOf(&trTx[trSel]);
    if(kind == 0xFF)
    {
        /* nothing to decode on the transmitter in use (the voice repeater,
         * for instance): the radio moves to the telemetry beacon of the
         * satellite, when the table holds one it can receive -- that is the
         * frequency the decoder wants (user, 19/12/2026) */
        for(uint8_t k = 1; k < trNtx; k++)
        {
            uint8_t j = (uint8_t) ((trSel + k) % trNtx);
            if(!rxBand(trTx[j].downHz))       continue;
            if(decKindOf(&trTx[j]) == 0xFF)   continue;
            trSel  = j;
            corrHz = 0;
            heardClear();
            applyTx(sync_rtx);
            kind = decKindOf(&trTx[trSel]);
            break;
        }
        if(kind == 0xFF) return;
    }
    if(kind == DEC_SATTLM) dec_sattlm_setBaud(decBaud);
    /* _ui_openMode() sets the mode, the decoder and its screen: the screen
     * goes back to the satellites at once, which keeps sat_tick() running --
     * the Doppler has to go on while the decoder reads (user, 19/12/2026) */
    _ui_openMode(kind, sync_rtx);
    state.ui_screen = MAIN_SAT;
    decOn           = 1;
    applyTx(sync_rtx);              /* the frequency of the pass, not the mode's */
}

static void decStop(bool *sync_rtx)
{
    if(!decOn) return;
    decOn = 0;
    _ui_closeMode(sync_rtx);
    state.ui_screen = MAIN_SAT;
    toFm(sync_rtx);
    if(tracking) applyTx(sync_rtx);
}

static void trackStart(uint8_t idx, bool *sync_rtx)
{
    trIdx  = idx;
    trInit = (int8_t) sat_init(&trS, &items[idx].h.el);
    trNtx  = satt_txs(idx, trTx);
    trSel  = 0;
    /* the first one the radio receives, FM first */
    int8_t pick = -1;
    for(uint8_t i = 0; i < trNtx; i++)
        if(rxBand(trTx[i].downHz) && ((pick < 0) || ((trTx[i].mode == SATT_M_FM) && (trTx[pick].mode != SATT_M_FM))))
            pick = (int8_t) i;
    if(pick >= 0) trSel = (uint8_t) pick;
    corrHz   = 0;
    doppler  = true;
    trLookOk = false;
    npts     = 0;
    ptAos    = ptLos = 0;
    hAos     = 0;
    pk       = 0;
    heardClear();
    /* the APRS frames heard on the ground (background decoding on 144.800)
     * must not be shown as if the satellite had brought them: the log
     * starts empty for the pass (user, 19/12/2026) */
    declog_drop(DEC_APRS);
    tracking = true;
    if((trNtx == 0) || !rxBand(trTx[trSel].downHz)) return;     /* nothing to receive */
    if(!state.sat_on)
    {
        state.sat_prev = state.channel;
        state.sat_on   = true;
    }
    radio_rm08SatFine(true);
    applyTx(sync_rtx);
}

static void trackStop(bool *sync_rtx)
{
    if(decOn) decStop(sync_rtx);
    /* the other way round: what the satellite brought does not belong to
     * the list of the ground network either */
    declog_drop(DEC_APRS);
    if(state.sat_on)
    {
        state.channel = state.sat_prev;
        state.sat_on  = false;
    }
    radio_rm08SatFine(false);
    state.txDisable = true;
    tracking        = false;
    *sync_rtx       = true;
}

/* the pass of the satellite followed, on the plot */
static void trackPoints(void)
{
    const sat_pass_t *p = &items[trIdx].p;
    if((p->state != SAT_PS_DONE) || (trInit != SAT_OK))
    {
        npts = 0;
        return;
    }
    if((p->aos == ptAos) && (p->los == ptLos)) return;
    ptAos = p->aos;
    ptLos = p->los;
    npts  = 0;
    /* another pass: the points heard were of the one before (the same pass
     * found again, after a move of the station, keeps them) */
    if(fabs(p->aos - hAos) > 120.0)
    {
        hAos = p->aos;
        heardClear();
    }
    for(uint8_t i = 0; i < RM08_SAT_PTS; i++)
    {
        double t = p->aos + (p->los - p->aos) * i / (RM08_SAT_PTS - 1);
        sat_look_t l;
        if(sat_look(&trS, &obs, t, &l) != SAT_OK) break;
        ptAz[npts] = (int16_t) (l.azDeg + 0.5);
        ptEl[npts] = (int8_t) ((l.elDeg < 0.0) ? 0 : (l.elDeg + 0.5));
        npts++;
    }
}

/* ------------------------------------------------------------------ */

/* the screen was left by another way than its EXIT key (a popup, the
 * modes, the application): the RAM area may go to a decoder; it is taken
 * again on coming back */
void sat_away(void)
{
    if(!ovReady) return;
    rm08_ovSatRelease();
    ovReady = false;
}

bool sat_txAllowed(void)
{
    return isOpen && state.sat_on && tracking && canTx;
}

bool sat_aprsWanted(void)
{
    return state.sat_on && tracking && (trTx[trSel].mode == SATT_M_APRS);
}

/* the radio in FM while the screen is open: a decoder would hold the RAM
 * area of the satellites (and the screen follows FM satellites anyway); the
 * channel is given back by satClose(), as after a satellite followed */
static void toFm(bool *sync_rtx)
{
    if(decOn) return;               /* the decoder has the mode */
    if(state.channel.mode == OPMODE_FM) return;
    if(!state.sat_on)
    {
        state.sat_prev = state.channel;
        state.sat_on   = true;
    }
    state.channel.mode = OPMODE_FM;
    *sync_rtx = true;
}

void sat_open(ui_state_t *ui, bool *sync_rtx)
{
    (void) ui;
    fromMenu        = (state.ui_screen == MENU_TOP);
    tracking        = false;
    isOpen          = true;
    obsAt           = -100000;
    state.txDisable = true;
    state.ui_screen = MAIN_SAT;
    /* SGP4 and the sky plot run from the flash (19/12/2026): a decoder may
     * run while a satellite is tracked, which is what the Doppler correction
     * needs. The screen no longer waits for the RAM area. */
    ovReady = rm08_ovSatTry();
    toFm(sync_rtx);
    *sync_rtx = true;
}

static void satClose(ui_state_t *ui, bool *sync_rtx)
{
    if(tracking) trackStop(sync_rtx);
    if(state.sat_on)
    {
        state.channel = state.sat_prev;     /* the mode toFm() changed */
        state.sat_on  = false;
    }
    rm08_ovSatRelease();
    ovReady = false;
    free(items);
    items           = NULL;
    nItems          = 0;
    isOpen          = false;
    state.txDisable = false;
    state.ui_screen = fromMenu ? MENU_TOP : ui->last_main_state;
    *sync_rtx       = true;
}

/* at each event of the user interface (10 a second): passes, and the
 * Doppler of the satellite followed */
void sat_tick(bool *sync_rtx)
{
    if(!isOpen) return;
    toFm(sync_rtx);
    if(!ovReady) ovReady = rm08_ovSatTry();
    if(!ovReady) return;                    /* the decoder is stopping */
    double now = nowUtc();
    load(now, sync_rtx);
    obsUpdate(now);
    if((now > 0.0) && obsOk)
    {
        for(uint8_t i = 0; i < nItems; i++)
            if((items[i].init == SAT_OK) && (items[i].p.from == 0.0))
                sat_passStart(&items[i].p, now, SPAN_S);
    }
    search(now);

    if(!tracking || (trIdx >= nItems)) return;
    trLookOk = obsOk && (now > 0.0) && (trInit == SAT_OK) &&
               (sat_look(&trS, &obs, now, &trLook) == SAT_OK);
    if(obsOk && (now > 0.0)) trackPoints();
    if(!state.sat_on) return;
    heardTick();

    /* the LED, as on the VFO screen (user, 2026-12-07): green while the
     * squelch is open, red while transmitting */
    if((last_state.rtxStatus == RTX_TX) || (radio_rm08TxApc() != 0))
    {
        platform_ledOff(GREEN);
        platform_ledOn(RED);
    }
    else
    {
        if(rtx_rxSquelchOpen()) platform_ledOn(GREEN);
        else                    platform_ledOff(GREEN);
        platform_ledOff(RED);
    }

    /* the Doppler: in steps, never while transmitting */
    dopplerNow();
    if(platform_getPttStatus()) return;
    int32_t dr = (int32_t) (wantRx - state.channel.rx_frequency);
    uint32_t tx = canTx ? wantTx : wantRx;
    int32_t dt = (int32_t) (tx - state.channel.tx_frequency);
    if((abs(dr) >= RETUNE_HZ) || (abs(dt) >= RETUNE_HZ))
    {
        state.channel.rx_frequency = wantRx;
        state.channel.tx_frequency = tx;
        *sync_rtx = true;
    }
}

void sat_key(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx)
{
    if(msg.keys == 0) return;
    if(!ovReady)
    {
        if(msg.keys & KEY_ESC) satClose(ui, sync_rtx);
        return;
    }

    if(tracking)
    {
        if(msg.keys & KEY_ESC)
        {
            /* the decoder first, the tracking next */
            if(decOn) decStop(sync_rtx);
            else      trackStop(sync_rtx);
            return;
        }
        if(msg.long_press) return;
        if(msg.keys & KEY_2)
        {
            if(decOn) decStop(sync_rtx);
            else      decStart(sync_rtx);
            return;
        }
        if((msg.keys & (KEY_UP | KEY_DOWN)) && (trNtx > 1) && state.sat_on)
        {
            /* the other transmitters the radio can receive */
            for(uint8_t k = 0; k < trNtx; k++)
            {
                trSel = (uint8_t) ((msg.keys & KEY_UP) ? ((trSel + 1) % trNtx)
                                                       : ((trSel + trNtx - 1) % trNtx));
                if(rxBand(trTx[trSel].downHz)) break;
            }
            corrHz = 0;
            heardClear();                   /* heard on the other frequency */
            if(decOn)
            {
                /* the decoder of the new transmitter, or none */
                decStop(sync_rtx);
                applyTx(sync_rtx);
                decStart(sync_rtx);
            }
            else applyTx(sync_rtx);
        }
        else if(msg.keys & (KEY_LEFT | KEY_RIGHT))
        {
            corrHz += (msg.keys & KEY_RIGHT) ? CORR_STEP : -CORR_STEP;
            if(corrHz > CORR_MAX)  corrHz = CORR_MAX;
            if(corrHz < -CORR_MAX) corrHz = -CORR_MAX;
        }
        else if(msg.keys & KEY_0) corrHz = 0;
        else if(msg.keys & KEY_1) doppler = !doppler;
        return;
    }

    if(msg.keys & KEY_ESC) { satClose(ui, sync_rtx); return; }
    if(nItems == 0) return;
    if(msg.keys & (KEY_UP | KEY_DOWN))
    {
        if(msg.keys & KEY_DOWN) cursor = (uint8_t) ((cursor + 1) % nItems);
        else                    cursor = (uint8_t) ((cursor + nItems - 1) % nItems);
        selNorad = items[order[cursor]].h.norad;
    }
    else if((msg.keys & KEY_ENTER) && !msg.long_press)
    {
        trackStart(order[cursor], sync_rtx);
    }
}

/* ------------------------------------------------------------------ */
/* drawing                                                             */

static void hms(double utc, char *s, size_t n, bool sec)
{
    int64_t t = (int64_t) utc + (int64_t) state.settings.utc_timezone * 1800;
    uint32_t d = (uint32_t) (((t % 86400) + 86400) % 86400);
    if(sec) snprintf(s, n, "%02lu:%02lu:%02lu", (unsigned long) (d / 3600), (unsigned long) ((d / 60) % 60),
                     (unsigned long) (d % 60));
    else    snprintf(s, n, "%02lu:%02lu", (unsigned long) (d / 3600), (unsigned long) ((d / 60) % 60));
}

/* a duration: "12:34" (min:s) under an hour, "2h05" over */
static void span(double s, char *o, size_t n)
{
    uint32_t v = (s > 0.0) ? (uint32_t) s : 0;
    if(v >= 3600) snprintf(o, n, "%luh%02lu", (unsigned long) (v / 3600), (unsigned long) ((v / 60) % 60));
    else          snprintf(o, n, "%lu:%02lu", (unsigned long) (v / 60), (unsigned long) (v % 60));
}

static void locator(char *o)
{
    double lon = obsLon / 1e5 + 180.0, lat = obsLat / 1e5 + 90.0;
    if((lon < 0.0) || (lon >= 360.0) || (lat < 0.0) || (lat >= 180.0)) { o[0] = '\0'; return; }
    o[0] = (char) ('A' + (int) (lon / 20.0));
    o[1] = (char) ('A' + (int) (lat / 10.0));
    o[2] = (char) ('0' + (int) (fmod(lon, 20.0) / 2.0));
    o[3] = (char) ('0' + (int) fmod(lat, 10.0));
    o[4] = (char) ('a' + (int) (fmod(lon, 2.0) * 12.0));
    o[5] = (char) ('a' + (int) (fmod(lat, 1.0) * 24.0));
    o[6] = '\0';
}

/* 437800000 -> "437.8000" (to 100 Hz) */
static void mhz(uint32_t hz, char *o, size_t n)
{
    snprintf(o, n, "%lu.%04lu", (unsigned long) (hz / 1000000u), (unsigned long) ((hz % 1000000u) / 100u));
}

/* a shift in kHz, one decimal: "+6.4k" */
static void khz(int32_t hz, char *o, size_t n)
{
    uint32_t a = (uint32_t) abs(hz);
    snprintf(o, n, "%c%lu.%luk", (hz < 0) ? '-' : '+', (unsigned long) (a / 1000u),
             (unsigned long) ((a % 1000u) / 100u));
}

static const char *modeName(uint8_t m)
{
    switch(m)
    {
        case SATT_M_FM:     return "FM";
        case SATT_M_APRS:   return "APRS";
        case SATT_M_CW:     return "CW";
        case SATT_M_DATA:   return "Donnees";
        case SATT_M_LINEAR: return "Lineaire";
        default:            return "Autre";
    }
}

/* what keeps the screen from working: no table, time, position */
static bool problem(double now)
{
    if(nItems == 0)
    {
        snprintf(scr.status, sizeof(scr.status), "%s", (satt_count(NULL) == 0) ?
                 "Aucun satellite : appli, Satellites" : "Memoire insuffisante");
        scr.statusColor = 0xFDA0;
        return true;
    }
    if(now <= 0.0)
    {
        snprintf(scr.status, sizeof(scr.status), "Pas d'heure : GPS, ou l'appli connectee");
        scr.statusColor = 0xF800;
        return true;
    }
    if(!obsOk)
    {
        snprintf(scr.status, sizeof(scr.status), "Pas de position : GPS, ou APRS Lat/Lon");
        scr.statusColor = 0xF800;
        return true;
    }
    return false;
}

static void drawList(double now)
{
    snprintf(scr.title, sizeof(scr.title), "SATELLITES");
    scr.view   = 0;
    scr.accent = C_SATACC;
    if(!problem(now))
    {
        char loc[8];
        locator(loc);
        uint32_t ageD = ((made != 0) && (now > made)) ? (uint32_t) ((now - made) / 86400.0) : 0;
        snprintf(scr.status, sizeof(scr.status), "%s (%s)   %u sat.   donnees %lu j", loc,
                 obsGps ? "GPS" : "APRS", (unsigned) nItems, (unsigned long) ageD);
        scr.statusColor = (ageD > 14) ? 0xFDA0 : 0x94B2;
    }
    snprintf(scr.hint1, sizeof(scr.hint1), "Haut/Bas choix   MENU suivre   EXIT");
    snprintf(scr.hint2, sizeof(scr.hint2), "Passages de plus de %d deg seulement",
             (int) SAT_MIN_EL);

    if(nItems == 0) { scr.nrows = 0; scr.sel = 0xFF; return; }
    sortItems(now);
    if(cursor < scroll) scroll = cursor;
    if(cursor >= scroll + RM08_SAT_ROWS) scroll = (uint8_t) (cursor - RM08_SAT_ROWS + 1);
    scr.nrows = 0;
    scr.sel   = 0xFF;
    for(uint8_t r = 0; (r < RM08_SAT_ROWS) && (scroll + r < nItems); r++)
    {
        const item_t     *it = &items[order[scroll + r]];
        const sat_pass_t *p  = &it->p;
        snprintf(scr.rowName[r], sizeof(scr.rowName[r]), "%.11s", it->h.name);
        scr.rowInfo[r][0] = '\0';
        uint16_t c = 0x94B2;
        if(it->init == SAT_E_DEEP)       snprintf(scr.rowWhen[r], sizeof(scr.rowWhen[r]), "haute");
        else if(it->init != SAT_OK)      { snprintf(scr.rowWhen[r], sizeof(scr.rowWhen[r]), "erreur"); c = 0xF800; }
        else if(p->state == SAT_PS_ERR)  { snprintf(scr.rowWhen[r], sizeof(scr.rowWhen[r]), "erreur"); c = 0xF800; }
        else if(p->state == SAT_PS_NONE) snprintf(scr.rowWhen[r], sizeof(scr.rowWhen[r]), "aucun");
        else if(p->state != SAT_PS_DONE) snprintf(scr.rowWhen[r], sizeof(scr.rowWhen[r]), "...");
        else
        {
            if((p->aos <= now) && (now < p->los))
            {
                snprintf(scr.rowWhen[r], sizeof(scr.rowWhen[r]), "EN VUE");
                c = 0x2FE6;
            }
            else if((p->aos - now) < 3600.0)
            {
                char d[8];
                span(p->aos - now, d, sizeof(d));
                snprintf(scr.rowWhen[r], sizeof(scr.rowWhen[r]), "-%s", d);
                c = 0xFDA0;
            }
            else
            {
                hms(p->aos, scr.rowWhen[r], sizeof(scr.rowWhen[r]), false);
                c = 0xFFFF;
            }
            snprintf(scr.rowInfo[r], sizeof(scr.rowInfo[r]), "max %d", (int) (p->maxEl + 0.5f));
        }
        scr.rowColor[r] = c;
        if(scroll + r == cursor) scr.sel = r;
        scr.nrows++;
    }
}

static void drawTrack(double now)
{
    const item_t     *it = &items[trIdx];
    const sat_pass_t *p  = &it->p;
    scr.view = 1;
    snprintf(scr.title, sizeof(scr.title), "%.17s", it->h.name);
    bool up = trLookOk && (trLook.elDeg >= 0.0);
    scr.accent = up ? 0x2FE6 : C_SATACC;
    char a[12], b[12];

    if(!problem(now))
    {
        if(trInit == SAT_E_DEEP)
        {
            snprintf(scr.status, sizeof(scr.status), "Orbite haute : non calculee (SGP4 seul)");
            scr.statusColor = 0xFDA0;
        }
        else if(p->state == SAT_PS_DONE)
        {
            if((p->aos <= now) && (now < p->los))
            {
                span(p->los - now, a, sizeof(a));
                snprintf(scr.status, sizeof(scr.status), "EN VUE   fin dans %s   max %d", a, (int) (p->maxEl + 0.5f));
                scr.statusColor = 0x2FE6;
            }
            else
            {
                hms(p->aos, a, sizeof(a), false);
                span(p->aos - now, b, sizeof(b));
                snprintf(scr.status, sizeof(scr.status), "AOS %.5s dans %.6s  max %d  az %d", a, b,
                         (int) (p->maxEl + 0.5f), (int) (p->aosAz + 0.5f));
                scr.statusColor = 0xFFFF;
            }
        }
        else if(p->state == SAT_PS_NONE)
        {
            snprintf(scr.status, sizeof(scr.status), "Pas de passage dans les 36 h");
            scr.statusColor = 0x94B2;
        }
        else
        {
            snprintf(scr.status, sizeof(scr.status), "Calcul du passage...");
            scr.statusColor = 0x94B2;
        }
    }

    scr.npts = npts;
    memcpy(scr.ptAz, ptAz, sizeof(ptAz));
    memcpy(scr.ptEl, ptEl, sizeof(ptEl));
    scr.up = up ? 1 : 0;
    scr.az = trLookOk ? (int16_t) (trLook.azDeg + 0.5) : 0;
    scr.el = (trLookOk && (trLook.elDeg > 0.0)) ? (int8_t) (trLook.elDeg + 0.5) : 0;

    /* the lines: position; receive; transmit; transmitter */
    scr.lineBig = 0x06;
    if(trLookOk)
    {
        int32_t el10 = (int32_t) (trLook.elDeg * 10.0 + ((trLook.elDeg < 0.0) ? -0.5 : 0.5));
        snprintf(scr.line[0], sizeof(scr.line[0]), "Az %d   El %s%ld.%ld   %lu km", (int) (trLook.azDeg + 0.5),
                 (el10 < 0) ? "-" : "", (long) (labs(el10) / 10), (long) (labs(el10) % 10),
                 (unsigned long) (trLook.rangeKm + 0.5));
        scr.lineColor[0] = up ? 0xFFFF : 0x94B2;
    }
    else
    {
        snprintf(scr.line[0], sizeof(scr.line[0]), "Az --   El --");
        scr.lineColor[0] = 0x94B2;
    }

    const satt_tx_t *t = &trTx[trSel];
    if((trNtx == 0) || !rxBand(t->downHz))
    {
        snprintf(scr.line[1], sizeof(scr.line[1]), "Pas de frequence");
        scr.lineColor[1] = 0xFDA0;
        snprintf(scr.line[2], sizeof(scr.line[2]), "recue par le poste");
        scr.lineColor[2] = 0xFDA0;
        scr.line[3][0] = '\0';
    }
    else
    {
        mhz(wantRx, a, sizeof(a));
        khz((int32_t) wantRx - (int32_t) t->downHz, b, sizeof(b));
        snprintf(scr.line[1], sizeof(scr.line[1]), "RX %s  %s", a, b);
        scr.lineColor[1] = 0x2FE6;
        if(canTx)
        {
            mhz(wantTx, a, sizeof(a));
            khz((int32_t) wantTx - (int32_t) t->upHz, b, sizeof(b));
            snprintf(scr.line[2], sizeof(scr.line[2]), "TX %s  %s", a, b);
            scr.lineColor[2] = platform_getPttStatus() ? 0xF800 : 0xFDA0;
        }
        else
        {
            snprintf(scr.line[2], sizeof(scr.line[2]), "TX --  (ecoute)");
            scr.lineColor[2] = 0x94B2;
        }
        /* the transmitter, or what changes the frequencies */
        char tone[8] = "";
        if(canTx && (t->ctcss != 0))
            snprintf(tone, sizeof(tone), " %u.%u", (unsigned) ((t->ctcss / 10) % 1000), (unsigned) (t->ctcss % 10));
        if(!doppler)
        {
            snprintf(scr.line[3], sizeof(scr.line[3]), "Doppler OFF  (1)");
            scr.lineColor[3] = 0xFDA0;
        }
        else if(corrHz != 0)
        {
            khz(corrHz, b, sizeof(b));
            snprintf(scr.line[3], sizeof(scr.line[3]), "Corr %.7s  %.8s%s", b, modeName(t->mode), tone);
            scr.lineColor[3] = 0xFDA0;
        }
        else
        {
            snprintf(scr.line[3], sizeof(scr.line[3]), "%.8s %.8s%s  %u/%u", modeName(t->mode),
                     t->label, tone, (unsigned) ((trSel + 1) % 10), (unsigned) (trNtx % 10));
            scr.lineColor[3] = 0xC618;
        }
    }

    levelNow();
    snprintf(scr.hint1, sizeof(scr.hint1), "Haut/Bas emetteur   </> corr.   0 RAZ");
    snprintf(scr.hint2, sizeof(scr.hint2), "1 Doppler   2 decodeur   PTT em.   EXIT");
}

bool sat_isOpen(void)
{
    return isOpen;
}

void sat_draw(ui_state_t *ui)
{
    gfx_clearScreen();
    if(!ovReady)
    {
        /* a moment, while the decoder that held the RAM area stops */
        rm08_fbMode = 0;
        point_t p = { 0, SCREEN_H / 2 };
        gfx_print(p, FONT_SIZE_8PT, TEXT_ALIGN_CENTER, color_white, "Satellites...");
        return;
    }
    /*
     * Decoder under the satellite: its own view fills the landscape screen
     * (the sky plot is left out, the decoder gets the room), and the band at
     * the top is given the name of the satellite, the frequency corrected
     * for the Doppler and the look angles -- refreshed at every tick, like
     * the frequency itself (user, 19/12/2026).
     */
    if(decOn && tracking && (trIdx < nItems))
    {
        _ui_drawDecoder(ui);
        rm08Dec_t *d = rm08_decBuf();
        snprintf(d->title, sizeof(d->title), "%.11s", items[trIdx].h.name);
        d->header = 1;
        snprintf(d->freq, sizeof(d->freq), "%lu.%04lu",
                 (unsigned long) (wantRx / 1000000u),
                 (unsigned long) ((wantRx % 1000000u) / 100u));
        const char *dn = (state.decoder == DEC_SSTV) ? "SSTV" :
                         ((state.decoder == DEC_APRS) ? "APRS" :
                         ((state.decoder == DEC_SATTLM) ? "TLM" : "DEC"));
        int32_t dop = (int32_t) wantRx - (int32_t) trTx[trSel].downHz;
        char off[12];
        snprintf(off, sizeof(off), "%c%ld.%01ld kHz", (dop < 0) ? '-' : '+',
                 (long) (labs(dop) / 1000), (long) ((labs(dop) % 1000) / 100));
        if(trLookOk)
            snprintf(d->status, sizeof(d->status), "%s  El %d  Az %d  %s", dn,
                     (int) (trLook.elDeg + ((trLook.elDeg < 0.0) ? -0.5 : 0.5)),
                     (int) (trLook.azDeg + 0.5), doppler ? off : "sans Doppler");
        else
            snprintf(d->status, sizeof(d->status), "%s  position inconnue", dn);
        return;
    }
    rm08_fbMode = 7;
    memset(&scr, 0, sizeof(scr));
    double now = nowUtc();
    if(now > 0.0) hms(now, scr.clock, sizeof(scr.clock), true);
    else          snprintf(scr.clock, sizeof(scr.clock), "--:--:--");
    if(tracking && (trIdx < nItems)) drawTrack(now);
    else                             drawList(now);
    rm08_satScrSet(&scr);
}

#endif /* PLATFORM_RM08 */
