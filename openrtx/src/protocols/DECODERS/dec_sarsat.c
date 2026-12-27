/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_sarsat.c -- SARSAT 406 MHz decoder plug-in: the sliding-window engine
 * (protocols/SARSAT/sarsat_engine.h) and the report read by the SARSAT
 * screen (rtx/sarsat_rx.h). Moved here unchanged from OpMode_SARSAT.
 */
#include "protocols/DECODERS/dec_mem.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/aprs_parse.h"
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include "interfaces/delays.h"
#include "protocols/DECODERS/decoder.h"
#include "protocols/SARSAT/sarsat_engine.h"
#include "rtx/sarsat_rx.h"
#include "rtx/aprsmsg.h"
#include "rtx/decoders.h"

static pthread_mutex_t  reportMutex = PTHREAD_MUTEX_INITIALIZER;
static sarsat_report_t  report;
static sarsat_engine_t *engine    = NULL;
static int16_t         *engineBuf = NULL;

void sarsat_getReport(sarsat_report_t *out)
{
    pthread_mutex_lock(&reportMutex);
    memcpy(out, &report, sizeof(sarsat_report_t));
    pthread_mutex_unlock(&reportMutex);
}

uint32_t sarsat_getSeq(void)
{
    return report.seq;
}

/* beacons decoded since the radio was switched on (the sequence above
 * starts again at each start of the decoder) */
static uint32_t nBeacons = 0;
uint32_t sarsat_getCount(void)
{
    return nBeacons;
}

/* Frame into the cross-mode history (HISTO): the SARSAT screen keeps its own
 * report, so the entry is built here from the result lines. Key = hex ID
 * hash: a beacon repeating every 50 s refreshes its entry. */
#if defined(PLATFORM_RM08)
__attribute__((section(".coldtext"), noinline))     /* once a beacon: out of the fast part */
#endif
static void histLog(const sarsat_result_t *r, int16_t lvl)
{
    uint32_t key = 2166136261u;             /* FNV-1a of the hex ID */
    for(const char *c = r->hex_id; *c != '\0'; c++)
        key = (key ^ (uint8_t) *c) * 16777619u;
    if(key == 0) key = 1;

    declog_entry_t e;
    declog_init(&e, key);
    e.rssi = lvl;
    declog_add(&e, DL_TITLE, "ID %s", r->hex_id);
    for(int i = 0; (i < r->n_lines) && (e.nlines < DECLOG_LINES); i++)
    {
        const char *l = r->lines[i];
        if(strncmp(l, "ID ", 3) == 0) continue;          /* already line 0 */
        uint8_t col = DL_TEXT;
        if((strncmp(l, "Lat", 3) == 0) || (strncmp(l, "Lon", 3) == 0) ||
           (strncmp(l, "Position", 8) == 0))
            col = DL_POS;
        declog_add(&e, col, "%s", l);
    }
    /* distance and bearing from the radio, as the other decoders */
    if(r->info.has_position && !r->info.position_default)
    {
        int32_t  hla, hlo;
        uint32_t dm;
        uint16_t brg;
        if(declog_herePos(&hla, &hlo) &&
           aprs_geo(hla, hlo, (int32_t) (r->info.lat * 100000.0),
                    (int32_t) (r->info.lon * 100000.0), &dm, &brg))
        {
            e.hasGeo = 1;
            e.dist_m = dm;
            e.brg    = brg;
        }
    }
    declog_histPush(DEC_SARSAT, &e);
}

static void publish(enum sarsat_event ev)
{
    int16_t lvl = declog_rssiNow();
    pthread_mutex_lock(&reportMutex);
    report.level    = engine->lvl;
    report.nDecoded = engine->n_decoded;
    report.nBchFail = engine->n_bchfail;
    report.nNoSync  = engine->n_nosync;

    if((ev == SARSAT_EV_DECODED) || (ev == SARSAT_EV_REPEAT))
    {
        const sarsat_result_t *r = &engine->result;
        report.seq       = engine->result_seq;
        nBeacons++;
        report.repeat    = (ev == SARSAT_EV_REPEAT);
        report.decodedAt = (uint32_t) getTick();
        report.rssi      = lvl;
        report.nLines    = (uint8_t) r->n_lines;
        memcpy(report.lines, r->lines, sizeof(report.lines));
        strncpy(report.hexId, r->hex_id, sizeof(report.hexId) - 1);
        report.hexId[sizeof(report.hexId) - 1] = '\0';
        report.bchFixed    = r->info.bch1_fixed + r->info.bch2_fixed;
        report.hasPosition = r->info.has_position && !r->info.position_default;
        report.isTest      = r->info.is_test_message;
        report.protocol    = (uint8_t) r->info.protocol;
        report.country     = r->info.country_code;
        report.latE5       = (int32_t) (r->info.lat * 100000.0);
        report.lonE5       = (int32_t) (r->info.lon * 100000.0);
        report.utc         = declog_utcNow();

        /* kept for the "SendSAR" APRS report (rtx/aprsmsg.h) */
        bool hasPos = r->info.has_position && !r->info.position_default;
        aprsmsg_noteBeacon(r->hex_id,
                           (int32_t) (r->info.lat * 100000.0),
                           (int32_t) (r->info.lon * 100000.0),
                           r->info.country_code, hasPos,
                           r->info.is_test_message != 0);
    }
    pthread_mutex_unlock(&reportMutex);

    if((ev == SARSAT_EV_DECODED) || (ev == SARSAT_EV_REPEAT))
        histLog(&engine->result, lvl);      /* into the cross-mode HISTO */
}

#ifdef SARSAT_PULSE_DECODER
#include "protocols/SARSAT/sarsat_pulse.h"
static void *pulseBuf = NULL;
#endif

/* start and stop: once a mode change, out of the fast part of the flash on
 * the RM-08 (it is full: the call of the pulse decoder went 24 bytes over,
 * 2026-12-26) */
#if defined(PLATFORM_RM08)
#define SARSAT_COLD __attribute__((section(".coldtext")))
#else
#define SARSAT_COLD
#endif

SARSAT_COLD static void stop(void)
{
    dec_free(engine);    engine    = NULL;
    dec_free(engineBuf); engineBuf = NULL;
#ifdef SARSAT_PULSE_DECODER
    sarsat_pulse_set_work(NULL);
    dec_free(pulseBuf);  pulseBuf  = NULL;          /* pulse decoder */
#endif
    dec_free(sarsat_decoder_set_work(NULL, 0, 0));  /* bit-synchronous decoder */
    pthread_mutex_lock(&reportMutex);
    report.active = false;
    pthread_mutex_unlock(&reportMutex);
}

SARSAT_COLD static bool start(uint32_t rate)
{
    const int blen = SARSAT_ENGINE_BUF_SAMPLES(rate);
    engine    = (sarsat_engine_t *) dec_alloc(sizeof(sarsat_engine_t));
    engineBuf = (int16_t *) dec_alloc(blen * sizeof(int16_t));
    const int wlen = sarsat_decoder_work_bytes(blen, (int) rate);
    void *workBuf  = dec_alloc((size_t) wlen);                  /* optional */
    sarsat_decoder_set_work(workBuf, blen, (int) rate);
#ifdef SARSAT_PULSE_DECODER
    pulseBuf = dec_alloc((size_t) sarsat_pulse_work_bytes());   /* optional */
    sarsat_pulse_set_work(pulseBuf);
#endif

    pthread_mutex_lock(&reportMutex);
    memset(&report, 0, sizeof(report));
    pthread_mutex_unlock(&reportMutex);

    if((engine == NULL) || (engineBuf == NULL))
    {
        stop();
        pthread_mutex_lock(&reportMutex);
        report.noMemory = true;
        pthread_mutex_unlock(&reportMutex);
        return false;
    }

    sarsat_engine_init(engine, engineBuf, blen, (int) rate);
    pthread_mutex_lock(&reportMutex);
    report.active   = true;
    report.noSecond = (workBuf == NULL);
    pthread_mutex_unlock(&reportMutex);
    return true;
}

#if defined(PLATFORM_RM08)
/* Trace of the console (ESC ! T 1): one line a window tried, to tell which
 * decoder gave the frame (2026-12-26) */
extern volatile uint8_t rm08_traceOn;
void rm08_log(const char *fmt, ...);
static SARSAT_COLD void traceEv(enum sarsat_event ev)
{
    unsigned long np = 0, nc = 0;
#ifdef SARSAT_PULSE_DECODER
    np = sarsat_pulse_count; nc = sarsat_pulse_chase;
#endif
    rm08_log("RM08 sar: ev %u rms %u floor %u (%u%%) | bursts %lu nosync %lu bch %lu dec %lu rep %lu pulse %lu chase %lu%s",
              (unsigned) ev, (unsigned) engine->lvl.rms, (unsigned) engine->lvl.noise_rms,
              (unsigned) engine->lvl.quiet_pct, (unsigned long) engine->n_bursts,
              (unsigned long) engine->n_nosync, (unsigned long) engine->n_bchfail,
              (unsigned long) engine->n_decoded, (unsigned long) engine->n_repeat, np, nc,
#ifdef SARSAT_PULSE_DECODER
              (pulseBuf == NULL) ? " NOBUF" : "");
#else
              "");
#endif
}
#endif

static void feed(const int16_t *adc, size_t n)
{
    if(engine == NULL) return;
    if(sarsat_engine_feed(engine, adc, (int) n))
    {
        enum sarsat_event ev = sarsat_engine_process(engine);
#if defined(PLATFORM_RM08)
        if(rm08_traceOn && (ev != SARSAT_EV_NONE)) traceEv(ev);
#endif
        publish(ev);
    }
}

#ifdef PLATFORM_RD55
#define SARSAT_RATE 12000       /* lowest rate of the engine: smaller window buffer */
#else
#define SARSAT_RATE 16000
#endif

const decoder_t dec_sarsat = { "SARSAT", SARSAT_RATE, start, feed, stop };
