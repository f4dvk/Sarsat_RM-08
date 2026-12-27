/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sarsat_engine.h -- platform-independent COSPAS-SARSAT 406 MHz (1st
 * generation, C/S T.001) receive engine: continuous audio window, burst
 * detection against the FM hiss floor, slicing + BCH + T.001 parse through
 * sarsat_decoder.c, confirmation of BCH-corrected frames, de-duplication.
 *
 * This is the RP2040 main-loop logic of the Sarsat_UV-K1-5_RP2040 project
 * (rp2040/src/main.c, "SARSAT mode") rewritten as a reusable module with no
 * hardware or OS dependency, so it runs identically inside the DM-1701
 * firmware (OpMode_SARSAT) and in a host test fed with WAV recordings.
 *
 * Audio input: raw 12-bit ADC samples (0..4095) at `rate` Hz, i.e. what the
 * STM32 ADC tap on the AT1846S discriminator output delivers. The engine
 * tracks and removes the DC bias and applies a fixed gain shift, exactly as
 * the RP2040 did (CFG_AUDIO_GAIN_SHIFT).
 */
#ifndef SARSAT_ENGINE_H
#define SARSAT_ENGINE_H

#include <stdint.h>
#include <stdbool.h>
#include "protocols/SARSAT/sarsat_decoder.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Window re-analysed every hop: any burst of (WINDOW - HOP) ms lands whole
 * in at least one window (a full FGB burst is ~520 ms incl. carrier). */
#ifdef PLATFORM_RD55
/* RD-55: 96 KB of RAM, about 30 KB of heap left for a decoder. 750 + 150 ms
 * at 12 kHz is 21.6 KB instead of 40 KB, and a whole burst (520 ms) still
 * lands in a window (750 - 150 = 600 ms). */
#define SARSAT_ENGINE_WINDOW_MS   750
#define SARSAT_ENGINE_HOP_MS      150
#else
#define SARSAT_ENGINE_WINDOW_MS   1000
#define SARSAT_ENGINE_HOP_MS      250
#endif

/* Buffer the caller must provide: window + one hop of samples. */
/* a burst still on the air is not sliced (see sarsat_engine_process): hops
 * waited at most, about 800 ms */
#define SARSAT_ENGINE_DEFER_MAX  (800 / SARSAT_ENGINE_HOP_MS)

#define SARSAT_ENGINE_BUF_SAMPLES(rate) \
    (((rate) * (SARSAT_ENGINE_WINDOW_MS + SARSAT_ENGINE_HOP_MS)) / 1000)

/* Tuning verdict for the radio's level screen (RP2040 SARSAT_LVL_*). */
enum sarsat_verdict {
    SARSAT_LVL_OK   = 0,
    SARSAT_LVL_CLIP = 1,    /* ADC rails hit: lower the gain               */
    SARSAT_LVL_BIAS = 2,    /* DC far from mid-scale: hardware bias issue   */
    SARSAT_LVL_HOT  = 3,    /* strong, decodes but risks clipping           */
    SARSAT_LVL_LOW  = 4,    /* too weak: raise the gain                     */
};

/* Audio statistics of the latest analysed window. */
typedef struct {
    uint16_t peak;      /* |sample| max, slicer domain (0..32767)          */
    uint16_t rms;       /* RMS, slicer domain                               */
    uint16_t dc;        /* tracked DC in raw ADC counts (0..4095)           */
    uint16_t raw_min;   /* raw ADC min / max over the window                */
    uint16_t raw_max;
    uint8_t  clip_pct;  /* % of samples on a rail                           */
    uint8_t  verdict;   /* enum sarsat_verdict                              */
    uint16_t noise_rms; /* tracked hiss floor (RMS, slicer domain)          */
    uint8_t  quiet_pct; /* rms as % of the floor (0..255 clamp)             */
} sarsat_level_t;

/* Outcome of one sarsat_engine_process() call. */
enum sarsat_event {
    SARSAT_EV_NONE = 0,     /* hiss / idle, nothing to report            */
    SARSAT_EV_NOSYNC,       /* burst candidate but no frame sync          */
    SARSAT_EV_BCH_FAIL,     /* frame sliced, BCH uncorrectable            */
    SARSAT_EV_REJECTED,     /* BCH OK but obvious false positive          */
    SARSAT_EV_PENDING,      /* corrected frame, waiting for confirmation  */
    SARSAT_EV_DECODED,      /* new beacon decoded (result updated)        */
    SARSAT_EV_REPEAT,       /* same beacon again (result refreshed)       */
};

typedef struct {
    /* configuration */
    int      rate;          /* sample rate, Hz                              */
    int      window;        /* window length, samples                       */
    int      hop;           /* hop length, samples                          */
    int      gain_shift;    /* (raw - dc) << gain_shift -> slicer domain    */
    int16_t *buf;           /* window + hop samples, caller provided        */
    int      buf_len;

    /* capture state */
    int      fill;          /* valid samples in buf                         */
    int      since_hop;     /* new samples since the last process()         */
    long     dc_acc;        /* DC tracker, raw counts << 8                  */
    uint64_t total;         /* samples ever fed                             */
    /* rails / raw extrema of the current hop and the 4 previous ones      */
    uint16_t hop_clip[8];
    uint16_t hop_min[8];
    uint16_t hop_max[8];
    int      hop_slot;
    int      hop_pos;

    /* burst detection */
    int      noise_rms;
    bool     noise_seeded;
    bool     dc_seeded;     /* DC tracker started on the first sample      */
    uint32_t dc_n;          /* samples seen by the DC tracker              */
    uint16_t quiet_run;     /* quiet windows in a row (see sarsat_engine.c) */
    uint64_t rearm_at;      /* sample count after which decoding may retry  */

    /* confirmation of BCH-corrected decodes */
    bool     pending_valid;
    char     pending_id[24];
    double   pending_lat, pending_lon;
    uint64_t pending_at;

    /* de-duplication */
    char     last_id[24];
    uint64_t last_decode_at;
    bool     have_decode;

    /* outputs */
    sarsat_level_t  lvl;
    sarsat_result_t result;     /* last valid decode                        */
    sarsat_result_t scratch;    /* decode attempt in progress (kept off the  */
                                /* caller's stack: the rtx thread is small) */
    uint32_t        result_seq; /* bumps on every DECODED / REPEAT          */
    bool            last_repeat;
    uint32_t n_windows, n_bursts, n_nosync, n_bchfail, n_decoded, n_repeat;
    uint8_t  defer;         /* hops a quiet window waited for its burst to end */
} sarsat_engine_t;

/* `buf` must hold SARSAT_ENGINE_BUF_SAMPLES(rate) samples. rate 12000..48000. */
void sarsat_engine_init(sarsat_engine_t *e, int16_t *buf, int buf_len, int rate);

/* Feed raw ADC samples (0..4095, in int16). Returns true once a full window
 * is available and a hop has elapsed since the last process(). */
bool sarsat_engine_feed(sarsat_engine_t *e, const int16_t *raw, int n);

/* True when sarsat_engine_process() has something to analyse. */
bool sarsat_engine_ready(const sarsat_engine_t *e);

/* Analyse the latest window. Always refreshes e->lvl. */
enum sarsat_event sarsat_engine_process(sarsat_engine_t *e);

#ifdef __cplusplus
}
#endif

#endif /* SARSAT_ENGINE_H */
