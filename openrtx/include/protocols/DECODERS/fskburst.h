/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * fskburst.h -- 2-FSK burst capture on FM discriminator audio.
 *
 * Through the receiver's narrow IF the two tones of these FSK sensors
 * (deviation tens of kHz) cannot both fit: the scan parks the channel on
 * one tone, and the discriminator hiss collapses while that tone is sent
 * and returns on the other. This module tracks the hiss envelope (top of
 * the audio band, rectified and smoothed), finds the burst boundaries, and
 * hands the decimated envelope trace to a callback: the consumer slices it
 * by integrating over each candidate bit width (rtl433_decodeFsk).
 */
#ifndef FSKBURST_H
#define FSKBURST_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef PLATFORM_RD55
/* just what a burst can write: 240 history steps plus 60 ms at 48 kHz
 * decimated by two (1440); the 32 KB decoder arena has no room for more */
#define FSK_TRACE_MAX 1696
#else
#define FSK_TRACE_MAX 2048           /* decimated steps (85 ms at 24 kHz) */
#endif
#define FSK_PRE       240            /* history steps kept before the burst (80 bits at 124 us) */

typedef struct
{
    uint16_t trace[FSK_TRACE_MAX];   /* raw samples, one step = 2 samples  */
    uint16_t hiss[FSK_TRACE_MAX];    /* hiss envelope, same steps          */
    int      n;
    float    us_per_step;
    uint32_t us;                     /* duration of the burst              */
}
fsk_packet_t;

typedef void (*fsk_cb_t)(const fsk_packet_t *pk, void *user);

typedef struct
{
    float        rate, us_per_sample;
    fsk_cb_t     cb;
    void        *user;

    /* hiss envelope: 2 kHz high-pass, rectified, ~80 us smoothing */
    float        lp, env;
    float        k_hp, k_env;
    float        noise;              /* hiss envelope while idle           */
    int          on_cnt;
    int          min_on;
    bool         burst;
    int          level;
    uint32_t     idle_run;
    uint32_t     burst_samples;
    uint32_t     max_burst;

    /* decimation (x2) and the history before the burst */
    int          phase;
    float        acc, accH;
    uint16_t     pre[FSK_PRE];
    uint16_t     preH[FSK_PRE];
    int          preIdx;

    fsk_packet_t pkt;

    uint32_t     n_bursts, n_short;
}
fsk_t;

void fsk_init(fsk_t *f, float rate_hz, fsk_cb_t cb, void *user);
void fsk_sample(fsk_t *f, float x);
void fsk_flush(fsk_t *f);

#ifdef __cplusplus
}
#endif

#endif /* FSKBURST_H */
