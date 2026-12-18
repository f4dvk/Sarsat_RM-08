/* fskburst.c -- see fskburst.h */
#include "protocols/DECODERS/fskburst.h"
#include <string.h>
#include <math.h>
#ifdef ISM_DEBUG
#include <stdio.h>
#endif

void fsk_init(fsk_t *f, float rate_hz, fsk_cb_t cb, void *user)
{
    memset(f, 0, sizeof(*f));
    f->rate = rate_hz;
    f->us_per_sample = 1e6f / rate_hz;
    f->cb = cb;
    f->user = user;
    f->k_hp  = 1.0f - expf(-2.0f * 3.14159265f * 5000.0f / rate_hz);
    /* the trace stays raw (the per-bit integration averages); this smoothed
     * copy only finds the burst boundaries */
    f->k_env = 1.0f - expf(-(1e6f / rate_hz) / 80.0f);
    f->min_on  = (int)(rate_hz * 250e-6f + 0.5f);  /* 250 us of quiet     */
    f->max_burst = (uint32_t)(rate_hz * 0.060f);   /* 60 ms: longest frame */
    f->noise = 1.0f;
    f->pkt.us_per_step = 2.0f * f->us_per_sample;
}

static uint16_t clip16(float m)
{
    return (m >= 65535.0f) ? 65535 : ((m <= 0.0f) ? 0 : (uint16_t) m);
}

static void traceStep(fsk_t *f, float raw, float env)
{
    /* one step = the mean of two samples, both discriminants */
    f->acc  += raw;
    f->accH += env;
    if (++f->phase < 2)
        return;
    uint16_t v = clip16(f->acc * 0.5f);
    uint16_t h = clip16(f->accH * 0.5f);
    f->phase = 0;
    f->acc = 0;
    f->accH = 0;
    if (!f->burst) {
        f->pre[f->preIdx]  = v;
        f->preH[f->preIdx] = h;
        if (++f->preIdx >= FSK_PRE)
            f->preIdx = 0;
    } else if (f->pkt.n < FSK_TRACE_MAX) {
        f->pkt.hiss[f->pkt.n]    = h;
        f->pkt.trace[f->pkt.n++] = v;
    }
}

static void burstEnd(fsk_t *f)
{
    if (f->burst) {
        f->pkt.us = (uint32_t)((float)f->burst_samples * f->us_per_sample);
        /* a real frame lasts a few ms and ends by itself: a burst cut at
         * the duration limit is noise keeping the gate open, not a frame —
         * dropped, it would only burn CPU in the rtx thread */
        if ((f->pkt.n >= 96) && (f->burst_samples <= f->max_burst)) {
            f->n_bursts++;
            if (f->cb)
                f->cb(&f->pkt, f->user);
        } else {
            f->n_short++;
        }
    }
    f->burst = false;
    f->pkt.n = 0;
    f->on_cnt = 0;
}

void fsk_flush(fsk_t *f)
{
    burstEnd(f);
}

static void burstStart(fsk_t *f)
{
    f->burst = true;
    f->burst_samples = 0;
    f->idle_run = 0;
    f->pkt.n = 0;
    /* the history holds the bits lost to the detection latency */
    for (int i = 0; i < FSK_PRE; i++) {
        int j = (f->preIdx + i) % FSK_PRE;
        f->pkt.hiss[f->pkt.n]    = f->preH[j];
        f->pkt.trace[f->pkt.n++] = f->pre[j];
    }
}

void fsk_sample(fsk_t *f, float x)
{
    /* hiss metric: 5 kHz high-pass, rectified; the integration smooths */
    f->lp += (x - f->lp) * f->k_hp;
    float hp = x - f->lp;
    f->env += (fabsf(hp) - f->env) * f->k_env;
    float e = f->env;

    /* the bits live in both discriminants: the tone in the IF holds the
     * discriminator at a DC offset (raw trace, fed unfiltered so no DC
     * tracker drifts under the frame) and collapses the hiss (envelope
     * trace); the consumer combines the two per bit. */
    traceStep(f, x, fabsf(hp) * 8.0f);   /* x8: the real metric is tiny */

    bool quiet = (e < f->noise * 0.30f);

#ifdef ISM_DEBUG
    {
        static int dbg;
        if ((++dbg % 4800) == 0)
            printf("[gate] env %.0f noise %.0f quiet %d burst %d on %d\n",
                   (double) e, (double) f->noise, quiet ? 1 : 0,
                   f->burst ? 1 : 0, f->on_cnt);
    }
#endif

    if (!f->burst) {
        if (!quiet)
            f->noise += (e - f->noise) * (1.0f / 512.0f);
        if (f->noise < 0.5f)
            f->noise = 0.5f;

        if (quiet) {
            if (++f->on_cnt >= f->min_on)
                burstStart(f);
        } else {
            f->on_cnt = 0;
        }
        return;
    }

    /* inside the burst: wait for the end — a long stretch of hiss (the
     * longest legal NRZ run of these sensors is around 3 ms, and the
     * dense one-bit regions hold the envelope up) */
    f->burst_samples++;
    if ((f->burst_samples > f->max_burst) ||
        (f->pkt.n >= FSK_TRACE_MAX)) {
        burstEnd(f);
        return;
    }
    if (!quiet) {
        if (++f->idle_run > (uint32_t)(f->rate * 0.008f))
            burstEnd(f);
    } else {
        f->idle_run = 0;
    }
}
