/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sarsat_engine.c -- see sarsat_engine.h. Logic ported from the RP2040
 * coprocessor of Sarsat_UV-K1-5_RP2040 (rp2040/src/main.c, SARSAT mode and
 * rp2040/src/decoder_config.h), constants kept identical so the on-air
 * behaviour validated there carries over.
 */
#include "protocols/SARSAT/sarsat_engine.h"
#ifdef SARSAT_PULSE_DECODER
#include "protocols/SARSAT/sarsat_pulse.h"
#endif
#include <string.h>

/* decoder_config.h of the RP2040 project */
#define CFG_AUDIO_GAIN_SHIFT   3      /* (raw - dc) << shift -> slicer domain  */
#define CFG_BURST_PEAK_ON      3000   /* absolute arm fallback                 */
#define CFG_DECODE_MAX_RMS     4000   /* above: hiss or clipping, never slice  */
#define CFG_BURST_QUIET_PCT    60     /* burst = window RMS < 60 % of floor    */
#define CFG_REARM_MS           2000   /* min gap between two decode attempts   */
#define CFG_DEDUP_S            120    /* same hex ID within N s -> repeat      */
#define CFG_AGC_TARGET         6000   /* normalise the window RMS to this      */

#define HOP_SLOTS 8

static uint32_t isqrt_u64(uint64_t v)
{
    uint64_t x = v, r = 0, b = (uint64_t)1 << 62;
    while (b > x) b >>= 2;
    while (b) {
        if (x >= r + b) { x -= r + b; r = (r >> 1) + b; }
        else            { r >>= 1; }
        b >>= 2;
    }
    return (uint32_t)r;
}

void sarsat_engine_init(sarsat_engine_t *e, int16_t *buf, int buf_len, int rate)
{
    memset(e, 0, sizeof(*e));
    e->rate       = rate;
    e->window     = (rate * SARSAT_ENGINE_WINDOW_MS) / 1000;
    e->hop        = (rate * SARSAT_ENGINE_HOP_MS) / 1000;
    e->gain_shift = CFG_AUDIO_GAIN_SHIFT;
    e->buf        = buf;
    e->buf_len    = buf_len;
    if (e->buf_len < e->window + e->hop) {
        /* caller gave a short buffer: shrink the window to what fits, the
         * hop is kept so the time grid stays the same */
        e->window = e->buf_len - e->hop;
    }
    e->dc_acc = 2048L << 8;             /* 12-bit mid-scale until tracked  */
    for (int i = 0; i < HOP_SLOTS; i++) { e->hop_min[i] = 4095; e->hop_max[i] = 0; }
}

bool sarsat_engine_ready(const sarsat_engine_t *e)
{
    return (e->fill >= e->window) && (e->since_hop >= e->hop);
}

bool sarsat_engine_feed(sarsat_engine_t *e, const int16_t *raw, int n)
{
    for (int i = 0; i < n; i++) {
        int r = raw[i] & 0x0FFF;

        /* the DC tracker starts on the first sample, then converges fast
         * (below): on the RM-08 the input rests at 1208, and while the ~3 s
         * tracker climbed down from 2048 the hiss floor was learnt with the
         * error in it (6000 instead of 2200, 2026-12-06), every window then
         * looked quiet: hiss sliced as bursts, the floor never tracked again */
        if (!e->dc_seeded) { e->dc_acc = (long)r << 8; e->dc_seeded = true; }

        /* slow DC tracker (~2 s at 16 kHz), as on the RP2040; fast (~20 ms)
         * for the first half second, a single sample of hiss being no
         * start value */
        e->dc_acc += (((long)r << 8) - e->dc_acc) >> ((e->dc_n < (uint32_t)e->rate / 2) ? 8 : 15);
        if (e->dc_n < 0xFFFFFFFFu) e->dc_n++;
        long dc = e->dc_acc >> 8;

        long s = ((long)r - dc) << e->gain_shift;
        if (s >  32767) s =  32767;
        if (s < -32768) s = -32768;

        /* rails / extrema bookkeeping, per hop slot */
        /* RM-08: its input stops at about 3100 counts, not at full scale */
#ifdef PLATFORM_RM08
        if (r <= 2 || r >= 3090) e->hop_clip[e->hop_slot]++;
#else
        if (r == 0 || r == 4095) e->hop_clip[e->hop_slot]++;
#endif
        if (r < e->hop_min[e->hop_slot]) e->hop_min[e->hop_slot] = (uint16_t)r;
        if (r > e->hop_max[e->hop_slot]) e->hop_max[e->hop_slot] = (uint16_t)r;
        if (++e->hop_pos >= e->hop) {
            e->hop_pos  = 0;
            e->hop_slot = (e->hop_slot + 1) % HOP_SLOTS;
            e->hop_clip[e->hop_slot] = 0;
            e->hop_min[e->hop_slot]  = 4095;
            e->hop_max[e->hop_slot]  = 0;
        }

        if (e->fill >= e->buf_len) {
            /* slide left by one hop: the window stays contiguous */
            memmove(e->buf, e->buf + e->hop, (size_t)(e->buf_len - e->hop) * sizeof(int16_t));
            e->fill -= e->hop;
        }
        e->buf[e->fill++] = (int16_t)s;
        e->since_hop++;
        e->total++;
    }
    return sarsat_engine_ready(e);
}

/* Statistics over the last `window` samples of the buffer. */
static void window_stats(sarsat_engine_t *e, const int16_t *w, int n)
{
    int peak = 0;
    uint64_t sq = 0;
    for (int i = 0; i < n; i++) {
        int a = w[i] < 0 ? -w[i] : w[i];
        if (a > peak) peak = a;
        sq += (uint64_t)((int64_t)w[i] * w[i]);
    }
    e->lvl.peak = (uint16_t)peak;
    e->lvl.rms  = (uint16_t)isqrt_u64(sq / (unsigned)(n > 0 ? n : 1));
    e->lvl.dc   = (uint16_t)(e->dc_acc >> 8);

    /* rails and extrema: the hops covering the window (window/hop of them,
     * plus the one in progress) */
    int slots = e->window / e->hop + 1;
    if (slots > HOP_SLOTS) slots = HOP_SLOTS;
    uint32_t clip = 0; uint16_t mn = 4095, mx = 0;
    for (int k = 0; k < slots; k++) {
        int idx = (e->hop_slot - k + HOP_SLOTS) % HOP_SLOTS;
        clip += e->hop_clip[idx];
        if (e->hop_min[idx] < mn) mn = e->hop_min[idx];
        if (e->hop_max[idx] > mx) mx = e->hop_max[idx];
    }
    e->lvl.raw_min  = mn;
    e->lvl.raw_max  = mx;
    e->lvl.clip_pct = (uint8_t)((clip * 100u) / (unsigned)(n > 0 ? n : 1));

    uint8_t verdict =
        e->lvl.clip_pct > 0                          ? SARSAT_LVL_CLIP :
        (e->lvl.dc < 700 || e->lvl.dc > 3400)        ? SARSAT_LVL_BIAS :
        (e->lvl.rms > 4500 || e->lvl.peak > 15000)   ? SARSAT_LVL_HOT  :
        e->lvl.rms < 800                             ? SARSAT_LVL_LOW  : SARSAT_LVL_OK;
    e->lvl.verdict = verdict;
}

enum sarsat_event sarsat_engine_process(sarsat_engine_t *e)
{
    if (!sarsat_engine_ready(e))
        return SARSAT_EV_NONE;
    e->since_hop = 0;
    e->n_windows++;

    const int16_t *w = e->buf + (e->fill - e->window);
    const int      n = e->window;
    window_stats(e, w, n);

    if (!e->noise_seeded) {                 /* converge the floor fast */
        if (e->lvl.rms > 200) e->noise_rms = e->lvl.rms;
        e->noise_seeded = true;
    }

    long quiet_pct = (long)e->lvl.rms * 100 / (e->noise_rms > 1 ? e->noise_rms : 1);
    e->lvl.noise_rms = (uint16_t)(e->noise_rms > 65535 ? 65535 : e->noise_rms);
    e->lvl.quiet_pct = (uint8_t)(quiet_pct > 255 ? 255 : quiet_pct);

    /* A 406 MHz FGB burst CAPTURES the FM receiver: the window RMS collapses
     * well below the tracked no-carrier hiss floor (6-12 dB). Detect it
     * relative to that floor so the absolute AF gain does not matter. */
    bool quieted  = quiet_pct < CFG_BURST_QUIET_PCT;
    /* the absolute peak arms decoding only where there is no hiss to judge
     * the quieting by (audio muted between bursts): with the hiss always
     * there (RM-08 decoders), its peaks passed it in every window and the
     * hiss was sliced all the time (2026-12-06) */
    /* the absolute peak now also wants the window somewhat quieter than the
     * floor (a burst window: 20-75 %, hiss alone: 95-105 %) */
    bool no_hiss  = e->noise_rms < CFG_BURST_PEAK_ON / 6;
    bool calmer   = quiet_pct < 85;
    bool is_burst = e->lvl.clip_pct == 0 && e->lvl.rms <= CFG_DECODE_MAX_RMS &&
                    (quieted || ((no_hiss || calmer) && e->lvl.peak >= CFG_BURST_PEAK_ON));

    /* A burst lasts 520 ms: quiet for much longer (3 s of windows) means the
     * floor is wrong (learnt too high, or the AF gain was lowered): it then
     * follows the level down. A carrier held that long is not a beacon. */
    if (quieted) { if (e->quiet_run < 0xFFFF) e->quiet_run++; }
    else         e->quiet_run = 0;
    if (e->quiet_run * (uint32_t)SARSAT_ENGINE_HOP_MS > 3000u)
        e->noise_rms += (e->lvl.rms - e->noise_rms) >> 2;
    /* and up as soon as the level is above it, burst candidate or not: a
     * floor learnt on a quiet window (a burst at start-up) left every hiss
     * window above it, all taken as bursts, the floor never updated */
    if (e->lvl.rms > e->noise_rms)
        e->noise_rms += (e->lvl.rms - e->noise_rms) >> 3;

    /* hiss / dead air: track the floor (~8 s time constant at 4 Hz). Also
     * when the window is tried on its peaks ("calmer"): with a floor learnt
     * too high (2898 for a hiss of 2280 after a gap in the audio, HA2
     * 2026-12-26) every window of hiss was at 78 % and sliced, 31 ms of work
     * each hop, and the floor, tracked only outside the attempts, stayed
     * there for ever */
    if (!quieted)
        e->noise_rms += (e->lvl.rms - e->noise_rms) >> 5;
    if (!is_burst) {
        e->defer = 0;
        return SARSAT_EV_NONE;
    }

    if (e->total < e->rearm_at)
        return SARSAT_EV_NONE;

    /* Slicing a window takes longer than the capture buffers hold on the
     * slower MCUs (HA2, this radio: half a buffer = 50 ms), and the samples that
     * come in meanwhile are lost. A window is quiet enough to be tried once
     * part of the burst is in it: the attempt then fell in the middle of the
     * message and cut 50-100 ms out of it, never decoded (HA2 2026-12-26, a
     * bench generator with a 300 ms carrier: 0 burst in 50 decoded, 5 in 5
     * with this). So wait until the last hop sounds like hiss again: the
     * burst is over, whole in the window, and the work is done while
     * nothing is on the air. Not for ever: a level that stays down (or a
     * receiver muted between bursts) is tried as before. */
    if (!no_hiss && e->defer < SARSAT_ENGINE_DEFER_MAX) {
        const int16_t *t = w + (n - e->hop);
        uint64_t sq = 0;
        for (int i = 0; i < e->hop; i++) sq += (uint64_t)((int64_t)t[i] * t[i]);
        uint32_t tail = isqrt_u64(sq / (unsigned)e->hop);
        if ((long)tail * 100 < (long)e->noise_rms * CFG_BURST_QUIET_PCT) {
            e->defer++;
            return SARSAT_EV_NONE;
        }
    }
    e->defer = 0;
    e->n_bursts++;

    /* AGC: normalise the (quiet) beacon audio to CFG_AGC_TARGET RMS, applied
     * on the fly by the slicer so the window itself is not modified */
    int32_t gnum = 1, gden = 1;
    if (e->lvl.rms > 100) { gnum = CFG_AGC_TARGET; gden = e->lvl.rms; }

    sarsat_result_t *rp = &e->scratch;
    int rc = sarsat_decode_window(w, n, e->rate, gnum, gden, rp);
#ifdef SARSAT_PULSE_DECODER
    /* third decoder, on the pulses of the phase steps (sarsat_pulse.c) */
    rc = sarsat_pulse_second(rc, w, n, e->rate, rp);
#endif

    if (rc == 0) {
        e->n_nosync++;
        return SARSAT_EV_NOSYNC;
    }
    if (rc < 0) {
        /* No rearm: the next window, one hop later, holds the same burst at
         * another offset and may well slice it cleanly. */
        e->n_bchfail++;
        return SARSAT_EV_BCH_FAIL;
    }

    /* "BCH OK" on pure noise shows up as an all-zero hex ID: no real beacon
     * has one (country/protocol fields are never all zero). */
    {
        bool all_zero = true;
        for (const char *p = rp->hex_id; *p; p++)
            if (*p != '0') { all_zero = false; break; }
        if (all_zero || rp->hex_id[0] == '\0') {
            e->rearm_at = e->total + ((uint64_t)e->rate * 500) / 1000;
            return SARSAT_EV_REJECTED;
        }
    }

    /* A corrected decode is only trusted when another (overlapping) window
     * reproduces the same id + position: a real burst spans several windows,
     * a noise coincidence does not. See sarsat_decoder.c for the rationale. */
    if (rp->info.bch1_fixed || rp->info.bch2_fixed) {
        bool confirmed = e->pending_valid &&
                         strcmp(rp->hex_id, e->pending_id) == 0 &&
                         rp->info.lat == e->pending_lat &&
                         rp->info.lon == e->pending_lon &&
                         (e->total - e->pending_at) <
                             ((uint64_t)e->rate * SARSAT_ENGINE_WINDOW_MS) / 1000;
        if (!confirmed) {
            strncpy(e->pending_id, rp->hex_id, sizeof(e->pending_id) - 1);
            e->pending_id[sizeof(e->pending_id) - 1] = 0;
            e->pending_lat   = rp->info.lat;
            e->pending_lon   = rp->info.lon;
            e->pending_at    = e->total;
            e->pending_valid = true;
            return SARSAT_EV_PENDING;
        }
        e->pending_valid = false;
    }

    /* de-dup: the beacon re-transmits every ~50 s */
    bool repeat = e->have_decode && strcmp(rp->hex_id, e->last_id) == 0 &&
                  (e->total - e->last_decode_at) < (uint64_t)e->rate * CFG_DEDUP_S;
    strncpy(e->last_id, rp->hex_id, sizeof(e->last_id) - 1);
    e->last_id[sizeof(e->last_id) - 1] = 0;
    e->last_decode_at = e->total;
    e->have_decode    = true;

    e->result      = *rp;
    e->result_seq++;
    e->last_repeat = repeat;
    e->rearm_at    = e->total + ((uint64_t)e->rate * CFG_REARM_MS) / 1000;

    if (repeat) { e->n_repeat++;  return SARSAT_EV_REPEAT;  }
    e->n_decoded++;
    return SARSAT_EV_DECODED;
}
