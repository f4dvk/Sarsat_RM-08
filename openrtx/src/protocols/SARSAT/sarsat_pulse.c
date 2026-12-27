/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sarsat_pulse.c -- pulse decoder of a SARSAT window.
 *
 * On the Retevis HA2 the audio reaches the MCU high-passed (about 1 kHz, the
 * tap was made for the 1200 / 2200 Hz of APRS), on the audio output of the
 * BK4819 as on its discriminator output. A phase step of the beacon, which a
 * discriminator turns into a pulse, arrives as a pulse with an undershoot on
 * both sides and no area left (measured 2026-12-26, 12 kHz: -95 33 250 -33
 * -115 -67). The phase waveform cannot be integrated back from it (the
 * stream receiver of dec406_stream.c never locks), but the pulses are there,
 * one for each phase step, positive up, negative down.
 *
 * Biphase-L has a step in the middle of every bit, down for a 1 and up for a
 * 0: the sign of the pulse in the middle of a bit IS the bit. Between two
 * equal bits there is a step back (up between two 1, down between two 0),
 * none between two different bits. So:
 *   1. matched filter on the pulse, one value a sample;
 *   2. half-bit clock: the phase, out of rate/800, with the most energy in
 *      the quiet part of the window (the burst captures the receiver);
 *   3. preamble and frame sync looked for on the middle pulses, both
 *      alignments, both polarities, normal and self-test;
 *   4. the 144 bits by a two-state Viterbi on the middle and boundary
 *      pulses. A pulse much stronger than the others is an FM click, not
 *      data: it is erased (worth nothing) instead of deciding the bit, the
 *      pulses around it then do. On the bursts the window slicer missed on
 *      the air: 6, 4 and 0 bits wrong by the sign alone, 2, 1 and 0 this way.
 *   5. BCH and fields by sarsat_decode_bits(), as the other decoders.
 *
 * Radtel RM-08 (2026-12-26): the same there, the audio of its BK4829 reaches
 * the MCU high-passed too, a step gives a lobe one way then a stronger one
 * the other way (captured at 12 kHz: -86 -154 -80 119 229 143). With its
 * own taps, host bench on bursts made of that pulse, 40 a noise level: the
 * two window decoders alone 38, 10, 0, 0, 0 for a noise of 70, 90, 110, 130,
 * 150; with this one 40, 40, 40, 37, 20 (about 5 dB), no wrong ID; nothing
 * out of 150 silent carriers.
 * Its tables are not static there: sarsat_pulse_set_work() hands them, from
 * the arena of the decoders, for the time SARSAT is the mode.
 */
#include "protocols/SARSAT/sarsat_pulse.h"
#include <string.h>

#define HALF_RATE   800         /* half-bits a second                         */
#define BLOCK_HALF  10          /* energy blocks: 10 half-bits (12.5 ms)       */
#define ERASE_PCT   150         /* a pulse above 1.5 x the usual one: a click  */
#define CLIP_PCT    120         /* others clipped at 1.2 x                     */
#define SYNC_MIN    70          /* preamble + sync correlation wanted, %       */
#define UNIT        64          /* the usual pulse, in the Viterbi             */

/* the pulse of the HA2 at 12 kHz, zero sum (the offset of the carrier, which
 * moves the mean during the burst, does not go through) */
#if defined(PLATFORM_RM08)
/* the pulse of the RM-08, the strong lobe at TAPOFF */
#define TAPN   6
#define TAPOFF 4
static const int8_t tap12k[TAPN] = { -58, -92, -55, 46, 100, 59 };
#else
#define TAPN   5
#define TAPOFF 2
static const int8_t tap12k[TAPN] = { -40, 10, 95, -15, -50 };
#endif

#define NBLK ((SARSAT_PULSE_MAX_HALF / BLOCK_HALF) + 1)

/* the tables of one decode: 2.6 KB */
typedef struct {
    int16_t  hb[SARSAT_PULSE_MAX_HALF];     /* matched filter, one a half-bit */
    uint32_t en[NBLK];
    int16_t  mid[144], bnd[144];
    uint8_t  back[144][2];
    uint8_t  quietBlk[NBLK];
} pulse_work_t;

static pulse_work_t *W = NULL;
uint32_t sarsat_pulse_count = 0;

int sarsat_pulse_work_bytes(void) { return (int)sizeof(pulse_work_t); }
void sarsat_pulse_set_work(void *buf) { W = (pulse_work_t *)buf; }

#define hb       (W->hb)
#define quietBlk (W->quietBlk)

static int32_t mf(const int16_t *s, int n, int i)
{
    if (i < TAPOFF || i - TAPOFF + TAPN > n) return 0;
    int32_t a = 0;
    for (int k = 0; k < TAPN; k++) a += (int32_t)tap12k[k] * s[i - TAPOFF + k];
    return a / 128;
}

static int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }

/* Viterbi over nb bits from mid[] (bit 1: negative) and bnd[] (between bit i
 * and i + 1: positive between two 1, negative between two 0, nothing
 * otherwise), both scaled to UNIT and already erased / clipped. */
static void viterbi(const int16_t *mid, const int16_t *bnd, int nb, uint8_t *bits)
{
    uint8_t (*back)[2] = W->back;
    int32_t cost[2];
    cost[0] = (int32_t)(mid[0] - UNIT) * (mid[0] - UNIT);
    cost[1] = (int32_t)(mid[0] + UNIT) * (mid[0] + UNIT);
    for (int i = 1; i < nb; i++) {
        int32_t nc[2];
        for (int b = 0; b < 2; b++) {
            int32_t em = mid[i] - (b ? -UNIT : UNIT);
            int32_t best = 0; uint8_t from = 0;
            for (int a = 0; a < 2; a++) {
                int32_t ex = (a != b) ? 0 : (a ? UNIT : -UNIT);
                int32_t d  = bnd[i - 1] - ex;
                int32_t c  = cost[a] + d * d;
                if (a == 0 || c < best) { best = c; from = (uint8_t)a; }
            }
            nc[b] = best + em * em;
            back[i][b] = from;
        }
        cost[0] = nc[0]; cost[1] = nc[1];
    }
    int b = (cost[1] < cost[0]) ? 1 : 0;
    for (int i = nb - 1; i >= 0; i--) {
        bits[i] = (uint8_t)b;
        if (i > 0) b = back[i][b];
    }
}

/* ---- Chase decoding -------------------------------------------------------
 * When the BCH does not take the frame of the Viterbi: the bits it is the
 * least sure of are known (what the path would cost with the bit the other
 * way, its neighbours kept). The CHASE_K weakest of a field are flipped in
 * every combination, the BCH left to fix one more bit at most, and of the
 * code words reached that way the cheapest is kept. */
#define CHASE_K1     6      /* weakest bits tried in the first field (82 bits) */
#define CHASE_K2     4      /* in the second (38 bits, 12 check bits only)     */
#ifndef CHASE_MAXCOST
#define CHASE_MAXCOST (6 * UNIT * UNIT)
#endif

uint32_t sarsat_pulse_chase = 0;        /* frames it gave */
int32_t  sarsat_pulse_lastcost = 0;

static int32_t bitcost(const int16_t *mid, const int16_t *bnd, const uint8_t *bits,
                       int nb, int i, int b)
{
    int32_t d = mid[i] - (b ? -UNIT : UNIT);
    int32_t c = d * d;
    if (i > 0) {
        int a = bits[i - 1];
        d = bnd[i - 1] - ((a != b) ? 0 : (a ? UNIT : -UNIT));
        c += d * d;
    }
    if (i + 1 < nb) {
        int a = bits[i + 1];
        d = bnd[i] - ((a != b) ? 0 : (b ? UNIT : -UNIT));
        c += d * d;
    }
    return c;
}

static uint32_t synd_bits(const uint8_t *b, int n, uint32_t gen, int r)
{
    uint32_t reg = 0;
    for (int i = 0; i < n; i++) {
        reg = (reg << 1) | b[i];
        if (reg >> r) reg ^= gen;
    }
    return reg;
}

/* The format flag (bit 25, first of the first field) read 0, "short frame",
 * by mistake: the field is a code word, or one bit from one, once the flag is
 * put to 1. A long frame read as a short one has a good first field and
 * gives another identifier (host bench at the limit, 4 in 80 bursts). */
static int flag_wrong(const uint8_t *bits)
{
    const int n = 82, r = 21; const uint32_t gen = 0x26D9E3u;
    uint32_t s = synd_bits(bits + 24, n, gen, r);
    if (s == 0) return 0;
    uint32_t reg = 1, s0 = 0;
    for (int p = n - 1; p >= 0; p--) {      /* syndrome of the flag alone */
        if (p == 0) s0 = reg;
        reg <<= 1; if (reg >> r) reg ^= gen;
    }
    s ^= s0;
    if (s == 0) return 1;
    reg = 1;
    for (int p = n - 1; p >= 1; p--) {
        if (reg == s) return 1;
        reg <<= 1; if (reg >> r) reg ^= gen;
    }
    return 0;
}

/* One field, bits[base .. base + n - 1]. Returns the bits changed (they are
 * changed in bits[]), 0 when the field was good, -1 when nothing was found;
 * *cost: what the change costs on the Viterbi scale. */
static int chase_field(uint8_t *bits, int nb, const int16_t *mid, const int16_t *bnd,
                       int base, int n, uint32_t gen, int r, int K, int maxflip,
                       int fix, int32_t *cost)
{
    *cost = 0;
    uint32_t s0 = synd_bits(bits + base, n, gen, r);
    if (s0 == 0) return 0;

    /* the K weakest bits */
    int     idx[CHASE_K1];
    int32_t rel[CHASE_K1];
    uint32_t ws[CHASE_K1];
    for (int k = 0; k < K; k++) { idx[k] = -1; rel[k] = 0x7fffffff; }
    for (int i = 0; i < n; i++) {
        int g = base + i;
        int32_t c = bitcost(mid, bnd, bits, nb, g, !bits[g]) - bitcost(mid, bnd, bits, nb, g, bits[g]);
        int k = K - 1;
        if (c >= rel[k]) continue;
        while (k > 0 && rel[k - 1] > c) { rel[k] = rel[k - 1]; idx[k] = idx[k - 1]; k--; }
        rel[k] = c; idx[k] = i;
    }
    /* syndrome of one bit at local place p: x^(n-1-p) mod gen */
    for (int k = 0; k < K; k++) {
        uint32_t reg = 1;
        for (int j = 0; j < n - 1 - idx[k]; j++) { reg <<= 1; if (reg >> r) reg ^= gen; }
        ws[k] = reg;
    }

    int32_t best = 0x7fffffff; int bestPat = -1, bestFix = -1;
    for (int pat = 0; pat < (1 << K); pat++) {
        uint32_t s = s0; int32_t c = 0; int nf = 0;
        for (int k = 0; k < K; k++) if (pat & (1 << k)) { s ^= ws[k]; c += rel[k]; nf++; }
        if (nf > maxflip || c >= best) continue;
        if (s == 0) { best = c; bestPat = pat; bestFix = -1; continue; }
        if (!fix) continue;
        /* one more bit, anywhere in the field */
        uint32_t reg = 1;
        for (int p = n - 1; p >= 0; p--) {
            if (reg == s) {
                int in = 0;
                for (int k = 0; k < K; k++) if (idx[k] == p) in = 1;
                if (!in) {
                    int g = base + p;
                    int32_t cc = c + bitcost(mid, bnd, bits, nb, g, !bits[g]) - bitcost(mid, bnd, bits, nb, g, bits[g]);
                    if (cc < best) { best = cc; bestPat = pat; bestFix = p; }
                }
                break;
            }
            reg <<= 1; if (reg >> r) reg ^= gen;
        }
    }
    if (bestPat < 0) return -1;
    int nf = 0;
    for (int k = 0; k < K; k++) if (bestPat & (1 << k)) { bits[base + idx[k]] ^= 1; nf++; }
    if (bestFix >= 0) { bits[base + bestFix] ^= 1; nf++; }
    *cost = best;
    return nf;
}

static int chase(uint8_t *bits, int nb, const int16_t *mid, const int16_t *bnd,
                 sarsat_result_t *out)
{
    int32_t c1 = 0, c2 = 0;
    int n1 = chase_field(bits, nb, mid, bnd, 24, 82, 0x26D9E3u, 21, CHASE_K1, CHASE_K1, 1, &c1);
    if (n1 < 0) return -1;
    if (bits[24] && nb < 144) return -1;    /* long frame, its end not in the window */
    int len = bits[24] ? 144 : 112;
    int n2 = 0;
    if (len == 144) {
        /* (an orbitography frame has no second code: sarsat_decode_bits()
         * does not look at it, whatever was done here) */
        uint8_t keep[38];
        memcpy(keep, bits + 106, 38);
        n2 = chase_field(bits, nb, mid, bnd, 106, 38, 0x1539u, 12, CHASE_K2, 2, 0, &c2);
        if (n2 < 0) { memcpy(bits + 106, keep, 38); n2 = 0; }
    }
    if (n1 + n2 == 0) return -1;            /* nothing changed: already refused */
    if (c1 + c2 > CHASE_MAXCOST) return -1;
    if (sarsat_decode_bits(bits, len, out) != 1) return -1;
    /* the bits changed here are corrected bits: counted with those of the
     * BCH, the engine then waits for the next window to say the same */
    n1 += out->info.bch1_fixed; n2 += out->info.bch2_fixed;
    if (n2 > 1 && out->info.bch2_fixed > 1) return -1;
    out->info.bch1_fixed = (uint8_t)(n1 > 2 ? 2 : n1);
    out->info.bch2_fixed = (uint8_t)(n2 > 1 ? 1 : n2);
    sarsat_pulse_chase++;
    sarsat_pulse_lastcost = c1 + c2;
    return 1;
}

/* a pulse to the Viterbi scale: erased when it is a click, clipped */
static int16_t scale(int32_t v, int32_t usual)
{
    int32_t a = iabs32(v);
    if (a * 100 > usual * ERASE_PCT) return 0;
    int32_t q = (v * UNIT) / usual;
    int32_t lim = (UNIT * CLIP_PCT) / 100;
    if (q > lim) q = lim;
    if (q < -lim) q = -lim;
    return (int16_t)q;
}

/* one clock phase: hb[] filled, then sync search and decode. */
static int try_phase(const int16_t *s, int n, int spb, int k0, sarsat_result_t *out)
{
    static const char syn[2][25] = { "111111111111111000101111",
                                     "111111111111111011010000" };
    int nh = (n - k0) / spb;
    if (nh > SARSAT_PULSE_MAX_HALF) nh = SARSAT_PULSE_MAX_HALF;
    for (int i = 0; i < nh; i++) {
        int32_t v = mf(s, n, k0 + i * spb);
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        hb[i] = (int16_t)v;
    }

    int found = 0;
    /* candidates: alignment x polarity x sync word, the best position of
     * each, tried from the best correlation down */
    struct { int32_t pct; int16_t pos; uint8_t al, inv, st; } cand[8];
    int nc = 0;
    for (int al = 0; al < 2; al++) {
        int nm = (nh - al) / 2;                 /* middle pulses: hb[al + 2j] */
        for (int inv = 0; inv < 2; inv++) {
            for (int st = 0; st < 2; st++) {
                int32_t bestPct = -1000; int bestPos = -1;
                for (int j = 0; j + 112 <= nm; j++) {
                    /* in the quiet part only */
                    int h0 = al + 2 * j;
                    if (!quietBlk[h0 / BLOCK_HALF] || !quietBlk[(h0 + 47) / BLOCK_HALF]) continue;
                    int32_t num = 0, den = 0;
                    for (int k = 0; k < 24; k++) {
                        int32_t v = hb[h0 + 2 * k];
                        if (inv) v = -v;
                        num += (syn[st][k] == '1') ? -v : v;
                        den += iabs32(v);
                    }
                    if (den < 24) continue;
                    int32_t pct = (num * 100) / den;
                    if (pct > bestPct) { bestPct = pct; bestPos = j; }
                }
                if (bestPos >= 0 && bestPct >= SYNC_MIN) {
                    cand[nc].pct = bestPct; cand[nc].pos = (int16_t)bestPos;
                    cand[nc].al = (uint8_t)al; cand[nc].inv = (uint8_t)inv;
                    cand[nc].st = (uint8_t)st; nc++;
                }
            }
        }
    }

    /* Only the best one and those within 5 points of it: each try of a wrong
     * alignment is a draw at the BCH lottery (a short self-test frame came
     * out of a normal long one at the limit, host bench). */
    int32_t top = -1000;
    for (int i = 0; i < nc; i++) if (cand[i].pct > top) top = cand[i].pct;
    while (nc > 0) {
        int bi = 0;
        for (int i = 1; i < nc; i++) if (cand[i].pct > cand[bi].pct) bi = i;
        if (cand[bi].pct < top - 5) break;
        int al = cand[bi].al, inv = cand[bi].inv, st = cand[bi].st, j = cand[bi].pos;
        cand[bi] = cand[--nc];

        int nm = (nh - al) / 2;
        int nb = (j + 144 <= nm) ? 144 : 112;
        int16_t *mid = W->mid, *bnd = W->bnd;
        /* the usual pulse: mean of the middle ones, then without the clicks */
        int32_t sum = 0;
        for (int i = 0; i < nb; i++) sum += iabs32(hb[al + 2 * (j + i)]);
        int32_t mean = sum / nb, usual = 0, cnt = 0;
        for (int i = 0; i < nb; i++) {
            int32_t a = iabs32(hb[al + 2 * (j + i)]);
            if (a <= 2 * mean) { usual += a; cnt++; }
        }
        if (cnt == 0) continue;
        usual /= cnt;
        if (usual < 4) continue;
        for (int i = 0; i < nb; i++) {
            int32_t m = hb[al + 2 * (j + i)];
            int   bix = al + 2 * (j + i) + 1;
            int32_t b = (bix < nh) ? hb[bix] : 0;
            if (inv) { m = -m; b = -b; }
            mid[i] = scale(m, usual);
            bnd[i] = scale(b, usual);
        }
        uint8_t bits[144];
        viterbi(mid, bnd, nb, bits);
        /* the 24 bits the search locked on are known: the decision must
         * give them back, two wrong at most (as the stream receiver asks of
         * its lock), then they are put right. A place that merely looks
         * like them in the middle of the data does not pass. */
        int bad = 0;
        for (int i = 0; i < 24; i++) if (bits[i] != (uint8_t)(syn[st][i] - '0')) bad++;
        if (bad > 2) { found = -1; continue; }
        for (int i = 0; i < 24; i++) bits[i] = (uint8_t)(syn[st][i] - '0');
        if (!bits[24] && flag_wrong(bits)) bits[24] = 1;
        /* a long frame whose end is not in the window is not a short one */
        if (bits[24] && nb < 144) { found = -1; continue; }
        int len = bits[24] ? 144 : 112;
        int rc = sarsat_decode_bits(bits, len, out);
        if (rc == 1 && out->info.bch1_fixed < 3 && out->info.bch2_fixed < 2) return 1;
#ifndef SARSAT_NO_CHASE
        if (chase(bits, nb, mid, bnd, out) == 1) return 1;
#endif
        if (rc == 1) return 1;      /* corrected to the limit: the caller's to refuse */
        found = -1;
    }
    return found;
}

int sarsat_pulse_window(const int16_t *s, int n, int rate, sarsat_result_t *out)
{
    memset(out, 0, sizeof(*out));
    if (W == NULL) return 0;
    if (rate != 12000) return 0;            /* the pulse shape is that of 12 kHz */
    const int spb = rate / HALF_RATE;       /* samples a half-bit */

    /* quiet part: blocks well under the loudest ones (the hiss) */
    const int blen = spb * BLOCK_HALF;
    int nblk = n / blen;
    if (nblk > NBLK - 1) nblk = NBLK - 1;
    uint32_t *en = W->en;
    uint32_t emax = 0;
    for (int b = 0; b < nblk; b++) {
        uint64_t sq = 0; int32_t sm = 0;
        const int16_t *p = s + b * blen;
        for (int i = 0; i < blen; i++) { sm += p[i]; sq += (uint64_t)((int64_t)p[i] * p[i]); }
        int32_t mean = sm / blen;
        uint32_t e = (uint32_t)(sq / (unsigned)blen) - (uint32_t)(mean * mean);
        en[b] = e;
        if (e > emax) emax = e;
    }
    memset(quietBlk, 0, NBLK);
    int nq = 0;
    for (int b = 0; b < nblk; b++)
        if ((uint64_t)en[b] * 10 < (uint64_t)emax * 7) { quietBlk[b] = 1; nq++; }
    if (nq < 20) return 0;                  /* less than 250 ms of quiet: no burst */

    /* half-bit clock: energy of the matched filter by phase, quiet part only.
     * (blocks are counted in half-bits from sample 0: the phase k0 shifts
     * them by less than one half-bit, which does not matter here) */
    uint32_t fold[40];
    if (spb > 40) return 0;
    for (int k = 0; k < spb; k++) fold[k] = 0;
    for (int b = 0; b < nblk; b++) {
        if (!quietBlk[b]) continue;
        for (int i = b * blen; i < (b + 1) * blen; i++)
            fold[i % spb] += (uint32_t)iabs32(mf(s, n, i));
    }
    int order[3] = { 0, 0, 0 };
    for (int k = 1; k < spb; k++) if (fold[k] > fold[order[0]]) order[0] = k;
    /* then its two neighbours, the stronger first */
    int kl = (order[0] + spb - 1) % spb, kr = (order[0] + 1) % spb;
    if (fold[kl] >= fold[kr]) { order[1] = kl; order[2] = kr; }
    else                      { order[1] = kr; order[2] = kl; }

    int found = 0;
    for (int t = 0; t < 3; t++) {
        int rc = try_phase(s, n, spb, order[t], out);
        if (rc == 1) return 1;
        if (rc < 0) found = -1;
    }
    return found;
}

/* What sarsat_engine_process() does with the answer of the window slicers
 * (rc: 1 frame, 0 no sync, -1 BCH), kept here, out of the fast part of the
 * flash where the engine is: once a burst.
 * A field corrected to the limit of its code (3 bits of the first, 2 of the
 * second) is as often a wrong code word reached from more errors than that:
 * not taken, from the slicers (host bench at the limit: 1 wrong ID in 30
 * bursts, the next window slicing the same samples the same way "confirmed"
 * it) nor from here. Then the pulse decoder when the slicers found nothing
 * good. No gate on how quiet the window is: a weak burst leaves it at
 * 55-80 % of the floor, and a gate at 60 or 75 % lost a third of the decodes
 * at the limit (HA2, host bench). */
int sarsat_pulse_second(int rc, const int16_t *s, int n, int rate, sarsat_result_t *rp)
{
    if (W == NULL) return rc;
    if (rc == 1 && (rp->info.bch1_fixed >= 3 || rp->info.bch2_fixed >= 2)) rc = -1;
    if (rc != 1) {
        int pr = sarsat_pulse_window(s, n, rate, rp);
        if (pr == 1 && (rp->info.bch1_fixed >= 3 || rp->info.bch2_fixed >= 2)) pr = -1;
        if (pr == 1) { rc = 1; sarsat_pulse_count++; }
        else if (pr < 0 && rc == 0) rc = -1;
    }
    return rc;
}
