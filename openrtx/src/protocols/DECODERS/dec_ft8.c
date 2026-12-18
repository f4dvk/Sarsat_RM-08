/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_ft8.c -- FT8 decoder for the RM-08 HF receiver (dec_ft8.h).
 *
 * The audio of the SI4732 (USB) reaches the ADC input of the decoders. It is
 * captured at 12.8 kHz, brought to 6.4 kHz by a half-band filter; one FT8
 * symbol (0.16 s) is then 1024 samples. Every half symbol (80 ms) the last
 * 1024 samples (no window: the tones of a symbol are orthogonal over it)
 * give a 1024-point FFT, bins of 6.25 Hz, the tone spacing: one row of the
 * waterfall of the slot, 440 columns from 200 to 2950 Hz, 4 bits each (3 dB
 * steps above the median of the row, the noise), for the first 88 symbols
 * (14.08 s): 41.5 kB of the 52 kB of the decoder arena, the FFT buffers
 * (7 kB) too, with the audio stream: 51 kB. (They came from the heap, which
 * the code overlays of the RM-08 made shorter: no waterfall, 2026-12-07.)
 * The rows are kept on the
 * grid of the slot (20 ms after its start: a signal on time starts at
 * symbol 3).
 *
 * Bench (2026-12-06, the 22 recordings of ft8_lib, 362 messages decoded by
 * WSJT-X): one row per symbol 116 messages, with half symbols 176, with
 * half bins as well 217 (twice the memory: does not fit); 4-bit levels in
 * 3 dB steps lose nothing against 8 bits. Synthetic signal: decoded down to
 * -16 dB (2500 Hz) at any time offset, -18 dB most of the time.
 *
 * At the 88th symbol the slot is decoded, a step at each call (the rtx
 * thread must not be held): the Costas arrays are searched for (score of
 * ft8_lib: the expected tone against its neighbours in frequency and time),
 * the best 40 candidates are decoded -- likelihoods of the 174 bits from the
 * Gray-coded tones, LDPC by normalised min-sum in integers, CRC-14 -- and
 * unpacked into text by ft8_lib (message.c). It is done before the next
 * slot begins.
 *
 * What it gives up against WSJT-X, for the memory: no half bins (a signal
 * between two bins loses a few dB), no subtraction of the decoded signals,
 * no second pass: about half of what WSJT-X decodes, nearly all of it above
 * -15 dB.
 *
 * FT4 (2026-12-09): the same file compiled a second time with FTX_FT4
 * defined (dec_ft4.c). Slots of 7.5 s, 4 tones 20.83 Hz apart, 105 symbols
 * of 48 ms (ramp, 4 sync blocks of 4 symbols 33 apart, 87 data symbols of 2
 * bits, ramp), the transmission due 0.3 s into the slot (WSJT-X starts its
 * audio there). The audio is taken at 32000/3 Hz (TIM2: 120 MHz / 11250),
 * not decimated: a symbol is then 512 samples; half bins (FOSR 2) and half
 * symbols give rows of 264 columns every 24 ms, 138 symbols of the slot
 * kept: 36.4 kB. The 77-bit payload is XORed with a fixed sequence before
 * its CRC (WSJT-X, to avoid long runs of zeros): undone after the check.
 *
 * Compiled for the FPU (meson.build, rm08_fpu_files): rtx thread only.
 * The FT8 tables, CRC and message unpacking are those of ft8_lib by Karlis
 * Goba (MIT licence, lib/ft8_lib); the signal processing here is not theirs.
 */
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/dec_mem.h"
#include "protocols/DECODERS/dec_ft8.h"
#include "interfaces/delays.h"
#include "ft8/constants.h"
#include "ft8/crc.h"
#include "ft8/message.h"
#ifdef FT8_HOST_DEBUG
#include <stdio.h>
#endif

#ifdef FTX_FT4
/* ---- FT4 ---- */
#define FS_IN     10667u                /* asked; the timer gives 32000/3 */
#define DECIM     1                     /* taken as it comes              */
#define SYM       512u                  /* one symbol (48 ms)             */
#define SYM_MS    48
#define SLOT_MS   7500
#define START_MS  300                   /* transmission due (dt 0)        */
#define IMS_NUM   3                     /* ms = input samples * 3 / 32    */
#define IMS_DEN   32
#define DMS_NUM   3                     /* the same after the decimation  */
#define DMS_DEN   32
#define NTONE     4
#define HZ_NUM    125                   /* a bin: 125 / 6 Hz              */
#define HZ_DEN    6
#define SNR_OFF   21                    /* 20.8 Hz -> 2500 Hz             */
#define NSYNC     16                    /* sync symbols                   */
#define NDATA     FT4_ND
#ifndef FOSR
#define FOSR      2                     /* columns per 20.8 Hz            */
#endif
#define K0B       10u                   /* first bin: 208 Hz              */
#ifndef NBIN
#define NBIN      132u                  /* to 2958 Hz                     */
#endif
#define NSYM      138u                  /* symbols kept of each slot      */
#define UIROW     4                     /* rows a screen row (96 ms)      */
#define DEC_NAME  "FT4"
#define DEC_SYMBOL dec_ft4
#else
/* ---- FT8 ---- */
#define FS_IN     12800u
#define DECIM     2                     /* half-band to 6400 Hz           */
#define SYM       1024u                 /* one symbol at 6400 Hz          */
#define SYM_MS    160
#define SLOT_MS   15000
#define START_MS  500
#define IMS_NUM   5                     /* ms = input samples * 5 / 64    */
#define IMS_DEN   64
#define DMS_NUM   5                     /* decimated: * 5 / 32            */
#define DMS_DEN   32
#define NTONE     8
#define HZ_NUM    25                    /* a bin: 25 / 4 Hz               */
#define HZ_DEN    4
#define SNR_OFF   26                    /* 6.25 Hz -> 2500 Hz             */
#define NSYNC     21
#define NDATA     FT8_ND
#ifndef FOSR
#define FOSR      1                     /* columns per 6.25 Hz            */
#endif
#define K0B       32u                   /* first bin: 200 Hz              */
#ifndef NBIN
#define NBIN      440u                  /* 6.25 Hz bins, to 2950 Hz       */
#endif
#define NSYM      88u                   /* symbols kept of each slot      */
#define UIROW     2                     /* a screen row a symbol          */
#define DEC_NAME  "FT8"
#define DEC_SYMBOL dec_ft8
#endif
#ifndef TOSR
#define TOSR      2                     /* rows per symbol                */
#endif
#define HOP       (SYM / TOSR)          /* samples between rows           */
#define NFFT      (SYM * FOSR)          /* zero-padded when FOSR = 2      */
#define NCPX      (NFFT / 2u)           /* complex FFT of the real one    */
#define K0        (K0B * FOSR)          /* first column                   */
#define NCOL      (NBIN * FOSR)
#define NROW      (NSYM * TOSR)
#ifdef FT8_BYTE                         /* host bench: 8-bit levels       */
#define ROWB      NCOL
#undef  QSTEP
#define QSTEP     1
#else
#define ROWB      (NCOL / 2u)           /* bytes of a row, 4 bits a column */
#endif
#ifdef FTX_FT4
/* the rows start 0.2 s before the slot (its predecessor is being decoded
 * by then): with the clock following the median time offset, the stations
 * a little early were lost at the start of the slot (bench, 2026-12-09) */
#define GRID_MS   (-200)                /* first row before the slot start */
#define TMIN      (-2 * TOSR)           /* rows: symbol 0 from -2 symbols */
#define TMAX      (36 * TOSR)           /* ...to 36 (dt -0.55..+1.23 s)   */
#define TPER      16                    /* time offsets searched per call */
#else
#define GRID_MS   20                    /* first row after the slot start */
#define TMIN      (-2 * TOSR)           /* rows: symbol 0 from -2 symbols */
#define TMAX      (18 * TOSR)           /* ...to 18 (dt -0.8..+2.4 s)     */
#define TPER      6                     /* time offsets searched per call */
#endif
#ifndef MAXCAND
#define MAXCAND   64
#endif
#ifndef LDPC_IT
#define LDPC_IT   30
#endif
#define MAXMSG    32                    /* messages of one slot           */
#define PER_CALL  12                    /* candidates decoded per call    */
#ifndef FT8_WIN
#define FT8_WIN   0                     /* 0 none (rectangular), 1 Hann   */
#endif
#ifndef QSTEP
#define QSTEP     6                     /* a level: 6 x 0.5 dB = 3 dB     */
#endif
#ifndef QLOW
#define QLOW      12                    /* level 0: 6 dB under the floor  */
#endif
#ifndef MINDB10
#define MINDB10   35                    /* candidates from 3.5 dB of sync */
#endif
#define MINSCORE  ((MINDB10 * 16) / (QSTEP * 5))  /* x16 levels         */

#if DECIM == 2
/* half-band low-pass 12.8 -> 6.4 kHz, Q15, 19 taps (Blackman): the centre
 * 16384 and the odd taps; -0.9 dB at 2.5 kHz, -20 dB at 3.9 kHz */
static const int32_t hbTap[5] = { 10087, -2559, 864, -238, 38 };
#define HB_LEN 19
#endif

/* the sync symbols: i-th one (0..NSYNC-1), its symbol and its tone */
static inline int syncSym(int i)
{
    #ifdef FTX_FT4
    return 1 + 33 * (i >> 2) + (i & 3);         /* 4 blocks of 4, 33 apart */
    #else
    return 36 * (i / 7) + (i % 7);              /* 3 blocks of 7, 36 apart */
    #endif
}

static inline int syncTone(int i)
{
    #ifdef FTX_FT4
    return kFT4_Costas_pattern[i >> 2][i & 3];
    #else
    return kFT8_Costas_pattern[i % 7];
    #endif
}

/* position of symbol i in its sync block, and the length of a block */
#ifdef FTX_FT4
#define SYNC_POS(i)  ((i) & 3)
#define SYNC_LEN     4
#else
#define SYNC_POS(i)  ((i) % 7)
#define SYNC_LEN     7
#endif

/* the d-th data symbol */
static inline int dataSym(int d)
{
    #ifdef FTX_FT4
    return d + ((d < 29) ? 5 : ((d < 58) ? 9 : 13));
    #else
    return (d < 29) ? (7 + d) : (43 + d - 29);
    #endif
}

typedef struct { int16_t score; int16_t t; uint16_t f; } cand_t;

/* in the decoder arena */
typedef struct
{
    uint8_t   wf[NROW][ROWB];           /* the slot                       */
    #if DECIM == 2
    int16_t   hb[HB_LEN];
    uint8_t   hbPos, odd;
    #endif
    uint8_t   uiN;                      /* rows since the last screen row */
    uint16_t  nbuf, skip;
    int32_t   dc;                       /* rest level, Q8                 */
    uint32_t  dcnt;                     /* decimated samples so far       */
    uint32_t  icnt;                     /* input samples so far           */
    long long t0;                       /* tick of decimated sample 0     */
    bool      t0set, haveSlot, decoded;
    long long slot;                     /* slot being filled              */
    uint8_t   step, ncand, ci, nmsg;
    uint32_t  dSod;                     /* second of the day of the slot decoded */
    uint16_t  hash[MAXMSG];
    int16_t   dts[MAXMSG];              /* their time offsets, ms         */
    cand_t    cand[MAXCAND];
    int16_t   sc[NCOL];                 /* scores of one time offset; also
                                         * the levels of a row (0.5 dB)   */
    int16_t   c2v[FTX_LDPC_M][7];
    int16_t   llr[FTX_LDPC_N];
    int32_t   tot[FTX_LDPC_N];
    uint8_t   row[FT8_UI_BINS];
}
ft8_t;

/* in the decoder arena too */
typedef struct
{
    float     re[NCPX], im[NCPX];       /* FFT                            */
    float     q[NFFT / 4u + 1u];        /* sin(2 pi i / NFFT), a quarter  */
    int16_t   buf[SYM];                 /* decimated samples of the row   */
}
ft8_fft_t;

static ft8_t     *s = NULL;
static ft8_fft_t *F = NULL;

static inline uint8_t px(const uint8_t *row, uint32_t j)
{
    #ifdef FT8_BYTE
    return row[j];
    #else
    return (uint8_t) ((row[j >> 1] >> ((j & 1u) << 2)) & 15u);
    #endif
}

/* ----------------------------------------------------------------- FFT -- */
static inline float cosq(uint32_t k)
{
    const float *q = F->q;
    const uint32_t Q = NFFT / 4u;
    k &= (NFFT - 1u);
    if(k <= Q)      return  q[Q - k];
    if(k <= 2u * Q) return -q[k - Q];
    if(k <= 3u * Q) return -q[3u * Q - k];
    return q[k - 3u * Q];
}

static inline float sinq(uint32_t k) { return cosq(k + 3u * (NFFT / 4u)); }

/* NCPX-point complex FFT, in place, radix 2 */
static void fftC(void)
{
    float *re = F->re, *im = F->im;
    for(uint32_t i = 1, j = 0; i < NCPX; i++)
    {
        uint32_t bit = NCPX >> 1;
        for(; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if(i < j)
        {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for(uint32_t len = 2; len <= NCPX; len <<= 1)
    {
        uint32_t half = len >> 1, step = NFFT / len;
        for(uint32_t k = 0; k < half; k++)
        {
            float wr = cosq(k * step), wi = -sinq(k * step);
            for(uint32_t i = k; i < NCPX; i += len)
            {
                uint32_t b = i + half;
                float tr = re[b] * wr - im[b] * wi;
                float ti = re[b] * wi + im[b] * wr;
                re[b] = re[i] - tr;
                im[b] = im[i] - ti;
                re[i] += tr;
                im[i] += ti;
            }
        }
    }
}

/* 20 log10(x), x >= 1, to 0.01 dB: log2 from the exponent of the float and
 * a cubic on its mantissa. log10f() of the library is software floating
 * point here (the main build has no FPU), from the slow flash: 440 calls a
 * row, 12.5 rows a second, it held the radio (2026-12-07). */
static inline float db20(float x)
{
    union { float f; uint32_t u; } v = { x };
    float e = (float) ((int32_t) ((v.u >> 23) & 0xFFu) - 127);
    v.u = (v.u & 0x007FFFFFu) | 0x3F800000u;                /* 1 <= m < 2 */
    float m = v.f;
    float l = ((0.15391353f * m - 1.0294928f) * m + 3.0107303f) * m - 2.1338165f;
    return 6.0205999f * (e + l);
}

/* levels of the columns of the symbol in buf[], 0.5 dB steps: the real FFT
 * (zero-padded when FOSR is 2) done as a complex one of half the size */
static void levels(uint8_t *out)
{
    for(uint32_t n = 0; n < NCPX; n++)
    {
        float a = 0.0f, b = 0.0f;
        if(n < SYM / 2u)
        {
            #if FT8_WIN == 1
            float w0 = 0.5f - 0.5f * cosq(2u * FOSR * n), w1 = 0.5f - 0.5f * cosq(2u * FOSR * n + FOSR);
            #else
            float w0 = 1.0f, w1 = 1.0f;
            #endif
            a = (float) F->buf[2u * n] * w0;
            b = (float) F->buf[2u * n + 1u] * w1;
        }
        F->re[n] = a;
        F->im[n] = b;
    }
    fftC();
    for(uint32_t j = 0; j < NCOL; j++)
    {
        uint32_t k = K0 + j, m = (NCPX - k) & (NCPX - 1u);
        float zr = F->re[k], zi = F->im[k], cr = F->re[m], ci = -F->im[m];
        float er = 0.5f * (zr + cr), ei = 0.5f * (zi + ci);
        float orr = 0.5f * (zi - ci), oi = -0.5f * (zr - cr);
        float c = cosq(k), sn = sinq(k);
        float xr = er + c * orr + sn * oi;
        float xi = ei + c * oi - sn * orr;
        float db2 = db20(xr * xr + xi * xi + 1.0f);                /* 2 x dB */
        int v = (int) db2;
        out[j] = (uint8_t) ((v < 0) ? 0 : ((v > 255) ? 255 : v));
    }
}

/* a row of the slot: levels above the median of the row (the noise) */
static void quantize(const uint8_t *lv, uint8_t *row)
{
    #ifdef FT8_BYTE
    memcpy(row, lv, NCOL);
    #else
    uint16_t cnt[64];
    memset(cnt, 0, sizeof(cnt));
    for(uint32_t j = 0; j < NCOL; j++) cnt[lv[j] >> 2]++;
    uint32_t acc = 0, med = 0;
    for(uint32_t k = 0; k < 64; k++)
    {
        acc += cnt[k];
        if(acc * 2u >= NCOL) { med = k * 4u + 2u; break; }
    }
    for(uint32_t j = 0; j < NCOL; j += 2)
    {
        int a = ((int) lv[j] - (int) med + QLOW) / QSTEP;
        int b = ((int) lv[j + 1] - (int) med + QLOW) / QSTEP;
        a = (a < 0) ? 0 : ((a > 15) ? 15 : a);
        b = (b < 0) ? 0 : ((b > 15) ? 15 : b);
        row[j >> 1] = (uint8_t) (a | (b << 4));
    }
    #endif
}

/* ------------------------------------------------------------- search -- */
static void addCand(int16_t score, int16_t t, uint16_t f)
{
    /* the same signal a column, a bin or a block away: the better one */
    for(uint8_t i = 0; i < s->ncand; i++)
    {
        cand_t *c = &s->cand[i];
        if((abs((int) c->f - (int) f) <= FOSR) && (abs((int) c->t - (int) t) <= TOSR))
        {
            if(score > c->score) { c->score = score; c->t = t; c->f = f; }
            return;
        }
    }
    if(s->ncand < MAXCAND)
    {
        s->cand[s->ncand].score = score;
        s->cand[s->ncand].t = t;
        s->cand[s->ncand].f = f;
        s->ncand++;
        return;
    }
    uint8_t lo = 0;
    for(uint8_t i = 1; i < MAXCAND; i++)
        if(s->cand[i].score < s->cand[lo].score) lo = i;
    if(score > s->cand[lo].score)
    {
        s->cand[lo].score = score;
        s->cand[lo].t = t;
        s->cand[lo].f = f;
    }
}

static void searchT(int t)
{
    int16_t *sc = s->sc;
    const uint32_t span = (NTONE - 1u) * FOSR + 1u;
    for(uint32_t f = 0; f + span <= NCOL; f++)
    {
        int32_t score = 0, num = 0;
        for(int i = 0; i < NSYNC; i++)
        {
            int b = t + TOSR * syncSym(i);
            if((b < 0) || (b >= (int) NROW)) continue;
            const uint8_t *p = s->wf[b];
            uint32_t sm = (uint32_t) syncTone(i);
            uint32_t j  = f + FOSR * sm;
            int k = SYNC_POS(i);
            int v = px(p, j);
            if(sm > 0)          { score += v - px(p, j - FOSR); num++; }
            if(sm < NTONE - 1u) { score += v - px(p, j + FOSR); num++; }
            if((k > 0) && (b - TOSR >= 0))                    { score += v - px(s->wf[b - TOSR], j); num++; }
            if((k < SYNC_LEN - 1) && (b + TOSR < (int) NROW)) { score += v - px(s->wf[b + TOSR], j); num++; }
        }
        sc[f] = (int16_t) (num ? (score * 16) / num : -32768);
    }
    /* local maxima across the columns */
    for(uint32_t f = 0; f + span <= NCOL; f++)
    {
        int16_t v = sc[f];
        if(v < MINSCORE) continue;
        if((f > 0) && (sc[f - 1] > v)) continue;
        if((f + span + 1u <= NCOL) && (sc[f + 1] >= v)) continue;
        addCand(v, (int16_t) t, (uint16_t) f);
    }
}

/* -------------------------------------------------------------- decode -- */
#ifdef FTX_FT4
static inline int max2i(int a, int b)
{
    return (a > b) ? a : b;
}
#else
static inline int max4i(int a, int b, int c, int d)
{
    int x = (a > b) ? a : b, y = (c > d) ? c : d;
    return (x > y) ? x : y;
}
#endif

/* normalised min-sum (3/4), flooding; true when every parity is met.
 * Inside, the usual sign: positive for a 0 (the likelihoods above are
 * positive for a 1). With the other one the product of the signs is the
 * parity only for an even number of other bits: the checks of 6 bits sent
 * every message the wrong way, and nothing but an error-free word ever
 * decoded (bench, 2026-12-06). */
static bool ldpc(uint8_t *bits)
{
    memset(s->c2v, 0, sizeof(s->c2v));
    for(int it = 0; it <= LDPC_IT; it++)
    {
        for(int n = 0; n < FTX_LDPC_N; n++) s->tot[n] = -(int32_t) s->llr[n] * 16;
        for(int m = 0; m < FTX_LDPC_M; m++)
            for(int j = 0; j < kFTX_LDPC_Num_rows[m]; j++)
                s->tot[kFTX_LDPC_Nm[m][j] - 1] += s->c2v[m][j];

        for(int n = 0; n < FTX_LDPC_N; n++) bits[n] = (s->tot[n] < 0) ? 1 : 0;
        int errors = 0;
        for(int m = 0; m < FTX_LDPC_M; m++)
        {
            uint8_t x = 0;
            for(int j = 0; j < kFTX_LDPC_Num_rows[m]; j++) x ^= bits[kFTX_LDPC_Nm[m][j] - 1];
            errors += x;
        }
        if(errors == 0) return true;
        if(it == LDPC_IT) break;

        for(int m = 0; m < FTX_LDPC_M; m++)
        {
            int     nr = kFTX_LDPC_Num_rows[m];
            int32_t v[7], min1 = 0x7FFFFFFF, min2 = 0x7FFFFFFF;
            int     idx = 0, sgn = 0;
            for(int j = 0; j < nr; j++)
            {
                v[j] = s->tot[kFTX_LDPC_Nm[m][j] - 1] - s->c2v[m][j];
                int32_t a = (v[j] < 0) ? -v[j] : v[j];
                if(v[j] < 0) sgn ^= 1;
                if(a < min1) { min2 = min1; min1 = a; idx = j; }
                else if(a < min2) min2 = a;
            }
            for(int j = 0; j < nr; j++)
            {
                int32_t mag = (j == idx) ? min2 : min1;
                mag = (mag * 3) >> 2;
                if(mag > 30000) mag = 30000;
                int neg = sgn ^ ((v[j] < 0) ? 1 : 0);
                s->c2v[m][j] = (int16_t) (neg ? -mag : mag);
            }
        }
    }
    return false;
}

static void decodeCand(const cand_t *c)
{
    #ifdef FTX_FT4
    /* likelihoods of the 174 bits: 87 data symbols, 2 bits each */
    for(int d = 0; d < NDATA; d++)
    {
        int b = c->t + TOSR * dataSym(d);
        int16_t *l = &s->llr[2 * d];
        if((b < 0) || (b >= (int) NROW)) { l[0] = l[1] = 0; continue; }
        const uint8_t *p = s->wf[b];
        int s2[4];
        for(int j = 0; j < 4; j++) s2[j] = px(p, c->f + FOSR * kFT4_Gray_map[j]);
        l[0] = (int16_t) (max2i(s2[2], s2[3]) - max2i(s2[0], s2[1]));
        l[1] = (int16_t) (max2i(s2[1], s2[3]) - max2i(s2[0], s2[2]));
    }
    #else
    /* likelihoods of the 174 bits: 58 data symbols, 3 bits each */
    for(int d = 0; d < NDATA; d++)
    {
        int b   = c->t + TOSR * dataSym(d);
        int16_t *l = &s->llr[3 * d];
        if((b < 0) || (b >= (int) NROW)) { l[0] = l[1] = l[2] = 0; continue; }
        const uint8_t *p = s->wf[b];
        int s2[8];
        for(int j = 0; j < 8; j++) s2[j] = px(p, c->f + FOSR * kFT8_Gray_map[j]);
        l[0] = (int16_t) (max4i(s2[4], s2[5], s2[6], s2[7]) - max4i(s2[0], s2[1], s2[2], s2[3]));
        l[1] = (int16_t) (max4i(s2[2], s2[3], s2[6], s2[7]) - max4i(s2[0], s2[1], s2[4], s2[5]));
        l[2] = (int16_t) (max4i(s2[1], s2[3], s2[5], s2[7]) - max4i(s2[0], s2[2], s2[4], s2[6]));
    }
    #endif

    #if defined(FT8_HOST_DEBUG) && !defined(FTX_FT4)
    {
        extern uint8_t ft8_dbgTones[79];
        extern int ft8_dbgOn;
        if(ft8_dbgOn)
        {
            int serr = 0, shown = 0;
            for(int sym = 0; sym < 79; sym++)
            {
                int b = c->t + TOSR * sym;
                if((b < 0) || (b >= (int) NROW)) continue;
                const uint8_t *p = s->wf[b];
                int best = 0;
                for(int j = 1; j < 8; j++) if(px(p, c->f + FOSR * j) > px(p, c->f + FOSR * best)) best = j;
                if(best != ft8_dbgTones[sym])
                {
                    serr++;
                    if(shown++ < 6)
                    {
                        printf("  sym %2d tone %d got %d :", sym, ft8_dbgTones[sym], best);
                        for(int j = 0; j < 8; j++) printf(" %3d", px(p, c->f + FOSR * j));
                        printf("\n");
                    }
                }
            }
            printf("  t %d f %u: %d symbol errors of 79\n", c->t, c->f, serr);
            int zero = 0, berr = 0;
            for(int d = 0; d < FT8_ND; d++)
            {
                int sym = (d < 29) ? (7 + d) : (43 + d - 29);
                int v = 0;
                while(kFT8_Gray_map[v] != ft8_dbgTones[sym]) v++;
                for(int i = 0; i < 3; i++)
                {
                    int bit = (v >> (2 - i)) & 1;
                    int16_t l = s->llr[3 * d + i];
                    if(l == 0) zero++;
                    else if((l > 0) != (bit == 1)) berr++;
                }
            }
            printf("  llr: %d zero, %d wrong sign of 174\n", zero, berr);
        }
    }
    #endif
    uint8_t bits[FTX_LDPC_N];
    bool ok = ldpc(bits);
    #ifdef FT8_HOST_DEBUG
    printf("cand t %3d f %3u (%4u Hz) score %4d: ldpc %s\n", c->t, c->f,
           (unsigned) (((K0 + c->f) * HZ_NUM) / (HZ_DEN * FOSR)), c->score, ok ? "ok" : "--");
    #endif
    if(!ok) return;

    uint8_t a91[FTX_LDPC_K_BYTES];
    memset(a91, 0, sizeof(a91));
    for(int i = 0; i < FTX_LDPC_K; i++)
        if(bits[i]) a91[i / 8] |= (uint8_t) (0x80u >> (i % 8));
    uint16_t crcRx = ftx_extract_crc(a91);
    a91[9] &= 0xF8;
    a91[10] = 0;
    if(ftx_compute_crc(a91, 96 - 14) != crcRx) return;

    for(uint8_t i = 0; i < s->nmsg; i++)
        if(s->hash[i] == crcRx) return;                 /* already decoded */
    if(s->nmsg >= MAXMSG) return;

    ftx_message_t msg;
    memcpy(msg.payload, a91, FTX_PAYLOAD_LENGTH_BYTES);
    #ifdef FTX_FT4
    /* the payload was XORed before its CRC and the parity were made */
    for(int i = 0; i < 10; i++) msg.payload[i] = (uint8_t) (a91[i] ^ kFT4_XOR_sequence[i]);
    #endif
    msg.hash = crcRx;
    char text[FTX_MAX_MESSAGE_LENGTH];
    ftx_message_offsets_t off;
    if(ftx_message_decode(&msg, (ftx_callsign_hash_interface_t *) ft8_hashIf(), text, &off) != FTX_MESSAGE_RC_OK)
        return;

    s->hash[s->nmsg] = crcRx;
    /* the grid starts GRID_MS into the slot, the signal is due START_MS */
    int dtMs = (SYM_MS * c->t) / TOSR + GRID_MS - START_MS;
    s->dts[s->nmsg] = (int16_t) dtMs;
    s->nmsg++;

    ft8_msg_t m;
    memset(&m, 0, sizeof(m));
    strncpy(m.text, text, sizeof(m.text) - 1);
    /* SNR: the mean level of the sync tones above the median of their
     * rows (the noise), one bin -> 2500 Hz: -SNR_OFF dB */
    int32_t lsum = 0, ln = 0;
    for(int i = 0; i < NSYNC; i++)
    {
        int b = c->t + TOSR * syncSym(i);
        if((b < 0) || (b >= (int) NROW)) continue;
        lsum += px(s->wf[b], c->f + FOSR * (uint32_t) syncTone(i));
        ln++;
    }
    int snr = ln ? (int) ((lsum * QSTEP) / (2 * ln)) - QLOW / 2 - SNR_OFF : -30;
    m.snr = (int8_t) ((snr < -30) ? -30 : ((snr > 40) ? 40 : snr));
    m.dt  = (int8_t) (dtMs / 100);
    m.hz  = (uint16_t) (((K0 + c->f) * HZ_NUM) / (HZ_DEN * FOSR));
    m.sod = s->dSod;
    ft8_pushMessage(&m);
}

#define NSEARCH  ((TMAX - TMIN + TPER) / TPER)     /* calls of the search */

static void startDecode(uint8_t clkSrc)
{
    s->step  = 1;
    s->ncand = 0;
    s->ci    = 0;
    s->nmsg  = 0;
    long long sod = ((s->slot * SLOT_MS) / 1000) % 86400;
    s->dSod  = (clkSrc == FT8_CLK_GPS) ? (uint32_t) sod : 0xFFFFFFFFu;
    ft8_setRun(true, true, 0, 0);
}

/* one step of the decoding of the slot: the search, TPER time offsets at a
 * time, then the candidates, PER_CALL at a time */
static void decodeStep(void)
{
    if((s->step >= 1) && (s->step <= NSEARCH))
    {
        int t0 = TMIN + (s->step - 1) * TPER;
        for(int t = t0; (t < t0 + TPER) && (t <= TMAX); t++) searchT(t);
        s->step++;
        if(s->step > NSEARCH)
        {
            /* strongest first */
            for(uint8_t i = 1; i < s->ncand; i++)
            {
                cand_t c = s->cand[i];
                int j = i - 1;
                while((j >= 0) && (s->cand[j].score < c.score)) { s->cand[j + 1] = s->cand[j]; j--; }
                s->cand[j + 1] = c;
            }
        }
        return;
    }
    if(s->step == NSEARCH + 1)
    {
        for(uint8_t n = 0; (n < PER_CALL) && (s->ci < s->ncand); n++, s->ci++)
            decodeCand(&s->cand[s->ci]);
        if(s->ci < s->ncand) return;

        /* the clock follows the decodes: the median time offset, half of it
         * at each slot, when it is more than 0.1 s off */
        if(s->nmsg >= 3)
        {
            for(uint8_t i = 1; i < s->nmsg; i++)
            {
                int16_t v = s->dts[i];
                int j = i - 1;
                while((j >= 0) && (s->dts[j] > v)) { s->dts[j + 1] = s->dts[j]; j--; }
                s->dts[j + 1] = v;
            }
            int16_t med = s->dts[s->nmsg / 2];
            if((med > 100) || (med < -100)) ft8_clockAdjust(med / 2);
        }
        s->step    = 0;
        s->decoded = true;
        ft8_setRun(true, false, s->nmsg, s->ncand);
    }
}

/* ------------------------------------------------------------- blocks -- */
#define HOP_MS   (SYM_MS / TOSR)

static void block(void)
{
    /* when the symbol in buf[] began */
    long long tStart = s->t0 + ((long long) (s->dcnt - SYM) * DMS_NUM) / DMS_DEN;
    long long u = 0;
    uint8_t   src = FT8_CLK_NONE;
    bool      clk = ft8_clockNow(tStart, &u, &src);

    int32_t  k = -1, g = 0;
    long long sl = 0;
    if(clk)
    {
        long long rel = u - GRID_MS;
        sl = rel / SLOT_MS;
        if(rel < 0) sl -= 1;
        long long r = rel - sl * SLOT_MS;
        k = (int32_t) ((r + HOP_MS / 2) / HOP_MS);
        g = (int32_t) (r - HOP_MS * k);                 /* off the grid, ms */
        if(k >= (int32_t) ((SLOT_MS + HOP_MS - 1) / HOP_MS)) { sl++; k = 0; g = (int32_t) (r - SLOT_MS); }

        if(!s->haveSlot || (sl != s->slot))
        {
            /* a new slot: the last one decoded first if it was not yet */
            if(s->haveSlot && !s->decoded && (s->step == 0)) startDecode(src);
            while(s->step != 0) decodeStep();
            memset(s->wf, 0, sizeof(s->wf));
            s->slot     = sl;
            s->haveSlot = true;
            s->decoded  = false;
        }
    }

    uint8_t *lv = (uint8_t *) s->sc;
    levels(lv);
    if(clk && (k >= 0) && (k < (int32_t) NROW)) quantize(lv, s->wf[k]);

    /* the row for the screen, every UIROW rows (FT8: once per symbol, FT4:
     * every second symbol): the strongest column of each group */
    if(++s->uiN >= UIROW)
    {
        s->uiN = 0;
        for(uint32_t i = 0; i < FT8_UI_BINS; i++)
        {
            uint32_t a = (i * NCOL) / FT8_UI_BINS, b = ((i + 1u) * NCOL) / FT8_UI_BINS;
            uint8_t mx = 0;
            for(uint32_t j = a; j < b; j++) if(lv[j] > mx) mx = lv[j];
            s->row[i] = mx;
        }
        ft8_pushRow(s->row);
    }

    /* the next row starts HOP samples later, moved back onto the grid of
     * the slot: g ms late, it starts g ms earlier; early, later */
    int32_t corr = clk ? (g * DMS_DEN + ((g >= 0) ? DMS_NUM / 2 : -(DMS_NUM / 2))) / DMS_NUM : 0;  /* samples */
    int32_t keep = (int32_t) (SYM - HOP) + corr;
    s->nbuf = 0;
    if(keep > (int32_t) SYM) keep = SYM;
    if(keep > 0)
    {
        memmove(F->buf, F->buf + SYM - keep, (size_t) keep * sizeof(int16_t));
        s->nbuf = (uint16_t) keep;
    }
    else
        s->skip = (uint16_t) (-keep);

    if(clk && (k >= (int32_t) NROW) && !s->decoded && (s->step == 0)) startDecode(src);
}

/* ------------------------------------------------------------ decoder -- */
static bool ft8Start(uint32_t rate)
{
    (void) rate;
    s = (ft8_t *) dec_alloc(sizeof(ft8_t));
    F = (ft8_fft_t *) dec_alloc(sizeof(ft8_fft_t));
    if((s == NULL) || (F == NULL))
    {
        #ifdef RM08_BOOTLOG
        extern void rm08_log(const char *fmt, ...);
        rm08_log("RM08 ft8: no memory (state %s, fft %s)", s ? "ok" : "NO", F ? "ok" : "NO");
        #endif
        dec_free(F);
        F = NULL;
        dec_free(s);
        s = NULL;
        return false;
    }
    memset(s, 0, sizeof(*s));
    for(uint32_t i = 0; i <= NFFT / 4u; i++) F->q[i] = sinf(6.28318530718f * (float) i / (float) NFFT);
    s->dc = 1208 << 8;
    ft8_setSlot(SLOT_MS);
    ft8_setRun(true, false, 0, 0);
    return true;
}

static void ft8Feed(const int16_t *adc, size_t n)
{
    if((s == NULL) || (F == NULL)) return;

    /* time of the first sample of this block: about a block of audio ago.
     * The samples are counted from it; the count is set back on the tick
     * when they drift apart by more than the jitter of these calls (a
     * block of audio lost) */
    long long est = getTick() - ((long long) n * IMS_NUM) / IMS_DEN;
    if(!s->t0set)
    {
        s->t0    = est;
        s->t0set = true;
    }
    else
    {
        long long pred = s->t0 + ((long long) s->icnt * IMS_NUM) / IMS_DEN;
        long long d    = est - pred;
        if((d > 40) || (d < -40)) s->t0 += d;
    }
    s->icnt += (uint32_t) n;

    for(size_t i = 0; i < n; i++)
    {
        /* rest level followed slowly */
        int32_t x = adc[i];
        s->dc += ((x << 8) - s->dc) >> 12;
        #if DECIM == 1
        int32_t y = x - (s->dc >> 8);
        #else
        /* then the half-band filter */
        s->hb[s->hbPos] = (int16_t) (x - (s->dc >> 8));
        uint8_t newest = s->hbPos;
        s->hbPos = (uint8_t) ((s->hbPos + 1u) % HB_LEN);
        s->odd ^= 1u;
        if(s->odd) continue;

        /* one output for two inputs: centre tap 9 samples back */
        int32_t acc = 16384 * (int32_t) s->hb[(newest + HB_LEN - 9u) % HB_LEN];
        for(uint32_t j = 0; j < 5; j++)
        {
            uint32_t d = 9u - (2u * j + 1u), e = 9u + (2u * j + 1u);
            acc += hbTap[j] * ((int32_t) s->hb[(newest + HB_LEN - d) % HB_LEN] +
                               (int32_t) s->hb[(newest + HB_LEN - e) % HB_LEN]);
        }
        int32_t y = acc >> 15;
        #endif
        if(y > 32767) y = 32767;
        if(y < -32768) y = -32768;

        s->dcnt++;
        if(s->skip > 0) { s->skip--; continue; }
        F->buf[s->nbuf++] = (int16_t) y;
        if(s->nbuf >= SYM) block();
    }

    /* the decoding of the slot, a step at each block of audio (50 ms) */
    if(s->step != 0) decodeStep();
}

static void ft8Stop(void)
{
    ft8_setRun(false, false, 0, 0);
    dec_free(F);
    F = NULL;
    dec_free(s);
    s = NULL;
}

const decoder_t DEC_SYMBOL = { DEC_NAME, FS_IN, ft8Start, ft8Feed, ft8Stop };
