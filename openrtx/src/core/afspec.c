/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * afspec.c -- see afspec.h. 512-point FFT (Hann window, radix 2, float) on
 * the last 512 samples received, computed when the VFO screen asks for it
 * (~10 per second, UI thread), power summed over 3 bins of 25.8 Hz per bar:
 * 51 bars from 0 to ~3.95 kHz at 13.2 kHz. Fixed scale: -3 dBFS full
 * height, -57 dBFS empty.
 */
#include <math.h>
#include <string.h>
#include "core/afspec.h"
#include <stdlib.h>
#include <pthread.h>
#include "hwconfig.h"
#include "interfaces/delays.h"
#include "protocols/DECODERS/dec_mem.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define N       512
#define BPB     3         /* FFT bins per bar */
/* -3 dBFS full height: the fixed-point offset 269 below. On the RM-08 the
 * capture rests at 1208 counts and clips at 0, so the largest clean tone is
 * 1208 counts (-4.6 dBFS); with the 3 bins of a bar (+1.8 dB for a tone in
 * the middle one) it reads -2.8 dBFS: the top of the bars is the clipping
 * edge. Louder, afspec_clipping() turns the bars red. */
#define TOP_DB  (-3.0f)
#define SPAN_DB 54.0f

/*
 * CONFIG_AFSPEC_FIXED: integer FFT for the MCUs without a floating point
 * unit, where the float one takes tens of milliseconds. Q15 window and
 * twiddle factors, 32-bit data (12-bit samples x 512 points fit), power and
 * level in integers. Same scale as the float version within ~0.1 dB.
 */
#ifdef CONFIG_AFSPEC_FIXED
#pragma GCC optimize("O2")
typedef int32_t fft_t;
#include "afspec_tab.h"           /* win[N], cosT[N/2], sinT[N/2], in flash */
#define TW_MUL(x, w) ((fft_t) (((int64_t) (x) * (w)) >> 15))
#else
typedef float fft_t;
static float     win[N];
static float     cosT[N / 2], sinT[N / 2];
#define TW_MUL(x, w) ((x) * (w))
#endif
static bool      tables = false;
static uint8_t   bars[AFSPEC_BARS], peaks[AFSPEC_BARS];
static uint16_t  hzBar = 0;
static volatile long long lastFeed = 0;
static volatile long long clipT = -100000;

static void initTables(void)
{
    #ifndef CONFIG_AFSPEC_FIXED
    for(int i = 0; i < N; i++)
        win[i] = 0.5f - 0.5f * cosf(2.0f * (float) M_PI * i / (N - 1));
    for(int i = 0; i < N / 2; i++)
    {
        cosT[i] = cosf(2.0f * (float) M_PI * i / N);
        sinT[i] = -sinf(2.0f * (float) M_PI * i / N);
    }
    #endif
    tables = true;
}

#ifdef CONFIG_AFSPEC_FIXED
/* log2(x) in 1/256 steps, x > 0 */
static int32_t log2q8(uint64_t x)
{
    int n = 63 - __builtin_clzll(x);
    uint32_t f = (uint32_t) (((x << (63 - n)) >> 55) & 0xFF);   /* mantissa - 1 */
    return n * 256 + (int32_t) f + (int32_t) ((f * (256 - f) * 88) >> 16);
}
#endif

static void fft(fft_t *re, fft_t *im)
{
    /* bit reversal */
    for(int i = 1, j = 0; i < N; i++)
    {
        int bit = N >> 1;
        for(; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if(i < j)
        {
            fft_t t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for(int len = 2, step = N / 2; len <= N; len <<= 1, step >>= 1)
    {
        for(int i = 0; i < N; i += len)
        {
            for(int k = 0; k < len / 2; k++)
            {
                int a = i + k, b = a + len / 2;
                fft_t xr = TW_MUL(re[b], cosT[k * step]) - TW_MUL(im[b], sinT[k * step]);
                fft_t xi = TW_MUL(re[b], sinT[k * step]) + TW_MUL(im[b], cosT[k * step]);
                re[b] = re[a] - xr; im[b] = im[a] - xi;
                re[a] += xr;        im[a] += xi;
            }
        }
    }
}

/* rtx thread: only keeps the last N samples and publishes a copy; the FFT
 * runs in afspec_get(), in the UI thread, so that the spectrum never delays
 * the audio blocks that the APRS decoder of the same loop needs in time. */
/* FM only: the N-sized buffers (snap, and re / im of compute(): ~6 KB) are
 * one block of the decoder arena, taken by the rtx thread at the first block
 * of audio and given back when the capture stops or a decoder mode starts
 * (afspec_release): the spectrum and the decoders never run together, and
 * the heap keeps the 6 kB -- on the RD-55 it was what tipped the start-up
 * into a loop (2026-11-28; 2026-12-07). The UI thread only reads them, under
 * afMtx. */
static int16_t           (*snap)[N] = NULL;        /* [2][N] */
static fft_t             *reB = NULL, *imB = NULL;
static void              *afMem = NULL;
static pthread_mutex_t   afMtx = PTHREAD_MUTEX_INITIALIZER;
static volatile uint8_t  pub = 0;
static volatile uint32_t snapSeq = 0;
static uint32_t          usedSeq = 0;
static volatile uint32_t snapRate = 13200;

void afspec_feed(const int16_t *s, size_t n, uint32_t rate)
{
    if(snap == NULL)
    {
        /* first block since the capture started: the buffers from the arena */
        uint8_t *m = (uint8_t *) dec_alloc(2 * N * sizeof(int16_t) + 2 * N * sizeof(fft_t));
        if(m == NULL) return;               /* arena busy: no spectrum */
        memset(m, 0, 2 * N * sizeof(int16_t));
        pthread_mutex_lock(&afMtx);
        afMem = m;
        reB   = (fft_t *) (m + 2 * N * sizeof(int16_t));
        imB   = reB + N;
        snap  = (int16_t (*)[N]) m;
        pthread_mutex_unlock(&afMtx);
    }
    lastFeed = getTick();
    /* the last N samples go to the buffer that is not published, built from
     * the published one: no separate history */
    uint8_t w = (uint8_t) (pub ^ 1);
    if(n >= N)
        memcpy(snap[w], s + (n - N), N * sizeof(int16_t));
    else
    {
        memcpy(snap[w], snap[pub] + n, (N - n) * sizeof(int16_t));
        memcpy(snap[w] + (N - n), s, n * sizeof(int16_t));
    }
    snapRate = rate;
    pub = w;
    snapSeq++;
}

/* UI thread: one spectrum from the newest published samples */
static void compute(void)
{
    if(!tables) initTables();

    /* read in place: the feeder only writes the other buffer, and needs two
     * blocks (60 ms) to come back to this one */
    const int16_t *p = snap[pub];
    if(reB == NULL) return;
    fft_t *re = reB, *im = imB;
    #ifdef CONFIG_AFSPEC_FIXED
    int32_t mean = 0;
    for(int i = 0; i < N; i++) mean += p[i];
    mean /= N;
    for(int i = 0; i < N; i++)
    {
        re[i] = ((p[i] - mean) * win[i]) >> 15;
        im[i] = 0;
    }
    #else
    float mean = 0.0f;
    for(int i = 0; i < N; i++) mean += p[i];
    mean /= N;
    for(int i = 0; i < N; i++)
    {
        re[i] = (p[i] - mean) * win[i];
        im[i] = 0.0f;
    }
    #endif
    fft(re, im);

    /* full-scale sine (12-bit ADC, amplitude 2048) through the Hann window:
     * |X| = 2048 * N / 4 */
    #ifndef CONFIG_AFSPEC_FIXED
    const float ref = 2048.0f * N / 4.0f;
    const float refP = ref * ref;
    #endif
    for(int b = 0; b < AFSPEC_BARS; b++)
    {
        #ifdef CONFIG_AFSPEC_FIXED
        /* reference power 2^36: 3.0103 dB per octave, 54 dB span; 269 puts
         * the top at -3 dBFS (TOP_DB) */
        uint64_t pw = 0;
        for(int k = 1 + BPB * b; k <= BPB * (b + 1); k++)
            pw += (uint64_t) ((int64_t) re[k] * re[k]) + (uint64_t) ((int64_t) im[k] * im[k]);
        int32_t v = (pw == 0) ? 0 : ((((log2q8(pw) - 36 * 256) * 3639) >> 16) + 269);
        uint8_t lv = (v <= 0) ? 0 : (v >= 255) ? 255 : (uint8_t) v;
        #else
        float pw = 0.0f;
        for(int k = 1 + BPB * b; k <= BPB * (b + 1); k++)
            pw += re[k] * re[k] + im[k] * im[k];
        float db = 10.0f * log10f(pw / refP + 1e-12f);
        float v = (db - (TOP_DB - SPAN_DB)) * 255.0f / SPAN_DB;
        uint8_t lv = (v <= 0.0f) ? 0 : (v >= 255.0f) ? 255 : (uint8_t) v;
        #endif

        /* ~10 spectra per second: bars fall 6 dB, peak marks 1.5 dB */
        const uint8_t fall = (uint8_t) (6.0f * 255.0f / SPAN_DB);
        bars[b]  = (lv >= bars[b])  ? lv : ((bars[b] > fall) ? (uint8_t) (bars[b] - fall) : lv);
        const uint8_t pfall = (uint8_t) (1.5f * 255.0f / SPAN_DB);
        peaks[b] = (lv >= peaks[b]) ? lv : ((peaks[b] > pfall) ? (uint8_t) (peaks[b] - pfall) : lv);
    }
    hzBar = (uint16_t) ((BPB * snapRate) / N);
}

void afspec_reset(void)
{
    memset(bars, 0, sizeof(bars));
    memset(peaks, 0, sizeof(peaks));
    if(snap != NULL) memset(snap, 0, 2 * sizeof(*snap));
    lastFeed = 0;
    clipT    = -100000;
}

void afspec_clip(void)
{
    clipT = getTick();
}

bool afspec_clipping(void)
{
    return (getTick() - clipT) < 400;
}

void afspec_release(void)
{
    /* rtx thread, as dec_alloc */
    pthread_mutex_lock(&afMtx);
    snap = NULL;
    reB  = NULL;
    imB  = NULL;
    dec_free(afMem);
    afMem = NULL;
    memset(bars, 0, sizeof(bars));
    memset(peaks, 0, sizeof(peaks));
    lastFeed = 0;
    pthread_mutex_unlock(&afMtx);
}

bool afspec_get(uint8_t *b, uint8_t *p, uint16_t *hzPerBar)
{
    pthread_mutex_lock(&afMtx);
    bool live = (snap != NULL) && (lastFeed != 0) &&
                ((getTick() - lastFeed) < 500);
    if(live && (snapSeq != usedSeq))
    {
        usedSeq = snapSeq;
        compute();
    }
    pthread_mutex_unlock(&afMtx);
    if(!live)
    {
        memset(b, 0, AFSPEC_BARS);
        memset(p, 0, AFSPEC_BARS);
    }
    else
    {
        memcpy(b, bars, AFSPEC_BARS);
        memcpy(p, peaks, AFSPEC_BARS);
    }
    if(hzPerBar != NULL) *hzPerBar = hzBar ? hzBar : 77;
    return live;
}
