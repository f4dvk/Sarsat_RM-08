/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_cw.c -- CW (Morse) decoder of the RM-08 HF screen: the SI4732 audio
 * (USB or LSB, a narrow filter helps) on the ADC input of the decoders, at
 * 8 kHz.
 *
 *   tone      the strongest averaged line of the spectrum between 300 and
 *             1500 Hz (hfspec.c), followed when another one stands 3 dB
 *             above it for a while; 0 on the HF screen acquires again
 *   envelope  the audio mixed down by the tone, summed over 5 ms, then
 *             averaged as a complex value over a third of a dot (the
 *             narrower filter the slower the code), its magnitude
 *   keying    floor and peak followers, on above 55 % of the way between
 *             them, off under 45 %; nothing while the peak is not 6 dB over
 *             the floor (no signal)
 *   timing    marks shorter than twice the dot are dots, the others dashes;
 *             the dot length follows both (a dash is three dots); a gap of
 *             2.5 dots ends the character, 6 dots the word
 *
 * Compiled for the FPU (meson.build, rm08_fpu_files): rtx thread only.
 */
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/dec_mem.h"
#include "protocols/DECODERS/dec_hftext.h"

/* sin and cos of a phase 0 <= p < 2 pi, to 0.001 (a parabola and its
 * correction): sinf() and cosf() of the library are software floating point
 * from the slow flash, and the oscillators ask for them at every sample;
 * the radio slowed down (2026-12-07) */
static inline float fsin(float x)                   /* -pi <= x <= pi */
{
    float y = 1.27323954f * x - 0.405284735f * x * fabsf(x);
    return 0.225f * (y * fabsf(y) - y) + y;
}

static inline void fsincos(float p, float *sn, float *cs)
{
    float x = p - 3.14159265f;
    *sn = -fsin(x);
    float xc = x + 1.57079633f;
    if(xc > 3.14159265f) xc -= 6.28318531f;
    *cs = -fsin(xc);
}


#define FS      8000u
#define TICK    40u                     /* samples per tick: 5 ms         */
#define TICK_MS 5.0f

typedef struct
{
    hfspec_t sp;
    int32_t  dc;                        /* rest level, Q8                 */
    float    f, ph, dph;                /* tone, NCO                      */
    float    ai, aq;                    /* sums of the tick               */
    float    ci, cq;                    /* their average                  */
    uint8_t  n;
    float    env, lo, hi;
    bool     key;
    uint32_t run;                       /* ticks in the present state     */
    float    dot;                       /* ms                             */
    char     code[8];
    uint8_t  ncode;
    bool     charOut, wordOut;
    uint16_t better;                    /* frames another tone was better */
    uint32_t statAt;
}
cw_t;

static cw_t *s = NULL;

static const char *const morse[] =
{
    "A.-", "B-...", "C-.-.", "D-..", "E.", "F..-.", "G--.", "H....", "I..",
    "J.---", "K-.-", "L.-..", "M--", "N-.", "O---", "P.--.", "Q--.-", "R.-.",
    "S...", "T-", "U..-", "V...-", "W.--", "X-..-", "Y-.--", "Z--..",
    "0-----", "1.----", "2..---", "3...--", "4....-", "55....", "6-....",
    "7--...", "8---..", "9----.", "..-.-.-", ",--..--", "?..--..", "/-..-.",
    "=-...-", "+.-.-.", "--....-", "'.----.", "(-.--.", ")-.--.-", ":---...",
    "@.--.-.", "!-.-.--",
};

static void putCode(void)
{
    if(s->ncode == 0) return;
    s->code[s->ncode] = '\0';
    char c = '*';
    for(uint32_t i = 0; i < sizeof(morse) / sizeof(morse[0]); i++)
        if(strcmp(morse[i] + 1, s->code) == 0) { c = morse[i][0]; break; }
    hft_putc(c);
    s->ncode = 0;
}

static void setTone(float f)
{
    s->f   = f;
    s->dph = 6.28318530718f * f / (float) FS;
    hft_setMarks((uint16_t) f, 0);
}

static bool cwStart(uint32_t rate)
{
    (void) rate;
    s = (cw_t *) dec_alloc(sizeof(cw_t));
    if(s == NULL) return false;
    memset(s, 0, sizeof(*s));
    hfspec_init(&s->sp);
    s->dc  = 1208 << 8;
    s->dot = 60.0f;                     /* 20 wpm */
    setTone(700.0f);
    hft_clear();
    hft_setStatus("CW: recherche de la porteuse");
    return true;
}

/* a tick of 5 ms: keying and timing */
static void tick(float i, float q)
{
    float a = TICK_MS / (s->dot / 3.0f);
    if(a < 0.15f) a = 0.15f;
    if(a > 0.6f)  a = 0.6f;
    s->ci += (i - s->ci) * a;
    s->cq += (q - s->cq) * a;
    s->env = sqrtf(s->ci * s->ci + s->cq * s->cq);
    float v = s->env;
    /* floor: down at once, up slowly; peak: up at once, down slowly */
    if(v < s->lo) s->lo = v; else s->lo += (v - s->lo) * 0.002f;
    if(v > s->hi) s->hi = v; else s->hi -= (s->hi - s->lo) * 0.004f;
    bool sig = s->hi > 2.0f * s->lo + 1.0f;
    float on  = s->lo + 0.55f * (s->hi - s->lo);
    float off = s->lo + 0.45f * (s->hi - s->lo);
    bool k = s->key ? (v > off) : (v > on);
    if(!sig) k = false;

    s->run++;
    if(k == s->key)
    {
        if(!k)
        {
            float gap = (float) s->run * TICK_MS;
            if(!s->charOut && (gap > 2.5f * s->dot)) { putCode(); s->charOut = true; }
            if(!s->wordOut && (gap > 6.0f * s->dot)) { hft_putc(' '); s->wordOut = true; }
        }
        return;
    }

    float len = (float) s->run * TICK_MS;
    if(s->key)
    {
        /* end of a mark */
        if((len >= 10.0f) && (len >= 0.3f * s->dot))
        {
            bool dash = len > 2.0f * s->dot;
            if(s->ncode < 7) s->code[s->ncode++] = dash ? '-' : '.';
            float d = dash ? len / 3.0f : len;
            s->dot += (d - s->dot) * 0.2f;
            if(s->dot < 20.0f)  s->dot = 20.0f;     /* 60 wpm */
            if(s->dot > 240.0f) s->dot = 240.0f;    /*  5 wpm */
        }
    }
    else
    {
        s->charOut = false;
        s->wordOut = false;
    }
    s->key = k;
    s->run = 0;
}

static void cwFeed(const int16_t *adc, size_t n)
{
    if(s == NULL) return;
    if(hft_takeReset())
    {
        s->better = 0;
        for(uint32_t k = 0; k < HFSPEC_N / 2u; k++) s->sp.avg[k] = 0.0f;
        s->sp.frames = 0;
    }
    for(size_t i = 0; i < n; i++)
    {
        int32_t x = adc[i];
        s->dc += ((x << 8) - s->dc) >> 10;
        int16_t y = (int16_t) (x - (s->dc >> 8));

        if(hfspec_put(&s->sp, y) && (s->sp.frames > 4))
        {
            /* the tone: the strongest line, followed when another one is
             * 3 dB stronger for 10 frames (0.3 s) */
            float lvl = 0.0f, lnow = 0.0f;
            float f = hfspec_peak(&s->sp, 300.0f, 1500.0f, &lvl);
            (void) hfspec_peak(&s->sp, s->f - 20.0f, s->f + 20.0f, &lnow);
            if((fabsf(f - s->f) > 25.0f) && (lvl > lnow + 3.0f))
            {
                if(++s->better >= 10) { setTone(f); s->better = 0; }
            }
            else
            {
                s->better = 0;
                if(fabsf(f - s->f) <= 25.0f) setTone(s->f + (f - s->f) * 0.2f);
            }
        }

        s->ph += s->dph;
        if(s->ph > 6.28318530718f) s->ph -= 6.28318530718f;
        float sn, cs;
        fsincos(s->ph, &sn, &cs);
        s->ai += (float) y * cs;
        s->aq += (float) y * sn;
        if(++s->n >= TICK)
        {
            tick(s->ai / (float) TICK, s->aq / (float) TICK);
            s->ai = s->aq = 0.0f;
            s->n  = 0;
        }
    }

    uint32_t now = (uint32_t) s->sp.frames;
    if(now - s->statAt >= 15)
    {
        char st[40];
        s->statAt = now;
        bool sig = s->hi > 2.0f * s->lo + 1.0f;
        snprintf(st, sizeof(st), "CW  %u Hz  %u wpm%s", (unsigned) s->f,
                 (unsigned) (1200.0f / s->dot + 0.5f), sig ? "" : "  (pas de signal)");
        hft_setStatus(st);
    }
}

static void cwStop(void)
{
    hft_setMarks(0, 0);
    dec_free(s);
    s = NULL;
}

const decoder_t dec_cw = { "CW", FS, cwStart, cwFeed, cwStop };
