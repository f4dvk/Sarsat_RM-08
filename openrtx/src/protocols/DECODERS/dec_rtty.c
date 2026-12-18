/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_rtty.c -- RTTY decoder of the RM-08 HF screen: 45.45 Bd, 170 Hz
 * shift, Baudot (ITA2, US figures), the SI4732 audio at 8 kHz.
 *
 *   tones     the pair of averaged lines 170 Hz apart (+-20 Hz) with the
 *             most energy between 400 and 2900 Hz (hfspec.c), followed
 *             slowly; mark is the higher tone on USB, the lower on LSB (the
 *             higher RF frequency), swapped by 0 on the HF screen
 *   demod     each tone mixed down and low-passed (a third of a bit);
 *             d = (|mark| - |space|) / (|mark| + |space|)
 *   framing   idle on mark; a start bit (space) is confirmed in its middle,
 *             five data bits sampled at their middles (first bit first), a
 *             mark stop bit at 6.5 bits; LTRS / FIGS shifts, back to
 *             letters after a space (unshift on space)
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
#define BAUD    45.45f
#define SHIFT   170.0f

typedef struct
{
    hfspec_t sp;
    int32_t  dc;
    float    fc;                        /* centre of the pair             */
    float    pm, ps, dm, ds;            /* NCOs: mark, space              */
    float    mi, mq, si, sq;            /* low-passed mixer outputs       */
    float    a;                         /* low-pass coefficient           */
    float    spb;                       /* samples per bit                */
    float    d;                         /* discriminator                  */
    float    sig;                       /* tones over the noise, dB       */
    uint8_t  st;                        /* 0 idle, 1 in a character       */
    float    t;                         /* samples since the start edge   */
    uint8_t  bits, nb;
    bool     figs, prevMark;
    uint32_t chars, errors, statAt;
}
rtty_t;

static rtty_t *s = NULL;

static const char ltrs[32] =
{
    0, 'E', '\n', 'A', ' ', 'S', 'I', 'U', '\r', 'D', 'R', 'J', 'N', 'F', 'C', 'K',
    'T', 'Z', 'L', 'W', 'H', 'Y', 'P', 'Q', 'O', 'B', 'G', 0, 'M', 'X', 'V', 0
};
static const char figs[32] =
{
    0, '3', '\n', '-', ' ', '\'', '8', '7', '\r', '$', '4', '\'', ',', '!', ':', '(',
    '5', '"', ')', '2', '#', '6', '0', '1', '9', '?', '&', 0, '.', '/', ';', 0
};

static void setTones(float fc)
{
    s->fc = fc;
    bool upper = !hft_lsb();                /* mark: higher audio on USB  */
    if(hft_reverse()) upper = !upper;
    float fm = upper ? fc + SHIFT / 2.0f : fc - SHIFT / 2.0f;
    float fs = upper ? fc - SHIFT / 2.0f : fc + SHIFT / 2.0f;
    s->dm = 6.28318530718f * fm / (float) FS;
    s->ds = 6.28318530718f * fs / (float) FS;
    hft_setMarks((uint16_t) fm, (uint16_t) fs);
}

static bool rttyStart(uint32_t rate)
{
    (void) rate;
    s = (rtty_t *) dec_alloc(sizeof(rtty_t));
    if(s == NULL) return false;
    memset(s, 0, sizeof(*s));
    hfspec_init(&s->sp);
    s->dc  = 1208 << 8;
    s->spb = (float) FS / BAUD;
    s->a   = 3.0f / s->spb;
    setTones(2210.0f);                      /* 2125 / 2295 Hz */
    hft_clear();
    hft_setStatus("RTTY: recherche des tonalites");
    return true;
}

/* the pair of lines 170 Hz apart with the most energy */
static void findPair(void)
{
    const float binHz = (float) HFSPEC_FS / (float) HFSPEC_N;
    uint32_t sh = (uint32_t) (SHIFT / binHz + 0.5f);        /* 11 bins */
    uint32_t a = (uint32_t) (400.0f / binHz), b = (uint32_t) (2900.0f / binHz);
    float best = -1e9f, noise = 0.0f;
    uint32_t bk = a;
    for(uint32_t k = a; k <= b; k++) noise += s->sp.avg[k];
    noise /= (float) (b - a + 1u);
    for(uint32_t k = a; k + sh + 1u <= b; k++)
    {
        /* each tone: the better of two neighbouring bins (the shift is not
         * a whole number of bins) */
        float m0 = s->sp.avg[k];
        float m1 = fmaxf(s->sp.avg[k + sh], s->sp.avg[k + sh + 1u]);
        float v  = fminf(m0, m1);                       /* both must be there */
        if(v > best) { best = v; bk = k; }
    }
    s->sig = best - noise;
    if(s->sig < 6.0f) return;                           /* nothing clear */
    float fc = ((float) bk + (float) sh / 2.0f) * binHz;
    if(fabsf(fc - s->fc) > 30.0f) setTones(fc);
    else                          setTones(s->fc + (fc - s->fc) * 0.1f);
}

static void putCode(uint8_t c)
{
    if(c == 0x1B) { s->figs = true;  return; }
    if(c == 0x1F) { s->figs = false; return; }
    char ch = s->figs ? figs[c] : ltrs[c];
    if(ch == ' ') s->figs = false;                      /* unshift on space */
    if(ch != 0) hft_putc((ch == '\r') ? '\n' : ch);
    s->chars++;
}

static void rttyFeed(const int16_t *adc, size_t n)
{
    if(s == NULL) return;
    if(hft_takeReset())
    {
        for(uint32_t k = 0; k < HFSPEC_N / 2u; k++) s->sp.avg[k] = 0.0f;
        s->sp.frames = 0;
        setTones(s->fc);                                /* reverse / sideband */
    }
    for(size_t i = 0; i < n; i++)
    {
        int32_t x = adc[i];
        s->dc += ((x << 8) - s->dc) >> 10;
        float y = (float) (x - (s->dc >> 8));
        if(hfspec_put(&s->sp, (int16_t) y) && (s->sp.frames > 6) && ((s->sp.frames & 3u) == 0))
            findPair();

        s->pm += s->dm; if(s->pm > 6.28318530718f) s->pm -= 6.28318530718f;
        s->ps += s->ds; if(s->ps > 6.28318530718f) s->ps -= 6.28318530718f;
        float smk, cmk, ssp, csp;
        fsincos(s->pm, &smk, &cmk);
        fsincos(s->ps, &ssp, &csp);
        s->mi += (y * cmk - s->mi) * s->a;
        s->mq += (y * smk - s->mq) * s->a;
        s->si += (y * csp - s->si) * s->a;
        s->sq += (y * ssp - s->sq) * s->a;
        float em = sqrtf(s->mi * s->mi + s->mq * s->mq);
        float es = sqrtf(s->si * s->si + s->sq * s->sq);
        s->d = (em - es) / (em + es + 1e-3f);
        bool mark = s->d > 0.0f;

        if(s->st == 0)
        {
            /* a start bit: mark -> space */
            if(s->prevMark && !mark && (s->sig >= 6.0f))
            {
                s->st = 1;
                s->t  = 0.0f;
                s->nb = 0;
                s->bits = 0;
            }
        }
        else
        {
            s->t += 1.0f;
            float at = (float) s->nb + 0.5f;            /* middle of bit nb (0 = start) */
            if(s->t >= at * s->spb)
            {
                if(s->nb == 0)
                {
                    if(mark) s->st = 0;                 /* a glitch, not a start */
                }
                else if(s->nb <= 5)
                {
                    if(mark) s->bits |= (uint8_t) (1u << (s->nb - 1u));
                }
                else
                {
                    if(mark) putCode(s->bits);          /* the stop bit */
                    else     s->errors++;
                    s->st = 0;
                }
                s->nb++;
            }
        }
        s->prevMark = mark;
    }

    if(s->sp.frames - s->statAt >= 15)
    {
        char st[40];
        s->statAt = s->sp.frames;
        uint16_t a, b;
        hft_marks(&a, &b);
        if(s->sig < 6.0f)
            snprintf(st, sizeof(st), "RTTY 45 Bd  (pas de signal)");
        else
            snprintf(st, sizeof(st), "RTTY M %u  S %u%s", (unsigned) a, (unsigned) b,
                     hft_reverse() ? "  inv." : "");
        hft_setStatus(st);
    }
}

static void rttyStop(void)
{
    hft_setMarks(0, 0);
    dec_free(s);
    s = NULL;
}

const decoder_t dec_rtty = { "RTTY", FS, rttyStart, rttyFeed, rttyStop };
