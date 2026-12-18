/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * hfspec.c -- spectrum of the 8 kHz audio of the HF text decoders
 * (dec_hftext.h): a 512-point FFT (Hann window, half overlap: every 32 ms),
 * levels in 0.5 dB steps, their slow average for the search of the tones,
 * and the row of the waterfall of the screen (200..2950 Hz, as FT8).
 * Compiled for the FPU: rtx thread only.
 */
#include <string.h>
#include <math.h>
#include "protocols/DECODERS/dec_hftext.h"
#include "protocols/DECODERS/dec_ft8.h"

#define N   HFSPEC_N
#define NC  (N / 2u)

static inline float cosq(const hfspec_t *h, uint32_t k)
{
    const uint32_t Q = N / 4u;
    k &= (N - 1u);
    if(k <= Q)      return  h->q[Q - k];
    if(k <= 2u * Q) return -h->q[k - Q];
    if(k <= 3u * Q) return -h->q[3u * Q - k];
    return h->q[k - 3u * Q];
}

static inline float sinq(const hfspec_t *h, uint32_t k) { return cosq(h, k + 3u * (N / 4u)); }

/* 10 log10(x), x >= 1, to 0.005 dB (as dec_ft8.c): log10f() of the library
 * is software floating point from the slow flash, 255 calls a block */
static inline float db10(float x)
{
    union { float f; uint32_t u; } v = { x };
    float e = (float) ((int32_t) ((v.u >> 23) & 0xFFu) - 127);
    v.u = (v.u & 0x007FFFFFu) | 0x3F800000u;
    float m = v.f;
    float l = ((0.15391353f * m - 1.0294928f) * m + 3.0107303f) * m - 2.1338165f;
    return 3.0103f * (e + l);
}

void hfspec_init(hfspec_t *h)
{
    memset(h, 0, sizeof(*h));
    for(uint32_t i = 0; i <= N / 4u; i++) h->q[i] = sinf(6.28318530718f * (float) i / (float) N);
}

static void fft(hfspec_t *h)
{
    float *re = h->re, *im = h->im;
    for(uint32_t i = 1, j = 0; i < NC; i++)
    {
        uint32_t bit = NC >> 1;
        for(; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if(i < j)
        {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for(uint32_t len = 2; len <= NC; len <<= 1)
    {
        uint32_t half = len >> 1, step = N / len;
        for(uint32_t k = 0; k < half; k++)
        {
            float wr = cosq(h, k * step), wi = -sinq(h, k * step);
            for(uint32_t i = k; i < NC; i += len)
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

bool hfspec_put(hfspec_t *h, int16_t x)
{
    h->buf[h->n++] = x;
    if(h->n < N) return false;

    for(uint32_t n = 0; n < NC; n++)
    {
        float w0 = 0.5f - 0.5f * cosq(h, 2u * n), w1 = 0.5f - 0.5f * cosq(h, 2u * n + 1u);
        h->re[n] = (float) h->buf[2u * n] * w0;
        h->im[n] = (float) h->buf[2u * n + 1u] * w1;
    }
    /* half overlap */
    memmove(h->buf, h->buf + N / 2u, (N / 2u) * sizeof(int16_t));
    h->n = N / 2u;

    fft(h);
    for(uint32_t k = 1; k < NC; k++)
    {
        uint32_t m = NC - k;
        float zr = h->re[k], zi = h->im[k], cr = h->re[m], ci = -h->im[m];
        float er = 0.5f * (zr + cr), ei = 0.5f * (zi + ci);
        float orr = 0.5f * (zi - ci), oi = -0.5f * (zr - cr);
        float c = cosq(h, k), sn = sinq(h, k);
        float xr = er + c * orr + sn * oi;
        float xi = ei + c * oi - sn * orr;
        float db2 = db10(xr * xr + xi * xi + 1.0f);                /* dB */
        int v = (int) (2.0f * db2);
        h->lv[k] = (uint8_t) ((v < 0) ? 0 : ((v > 255) ? 255 : v));
        h->avg[k] += (db2 - h->avg[k]) * ((h->frames < 8) ? 0.5f : 0.08f);
    }
    h->frames++;
    if((h->frames % 3u) != 0) return true;          /* the screen: ~100 ms a row */

    /* the row of the screen: the strongest bin of each group, 200..2950 Hz */
    const float binHz = (float) HFSPEC_FS / (float) N;
    for(uint32_t i = 0; i < FT8_UI_BINS; i++)
    {
        float f0 = FT8_LO_HZ + (float) i * (FT8_HI_HZ - FT8_LO_HZ) / FT8_UI_BINS;
        float f1 = FT8_LO_HZ + (float) (i + 1u) * (FT8_HI_HZ - FT8_LO_HZ) / FT8_UI_BINS;
        uint32_t a = (uint32_t) (f0 / binHz), b = (uint32_t) (f1 / binHz);
        if(b <= a) b = a + 1u;
        uint8_t mx = 0;
        for(uint32_t j = a; (j < b) && (j < NC); j++) if(h->lv[j] > mx) mx = h->lv[j];
        h->row[i] = mx;
    }
    ft8_pushRow(h->row);
    return true;
}

float hfspec_peak(const hfspec_t *h, float lo, float hi, float *level)
{
    const float binHz = (float) HFSPEC_FS / (float) N;
    uint32_t a = (uint32_t) (lo / binHz), b = (uint32_t) (hi / binHz);
    if(b >= NC) b = NC - 1u;
    uint32_t best = a;
    for(uint32_t k = a; k <= b; k++) if(h->avg[k] > h->avg[best]) best = k;
    /* parabolic interpolation between the neighbours */
    float d = 0.0f;
    if((best > a) && (best < b))
    {
        float y0 = h->avg[best - 1u], y1 = h->avg[best], y2 = h->avg[best + 1u];
        float den = y0 - 2.0f * y1 + y2;
        if(den < -1e-6f) d = 0.5f * (y0 - y2) / den;
    }
    if(level) *level = h->avg[best];
    return ((float) best + d) * binHz;
}
