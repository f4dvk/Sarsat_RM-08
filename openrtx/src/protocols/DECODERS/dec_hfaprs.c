/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_hfaprs.c -- APRS on HF (RM-08 HF screen, 2026-12-09): AFSK 300 Bd,
 * 200 Hz shift (1600 / 1800 Hz, 10.1476 MHz LSB in Europe), AX.25 frames
 * (NRZI, HDLC, FCS-16), the SI4732 audio at 8 kHz.
 *
 *   bank      NDEM demodulators side by side, DSTEP Hz apart, around
 *             1700 Hz (+-135 Hz): an SSB station is seldom tuned to the
 *             hertz, the multi-decoder TNCs do the same (Dire Wolf). A
 *             centre taken from the spectrum (the strongest pair of lines
 *             200 Hz apart) was tried: 300 Bd AFSK shows a hump, not two
 *             lines, its estimate wandered and each move of the bank broke
 *             the frame being received -- 18 of 20 frames at +10 dB against
 *             20 of 20 down to +4 dB with the bank alone, +-100 Hz off
 *             (bench, 2026-12-09)
 *   demod     each tone mixed down and summed over one bit (a matched
 *             filter, 27 samples); d = (|M|^2 - |S|^2) / (|M|^2 + |S|^2)
 *             with a small dead band. NRZI: which tone is mark does not
 *             matter, nor LSB / USB
 *   clock     bit PLL of Dire Wolf (as aprs_rx.c): a phase counter wrapping
 *             once a bit, pulled toward each tone transition, lighter while
 *             hunting
 *   frames    HDLC flags, bit unstuffing, FCS-16; a frame failing its FCS
 *             is tried once more with one bit flipped (aprs_try_fix). Every
 *             frame must then look like APRS: a UI header of callsigns and
 *             an information field of 7-bit characters (Mic-E included):
 *             with seven demodulators making damaged copies of each frame,
 *             one in about 3000 passed its FCS by chance (bench)
 *
 * A frame goes to the APRS path of the VHF decoder (dec_aprs_frameHf: the
 * decoder log, the stations and the traffic of the application, the map),
 * never to the digipeater, the KISS TNC nor the message machine (an ack
 * would go out on VHF), and as text to the console of the HF screen.
 *
 * Compiled for the FPU (meson.build, rm08_fpu_files): rtx thread only.
 */
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/dec_mem.h"
#include "protocols/DECODERS/dec_hftext.h"
#include "protocols/DECODERS/aprs_rx.h"
#include "interfaces/delays.h"

#define FS       8000u
#define BAUD     300u
#define SHIFT    200.0f
#define NDEM     7
#define DSTEP    45.0f                  /* the bank covers +-135 Hz        */
#define NB       27                     /* samples summed: one bit (26.7)  */
#define CENTRE0  1700.0f
#define MAXF     APRS_RX_MAX_FRAME
#define DEAD     0.08f                  /* dead band of the slicer         */
#define TWO_PI   6.28318530718f

/* sin and cos of a phase 0 <= p < 2 pi, to 0.001 (as dec_rtty.c: the
 * library's are software floating point from the slow flash) */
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
    if(xc > 3.14159265f) xc -= TWO_PI;
    *cs = -fsin(xc);
}

typedef struct
{
    float    ph[2], dph[2];             /* NCOs of the two tones           */
    float    zr[2][NB], zi[2][NB];      /* products of the bit window      */
    float    sr[2], si[2];              /* their sums                      */
    uint32_t pll;
    uint8_t  bit, pval, nrzi;
    uint8_t  state;                     /* 0 hunting a flag, 1 in a frame,
                                         * 2 six ones: a flag or an abort  */
    uint8_t  flags, cur, nbit;
    uint16_t len;
    uint8_t  data[MAXF];
}
dem_t;

typedef struct
{
    hfspec_t  sp;
    dem_t     d[NDEM];
    uint8_t   work[MAXF];
    int32_t   dc;
    uint16_t  wi, resum;
    float     fc;                       /* centre of the bank, Hz          */
    uint32_t  frames, fixes, statAt;
    uint32_t  lastHash;
    long long lastAt;
}
hfa_t;

static hfa_t *s = NULL;

#define PLL_STEP ((uint32_t) ((((uint64_t) 1) << 32) * BAUD / FS))

static void setCentre(float fc)
{
    s->fc = fc;
    for(int i = 0; i < NDEM; i++)
    {
        float c = fc + ((float) i - (float) (NDEM / 2)) * DSTEP;
        s->d[i].dph[0] = TWO_PI * (c - SHIFT / 2.0f) / (float) FS;
        s->d[i].dph[1] = TWO_PI * (c + SHIFT / 2.0f) / (float) FS;
    }
    hft_setMarks((uint16_t) (fc - SHIFT / 2.0f), (uint16_t) (fc + SHIFT / 2.0f));
}

/* the header of an APRS UI frame: callsigns of A-Z, 0-9 and spaces, the
 * end of the addresses after 2 to 10 of them, control 0x03, PID 0xF0 */
static bool looksUi(const uint8_t *d, int len)
{
    int pos = 0;
    for(int blk = 0; blk < 10; blk++)
    {
        if(pos + 7 > len) return false;
        for(int i = 0; i < 6; i++)
        {
            uint8_t ch = d[pos + i] >> 1;
            if(!(((ch >= 'A') && (ch <= 'Z')) || ((ch >= '0') && (ch <= '9')) || (ch == ' ')) ||
               (d[pos + i] & 1))
                return false;
        }
        pos += 6;
        if(d[pos] & 1)
            return (blk >= 1) && (pos + 3 <= len) && (d[pos + 1] == 0x03) && (d[pos + 2] == 0xF0);
        pos++;
    }
    return false;
}

static void deliver(const uint8_t *ax25, int len, bool fixed)
{
    /* the same frame from a neighbour of the bank */
    uint32_t h = dec_hash(ax25, (size_t) len, 0x4846);
    long long now = getTick();
    if((h == s->lastHash) && ((now - s->lastAt) < 3000)) return;
    s->lastHash = h;
    s->lastAt   = now;
    s->frames++;
    if(fixed) s->fixes++;

    dec_aprs_frameHf(ax25, len, fixed);

    /* the console: "F4DVK-9> !4807.12N/..." */
    char ln[2][121];
    int n = aprs_rx_format(ax25, len, &ln[0][0], 2, 120);
    if(n < 1) return;
    for(const char *c = ln[0]; *c != '\0'; c++) hft_putc(*c);
    hft_putc('>');
    hft_putc(' ');
    if(n > 1) for(const char *c = ln[1]; *c != '\0'; c++) hft_putc(*c);
    if(fixed) { hft_putc(' '); hft_putc('('); hft_putc('f'); hft_putc('i'); hft_putc('x'); hft_putc(')'); }
    hft_putc('\n');
}

/* an APRS frame: UI header, information field of 7-bit characters */
static bool looksAprs(const uint8_t *d, int len)
{
    if(!looksUi(d, len)) return false;
    int pos = 14;
    while(!(d[pos - 1] & 1)) pos += 7;          /* past the digipeaters */
    for(int i = pos + 2; i < len; i++)
        if((d[i] == 0) || (d[i] & 0x80)) return false;
    return true;
}

static void frameEnd(dem_t *d)
{
    int len = d->len;
    if(len < 18) return;                        /* 2 addresses + ctl + PID + FCS */
    if(aprs_fcs_residue(d->data, len) == 0x0F47)
    {
        if(looksAprs(d->data, len - 2)) deliver(d->data, len - 2, false);
        return;
    }
    memcpy(s->work, d->data, (size_t) len);
    if(aprs_try_fix(s->work, len) && looksAprs(s->work, len - 2))
        deliver(s->work, len - 2, true);
}

static void hdlcBit(dem_t *d, uint8_t bit)
{
    d->flags = (uint8_t) ((d->flags << 1) | bit);
    if(d->state == 2)
    {
        /* the end of a frame only on a closing flag (0111 1110), never on
         * an abort (seven ones): with the noise, aborts ended most of the
         * damaged copies, and one of those passed its FCS by chance */
        if(bit == 0)
        {
            frameEnd(d);
            d->state = 1;                       /* the flag opens the next one */
            d->len   = 0;
            d->nbit  = 0;
            d->cur   = 0;
        }
        else
            d->state = 0;
        return;
    }
    if(d->state == 0)
    {
        if(d->flags == 0x7E)
        {
            d->state = 1;
            d->len   = 0;
            d->nbit  = 0;
            d->cur   = 0;
        }
        return;
    }
    if((d->flags & 0x3F) == 0x3F)               /* six ones: flag or abort */
    {
        d->state = 2;
        return;
    }
    if((d->flags & 0x3F) == 0x3E) return;       /* a stuffed zero */
    d->cur = (uint8_t) ((d->cur >> 1) | (bit << 7));
    if(++d->nbit >= 8)
    {
        if(d->len < MAXF) d->data[d->len++] = d->cur;
        else              d->state = 0;         /* too long */
        d->nbit = 0;
    }
}

static bool hfaStart(uint32_t rate)
{
    (void) rate;
    s = (hfa_t *) dec_alloc(sizeof(hfa_t));
    if(s == NULL) return false;
    memset(s, 0, sizeof(*s));
    hfspec_init(&s->sp);
    s->dc = 1208 << 8;
    setCentre(CENTRE0);
    hft_clear();
    hft_setStatus("APRS 300 Bd : en ecoute");
    return true;
}

static void hfaFeed(const int16_t *adc, size_t n)
{
    if(s == NULL) return;
    if(hft_takeReset())
    {
        /* key 0: the console and the count start again */
        hft_clear();
        s->frames = 0;
        s->fixes  = 0;
        setCentre(CENTRE0);
    }

    for(size_t i = 0; i < n; i++)
    {
        int32_t x = adc[i];
        s->dc += ((x << 8) - s->dc) >> 10;
        float y = (float) (x - (s->dc >> 8));
        (void) hfspec_put(&s->sp, (int16_t) y);         /* the waterfall */

        uint16_t w = s->wi;
        for(int k = 0; k < NDEM; k++)
        {
            dem_t *d = &s->d[k];
            float e[2];
            for(int t = 0; t < 2; t++)
            {
                d->ph[t] += d->dph[t];
                if(d->ph[t] >= TWO_PI) d->ph[t] -= TWO_PI;
                float sn, cs;
                fsincos(d->ph[t], &sn, &cs);
                float zr = y * cs, zi = -y * sn;
                d->sr[t] += zr - d->zr[t][w];
                d->si[t] += zi - d->zi[t][w];
                d->zr[t][w] = zr;
                d->zi[t][w] = zi;
                e[t] = d->sr[t] * d->sr[t] + d->si[t] * d->si[t];
            }
            float q = (e[0] - e[1]) / (e[0] + e[1] + 1.0f);
            if(q > DEAD)       d->bit = 1;
            else if(q < -DEAD) d->bit = 0;

            int32_t prev = (int32_t) d->pll >> 31;
            d->pll += PLL_STEP;
            if(((int32_t) d->pll >> 31) < prev)
            {
                hdlcBit(d, (uint8_t) ((d->bit == d->nrzi) ? 1u : 0u));   /* NRZI */
                d->nrzi = d->bit;
            }
            if(d->bit != d->pval)
            {
                int sh = (d->state != 0) ? 2 : 1;
                d->pll -= (uint32_t) ((int32_t) d->pll >> sh);
                d->pval = d->bit;
            }
        }
        s->wi = (uint16_t) ((w + 1u) % NB);

        /* the running sums from their terms again now and then: the float
         * rounding of the additions would build up */
        if(++s->resum >= 4096)
        {
            s->resum = 0;
            for(int k = 0; k < NDEM; k++)
                for(int t = 0; t < 2; t++)
                {
                    float a = 0.0f, b = 0.0f;
                    for(int j = 0; j < NB; j++) { a += s->d[k].zr[t][j]; b += s->d[k].zi[t][j]; }
                    s->d[k].sr[t] = a;
                    s->d[k].si[t] = b;
                }
        }
    }

    if(s->sp.frames - s->statAt >= 16)
    {
        char st[40];
        s->statAt = s->sp.frames;
        snprintf(st, sizeof(st), "APRS 300 Bd  %u/%u Hz  %lu trame%s",
                 (unsigned) (s->fc - SHIFT / 2.0f), (unsigned) (s->fc + SHIFT / 2.0f),
                 (unsigned long) s->frames, (s->frames > 1) ? "s" : "");
        hft_setStatus(st);
    }
}

static void hfaStop(void)
{
    hft_setMarks(0, 0);
    dec_free(s);
    s = NULL;
}

const decoder_t dec_hfaprs = { "APRS HF", FS, hfaStart, hfaFeed, hfaStop };
