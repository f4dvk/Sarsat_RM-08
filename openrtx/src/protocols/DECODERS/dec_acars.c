/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_acars.c -- ACARS plug-in (ARINC 618): the datalink of airliners on the
 * VHF air band (Europe 131.725 / 131.525 / 131.825 / 136.900 MHz, worldwide
 * 131.550), AM, MSK at 2400 bit/s on 1200 / 2400 Hz tones. The radio feeds
 * the output of its AM detector (radio driver, decoder kind DEC_ACARS).
 *
 * Demodulator: coherent MSK, the approach of acarsdec (T. Leconte), written
 * here from scratch. The audio is mixed down by 1800 Hz (the middle of the
 * two tones), filtered by a half cosine two bits long (600 Hz, the MSK
 * pulse) and read once per bit, alternately on I and Q with the sign turned
 * every second bit. A PLL on the 1800 Hz reference, fed by the quadrature
 * error at each bit, holds phase and bit timing together. The data bits come
 * out directly: a 2400 Hz bit repeats the previous one, a 1200 Hz bit turns
 * it over.
 *
 * Two builds of the demodulator: float on the MCUs with an FPU (C62 M33,
 * DM-1701 M4F), integer (ACARS_FIXED) on those without (RD-55 Cortex-M3),
 * chosen by the compiler's __ARM_FP; the host bench takes -DACARS_FIXED to
 * check the integer one against the float one.
 *
 * Block: pre-key, "+*", SYN SYN SOH, mode, address (7), technical ack,
 * label (2), block id, [STX text] ETX (last block) or ETB (more follow),
 * BCS (CRC-16, polynomial 0x8408 reflected, from 0, over mode..ETX, sent
 * low byte first), DEL. Characters: 7-bit ASCII with odd parity, LSB first.
 * Up to two characters with a parity error are repaired through the CRC
 * (one bit each). A downlink (block id a digit) carries a message number
 * (4) and a flight number (6) ahead of its text.
 */
#include "protocols/DECODERS/dec_mem.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"

#if !defined(ACARS_FIXED) && defined(__arm__) && !defined(__ARM_FP)
#define ACARS_FIXED
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define AC_SYN      0x16
#define AC_SOH      0x01
#define AC_STX      0x02
#define AC_ETX      0x03
#define AC_ETB      0x17
#define AC_NAK      0x15
#define AC_DEL      0x7F

#define AC_MAXLEN   250        /* mode..ETX + 2 BCS bytes (text <= 220)     */
#define AC_MAXPERR  4          /* more parity errors than this: not a block */
#define AC_FLEN_MAX 64         /* matched filter, two bits: rate <= 76 kHz  */

enum { S_WSYN = 0, S_SYN2, S_SOH, S_TXT, S_BCS1, S_BCS2, S_END };

typedef struct
{
    /* demodulator */
#ifdef ACARS_FIXED
    uint32_t phi;              /* reference phase, 2^32 = 2 pi              */
    uint32_t w0;               /* 1800 Hz, phase units / sample             */
    int32_t  df;               /* PLL correction, phase units / sample      */
    int32_t  pllK;             /* 0.48 x PLL gain, phase units per Q15 error */
    uint32_t clk;              /* bit clock, phase units of the reference   */
    int16_t  sinT[256];        /* sine, Q15                                 */
    int16_t  h[AC_FLEN_MAX];   /* half cosine, Q14                          */
    int16_t  bi[2 * AC_FLEN_MAX], bq[2 * AC_FLEN_MAX];
#else
    float    w0;               /* 1800 Hz, rad / sample                     */
    float    df;               /* PLL correction, rad / sample              */
    float    pllG;             /* PLL gain, per sample                      */
    float    pc, ps;           /* reference phasor e^(j phi)                */
    float    rc, rs;           /* its rotation per sample                   */
    float    clk;              /* bit clock, rad of the reference           */
    float    h[AC_FLEN_MAX];
    float    bi[2 * AC_FLEN_MAX], bq[2 * AC_FLEN_MAX];
#endif
    int      flen;
    int      idx;
    unsigned s;                /* bit counter: I / Q, sign every 2 bits     */
    dec_dc_t dc;

    /* characters and blocks */
    uint8_t  bits;
    int      nbits;
    int      state;
    int      len;
    int      perr;
    int      perrPos[AC_MAXPERR + 1];
    uint8_t  buf[AC_MAXLEN];

    /* counters */
    uint32_t blocks;           /* feed() calls, for the status line         */
    uint32_t nMsg, nBad;
    uint32_t lastSync;         /* blocks count at the last SYN SYN          */
}
acars_t;

static acars_t *ac = NULL;

/* ------------------------------------------------------------------------
 * Block decoding
 * --------------------------------------------------------------------- */

static uint16_t crcByte(uint16_t crc, uint8_t c)
{
    crc ^= c;
    for(int i = 0; i < 8; i++)
        crc = (crc & 1) ? (uint16_t) ((crc >> 1) ^ 0x8408) : (uint16_t) (crc >> 1);
    return crc;
}

static uint16_t crcBlock(const uint8_t *b, int n)
{
    uint16_t crc = 0;
    for(int i = 0; i < n; i++) crc = crcByte(crc, b[i]);
    return crc;
}

static bool oddParity(uint8_t c)
{
    c ^= (uint8_t) (c >> 4);
    c ^= (uint8_t) (c >> 2);
    c ^= (uint8_t) (c >> 1);
    return (c & 1) != 0;
}

/* CRC check, with the characters of bad parity repaired one bit each */
static bool crcRepair(acars_t *a, bool *fixed)
{
    *fixed = false;
    if(crcBlock(a->buf, a->len) == 0) return true;
    if(a->perr == 1)
    {
        uint8_t *p = &a->buf[a->perrPos[0]];
        for(int b = 0; b < 8; b++)
        {
            *p ^= (uint8_t) (1u << b);
            if(crcBlock(a->buf, a->len) == 0) { *fixed = true; return true; }
            *p ^= (uint8_t) (1u << b);
        }
    }
    else if(a->perr == 2)
    {
        uint8_t *p = &a->buf[a->perrPos[0]], *q = &a->buf[a->perrPos[1]];
        for(int b = 0; b < 8; b++)
        {
            *p ^= (uint8_t) (1u << b);
            for(int c = 0; c < 8; c++)
            {
                *q ^= (uint8_t) (1u << c);
                if(crcBlock(a->buf, a->len) == 0) { *fixed = true; return true; }
                *q ^= (uint8_t) (1u << c);
            }
            *p ^= (uint8_t) (1u << b);
        }
    }
    return false;
}

/* printable copy: line breaks become spaces, other controls '.'; out may be
 * in itself (in place): it never runs ahead of the input */
static void cleanText(char *out, size_t outLen, const uint8_t *in, int n)
{
    size_t k = 0;
    bool sp = false;
    for(int i = 0; (i < n) && (k + 1 < outLen); i++)
    {
        char c = (char) (in[i] & 0x7F);
        if((c == '\r') || (c == '\n') || (c == '\t') || (c == ' '))
        {
            if(!sp && (k > 0)) out[k++] = ' ';
            sp = true;
            continue;
        }
        sp = false;
        out[k++] = ((c < 0x20) || (c == AC_DEL)) ? '.' : c;
    }
    while((k > 0) && (out[k - 1] == ' ')) k--;
    out[k] = '\0';
}

/* a few labels worth a word on a small screen */
static const char *labelName(const char *l)
{
    static const struct { char l[3]; const char *n; } t[] =
    {
        {"SQ", "squitter"}, {"Q0", "link test"}, {"_d", "no text"},
        {"H1", "terminal"}, {"5Z", "airline"},   {"QA", "OOOI"},
        {"QB", "OOOI"},     {"QC", "OOOI"},       {"QD", "OOOI"},
        {"QE", "OOOI"},     {"QF", "OOOI"},       {"80", "position"},
        {"B9", "ATIS"},     {"A9", "ATIS"},       {"B6", "ADS-C"},
        {"H2", "weather"},  {"5U", "weather"},
    };
    for(size_t i = 0; i < sizeof(t) / sizeof(t[0]); i++)
        if((t[i].l[0] == l[0]) && (t[i].l[1] == l[1])) return t[i].n;
    return NULL;
}

/* Worked in place in the block buffer, no copy on the stack (the RD-55 rtx
 * thread has 4 KB for every decoder) */
static void publish(acars_t *a, bool fixed)
{
    uint8_t *t = a->buf;                          /* parity bits dropped */
    for(int i = 0; i < a->len; i++) t[i] &= 0x7F;
    int end = a->len - 3;                         /* index of ETX / ETB */
    bool more = (t[end] == AC_ETB);

    char mode = (char) t[0];
    char reg[8];
    int r = 0;
    for(int i = 1; i <= 7; i++)
        if((t[i] != '.') && (t[i] > 0x20) && (t[i] < 0x7F)) reg[r++] = (char) t[i];
    reg[r] = '\0';
    uint8_t ack = t[8];
    char label[3] = { (char) t[9], (char) ((t[10] == AC_DEL) ? 'd' : t[10]), '\0' };
    if((label[0] < 0x20) || (label[0] >= 0x7F)) label[0] = '.';
    if((label[1] < 0x20) || (label[1] >= 0x7F)) label[1] = '.';
    char bid = (char) t[11];
    bool down = (bid >= '0') && (bid <= '9');

    char msgno[5] = "", flight[7] = "";
    int txt = 13, ntxt = 0;
    if(t[12] == AC_STX)
    {
        if(down && (end - txt >= 10))
        {
            cleanText(msgno, sizeof(msgno), &t[txt], 4);
            cleanText(flight, sizeof(flight), &t[txt + 4], 6);
            txt += 10;
        }
        ntxt = end - txt;
        if(ntxt < 0) ntxt = 0;
    }

    /* the text, cleaned where it lies (ends at most on the ETX byte) */
    char *text = (char *) &t[txt];
    cleanText(text, (size_t) ntxt + 1, &t[txt], ntxt);

    uint32_t key = dec_hash(reg, strlen(reg), 0xACA5);
    key = dec_hash(label, 2, key);
    key = dec_hash(msgno, strlen(msgno), key);
    key = dec_hash(text, strlen(text), key);

    declog_entry_t e;
    declog_init(&e, key);
    /* aircraft and flight; no address: a ground station (squitter) */
    if(r == 0)                 declog_add(&e, DL_TITLE, "ground station");
    else if(flight[0] != '\0') declog_add(&e, DL_TITLE, "%s  %s", reg, flight);
    else                       declog_add(&e, DL_TITLE, "%s  %s", reg, down ? "" : "ground>air");
    /* label, block id, mode: "H1 terminal  B5 M2 ack" fits 25 */
    const char *ln = labelName(label);
    declog_add(&e, DL_DIM, "%s%s%s  B%c M%c%s", label, ln ? " " : "", ln ? ln : "",
               (bid >= 0x20) ? bid : '.', (mode >= 0x20) ? mode : '.',
               (ack == AC_NAK) ? "" : " ack");
    if((msgno[0] != '\0') || more || fixed)
        declog_add(&e, DL_TIME, "%s%s%s%s", (msgno[0] != '\0') ? "msg " : "", msgno,
                   more ? "  (cont.)" : "", fixed ? "  fixed" : "");
    if(text[0] != '\0') declog_addWrapped(&e, DL_TEXT, text);
    else                declog_add(&e, DL_INFO, "no text");
    declog_push(&e);
    a->nMsg++;
}

static void endBlock(acars_t *a)
{
    /* mode..ETX, then the two BCS bytes: at least 13 + 2 */
    if(a->len >= 15)
    {
        bool fixed;
        if(crcRepair(a, &fixed)) publish(a, fixed);
        else                     a->nBad++;
    }
    a->state = S_WSYN;
    a->nbits = 1;
}

/* one byte, LSB first, complete in a->bits */
static void onByte(acars_t *a)
{
    uint8_t c = a->bits;
    switch(a->state)
    {
        case S_WSYN:
            if(c == AC_SYN)                { a->state = S_SYN2; a->nbits = 8; }
            else if(c == (uint8_t) ~AC_SYN) { a->s ^= 2; a->state = S_SYN2; a->nbits = 8; }
            else                             a->nbits = 1;      /* slide one bit */
            break;

        case S_SYN2:
            if(c == AC_SYN)                { a->state = S_SOH; a->nbits = 8; a->lastSync = a->blocks; }
            else if(c == (uint8_t) ~AC_SYN) { a->s ^= 2; a->nbits = 8; }
            else                             { a->state = S_WSYN; a->nbits = 1; }
            break;

        case S_SOH:
            if(c == AC_SOH)
            {
                a->len   = 0;
                a->perr  = 0;
                a->state = S_TXT;
                a->nbits = 8;
            }
            else { a->state = S_WSYN; a->nbits = 1; }
            break;

        case S_TXT:
            a->buf[a->len] = c;
            if(!oddParity(c))
            {
                if(a->perr >= AC_MAXPERR) { a->state = S_WSYN; a->nbits = 1; a->nBad++; break; }
                a->perrPos[a->perr++] = a->len;
            }
            a->len++;
            if(((c & 0x7F) == AC_ETX) || ((c & 0x7F) == AC_ETB)) a->state = S_BCS1;
            else if(a->len >= AC_MAXLEN - 2) { a->state = S_WSYN; a->nbits = 1; a->nBad++; break; }
            a->nbits = 8;
            break;

        case S_BCS1:
            a->buf[a->len++] = c;
            a->state = S_BCS2;
            a->nbits = 8;
            break;

        case S_BCS2:
            a->buf[a->len++] = c;
            a->state = S_END;
            a->nbits = 8;
            break;

        case S_END:                 /* DEL expected, not required */
        default:
            endBlock(a);
            break;
    }
}

static inline void putBit(acars_t *a, bool one)
{
    a->bits >>= 1;
    if(one) a->bits |= 0x80;
    if(--a->nbits <= 0) onByte(a);
}

/* ------------------------------------------------------------------------
 * MSK demodulator
 * --------------------------------------------------------------------- */

#ifdef ACARS_FIXED

/* 3 pi / 2 of the reference: one bit */
#define BIT_PHASE 0xC0000000u

static void demodInit(acars_t *a, uint32_t rate)
{
    /* the tables once, in soft float: a few ms at the decoder start */
    for(int i = 0; i < 256; i++)
        a->sinT[i] = (int16_t) lrintf(32767.0f * sinf(2.0f * (float) M_PI * (float) i / 256.0f));
    for(int j = 0; j < a->flen; j++)
        a->h[j] = (int16_t) lrintf(16384.0f * cosf(2.0f * (float) M_PI * 600.0f / (float) rate *
                                                    (float) (j - a->flen / 2)));
    const double unit = 4294967296.0;                /* phase units per turn */
    a->w0 = (uint32_t) (1800.0 / (double) rate * unit + 0.5);
    /* acarsdec's 38e-4 rad per sample at 12.5 kHz, kept per bit at this rate;
     * x 0.48 of the one-pole smoothing, per unit of a Q15 error */
    double g = 38e-4 * 12500.0 / (double) rate * unit / (2.0 * M_PI);
    a->pllK = (int32_t) (0.48 * g + 0.5);
    a->phi = 0;
    a->clk = 0;
    a->df  = 0;
}

static inline void sample(acars_t *a, int32_t x)
{
    if(x > 32767)  x = 32767;
    if(x < -32767) x = -32767;

    /* mix down: x e^(-j phi) */
    uint8_t ix = (uint8_t) (a->phi >> 24);
    int32_t c = a->sinT[(uint8_t) (ix + 64)], s = a->sinT[ix];
    int k = a->idx;
    a->bi[k] = a->bi[k + a->flen] = (int16_t) ((x * c) >> 15);
    a->bq[k] = a->bq[k + a->flen] = (int16_t) (-((x * s) >> 15));
    if(++a->idx >= a->flen) a->idx = 0;

    uint32_t step = a->w0 + (uint32_t) a->df;
    a->phi += step;
    a->clk += step;
    if(a->clk < BIT_PHASE - (step >> 1)) return;
    a->clk -= BIT_PHASE;

    /* matched filter over the last two bits (oldest first) */
    const int16_t *pi = &a->bi[a->idx], *pq = &a->bq[a->idx];
    int64_t vi = 0, vq = 0;
    for(int j = 0; j < a->flen; j++)
    {
        vi += (int32_t) a->h[j] * pi[j];
        vq += (int32_t) a->h[j] * pq[j];
    }
    /* level: max + 3/8 min, within 7 % of the magnitude */
    int64_t ai = (vi < 0) ? -vi : vi, aq = (vq < 0) ? -vq : vq;
    int64_t lvl = (ai > aq) ? (ai + (aq >> 2) + (aq >> 3)) : (aq + (ai >> 2) + (ai >> 3));
    if(lvl == 0) lvl = 1;

    unsigned n = a->s++;
    int64_t vo, e;
    if(n & 1) { vo = vq; e = (vo >= 0) ? -vi : vi; }
    else      { vo = vi; e = (vo >= 0) ? vq : -vq; }
    int32_t dphi = (int32_t) ((e * 32768) / lvl);         /* Q15 */

    /* PLL: one-pole smoothed phase error (0.52 / 0.48) */
    a->df = (int32_t) (((int64_t) a->df * 17039) >> 15) +
            (int32_t) (((int64_t) a->pllK * dphi) >> 15);

    putBit(a, ((n & 2) ? -vo : vo) > 0);
}

#else

static void setRotation(acars_t *a, float step)
{
    a->rc = cosf(step);
    a->rs = sinf(step);
}

static void demodInit(acars_t *a, uint32_t rate)
{
    float fs = (float) rate;
    for(int j = 0; j < a->flen; j++)
        a->h[j] = cosf(2.0f * (float) M_PI * 600.0f / fs * (float) (j - a->flen / 2));
    a->w0   = 2.0f * (float) M_PI * 1800.0f / fs;
    /* acarsdec's 38e-4 per sample at 12.5 kHz, kept per bit at this rate */
    a->pllG = 38e-4f * 12500.0f / fs;
    a->pc   = 1.0f;
    a->ps   = 0.0f;
    setRotation(a, a->w0);
}

static inline void sample(acars_t *a, int32_t raw)
{
    float x = (float) raw;

    /* mix down: x e^(-j phi) */
    float i = x * a->pc, q = -x * a->ps;
    int k = a->idx;
    a->bi[k] = a->bi[k + a->flen] = i;
    a->bq[k] = a->bq[k + a->flen] = q;
    if(++a->idx >= a->flen) a->idx = 0;

    float npc = a->pc * a->rc - a->ps * a->rs;
    a->ps     = a->ps * a->rc + a->pc * a->rs;
    a->pc     = npc;

    float step = a->w0 + a->df;
    a->clk += step;
    if(a->clk < (float) (3.0 * M_PI / 2.0) - step / 2.0f) return;
    a->clk -= (float) (3.0 * M_PI / 2.0);

    /* matched filter over the last two bits (oldest first) */
    const float *pi = &a->bi[a->idx], *pq = &a->bq[a->idx];
    float vi = 0.0f, vq = 0.0f;
    for(int j = 0; j < a->flen; j++)
    {
        vi += a->h[j] * pi[j];
        vq += a->h[j] * pq[j];
    }
    float n = 1.0f / (sqrtf(vi * vi + vq * vq) + 1e-9f);
    vi *= n;
    vq *= n;

    unsigned s = a->s++;
    float vo, dphi;
    if(s & 1) { vo = vq; dphi = (vo >= 0.0f) ? -vi : vi; }
    else      { vo = vi; dphi = (vo >= 0.0f) ? vq : -vq; }

    /* PLL: one-pole smoothed phase error */
    a->df = 0.52f * a->df + 0.48f * a->pllG * dphi;
    setRotation(a, a->w0 + a->df);

    /* the reference phasor back on the unit circle */
    float g = 1.5f - 0.5f * (a->pc * a->pc + a->ps * a->ps);
    a->pc *= g;
    a->ps *= g;

    putBit(a, ((s & 2) ? -vo : vo) > 0.0f);
}

#endif

/* ------------------------------------------------------------------------
 * Plug-in
 * --------------------------------------------------------------------- */

static bool start(uint32_t rate)
{
    ac = (acars_t *) dec_alloc(sizeof(acars_t));
    if(ac == NULL) return false;
    memset(ac, 0, sizeof(*ac));

    ac->flen = (int) (rate / 1200) + 1;
    if(ac->flen > AC_FLEN_MAX) ac->flen = AC_FLEN_MAX;
    demodInit(ac, rate);
    ac->state = S_WSYN;
    ac->nbits = 1;
    declog_status("listen");
    return true;
}

static void feed(const int16_t *adc, size_t n)
{
    if(ac == NULL) return;
    for(size_t i = 0; i < n; i++)
        sample(ac, dec_sample(&ac->dc, adc[i]));

    if((++ac->blocks % 10) == 0)
    {
        char s[48];               /* declog_status() keeps what fits */
        /* "MSK": SYN SYN seen within the last second (20 blocks) */
        bool sync = (ac->lastSync != 0) && ((ac->blocks - ac->lastSync) < 20);
        snprintf(s, sizeof(s), "%s  msg %lu  bad %lu", sync ? "MSK" : "listen",
                 (unsigned long) ac->nMsg, (unsigned long) ac->nBad);
        declog_status(s);
    }
}

static void stop(void)
{
    dec_free(ac);
    ac = NULL;
}

/* 48 kHz: the C62 capture picks samples without filtering, the full rate
 * keeps the AM detector hiss from folding onto the 1200 / 2400 Hz tones;
 * the RD-55 reads its ADC at that rate too (Marine, ISM, sondes) */
const decoder_t dec_acars = { "ACARS", 48000, start, feed, stop };
