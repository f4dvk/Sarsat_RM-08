/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_ism.c -- ISM 433 MHz plug-in. The FM discriminator hiss collapses
 * while an OOK carrier is on: the UVLink envelope detector (ookpulse.c)
 * turns that into pulse / gap durations. Here the packet is split into rows
 * at the long gaps between repeats, each row is sliced as PWM (long pulse =
 * 1, remotes) or PPM (long gap = 1, sensors), the repeats are voted bit by
 * bit (the detector flips a few bits per row), then the protocols are tried:
 * Rubicson (own code, with the 32-bit variant seen on air), 34 rtl_433
 * weather sensor decoders (rtl433/, inFactory, Nexus, Prologue, Auriol,
 * LaCrosse, TFA, Bresser, Oregon SL109H...: temperature, humidity,
 * battery, rain, wind) and EV1527 / PT2262 remotes. Anything else is shown
 * as "PWM n bits" / "PPM n bits" with the hex code and its timing.
 *
 * Only valid frames are shown: the repeats must confirm the code (two rows
 * identical to the vote, or three rows or more with a clear majority on
 * every bit and few bits corrected, then shown as corrected), the protocol
 * checks must pass and the values be plausible. Bursts of noise or
 * interference are only counted in the status line ("ok" / "rej").
 */
#include "protocols/DECODERS/dec_mem.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/ookpulse.h"
#include "protocols/DECODERS/fskburst.h"
#include "protocols/DECODERS/ismscan.h"
#include "protocols/DECODERS/rtl433.h"
#ifdef PLATFORM_RD55
#include "core/state.h"
#include "interfaces/delays.h"              /* getTick() for the diagnostics */
void rd55_consoleLine(const char *line);    /* platform.c, polled USART1 */
#endif

/* bench trace (console command T of the RM-08; ISM_TRACE=1 on the host) */
#if defined(PLATFORM_RM08)
extern volatile uint8_t rm08_traceOn;
void rm08_log(const char *fmt, ...);
#elif defined(PLATFORM_RD55)
#define rm08_traceOn 0
static inline void rm08_log(const char *fmt, ...) { (void) fmt; }
#else
#include <stdarg.h>
static int rm08_traceOn = -1;
static void rm08_log(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); vprintf(fmt, ap); va_end(ap); printf("\n");
}
#endif

#if defined(PLATFORM_RD55)
#define TRACE_PULSES 9
#else
#define TRACE_PULSES 80
#endif
#define ISM_MAX_ROWS  16
#define ISM_MAX_BITS  96
#define ISM_PREV_ROWS 4             /* rows kept from an unconfirmed packet */
#define ISM_PREV_MS   250           /* for the next packet within this time  */

typedef struct
{
    uint8_t bits[ISM_MAX_BITS];
    int     n;
}
row_t;

/* one voted frame of a packet */
typedef struct
{
    int     len;
    uint8_t bits[ISM_MAX_BITS];
    int     used;           /* rows in the vote          */
    int     same;           /* rows equal to the vote    */
    int     weak;           /* bits under a 2/3 majority */
    int     disagree;       /* bits not unanimous        */
    bool    rubi;           /* Rubicson CRC right        */
}
vote_t;

/* work buffers of the packet analysis, allocated with the mode only */
typedef struct
{
    uint16_t gaps[OOK_MAX_PULSES];
    uint16_t per[OOK_MAX_PULSES];
    row_t    rows[ISM_MAX_ROWS];
    vote_t   v, fb;             /* candidate vote, first confirmed one */
    row_t    prev[ISM_PREV_ROWS];   /* rows of the last unconfirmed packet */
}
ism_work_t;

static ook_t      *ook  = NULL;
static fsk_t      *fsk  = NULL;
static ism_work_t *work = NULL;
static dec_dc_t    dc;
static uint32_t    blocks, packets, nOk, nRej;
static uint32_t    rateHz, nSamples;
static uint32_t    prevAt;              /* sample count at the kept packet */
static int         nPrev;
static bool        prevPwm;

/* Two-level clustering of a set of durations (1-D 2-means): centres lo / hi,
 * returns the threshold between them, or 0 if the set is one level only
 * (hi < 1.5 lo, or fewer than 4 values). */
static uint32_t splitLevel(const uint16_t *v, int n, uint32_t *lo, uint32_t *hi)
{
    uint32_t mn = 0xFFFF, mx = 0;
    for(int i = 0; i < n; i++)
    {
        if(v[i] < mn) mn = v[i];
        if(v[i] > mx) mx = v[i];
    }
    *lo = mn; *hi = mx;
    if((n < 4) || (mx == 0)) return 0;

    uint32_t c0 = mn, c1 = mx;
    for(int it = 0; it < 8; it++)
    {
        uint32_t thr = (c0 + c1) / 2, s0 = 0, s1 = 0, n0 = 0, n1 = 0;
        for(int i = 0; i < n; i++)
        {
            if(v[i] <= thr) { s0 += v[i]; n0++; }
            else            { s1 += v[i]; n1++; }
        }
        if((n0 == 0) || (n1 == 0)) return 0;
        c0 = s0 / n0; c1 = s1 / n1;
    }
    *lo = c0; *hi = c1;
    if(c1 * 2 < c0 * 3) return 0;
    return (c0 + c1) / 2;
}

/* value at the given fraction of the sorted set (insertion sort, n small) */
static uint32_t percentile(uint16_t *v, int n, int pct)
{
    for(int i = 1; i < n; i++)
    {
        uint16_t x = v[i]; int j = i - 1;
        while((j >= 0) && (v[j] > x)) { v[j + 1] = v[j]; j--; }
        v[j + 1] = x;
    }
    if(n == 0) return 0;
    int k = (n - 1) * pct / 100;
    return v[k];
}

static uint64_t bitsToU64(const uint8_t *b, int from, int n)
{
    uint64_t v = 0;
    for(int i = 0; i < n; i++) v = (v << 1) | (b[from + i] & 1);
    return v;
}

static void hexBits(const uint8_t *b, int n, char *out, size_t len)
{
    size_t k = 0;
    for(int i = 0; (i < n) && (k + 2 < len); i += 4)
    {
        int nb = (n - i >= 4) ? 4 : n - i;
        uint32_t v = (uint32_t) bitsToU64(b, i, nb) << (4 - nb);
        out[k++] = "0123456789ABCDEF"[v & 0xF];
    }
    out[k] = '\0';
}

/* CRC-8, MSB first, no reflection */
static uint8_t crc8(const uint8_t *d, int n, uint8_t poly, uint8_t init)
{
    uint8_t c = init;
    for(int i = 0; i < n; i++)
    {
        c ^= d[i];
        for(int k = 0; k < 8; k++)
            c = (uint8_t) ((c & 0x80) ? ((c << 1) ^ poly) : (c << 1));
    }
    return c;
}

/*
 * Rubicson family (Rubicson, TFA 30.3197, inFactory...): id(8) batt(1) 0(1)
 * ch(2) temp(12, signed, 0.1 C) [0xF nibble] crc(8), the CRC-8 0x31 / 0x6c
 * of rtl_433 over the id, flags, temperature and the 0xF nibble. The usual
 * sensor sends 36 bits with 1000 / 2000 us gaps; a 32-bit variant with
 * 2000 / 4000 us gaps that does not send the 0xF nibble but keeps it in its
 * CRC was received on air (2026-11-11, two frames 12.3 / 12.2 C, both CRCs
 * right). crcAt: first bit of the CRC.
 */
static bool rubicsonOk(const uint8_t *bits, int crcAt)
{
    uint8_t d[4] = { (uint8_t) bitsToU64(bits, 0, 8), (uint8_t) bitsToU64(bits, 8, 8),
                     (uint8_t) bitsToU64(bits, 16, 8), 0xF0 };
    return crc8(d, 4, 0x31, 0x6c) == (uint8_t) bitsToU64(bits, crcAt, 8);
}

/* what the card needs from the packet */
typedef struct
{
    const ook_packet_t *pk;
    const row_t        *rows;
    int                 nr;
    bool                pwm, ppm;
    uint32_t            pLo, pHi, gLo, gHi, rowGap;
}
pkCtx_t;

#define OFF_OUT  (-128)

/* lengths of the protocols decoded, preferred on a tie */
static bool knownLen(int n)
{
    static const uint8_t known[] = {24, 32, 36, 37, 40, 42, 44, 48, 52, 64, 68};
    for(unsigned k = 0; k < sizeof(known); k++)
        if(known[k] == n) return true;
    return false;
}

/* Candidate frame lengths, best first: rows of that length, plus (PPM)
 * rows one bit off that join the vote; ties: a protocol length, more rows
 * of the exact length, the longer one. At least two rows. */
static int pickLengths(const row_t *rows, int nr, bool ppm, int *out, int max)
{
    int lens[ISM_MAX_ROWS], score[ISM_MAX_ROWS], exact[ISM_MAX_ROWS];
    int nl = 0;
    for(int j = 0; j < nr; j++)
    {
        int n = rows[j].n;
        if(n < 8) continue;
        bool seen = false;
        for(int i = 0; i < nl; i++) if(lens[i] == n) seen = true;
        if(!seen) lens[nl++] = n;
    }
    for(int i = 0; i < nl; i++)
    {
        exact[i] = score[i] = 0;
        for(int j = 0; j < nr; j++)
        {
            int d = rows[j].n - lens[i];
            if(d == 0) exact[i]++;
            if((d == 0) || (ppm && ((d == 1) || (d == -1)))) score[i]++;
        }
    }
    int no = 0;
    while(no < max)
    {
        int b = -1;
        for(int i = 0; i < nl; i++)
        {
            if(score[i] < 2) continue;
            if(b < 0) { b = i; continue; }
            int ki = knownLen(lens[i]), kb = knownLen(lens[b]);
            if((score[i] > score[b]) ||
               ((score[i] == score[b]) && ((ki > kb) ||
               ((ki == kb) && ((exact[i] > exact[b]) ||
               ((exact[i] == exact[b]) && (lens[i] > lens[b])))))))
                b = i;
        }
        if(b < 0) break;
        out[no++] = lens[b];
        score[b] = 0;
    }
    return no;
}

/* Bit-by-bit vote of the rows at length L. PPM rows one bit short have
 * usually lost their first bit (the pulse right after the long sync gap is
 * the one the detector misses, seen on air) or their last one; rows one bit
 * longer carry an extra bit at the start or the end: such a row joins the
 * vote aligned the way it matches the rows of length L (one bit off at
 * most). off[j]: row bit k = vote bit b - off. */
static void voteRows(const row_t *rows, int nr, int L, bool ppm, vote_t *v)
{
    int8_t off[ISM_MAX_ROWS];
    int cnt = 0;
    memset(v, 0, sizeof(*v));
    v->len = L;

    /* first vote, on the rows of length L */
    for(int j = 0; j < nr; j++) if(rows[j].n == L) cnt++;
    for(int b = 0; b < L; b++)
    {
        int ones = 0;
        for(int j = 0; j < nr; j++) if(rows[j].n == L) ones += rows[j].bits[b];
        v->bits[b] = (ones * 2 > cnt) ? 1 : 0;
    }

    for(int j = 0; j < nr; j++)
    {
        int d = rows[j].n - L;
        off[j] = (d == 0) ? 0 : OFF_OUT;
        if(ppm && ((d == -1) || (d == 1)) && (cnt > 0))
        {
            const int8_t try[2] = { (int8_t) ((d < 0) ? 1 : -1), 0 };
            int best = 99, bo = OFF_OUT;
            for(int c = 0; c < 2; c++)
            {
                int m = 0;
                for(int b = 0; b < L; b++)
                {
                    int k = b - try[c];
                    if((k >= 0) && (k < rows[j].n)) m += (rows[j].bits[k] != v->bits[b]);
                }
                if(m < best) { best = m; bo = try[c]; }
            }
            if(best <= 1) off[j] = (int8_t) bo;
        }
        else if(ppm && ((d == -1) || (d == 1)))
            off[j] = (d < 0) ? 1 : -1;      /* no row of length L: as the sync loss usually does */
        if(off[j] != OFF_OUT) v->used++;
    }

    /* final vote over all the rows kept */
    for(int b = 0; b < L; b++)
    {
        int ones = 0, n = 0;
        for(int j = 0; j < nr; j++)
        {
            if(off[j] == OFF_OUT) continue;
            int k = b - off[j];
            if((k < 0) || (k >= rows[j].n)) continue;
            ones += rows[j].bits[k];
            n++;
        }
        if(n == 0) continue;
        v->bits[b] = (ones * 2 > n) ? 1 : 0;
        if((ones != 0) && (ones != n)) v->disagree++;
        int maj = (ones > n - ones) ? ones : n - ones;
        if(maj * 3 < n * 2) v->weak++;          /* majority under 2/3 */
    }

    /* rows identical to the vote, over the bits they carry */
    for(int j = 0; j < nr; j++)
    {
        if(off[j] == OFF_OUT) continue;
        bool eq = true;
        for(int b = 0; (b < L) && eq; b++)
        {
            int k = b - off[j];
            if((k >= 0) && (k < rows[j].n)) eq = (rows[j].bits[k] == v->bits[b]);
        }
        if(eq) v->same++;
    }

    /* Rubicson 32-bit variant: a 31-bit vote lost its first bit in every
     * row, the CRC tells which it was */
    if(ppm && (v->len == 31))
    {
        uint8_t c32[32];
        for(int p0 = 0; p0 < 2; p0++)
        {
            c32[0] = (uint8_t) p0;
            memcpy(c32 + 1, v->bits, 31);
            if(rubicsonOk(c32, 24))
            {
                memcpy(v->bits, c32, 32);
                v->len = 32;
                break;
            }
        }
    }
    v->rubi = ppm && (((v->len == 32) && rubicsonOk(v->bits, 24)) ||
                      (((v->len == 36) || (v->len == 37)) &&
                       (bitsToU64(v->bits, 24, 4) == 0xF) && rubicsonOk(v->bits, 28)));
#ifdef ISM_DEBUG
    printf("[vote] len %d used %d same %d weak %d disagree %d rubi %d\n",
           v->len, v->used, v->same, v->weak, v->disagree, v->rubi);
#endif
}

/* Confirmation by the repeats: two rows identical to the vote, or three
 * rows or more with a 2/3 majority on every bit and few bits corrected (a
 * vote of three rows always has a 2/3 majority: 14 bits corrected out of 36
 * was garbage on air), or a right Rubicson CRC over two rows that differ.
 * All-0 / all-1 is not a code. */
static bool confirmed(const vote_t *v)
{
    if(v->len < 12) return false;
    int ones = 0;
    for(int b = 0; b < v->len; b++) ones += v->bits[b];
    if((ones == 0) || (ones == v->len)) return false;
    return (v->same >= 2) ||
           ((v->used >= 3) && (v->weak == 0) && (v->disagree * 8 <= v->len)) ||
           (v->rubi && (v->used >= 2));
}

/* the protocols: Rubicson (own, 32-bit variant), the rtl_433 decoders,
 * EV1527 / PT2262 remotes */
static bool decodeProto(const vote_t *v, const pkCtx_t *cx, declog_entry_t *e,
                        char *mic, size_t micLen)
{
    const uint8_t *bits = v->bits;
    if(v->rubi)
    {
        int16_t t12 = (int16_t) bitsToU64(bits, 12, 12);
        if(t12 & 0x800) t12 = (int16_t) (t12 - 0x1000);
        int t = t12;
        declog_add(e, DL_TITLE, "Rubicson id %02lX ch%lu", (unsigned long) bitsToU64(bits, 0, 8),
                   (unsigned long) (bitsToU64(bits, 10, 2) + 1));
        declog_add(e, DL_INFO, "%s%d.%dC  batt %s", (t < 0) ? "-" : "", abs(t) / 10, abs(t) % 10,
                   bits[8] ? "OK" : "LOW");
        snprintf(mic, micLen, "CRC");
        return true;
    }

    if(rtl433_decode(bits, v->len, cx->pwm, cx->pwm ? cx->pLo : cx->gLo,
                     cx->pwm ? cx->pHi : cx->gHi, e, mic, micLen))
        return true;

    /* EV1527 / PT2262: 24 PWM bits, 20-bit address + 4 data bits */
    if(cx->pwm && ((v->len == 24) || (v->len == 25)))
    {
        uint32_t code = (uint32_t) bitsToU64(bits, 0, 24);
        declog_add(e, DL_TITLE, "EV1527 %05lX", (unsigned long) (code >> 4));
        declog_add(e, DL_INFO, "button %lX  code %06lX", (unsigned long) (code & 0xF),
                   (unsigned long) code);
        /* PT2262 tri-state view: 00 = 0, 11 = 1, 01 = F */
        char tri[13];
        bool isTri = true;
        for(int i = 0; i < 12; i++)
        {
            uint8_t a = bits[2 * i], b = bits[2 * i + 1];
            tri[i] = (a == 0 && b == 0) ? '0' : (a == 1 && b == 1) ? '1' : (a == 0 && b == 1) ? 'F' : '?';
            if(tri[i] == '?') isTri = false;
        }
        tri[12] = '\0';
        if(isTri) declog_add(e, DL_DIM, "PT2262 %s", tri);
        return true;
    }

    /*
     * Fixed-code gate and garage remotes, told by their length and their
     * short pulse (the element time of the Flipper Zero Sub-GHz protocols):
     * 12 bits at ~320 us CAME, at ~700 us Nice FLO. Neither has a check:
     * the family is a likely one, the code is what was received. 64-66 bits
     * at ~400 us is a KeeLoq rolling code (HCS200 / HCS300): the code
     * changes at each press, only the frame is shown.
     */
    if(cx->pwm && ((v->len == 12) || (v->len == 13)))
    {
        uint32_t code = (uint32_t) bitsToU64(bits, 0, 12);
        declog_add(e, DL_TITLE, "%s %03lX", (cx->pLo < 500) ? "CAME 12b" : "Nice FLO 12b",
                   (unsigned long) code);
        declog_add(e, DL_INFO, "fixed code, 12 bits");
        return true;
    }
    if(cx->pwm && (v->len >= 64) && (v->len <= 67) && (cx->pLo >= 250) && (cx->pLo <= 600))
    {
        declog_add(e, DL_TITLE, "KeeLoq rolling code");
        declog_add(e, DL_INFO, "%d bits, changes each press", v->len);
        return true;
    }
    return false;
}

/* hex, timing, corrections, scan channel; unknown protocol: what is needed
 * to identify it, on the detail view (MENU): pulse width and row separator,
 * length of every row (a row split in two shows here), the voted bits */
static void finishCard(declog_entry_t *e, const vote_t *v, const pkCtx_t *cx,
                       const char *mic, bool unknown)
{
    char hex[ISM_MAX_BITS / 4 + 2];
    hexBits(v->bits, v->len, hex, sizeof(hex));
    declog_add(e, DL_POS, "%s", hex);

    /* modulation first (user request 2026-11-20, like the "FSK ..." line),
     * then the timing; integrity check short: the line is 25 glyphs */
    const char *m = !strcmp(mic, "CHECKSUM") ? "SUM" : !strcmp(mic, "PARITY") ? "PAR" : mic;
    if(cx->pwm)
        declog_add(e, DL_DIM, "PWM %lu/%luus x%d%s%.4s", (unsigned long) cx->pLo,
                   (unsigned long) cx->pHi, v->used, m[0] ? " " : "", m);
    else
        declog_add(e, DL_DIM, "PPM %lu/%luus x%d%s%.4s", (unsigned long) cx->gLo,
                   (unsigned long) cx->gHi, v->used, m[0] ? " " : "", m);
    if(v->disagree)
        declog_add(e, DL_WARN, "%d bit(s) corrected", v->disagree);

    /* band scan: the channel where the frame was found */
    uint32_t f = ismscan_dwellFreq();
    if(f != 0)
        declog_add(e, DL_DIM, "%lu.%03lu MHz", (unsigned long) (f / 1000000u),
                   (unsigned long) ((f % 1000000u) / 1000u));
    ismscan_validFrame();

    if(unknown)
    {
        const ook_packet_t *pk = cx->pk;
        uint16_t *tmp = work->per;
        for(int i = 0; i < pk->n; i++) tmp[i] = pk->pulse[i];
        uint32_t pMed = percentile(tmp, pk->n, 50);
        int ns = 0;
        for(int i = 0; i < pk->n - 1; i++)
            if(pk->gap[i] >= cx->rowGap) tmp[ns++] = pk->gap[i];
        uint32_t sMed = ns ? percentile(tmp, ns, 50) : 0;
        declog_add(e, DL_DIM, "pulse %luus sync %luus", (unsigned long) pMed,
                   (unsigned long) sMed);

        char rl[DECLOG_CHARS];
        int k = snprintf(rl, sizeof(rl), "rows");
        for(int j = 0; (j < cx->nr) && (k < (int) sizeof(rl) - 4); j++)
            k += snprintf(rl + k, sizeof(rl) - (size_t) k, " %d", cx->rows[j].n);
        declog_add(e, DL_DIM, "%s", rl);

        for(int from = 0; from < v->len; from += 20)      /* 20 fit a line */
        {
            char bl[DECLOG_CHARS];
            int nb = (v->len - from > 20) ? 20 : v->len - from;
            for(int b = 0; b < nb; b++) bl[b] = (char) ('0' + v->bits[from + b]);
            bl[nb] = '\0';
            declog_add(e, DL_DIM, "%s", bl);
        }
    }

    nOk++;
    declog_push(e);
}

/* the rows of an unconfirmed packet, for the next one (frames of 12 bits
 * or more only) */
static void keepRows(const row_t *rows, int nr, bool pwm)
{
    nPrev = 0;
    for(int j = 0; (j < nr) && (nPrev < ISM_PREV_ROWS); j++)
        if(rows[j].n >= 12) work->prev[nPrev++] = rows[j];
    prevAt  = nSamples;
    prevPwm = pwm;
}

/* bench: time spent in the two packet analyses (console trace T1) */
static uint32_t profPkMs, profPkN, profFskMs, profFskN;
static void onPacketBody(const ook_packet_t *pk, void *user);
static void onPacket(const ook_packet_t *pk, void *user)
{
    long long t0 = getTick();
    {
#if !defined(PLATFORM_RD55)
        if(rm08_traceOn < 0) rm08_traceOn = (getenv("ISM_TRACE") != NULL) ? 1 : 0;
#endif
        if(rm08_traceOn && (pk->n >= 8))
        {
            char l[TRACE_PULSES * 12 + 40]; int k = snprintf(l, sizeof(l), "RM08 pk n %d scan %lu:", pk->n,
                                          (unsigned long) ismscan_dwellFreq());
            for(int i = 0; (i < pk->n) && (i < TRACE_PULSES); i++)
                k += snprintf(l + k, sizeof(l) - (size_t) k, " %u/%u", pk->pulse[i], pk->gap[i]);
            rm08_log("%s", l);
        }
    }
    onPacketBody(pk, user);
    profPkMs += (uint32_t) (getTick() - t0); profPkN++;
}

static void onPacketBody(const ook_packet_t *pk, void *user)
{
    (void) user;
    if((pk->n < 8) || (work == NULL)) return;
    packets++;
#ifdef ISM_DEBUG
    printf("[ook] packet n=%d\n", pk->n);
    for(int i = 0; i < pk->n; i++) printf("%u %u%s", pk->pulse[i], pk->gap[i], ((i % 8) == 7) ? "\n" : " | ");
    printf("\n");
#endif

    /* row separators: gaps well above the long data gap (90th percentile:
     * separators are one per row, a few percent of the gaps) */
    uint16_t *gaps = work->gaps;
    int ng = 0;
    for(int i = 0; i < pk->n - 1; i++) gaps[ng++] = pk->gap[i];
    uint32_t p90 = percentile(gaps, ng, 90);
    uint32_t rowGap = (p90 * 3) / 2;
    if(rowGap < 1500) rowGap = 1500;

    ng = 0;
    for(int i = 0; i < pk->n - 1; i++)
        if(pk->gap[i] < rowGap) gaps[ng++] = pk->gap[i];

    /* PWM (pulse width carries the bit) when the pulses come in two widths
     * at least 2:1 apart (remotes: 1:3); PPM sensors keep a constant pulse,
     * the gap carries the bit. Gaps are not a reliable criterion: a pulse
     * missed by the detector merges two gaps into a long one. */
    uint32_t pLo, pHi, gLo, gHi;
    uint32_t pThr = splitLevel(pk->pulse, pk->n, &pLo, &pHi);
    uint32_t gThr = splitLevel(gaps, ng, &gLo, &gHi);
    uint32_t pR = pThr ? (pHi * 100) / (pLo ? pLo : 1) : 0;
    /* long pulses: a fair share of the pulses in PWM; a PPM sensor with a
     * preamble of longer pulses (inFactory: 4 x 1000 us before the 500 us
     * data pulses, 9 % of the pulses) stays PPM */
    int nLong = 0;
    for(int i = 0; i < pk->n; i++) if(pk->pulse[i] > pThr) nLong++;
    bool pwm = (pThr != 0) && (pR >= 200) && (nLong * 100 >= pk->n * 15);
    bool ppm = !pwm && (gThr != 0);
    if(!pwm && !ppm)
    {
        nRej++;                       /* no PWM / PPM pattern: noise */
        return;
    }

    /* rows */
    row_t *rows = work->rows;
    int nr = 0;
    memset(&rows[0], 0, sizeof(row_t));

    /* PWM bit period: median of pulse + gap over the data gaps. A short pulse
     * missed by the envelope detector (the usual failure, a '0' of a remote)
     * leaves a span of several periods until the next pulse: the missing bits
     * are re-inserted as zeros. */
    uint32_t period = 0;
    if(pwm)
    {
        uint16_t *per = work->per;
        int np = 0;
        for(int i = 0; i < pk->n - 1; i++)
            if(pk->gap[i] < rowGap)
            {
                uint32_t t = (uint32_t) pk->pulse[i] + pk->gap[i];
                per[np++] = (uint16_t) ((t > 65535) ? 65535 : t);
            }
        period = percentile(per, np, 25);   /* spans of one period are the majority */
        uint32_t p75 = percentile(per, np, 75);
        if(period == 0) period = pLo + gHi;
        rowGap = period * 3;
        /* constant gap, the period follows the pulse (LaCrosse TX: 550 or
         * 1400 us + 1000 us): a long bit is not a missed pulse, no zeros
         * re-inserted */
        if(p75 * 10 > period * 13)
        {
            rowGap = p75 * 2;
            period = 0;
        }
    }

    for(int i = 0; (i < pk->n) && (nr < ISM_MAX_ROWS); i++)
    {
        bool sep  = (i == pk->n - 1) || (pk->gap[i] >= rowGap);
        row_t *r  = &rows[nr];
        if(pwm)
        {
            if(r->n < ISM_MAX_BITS) r->bits[r->n++] = (pk->pulse[i] > pThr) ? 1 : 0;
            if(!sep && (period > 0))
            {
                uint32_t span = (uint32_t) pk->pulse[i] + pk->gap[i];
                uint32_t m = (span + period / 2) / period;
                for(uint32_t k = 1; (k < m) && (r->n < ISM_MAX_BITS); k++)
                    r->bits[r->n++] = 0;
            }
        }
        else if(!sep)
        {
            if(r->n < ISM_MAX_BITS) r->bits[r->n++] = (pk->gap[i] > gThr) ? 1 : 0;
        }
        if(sep && (r->n > 0))
        {
            /* EV1527 / PT2262: the sync pulse ends the row, drop it */
            if(pwm && (r->n == 25)) r->n = 24;
            nr++;
            if(nr < ISM_MAX_ROWS) memset(&rows[nr], 0, sizeof(row_t));
        }
    }
    if(nr == 0) { nRej++; return; }


#ifdef ISM_DEBUG
    printf("[rows] %d %s pThr %lu (%lu/%lu) gThr %lu (%lu/%lu) rowGap %lu\n", nr, pwm ? "PWM" : "PPM",
           (unsigned long) pThr, (unsigned long) pLo, (unsigned long) pHi, (unsigned long) gThr,
           (unsigned long) gLo, (unsigned long) gHi, (unsigned long) rowGap);
    for(int j = 0; j < nr; j++)
    {
        printf("  row %2d n %2d ", j, rows[j].n);
        for(int b = 0; b < rows[j].n; b++) putchar('0' + rows[j].bits[b]);
        putchar('\n');
    }
#endif

    /* frame length: up to three candidates, the lengths most rows support
     * (PPM: rows one bit off count too), each voted; the first one a
     * protocol recognises is shown, else the first confirmed one as raw
     * bits. rtl_433 decoders want the exact length: inFactory rows on air
     * were 41 41 40 41 41 40 bits for a 40-bit frame. */
    int cand[3];
    int nc = pickLengths(rows, nr, ppm, cand, 3);

    /* Repeats sent as separate packets (silence over 30 ms between them:
     * Auriol HG02832 61 ms) give one row per packet, never confirmed alone:
     * the rows of a packet without two rows of one length are kept a moment
     * and vote with the next such packet of the same slicing. */
    int nOwn = nr;
    if((nc == 0) && (nPrev > 0) && (prevPwm == pwm) &&
       (nSamples - prevAt < rateHz / 1000u * ISM_PREV_MS))
    {
        for(int j = 0; (j < nPrev) && (nr < ISM_MAX_ROWS); j++) rows[nr++] = work->prev[j];
        nc = pickLengths(rows, nr, ppm, cand, 3);
    }
    nPrev = 0;
    if(nc == 0)                         /* no stable row length */
    {
        keepRows(rows, nOwn, pwm);
        nRej++;
        return;
    }

    pkCtx_t cx = { pk, rows, nr, pwm, ppm, pLo, pHi, gLo, gHi, rowGap };
    vote_t *v  = &work->v;
    vote_t *fb = &work->fb;
    bool haveFb = false;
    for(int c = 0; c < nc; c++)
    {
        voteRows(rows, nr, cand[c], ppm, v);
        if(!confirmed(v)) continue;

        declog_entry_t e;
        declog_init(&e, dec_hash(v->bits, (size_t) v->len, 0));
        char mic[12] = "";
        if(decodeProto(v, &cx, &e, mic, sizeof(mic)))
        {
            finishCard(&e, v, &cx, mic, false);
            return;
        }
        if(!haveFb)
        {
            *fb = *v;
            haveFb = true;
        }
    }
    if(!haveFb)
    {
        keepRows(rows, nOwn, pwm);
        nRej++;
        return;
    }

    declog_entry_t e;
    declog_init(&e, dec_hash(fb->bits, (size_t) fb->len, 0));
    declog_add(&e, DL_TITLE, "%s %d bits", pwm ? "PWM" : "PPM", fb->len);
    finishCard(&e, fb, &cx, "", true);
}

/* a 2-FSK burst decoded: Bresser / LaCrosse / ... (rtl433_decodeFsk) */
static void onFskBurst(const fsk_packet_t *pk, void *user)
{
    (void) user;
    packets++;
#ifdef PLATFORM_RD55
    /* field capture: with "Gain dec" at 0 every burst's twin traces go to
     * the console, for offline tuning of the FSK slicer on real sensors.
     * One burst every 5 s at most: a dump is ~8 KB and the polled write
     * at 115200 bauds stalls the rtx thread for its duration. */
    static uint32_t lastDump = 0;
    if((state.settings.sarsat_gain == 0) &&
       ((nSamples - lastDump) > rateHz * 5u))
    {
        lastDump = nSamples;
        char line[136];
        sniprintf(line, sizeof(line), "FSKDUMP n %d us %lu",
                  pk->n, (unsigned long) pk->us);
        rd55_consoleLine(line);
        for(int i = 0; i < pk->n; i += 16)
        {
            int k = sniprintf(line, sizeof(line), "FD ");
            for(int j = i; (j < pk->n) && (j < i + 16); j++)
                k += sniprintf(line + k, sizeof(line) - (size_t) k,
                               "%04x%04x", pk->trace[j], pk->hiss[j]);
            rd55_consoleLine(line);
        }
    }
#endif
#ifdef ISM_DEBUG
    printf("[fsk] burst %lu us, trace %d\n", (unsigned long) pk->us, pk->n);
    {
        FILE *tf = fopen("/tmp/fsktrace.bin", "ab");
        if(tf != NULL)
        {
            uint32_t hdr[2] = { (uint32_t) pk->n, (uint32_t) pk->us };
            fwrite(hdr, sizeof(hdr), 1, tf);
            fwrite(pk->trace, sizeof(uint16_t), (size_t) pk->n, tf);
            fwrite(pk->hiss, sizeof(uint16_t), (size_t) pk->n, tf);
            fclose(tf);
        }
    }
#endif
    /* quick plausibility gate: during a real frame the tone collapses the
     * hiss, so the envelope trace is two-level with a deep low side. The
     * open-squelch noise that works the burst gate is single-level: it
     * stops here, silently -- it is not a rejected frame and it was
     * flooding the "rej" count of the status line (user, 2026-11-20). */
    uint32_t sum = 0;
    for(int i = 0; i < pk->n; i++) sum += pk->hiss[i];
    uint32_t mean = sum / (uint32_t) pk->n;
    uint32_t lo = 0, hi = 0, nlo = 0, nhi = 0;
    for(int i = 0; i < pk->n; i++)
    {
        if(pk->hiss[i] < mean) { lo += pk->hiss[i]; nlo++; }
        else                   { hi += pk->hiss[i]; nhi++; }
    }
    if((nlo < (uint32_t) pk->n / 8) || (nhi < (uint32_t) pk->n / 8))
        return;
    uint32_t mlo = lo / nlo, mhi = hi / nhi;
    if(mlo * 5 >= mhi * 3)              /* low side above 60 %: no collapse */
        return;

    /* An on-off keyed frame is being received (pulses already counted):
     * its carrier bursts open this gate too, and an analysis here -- 200 ms
     * on the RM-08 -- loses the samples of the frame under way. A real FSK
     * frame is one continuous carrier for the pulse detector: one pulse at
     * most (2026-12-06, RM-08 decoding no OOK frame at all). */
    if((ook != NULL) && (ook->pkt.n >= 2))
        return;
    {
        if(rm08_traceOn == 2) return;          /* bench */
    }

    /* the decode runs in the rtx thread: at most four tries per second,
     * the radio stays responsive whatever the noise does to the gate */
    static uint32_t lastTry = 0;
#ifdef PLATFORM_RM08
    /* RM-08: an analysis takes 200 ms (450 before it ran from the RAM) and
     * the hiss of this radio passes the gate above more than once a second:
     * one try every two seconds, the decoder is deaf 10 % of the time at
     * most instead of 80 % (2026-12-06) */
    if((nSamples - lastTry) < (rateHz * 2u))
        return;
#else
    if((nSamples - lastTry) < (rateHz / 4))
        return;
#endif
    lastTry = nSamples;

    declog_entry_t e;
    char mic[12] = "";
    long long pf0 = getTick();
    bool fskOk = rtl433_decodeFsk(pk, &e, mic, sizeof(mic));
    profFskMs += (uint32_t) (getTick() - pf0); profFskN++;
    if(!fskOk)
    {
        nRej++;
        return;
    }
    if(mic[0])
        declog_add(&e, DL_DIM, "FSK %lums %.6s", (unsigned long) (pk->us / 1000u), mic);
    else
        declog_add(&e, DL_DIM, "FSK %lums", (unsigned long) (pk->us / 1000u));
    uint32_t f = ismscan_dwellFreq();
    if(f != 0)
        declog_add(&e, DL_DIM, "%lu.%03lu MHz", (unsigned long) (f / 1000000u),
                   (unsigned long) ((f % 1000000u) / 1000u));
    ismscan_validFrame();
    declog_push(&e);
    nOk++;
}

/*
 * AM envelope pulse detector (RM-08; on the host bench with ISM_AM set).
 *
 * The OOK detector above reads the FM discriminator hiss, which collapses
 * under a carrier. On the RM-08 it decoded nothing above about -75 dBm:
 * the AGC of the BK4829 drops the gain on the first pulse and the hiss does
 * not come back in the gaps (bench 2026-12-06). As the temp433 application
 * of the UV-K1 does (Maciekbac/temp433, same chip), the radio gives the AM
 * detector output with the gain fixed instead (radio_RM08.c): the envelope
 * of the bursts, silence between them. The audio input of this radio has a
 * high-pass near 300 Hz: each carrier start shows as a spike one way, each
 * end as a spike the other way, the level in between going back to rest.
 * So the edges are found, not the levels: a crossing of +-T from the rest
 * level (sum of 8 samples), re-armed past T/2, T following the noise of the
 * silence and a quarter of the recent spikes. The edges of a packet are kept with their sign; two of the same
 * sign in a row keep the newer (a ringing after a spike, a noise spike
 * before the burst). At the end (30 ms without an edge) the last edge is a
 * carrier end: with an odd count, the lone edge (before or after the burst,
 * the one next to the longer run) is dropped. The sign of a carrier start
 * changes with the gain and the input, it is never assumed. Durations go to
 * onPacket() as the hiss detector gives them.
 */
#if defined(PLATFORM_RM08) || !defined(PLATFORM_RD55)
#define ISM_AM_DET 1
#define AM_N       8                    /* samples summed (167 us at 48 kHz) */
#define AM_K       6                    /* threshold: 6 x the mean noise */
#define AM_TMIN    (6 * AM_N)           /* and at least 6 counts per sample */
#define AM_EDGES   (2 * OOK_MAX_PULSES)
typedef struct
{
    int32_t  rest;                      /* rest level x 4096 (leaky sum)   */
    int32_t  nz;                        /* mean |dev| in the silence x 1024 */
    int32_t  sum;                       /* sum of the last AM_N samples */
    int32_t  peak;                      /* recent spike height, decays ~11 ms */
    int16_t  sm[AM_N];
    uint8_t  si;
    int8_t   sign;                      /* sign of the last edge */
    bool     init, armN, armP;
    uint16_t ne;                        /* edges of the packet */
    uint32_t t, tLast;
}
amdet_t;

static amdet_t  am;
static uint16_t amRuns[AM_EDGES];       /* samples between consecutive edges */
static bool     amOn;                   /* this detector instead of the hiss one */

static uint16_t amUs(uint32_t samples)
{
    uint32_t us = (uint32_t) (((uint64_t) samples * 1000000u) / rateHz);
    return (uint16_t) ((us > 65535u) ? 65535u : us);
}

static uint16_t sat16(uint32_t v)
{
    return (uint16_t) ((v > 65535u) ? 65535u : v);
}

static void amEnd(void)
{
    ook_packet_t *pk = &ook->pkt;
    uint16_t ne   = am.ne;
    uint16_t idx0 = 0;
    uint32_t tail = am.t - am.tLast;
    am.ne = 0;
    if(ne < 2) return;
    if(ne & 1u)
    {
        if(amRuns[0] > amRuns[ne - 2]) idx0 = 1;          /* lone edge before */
        else tail += amRuns[ne - 2];                       /* lone edge after  */
        ne--;
    }
    uint16_t pairs = (uint16_t) (ne / 2u);
    for(uint16_t j = 0; j < pairs; j++)
    {
        uint16_t k = (uint16_t) (idx0 + 2u * j);
        pk->pulse[j] = amUs(amRuns[k]);
        pk->gap[j]   = (2u * j + 1u <= (uint16_t) (ne - 2u)) ? amUs(amRuns[k + 1u])
                                                             : amUs(tail);
    }
    pk->n = pairs;
    if(pk->n >= 8) onPacket(pk, NULL);
    pk->n = 0;
}

static void amSample(int16_t raw)
{
    am.t++;
    if(!am.init)
    {
        am.init = true;
        am.rest = (int32_t) raw << 12;
        for(int i = 0; i < AM_N; i++) am.sm[i] = raw;
        am.sum  = AM_N * (int32_t) raw;
        am.nz   = (AM_N * 2) << 10;
        am.armN = am.armP = true;
    }
    am.sum += raw - am.sm[am.si];
    am.sm[am.si] = raw;
    am.si = (uint8_t) ((am.si + 1u) % AM_N);
    /* leaky sums, not x += (y - x) >> n: that one rounds every step the
     * same way and drifts by several counts (the threshold fell to its
     * minimum and the noise made edges, host bench 2026-12-06) */
    am.rest += raw - (am.rest >> 12);
    int32_t dev = am.sum - AM_N * (am.rest >> 12);
    int32_t mag = (dev < 0) ? -dev : dev;
    if(am.ne == 0) am.nz += mag - (am.nz >> 10);
    int32_t T = (AM_K * am.nz) >> 10;
    if(T < AM_TMIN) T = AM_TMIN;
    /* and a quarter of the recent spikes: on a strong signal the level goes
     * a little past the rest after each spike, which the noise threshold
     * took for an edge and the pulses and gaps swapped roles in the middle
     * of a frame (bench, -51 dBm, 2026-12-06) */
    am.peak -= am.peak >> 9;
    if(mag > am.peak) am.peak = mag;
    if(T < am.peak / 4) T = am.peak / 4;

    if(dev > -T / 2) am.armN = true;
    if(dev <  T / 2) am.armP = true;
    int8_t ev = 0;
    if(am.armN && (dev < -T)) { am.armN = false; ev = -1; }
    if(am.armP && (dev >  T)) { am.armP = false; ev = 1; }

    if(ev != 0)
    {
        if((am.ne > 0) && (ev == am.sign))
        {
            /* same sign again: the newer edge */
            if(am.ne >= 2) amRuns[am.ne - 2] = sat16((uint32_t) amRuns[am.ne - 2] + (am.t - am.tLast));
            am.tLast = am.t;
        }
        else
        {
            if(am.ne >= AM_EDGES - 1u) amEnd();
            if(am.ne > 0) amRuns[am.ne - 1] = sat16(am.t - am.tLast);
            am.ne++;
            am.sign  = ev;
            am.tLast = am.t;
        }
    }
    /* 30 ms without an edge: the packet is over */
    if((am.ne > 0) && ((am.t - am.tLast) > (rateHz * 3u) / 100u)) amEnd();
}
#endif

static bool start(uint32_t rate)
{
    ook  = (ook_t *) dec_alloc(sizeof(ook_t));
    fsk  = (fsk_t *) dec_alloc(sizeof(fsk_t));
    work = (ism_work_t *) dec_alloc(sizeof(ism_work_t));
    if((ook == NULL) || (fsk == NULL) || (work == NULL))
    {
        dec_free(ook);  ook  = NULL;
        dec_free(fsk);  fsk  = NULL;
        dec_free(work); work = NULL;
        return false;
    }
    ook_init(ook, (float) rate, onPacket, NULL);
    fsk_init(fsk, (float) rate, onFskBurst, NULL);
    memset(&dc, 0, sizeof(dc));
    blocks = packets = nOk = nRej = 0;
    rateHz = rate;
#if defined(PLATFORM_RM08)
    amOn = true;
#elif !defined(PLATFORM_RD55)
    amOn = (getenv("ISM_AM") != NULL);
#endif
#ifdef ISM_AM_DET
    memset(&am, 0, sizeof(am));
#endif
    nSamples = prevAt = 0;
    nPrev = 0;
    declog_status("listening OOK");
    return true;
}

static void feed(const int16_t *adc, size_t n)
{
    if(ook == NULL) return;
#ifdef ISM_AM_DET
    if(amOn)
    {
        /* AM: no FSK analysis, the AM detector does not see a frequency
         * shift (Bresser and LaCrosse FSK sensors are lost on this radio) */
        for(size_t i = 0; i < n; i++)
        {
            nSamples++;
            amSample(adc[i]);
        }
    }
    else
#endif
    for(size_t i = 0; i < n; i++)
    {
        nSamples++;
        /* unfiltered: the wide hiss (0x2B = 0x0700) IS the detector's
         * signal -- a software 3 kHz low-pass here, meant to stand in for
         * the receiver filter the ISM mode bypasses, erased the pulse
         * edges and killed every OOK decode (C62 bench, 2026-11-20) */
        ook_sample(ook, (float) dec_sample(&dc, adc[i]));
        /* raw counts: the DC offset of the tone in the IF must survive the
         * frame, dec_sample's DC tracker would absorb it */
        fsk_sample(fsk, (float) adc[i]);
    }

    {
        if(rm08_traceOn && ((blocks % 100) == 99))
        {
            rm08_log("RM08 ism: ook %lu analyses %lu ms, fsk %lu analyses %lu ms, ok %lu rej %lu",
                      (unsigned long) profPkN, (unsigned long) profPkMs,
                      (unsigned long) profFskN, (unsigned long) profFskMs,
                      (unsigned long) nOk, (unsigned long) nRej);
            profPkN = profPkMs = profFskN = profFskMs = 0;
        }
    }
    if((++blocks % 10) == 0)
    {
        char s[48];
        bool carrier = ook_carrier(ook);
#ifdef ISM_AM_DET
        if(amOn) carrier = (am.ne > 0);
#endif
        snprintf(s, sizeof(s), "%s %lu ok %lu rej", carrier ? "CARRIER" : "listen",
                 (unsigned long) nOk, (unsigned long) nRej);
        declog_status(s);
    }

#ifdef PLATFORM_RD55
    /* field diagnostics ("Gain dec" at 0, like the FSK dumps), one line per
     * second on the K console. t advances with the wall clock, n with the
     * samples consumed: n must gain 48 per ms of t, any less means the DSP
     * does not keep up at 48 kHz and the ring buffer silently loses halves
     * (first suspect for the RD-55 decoding nothing where the C62 does,
     * user photo of a Nexus-TH frame, 2026-11-20). */
    if((state.settings.sarsat_gain == 0) && ((blocks % 20) == 0))
    {
        char s[120];
        sniprintf(s, sizeof(s), "I t %lu n %lu pk %lu sh %lu gl %lu ca %d nz %d fb %lu fs %lu",
                  (unsigned long) getTick(), (unsigned long) nSamples,
                  (unsigned long) ook->n_packets, (unsigned long) ook->n_short,
                  (unsigned long) ook->n_glitch, ook_carrier(ook) ? 1 : 0,
                  (int) ook_noise(ook),
                  (unsigned long) fsk->n_bursts, (unsigned long) fsk->n_short);
        rd55_consoleLine(s);
    }
#endif
}

static void stop(void)
{
    if(ook != NULL) ook_flush(ook);
    if(fsk != NULL) fsk_flush(fsk);
    dec_free(ook);  ook  = NULL;
    dec_free(fsk);  fsk  = NULL;
    dec_free(work); work = NULL;
}

/* 48 kHz: the FSK sensors at 55-58 us/bit (LaCrosse IT+) need the margin */
const decoder_t dec_ism = { "ISM", 48000, start, feed, stop };
