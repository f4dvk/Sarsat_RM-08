/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dsc.c -- marine VHF DSC (ITU-R M.493) and inland-waterway ATIS (ETSI
 * EN 300 698 annex B) receiver. See dsc.h for the signal chain.
 *
 * The sequence decoder of this file is ported from the ATIS RX and ATIS DSC
 * RX overlay apps of the F4HWN firmware (App/apps/atisrx/atisrx_app.c,
 * App/apps/atisdscrx/atisdscrx_app.c and their test/atis.py, test/dsc.py of
 * https://github.com/armel/uv-k1-k5v3-firmware-custom):
 *   - dsc_symbol(): the ten-unit code check;
 *   - seq_bit(): the phasing hunt on "DX 125, RX n, DX 125" and "RX n+1,
 *     DX 125, RX n", and the search of the end of a variable-length call
 *     (end of sequence in the DX copy, or in the RX copy when the DX one is
 *     lost; the earliest end wins);
 *   - finish(): each character from its DX copy, else from its RX copy, no
 *     early end of sequence, known format specifier, ECC;
 *   - the order of the fields in dsc_parse(), the bit DPLL of demod(), the
 *     centre and Q of the band-pass, the one-bit sliding I/Q correlators;
 *   - ATIS_MID[], the MID -> first call sign letter table of test/atis.py.
 * That code carries this notice:
 *
 *   Copyright 2026 Armel F4HWN
 *   https://github.com/armel
 *
 *   Licensed under the Apache License, Version 2.0 (the "License");
 *   you may not use this file except in compliance with the License.
 *   You may obtain a copy of the License at
 *
 *       http://www.apache.org/licenses/LICENSE-2.0
 *
 *   Unless required by applicable law or agreed to in writing, software
 *   distributed under the License is distributed on an "AS IS" BASIS,
 *   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *   See the License for the specific language governing permissions and
 *   limitations under the License.
 *
 * Not from those apps (written for this firmware): the CIC decimator, the
 * removal of the leak between the tones, the energy-ratio slicers, the
 * "three RX" phasing rule, the use of the four copies of the format
 * specifier, the ECC repair by DX/RX substitution, the delivery of calls
 * with a wrong ECC, the area / position message / MID fields.
 *
 * Signal sequence, one ten-unit symbol per cell, sent DX RX DX RX ...:
 *
 *   stream index 0   2   4   6   8   10  12  14  16      14+2k
 *            DX  125 125 125 125 125 125 A   A   I1 ...  char k ... EOS ECC EOS EOS
 *            RX  111 110 109 108 107 106 105 104 A   A   I1 ...            EOS ECC
 *   stream index 1   3   5   7   9   11  13  15  17  19  21     19+2k
 *
 * Character k (0 = A, the format specifier) has its DX copy at 14 + 2k and
 * its RX copy 5 symbols later. A is also sent at 12 and 17.
 */
#include "protocols/DECODERS/dsc.h"
#include <string.h>

#define F_BAUD      1200u
#define F_Y         1300u      /* Y = 1, the lower tone  */
#define F_B         2100u      /* B = 0, the higher tone */

#define DSC_CLIP    32767      /* input clamp: 12-bit ADC x 8                */
#define STREAM0     12u        /* first stream index kept in buf             */
#define INFO0       14u        /* DX copy of character 0                     */
#define RX_LAG      5u
#define SYM_DX      125u
#define BP_F0       1652u      /* band-pass centre, sqrt(1300 x 2100) Hz     */
#define BP_Q10      9          /* its Q, x10: 900 .. 2750 Hz at -3 dB        */
#define PLL_SHIFT   3          /* 1/8 of the phase error per transition      */
#define HOLD_MS     50u        /* wrong-ECC call waits for a good copy       */
#define DUP_MS      150u       /* same call from another slicer              */

/* decision of slicer j: Y when E(1300) << wy > E(2100) << wb, energies:
 * the 2100 Hz tone at 0, -3, -6, -9, +3, +6 dB of the 1300 Hz one. A marine
 * transmitter pre-emphasises (modulation index 2): +4.2 dB on flat
 * discriminator audio, 0 dB once de-emphasised, less with the roll-off of
 * the audio path. */
static const uint8_t SL_WY[DSC_SLICERS] = { 0, 0, 0, 0, 1, 2 };
static const uint8_t SL_WB[DSC_SLICERS] = { 0, 1, 2, 3, 0, 0 };

/* 127 sin(2 pi i / 64) */
static const int8_t SIN64[64] = {
       0,   12,   25,   37,   49,   60,   71,   81,
      90,   98,  106,  112,  117,  122,  125,  126,
     127,  126,  125,  122,  117,  112,  106,   98,
      90,   81,   71,   60,   49,   37,   25,   12,
       0,  -12,  -25,  -37,  -49,  -60,  -71,  -81,
     -90,  -98, -106, -112, -117, -122, -125, -126,
    -127, -126, -125, -122, -117, -112, -106,  -98,
     -90,  -81,  -71,  -60,  -49,  -37,  -25,  -12,
};

/* sin, Q15, of a phase of 2^32 per cycle (table and linear interpolation) */
static int32_t sin_q15(uint32_t ph)
{
    unsigned i = ph >> 26;
    int32_t  f = (int32_t) ((ph >> 18) & 255u);
    return SIN64[i] * (256 - f) + SIN64[(i + 1u) & 63u] * f;
}

/* ATIS: MID -> first letter of the call sign (EN 300 698 B.1.11: the
 * identity only codes the second letter and the number). From test/atis.py
 * of ATIS RX, where it is given as typed from memory: to be checked, and to
 * be replaced by the firmware's MID table. */
static const struct { uint16_t mid; char c; } ATIS_MID[] = {
    { 203, 'O' }, { 205, 'O' }, { 207, 'L' }, { 211, 'D' }, { 218, 'D' },
    { 214, 'E' }, { 226, 'F' }, { 227, 'F' }, { 228, 'F' }, { 232, 'M' },
    { 233, 'M' }, { 234, 'M' }, { 235, 'M' }, { 238, '9' }, { 243, 'H' },
    { 244, 'P' }, { 245, 'P' }, { 246, 'P' }, { 247, 'I' }, { 253, 'L' },
    { 261, 'S' }, { 262, '4' }, { 264, 'Y' }, { 267, 'O' }, { 269, 'H' },
    { 270, 'O' }, { 272, 'U' }, { 273, 'U' }, { 278, 'S' }, { 279, 'Y' },
};

/* ------------------------------------------------------------- symbols --- */

/* 7 information bits, least significant first, then the number of B (0)
 * among them on 3 bits, most significant first. */
uint8_t dsc_symbol(uint32_t w)
{
    unsigned v = w & 127u, zeros = 7u;
    for(unsigned i = 0; i < 7u; i++) zeros -= (v >> i) & 1u;
    unsigned chk = ((w >> 7) & 1u) * 4u + ((w >> 8) & 1u) * 2u + ((w >> 9) & 1u);
    return (chk == zeros) ? (uint8_t) v : DSC_NONE;
}

static bool is_eos(unsigned v)
{
    return (v == DSC_EOS) || (v == DSC_EOS_ACK_BQ) || (v == DSC_EOS_ACK_RQ);
}

static bool known_format(unsigned f)
{
    return (f == DSC_FMT_AREA) || (f == DSC_FMT_DISTRESS) || (f == DSC_FMT_GROUP) ||
           (f == DSC_FMT_ALL_SHIPS) || (f == DSC_FMT_INDIVIDUAL) ||
           (f == DSC_FMT_ATIS) || (f == DSC_FMT_AUTOMATIC);
}

/* -------------------------------------------------------------- fields --- */

/* n symbols of two digits -> 2n characters; false when one is not 00..99 */
static bool digits(const uint8_t *s, unsigned n, char *o)
{
    for(unsigned i = 0; i < n; i++)
    {
        if(s[i] > 99u) return false;
        *o++ = (char) ('0' + s[i] / 10u);
        *o++ = (char) ('0' + s[i] % 10u);
    }
    *o = 0;
    return true;
}

static unsigned num(const char *s, unsigned n)
{
    unsigned v = 0;
    while(n--) v = v * 10u + (unsigned) (*s++ - '0');
    return v;
}

/* MID of an MMSI (ITU-R M.585): MIDxxxxxx ship, 0MIDxxxxx group, 00MIDxxxx
 * coast station, 111MIDxxx SAR aircraft, 8MIDxxxxx handheld, 98MIDxxxx craft
 * of a parent ship, 99MIDxxxx aid to navigation; none in 970 / 972 / 974. */
static uint16_t mmsi_mid(const char *m)
{
    unsigned skip = 0;
    if(m[0] == '0')                         skip = (m[1] == '0') ? 2u : 1u;
    else if(m[0] == '1' && m[1] == '1' && m[2] == '1') skip = 3u;
    else if(m[0] == '8')                    skip = 1u;
    else if(m[0] == '9')
    {
        if(m[1] == '8' || m[1] == '9')      skip = 2u;
        else return 0;
    }
    unsigned v = num(m + skip, 3);
    return (v >= 200u && v <= 799u) ? (uint16_t) v : 0;
}

/* 10 digits: quadrant (0 NE, 1 NW, 2 SE, 3 SW), latitude degrees and
 * minutes (2 + 2), longitude (3 + 2); ten 9 when unknown */
static void position(const uint8_t *s, dsc_msg_t *m)
{
    char d[11];
    if(!digits(s, 5, d)) return;
    unsigned q = (unsigned) (d[0] - '0');
    unsigned la = num(d + 1, 2), lam = num(d + 3, 2);
    unsigned lo = num(d + 5, 3), lom = num(d + 8, 2);
    if((q > 3u) || (lam > 59u) || (lom > 59u) || (la * 60u + lam > 90u * 60u) ||
       (lo * 60u + lom > 180u * 60u)) return;
    int32_t lat = (int32_t) (la * 100000u + (lam * 100000u + 30u) / 60u);
    int32_t lon = (int32_t) (lo * 100000u + (lom * 100000u + 30u) / 60u);
    m->lat_e5 = (q & 2u) ? -lat : lat;
    m->lon_e5 = (q & 1u) ? -lon : lon;
    m->pos_valid = true;
}

/* HHMM UTC, 8888 when unknown */
static void utc(const uint8_t *s, dsc_msg_t *m)
{
    if((s[0] > 23u) || (s[1] > 59u)) return;
    m->hour = s[0];
    m->minute = s[1];
    m->time_valid = true;
}

static bool parse_atis(const uint8_t *c, int n, dsc_msg_t *m)
{
    m->kind = DSC_KIND_ATIS;
    m->category = DSC_NONE;
    if((n != 7) || !digits(c + 1, 5, m->self)) return false;
    if(m->self[0] != '9') return true;          /* not an ATIS identity: digits only */
    unsigned mid = num(m->self + 1, 3), x = num(m->self + 4, 2);
    m->mid = (uint16_t) mid;
    if((x < 1u) || (x > 26u)) return true;      /* not built from a call sign */
    m->call[0] = '?';
    for(unsigned i = 0; i < sizeof(ATIS_MID) / sizeof(ATIS_MID[0]); i++)
        if(ATIS_MID[i].mid == mid) m->call[0] = ATIS_MID[i].c;
    m->call[1] = (char) ('A' + x - 1u);
    memcpy(m->call + 2, m->self + 6, 5);        /* four digits and the NUL */
    return true;
}

bool dsc_parse(const uint8_t *c, int n, dsc_msg_t *m)
{
    memset(m, 0, sizeof(*m));
    if((n < 3) || (n > DSC_MAX_CHARS - 1) || !is_eos(c[n - 1])) return false;
    memcpy(m->chars, c, (size_t) n);
    m->n_chars = (uint8_t) n;
    m->ecc_ok = true;
    m->format = c[0];
    m->eos = c[n - 1];
    m->tc1 = m->tc2 = DSC_NONE;
    m->nature = m->subsequent = DSC_NONE;
    if(c[0] == DSC_FMT_ATIS) return parse_atis(c, n, m);
    if(!known_format(c[0])) return false;

    m->kind = DSC_KIND_DSC;
    int p = 1, end = n - 1;                     /* fields: c[1] .. c[end - 1] */
    bool tail;
#define NEED(k) do { if(p + (k) > end) return false; } while(0)

    if(c[0] == DSC_FMT_DISTRESS) m->category = DSC_CAT_DISTRESS;
    else
    {
        if(c[0] != DSC_FMT_ALL_SHIPS)
        {
            NEED(5);
            if(!digits(c + p, 5, m->dest)) return false;
            m->has_dest = true;
            if(c[0] == DSC_FMT_AREA) m->dest_is_area = true;
            else m->dest[9] = 0;                /* the tenth digit is a filler */
            p += 5;
        }
        NEED(1);
        m->category = c[p++];
    }

    NEED(5);
    if(!digits(c + p, 5, m->self)) return false;
    m->self[9] = 0;
    m->mid = mmsi_mid(m->self);
    p += 5;

    if(c[0] == DSC_FMT_DISTRESS)
    {
        tail = true;
        memcpy(m->distress_id, m->self, 10);
    }
    else
    {
        NEED(1);
        m->tc1 = c[p++];
        tail = (m->category == DSC_CAT_DISTRESS) &&
               ((m->tc1 == DSC_TC1_DISTRESS_ACK) || (m->tc1 == DSC_TC1_DISTRESS_RELAY));
        if(tail)
        {
            NEED(5);                            /* 126 x5: ship not identified */
            char id[11];
            if(digits(c + p, 5, id)) memcpy(m->distress_id, id, 9);
            p += 5;
        }
        else
        {
            NEED(1);
            m->tc2 = c[p++];
            /* frequency or position message, when present: 3 symbols for
             * the receive channel "9 0 nnnn" (then 3 for the transmit one,
             * 126 on VHF), or 55 and a position, then maybe its UTC time */
            int rest = end - p;
            if((rest >= 3) && (c[p] / 10u == 9u) && (c[p + 1] <= 99u) && (c[p + 2] <= 99u))
            {
                m->has_channel = true;
                m->channel = (uint16_t) (c[p + 1] * 100u + c[p + 2]);
            }
            else if((rest >= 6) && (c[p] == 55u))
            {
                position(c + p + 1, m);
                if(rest >= 8) utc(c + p + 6, m);
            }
        }
    }

    if(tail)
    {
        NEED(9);
        m->has_distress = true;
        m->nature = c[p];
        position(c + p + 1, m);
        utc(c + p + 6, m);
        m->subsequent = c[p + 8];
    }
#undef NEED
    return true;
}

/* ------------------------------------------------------------ delivery --- */

static void give(dsc_t *d, const uint8_t *c, unsigned n, bool ok)
{
    dsc_msg_t m;
    if(!dsc_parse(c, (int) n - 1, &m)) return;  /* checked before, cannot fail */
    m.chars[n - 1] = c[n - 1];                  /* the ECC */
    m.n_chars = (uint8_t) n;
    m.ecc_ok = ok;
    memcpy(d->last, c, n);
    d->lastN = (uint8_t) n;
    d->lastAt = d->now;
    d->pendN = 0;
    if(ok) d->n_msg++; else d->n_ecc_bad++;
    if(d->cb) d->cb(&m, d->user);
}

/* A call from one slicer, A .. ECC */
static void deliver(dsc_t *d, const uint8_t *c, unsigned n, bool ok)
{
    bool recent = d->lastN && ((d->now - d->lastAt) < d->dupN);
    if(ok)
    {
        if(recent && (d->lastN == n) && (memcmp(d->last, c, n) == 0)) return;
        give(d, c, n, true);
    }
    else if(!recent && !d->pendN)
    {
        memcpy(d->pend, c, n);
        d->pendN = (uint8_t) n;
        d->pendAt = d->now;
    }
}

/* ---------------------------------------------------- sequence decoder --- */

#define DXC(m, k) ((m)->buf[INFO0 - STREAM0 + 2u * (k)])
#define RXC(m, k) ((m)->buf[INFO0 - STREAM0 + 2u * (k) + RX_LAG])

/* the format specifier, from any of its four copies */
static unsigned format_of(const dsc_slicer_t *m)
{
    static const uint8_t at[4] = { 2, 7, 0, 5 };    /* stream 14, 19, 12, 17 */
    for(unsigned i = 0; i < 4u; i++)
        if(m->buf[at[i]] != DSC_NONE) return m->buf[at[i]];
    return DSC_NONE;
}

/* may character k be the end of sequence? ATIS: A, 5 symbols, EOS. DSC: the
 * shortest call has 8 characters before it. */
static bool eos_at(unsigned fmt, unsigned k)
{
    if(fmt == DSC_NONE) return false;
    if(fmt == DSC_FMT_ATIS) return k == 6u;
    return (k >= 8u) && (k <= DSC_MAX_CHARS - 2u);
}

/* The RX copy of the ECC is in: the characters A .. ECC */
static void finish(dsc_t *d, const dsc_slicer_t *m)
{
    uint8_t  c[DSC_MAX_CHARS];
    unsigned n = ((m->end - INFO0 - RX_LAG) >> 1) + 1u, x = 0;

    for(unsigned k = 0; k < n; k++)
    {
        unsigned v = DXC(m, k);
        if(v == DSC_NONE) v = RXC(m, k);
        if((v == DSC_NONE) && (k == 0)) v = format_of(m);
        if(v == DSC_NONE) { d->n_drop++; return; }
        c[k] = (uint8_t) v;
        x ^= v;
    }

    /* Wrong ECC with two valid but different copies of a character: one of
     * them passed its check bits by chance, take the copy that fits. */
    if(x) for(unsigned k = 0; k < n; k++)
    {
        unsigned a = DXC(m, k), b = RXC(m, k);
        if((a != DSC_NONE) && (b != DSC_NONE) && (a != b) && ((x ^ a ^ b) == 0u))
        {
            c[k] = (uint8_t) b;
            x = 0;
            break;
        }
    }

    for(unsigned k = 1; k + 2u < n; k++)
        if(is_eos(c[k])) { d->n_drop++; return; }

    dsc_msg_t t;
    if(!dsc_parse(c, (int) n - 1, &t)) { d->n_drop++; return; }
    deliver(d, c, n, x == 0u);
}

/* One bit (1 = Y). Hunting: the last symbols are DX 125, RX n, DX 125, or
 * RX n+1, DX 125, RX n, or RX n+2, any, RX n+1, any, RX n (M.493: two DX and
 * one RX, two RX and one DX, or three RX): the symbol phase and the position
 * in the sequence are known. Then one symbol every 10 bits to the end. */
static void seq_bit(dsc_t *d, dsc_slicer_t *m, unsigned b)
{
    uint64_t sr = (m->sr >> 1) | ((uint64_t) b << 49);
    m->sr = sr;
    unsigned s4 = dsc_symbol((uint32_t) (sr >> 40) & 1023u);
    unsigned idx = m->idx;

    if(!idx)
    {
        if(s4 == DSC_NONE) return;
        unsigned s2 = dsc_symbol((uint32_t) (sr >> 20) & 1023u);
        unsigned s3 = dsc_symbol((uint32_t) (sr >> 30) & 1023u);
        if(s4 == SYM_DX)
        {
            if((s2 == SYM_DX) && (s3 >= 106u) && (s3 <= 111u)) idx = 2u * (111u - s3) + 2u;
        }
        else if((s4 >= 104u) && (s4 <= 110u) && (s2 == s4 + 1u))
        {
            if((s3 == SYM_DX) || (dsc_symbol((uint32_t) sr & 1023u) == s4 + 2u))
                idx = 2u * (111u - s4) + 1u;
        }
        if(!idx) return;
        d->n_sync++;
        m->nb = 0;
        m->end = 0;
        memset(m->buf, DSC_NONE, sizeof(m->buf));
        for(unsigned j = 1; (j <= 4u) && (idx >= STREAM0 + j); j++)
            m->buf[idx - j - STREAM0] = dsc_symbol((uint32_t) (sr >> (40u - 10u * j)) & 1023u);
    }
    else
    {
        if(++m->nb < 10u) return;
        m->nb = 0;
        idx++;
    }

    m->idx = (uint8_t) idx;
    if(idx < STREAM0) return;
    unsigned r = idx - STREAM0;
    m->buf[r] = (uint8_t) s4;

    if((idx >= INFO0) && is_eos(s4))
    {
        /* the DX copy of character k, or its RX copy when the DX one failed
         * its check: the RX copy of the ECC is 7, or 2, symbols on. The
         * earliest end wins: the DX tail (EOS ECC EOS EOS) shows an end of
         * sequence two characters on before the RX copy of the real one. */
        unsigned fmt = format_of(m), e = 0;
        if(!(idx & 1u))
        {
            if(eos_at(fmt, (idx - INFO0) >> 1)) e = idx + 7u;
        }
        else if((idx >= INFO0 + RX_LAG) && eos_at(fmt, (idx - INFO0 - RX_LAG) >> 1) &&
                (m->buf[r - RX_LAG] == DSC_NONE)) e = idx + 2u;
        if(e && (!m->end || (e < m->end))) m->end = (uint8_t) e;
    }

    if(idx == m->end) { m->idx = 0; finish(d, m); }
    else if(r == DSC_SLOTS - 1u) { m->idx = 0; d->n_drop++; }
}

/* ----------------------------------------------------------- front end --- */

/* One decimated sample: band-pass, the two I/Q correlators over one bit,
 * then each slicer: decision, DPLL (a bit at each phase wrap, transitions
 * pulled to mid-phase), sequence decoder. */
static void demod(dsc_t *d, int32_t x)
{
    /* band-pass around the two tones (also the DC blocker): the correlators
     * have -13 dB side lobes, which let in the FM noise next to the tones */
    int32_t y = (int32_t) (((int64_t) d->bpB * (x - d->x2) - (int64_t) d->bpA1 * d->y1 -
                            (int64_t) d->bpA2 * d->y2) >> 14);
    d->x2 = d->x1; d->x1 = x;
    d->y2 = d->y1; d->y1 = y;
    x = y;

    int32_t *o = d->ring[d->rpos];
    unsigned iy = d->phY >> 26, ib = d->phB >> 26;
    int32_t p;
    p = x * SIN64[(iy + 16u) & 63u]; d->acc[0] += p - o[0]; o[0] = p;
    p = x * SIN64[iy];               d->acc[1] += p - o[1]; o[1] = p;
    p = x * SIN64[(ib + 16u) & 63u]; d->acc[2] += p - o[2]; o[2] = p;
    p = x * SIN64[ib];               d->acc[3] += p - o[3]; o[3] = p;
    if(++d->rpos >= d->spb) d->rpos = 0;

    /* The two tones are not orthogonal over one bit (800 Hz apart at 1200
     * Bd): a tone alone gives Cy = Ay, Cb = conj(g) Ay, or Cb = Ab, Cy = g Ab,
     * with g = G exp(j (phB - phY)), |G| ~ 0.41. Solving for the amplitudes
     * removes that leak, which otherwise fakes the weaker tone as soon as
     * the tones differ by more than a few dB (de-emphasised audio). */
    uint32_t dph = d->phB - d->phY;
    int32_t  er = sin_q15(dph + 0x40000000u), ei = sin_q15(dph);
    int32_t  wr = (er * d->gRe - ei * d->gIm) >> 15;
    int32_t  wi = (er * d->gIm + ei * d->gRe) >> 15;
    int32_t  yr = d->acc[0], yi = -d->acc[1], br = d->acc[2], bi = -d->acc[3];
    int32_t  ayr = yr - (int32_t) (((int64_t) wr * br - (int64_t) wi * bi) >> 15);
    int32_t  ayi = yi - (int32_t) (((int64_t) wr * bi + (int64_t) wi * br) >> 15);
    int32_t  abr = br - (int32_t) (((int64_t) wr * yr + (int64_t) wi * yi) >> 15);
    int32_t  abi = bi - (int32_t) (((int64_t) wr * yi - (int64_t) wi * yr) >> 15);
    d->phY += d->stepY;
    d->phB += d->stepB;

    int64_t ey = (int64_t) ayr * ayr + (int64_t) ayi * ayi;
    int64_t eb = (int64_t) abr * abr + (int64_t) abi * abi;

    for(unsigned j = 0; j < DSC_SLICERS; j++)
    {
        dsc_slicer_t *m = &d->sl[j];
        unsigned bit = (ey << SL_WY[j]) > (eb << SL_WB[j]);
        int32_t ph = (int32_t) m->phase + d->pllStep;
        if(bit != m->prev)
        {
            /* mid-bit, plus one sample: a transition is seen half a sample
             * late on average, and so is the phase wrap (measured: the
             * best centre at 9.6, 12 and 16 kS/s) */
            ph += ((32768 + (int32_t) d->pllStep) - ph) >> PLL_SHIFT;
            m->prev = (uint8_t) bit;
        }
        if(ph >= 65536)
        {
            ph -= 65536;
            seq_bit(d, m, bit);
        }
        m->phase = (uint16_t) ph;
    }

    d->now++;
    if(d->pendN && ((d->now - d->pendAt) >= d->holdN))
        give(d, d->pend, d->pendN, false);
}

/* ----------------------------------------------------------------- API --- */

bool dsc_init(dsc_t *d, uint32_t rate, dsc_msg_cb cb, void *user)
{
    static const uint8_t SHIFT[6] = { 0, 0, 2, 3, 4, 4 };   /* CIC gain D^2 -> 1 .. 25/16 */

    memset(d, 0, sizeof(*d));
    d->cb = cb;
    d->user = user;
    if((rate < 9600u) || (rate > 48000u)) return false;

    d->decim = (uint8_t) (rate / 9600u);                   /* 1 .. 5 */
    d->shift = SHIFT[d->decim];
    /* decimated rate fs = rate / decim, 9600 .. 19199 Hz */
    uint32_t spb = (rate + (F_BAUD * d->decim) / 2u) / (F_BAUD * d->decim);
    d->spb = (uint8_t) ((spb > DSC_SPB_MAX) ? DSC_SPB_MAX : spb);
    d->pllStep = (uint16_t) ((65536u * F_BAUD * d->decim) / rate);
    d->stepY = (uint32_t) ((((uint64_t) F_Y * d->decim) << 32) / rate);
    d->stepB = (uint32_t) ((((uint64_t) F_B * d->decim) << 32) / rate);
    /* band-pass biquad, centre BP_F0, Q = BP_Q10 / 10, unity gain at the centre:
     * H = alpha (1 - z^-2) / ((1 + alpha) - 2 cos(w0) z^-1 + (1 - alpha) z^-2) */
    uint32_t w0 = (uint32_t) ((((uint64_t) BP_F0 * d->decim) << 32) / rate);
    int32_t alpha = sin_q15(w0) * 5 / BP_Q10;              /* sin(w0) / 2Q, Q15 */
    int32_t a0 = 32768 + alpha;
    d->bpB  = (int16_t) (((int64_t) alpha << 14) / a0);
    d->bpA1 = (int16_t) (((int64_t) -2 * sin_q15(w0 + 0x40000000u) * 16384) / a0);
    d->bpA2 = (int16_t) (((int64_t) (32768 - alpha) << 14) / a0);

    /* G = (1 / spb) sum over the window of exp(-j k (stepB - stepY)) */
    int32_t re = 0, im = 0;
    for(uint32_t k = 0; k < d->spb; k++)
    {
        uint32_t ph = k * (d->stepB - d->stepY);
        re += sin_q15(ph + 0x40000000u);
        im -= sin_q15(ph);
    }
    d->gRe = (int16_t) (re / (int32_t) d->spb);
    d->gIm = (int16_t) (im / (int32_t) d->spb);
    d->holdN = (rate / d->decim) * HOLD_MS / 1000u;
    d->dupN = (rate / d->decim) * DUP_MS / 1000u;
    return true;
}

void dsc_sample(dsc_t *d, int32_t s)
{
    if(!d->decim) return;
    if(s > DSC_CLIP) s = DSC_CLIP;
    else if(s < -DSC_CLIP) s = -DSC_CLIP;

    /* 2nd order CIC: two integrators at the input rate, two combs at the
     * decimated rate (modulo 2^32 arithmetic, the output fits) */
    d->i1 += (uint32_t) s;
    d->i2 += d->i1;
    if(++d->dcnt < d->decim) return;
    d->dcnt = 0;
    uint32_t c1 = d->i2 - d->z1;
    d->z1 = d->i2;
    uint32_t c2 = c1 - d->z2;
    d->z2 = c1;
    demod(d, (int32_t) c2 >> d->shift);
}

bool dsc_busy(const dsc_t *d)
{
    for(unsigned j = 0; j < DSC_SLICERS; j++)
        if(d->sl[j].idx) return true;
    return false;
}
