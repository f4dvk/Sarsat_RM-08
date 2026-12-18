/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Host test of the FLEX pager decoder (flex.c).
 *
 *   make -f Makefile.flex && ./test_flex
 *
 * This file contains its own FLEX ENCODER, written from the frame format
 * (ARIB STD-43A / FLEX-TD) and sharing no code with the decoder: frames are
 * built from page descriptions (block information word, address, vector and
 * message words with their checksums), BCH(31,21) + parity encoded by
 * polynomial long division, interleaved, mapped to 2 or 4 levels and
 * rendered as NRZ baseband (two one-pole low-pass filters, gaussian noise,
 * optional DC offset, clock error and inverted polarity).
 *
 * What the cases prove: the decoder recovers what THIS encoder sends. The
 * encoder was cross-checked on 2026-11-15, outside the repository, by
 * feeding its samples (22050 S/s) to multimon-ng's two FLEX decoders
 * (demod_flex.c and demod_flex_next.c, master of that day): same capcodes,
 * types and texts in the four modes and both polarities, long addresses,
 * group call, fragments, and the K / signature checksums accepted by
 * demod_flex_next. Nothing has been checked against an off-air recording.
 *
 * FLEX_TEST_NO_MAIN: only the encoder is compiled (used by that external
 * cross-check, which includes this file).
 */
#include "protocols/DECODERS/flex.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* ================================================================ encoder */

typedef enum { PG_ALPHA, PG_NUM, PG_SPECIAL, PG_NUMBERED, PG_TONE, PG_SHORTNUM, PG_INSTR } pgkind_t;

typedef struct {
    uint64_t    cap;
    pgkind_t    kind;
    const char *text;
    int         phase;          /* 0..3 = A..D */
    int         frag;           /* alpha: F field, 0 here means 3 (first / only fragment) unless is_cont */
    int         more;           /* alpha: C bit, more fragments follow */
    int         is_cont;        /* alpha: continuation fragment (F = frag, no signature) */
    int         msgno;          /* alpha, numbered numeric */
    int         slot, gframe;   /* instruction */
    int         kill_word;      /* alpha: 1-based content word that gets 3 bit errors (uncorrectable) */
} page_t;

typedef struct {
    int           baud, levels; /* 1600/3200, 2/4 */
    int           cycle, frame;
    const page_t *pages;
    int           npages;
} frame_t;

typedef struct {
    float  fs;                  /* sample rate of the receiver */
    float  ppm;                 /* transmitter clock error */
    float  amp;                 /* amplitude of the outer levels */
    float  noise;               /* gaussian noise, standard deviation */
    float  dc;                  /* DC offset */
    int    invert;              /* inverted discriminator polarity */
    int    errs;                /* bit errors injected in every codeword (0..2) */
    float  lead, tail;          /* seconds of noise before / after */
    float  lead_noise;          /* noise before and after (no carrier) */
    int    adc;                 /* firmware capture: 12-bit ADC, DC tracker and x8 of dec_sample() */
} sig_t;

static uint32_t rng_state = 0x12345678u;

static uint32_t rnd(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

static float gauss(void)
{
    float u1 = ((float)(rnd() >> 8) + 1.0f) / 16777217.0f, u2 = (float)(rnd() >> 8) / 16777216.0f;
    return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}

/* 21 information bits -> 32-bit FLEX codeword. Transmission order is bit 0
 * first: 21 information bits, 10 BCH check bits, 1 even parity bit. The
 * word is a polynomial whose highest power is sent first. */
static uint32_t enc_word(uint32_t d)
{
    static const int g[11] = { 1, 1, 1, 0, 1, 1, 0, 1, 0, 0, 1 };   /* x^10+x^9+x^8+x^6+x^5+x^3+1 */
    int c[31], r[31], k, t, ones = 0;
    uint32_t w = 0;
    for (k = 0; k < 31; k++) c[k] = r[k] = (k < 21) ? (int)((d >> k) & 1u) : 0;
    for (k = 0; k < 21; k++) {
        if (r[k]) for (t = 0; t <= 10; t++) r[k + t] ^= g[t];
    }
    for (k = 21; k < 31; k++) c[k] = r[k];
    for (k = 0; k < 31; k++) if (c[k]) { w |= 1u << k; ones++; }
    if (ones & 1) w |= 0x80000000u;
    return w;
}

/* 4-bit check character of the information words: the nibbles add up to 15 */
static uint32_t with_check(uint32_t w)
{
    uint32_t s;
    w &= 0x1FFFF0u;
    s = ((w >> 4) & 0xFu) + ((w >> 8) & 0xFu) + ((w >> 12) & 0xFu) + ((w >> 16) & 0xFu) + ((w >> 20) & 1u);
    return w | ((0xFu - (s & 0xFu)) & 0xFu);
}

static uint32_t group_sum(uint32_t w)
{
    return (w & 0xFFu) + ((w >> 8) & 0xFFu) + ((w >> 16) & 0x1Fu);
}

/* capcode -> 1 or 2 address words */
static int addr_words(uint64_t cap, uint32_t *a)
{
    uint64_t c, q;
    if (cap <= 2031614u) { a[0] = (uint32_t)cap + 0x8000u; return 1; }       /* short address */
    c = cap - 2068481u;
    q = c / 32768u;
    a[0] = (uint32_t)(c % 32768u) + 1u;                                      /* long address 1 */
    if (cap <= 1075843072u) a[1] = 0x1FFFFFu - (uint32_t)q;                  /* set 1-2 */
    else a[1] = (uint32_t)q + 1933312u;                                      /* sets 1-3, 1-4 */
    return 2;
}

static int bcd_of(char ch)
{
    const char *tab = "0123456789.U -][", *p = strchr(tab, ch);
    return p ? (int)(p - tab) : 0xC;
}

/* Builds the 88 codewords of one phase. kill[] marks words that get 3 errors. */
static void build_phase(const frame_t *fr, int phase, uint32_t *cw, int *kill)
{
    uint32_t w[88], aw[2];
    int na = 0, i, k, ai, vi, mi, n = 0;

    memset(kill, 0, 88 * sizeof(int));
    for (i = 0; i < fr->npages; i++) if (fr->pages[i].phase == phase) na += addr_words(fr->pages[i].cap, aw);
    for (i = 0; i < 88; i++) w[i] = (i & 1) ? 0x1FFFFFu : 0u;               /* idle fill */
    w[0] = with_check((uint32_t)(1 + na) << 10);                            /* block information word: vectors start at 1+na */
    ai = 1;
    vi = 1 + na;
    mi = 1 + 2 * na;

    for (i = 0; i < fr->npages; i++) {
        const page_t *p = &fr->pages[i];
        int lng;
        if (p->phase != phase) continue;
        n = addr_words(p->cap, aw);
        lng = n == 2;
        for (k = 0; k < n; k++) w[ai + k] = aw[k];

        switch (p->kind) {
            case PG_ALPHA: {
                uint32_t body[88], hdr, ksum = 0, sig = 0;
                int nb = 0, pos, first = !p->is_cont, len = (int)strlen(p->text), frag = first ? 3 : p->frag;
                /* content words: 3 characters each, ETX fill; the first fragment starts with the signature */
                pos = first ? 1 : 0;
                body[0] = 0;
                for (k = 0; k < len; k++) {
                    if (pos == 3) { pos = 0; body[++nb] = 0; }
                    body[nb] |= (uint32_t)(p->text[k] & 0x7F) << (7 * pos++);
                    sig += (uint32_t)(p->text[k] & 0x7F);
                }
                while (pos < 3) body[nb] |= 0x03u << (7 * pos++);
                nb++;
                if (first) body[0] |= (~sig) & 0x7Fu;
                hdr = ((uint32_t)(p->more ? 1 : 0) << 10) | ((uint32_t)frag << 11) | ((uint32_t)(p->msgno & 0x3F) << 13);
                ksum = group_sum(hdr);
                for (k = 0; k < nb; k++) ksum += group_sum(body[k]);
                hdr |= (~ksum) & 0x3FFu;
                /* vector: type 5, start of the message, number of words (header included) */
                if (lng) {
                    w[vi] = with_check((5u << 4) | ((uint32_t)mi << 7) | ((uint32_t)(nb + 1) << 14));
                    w[vi + 1] = hdr;                            /* header in the second vector word */
                } else {
                    w[vi] = with_check((5u << 4) | ((uint32_t)mi << 7) | ((uint32_t)(nb + 1) << 14));
                    w[mi++] = hdr;
                }
                for (k = 0; k < nb; k++) {
                    if (p->kill_word == k + 1) kill[mi] = 1;
                    w[mi++] = body[k];
                }
                break;
            }
            case PG_NUM: case PG_SPECIAL: case PG_NUMBERED: {
                uint32_t body[8], ksum = 0, k6;
                int hdrbits = (p->kind == PG_NUMBERED) ? 10 : 2, len = (int)strlen(p->text);
                int nbits = hdrbits + 4 * len, nw = (nbits + 20) / 21, bit, type;
                memset(body, 0, sizeof body);
                if (p->kind == PG_NUMBERED) body[0] |= ((uint32_t)(p->msgno & 0x3F) << 2) | (1u << 8);
                bit = hdrbits;
                for (k = 0; bit + 4 <= nw * 21; k++) {         /* digits, least significant bit first, "space" fill */
                    int d = (k < len) ? bcd_of(p->text[k]) : 0xC, b;
                    for (b = 0; b < 4; b++, bit++) if (d & (1 << b)) body[bit / 21] |= 1u << (bit % 21);
                }
                for (k = 0; k < nw; k++) ksum += group_sum(body[k]);
                ksum &= 0xFFu;
                k6 = (~((ksum & 0x3Fu) + (ksum >> 6))) & 0x3Fu;
                body[0] |= k6 >> 4;
                type = (p->kind == PG_NUM) ? 3 : (p->kind == PG_SPECIAL) ? 4 : 7;
                w[vi] = with_check(((uint32_t)type << 4) | ((uint32_t)mi << 7) | ((uint32_t)(nw - 1) << 14) | ((k6 & 0xFu) << 17));
                if (lng) w[vi + 1] = body[0];                  /* first word in the second vector word */
                else w[mi++] = body[0];
                for (k = 1; k < nw; k++) w[mi++] = body[k];
                break;
            }
            case PG_TONE: case PG_SHORTNUM: {
                uint32_t v = 2u << 4, v2 = 0;
                int len = (p->kind == PG_SHORTNUM) ? (int)strlen(p->text) : 0;
                for (k = 0; k < 3; k++) v |= (uint32_t)((k < len) ? bcd_of(p->text[k]) : 0xC) << (9 + 4 * k);
                for (k = 0; k < 5; k++) v2 |= (uint32_t)((k + 3 < len) ? bcd_of(p->text[k + 3]) : 0xC) << (4 * k);
                w[vi] = with_check(v);
                if (lng) w[vi + 1] = v2;
                break;
            }
            case PG_INSTR:
                w[vi] = with_check((1u << 4) | ((uint32_t)(p->gframe & 0x7F) << 10) | ((uint32_t)(p->slot & 0xF) << 17));
                break;
        }
        ai += n;
        vi += n;
    }
    for (i = 0; i < 88; i++) cw[i] = enc_word(w[i]);
}

/* Symbol stream: level -3, -1, +1, +3 (thirds of the deviation) and rate */
typedef struct { signed char level; unsigned char fast; } sym_t;

static sym_t syms[6200];

static int put_bits(sym_t *s, int n, uint32_t v, int nbits, int msb_first, int fast)
{
    int k;
    for (k = 0; k < nbits; k++) {
        int b = (int)((v >> (msb_first ? nbits - 1 - k : k)) & 1u);
        s[n].level = b ? 3 : -3;
        s[n].fast = (unsigned char)fast;
        n++;
    }
    return n;
}

/* Flips 0, 1 or 2 distinct bits of a codeword, anywhere in its 32 bits */
static uint32_t hit(uint32_t cw, int errs)
{
    int a = (int)(rnd() % 32u), b;
    if (errs <= 0) return cw;
    cw ^= 1u << a;
    if (errs == 1) return cw;
    do b = (int)(rnd() % 32u); while (b == a);
    return cw ^ (1u << b);
}

static int build_frame(const frame_t *fr, int errs, sym_t *s)
{
    static const uint32_t a_words[4] = { 0x78F35939u, 0x84E75939u, 0x4F975939u, 0x215F5939u };   /* A1..A4 */
    uint32_t cw[4][88], fiw;
    int kill[4][88], n = 0, mode, fast = fr->baud == 3200, nph, ph, cnt, i, bs2;

    mode = (fr->levels == 2) ? (fast ? 1 : 0) : (fast ? 3 : 2);
    /* sync 1 at 1600 bps, 2 levels: bit sync 1, A, B, inverted A */
    n = put_bits(s, n, 0xAAAAAAAAu, 32, 1, 0);
    n = put_bits(s, n, a_words[mode], 32, 1, 0);
    n = put_bits(s, n, 0x5555u, 16, 1, 0);
    n = put_bits(s, n, ~a_words[mode], 32, 1, 0);
    /* frame information word: check character, cycle, frame, then zero flags */
    fiw = with_check(((uint32_t)(fr->cycle & 0xF) << 4) | ((uint32_t)(fr->frame & 0x7F) << 8));
    n = put_bits(s, n, hit(enc_word(fiw), errs), 32, 0, 0);
    /* sync 2 at the data rate, 25 ms: bit sync 2, C, inverted bit sync 2, inverted C */
    bs2 = fr->baud / 80 - 16;
    n = put_bits(s, n, 0xAAAAAAAAu, bs2, 1, fast);
    n = put_bits(s, n, 0xED84u, 16, 1, fast);
    n = put_bits(s, n, 0x55555555u, bs2, 1, fast);
    n = put_bits(s, n, 0x127Bu, 16, 1, fast);
    /* 11 blocks of 8 words per phase, interleaved bit by bit */
    for (ph = 0; ph < 4; ph++) {
        build_phase(fr, ph, cw[ph], kill[ph]);
        for (i = 0; i < 88; i++) {
            cw[ph][i] = hit(cw[ph][i], errs);
            if (kill[ph][i]) cw[ph][i] ^= 0x00000111u;         /* 3 errors in the information bits */
        }
    }
    nph = fast ? 2 : 1;
    for (cnt = 0; cnt < 88 * 32; cnt++) {
        int word = (cnt / 256) * 8 + (cnt % 8), bit = (cnt % 256) / 8, k;
        for (k = 0; k < nph; k++) {
            /* 1600 baud: phases A (+B); 3200 baud: A (+B) then C (+D) */
            int a = (int)((cw[k * 2][word] >> bit) & 1u), b = (int)((cw[k * 2 + 1][word] >> bit) & 1u);
            if (fr->levels == 2) s[n].level = a ? 3 : -3;
            else s[n].level = a ? (b ? 1 : 3) : (b ? -1 : -3); /* 00 01 11 10 from the lowest level */
            s[n].fast = (unsigned char)fast;
            n++;
        }
    }
    return n;
}

/* Renders the frames (sent back to back) as samples. Returns the count. */
static int gen_signal(const sig_t *c, const frame_t *frames, int nframes, float *out, int max)
{
    int n = 0, i, f;
    float lp1 = 0, lp2 = 0, a = 1.0f - expf(-6.2831853f * 4000.0f / c->fs);
    double t = 0, dt = 1.0 / c->fs, tsym = 0;
    int nlead = (int)(c->lead * c->fs), ntail = (int)(c->tail * c->fs);

    for (i = 0; (i < nlead) && (n < max); i++) out[n++] = c->dc + c->lead_noise * gauss();
    for (f = 0; f < nframes; f++) {
        sym_t *s = syms;
        int ns = build_frame(&frames[f], c->errs, s), k = 0;
        double dur = (1.0 + c->ppm * 1e-6) / (s[0].fast ? 3200.0 : 1600.0);
        while ((k < ns) && (n < max)) {
            float x = (float)s[k].level / 3.0f;
            lp1 += a * (x - lp1);
            lp2 += a * (lp1 - lp2);
            out[n++] = c->dc + (c->invert ? -1.0f : 1.0f) * c->amp * lp2 + c->noise * gauss();
            t += dt;
            while ((k < ns) && (t >= tsym + dur)) {
                tsym += dur;
                k++;
                if (k < ns) dur = (1.0 + c->ppm * 1e-6) / (s[k].fast ? 3200.0 : 1600.0);
            }
        }
    }
    for (i = 0; (i < ntail) && (n < max); i++) out[n++] = c->dc + c->lead_noise * gauss();
    if (c->adc) {                                              /* same arithmetic as dec_sample() in decoder.h */
        int32_t q8 = 0;
        for (i = 0; i < n; i++) {
            int32_t raw = 2048 + (int32_t)lrintf(out[i]);
            if (raw < 0) raw = 0;
            if (raw > 4095) raw = 4095;
            if (i == 0) q8 = raw * 256;
            q8 += ((raw * 256) - q8) >> 12;
            out[i] = (float)((raw - (q8 >> 8)) * 8);
        }
    }
    return n;
}

#ifndef FLEX_TEST_NO_MAIN

/* ================================================================ test bench */

typedef struct {
    uint64_t    cap;
    flex_page_t type;
    const char *text;
    uint8_t     flags;          /* expected value of the bits in FLAG_MASK */
    char        phase;
} expect_t;

#define FLAG_MASK (FLEX_F_BAD | FLEX_F_MORE | FLEX_F_CONT | FLEX_F_LONG | FLEX_F_GROUP)
#define MAXGOT 32

static flex_msg_t got[MAXGOT];
static int        ngot;
static float      sigbuf[48000 * 6];
static flex_t     dec;

static void on_page(const flex_msg_t *m, void *user)
{
    (void)user;
    if (ngot < MAXGOT) got[ngot] = *m;
    ngot++;
}

static int failures;

static void run_signal(const sig_t *c, const frame_t *frames, int nframes)
{
    int n = gen_signal(c, frames, nframes, sigbuf, (int)(sizeof sigbuf / sizeof sigbuf[0])), i;
    ngot = 0;
    flex_init(&dec, c->fs, on_page, NULL);
    for (i = 0; i < n; i++) flex_sample(&dec, sigbuf[i]);
}

/* need_fixed: 1 = every page must carry FLEX_F_FIXED, 0 = none may */
static void check(const char *name, const expect_t *e, int ne, int baud, int levels, int need_fixed, int want_frames)
{
    int ok = (ngot == ne) && ((int)dec.n_frames == want_frames), i;
    for (i = 0; ok && (i < ne); i++) {
        const flex_msg_t *m = &got[i];
        if ((m->capcode != e[i].cap) || (m->type != e[i].type) || strcmp(m->text, e[i].text)) ok = 0;
        if ((m->flags & FLAG_MASK) != e[i].flags) ok = 0;
        if ((m->baud != baud) || (m->levels != levels) || (m->phase != e[i].phase)) ok = 0;
        if ((need_fixed >= 0) && (((m->flags & FLEX_F_FIXED) != 0) != (need_fixed != 0))) ok = 0;
    }
    printf("%s  %s  (%d page%s, %lu frame%s, %lu bad word%s)\n", ok ? "PASS" : "FAIL", name, ngot, ngot == 1 ? "" : "s",
           (unsigned long)dec.n_frames, dec.n_frames == 1 ? "" : "s",
           (unsigned long)dec.n_bad_words, dec.n_bad_words == 1 ? "" : "s");
    if (!ok) {
        failures++;
        for (i = 0; (i < ngot) && (i < MAXGOT); i++) {
            printf("       got  %c %-4s %10llu flags %02X fixed %u bad %u '%s'\n", got[i].phase, flex_page_name(got[i].type),
                   (unsigned long long)got[i].capcode, got[i].flags, got[i].corrected, got[i].bad, got[i].text);
        }
        for (i = 0; i < ne; i++) {
            printf("       want %c %-4s %10llu flags %02X '%s'\n", e[i].phase, flex_page_name(e[i].type),
                   (unsigned long long)e[i].cap, e[i].flags, e[i].text);
        }
    }
}

#define ALPHA1 "P 1 BNN-01 (Brand woning) Kerkstraat 12 Utrecht 091234"
#define ALPHA2 "A2 Rit 45678 Amsterdam"
#define NUM1   "0612345678"
#define NUM2   "112-[45] U 9"

static const sig_t clean = { 32000.0f, 0.0f, 1500.0f, 150.0f, 0.0f, 0, 0, 0.25f, 0.10f, 1500.0f, 0 };

int main(void)
{
    /* one frame at 1600 bps: alphanumeric, numeric, special numeric, tone only, short numeric */
    static const page_t pg_basic[] = {
        { 123456,  PG_ALPHA,    ALPHA1, 0, 0, 0, 0, 9, 0, 0, 0 },
        { 1000001, PG_NUM,      NUM1,   0, 0, 0, 0, 0, 0, 0, 0 },
        { 1000002, PG_SPECIAL,  NUM2,   0, 0, 0, 0, 0, 0, 0, 0 },
        { 54321,   PG_TONE,     "",     0, 0, 0, 0, 0, 0, 0, 0 },
        { 777,     PG_SHORTNUM, "911",  0, 0, 0, 0, 0, 0, 0, 0 },
    };
    static const expect_t ex_basic[] = {
        { 123456,  FLEX_PAGE_ALPHA,           ALPHA1, 0, 'A' },
        { 1000001, FLEX_PAGE_NUMERIC,         NUM1,   0, 'A' },
        { 1000002, FLEX_PAGE_SPECIAL_NUMERIC, NUM2,   0, 'A' },
        { 54321,   FLEX_PAGE_TONE,            "",     0, 'A' },
        { 777,     FLEX_PAGE_SHORT_NUMERIC,   "911",  0, 'A' },
    };
    frame_t fr = { 1600, 2, 3, 57, pg_basic, 5 };
    sig_t c;
    int k;

    /* 1. the three basic page types, both polarities */
    c = clean;
    run_signal(&c, &fr, 1);
    check("1600/2 alpha + numeric + tone, normal polarity", ex_basic, 5, 1600, 2, 0, 1);
    if ((ngot > 0) && ((got[0].cycle != 3) || (got[0].frame != 57) || (got[0].msg_no != 9))) {
        printf("FAIL  cycle / frame / message number\n");
        failures++;
    }
    c.invert = 1;
    run_signal(&c, &fr, 1);
    check("1600/2 alpha + numeric + tone, inverted polarity", ex_basic, 5, 1600, 2, 0, 1);

    /* 2. bit errors in every codeword (frame information word included) */
    for (k = 1; k <= 2; k++) {
        char name[80];
        c = clean;
        c.errs = k;
        c.invert = k - 1;
        snprintf(name, sizeof name, "1600/2 with %d bit error%s in every codeword", k, k > 1 ? "s" : "");
        run_signal(&c, &fr, 1);
        check(name, ex_basic, 5, 1600, 2, 1, 1);
    }

    /* 3. one uncorrectable message word: page delivered, flagged */
    {
        static const page_t pg[] = { { 4242, PG_ALPHA, "ABCDEFGHIJKLMNOPQRST", 0, 0, 0, 0, 0, 0, 0, 3 } };
        static const expect_t ex[] = { { 4242, FLEX_PAGE_ALPHA, "ABCDE???IJKLMNOPQRST", FLEX_F_BAD, 'A' } };
        frame_t f1 = { 1600, 2, 0, 0, pg, 1 };
        c = clean;
        run_signal(&c, &f1, 1);
        check("1600/2 uncorrectable message word (3 errors) flagged", ex, 1, 1600, 2, 0, 1);
        if ((ngot == 1) && (got[0].bad != 1)) { printf("FAIL  bad word count\n"); failures++; }
    }

    /* 4. noise, DC offset, clock error, other sample rates */
    c = clean;
    c.noise = 600.0f; c.dc = 400.0f; c.ppm = 300.0f; c.invert = 1;
    run_signal(&c, &fr, 1);
    check("1600/2 noisy (sigma 0.4), DC offset, +300 ppm clock", ex_basic, 5, 1600, 2, -1, 1);
    c = clean;
    c.ppm = -300.0f; c.amp = 60.0f; c.noise = 6.0f; c.lead_noise = 200.0f;
    run_signal(&c, &fr, 1);
    check("1600/2 weak level, strong noise before, -300 ppm clock", ex_basic, 5, 1600, 2, 0, 1);
    c = clean;
    c.adc = 1; c.amp = 250.0f; c.noise = 50.0f; c.lead_noise = 500.0f; c.dc = -700.0f; c.invert = 1;
    run_signal(&c, &fr, 1);
    check("1600/2 through the firmware capture (12-bit ADC, DC tracker, x8)", ex_basic, 5, 1600, 2, -1, 1);
    c = clean;
    c.fs = 22050.0f;
    run_signal(&c, &fr, 1);
    check("1600/2 at 22050 samples/s", ex_basic, 5, 1600, 2, 0, 1);
    c.fs = 48000.0f;
    run_signal(&c, &fr, 1);
    check("1600/2 at 48000 samples/s", ex_basic, 5, 1600, 2, 0, 1);

    /* 5. fragmented alphanumeric message over two frames sent back to back */
    {
        static const page_t p1[] = { { 200200, PG_ALPHA, "First part of a long mess", 0, 0, 1, 0, 21, 0, 0, 0 } };
        static const page_t p2[] = { { 200200, PG_ALPHA, "age, second part.",         0, 0, 0, 1, 21, 0, 0, 0 } };
        static const expect_t ex[] = {
            { 200200, FLEX_PAGE_ALPHA, "First part of a long mess", FLEX_F_MORE, 'A' },
            { 200200, FLEX_PAGE_ALPHA, "age, second part.",         FLEX_F_CONT, 'A' },
        };
        frame_t f2[2] = { { 1600, 2, 1, 10, p1, 1 }, { 1600, 2, 1, 11, p2, 1 } };
        c = clean;
        run_signal(&c, f2, 2);
        check("1600/2 fragmented alpha, two consecutive frames", ex, 2, 1600, 2, 0, 2);
    }

    /* 6. long addresses */
    {
        static const page_t pg[] = {
            { 2101249ull,    PG_ALPHA,    ALPHA2,     0, 0, 0, 0, 0, 0, 0, 0 },   /* first capcode of set 1-2 */
            { 987654321ull,  PG_NUM,      NUM1,       0, 0, 0, 0, 0, 0, 0, 0 },   /* set 1-2 */
            { 1234567890ull, PG_ALPHA,    "Set 1-3",  0, 0, 0, 0, 0, 0, 0, 0 },   /* set 1-3 */
            { 3000000000ull, PG_SHORTNUM, "12345678", 0, 0, 0, 0, 0, 0, 0, 0 },   /* set 1-4 */
            { 5000,          PG_ALPHA,    "short",    0, 0, 0, 0, 0, 0, 0, 0 },
        };
        static const expect_t ex[] = {
            { 2101249ull,    FLEX_PAGE_ALPHA,         ALPHA2,     FLEX_F_LONG, 'A' },
            { 987654321ull,  FLEX_PAGE_NUMERIC,       NUM1,       FLEX_F_LONG, 'A' },
            { 1234567890ull, FLEX_PAGE_ALPHA,         "Set 1-3",  FLEX_F_LONG, 'A' },
            { 3000000000ull, FLEX_PAGE_SHORT_NUMERIC, "12345678", FLEX_F_LONG, 'A' },
            { 5000,          FLEX_PAGE_ALPHA,         "short",    0,           'A' },
        };
        frame_t f1 = { 1600, 2, 0, 1, pg, 5 };
        c = clean;
        run_signal(&c, &f1, 1);
        check("1600/2 long addresses (sets 1-2, 1-3, 1-4)", ex, 5, 1600, 2, 0, 1);
    }

    /* 7. group call: instruction, then a message to the temporary address */
    {
        static const page_t pg[] = {
            { 1234567,                PG_INSTR,    "",     0, 0, 0, 0, 0, 5, 12, 0 },
            { FLEX_GROUP_CAPCODE + 5, PG_ALPHA,    ALPHA2, 0, 0, 0, 0, 0, 0, 0,  0 },
            { 99,                     PG_NUMBERED, "4711", 0, 0, 0, 0, 33, 0, 0, 0 },
        };
        static const expect_t ex[] = {
            { 1234567,                FLEX_PAGE_INSTRUCTION,      "",     0,            'A' },
            { FLEX_GROUP_CAPCODE + 5, FLEX_PAGE_ALPHA,            ALPHA2, FLEX_F_GROUP, 'A' },
            { 99,                     FLEX_PAGE_NUMBERED_NUMERIC, "4711", 0,            'A' },
        };
        frame_t f1 = { 1600, 2, 0, 2, pg, 3 };
        c = clean;
        run_signal(&c, &f1, 1);
        check("1600/2 group instruction + group message + numbered numeric", ex, 3, 1600, 2, 0, 1);
        if ((ngot == 3) && ((got[0].group != 5) || (got[0].group_frame != 12) || (got[1].group != 5) || (got[2].msg_no != 33))) {
            printf("FAIL  group slot / frame / message number\n");
            failures++;
        }
    }

    /* 8. the other modes, one page per phase */
    {
        static const page_t pg[] = {
            { 111111, PG_ALPHA, "Phase A " ALPHA1, 0, 0, 0, 0, 0, 0, 0, 0 },
            { 222222, PG_ALPHA, "Phase B " ALPHA2, 1, 0, 0, 0, 0, 0, 0, 0 },
            { 333333, PG_NUM,   NUM1,              2, 0, 0, 0, 0, 0, 0, 0 },
            { 444444, PG_ALPHA, "Phase D " ALPHA1, 3, 0, 0, 0, 0, 0, 0, 0 },
            { 444445, PG_TONE,  "",                3, 0, 0, 0, 0, 0, 0, 0 },
        };
        static const expect_t ex[] = {
            { 111111, FLEX_PAGE_ALPHA,   "Phase A " ALPHA1, 0, 'A' },
            { 222222, FLEX_PAGE_ALPHA,   "Phase B " ALPHA2, 0, 'B' },
            { 333333, FLEX_PAGE_NUMERIC, NUM1,              0, 'C' },
            { 444444, FLEX_PAGE_ALPHA,   "Phase D " ALPHA1, 0, 'D' },
            { 444445, FLEX_PAGE_TONE,    "",                0, 'D' },
        };
        expect_t e2[5];
        frame_t f1 = { 3200, 2, 2, 100, pg, 5 };
        int inv;
        for (inv = 0; inv < 2; inv++) {
            const char *pol = inv ? "inverted" : "normal";
            char name[80];
            c = clean;
            c.invert = inv;
            c.dc = inv ? -300.0f : 0.0f;

            f1.baud = 3200; f1.levels = 2;                     /* phases A and C */
            e2[0] = ex[0]; e2[1] = ex[2];
            snprintf(name, sizeof name, "3200/2 (3200 bps) phases A C, %s", pol);
            run_signal(&c, &f1, 1);
            check(name, e2, 2, 3200, 2, 0, 1);

            f1.baud = 1600; f1.levels = 4;                     /* phases A and B */
            e2[0] = ex[0]; e2[1] = ex[1]; e2[1].phase = 'C';   /* the second phase of a 3200 bps frame is C */
            snprintf(name, sizeof name, "1600/4 (3200 bps) phases A C, %s", pol);
            run_signal(&c, &f1, 1);
            check(name, e2, 2, 1600, 4, 0, 1);

            f1.baud = 3200; f1.levels = 4;                     /* phases A, B, C and D */
            snprintf(name, sizeof name, "3200/4 (6400 bps) phases A B C D, %s", pol);
            run_signal(&c, &f1, 1);
            check(name, ex, 5, 3200, 4, 0, 1);
        }
        c = clean;
        c.adc = 1; c.amp = 250.0f; c.noise = 25.0f; c.lead_noise = 500.0f; c.dc = 300.0f;
        f1.baud = 3200; f1.levels = 4;
        run_signal(&c, &f1, 1);
        check("3200/4 through the firmware capture (12-bit ADC, DC tracker, x8)", ex, 5, 3200, 4, -1, 1);
        c = clean;
        c.errs = 2; c.ppm = 200.0f;
        f1.baud = 3200; f1.levels = 4;
        run_signal(&c, &f1, 1);
        check("3200/4 with 2 bit errors in every codeword, +200 ppm", ex, 5, 3200, 4, 1, 1);
    }

    /* 9. noise only: nothing may come out */
    {
        static const float sigma[3] = { 1500.0f, 100.0f, 8000.0f };
        int pages = 0, frames = 0, sync = 0, i, n = (int)(sizeof sigbuf / sizeof sigbuf[0]);
        for (k = 0; k < 3; k++) {
            ngot = 0;
            flex_init(&dec, 32000.0f, on_page, NULL);
            for (i = 0; i < n; i++) flex_sample(&dec, sigma[k] * gauss());
            pages += ngot; frames += (int)dec.n_frames; sync += (int)dec.n_sync;
        }
        printf("%s  noise only, 3 x %d s: %d page(s), %d frame(s), %d sync(s)\n", (pages || frames) ? "FAIL" : "PASS",
               n / 32000, pages, frames, sync);
        if (pages || frames) failures++;
    }

    /* cost per sample (information only) */
    {
        int n = gen_signal(&clean, &fr, 1, sigbuf, (int)(sizeof sigbuf / sizeof sigbuf[0])), i, r;
        clock_t t0 = clock();
        for (r = 0; r < 20; r++) {
            flex_init(&dec, 32000.0f, NULL, NULL);
            for (i = 0; i < n; i++) flex_sample(&dec, sigbuf[i]);
        }
        printf("info  sizeof(flex_t) = %u bytes, %.1f ns per sample on this host\n", (unsigned)sizeof(flex_t),
               1e9 * (double)(clock() - t0) / CLOCKS_PER_SEC / (20.0 * n));
    }

    printf("%s\n", failures ? "FAILED" : "ALL PASS");
    return failures ? 1 : 0;
}

#endif /* FLEX_TEST_NO_MAIN */
