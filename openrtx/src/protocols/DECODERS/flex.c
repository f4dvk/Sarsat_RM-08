/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * flex.c -- streaming FLEX pager decoder, see flex.h.
 *
 * The frame logic (sync 1 and mode detection, frame information word,
 * de-interleaving, block information word, address, vector and message
 * parsing) is ported from multimon-ng (demod_flex.c, demod_flex_next.c):
 *
 *      Copyright 2004,2006,2010 Free Software Foundation, Inc.
 *      Copyright (C) 2015 Craig Shelley (craig@microtron.org.uk)
 *      Copyright (C) 2024 Jason Lingohr (jason@lucid.net.au)
 *
 *      FLEX Radio Paging Decoder - Adapted from GNURadio for use with Multimon
 *
 *      GNU Radio is free software; you can redistribute it and/or modify
 *      it under the terms of the GNU General Public License as published by
 *      the Free Software Foundation; either version 3, or (at your option)
 *      any later version.
 *
 * The demodulator (moving average, DPLL, integrate and dump, level tracking)
 * and the BCH(31,21) corrector are new code.
 */
#include "protocols/DECODERS/flex.h"
#include <string.h>

#define SYNC_MARKER   0xA6C6AAAAu         /* middle 32 bits of sync 1, in "1 = low frequency" sense */
#define GEN           0x769u              /* x^10+x^9+x^8+x^6+x^5+x^3+1 */

#define ST_SEARCH     0                   /* looking for sync 1 (1600 baud, 2 levels) */
#define ST_FIW        1                   /* rest of sync 1 (16 symbols) then the frame information word */
#define ST_SYNC2      2                   /* 25 ms at the data rate, skipped */
#define ST_DATA       3                   /* 11 blocks, 1760 ms */

#define GAIN_SEARCH   0.15f               /* DPLL correction per zero crossing, searching */
#define GAIN_LOCKED   0.04f               /* inside a frame */
#define TRACK_K       0.04f               /* decision-directed level tracking, per symbol */
#define WIN_LO        0.2f                /* integration window inside the symbol */
#define WIN_HI        0.8f

/* word status kept in bits 24-25 of the stored (21-bit) words */
#define W_DATA(w)     ((w) & 0x1FFFFFu)
#define W_ERR(w)      (((w) >> 24) & 3u)  /* 0..2 bits corrected, 3 = uncorrectable */
#define W_BAD(w)      (W_ERR(w) == 3u)

static int popcount32(uint32_t v)
{
#if defined(__GNUC__)
    return __builtin_popcount(v);
#else
    int n = 0;
    while (v) { v &= v - 1; n++; }
    return n;
#endif
}

/* ---------------------------------------------------------------- BCH(31,21) + parity */

/* FLEX word, in reception order: bit 0 first. Bits 0-20 information, 21-30
 * BCH check bits, 31 even parity. Bit b is the coefficient of x^(30-b) of a
 * codeword of the same generator as POCSAG. */
static uint16_t bit_syn[31];              /* syndrome of each single-bit error */
static bool     bch_ready;

static uint32_t syn31(uint32_t c)
{
    uint32_t r = 0;
    int b;
    for (b = 0; b < 31; b++) {
        r = (r << 1) | ((c >> b) & 1u);
        if (r & 0x400u) r ^= GEN;
    }
    return r;
}

static void bch_init(void)
{
    int i;
    if (bch_ready) return;
    for (i = 0; i < 31; i++) bit_syn[i] = (uint16_t)syn31(1u << i);
    bch_ready = true;
}

/* Corrects up to 2 bit errors over the 32 bits. Returns the number of bits
 * corrected (the 21 information bits in *out), or -1 if uncorrectable. */
static int bch_fix(uint32_t cw, uint32_t *out)
{
    uint32_t c31 = cw & 0x7FFFFFFFu, s = syn31(c31), mask = 0;
    int i, j, n;
    if (s != 0) {
        for (i = 0; (i < 31) && !mask; i++) {
            uint32_t t = s ^ bit_syn[i];
            if (t == 0) { mask = 1u << i; break; }
            for (j = i + 1; j < 31; j++) {
                if (t == bit_syn[j]) { mask = (1u << i) | (1u << j); break; }
            }
        }
        if (!mask) return -1;
    }
    c31 ^= mask;
    n = popcount32(mask);
    if ((popcount32(c31) & 1) != (int)(cw >> 31)) n++;    /* parity bit wrong, or a third error */
    if (n > 2) return -1;
    *out = c31 & 0x1FFFFFu;
    return n;
}

/* ---------------------------------------------------------------- pages */

static const char bcd_chars[17] = "0123456789.U -][";

typedef struct {
    flex_msg_t *m;
    int         len;
    unsigned    fixed, bad;
} out_t;

static void out_char(out_t *o, unsigned c)
{
    if (o->len >= FLEX_TEXT_MAX - 1) return;
    if ((c == '\n') || (c == '\r') || (c == '\t')) c = ' ';
    else if ((c < 32) || (c > 126)) c = '?';
    o->m->text[o->len++] = (char)c;
}

/* Accounts for a word used by the page; false if it is uncorrectable */
static bool use_word(out_t *o, uint32_t w)
{
    if (W_BAD(w)) return false;
    o->fixed += W_ERR(w);
    return true;
}

static void deliver(flex_t *f, out_t *o, flex_page_t type)
{
    flex_msg_t *m = o->m;
    while ((o->len > 0) && (m->text[o->len - 1] == ' ')) o->len--;
    m->text[o->len] = 0;
    m->type = type;
    m->corrected = (uint8_t)(o->fixed > 255 ? 255 : o->fixed);
    m->bad = (uint8_t)(o->bad > 255 ? 255 : o->bad);
    if (o->fixed) m->flags |= FLEX_F_FIXED;
    if (o->bad) m->flags |= FLEX_F_BAD;
    f->n_msgs++;
    if (f->cb) f->cb(m, f->user);
}

/* Alphanumeric message: header word (K, C, F, N, R, M) then 3 characters of
 * 7 bits per word; the first fragment starts with a 7-bit signature. */
static void page_alpha(flex_t *f, out_t *o, const uint32_t *w, unsigned hdr, unsigned mw1, unsigned len)
{
    unsigned i, frag, h;
    if ((hdr >= FLEX_PHASE_WORDS) || !use_word(o, w[hdr])) { f->n_skipped++; return; }
    h = W_DATA(w[hdr]);
    frag = (h >> 11) & 3u;
    o->m->frag = (uint8_t)frag;
    o->m->msg_no = (uint8_t)((h >> 13) & 0x3Fu);
    if (h & 0x400u) o->m->flags |= FLEX_F_MORE;
    if (frag != 3u) o->m->flags |= FLEX_F_CONT;
    if (mw1 + len > FLEX_PHASE_WORDS) len = FLEX_PHASE_WORDS - mw1;
    for (i = 0; i < len; i++) {
        uint32_t dw = w[mw1 + i];
        int k;
        if (!use_word(o, dw)) {
            o->bad++;
            out_char(o, '?'); out_char(o, '?'); out_char(o, '?');
            continue;
        }
        for (k = ((i == 0) && (frag == 3u)) ? 1 : 0; k < 3; k++) {
            unsigned c = (dw >> (7 * k)) & 0x7Fu;
            if ((c != 0x03u) && (c != 0u)) out_char(o, c);      /* ETX / NUL fill */
        }
    }
    deliver(f, o, FLEX_PAGE_ALPHA);
}

/* Numeric message: 4-bit digits, least significant bit first, after 2 header
 * bits (10 for a numbered numeric page). The first word is in the message
 * field (short address) or in the second vector word (long address). */
static void page_numeric(flex_t *f, out_t *o, const uint32_t *w, unsigned j, bool lng, unsigned type)
{
    uint32_t viw = W_DATA(w[j]), dw;
    unsigned w1 = (viw >> 7) & 0x7Fu, nw = ((viw >> 14) & 7u) + 1u, i, first;
    unsigned digit = 0;
    int count = (type == 7u) ? 14 : 6, k;
    bool ok;
    first = lng ? j + 1 : w1;
    if (!lng) w1++;
    if ((first >= FLEX_PHASE_WORDS) || (first == 0) || (w1 + nw - 1 > FLEX_PHASE_WORDS)) { f->n_skipped++; return; }
    if ((type == 7u) && !W_BAD(w[first])) o->m->msg_no = (uint8_t)((W_DATA(w[first]) >> 2) & 0x3Fu);
    for (i = 0; i < nw; i++) {
        dw = (i == 0) ? w[first] : w[w1 + i - 1];
        ok = use_word(o, dw);
        if (!ok) o->bad++;
        for (k = 0; k < 21; k++) {
            digit = (digit >> 1) | ((dw & 1u) ? 8u : 0u);
            dw >>= 1;
            if (--count == 0) {
                out_char(o, ok ? (unsigned)bcd_chars[digit & 0xFu] : '?');
                count = 4;
            }
        }
    }
    deliver(f, o, (type == 3u) ? FLEX_PAGE_NUMERIC : (type == 4u) ? FLEX_PAGE_SPECIAL_NUMERIC : FLEX_PAGE_NUMBERED_NUMERIC);
}

/* Short message / tone vector: sub-type 0 carries 3 digits (8 with a long
 * address), all "space" for a plain tone-only page. */
static void page_short(flex_t *f, out_t *o, const uint32_t *w, unsigned j, bool lng, bool network)
{
    uint32_t viw = W_DATA(w[j]);
    unsigned t = (viw >> 7) & 3u;
    int i;
    bool digits = false;
    if ((t == 3u) || ((t == 0u) && network)) { f->n_skipped++; return; }   /* reserved, network identifier */
    if (t == 0u) {
        for (i = 9; i <= 17; i += 4) {
            unsigned d = (viw >> i) & 0xFu;
            if (d != 0xCu) digits = true;
            out_char(o, (unsigned)bcd_chars[d]);
        }
        if (lng) {
            if ((j + 1 < FLEX_PHASE_WORDS) && use_word(o, w[j + 1])) {
                for (i = 0; i <= 16; i += 4) {
                    unsigned d = (W_DATA(w[j + 1]) >> i) & 0xFu;
                    if (d != 0xCu) digits = true;
                    out_char(o, (unsigned)bcd_chars[d]);
                }
            } else {
                o->bad++;
                digits = true;
                for (i = 0; i < 5; i++) out_char(o, '?');
            }
        }
    }
    if (!digits) o->len = 0;
    deliver(f, o, digits ? FLEX_PAGE_SHORT_NUMERIC : FLEX_PAGE_TONE);
}

/* Capcode of a long address (ARIB STD-43A table 3.8.2.2-1, as in
 * multimon-ng demod_flex_next.c); 0 if the pair is not a valid set */
static uint64_t long_capcode(uint32_t w1, uint32_t w2)
{
    if ((w1 >= 1u) && (w1 <= 0x8000u)) {
        if ((w2 >= 0x1F7FFFu) && (w2 <= 0x1FFFFEu))            /* set 1-2 */
            return (uint64_t)w1 + (uint64_t)(0x1FFFFFu - w2) * 32768u + 2068480u;
        if ((w2 >= 0x1E0001u) && (w2 <= 0x1F0000u))            /* sets 1-3 and 1-4 */
            return (uint64_t)w1 + (uint64_t)(w2 - 1933312u) * 32768u + 2068480u;
    } else if ((w1 >= 0x1F7FFFu) && (w1 <= 0x1FFFFEu)) {
        if ((w2 >= 0x1E0001u) && (w2 <= 0x1F0000u))            /* sets 2-3 and 2-4 */
            return (uint64_t)(w1 - 2064383u) + (uint64_t)(w2 - 1867776u) * 32768u + 2068479u;
    }
    return 0;
}

static void decode_phase(flex_t *f, int p)
{
    const uint32_t *w = f->ph[p];
    uint32_t biw;
    unsigned aoff, voff, i;

    if (W_BAD(w[0])) return;
    biw = W_DATA(w[0]);
    if ((biw == 0) || (biw == 0x1FFFFFu)) return;              /* idle phase */
    voff = (biw >> 10) & 0x3Fu;                                /* first vector word */
    aoff = ((biw >> 8) & 3u) + 1u;                             /* first address word */
    if ((voff < aoff) || (voff + (voff - aoff) > FLEX_PHASE_WORDS)) return;

    for (i = aoff; i < voff; i++) {
        unsigned j = voff + i - aoff;                          /* vector of the address at i */
        uint32_t aw, viw;
        unsigned type;
        bool lng;
        out_t o;
        flex_msg_t *m = &f->msg;

        if (W_BAD(w[i])) { f->n_skipped++; continue; }
        aw = W_DATA(w[i]);
        if ((aw == 0) || (aw == 0x1FFFFFu)) continue;          /* idle */

        memset(m, 0, sizeof *m);
        o.m = m; o.len = 0; o.fixed = W_ERR(w[i]); o.bad = 0;
        lng = (aw <= 0x8000u) || (aw >= 0x1F7FFFu);            /* long address 1 or 2: two words */
        if (lng) {
            if ((i + 1 >= voff) || !use_word(&o, w[i + 1])) { f->n_skipped++; continue; }
            m->capcode = long_capcode(aw, W_DATA(w[i + 1]));
            if (m->capcode == 0) { f->n_skipped++; continue; } /* not a pair: the next word is looked at on its own */
            m->flags |= FLEX_F_LONG;
            i++;                                               /* second address word (and second vector word) */
        } else {
            if ((aw >= 0x1E0001u) && (aw <= 0x1F0000u)) {      /* long address 3 / 4: never a first word */
                f->n_skipped++;
                continue;
            }
            m->capcode = aw - 0x8000u;
            if ((aw >= 0x1F7800u) && (aw <= 0x1F780Fu)) {      /* temporary address: group call */
                m->flags |= FLEX_F_GROUP;
                m->group = (uint8_t)(aw - 0x1F7800u);
            }
        }
        if (!use_word(&o, w[j])) { f->n_skipped++; continue; }
        viw = W_DATA(w[j]);
        type = (viw >> 4) & 7u;

        m->baud = f->baud;
        m->levels = f->levels;
        m->phase = ((p == 1) && (f->baud == 1600)) ? 'C' : (char)('A' + p);   /* 3200 bps: phases A and C */
        m->cycle = f->cycle;
        m->frame = f->frame;
        m->frag = 3;

        switch (type) {
            case 1:                                            /* short instruction */
                if (((viw >> 7) & 7u) != 0u) { f->n_skipped++; break; }   /* only "temporary address activation" */
                m->group_frame = (uint8_t)((viw >> 10) & 0x7Fu);
                m->group = (uint8_t)((viw >> 17) & 0xFu);
                deliver(f, &o, FLEX_PAGE_INSTRUCTION);
                break;
            case 2:                                            /* short message / tone only */
                page_short(f, &o, w, j, lng, (aw >= 0x1F6800u) && (aw <= 0x1F77FFu));
                break;
            case 3: case 4: case 7:                            /* numeric */
                page_numeric(f, &o, w, j, lng, type);
                break;
            case 5: {                                          /* alphanumeric */
                unsigned mw1 = (viw >> 7) & 0x7Fu, len = (viw >> 14) & 0x7Fu;
                if ((mw1 == 0) || (mw1 >= FLEX_PHASE_WORDS) || (len == 0)) { f->n_skipped++; break; }
                if (lng) page_alpha(f, &o, w, j + 1, mw1, len - 1);         /* header in the second vector word */
                else page_alpha(f, &o, w, mw1, mw1 + 1, len - 1);           /* header is the first message word */
                break;
            }
            default:                                           /* secure, binary: not decoded */
                f->n_skipped++;
                break;
        }
    }
}

/* ---------------------------------------------------------------- frame */

static int nphases(const flex_t *f, int *list)
{
    int n = 0;
    list[n++] = 0;                                             /* A */
    if (f->levels == 4) list[n++] = 1;                         /* B */
    if (f->baud == 3200) {
        list[n++] = 2;                                         /* C */
        if (f->levels == 4) list[n++] = 3;                     /* D */
    }
    return n;
}

/* End of a block: corrects its 8 words in every active phase */
static void fix_block(flex_t *f, unsigned first)
{
    int list[4], n = nphases(f, list), k;
    unsigned i;
    for (k = 0; k < n; k++) {
        uint32_t *w = f->ph[list[k]];
        for (i = first; i < first + 8; i++) {
            uint32_t d = 0;
            int e = bch_fix(w[i], &d);
            if (e < 0) {
                f->n_bad_words++;
                w[i] = (w[i] & 0x1FFFFFu) | (3u << 24);
            } else w[i] = d | ((uint32_t)e << 24);
        }
    }
}

static void to_search(flex_t *f)
{
    f->state = ST_SEARCH;
    f->step = f->step1600;
    f->syncbuf = 0;
    f->count = 0;
}

/* Sync 1, 64 bits AAAA BBBBBBBB CCCC: B is the marker and C the complement
 * of the mode code A. Returns A, or 0. */
static unsigned sync_check(uint64_t buf)
{
    uint32_t marker = (uint32_t)(buf >> 16);
    uint16_t hi = (uint16_t)(buf >> 48), lo = (uint16_t)~buf;
    if ((popcount32(marker ^ SYNC_MARKER) < 4) && (popcount32((uint32_t)(hi ^ lo)) < 4)) return hi;
    return 0;
}

static bool set_mode(flex_t *f, unsigned code)
{
    static const struct { uint16_t code, baud; uint8_t levels; } modes[4] = {
        { 0x870C, 1600, 2 },                                   /* A1: 1600 bps */
        { 0x7B18, 3200, 2 },                                   /* A2: 3200 bps */
        { 0xB068, 1600, 4 },                                   /* A3: 3200 bps */
        { 0xDEA0, 3200, 4 },                                   /* A4: 6400 bps */
    };
    int i;
    for (i = 0; i < 4; i++) {
        if (popcount32(modes[i].code ^ code) < 4) {
            f->baud = modes[i].baud;
            f->levels = modes[i].levels;
            return true;
        }
    }
    return false;
}

/* Sync 1 found: the last 64 symbols are all outer levels and their bits are
 * in syncbuf (newest in bit 0, 1 = low level). symring holds their absolute
 * values, so the centre found does not depend on the averaged one, which
 * the runs of the sync words pull around. */
static void measure_levels(flex_t *f)
{
    float hi = 0, lo = 0;
    int nh = 0, nl = 0, i;
    for (i = 0; i < 64; i++) {
        float v = f->symring[(f->sym_idx - 1 - i) & 63];
        if ((f->syncbuf >> i) & 1u) { lo += v; nl++; } else { hi += v; nh++; }
    }
    if ((nh < 8) || (nl < 8)) return;
    hi /= (float)nh;
    lo /= (float)nl;
    f->zero = 0.5f * (hi + lo);
    f->env = 0.5f * (hi - lo);
}

static bool fiw_ok(flex_t *f)
{
    uint32_t w = 0, sum;
    if (bch_fix(f->fiw, &w) < 0) return false;
    sum = (w & 0xFu) + ((w >> 4) & 0xFu) + ((w >> 8) & 0xFu) + ((w >> 12) & 0xFu) + ((w >> 16) & 0xFu) + ((w >> 20) & 1u);
    if ((sum & 0xFu) != 0xFu) return false;
    f->cycle = (uint8_t)((w >> 4) & 0xFu);
    f->frame = (uint8_t)((w >> 8) & 0x7Fu);
    return true;
}

/* One symbol: v is the mean of the signal (centre removed) over its middle */
static void symbol(flex_t *f, float v)
{
    switch (f->state) {
        case ST_SEARCH: {
            unsigned code;
            f->env += (((v < 0) ? -v : v) - f->env) * (1.0f / 16.0f);
            f->symring[f->sym_idx] = v + f->zero;
            f->sym_idx = (uint8_t)((f->sym_idx + 1) & 63);
            f->syncbuf = (f->syncbuf << 1) | ((v < 0) ? 1u : 0u);
            code = sync_check(f->syncbuf);
            f->inverted = false;
            if (!code) {
                code = sync_check(~f->syncbuf);
                f->inverted = true;
            }
            if (code && set_mode(f, code)) {
                measure_levels(f);
                f->n_sync++;
                f->state = ST_FIW;
                f->count = 0;
                f->fiw = 0;
            }
            break;
        }
        case ST_FIW: {
            /* 16 more symbols of sync 1, then 32 bits, first bit in bit 0;
             * all outer levels: the centre and the amplitude keep tracking */
            float e = v - ((v > 0) ? f->env : -f->env);
            f->zero += TRACK_K * e;
            f->env += TRACK_K * ((v > 0) ? e : -e);
            if (++f->count > 16) f->fiw = (f->fiw >> 1) | (((v > 0) != f->inverted) ? 0x80000000u : 0u);
            if (f->count == 48) {
                if (fiw_ok(f)) {
                    f->n_frames++;
                    f->state = ST_SYNC2;
                    f->count = 0;
                    f->step = f->step1600 * (float)(f->baud / 1600);
                } else to_search(f);
            }
            break;
        }
        case ST_SYNC2:
            if (++f->count == f->baud / 40) {                  /* 25 ms */
                memset(f->ph, 0, sizeof f->ph);
                f->state = ST_DATA;
                f->count = 0;
                f->bitcnt = 0;
                f->toggle = 0;
            }
            break;
        default: {
            float r = f->inverted ? -v : v, ideal;
            bool a = r > 0, b = false;
            unsigned idx = ((f->bitcnt >> 5) & 0xFFF8u) | (f->bitcnt & 7u);   /* de-interleaving */
            int base = f->toggle ? 2 : 0;
            if (f->levels == 4) {
                bool outer = (a ? r : -r) > f->env * (2.0f / 3.0f);
                b = !outer;                                    /* levels, low to high: 00 01 11 10 */
                ideal = outer ? f->env : f->env * (1.0f / 3.0f);
            } else ideal = f->env;
            /* decision-directed tracking of the centre and of the amplitude */
            {
                float e = r - (a ? ideal : -ideal);
                f->zero += TRACK_K * (f->inverted ? -e : e);
                if (!b) f->env += TRACK_K * (a ? e : -e);
            }
            f->ph[base][idx] = (f->ph[base][idx] >> 1) | (a ? 0x80000000u : 0u);
            if (f->levels == 4) f->ph[base + 1][idx] = (f->ph[base + 1][idx] >> 1) | (b ? 0x80000000u : 0u);
            if (f->baud == 3200) f->toggle ^= 1;
            if (!f->toggle) {
                if ((f->bitcnt & 0xFFu) == 0xFFu) fix_block(f, idx - 7u);
                f->bitcnt++;
            }
            if (++f->count == (f->baud / 100) * 176) {         /* 1760 ms */
                int list[4], n = nphases(f, list), k;
                for (k = 0; k < n; k++) decode_phase(f, list[k]);
                to_search(f);
            }
            break;
        }
    }
}

/* ---------------------------------------------------------------- API */

void flex_init(flex_t *f, float sample_rate, flex_msg_cb cb, void *user)
{
    int n;
    bch_init();
    memset(f, 0, sizeof *f);
    if (sample_rate < 12800.0f) sample_rate = 12800.0f;
    f->step1600 = 1600.0f / sample_rate;
    n = (int)(sample_rate / 9600.0f + 0.5f);                   /* 1/6 of a 1600 baud symbol */
    if (n < 1) n = 1;
    if (n > FLEX_MA_MAX) n = FLEX_MA_MAX;
    f->ma_len = (uint8_t)n;
    f->ma_scale = 1.0f / (float)n;
    f->zero_k = 1.0f / (0.016f * sample_rate);                 /* 16 ms */
    f->cb = cb;
    f->user = user;
    to_search(f);
}

void flex_sample(flex_t *f, float s)
{
    float v, thr;
    bool ns;

    /* moving average; the sum is rebuilt at each turn of the ring so that
     * rounding errors cannot accumulate */
    f->ma_sum += s - f->ma_ring[f->ma_idx];
    f->ma_ring[f->ma_idx] = s;
    if (++f->ma_idx >= f->ma_len) {
        float sum = 0;
        int i;
        for (i = 0; i < f->ma_len; i++) sum += f->ma_ring[i];
        f->ma_sum = sum;
        f->ma_idx = 0;
    }
    v = f->ma_sum * f->ma_scale;

    /* centre: averaged while searching, decision-directed inside a frame */
    if (f->state == ST_SEARCH) f->zero += (v - f->zero) * f->zero_k;
    v -= f->zero;

    /* zero crossings pull the symbol clock: a crossing belongs at phase 0 */
    thr = f->env * 0.08f;
    ns = f->slice ? (v > -thr) : (v > thr);
    if (ns != f->slice) {
        float err = (f->phase < 0.5f) ? f->phase : f->phase - 1.0f;
        f->slice = ns;
        f->phase -= err * ((f->state == ST_SEARCH) ? GAIN_SEARCH : GAIN_LOCKED);
    }

    if ((f->phase >= WIN_LO) && (f->phase < WIN_HI)) {
        f->acc += v;
        f->acc_n++;
    }
    f->phase += f->step;
    if (f->phase >= 1.0f) {
        f->phase -= 1.0f;
        symbol(f, f->acc_n ? f->acc / (float)f->acc_n : v);
        f->acc = 0;
        f->acc_n = 0;
    }
}

bool flex_synced(const flex_t *f)
{
    return f->state != ST_SEARCH;
}

const char *flex_page_name(flex_page_t t)
{
    switch (t) {
        case FLEX_PAGE_TONE:             return "TON";
        case FLEX_PAGE_SHORT_NUMERIC:    return "SNUM";
        case FLEX_PAGE_NUMERIC:          return "NUM";
        case FLEX_PAGE_SPECIAL_NUMERIC:  return "SPN";
        case FLEX_PAGE_NUMBERED_NUMERIC: return "NNM";
        case FLEX_PAGE_ALPHA:            return "ALN";
        case FLEX_PAGE_INSTRUCTION:      return "INS";
    }
    return "?";
}
