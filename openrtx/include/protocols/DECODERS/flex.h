/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * flex.h -- streaming FLEX pager decoder (Motorola FLEX / ARIB STD-43A, e.g.
 * the Dutch P2000 network) on FM discriminator audio. Portable C99, no
 * allocation, no stdio: testable on a PC (tests/decoders/test_flex.c).
 *
 * The frame logic (sync 1, frame information word, de-interleaving, block
 * information word, address / vector / message parsing) is ported from
 * multimon-ng's demod_flex.c and demod_flex_next.c:
 *
 *      Copyright 2004,2006,2010 Free Software Foundation, Inc.
 *      Copyright (C) 2015 Craig Shelley (craig@microtron.org.uk)
 *      Copyright (C) 2024 Jason Lingohr (jason@lucid.net.au)
 *      (FLEX Radio Paging Decoder - adapted from GNU Radio for multimon-ng,
 *       GPL-3.0-or-later, with the modifications of Bruce Quinton, Ramon
 *       Smits, Rob0101 and bierviltje listed in that file)
 *
 * The demodulator and the BCH(31,21) corrector are new code written for
 * this firmware (small per-sample cost, no tables in RAM).
 *
 * Chain: short moving average (1/6 of a 1600 Bd symbol) -> zero tracking
 * -> DPLL locked on the zero crossings -> integration over the middle 60 %
 * of the symbol -> 64-bit sync 1 correlator (either polarity, the
 * discriminator polarity is unknown) -> frame information word -> sync 2
 * skipped -> 11 blocks de-interleaved into 1, 2 or 4 phases of 88 words ->
 * BCH(31,21) + parity, up to 2 bits corrected per word -> pages.
 *
 * Supported modes (all four FLEX modes are implemented):
 *   1600 bps 2-level              (sync A1, phase A)
 *   3200 bps 2-level              (sync A2, phases A and C)
 *   3200 bps 4-level, 1600 baud   (sync A3, phases A and C; multimon-ng's
 *                                  older decoder calls the second one B)
 *   6400 bps 4-level, 3200 baud   (sync A4, phases A, B, C and D)
 * NOT implemented: ReFLEX (sync A7), secure and binary/hex pages, the
 * reassembly of fragmented messages (each fragment is delivered on its own,
 * see FLEX_F_MORE / FLEX_F_CONT), the list of the members of a group call
 * (the instruction that enrols a capcode in a group is delivered as a
 * FLEX_PAGE_INSTRUCTION, the group message as a page to the temporary
 * address 2029568 + slot with FLEX_F_GROUP), the 4-bit check characters of
 * the block information / vector words and the message checksums (K,
 * signature), which are ignored.
 *
 * Verification status: see the header of tests/decoders/test_flex.c. The
 * 4-level modes need a flat discriminator output down to a few Hz and a
 * good signal; they have only been tested against the synthetic encoder of
 * the host test.
 *
 * Input: one sample at a time (float, any scale, any polarity), at the rate
 * given to flex_init() (>= 8 samples per symbol: 12800 Hz for 1600 baud,
 * 25600 Hz for 3200 baud; 32000 Hz in the firmware). The audio must be the
 * flat discriminator output (no de-emphasis, no high-pass above a few Hz).
 *
 * Output: one callback per page (flex_msg_t), called from flex_sample() at
 * the end of the frame that carried it.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FLEX_TEXT_MAX     256       /* rendered text, NUL included (85 words of 3 characters) */
#define FLEX_PHASE_WORDS  88        /* words per phase and per frame (11 blocks of 8) */
#define FLEX_MA_MAX       8         /* longest input moving average */

/* Temporary (group call) addresses: capcode FLEX_GROUP_CAPCODE + slot, slot 0..15 */
#define FLEX_GROUP_CAPCODE 2029568u

typedef enum {
    FLEX_PAGE_TONE = 0,             /* tone only (no text) */
    FLEX_PAGE_SHORT_NUMERIC,        /* up to 3 digits (8 with a long address) carried by the vector word */
    FLEX_PAGE_NUMERIC,              /* standard numeric */
    FLEX_PAGE_SPECIAL_NUMERIC,      /* special format numeric */
    FLEX_PAGE_NUMBERED_NUMERIC,     /* numbered numeric (number in msg_no) */
    FLEX_PAGE_ALPHA,                /* alphanumeric (7-bit ASCII) */
    FLEX_PAGE_INSTRUCTION           /* short instruction: capcode joins group `group` for frame `group_frame` */
} flex_page_t;

/* flex_msg_t.flags */
#define FLEX_F_FIXED   0x01         /* bit errors were corrected in the words of this page */
#define FLEX_F_BAD     0x02         /* uncorrectable message words: '?' in the text */
#define FLEX_F_MORE    0x04         /* fragmented: more fragments follow (multimon-ng 'F') */
#define FLEX_F_CONT    0x08         /* fragmented: this is a continuation of an earlier fragment (multimon-ng 'C' when FLEX_F_MORE is clear) */
#define FLEX_F_LONG    0x10         /* long (two-word) address */
#define FLEX_F_GROUP   0x20         /* sent to a temporary (group) address, slot in `group` */

typedef struct {
    uint64_t    capcode;            /* 1 .. 4297068542 */
    uint16_t    baud;               /* symbol rate of the frame: 1600 or 3200 */
    uint8_t     levels;             /* 2 or 4 (bit rate = baud * levels / 2) */
    char        phase;              /* 'A' .. 'D' */
    uint8_t     cycle;              /* 0..14, from the frame information word */
    uint8_t     frame;              /* 0..127 */
    flex_page_t type;
    uint8_t     flags;              /* FLEX_F_xxx */
    uint8_t     corrected;          /* bits corrected by the BCH in the words of this page */
    uint8_t     bad;                /* uncorrectable message words */
    uint8_t     msg_no;             /* message number (alphanumeric, numbered numeric), else 0 */
    uint8_t     frag;               /* fragment number field F (3 = first or only fragment) */
    uint8_t     group;              /* group slot 0..15 (FLEX_F_GROUP, FLEX_PAGE_INSTRUCTION) */
    uint8_t     group_frame;        /* FLEX_PAGE_INSTRUCTION: frame that will carry the group message */
    char        text[FLEX_TEXT_MAX];/* NUL-terminated, printable ASCII only ('?' otherwise) */
} flex_msg_t;

typedef void (*flex_msg_cb)(const flex_msg_t *m, void *user);

typedef struct {
    /* input filter and symbol clock */
    float       ma_ring[FLEX_MA_MAX];
    float       ma_sum, ma_scale;
    uint8_t     ma_len, ma_idx;
    float       zero, zero_k;       /* tracked centre of the signal */
    float       env;                /* tracked amplitude of the outer levels */
    float       step1600;           /* symbols per sample at 1600 baud */
    float       step, phase;
    float       acc;                /* integration over the middle of the symbol */
    uint16_t    acc_n;
    bool        slice;              /* sign of the signal, with hysteresis */
    /* sync 1 search */
    uint64_t    syncbuf;
    float       symring[64];        /* last 64 symbol values, to measure the levels at sync */
    uint8_t     sym_idx;
    /* frame */
    uint8_t     state;
    bool        inverted;           /* polarity found at sync 1 */
    uint16_t    baud;
    uint8_t     levels;
    uint8_t     cycle, frame;
    uint8_t     toggle;             /* 3200 baud: next symbol is for phases C/D */
    uint16_t    count;              /* symbols in the current state */
    uint16_t    bitcnt;             /* data bit counter (per phase) */
    uint32_t    fiw;
    uint32_t    ph[4][FLEX_PHASE_WORDS];   /* phases A, B, C, D */
    /* output */
    flex_msg_cb cb;
    void       *user;
    /* statistics */
    uint32_t    n_sync;             /* sync 1 found */
    uint32_t    n_frames;           /* frames with a valid frame information word */
    uint32_t    n_msgs;             /* pages delivered */
    uint32_t    n_bad_words;        /* uncorrectable words met */
    uint32_t    n_skipped;          /* pages not delivered (unsupported type or damaged address / vector) */
    flex_msg_t  msg;                /* rendering buffer (keeps it off the stack) */
} flex_t;

/* sample_rate: real sample rate in Hz. cb may be NULL (counters only). */
void flex_init(flex_t *f, float sample_rate, flex_msg_cb cb, void *user);
void flex_sample(flex_t *f, float s);
bool flex_synced(const flex_t *f);          /* inside a frame (sync 1 found, frame not finished) */
const char *flex_page_name(flex_page_t t);  /* "ALN", "NUM", "TON" ... */

#ifdef __cplusplus
}
#endif
