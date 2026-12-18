/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sstv_tx.h -- SSTV picture transmission: the audio of a 320 x 256 colour
 * picture in Scottie 1, Martin 1, PD90, PD120 or Robot 36, made block by block for the
 * MCU -> transmitter audio stream (the one of the APRS frames and of the
 * 1750 Hz key).
 *
 * The picture is asked row by row to a callback, in rising order, so that it
 * never has to be in RAM: one row at a time (two for the PD modes, which send
 * the colour of a pair of rows once). The callback is told the size of the
 * picture the mode sends, 320 x 256, 640 x 496 for PD120 or 320 x 240 for
 * Robot 36: what it makes of its own picture at that size is its business.
 *
 * Timings from the SSTV Handbook (OK2MNM) and the Sarsat UV-K5 / RP2040
 * firmware, which sends the same four modes.
 */
#ifndef SSTV_TX_H
#define SSTV_TX_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

enum sstvMode { SSTV_SCOTTIE1 = 0, SSTV_MARTIN1, SSTV_PD90, SSTV_PD120, SSTV_ROBOT36, SSTV_MODE_N };

#define SSTV_W 320              /* Scottie 1, Martin 1, PD90 */
#define SSTV_H 256
#define SSTV_WMAX 640           /* PD120 */
#define SSTV_HMAX 496

/* working rows the caller lends for the whole transmission */
#define SSTV_WORK_BYTES (7 * SSTV_WMAX)

/* row y of the picture at the size w x h of the mode, w bytes per colour */
typedef void (*sstv_row_fn)(uint16_t y, uint16_t w, uint16_t h, uint8_t *r, uint8_t *g, uint8_t *b);

/* Decode-ahead hook (sstvtx_prefetch): advance the picture decode at most
 * one step toward row y of the picture seen at w x h. Returns true while
 * more work remains for that row. */
typedef bool (*sstv_pf_fn)(uint16_t y, uint16_t w, uint16_t h);

/* size of the picture a mode sends */
void sstvtx_size(uint8_t mode, uint16_t *w, uint16_t *h);

typedef struct
{
    uint8_t     mode;
    uint8_t     stage;          /* 0 lead, 1 VIS, 2 picture, 3 over          */
    uint8_t     part;           /* part of the VIS or of the line            */
    uint16_t    line, lines;
    uint16_t    width, height;  /* picture of the mode                       */
    uint16_t    px;             /* next point of the scan in progress        */
    const uint8_t *scan;        /* row being scanned, NULL outside a scan    */
    uint32_t    n;              /* samples made                              */
    uint32_t    segEnd;         /* sample where the current tone ends        */
    uint32_t    total;          /* samples of the whole transmission         */
    uint64_t    t;              /* end of the current tone, Q24 samples      */
    uint32_t    phase, inc;
    bool        mute;
    int16_t     amp;
    uint32_t    rate;
    uint32_t    inc1500, incPix;        /* black, and Q4 step per level      */
    uint64_t    pixQ;                   /* one point, Q24 samples (64 bits:  */
    uint64_t    scanQ;                  /* the 2 MHz of the RM-08 Tone1)     */
    sstv_row_fn row;
    sstv_pf_fn  pf;             /* decode-ahead hook, may be NULL            */
    uint8_t    *work;
}
sstv_tx_t;

extern const char *const sstvModeNames[SSTV_MODE_N];

/* Prepares a transmission. `work` is SSTV_WORK_BYTES long. */
void sstvtx_begin(sstv_tx_t *t, uint8_t mode, uint32_t rate, int16_t amp,
                  sstv_row_fn row, uint8_t *work);

/* Next n samples; returns how many belong to the picture (less than n: the
 * transmission is over, the rest of the block is silence). */
int sstvtx_fill(sstv_tx_t *t, int16_t *buf, int n);

/* The same transmission as tones, for a transmitter that makes them itself
 * (RM-08: Tone1 of the BK4829): the next tone, its frequency in 1/16 Hz (0:
 * no tone, the carrier alone) and its length in samples of the rate given
 * to sstvtx_begin, rounded on the timeline of the whole transmission (the
 * lengths add up to the exact time). Tones shorter than one sample are
 * skipped. False: the transmission is over. Not to be mixed with
 * sstvtx_fill() on the same transmission. */
bool sstvtx_nextTone(sstv_tx_t *t, uint32_t *hzQ4, uint32_t *len);
/* Tone1 word of a BK48xx for a frequency in 1/16 Hz: f x 10.32444 */
static inline uint16_t sstvtx_bkWord(uint32_t hzQ4)
{
    return (uint16_t) ((((uint64_t) hzQ4) * 1032444u + 800000u) / 1600000u);
}
/* Called in the idle moments of the transmission (both audio blocks full):
 * decodes ahead, through `pf`, the picture row the NEXT line will ask for --
 * the JPEG strip cost lands in the slack time instead of making the next
 * fill late (late blocks are dropped and stripe the picture on the air).
 * Bounded to one pf step per call. False when there is nothing to do. */
bool sstvtx_prefetch(sstv_tx_t *t);

/* Progress, 0..100. */
uint8_t sstvtx_percent(const sstv_tx_t *t);

/* Duration of a whole transmission in that mode, seconds. */
uint16_t sstvtx_seconds(uint8_t mode);

#ifdef __cplusplus
}
#endif

#endif /* SSTV_TX_H */
