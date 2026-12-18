/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_hftext.h -- RM-08 HF screen: what the text decoders (CW, RTTY) share
 * with the screen, and their common audio spectrum.
 *
 *   dec_hftext.c  the text console, the status line, the tones shown on
 *                 the scale, the settings of the screen: any thread, no FPU
 *   hfspec.c      512-point spectrum of the 8 kHz audio for the waterfall
 *                 (row through ft8_pushRow) and the search of the tones:
 *                 rtx thread only (FPU)
 */
#ifndef DEC_HFTEXT_H
#define DEC_HFTEXT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HFT_COLS   28           /* characters of a line on the screen      */
#define HFT_LINES  6

/* ---- console (rtx thread writes, screen reads) ---- */
void    hft_clear(void);
void    hft_putc(char c);
/* the last n lines, oldest first, the line being written last; returns
 * how many */
uint8_t hft_lines(char out[][HFT_COLS + 1], uint8_t n);
/* for the application (btlink HFREAD): the characters written since the
 * start, a newline for each line ended (and for a clear), numbered from 0;
 * copies those from position pos (the oldest kept when pos is too old or
 * ahead), returns how many; *start the position of the first one copied,
 * *total the number written so far */
#define HFT_RING   512
uint8_t hft_textSince(uint32_t pos, char *out, uint8_t max, uint32_t *start, uint32_t *total);
void    hft_setStatus(const char *s);
void    hft_status(char *out, uint8_t len);
/* tones shown on the scale (Hz, 0: none) */
void    hft_setMarks(uint16_t a, uint16_t b);
void    hft_marks(uint16_t *a, uint16_t *b);

/* ---- settings of the screen, read by the decoders ---- */
void    hft_setLsb(bool lsb);           /* the receiver is on LSB          */
bool    hft_lsb(void);
void    hft_toggleReverse(void);        /* RTTY: mark and space swapped    */
bool    hft_reverse(void);
void    hft_requestReset(void);         /* acquire the tones again         */
bool    hft_takeReset(void);

/* ---- spectrum (hfspec.c), in the decoder's own memory ---- */
#define HFSPEC_N    512u                /* at 8 kHz: bins of 15.625 Hz      */
#define HFSPEC_FS   8000u
typedef struct
{
    float    re[HFSPEC_N / 2u], im[HFSPEC_N / 2u];
    float    q[HFSPEC_N / 4u + 1u];
    int16_t  buf[HFSPEC_N];
    uint16_t n;
    uint8_t  lv[HFSPEC_N / 2u];         /* last levels, 0.5 dB steps       */
    float    avg[HFSPEC_N / 2u];        /* slow average of the levels      */
    uint8_t  row[40 * 3];               /* FT8_UI_BINS                     */
    uint32_t frames;
}
hfspec_t;

void hfspec_init(hfspec_t *h);
/* a sample (DC removed); true when a new spectrum was computed */
bool hfspec_put(hfspec_t *h, int16_t x);
/* strongest averaged bin between lo and hi Hz, its frequency in Hz */
float hfspec_peak(const hfspec_t *h, float lo, float hi, float *level);

#ifdef __cplusplus
}
#endif

#endif /* DEC_HFTEXT_H */
