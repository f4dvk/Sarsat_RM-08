/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * jpgd -- a small JPEG decoder for the pictures of the SSTV transmission.
 *
 * Baseline JPEG only (what a phone or PIL writes when not asked for
 * "progressive"): 8 bits, Huffman, one scan, grey or YCbCr with the colour at
 * full size or halved in either direction. The file is read in order through
 * a callback, a few bytes at a time, and the picture comes out one row of
 * blocks at a time ("strip"), as brightness and colour planes: nothing but one
 * strip is ever in memory. With `scale` the picture comes out 2, 4 or 8 times
 * smaller, each point being the mean of the points it stands for: the strip
 * shrinks as much, which is how the screen shows a picture while the
 * transmitter decodes the same one at full size.
 */
#ifndef JPGD_H
#define JPGD_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* reads len bytes at offset off of the file; 0 when done */
typedef int (*jpgd_read_fn)(void *ctx, uint32_t off, uint8_t *buf, uint32_t len);

typedef struct
{
    uint8_t  count[17];         /* codes of each length                 */
    uint16_t first[17];         /* first code of each length            */
    uint8_t  index[17];         /* its place in sym[]                   */
}
jpgd_huff_t;

typedef struct
{
    jpgd_read_fn read;
    void    *ctx;
    uint32_t len, pos;          /* file length, next byte to fetch      */
    uint8_t  buf[64];
    uint8_t  bufN, bufI;
    uint32_t bits;              /* bit reservoir, left aligned          */
    uint8_t  nbits;
    bool     marker;            /* a marker stopped the entropy data    */

    uint16_t width, height;     /* of the picture in the file           */
    uint8_t  ncomp;             /* 1 grey, 3 YCbCr                      */
    uint8_t  hs, vs;            /* brightness blocks per MCU, 1 or 2    */
    uint8_t  scale;             /* output divided by 1 << scale         */
    uint8_t  qsel[3], dcsel[3], acsel[3];
    uint8_t  qt[2][64];
    jpgd_huff_t dc[2], ac[2];
    uint8_t  dcSym[2][16];
    uint8_t  acSym[2][162];
    int16_t  pred[3];
    uint16_t restart, rstLeft;
    uint16_t mcuW, mcuH;        /* MCUs across and down                 */
    uint16_t mcuY;              /* next row of MCUs                     */
    uint16_t mcuX;              /* next MCU of that row (strip begun)   */
}
jpgd_t;

/* Reads the headers. 0 when the picture can be decoded, else a negative
 * number: -1 read error or not a JPEG, -2 a kind this decoder does not do
 * (progressive, 12 bits, other sampling), -3 too large for the limits given. */
int jpgd_open(jpgd_t *d, jpgd_read_fn read, void *ctx, uint32_t len, uint8_t scale,
              uint16_t maxWidth, uint16_t maxHeight);

/* Size of the output and of one strip, after jpgd_open(). */
uint16_t jpgd_outWidth(const jpgd_t *d);        /* points across                 */
uint16_t jpgd_outHeight(const jpgd_t *d);
uint16_t jpgd_stripRows(const jpgd_t *d);       /* rows in one strip             */
uint16_t jpgd_yStride(const jpgd_t *d);         /* bytes per row, brightness     */
uint16_t jpgd_cStride(const jpgd_t *d);         /* bytes per row, colour         */
uint16_t jpgd_cRows(const jpgd_t *d);           /* rows of colour in one strip   */
uint32_t jpgd_stripBytes(const jpgd_t *d);      /* y, cb and cr together         */

/* Decodes the next strip: y is jpgd_yStride() x jpgd_stripRows(), cb and cr
 * are jpgd_cStride() x jpgd_cRows() (not written for a grey picture).
 * 0 done, 1 no strip left, negative on an error in the file. A strip begun
 * by jpgd_stripPart() is finished. */
int jpgd_strip(jpgd_t *d, uint8_t *y, uint8_t *cb, uint8_t *cr);

/* The same, at most maxMcu MCUs of it: 2 when the strip is not finished yet
 * (the next call goes on with it, in the same buffers), 0 when it is. A
 * whole strip at once took up to 180 ms on the RM-08, where the SSTV
 * transmitter has 75 ms for an audio block: decoded ahead in parts, it fits
 * between two blocks (2026-12-07). */
int jpgd_stripPart(jpgd_t *d, uint8_t *y, uint8_t *cb, uint8_t *cr, uint16_t maxMcu);

#ifdef __cplusplus
}
#endif

#endif /* JPGD_H */
