/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Picture of the SSTV transmission of the RD-55 Pro, 320 x 256: a band with
 * the callsign on top, the logo under it. Given row by row to the SSTV
 * transmitter (protocols/DECODERS/sstv_tx.h), nothing is kept in RAM.
 *
 * The logo comes from the picture area of the external flash (nvmem_RD55.h)
 * when a valid one is stored there, else from the copy in the firmware.
 * sstvimg_install() stores that copy in the flash.
 */
#ifndef SSTV_IMAGE_RD55_H
#define SSTV_IMAGE_RD55_H

#include <stdint.h>
#include <stdbool.h>
#include "jpgd.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * One reading of the picture: the transmitter has its own, the screen that
 * shows the picture has another one.
 *
 * A reading gives rows of the picture at the size it is asked for: 320 x 256
 * or 640 x 496 for the transmitter (sstv_tx.h), 160 points across for the
 * screen. A JPEG picture needs working memory, lent by the caller for as long
 * as the reading is used: SSTVIMG_MEM_TX to decode it at full size,
 * SSTVIMG_MEM_VIEW for 160 points across. Without enough of it the logo of the
 * firmware is shown instead.
 */
typedef struct
{
    char     text[12];              /* text of the band                   */
    uint16_t textX;                 /* its pen, half scale                */
    bool     band;                  /* band with the text on top          */
    uint16_t logoPos, logoRow;      /* next byte of the logo, and its row */
    uint16_t logoLen;               /* bytes of the logo                  */
    bool     flash;                 /* read from the external flash       */
    uint16_t bufAt;                 /* logo offset of buf[0]              */
    uint8_t  bufLen;
    uint8_t  buf[32];               /* bytes read ahead from the flash    */
    jpgd_t  *jpg;                   /* JPEG picture, NULL: the logo one   */
    uint8_t *strip;                 /* rows decoded: y, cb, cr            */
    uint8_t *ahead;                 /* the next strip, decoded ahead in
                                     * parts while the rows come from
                                     * `strip`; NULL without the memory   */
    uint32_t jpgLen;
    uint8_t  scale;
    int16_t  stripAt;               /* strip in memory, -1: none yet      */
    int16_t  aheadAt;               /* strip complete in `ahead`, or -1   */
    bool     jpgBad;                /* the file could not be decoded      */
}
sstvimg_t;

/* Memory of the transmitter: one strip of a 640-point picture, or two of a
 * 320-point one -- the next strip is then decoded during the lines of the
 * one in use, not in the time of a single line (blocks late, stripes on
 * the picture sent, 2026-12-07). The RM-08 has the arena for two at 640. */
#ifdef PLATFORM_RM08
#define SSTVIMG_MEM_TX   (sizeof(jpgd_t) + 30720)
#else
#define SSTVIMG_MEM_TX   (sizeof(jpgd_t) + 15360)
#endif
#define SSTVIMG_MEM_VIEW (sizeof(jpgd_t) + 1920)       /* pictures 320 or 640 points wide */

/* Opens a reading: text of the band (callsign, copied) and whether the band
 * is drawn; working memory (may be NULL), aligned on 4 bytes; width the rows
 * will be asked at, which sets how small a JPEG is decoded. */
void sstvimg_open(sstvimg_t *c, const char *text, bool band, void *mem, uint32_t memSize,
                  uint16_t outWidth);

/* Row y of the picture seen at w x h, w bytes per colour. Rows asked in
 * rising order cost nothing more; going back starts again from the top. */
void sstvimg_rowOf(sstvimg_t *c, uint16_t y, uint16_t w, uint16_t h,
                   uint8_t *r, uint8_t *g, uint8_t *b);

/* The reading of the transmitter, in the form the SSTV transmitter wants. */
void sstvimg_begin(const char *text, bool band, void *mem, uint32_t memSize, uint16_t outWidth);
void sstvimg_row(uint16_t y, uint16_t w, uint16_t h, uint8_t *r, uint8_t *g, uint8_t *b);

/* Decode-ahead of the transmitter's reading (sstv_tx.h sstv_pf_fn): at most
 * one JPEG strip toward row y, called in the idle moments of the TX. */
bool sstvimg_prefetchRow(uint16_t y, uint16_t w, uint16_t h);

/* A valid picture is stored in the external flash (checked at the first call,
 * and after sstvimg_install()). */
/* checks the stored picture once, from a background thread after the start */
void sstvimg_prime(void);
bool sstvimg_inFlash(void);

/* Stores the logo of the firmware in the external flash and checks it:
 * 0 done, -1 refused (the area holds data that is not ours), -2 flash error. */
int sstvimg_install(void);

/*
 * A picture received from outside (Bluetooth link), stored piece by piece:
 * begin with its format, length and checksum, then the data in rising order,
 * then end, which reads everything back against the checksum and only then
 * makes the picture valid. Same results as sstvimg_install(), -3 for a
 * checksum that does not match and -4 for a wrong call.
 *
 * The checksum: start from 0; for every block of 64 bytes (the last one may
 * be shorter), CRC-16/CCITT of the two bytes of the running value, high byte
 * first, followed by the block.
 */
#define SSTVIMG_FMT_LOGO 0      /* logo rows of tools/sstv_logo.py        */
#define SSTVIMG_FMT_JPEG 1      /* baseline JPEG, up to 640 x 496          */
int sstvimg_storeBegin(uint8_t format, uint32_t len, uint16_t crc);
int sstvimg_storeData(uint32_t off, const uint8_t *data, uint32_t len);
int sstvimg_storeEnd(void);

/* What is stored: format and length, false when nothing valid. */
bool sstvimg_stored(uint8_t *format, uint32_t *len);

#ifdef __cplusplus
}
#endif

#endif /* SSTV_IMAGE_RD55_H */
