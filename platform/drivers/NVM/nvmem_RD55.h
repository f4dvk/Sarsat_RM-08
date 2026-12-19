/***************************************************************************
 *   Baofeng RD-55 Pro: storage in the external SPI flash, see nvmem_RD55.c *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#ifndef NVMEM_RD55_H
#define NVMEM_RD55_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* NVM area and partition (as for nvm_read / nvm_write / nvm_erase) holding the
 * memory channels, and its size: 12 sectors of 4 KB */
#define RD55_CH_NVM_AREA   0
#define RD55_CH_NVM_PART   2
#define RD55_CH_AREA_SIZE  0xC000u

/* Memory channels the radio can hold (cps_io_RD55.c) */
#define RD55_MAX_CHANNELS   200

/* The last one, number 200, is the APRS channel: always there (144.800 MHz
 * until another frequency is stored), its name is fixed, it cannot be deleted
 * and the APRS frames are transmitted on it whatever the VFO or the memory
 * channel in use. The others are the channels of the user, numbered from 1
 * without holes. */
#define RD55_APRS_POS       (RD55_MAX_CHANNELS - 1)
#define RD55_USER_CHANNELS  (RD55_MAX_CHANNELS - 1)

/* true when the flash was recognised and the storage may be written */
bool rd55_nvmReady(void);

/* Read-only access to the whole flash, for the factory calibration of the
 * stock firmware (never written). 0 when read, -1 without the known flash. */
#include <stddef.h>
int rd55_flashRead(uint32_t address, void *data, size_t len);

/*
 * Picture area: 124 KB of the unused part of the flash for one picture of the
 * SSTV transmission (drivers/SSTV/sstv_image_RD55.c). Offsets are from the
 * start of the area. The first rd55_imgBegin() takes the area, which it only
 * does when the area is still blank; -EACCES when it holds something else.
 * rd55_imgBegin(len) erases the room for a picture of len bytes, rd55_imgWrite()
 * then fills it (inside len only, read back). 0 when done.
 */
#define RD55_IMG_SIZE 0x1F000u
int rd55_imgRead(uint32_t off, void *data, size_t len);
int rd55_imgBegin(uint32_t len);
int rd55_imgWrite(uint32_t off, const void *data, size_t len);

/*
 * Picture received in SSTV, kept at the size it was received so it can be
 * looked at again (user, 19/12/2026): the last one, in the free run of the
 * flash -- 320 x 256 in RGB565 is 160 KB, there is no room for two.
 *
 * The decoder has no such picture in RAM (it only keeps the 160 x 128 of
 * the screen), so the rows are written as they come: the screen thread
 * erases the sectors ahead with rd55_rxImgErase(), the decoder thread
 * writes each row with rd55_rxImgWrite() into what is already erased, and
 * the header goes in last, once the picture is whole -- a picture only
 * counts when its header is there.
 */
#define RD55_RXIMG_MAGIC  0x474D4953u           /* "SIMG" */
#define RD55_RXIMG_W      320                   /* widest picture kept      */
#define RD55_RXIMG_H      256                   /* tallest picture kept     */
#define RD55_RXIMG_PIX    ((uint32_t) RD55_RXIMG_W * RD55_RXIMG_H * 2u)

typedef struct
{
    uint32_t magic;
    uint16_t w, h;                  /* size of the picture stored         */
    uint16_t srcW, srcH;            /* size it was received at            */
    uint32_t utc;                   /* UTC seconds, 0 unknown             */
    uint32_t rows;                  /* rows written (missing ones black)  */
    char     mode[16];              /* "Martin M1"                        */
    uint32_t thumb;                 /* RD55_RXTHUMB_MAGIC: the reduced copy is there */
}
rd55_rxImgHdr_t;

/* Header of the picture: 0 when there is one, -ENOENT when there is none. */
int rd55_rxImgInfo(rd55_rxImgHdr_t *out);
/* Pixels, from `off` in the picture. 0 when read. */
int rd55_rxImgRead(uint32_t off, void *data, size_t len);
/* Erase the sectors of the picture up to `upTo` bytes of pixels (the header
 * goes with the first call). One sector per call, about 45 ms: from the
 * screen thread. Returns the bytes erased so far, -1 on error. */
int32_t rd55_rxImgErase(uint32_t upTo, bool restart);
/* Write inside what was erased; -EACCES past it. From any thread. */
int rd55_rxImgWrite(uint32_t off, const void *data, size_t len);
/* The header, once the picture is whole. */
int rd55_rxImgFinish(const rd55_rxImgHdr_t *hdr);

/* A reduced copy of it, 160 x 128 points RGB565 from the top, for the
 * screen: half the bytes to read back on the slow bus (19/12/2026). The
 * header says it is there (`thumb` == RD55_RXTHUMB_MAGIC). -ENOTSUP where
 * the flash has no room for it. */
#define RD55_RXTHUMB_MAGIC  0x424D4854u         /* "THMB" */
#define RD55_RXTHUMB_SIZE   (160u * 128u * 2u)  /* ten sectors */
int rd55_rxThumbErase(uint8_t sector);          /* 0..9 */
int rd55_rxThumbWrite(uint32_t off, const void *data, size_t len);
int rd55_rxThumbRead(uint32_t off, void *data, size_t len);

/*
 * RM-08: area of the SSB patch of the SI4732 (16 KB, si4732_RM08.c keeps
 * its format). Offsets are from the start of the area. rm08_ssbErase()
 * erases it, only when it is ours (the 4 bytes of `magic` at its start) or
 * still blank (nothing but 0x00 / 0xFF): -EACCES otherwise. rm08_ssbWrite()
 * programs erased bytes, read back. 0 when done.
 */
#define RM08_SSB_AREA 0x4000u
int rm08_ssbRead(uint32_t off, void *data, size_t len);
int rm08_ssbErase(const uint8_t magic[4]);
int rm08_ssbWrite(uint32_t off, const void *data, size_t len);

/* RM-08: area of the table of the satellites (16 KB, core/sattable.h
 * keeps its format), under the same rules as the SSB area */
#define RM08_SAT_AREA 0x4000u
int rm08_satRead(uint32_t off, void *data, size_t len);
int rm08_satErase(const uint8_t magic[4]);
int rm08_satWrite(uint32_t off, const void *data, size_t len);

/*
 * Text added to the APRS beacon (comment), kept in its own record next to
 * the settings and saved with them. rd55_aprsText() never returns NULL.
 */
#define RD55_APRS_TEXT_LEN 20
const char *rd55_aprsText(void);
void rd55_aprsTextSet(const char *text);

/* number of memory channels stored */
#include <stdint.h>
uint16_t cps_rd55_channelCount(void);

/* transmit frequency of the APRS channel, Hz. From RAM: any thread. */
uint32_t cps_rd55_aprsTxFreq(void);

/* transmit power of the APRS channel, mW (channel_t power). From RAM. */
uint32_t cps_rd55_aprsTxPower(void);

/* receive frequency of the APRS channel, Hz. From RAM: any thread. */
uint32_t cps_rd55_aprsRxFreq(void);

/* true on the receive frequency of the APRS channel: the only place where
 * the background APRS decoder runs in FM, in VFO or on a memory channel */
bool cps_rd55_isAprsFreq(uint32_t rxHz);

/* position of the channel after (dir > 0) or before `pos` in the list, the
 * APRS channel coming after the last one of the user; `pos` when none */
uint16_t cps_rd55_step(uint16_t pos, int dir);

/* position of the entry `idx` of the channel list, where the APRS channel
 * directly follows the channels of the user; 0xFFFF past the end */
uint16_t cps_rd55_listPos(uint16_t idx);

#ifdef __cplusplus
}
#endif

#endif /* NVMEM_RD55_H */
