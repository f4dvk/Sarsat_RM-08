/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sstv_shots.c -- the last picture received in SSTV, kept in the external
 * flash at the size it came in. See sstv_shots.h.
 *
 * The decoder keeps no full-size picture in RAM (160 KB: the radio has
 * 224 KB in all), so the rows go to the flash as they are decoded. The
 * flash has to be erased before it is written, and erasing 160 KB takes
 * about two seconds -- far too long for the thread that decodes. The work
 * is therefore split: the screen thread erases one sector at a time, a few
 * sectors ahead of the rows, and the decoding thread only writes (about
 * 8 ms for a row of 320 points on the 1 MHz bit-banged bus, against 150 ms
 * for the shortest SSTV row).
 *
 * Pictures wider than 320 points (PD180, P3...) are halved as they are
 * written, and rows past 256 are dropped: the formats of almost every mode
 * (320 x 240, 320 x 256) are kept as they are.
 */
#include <string.h>
#include <stdio.h>
#include "protocols/DECODERS/sstv_shots.h"
#include "protocols/DECODERS/sstv_view.h"
#include "drivers/NVM/nvmem_RD55.h"

#define ROW_BYTES   ((uint32_t) RD55_RXIMG_W * 2u)
#define AHEAD       (3u * 4096u)        /* sectors kept erased ahead       */

static struct
{
    bool     taking;        /* a picture is being written                  */
    bool     done;          /* it is whole: the header is still to write   */
    uint16_t rows;          /* rows written                                */
    uint16_t lastY;
    uint16_t srcW, srcH;
    uint16_t outW, outH;
    uint32_t wantErased;    /* bytes of pixels the writer needs erased     */
    uint32_t erased;
    char     mode[16];
}
sh;

bool sstv_shotInfo(sstv_shot_t *out)
{
    rd55_rxImgHdr_t h;
    if(rd55_rxImgInfo(&h) != 0) return false;
    if(out != NULL)
    {
        out->w    = h.w;
        out->h    = h.h;
        out->srcW = h.srcW;
        out->srcH = h.srcH;
        out->rows = h.rows;
        out->utc  = h.utc;
        memcpy(out->mode, h.mode, sizeof(out->mode));
        out->mode[sizeof(out->mode) - 1] = '\0';
    }
    return true;
}

int sstv_shotRead(uint32_t off, void *data, size_t len)
{
    return rd55_rxImgRead(off, data, len);
}

void sstv_shotRow(const uint16_t *row, uint16_t y, uint16_t width,
                  uint16_t height, const char *mode)
{
    if((row == NULL) || (width == 0) || (height == 0)) return;

    /* a new picture: the screen thread erases from the start again */
    if(!sh.taking || (y < sh.lastY))
    {
        memset(&sh, 0, sizeof(sh));
        sh.taking = true;
        sh.srcW   = width;
        sh.srcH   = height;
        /* halved when it is wider or taller than the room */
        sh.outW   = (width  > RD55_RXIMG_W) ? (uint16_t) (width  / 2) : width;
        sh.outH   = (height > RD55_RXIMG_H) ? (uint16_t) (height / 2) : height;
        if(sh.outW > RD55_RXIMG_W) sh.outW = RD55_RXIMG_W;
        if(sh.outH > RD55_RXIMG_H) sh.outH = RD55_RXIMG_H;
    }
    sh.lastY = y;
    snprintf(sh.mode, sizeof(sh.mode), "%s", mode);

    bool half = (width > RD55_RXIMG_W);
    uint16_t oy = half ? (uint16_t) (y / 2) : y;
    if(half && ((y & 1) != 0)) return;          /* one row out of two */
    if(oy >= sh.outH) return;

    uint32_t off = (uint32_t) oy * ROW_BYTES;
    sh.wantErased = off + ROW_BYTES + AHEAD;

    /* a row of its own, not on the stack of the decoding thread */
    static uint16_t buf[RD55_RXIMG_W];
    uint16_t n = sh.outW;
    if(half)
        for(uint16_t x = 0; x < n; x++)
        {
            /* two points averaged, each channel on its own */
            uint16_t a = row[2 * x], b = row[2 * x + 1];
            buf[x] = (uint16_t) (((((a >> 11) + (b >> 11)) / 2) << 11) |
                                 (((((a >> 5) & 0x3F) + ((b >> 5) & 0x3F)) / 2) << 5) |
                                 (((a & 0x1F) + (b & 0x1F)) / 2));
        }
    else
        memcpy(buf, row, (size_t) n * 2u);
    /* the rest of the row stays black (erased flash reads 0xFF: filled) */
    for(uint16_t x = n; x < RD55_RXIMG_W; x++) buf[x] = 0;

    if((off + ROW_BYTES) > sh.erased) return;   /* not erased yet: dropped */
    if(rd55_rxImgWrite(off, buf, ROW_BYTES) != 0) return;
    sh.rows++;
    if((oy + 1) >= sh.outH) sh.done = true;
}

void sstv_shotPump(uint32_t utc)
{
    if(!sh.taking) return;

    if(sh.erased == 0)
    {
        /* the picture stored is given up as soon as a new one starts */
        if(rd55_rxImgErase(0, true) < 0) { sh.taking = false; return; }
        sh.erased = 1;                  /* header gone, no pixel sector yet */
    }
    if(sh.erased < sh.wantErased)
    {
        int32_t e = rd55_rxImgErase(sh.wantErased, false);
        if(e < 0) { sh.taking = false; return; }
        sh.erased = (uint32_t) e;
        if(sh.erased == 0) sh.erased = 1;
        return;                         /* one sector a call */
    }

    if(sh.done)
    {
        rd55_rxImgHdr_t h;
        memset(&h, 0, sizeof(h));
        h.magic = RD55_RXIMG_MAGIC;
        h.w     = sh.outW;
        h.h     = sh.outH;
        h.srcW  = sh.srcW;
        h.srcH  = sh.srcH;
        h.rows  = sh.rows;
        h.utc   = utc;
        snprintf(h.mode, sizeof(h.mode), "%s", sh.mode);
        rd55_rxImgFinish(&h);
        sh.taking = false;
        sh.done   = false;
    }
}

bool sstv_shotShow(void)
{
    const sstv_view_t *v = sstv_getView();
    rd55_rxImgHdr_t    h;
    if((v == NULL) || (v->pix == NULL)) return false;
    if(rd55_rxImgInfo(&h) != 0) return false;

    sstv_pix_t *dst = (sstv_pix_t *) v->pix;
    uint16_t    buf[32];                /* read in slices: the stack of the
                                         * screen thread is short */
    for(uint16_t oy = 0; oy < SSTV_VIEW_H; oy++)
    {
        uint32_t sy = ((uint32_t) oy * h.h) / SSTV_VIEW_H;
        sstv_pix_t *row = &dst[(uint32_t) oy * SSTV_VIEW_W];
        uint16_t    at  = 0xFFFF;       /* first point held in buf */
        for(uint16_t ox = 0; ox < SSTV_VIEW_W; ox++)
        {
            uint32_t x0 = ((uint32_t) ox * h.w) / SSTV_VIEW_W;
            uint32_t x1 = ((uint32_t) (ox + 1) * h.w) / SSTV_VIEW_W;
            if(x1 <= x0) x1 = x0 + 1;
            uint32_t r = 0, g = 0, b = 0, k = 0;
            for(uint32_t x = x0; (x < x1) && (x < h.w); x++, k++)
            {
                if((at == 0xFFFF) || (x < at) || (x >= (at + 32u)))
                {
                    at = (uint16_t) (x & ~31u);
                    uint32_t n = ((uint32_t) at + 32u > h.w) ? (h.w - at) : 32u;
                    if(rd55_rxImgRead(sy * ROW_BYTES + (uint32_t) at * 2u, buf, n * 2u) != 0)
                        return false;
                }
                uint16_t p = buf[x - at];
                r += (p >> 11) & 0x1F;
                g += (p >> 5) & 0x3F;
                b += p & 0x1F;
            }
            if(k == 0) k = 1;
#ifdef SSTV_PIX_332
            row[ox] = (sstv_pix_t) ((((r / k) >> 2) << 5) | (((g / k) >> 3) << 2) | ((b / k) >> 3));
#else
            row[ox] = (sstv_pix_t) (((r / k) << 11) | ((g / k) << 5) | (b / k));
#endif
        }
    }
    return true;
}
