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
#include "protocols/DECODERS/declog.h"
#include "rtx/decoders.h"
#include "drivers/NVM/nvmem_RD55.h"

#define ROW_BYTES   ((uint32_t) RD55_RXIMG_W * 2u)
#define AHEAD       (3u * 4096u)        /* sectors kept erased ahead       */

/*
 * Rows wait here, in RAM, until the screen thread has written them. Two
 * reasons (19/12/2026):
 *  - the picture kept in the flash must not be given up for a start on
 *    noise. After a picture the receiver hiss starts the decoder now and
 *    then, for a few rows: each of those starts used to erase the picture
 *    just stored. Nothing is erased any more before the decoder has seen
 *    several line syncs at the right place (`sure`), and the first rows wait
 *    here meanwhile;
 *  - the thread that decodes no longer writes the flash at all.
 * The RD-55 alone has no RAM to spare: two rows, as before.
 */
#if defined(PLATFORM_RD55) && !defined(PLATFORM_RM08) && !defined(PLATFORM_RM08)
#define STAGE_ROWS  2
#else
#define STAGE_ROWS  8
#endif

typedef struct
{
    volatile uint8_t st;        /* 0 free, 1 being filled, 2 to write      */
    uint16_t gen;               /* picture it belongs to                   */
    uint16_t seq;               /* bumped at each filling                  */
    uint32_t off;
    uint16_t px[RD55_RXIMG_W];
}
slot_t;
static slot_t slot[STAGE_ROWS];

/* written by the thread that decodes */
static struct
{
    volatile uint16_t gen;      /* bumped when a picture starts            */
    volatile bool sure;         /* it is a picture, not a start on noise   */
    volatile bool ended;        /* over, and worth keeping                 */
    volatile bool closing;      /* ... the pump has not closed it yet      */
    volatile uint32_t top;      /* end of the lowest row handed over       */
    bool     active;
    uint8_t  waits;
    uint16_t lastY;
    uint16_t srcW, srcH;
    uint16_t outW, outH;
    char     mode[16];
}
w;

/* owned by the screen thread (the pump) */
static struct
{
    uint16_t gen;
    bool     started;           /* the header of the old picture is gone   */
    bool     closed;            /* nothing more to do for this picture     */
    uint32_t erased;
    uint32_t last;              /* end of the lowest row written           */
    uint16_t rows;
    uint8_t  tSec;              /* reduced copy: sectors erased            */
    uint16_t tRow;              /* ... rows written                        */
    bool     tNo;               /* ... none (no room, or it failed)        */
}
p;

/* bytes of pixels that belong to the stored picture (0: not known yet) */
static uint32_t rdLimit = 0;

bool sstv_shotInfo(sstv_shot_t *out)
{
    rd55_rxImgHdr_t h;
    if(rd55_rxImgInfo(&h) != 0) return false;
    rdLimit = ((h.rows < h.h) ? h.rows : h.h) * ROW_BYTES;
    if(out != NULL)
    {
        out->w    = h.w;
        out->h    = h.h;
        out->srcW = h.srcW;
        out->srcH = h.srcH;
        out->rows = h.rows;
        out->utc  = h.utc;
#ifdef SSTV_PIX_332
        out->thumb = false;
#else
        out->thumb = (h.thumb == RD55_RXTHUMB_MAGIC);
#endif
        memcpy(out->mode, h.mode, sizeof(out->mode));
        out->mode[sizeof(out->mode) - 1] = '\0';
    }
    return true;
}

int sstv_shotRead(uint32_t off, void *data, size_t len)
{
    if((rdLimit == 0) && !sstv_shotInfo(NULL)) return -1;
    int r = rd55_rxImgRead(off, data, len);
    if(r != 0) return r;
    /* a picture broken off: what lies below its last row is not it */
    if((off + len) > rdLimit)
    {
        size_t keep = (off < rdLimit) ? (size_t) (rdLimit - off) : 0;
        memset((uint8_t *) data + keep, 0, len - keep);
    }
    return 0;
}

void sstv_shotRow(const uint16_t *row, uint16_t y, uint16_t width,
                  uint16_t height, const char *mode, bool sure)
{
    if((row == NULL) || (width == 0) || (height == 0)) return;

    /* A picture starts at its first row. What trails the last one -- the
     * odd half-row of a PD mode -- is not a new picture. */
    bool fresh = (y == 0) || (y < w.lastY) ||
                 (height != w.srcH) || (width != w.srcW);
    if(fresh)
    {
        /* the pump is still closing the picture before: its header first
         * (not for ever: a pump that never comes does not block the rest) */
        if(w.closing && (++w.waits < 250)) return;
        w.sure    = false;
        w.ended   = false;
        w.closing = false;
        w.waits   = 0;
        for(uint8_t i = 0; i < STAGE_ROWS; i++) slot[i].st = 0;
        w.srcW = width;
        w.srcH = height;
        /* halved when it is wider or taller than the room */
        w.outW = (width  > RD55_RXIMG_W) ? (uint16_t) (width  / 2) : width;
        w.outH = (height > RD55_RXIMG_H) ? (uint16_t) (height / 2) : height;
        if(w.outW > RD55_RXIMG_W) w.outW = RD55_RXIMG_W;
        if(w.outH > RD55_RXIMG_H) w.outH = RD55_RXIMG_H;
        w.top    = 0;
        w.active = true;
        w.gen++;
    }
    else if(!w.active) { w.lastY = y; return; }     /* trailing rows */
    w.lastY = y;
    snprintf(w.mode, sizeof(w.mode), "%s", mode);
    if(sure) w.sure = true;

    bool half = (width > RD55_RXIMG_W);
    uint16_t oy = half ? (uint16_t) (y / 2) : y;
    if(half && ((y & 1) != 0)) return;          /* one row out of two */
    if(oy >= w.outH) return;
    uint32_t off = (uint32_t) oy * ROW_BYTES;

    slot_t *sl = NULL;
    for(uint8_t i = 0; i < STAGE_ROWS; i++)
        if(slot[i].st == 0) { sl = &slot[i]; break; }
    if(sl != NULL)
    {
        sl->st = 1;
        uint16_t n = w.outW;
        if(half)
            for(uint16_t x = 0; x < n; x++)
            {
                /* two points averaged, each channel on its own */
                uint16_t a = row[2 * x], b = row[2 * x + 1];
                sl->px[x] = (uint16_t) (((((a >> 11) + (b >> 11)) / 2) << 11) |
                                        (((((a >> 5) & 0x3F) + ((b >> 5) & 0x3F)) / 2) << 5) |
                                        (((a & 0x1F) + (b & 0x1F)) / 2));
            }
        else
            memcpy(sl->px, row, (size_t) n * 2u);
        for(uint16_t x = n; x < RD55_RXIMG_W; x++) sl->px[x] = 0;
        sl->off = off;
        sl->gen = w.gen;
        sl->seq++;
        sl->st  = 2;
        if((off + ROW_BYTES) > w.top) w.top = off + ROW_BYTES;
    }
    /* no room left: the row is dropped (the pump is late) */

    /* its last row: whole, the decoder will say so too (sstv_shotEnd) */
    if((oy + 1) >= w.outH) sstv_shotEnd(true);
}

void sstv_shotEnd(bool keep)
{
    if(!w.active) return;
    w.active = false;
    if(keep && w.sure)
    {
        w.closing = true;
        w.ended   = true;
    }
}

void sstv_shotPump(uint32_t utc)
{
    uint16_t g = w.gen;
    if(p.gen != g)
    {
        memset(&p, 0, sizeof(p));
        p.gen = g;
    }
    if(p.closed) return;
    /* not a picture yet: the one in the flash stays as it is */
    if(!w.sure) return;

    if(!p.started)
    {
        /* now the picture stored is given up */
        rdLimit = 0;
        if(rd55_rxImgErase(0, true) < 0) goto dead;
        p.started = true;
        return;
    }

    /* the rows that wait, once their room is erased: two a pass at most */
    uint8_t n = 0, waiting = 0;
    for(uint8_t i = 0; i < STAGE_ROWS; i++)
    {
        slot_t *sl = &slot[i];
        if((sl->st != 2) || (sl->gen != p.gen)) continue;
        uint32_t off = sl->off;
        uint16_t seq = sl->seq;
        if((off + ROW_BYTES) > p.erased) { waiting++; continue; }
        if(rd55_rxImgWrite(off, sl->px, ROW_BYTES) == 0)
        {
            p.rows++;
            if((off + ROW_BYTES) > p.last) p.last = off + ROW_BYTES;
        }
        if(sl->seq == seq) sl->st = 0;  /* not filled again meanwhile */
        if(++n >= 2) return;
    }
    if(n != 0) return;

    /* the room ahead of the rows, a sector a pass */
    {
        uint32_t want = w.top + (w.ended ? 0u : AHEAD);
        if(want > RD55_RXIMG_PIX) want = RD55_RXIMG_PIX;
        if(p.erased < want)
        {
            int32_t e = rd55_rxImgErase(want, false);
            if(e < 0) goto dead;
            bool moved = ((uint32_t) e > p.erased);
            p.erased = (uint32_t) e;
            if(moved) return;
        }
    }

    if(w.ended && (waiting == 0) && (w.gen == p.gen))
    {
        uint16_t rows = (uint16_t) (p.last / ROW_BYTES);
        /* half of it at least: less is not worth showing again */
        if(((uint32_t) rows * 2u) >= w.outH)
        {
#ifndef SSTV_PIX_332
            /* The reduced copy first, a step a pass: the screen reads it
             * back in half the time of the picture (the bus of the flash
             * is slow: 1.3 s for the picture, user, 19/12/2026). Built from
             * what is in the flash, not from the screen copy of the decoder,
             * which a start on noise may already have drawn over. */
            if(!p.tNo && (p.tSec < (RD55_RXTHUMB_SIZE / 4096u)))
            {
                if(rd55_rxThumbErase(p.tSec) != 0) p.tNo = true;
                else { p.tSec++; return; }
            }
            if(!p.tNo && (p.tRow < SSTV_VIEW_H))
            {
                static sstv_pix_t line[SSTV_VIEW_W];
                sstv_shot_t full;
                memset(&full, 0, sizeof(full));
                full.w    = w.outW;
                full.h    = w.outH;
                full.rows = rows;
                if(!sstv_shotLine(&full, p.tRow, line) ||
                   (rd55_rxThumbWrite((uint32_t) p.tRow * SSTV_VIEW_W * 2u, line,
                                      SSTV_VIEW_W * 2u) != 0))
                    p.tNo = true;
                else { p.tRow++; return; }
            }
#else
            p.tNo = true;
#endif
            rd55_rxImgHdr_t h;
            memset(&h, 0, sizeof(h));
            h.thumb = p.tNo ? 0u : RD55_RXTHUMB_MAGIC;
            h.magic = RD55_RXIMG_MAGIC;
            h.w     = w.outW;
            h.h     = w.outH;
            h.srcW  = w.srcW;
            h.srcH  = w.srcH;
            h.rows  = rows;         /* rows from the top that are the picture */
            h.utc   = utc;
            snprintf(h.mode, sizeof(h.mode), "%s", w.mode);
            if(rd55_rxImgFinish(&h) == 0)
            {
                rdLimit = (uint32_t) rows * ROW_BYTES;
                /* into the cross-mode history (MENU -> Modes -> Histo),
                 * where it can be looked at again (user, 19/12/2026) */
                declog_entry_t e;
                declog_init(&e, 0);
                e.sub = SSTV_HIST_SUB;
                declog_add(&e, DL_TITLE, "Image %s", w.mode);
                declog_add(&e, DL_INFO, "%u x %u points", (unsigned) w.srcW,
                           (unsigned) w.srcH);
                if(rows < w.outH)
                    declog_add(&e, DL_WARN, "%u lignes sur %u", (unsigned) rows,
                               (unsigned) w.outH);
                declog_histPush(DEC_SSTV, &e);
            }
        }
        p.closed  = true;
        w.ended   = false;
        w.closing = false;
    }
    return;

dead:
    p.closed  = true;
    w.ended   = false;
    w.closing = false;
}

bool sstv_shotLine(const sstv_shot_t *s, uint16_t oy, sstv_pix_t *row)
{
    if((s == NULL) || (row == NULL) || (oy >= SSTV_VIEW_H) || (s->w == 0) || (s->h == 0))
        return false;
#ifndef SSTV_PIX_332
    if(s->thumb)
        return rd55_rxThumbRead((uint32_t) oy * SSTV_VIEW_W * 2u, row, SSTV_VIEW_W * 2u) == 0;
#endif
    uint32_t sy = ((uint32_t) oy * s->h) / SSTV_VIEW_H;
    if(sy >= s->rows)
    {
        /* a picture broken off: nothing of it below */
        memset(row, 0, SSTV_VIEW_W * sizeof(sstv_pix_t));
        return true;
    }
    uint16_t buf[32];                   /* read in slices: the stack of the
                                         * screen thread is short */
    uint16_t at = 0xFFFF;               /* first point held in buf */
    for(uint16_t ox = 0; ox < SSTV_VIEW_W; ox++)
    {
        uint32_t x0 = ((uint32_t) ox * s->w) / SSTV_VIEW_W;
        uint32_t x1 = ((uint32_t) (ox + 1) * s->w) / SSTV_VIEW_W;
        if(x1 <= x0) x1 = x0 + 1;
        uint32_t r = 0, g = 0, b = 0, k = 0;
        for(uint32_t x = x0; (x < x1) && (x < s->w); x++, k++)
        {
            if((at == 0xFFFF) || (x < at) || (x >= (at + 32u)))
            {
                at = (uint16_t) (x & ~31u);
                uint32_t n = ((uint32_t) at + 32u > s->w) ? (uint32_t) (s->w - at) : 32u;
                if(rd55_rxImgRead(sy * ROW_BYTES + (uint32_t) at * 2u, buf, n * 2u) != 0)
                    return false;
            }
            uint16_t px = buf[x - at];
            r += (px >> 11) & 0x1F;
            g += (px >> 5) & 0x3F;
            b += px & 0x1F;
        }
        if(k == 0) k = 1;
#ifdef SSTV_PIX_332
        row[ox] = (sstv_pix_t) ((((r / k) >> 2) << 5) | (((g / k) >> 3) << 2) | ((b / k) >> 3));
#else
        row[ox] = (sstv_pix_t) (((r / k) << 11) | ((g / k) << 5) | (b / k));
#endif
    }
    return true;
}

bool sstv_shotInto(sstv_pix_t *dst)
{
    sstv_shot_t s;
    if((dst == NULL) || !sstv_shotInfo(&s)) return false;
    for(uint16_t oy = 0; oy < SSTV_VIEW_H; oy++)
        if(!sstv_shotLine(&s, oy, &dst[(uint32_t) oy * SSTV_VIEW_W])) return false;
    return true;
}

bool sstv_shotShow(void)
{
    const sstv_view_t *v = sstv_getView();
    sstv_shot_t        s;
    if((v == NULL) || (v->pix == NULL))   return false;
    if(!sstv_shotInfo(&s))                return false;
    if(!sstv_shotInto((sstv_pix_t *) v->pix)) return false;
    /* without this the screen stayed on "EN ECOUTE": it draws the picture
     * only once the view says a picture is there */
    sstv_viewRestored(s.mode, s.srcH);
    return true;
}
