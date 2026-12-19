/*
 * Bench of sstv_shots.c: a whole picture must end with a readable header,
 * which is what the radio looks for to show it again (19/12/2026).
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include "protocols/DECODERS/sstv_shots.h"
#include "protocols/DECODERS/declog.h"
#include "drivers/NVM/nvmem_RD55.h"

/* ---- the flash, in RAM ---- */
#define SECTOR 4096u
static uint8_t  flash[SECTOR + RD55_RXIMG_PIX];
static uint32_t erased;                 /* pixel bytes erased */
static int      hdrWrites;

int rd55_rxImgInfo(rd55_rxImgHdr_t *out)
{
    memcpy(out, flash, sizeof(*out));
    if(out->magic != RD55_RXIMG_MAGIC) return -1;
    if((out->w == 0) || (out->w > RD55_RXIMG_W) ||
       (out->h == 0) || (out->h > RD55_RXIMG_H)) return -1;
    return 0;
}
int rd55_rxImgRead(uint32_t off, void *data, size_t len)
{
    if((off > RD55_RXIMG_PIX) || (len > (RD55_RXIMG_PIX - off))) return -1;
    memcpy(data, flash + SECTOR + off, len);
    return 0;
}
int32_t rd55_rxImgErase(uint32_t upTo, bool restart)
{
    if(restart) { memset(flash, 0xFF, SECTOR); erased = 0; return 0; }
    if(upTo > RD55_RXIMG_PIX) upTo = RD55_RXIMG_PIX;
    if(erased >= upTo) return (int32_t) erased;
    memset(flash + SECTOR + erased, 0xFF, SECTOR);
    erased += SECTOR;
    return (int32_t) erased;
}
int rd55_rxImgWrite(uint32_t off, const void *data, size_t len)
{
    if((off + len) > erased) return -1;
    memcpy(flash + SECTOR + off, data, len);
    return 0;
}
int rd55_rxImgFinish(const rd55_rxImgHdr_t *hdr)
{
    memcpy(flash, hdr, sizeof(*hdr));
    hdrWrites++;
    return 0;
}

static uint8_t thumbv[RD55_RXTHUMB_SIZE];
int rd55_rxThumbErase(uint8_t sector)
{ memset(thumbv + (uint32_t) sector * SECTOR, 0xFF, SECTOR); return 0; }
int rd55_rxThumbWrite(uint32_t off, const void *data, size_t len)
{ memcpy(thumbv + off, data, len); return 0; }
int rd55_rxThumbRead(uint32_t off, void *data, size_t len)
{ memcpy(data, thumbv + off, len); return 0; }

/* ---- what sstv_shots.c leans on ---- */
static sstv_view_t view;
const sstv_view_t *sstv_getView(void) { return &view; }
void sstv_viewRestored(const char *mode, uint16_t srcH) { (void) mode; (void) srcH; }
static int histPushes;
void declog_init(declog_entry_t *e, uint32_t key) { memset(e, 0, sizeof(*e)); e->key = key; }
void declog_add(declog_entry_t *e, uint8_t color, const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt);
    if(e->nlines < DECLOG_LINES)
    {
        vsnprintf(e->line[e->nlines], sizeof(e->line[0]), fmt, ap);
        e->color[e->nlines] = color;
        e->nlines++;
    }
    va_end(ap);
}
static declog_entry_t lastHist;
void declog_histPush(uint8_t kind, const declog_entry_t *e)
{ (void) kind; lastHist = *e; histPushes++; }

/* ---- pictures, row by row, with the screen pumping between rows ---- */
static uint16_t rowv[1024];
#define UTC 1766000000u

/* rows y0..y1-1 of a picture; `sureAt`: row from which the decoder is sure
 * (0xFFFF: never, a start on noise). The pixel is the row number, so the
 * picture read back can be checked. */
static void rows(uint16_t w, uint16_t h, const char *mode, uint16_t y0, uint16_t y1,
                 uint16_t sureAt, unsigned pumps, uint16_t tag)
{
    for(uint16_t y = y0; y < y1; y++)
    {
        for(uint16_t x = 0; x < w; x++) rowv[x] = (uint16_t) (tag + y);
        sstv_shotRow(rowv, y, w, h, mode, y >= sureAt);
        for(unsigned k = 0; k < pumps; k++) sstv_shotPump(UTC);
    }
}
static void tail(void) { for(unsigned k = 0; k < 400; k++) sstv_shotPump(UTC); }

/* first point of a stored row */
static uint16_t px(uint16_t row)
{
    uint16_t v = 0;
    sstv_shotRead((uint32_t) row * RD55_RXIMG_W * 2u, &v, 2);
    return v;
}

static int bad = 0;
static void check(bool ok, const char *what)
{
    printf("  %-58s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) bad++;
}

int main(void)
{
    struct { const char *name; uint16_t w, h; } modes[] = {
        {"Robot 36",   320, 240},
        {"Scottie 1",  320, 256},
        {"Martin M1",  320, 256},
        {"PD120",      640, 496},
        {"PD180",      640, 496},
    };
    memset(flash, 0x00, sizeof(flash));

    printf("-- whole pictures (2 pumps a row: the radio runs many more) --\n");
    for(unsigned i = 0; i < sizeof(modes) / sizeof(modes[0]); i++)
    {
        hdrWrites = 0; histPushes = 0;
        bool pd = (modes[i].w > 320);
        /* a PD mode has one sync for two rows: sure later */
        rows(modes[i].w, modes[i].h, modes[i].name, 0, modes[i].h, pd ? 6 : 3, 2, 0x1000);
        sstv_shotEnd(true);
        tail();
        sstv_shot_t s;
        bool ok = sstv_shotInfo(&s);
        char t[96];
        snprintf(t, sizeof(t), "%s %ux%u: kept, %u of %u rows, histo %d", modes[i].name,
                 modes[i].w, modes[i].h, ok ? (unsigned) s.rows : 0, ok ? s.h : 0, histPushes);
        check(ok && (s.rows == s.h) && (histPushes == 1) && (hdrWrites == 1), t);
        if(ok)
        {
            uint16_t step = pd ? 2 : 1;
            bool all = true;
            for(uint16_t r = 0; r < s.h; r++)
                if(px(r) != (uint16_t) (0x1000 + r * step)) { all = false; break; }
            check(all, "  every row read back is the row sent (the first too)");
            /* the reduced copy says the same as the picture */
            static sstv_pix_t a[SSTV_VIEW_W], b[SSTV_VIEW_W];
            sstv_shot_t f = s;
            f.thumb = false;
            bool same = s.thumb;
            for(uint16_t oy = 0; same && (oy < SSTV_VIEW_H); oy++)
                same = sstv_shotLine(&s, oy, a) && sstv_shotLine(&f, oy, b) &&
                       (memcmp(a, b, sizeof(a)) == 0);
            check(same, "  the reduced copy is there and matches it");
        }
    }

    printf("-- starts on noise after a picture: it must survive --\n");
    {
        sstv_shot_t before, after;
        sstv_shotInfo(&before);
        for(int k = 0; k < 5; k++)
        {
            /* a few rows, never sure, then the decoder gives up */
            rows(320, 240, "Robot 36", 0, 8, 0xFFFF, 3, 0x7000);
            sstv_shotEnd(false);
            tail();
        }
        /* and one the decoder does not even close */
        rows(320, 256, "Martin M1", 0, 5, 0xFFFF, 3, 0x7000);
        tail();
        bool ok = sstv_shotInfo(&after);
        check(ok && (strcmp(after.mode, before.mode) == 0) && (after.rows == before.rows),
              "the picture stored is still there");
        check(ok && (px(0) == 0x1000) && (px(100) == (uint16_t) (0x1000 + 200)),
              "its rows are untouched");
    }

    printf("-- a new picture replaces it --\n");
    {
        hdrWrites = 0; histPushes = 0;
        rows(320, 240, "Robot 36", 0, 240, 3, 2, 0x2000);
        sstv_shotEnd(true);
        tail();
        sstv_shot_t s;
        bool ok = sstv_shotInfo(&s);
        check(ok && (strcmp(s.mode, "Robot 36") == 0) && (s.rows == 240) && (px(0) == 0x2000) &&
              (px(239) == 0x2000 + 239), "Robot 36 stored whole over the PD180");
    }

    printf("-- a picture broken off --\n");
    {
        hdrWrites = 0; histPushes = 0;
        rows(320, 256, "Scottie 1", 0, 160, 3, 2, 0x3000);
        sstv_shotEnd(true);             /* signal lost at 62 % */
        tail();
        sstv_shot_t s;
        bool ok = sstv_shotInfo(&s);
        check(ok && (s.h == 256) && (s.rows == 160) && (histPushes == 1),
              "62 %: kept, 160 rows of 256");
        check(ok && (px(159) == 0x3000 + 159) && (px(160) == 0) && (px(255) == 0),
              "what lies below its last row reads black");

        hdrWrites = 0; histPushes = 0;
        rows(320, 256, "Scottie 1", 0, 50, 3, 2, 0x4000);
        sstv_shotEnd(true);             /* lost at 20 % */
        tail();
        check((hdrWrites == 0) && (histPushes == 0) && !sstv_shotInfo(NULL),
              "20 %: not kept (and the one before is gone: one room)");
    }

    printf("-- the pump late: 1 pass for 3 rows --\n");
    {
        hdrWrites = 0; histPushes = 0;
        for(uint16_t y = 0; y < 240; y++)
        {
            for(uint16_t x = 0; x < 320; x++) rowv[x] = (uint16_t) (0x5000 + y);
            sstv_shotRow(rowv, y, 320, 240, "Robot 36", y >= 3);
            if((y % 3) == 2) sstv_shotPump(UTC);
        }
        sstv_shotEnd(true);
        tail();
        sstv_shot_t s;
        bool ok = sstv_shotInfo(&s);
        char t[80];
        snprintf(t, sizeof(t), "still kept (%u rows of 240 reached the flash)",
                 ok ? (unsigned) s.rows : 0);
        check(ok, t);
    }

    printf(bad ? "FAILED\n" : "all good\n");
    return bad ? 1 : 0;
}
