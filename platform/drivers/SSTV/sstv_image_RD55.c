/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * See sstv_image_RD55.h.
 *
 * The logo is the table made by tools/sstv_logo.py: 4 grey levels, one byte
 * per run (level in bits 7..6, length - 1 in bits 5..0), row after row. It is
 * read in order, a row asked before the current one starts again from the top.
 *
 * The band: the callsign in the title font of the screens, twice its size,
 * white on blue, with an orange line under it.
 */
#include <string.h>
#include <stdbool.h>
#include "sstv_image_RD55.h"
#include "sstv_logo.h"
#include "protocols/DECODERS/sstv_tx.h"
#include "ui/ui_font.h"
#include "drivers/NVM/nvmem_RD55.h"
#include "core/crc.h"
#include <errno.h>

/*
 * Picture in the external flash: this header, then the data.
 * Format 0: the logo rows as in sstv_logo.h, under the band drawn here.
 * The header is written last: a write cut short leaves no valid picture.
 */
struct imgHeader
{
    uint8_t  magic[4];              /* "SIMG"                             */
    uint8_t  format;
    uint8_t  pad;
    uint16_t crc;                   /* of the data                        */
    uint32_t len;                   /* bytes of data                      */
    uint32_t pad2;
};

#define IMG_DATA sizeof(struct imgHeader)

static int8_t   flashState = -1;    /* -1 not looked at yet, 0 none, 1 valid */
static uint8_t  flashFmt   = 0;
static uint32_t flashLen   = 0;

/* picture being stored */
static struct imgHeader pend;
static uint32_t         pendAt  = 0;
static bool             pendOn  = false;

/* checksum of len bytes of the data area, as it is in the flash */
static bool dataCrc(uint32_t len, uint16_t *crc)
{
    uint16_t sum = 0;
    for(uint32_t o = 0; o < len; o += 64)
    {
        uint8_t  b[64 + 2];
        uint32_t n = (len - o > 64) ? 64 : len - o;
        if(rd55_imgRead(IMG_DATA + o, b + 2, n) < 0) return false;
        b[0] = (uint8_t) (sum >> 8);
        b[1] = (uint8_t) sum;
        sum  = crc_ccitt(b, n + 2);
    }
    *crc = sum;
    return true;
}

static bool lenOk(uint8_t format, uint32_t len)
{
    if((len == 0) || (len > RD55_IMG_SIZE - IMG_DATA)) return false;
    if(format == SSTVIMG_FMT_LOGO) return len <= 0xFFFF;
    return format == SSTVIMG_FMT_JPEG;
}

static bool flashCheck(void)
{
    /* The whole picture is read: about a second for a photo. It is done once
     * in the background after the start (sstvimg_prime); a caller that comes
     * meanwhile is told there is none yet rather than made to wait. */
    static volatile bool busy = false;
    if(busy) return false;
    busy = true;

    struct imgHeader h;
    uint16_t sum;
    bool ok = (rd55_imgRead(0, &h, sizeof(h)) >= 0) &&
              (memcmp(h.magic, "SIMG", 4) == 0) && lenOk(h.format, h.len) &&
              dataCrc(h.len, &sum) && (sum == h.crc);
    if(ok)
    {
        flashFmt = h.format;
        flashLen = h.len;
    }
    flashState = ok ? 1 : 0;
    busy = false;
    return ok;
}

void sstvimg_prime(void)
{
    if(flashState < 0) flashCheck();
}

bool sstvimg_stored(uint8_t *format, uint32_t *len)
{
    if(flashState < 0) flashCheck();
    if(flashState != 1) return false;
    if(format != NULL) *format = flashFmt;
    if(len != NULL)    *len    = flashLen;
    return true;
}

/* the logo of the band picture is read from the flash: only that format is
 * drawn for now */
bool sstvimg_inFlash(void)
{
    return sstvimg_stored(NULL, NULL) && (flashFmt == SSTVIMG_FMT_LOGO);
}

int sstvimg_storeBegin(uint8_t format, uint32_t len, uint16_t crc)
{
    pendOn = false;
    if(!lenOk(format, len)) return -4;

    flashState = 0;                     /* what was there is going away */
    int ret = rd55_imgBegin(IMG_DATA + len);
    if(ret < 0) return (ret == -EACCES) ? -1 : -2;

    memset(&pend, 0, sizeof(pend));
    memcpy(pend.magic, "SIMG", 4);
    pend.format = format;
    pend.len    = len;
    pend.crc    = crc;
    pendAt      = 0;
    pendOn      = true;
    return 0;
}

int sstvimg_storeData(uint32_t off, const uint8_t *data, uint32_t len)
{
    if(!pendOn || (off != pendAt) || (len == 0) || (len > pend.len - pendAt)) return -4;
    if(rd55_imgWrite(IMG_DATA + off, data, len) < 0)
    {
        pendOn = false;
        return -2;
    }
    pendAt += len;
    return 0;
}

int sstvimg_storeEnd(void)
{
    if(!pendOn || (pendAt != pend.len)) return -4;
    pendOn = false;

    uint16_t sum;
    if(!dataCrc(pend.len, &sum)) return -2;
    if(sum != pend.crc) return -3;
    if(rd55_imgWrite(0, &pend, sizeof(pend)) < 0) return -2;
    flashState = -1;
    return flashCheck() ? 0 : -2;
}

int sstvimg_install(void)
{
    // checksum of the logo of the firmware
    uint16_t sum = 0;
    for(uint32_t o = 0; o < sizeof(sstvLogo); o += 64)
    {
        uint8_t  b[64 + 2];
        uint32_t n = (sizeof(sstvLogo) - o > 64) ? 64 : sizeof(sstvLogo) - o;
        memcpy(b + 2, sstvLogo + o, n);
        b[0] = (uint8_t) (sum >> 8);
        b[1] = (uint8_t) sum;
        sum  = crc_ccitt(b, n + 2);
    }

    int ret = sstvimg_storeBegin(SSTVIMG_FMT_LOGO, sizeof(sstvLogo), sum);
    for(uint32_t o = 0; (ret == 0) && (o < sizeof(sstvLogo)); o += 64)
        ret = sstvimg_storeData(o, sstvLogo + o, (sizeof(sstvLogo) - o > 64) ? 64 : sizeof(sstvLogo) - o);
    if(ret == 0) ret = sstvimg_storeEnd();
    return (ret == -3) ? -2 : ret;
}

#define TEXT_TOP   5            /* first row of the text, 2 x 23 rows       */
#define LINE_TOP   50           /* orange line, down to the logo area        */

static const uint8_t bandRgb[3] = {   0,  56, 150 };
static const uint8_t lineRgb[3] = { 255, 130,   0 };

static sstvimg_t txImg;                 /* reading of the transmitter */

/* ------------------------------------------------------------- JPEG ---- */

static int jpgRead(void *ctx, uint32_t off, uint8_t *buf, uint32_t len)
{
    (void) ctx;
    return rd55_imgRead(IMG_DATA + off, buf, len);
}

static bool jpgStart(sstvimg_t *c)
{
    c->stripAt = -1;
    c->aheadAt = -1;
    return jpgd_open(c->jpg, jpgRead, NULL, c->jpgLen, c->scale, SSTV_WMAX, SSTV_HMAX) == 0;
}

static uint8_t clamp8(int32_t v)
{
    return (uint8_t) ((v < 0) ? 0 : (v > 255) ? 255 : v);
}

/* strip of the decoder that holds output row y of the picture seen at w x h
 * (the crop and scale of jpgRow, kept in step with it) */
static int16_t jpgWant(sstvimg_t *c, uint16_t y, uint16_t w, uint16_t h)
{
    jpgd_t  *d  = c->jpg;
    uint32_t ow = jpgd_outWidth(d), oh = jpgd_outHeight(d);
    uint32_t ch = oh;
    if(ow * h <= oh * w) ch = (ow * h) / w;
    if(ch == 0) ch = 1;
    uint32_t y0 = (oh - ch) / 2;
    uint32_t sy = y0 + ((uint32_t) y * ch) / h;
    return (int16_t) (sy / jpgd_stripRows(d));
}

/* decode ahead toward output row y, SSTVIMG_PF_MCU MCUs of a strip at a time:
 * the idle moments of the transmission pay the JPEG cost so the fill of the
 * next line does not come late (a late audio block is dropped = a stripe on
 * the picture sent, user 2026-12-05). A whole strip in one go took up to
 * 180 ms on the RM-08 -- over the 75 ms of a block, stripes again
 * (2026-12-07). True while there is more to decode for that row. */
#define SSTVIMG_PF_MCU 4

bool sstvimg_prefetchRow(uint16_t y, uint16_t w, uint16_t h)
{
    sstvimg_t *c = &txImg;
    if((c->jpg == NULL) || c->jpgBad || (h == 0)) return false;
    if((w != SSTV_W / 2) && (w != SSTV_W) && (w != SSTV_WMAX)) return false;

    int16_t want = jpgWant(c, y, w, h);

    if(c->ahead != NULL)
    {
        /* two buffers: the strip after the one in use is decoded into
         * `ahead` a few MCUs at a time; it takes over once the rows asked
         * have gone past the one in use */
        if((c->aheadAt == c->stripAt + 1) && (c->stripAt < want))
        {
            uint8_t *t = c->strip;
            c->strip   = c->ahead;
            c->ahead   = t;
            c->stripAt = c->aheadAt;
            c->aheadAt = -1;
        }
        if((c->aheadAt != c->stripAt + 1) && (c->jpg->mcuY < c->jpg->mcuH))
        {
            uint16_t rows = jpgd_stripRows(c->jpg);
            uint16_t ys   = jpgd_yStride(c->jpg), cs = jpgd_cStride(c->jpg);
            uint8_t *yp   = c->ahead;
            uint8_t *bp   = yp + (uint32_t) ys * rows;
            uint8_t *rp   = bp + (uint32_t) cs * jpgd_cRows(c->jpg);
            int r = jpgd_stripPart(c->jpg, yp, bp, rp, SSTVIMG_PF_MCU);
            if(r == 2) return true;
            if(r != 0)
            {
                c->jpgBad = true;
                return false;
            }
            c->aheadAt = (int16_t) (c->stripAt + 1);
        }
        return (c->stripAt < want);
    }

    if(c->stripAt >= want) return false;

    uint16_t rows = jpgd_stripRows(c->jpg);
    uint16_t ys   = jpgd_yStride(c->jpg), cs = jpgd_cStride(c->jpg);
    uint8_t *yp   = c->strip;
    uint8_t *bp   = yp + (uint32_t) ys * rows;
    uint8_t *rp   = bp + (uint32_t) cs * jpgd_cRows(c->jpg);
    int r = jpgd_stripPart(c->jpg, yp, bp, rp, SSTVIMG_PF_MCU);
    if(r == 2) return true;         /* the rest of the strip at the next call */
    if(r != 0)
    {
        c->jpgBad = true;           /* jpgRow will start again from the top */
        return false;
    }
    c->stripAt++;
    return c->stripAt < want;
}

/* row y of the JPEG seen at w x h: the middle of the picture that has the
 * shape of w x h, so that nothing is stretched */
static void jpgRow(sstvimg_t *c, uint16_t y, uint16_t w, uint16_t h,
                   uint8_t *r, uint8_t *g, uint8_t *b)
{
    jpgd_t  *d  = c->jpg;
    uint32_t ow = jpgd_outWidth(d), oh = jpgd_outHeight(d);
    uint32_t cw = ow, ch = oh;
    if(ow * h > oh * w) cw = (oh * w) / h;      /* wider than wanted: sides cut  */
    else                ch = (ow * h) / w;      /* taller: top and bottom cut    */
    if(cw == 0) cw = 1;
    if(ch == 0) ch = 1;
    uint32_t x0 = (ow - cw) / 2, y0 = (oh - ch) / 2;
    uint32_t sy = y0 + ((uint32_t) y * ch) / h;

    uint16_t rows = jpgd_stripRows(d);
    int16_t  want = (int16_t) (sy / rows);
    /* a strip begun ahead has written over the start of the one in the
     * buffer: that one is gone (the transmitter only asks forward) */
    bool partWant = (c->ahead == NULL) && (want == c->stripAt) && (d->mcuX != 0);
    if(c->jpgBad || (want < c->stripAt) || partWant)
    {
        // going back, or a first error: again from the top of the file
        c->jpgBad = !jpgStart(c);
    }
    uint16_t ys = jpgd_yStride(d), cs = jpgd_cStride(d);
    if(c->ahead != NULL)
    {
        /* two buffers: the strip ahead, finished here if it is not yet */
        while(!c->jpgBad && (c->stripAt < want))
        {
            if(c->aheadAt != c->stripAt + 1)
            {
                uint8_t *ay = c->ahead, *ab = ay + (uint32_t) ys * rows;
                uint8_t *ar = ab + (uint32_t) cs * jpgd_cRows(d);
                if(jpgd_strip(d, ay, ab, ar) != 0) { c->jpgBad = true; break; }
                c->aheadAt = (int16_t) (c->stripAt + 1);
            }
            uint8_t *t = c->strip;
            c->strip   = c->ahead;
            c->ahead   = t;
            c->stripAt = c->aheadAt;
            c->aheadAt = -1;
        }
    }
    uint8_t *yp = c->strip, *bp = yp + (uint32_t) ys * rows, *rp = bp + (uint32_t) cs * jpgd_cRows(d);
    while(!c->jpgBad && (c->stripAt < want))
    {
        if(jpgd_strip(d, yp, bp, rp) != 0) c->jpgBad = true;
        else c->stripAt++;
    }
    if(c->jpgBad)
    {
        memset(r, 128, w);
        memset(g, 128, w);
        memset(b, 128, w);
        return;
    }

    uint32_t j    = sy - (uint32_t) want * rows;
    uint32_t step = (cw << 16) / w;
    bool     mean = (cw >= 2u * w);             /* shrinking: two points into one */
    bool     grey = (d->ncomp != 3);
    const uint8_t *yl = yp + j * ys;
    const uint8_t *bl = bp + (j / d->vs) * cs;
    const uint8_t *rl = rp + (j / d->vs) * cs;
    for(uint16_t x = 0; x < w; x++)
    {
        uint32_t sx = x0 + (((uint32_t) x * step) >> 16);
        int32_t  Y  = mean ? ((yl[sx] + yl[sx + 1] + 1) >> 1) : yl[sx];
        if(grey)
        {
            r[x] = g[x] = b[x] = (uint8_t) Y;
            continue;
        }
        int32_t cb = bl[sx / d->hs] - 128, cr = rl[sx / d->hs] - 128;
        r[x] = clamp8(Y + ((359 * cr) >> 8));
        g[x] = clamp8(Y - ((88 * cb + 183 * cr) >> 8));
        b[x] = clamp8(Y + ((454 * cb) >> 8));
    }
}

/* ------------------------------------------------------------- logo ---- */

void sstvimg_open(sstvimg_t *c, const char *t, bool band, void *mem, uint32_t memSize,
                  uint16_t outWidth)
{
    // the title font has capitals, digits and signs only
    size_t n = 0;
    for(; (t[n] != '\0') && (n < sizeof(c->text) - 1); n++)
    {
        char ch = t[n];
        if((ch >= 'a') && (ch <= 'z')) ch = (char) (ch - 'a' + 'A');
        c->text[n] = ((ch >= 32) && (ch <= 90)) ? ch : ' ';
    }
    c->text[n] = '\0';
    if(n == 0) strcpy(c->text, "RD-55");

    uint16_t tw = aa_width(AA_TITLE, c->text);
    c->textX   = (tw < SSTV_W / 2) ? (uint16_t) ((SSTV_W / 2 - tw) / 2) : 0;
    c->band    = band;
    c->logoPos = 0;
    c->logoRow = 0;
    c->flash   = sstvimg_inFlash();
    c->logoLen = c->flash ? (uint16_t) flashLen : (uint16_t) sizeof(sstvLogo);
    c->bufLen  = 0;
    c->jpg     = NULL;
    c->ahead   = NULL;
    c->aheadAt = -1;
    c->jpgBad  = false;

    // a JPEG picture, when there is one and the memory to decode it
    uint8_t  fmt = 0;
    uint32_t len = 0;
    if(!sstvimg_stored(&fmt, &len) || (fmt != SSTVIMG_FMT_JPEG)) return;
    if((mem == NULL) || (memSize < sizeof(jpgd_t))) return;

    c->jpg    = (jpgd_t *) mem;
    c->strip  = (uint8_t *) mem + sizeof(jpgd_t);
    c->jpgLen = len;
    c->scale  = 0;
    bool ok = jpgStart(c);
    if(ok)
    {
        // as small as the rows asked allow
        uint16_t fw = c->jpg->width;
        while((c->scale < 3) && ((fw >> (c->scale + 1)) >= outWidth)) c->scale++;
        ok = jpgStart(c) && ((sizeof(jpgd_t) + jpgd_stripBytes(c->jpg)) <= memSize);
    }
    if(!ok) c->jpg = NULL;              /* the logo instead */
    else
    {
        /* a second strip when it fits (strips are 4-aligned: 16 x n rows) */
        uint32_t sb = (jpgd_stripBytes(c->jpg) + 3u) & ~3u;
        c->ahead = ((sizeof(jpgd_t) + 2u * sb) <= memSize) ? c->strip + sb : NULL;
    }
}

void sstvimg_begin(const char *t, bool band, void *mem, uint32_t memSize, uint16_t outWidth)
{
    sstvimg_open(&txImg, t, band, mem, memSize, outWidth);
}

void sstvimg_row(uint16_t y, uint16_t w, uint16_t h, uint8_t *r, uint8_t *g, uint8_t *b)
{
    sstvimg_rowOf(&txImg, y, w, h, r, g, b);
}

/* next byte of the logo: from the flash through a small read-ahead, or from
 * the firmware. A read error gives white. */
static uint8_t logoByte(sstvimg_t *c)
{
    uint16_t at = c->logoPos++;
    if(!c->flash) return sstvLogo[at];

    if((c->bufLen == 0) || (at < c->bufAt) || (at >= c->bufAt + c->bufLen))
    {
        uint16_t n = (uint16_t) (c->logoLen - at);
        if(n > sizeof(c->buf)) n = sizeof(c->buf);
        if(rd55_imgRead(IMG_DATA + at, c->buf, n) < 0) memset(c->buf, 0xFF, n);
        c->bufAt  = at;
        c->bufLen = (uint8_t) n;
    }
    return c->buf[at - c->bufAt];
}

/*
 * Row of the logo table, written straight at w points across (160, 320 or
 * 640) in the three colours: no working row, the stack of the calling thread
 * is small. At 160 two points make one, at 640 each point is written twice.
 */
static void logoRowOut(sstvimg_t *c, uint16_t row, uint16_t w, uint8_t *r, uint8_t *g, uint8_t *b)
{
    if(row < c->logoRow) { c->logoPos = 0; c->logoRow = 0; }

    // rows in between are skipped, the wanted one is written
    for(;;)
    {
        bool     out  = (c->logoRow == row);
        uint16_t x    = 0;
        uint8_t  held = 255;
        while(x < SSTV_W)
        {
            uint8_t  grey = 255;                    /* table too short: white */
            uint16_t n    = (uint16_t) (SSTV_W - x);
            if(c->logoPos < c->logoLen)
            {
                uint8_t v = logoByte(c);
                grey = (uint8_t) ((v >> 6) * 85);
                n    = (uint16_t) ((v & 0x3F) + 1);
                if(x + n > SSTV_W) n = (uint16_t) (SSTV_W - x);
            }
            if(out)
            {
                if(w == SSTV_W)
                {
                    memset(r + x, grey, n);
                }
                else if(w > SSTV_W)
                {
                    memset(r + 2 * x, grey, 2 * n);
                }
                else
                {
                    for(uint16_t i = x; i < x + n; i++)
                    {
                        if((i & 1) == 0) held = grey;
                        else r[i / 2] = (uint8_t) ((held + grey + 1) >> 1);
                    }
                }
            }
            x = (uint16_t) (x + n);
        }
        c->logoRow++;
        if(out)
        {
            memcpy(g, r, w);
            memcpy(b, r, w);
            return;
        }
    }
}

/* row ly (0..TEXT..LINE..SSTV_LOGO_TOP) of the band, at w points across */
static void bandRow(sstvimg_t *c, uint16_t ly, uint16_t w, uint8_t *r, uint8_t *g, uint8_t *b)
{
    const uint8_t *bg = (ly >= LINE_TOP) ? lineRgb : bandRgb;
    memset(r, bg[0], w);
    memset(b, bg[2], w);
    if((ly < TEXT_TOP) || (ly >= LINE_TOP))
    {
        memset(g, bg[1], w);
        return;
    }

    /*
     * One row of the text, drawn at half the size of the 320 point picture.
     * Its coverage is put in the start of g[] (160 entries, the rows are at
     * least that long) and replaced by the colour from the right end: the
     * entry a point needs is never one already overwritten.
     */
    memset(g, 0, SSTV_W / 2);
    aa_rowAlpha(AA_TITLE, c->text, (int16_t) c->textX, (int16_t) ((ly - TEXT_TOP) / 2), g, SSTV_W / 2);
    for(int16_t x = (int16_t) (w - 1); x >= 0; x--)
    {
        uint16_t k = g[((uint32_t) x * (SSTV_W / 2)) / w];
        r[x] = (uint8_t) (bg[0] + ((255 - bg[0]) * k) / 15);
        g[x] = (uint8_t) (bg[1] + ((255 - bg[1]) * k) / 15);
        b[x] = (uint8_t) (bg[2] + ((255 - bg[2]) * k) / 15);
    }
}

void sstvimg_rowOf(sstvimg_t *c, uint16_t y, uint16_t w, uint16_t h,
                   uint8_t *r, uint8_t *g, uint8_t *b)
{
    // the sizes the transmitter and the screen use
    if((h == 0) || ((w != SSTV_W / 2) && (w != SSTV_W) && (w != SSTV_WMAX))) return;

    /*
     * Row of the 320 x 256 layout this row stands for: it places the band,
     * and the logo. The logo picture is 320 x 256; at the shape of PD120
     * (640 x 496) its rows 4 to 251 are shown, nothing is squeezed.
     */
    bool     pd = ((uint32_t) w * SSTV_H != (uint32_t) h * SSTV_W);
    uint16_t ly = (c->jpg != NULL) ? (uint16_t) (((uint32_t) y * SSTV_H) / h)
                : pd ? (uint16_t) (4 + ((uint32_t) y * (SSTV_H - 8)) / h)
                     : (uint16_t) (((uint32_t) y * SSTV_H) / h);
    if(ly >= SSTV_H) ly = SSTV_H - 1;

    if(c->band && (ly < SSTV_LOGO_TOP))
    {
        bandRow(c, ly, w, r, g, b);
        return;
    }
    if(c->jpg != NULL)
    {
        jpgRow(c, y, w, h, r, g, b);
        return;
    }
    if(ly < SSTV_LOGO_TOP)              /* no band: white above the logo */
    {
        memset(r, 255, w);
        memset(g, 255, w);
        memset(b, 255, w);
        return;
    }

    uint16_t row = (uint16_t) (ly - SSTV_LOGO_TOP);
    if(row >= SSTV_LOGO_ROWS) row = SSTV_LOGO_ROWS - 1;
    logoRowOut(c, row, w, r, g, b);
}
