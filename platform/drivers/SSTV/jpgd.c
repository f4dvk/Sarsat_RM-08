/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * See jpgd.h.
 */
#include <string.h>
#include "jpgd.h"

#if defined(PLATFORM_RD55)
#pragma GCC optimize("O2")
#endif

static const uint8_t zigzag[64] =
{
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
};

/* ------------------------------------------------------------- stream -- */

static int fetch(jpgd_t *d)
{
    if(d->bufI < d->bufN) return d->buf[d->bufI++];
    if(d->pos >= d->len) return -1;
    uint32_t n = d->len - d->pos;
    if(n > sizeof(d->buf)) n = sizeof(d->buf);
    if(d->read(d->ctx, d->pos, d->buf, n) != 0) return -1;
    d->pos += n;
    d->bufN = (uint8_t) n;
    d->bufI = 1;
    return d->buf[0];
}

static int get16(jpgd_t *d)
{
    int a = fetch(d), b = fetch(d);
    return ((a < 0) || (b < 0)) ? -1 : ((a << 8) | b);
}

static bool skip(jpgd_t *d, int n)
{
    while(n-- > 0) if(fetch(d) < 0) return false;
    return true;
}

/* entropy data: bytes into the reservoir, FF 00 is a data byte FF, any other
 * FF xx is a marker and ends the data (zeros are fed from there on) */
static void fill(jpgd_t *d)
{
    while(d->nbits <= 24)
    {
        int c = 0;
        if(!d->marker)
        {
            c = fetch(d);
            if(c < 0) { d->marker = true; c = 0; }
            else if(c == 0xFF)
            {
                int m = fetch(d);
                while(m == 0xFF) m = fetch(d);
                if(m != 0)
                {
                    d->marker = true;       /* RSTn or EOI: handled by the caller */
                    c = 0;
                }
            }
        }
        d->bits  |= (uint32_t) c << (24 - d->nbits);
        d->nbits  = (uint8_t) (d->nbits + 8);
    }
}

static int getBits(jpgd_t *d, uint8_t n)
{
    if(n == 0) return 0;
    if(d->nbits < n) fill(d);
    int v = (int) (d->bits >> (32 - n));
    d->bits <<= n;
    d->nbits  = (uint8_t) (d->nbits - n);
    return v;
}

static int huff(jpgd_t *d, const jpgd_huff_t *h, const uint8_t *sym)
{
    if(d->nbits < 16) fill(d);
    uint32_t code = 0;
    for(uint8_t l = 1; l <= 16; l++)
    {
        code = (code << 1) | (d->bits >> 31);
        d->bits <<= 1;
        d->nbits--;
        if((h->count[l] != 0) && (code >= h->first[l]) && (code - h->first[l] < h->count[l]))
            return sym[h->index[l] + (code - h->first[l])];
    }
    return -1;
}

/* value of n received bits, as the standard extends them */
static int extend(int v, uint8_t n)
{
    return (v < (1 << (n - 1))) ? v - (1 << n) + 1 : v;
}

/* ------------------------------------------------------------ headers -- */

static bool readDqt(jpgd_t *d, int len)
{
    while(len > 0)
    {
        int pq = fetch(d);
        if((pq < 0) || ((pq >> 4) != 0) || ((pq & 15) > 1)) return false;   /* 8 bit tables 0 and 1 */
        for(int i = 0; i < 64; i++)
        {
            int v = fetch(d);
            if(v < 0) return false;
            d->qt[pq & 15][zigzag[i]] = (uint8_t) v;
        }
        len -= 65;
    }
    return len == 0;
}

static bool readDht(jpgd_t *d, int len)
{
    while(len > 0)
    {
        int tc = fetch(d);
        if((tc < 0) || ((tc >> 4) > 1) || ((tc & 15) > 1)) return false;
        bool         isAc = (tc >> 4) != 0;
        jpgd_huff_t *h    = isAc ? &d->ac[tc & 15] : &d->dc[tc & 15];
        uint8_t     *sym  = isAc ? d->acSym[tc & 15] : d->dcSym[tc & 15];
        uint16_t     max  = isAc ? 162 : 16;

        uint16_t total = 0, code = 0;
        h->count[0] = 0;
        for(int l = 1; l <= 16; l++)
        {
            int c = fetch(d);
            if(c < 0) return false;
            h->count[l] = (uint8_t) c;
            h->first[l] = code;
            h->index[l] = (uint8_t) total;
            total = (uint16_t) (total + c);
            code  = (uint16_t) ((code + c) << 1);
        }
        if(total > max) return false;
        for(uint16_t i = 0; i < total; i++)
        {
            int c = fetch(d);
            if(c < 0) return false;
            sym[i] = (uint8_t) c;
        }
        len -= 17 + total;
    }
    return len == 0;
}

int jpgd_open(jpgd_t *d, jpgd_read_fn read, void *ctx, uint32_t len, uint8_t scale,
              uint16_t maxWidth, uint16_t maxHeight)
{
    memset(d, 0, sizeof(*d));
    d->read  = read;
    d->ctx   = ctx;
    d->len   = len;
    d->scale = (scale > 3) ? 3 : scale;

    if(get16(d) != 0xFFD8) return -1;
    bool frame = false;
    for(;;)
    {
        int m = get16(d);
        while((m >= 0) && ((m & 0xFF) == 0xFF)) m = 0xFF00 | fetch(d);  /* fill bytes */
        if((m < 0) || ((m >> 8) != 0xFF)) return -1;
        m &= 0xFF;
        int n = get16(d);
        if(n < 2) return -1;
        n -= 2;

        if(m == 0xDB)
        {
            if(!readDqt(d, n)) return -2;
        }
        else if(m == 0xC4)
        {
            if(!readDht(d, n)) return -2;
        }
        else if(m == 0xDD)
        {
            if(n != 2) return -1;
            d->restart = (uint16_t) get16(d);
        }
        else if((m == 0xC0) || (m == 0xC1))
        {
            // baseline frame: 8 bits, 1 or 3 components
            if(fetch(d) != 8) return -2;
            int h = get16(d), w = get16(d), nc = fetch(d);
            if((h <= 0) || (w <= 0) || ((nc != 1) && (nc != 3)) || (n != 6 + 3 * nc)) return -2;
            d->width  = (uint16_t) w;
            d->height = (uint16_t) h;
            d->ncomp  = (uint8_t) nc;
            for(int i = 0; i < nc; i++)
            {
                int id = fetch(d), hv = fetch(d), tq = fetch(d);
                if((id < 0) || (hv < 0) || (tq < 0) || (tq > 1)) return -2;
                d->qsel[i] = (uint8_t) tq;
                if(i == 0)
                {
                    d->hs = (uint8_t) (hv >> 4);
                    d->vs = (uint8_t) (hv & 15);
                    if((d->hs < 1) || (d->hs > 2) || (d->vs < 1) || (d->vs > 2)) return -2;
                }
                else if(hv != 0x11) return -2;      /* colour: one block per MCU */
            }
            if(nc == 1) { d->hs = 1; d->vs = 1; }
            frame = true;
        }
        else if((m >= 0xC2) && (m <= 0xCF) && (m != 0xC8) && (m != 0xCC))
            return -2;                              /* progressive, lossless, arithmetic */
        else if(m == 0xDA)
        {
            if(!frame) return -1;
            int ns = fetch(d);
            if((ns != d->ncomp) || (n != 4 + 2 * ns)) return -2;
            for(int i = 0; i < ns; i++)
            {
                int id = fetch(d), t = fetch(d);
                if((id < 0) || (t < 0) || ((t >> 4) > 1) || ((t & 15) > 1)) return -2;
                d->dcsel[i] = (uint8_t) (t >> 4);
                d->acsel[i] = (uint8_t) (t & 15);
            }
            if(!skip(d, 3)) return -1;
            break;
        }
        else if(!skip(d, n)) return -1;
    }

    if((d->width > maxWidth) || (d->height > maxHeight)) return -3;
    d->mcuW    = (uint16_t) ((d->width  + 8 * d->hs - 1) / (8 * d->hs));
    d->mcuH    = (uint16_t) ((d->height + 8 * d->vs - 1) / (8 * d->vs));
    d->rstLeft = d->restart;
    return 0;
}

uint16_t jpgd_outWidth(const jpgd_t *d)  { return (uint16_t) ((d->width  + (1u << d->scale) - 1) >> d->scale); }
uint16_t jpgd_outHeight(const jpgd_t *d) { return (uint16_t) ((d->height + (1u << d->scale) - 1) >> d->scale); }
uint16_t jpgd_stripRows(const jpgd_t *d) { return (uint16_t) ((8u * d->vs) >> d->scale); }
uint16_t jpgd_yStride(const jpgd_t *d)   { return (uint16_t) ((d->mcuW * 8u * d->hs) >> d->scale); }
uint16_t jpgd_cStride(const jpgd_t *d)   { return (uint16_t) ((d->mcuW * 8u) >> d->scale); }
uint16_t jpgd_cRows(const jpgd_t *d)     { return (uint16_t) (8u >> d->scale); }

uint32_t jpgd_stripBytes(const jpgd_t *d)
{
    uint32_t n = (uint32_t) jpgd_yStride(d) * jpgd_stripRows(d);
    if(d->ncomp == 3) n += 2u * jpgd_cStride(d) * jpgd_cRows(d);
    return n;
}

/* -------------------------------------------------------------- blocks -- */

#define F(x)  ((int32_t) ((x) * 4096 + 0.5))

/* one pass of the inverse transform, from the usual integer form */
#define IDCT_1D(s0, s1, s2, s3, s4, s5, s6, s7)                         \
    int32_t t0, t1, t2, t3, p1, p2, p3, p4, p5, x0, x1, x2, x3;        \
    p2 = s2; p3 = s6;                                                   \
    p1 = (p2 + p3) * F(0.5411961f);                                     \
    t2 = p1 + p3 * F(-1.847759065f);                                    \
    t3 = p1 + p2 * F(0.765366865f);                                     \
    p2 = s0; p3 = s4;                                                   \
    t0 = (p2 + p3) * 4096;                                              \
    t1 = (p2 - p3) * 4096;                                              \
    x0 = t0 + t3; x3 = t0 - t3; x1 = t1 + t2; x2 = t1 - t2;            \
    t0 = s7; t1 = s5; t2 = s3; t3 = s1;                                 \
    p3 = t0 + t2; p4 = t1 + t3; p1 = t0 + t3; p2 = t1 + t2;            \
    p5 = (p3 + p4) * F(1.175875602f);                                   \
    t0 = t0 * F(0.298631336f);                                          \
    t1 = t1 * F(2.053119869f);                                          \
    t2 = t2 * F(3.072711026f);                                          \
    t3 = t3 * F(1.501321110f);                                          \
    p1 = p5 + p1 * F(-0.899976223f);                                    \
    p2 = p5 + p2 * F(-2.562915447f);                                    \
    p3 = p3 * F(-1.961570560f);                                         \
    p4 = p4 * F(-0.390180644f);                                         \
    t3 += p1 + p4; t2 += p2 + p3; t1 += p2 + p4; t0 += p1 + p3;

static uint8_t clamp(int32_t v)
{
    return (uint8_t) ((v < 0) ? 0 : (v > 255) ? 255 : v);
}

/* coefficients (already multiplied by the table) to 8 x 8 points */
static void idct(int16_t *c, uint8_t *out)
{
    int32_t tmp[64];
    for(int i = 0; i < 8; i++)
    {
        int16_t *s = c + i;
        int32_t *v = tmp + i;
        if((s[8] | s[16] | s[24] | s[32] | s[40] | s[48] | s[56]) == 0)
        {
            int32_t dc = s[0] * 4;
            v[0] = v[8] = v[16] = v[24] = v[32] = v[40] = v[48] = v[56] = dc;
            continue;
        }
        IDCT_1D(s[0], s[8], s[16], s[24], s[32], s[40], s[48], s[56])
        x0 += 512; x1 += 512; x2 += 512; x3 += 512;
        v[0]  = (x0 + t3) >> 10; v[56] = (x0 - t3) >> 10;
        v[8]  = (x1 + t2) >> 10; v[48] = (x1 - t2) >> 10;
        v[16] = (x2 + t1) >> 10; v[40] = (x2 - t1) >> 10;
        v[24] = (x3 + t0) >> 10; v[32] = (x3 - t0) >> 10;
    }
    for(int i = 0; i < 8; i++)
    {
        int32_t *v = tmp + 8 * i;
        uint8_t *o = out + 8 * i;
        IDCT_1D(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7])
        x0 += 65536 + (128 << 17); x1 += 65536 + (128 << 17);
        x2 += 65536 + (128 << 17); x3 += 65536 + (128 << 17);
        o[0] = clamp((x0 + t3) >> 17); o[7] = clamp((x0 - t3) >> 17);
        o[1] = clamp((x1 + t2) >> 17); o[6] = clamp((x1 - t2) >> 17);
        o[2] = clamp((x2 + t1) >> 17); o[5] = clamp((x2 - t1) >> 17);
        o[3] = clamp((x3 + t0) >> 17); o[4] = clamp((x3 - t0) >> 17);
    }
}

/* one block of component comp, written at dst (stride given), at the scale
 * of the decoder: each output point is the mean of the points it covers */
static bool block(jpgd_t *d, uint8_t comp, uint8_t *dst, uint16_t stride)
{
    int16_t c[64];
    memset(c, 0, sizeof(c));
    const uint8_t *q = d->qt[d->qsel[comp]];

    int t = huff(d, &d->dc[d->dcsel[comp]], d->dcSym[d->dcsel[comp]]);
    if((t < 0) || (t > 11)) return false;
    int diff = (t != 0) ? extend(getBits(d, (uint8_t) t), (uint8_t) t) : 0;
    d->pred[comp] = (int16_t) (d->pred[comp] + diff);
    c[0] = (int16_t) (d->pred[comp] * q[0]);

    const jpgd_huff_t *ha  = &d->ac[d->acsel[comp]];
    const uint8_t     *sym = d->acSym[d->acsel[comp]];
    bool onlyDc = true;
    for(int k = 1; k < 64; )
    {
        int rs = huff(d, ha, sym);
        if(rs < 0) return false;
        int r = rs >> 4, s = rs & 15;
        if(s == 0)
        {
            if(r != 15) break;          /* end of block */
            k += 16;
            continue;
        }
        k += r;
        if(k > 63) return false;
        uint8_t z = zigzag[k++];
        c[z] = (int16_t) (extend(getBits(d, (uint8_t) s), (uint8_t) s) * q[z]);
        onlyDc = false;
    }

    uint8_t n = (uint8_t) (8u >> d->scale);         /* output points across the block */
    if(onlyDc || (d->scale == 3))
    {
        // flat block, or one point per block: the mean is the DC term
        uint8_t v = clamp(((c[0] + 4) >> 3) + 128);
        for(uint8_t y = 0; y < n; y++) memset(dst + y * stride, v, n);
        return true;
    }

    uint8_t px[64];
    idct(c, px);
    if(d->scale == 0)
    {
        for(uint8_t y = 0; y < 8; y++) memcpy(dst + y * stride, px + 8 * y, 8);
        return true;
    }
    uint8_t k = (uint8_t) (1u << d->scale);         /* points averaged in each direction */
    for(uint8_t y = 0; y < n; y++)
        for(uint8_t x = 0; x < n; x++)
        {
            uint16_t sum = 0;
            for(uint8_t j = 0; j < k; j++)
                for(uint8_t i = 0; i < k; i++) sum = (uint16_t) (sum + px[8 * (y * k + j) + x * k + i]);
            dst[y * stride + x] = (uint8_t) ((sum + (k * k) / 2) >> (2 * d->scale));
        }
    return true;
}

int jpgd_stripPart(jpgd_t *d, uint8_t *y, uint8_t *cb, uint8_t *cr, uint16_t maxMcu)
{
    if(d->mcuY >= d->mcuH) return 1;

    uint8_t  n       = (uint8_t) (8u >> d->scale);
    uint16_t yStride = jpgd_yStride(d), cStride = jpgd_cStride(d);

    uint16_t mx = d->mcuX;
    for(uint16_t done = 0; (mx < d->mcuW) && (done < maxMcu); mx++, done++)
    {
        if(d->restart != 0)
        {
            if(d->rstLeft == 0)
            {
                // restart marker: the bits left are padding, predictions start again
                if(!d->marker) return -1;
                d->marker  = false;
                d->bits    = 0;
                d->nbits   = 0;
                d->pred[0] = d->pred[1] = d->pred[2] = 0;
                d->rstLeft = d->restart;
            }
            d->rstLeft--;
        }

        for(uint8_t by = 0; by < d->vs; by++)
            for(uint8_t bx = 0; bx < d->hs; bx++)
                if(!block(d, 0, y + (uint32_t) by * n * yStride + (mx * d->hs + bx) * n, yStride))
                    return -1;
        if(d->ncomp == 3)
        {
            if(!block(d, 1, cb + mx * n, cStride)) return -1;
            if(!block(d, 2, cr + mx * n, cStride)) return -1;
        }
    }
    if(mx < d->mcuW)
    {
        d->mcuX = mx;                   /* the rest of the strip next time */
        return 2;
    }
    d->mcuX = 0;
    d->mcuY++;
    return 0;
}

int jpgd_strip(jpgd_t *d, uint8_t *y, uint8_t *cb, uint8_t *cr)
{
    return jpgd_stripPart(d, y, cb, cr, 0xFFFFu);
}
