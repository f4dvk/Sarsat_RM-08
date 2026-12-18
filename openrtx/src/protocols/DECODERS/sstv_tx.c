/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sstv_tx.c -- see sstv_tx.h.
 *
 * One tone whose frequency follows the picture: 1200 Hz for the sync pulses,
 * 1500 Hz (black) to 2300 Hz (white) for the points. The tone comes from a
 * phase accumulator, so it never jumps in phase; the end of every tone is
 * kept as a running time in 1/2^24 of a sample, so the points do not all last
 * a whole number of samples but the lines keep their exact length (a picture
 * that leans otherwise).
 */
#include "protocols/DECODERS/sstv_tx.h"
#include <string.h>

/* working rows: four components to send, then one picture row in R, G, B */
#define COMP(t, c) ((t)->work + (c) * SSTV_WMAX)
#define TMP(t, c)  ((t)->work + (4 + (c)) * SSTV_WMAX)

/* P_SCAN2 and P_TONE2: what the odd lines send in their place (Robot 36) */
enum { P_END = 0, P_TONE, P_SCAN, P_SCAN2, P_TONE2 };

typedef struct
{
    uint8_t  kind;
    uint8_t  comp;      /* P_SCAN: component sent; P_SCAN2: on the even lines,
                           the odd ones send comp2                        */
    uint16_t hz;        /* P_TONE; P_TONE2: on the even lines             */
    uint32_t ns;        /* P_TONE: duration; scans: one point, 0 = the
                           point of the mode                              */
    uint8_t  comp2;     /* P_SCAN2: component of the odd lines            */
    uint16_t hz2;       /* P_TONE2: tone of the odd lines                 */
}
part_t;

/* Scottie 1: green, blue, then the sync pulse in front of the red */
static const part_t lineScottie[] =
{
    {P_TONE, 0, 1500, 1500000, 0, 0}, {P_SCAN, 1, 0, 0, 0, 0},
    {P_TONE, 0, 1500, 1500000, 0, 0}, {P_SCAN, 2, 0, 0, 0, 0},
    {P_TONE, 0, 1200, 9000000, 0, 0}, {P_TONE, 0, 1500, 1500000, 0, 0}, {P_SCAN, 0, 0, 0, 0, 0},
    {P_END, 0, 0, 0, 0, 0}
};
/* Martin 1: sync, then green, blue, red */
static const part_t lineMartin[] =
{
    {P_TONE, 0, 1200, 4862000, 0, 0}, {P_TONE, 0, 1500, 572000, 0, 0}, {P_SCAN, 1, 0, 0, 0, 0},
    {P_TONE, 0, 1500, 572000, 0, 0},  {P_SCAN, 2, 0, 0, 0, 0},
    {P_TONE, 0, 1500, 572000, 0, 0},  {P_SCAN, 0, 0, 0, 0, 0},
    {P_TONE, 0, 1500, 572000, 0, 0},
    {P_END, 0, 0, 0, 0, 0}
};
/* PD: sync, brightness of the first row, R-Y and B-Y of the pair, brightness
 * of the second row */
static const part_t linePd[] =
{
    {P_TONE, 0, 1200, 20000000, 0, 0}, {P_TONE, 0, 1500, 2080000, 0, 0},
    {P_SCAN, 0, 0, 0, 0, 0}, {P_SCAN, 1, 0, 0, 0, 0}, {P_SCAN, 2, 0, 0, 0, 0}, {P_SCAN, 3, 0, 0, 0, 0},
    {P_END, 0, 0, 0, 0, 0}
};

/*
 * Robot 36: brightness on every line, at twice the speed of the colour; the
 * colour of a pair of rows is shared, R-Y on the even lines and B-Y on the odd
 * ones, announced by the tone in front of it (1500 or 2300 Hz). The components
 * are the ones of the PD modes: brightness of the two rows in 0 and 3, R-Y in
 * 1, B-Y in 2.
 */
static const part_t lineRobot36[] =
{
    {P_TONE,  0, 1200, 9000000, 0, 0},  {P_TONE, 0, 1500, 3000000, 0, 0},
    {P_SCAN2, 0, 0, 275000, 3, 0},
    {P_TONE2, 0, 1500, 4500000, 0, 2300}, {P_TONE, 0, 1900, 1500000, 0, 0},
    {P_SCAN2, 1, 0, 137500, 2, 0},
    {P_END, 0, 0, 0, 0, 0}
};

typedef struct
{
    const part_t *parts;
    uint32_t      pixNs;        /* one point                                */
    uint16_t      lines;        /* lines (pairs of rows for the PD modes)   */
    uint8_t       vis;
    uint16_t      width, height;        /* picture sent                     */
}
sstvdef_t;

static const sstvdef_t modes[SSTV_MODE_N] =
{
    { lineScottie, 432000, 256, 60, 320, 256 },
    { lineMartin,  457600, 256, 44, 320, 256 },
    { linePd,      532000, 128, 99, 320, 256 },
    { linePd,      190000, 248, 95, 640, 496 },
    { lineRobot36, 275000, 240,  8, 320, 240 },
};

const char *const sstvModeNames[SSTV_MODE_N] = { "Scottie1", "Martin1", "PD90", "PD120", "Robot36" };

#define LEAD_NS   300000000u    /* carrier alone before the header          */
#define VIS_PARTS 13            /* then one more for Scottie: first sync     */

static const int16_t sine64[64] =
{
         0,   3212,   6393,   9512,  12539,  15446,  18204,  20787,
     23170,  25329,  27245,  28898,  30273,  31356,  32137,  32609,
     32767,  32609,  32137,  31356,  30273,  28898,  27245,  25329,
     23170,  20787,  18204,  15446,  12539,   9512,   6393,   3212,
         0,  -3212,  -6393,  -9512, -12539, -15446, -18204, -20787,
    -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
    -32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329,
    -23170, -20787, -18204, -15446, -12539,  -9512,  -6393,  -3212
};

static uint64_t nsToQ(uint32_t ns, uint32_t rate)
{
    return ((((uint64_t) ns * rate) / 1000u) << 24) / 1000000u;
}

static uint64_t lineNs(const sstvdef_t *m)
{
    uint64_t ns = 0;
    for(const part_t *p = m->parts; p->kind != P_END; p++)
        ns += ((p->kind == P_SCAN) || (p->kind == P_SCAN2))
              ? (uint64_t) ((p->ns != 0) ? p->ns : m->pixNs) * m->width : p->ns;
    return ns;
}

static uint64_t totalNs(uint8_t mode)
{
    const sstvdef_t *m = &modes[mode];
    uint64_t ns = (uint64_t) LEAD_NS + 300000000u + 10000000u + 300000000u + 10u * 30000000u;
    if(mode == SSTV_SCOTTIE1) ns += 9000000u;
    return ns + lineNs(m) * m->lines;
}

void sstvtx_size(uint8_t mode, uint16_t *w, uint16_t *h)
{
    if(mode >= SSTV_MODE_N) mode = SSTV_SCOTTIE1;
    *w = modes[mode].width;
    *h = modes[mode].height;
}

uint16_t sstvtx_seconds(uint8_t mode)
{
    if(mode >= SSTV_MODE_N) return 0;
    return (uint16_t) ((totalNs(mode) + 500000000u) / 1000000000u);
}

static void tone(sstv_tx_t *t, uint32_t hz, uint32_t ns)
{
    t->mute = (hz == 0);
    t->inc  = (uint32_t) ((((uint64_t) hz) << 32) / t->rate);
    t->t   += nsToQ(ns, t->rate);
}

/*
 * Brightness and colour differences of the PD modes: full range (0..255), as
 * the Sarsat RP2040 firmware and the usual decoders have it. The brightness
 * factors add up to 256 (grey stays grey), the colour ones to 0 (grey gives
 * 128 exactly); a saturated colour is clamped.
 */
static uint8_t lumaOf(int32_t r, int32_t g, int32_t b)
{
    return (uint8_t) ((77 * r + 150 * g + 29 * b) >> 8);
}

static uint8_t chromaOf(int32_t v)
{
    v = (v >> 8) + 128;
    return (uint8_t) ((v < 0) ? 0 : (v > 255) ? 255 : v);
}

/* The rows of the line that starts, as the components the mode sends */
static void loadLine(sstv_tx_t *t)
{
    uint8_t *r = TMP(t, 0), *g = TMP(t, 1), *b = TMP(t, 2);
    uint16_t w = t->width, h = t->height;

    if(t->mode < SSTV_PD90)
    {
        t->row(t->line, w, h, COMP(t, 0), COMP(t, 1), COMP(t, 2));
        return;
    }

    // PD and Robot 36: a pair of rows, their colour sent once (the mean of
    // the two). Robot 36 has one line per row: the pair is loaded on the
    // even line and still there on the odd one.
    uint8_t *y0 = COMP(t, 0), *ry = COMP(t, 1), *by = COMP(t, 2), *y1 = COMP(t, 3);
    uint16_t ya = (uint16_t) (2 * t->line);
    if(t->mode == SSTV_ROBOT36)
    {
        if(t->line & 1) return;
        ya = t->line;
    }

    t->row(ya, w, h, r, g, b);
    for(int x = 0; x < w; x++)
    {
        y0[x] = lumaOf(r[x], g[x], b[x]);
        ry[x] = chromaOf(128 * r[x] - 107 * g[x] - 21 * b[x]);
        by[x] = chromaOf(-43 * r[x] - 85 * g[x] + 128 * b[x]);
    }

    t->row((uint16_t) (ya + 1), w, h, r, g, b);
    for(int x = 0; x < w; x++)
    {
        y1[x] = lumaOf(r[x], g[x], b[x]);
        ry[x] = (uint8_t) ((ry[x] + chromaOf(128 * r[x] - 107 * g[x] - 21 * b[x])) >> 1);
        by[x] = (uint8_t) ((by[x] + chromaOf(-43 * r[x] - 85 * g[x] + 128 * b[x])) >> 1);
    }
}

/* The first row the next loadLine will ask for; false when the picture is
 * over (or has not started: the first line is prepared during the leader) */
static bool nextLoadRow(const sstv_tx_t *t, uint16_t *y)
{
    uint16_t nl;
    if(t->stage < 2)       nl = 0;              /* leader / VIS: line 0 */
    else if(t->stage == 2) nl = (uint16_t) (t->line + 1);
    else                   return false;

    if(t->mode == SSTV_ROBOT36)
    {
        if(nl & 1) nl++;                        /* pairs load on even lines */
        if(nl >= t->lines) return false;
        *y = nl;
    }
    else if(t->mode < SSTV_PD90)
    {
        if(nl >= t->lines) return false;
        *y = nl;
    }
    else
    {
        if(nl >= t->lines) return false;
        *y = (uint16_t) (2 * nl);               /* PD: a pair of rows */
    }
    return true;
}

bool sstvtx_prefetch(sstv_tx_t *t)
{
    uint16_t y;
    if((t->pf == NULL) || !nextLoadRow(t, &y)) return false;
    return t->pf(y, t->width, t->height);
}

/* Next tone; false once the picture is over */
static bool next(sstv_tx_t *t)
{
    const sstvdef_t *m = &modes[t->mode];

    if(t->stage == 0)
    {
        tone(t, 0, LEAD_NS);
        t->stage = 1;
        t->part  = 0;
    }
    else if(t->stage == 1)
    {
        uint8_t p = t->part++;
        if((p == 0) || (p == 2))      tone(t, 1900, 300000000u);
        else if(p == 1)               tone(t, 1200, 10000000u);
        else if((p == 3) || (p == 12)) tone(t, 1200, 30000000u);
        else if(p <= 10)              tone(t, ((m->vis >> (p - 4)) & 1) ? 1100 : 1300, 30000000u);
        else if(p == 11)
        {
            uint8_t par = 0;
            for(uint8_t i = 0; i < 7; i++) par ^= (uint8_t) ((m->vis >> i) & 1);
            tone(t, par ? 1100 : 1300, 30000000u);
        }
        else
        {
            // header sent: Scottie starts with one more sync pulse
            t->stage = 2;
            t->line  = 0;
            t->part  = 0;
            t->scan  = NULL;
            if(t->mode == SSTV_SCOTTIE1) tone(t, 1200, 9000000u);
            else return next(t);
        }
    }
    else if(t->stage == 2)
    {
        if(t->scan != NULL)
        {
            if(t->px < t->width)
            {
                t->mute = false;
                t->inc  = t->inc1500 + ((t->scan[t->px++] * t->incPix) >> 4);
                t->t   += t->scanQ;
                t->segEnd = (uint32_t) ((t->t + (1u << 23)) >> 24);
                return true;
            }
            t->scan = NULL;
            t->part++;
        }

        const part_t *p = &m->parts[t->part];
        if(p->kind == P_END)
        {
            t->part = 0;
            if(++t->line >= t->lines)
            {
                t->stage = 3;
                return false;
            }
            p = m->parts;
        }
        if(t->part == 0) loadLine(t);

        bool odd = (t->line & 1) != 0;
        if((p->kind == P_SCAN) || (p->kind == P_SCAN2))
        {
            t->scan  = COMP(t, ((p->kind == P_SCAN2) && odd) ? p->comp2 : p->comp);
            t->scanQ = (p->ns != 0) ? nsToQ(p->ns, t->rate) : t->pixQ;
            t->px    = 0;
            return next(t);
        }
        tone(t, ((p->kind == P_TONE2) && odd) ? p->hz2 : p->hz, p->ns);
        t->part++;
    }
    else
        return false;

    t->segEnd = (uint32_t) ((t->t + (1u << 23)) >> 24);
    return true;
}

void sstvtx_begin(sstv_tx_t *t, uint8_t mode, uint32_t rate, int16_t amp,
                  sstv_row_fn row, uint8_t *work)
{
    memset(t, 0, sizeof(*t));
    if(mode >= SSTV_MODE_N) mode = SSTV_SCOTTIE1;
    t->mode    = mode;
    t->rate    = rate;
    t->amp     = amp;
    t->row     = row;
    t->work    = work;
    t->lines   = modes[mode].lines;
    t->width   = modes[mode].width;
    t->height  = modes[mode].height;
    t->inc1500 = (uint32_t) ((((uint64_t) 1500) << 32) / rate);
    t->incPix  = (uint32_t) ((((uint64_t) 800) << 36) / ((uint64_t) rate * 255u));
    t->pixQ    = nsToQ(modes[mode].pixNs, rate);
    t->total   = (uint32_t) ((totalNs(mode) * rate) / 1000000000u);
    t->mute    = true;
}

int sstvtx_fill(sstv_tx_t *t, int16_t *buf, int n)
{
    int i = 0;
    for(; i < n; i++)
    {
        bool on = true;
        while(on && (t->n >= t->segEnd)) on = next(t);
        if(!on) break;

        if(t->mute)
            buf[i] = 0;
        else
        {
            uint32_t idx  = t->phase >> 26;
            int32_t  frac = (int32_t) ((t->phase >> 18) & 0xFF);
            int32_t  a = sine64[idx], b = sine64[(idx + 1) & 63];
            int32_t  s = a + (((b - a) * frac) >> 8);
            buf[i] = (int16_t) ((s * t->amp) >> 15);
            t->phase += t->inc;
        }
        t->n++;
    }
    int done = i;
    for(; i < n; i++) buf[i] = 0;
    return done;
}

bool sstvtx_nextTone(sstv_tx_t *t, uint32_t *hzQ4, uint32_t *len)
{
    for(;;)
    {
        uint32_t from = t->segEnd;
        if(!next(t)) return false;
        if(t->segEnd <= from) continue;             /* under one sample */
        *len  = t->segEnd - from;
        *hzQ4 = t->mute ? 0u
                        : (uint32_t) ((((uint64_t) t->inc * t->rate) + (1ull << 27)) >> 28);
        t->n  = t->segEnd;
        return true;
    }
}

uint8_t sstvtx_percent(const sstv_tx_t *t)
{
    if(t->total == 0) return 0;
    uint32_t p = (uint32_t) (((uint64_t) t->n * 100u) / t->total);
    return (uint8_t) ((p > 100) ? 100 : p);
}
