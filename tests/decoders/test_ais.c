/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Host test of the AIS receiver (openrtx/src/protocols/DECODERS/ais.c).
 *
 * An independent AIS transmitter is built here: message bits from field
 * values (ITU-R M.1371 layouts), CRC-16 computed bit by bit in transmission
 * order, bit stuffing, ramp-up + 24 training bits + flags, NRZI, Gaussian
 * BT 0.4 shaping. Its output is the frequency deviation waveform, i.e. what
 * an FM discriminator delivers, simulated at 480 kS/s, sent through a model
 * of the audio path (optional low-pass / high-pass, noise, carrier offset,
 * ADC clock error, either polarity) and sampled as a 12-bit ADC at 48 kS/s.
 * The samples go through dec_sample() (decoder.h), as in the firmware, then
 * into ais_sample(); every decoded field is compared.
 *
 * Real traffic: published !AIVDM sentences are de-armored and sent through
 * the same transmitter; the fields are compared with their published
 * decodes.
 *
 *   make -f Makefile.ais && ./test_ais          the PASS/FAIL cases
 *   ./test_ais sweep                            decode rate against SNR
 *   ./test_ais sweep lp hp [err [offset [hiss]]]   the same for one audio
 *       path: corners in Hz (0 = none), clock error (0.01), carrier offset
 *       and hiss around the burst as parts of the deviation
 *
 * SNR here: power of the deviation waveform over the power of the white
 * noise added at 48 kS/s (24 kHz of noise bandwidth). Real FM noise is not
 * white (it rises with frequency) and clicks below threshold: the figures
 * rank receiver variants, they are not a sensitivity in dBm.
 */
#include "protocols/DECODERS/ais.h"
#include "protocols/DECODERS/decoder.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define PI        3.14159265358979323846
#define FS        48000
#define OS        10                    /* simulation oversampling            */
#define FSIM      (FS * OS)
#define SPB       (FSIM / 9600)         /* simulation samples per bit: 50     */
#define MAX_WIRE  1024                  /* bits of a burst                    */
#define MAX_SIM   (MAX_WIRE * SPB)
#define MAX_ADC   (FS / 8)              /* samples of one rendered burst      */

/* ------------------------------------------------------------- random ---- */
static uint64_t rng_s = 88172645463325252ull;
static void   rng_seed(unsigned s) { rng_s = 88172645463325252ull ^ ((uint64_t) s * 2654435761u); if(!rng_s) rng_s = 1; }
static double rng_uni(void)
{
    rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17;
    return (double)(rng_s >> 11) / 9007199254740992.0;
}
static double rng_gauss(void)
{
    double u = rng_uni(), v = rng_uni();
    if(u < 1e-300) u = 1e-300;
    return sqrt(-2.0 * log(u)) * cos(2.0 * PI * v);
}

/* ============================================================ encoder ==== */
/* message bits, M.1371 numbering: bit 0 is the MSB of b[0] */
typedef struct { uint8_t b[64]; int nbits; } pay_t;

static void put(pay_t *p, int start, int width, long long v)
{
    for(int i = 0; i < width; i++)
    {
        int at  = start + i;
        int bit = (int)((v >> (width - 1 - i)) & 1);
        if(bit) p->b[at >> 3] |= (uint8_t)(0x80 >> (at & 7));
        else    p->b[at >> 3] &= (uint8_t) ~(0x80 >> (at & 7));
    }
}

/* 6-bit ASCII, padded with '@' (value 0) */
static void put_text(pay_t *p, int start, int chars, const char *s)
{
    size_t len = strlen(s);
    for(int i = 0; i < chars; i++)
    {
        int c = (i < (int) len) ? (unsigned char) s[i] : '@';
        int v = (c >= 64 && c < 96) ? c - 64 : (c >= 32 && c < 64) ? c : 32;
        put(p, start + 6 * i, 6, v);
    }
}

static void pay_begin(pay_t *p, int nbits, int type, uint32_t mmsi)
{
    memset(p, 0, sizeof(*p));
    p->nbits = nbits;
    put(p, 0, 6, type);
    put(p, 6, 2, 0);
    put(p, 8, 30, mmsi);
}

/* field values of the synthetic ships */
typedef struct
{
    uint32_t mmsi, imo;
    double   lat, lon;          /* degrees, 5 decimals at most; 91/181 = NA  */
    int      sog, cog, hdg, nav, ship_type;
    const char *name, *call, *dest;
}
ship_t;

static long long pos_raw(double deg) { return llround(deg * 600000.0); }

static void build_1(pay_t *p, const ship_t *s, int type)    /* 1, 2, 3 */
{
    pay_begin(p, 168, type, s->mmsi);
    put(p, 38, 4, s->nav);
    put(p, 42, 8, -128);                 /* rate of turn: not available */
    put(p, 50, 10, s->sog);
    put(p, 60, 1, 1);
    put(p, 61, 28, pos_raw(s->lon));
    put(p, 89, 27, pos_raw(s->lat));
    put(p, 116, 12, s->cog);
    put(p, 128, 9, s->hdg);
    put(p, 137, 6, 37);
    put(p, 143, 2, 0);
    put(p, 148, 1, 1);
    put(p, 149, 19, 0x7FFFF);            /* 19 ones: exercises the stuffing */
}

static void build_5(pay_t *p, const ship_t *s)
{
    pay_begin(p, 424, 5, s->mmsi);
    put(p, 38, 2, 1);
    put(p, 40, 30, s->imo);
    put_text(p, 70, 7, s->call);
    put_text(p, 112, 20, s->name);
    put(p, 232, 8, s->ship_type);
    put(p, 240, 9, 210); put(p, 249, 9, 45); put(p, 258, 6, 20); put(p, 264, 6, 12);
    put(p, 270, 4, 1);
    put(p, 274, 4, 11); put(p, 278, 5, 15); put(p, 283, 5, 18); put(p, 288, 6, 30);
    put(p, 294, 8, 95);
    put_text(p, 302, 20, s->dest);
    put(p, 422, 1, 0);
}

static void build_18(pay_t *p, const ship_t *s)
{
    pay_begin(p, 168, 18, s->mmsi);
    put(p, 38, 8, 0);
    put(p, 46, 10, s->sog);
    put(p, 56, 1, 0);
    put(p, 57, 28, pos_raw(s->lon));
    put(p, 85, 27, pos_raw(s->lat));
    put(p, 112, 12, s->cog);
    put(p, 124, 9, s->hdg);
    put(p, 133, 6, 59);
    put(p, 141, 1, 1); put(p, 143, 1, 1); put(p, 144, 1, 1); put(p, 145, 1, 1);
    put(p, 147, 1, 1);
    put(p, 148, 20, 0xE0006);
}

static void build_19(pay_t *p, const ship_t *s)
{
    pay_begin(p, 312, 19, s->mmsi);
    put(p, 46, 10, s->sog);
    put(p, 57, 28, pos_raw(s->lon));
    put(p, 85, 27, pos_raw(s->lat));
    put(p, 112, 12, s->cog);
    put(p, 124, 9, s->hdg);
    put(p, 133, 6, 12);
    put_text(p, 143, 20, s->name);
    put(p, 263, 8, s->ship_type);
    put(p, 271, 9, 7); put(p, 280, 9, 5); put(p, 289, 6, 2); put(p, 295, 6, 2);
    put(p, 301, 4, 1);
}

static void build_24a(pay_t *p, const ship_t *s, int nbits)  /* 160 or 168 */
{
    pay_begin(p, nbits, 24, s->mmsi);
    put(p, 38, 2, 0);
    put_text(p, 40, 20, s->name);
}

static void build_24b(pay_t *p, const ship_t *s)
{
    pay_begin(p, 168, 24, s->mmsi);
    put(p, 38, 2, 1);
    put(p, 40, 8, s->ship_type);
    put_text(p, 48, 3, "ABC");
    put(p, 66, 4, 3); put(p, 70, 20, 123456);
    put_text(p, 90, 7, s->call);
    put(p, 132, 9, 6); put(p, 141, 9, 4); put(p, 150, 6, 1); put(p, 156, 6, 2);
}

static void build_21(pay_t *p, const ship_t *s)
{
    pay_begin(p, 272, 21, s->mmsi);
    put(p, 38, 5, s->ship_type);         /* aid type */
    put_text(p, 43, 20, s->name);
    put(p, 163, 1, 1);
    put(p, 164, 28, pos_raw(s->lon));
    put(p, 192, 27, pos_raw(s->lat));
    put(p, 249, 4, 7);
    put(p, 253, 6, 60);
}

/* NMEA armoring: 6 bits per character, MSB first; fill = pad bits at the end */
static void dearmor(pay_t *p, const char *s, int fill)
{
    memset(p, 0, sizeof(*p));
    int n = 0;
    for(; *s; s++)
    {
        int v = *s - 48;
        if(v > 40) v -= 8;
        put(p, n, 6, v);
        n += 6;
    }
    p->nbits = n - fill;
}

/* The burst before NRZI: ramp-up, training, flag, data + CRC stuffed, flag,
 * a few buffer bits. Each message byte goes LSB first. The CRC is the CCITT
 * polynomial x^16 + x^12 + x^5 + 1 run over the bits in the order sent,
 * preset to ones, sent complemented, highest power first: the textbook HDLC
 * FCS, written differently from the byte-wise reflected form of ais.c. */
static int wire_bits(const pay_t *p, uint8_t *w, bool bad_crc, uint8_t fcs_out[2])
{
    uint8_t d[64 * 8 + 16];
    int nd = 0, n = 0;
    unsigned crc = 0xFFFF;

    for(int i = 0; i < p->nbits / 8; i++)
        for(int k = 0; k < 8; k++)
        {
            int b = (p->b[i] >> k) & 1;
            d[nd++] = (uint8_t) b;
            unsigned top = ((crc >> 15) & 1u) ^ (unsigned) b;
            crc = (crc << 1) & 0xFFFFu;
            if(top) crc ^= 0x1021u;
        }
    crc ^= 0xFFFFu;
    if(bad_crc) crc ^= 0x0100u;
    for(int k = 15; k >= 0; k--) d[nd++] = (uint8_t)((crc >> k) & 1u);
    if(fcs_out)
    {
        fcs_out[0] = fcs_out[1] = 0;
        for(int k = 0; k < 16; k++)
            fcs_out[k >> 3] |= (uint8_t)(d[nd - 16 + k] << (k & 7));
    }

    for(int i = 0; i < 8; i++)  w[n++] = 1;                 /* ramp-up     */
    for(int i = 0; i < 24; i++) w[n++] = (uint8_t)(i & 1);  /* training    */
    for(int i = 0; i < 8; i++)  w[n++] = (i > 0 && i < 7);  /* flag        */
    int ones = 0;
    for(int i = 0; i < nd; i++)
    {
        w[n++] = d[i];
        if(d[i]) { if(++ones == 5) { w[n++] = 0; ones = 0; } }
        else ones = 0;
    }
    for(int i = 0; i < 8; i++)  w[n++] = (i > 0 && i < 7);  /* flag        */
    for(int i = 0; i < 6; i++)  w[n++] = 1;                 /* buffer      */
    return n;
}

/* a modulated burst: deviation waveform at FSIM, +/-1 = full deviation */
typedef struct { float *w; int n; double rms; } burst_t;

static void modulate(burst_t *b, const pay_t *p, bool bad_crc)
{
    static uint8_t wire[MAX_WIRE];
    static float   nrz[MAX_SIM];
    static float   taps[512];
    static int     radius = 0;

    if(!radius)                          /* Gaussian filter, BT = 0.4 */
    {
        double sigma = sqrt(log(2.0)) / (2.0 * PI * 0.4) * SPB, sum = 0;
        radius = (int) ceil(3.5 * sigma);
        for(int k = -radius; k <= radius; k++)
            sum += taps[k + radius] = (float) exp(-0.5 * (k / sigma) * (k / sigma));
        for(int k = 0; k <= 2 * radius; k++) taps[k] /= (float) sum;
    }

    int nw = wire_bits(p, wire, bad_crc, NULL);
    int level = 1;                       /* NRZI: a zero toggles the level */
    for(int i = 0; i < nw; i++)
    {
        if(!wire[i]) level = !level;
        for(int k = 0; k < SPB; k++) nrz[i * SPB + k] = level ? 1.0f : -1.0f;
    }
    b->n = nw * SPB;
    b->w = malloc(sizeof(float) * (size_t) b->n);
    double sq = 0;
    for(int i = 0; i < b->n; i++)
    {
        double acc = 0;
        for(int k = -radius; k <= radius; k++)
        {
            int j = i + k;
            if(j < 0) j = 0;
            if(j >= b->n) j = b->n - 1;
            acc += taps[k + radius] * nrz[j];
        }
        b->w[i] = (float) acc;
        sq += acc * acc;
    }
    b->rms = sqrt(sq / b->n);
}

/* ============================================================ channel ==== */
typedef struct
{
    double amp;         /* ADC LSB at full deviation                         */
    int    pol;         /* +1 / -1                                           */
    double foff;        /* carrier offset: DC of the burst, part of amp      */
    double adc_ofs;     /* ADC mid-scale error, LSB                          */
    double snr_db;      /* see the file header; >= 99: no noise              */
    double hiss;        /* rms of the noise around the burst, part of amp;
                           0: the noise of the burst goes on                 */
    double rate_err;    /* +0.01: the ADC runs 1 % fast                      */
    double phase;       /* sampling phase, 0..1 sample                       */
    double lp, hp;      /* audio path: 4th-order low-pass / RC high-pass
                           corners in Hz, 0 = none                           */
    double pre_ms, post_ms;
    unsigned seed;
}
chan_t;

static const chan_t CHAN_CLEAN = { 300, 1, 0, 0, 99, 0, 0, 0.3, 0, 0, 12, 4, 1 };

typedef struct { double b0, a1, a2, x1, x2, y1, y2; } bq_t;
static void bq_lp(bq_t *q, double fc)
{
    double w = tan(PI * fc / FSIM), Q = 1.0 / sqrt(2.0);
    double norm = 1.0 / (1.0 + w / Q + w * w);
    memset(q, 0, sizeof(*q));
    q->b0 = w * w * norm;
    q->a1 = 2.0 * (w * w - 1.0) * norm;
    q->a2 = (1.0 - w / Q + w * w) * norm;
}
static double bq_run(bq_t *q, double v)
{
    double y = q->b0 * (v + 2.0 * q->x1 + q->x2) - q->a1 * q->y1 - q->a2 * q->y2;
    q->x2 = q->x1; q->x1 = v; q->y2 = q->y1; q->y1 = y;
    return y;
}

/* burst (NULL: noise only, pre_ms long) -> 12-bit ADC samples at FS */
static int render(const burst_t *b, const chan_t *c, int16_t *out, int max)
{
    static double sim[MAX_SIM + FSIM / 8];
    int pre  = (int)(c->pre_ms * 1e-3 * FSIM);
    int post = b ? (int)(c->post_ms * 1e-3 * FSIM) : 0;
    int nb   = b ? b->n : 0;
    int n    = pre + nb + post;
    if(n > (int)(sizeof(sim) / sizeof(sim[0]))) { printf("render: too long\n"); exit(2); }

    rng_seed(c->seed);
    double rms    = b ? b->rms : 1.0;
    double sigma  = (c->snr_db >= 99) ? 0.0 : c->amp * rms / pow(10.0, c->snr_db / 20.0);
    double s_gap  = (c->hiss > 0) ? c->hiss * c->amp : sigma;
    /* RM08_BOARD: the audio path of the board (two first-order
     * high-passes at 365 Hz, 2026-12-06), then the correction of the
     * firmware: RM08_EQ=1 one stage (350 Hz), 2 two stages (365 Hz), each
     * stopped under RM08_EQ_FLOOR Hz (40) */
    bool   board  = getenv("RM08_BOARD") != NULL;
    bool   filt   = (c->lp > 0) || (c->hp > 0) || board;
    /* with an audio path the noise goes through it too: same density */
    double k_sim  = filt ? sqrt((double) OS) : 0.0;

    for(int i = 0; i < n; i++)
    {
        bool in = (i >= pre) && (i < pre + nb);
        double v = in ? c->pol * c->amp * (b->w[i - pre] + c->foff) : 0.0;
        if(filt) v += rng_gauss() * k_sim * (in ? sigma : s_gap);
        sim[i] = v;
    }
    if(c->lp > 0)
    {
        bq_t q1, q2;
        bq_lp(&q1, c->lp); bq_lp(&q2, c->lp);
        for(int i = 0; i < n; i++) sim[i] = bq_run(&q2, bq_run(&q1, sim[i]));
    }
    if(c->hp > 0)
    {
        double alpha = exp(-2.0 * PI * c->hp / FSIM), st = 0, prev = 0;
        for(int i = 0; i < n; i++)
        {
            st = alpha * (st + sim[i] - prev);
            prev = sim[i];
            sim[i] = st;
        }
    }

    if(board)
    {
        for(int k = 0; k < 2; k++)
        {
            double alpha = exp(-2.0 * PI * 365.0 / FSIM), st = 0, prev = 0;
            for(int i = 0; i < n; i++) { st = alpha * (st + sim[i] - prev); prev = sim[i]; sim[i] = st; }
        }
        int    eqm = getenv("RM08_EQ") ? atoi(getenv("RM08_EQ")) : 0;
        double flo = getenv("RM08_EQ_FLOOR") ? atof(getenv("RM08_EQ_FLOOR")) : 40.0;
        for(int k = 0; k < eqm; k++)
        {
            double pole = (eqm == 1) ? 350.0 : 365.0;
            double a = exp(-2.0 * PI * pole / FSIM), bb = exp(-2.0 * PI * flo / FSIM), y = 0, px = 0;
            for(int i = 0; i < n; i++) { y = bb * y + sim[i] - a * px; px = sim[i]; sim[i] = y; }
        }
    }

    double step = (double) OS / (1.0 + c->rate_err);
    double pos  = c->phase * step;
    int m = 0;
    while((pos < n - 1) && (m < max))
    {
        int    i  = (int) pos;
        double fr = pos - i;
        double v  = sim[i] * (1.0 - fr) + sim[i + 1] * fr;
        if(!filt)
        {
            bool in = (i >= pre) && (i < pre + nb);
            v += rng_gauss() * (in ? sigma : s_gap);
        }
        long adc = lround(2048.0 + c->adc_ofs + v);
        out[m++] = (int16_t)(adc < 0 ? 0 : adc > 4095 ? 4095 : adc);
        pos += step;
    }
    return m;
}

/* =========================================================== receiver ==== */
static ais_msg_t got[32];
static int       ngot;

static void on_msg(const ais_msg_t *m, void *user)
{
    (void) user;
    if(ngot < 32) { got[ngot] = *m; got[ngot].raw = NULL; }
    ngot++;
}

static ais_t    rx;
static dec_dc_t rx_dc;

static void rx_reset(void)
{
    memset(&rx_dc, 0, sizeof(rx_dc));
    ais_init(&rx, FS, on_msg, NULL);
    ngot = 0;
}

static void rx_feed(const int16_t *adc, int n)
{
    for(int i = 0; i < n; i++) ais_sample(&rx, dec_sample(&rx_dc, adc[i]));
}

/* The firmware decoder runs all the time: its DC trackers (dec_sample() has
 * 85 ms of time constant) have settled on the channel noise long before a
 * burst. 250 ms of that noise, white, before each burst. */
static void rx_warm(const burst_t *b, const chan_t *c)
{
    double sigma = (c->snr_db >= 99) ? 0.0 : c->amp * (b ? b->rms : 1.0) / pow(10.0, c->snr_db / 20.0);
    if(c->hiss > 0) sigma = c->hiss * c->amp;
    rng_seed(c->seed ^ 0x5A5A5A5Au);
    for(int i = 0; i < FS / 4; i++)
    {
        long adc = lround(2048.0 + c->adc_ofs + sigma * rng_gauss());
        int16_t v = (int16_t)(adc < 0 ? 0 : adc > 4095 ? 4095 : adc);
        ais_sample(&rx, dec_sample(&rx_dc, v));
    }
    ngot = 0;
}

/* expected message of a synthetic ship */
static void expect_pos(ais_msg_t *e, const ship_t *s)
{
    if((s->lat <= 90.0) && (s->lon <= 180.0))
    {
        e->lat_e5 = (int32_t) lround(s->lat * 1e5);
        e->lon_e5 = (int32_t) lround(s->lon * 1e5);
        e->flags |= AIS_F_POS;
    }
}

static void expect_base(ais_msg_t *e, const ship_t *s, int type)
{
    memset(e, 0, sizeof(*e));
    e->type = (uint8_t) type;
    e->mmsi = s->mmsi;
    e->sog = AIS_SOG_NA; e->cog = AIS_COG_NA; e->heading = AIS_HDG_NA;
    e->nav_status = AIS_NAV_NA;
}

static void expect_nav(ais_msg_t *e, const ship_t *s)
{
    e->sog = (uint16_t) s->sog; e->cog = (uint16_t) s->cog;
    e->heading = (uint16_t) s->hdg;
    e->flags |= AIS_F_NAV;
    expect_pos(e, s);
}

/* kind: 1 2 3 5 18 19 21, 240 = 24 part A (160 bits), 241 = part A padded
 * to 168 bits, 242 = part B */
static void make(const ship_t *s, int kind, pay_t *p, ais_msg_t *e)
{
    switch(kind)
    {
        case 1: case 2: case 3:
            build_1(p, s, kind); expect_base(e, s, kind); expect_nav(e, s);
            e->nav_status = (uint8_t) s->nav; e->flags |= AIS_F_STATUS;
            break;
        case 5:
            build_5(p, s); expect_base(e, s, 5);
            e->imo = s->imo; e->ship_type = (uint8_t) s->ship_type;
            strcpy(e->name, s->name); strcpy(e->callsign, s->call); strcpy(e->dest, s->dest);
            e->flags |= AIS_F_IMO | AIS_F_CALL | AIS_F_NAME | AIS_F_TYPE | AIS_F_DEST;
            break;
        case 18:
            build_18(p, s); expect_base(e, s, 18); expect_nav(e, s);
            break;
        case 19:
            build_19(p, s); expect_base(e, s, 19); expect_nav(e, s);
            strcpy(e->name, s->name); e->ship_type = (uint8_t) s->ship_type;
            e->flags |= AIS_F_NAME | AIS_F_TYPE;
            break;
        case 21:
            build_21(p, s); expect_base(e, s, 21); expect_pos(e, s);
            strcpy(e->name, s->name); e->ship_type = (uint8_t) s->ship_type;
            e->flags |= AIS_F_NAME | AIS_F_TYPE;
            break;
        case 240: case 241:
            build_24a(p, s, kind == 240 ? 160 : 168); expect_base(e, s, 24);
            strcpy(e->name, s->name); e->flags |= AIS_F_NAME;
            break;
        default:
            build_24b(p, s); expect_base(e, s, 24);
            e->part = 1; e->ship_type = (uint8_t) s->ship_type;
            strcpy(e->callsign, s->call); e->flags |= AIS_F_TYPE | AIS_F_CALL;
            break;
    }
}

/* every field; returns the number of differences, printed when verbose */
static int diff_msg(const ais_msg_t *g, const ais_msg_t *e, bool verbose)
{
    int d = 0;
#define CMP_N(f) if(g->f != e->f) { d++; if(verbose) printf("      %s: got %ld, want %ld\n", #f, (long) g->f, (long) e->f); }
#define CMP_S(f) if(strcmp(g->f, e->f)) { d++; if(verbose) printf("      %s: got '%s', want '%s'\n", #f, g->f, e->f); }
    CMP_N(type) CMP_N(repeat) CMP_N(part) CMP_N(flags) CMP_N(mmsi)
    CMP_N(lat_e5) CMP_N(lon_e5) CMP_N(sog) CMP_N(cog) CMP_N(heading)
    CMP_N(nav_status) CMP_N(ship_type) CMP_N(imo)
    CMP_S(name) CMP_S(callsign) CMP_S(dest)
    return d;
}

static void show(const ais_msg_t *m)
{
    printf("      type %u mmsi %09lu", m->type, (unsigned long) m->mmsi);
    if(m->flags & AIS_F_POS) printf(" lat %ld lon %ld", (long) m->lat_e5, (long) m->lon_e5);
    if(m->flags & AIS_F_NAV) printf(" sog %u cog %u hdg %u", m->sog, m->cog, m->heading);
    if(m->flags & AIS_F_STATUS) printf(" nav %u (%s)", m->nav_status, ais_nav_text(m->nav_status));
    if(m->flags & AIS_F_NAME) printf(" name '%s'", m->name);
    if(m->flags & AIS_F_CALL) printf(" call '%s'", m->callsign);
    if(m->flags & AIS_F_DEST) printf(" dest '%s'", m->dest);
    if(m->flags & AIS_F_TYPE) printf(" shiptype %u", m->ship_type);
    if(m->flags & AIS_F_IMO)  printf(" imo %lu", (unsigned long) m->imo);
    if(m->type == 24) printf(" part %c", 'A' + m->part);
    printf("\n");
}

static int16_t adc_buf[MAX_ADC];

/* one burst through one channel: exactly one message, every field right */
static int n_false = 0, n_fixed_ok = 0;     /* sweep: wrong messages delivered */
static bool one(const burst_t *b, const ais_msg_t *e, const chan_t *c, bool verbose)
{
    rx_reset();
    rx_warm(b, c);
    int n = render(b, c, adc_buf, MAX_ADC);
    rx_feed(adc_buf, n);
    for(int i = 0; i < ngot; i++)
    {
        if(diff_msg(&got[i], e, false) != 0)
        {
            n_false++;
            if(getenv("SWEEP_WRONG"))
            {
                printf("\n    WRONG (%u fixed):\n", (unsigned) got[i].fixed);
                (void) diff_msg(&got[i], e, true);
            }
        }
        else if(got[i].fixed) n_fixed_ok++;
    }
    if(ngot != 1)
    {
        if(verbose) printf("      %d message(s), sync %lu, crc ok %lu, bad %lu\n", ngot,
                           (unsigned long) rx.n_sync, (unsigned long) rx.n_ok, (unsigned long) rx.n_bad);
        return false;
    }
    return diff_msg(&got[0], e, verbose) == 0;
}

static int failures = 0;
static void verdict(bool ok, const char *fmt, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 2, 3)))
#endif
    ;
#include <stdarg.h>
static void verdict(bool ok, const char *fmt, ...)
{
    va_list ap;
    printf("%s  ", ok ? "PASS" : "FAIL");
    va_start(ap, fmt); vprintf(fmt, ap); va_end(ap);
    printf("\n");
    if(!ok) failures++;
}

/* ------------------------------------------------------------ fixtures ---- */
static const ship_t SHIP_A  = { 227123456, 9074729, 48.85660, 2.35220, 123, 885, 90, 0, 70,
                                "PONT AVEN", "FNPA", "LE HAVRE" };
static const ship_t SHIP_A2 = { 636092755, 9321483, -33.85678, -151.21530, 0, 3599, 359, 5, 80,
                                "EVER GIVEN 2 (TEST)-", "A8XY7", "SYDNEY <> PORT BOTAN" };
static const ship_t SHIP_B  = { 244987654, 0, 52.37000, 4.90000, 54, 2710, 511, 0, 37,
                                "ZEEMEEUW", "PD1234", "" };
static const ship_t SHIP_NA = { 211000001, 0, 91.0, 181.0, 1023, 3600, 511, 15, 0,
                                "", "", "" };
static const ship_t BUOY    = { 992271234, 0, 49.48350, -0.10575, 0, 0, 0, 0, 14,
                                "LHA BOUEE LH 4", "", "" };

/* Published !AIVDM sentences. The first three are quoted in the gpsd AIVDM
 * page (https://gpsd.gitlab.io/gpsd/AIVDM.html), which gives the sentences
 * but not their decoded values; the others are the stock examples of AIS
 * decoder documentation. The expected values are their commonly published
 * decodes (MMSI, name, call sign, destination, position), completed with a
 * separate field-by-field decode of the gpsd bit tables written in Python
 * for this test: not an off-air check, and not checked with gpsd itself.
 * Positions: 1/10000 minute converted to 1e-5 degree, nearest. */
typedef struct { const char *what, *armor; int fill; ais_msg_t e; } real_t;
static const real_t REAL[] =
{
    { "gpsd AIVDM.html, type 1, MMSI 477553000 moored, 47.58283N 122.34583W, COG 51.0, HDG 181",
      "177KQJ5000G?tO`K>RA1wUbN0TKH", 0,
      { .type = 1, .mmsi = 477553000, .flags = AIS_F_POS | AIS_F_NAV | AIS_F_STATUS,
        .lat_e5 = 4758283, .lon_e5 = -12234583, .sog = 0, .cog = 510, .heading = 181,
        .nav_status = 5 } },
    { "gpsd AIVDM.html, type 5 (2 fragments), MMSI 369190000 MT.MITCHELL / WDA9674 / SEATTLE",
      "55P5TL01VIaAL@7WKO@mBplU@<PDhh000000001S;AJ::4A80?4i@E531@0000000000000", 2,
      { .type = 5, .mmsi = 369190000, .imo = 6710932, .ship_type = 99,
        .flags = AIS_F_IMO | AIS_F_CALL | AIS_F_NAME | AIS_F_TYPE | AIS_F_DEST,
        .sog = AIS_SOG_NA, .cog = AIS_COG_NA, .heading = AIS_HDG_NA, .nav_status = AIS_NAV_NA,
        .name = "MT.MITCHELL", .callsign = "WDA9674", .dest = "SEATTLE" } },
    { "gpsd AIVDM.html (USCG format example), type 1, MMSI 356302000, 40.39236N 71.62614W, 13.9 kn",
      "15Cjtd0Oj;Jp7ilG7=UkKBoB0<06", 0,
      { .type = 1, .mmsi = 356302000, .flags = AIS_F_POS | AIS_F_NAV | AIS_F_STATUS,
        .lat_e5 = 4039236, .lon_e5 = -7162614, .sog = 139, .cog = 877, .heading = 91,
        .nav_status = 0 } },
    { "type 18, MMSI 367430530, 37.78504N 122.26732W, heading not available",
      "B5NJ;PP005l4ot5Isbl03wsUkP06", 0,
      { .type = 18, .mmsi = 367430530, .flags = AIS_F_POS | AIS_F_NAV,
        .lat_e5 = 3778504, .lon_e5 = -12226732, .sog = 0, .cog = 0, .heading = 511,
        .nav_status = AIS_NAV_NA } },
    { "type 19, MMSI 367059850 CAPT.J.RIMES, 29.54370N 88.81039W, 8.7 kn",
      "C5N3SRgPEnJGEBT>NhWAwwo862PaLELTBJ:V00000000S0D:R220", 0,
      { .type = 19, .mmsi = 367059850, .flags = AIS_F_POS | AIS_F_NAV | AIS_F_NAME | AIS_F_TYPE,
        .lat_e5 = 2954370, .lon_e5 = -8881039, .sog = 87, .cog = 3359, .heading = 511,
        .nav_status = AIS_NAV_NA, .name = "CAPT.J.RIMES", .ship_type = 70 } },
    { "type 24 part A (160 bits), MMSI 271041815 PROGUY",
      "H42O55i18tMET00000000000000", 2,
      { .type = 24, .mmsi = 271041815, .flags = AIS_F_NAME, .part = 0,
        .sog = AIS_SOG_NA, .cog = AIS_COG_NA, .heading = AIS_HDG_NA, .nav_status = AIS_NAV_NA,
        .name = "PROGUY" } },
    { "type 24 part B, MMSI 271041815 call TC6163, ship type 60",
      "H42O55lti4hhhilD3nink000?050", 0,
      { .type = 24, .mmsi = 271041815, .flags = AIS_F_TYPE | AIS_F_CALL, .part = 1,
        .sog = AIS_SOG_NA, .cog = AIS_COG_NA, .heading = AIS_HDG_NA, .nav_status = AIS_NAV_NA,
        .callsign = "TC6163", .ship_type = 60 } },
};
#define N_REAL ((int)(sizeof(REAL) / sizeof(REAL[0])))

/* the synthetic set */
typedef struct { const char *what; const ship_t *s; int kind; } synth_t;
static const synth_t SYNTH[] =
{
    { "message 1, class A under way",            &SHIP_A,  1 },
    { "message 2",                               &SHIP_A2, 2 },
    { "message 3, south / west, moored",         &SHIP_A2, 3 },
    { "message 1, every field not available",    &SHIP_NA, 1 },
    { "message 5, static and voyage",            &SHIP_A,  5 },
    { "message 5, 20-character fields",          &SHIP_A2, 5 },
    { "message 18, class B",                     &SHIP_B,  18 },
    { "message 19, class B extended",            &SHIP_B,  19 },
    { "message 24 part A (160 bits)",            &SHIP_B,  240 },
    { "message 24 part A padded to 168 bits",    &SHIP_B,  241 },
    { "message 24 part B",                       &SHIP_B,  242 },
    { "message 21, aid to navigation",           &BUOY,    21 },
};
#define N_SYNTH ((int)(sizeof(SYNTH) / sizeof(SYNTH[0])))

static burst_t   s_burst[N_SYNTH], r_burst[N_REAL];
static ais_msg_t s_exp[N_SYNTH];

/* decode rate over `trials` bursts of the synthetic set, random sampling
 * phase, both polarities, clock error spread over +/- rate_err */
static int rate(const chan_t *base, int trials, unsigned seed)
{
    int ok = 0;
    for(int t = 0; t < trials; t++)
    {
        chan_t c = *base;
        int k = t % N_SYNTH;
        rng_seed(seed + (unsigned) t);
        c.phase = rng_uni();
        c.pol   = (t & 1) ? -1 : 1;
        c.rate_err = base->rate_err * (double)((t % 3) - 1);
        c.seed  = seed * 7919u + (unsigned) t;
        ok += one(&s_burst[k], &s_exp[k], &c, false);
    }
    return ok;
}

static void sweep(int argc, char **argv)
{
    static struct { const char *name; double lp, hp, err, foff, hiss; } CH[] =
    {
        { "custom", 0, 0, 0, 0, 0 },
        { "flat audio path",                         0,    0,    0,    0,   0 },
        { "flat, clock +/-1 %, carrier offset 15 %", 0,    0,    0.01, 0.15, 0 },
        { "flat, hiss 2x deviation around burst",    0,    0,    0,    0,   2.0 },
        { "low-pass 8 kHz, high-pass 300 Hz",        8000, 300,  0,    0,   0 },
        { "low-pass 5 kHz, high-pass 300 Hz",        5000, 300,  0,    0,   0 },
        { "low-pass 5 kHz, high-pass 1 kHz, +/-1 %", 5000, 1000, 0.01, 0,   0 },
        { "low-pass 4 kHz, high-pass 300 Hz",        4000, 300,  0,    0,   0 },
        { "low-pass 3.3 kHz, high-pass 300 Hz",      3300, 300,  0,    0,   0 },
    };
    static const double SNR[] = { 99, 20, 16, 14, 12, 10, 8, 6 };
#ifndef SWEEP_TRIALS
#define SWEEP_TRIALS 240
#endif
    const int trials = SWEEP_TRIALS;

    printf("decoded bursts out of %d, by SNR in dB (see the file header)\n%-42s", trials, "");
    for(unsigned j = 0; j < sizeof(SNR) / sizeof(SNR[0]); j++)
        if(SNR[j] >= 99) printf("  none"); else printf(" %5.0f", SNR[j]);
    printf("\n");
    /* ./test_ais sweep lp hp [clock_err [carrier_offset [hiss]]]: one line */
    if(argc > 3)
    {
        CH[0].lp = atof(argv[2]); CH[0].hp = atof(argv[3]);
        if(argc > 4) CH[0].err  = atof(argv[4]);
        if(argc > 5) CH[0].foff = atof(argv[5]);
        if(argc > 6) CH[0].hiss = atof(argv[6]);
    }
    for(unsigned i = (argc > 3) ? 0 : 1; i < ((argc > 3) ? 1 : sizeof(CH) / sizeof(CH[0])); i++)
    {
        printf("%-42s", CH[i].name);
        for(unsigned j = 0; j < sizeof(SNR) / sizeof(SNR[0]); j++)
        {
            chan_t c = CHAN_CLEAN;
            c.lp = CH[i].lp; c.hp = CH[i].hp; c.rate_err = CH[i].err;
            c.foff = CH[i].foff; c.hiss = CH[i].hiss; c.snr_db = SNR[j];
            printf(" %5d", rate(&c, trials, 1000u * (i + 1u) + j));
            fflush(stdout);
        }
        printf("   corrected %d, WRONG %d\n", n_fixed_ok, n_false);
        n_false = n_fixed_ok = 0;
    }
}

int main(int argc, char **argv)
{
    pay_t p;

    for(int i = 0; i < N_SYNTH; i++)
    {
        make(SYNTH[i].s, SYNTH[i].kind, &p, &s_exp[i]);
        modulate(&s_burst[i], &p, false);
    }
    for(int i = 0; i < N_REAL; i++)
    {
        dearmor(&p, REAL[i].armor, REAL[i].fill);
        modulate(&r_burst[i], &p, false);
    }

    if((argc > 1) && !strcmp(argv[1], "sweep")) { sweep(argc, argv); return 0; }

    printf("sizeof(ais_t) = %u bytes, sizeof(ais_msg_t) = %u bytes\n",
           (unsigned) sizeof(ais_t), (unsigned) sizeof(ais_msg_t));
    verdict(sizeof(ais_t) < 2048, "ais_t under 2 kB");

    /* ---- the test transmitter itself ---- */
    {
        /* CRC-16/X-25 check value: "123456789" -> 0x906E, sent 0x6E 0x90 */
        static uint8_t w[MAX_WIRE];
        uint8_t fcs[2];
        memset(&p, 0, sizeof(p));
        memcpy(p.b, "123456789", 9); p.nbits = 72;
        wire_bits(&p, w, false, fcs);
        verdict(fcs[0] == 0x6E && fcs[1] == 0x90,
                "encoder CRC of \"123456789\" is 0x%02X%02X (0x906E expected)", fcs[1], fcs[0]);
        uint8_t fr[11];
        memcpy(fr, p.b, 9); fr[9] = fcs[0]; fr[10] = fcs[1];
        bool good = ais_crc_ok(fr, 11);
        fr[3] ^= 0x10;
        verdict(good && !ais_crc_ok(fr, 11), "ais_crc_ok() accepts it and rejects one flipped bit");
    }

    /* ---- parser alone, on real sentences ---- */
    printf("\nPublished sentences, parser alone\n");
    for(int i = 0; i < N_REAL; i++)
    {
        ais_msg_t m;
        dearmor(&p, REAL[i].armor, REAL[i].fill);
        bool ok = ais_parse(p.b, (unsigned) p.nbits / 8, &m) && ((p.nbits & 7) == 0);
        ok = ok && (diff_msg(&m, &REAL[i].e, true) == 0);
        verdict(ok, "%s", REAL[i].what);
        if(ok) show(&m);
    }

    /* ---- whole chain, clean ---- */
    printf("\nPublished sentences, modulated (SNR 20 dB, either polarity)\n");
    for(int i = 0; i < N_REAL; i++)
    {
        chan_t c = CHAN_CLEAN;
        c.snr_db = 20; c.pol = (i & 1) ? -1 : 1; c.seed = 50u + (unsigned) i;
        c.phase = 0.17 * i;
        verdict(one(&r_burst[i], &REAL[i].e, &c, true), "%s", REAL[i].what);
    }

    printf("\nSynthetic messages, modulated (SNR 20 dB, both polarities, ADC offset +/-150 LSB,\n"
           "carrier offset +/-10 %% of the deviation, deviation 40 / 300 / 1500 LSB)\n");
    for(int i = 0; i < N_SYNTH; i++)
    {
        static const double AMP[3] = { 40, 300, 1500 };
        int ok = 0, n = 0;
        for(int v = 0; v < 12; v++)
        {
            chan_t c = CHAN_CLEAN;
            c.snr_db  = 20;
            c.pol     = (v & 1) ? -1 : 1;
            c.adc_ofs = (v & 2) ? 150 : -150;
            c.foff    = (v & 4) ? 0.10 : -0.10;
            c.amp     = AMP[v % 3];
            c.phase   = v / 12.0;
            c.seed    = 100u + (unsigned)(i * 12 + v);
            bool good = one(&s_burst[i], &s_exp[i], &c, true);
            ok += good; n++;
            if(good && (v == 0)) show(&got[0]);
        }
        verdict(ok == n, "%s: %d/%d", SYNTH[i].what, ok, n);
    }

    /* ---- clock error ---- */
    printf("\nClock error (SNR 20 dB, 5 sampling phases per message)\n");
    {
        static const double ERR[] = { 0.01, -0.01, 0.02, -0.02 };
        for(unsigned k = 0; k < sizeof(ERR) / sizeof(ERR[0]); k++)
        {
            int ok = 0, n = 0;
            for(int i = 0; i < N_SYNTH + N_REAL; i++)
                for(int v = 0; v < 5; v++)
                {
                    chan_t c = CHAN_CLEAN;
                    c.snr_db = 20; c.rate_err = ERR[k]; c.phase = v / 5.0;
                    c.pol = (v & 1) ? -1 : 1; c.seed = 300u + (unsigned)(i * 5 + v);
                    if(i < N_SYNTH) ok += one(&s_burst[i], &s_exp[i], &c, true);
                    else ok += one(&r_burst[i - N_SYNTH], &REAL[i - N_SYNTH].e, &c, true);
                    n++;
                }
            /* +/-2 % is shown for margin, +/-1 % is the requirement */
            if(fabs(ERR[k]) <= 0.011) verdict(ok == n, "sample rate %+.0f %%: %d/%d", ERR[k] * 100, ok, n);
            else printf("info  sample rate %+.0f %%: %d/%d\n", ERR[k] * 100, ok, n);
        }
    }

    /* ---- noise ---- */
    printf("\nNoise (240 bursts per line: all messages, random phase, both polarities)\n");
    {
        static const double SNR[] = { 16, 14, 12, 10, 8 };
        int lowest = 99;
        for(unsigned k = 0; k < sizeof(SNR) / sizeof(SNR[0]); k++)
        {
            chan_t c = CHAN_CLEAN;
            c.snr_db = SNR[k];
            int ok = rate(&c, 240, 7000u + k);
            if(ok >= 228 && lowest > (int) SNR[k] && (k == 0 || lowest == (int) SNR[k - 1]))
                lowest = (int) SNR[k];
            if(SNR[k] >= 14) verdict(ok >= 228, "SNR %2.0f dB: %d/240 (95 %% wanted)", SNR[k], ok);
            else printf("info  SNR %2.0f dB: %d/240\n", SNR[k], ok);
        }
        printf("info  lowest SNR with 95 %% of the bursts decoded: %d dB\n", lowest);
    }

    /* ---- audio path of a radio ---- */
    printf("\nBand-limited audio path (SNR 20 dB, clock +/-1 %%, 240 bursts per line)\n");
    {
        static const struct { double lp, hp; bool must; } AP[] =
        {
            { 8000, 300, true }, { 5000, 300, true }, { 5000, 1000, true },
            { 4000, 300, false }, { 3300, 300, false },
        };
        for(unsigned k = 0; k < sizeof(AP) / sizeof(AP[0]); k++)
        {
            chan_t c = CHAN_CLEAN;
            c.snr_db = 20; c.lp = AP[k].lp; c.hp = AP[k].hp; c.rate_err = 0.01;
            int ok = rate(&c, 240, 8000u + k);
            if(AP[k].must) verdict(ok >= 228, "low-pass %.0f Hz, high-pass %.0f Hz: %d/240", AP[k].lp, AP[k].hp, ok);
            else printf("info  low-pass %.0f Hz, high-pass %.0f Hz: %d/240\n", AP[k].lp, AP[k].hp, ok);
        }
    }

    /* ---- open squelch: strong hiss around the burst ---- */
    {
        chan_t c = CHAN_CLEAN;
        c.snr_db = 20; c.hiss = 2.0;
        int ok = rate(&c, 240, 9000u);
        verdict(ok >= 228, "hiss at twice the deviation before and after the burst: %d/240", ok);
    }

    /* ---- two bursts in adjacent slots, different level / offset / polarity ---- */
    {
        chan_t c1 = CHAN_CLEAN, c2 = CHAN_CLEAN;
        c1.snr_db = 20; c1.amp = 900; c1.foff = 0.15; c1.pre_ms = 10; c1.post_ms = 0.4;
        c2.snr_db = 20; c2.amp = 120; c2.foff = -0.15; c2.pol = -1; c2.pre_ms = 0.4; c2.seed = 2;
        rx_reset();
        rx_warm(&s_burst[0], &c1);
        int n = render(&s_burst[0], &c1, adc_buf, MAX_ADC);
        rx_feed(adc_buf, n);
        n = render(&s_burst[6], &c2, adc_buf, MAX_ADC);
        rx_feed(adc_buf, n);
        bool ok = (ngot == 2) && !diff_msg(&got[0], &s_exp[0], true) && !diff_msg(&got[1], &s_exp[6], true);
        verdict(ok, "two bursts 0.8 ms apart, 900 then 120 LSB, opposite offsets: %d message(s)", ngot);
    }

    /* ---- broken frame ---- */
    {
        burst_t bad;
        chan_t c = CHAN_CLEAN;
        make(&SHIP_A, 1, &p, &got[31]);
        modulate(&bad, &p, true);
        rx_reset();
        int n = render(&bad, &c, adc_buf, MAX_ADC);
        rx_feed(adc_buf, n);
        verdict(ngot == 0 && rx.n_ok == 0 && rx.n_bad == 1 && rx.n_sync == 1,
                "wrong CRC: nothing delivered (sync %lu, crc ok %lu, bad %lu)",
                (unsigned long) rx.n_sync, (unsigned long) rx.n_ok, (unsigned long) rx.n_bad);
        free(bad.w);
    }

    /* ---- unsupported type: CRC counted, nothing delivered ---- */
    {
        burst_t b4;
        chan_t c = CHAN_CLEAN;
        pay_begin(&p, 168, 4, 2275200);
        modulate(&b4, &p, false);
        rx_reset();
        int n = render(&b4, &c, adc_buf, MAX_ADC);
        rx_feed(adc_buf, n);
        verdict(ngot == 0 && rx.n_ok == 1 && rx.n_bad == 0,
                "message 4 (not supported): CRC counted, nothing delivered (crc ok %lu)",
                (unsigned long) rx.n_ok);
        free(b4.w);
    }

    /* ---- noise only ---- */
    printf("\nNoise only\n");
    {
        static const struct { const char *name; double sigma, lp, hp; int secs; } NO[] =
        {
            { "white noise, 300 LSB rms",                     300, 0,    0,   20 },
            { "white noise, 8 LSB rms",                       8,   0,    0,   20 },
            { "noise through a 5 kHz / 300 Hz audio path",    300, 5000, 300, 20 },
            { "noise through a 3.3 kHz / 1 kHz audio path",   300, 3300, 1000, 20 },
        };
        for(unsigned k = 0; k < sizeof(NO) / sizeof(NO[0]); k++)
        {
            rx_reset();
            for(int blk = 0; blk < NO[k].secs * 10; blk++)
            {
                chan_t c = CHAN_CLEAN;
                c.amp = 1.0; c.hiss = NO[k].sigma; c.lp = NO[k].lp; c.hp = NO[k].hp;
                c.pre_ms = 100; c.seed = 5000u + k * 1000u + (unsigned) blk;
                int n = render(NULL, &c, adc_buf, MAX_ADC);
                rx_feed(adc_buf, n);
            }
            verdict(ngot == 0 && rx.n_ok == 0,
                    "%d s of %s: %d message(s) (false sync %lu, bad %lu)", NO[k].secs, NO[k].name,
                    ngot, (unsigned long) rx.n_sync, (unsigned long) rx.n_bad);
        }
    }

    /* ---- rate out of range ---- */
    {
        ais_t t;
        bool r1 = ais_init(&t, 8000, on_msg, NULL);
        ngot = 0;
        for(int i = 0; i < 1000; i++) ais_sample(&t, (i & 1) ? 500 : -500);
        verdict(!r1 && ngot == 0 && ais_init(&t, 48000, NULL, NULL) && ais_init(&t, 38400, NULL, NULL),
                "ais_init refuses 8000 Hz, accepts 48000 and 38400 Hz");
    }

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASS", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
