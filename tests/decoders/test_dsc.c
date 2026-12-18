/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Host test of the DSC / ATIS receiver (dsc.c).
 *
 *   make -f Makefile.dsc && ./test_dsc
 *
 * An encoder written from ITU-R M.493 / ETSI EN 300 698 annex B, on its own
 * (it shares no code with dsc.c: the ten-unit words come from a table of
 * zero counts, the sequence is built as a DX row and an RX row), builds the
 * calls from field values. The words are sent as 1200 Bd continuous-phase
 * FSK, 1300 Hz (Y = 1) / 2100 Hz (B = 0), into a 12-bit ADC model, through
 * dec_sample() of decoder.h as in the firmware, then into dsc_sample().
 *
 * Cross-check of the encoder: REF[] holds the bit streams printed by the
 * reference generators of the F4HWN firmware (App/apps/atisdscrx/test/dsc.py
 * bits() for its test calls "distress", "dist_ack", "safety" and "routine";
 * App/apps/atisrx/test/atis.py bits() for the identity 9244038075, the call
 * sign PC8075 of the example of EN 300 698 annex C, error check 110). The
 * encoder below must give the same bits, dot pattern included.
 */
#include "protocols/DECODERS/dsc.h"
#include "protocols/DECODERS/decoder.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ================================================================ encoder */

#define MAXW 128                  /* ten-unit words of a sequence */

typedef struct { uint16_t w[MAXW]; int n; int chars; } seq_t;

/* ten-unit word of a symbol: bit i = i-th element sent (1 = Y). Information
 * bits least significant first, then the count of B elements, MSB first. */
static uint16_t word(int v)
{
    static const int ZEROS4[16] = { 4, 3, 3, 2, 3, 2, 2, 1, 3, 2, 2, 1, 2, 1, 1, 0 };
    int z = ZEROS4[v & 15] + ZEROS4[(v >> 4) & 7] - 1;   /* 7 bits: the 8th is not a zero */
    uint16_t w = (uint16_t) (v & 127);
    if(z & 4) w |= 1u << 7;
    if(z & 2) w |= 1u << 8;
    if(z & 1) w |= 1u << 9;
    return w;
}

typedef struct { int c[40]; int n; } chars_t;

static void put(chars_t *c, int v) { c->c[c->n++] = v; }

/* a digit string, two digits per symbol, padded with a 0 */
static void putDigits(chars_t *c, const char *s)
{
    while(*s)
    {
        int a = *s++ - '0', b = 0;
        if(*s) b = *s++ - '0';
        put(c, a * 10 + b);
    }
}

/* quadrant, latitude ddmm, longitude dddmm */
static void putPos(chars_t *c, int latDeg, int latMin, char ns, int lonDeg, int lonMin, char ew)
{
    char s[16];
    int q = ((ns == 'S') ? 2 : 0) + ((ew == 'W') ? 1 : 0);
    snprintf(s, sizeof(s), "%d%02d%02d%03d%02d", q, latDeg, latMin, lonDeg, lonMin);
    putDigits(c, s);
}

static void putChannel(chars_t *c, int ch, bool txFill)
{
    put(c, 90); put(c, ch / 100); put(c, ch % 100);
    if(txFill) { put(c, 126); put(c, 126); put(c, 126); }
}

/* EOS and ECC, then the stream: DX row 125 x6, A, A, I.., EOS, ECC, EOS, EOS;
 * RX row 111..104, A, A, I.., EOS, ECC; sent DX RX DX RX ... */
static void build(const chars_t *in, int eos, seq_t *q)
{
    int dx[64], rx[64], n = 0, m = 0, ecc = 0;
    for(int i = 0; i < 6; i++) dx[n++] = 125;
    for(int i = 0; i < 8; i++) rx[m++] = 111 - i;
    dx[n++] = in->c[0];
    rx[m++] = in->c[0];
    for(int i = 0; i < in->n; i++) { dx[n++] = in->c[i]; rx[m++] = in->c[i]; ecc ^= in->c[i]; }
    ecc ^= eos;
    dx[n++] = eos; dx[n++] = ecc; dx[n++] = eos; dx[n++] = eos;
    rx[m++] = eos; rx[m++] = ecc;
    if(n != m) { printf("encoder: rows differ\n"); exit(2); }
    q->n = 0;
    for(int i = 0; i < n; i++) { q->w[q->n++] = word(dx[i]); q->w[q->n++] = word(rx[i]); }
    q->chars = in->n + 2;
}

/* stream index of the DX / RX copy of character k (0 = format specifier) */
static int dxAt(int k) { return 14 + 2 * k; }
static int rxAt(int k) { return 19 + 2 * k; }

/* ---- the calls, from field values ---- */

static void encDistress(seq_t *q, const char *mmsi, int nature, int latDeg, int latMin, char ns,
                        int lonDeg, int lonMin, char ew, int hh, int mm, int subs)
{
    chars_t c = { .n = 0 };
    put(&c, 112);
    putDigits(&c, mmsi);
    put(&c, nature);
    if(latDeg < 0) putDigits(&c, "9999999999"); else putPos(&c, latDeg, latMin, ns, lonDeg, lonMin, ew);
    put(&c, hh); put(&c, mm);
    put(&c, subs);
    build(&c, 127, q);
}

static void encDistressAck(seq_t *q, const char *self, const char *ship, int nature, int latDeg,
                           int latMin, char ns, int lonDeg, int lonMin, char ew, int hh, int mm, int subs)
{
    chars_t c = { .n = 0 };
    put(&c, 116); put(&c, 112);
    putDigits(&c, self);
    put(&c, 110);
    putDigits(&c, ship);
    put(&c, nature);
    putPos(&c, latDeg, latMin, ns, lonDeg, lonMin, ew);
    put(&c, hh); put(&c, mm);
    put(&c, subs);
    build(&c, 127, q);
}

static void encIndividual(seq_t *q, const char *dest, int cat, const char *self, int tc1, int tc2,
                          int ch, bool txFill, int eos)
{
    chars_t c = { .n = 0 };
    put(&c, 120);
    putDigits(&c, dest);
    put(&c, cat);
    putDigits(&c, self);
    put(&c, tc1); put(&c, tc2);
    putChannel(&c, ch, txFill);
    build(&c, eos, q);
}

static void encAllShips(seq_t *q, int cat, const char *self, int tc1, int tc2, int ch, bool txFill)
{
    chars_t c = { .n = 0 };
    put(&c, 116); put(&c, cat);
    putDigits(&c, self);
    put(&c, tc1); put(&c, tc2);
    putChannel(&c, ch, txFill);
    build(&c, 127, q);
}

static void encArea(seq_t *q, const char *area, int cat, const char *self, int tc1, int tc2, int ch)
{
    chars_t c = { .n = 0 };
    put(&c, 102);
    putDigits(&c, area);
    put(&c, cat);
    putDigits(&c, self);
    put(&c, tc1); put(&c, tc2);
    putChannel(&c, ch, true);
    build(&c, 127, q);
}

/* ATIS identity of a call sign (EN 300 698 B.1.11): 9, MID, the number of
 * the second letter (A = 01), the four digits */
static void atisIdentity(const char *call, int mid, char *id)
{
    snprintf(id, 11, "9%03d%02d%s", mid, call[1] - 'A' + 1, call + 2);
}

static void encAtis(seq_t *q, const char *identity)
{
    chars_t c = { .n = 0 };
    put(&c, 121);
    putDigits(&c, identity);
    build(&c, 127, q);
}

/* ============================================================== bit stream */

#define MAXBITS 4096
typedef struct { uint8_t b[MAXBITS]; int n; } bits_t;

static void addDots(bits_t *o) { for(int i = 0; i < 20; i++) o->b[o->n++] = (uint8_t) (i & 1); }

static void addSeq(bits_t *o, const seq_t *q)
{
    for(int i = 0; i < q->n; i++)
        for(int k = 0; k < 10; k++) o->b[o->n++] = (uint8_t) ((q->w[i] >> k) & 1u);
}

/* ---- reference bit streams (F4HWN test/dsc.py and test/atis.py), 4 bits
 * per hex digit, the first bit sent in the most significant one ---- */
static const struct { const char *name; int nbits; const char *hex; } REF[] = {
    { "dsc.py distress", 540,
      "55555be7d9be5dabe6dabe4dbbe75abe55b0f25b0f05c6903c6303c615a40d58c01d8596c3521807f8a5b0b486a17e26902d71285c51a4271c4fe3148949cfe3f8fe225" },
    { "dsc.py dist_ack", 680,
      "55555be7d9be5dabe6dabe4dbbe75abe55b2ee5b2ec5c0f0bb01cbb6903cd2c0778da401f4b769e369007631da615a40d58c01d8596c3521807f8a5b0b486a17e26902d71285c51a4271c4fe3141349cfe3f8fe04d" },
    { "dsc.py safety", 480,
      "55555be7d9be5dabe6dabe4dbbe75abe55b2ee5b2ec5c36cbb01cbb690dbd2c0778da401f4b271e37e4075ac9c01df9c316bfe007e4f0cfe3f8fe393" },
    { "dsc.py routine", 580,
      "55555be7d9be5dabe6dabe4dbbe75abe55b1ee5b1ec5c6907b8b07be8da4b4e2c3cfa3272d3690f36309c615a40d58c01d85270357e4075ac9c01df91356bae8076304daeabaae98c" },
    { "atis.py PC8075 (annex C)", 360,
      "55555be7d9be5dabe6dabe4dbbe75abe55b9ea5b9e85c3ae7a3527ac14eb0b4d4d2f05fe02d76b4bfe3f8fe1da" },
};

static int failures = 0;

static void verdict(const char *name, bool ok)
{
    printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    if(!ok) failures++;
}

static bool sameAsRef(int r, const seq_t *q)
{
    bits_t b = { .n = 0 };
    addDots(&b);
    addSeq(&b, q);
    if(b.n != REF[r].nbits) { printf("  %d bits, reference %d\n", b.n, REF[r].nbits); return false; }
    for(int i = 0; i < b.n; i++)
    {
        char h = REF[r].hex[i / 4];
        int v = (h <= '9') ? h - '0' : h - 'a' + 10;
        if(((v >> (3 - (i & 3))) & 1) != b.b[i]) { printf("  bit %d differs\n", i); return false; }
    }
    return true;
}

/* ================================================================= channel */

static uint32_t rng = 12345u;
static double uniform(void)
{
    rng = rng * 1664525u + 1013904223u;
    return ((rng >> 8) + 0.5) / 16777216.0;
}
static double gauss(void)
{
    return sqrt(-2.0 * log(uniform())) * cos(2.0 * M_PI * uniform());
}

typedef struct
{
    uint32_t rate;       /* Hz                                               */
    double   amp;        /* tone amplitude, ADC LSB                          */
    double   noise;      /* white noise during the call, rms, ADC LSB        */
    double   hiss;       /* noise before and after the call (no carrier)     */
    double   dc;         /* ADC offset from mid-scale, LSB                   */
    double   twistDb;    /* level of the 2100 Hz tone against the 1300 Hz    */
    double   step;       /* gain applied from the middle of the call on      */
    double   clock;      /* transmitter bit clock error, 1e-2 = +1 %         */
}
chan_t;

static const chan_t CLEAN = { 48000, 400, 0, 0, 0, 0, 1, 0 };

/* ---- receiver under test ---- */
#define MAXMSG 8
static dsc_t     rx;
static dec_dc_t  rxDc;
static dsc_msg_t got[MAXMSG];
static int       nGot;

static void onMsg(const dsc_msg_t *m, void *user)
{
    (void) user;
    if(nGot < MAXMSG) got[nGot] = *m;
    nGot++;
}

static void rxStart(uint32_t rate)
{
    memset(&rxDc, 0, sizeof(rxDc));
    nGot = 0;
    if(!dsc_init(&rx, rate, onMsg, NULL)) { printf("dsc_init refused %u\n", (unsigned) rate); exit(2); }
}

/* one ADC sample: 12 bits around mid-scale, then as dec_*.c does */
static void adc(double v, double dc)
{
    double a = floor(2048.0 + dc + v + 0.5);
    if(a < 0) a = 0;
    if(a > 4095) a = 4095;
    dsc_sample(&rx, dec_sample(&rxDc, (int16_t) a));
}

static void sendNoise(const chan_t *c, double rms, double seconds)
{
    int n = (int) (seconds * c->rate);
    for(int i = 0; i < n; i++) adc(rms * gauss(), c->dc);
}

static double txPhase;

static void sendBits(const chan_t *c, const bits_t *b)
{
    double spb = c->rate / (1200.0 * (1.0 + c->clock));
    int n = (int) (b->n * spb);
    double aB = pow(10.0, c->twistDb / 20.0);
    for(int i = 0; i < n; i++)
    {
        int bit = b->b[(int) (i / spb)];
        txPhase += 2.0 * M_PI * (bit ? 1300.0 : 2100.0) / c->rate;
        if(txPhase > 2.0 * M_PI) txPhase -= 2.0 * M_PI;
        double g = c->amp * ((i > n / 2) ? c->step : 1.0) * (bit ? 1.0 : aB);
        adc(g * sin(txPhase) + c->noise * gauss(), c->dc);
    }
}

/* a transmission: hiss, dot pattern, the sequence, hiss */
static void sendCall(const chan_t *c, const seq_t *q, bool dots)
{
    bits_t b = { .n = 0 };
    if(dots) addDots(&b);
    addSeq(&b, q);
    sendBits(c, &b);
}

static void play(const chan_t *c, const seq_t *q)
{
    rxStart(c->rate);
    sendNoise(c, c->hiss, 0.3);
    sendCall(c, q, true);
    sendNoise(c, c->hiss, 0.3);
}

/* ============================================================ expectations */

typedef struct
{
    int kind, format, category, eos;
    const char *self; int mid;
    const char *dest; bool area;
    int tc1, tc2;
    bool distress; const char *ship; int nature, subs;
    bool pos; double lat, lon;          /* degrees */
    bool time; int hh, mm;
    bool hasCh; int ch;
    const char *call;
}
exp_t;

#define CHK(cond, ...) do { if(!(cond)) { printf("  "); printf(__VA_ARGS__); printf("\n"); ok = false; } } while(0)

static bool sameFields(const dsc_msg_t *m, const exp_t *e, bool eccOk)
{
    bool ok = true;
    CHK(m->kind == e->kind, "kind %d", m->kind);
    CHK(m->ecc_ok == eccOk, "ecc_ok %d", m->ecc_ok);
    CHK(m->format == e->format, "format %d", m->format);
    CHK(m->category == e->category, "category %d", m->category);
    CHK(m->eos == e->eos, "eos %d", m->eos);
    CHK(strcmp(m->self, e->self) == 0, "self '%s'", m->self);
    CHK(m->mid == e->mid, "mid %d", m->mid);
    CHK(m->has_dest == (e->dest != NULL), "has_dest %d", m->has_dest);
    if(e->dest) CHK(strcmp(m->dest, e->dest) == 0, "dest '%s'", m->dest);
    CHK(m->dest_is_area == e->area, "dest_is_area %d", m->dest_is_area);
    CHK(m->tc1 == e->tc1, "tc1 %d", m->tc1);
    CHK(m->tc2 == e->tc2, "tc2 %d", m->tc2);
    CHK(m->has_distress == e->distress, "has_distress %d", m->has_distress);
    if(e->distress)
    {
        CHK(strcmp(m->distress_id, e->ship) == 0, "distress_id '%s'", m->distress_id);
        CHK(m->nature == e->nature, "nature %d", m->nature);
        CHK(m->subsequent == e->subs, "subsequent %d", m->subsequent);
    }
    CHK(m->pos_valid == e->pos, "pos_valid %d", m->pos_valid);
    if(e->pos)
    {
        CHK(m->lat_e5 == (int32_t) lround(e->lat * 1e5), "lat %ld", (long) m->lat_e5);
        CHK(m->lon_e5 == (int32_t) lround(e->lon * 1e5), "lon %ld", (long) m->lon_e5);
    }
    CHK(m->time_valid == e->time, "time_valid %d", m->time_valid);
    if(e->time) CHK((m->hour == e->hh) && (m->minute == e->mm), "time %02d:%02d", m->hour, m->minute);
    CHK(m->has_channel == e->hasCh, "has_channel %d", m->has_channel);
    if(e->hasCh) CHK(m->channel == e->ch, "channel %d", m->channel);
    CHK(strcmp(m->call, e->call ? e->call : "") == 0, "call '%s'", m->call);
    return ok;
}

/* exactly one call, with the expected fields */
static bool one(const exp_t *e, bool eccOk)
{
    if(nGot != 1) { printf("  %d calls delivered (sync %u, drop %u)\n", nGot,
                           (unsigned) rx.n_sync, (unsigned) rx.n_drop); return false; }
    return sameFields(&got[0], e, eccOk);
}

/* ---- the test calls (made-up identities) ---- */
#define NCALL 6
static seq_t SEQ[NCALL];
static const char *NAME[NCALL] = { "distress alert", "routine individual", "all ships safety",
                                   "ATIS", "distress ack", "area urgency" };
static char atisId[11];

static const exp_t EXP[NCALL] = {
    /* (a) MAYDAY from 227006480: sinking, 43 18.00 N 005 22.00 E at 14:35 UTC */
    { DSC_KIND_DSC, 112, 112, 127, "227006480", 227, NULL, false, DSC_NONE, DSC_NONE,
      true, "227006480", 105, 100, true, 43.0 + 18.0 / 60.0, 5.0 + 22.0 / 60.0, true, 14, 35, false, 0, NULL },
    /* (b) 227006480 calls 228123456, routine, F3E simplex, channel 72, ack requested */
    { DSC_KIND_DSC, 120, 100, 117, "227006480", 227, "228123456", false, 100, 126,
      false, NULL, 0, 0, false, 0, 0, false, 0, 0, true, 72, NULL },
    /* (c) coast station 002275300 to all ships, safety, channel 67 */
    { DSC_KIND_DSC, 116, 108, 127, "002275300", 227, NULL, false, 100, 126,
      false, NULL, 0, 0, false, 0, 0, false, 0, 0, true, 67, NULL },
    /* (d) ATIS of FM1234, MID 227 */
    { DSC_KIND_ATIS, 121, DSC_NONE, 127, "9227131234", 227, NULL, false, DSC_NONE, DSC_NONE,
      false, NULL, 0, 0, false, 0, 0, false, 0, 0, false, 0, "FM1234" },
    /* (e) 002275300 acknowledges a distress of 235899981 at 50 06.00 S 120 59.00 W, 23:59 */
    { DSC_KIND_DSC, 116, 112, 127, "002275300", 227, NULL, false, 110, DSC_NONE,
      true, "235899981", 110, 100, true, -(50.0 + 6.0 / 60.0), -(120.0 + 59.0 / 60.0), true, 23, 59, false, 0, NULL },
    /* (f) 211234560 to the ships in an area, urgency, channel 1016 */
    { DSC_KIND_DSC, 102, 110, 127, "211234560", 211, "0480050302", true, 100, 126,
      false, NULL, 0, 0, false, 0, 0, false, 0, 0, true, 1016, NULL },
};

static void makeCalls(void)
{
    encDistress(&SEQ[0], "227006480", 105, 43, 18, 'N', 5, 22, 'E', 14, 35, 100);
    encIndividual(&SEQ[1], "228123456", 100, "227006480", 100, 126, 72, true, 117);
    encAllShips(&SEQ[2], 108, "002275300", 100, 126, 67, true);
    atisIdentity("FM1234", 227, atisId);
    encAtis(&SEQ[3], atisId);
    encDistressAck(&SEQ[4], "002275300", "235899981", 110, 50, 6, 'S', 120, 59, 'W', 23, 59, 100);
    encArea(&SEQ[5], "0480050302", 110, "211234560", 100, 126, 1016);
}

static void badWord(seq_t *q, int at) { q->w[at] ^= 1u << (at % 7); }   /* check bits now wrong */

/* ==================================================================== main */

int main(void)
{
    char name[160];
    seq_t q;

    printf("sizeof(dsc_t) = %u bytes, sizeof(dsc_msg_t) = %u bytes\n",
           (unsigned) sizeof(dsc_t), (unsigned) sizeof(dsc_msg_t));
    verdict("sizeof(dsc_t) under 1536 bytes", sizeof(dsc_t) < 1536);

    /* ---- ten-unit code ---- */
    {
        bool ok = true;
        for(int v = 0; v < 128; v++)
        {
            if(dsc_symbol(word(v)) != v) ok = false;
            for(int k = 0; k < 10; k++) if(dsc_symbol(word(v) ^ (1u << k)) != DSC_NONE) ok = false;
        }
        verdict("ten-unit code: 128 symbols, every single bit error detected", ok);
    }

    /* ---- encoder against the F4HWN reference generators ---- */
    encDistress(&q, "227006480", 105, 43, 18, 'N', 5, 22, 'E', 14, 35, 100);
    verdict("encoder = dsc.py 'distress' bit for bit", sameAsRef(0, &q));
    encDistressAck(&q, "002275300", "227006480", 105, 43, 18, 'N', 5, 22, 'E', 14, 35, 100);
    verdict("encoder = dsc.py 'dist_ack' bit for bit", sameAsRef(1, &q));
    encAllShips(&q, 108, "002275300", 100, 126, 67, false);
    verdict("encoder = dsc.py 'safety' bit for bit", sameAsRef(2, &q));
    encIndividual(&q, "228123456", 100, "227006480", 100, 126, 72, false, 117);
    verdict("encoder = dsc.py 'routine' bit for bit", sameAsRef(3, &q));
    {
        char id[11];
        atisIdentity("PC8075", 244, id);
        encAtis(&q, id);
        verdict("encoder = atis.py PC8075 / 9244038075 (EN 300 698 annex C) bit for bit",
                (strcmp(id, "9244038075") == 0) && sameAsRef(4, &q));
    }

    makeCalls();

    /* ---- every call, clean and through a rough channel, 48 kS/s ---- */
    static const chan_t ROUGH = { 48000, 300, 30, 500, 350, -3, 0.3, 0 };
    for(int i = 0; i < NCALL; i++)
    {
        play(&CLEAN, &SEQ[i]);
        snprintf(name, sizeof(name), "%s: clean, 48 kS/s", NAME[i]);
        verdict(name, one(&EXP[i], true));
        play(&ROUGH, &SEQ[i]);
        snprintf(name, sizeof(name), "%s: noise 30 rms on 300, hiss around, DC +350, 2100 Hz -3 dB, level x0.3 mid-call",
                 NAME[i]);
        verdict(name, one(&EXP[i], true));
    }

    /* ---- sample rates ---- */
    static const uint32_t RATES[] = { 9600, 11025, 12000, 16000, 19200, 22050, 24000, 32000, 44100, 48000 };
    for(unsigned i = 0; i < sizeof(RATES) / sizeof(RATES[0]); i++)
    {
        chan_t c = CLEAN;
        c.rate = RATES[i];
        c.noise = 40; c.hiss = 300; c.dc = -200;
        bool ok = true;
        for(int k = 0; k < NCALL; k++) { play(&c, &SEQ[k]); if(!one(&EXP[k], true)) ok = false; }
        snprintf(name, sizeof(name), "all calls at %u S/s", (unsigned) RATES[i]);
        verdict(name, ok);
    }
    {
        dsc_t t;
        verdict("dsc_init refuses 8000 and 96000 S/s", !dsc_init(&t, 8000, NULL, NULL) && !dsc_init(&t, 96000, NULL, NULL));
    }

    /* ---- levels, twist, clock ---- */
    static const struct { const char *what; chan_t c; } CH[] = {
        { "3 LSB of tone",                     { 48000, 3, 0, 0, 0, 0, 1, 0 } },
        { "clipped (5000 LSB on a 12-bit ADC)", { 48000, 5000, 0, 0, 0, 0, 1, 0 } },
        { "level x8 mid-call",                 { 48000, 100, 10, 0, 0, 0, 8, 0 } },
        { "2100 Hz 6 dB down (de-emphasis)",   { 48000, 400, 40, 300, 0, -6, 1, 0 } },
        { "2100 Hz 9 dB down",                 { 48000, 400, 20, 300, 0, -9, 1, 0 } },
        { "2100 Hz 12 dB down",                { 48000, 400, 10, 300, 0, -12, 1, 0 } },
        { "2100 Hz 4.2 dB up (pre-emphasis, flat audio)", { 48000, 400, 40, 300, 0, 4.2, 1, 0 } },
        { "2100 Hz 8 dB up",                   { 48000, 400, 40, 300, 0, 8, 1, 0 } },
        { "bit clock +1 %",                    { 48000, 400, 40, 300, 0, 0, 1, 0.01 } },
        { "bit clock -1 %",                    { 48000, 400, 40, 300, 0, 0, 1, -0.01 } },
        { "DC -1200 LSB, full-scale hiss around", { 48000, 400, 40, 1500, -1200, 0, 1, 0 } },
    };
    for(unsigned i = 0; i < sizeof(CH) / sizeof(CH[0]); i++)
    {
        bool ok = true;
        for(int k = 0; k < NCALL; k++) { play(&CH[i].c, &SEQ[k]); if(!one(&EXP[k], true)) ok = false; }
        snprintf(name, sizeof(name), "all calls: %s", CH[i].what);
        verdict(name, ok);
    }

    /* ---- time diversity ---- */
    static const chan_t MILD = { 48000, 400, 40, 300, 100, 0, 1, 0 };
    for(int i = 0; i < NCALL; i++)
    {
        bool ok = true;
        q = SEQ[i];                                    /* every DX copy lost */
        for(int k = 0; k < q.chars; k++) badWord(&q, dxAt(k));
        badWord(&q, 12);
        play(&MILD, &q);
        if(!one(&EXP[i], true)) { printf("  (DX copies lost)\n"); ok = false; }

        q = SEQ[i];                                    /* every RX copy lost */
        for(int k = 0; k < q.chars; k++) badWord(&q, rxAt(k));
        badWord(&q, 17);
        play(&MILD, &q);
        if(!one(&EXP[i], true)) { printf("  (RX copies lost)\n"); ok = false; }

        q = SEQ[i];                                    /* DX and RX in turn */
        for(int k = 0; k < q.chars; k++) badWord(&q, (k & 1) ? dxAt(k) : rxAt(k));
        play(&MILD, &q);
        if(!one(&EXP[i], true)) { printf("  (alternate copies lost)\n"); ok = false; }

        q = SEQ[i];                                    /* a burst: 5 symbols in a row */
        for(int k = 0; k < 5; k++) badWord(&q, 24 + k);
        play(&MILD, &q);
        if(!one(&EXP[i], true)) { printf("  (burst of 5 symbols)\n"); ok = false; }

        snprintf(name, sizeof(name), "%s: DX copies lost / RX copies lost / alternate / burst of 5", NAME[i]);
        verdict(name, ok);
    }

    /* ---- phasing ---- */
    {
        bool ok = true;
        for(int i = 0; i < NCALL; i++)
        {
            q = SEQ[i];                                /* no DX 125 at all: three RX */
            for(int k = 0; k < 12; k += 2) badWord(&q, k);
            play(&MILD, &q);
            if(!one(&EXP[i], true)) ok = false;
        }
        verdict("all calls: the six DX 125 lost (phasing on three RX)", ok);

        ok = true;
        for(int i = 0; i < NCALL; i++)
        {
            q = SEQ[i];                                /* phasing found at the very end only */
            for(int k = 0; k < 9; k++) badWord(&q, k);
            play(&MILD, &q);
            if(!one(&EXP[i], true)) ok = false;
        }
        verdict("all calls: the first 9 phasing symbols lost", ok);

        ok = true;
        for(int i = 0; i < NCALL; i++)
        {
            q = SEQ[i];                                /* the four format specifiers but one */
            badWord(&q, 12); badWord(&q, 14); badWord(&q, 19);
            play(&MILD, &q);
            if(!one(&EXP[i], true)) ok = false;
            q = SEQ[i];
            badWord(&q, 14); badWord(&q, 17); badWord(&q, 19);
            play(&MILD, &q);
            if(!one(&EXP[i], true)) ok = false;
        }
        verdict("all calls: three of the four format specifiers lost", ok);
    }

    /* ---- what must not be delivered, or with the flag ---- */
    {
        bool ok = true;
        for(int i = 0; i < NCALL; i++)
        {
            q = SEQ[i];                                /* both copies of a character */
            badWord(&q, dxAt(3)); badWord(&q, rxAt(3));
            play(&MILD, &q);
            if(nGot != 0) { printf("  %s: %d delivered\n", NAME[i], nGot); ok = false; }
        }
        verdict("all calls: a character lost in both copies -> nothing", ok);

        ok = true;
        for(int i = 0; i < NCALL; i++)
        {
            q = SEQ[i];                                /* wrong ECC, valid words, both copies */
            int e = q.chars - 1;
            uint16_t w = word(dsc_symbol(q.w[dxAt(e)]) ^ 1);
            q.w[dxAt(e)] = w; q.w[rxAt(e)] = w;
            play(&MILD, &q);
            if(!one(&EXP[i], false)) ok = false;
            if((rx.n_msg != 0) || (rx.n_ecc_bad != 1)) { printf("  counters\n"); ok = false; }
        }
        verdict("all calls: wrong ECC -> delivered once with ecc_ok = false", ok);

        ok = true;
        for(int i = 0; i < NCALL; i++)
        {
            q = SEQ[i];                                /* a DX copy turned into another valid symbol */
            q.w[dxAt(4)] = word(dsc_symbol(q.w[dxAt(4)]) ^ 3);
            play(&MILD, &q);
            if(!one(&EXP[i], true)) ok = false;
            q = SEQ[i];                                /* the same in the RX copy: the DX copy is used */
            q.w[rxAt(4)] = word(dsc_symbol(q.w[rxAt(4)]) ^ 3);
            play(&MILD, &q);
            if(!one(&EXP[i], true)) ok = false;
        }
        verdict("all calls: one copy turned into another valid symbol -> the copy fitting the ECC", ok);
    }

    /* ---- several calls in a row ---- */
    {
        bool ok = true;
        rxStart(48000);
        sendNoise(&MILD, MILD.hiss, 0.2);
        sendCall(&MILD, &SEQ[0], true);                /* a distress attempt: no gap, */
        sendCall(&MILD, &SEQ[0], false);               /* no dot pattern in between   */
        sendCall(&MILD, &SEQ[0], false);
        sendNoise(&MILD, MILD.hiss, 0.2);
        sendCall(&MILD, &SEQ[3], true);
        sendNoise(&MILD, MILD.hiss, 0.05);
        sendCall(&MILD, &SEQ[1], true);
        sendNoise(&MILD, MILD.hiss, 0.2);
        if(nGot != 5) { printf("  %d calls delivered\n", nGot); ok = false; }
        else
        {
            for(int i = 0; i < 3; i++) if(!sameFields(&got[i], &EXP[0], true)) ok = false;
            if(!sameFields(&got[3], &EXP[3], true) || !sameFields(&got[4], &EXP[1], true)) ok = false;
        }
        verdict("three distress alerts back to back, an ATIS, a routine call: 5 calls, in order", ok && (rx.n_msg == 5));
    }

    /* ---- noise ---- */
    {
        chan_t c = CLEAN;
        rxStart(48000);
        sendNoise(&c, 600, 20.0);                      /* open squelch hiss */
        sendNoise(&c, 3, 5.0);                         /* quiet carrier     */
        unsigned sync = (unsigned) rx.n_sync;
        verdict("25 s of noise: nothing delivered", (nGot == 0) && (rx.n_msg == 0) && (rx.n_ecc_bad == 0));

        rxStart(48000);                                /* random 1200 Bd FSK data */
        bits_t b;
        for(int k = 0; k < 6; k++)
        {
            b.n = MAXBITS;
            for(int i = 0; i < b.n; i++) b.b[i] = (uint8_t) (uniform() < 0.5);
            sendBits(&c, &b);
        }
        snprintf(name, sizeof(name), "20 s of random FSK bits: nothing delivered (phasing found %u + %u times)",
                 sync, (unsigned) rx.n_sync);
        verdict(name, (nGot == 0) && (rx.n_msg == 0) && (rx.n_ecc_bad == 0));
    }

    /* ---- sensitivity (information, and a floor) ---- */
    {
        static const double NOISE[] = { 200, 300, 400, 500, 600, 800 };
        int first = 0, bad = 0;
        static uint8_t EXPCH[NCALL][DSC_MAX_CHARS];
        for(int i = 0; i < NCALL; i++)             /* the characters, from a clean run */
        {
            play(&CLEAN, &SEQ[i]);
            memcpy(EXPCH[i], got[0].chars, DSC_MAX_CHARS);
        }
        printf("calls decoded out of 60 (10 of each), tone 400 LSB, white noise at 48 kS/s:\n ");
        for(unsigned n = 0; n < sizeof(NOISE) / sizeof(NOISE[0]); n++)
        {
            chan_t c = CLEAN;
            c.noise = NOISE[n]; c.hiss = 600;
            int good = 0, flagged = 0, wrong = 0;
            for(int r = 0; r < 10; r++)
                for(int i = 0; i < NCALL; i++)
                {
                    play(&c, &SEQ[i]);
                    if(nGot == 0) continue;
                    if(nGot == 1 && !got[0].ecc_ok) flagged++;
                    else if(nGot == 1 && memcmp(got[0].chars, EXPCH[i], got[0].n_chars) == 0) good++;
                    else wrong++;
                }
            /* noise in the 24 kHz Nyquist band -> tone power over noise in 3 kHz */
            double snr = 10.0 * log10((400.0 * 400.0 / 2.0) / (NOISE[n] * NOISE[n] * 3000.0 / 24000.0));
            printf(" %4.0f rms (%+5.1f dB in 3 kHz): %2d good, %d flagged ecc_ok = false, %d wrong with ecc_ok = true\n ",
                   NOISE[n], snr, good, flagged, wrong);
            if(n == 0) first = good;
            bad += wrong;
        }
        printf("\n");
        verdict("sensitivity: 60 of 60 at 200 rms, no wrong call given as good at any level", (first == 60) && (bad == 0));
    }

    printf("%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
