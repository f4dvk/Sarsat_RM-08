/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Host bench of the satellite telemetry decoder (dec_sattlm.c): an AX.25
 * frame is built here, framed in HDLC, NRZI-coded, scrambled the G3RUH way
 * and shaped as the two levels an FM discriminator gives, then fed to the
 * decoder at 48 kHz -- the chain of a cubesat in reverse. Checks that the
 * frame comes back whole, at 9600, 4800 and 1200 Bd, and under noise.
 *
 *   make test_sattlm && ./test_sattlm
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/aprs_rx.h"
#include "rtx/decoders.h"

extern const decoder_t dec_sattlm;

static long long simTick = 0;
long long getTick(void) { return simTick; }

/* ---------------------------------------------------------- generator --- */

static uint8_t bits[40000];
static int     nbits;

static void putBit(int b) { if(nbits < (int) sizeof(bits)) bits[nbits++] = (uint8_t) (b & 1); }

/* HDLC: the frame with its FCS, bit stuffed, between flags */
static void hdlcFrame(const uint8_t *d, int n, int flagsBefore, int flagsAfter)
{
    for(int i = 0; i < flagsBefore; i++)
        for(int b = 0; b < 8; b++) putBit((0x7E >> b) & 1);

    int ones = 0;
    for(int i = 0; i < n; i++)
        for(int b = 0; b < 8; b++)              /* LSB first */
        {
            int bit = (d[i] >> b) & 1;
            putBit(bit);
            if(bit) { if(++ones == 5) { putBit(0); ones = 0; } }
            else      ones = 0;
        }

    for(int i = 0; i < flagsAfter; i++)
        for(int b = 0; b < 8; b++) putBit((0x7E >> b) & 1);
}

/* NRZI then the G3RUH scrambler, in place */
static void nrziScramble(int scram)
{
    int level = 0;
    uint32_t reg = 0;
    for(int i = 0; i < nbits; i++)
    {
        if(bits[i] == 0) level ^= 1;            /* a zero turns the line over */
        int out = level;
        if(scram)
        {
            out  = out ^ ((reg >> 11) & 1) ^ ((reg >> 16) & 1);
            reg  = ((reg << 1) | (uint32_t) out) & 0x1FFFFu;
        }
        bits[i] = (uint8_t) out;
    }
}

/* an AX.25 address field */
static void addr(uint8_t *p, const char *call, int ssid, int last)
{
    for(int i = 0; i < 6; i++)
    {
        char c = (i < (int) strlen(call)) ? call[i] : ' ';
        p[i] = (uint8_t) (c << 1);
    }
    p[6] = (uint8_t) (0x60 | (ssid << 1) | (last ? 1 : 0));
}

static int buildFrame(uint8_t *f, const char *src, const char *dst, const char *info)
{
    int n = 0;
    addr(f + n, dst, 0, 0); n += 7;
    addr(f + n, src, 1, 1); n += 7;
    f[n++] = 0x03;                              /* UI */
    f[n++] = 0xF0;                              /* no layer 3 */
    int k = (int) strlen(info);
    memcpy(f + n, info, (size_t) k); n += k;
    uint16_t fcs = aprs_fcs_residue(f, n);      /* residue of the frame = its FCS */
    f[n++] = (uint8_t) (fcs & 0xFF);
    f[n++] = (uint8_t) (fcs >> 8);
    return n;
}

/* the two levels of a discriminator, 12-bit ADC counts around mid-scale */
static int16_t *modulate(uint32_t rate, int baud, int amp, int noise, size_t *nOut)
{
    double  sps = (double) rate / (double) baud;
    size_t  n   = (size_t) ((double) nbits * sps) + (size_t) rate / 4;
    int16_t *s  = (int16_t *) calloc(n, sizeof(int16_t));
    size_t  k   = 0;
    for(; k < rate / 20; k++) s[k] = (int16_t) (2048 + (noise ? (rand() % (2 * noise) - noise) : 0));
    for(int i = 0; i < nbits; i++)
    {
        size_t to = (size_t) ((double) (i + 1) * sps) + rate / 20;
        for(; (k < to) && (k < n); k++)
        {
            int v = 2048 + (bits[i] ? amp : -amp);
            if(noise) v += rand() % (2 * noise) - noise;
            s[k] = (int16_t) ((v < 0) ? 0 : ((v > 4095) ? 4095 : v));
        }
    }
    for(; k < n; k++) s[k] = (int16_t) (2048 + (noise ? (rand() % (2 * noise) - noise) : 0));
    *nOut = n;
    return s;
}

/* ---------------------------------------------------------------- run --- */

static int run(int baud, int scram, int amp, int noise, const char *info, int quiet)
{
    const decoder_t *d = &dec_sattlm;
    uint8_t f[340];
    int     n = buildFrame(f, "F4DVK", "TLM", info);

    nbits = 0;
    hdlcFrame(f, n, 16, 4);
    nrziScramble(scram);

    size_t   ns;
    int16_t *s = modulate(d->rate, baud, amp, noise, &ns);

    dec_sattlm_setBaud((uint16_t) baud);
    declog_attach(DEC_SATTLM);
    if(!d->start(d->rate)) { printf("start failed\n"); free(s); return 0; }
    for(size_t i = 0; i < ns; i += 480)
    {
        size_t m = ((ns - i) < 480) ? (ns - i) : 480;
        d->feed(s + i, m);
        simTick += 10;
    }
    static declog_t log;
    declog_get(&log);
    const declog_t *l = &log;
    int ok = (l->n > 0);
    if(!quiet)
    {
        printf("%4d Bd %s amp %4d noise %4d : %s", baud, scram ? "G3RUH" : "plain ", amp, noise,
               ok ? "" : "nothing\n");
        if(ok)
        {
            printf("%s | ", l->e[0].line[0]);
            for(int i = 1; i < l->e[0].nlines; i++) printf("%s ", l->e[0].line[i]);
            printf("\n");
        }
    }
    d->stop();
    free(s);
    return ok;
}

int main(void)
{
    int fail = 0;

    printf("-- clean signal --\n");
    if(!run(9600, 1, 1200, 0, "T#042,123,045,200,010,255,10110011", 0)) fail++;
    if(!run(4800, 1, 1200, 0, "AAUSAT batt 7.4V temp 21C", 0)) fail++;
    if(!run(1200, 0, 1200, 0, "hello from orbit", 0)) fail++;

    printf("-- binary housekeeping --\n");
    if(!run(9600, 1, 1200, 0, "\x01\x02\x80\xFE\x7F\x10\x20\x30", 0)) fail++;

    printf("-- noise --\n");
    for(int nz = 100; nz <= 700; nz += 200)
    {
        int ok = 0;
        for(int t = 0; t < 10; t++) { srand(1234 + t); ok += run(9600, 1, 1200, nz, "T#001,10,20,30,40,50,00000000", 1); }
        printf("9600 Bd noise %4d : %d/10 frames\n", nz, ok);
        if((nz <= 300) && (ok < 8)) fail++;
    }

    printf(fail ? "\nFAIL (%d)\n" : "\nall good\n", fail);
    return fail ? 1 : 0;
}
