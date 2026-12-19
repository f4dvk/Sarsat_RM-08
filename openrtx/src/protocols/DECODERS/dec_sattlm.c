/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_sattlm.c -- satellite telemetry: AX.25 frames carried by direct FSK,
 * the way most cubesats send their housekeeping data.
 *
 * Modes of the amateur satellites and what this radio can do with them:
 *   AFSK 1200 Bd AX.25 ....... the APRS decoder (ISS, PSAT, NO-84...)
 *   FSK 9600 Bd G3RUH ........ here: the mode of most cubesats
 *   GFSK 4800 Bd ............. here (the rate of the RS41 sondes)
 *   FSK 1200 Bd, no scrambler  here (baseband, not Bell-202 tones)
 *   CW beacon ................ the CW decoder
 *   SSTV ..................... the SSTV decoder
 *   BPSK 1200 (FUNcube), GMSK, LoRa ... out of reach: they need SSB or a
 *                              wider path than the FM detector gives.
 *
 * Chain, on the flat discriminator audio at 48 kHz (the tap the sondes use;
 * 9600 Bd needs the audio the speech filter would cut):
 *   raw ADC -> DC removal -> 3-tap smoothing -> bit PLL (sonde_demod, the
 *   DireWolf-style accumulator) -> G3RUH descrambler (x^17 + x^12 + 1, self
 *   synchronising) -> NRZI -> HDLC de-framing -> FCS-16/X.25.
 *
 * Two chains run at once so the radio needs no setting: 9600 Bd scrambled
 * and 1200 Bd plain (dec_sattlm_setBaud() pins one, which the satellite
 * screen does from the table of the application). A frame is shown as it
 * comes: the addresses, the length, then its text when it is readable --
 * APRS telemetry ("T#...") reads directly -- or its first bytes in hex,
 * since every satellite packs its housekeeping its own way.
 */
#include "protocols/DECODERS/dec_mem.h"
#include <stdio.h>
#include <string.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/sonde_demod.h"
#include "protocols/DECODERS/aprs_rx.h"

#define TLM_MAX     340         /* AX.25 addresses + control + PID + info + FCS */
#define TLM_CHAINS  2

typedef struct
{
    sonde_demod_t dm;
    uint16_t baud;
    uint8_t  scram;             /* 1: G3RUH descrambler ahead of the NRZI    */
    uint32_t scrHist;           /* the bits received, for the descrambler    */
    uint8_t  scrN;
    uint8_t  nrzi;              /* previous bit                              */
    uint8_t  flags;             /* HDLC shift register                       */
    uint8_t  state;             /* 0 hunting a flag, 1 inside a frame        */
    uint8_t  cur;
    uint8_t  nbit;
    uint16_t len;
    uint8_t  data[TLM_MAX];
}
tlmChain_t;

typedef struct
{
    tlmChain_t ch[TLM_CHAINS];
    dec_dc_t   dc;
    int32_t    z1, z2;          /* 3-tap smoothing                           */
    uint32_t   frames, bad, blocks;
    uint16_t   pinned;          /* 0 = both chains, else the baud rate        */
}
tlm_state_t;

static tlm_state_t *st = NULL;
static uint16_t     wantBaud = 0;       /* set before the mode opens         */

/* The rate the satellite screen asks for, from the table of the application
 * (SATT_F_DEC): 9600, 4800 or 1200. 0 = both chains, as the menu opens it. */
void dec_sattlm_setBaud(uint16_t baud)
{
    wantBaud = baud;
}

/* ------------------------------------------------------------------ HDLC -- */

static void chainInit(tlmChain_t *c, uint32_t rate, uint16_t baud, uint8_t scram)
{
    memset(c, 0, sizeof(*c));
    c->baud  = baud;
    c->scram = scram;
    sonde_demod_init(&c->dm, (int) rate, (int) baud);
}

/* an AX.25 address: six characters shifted left by one, then the SSID */
static void addrText(const uint8_t *a, char *out, size_t cap)
{
    char t[12];
    int  n = 0;
    for(int i = 0; i < 6; i++)
    {
        char ch = (char) (a[i] >> 1);
        if(ch != ' ') t[n++] = ch;
    }
    t[n] = '\0';
    uint8_t ssid = (uint8_t) ((a[6] >> 1) & 0x0F);
    if(ssid) snprintf(out, cap, "%s-%u", t, (unsigned) ssid);
    else     snprintf(out, cap, "%s", t);
}

static bool printable(const uint8_t *p, int n)
{
    int ok = 0;
    for(int i = 0; i < n; i++)
        if(((p[i] >= 0x20) && (p[i] < 0x7F)) || (p[i] == '\r') || (p[i] == '\n')) ok++;
    return (n > 0) && (ok * 5 >= n * 4);        /* four fifths readable */
}

/* a readable line of the payload, control characters turned into spaces */
static void textLine(const uint8_t *p, int n, char *out, size_t cap)
{
    size_t k = 0;
    for(int i = 0; (i < n) && (k + 1 < cap); i++)
    {
        uint8_t ch = p[i];
        out[k++] = (char) (((ch >= 0x20) && (ch < 0x7F)) ? ch : ' ');
    }
    out[k] = '\0';
    while((k > 0) && (out[k - 1] == ' ')) out[--k] = '\0';
}

static void pushFrame(const tlmChain_t *c, const uint8_t *d, int len)
{
    char dst[12], src[12];
    addrText(d, dst, sizeof(dst));
    addrText(d + 7, src, sizeof(src));

    /* the frame is kept per station: a satellite sends the same kind of
     * packet again and again, the card is updated and counted */
    declog_entry_t e;
    declog_init(&e, dec_hash(src, strlen(src), dec_hash(dst, strlen(dst), 0)));
    declog_add(&e, DL_TITLE, "%s>%s", src, dst);
    declog_add(&e, DL_INFO, "%u Bd  %d o", (unsigned) c->baud, len);

    /* addresses (14, more with a path), control, PID, then the data */
    int hdr = 14;
    while((hdr + 7 <= len) && ((d[hdr - 1] & 1) == 0) && (hdr <= 70)) hdr += 7;
    int off = hdr + 2;                      /* control + PID */
    if(off > len) off = len;
    const uint8_t *info = d + off;
    int            n    = len - off;

    if(n <= 0)
        declog_add(&e, DL_DIM, "no data");
    else if(printable(info, n))
    {
        /* APRS telemetry ("T#seq,a1,...") and the status of the cubesats
         * that send plain text read as they are */
        char t[DECLOG_CHARS * 3];
        textLine(info, (n > (int) sizeof(t) - 1) ? (int) sizeof(t) - 1 : n, t, sizeof(t));
        int tl = (int) strlen(t);
        for(int i = 0; i < tl; i += DECLOG_CHARS - 1)
        {
            char l[DECLOG_CHARS];
            snprintf(l, sizeof(l), "%s", t + i);
            declog_add(&e, (t[0] == 'T') ? DL_TIME : DL_TEXT, "%s", l);
            if(e.nlines >= DECLOG_LINES - 1) break;
        }
    }
    else
    {
        /* binary housekeeping: the first bytes, each satellite packs its
         * own way (the application keeps the whole frame) */
        for(int i = 0; (i < n) && (e.nlines < DECLOG_LINES - 1); i += 8)
        {
            char l[DECLOG_CHARS] = "";
            int  k = 0;
            for(int j = i; (j < i + 8) && (j < n); j++)
                k += snprintf(l + k, sizeof(l) - (size_t) k, "%02X ", info[j]);
            declog_add(&e, DL_TEXT, "%s", l);
            if(i >= 16) break;              /* three lines of hex is enough */
        }
    }
    declog_push(&e);
}

static void frameOut(tlmChain_t *c)
{
    int len = (int) c->len;
    if(len < 18) return;                            /* too short to be AX.25 */
    if(len > TLM_MAX) return;
    if(aprs_fcs_residue(c->data, len) != 0x0F47) { st->bad++; return; }
    st->frames++;
    pushFrame(c, c->data, len - 2);                 /* without the FCS */
}

static void hdlcBit(tlmChain_t *c, uint8_t bit)
{
    c->flags = (uint8_t) ((c->flags << 1) | (bit & 1));

    if(c->state == 0)
    {
        if(c->flags == 0x7E) { c->state = 1; c->len = 0; c->nbit = 0; c->cur = 0; }
        return;
    }
    if((c->flags & 0x3F) == 0x3F)           /* six ones: flag, abort or end */
    {
        frameOut(c);
        c->state = 0;
        return;
    }
    if((c->flags & 0x3F) == 0x3E) return;   /* the zero stuffed after five ones */

    c->cur = (uint8_t) ((c->cur >> 1) | ((bit & 1) << 7));
    if(++c->nbit >= 8)
    {
        if(c->len < TLM_MAX) c->data[c->len++] = c->cur;
        else                 c->state = 0;  /* longer than a frame can be */
        c->nbit = 0;
    }
}

/* G3RUH: the transmitter scrambles the NRZI bits with x^17 + x^12 + 1 fed
 * back from its output, so the receiver undoes it from the bits it gets --
 * no synchronisation needed, at the price of three errors for each one. */
static uint8_t descramble(tlmChain_t *c, uint8_t bit)
{
    uint8_t out = (uint8_t) (bit ^ ((c->scrHist >> 11) & 1) ^ ((c->scrHist >> 16) & 1));
    c->scrHist = ((c->scrHist << 1) | (bit & 1)) & 0x1FFFFu;
    if(c->scrN < 17) { c->scrN++; return 0xFF; }    /* the register fills first */
    return out;
}

static void chainSample(tlmChain_t *c, int32_t s)
{
    uint8_t bit;
    if(!sonde_demod_sample(&c->dm, s, &bit)) return;
    if(c->scram)
    {
        bit = descramble(c, bit);
        if(bit == 0xFF) return;
    }
    /* NRZI: no change in the line is a one */
    uint8_t d = (uint8_t) ((bit == c->nrzi) ? 1 : 0);
    c->nrzi   = bit;
    hdlcBit(c, d);
}

/* ------------------------------------------------------------- plug-in ---- */

static bool start(uint32_t rate)
{
    st = (tlm_state_t *) dec_alloc(sizeof(tlm_state_t));
    if(st == NULL) return false;
    memset(st, 0, sizeof(*st));
    st->pinned = wantBaud;
    if(wantBaud == 1200)
    {
        /* a satellite the table gives as 1200 Bd baseband FSK */
        chainInit(&st->ch[0], rate, 1200, 0);
        chainInit(&st->ch[1], rate, 1200, 1);       /* some scramble it */
        declog_status("FSK 1200 Bd AX.25");
    }
    else if(wantBaud == 4800)
    {
        chainInit(&st->ch[0], rate, 4800, 1);
        chainInit(&st->ch[1], rate, 4800, 0);
        declog_status("GFSK 4800 Bd AX.25");
    }
    else if(wantBaud == 9600)
    {
        chainInit(&st->ch[0], rate, 9600, 1);
        chainInit(&st->ch[1], rate, 9600, 0);
        declog_status("FSK 9600 Bd G3RUH");
    }
    else
    {
        /* no satellite chosen: the two usual rates at once */
        chainInit(&st->ch[0], rate, 9600, 1);
        chainInit(&st->ch[1], rate, 1200, 0);
        declog_status("9600 G3RUH + 1200 Bd");
    }
    return true;
}

static void feed(const int16_t *adc, size_t n)
{
    if(st == NULL) return;
    for(size_t i = 0; i < n; i++)
    {
        int32_t s = dec_sample(&st->dc, adc[i]);
        /* 3-tap smoothing (1/4, 1/2, 1/4): at 48 kHz a 9600 Bd symbol is
         * five samples wide, the noise above it brings nothing */
        int32_t f = (st->z2 + 2 * st->z1 + s) / 4;
        st->z2    = st->z1;
        st->z1    = s;
        for(uint8_t k = 0; k < TLM_CHAINS; k++) chainSample(&st->ch[k], f);
    }

    if((++st->blocks % 10) == 0)
    {
        char s[48];
        const char *what = (st->pinned == 9600) ? "9k6" : ((st->pinned == 4800) ? "4k8" :
                           ((st->pinned == 1200) ? "1k2" : "9k6+1k2"));
        snprintf(s, sizeof(s), "%s  %lu trames  %lu CRC", what,
                 (unsigned long) st->frames, (unsigned long) st->bad);
        declog_status(s);
    }
}

static void stop(void)
{
    dec_free(st);
    st = NULL;
}

const decoder_t dec_sattlm = { "TLM SAT", 48000, start, feed, stop };
