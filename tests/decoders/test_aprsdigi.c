/*
 * Host test of the APRS digipeater rule and of the KISS framing
 * (aprs_digi.c).
 *
 *   make test_aprsdigi && ./test_aprsdigi
 */
#include "protocols/DECODERS/aprs_digi.h"
#include "protocols/DECODERS/aprs_parse.h"
#include <stdio.h>
#include <string.h>

static void addr(uint8_t *o, const char *call, int ssid, bool h, bool last)
{
    int i = 0;
    for(; (i < 6) && call[i]; i++) o[i] = (uint8_t) (call[i] << 1);
    for(; i < 6; i++) o[i] = ' ' << 1;
    o[6] = (uint8_t) (0x60 | (h ? 0x80 : 0) | (ssid << 1) | (last ? 1 : 0));
}

/* "SRC-s>DST,P1-n*,P2-n:info"  (a '*' after a path call = already used) */
static int mk(uint8_t *f, const char *src, int ss, const char *path[], const int ps[],
              const bool ph[], int np, const char *info)
{
    int n = 0;
    addr(f, "APRS", 0, false, false); n += 7;
    addr(f + n, src, ss, false, np == 0); n += 7;
    for(int i = 0; i < np; i++) { addr(f + n, path[i], ps[i], ph[i], i == np - 1); n += 7; }
    f[n++] = 0x03; f[n++] = 0xF0;
    memcpy(f + n, info, strlen(info)); n += (int) strlen(info);
    return n;
}

static int fail = 0;
static void check(const char *what, bool ok)
{
    printf("  %-58s %s\n", what, ok ? "ok" : "FAIL");
    if(!ok) fail++;
}

int main(void)
{
    aprs_digi_t d;
    uint8_t f[200], o[200];
    char via[96];
    aprs_digi_init(&d);

    const char *p1[] = {"WIDE1", "WIDE2"}; const int s1[] = {1, 1}; const bool h0[] = {false, false};
    int n = mk(f, "F1ABC", 9, p1, s1, h0, 2, "!4851.40N/00220.15E>test");
    int r = aprs_digi_process(&d, APRS_DIGI_W1, "F4DVK", 3, f, n, 1000, o, sizeof(o));
    ax25_via_str(o, r, via, sizeof(via));
    check("WIDE1-1,WIDE2-1 repeated, trace hop inserted",
          (r == n + 7) && (strcmp(via, "F4DVK-3") == 0));
    check("dst, src and info field unchanged",
          (memcmp(o, f, 14) == 0) && (memcmp(o + 35, f + 28, (size_t) (n - 28)) == 0));
    check("our hop used, WIDE1 used up", ((o[20] & 0x80) != 0) && ((o[27] & 0x80) != 0) &&
                                         (((o[27] >> 1) & 0x0F) == 0));
    check("WIDE2-1 left unused behind", ((o[34] & 0x80) == 0) && ((o[34] & 1) == 1) &&
                                        (((o[34] >> 1) & 0x0F) == 1));
    check("what is left of the path, for the screen", strcmp(d.last, "WIDE1") == 0);

    r = aprs_digi_process(&d, APRS_DIGI_W1, "F4DVK", 3, f, n, 5000, o, sizeof(o));
    check("same packet 4 s later: not repeated", r == 0);
    /* same packet coming back through another digi (path differs) */
    const bool h1[] = {true, false};
    const char *p2[] = {"F6XYZ", "WIDE2"}; const int s2[] = {3, 1};
    int n2 = mk(f, "F1ABC", 9, p2, s2, h1, 2, "!4851.40N/00220.15E>test");
    r = aprs_digi_process(&d, APRS_DIGI_W1W2, "F4DVK", 3, f, n2, 8000, o, sizeof(o));
    check("same packet via another digi: duplicate", r == 0);
    n = mk(f, "F1ABC", 9, p1, s1, h0, 2, "!4851.40N/00220.15E>test");
    r = aprs_digi_process(&d, APRS_DIGI_W1, "F4DVK", 3, f, n, 32000, o, sizeof(o));
    check("same packet 31 s later: repeated again", r == n + 7);

    n = mk(f, "F1ABC", 9, p2, s2, h1, 2, "!4851.40N/00220.15E>other");
    r = aprs_digi_process(&d, APRS_DIGI_W1, "F4DVK", 3, f, n, 40000, o, sizeof(o));
    check("first unused = WIDE2-1, mode WIDE1 only: no", r == 0);
    r = aprs_digi_process(&d, APRS_DIGI_W1W2, "F4DVK", 3, f, n, 40000, o, sizeof(o));
    ax25_via_str(o, r, via, sizeof(via));
    check("first unused = WIDE2-1, extended mode: yes",
          (r == n + 7) && (strcmp(via, "F6XYZ-3,F4DVK-3") == 0));

    /* WIDEn-N with more than one hop left: decremented, the alias stays */
    const char *p3[] = {"WIDE2"}; const int s3[] = {2};
    n = mk(f, "F1ABC", 9, p3, s3, h0, 1, ">status");
    r = aprs_digi_process(&d, APRS_DIGI_W1, "F4DVK", 3, f, n, 50000, o, sizeof(o));
    check("WIDE2-2, mode WIDE1 only: no", r == 0);
    r = aprs_digi_process(&d, APRS_DIGI_W1W2, "F4DVK", 3, f, n, 50000, o, sizeof(o));
    ax25_via_str(o, r, via, sizeof(via));
    check("WIDE2-2 -> F4DVK-3*,WIDE2-1",
          (r == n + 7) && (strcmp(via, "F4DVK-3") == 0) &&
          ((o[20] & 0x80) != 0) && ((o[27] & 0x80) == 0) && (((o[27] >> 1) & 0x0F) == 1) &&
          (strcmp(d.last, "WIDE2-1") == 0));

    const char *p4[] = {"WIDE3"}; const int s4[] = {3};
    n = mk(f, "F1ABC", 9, p4, s4, h0, 1, ">wide3");
    check("WIDE3-3, mode W1+W2: no",
          aprs_digi_process(&d, APRS_DIGI_W1W2, "F4DVK", 3, f, n, 60000, o, sizeof(o)) == 0);
    r = aprs_digi_process(&d, APRS_DIGI_W1W2W3, "F4DVK", 3, f, n, 60000, o, sizeof(o));
    check("WIDE3-3, mode W1+2+3: yes, two hops left",
          (r == n + 7) && (((o[27] >> 1) & 0x0F) == 2) && (strcmp(d.last, "WIDE3-2") == 0));

    /* our callsign already in the path: it went through us once */
    const char *p5[] = {"F4DVK", "WIDE2"}; const int s5[] = {3, 1};
    n = mk(f, "F1ABC", 9, p5, s5, h1, 2, ">loop");
    check("our own callsign in the path: no",
          aprs_digi_process(&d, APRS_DIGI_W1W2, "F4DVK", 3, f, n, 70000, o, sizeof(o)) == 0);

    /* a full path (eight addresses): no room for a trace hop, the alias
     * itself becomes our callsign */
    const char *p6[] = {"A1A", "A2A", "A3A", "A4A", "A5A", "A6A", "A7A", "WIDE1"};
    const int   s6[] = {1, 1, 1, 1, 1, 1, 1, 1};
    const bool  h6[] = {true, true, true, true, true, true, true, false};
    n = mk(f, "F1ABC", 9, p6, s6, h6, 8, ">full");
    r = aprs_digi_process(&d, APRS_DIGI_W1, "F4DVK", 3, f, n, 80000, o, sizeof(o));
    ax25_via_str(o, r, via, sizeof(via));
    check("path full: the alias becomes our callsign, no growth",
          (r == n) && (strcmp(via, "A1A-1,A2A-1,A3A-1,A4A-1,A5A-1,A6A-1,A7A-1,F4DVK-3") == 0));

    n = mk(f, "F1ABC", 9, NULL, NULL, NULL, 0, ">direct");
    check("no path: no", aprs_digi_process(&d, APRS_DIGI_W1W2, "F4DVK", 3, f, n, 90000, o, sizeof(o)) == 0);
    n = mk(f, "F4DVK", 3, p1, s1, h0, 2, ">mine");
    check("own frame: no", aprs_digi_process(&d, APRS_DIGI_W1W2, "F4DVK", 3, f, n, 90000, o, sizeof(o)) == 0);
    n = mk(f, "F1ABC", 9, p1, s1, h0, 2, ">x");
    check("digi off: no", aprs_digi_process(&d, APRS_DIGI_OFF, "F4DVK", 3, f, n, 90000, o, sizeof(o)) == 0);
    f[28] = 0x13;        /* control byte: not a UI frame */
    check("not a UI frame: no", aprs_digi_process(&d, APRS_DIGI_W1W2, "F4DVK", 3, f, n, 100000, o, sizeof(o)) == 0);

    /* KISS */
    uint8_t raw[40], k[100];
    for(int i = 0; i < 40; i++) raw[i] = (uint8_t) (i * 7);
    raw[5] = KISS_FEND; raw[6] = KISS_FESC; raw[20] = KISS_FEND;
    int kn = kiss_encode(raw, 40, k, sizeof(k));
    check("KISS encode: FEND, port 0, 3 escapes, FEND", (kn == 40 + 3 + 3) && (k[0] == 0xC0) && (k[1] == 0) && (k[kn - 1] == 0xC0));
    kiss_rx_t rx; kiss_rx_init(&rx);
    int got = 0;
    for(int i = 0; i < kn; i++) { int g = kiss_rx_byte(&rx, k[i]); if(g) got = g; }
    check("KISS decode gives the frame back", (got == 40) && (memcmp(rx.buf, raw, 40) == 0));
    /* a parameter command, then two frames sharing a FEND, then garbage */
    uint8_t s[] = {0xC0, 0x01, 0x32, 0xC0};
    got = 0;
    for(unsigned i = 0; i < sizeof(s); i++) got += kiss_rx_byte(&rx, s[i]);
    check("KISS TXDELAY command swallowed", got == 0);
    int cnt = 0;
    for(int rep = 0; rep < 2; rep++)
        for(int i = (rep ? 1 : 0); i < kn; i++) if(kiss_rx_byte(&rx, k[i])) cnt++;
    check("two frames sharing one FEND", cnt == 2);

    printf("%s\n", fail ? "FAIL" : "PASS");
    return fail;
}
