/*
 * Host test of the APRS transmitter: a beacon is built, modulated (24 kHz),
 * resampled to the receiver rate and decoded by aprs_rx / aprs_parse.
 *
 *   make test_aprstx && ./test_aprstx
 */
#include "protocols/DECODERS/aprs_tx.h"
#include "protocols/DECODERS/aprs_rx.h"
#include "protocols/DECODERS/aprs_parse.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static int got = 0;
static uint8_t ref[APRS_TX_MAX_FRAME];
static int refLen = 0;
static int bad = 0;

static void onPacket(const uint8_t *ax25, int len, bool fixed, void *user)
{
    (void) user;
    aprs_info_t inf;
    char via[96];
    got++;
    if((len != refLen) || (memcmp(ax25, ref, (size_t) len) != 0) || fixed) bad++;
    if(aprs_parse(ax25, len, &inf))
    {
        ax25_via_str(ax25, len, via, sizeof(via));
        printf("  rx %s kind %d sym %c%c lat %ld lon %ld text '%s'%s\n", inf.src, inf.kind,
               inf.sym_table, inf.sym_code, (long) inf.lat_e5, (long) inf.lon_e5,
               inf.text, fixed ? " (fixed)" : "");
    }
}

static int run(const aprs_beacon_t *b, bool preemph, uint32_t rate)
{
    static int16_t  buf[60000];
    static aprs_rx_t rx;
    afsk_tx_t tx;

    refLen = aprstx_buildBeacon(b, ref, sizeof(ref));
    if(refLen == 0) { printf("  build refused\n"); return -1; }

    afsk_begin(&tx, ref, refLen, rate, 28000, preemph, 300);
    int n = 0, r;
    do
    {
        r = afsk_fill(&tx, buf + n, 480);
        n += 480;
    } while((r == 480) && (n < 59000));
    printf("  frame %d bytes, %d samples (%.2f s)\n", refLen, n, (double) n / rate);

    got = 0; bad = 0;
    aprs_rx_init(&rx, APRS_RX_SAMPLE_RATE_HZ, onPacket, NULL);
    double step = (double) rate / APRS_RX_SAMPLE_RATE_HZ;
    for(int k = 0; k < 3000; k++) aprs_rx_sample(&rx, 2048);
    for(double p = 0; p < n - 1; p += step)
    {
        int i = (int) p;
        double f = p - i;
        double s = buf[i] * (1 - f) + buf[i + 1] * f;
        aprs_rx_sample(&rx, (uint16_t) (2048 + s / 40));
    }
    for(int k = 0; k < 3000; k++) aprs_rx_sample(&rx, 2048);
    return ((got == 1) && (bad == 0)) ? 0 : -1;
}

int main(void)
{
    int fail = 0;
    aprs_beacon_t b = {"F4DVK", 7, 48 * 6000 + 5140, 2 * 6000 + 2015, '/', '[',
                       APRS_PATH_W1W2, NULL};

    printf("beacon, WIDE1-1,WIDE2-1, pre-emphasis\n");
    fail += run(&b, true, 24000) != 0;
    printf("flat tones, direct, south-west\n");
    b.path = APRS_PATH_DIRECT; b.lat_cm = -(33 * 6000 + 4507); b.lon_cm = -(70 * 6000 + 1299);
    b.ssid = 0;
    fail += run(&b, false, 24000) != 0;
    printf("ones in a row (bit stuffing), 48 kHz\n");
    b.comment = "\x7f\x7f\xff\xff~~~ test"; b.path = APRS_PATH_W2;
    fail += run(&b, true, 48000) != 0;

    printf("refused callsigns: ");
    const char *no[] = {"N0CALL", "", "ABCDEFG", "F4-DVK", "ABC", "123"};
    for(unsigned i = 0; i < 6; i++)
    {
        bool ok = aprstx_callOk(no[i]);
        printf("%s%s ", no[i][0] ? no[i] : "(empty)", ok ? "=OK?!" : "");
        fail += ok;
    }
    printf("\n%s\n", fail ? "FAIL" : "PASS");
    return fail;
}
