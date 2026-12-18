/*
 * Host bench of the SSTV transmitter (openrtx/src/protocols/DECODERS/sstv_tx.c):
 *   gen <mode 0..3> <picture.rgb 320x256 RGB888> <out.wav> [tones.txt]
 * writes the audio of the transmission, and the list of its tones (frequency
 * in Hz, end time in seconds) for the comparison with PySSTV (check.py).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../openrtx/src/protocols/DECODERS/sstv_tx.c"

static uint8_t img[SSTV_H][SSTV_W][3];
static int     lastRow = -1, rowErr = 0;

static void row(uint16_t y, uint16_t w, uint16_t h, uint8_t *r, uint8_t *g, uint8_t *b)
{
    if((int) y < lastRow) rowErr++;         /* rows must come in rising order */
    lastRow = y;
    /* the 320 x 256 test picture; at 640 x 496 its rows 4..251, every point doubled */
    int k  = w / SSTV_W;
    int sy = (h == SSTV_H) ? y : (h == 240) ? 8 + y : 4 + y / 2;      /* Robot 36: rows 8..247 */
    for(int x = 0; x < w; x++) { r[x] = img[sy][x / k][0]; g[x] = img[sy][x / k][1]; b[x] = img[sy][x / k][2]; }
}

int main(int argc, char **argv)
{
    if(argc < 4) return 2;
    int mode = atoi(argv[1]);
    FILE *f = fopen(argv[2], "rb");
    if(!f || fread(img, 1, sizeof(img), f) != sizeof(img)) { fprintf(stderr, "picture\n"); return 1; }
    fclose(f);

    const uint32_t rate = 32000;
    static uint8_t work[SSTV_WORK_BYTES];
    sstv_tx_t t;

    if(argc > 4)
    {
        /* the tones, straight from the sequencer */
        FILE *o = fopen(argv[4], "w");
        sstvtx_begin(&t, (uint8_t) mode, rate, 24000, row, work);
        while(next(&t))
            fprintf(o, "%.3f %.9f\n", t.mute ? 0.0 : (double) t.inc * rate / 4294967296.0,
                    (double) t.t / 16777216.0 / rate);
        fclose(o);
        lastRow = -1;
    }

    sstvtx_begin(&t, (uint8_t) mode, rate, 24000, row, work);
    FILE *w = fopen(argv[3], "wb");
    uint8_t h[44] = "RIFF\0\0\0\0WAVEfmt \x10\0\0\0\x01\0\x01\0";
    uint32_t v = rate;      memcpy(h + 24, &v, 4);
    v = rate * 2;           memcpy(h + 28, &v, 4);
    h[32] = 2; h[34] = 16;  memcpy(h + 36, "data", 4);
    fwrite(h, 1, 44, w);
    int16_t buf[960];
    uint32_t n = 0;
    int got, pct = -1, mono = 1;
    do
    {
        got = sstvtx_fill(&t, buf, 960);
        fwrite(buf, 2, (size_t) got, w);
        n += (uint32_t) got;
        int p = sstvtx_percent(&t);
        if(p < pct) mono = 0;
        pct = p;
    }
    while(got == 960);
    v = n * 2;      fseek(w, 40, SEEK_SET); fwrite(&v, 4, 1, w);
    v = n * 2 + 36; fseek(w, 4, SEEK_SET);  fwrite(&v, 4, 1, w);
    fclose(w);
    printf("%s: %u samples, %.3f s (announced %u s, total %u), last %d %%, order errors %d, percent %s\n",
           sstvModeNames[mode], n, (double) n / rate, sstvtx_seconds((uint8_t) mode), t.total, pct,
           rowErr, mono ? "rising" : "NOT RISING");
    return (rowErr || !mono || (pct != 100)) ? 1 : 0;
}
