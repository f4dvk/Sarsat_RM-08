/*
 * Host bench of the SSTV transmission by Tone1 of the BK4829 (RM-08):
 *   bk <mode 0..4> <picture.rgb 320x256 RGB888> <out.wav> [jitter]
 * The tones of sstvtx_nextTone() at the TMR5 rate (2 MHz), cut in pieces of
 * at most 10 ms as the queue of OpMode_FM.cpp holds them, turned into
 * Tone1 words (sstvtx_bkWord) and played as the chip would: the frequency
 * of the word (word / 10.32444), phase continuous, changed one write
 * (55 us) after the end of the previous tone. With jitter, one write in 50
 * comes up to 250 us later (a thread on the bus): the interrupt then skips
 * the tones already over, as radio_RM08.c does. Decode the audio with
 * ../decoders/test_dec sstv out.wav.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../../openrtx/src/protocols/DECODERS/sstv_tx.c"

static uint8_t img[SSTV_H][SSTV_W][3];

static void row(uint16_t y, uint16_t w, uint16_t h, uint8_t *r, uint8_t *g, uint8_t *b)
{
    int k  = w / SSTV_W;
    int sy = (h == SSTV_H) ? y : (h == 240) ? 8 + y : 4 + y / 2;
    for(int x = 0; x < w; x++) { r[x] = img[sy][x / k][0]; g[x] = img[sy][x / k][1]; b[x] = img[sy][x / k][2]; }
}

#define RATE   2000000u         /* TMR5 ticks                                 */
#define PIECE  20000u           /* 10 ms                                      */
#define WRITE  110u             /* 55 us: one register write                  */
#define OUT    32000u           /* audio rate of the wav                      */
#define MAXE   4000000u

static uint16_t ew[MAXE];       /* the queue: word (0xFFFF none, 0xFFFE same) */
static uint16_t el[MAXE];       /* and length in ticks                        */
static uint64_t chg[MAXE];      /* when the chip takes the word, ticks        */
static uint16_t cw[MAXE];       /* the word it takes                          */

int main(int argc, char **argv)
{
    if(argc < 4) return 2;
    int mode   = atoi(argv[1]);
    int jitter = (argc > 4) ? atoi(argv[4]) : 0;
    FILE *f = fopen(argv[2], "rb");
    if(!f || fread(img, 1, sizeof(img), f) != sizeof(img)) { fprintf(stderr, "picture\n"); return 1; }
    fclose(f);

    static uint8_t work[SSTV_WORK_BYTES];
    sstv_tx_t t;
    sstvtx_begin(&t, (uint8_t) mode, RATE, 24000, row, work);

    /* the queue, as OpMode_FM.cpp fills it */
    uint32_t n = 0, hz, len, tones = 0;
    while(sstvtx_nextTone(&t, &hz, &len))
    {
        uint16_t w = (hz == 0) ? 0xFFFFu : sstvtx_bkWord(hz);
        tones++;
        while(len > 0)
        {
            uint32_t p = (len > PIECE) ? PIECE : len;
            ew[n] = w; el[n] = (uint16_t) p; n++;
            w = 0xFFFEu; len -= p;
            if(n >= MAXE) { fprintf(stderr, "queue\n"); return 1; }
        }
    }

    /* the interrupt: at the end of each piece, the next word written */
    srand(1);
    uint64_t at = 20, isr = 20;         /* end of the piece on the air; ISR time */
    uint16_t want = 0xFFFFu, cur = sstvtx_bkWord(1900u * 16u);
    uint32_t nc = 0, skipped = 0;
    chg[nc] = 0; cw[nc] = cur; nc++;
    for(uint32_t i = 0; i < n; i++)
    {
        at += el[i];
        if(ew[i] != 0xFFFEu) want = ew[i];
        if(isr >= at) { skipped++; continue; }          /* already over */
        if(want != cur)
        {
            uint64_t done = isr + WRITE;                /* the chip has it here */
            chg[nc] = done; cw[nc] = want; nc++;
            cur = want;
            isr = done;
        }
        if(isr < at)
        {
            uint64_t late = (jitter && ((rand() % 50) == 0)) ? (uint64_t) (rand() % 500) : 0;
            isr = at + late;                            /* next compare */
        }
    }
    uint64_t endT = at;

    /* the audio */
    FILE *o = fopen(argv[3], "wb");
    uint8_t h[44] = "RIFF\0\0\0\0WAVEfmt \x10\0\0\0\x01\0\x01\0";
    uint32_t v = OUT;  memcpy(h + 24, &v, 4);
    v = OUT * 2;       memcpy(h + 28, &v, 4);
    h[32] = 2; h[34] = 16; memcpy(h + 36, "data", 4);
    fwrite(h, 1, 44, o);
    double ph = 0;
    uint32_t k = 0, samples = (uint32_t) (endT * OUT / RATE);
    for(uint32_t s = 0; s < samples; s++)
    {
        uint64_t tk = (uint64_t) s * RATE / OUT;
        while((k + 1 < nc) && (chg[k + 1] <= tk)) k++;
        int16_t y = 0;
        if(cw[k] != 0xFFFFu)
        {
            ph += 2.0 * M_PI * (cw[k] / 10.32444) / OUT;
            y = (int16_t) (20000.0 * sin(ph));
        }
        fwrite(&y, 2, 1, o);
    }
    uint32_t data = samples * 2;
    fseek(o, 40, SEEK_SET); fwrite(&data, 4, 1, o);
    data += 36; fseek(o, 4, SEEK_SET); fwrite(&data, 4, 1, o);
    fclose(o);
    printf("mode %s: %u tones, %u queue entries, %u writes, %u skipped, %.3f s (sequencer %.3f s)\n",
           sstvModeNames[mode], tones, n, nc, skipped, (double) endT / RATE, (double) t.total / RATE);
    return 0;
}
