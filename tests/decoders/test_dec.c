/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Host bench of the decoder plug-ins: WAV -> resample to the plug-in rate ->
 * 12-bit ADC counts (2048 + s >> shift, as the DM-1701 tap) -> feed() in
 * 50 ms blocks -> print every declog entry. SSTV: the screen image is
 * written as sstv_out.ppm.
 *
 *   test_dec <sarsat|aprs|pocsag|sonde|sstv|ism> file.wav [shift]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/sstv_view.h"
#include "rtx/decoders.h"
#include "rtx/sarsat_rx.h"

static long long simTick = 0;
long long getTick(void) { return simTick; }

static int16_t *readWav(const char *path, uint32_t *rate, size_t *n)
{
    FILE *f = fopen(path, "rb");
    if(!f) { perror(path); return NULL; }
    uint8_t hdr[12];
    if(fread(hdr, 1, 12, f) != 12 || memcmp(hdr, "RIFF", 4) || memcmp(hdr + 8, "WAVE", 4))
    { fprintf(stderr, "not a WAV\n"); fclose(f); return NULL; }
    uint16_t ch = 1, bits = 16, fmt = 1;
    int16_t *out = NULL;
    for(;;)
    {
        uint8_t c[8];
        if(fread(c, 1, 8, f) != 8) break;
        uint32_t sz = c[4] | c[5] << 8 | c[6] << 16 | (uint32_t) c[7] << 24;
        if(!memcmp(c, "fmt ", 4))
        {
            uint8_t b[40] = {0};
            if(fread(b, 1, sz < 40 ? sz : 40, f) == 0) break;
            if(sz > 40) fseek(f, sz - 40, SEEK_CUR);
            fmt = b[0] | b[1] << 8; ch = b[2] | b[3] << 8;
            *rate = b[4] | b[5] << 8 | b[6] << 16 | (uint32_t) b[7] << 24;
            bits = b[14] | b[15] << 8;
            if(fmt == 0xFFFE) fmt = b[24] | b[25] << 8;
        }
        else if(!memcmp(c, "data", 4))
        {
            if(fmt != 1 || (bits != 16 && bits != 8)) { fprintf(stderr, "unsupported WAV\n"); break; }
            size_t frames = sz / (ch * (bits / 8));
            out = malloc(frames * sizeof(int16_t));
            for(size_t i = 0; i < frames; i++)
            {
                int16_t v = 0;
                for(int k = 0; k < ch; k++)
                {
                    int16_t s;
                    if(bits == 16) { uint8_t b2[2]; if(fread(b2, 1, 2, f) != 2) { frames = i; break; } s = (int16_t) (b2[0] | b2[1] << 8); }
                    else { int b1 = fgetc(f); s = (int16_t) ((b1 - 128) << 8); }
                    if(k == 0) v = s;
                }
                out[i] = v;
            }
            *n = frames;
            break;
        }
        else fseek(f, sz + (sz & 1), SEEK_CUR);
    }
    fclose(f);
    return out;
}

static void printNew(uint32_t *last)
{
    static declog_t dl;
    declog_get(&dl);
    for(int i = dl.n - 1; i >= 0; i--)
    {
        const declog_entry_t *e = &dl.e[i];
        if(e->seq <= *last) continue;
        printf("[%7.2f s] #%lu x%u\n", e->tick / 1000.0, (unsigned long) e->seq, e->count);
        for(int l = 0; l < e->nlines; l++) printf("      | %s\n", e->line[l]);
    }
    if(dl.seq > *last) *last = dl.seq;
}

int main(int argc, char **argv)
{
    if(argc < 3) { fprintf(stderr, "usage: %s kind file.wav [shift] [rate]\n", argv[0]); return 2; }
    const char *names[DEC_COUNT] = {"sarsat", "aprs", "pocsag", "sonde", "sstv", "ism", "marine",
                                    "acars"};
    int kind = -1;
    for(int i = 0; i < DEC_COUNT; i++) if(!strcmp(argv[1], names[i])) kind = i;
    if(kind < 0) { fprintf(stderr, "unknown kind\n"); return 2; }
    int shift = (argc > 3) ? atoi(argv[3]) : 5;
    uint32_t forceRate = (argc > 4) ? (uint32_t) atoi(argv[4]) : 0;

    uint32_t wrate = 0; size_t wn = 0;
    int16_t *w = readWav(argv[2], &wrate, &wn);
    if(!w || !wrate) return 1;

    const decoder_t *d = decoder_get((uint8_t) kind);
    uint32_t rate = forceRate ? forceRate : d->rate;
    declog_begin((uint8_t) kind);
    if(getenv("APRS_OPEN") != NULL) dec_aprs_setOpen(true);
    if(getenv("APRS_FLAT") != NULL) dec_aprs_setFlat(true);     /* APRS frequency, flat RX */
    if(!d->start(rate)) { fprintf(stderr, "start failed\n"); return 1; }
    printf("%s: %s, %u Hz -> %u Hz, %.1f s, shift %d\n", d->name, argv[2], wrate, rate,
           (double) wn / wrate, shift);

    size_t blk = rate / 20;
    int16_t *buf = malloc(blk * sizeof(int16_t));
    double step = (double) wrate / rate, pos = 0;
    size_t total = (size_t) (wn / step) + rate;       /* + 1 s of silence */
    uint32_t last = 0, lastSarsat = 0;
    for(size_t done = 0; done < total; )
    {
        size_t k = 0;
        for(; k < blk && done < total; k++, done++, pos += step)
        {
            size_t i = (size_t) pos;
            double fr = pos - i, s = 0;
            if(i + 1 < wn) s = w[i] * (1 - fr) + w[i + 1] * fr;
            int v = 2048 + ((int) s >> shift);
            if(v < 0) v = 0;
            if(v > 4095) v = 4095;
            buf[k] = (int16_t) v;
        }
        simTick = (long long) done * 1000 / rate;
        d->feed(buf, k);
        printNew(&last);
        if(kind == DEC_SARSAT)
        {
            sarsat_report_t r;
            sarsat_getReport(&r);
            if(r.seq != lastSarsat)
            {
                lastSarsat = r.seq;
                printf("[%7.2f s] SARSAT %s\n", simTick / 1000.0, r.repeat ? "(repeat)" : "");
                for(int l = 0; l < r.nLines; l++) printf("      | %s\n", r.lines[l]);
            }
        }
    }

    declog_t dl;
    declog_get(&dl);
    printf("status: %s   entries: %lu\n", dl.status, (unsigned long) dl.total);

    if(kind == DEC_SSTV)
    {
        const sstv_view_t *v = sstv_getView();
        if(v->pix)
        {
            FILE *o = fopen("sstv_out.ppm", "wb");
            fprintf(o, "P6 %d %d 255\n", SSTV_VIEW_W, SSTV_VIEW_H);
            for(int i = 0; i < SSTV_VIEW_W * SSTV_VIEW_H; i++)
            {
                uint16_t p = v->pix[i];
                uint8_t rgb[3] = {(uint8_t) (((p >> 11) & 0x1F) << 3), (uint8_t) (((p >> 5) & 0x3F) << 2),
                                  (uint8_t) ((p & 0x1F) << 3)};
                fwrite(rgb, 1, 3, o);
            }
            fclose(o);
            printf("image: sstv_out.ppm (mode %s, %lu images, %lu lines)\n", v->mode,
                   (unsigned long) v->images, (unsigned long) v->lines);
        }
    }
    d->stop();
    return 0;
}
