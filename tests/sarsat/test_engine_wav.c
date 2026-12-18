/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Host test: run the SARSAT receive engine (what OpMode_SARSAT runs on the
 * DM-1701) over a WAV recording of FM-demodulated 406 MHz audio, and print
 * every event with its time stamp plus the decoded lines.
 *
 *   gcc -O2 -I openrtx/include -DSARSAT_QUIET_DECODER tests/sarsat/test_engine_wav.c \
 *       openrtx/src/protocols/SARSAT/{audio_slicer,dec406_v1g,country_codes,display_min,sarsat_decoder,sarsat_engine}.c -lm
 *   ./a.out recording.wav [chunk_ms]
 *
 * The WAV is converted to what the STM32 ADC tap would have produced: 12-bit
 * unsigned samples centred on 2048. Returns 0 when at least one beacon was
 * decoded, 1 otherwise.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "protocols/SARSAT/sarsat_engine.h"

static int16_t *read_wav(const char *path, int *n_out, int *rate_out)
{
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return NULL; }
    unsigned char h[12];
    if (fread(h, 1, 12, f) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) {
        fprintf(stderr, "%s: not a RIFF/WAVE file\n", path); fclose(f); return NULL;
    }
    int rate = 0, ch = 1, bits = 16, fmt = 1;
    long data_len = 0;
    /* walk the chunks: "fmt " then "data" (sarsat_t001.wav is WAVE_FORMAT_EXTENSIBLE) */
    for (;;) {
        unsigned char c[8];
        if (fread(c, 1, 8, f) != 8) { fprintf(stderr, "%s: no data chunk\n", path); fclose(f); return NULL; }
        uint32_t len = c[4] | (c[5] << 8) | (c[6] << 16) | ((uint32_t)c[7] << 24);
        if (!memcmp(c, "fmt ", 4)) {
            unsigned char fm[40];
            size_t rd = len < sizeof(fm) ? len : sizeof(fm);
            if (fread(fm, 1, rd, f) != rd) { fclose(f); return NULL; }
            if (len > rd) fseek(f, (long)(len - rd), SEEK_CUR);
            fmt  = fm[0] | (fm[1] << 8);
            ch   = fm[2] | (fm[3] << 8);
            rate = fm[4] | (fm[5] << 8) | (fm[6] << 16) | (fm[7] << 24);
            bits = fm[14] | (fm[15] << 8);
            if (fmt == 0xFFFE && len >= 26) fmt = fm[24] | (fm[25] << 8);   /* extensible: sub format */
        } else if (!memcmp(c, "data", 4)) {
            data_len = (long)len;
            break;
        } else {
            fseek(f, (long)len + (len & 1), SEEK_CUR);
        }
    }
    int bps = bits / 8;
    long frames = data_len / (bps * ch);
    int16_t *buf = malloc((size_t)frames * sizeof(int16_t));
    unsigned char raw[16];
    long n = 0;
    while (n < frames && fread(raw, (size_t)bps, (size_t)ch, f) == (size_t)ch) {
        long v;
        if (bits == 8)       v = ((int)raw[0] - 128) << 8;
        else if (bits == 16) v = (int16_t)(raw[0] | (raw[1] << 8));
        else if (bits == 24) v = (int32_t)((raw[0] << 8) | (raw[1] << 16) | ((uint32_t)raw[2] << 24)) >> 16;
        else if (bits == 32 && fmt == 3) { float fv; memcpy(&fv, raw, 4); v = (long)(fv * 32767.0f); }
        else                 v = (int32_t)(raw[0] | (raw[1] << 8) | (raw[2] << 16) | ((uint32_t)raw[3] << 24)) >> 16;
        buf[n++] = (int16_t)v;
    }
    fclose(f);
    *n_out = (int)n;
    *rate_out = rate;
    return buf;
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s file.wav [chunk_ms] [adc_shift]\n", argv[0]); return 2; }
    int chunk_ms = argc >= 3 ? atoi(argv[2]) : 10;
    /* 16-bit audio -> 12-bit ADC counts: >> 4 gives a full-scale tap; the
     * real tap sits lower, >> 5 or >> 6 is closer to a sane AF level. */
    int adc_shift = argc >= 4 ? atoi(argv[3]) : 5;

    int n = 0, rate = 0;
    int16_t *pcm = read_wav(argv[1], &n, &rate);
    if (!pcm) return 2;
    printf("%s: %d samples @ %d Hz (%.2f s), chunk %d ms, adc >>%d\n",
           argv[1], n, rate, (double)n / rate, chunk_ms, adc_shift);
    if (rate < 12000 || rate > 48000) { fprintf(stderr, "rate out of slicer range\n"); return 2; }

    int blen = SARSAT_ENGINE_BUF_SAMPLES(rate);
    int16_t *buf = malloc((size_t)blen * sizeof(int16_t));
    sarsat_engine_t *e = calloc(1, sizeof(*e));
    sarsat_engine_init(e, buf, blen, rate);

    /* pre-roll: one window of mid-scale "silence" so the first real samples
     * are analysed inside a full window, as on the radio where the ADC runs
     * before any burst arrives */
    int16_t *quiet = calloc((size_t)e->window, sizeof(int16_t));
    for (int i = 0; i < e->window; i++) quiet[i] = 2048;

    int chunk = rate * chunk_ms / 1000;
    int16_t *adc = malloc((size_t)chunk * sizeof(int16_t));
    int decoded = 0;
    /* post-roll too: on the radio the ADC keeps running after the burst, so
     * the windows that contain the whole burst are analysed a few hops later */
    int end = n + e->window;
    int pos = -e->window;      /* negative: pre-roll */
    while (pos < end) {
        int k = 0;
        for (; k < chunk && pos < end; k++, pos++) {
            long v = (pos < 0 || pos >= n) ? 2048 : 2048 + (pcm[pos] >> adc_shift);
            if (v < 0) v = 0;
            if (v > 4095) v = 4095;
            adc[k] = (int16_t)v;
        }
        sarsat_engine_feed(e, adc, k);
        if (!sarsat_engine_ready(e)) continue;
        enum sarsat_event ev = sarsat_engine_process(e);
        double t = (double)(pos < n ? pos : n) / rate;
        const sarsat_level_t *l = &e->lvl;
        switch (ev) {
        case SARSAT_EV_NONE: break;
        case SARSAT_EV_NOSYNC:
            printf("[%6.2f s] burst candidate, no sync   rms=%u peak=%u floor=%u (%u%%)\n",
                   t, l->rms, l->peak, l->noise_rms, l->quiet_pct); break;
        case SARSAT_EV_BCH_FAIL:
            printf("[%6.2f s] frame sliced (%d bits) BCH uncorrectable  raw=%s\n",
                   t, e->scratch.frame_bits, e->scratch.raw_hex); break;
        case SARSAT_EV_REJECTED:
            printf("[%6.2f s] BCH OK but all-zero ID: rejected\n", t); break;
        case SARSAT_EV_PENDING:
            printf("[%6.2f s] corrected frame (%u+%u bits) pending confirmation: %s\n",
                   t, e->scratch.info.bch1_fixed, e->scratch.info.bch2_fixed, e->scratch.hex_id); break;
        case SARSAT_EV_DECODED:
        case SARSAT_EV_REPEAT:
            decoded++;
            printf("[%6.2f s] %s  rms=%u peak=%u floor=%u (%u%%)  raw=%s\n", t,
                   ev == SARSAT_EV_REPEAT ? "REPEAT " : "DECODED", l->rms, l->peak,
                   l->noise_rms, l->quiet_pct, e->result.raw_hex);
            for (int i = 0; i < e->result.n_lines; i++)
                printf("      | %s\n", e->result.lines[i]);
            break;
        }
    }
    printf("windows=%u bursts=%u nosync=%u bchfail=%u decoded=%u repeat=%u  last verdict=%u dc=%u clip=%u%%\n",
           e->n_windows, e->n_bursts, e->n_nosync, e->n_bchfail, e->n_decoded, e->n_repeat,
           e->lvl.verdict, e->lvl.dc, e->lvl.clip_pct);
    free(pcm); free(buf); free(e); free(quiet); free(adc);
    return decoded ? 0 : 1;
}
