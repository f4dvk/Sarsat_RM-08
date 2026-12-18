/* host bench of the HF text decoders: raw int16 8000 Hz on stdin; argv[1] cw|rtty, argv[2] lsb(0/1) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/dec_hftext.h"
long long simTick = 0;
long long getTick(void) { return simTick; }
void sleepFor(unsigned int s, unsigned int ms) { (void) s; (void) ms; }
void *dec_alloc(size_t n) { return malloc(n); }
void dec_free(void *p) { free(p); }
void ft8_pushRow(const uint8_t *row) { (void) row; }
extern const decoder_t dec_cw, dec_rtty;
int main(int argc, char **argv)
{
    const decoder_t *d = (argc > 1 && !strcmp(argv[1], "rtty")) ? &dec_rtty : &dec_cw;
    hft_setLsb(argc > 2 && atoi(argv[2]));
    static int16_t all[8000 * 120];
    size_t n = fread(all, 2, sizeof(all) / 2, stdin);
    if(!d->start(8000)) return 1;
    for(size_t o = 0; o + 400 <= n; o += 400) { simTick += 50; d->feed(all + o, 400); }
    char st[40]; hft_status(st, sizeof(st)); printf("status: %s\n", st);
    char l[HFT_LINES][HFT_COLS + 1]; uint8_t k = hft_lines(l, HFT_LINES);
    for(int i = 0; i < k; i++) printf("| %s\n", l[i]);
    return 0;
}
