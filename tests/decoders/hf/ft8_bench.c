/* host bench of dec_ft8.c: raw int16 12800 Hz ADC-like samples on stdin */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/dec_ft8.h"
long long simTick = 0;
uint8_t ft8_dbgTones[79];
int ft8_dbgOn = 0;
long long getTick(void) { return simTick; }
void sleepFor(unsigned int s, unsigned int ms) { (void) s; (void) ms; }
void *dec_alloc(size_t n) { return malloc(n); }
void dec_free(void *p) { free(p); }
extern const decoder_t dec_ft8;
int main(int argc, char **argv)
{
    int startMs = (argc > 1) ? atoi(argv[1]) : 0;
    if(argc > 2) { FILE *tf = fopen(argv[2], "rb"); if(tf) { ft8_dbgOn = (fread(ft8_dbgTones, 1, 79, tf) == 79); fclose(tf); } }     /* clock error: our slot start vs the file */
    static int16_t all[12800 * 40];
    size_t n = fread(all, 2, sizeof(all) / 2, stdin);
    simTick = 100000;
    /* the slot begins at tick 100000 + startMs */
    simTick = 100000 + startMs; ft8_clockManual(); simTick = 100000;
    if(!dec_ft8.start(12800)) { printf("no mem\n"); return 1; }
    for(size_t o = 0; o + 640 <= n; o += 640)
    {
        simTick += 50;
        dec_ft8.feed(all + o, 640);
    }
    ft8_msg_t m[16];
    uint8_t k = ft8_messages(m, 16);
    ft8_info_t fi; ft8_info(&fi);
    printf("decodes %u (cand %u)\n", k, fi.lastCand);
    for(int i = k - 1; i >= 0; i--) printf("%4d %4.1f %5u  %s\n", m[i].snr, m[i].dt / 10.0, m[i].hz, m[i].text);
    return 0;
}
