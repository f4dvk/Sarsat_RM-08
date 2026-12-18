/* synthetic FT8 slot: raw int16 at 12800 Hz, ADC-like (rest 1208) on stdout
 * gen <snr_dB_2500Hz> <hz> <dt_s> [seed] */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>
#include "ft8/message.h"
#include "ft8/encode.h"
#include "ft8/constants.h"
static double gauss(void) { double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = (rand() + 1.0) / (RAND_MAX + 2.0); return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
int main(int argc, char **argv)
{
    double snr = atof(argv[1]), f0 = atof(argv[2]), dt = atof(argv[3]);
    srand(argc > 4 ? atoi(argv[4]) : 1);
    ftx_message_t msg;
    if(ftx_message_encode(&msg, NULL, "CQ F4XYZ JN19") != FTX_MESSAGE_RC_OK) { fprintf(stderr, "encode\n"); return 1; }
    uint8_t tones[FT8_NN];
    ft8_encode(msg.payload, tones);
    { FILE *tf = fopen("tones.bin", "wb"); fwrite(tones, 1, FT8_NN, tf); fclose(tf); }
    const double fs = 12800.0; const int n = (int) (17.0 * fs);
    double *x = calloc(n, sizeof(double));
    double ph = 0; int start = (int) ((0.5 + dt) * fs), sps = (int) (0.16 * fs);
    for(int i = 0; i < FT8_NN * sps; i++)
    {
        double f = f0 + 6.25 * tones[i / sps];
        ph += 2 * M_PI * f / fs;
        if(start + i < n) x[start + i] = sin(ph);
    }
    /* noise: SNR in 2500 Hz: signal power 0.5; noise power in 2500 Hz = 0.5 / 10^(snr/10); total (fs/2) */
    double sigma = sqrt(0.5 / pow(10, snr / 10.0) * (fs / 2) / 2500.0);
    for(int i = 0; i < n; i++)
    {
        double v = 1208 + 150.0 * (x[i] + sigma * gauss());
        if(v < 0) v = 0; if(v > 4095) v = 4095;
        int16_t s = (int16_t) lrint(v);
        fwrite(&s, 2, 1, stdout);
    }
    return 0;
}
