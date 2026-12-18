#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "ft8/constants.h"
static int16_t c2v[FTX_LDPC_M][7], llr[FTX_LDPC_N]; static int32_t tot[FTX_LDPC_N];
static bool ldpc(uint8_t *bits, int *iters)
{
    memset(c2v, 0, sizeof(c2v));
    for(int it = 0; it <= 30; it++)
    {
        for(int n = 0; n < FTX_LDPC_N; n++) tot[n] = -(int32_t) llr[n] * 16;
        for(int m = 0; m < FTX_LDPC_M; m++)
            for(int j = 0; j < kFTX_LDPC_Num_rows[m]; j++)
                tot[kFTX_LDPC_Nm[m][j] - 1] += c2v[m][j];
        for(int n = 0; n < FTX_LDPC_N; n++) bits[n] = (tot[n] < 0) ? 1 : 0;
        int errors = 0;
        for(int m = 0; m < FTX_LDPC_M; m++) { uint8_t x = 0; for(int j = 0; j < kFTX_LDPC_Num_rows[m]; j++) x ^= bits[kFTX_LDPC_Nm[m][j] - 1]; errors += x; }
        *iters = it;
        if(errors == 0) return true;
        if(it == 30) break;
        for(int m = 0; m < FTX_LDPC_M; m++)
        {
            int nr = kFTX_LDPC_Num_rows[m]; int32_t v[7], min1 = 0x7FFFFFFF, min2 = 0x7FFFFFFF; int idx = 0, sgn = 0;
            for(int j = 0; j < nr; j++) { v[j] = tot[kFTX_LDPC_Nm[m][j] - 1] - c2v[m][j]; int32_t a = (v[j] < 0) ? -v[j] : v[j]; if(v[j] < 0) sgn ^= 1; if(a < min1) { min2 = min1; min1 = a; idx = j; } else if(a < min2) min2 = a; }
            for(int j = 0; j < nr; j++) { int32_t mag = (j == idx) ? min2 : min1; mag = (mag * 3) >> 2; if(mag > 30000) mag = 30000; int neg = sgn ^ ((v[j] < 0) ? 1 : 0); c2v[m][j] = (int16_t) (neg ? -mag : mag); }
        }
    }
    return false;
}
int main(void)
{
    uint8_t tones[79]; FILE *f = fopen("tones.bin", "rb"); fread(tones, 1, 79, f); fclose(f);
    uint8_t cw[174];
    for(int d = 0; d < 58; d++) { int sym = (d < 29) ? (7 + d) : (43 + d - 29); int v = 0; while(kFT8_Gray_map[v] != tones[sym]) v++; for(int i = 0; i < 3; i++) cw[3*d+i] = (v >> (2-i)) & 1; }
    int e0 = 0; for(int m = 0; m < FTX_LDPC_M; m++) { uint8_t x = 0; for(int j = 0; j < kFTX_LDPC_Num_rows[m]; j++) x ^= cw[kFTX_LDPC_Nm[m][j] - 1]; e0 += x; }
    printf("truth codeword parity errors: %d\n", e0);
    srand(5);
    for(int flips = 0; flips <= 12; flips += 2)
    {
        int okc = 0, trials = 50;
        for(int tr = 0; tr < trials; tr++)
        {
            for(int n = 0; n < 174; n++) llr[n] = cw[n] ? 20 : -20;
            for(int k = 0; k < flips; k++) { int n = rand() % 174; llr[n] = -llr[n] / 2; }
            uint8_t b[174]; int it; bool ok = ldpc(b, &it);
            if(ok && !memcmp(b, cw, 174)) okc++;
        }
        printf("flips %2d: %d/%d decoded\n", flips, okc, trials);
    }
    return 0;
}
