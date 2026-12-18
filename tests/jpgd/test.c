/*
 * Host bench of the JPEG decoder (platform/drivers/SSTV/jpgd.c):
 *   test <picture.jpg> <scale 0..3> <out.yuv>
 * writes the decoded picture as planes of the output size: Y, then Cb and Cr
 * brought back to the size of Y (each colour point repeated), for the
 * comparison with a reference decoder (check.py).
 */
#include <stdio.h>
#include <stdlib.h>
#include "../../platform/drivers/SSTV/jpgd.c"

static uint8_t *file; static uint32_t flen; static unsigned calls = 0, maxRead = 0;
static int rd(void *ctx, uint32_t off, uint8_t *buf, uint32_t len)
{
    (void) ctx;
    if(off + len > flen) return -1;
    memcpy(buf, file + off, len);
    calls++; if(len > maxRead) maxRead = len;
    return 0;
}

int main(int argc, char **argv)
{
    if(argc < 4) return 2;
    FILE *f = fopen(argv[1], "rb"); if(!f) return 2;
    fseek(f, 0, SEEK_END); flen = (uint32_t) ftell(f); fseek(f, 0, SEEK_SET);
    file = malloc(flen); if(fread(file, 1, flen, f) != flen) return 2; fclose(f);

    jpgd_t d;
    int r = jpgd_open(&d, rd, NULL, flen, (uint8_t) atoi(argv[2]), 640, 496);
    if(r != 0) { printf("open %d\n", r); return 1; }
    uint16_t w = jpgd_outWidth(&d), h = jpgd_outHeight(&d), rows = jpgd_stripRows(&d);
    uint16_t ys = jpgd_yStride(&d), cs = jpgd_cStride(&d), crows = jpgd_cRows(&d);
    uint8_t *y = malloc((size_t) ys * rows), *cb = malloc((size_t) cs * crows), *cr = malloc((size_t) cs * crows);
    uint8_t *Y = calloc(1, (size_t) w * h), *B = malloc((size_t) w * h), *R = malloc((size_t) w * h);
    memset(B, 128, (size_t) w * h); memset(R, 128, (size_t) w * h);
    int row = 0, s;
    while((s = jpgd_strip(&d, y, cb, cr)) == 0)
    {
        for(int j = 0; j < rows && row < h; j++, row++)
            for(int x = 0; x < w; x++)
            {
                Y[row * w + x] = y[j * ys + x];
                if(d.ncomp == 3)
                {
                    B[row * w + x] = cb[(j / d.vs) * cs + x / d.hs];
                    R[row * w + x] = cr[(j / d.vs) * cs + x / d.hs];
                }
            }
    }
    printf("%ux%u -> %ux%u, %u comp, sampling %ux%u, strip %lu bytes, state %lu bytes, %u reads of at most %u, end %d, rows %d\n",
           d.width, d.height, w, h, d.ncomp, d.hs, d.vs, (unsigned long) jpgd_stripBytes(&d),
           (unsigned long) sizeof(d), calls, maxRead, s, row);
    f = fopen(argv[3], "wb");
    fwrite(Y, 1, (size_t) w * h, f); fwrite(B, 1, (size_t) w * h, f); fwrite(R, 1, (size_t) w * h, f);
    fclose(f);
    return (s == 1 && row >= h) ? 0 : 1;
}
