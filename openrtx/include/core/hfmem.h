/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * hfmem.h -- RM-08: what the HF screen keeps across power cycles: the
 * frequency and mode of each band, the frequency, mode, steps, filters and
 * volumes in use. One record of the emulated EEPROM (nvmem_RM08.c), saved
 * by the state task 5 s after a change and at power-off (state.c).
 */
#ifndef HFMEM_H
#define HFMEM_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HFMEM_MAGIC   0x4648u           /* "HF" */
#define HFMEM_VERSION 1u
#define HFMEM_BANDS   20u

typedef struct __attribute__((packed))
{
    uint16_t magic;
    uint8_t  version;
    uint8_t  nbands;
    uint8_t  mode;                      /* enum si4732_mode                */
    uint8_t  stepIx[3];                 /* AM, SSB, FM                     */
    uint8_t  bwIx[2];                   /* AM, SSB                         */
    uint8_t  vol[2];                    /* AM / SSB, FM                    */
    uint32_t fHz, hfHz, fmHz;
    uint32_t bandHz[HFMEM_BANDS];
    uint8_t  bandMode[HFMEM_BANDS];
}
hfMem_t;

/* ui_hf.c: the state of the HF screen; false while it was never opened
 * (nothing to save: the record keeps what it holds) */
bool hf_memSnapshot(hfMem_t *m);

/* nvmem_RM08.c: -1 when there is none (or of another layout) */
int  nvm_readHf(hfMem_t *m);
int  nvm_writeHf(const hfMem_t *m);

#ifdef __cplusplus
}
#endif

#endif /* HFMEM_H */
