/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * fmcap.h -- diagnostics of the FM RX audio capture (background APRS,
 * spectrum) in OpMode_FM, shown on the VFO screen while APRS listens.
 */
#ifndef FMCAP_H_INCLUDED
#define FMCAP_H_INCLUDED

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint16_t rms, peak, dc;   /* last block, ADC counts around its mean     */
    uint8_t  clip;            /* % of the last block at the ADC rails        */
    uint8_t  procMax;         /* longest block processing, ms (30 ms budget) */
    uint32_t blocks;          /* blocks received                             */
    uint32_t late;            /* gaps over 45 ms between blocks (data lost)  */
}
fmcap_stats_t;

void fmcap_getStats(fmcap_stats_t *s);

#ifdef __cplusplus
}
#endif

#endif /* FMCAP_H_INCLUDED */
