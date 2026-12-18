/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ismscan.h -- fast scan of the 433 MHz SRD band for the ISM mode: the rtx
 * thread steps the AT1846S over 433.050..434.775 MHz (25 kHz channels),
 * reads the RSSI on each channel, stops on activity and lets the OOK
 * decoder run there until the channel is quiet again. The UI reads a
 * snapshot for its band scope.
 */
#ifndef ISMSCAN_H
#define ISMSCAN_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ISMSCAN_F0    433050000u     /* first channel, Hz              */
#define ISMSCAN_STEP      25000u
#define ISMSCAN_N433         70      /* 433.050 .. 434.775 MHz         */
#define ISMSCAN_F868  868000000u     /* SRD 868: weather sensors at
                                        868.30/868.35/868.95, alarms 869.5 */
#define ISMSCAN_N868         80      /* 868.000 .. 869.975 MHz         */
#define ISMSCAN_N     (ISMSCAN_N433 + ISMSCAN_N868)

typedef struct
{
    bool     active;                 /* scan running                   */
    bool     dwell;                  /* stopped on a busy channel      */
    uint8_t  cur;                    /* channel tuned                  */
    int8_t   lvl[ISMSCAN_N];         /* last RSSI per channel, dBm     */
    int8_t   peak[ISMSCAN_N];        /* peak hold, dBm (decays)        */
    int8_t   floor[ISMSCAN_N];       /* noise floor per channel, dBm   */
    uint8_t  hits[ISMSCAN_N];        /* valid frames per channel       */
    uint16_t sweepMs;                /* duration of the last sweep     */
    uint32_t sweeps;
    uint32_t lastValid;              /* channel freq of the last valid frame, 0 none */
}
ismscan_t;

static inline uint32_t ismscan_freq(uint8_t ch)
{
    if(ch < ISMSCAN_N433)
        return ISMSCAN_F0 + (uint32_t) ch * ISMSCAN_STEP;
    return ISMSCAN_F868 + (uint32_t) (ch - ISMSCAN_N433) * ISMSCAN_STEP;
}

/* UI side */
void     ismscan_get(ismscan_t *out);

/* rtx side (OpMode_Decoder) */
void     ismscan_begin(void);
void     ismscan_end(void);
void     ismscan_level(uint8_t ch, int8_t lvl, int8_t floor);
void     ismscan_tuned(uint8_t ch, bool dwell);
void     ismscan_sweepDone(uint16_t ms);

/* decoder side (dec_ism.c): frequency of the dwell channel, 0 when not
 * scanning; a valid frame decoded there */
uint32_t ismscan_dwellFreq(void);
void     ismscan_validFrame(void);
bool     ismscan_validSince(uint32_t mark);
uint32_t ismscan_validCount(void);

#ifdef __cplusplus
}
#endif

#endif /* ISMSCAN_H */
