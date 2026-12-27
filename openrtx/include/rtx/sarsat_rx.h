/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sarsat_rx.h -- C-callable view of the SARSAT receive operating mode
 * (OpMode_Decoder), for the user interface: last decode, audio level
 * telemetry and counters, copied under a mutex.
 */
#ifndef SARSAT_RX_H
#define SARSAT_RX_H

#include <stdint.h>
#include <stdbool.h>
#include "protocols/SARSAT/sarsat_engine.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    bool            active;       /* SARSAT mode is running (ADC capture on) */
    bool            noMemory;     /* buffers could not be allocated          */
    bool            noSecond;     /* no memory for the second decoder: it is
                                   * skipped (shown on the screen)           */
    sarsat_level_t  level;        /* audio statistics of the last window     */
    uint32_t        seq;          /* bumps on every new/refreshed decode     */
    bool            repeat;       /* last decode was a repeat of the previous */
    uint32_t        decodedAt;    /* getTick() of the last decode            */
    int16_t         rssi;         /* receiver level at the last decode, dBm (0 = unknown) */
    uint32_t        nDecoded;
    uint32_t        nBchFail;
    uint32_t        nNoSync;
    uint8_t         nLines;
    char            lines[SARSAT_MAX_LINES][SARSAT_LINE_CHARS];
    char            hexId[24];
    uint8_t         bchFixed;     /* bits corrected by BCH (0 = clean frame) */
    bool            hasPosition;
    bool            isTest;
    uint8_t         protocol;     /* ProtocolType                            */
    uint16_t        country;
    int32_t         latE5, lonE5; /* position of the beacon, 1e-5 deg (hasPosition) */
    uint32_t        utc;          /* UTC seconds of the last decode, 0 = clock not set */
}
sarsat_report_t;

/**
 * Copy the current SARSAT receive status.
 */
void sarsat_getReport(sarsat_report_t *out);

/**
 * Sequence number of the last decode, cheap to poll from the UI.
 */
uint32_t sarsat_getSeq(void);

/** Beacons decoded since power on, repeats included (never starts again). */
uint32_t sarsat_getCount(void);

#ifdef __cplusplus
}
#endif

#endif /* SARSAT_RX_H */
