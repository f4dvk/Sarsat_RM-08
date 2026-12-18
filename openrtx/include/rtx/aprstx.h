/*
 * aprstx.h — APRS beacon transmission, run by the FM operating mode
 * (OpMode_FM.cpp). The UI asks for a beacon, the rtx thread sends it when the
 * channel is clear: AX.25 position frame from the settings (callsign, SSID,
 * position, symbol, path), AFSK through the MCU -> transmitter audio path.
 */
#ifndef RTX_APRSTX_H
#define RTX_APRSTX_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

enum aprsTxState
{
    APRSTX_IDLE = 0,    /* nothing asked yet                               */
    APRSTX_WAIT,        /* asked, waiting for a clear channel              */
    APRSTX_TX,          /* on the air                                      */
    APRSTX_SENT,        /* last beacon sent                                */
    APRSTX_BUSY,        /* given up: channel busy                          */
    APRSTX_NOCFG,       /* refused: callsign or position not set           */
    APRSTX_NOTX,        /* refused: transmission not allowed here          */
    APRSTX_FAIL         /* audio path or memory not available              */
};

/* APRS symbols offered by the menu (settings aprs_cfg bits 3:0) */
#define APRS_SYM_N 12
extern const char *const aprsSymNames[APRS_SYM_N];
extern const char        aprsSymCodes[APRS_SYM_N][2];    /* table, code */

/* Beacon periods of the menu, minutes (settings aprs_beacon), 0 = off */
#define APRS_BCN_N 7
/* SmartBeaconing (RD-55, with its GPS): two more positions of the Beacon
 * setting after the fixed periods, given to the rtx thread as these values
 * of the period */
#define APRS_BCN_SB_CAR   0xF1
#define APRS_BCN_SB_FOOT  0xF2
#ifdef PLATFORM_RD55
#define APRS_BCN_COUNT (APRS_BCN_N + 2)
#else
#define APRS_BCN_COUNT APRS_BCN_N
#endif
extern const uint8_t aprsBeaconMin[APRS_BCN_N];

/* Ask for one beacon now (FM mode only, ignored elsewhere). */
void    aprstx_request(void);

/* State of the last request / beacon (enum aprsTxState). */
uint8_t aprstx_state(void);

/* Beacons sent since power on. */
uint16_t aprstx_count(void);

/*
 * Deviation setting: a steady 2200 Hz tone at the level of the frames, on the
 * current FM frequency, until switched off (60 s at most). The level follows
 * the setting while the tone is on.
 */
void    aprstx_cal(bool on);

/*
 * Power setting: a plain carrier at the given power (mW) on the current FM
 * frequency, until switched off with 0 (60 s at most). The power trim follows
 * the setting while the carrier is on.
 */
void    aprstx_carrier(uint32_t mW);

/* The calibration tone or carrier is on the air. */
bool    aprstx_calOn(void);

/*
 * The frame the digipeater has just repeated, for the pop-up: true, with
 * what is left of its path ("WIDE2-1"), when one was repeated in the last
 * two seconds. The record is taken: it is reported once only.
 */
bool    aprstx_digiTake(char *txt, int cap);

/* Frames repeated and duplicates dropped since power on. */
void    aprstx_digiStats(uint32_t *repeated, uint32_t *dupes);

/*
 * Time left before the next beacon, in seconds (0: due now, or waiting for a
 * free channel). false when the beacon is off, or follows the speed and the
 * turns (smart beaconing) instead of a timer.
 */
bool    aprstx_nextIn(uint32_t *secs);

#ifdef __cplusplus
}
#endif

#endif /* RTX_APRSTX_H */
