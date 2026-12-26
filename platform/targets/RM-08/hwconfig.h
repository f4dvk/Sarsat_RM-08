/***************************************************************************
 *   Radtel RM-08 hardware configuration.                                  *
 *                                                                         *
 *   The firmware is the one of the RD-55 Pro (PLATFORM_RD55 is defined as *
 *   well: same screens, menus, decoders and storage) on the RM-08         *
 *   hardware, PLATFORM_RM08 marking the differences.                      *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#ifndef HWCONFIG_H
#define HWCONFIG_H

#include <at32f403a.h>
#include <stdbool.h>
#include "pinmap.h"

#ifdef __cplusplus
extern "C" {
#endif

enum AdcChannel
{
    ADC_VOX_CH     = 0,
    ADC_VBAT_CH    = 1,
    ADC_RXAUDIO_CH = 2,
};

/*
 * Screen of the user interface: the 160 x 128 screen of the RD-55, drawn
 * 1.5 times larger on the landscape panel; the main screen shows the VFOs
 * (display_RM08.c). One byte per pixel in the framebuffer, as on the RD-55.
 */
#define CONFIG_SCREEN_WIDTH 160
#define CONFIG_SCREEN_HEIGHT 128

/* Screen pixel format */
#define CONFIG_PIX_FMT_RGB565
#define CONFIG_FB_RGB332
/* Built for the Cortex-M3 instruction set, FPU unused: integer spectrum */
#define CONFIG_AFSPEC_FIXED

/* No DMR chip: no DMR engine, no AMBE codec, no DMR menus */
#define CONFIG_NO_DMR

/* GPS receiver on USART3, see platform/drivers/GPS/gps_RM08.c */
#define CONFIG_GPS
#define CONFIG_NMEA_RBUF_SIZE 128

/* Battery: 2 cells Li-ion (7.4 V pack) */
#define CONFIG_BAT_LIION
#define CONFIG_BAT_NCELLS 2

/* Screen has adjustable brightness */
#define CONFIG_SCREEN_BRIGHTNESS

/*
 * Transmission, on at the user's request (2026-12-05). The sequence is the
 * one of the open firmware; the three power levels are provisional and low, to be
 * measured (radio_RM08.c).
 */
/* RM-08: transmission, read from the stock firmware V0.15 (2026-12-14):
 * the paths of the RM-08 (PB1 VHF, PE7 UHF, PE14 HF), the power on DAC 2
 * from the factory calibration at 0xF000, the PA gain from 0xF300, and PE6
 * high for the whole transmission (pinmap.h RF_TX_EN). */
#define RM08_TX_ENABLE
/* First transmissions into a dummy load (user, 2026-12-14): the PTT held
 * only, 144-146 and 430-440 MHz only (5 s at most at first, the usual 3
 * minutes since, user 2026-12-14), the level and the APC
 * value shown on the transmit screen (the powers: radio_RM08.c txApc). */
/* off since 22/12/2026 (user): the bench limits kept 444 MHz and every
 * frequency outside 144-146 / 430-440 / 26-30 MHz from transmitting; now
 * 136-174, 400-520 and 26-30 MHz as the driver allows */
/* #define RM08_TX_BENCH */
/* RM-08 bring-up: state of the receiver on the last line of the screen
 * (off since 14/12: the receive audio works) */
/* #define RM08_RFDBG */

/* RAM: switch the chip to its 224 KB mode at start-up when it is in the
 * 96 KB one (platform.c rm08_ramSet224), with the user's agreement
 * (2026-12-05) */
#define RM08_RAM_224K_SET

/* Start-up steps written on the console (programming cable, 115200), for
 * the bring-up of the radio: platform_init, storage, battery, display,
 * transceivers. */
#define RM08_BOOTLOG
void rm08_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* supply over the ~12 V the divider of PA1 measures (platform.c) */
bool rm08_vbatOver(void);

#ifdef __cplusplus
}
#endif

#endif /* HWCONFIG_H */
