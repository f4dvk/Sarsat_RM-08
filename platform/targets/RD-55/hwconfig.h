/***************************************************************************
 *   Baofeng RD-55 Pro hardware configuration.                             *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#ifndef HWCONFIG_H
#define HWCONFIG_H

#include <air32f103.h>
#include "pinmap.h"

#ifdef __cplusplus
extern "C" {
#endif

enum AdcChannel
{
    ADC_RXAUDIO2_CH = 0,
    ADC_VOL_CH      = 6,
    ADC_RXAUDIO_CH  = 8,
    ADC_VBAT_CH     = 10,
};

/* Screen dimensions */
#define CONFIG_SCREEN_WIDTH 160
#define CONFIG_SCREEN_HEIGHT 128

/* Screen pixel format */
#define CONFIG_PIX_FMT_RGB565
/* 96 KB of RAM: one byte per pixel in the framebuffer (20 KB instead of 40) */
#define CONFIG_FB_RGB332
/* No floating point unit: integer audio spectrum */
#define CONFIG_AFSPEC_FIXED

/* No HR_C6000: no DMR engine, no AMBE codec, no DMR menus */
#define CONFIG_NO_DMR

/* Debug: squelch, key, capture, storage and transmit readings on the K plug
 * console (115200). Off in normal builds; the kernel still reports faults
 * and heap overflows there. */
/* #define RD55_TRACE */

/* GPS receiver on USART2, see platform/drivers/GPS/gps_RD55.c */
#define CONFIG_GPS
#define CONFIG_NMEA_RBUF_SIZE 128

/* Battery type */
#define CONFIG_BAT_LIION
#define CONFIG_BAT_NCELLS 2

/* Screen has adjustable brightness */
#define CONFIG_SCREEN_BRIGHTNESS

#ifdef __cplusplus
}
#endif

#endif /* HWCONFIG_H */
