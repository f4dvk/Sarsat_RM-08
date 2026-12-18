/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BACKLIGHT_H
#define BACKLIGHT_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Low-level driver for backlight dimming control.
 * This header file only provides the API for driver initialisation and shutdown,
 * while effective setting of backlight level is provided by target-specific
 * sources by implementating display_setBacklightLevel().
 */

/**
 * Initialise backlight driver.
 */
void backlight_init();

/**
 * Terminate backlight driver.
 */
void backlight_terminate();

/**
 * Keep the backlight steadily on (software PWM stopped, pin high) during an
 * operation that stalls the CPU, such as programming the MCU flash; false
 * restores the dimming. Nothing changes while the backlight is off.
 *
 * @param hold: true to hold, false to release.
 */
void backlight_holdSteady(bool hold);


#ifdef __cplusplus
}
#endif

#endif /* BACKLIGHT_H */
