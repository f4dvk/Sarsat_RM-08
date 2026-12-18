/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_aprs.h -- APRS station symbol icons (tools/aprs_icons.py), coloured by
 * category, for the APRS popup and the APRS mode cards.
 */
#ifndef UI_APRS_H
#define UI_APRS_H

#include <stdbool.h>
#include <stdint.h>
#include "core/graphics.h"
#include "protocols/DECODERS/declog.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UI_APRS_ICON 20      /* icon size, pixels */

/* Icon of an APRS entry at x, y (top left) with a soft halo; colour of the
 * category returned in *col when not NULL. */
void ui_aprsIcon(int16_t x, int16_t y, const declog_entry_t *e, color_t *col);

#ifdef __cplusplus
}
#endif

#endif /* UI_APRS_H */
