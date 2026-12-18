/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dcs.h -- DCS (CDCSS) code table and Golay(23,12) code words.
 *
 * Code table and code word layout from the UV-K5 firmware (dcs.c, Copyright
 * 2023 Dual Tachyon, Apache-2.0, as kept in F4HWN v6). A DCS selection is
 * stored on one byte, as in the v6 menu: 0 = off, 1..104 = code N (normal),
 * 105..208 = code I (inverted).
 */
#ifndef DCS_H
#define DCS_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DCS_CODE_COUNT  104
#define DCS_SEL_MAX     (2 * DCS_CODE_COUNT)

/** Octal code value of a table index (0..103), e.g. index 0 -> 023 (0x13). */
uint16_t dcs_codeValue(uint8_t index);

/** 23-bit code word for a selection 1..208 (0 if off or out of range). */
uint32_t dcs_codeWord(uint8_t sel);

/** "D023N", "D023I" or "OFF". */
void dcs_selName(uint8_t sel, char *buf, size_t len);

/** Table index of an octal code value, -1 if not a standard code. */
int dcs_findCode(uint16_t value);

/** Selection is a valid DCS code (1..208). */
static inline bool dcs_selValid(uint8_t sel)
{
    return (sel >= 1) && (sel <= DCS_SEL_MAX);
}

#ifdef __cplusplus
}
#endif

#endif /* DCS_H */
