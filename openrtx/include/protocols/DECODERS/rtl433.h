/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * rtl433.h -- a selection of rtl_433 device decoders (GPL-2.0-or-later,
 * protocols/DECODERS/rtl433/) run on the frames voted by the ISM plug-in:
 * weather sensors and similar OOK PPM / PWM devices, decoded to real values
 * (temperature, humidity, battery, rain, wind...).
 */
#ifndef RTL433_H
#define RTL433_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/fskburst.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Try the decoders on one voted frame.
 * bits: one bit per byte (0 / 1), as sliced by the ISM plug-in (PWM: long
 * pulse = 1, PPM: long gap = 1); n: number of bits.
 * lo / hi: measured short / long pulse (PWM) or gap (PPM) widths, us: only
 * the decoders with a matching timing are tried.
 * On success the title and value lines are added to e, mic gets the
 * integrity check of the protocol ("CRC", "CHECKSUM", "" when none) and the
 * function returns true.
 */
bool rtl433_decode(const uint8_t *bits, int n, bool pwm, uint32_t lo, uint32_t hi,
                   declog_entry_t *e, char *mic, size_t micLen);

/*
 * Try the FSK decoders on one burst (fskburst.h): the hiss envelope trace
 * is integrated over each device's bit width, with a small phase search
 * and both polarities (the mark frequency is not known). On success e has
 * been declog_init()ed with a key made of the decoded fields and filled
 * with the title and value lines; mic gets the integrity check name.
 */
bool rtl433_decodeFsk(const fsk_packet_t *pk,
                      declog_entry_t *e, char *mic, size_t micLen);

#ifdef RTL433_TEST
/* host tests: the FSK path on one burst */
bool rtl433_testFsk(const fsk_packet_t *pk);
#endif

#ifdef RTL433_TEST
/* host tests: run one decoder (index in the table) on a frame, rtl_433 bit
 * order (PWM short = 1), the raw fields printed to stdout */
int         rtl433_count(void);
const char *rtl433_name(int i);
bool        rtl433_testOne(int i, const uint8_t *bytes, int n, int reps);
#endif

#ifdef __cplusplus
}
#endif

#endif /* RTL433_H */
