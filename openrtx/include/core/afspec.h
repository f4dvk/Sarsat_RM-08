/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * afspec.h -- audio spectrum of the FM receiver (discriminator audio, taken
 * before the squelch so it runs with the squelch closed), computed in the
 * rtx thread from the RTX->MCU capture, read by the VFO screen.
 */
#ifndef AFSPEC_H_INCLUDED
#define AFSPEC_H_INCLUDED

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AFSPEC_BARS   51        /* 3 FFT bins each: 0..~3.95 kHz at 13.2 kHz */

/* rtx thread: a block of ADC samples (any DC offset) at the given rate */
void afspec_feed(const int16_t *s, size_t n, uint32_t rate);

/* rtx thread: capture stopped (TX, spectrum off) */
void afspec_reset(void);

/* Give the heap back (snap + FFT buffers, ~6 KB): called when a decoder mode
 * starts; the buffers come back on the next FM block with the spectrum on. */
void afspec_release(void);

/* UI: bar levels and peak marks, 0..255 (-57..-3 dBFS: on the RM-08 the
 * top is a tone at the clipping edge of the capture); false when no audio
 * arrived for 0.5 s. hzPerBar: width of one bar. */
bool afspec_get(uint8_t *bars, uint8_t *peaks, uint16_t *hzPerBar);

/* rtx thread: the capture clipped in the block just fed (squelch open) */
void afspec_clip(void);

/* UI: the capture clipped less than 0.4 s ago: the bars turn red */
bool afspec_clipping(void);

#ifdef __cplusplus
}
#endif

#endif /* AFSPEC_H_INCLUDED */
