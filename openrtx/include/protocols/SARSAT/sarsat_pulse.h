/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sarsat_pulse.h -- third decoder of a SARSAT window, for the receivers whose
 * audio tap is high-passed (Retevis HA2: PA6, both the audio output and the
 * discriminator output of the BK4819). See sarsat_pulse.c.
 */
#ifndef SARSAT_PULSE_H
#define SARSAT_PULSE_H

#include <stdint.h>
#include "protocols/SARSAT/sarsat_decoder.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Work memory: one value a half-bit of the window. */
#define SARSAT_PULSE_MAX_HALF 640

/* samples[0..n-1]: the window of the engine (DC removed, any gain), rate in
 * Hz (a multiple of 800). Same return as sarsat_decode_window(): 1 a frame
 * with a good BCH in *out, -1 a frame found but BCH uncorrectable, 0 none. */
int sarsat_pulse_window(const int16_t *samples, int n, int rate, sarsat_result_t *out);

/* The tables of the decoder: a block of sarsat_pulse_work_bytes() bytes, or
 * NULL (no pulse decoder: sarsat_pulse_second() gives rc back). */
int  sarsat_pulse_work_bytes(void);
void sarsat_pulse_set_work(void *buf);

/* After the window slicers, rc being their answer: theirs when it can be
 * trusted, else that of the pulse decoder. */
int sarsat_pulse_second(int rc, const int16_t *samples, int n, int rate, sarsat_result_t *rp);

extern uint32_t sarsat_pulse_count;     /* frames it gave */
extern uint32_t sarsat_pulse_chase;     /* ... of which by flipping weak bits */
extern int32_t  sarsat_pulse_lastcost;

#ifdef __cplusplus
}
#endif

#endif
