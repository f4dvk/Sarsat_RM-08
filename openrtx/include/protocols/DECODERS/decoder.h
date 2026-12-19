/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * decoder.h -- plug-in interface of the decoder modes. The decoder operating
 * mode (OpMode_Decoder) captures the flat discriminator audio at `rate` and
 * hands every block of raw 12-bit ADC samples (mid-scale ~2048) to feed().
 * Decoders publish their results in declog (or, for SARSAT, its own report).
 */
#ifndef DECODER_H
#define DECODER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    const char *name;
    uint32_t    rate;                                   /* ADC rate, Hz       */
    bool      (*start)(uint32_t rate);                  /* false: no memory   */
    void      (*feed)(const int16_t *adc, size_t n);    /* raw 12-bit samples */
    void      (*stop)(void);
}
decoder_t;

const decoder_t *decoder_get(uint8_t kind);

/* Satellite telemetry: the rate the satellite screen asks for, from the
 * table of the application (9600, 4800, 1200; 0 = the two usual ones at
 * once). Set before the mode opens. */
void dec_sattlm_setBaud(uint16_t baud);

/* APRS: run the demodulator always on (background APRS in FM, dec_aprs.c) */
void dec_aprs_setOpen(bool open);

/* APRS decoder state for the VFO screen: running, channel busy (quieted
 * hiss or carrier), frames decoded since start, frames with a bad CRC
 * (flags heard but data broken: the audio reaches the decoder). */
void dec_aprs_stats(bool *run, bool *busy, uint32_t *pkt, uint32_t *bad);

/* Background APRS on an APRS frequency: the AT1846S runs flat there, the
 * second demodulator then de-emphasises (as in the APRS mode). */
void dec_aprs_setFlat(bool flat);

/* APRS: every intact AX.25 frame (no FCS) is also handed to this function,
 * from the thread that feeds the decoder; NULL = none */
void dec_aprs_setTap(void (*tap)(const uint8_t *ax25, int len));

/* APRS heard on HF (dec_hfaprs.c, RM-08): a frame (no FCS) shown and kept
 * as the VHF ones are -- decoder log, stations and traffic of the
 * application -- but never repeated, given to a KISS client nor answered
 * (an ack would go out on VHF) */
void dec_aprs_frameHf(const uint8_t *ax25, int len, bool fixed);

/* Slow DC tracker + gain, the slicer-domain sample used by the RP2040 and
 * UVLink decoders: (raw - dc) << 3. */
typedef struct { int32_t q8; bool init; } dec_dc_t;

static inline int32_t dec_sample(dec_dc_t *d, int16_t raw)
{
    if(!d->init) { d->q8 = (int32_t) raw << 8; d->init = true; }
    d->q8 += (((int32_t) raw << 8) - d->q8) >> 12;
    return ((int32_t) raw - (d->q8 >> 8)) * 8;
}

/* FNV-1a, for entry keys */
static inline uint32_t dec_hash(const void *p, size_t n, uint32_t h)
{
    const uint8_t *b = (const uint8_t *) p;
    if(h == 0) h = 2166136261u;
    for(size_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
    return h ? h : 1;
}

#ifdef __cplusplus
}
#endif

#endif /* DECODER_H */
