/*
 * sarsat_decoder.h — hardware-independent glue: audio window -> sliced bits ->
 * T.001 parse -> formatted lines for the radio screen.
 *
 * No RP2040 headers here so the whole decode path builds and runs on a PC
 * (rp2040/test/host).
 */
#ifndef SARSAT_DECODER_H
#define SARSAT_DECODER_H

#include <stdint.h>
#include "protocols/SARSAT/dec406_v1g.h"

#define SARSAT_MAX_LINES 14    /* the radio screen scrolls; keep <= its buffer */
#define SARSAT_LINE_CHARS 22   /* 21 glyphs + NUL: the UV-K5 shows 18, the
                                * DM-1701 row fits 21 (7 px digits on 152 px),
                                * enough for "1G LONG TEST  proto 9" whole. */

typedef struct {
    int            valid;        /* 1 = a CRC-clean frame was decoded */
    int            frame_bits;   /* slicer output: 0 (no frame), 112 or 144 */
    int            crc_ok;       /* BCH result once frame_bits != 0 */
    char           raw_hex[40];  /* sliced frame as hex (sync included), or "" */
    char           hex_id[24];
    BeaconInfo1G   info;
    char           lines[SARSAT_MAX_LINES][SARSAT_LINE_CHARS];
    int            n_lines;
} sarsat_result_t;

/* Scan one FM-demodulated audio window for a 1G beacon burst. *out is always
 * filled (frame_bits / crc_ok / raw_hex tell you how far it got).
 * Returns:  1 = CRC-clean frame decoded (lines[] ready to send)
 *           0 = slicer found no frame
 *          -1 = frame sliced but BCH uncorrectable */
/* DM-1701 port: int16 samples (STM32 ADC stream type) + integer gain applied
 * on the fly by the slicer (see audio_slicer.h), so the window buffer is
 * never modified and no scratch copy is needed. */
int sarsat_decode_window(const int16_t *samples, int n, int rate,
                         int32_t gain_num, int32_t gain_den,
                         sarsat_result_t *out);

/* A frame already sliced: bits[0..len-1] (0 / 1), len 112 or 144, the 15
 * preamble bits and the 9 sync bits first. BCH, T.001 fields and lines as
 * sarsat_decode_window(). Returns 1 (valid) or -1 (BCH uncorrectable). */
int sarsat_decode_bits(const uint8_t *bits, int len, sarsat_result_t *out);

/* Build the human-readable lines for *out from out->info (called internally by
 * sarsat_decode_window; exposed for tests). */
void sarsat_format_lines(sarsat_result_t *out);

/* "DDD.ddddd" of |deg| with `dec` decimals, integer printf only (no %f). */
void sarsat_fmt_deg(char *out, int out_sz, double deg, int dec);

/* Work buffer (int16, at least the window length) for the second,
 * bit-synchronous decoder of sarsat_decode_window(); NULL: not used. */
/* tampon du second decodeur pour une fenetre de nsamples a rate Hz : taille,
 * puis remise (NULL : aucun) ; set_work rend le tampon precedent */
int   sarsat_decoder_work_bytes(int nsamples, int rate);
void *sarsat_decoder_set_work(void *buf, int nsamples, int rate);

#endif /* SARSAT_DECODER_H */
