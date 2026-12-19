/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * decoders.h -- receive-only decoder modes run on the flat discriminator
 * audio (AT1846S tap -> STM32 ADC), selected by rtxStatus.decoder while the
 * radio is in OPMODE_DECODER ("decoder" operating mode).
 */
#ifndef RTX_DECODERS_H
#define RTX_DECODERS_H

#include <stdint.h>

/*
 * Where the audio of the decoders is tapped on the MCU. On the RM-08 its
 * rest level is 1208 counts, not mid-scale, and the input stops at about
 * 3100 (measured on the radio, 2026-12-05): the level screens and the
 * clipping count take those values, or a correct level read as an "ADC
 * bias" fault. The bias comes from the board; nothing in the chip moves it.
 */
#ifdef PLATFORM_RM08
#define ADC_TAP_REST   1208
#define ADC_TAP_TOP    3100
#define ADC_TAP_TOL    400
#else
#define ADC_TAP_REST   2048
#define ADC_TAP_TOP    4095
#define ADC_TAP_TOL    700
#endif
/* largest swing around the rest level, the shorter side */
#define ADC_TAP_SWING  ((ADC_TAP_REST < (ADC_TAP_TOP - ADC_TAP_REST)) ? ADC_TAP_REST \
                                                                       : (ADC_TAP_TOP - ADC_TAP_REST))

enum decoderKind
{
    DEC_SARSAT = 0,     /* COSPAS-SARSAT 406 MHz beacons           */
    DEC_APRS,           /* APRS, AFSK 1200 Bd AX.25                */
    DEC_POCSAG,         /* Pagers: POCSAG 512 / 1200 / 2400 Bd, FLEX */
    DEC_SONDE,          /* Radiosondes: RS41, M10/M20, DFM         */
    DEC_SSTV,           /* SSTV images                             */
    DEC_ISM,            /* ISM 433 MHz OOK remotes and sensors     */
    DEC_MARINE,         /* Marine VHF: AIS, DSC (channel 70), ATIS */
    DEC_ACARS,          /* ACARS air band datalink, AM MSK 2400 bps */
    DEC_SATTLM,         /* Satellite telemetry: AX.25 over FSK 9k6 / 4k8 / 1k2 */
    DEC_COUNT,          /* the modes of the launcher and of the app     */
    /* RM-08: decoders of the HF screen (the SI4732 audio), not in the
     * launcher nor in the tables sized DEC_COUNT */
    DEC_FT8 = DEC_COUNT,
    DEC_CW,
    DEC_RTTY,
    DEC_FT4,            /* FT4, 7.5 s slots (dec_ft8.c built again)  */
    DEC_HFAPRS          /* APRS on HF, AFSK 300 Bd (dec_hfaprs.c)    */
};

/* Decoders fed by the raw discriminator output of the chip (no speech
 * filter): their level is far from the one of the filtered output, they
 * have their own audio gain setting on the RM-08 */
static inline bool dec_rawTap(uint8_t kind)
{
    return (kind == DEC_ISM) || (kind == DEC_SONDE) || (kind == DEC_MARINE) ||
           (kind == DEC_POCSAG) || (kind == DEC_SATTLM);
}


#endif /* RTX_DECODERS_H */
