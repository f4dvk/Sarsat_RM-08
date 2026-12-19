/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * RM-08 code overlays (linker_script.ld, OVERLAY): code that never runs
 * together shares one RAM area, where it runs without wait states; each
 * group is copied there from the flash when it starts.
 *
 *  - a decoder (OpMode_Decoder, rtx thread): its group is loaded when it
 *    starts, and may not be replaced while it runs;
 *  - the satellites screen (ui_sat.c, user interface thread): SGP4 and the
 *    sky plot. The screen puts the radio in FM; it waits, without blocking,
 *    for the decoder of the area to stop, and no decoder of the area starts
 *    while it is open.
 */
#ifndef OVERLAY_RM08_H
#define OVERLAY_RM08_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum
{
    RM08_OV_NONE = 0,
    RM08_OV_SAT,       /* kept for the numbering: the satellites run from   */
                       /* the flash since 19/12/2026 (no group any more)    */
    RM08_OV_HF,        /* HF screen decoders: FT8, CW, RTTY, their spectrum */
    RM08_OV_SSTV,
    RM08_OV_POCSAG,    /* POCSAG, FLEX                                      */
    RM08_OV_SONDE,
    RM08_OV_ISM,       /* with the rtl_433 devices that ran from the RAM    */
    RM08_OV_MARINE,    /* AIS, DSC                                          */
    RM08_OV_ACARS,
    RM08_OV_COUNT
};

/* The group of a decoder (enum decoderKind); RM08_OV_NONE: in the flash. */
uint8_t rm08_ovOfDecoder(uint8_t kind);

/* rtx thread, before a decoder starts: its group in the area. False while
 * the satellites screen holds it (the decoder is tried again later). */
bool rm08_ovDecoderBegin(uint8_t id);

/* rtx thread, once the decoder has stopped: the area may be taken. */
void rm08_ovDecoderEnd(void);

/* User interface, satellites screen: true once their code is in the area.
 * The first call holds it (no decoder of the area starts any more); until
 * the decoder that runs there has stopped, false, and the screen waits. */
bool rm08_ovSatTry(void);

/* User interface: the satellites screen is not shown, the area is free. */
void rm08_ovSatRelease(void);

/* The group in the area now. */
bool rm08_ovIs(uint8_t id);

/* Bench (console C0): the area against the flash copy of its group;
 * returns the words that differ. */
uint32_t rm08_ovCheck(uint8_t *id, uint32_t *bytes);

#ifdef __cplusplus
}
#endif

#endif
