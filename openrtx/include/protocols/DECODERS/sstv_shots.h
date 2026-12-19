/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sstv_shots.h -- the last picture received in SSTV, kept in the external
 * flash at the size it came in (sstv_shots.c), so it can be looked at again
 * on the radio and taken by the application in full quality once it is
 * whole -- the row-by-row transfer while it comes in was unreliable (user,
 * 19/12/2026).
 */
#ifndef SSTV_SHOTS_H
#define SSTV_SHOTS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "protocols/DECODERS/sstv_view.h"

/* declog_entry_t.sub of the history entry that stands for a picture kept
 * in the flash: the history screen shows the picture instead of a card. */
#define SSTV_HIST_SUB   0xA5

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint16_t w, h;          /* size stored (320 x 256 at most)           */
    uint16_t srcW, srcH;    /* size it was received at                   */
    uint32_t rows;          /* rows written: a short count means the
                             * picture is partly black                   */
    uint32_t utc;           /* UTC seconds, 0 when the radio had no time */
    char     mode[16];      /* "Martin M1"                               */
    bool     thumb;         /* a reduced copy is stored too: sstv_shotLine()
                             * reads that one, half the bytes            */
}
sstv_shot_t;

/* A picture is stored; its description when `out` is not NULL. */
bool sstv_shotInfo(sstv_shot_t *out);

/* Called by the decoder for every row it decodes, before it is reduced for
 * the screen: the row waits in RAM for the screen thread, which writes it.
 * `sure`: the decoder has seen enough line syncs to tell a picture from a
 * start on noise -- the picture stored is given up only then. */
void sstv_shotRow(const uint16_t *row, uint16_t y, uint16_t width,
                  uint16_t height, const char *mode, bool sure);

/* Called by the decoder when the picture is over; `keep` false for a start
 * on noise. A picture broken off is kept when half of it came in. */
void sstv_shotEnd(bool keep);

/* Called by the screen a few times a second: once the picture is sure,
 * erases the sectors ahead of the rows (one a call, ~45 ms), writes the
 * rows that wait, and the header when the picture is over. */
void sstv_shotPump(uint32_t utc);

/* Read the stored picture back into the buffer of the decoder, reduced to
 * the screen size, and tell the view: that is how the radio shows it again
 * (OK in the SSTV screen). */
bool sstv_shotShow(void);

/* The same, into any buffer of SSTV_VIEW_W x SSTV_VIEW_H points: the
 * history screen builds its own, with no decoder running. */
bool sstv_shotInto(sstv_pix_t *dst);

/* One row of it (SSTV_VIEW_W points), `s` from sstv_shotInfo(): the history
 * screen draws the picture row by row with no buffer for the whole of it --
 * the 40 KB were not there with the receiver in FM (user, 19/12/2026). */
bool sstv_shotLine(const sstv_shot_t *s, uint16_t oy, sstv_pix_t *row);

/* Told by sstv_shots.c when the stored picture is back in the view buffer
 * (dec_sstv.cpp: the view belongs to the decoder). */
void sstv_viewRestored(const char *mode, uint16_t srcH);

/* Pixels of the stored picture, for the Bluetooth link (RGB565, rows of
 * `w` points from the top). 0 when read. */
int  sstv_shotRead(uint32_t off, void *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* SSTV_SHOTS_H */
