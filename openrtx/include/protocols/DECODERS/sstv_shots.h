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
}
sstv_shot_t;

/* A picture is stored; its description when `out` is not NULL. */
bool sstv_shotInfo(sstv_shot_t *out);

/* Called by the decoder for every row it decodes, before it is reduced for
 * the screen: writes it into the flash when the room is erased. Cheap
 * (~8 ms a row at 320 points), in the thread that decodes. */
void sstv_shotRow(const uint16_t *row, uint16_t y, uint16_t width,
                  uint16_t height, const char *mode);

/* Called by the screen a few times a second: erases the sectors ahead of
 * the rows being written (one sector a call, ~45 ms) and writes the header
 * once the picture is whole. */
void sstv_shotPump(uint32_t utc);

/* Read the stored picture back into the buffer of the decoder, reduced to
 * the screen size: that is how the radio shows it again. */
bool sstv_shotShow(void);

/* Pixels of the stored picture, for the Bluetooth link (RGB565, rows of
 * `w` points from the top). 0 when read. */
int  sstv_shotRead(uint32_t off, void *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* SSTV_SHOTS_H */
