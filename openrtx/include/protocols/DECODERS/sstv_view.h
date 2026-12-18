/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sstv_view.h -- SSTV image being received, downscaled to the 160x128
 * screen (RGB565), read by the SSTV screen while the rtx thread writes it.
 */
#ifndef SSTV_VIEW_H_INCLUDED
#define SSTV_VIEW_H_INCLUDED

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SSTV_VIEW_W 160
#define SSTV_VIEW_H 128

/* Pixel of the picture kept for the screen: RGB565, or RGB332 on the RD-55
 * (1 byte per pixel framebuffer, 20 KB instead of 40 KB for the picture) */
/* RM-08: RGB565, its panel shows 65536 colours and its 224 KB of RAM hold
 * the 40 KB (the 256 colours showed as flat patches, user 2026-12-05) */
#if defined(PLATFORM_RD55) && !defined(PLATFORM_RM08)
#define SSTV_PIX_332 1
typedef uint8_t  sstv_pix_t;
#else
typedef uint16_t sstv_pix_t;
#endif

typedef struct
{
    sstv_pix_t *pix;          /* SSTV_VIEW_W x SSTV_VIEW_H, NULL if no image   */
    char      mode[16];       /* "Martin M1", "" before the first sync         */
    uint16_t  srcLine;        /* last source line written                      */
    uint16_t  srcHeight;      /* source image height                           */
    bool      inProgress;
    uint32_t  images;         /* images completed                              */
    uint32_t  lines;          /* lines written since start (redraw trigger)    */
}
sstv_view_t;

const sstv_view_t *sstv_getView(void);

#ifdef __cplusplus
}
#endif

#endif /* SSTV_VIEW_H_INCLUDED */
