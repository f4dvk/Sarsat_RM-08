/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_sstv.cpp -- SSTV plug-in on the PicoSSTV decoder (Copyright (c) 2025
 * Jonathan P Dawson, MIT, see LICENSE.PicoSSTV-MIT): Martin M1/M2, Scottie
 * S1/S2/DX, PD 50/90/120/180, SC2 60/120/180, Robot 24/36/72, B&W 8/12.
 * PicoSSTV pulls one sample at a time, the subclass serves them from the
 * captured block; decoded lines are downscaled to the screen buffer.
 */
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/sstv_decoder.h"
#include "protocols/DECODERS/sstv_view.h"
#include "protocols/DECODERS/sstv_shots.h"
#include "protocols/DECODERS/dec_mem.h"
#include <new>

static sstv_view_t view;

/* The ADC has no anti-alias filter: capture at 30 kHz, low-pass (15 taps,
 * 6 kHz, Hamming) and keep one sample in two for PicoSSTV at 15 kHz, so
 * that the discriminator hiss between 7.5 and 15 kHz does not fold into
 * the 1100-2300 Hz SSTV band. */
#define SSTV_DECIM   2
#define SSTV_NTAPS   15
static const int32_t firQ15[SSTV_NTAPS] = { 70, 207, 0, -1082, -1309, 2527, 9438, 13066, 9438, 2527, -1309, -1082, 0, 207, 70 };
static int16_t  hist[SSTV_NTAPS];
static unsigned hpos, phase;
static int16_t *dbuf  = NULL;
static size_t   dsize = 0;


/* read by the screens and the Bluetooth link at any time: on the RM-08 it
 * stays in the flash while the rest of this file is an overlay, loaded only
 * while the decoder runs (linker_script.ld) */
#ifdef PLATFORM_RM08
extern "C" const sstv_view_t *sstv_getView(void) __attribute__((section(".restext")));
#endif
extern "C" const sstv_view_t *sstv_getView(void)
{
    return &view;
}

/* The picture read back from the flash (sstv_shots.c) has been put in the
 * view buffer: the screen has to be told, or it keeps showing "EN ECOUTE"
 * and the key did nothing visible until the next picture came (user,
 * 19/12/2026). Resident as well: the screen calls it with no decoder. */
#ifdef PLATFORM_RM08
extern "C" void sstv_viewRestored(const char *mode, uint16_t srcH) __attribute__((section(".restext")));
#endif
extern "C" void sstv_viewRestored(const char *mode, uint16_t srcH)
{
    if((mode != NULL) && (mode[0] != '\0'))
        snprintf(view.mode, sizeof(view.mode), "%s", mode);
    view.srcHeight = srcH;
    view.srcLine   = (srcH > 0) ? (uint16_t) (srcH - 1) : 0;
    view.inProgress = false;
    view.lines++;                       /* the screen redraws on this */
}

class SstvRx : public c_sstv_decoder
{
public:
    SstvRx(float fs) : c_sstv_decoder(fs), blk(NULL), idx(0) { memset(&dc, 0, sizeof(dc)); }

    void run(const int16_t *b, size_t n)
    {
        blk = b;
        for(idx = 0; idx < n; )
        {
            bool before = view.inProgress;
            bool inProgress = view.inProgress;
            bool done = decode_image_non_blocking(30, true, inProgress);
            view.inProgress = inProgress;
            /* the copy kept in the flash is closed with the picture: a
             * start on noise leaves the one stored alone (sstv_shots.c) */
            if(done) sstv_shotEnd(end_reason() != end_false_start);
            else if(before && !inProgress) sstv_shotEnd(true);
            if(!done && before && !inProgress && (view.srcHeight != 0))
            {
                /* image given up (signal lost): keep a trace of it */
                declog_entry_t e;
                declog_init(&e, 0);
                declog_add(&e, DL_TITLE, "SSTV %s", view.mode);
                declog_add(&e, DL_WARN, "interrupted at %u%%",
                           (unsigned) ((view.srcLine + 1) * 100u / view.srcHeight));
                declog_push(&e);
            }
            if(done && (end_reason() == end_false_start))
            {
                /* a start on noise, given up after a few lines: not a picture */
                view.inProgress = false;
            }
            else if(done && (end_reason() == end_other_mode) && (view.srcHeight != 0))
            {
                /* another picture began over this one */
                view.inProgress = false;
                declog_entry_t e;
                declog_init(&e, 0);
                declog_add(&e, DL_TITLE, "SSTV %s", view.mode);
                declog_add(&e, DL_WARN, "interrupted at %u%%",
                           (unsigned) ((view.srcLine + 1) * 100u / view.srcHeight));
                declog_push(&e);
            }
            else if(done)
            {
                view.inProgress = false;
                view.images++;
                declog_entry_t e;
                declog_init(&e, 0);
                declog_add(&e, DL_TITLE, "SSTV %s", view.mode);
                declog_add(&e, DL_INFO, "image %lu received", (unsigned long) view.images);
                declog_push(&e);
            }
        }
    }

private:
    const int16_t *blk;
    size_t         idx;
    dec_dc_t       dc;

    int16_t get_audio_sample() override
    {
        int32_t s = dec_sample(&dc, blk[idx++]);
        if(s > 32767)  s = 32767;
        if(s < -32768) s = -32768;
        return (int16_t) s;
    }

    void image_write_line(uint16_t line[], uint16_t y, uint16_t width,
                          uint16_t height, const char *mode) override
    {
        if((view.pix == NULL) || (width == 0) || (height == 0)) return;
        /* the station has stopped: what follows is the receiver hiss, not
         * the picture -- the row is left as it is (user, 19/12/2026) */
        if(!line_in_sync()) return;
        /* the row as it was received goes to the flash first (sstv_shots.c):
         * the screen keeps only a reduced copy, and the application wants
         * the picture in full quality once it is whole (19/12/2026) */
        sstv_shotRow(line, y, width, height, mode, sync_count() >= 3);
        if(strncmp(view.mode, mode, sizeof(view.mode) - 1) != 0)
        {
            strncpy(view.mode, mode, sizeof(view.mode) - 1);
            view.mode[sizeof(view.mode) - 1] = '\0';
        }
        uint32_t oy = ((uint32_t) y * SSTV_VIEW_H) / height;
        if(oy >= SSTV_VIEW_H) return;

        sstv_pix_t *row = &view.pix[oy * SSTV_VIEW_W];
        for(uint32_t ox = 0; ox < SSTV_VIEW_W; ox++)
        {
            /* average the source pixels that fall in this screen column */
            uint32_t x0 = (ox * width) / SSTV_VIEW_W;
            uint32_t x1 = ((ox + 1) * width) / SSTV_VIEW_W;
            if(x1 <= x0) x1 = x0 + 1;
            uint32_t r = 0, g = 0, b = 0, k = 0;
            for(uint32_t x = x0; (x < x1) && (x < width); x++, k++)
            {
                uint16_t p = line[x];
                r += (p >> 11) & 0x1F;
                g += (p >> 5) & 0x3F;
                b += p & 0x1F;
            }
            if(k == 0) k = 1;
#ifdef SSTV_PIX_332
            row[ox] = (uint8_t) ((((r / k) >> 2) << 5) | (((g / k) >> 3) << 2) | ((b / k) >> 3));
#else
            row[ox] = (uint16_t) (((r / k) << 11) | ((g / k) << 5) | (b / k));
#endif
        }
        view.srcLine   = y;
        view.srcHeight = height;
        view.lines++;
    }
};

static SstvRx *rx = NULL;

static bool start(uint32_t rate)
{
    memset(&view, 0, sizeof(view));
    /* decoder memory (dec_mem.h): the picture, then the decoder built in place */
    view.pix = (sstv_pix_t *) dec_alloc(SSTV_VIEW_W * SSTV_VIEW_H * sizeof(sstv_pix_t));
    void *mem = dec_alloc(sizeof(SstvRx));
    rx = (mem != NULL) ? new (mem) SstvRx((float) rate / SSTV_DECIM) : NULL;
    for(unsigned k = 0; k < SSTV_NTAPS; k++) hist[k] = 2048;
    hpos = phase = 0;
    if((view.pix == NULL) || (rx == NULL))
    {
        dec_free(view.pix); view.pix = NULL;
        if(rx != NULL) { rx->~SstvRx(); dec_free(rx); }
        rx = NULL;
        return false;
    }
    memset(view.pix, 0, SSTV_VIEW_W * SSTV_VIEW_H * sizeof(sstv_pix_t));
    declog_status("waiting for a sync");
    return true;
}

static void feed(const int16_t *adc, size_t n)
{
    if(rx == NULL) return;

    /* decimating FIR on the raw ADC counts (DC is removed later) */
    size_t need = n / SSTV_DECIM + 1;
    if(dsize < need)
    {
        dec_free(dbuf);
        dbuf  = (int16_t *) dec_alloc(need * sizeof(int16_t));
        dsize = (dbuf != NULL) ? need : 0;
        if(dbuf == NULL) return;
    }
    size_t m = 0;
    for(size_t i = 0; i < n; i++)
    {
        hist[hpos] = adc[i];
        hpos = (hpos + 1) % SSTV_NTAPS;
        if(++phase < SSTV_DECIM) continue;
        phase = 0;
        int32_t acc = 0;
        for(unsigned k = 0; k < SSTV_NTAPS; k++)
            acc += firQ15[k] * hist[(hpos + k) % SSTV_NTAPS];
        dbuf[m++] = (int16_t) (acc >> 15);
    }
    rx->run(dbuf, m);

    char s[DECLOG_CHARS + 6];
    if(view.inProgress)
        snprintf(s, sizeof(s), "%s  %u%%", view.mode,
                 view.srcHeight ? (unsigned) ((view.srcLine + 1) * 100u / view.srcHeight) : 0u);
    else
        snprintf(s, sizeof(s), "%s  %lu img", view.mode[0] ? view.mode : "waiting",
                 (unsigned long) view.images);
    declog_status(s);
}

static void stop(void)
{
    if(rx != NULL) { rx->~SstvRx(); dec_free(rx); }
    rx = NULL;
    dec_free(dbuf); dbuf = NULL; dsize = 0;
    sstv_pix_t *p = view.pix;
    view.pix = NULL;
    dec_free(p);
}

extern "C" const decoder_t dec_sstv = { "SSTV", 30000, start, feed, stop };
