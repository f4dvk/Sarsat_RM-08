/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sstvsend.h -- SSTV picture transmission, run by the FM operating mode
 * (OpMode_FM.cpp) on the frequency in use, with its power and its tone. The
 * UI asks for it; the rtx thread makes the audio (protocols/DECODERS/
 * sstv_tx.h) and keeps the transmitter on until the picture is over.
 */
#ifndef RTX_SSTVSEND_H
#define RTX_SSTVSEND_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

enum sstvSendState
{
    SSTVSEND_IDLE = 0,  /* nothing asked yet                               */
    SSTVSEND_TX,        /* on the air                                      */
    SSTVSEND_SENT,      /* picture sent                                    */
    SSTVSEND_STOPPED,   /* stopped by the user or a frequency change       */
    SSTVSEND_NOTX,      /* refused: transmission not allowed here          */
    SSTVSEND_FAIL       /* audio path or memory not available              */
};

/* Send the picture now in that mode (enum sstvMode), FM only. */
void    sstvsend_request(uint8_t mode);

/* Stop the transmission in progress. */
void    sstvsend_stop(void);

/* State of the last request (enum sstvSendState), and progress 0..100. */
uint8_t sstvsend_state(void);
uint8_t sstvsend_percent(void);

/* Audio blocks made too late in the last transmission (each one tears the
 * picture): 0 when all went well. */
uint16_t sstvsend_late(void);

/* Diagnostics of the last transmission: times the thread came by with no
 * block to make, and milliseconds the audio stream fell behind the clock. */
uint16_t sstvsend_early(void);
int16_t  sstvsend_lostMs(void);

#ifdef __cplusplus
}
#endif

#endif /* RTX_SSTVSEND_H */
