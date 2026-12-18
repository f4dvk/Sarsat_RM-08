/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_ft8.h -- FT8 decoder of the RM-08 HF receiver (the SI4732 audio on
 * the ADC input of the decoders), selected from the HF screen.
 *
 *   dec_ft8.c     the signal processing, rtx thread only (FPU)
 *   dec_ft8_ui.c  its clock, the messages and the waterfall row for the
 *                 screen, the callsign hashes: any thread, no FPU
 *
 * FT8 slots are 15 s long, on the UTC clock: the decoder needs the time to a
 * few tenths of a second. It comes from the GPS (each RMC), or from a key
 * pressed on a slot boundary (:00 :15 :30 :45), then follows the time offset
 * of what it decodes.
 *
 * FT4 (dec_ft4.c, the same code with slots of 7.5 s) shares all of this:
 * the decoder that runs sets the length of the slots (ft8_setSlot).
 */
#ifndef DEC_FT8_H
#define DEC_FT8_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FT8_LO_HZ     200       /* audio band searched                     */
#define FT8_HI_HZ     2950
#define FT8_UI_BINS   120       /* a waterfall row for the screen          */
#define FT8_MSG_N     16        /* messages kept for the screen            */

typedef struct
{
    char     text[32];          /* "CQ F4DVK JN19"                         */
    int8_t   snr;               /* dB in 2500 Hz, as WSJT-X                */
    int8_t   dt;                /* time offset, 0.1 s                      */
    uint16_t hz;                /* audio frequency of the lowest tone      */
    uint32_t sod;               /* UTC second of the day of its slot,
                                 * 0xFFFFFFFF: unknown (manual clock)       */
}
ft8_msg_t;

enum { FT8_CLK_NONE = 0, FT8_CLK_MANUAL, FT8_CLK_GPS };

typedef struct
{
    uint8_t  clock;             /* FT8_CLK_...                             */
    uint8_t  running;           /* the decoder runs                        */
    uint8_t  decoding;          /* a slot is being decoded                 */
    uint8_t  lastCount;         /* messages of the last slot               */
    uint8_t  lastCand;          /* candidates tried in it                  */
    uint16_t slotMs;            /* position in the slot now, ms            */
    uint32_t sod;               /* UTC second of the day, 0xFFFFFFFF unknown */
    uint32_t msgSeq;            /* counts the messages                     */
}
ft8_info_t;

/* clock: the GPS time of an RMC just received (second of the day) */
void     ft8_clockGps(uint32_t sod);
/* clock: the key pressed on a slot boundary */
void     ft8_clockManual(void);

void     ft8_info(ft8_info_t *i);
/* newest first; returns how many were copied */
uint8_t  ft8_messages(ft8_msg_t *out, uint8_t max);
/* for the application (btlink HFREAD): the messages after the number
 * `after` (msgSeq of the last one it has, 0 none), oldest first; *first is
 * the number of the first one copied, *newest the number of the last
 * message decoded. Messages are numbered from 1 since the start. */
uint8_t  ft8_messagesAfter(uint32_t after, ft8_msg_t *out, uint8_t max,
                           uint32_t *first, uint32_t *newest);
void     ft8_clearMessages(void);
/* the latest row of the waterfall, FT8_UI_BINS levels 0..255 from
 * FT8_LO_HZ to FT8_HI_HZ; returns its sequence number (0: none yet) */
uint32_t ft8_uiRow(uint8_t *row);

/* ---- between dec_ft8.c and dec_ft8_ui.c ---- */
/* length of the slots of the decoder that runs, ms: 15000 FT8, 7500 FT4 */
void     ft8_setSlot(uint16_t ms);
bool     ft8_clockNow(long long tick, long long *utcMs, uint8_t *src);
void     ft8_clockAdjust(int32_t ms);
void     ft8_pushMessage(const ft8_msg_t *m);
void     ft8_pushRow(const uint8_t *row);
void     ft8_setRun(bool run, bool decoding, uint8_t lastCount, uint8_t lastCand);
/* the callsign hash table of the message unpacker (ft8_lib) */
const void *ft8_hashIf(void);

#ifdef __cplusplus
}
#endif

#endif /* DEC_FT8_H */
