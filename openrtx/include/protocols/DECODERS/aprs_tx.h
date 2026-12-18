/*
 * aprs_tx.h — APRS transmission: AX.25 UI frame builder (position beacon) and
 * Bell-202 AFSK 1200 baud generator (NRZI, HDLC flags, bit stuffing, FCS).
 *
 * Streaming: afsk_begin() then afsk_fill() block after block, the audio goes
 * to the FM modulator. Integer only, host-testable (tests/decoders).
 */
#ifndef APRS_TX_H
#define APRS_TX_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define APRS_TX_MAX_FRAME 128         /* addresses + ctl + pid + info, no FCS */

enum
{
    APRS_PATH_DIRECT = 0,             /* no digipeater                         */
    APRS_PATH_W1,                     /* WIDE1-1                               */
    APRS_PATH_W1W2,                   /* WIDE1-1,WIDE2-1                       */
    APRS_PATH_W2,                     /* WIDE2-1                               */
    APRS_PATH_COUNT
};

typedef struct
{
    char        call[7];              /* "F4DVK", NUL terminated               */
    uint8_t     ssid;                 /* 0..15                                 */
    int32_t     lat_cm;               /* 0.01 minute, + = north                */
    int32_t     lon_cm;               /* 0.01 minute, + = east                 */
    char        sym_table;            /* '/' or '\\'                           */
    char        sym_code;
    uint8_t     path;                 /* APRS_PATH_x                           */
    const char *comment;              /* may be NULL                           */
} aprs_beacon_t;

/* A callsign fit for the air: 3..6 letters / digits, at least one of each,
 * not N0CALL. */
bool aprstx_callOk(const char *call);

/* Build the AX.25 UI frame (no FCS) of a position beacon without timestamp:
 * "!DDMM.hhN/DDDMM.hhEs comment". Returns its length, 0 on a bad callsign or
 * position or when it does not fit. */
int aprstx_buildBeacon(const aprs_beacon_t *b, uint8_t *out, int cap);

/* Build the AX.25 UI frame (no FCS) of a free info field (an APRS text
 * message, an ack): path WIDE1-1 alone (wide2 = 0) or WIDE1-1,WIDE2-<wide2>.
 * Returns its length, 0 on a bad callsign or when it does not fit. */
int aprstx_buildUi(const char *call, uint8_t ssid, const char *info,
                   uint8_t wide2, uint8_t *out, int cap);

/* The same frame over one of the APRS_PATH_x via lists (the beacon path
 * setting): used by the automatic ack, which follows the beacon. */
int aprstx_buildUiPath(const char *call, uint8_t ssid, const char *info,
                       uint8_t path, uint8_t *out, int cap);

typedef struct
{
    const uint8_t *frame;
    int       len;
    uint32_t  rate;
    int16_t   ampMark, ampSpace;      /* peak of the 1200 / 2200 Hz tones      */
    uint32_t  incMark, incSpace;      /* DDS phase steps                       */
    uint32_t  phase;
    uint32_t  bitAcc;                 /* sample clock, 1200 Bd in rate units   */
    uint16_t  preFlags, tailFlags;
    uint8_t   stage;                  /* 0 preamble, 1 data, 2 FCS, 3 tail, 4 end */
    int       pos;                    /* byte in the stage                     */
    uint8_t   cur, bitPos, ones;
    bool      stuffed;                /* the 0 after five 1s is waiting        */
    bool      tone;                   /* true = space (2200 Hz)                */
    uint16_t  fcs;
    bool      haveBit;
} afsk_tx_t;

/*
 * Start a frame. amp: peak level of the 2200 Hz tone (0..32767); preemph:
 * the 1200 Hz tone 5 dB below, as a radio fed by its microphone input does
 * (false: both tones equal). preMs: flags sent before the frame (TX delay).
 */
void afsk_begin(afsk_tx_t *t, const uint8_t *frame, int len, uint32_t rate,
                int16_t amp, bool preemph, uint16_t preMs);

/* For a modulator outside the MCU, a tone generator retuned at each bit
 * (the RM-08: Tone1 of the BK4829, as the UV-K5 ports): after afsk_begin(),
 * the tone of the next bit, HDLC framing, stuffing and NRZI done -- 0 mark
 * (1200 Hz), 1 space (2200 Hz) --, -1 once the frame is over. Plain integer
 * work on *t: callable from an interrupt. */
int afsk_nextTone(afsk_tx_t *t);

/* Write the next n samples. Returns how many belong to the frame: fewer than
 * n means the frame is over (the rest of the block is silence). */
int afsk_fill(afsk_tx_t *t, int16_t *buf, int n);

/* Plain tone (deviation setting): n samples of freq at peak amp, *phase keeps
 * the tone continuous from one block to the next. */
void afsk_tone(uint32_t *phase, uint32_t freq, uint32_t rate, int16_t amp,
               int16_t *buf, int n);

#ifdef __cplusplus
}
#endif

#endif /* APRS_TX_H */
