/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ais.h -- AIS (marine Automatic Identification System) receiver:
 * GMSK 9600 bit/s, NRZI, HDLC framing with bit stuffing, CRC-16-CCITT
 * (ITU-R M.1371), from the FM discriminator audio.
 *
 * Streaming: feed one sample at a time (ais_sample), the slicer-domain
 * sample of decoder.h (dec_sample(): raw ADC minus DC, times 8). The
 * amplitude is arbitrary and the polarity irrelevant (NRZI). On every
 * frame with a valid CRC whose message type is supported the callback
 * fires with the decoded fields.
 *
 * Receive chain (see ais.c):
 *   sample -> DC removal -> three filters: a short boxcar low-pass (flat
 *   audio path), a half-bit equaliser (band-limited audio path) and the
 *   same equaliser smoothed -> per filter a peak tracker
 *   -> five slicers ("lanes"), hysteresis at a fraction of the peak
 *   -> per lane a transition bit PLL, NRZI, training + flag detection,
 *      de-stuffing, CRC; the first lane with a valid frame ends the burst
 *      for all of them.
 *
 * The lane structure (hysteresis slicer + transition DPLL, equaliser taps
 * half a bit apart, start on 12 training bits + flag) is ported from the
 * AIS RX overlay app of the F4HWN firmware, Copyright 2026 Armel F4HWN,
 * Apache License 2.0 -- see the notice in ais.c.
 *
 * No dynamic allocation, no stdio, integer only. sizeof(ais_t) is about
 * 0.55 kB.
 */
#ifndef AIS_H
#define AIS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AIS_BAUD        9600u
#define AIS_FILTERS     3u
#ifndef AIS_LANES
#define AIS_LANES       5u      /* see AIS_LANE_CFG in ais.c                  */
#endif
#define AIS_MAX_FRAME   64u     /* bytes between the flags, CRC included: one
                                 * slot messages (type 5 = 53 + 2 bytes)      */
#define AIS_DELAY       9u      /* delay line, samples (up to 8 samples/bit)  */

/* "not available" values of the AIS fields, kept as received */
#define AIS_SOG_NA      1023u   /* 0.1 kn; 1022 = 102.2 kn or more            */
#define AIS_COG_NA      3600u   /* 0.1 degree                                 */
#define AIS_HDG_NA      511u    /* degrees                                    */
#define AIS_NAV_NA      15u     /* navigational status "not defined"          */

/* ais_msg_t.flags: which fields this message carries */
#define AIS_F_POS       0x01u   /* lat_e5 / lon_e5 valid (not "not available")*/
#define AIS_F_NAV       0x02u   /* sog, cog, heading present (may each be NA) */
#define AIS_F_STATUS    0x04u   /* nav_status present (messages 1, 2, 3)      */
#define AIS_F_NAME      0x08u   /* name                                       */
#define AIS_F_CALL      0x10u   /* callsign                                   */
#define AIS_F_DEST      0x20u   /* dest                                       */
#define AIS_F_TYPE      0x40u   /* ship_type (aid type for message 21)        */
#define AIS_F_IMO       0x80u   /* imo (message 5)                            */

typedef struct
{
    uint8_t  type;          /* 1, 2, 3, 5, 18, 19, 21, 24                     */
    uint8_t  repeat;        /* repeat indicator                               */
    uint8_t  part;          /* message 24: 0 = part A, 1 = part B             */
    uint8_t  flags;         /* AIS_F_*                                        */
    uint8_t  fixed;         /* bits put right by the CRC (0, 1 or 2)          */
    uint32_t mmsi;
    int32_t  lat_e5;        /* 1e-5 degree, north positive (AIS_F_POS)        */
    int32_t  lon_e5;        /* 1e-5 degree, east positive                     */
    uint16_t sog;           /* 0.1 kn, AIS_SOG_NA                             */
    uint16_t cog;           /* 0.1 degree, AIS_COG_NA                         */
    uint16_t heading;       /* degrees true, AIS_HDG_NA                       */
    uint8_t  nav_status;    /* 0..15 (AIS_F_STATUS), else AIS_NAV_NA          */
    uint8_t  ship_type;     /* ship and cargo type; message 21: aid type      */
    uint32_t imo;           /* message 5, 0 = not available                   */
    char     name[21];      /* 6-bit ASCII, cut at '@', trailing spaces cut   */
    char     callsign[8];
    char     dest[21];
    const uint8_t *raw;     /* the message, bit 0 = MSB of raw[0] (no CRC);   */
    uint16_t raw_len;       /* valid during the callback only                 */
}
ais_msg_t;

typedef void (*ais_msg_cb)(const ais_msg_t *m, void *user);

/* weakest bit decisions remembered per frame, for the correction in ais.c */
#ifndef AIS_WEAK
#define AIS_WEAK        8u
#endif

/* one slicer: hysteresis threshold, bit clock, HDLC receiver */
typedef struct
{
    int32_t  wconf[AIS_WEAK]; /* the AIS_WEAK least sure bit decisions of the */
    uint16_t wpos[AIS_WEAK];  /* frame: margin and position in buf            */
    uint8_t  wmax;          /* the surest of them, replaced first             */
    uint32_t hist;          /* last 32 bits after NRZI, newest in bit 31      */
    int32_t  phase;         /* bit clock, 65536 = one bit                     */
    uint16_t nbits;         /* de-stuffed bits stored in buf                  */
    uint8_t  level;         /* slicer state                                   */
    uint8_t  sampled;       /* slicer state at the previous bit instant       */
    uint8_t  collecting;    /* inside a frame                                 */
    uint8_t  ones;          /* run of ones, for de-stuffing                   */
    uint8_t  buf[AIS_MAX_FRAME];
}
ais_lane_t;

typedef struct
{
    /* configuration, derived from the sample rate */
    uint32_t step;          /* bit clock increment per sample                 */
    uint8_t  d_lo, d_hi;    /* half a bit in samples, rounded down / up       */

    /* shared front end */
    int32_t  dc;            /* Q8                                             */
    int32_t  x[AIS_DELAY];  /* DC-free samples, x[0] newest                   */
    int32_t  u[AIS_DELAY];  /* sums of 3 of them, for the smoothed equaliser  */
    int32_t  peak[AIS_FILTERS]; /* Q4 peak of |filter output|, per filter         */
    uint16_t bad_timer;     /* a lane broke a frame: see ais_sample()         */

    ais_lane_t lane[AIS_LANES];

    ais_msg_cb cb;
    void      *user;

    /* counters */
    uint32_t n_sync;        /* bursts: training sequence + start flag found   */
    uint32_t n_ok;          /* frames with a valid CRC (any message type)     */
    uint32_t n_bad;         /* bursts whose frame failed (CRC, length)        */
    uint32_t n_fixed;       /* frames put right by the CRC (see frame_end())  */
    uint32_t n_msg;         /* messages delivered to the callback             */
}
ais_t;

/* rate: sample rate in Hz, 3 to 8 samples per bit (28800..76800; designed
 * and tested for 48000). Returns false, and leaves a decoder that ignores
 * its samples, for a rate out of range. */
bool ais_init(ais_t *a, uint32_t rate, ais_msg_cb cb, void *user);

/* one discriminator sample, DC roughly removed, any scale up to +/-2^18 */
void ais_sample(ais_t *a, int32_t s);

/* a lane is inside a frame, or hears the training sequence */
bool ais_busy(const ais_t *a);

/* Decode a message (bit 0 = MSB of p[0], CRC removed) into m. False when
 * the type is not supported or the length does not fit the type. */
bool ais_parse(const uint8_t *p, unsigned bytes, ais_msg_t *m);

/* CRC-16/X-25 over a frame, CRC bytes included: true when valid */
bool ais_crc_ok(const uint8_t *frame, unsigned bytes);

/* text of a navigational status (0..15), short enough for a small screen */
const char *ais_nav_text(uint8_t nav_status);

#ifdef __cplusplus
}
#endif

#endif /* AIS_H */
