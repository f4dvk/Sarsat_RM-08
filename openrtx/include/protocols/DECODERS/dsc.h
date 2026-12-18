/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dsc.h -- receiver of the marine VHF DSC calls (Digital Selective Calling,
 * channel 70, ITU-R M.493) and of the inland-waterway ATIS identification
 * (ETSI EN 300 698 annex B). Both are the same signal: 1200 Bd FSK sub-carrier
 * in the FM audio, 1300 Hz (Y = 1) / 2100 Hz (B = 0), ten-unit error-detecting
 * code, DX/RX time diversity, phasing sequence, end of sequence, ECC.
 *
 * Streaming, integer only, no allocation, no stdio: the caller owns the
 * dsc_t, feeds one DC-free sample at a time (dec_sample() of decoder.h) and
 * gets one callback per call received.
 *
 *   input (9.6 .. 48 kS/s)
 *     -> clamp, 2nd order CIC decimator to 9.6 .. 19.2 kS/s (two additions
 *        per input sample; everything below runs at the decimated rate)
 *     -> band-pass, 1300 / 2100 Hz I/Q correlators sliding over one bit
 *     -> the leak between the two tones (not orthogonal over a bit) removed
 *     -> DSC_SLICERS parallel decisions on the tone energies (2100 Hz at
 *        -9 .. +6 dB of 1300 Hz: flat, de-emphasised or pre-emphasised
 *        audio), each with its bit DPLL and its sequence decoder
 *     -> phasing hunt, DX/RX diversity, end of sequence, ECC, field parser
 *
 * The sequence decoder (phasing hunt on DX 125 / RX 111..104, the search of
 * the end of a variable-length call, DX-else-RX character selection) is
 * ported from the ATIS RX / ATIS DSC RX apps of the F4HWN firmware, see the
 * notice in dsc.c.
 */
#ifndef DSC_H
#define DSC_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DSC_SLICERS    6
#define DSC_MAX_CHARS  32      /* characters A .. ECC of the longest call kept */
#define DSC_SPB_MAX    16      /* correlator window, decimated samples per bit */
/* symbols kept per slicer: the stream from index 12 (first format specifier
 * of the DX row) to the RX copy of the ECC of a DSC_MAX_CHARS call */
#define DSC_SLOTS      (2 + 2 * (DSC_MAX_CHARS - 1) + 5 + 1)

#define DSC_NONE       0xFF    /* a symbol field that is absent */

enum { DSC_KIND_DSC = 0, DSC_KIND_ATIS = 1 };

/* format specifier (dsc_msg_t.format) */
enum
{
    DSC_FMT_AREA       = 102,  /* geographic area                        */
    DSC_FMT_DISTRESS   = 112,  /* distress alert                         */
    DSC_FMT_GROUP      = 114,  /* ships having a common interest         */
    DSC_FMT_ALL_SHIPS  = 116,
    DSC_FMT_INDIVIDUAL = 120,  /* selective call to one station          */
    DSC_FMT_ATIS       = 121,  /* ETSI EN 300 698 annex B identification */
    DSC_FMT_AUTOMATIC  = 123   /* individual, semi-automatic service     */
};

/* category */
enum
{
    DSC_CAT_ROUTINE  = 100,
    DSC_CAT_SAFETY   = 108,
    DSC_CAT_URGENCY  = 110,
    DSC_CAT_DISTRESS = 112
};

/* nature of distress */
enum
{
    DSC_NAT_FIRE = 100, DSC_NAT_FLOODING, DSC_NAT_COLLISION, DSC_NAT_GROUNDING,
    DSC_NAT_LISTING, DSC_NAT_SINKING, DSC_NAT_DISABLED, DSC_NAT_UNDESIGNATED,
    DSC_NAT_ABANDON, DSC_NAT_PIRACY, DSC_NAT_MOB, DSC_NAT_EPIRB = 112
};

/* first telecommand (the most used ones) */
enum
{
    DSC_TC1_F3E_SIMPLEX  = 100, DSC_TC1_F3E_DUPLEX = 101, DSC_TC1_POLLING = 103,
    DSC_TC1_UNABLE       = 104, DSC_TC1_END_OF_CALL = 105, DSC_TC1_DATA = 106,
    DSC_TC1_DISTRESS_ACK = 110, DSC_TC1_DISTRESS_RELAY = 112,
    DSC_TC1_TEST         = 118, DSC_TC1_POSITION = 121, DSC_TC1_NO_INFO = 126
};

/* end of sequence */
enum { DSC_EOS_ACK_RQ = 117, DSC_EOS_ACK_BQ = 122, DSC_EOS = 127 };

typedef struct
{
    uint8_t  kind;             /* DSC_KIND_DSC / DSC_KIND_ATIS                 */
    bool     ecc_ok;           /* false: every character passed its ten-unit
                                  check but the ECC does not match: one of
                                  the fields is probably wrong                */
    uint8_t  format;           /* DSC_FMT_*                                    */
    uint8_t  category;         /* DSC_CAT_* (distress alert: DSC_CAT_DISTRESS;
                                  ATIS: DSC_NONE)                              */
    uint8_t  eos;              /* DSC_EOS_ACK_RQ, DSC_EOS_ACK_BQ or DSC_EOS    */

    char     self[11];         /* DSC: the 9 digits of the calling MMSI;
                                  ATIS: the 10 digits of the identity          */
    uint16_t mid;              /* maritime identification digits of self,
                                  0 when the identity carries none             */

    /* ---- DSC ---- */
    bool     has_dest;         /* individual, group, area, automatic           */
    bool     dest_is_area;     /* dest = the 10 digits of an area: quadrant,
                                  latitude (2), longitude (3) of the NW corner,
                                  latitude span (2), longitude span (2)        */
    char     dest[11];         /* 9 digits of the called MMSI, or the area     */
    uint8_t  tc1, tc2;         /* telecommands, DSC_NONE when absent           */

    bool     has_distress;     /* distress alert, acknowledgement or relay:
                                  the five fields below are meaningful         */
    char     distress_id[10];  /* ship in distress (ack / relay; the caller
                                  itself in an alert), "" when not identified  */
    uint8_t  nature;           /* DSC_NAT_*                                    */
    uint8_t  subsequent;       /* subsequent communications (100 = F3E)        */
    bool     pos_valid;        /* lat_e5 / lon_e5 valid (also set by a position
                                  message, see dsc.c)                          */
    int32_t  lat_e5, lon_e5;   /* 1e-5 degree, north and east positive         */
    bool     time_valid;
    uint8_t  hour, minute;     /* UTC                                          */

    bool     has_channel;      /* a VHF working channel is proposed            */
    uint16_t channel;          /* 16, 72, 1016...                              */

    /* ---- ATIS ---- */
    char     call[8];          /* call sign: second letter and four digits from
                                  the identity, the first letter from the MID
                                  ('?' when the MID is not in the small table
                                  of dsc.c); "" when the identity is not built
                                  from a call sign                             */

    /* ---- the characters as received: A, I1..In, EOS, ECC ---- */
    uint8_t  n_chars;
    uint8_t  chars[DSC_MAX_CHARS];
}
dsc_msg_t;

typedef void (*dsc_msg_cb)(const dsc_msg_t *m, void *user);

/* one decision chain: bit DPLL + sequence decoder */
typedef struct
{
    uint64_t sr;               /* last 50 bits, the oldest in bit 0            */
    uint16_t phase;            /* DPLL, 65536 per bit                          */
    uint8_t  prev;             /* last decision                                */
    uint8_t  idx;              /* stream index of the last symbol, 0 = hunting */
    uint8_t  nb;               /* bits of the symbol being read                */
    uint8_t  end;              /* stream index of the RX copy of the ECC, or 0 */
    uint8_t  buf[DSC_SLOTS];   /* stream symbols 12.. (DSC_NONE: bad check)    */
}
dsc_slicer_t;

typedef struct
{
    /* configuration, from the sample rate */
    uint8_t  decim;            /* CIC decimation                               */
    uint8_t  shift;            /* CIC output scaling                           */
    uint8_t  spb;              /* correlator window (decimated samples)        */
    uint8_t  dcnt;
    uint16_t pllStep;          /* DPLL step per decimated sample               */
    uint32_t stepY, stepB;     /* tone oscillators, 2^32 per cycle             */
    int16_t  bpB, bpA1, bpA2;  /* band-pass biquad, Q14                        */
    int16_t  gRe, gIm;         /* leak of one tone into the other correlator   */
    uint32_t holdN, dupN;      /* pending / duplicate windows, dec. samples    */

    /* front end */
    uint32_t i1, i2, z1, z2;   /* CIC integrators and combs                    */
    int32_t  x1, x2, y1, y2;   /* band-pass state                              */
    uint32_t phY, phB;
    int32_t  acc[4];           /* I/Q sums: 1300 Hz, 2100 Hz                   */
    int32_t  ring[DSC_SPB_MAX][4];
    uint8_t  rpos;

    dsc_slicer_t sl[DSC_SLICERS];

    /* delivery: a call is given once although several slicers decode it; a
     * call with a wrong ECC waits a little for a good copy from another one */
    uint32_t now;              /* decimated sample counter                     */
    uint32_t lastAt, pendAt;
    uint8_t  last[DSC_MAX_CHARS], pend[DSC_MAX_CHARS];
    uint8_t  lastN, pendN;

    dsc_msg_cb cb;
    void      *user;

    /* counters */
    uint32_t n_msg;            /* calls delivered with a good ECC              */
    uint32_t n_ecc_bad;        /* calls delivered with ecc_ok = false          */
    uint32_t n_sync;           /* phasing sequences found (all slicers)        */
    uint32_t n_drop;           /* sequences dropped after phasing: character
                                  lost in both copies, no end, unknown format,
                                  malformed call (all slicers)                 */
}
dsc_t;

/* rate: 9600 .. 48000 Hz. Returns false (decoder left idle) otherwise. */
bool dsc_init(dsc_t *d, uint32_t rate, dsc_msg_cb cb, void *user);

/* one sample, DC removed (dec_sample()), any amplitude up to +-32767 */
void dsc_sample(dsc_t *d, int32_t s);

/* true while one of the slicers is inside a sequence (phasing found) */
bool dsc_busy(const dsc_t *d);

/* The fields of a call from its characters A, I1..In, EOS (n of them, the
 * ECC not included). False when the call is malformed. Sets ecc_ok true and
 * copies the characters; used by the receiver, exposed for tests and replay. */
bool dsc_parse(const uint8_t *chars, int n, dsc_msg_t *m);

/* Symbol of a ten-unit word, first received bit in bit 0: 0..127, or
 * DSC_NONE when the check bits disagree. */
uint8_t dsc_symbol(uint32_t w);

#ifdef __cplusplus
}
#endif

#endif /* DSC_H */
