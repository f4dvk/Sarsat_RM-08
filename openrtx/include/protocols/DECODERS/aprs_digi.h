/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * aprs_digi.h -- APRS WIDEn-N digipeater (New N-Paradigm, WIDE1 to WIDE3 as
 * selected) and KISS framing for a TNC over the USB serial port. Pure
 * functions on AX.25 frames (no FCS), host-testable
 * (tests/decoders/test_aprsdigi.c).
 *
 * Digipeater rule (the one of the RP2040 board, Sarsat_UV-K1-5_RP2040): a UI
 * frame is repeated when the first path address not yet used (H bit clear)
 * is WIDEn-N with n inside the selected level (1, 1-2 or 1-3) and N >= 1.
 * Its hop count is decremented ("WIDE2-2" -> "WIDE2-1", the alias keeps its
 * name) and the digipeater's own callsign is inserted ahead of it with the H
 * bit set, so every hop stays visible: "F4DVK-3*,WIDE2-1". The alias gets
 * its own H bit once its last hop is used ("WIDE1-1" -> "F4DVK-3*,WIDE1*").
 * When there is no room for that trace hop (8 path addresses already, or the
 * frame at its full length) the alias itself is replaced by the callsign.
 *
 * The same packet (source, destination and information field, whatever its
 * path) is not repeated again for 30 s, the station never repeats its own
 * frames, and never a frame already carrying its callsign in the path.
 */
#ifndef APRS_DIGI_H
#define APRS_DIGI_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

enum
{
    APRS_DIGI_OFF = 0,
    APRS_DIGI_W1,           /* WIDE1-N only (fill-in digipeater)   */
    APRS_DIGI_W1W2,         /* WIDE1-N and WIDE2-N                 */
    APRS_DIGI_W1W2W3,       /* WIDE1-N, WIDE2-N and WIDE3-N        */
    APRS_DIGI_COUNT
};

#define APRS_DIGI_DUPES   8
#define APRS_DIGI_HOLD_MS 30000u

typedef struct
{
    uint32_t hash[APRS_DIGI_DUPES];
    uint32_t tick[APRS_DIGI_DUPES];
    uint8_t  next;
    uint32_t n_repeated, n_dupes;
    /* the last frame repeated, for the user interface: what is left of the
     * path ("WIDE2-1", "WIDE1" once used up) and when it was repeated */
    char     last[10];
    uint32_t last_at;
}
aprs_digi_t;

void aprs_digi_init(aprs_digi_t *d);

/*
 * Frame `in` (len bytes) heard at time now (ms): when it is to be repeated,
 * writes the frame to transmit to out and returns its length (len, or len + 7
 * with the trace hop inserted), else 0. call: own callsign ("F4DVK"),
 * ssid 0..15. cap must be at least len + 7 for the trace hop.
 */
int aprs_digi_process(aprs_digi_t *d, uint8_t mode, const char *call, uint8_t ssid,
                      const uint8_t *in, int len, uint32_t now, uint8_t *out, int cap);

/* ----------------------------------------------------------------- KISS -- */

#define KISS_FEND  0xC0
#define KISS_FESC  0xDB
#define KISS_TFEND 0xDC
#define KISS_TFESC 0xDD

/* AX.25 frame to a KISS data frame (port 0). Returns the bytes written,
 * 0 when out is too small (worst case 2 * len + 3). */
int kiss_encode(const uint8_t *ax25, int len, uint8_t *out, int cap);

typedef struct
{
    uint8_t  buf[330];      /* frame being received from the host */
    uint16_t n;
    bool     in, esc, cmd, drop;
}
kiss_rx_t;

void kiss_rx_init(kiss_rx_t *k);

/* One byte from the host. Returns the length of a complete data frame now in
 * k->buf (AX.25, no FCS), 0 otherwise. Commands other than data (TXDELAY...)
 * are swallowed. */
int kiss_rx_byte(kiss_rx_t *k, uint8_t b);

#ifdef __cplusplus
}
#endif

#endif /* APRS_DIGI_H */
