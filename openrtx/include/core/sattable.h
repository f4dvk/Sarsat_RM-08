/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sattable.h -- RM-08: the table of the satellites, made by the phone
 * application (tab Satellites: elements from CelesTrak, frequencies from
 * SatNOGS, chosen and edited by the user) and sent over Bluetooth (BEGIN
 * format 'K', btlink_RD55.h). Kept in its own area of the SPI flash
 * (nvmem_RM08.c), read by the satellite screen (ui_sat.c).
 *
 * The table, as sent and stored, numbers little endian:
 *
 *   header, 16 bytes:
 *     0  "SATS"
 *     4  version(1) = 1
 *     5  count(1), 1..SATT_MAX
 *     6  recSize(2) = SATT_REC
 *     8  made(4): UTC seconds when the application made it
 *    12  0(4)
 *   then count records of SATT_REC bytes:
 *     0  name[16], NUL padded
 *    16  norad(4)
 *    20  0(4)
 *    24  epoch(8, double): UTC seconds since 1970
 *    32  mean motion(8, double): revolutions a day
 *    40  inclination, RAAN(4 + 4, float): degrees
 *    48  eccentricity(4, float)
 *    52  argument of perigee, mean anomaly(4 + 4, float): degrees
 *    60  B*(4, float): 1 / earth radii
 *    64  ntx(1), 0..SATT_TX; 0(7)
 *    72  SATT_TX transmitters of 24 bytes:
 *          0  downlink(4 Hz, 0 = none)  4  uplink(4 Hz, 0 = none)
 *          8  CTCSS of the uplink(2, 0.1 Hz, 0 = none)
 *         10  mode(1, SATT_M_*)  11  flags(1, SATT_F_*)
 *         12  label[12], NUL padded
 *
 * In the flash: 64 bytes of header ("SAT1", then length, CRC and sum written
 * last, as for the SSB patch), then the table. The CRC is the one of the
 * link (chained CRC-16 of 64-byte blocks, Proto.pictureCrc).
 */
#ifndef SATTABLE_H
#define SATTABLE_H

#include <stdint.h>
#include <stdbool.h>
#include "core/satorbit.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SATT_MAX        64
#define SATT_TX         4
#define SATT_HDR        16
#define SATT_REC        168

enum
{
    SATT_M_FM = 0,          /* FM voice: repeater or downlink             */
    SATT_M_APRS,            /* AFSK 1200, APRS digipeater                 */
    SATT_M_CW,              /* CW beacon                                  */
    SATT_M_DATA,            /* telemetry: FSK, GMSK, BPSK... (listen)     */
    SATT_M_LINEAR,          /* SSB / CW transponder                       */
    SATT_M_OTHER
};

#define SATT_F_NARROW   0x01    /* 12.5 kHz channel, else 25 kHz          */
/*
 * The decoder the application chose for this transmitter (tab Satellites,
 * one per transmitter): bits 1-3 of the flags. An older application left
 * these bits at zero, and the mode is then used instead (ui_sat.c).
 *   0 none
 *   1 APRS      AFSK 1200 Bd AX.25 (positions and telemetry)
 *   2 SSTV
 *   3 CW        beacon
 *   4 TLM 9k6   AX.25 over FSK 9600 Bd G3RUH: most cubesats
 *   5 TLM 4k8   AX.25 over GFSK 4800 Bd
 *   6 TLM 1k2   AX.25 over baseband FSK 1200 Bd (not Bell-202 tones)
 *   7 none of this radio's business (BPSK of the FUNcubes, GMSK, LoRa:
 *     they need SSB or a wider path than the FM detector gives)
 */
#define SATT_F_DEC      0x0E
#define SATT_F_DEC_SH   1

enum
{
    SATT_DEC_NONE = 0,
    SATT_DEC_APRS,
    SATT_DEC_SSTV,
    SATT_DEC_CW,
    SATT_DEC_TLM9K6,
    SATT_DEC_TLM4K8,
    SATT_DEC_TLM1K2,
    SATT_DEC_OTHER
};

typedef struct
{
    uint32_t downHz, upHz;
    uint16_t ctcss;         /* 0.1 Hz, 0 none                             */
    uint8_t  mode, flags;
    char     label[13];
}
satt_tx_t;

typedef struct
{
    char       name[17];
    uint32_t   norad;
    sat_elem_t el;
    uint8_t    ntx;
}
satt_head_t;

/* Satellites in the table (0: none, or an install going on); `made`, when
 * not NULL, gets the time the application made it (0 unknown) */
uint8_t  satt_count(uint32_t *made);

/* Changes when a table is being installed or was installed */
uint32_t satt_gen(void);

/* One satellite of the table: name, number, elements; its transmitters.
 * false when it cannot be read */
bool     satt_head(uint8_t idx, satt_head_t *h);
uint8_t  satt_txs(uint8_t idx, satt_tx_t tx[SATT_TX]);

/* The decoder of a transmitter (SATT_DEC_*), from its flags. */
static inline uint8_t satt_dec(const satt_tx_t *t)
{
    return (uint8_t) ((t->flags & SATT_F_DEC) >> SATT_F_DEC_SH);
}

/* Install from the link (btlink_RD55.c): 0, -1 the area holds other data,
 * -2 flash error, -3 not a valid table or checksum, -4 bad request */
int satt_begin(uint32_t len, uint16_t crc);
int satt_data(uint32_t off, const uint8_t *data, uint32_t len);
int satt_end(void);

#ifdef __cplusplus
}
#endif

#endif /* SATTABLE_H */
