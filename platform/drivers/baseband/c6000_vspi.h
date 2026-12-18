/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/*
 * Second SPI port of the HR_C6000 (vocoder data, "SPI1" in OpenGD77) on the
 * DM-1701: STM32 SPI2, PB12 chip select, PB13 SCK, PB14 MISO, PB15 MOSI.
 * The official firmware V02.06 reads the received AMBE frames there
 * (function 0x0806B51A: command 0x83 = read page 3, register 0, 27 bytes;
 * SPI_Init at 0x0806B3F2: master, 8 bit, CPOL low, CPHA second edge, MSB
 * first). Page 3 on the register SPI is the OpenMusic sound buffer instead.
 */

#ifndef C6000_VSPI_H
#define C6000_VSPI_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Configure SPI2 and its pins (idempotent). */
void vspi_init(void);

/** Read len bytes after the 2-byte header {cmd, reg}. */
void vspi_read(uint8_t cmd, uint8_t reg, uint8_t *buf, size_t len);

/** Write len bytes after the 2-byte header {cmd, reg}. */
void vspi_write(uint8_t cmd, uint8_t reg, const uint8_t *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* C6000_VSPI_H */
