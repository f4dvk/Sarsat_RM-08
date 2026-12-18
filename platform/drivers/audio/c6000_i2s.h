/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/*
 * Audio samples from the HR_C6000 codec over I2S3 (DM-1701, MD-UV3x0).
 *
 * The official DM-1701 firmware V02.06 takes the DMR microphone audio this
 * way (function 0x0806DA60, ST standard library): SPI3 as I2S slave
 * receiver, Philips standard, 16-bit data in 32-bit channels, CPOL low, the
 * HR_C6000 providing the clocks; I2S3ext as slave transmitter for the audio
 * going back to the codec. Pins: PA15 I2S3_WS, PC10 I2S3_CK, PC12 I2S3_SD
 * (from the codec), PC11 I2S3ext_SD (to the codec). The STM32 ADC input of
 * the microphone (PA3) sits at ~0 V outside transmission on the DM-1701
 * (measured 2026-11-12), unusable.
 *
 * Only the receive direction is implemented. DMA1 Stream0 channel 0 (SPI3_RX)
 * fills a circular buffer of two 20 ms halves, read by polling (no
 * interrupt): DMA1 Stream2, the official choice, is taken by stm32_pwm.
 */

#ifndef C6000_I2S_H
#define C6000_I2S_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define C6000I2S_FRAME 160      ///< samples per channel and per block (20 ms)

/** Configure pins, SPI3 and DMA, start receiving. False if out of memory. */
bool c6000i2s_start(void);

/** Stop receiving, release the pins. */
void c6000i2s_stop(void);

/**
 * Wait for the next 20 ms block and copy both channels.
 * @return 0 ok, 1 ok but a block was lost before (reader too slow),
 *         -1 no data within 60 ms (no I2S clock from the codec).
 */
int c6000i2s_read(int16_t left[C6000I2S_FRAME], int16_t right[C6000I2S_FRAME]);

/** Frame rate measured since the start (Hz), 0 before the first block. */
uint32_t c6000i2s_rate(void);

#ifdef __cplusplus
}
#endif

#endif /* C6000_I2S_H */
