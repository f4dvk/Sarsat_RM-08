/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "hwconfig.h"
#include "peripherals/gpio.h"
#include "interfaces/delays.h"
#include "c6000_vspi.h"

static int ready = 0;

void vspi_init(void)
{
    if(ready) return;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
    __DSB();

    gpio_setMode(GPIOB, 12, OUTPUT);
    gpio_setPin(GPIOB, 12);                                   /* CS idle high */
    gpio_setMode(GPIOB, 13, ALTERNATE | ALTERNATE_FUNC(5));   /* SCK  */
    gpio_setMode(GPIOB, 14, ALTERNATE | ALTERNATE_FUNC(5));   /* MISO */
    gpio_setMode(GPIOB, 15, ALTERNATE | ALTERNATE_FUNC(5));   /* MOSI */

    /* master, software NSS, CPOL 0, CPHA 1, MSB first, 8 bit, APB1/16
     * (42 MHz / 16 = 2.6 MHz, 27 bytes in ~90 us) */
    SPI2->CR1 = 0;
    SPI2->CR2 = 0;
    SPI2->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_CPHA
              | SPI_CR1_BR_1 | SPI_CR1_BR_0;
    SPI2->CR1 |= SPI_CR1_SPE;
    ready = 1;
}

static uint8_t xfer(uint8_t out)
{
    while((SPI2->SR & SPI_SR_TXE) == 0) ;
    *((volatile uint8_t *) &SPI2->DR) = out;
    while((SPI2->SR & SPI_SR_RXNE) == 0) ;
    return *((volatile uint8_t *) &SPI2->DR);
}

static void endXfer(void)
{
    while((SPI2->SR & SPI_SR_TXE) == 0) ;
    while(SPI2->SR & SPI_SR_BSY) ;
}

void vspi_read(uint8_t cmd, uint8_t reg, uint8_t *buf, size_t len)
{
    vspi_init();
    gpio_clearPin(GPIOB, 12);
    delayUs(1);
    (void) xfer(cmd);
    (void) xfer(reg);
    for(size_t i = 0; i < len; i++) buf[i] = xfer(0xFF);
    endXfer();
    gpio_setPin(GPIOB, 12);
}

void vspi_write(uint8_t cmd, uint8_t reg, const uint8_t *buf, size_t len)
{
    vspi_init();
    gpio_clearPin(GPIOB, 12);
    delayUs(1);
    (void) xfer(cmd);
    (void) xfer(reg);
    for(size_t i = 0; i < len; i++) (void) xfer(buf[i]);
    endXfer();
    gpio_setPin(GPIOB, 12);
}
