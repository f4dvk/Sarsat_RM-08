/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdlib.h>
#include "hwconfig.h"
#include "peripherals/gpio.h"
#include "interfaces/delays.h"
#include "c6000_i2s.h"

#define HALF   (2 * C6000I2S_FRAME)        /* halfwords per 20 ms: L + R */
#define TOTAL  (2 * HALF)

static uint16_t  *buf      = NULL;          /* heap = main RAM, DMA can reach it */
static uint8_t    nextHalf = 0;
static uint32_t   blocks   = 0;
static long long  tFirst   = 0;
static long long  tLast    = 0;

static inline uint8_t halfBeingWritten(void)
{
    uint32_t pos = TOTAL - DMA1_Stream0->NDTR;
    return (pos >= HALF) ? 1 : 0;
}

bool c6000i2s_start(void)
{
    if(buf == NULL) buf = (uint16_t *) malloc(TOTAL * sizeof(uint16_t));
    if(buf == NULL) return false;

    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_SPI3EN;
    __DSB();

    gpio_setMode(GPIOA, 15, ALTERNATE | ALTERNATE_FUNC(6));    /* I2S3_WS          */
    gpio_setMode(GPIOC, 10, ALTERNATE | ALTERNATE_FUNC(6));    /* I2S3_CK          */
    gpio_setMode(GPIOC, 12, ALTERNATE | ALTERNATE_FUNC(6));    /* I2S3_SD, from codec */

    SPI3->I2SCFGR = 0;
    SPI3->CR2     = 0;
    DMA1_Stream0->CR = 0;
    while(DMA1_Stream0->CR & DMA_SxCR_EN) ;
    DMA1->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0
                | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;

    DMA1_Stream0->PAR  = (uint32_t) &SPI3->DR;
    DMA1_Stream0->M0AR = (uint32_t) buf;
    DMA1_Stream0->NDTR = TOTAL;
    DMA1_Stream0->FCR  = 0;                                    /* direct mode      */
    DMA1_Stream0->CR   = DMA_SxCR_PL_1                         /* channel 0, high  */
                       | DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0   /* 16 bit           */
                       | DMA_SxCR_MINC | DMA_SxCR_CIRC;        /* periph -> memory */
    DMA1_Stream0->CR  |= DMA_SxCR_EN;

    SPI3->CR2     = SPI_CR2_RXDMAEN;
    SPI3->I2SPR   = 2;                                         /* unused as slave  */
    SPI3->I2SCFGR = SPI_I2SCFGR_I2SMOD                         /* I2S mode         */
                  | SPI_I2SCFGR_I2SCFG_0                       /* slave receive    */
                  | SPI_I2SCFGR_CHLEN;                         /* Philips, 16 in 32 bit */

    /* Philips standard: enable the slave while WS is high (right channel), it
     * then starts on the next left channel. Bounded wait in case there is no
     * clock at all: c6000i2s_read() reports it. */
    for(int i = 0; (i < 2000) && ((GPIOA->IDR & (1u << 15)) == 0); i++) delayUs(1);
    SPI3->I2SCFGR |= SPI_I2SCFGR_I2SE;

    nextHalf = 0;
    blocks   = 0;
    tFirst   = 0;
    tLast    = 0;
    return true;
}

void c6000i2s_stop(void)
{
    SPI3->I2SCFGR &= ~SPI_I2SCFGR_I2SE;
    SPI3->CR2      = 0;
    DMA1_Stream0->CR &= ~DMA_SxCR_EN;
    while(DMA1_Stream0->CR & DMA_SxCR_EN) ;
    SPI3->I2SCFGR  = 0;

    gpio_setMode(GPIOA, 15, INPUT);
    gpio_setMode(GPIOC, 10, INPUT);
    gpio_setMode(GPIOC, 12, INPUT);

    free(buf);
    buf = NULL;
}

int c6000i2s_read(int16_t left[C6000I2S_FRAME], int16_t right[C6000I2S_FRAME])
{
    if(buf == NULL) return -1;

    /* the half we want is complete once the DMA writes into the other one */
    long long t0 = getTick();
    while(halfBeingWritten() == nextHalf)
    {
        if((getTick() - t0) > 60) return -1;
        sleepFor(0, 2);
    }

    const uint16_t *p = buf + (nextHalf * HALF);
    for(int i = 0; i < C6000I2S_FRAME; i++)
    {
        left[i]  = (int16_t) p[2 * i];
        right[i] = (int16_t) p[2 * i + 1];
    }

    /* already back in the half just read: the reader is more than one block
     * late and that block was partly overwritten */
    int ret = (halfBeingWritten() == nextHalf) ? 1 : 0;
    nextHalf ^= 1;
    if(blocks == 0) tFirst = getTick();
    blocks++;
    tLast = getTick();
    return ret;
}

uint32_t c6000i2s_rate(void)
{
    long long dt = tLast - tFirst;
    if((blocks < 2) || (dt <= 0)) return 0;
    return (uint32_t) (((long long) (blocks - 1) * C6000I2S_FRAME * 1000) / dt);
}
