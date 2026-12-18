/*
 * GPS receiver of the Radtel RM-08 (from the RD-55 driver).
 *
 * As the stock firmware drives it (USART3_Init 0x08016B2A of the family firmware): NMEA at
 * 9600 baud on USART3 (PB10 TX, PB11 RX, no remap), supply switched by PA8,
 * LOW = on (open firmware, board_gps_power). Nothing is sent to the module. The characters are taken in the receive interrupt
 * and handed to the NMEA sentence buffer read by gps_task().
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "peripherals/gpio.h"
#include "core/gps.h"
#include "hwconfig.h"
#include "at32f403a.h"
#include "drivers/GPS/nmea_rbuf.h"

#define USART_SR_RXNE        (1u << 5)
#define USART_SR_ERRORS      0x0Fu          /* PE, FE, NE, ORE */
#define USART_CR1_RE         (1u << 2)
#define USART_CR1_TE         (1u << 3)
#define USART_CR1_RXNEIE     (1u << 5)
#define USART_CR1_UE         (1u << 13)

static struct nmeaRbuf nmea;

/*
 * The vector table (startup.cpp) is C++: its entry is the mangled name. With
 * the plain C name the handler was never installed and the first character
 * received went to the default handler, which restarts the radio.
 */
void USART3_IRQHandler(void) __asm__("_Z17USART3_IRQHandlerv");

void __attribute__((used)) USART3_IRQHandler(void)
{
    uint32_t sr = USART3->SR;
    if(sr & (USART_SR_RXNE | USART_SR_ERRORS))
    {
        // reading DR after SR clears the flags, errors included
        char c = (char) USART3->DR;
        if((sr & USART_SR_RXNE) && ((sr & USART_SR_ERRORS) == 0))
            nmeaRbuf_putChar(&nmea, c);
    }
}

static void rm08gps_enable(void *priv)
{
    (void) priv;

    nmeaRbuf_reset(&nmea);
    gpio_clearPin(GPS_PWR);                 /* low = on */
    USART3->CR1 |= USART_CR1_UE;
    NVIC_ClearPendingIRQ(USART3_IRQn);
    NVIC_EnableIRQ(USART3_IRQn);
}

static void rm08gps_disable(void *priv)
{
    (void) priv;

    NVIC_DisableIRQ(USART3_IRQn);
    USART3->CR1 &= ~USART_CR1_UE;
    gpio_setPin(GPS_PWR);                   /* high = off */
}

static int rm08gps_getSentence(void *priv, char *buf, const size_t maxLength)
{
    (void) priv;
    return nmeaRbuf_getSentence(&nmea, buf, maxLength);
}

const struct gpsDevice gps =
{
    .priv        = NULL,
    .enable      = rm08gps_enable,
    .disable     = rm08gps_disable,
    .getSentence = rm08gps_getSentence
};

/* The module is soldered on this radio: always there. Left off until the
 * GPS setting turns it on. */
const struct gpsDevice *rm08gps_init(void)
{
    gpio_setPin(GPS_PWR);
    gpio_setMode(GPS_PWR, OUTPUT);
    gpio_setMode(GPS_RX, INPUT_PULL_UP);
    gpio_setMode(GPS_TX, ALTERNATE);

    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    __DSB();

    // USART3 is on APB1: the core clock through the APB1 prescaler
    extern uint32_t SystemCoreClock;
    uint32_t ppre = (RCC->CFGR >> 8) & 7u;
    uint32_t clk  = (ppre & 4u) ? (SystemCoreClock >> ((ppre & 3u) + 1u)) : SystemCoreClock;
    USART3->BRR = (clk + 4800u) / 9600u;
    USART3->CR2 = 0;
    USART3->CR3 = 0;
    USART3->CR1 = USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART3_IRQn, 14);

    nmeaRbuf_reset(&nmea);
    return &gps;
}
