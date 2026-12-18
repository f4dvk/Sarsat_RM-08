/*
 * GPS receiver of the Baofeng RD-55 Pro.
 *
 * As the stock firmware drives it (0x08010250, 0x0800DA10): NMEA at 9600
 * baud on USART2 (PA2 TX, PA3 RX), supply switched by PB6, high = on. Nothing
 * is sent to the module. The characters are taken in the receive interrupt
 * and handed to the NMEA sentence buffer read by gps_task().
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "peripherals/gpio.h"
#include "core/gps.h"
#include "hwconfig.h"
#include "air32f103.h"
#include "drivers/GPS/nmea_rbuf.h"

#define RCC_APB1ENR_USART2EN (1u << 17)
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
void USART2_IRQHandler(void) __asm__("_Z17USART2_IRQHandlerv");

void __attribute__((used)) USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    if(sr & (USART_SR_RXNE | USART_SR_ERRORS))
    {
        // reading DR after SR clears the flags, errors included
        char c = (char) USART2->DR;
        if((sr & USART_SR_RXNE) && ((sr & USART_SR_ERRORS) == 0))
            nmeaRbuf_putChar(&nmea, c);
    }
}

static void rd55gps_enable(void *priv)
{
    (void) priv;

    nmeaRbuf_reset(&nmea);
    gpio_setPin(GPS_PWR);
    USART2->CR1 |= USART_CR1_UE;
    NVIC_ClearPendingIRQ(USART2_IRQn);
    NVIC_EnableIRQ(USART2_IRQn);
}

static void rd55gps_disable(void *priv)
{
    (void) priv;

    NVIC_DisableIRQ(USART2_IRQn);
    USART2->CR1 &= ~USART_CR1_UE;
    gpio_clearPin(GPS_PWR);
}

static int rd55gps_getSentence(void *priv, char *buf, const size_t maxLength)
{
    (void) priv;
    return nmeaRbuf_getSentence(&nmea, buf, maxLength);
}

const struct gpsDevice gps =
{
    .priv        = NULL,
    .enable      = rd55gps_enable,
    .disable     = rd55gps_disable,
    .getSentence = rd55gps_getSentence
};

/* The module is soldered on this radio: always there. Left off until the
 * GPS setting turns it on. */
const struct gpsDevice *rd55gps_init(void)
{
    gpio_clearPin(GPS_PWR);
    gpio_setMode(GPS_PWR, OUTPUT);
    gpio_setMode(GPS_RX, INPUT_PULL_UP);
    gpio_setMode(GPS_TX, ALTERNATE);

    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    __DSB();

    // USART2 is on APB1: the core clock through the APB1 prescaler
    extern uint32_t SystemCoreClock;
    uint32_t ppre = (RCC->CFGR >> 8) & 7u;
    uint32_t clk  = (ppre & 4u) ? (SystemCoreClock >> ((ppre & 3u) + 1u)) : SystemCoreClock;
    USART2->BRR = (clk + 4800u) / 9600u;
    USART2->CR2 = 0;
    USART2->CR3 = 0;
    USART2->CR1 = USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART2_IRQn, 14);

    nmeaRbuf_reset(&nmea);
    return &gps;
}
