/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Bluetooth module of the Baofeng RD-55 Pro.
 *
 * What the stock firmware shows (RD-55_Pro/analyse): a serial link on USART3
 * (PB10 TX, PB11 RX) at 19200 baud, and PB7 raised right after its set-up,
 * probably the supply of the module. Nothing else is known yet: neither the
 * module, nor whether it takes commands or another speed.
 *
 * This file is the probe that finds out: the module is powered and every
 * byte it sends goes to the K plug (USART1, 115200 baud), every byte from the
 * K plug goes to the module. The receive line of the K plug is the PTT line
 * (PA10): the PTT key is ignored while the probe is on (platform.c).
 *
 * The bytes are passed on inside the interrupts, waiting for the other port
 * to be free: fine for a probe typed by hand, not a way to move data.
 */

#include "drivers/SSTV/sstv_image_RD55.h"
#include "peripherals/gpio.h"
#include "hwconfig.h"
#include "air32f103.h"
#include "bt_RD55.h"
#include "btlink_RD55.h"
#include "core/state.h"
#include "interfaces/delays.h"

#define RCC_APB1ENR_USART3EN (1u << 18)
#define USART_SR_RXNE        (1u << 5)
#define USART_SR_TXE         (1u << 7)
#define USART_SR_ERRORS      0x0Fu          /* PE, FE, NE, ORE */
#define USART_CR1_RE         (1u << 2)
#define USART_CR1_TE         (1u << 3)
#define USART_CR1_RXNEIE     (1u << 5)
#define USART_CR1_UE         (1u << 13)

#define BT_BAUD 115200u          /* serial speed the module was set to */
#define RING    1024u           /* power of two: over half a second of data */

static volatile uint32_t probeBaud = 0;
static volatile bool     linkOn    = false;
static uint8_t           ring[RING];
static volatile uint16_t ringIn    = 0;         /* written by the interrupt */
static uint16_t          ringOut   = 0;
static volatile uint16_t ringLost  = 0;         /* bytes that found it full */

/* stale-link watchdog state (see rd55bt_task) */
static uint32_t btLastRx    = 0;
static bool     btWasActive = false;
static uint32_t btCycleAt   = 0;      /* non-zero while held off for a cycle */
static uint8_t  btTries     = 0;      /* power cycles since the last traffic */

/* The vector table is C++: its entry is the mangled name (see gps_RD55.c) */
void USART3_IRQHandler(void) __asm__("_Z17USART3_IRQHandlerv");

/* module -> K plug */
void __attribute__((used)) USART3_IRQHandler(void)
{
    uint32_t sr = USART3->SR;
    if(sr & (USART_SR_RXNE | USART_SR_ERRORS))
    {
        uint8_t c = (uint8_t) USART3->DR;       /* clears the flags, errors included */
        if(!(sr & USART_SR_RXNE)) return;
        if(probeBaud != 0)
        {
            while((USART1->SR & USART_SR_TXE) == 0) ;
            USART1->DR = c;
        }
        else
        {
            uint16_t nextIn = (uint16_t) ((ringIn + 1u) & (RING - 1u));
            if(nextIn != ringOut) { ring[ringIn] = c; ringIn = nextIn; }
            else ringLost++;
        }
    }
}

/* K plug -> module: called by the USART1 interrupt (USART1.cpp) for every
 * byte received; true when the byte was taken */
bool usart1_rxTap(char c)
{
    if(probeBaud == 0) return false;
    while((USART3->SR & USART_SR_TXE) == 0) ;
    USART3->DR = (uint8_t) c;
    return true;
}

uint32_t rd55bt_probeBaud(void)
{
    return probeBaud;
}

static void portOn(uint32_t baud)
{
    gpio_setMode(BT_PWR, OUTPUT);
    gpio_setMode(BT_RX, INPUT_PULL_UP);
    gpio_setMode(BT_TX, ALTERNATE);

    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    __DSB();

    // USART3 is on APB1: the core clock through the APB1 prescaler
    extern uint32_t SystemCoreClock;
    uint32_t ppre = (RCC->CFGR >> 8) & 7u;
    uint32_t clk  = (ppre & 4u) ? (SystemCoreClock >> ((ppre & 3u) + 1u)) : SystemCoreClock;
    USART3->CR1 = 0;
    USART3->BRR = (clk + baud / 2u) / baud;
    USART3->CR2 = 0;
    USART3->CR3 = 0;
    USART3->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART3_IRQn, 14);
    NVIC_ClearPendingIRQ(USART3_IRQn);
}

static void portOff(void)
{
    NVIC_DisableIRQ(USART3_IRQn);
    USART3->CR1 = 0;
    gpio_clearPin(BT_PWR);
    gpio_setMode(BT_TX, INPUT);
}

bool rd55bt_on(void)
{
    return linkOn;
}

void rd55bt_write(const uint8_t *data, size_t len)
{
    if(!linkOn) return;
    for(size_t i = 0; i < len; i++)
    {
        while((USART3->SR & USART_SR_TXE) == 0) ;
        USART3->DR = data[i];
    }
}

void rd55bt_task(void)
{
    // The BT setting is permanent (Service -> BT, user 2026-11-20): a radio
    // saved with the link on comes back with it on, so the phone application
    // can reach the APRS messages at any time. (Before, the link started off
    // whatever was saved and cut itself after a transfer or 5 min idle.)
    static bool started = false;
    if(!started)
    {
        started = true;
        // the stored picture is checked now, not when the SSTV menu opens
        sstvimg_prime();
    }

    // the probe has the port to itself
    bool want = (state.settings.bt_enabled != 0) && (probeBaud == 0);
    if(want != linkOn)
    {
        if(want)
        {
            ringIn = 0;
            ringOut = 0;
            portOn(BT_BAUD);
            linkOn = true;
            NVIC_EnableIRQ(USART3_IRQn);
            gpio_setPin(BT_PWR);
            btWasActive = false;        /* arm the watchdog only after traffic */
            btCycleAt   = 0;
            btTries     = 0;
            btLastRx    = (uint32_t) getTick();
        }
        else
        {
            linkOn = false;
            if(probeBaud == 0) portOff();
        }
    }
    if(!linkOn) return;

    // what came in since the last time, in the order it came. Several passes
    // per tick: 64 bytes each 5 ms capped the picture upload at ~1.5 KB/s
    // (a 202-byte DATA frame took 16 ms just to cross the ring, 2026-11-24);
    // up to 6 x 64 = 384 B/tick stays ahead of the 115200 UART (~58 B/5 ms).
    uint32_t now = (uint32_t) getTick();
    uint16_t n   = 0;
    for(int pass = 0; pass < 6; pass++)
    {
        uint8_t  buf[64];
        uint16_t k  = 0;
        uint16_t in = ringIn;
        while((ringOut != in) && (k < sizeof(buf)))
        {
            buf[k++] = ring[ringOut];
            ringOut  = (uint16_t) ((ringOut + 1u) & (RING - 1u));
        }
        if(k == 0) break;
        btlink_rx(buf, k, now);
        n = (uint16_t) (n + k);
    }
    (void) btlink_takeDone();       /* permanent link: a stored picture no
                                     * longer switches it off, nor idleness */

    /*
     * Stale-link watchdog. The ST17H66 is a transparent UART bridge: its BLE
     * stack (advertising, supervision timeout) is its own. When a central
     * drops the link uncleanly the module can stay "connected" to a dead peer
     * and never re-advertise, so the app can no longer find it (user
     * 2026-11-21, then again 2026-11-24 with the PC bench). We power-cycle
     * BT_PWR -- exactly what the menu does. Three lessons of 2026-11-24:
     *  - 1 s off, not 200 ms: a short dip may not truly reset the module;
     *  - retry: a central that reconnects during recovery and dies during
     *    service discovery wedges the module again WITHOUT any traffic, and
     *    a one-shot watchdog then never fires again. After an active link
     *    goes mute: a cycle at 60 s, then three more at 90 s;
     *  - insurance: with no traffic at all for 10 min, cycle anyway. A
     *    healthy idle module just blinks for 1 s, unnoticed; a wedged one
     *    is never stuck for more than 10 min, hands off the radio.
     * A live, polling link (~3 polls/s) is never cut.
     */
    if(n > 0) { btLastRx = now; btWasActive = true; btTries = 0; }
    if(btCycleAt != 0)
    {
        if((uint32_t) (now - btCycleAt) >= 1000u)   /* module held off ~1 s */
        {
            ringIn = 0; ringOut = 0;
            gpio_setMode(BT_RX, INPUT_PULL_UP);
            gpio_setMode(BT_TX, ALTERNATE);
            gpio_setPin(BT_PWR);
            btCycleAt   = 0;
            btWasActive = false;
            btLastRx    = now;
        }
    }
    else
    {
        uint32_t silence = (uint32_t) (now - btLastRx);
        uint32_t limit;
        if(btWasActive)                        limit = 60000u;   /* mute link */
        else if((btTries >= 1) && (btTries <= 3)) limit = 90000u;   /* retries */
        else                                   limit = 600000u;  /* insurance */
        if(silence >= limit)
        {
            /* off; set back on after the delay. The UART pins must float
             * too: PB10 (TX, idle high) back-powers the module through its
             * input diode and the 2026-11-24 test showed the cycle then
             * resets nothing -- exactly what portOff() releases. */
            gpio_clearPin(BT_PWR);
            gpio_setMode(BT_TX, INPUT);
            gpio_setMode(BT_RX, INPUT);
            btCycleAt = (now != 0) ? now : 1;
            if(btTries < 255) btTries++;
        }
    }

    /*
     * APRS messages for the phone application: the state of the report /
     * message machine is pushed on every change (the application missing
     * them queries it again on reconnection), and a received message
     * addressed to this radio goes out as it arrives.
     */
    btlink_pushAprs();
}

void rd55bt_probe(uint32_t baud)
{
    // off first, whatever comes next
    linkOn = false;
    NVIC_DisableIRQ(USART3_IRQn);
    USART1->CR1 &= ~(USART_CR1_RE | USART_CR1_RXNEIE);
    NVIC_DisableIRQ(USART1_IRQn);
    probeBaud = 0;

    if(baud == 0)
    {
        USART3->CR1 = 0;
        gpio_clearPin(BT_PWR);
        gpio_setMode(BT_TX, INPUT);
        return;
    }

    portOn(baud);

    probeBaud = baud;
    NVIC_EnableIRQ(USART3_IRQn);

    // the K plug listens too, on the PTT line
    (void) USART1->SR;
    (void) USART1->DR;
    USART1->CR1 |= USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART1_IRQn, 14);
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);

    gpio_setPin(BT_PWR);
}
