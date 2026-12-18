/*
 * Clock setup for the AIR32F103 / MH2103A of the Baofeng RD-55 Pro.
 *
 * The stock firmware runs the core at 128 MHz: 8 MHz crystal x 16. On this
 * MCU the PLL multiplier is not set through RCC_CFGR alone: it goes through a
 * ROM routine (pointer at 0x1FFFD00C) called between an unlock and a relock
 * sequence (stock firmware functions 0x0803235E and 0x08001260). If the
 * crystal or the PLL does not start, the core stays on the 8 MHz internal
 * oscillator and SystemCoreClockUpdate() reports it.
 */
#include "air32f103.h"

#define REG(a) (*(volatile uint32_t *)(a))

uint32_t SystemCoreClock = 8000000;

static int waitFlag(volatile uint32_t *reg, uint32_t mask)
{
    for (uint32_t t = 0; t < 400000u; t++)
        if (*reg & mask)
            return 1;
    return 0;
}

void SystemInit(void)
{
    /* The image is linked after the 4 kB bootloader. */
    SCB->VTOR = 0x08001000;

    /* Nothing the bootloader may have left enabled must fire here. */
    SysTick->CTRL = 0;
    for (int i = 0; i < 3; i++) {
        NVIC->ICER[i] = 0xFFFFFFFF;
        NVIC->ICPR[i] = 0xFFFFFFFF;
    }

    /* Known state: internal oscillator, PLL off, bus dividers at 1. */
    RCC->CR |= 1u;
    while (!(RCC->CR & 2u)) ;
    RCC->CFGR &= ~3u;
    while (RCC->CFGR & 0xCu) ;
    RCC->CFGR &= ~0xFFF0u;
    RCC->CR &= ~(1u << 24);
    RCC->CR |= 1u << 16;                                 /* crystal on */
    if (!waitFlag(&RCC->CR, 1u << 17))
        return;

    REG(0x400210F0) = 1;
    REG(0x40016C00) = 0xA7D93A86;
    REG(0x40016C00) = 0xAB12DFCD;
    REG(0x40016C00) = 0xCDED3526;
    uint32_t sram = REG(0x40016C18);
    REG(0x40016C18) = 0x200183FF;
    REG(0x4002228C) = 0xA5A5A5A5;
    ((void (*)(uint32_t, uint32_t, uint32_t, uint32_t))REG(0x1FFFD00C))(
        0x00380000, 1, 0, 1);                            /* x16 */
    RCC->CFGR = (RCC->CFGR & 0xFFFCFFFFu) | 0x00010000u; /* PLL source: HSE */
    REG(0x40016C18) = sram;
    REG(0x40016C00) = ~0xA7D93A86u;
    REG(0x40016C00) = ~0xAB12DFCDu;
    REG(0x40016C00) = ~0xCDED3526u;
    REG(0x4002228C) = 0x5A5A5A5A;
    REG(0x400210F0) = 0;

    RCC->CR |= 1u << 24;
    if (!waitFlag(&RCC->CR, 1u << 25)) {
        RCC->CR &= ~(1u << 24);
        return;
    }

    /* APB1 = 64 MHz, APB2 = 128 MHz, ADC clock = 16 MHz */
    RCC->CFGR = (RCC->CFGR & ~0xFFF0u) | 0x0400u | 0xC000u;
    RCC->CFGR = (RCC->CFGR & ~3u) | 2u;
    for (uint32_t t = 0; t < 400000u; t++)
        if ((RCC->CFGR & 0xCu) == 8u)
            break;
    if ((RCC->CFGR & 0xCu) != 8u) {
        RCC->CFGR &= ~3u;
        return;
    }
}

/* SystemInit() runs before .data is initialised, so the clock variable is
 * set afterwards, from the clock source actually selected. */
void SystemCoreClockUpdate(void)
{
    SystemCoreClock = ((RCC->CFGR & 0xCu) == 8u) ? 128000000u : 8000000u;
}
