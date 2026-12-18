/*
 * Clock setup for the AT32F403A of the Radtel RM-08.
 *
 * As the stock firmware (functions 0x0801FA90 and 0x080216DC of the family firmware): core
 * at 120 MHz, 8 MHz crystal x 15, both peripheral buses at 60 MHz, the timers
 * at 120 MHz (twice the bus, as its divider is not 1), the ADC at 10 MHz
 * (APB2 / 6). The RD-55 decoders ran at 128 MHz on its Cortex-M3.
 *
 * A first version ran the core at 240 MHz: it faulted at the start of the
 * kernel (2026-12-05). The chip is given as an AT32A403A by an open firmware, which
 * runs it at 200 MHz only: 240 MHz is likely beyond this part. Do not raise
 * the clock above the stock value without trying it on the radio.
 *
 * The switch to the PLL goes through the "auto step" of the CRM, as the
 * stock firmware and the Artery library do above 108 MHz. If the crystal or
 * the PLL does not start, the core stays on the 8 MHz internal oscillator and
 * SystemCoreClockUpdate() reports it.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "at32f403a.h"

uint32_t SystemCoreClock = 8000000;

#define CORE_HZ 120000000u

static int waitFlag(volatile uint32_t *reg, uint32_t mask)
{
    for (uint32_t t = 0; t < 400000u; t++)
        if (*reg & mask)
            return 1;
    return 0;
}

void SystemInit(void)
{
    /* The image is linked after the 12 kB bootloader. */
    SCB->VTOR = 0x08004000;

    /*
     * FPU of the Cortex-M4F: on (CPACR, full access to CP10 and CP11), for
     * the decoders compiled for it (meson.build, rm08_fpu_files). The
     * kernel is the Cortex-M3 port: it knows the short exception frame only,
     * so the automatic and lazy saving of the FPU state on exceptions is
     * switched off (FPCCR ASPEN and LSPEN) -- the FPU registers are then the
     * business of the one thread that uses them, the rtx thread.
     */
    *(volatile uint32_t *) 0xE000ED88u |= (0xFu << 20);
    *(volatile uint32_t *) 0xE000EF34u &= ~(3u << 30);
    __DSB();
    __ISB();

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
    RCC->CR &= ~(1u << 24);                              /* PLL off */
    while (RCC->CR & (1u << 25)) ;
    RCC->CFGR = 0;

    RCC->CR |= 1u << 16;                                 /* crystal on */
    if (!waitFlag(&RCC->CR, 1u << 17))
        return;

    /*
     * AHB = core, APB1 = APB2 = core / 2 (bits 10:8 and 13:11 = 100), ADC =
     * APB2 / 6 (bits 15:14 = 10). PLL: crystal undivided (bit 16 = 1, bit 17
     * = 0), x15 = PLLMULT 13 (low bits 21:18 = 0xD, high bits 30:29 = 0),
     * output above 72 MHz (bit 31): the stock value 0x80350000.
     */
    RCC->CFGR = (4u << 8) | (4u << 11) | (2u << 14)
              | (1u << 16) | (0xDu << 18) | (1u << 31);

    RCC->CR |= 1u << 24;                                 /* PLL on */
    if (!waitFlag(&RCC->CR, 1u << 25)) {
        RCC->CR &= ~(1u << 24);
        return;
    }

    RCC->MISC3 |= 3u << 4;                               /* auto step on */
    RCC->CFGR = (RCC->CFGR & ~3u) | 2u;                  /* system clock: PLL */
    for (uint32_t t = 0; t < 400000u; t++)
        if ((RCC->CFGR & 0xCu) == 8u)
            break;
    RCC->MISC3 &= ~(3u << 4);                            /* auto step off */
    if ((RCC->CFGR & 0xCu) != 8u) {
        RCC->CFGR &= ~3u;
        return;
    }
}

/* SystemInit() runs before .data is initialised, so the clock variable is
 * set afterwards, from the clock source actually selected. */
void SystemCoreClockUpdate(void)
{
    SystemCoreClock = ((RCC->CFGR & 0xCu) == 8u) ? CORE_HZ : 8000000u;
}
