/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Freeze diagnostics, see core/crumbs.h.
 */

#include "core/crumbs.h"
#include "interfaces/delays.h"
#include <string.h>

static uint32_t rec[21];
static bool     wdt = false;

#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)

#include "stm32f4xx.h"

#define CRUMB_MAGIC  0xC0DE0000u
#define WATCH_TICKS  60u            /* 6 s at 10 Hz without the device thread */

/* RTC backup registers: [0] magic | reason, [1..5] crumbs, [6..18] record */
#define BKP ((volatile uint32_t *) &RTC->BKP0R)

/* Miosix kernel pause nesting and missed tick (kernel.cpp, namespace miosix) */
extern volatile int  kernel_running __asm__("_ZN6miosix14kernel_runningE");
extern volatile bool tick_skew      __asm__("_ZN6miosix9tick_skewE");

/* HR_C6000 interrupt counters (c6000_irq.cpp), when linked */
extern volatile uint32_t c6000_tsEdges  __attribute__((weak));
extern volatile uint32_t c6000_sysEdges __attribute__((weak));

static volatile uint32_t devBeat  = 0;
static uint32_t          beatSeen = 0;
static uint32_t          stale    = 0;

static bool inRam(uint32_t a)
{
    return ((a >= 0x20000000u) && (a < 0x2001FFE0u)) ||
           ((a >= 0x10000000u) && (a < 0x1000FFE0u));
}

void crumbs_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    __DSB();
    PWR->CR |= PWR_CR_DBP;

    uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;

    uint32_t m = BKP[0];
    bool timerReset = ((m & 0xFFFF0000u) == CRUMB_MAGIC);
    bool iwdgReset  = (csr & RCC_CSR_WDGRSTF) != 0;
    if(timerReset || iwdgReset)
    {
        for(int i = 0; i < 20; i++) rec[i] = BKP[i];
        rec[0]  = timerReset ? (m & 0xFFFFu) : 2u;
        rec[20] = csr;
        wdt = true;
    }

    /* a fresh record for this run */
    for(int i = 0; i < 20; i++) BKP[i] = 0;
}

void crumbs_start(void)
{
    /* independent watchdog: LSI / 256, 1250 counts = ~10 s */
    IWDG->KR  = 0x5555;
    IWDG->PR  = 6;
    IWDG->RLR = 1250;
    IWDG->KR  = 0xAAAA;
    IWDG->KR  = 0xCCCC;

    /* TIM12 (APB1, 84 MHz timer clock): 10 kHz count, 10 Hz update */
    RCC->APB1ENR |= RCC_APB1ENR_TIM12EN;
    __DSB();
    TIM12->CR1  = 0;
    TIM12->PSC  = 8399;
    TIM12->ARR  = 999;
    TIM12->CNT  = 0;
    TIM12->EGR  = TIM_EGR_UG;
    TIM12->SR   = 0;
    TIM12->DIER = TIM_DIER_UIE;
    beatSeen = devBeat;
    stale    = 0;
    NVIC_ClearPendingIRQ(TIM8_BRK_TIM12_IRQn);
    NVIC_SetPriority(TIM8_BRK_TIM12_IRQn, 0);   /* above every other interrupt */
    NVIC_EnableIRQ(TIM8_BRK_TIM12_IRQn);
    TIM12->CR1  = TIM_CR1_CEN;
}

void crumbs_feed(void)
{
    devBeat++;
    IWDG->KR = 0xAAAA;
}

void crumbs_stop(void)
{
    NVIC_DisableIRQ(TIM8_BRK_TIM12_IRQn);
    TIM12->CR1 = 0;
    IWDG->KR   = 0xAAAA;
}

void crumb(uint8_t who, uint8_t step)
{
    if(who >= CR_N) return;
    BKP[1 + who] = ((uint32_t) step << 24) | ((uint32_t) getTick() & 0xFFFFFFu);
}

/* 10 Hz watch, called by the naked handler below with the exception frame
 * of the interrupted code and EXC_RETURN (referenced from asm only: used) */
void __attribute__((used)) crumbs_irqTick(uint32_t *frame, uint32_t excRet)
{
    TIM12->SR = 0;
    uint32_t b = devBeat;
    if(b != beatSeen)
    {
        beatSeen = b;
        stale    = 0;
        return;
    }
    if(++stale < WATCH_TICKS) return;

    uint32_t f = (uint32_t) frame;
    if(inRam(f))
    {
        BKP[6] = frame[6];          /* PC   */
        BKP[7] = frame[5];          /* LR   */
        BKP[8] = frame[7];          /* xPSR: IPSR = interrupted exception */
    }
    else
    {
        BKP[6] = 0xBAD00000u | (f >> 12);
    }
    BKP[9]  = (&c6000_tsEdges  != 0) ? c6000_tsEdges  : 0;
    BKP[10] = (&c6000_sysEdges != 0) ? c6000_sysEdges : 0;
    BKP[11] = SCB->ICSR;
    BKP[12] = SCB->SCR | (excRet << 8);
    BKP[13] = NVIC->ISPR[0];
    BKP[14] = NVIC->ISPR[1];
    BKP[15] = NVIC->IABR[0];
    BKP[16] = NVIC->IABR[1];
    BKP[17] = (uint32_t) getTick();
    BKP[18] = NVIC->ISPR[2];        /* pending IRQs 64..95 (67 = USB OTG FS) */
    BKP[19] = ((uint32_t) (kernel_running & 0xFF) << 24) | ((tick_skew ? 1u : 0u) << 16) |
              ((excRet & 0x10u) ? 0u : 0x100u) | (f & 0xFFu);
    BKP[0]  = CRUMB_MAGIC | 1u;
    __DSB();
    NVIC_SystemReset();
}

/* the vector table (startup.cpp) names the C++ handler */
void tim12Irq(void) __asm__("_Z25TIM8_BRK_TIM12_IRQHandlerv");
void __attribute__((naked, used)) tim12Irq(void)
{
    __asm volatile(
        "tst   lr, #4          \n"
        "ite   eq              \n"
        "mrseq r0, msp         \n"
        "mrsne r0, psp         \n"
        "mov   r1, lr          \n"
        "b     crumbs_irqTick  \n");
}

#else /* no watchdog */

#include <stdlib.h>

/* emulator: CRUMBS_TEST=1 shows the record screen with sample values */
void crumbs_init(void)
{
    if(getenv("CRUMBS_TEST") == NULL) return;
    static const uint32_t sample[21] = {1, 0x0300A1B2, 0x0E00A1B0, 0x0200A1A0, 0x0400A1B1,
                                        0x0500A1AF, 0x0801E2A0, 0x0801BDB1, 0x2100003B,
                                        123456, 23456, 0x0440083B, 0x00000010, 0x00000040,
                                        0x00000800, 0x00000000, 0x00000800, 0x00A1B3C4,
                                        0x00000008, 0x01000158, 0x24000000};
    memcpy(rec, sample, sizeof(rec));
    wdt = true;
}
void crumbs_start(void) { }
void crumbs_feed(void)  { }
void crumbs_stop(void)  { }
void crumb(uint8_t who, uint8_t step) { (void) who; (void) step; }

#endif

bool crumbs_wdtReset(void)
{
    return wdt;
}

const uint32_t *crumbs_record(void)
{
    return rec;
}
