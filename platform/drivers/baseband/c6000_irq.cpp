/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/*
 * HR_C6000 interrupt lines on the DM-1701 / MD-UV3x0: PC0 timeslot (EXTI0),
 * PC1 system (EXTI1), falling edge, configured by protocols/DMR/dmr_rx.c.
 * The interrupt only counts the edge and wakes the thread waiting in
 * c6000irq_wait() (the rtx thread in DMR): the "receive in next timeslot"
 * command has to follow the timeslot interrupt closely, a 1 ms polling loop
 * was too late (2026-11-12). Same wake-up pattern as the display driver.
 *
 * In the simplex profile the slot command (0x41) is written at a set delay
 * after the timeslot edge: right in the interrupt (delay 0) or by TIM5, armed
 * by the interrupt (one pulse, 1 us steps). 2026-11-12: the same 0x48 written
 * 16 us after the edge gave no burst at all, ~0.5 ms after it (thread) 34,
 * never written ~1: the delay is scanned. The write is done only when no
 * thread transfer is in progress (chip select high), else retried 20 us later
 * (10 times) and finally left to the thread. The cycle counter (DWT) stamps
 * both interrupts for the timing shown on the DMR RX screen.
 */

#include <miosix.h>
#include <kernel/scheduler/scheduler.h>
#include "hwconfig.h"

using namespace miosix;

extern "C"
{
    volatile uint32_t c6000_tsEdges  = 0;
    volatile uint32_t c6000_sysEdges = 0;
    volatile uint32_t c6000_tsAtSys  = 0;   ///< timeslot count at the last system edge
    volatile uint32_t c6000_tsCyc    = 0;   ///< DWT cycles at the last timeslot edge
    volatile uint32_t c6000_sysCyc   = 0;   ///< DWT cycles at the last system edge
    volatile uint32_t c6000_tsCycAtSys = 0; ///< timeslot edge before that system edge

    /* slot command written by the timeslot interrupt (set by dmr_rx.c) */
    volatile uint8_t  c6000_isrOn    = 0;
    volatile uint8_t  c6000_cmdOurs  = 0x40;
    volatile uint8_t  c6000_cmdOther = 0x48;
    volatile uint8_t  c6000_refOk    = 0;
    volatile uint8_t  c6000_phase    = 0;
    volatile uint32_t c6000_tsRef    = 0;
    volatile uint32_t c6000_isrWrites = 0;  ///< commands written by the interrupt
    volatile uint32_t c6000_isrBusy  = 0;   ///< bus taken by a thread: left to it
    volatile uint32_t c6000_isrCycMax = 0;  ///< edge to end of the write, cycles
    volatile uint32_t c6000_isrCycLast = 0; ///< same, last write
    volatile uint16_t c6000_delayUs  = 0;   ///< write delay after the edge (0 = at once)
}

static volatile uint8_t pendCmd = 0xFF;
static volatile uint8_t retries = 0;

static inline void cycWait(uint32_t cyc)
{
    uint32_t t0 = DWT->CYCCNT;
    while((DWT->CYCCNT - t0) < cyc) ;
}

/* same bit-banged transfer as spiC6000_func() (hwconfig.c), PE3 clock,
 * PE4 MOSI; interrupts are already masked at this level */
static inline void isrByte(uint8_t value)
{
    for(uint8_t cnt = 0; cnt < 8; cnt++)
    {
        GPIOE->BSRR = (1 << 3);
        if(value & (0x80 >> cnt)) GPIOE->BSRR = 1 << 4;
        else                      GPIOE->BSRR = 1 << 20;
        cycWait(12);
        GPIOE->BSRR = (1 << 19);
        cycWait(12);
    }
}

/* page 4 register write, PE2 chip select, 2 us guard as ScopedChipSelect */
static void isrWrite(uint8_t reg, uint8_t val)
{
    const uint32_t us2 = 2 * (SystemCoreClock / 1000000u);
    cycWait(us2);
    GPIOE->BSRR = 1u << (2 + 16);
    isrByte(0x04);
    isrByte(reg);
    isrByte(val);
    cycWait(us2);
    GPIOE->BSRR = 1u << 2;
    cycWait(us2);
}

static Thread *waiting = nullptr;

static inline void wakeWaiting()
{
    if(waiting == nullptr) return;
    waiting->IRQwakeup();
    if(waiting->IRQgetPriority() > Thread::IRQgetCurrentThread()->IRQgetPriority())
        Scheduler::IRQfindNextThread();
    waiting = nullptr;
}

/* write the pending slot command if the bus is free; false if taken */
static bool tryPending()
{
    if((GPIOE->ODR & (1u << 2)) == 0) return false;
    isrWrite(0x41, pendCmd);
    pendCmd = 0xFF;
    c6000_isrWrites = c6000_isrWrites + 1;
    uint32_t d = DWT->CYCCNT - c6000_tsCyc;
    c6000_isrCycLast = d;
    if(d > c6000_isrCycMax) c6000_isrCycMax = d;
    return true;
}

static inline void armTim5(uint32_t us)
{
    TIM5->CR1 &= ~TIM_CR1_CEN;
    TIM5->SR   = 0;
    TIM5->CNT  = 0;
    TIM5->ARR  = (us > 1) ? (us - 1) : 1;
    TIM5->CR1 |= TIM_CR1_CEN;
}

void __attribute__((used)) c6000Exti0Impl()
{
    EXTI->PR = EXTI_PR_PR0;
    uint32_t t0 = DWT->CYCCNT;
    uint32_t k  = c6000_tsEdges + 1;
    c6000_tsCyc   = t0;
    c6000_tsEdges = k;

    if(c6000_isrOn)
    {
        if(pendCmd != 0xFF) c6000_isrBusy = c6000_isrBusy + 1;   /* previous one lost */
        bool ours = (c6000_refOk != 0) &&
                    ((((k - c6000_tsRef) & 1u) == 0) != (c6000_phase != 0));
        uint8_t cmd = ours ? c6000_cmdOurs : c6000_cmdOther;
        pendCmd = cmd;
        retries = 0;
        if(cmd != 0xFF)                         /* 0xFF: nothing this slot */
        {
            if(c6000_delayUs == 0)
            {
                if(!tryPending())
                {
                    pendCmd = 0xFF;
                    c6000_isrBusy = c6000_isrBusy + 1;
                }
            }
            else
            {
                armTim5(c6000_delayUs);
            }
        }
    }
    wakeWaiting();
}

/* one pulse after the delay: write, or retry while a thread holds the bus */
/*
 * DMR transmission: TDMA keying of the PA by the HR_C6000 RF TX interrupt
 * (PC2, EXTI2, falling edge, as PC0 / PC1), as the official firmware: EXTI2
 * 0x080D6BA6 sets RF_APC_SW and starts TIM4 (10 us ticks) for 0.4 ms, then
 * PA + APC on (0x080695B0) for 29 ms, then a 16 x 100 us ramp down and PA
 * off (TIM6 0x080D7134). TIM5 (free while transmitting) times all of it
 * here, with the official ramps (TIM6 prescaler 71 / period 99 at 72 MHz:
 * 100 us steps): up after the PA is on, power x table 0x080E3580, down
 * after 29 ms, power x table 0x080E3590, then PA off.
 */
extern "C"
{
    volatile uint8_t  c6000_txKey    = 0;
    volatile uint16_t c6000_txApc    = 0;
    volatile uint32_t c6000_txEdges  = 0;
    volatile uint32_t c6000_txLeadUs = 400;
    volatile uint32_t c6000_txOnUs   = 29000;
}
static volatile uint8_t keyState = 0;      /* 0 idle, 1 lead, 2 up, 3 hold, 4 down */
static volatile uint8_t keyStep  = 0;
static volatile uint8_t keyPower = 0;       /* APC level 0..255 (DAC = level x 255) */
static const uint8_t rampUp[16]   = {0, 0, 0, 0, 80, 160, 180, 200, 210, 220, 230, 240, 250, 255, 255, 255};
static const uint8_t rampDown[16] = {0, 0, 0, 0, 0, 0, 50, 100, 160, 180, 200, 220, 230, 240, 250, 255};

static inline void paOff()
{
    DAC->DHR12L1 = 0;
    GPIOC->BSRR  = (1u << (5 + 16)) | (1u << (4 + 16));   /* TX_PA_EN, RF_APC_SW */
}

void EXTI2_IRQHandler()
{
    EXTI->PR = EXTI_PR_PR2;
    c6000_txEdges = c6000_txEdges + 1;
    if(c6000_txKey == 0) return;
    GPIOC->BSRR = 1u << 4;                  /* RF_APC_SW first */
    keyState = 1;
    armTim5(c6000_txLeadUs);
}

extern "C" void c6000irq_txKey(bool on, uint16_t apc)
{
    if(on)
    {
        c6000_txApc = apc;
        keyPower    = static_cast< uint8_t >(apc / 0xFFu);
        keyState    = 0;
        paOff();
        RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
        __DSB();
        GPIOC->MODER  &= ~(3u << 4);                            /* PC2 input */
        GPIOC->PUPDR   = (GPIOC->PUPDR & ~(3u << 4)) | (1u << 4); /* pull-up */
        SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~0x0F00u) | 0x0200u;   /* EXTI2 <- PC */
        EXTI->RTSR &= ~EXTI_RTSR_TR2;
        EXTI->FTSR |= EXTI_FTSR_TR2;
        EXTI->PR    = EXTI_PR_PR2;
        EXTI->IMR  |= EXTI_IMR_MR2;
        NVIC_ClearPendingIRQ(EXTI2_IRQn);
        NVIC_SetPriority(EXTI2_IRQn, 14);
        NVIC_EnableIRQ(EXTI2_IRQn);
        c6000_txKey = 1;
    }
    else
    {
        c6000_txKey = 0;
        EXTI->IMR &= ~EXTI_IMR_MR2;
        NVIC_DisableIRQ(EXTI2_IRQn);
        keyState = 0;
        TIM5->CR1 &= ~TIM_CR1_CEN;
        paOff();
    }
}

void TIM5_IRQHandler()
{
    TIM5->SR = 0;
    if(keyState != 0)
    {
        if(c6000_txKey == 0)
        {
            paOff();
            keyState = 0;
            return;
        }
        switch(keyState)
        {
            case 1:                         /* PA on at zero power, ramp up */
                DAC->DHR12L1 = 0;
                GPIOC->BSRR  = 1u << 5;     /* TX_PA_EN */
                keyStep  = 0;
                keyState = 2;
                armTim5(100);
                break;

            case 2:
                DAC->DHR12L1 = static_cast< uint16_t >(keyPower * rampUp[keyStep]);
                if(++keyStep >= 16)
                {
                    keyState = 3;           /* full power until 29 ms after PA on */
                    armTim5((c6000_txOnUs > 1700) ? (c6000_txOnUs - 1600) : 100);
                }
                else
                {
                    armTim5(100);
                }
                break;

            case 3:                         /* ramp down, first step in 100 us */
                keyStep  = 16;
                keyState = 4;
                armTim5(100);
                break;

            default:
                if(--keyStep == 0)
                {
                    paOff();
                    keyState = 0;
                }
                else
                {
                    DAC->DHR12L1 = static_cast< uint16_t >(keyPower * rampDown[keyStep - 1]);
                    armTim5(100);
                }
                break;
        }
        return;
    }
    if(pendCmd == 0xFF) return;
    if(tryPending()) return;
    if(++retries <= 10)
    {
        armTim5(20);
    }
    else
    {
        pendCmd = 0xFF;
        c6000_isrBusy = c6000_isrBusy + 1;
    }
}

/* TIM5: 1 MHz count (APB1 timer clock = HCLK / 2), one pulse mode */
extern "C" void c6000irq_timerStart(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
    __DSB();
    TIM5->CR1  = 0;
    TIM5->PSC  = (SystemCoreClock / 2u) / 1000000u - 1u;
    TIM5->ARR  = 1000;
    TIM5->CR1  = TIM_CR1_OPM | TIM_CR1_URS;
    TIM5->EGR  = TIM_EGR_UG;                    /* load the prescaler */
    TIM5->SR   = 0;
    TIM5->DIER = TIM_DIER_UIE;
    pendCmd = 0xFF;
    NVIC_ClearPendingIRQ(TIM5_IRQn);
    NVIC_SetPriority(TIM5_IRQn, 14);
    NVIC_EnableIRQ(TIM5_IRQn);
}

extern "C" void c6000irq_timerStop(void)
{
    NVIC_DisableIRQ(TIM5_IRQn);
    TIM5->CR1  = 0;
    TIM5->DIER = 0;
    TIM5->SR   = 0;
    pendCmd = 0xFF;
}

void __attribute__((used)) c6000Exti1Impl()
{
    EXTI->PR = EXTI_PR_PR1;
    c6000_sysCyc     = DWT->CYCCNT;
    c6000_tsCycAtSys = c6000_tsCyc;
    c6000_tsAtSys    = c6000_tsEdges;
    c6000_sysEdges = c6000_sysEdges + 1;
    wakeWaiting();
}

void __attribute__((naked)) EXTI0_IRQHandler()
{
    saveContext();
    asm volatile("bl _Z14c6000Exti0Implv");
    restoreContext();
}

void __attribute__((naked)) EXTI1_IRQHandler()
{
    saveContext();
    asm volatile("bl _Z14c6000Exti1Implv");
    restoreContext();
}

/* TIM4 watchdog of the wait: 10 kHz count, one pulse of 50 ms. Without it
 * the rtx thread could wait forever when the HR_C6000 stops interrupting
 * (after a reconfiguration, or a system flag left set: line low, no new
 * edge), counters frozen (2026-11-12). */
static void tim4Start()
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
    __DSB();
    TIM4->CR1  = 0;
    TIM4->PSC  = (SystemCoreClock / 2u) / 10000u - 1u;
    TIM4->ARR  = 500;
    TIM4->CNT  = 0;
    TIM4->CR1  = TIM_CR1_OPM | TIM_CR1_URS;
    TIM4->EGR  = TIM_EGR_UG;
    TIM4->SR   = 0;
    TIM4->DIER = TIM_DIER_UIE;
    NVIC_ClearPendingIRQ(TIM4_IRQn);
    NVIC_SetPriority(TIM4_IRQn, 14);
    NVIC_EnableIRQ(TIM4_IRQn);
    TIM4->CR1 |= TIM_CR1_CEN;
}

void __attribute__((used)) c6000Tim4Impl()
{
    TIM4->SR = 0;
    wakeWaiting();
}

void __attribute__((naked)) TIM4_IRQHandler()
{
    saveContext();
    asm volatile("bl _Z13c6000Tim4Implv");
    restoreContext();
}

/* Block until an edge newer than the given counts (returns at once if one
 * already happened), 50 ms at most. */
extern "C" void c6000irq_wait(uint32_t tsSeen, uint32_t sysSeen)
{
    FastInterruptDisableLock dLock;
    if((c6000_tsEdges != tsSeen) || (c6000_sysEdges != sysSeen)) return;
    waiting = Thread::IRQgetCurrentThread();
    tim4Start();
    do
    {
        Thread::IRQwait();
        {
            FastInterruptEnableLock eLock(dLock);
            Thread::yield();
        }
    }
    while(waiting != nullptr);
    TIM4->CR1 = 0;
}

/* Release a waiting thread from task context (leaving the DMR mode). */
extern "C" void c6000irq_kick(void)
{
    FastInterruptDisableLock dLock;
    if(waiting != nullptr)
    {
        waiting->IRQwakeup();
        waiting = nullptr;
    }
}
