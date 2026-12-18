/*
 * Received audio input stream for the Radtel RM-08 (from the RD-55 one).
 *
 * The BK4829 audio output reaches the MCU on PA2 (ADC channel 2), the input
 * the stock firmware samples at 9600 Hz for its APRS demodulator; here the
 * sampling rate is the one each decoder asks for (up to 48 kHz).
 * TIM2 paces the sampling: its update interrupt reads the conversion started
 * at the previous tick and starts the next one, so the samples are evenly
 * spaced whatever the interrupt latency. ADC2 is used, ADC1 stays free for
 * the battery and volume readings of platform.c.
 *
 * Samples are 12 bit, right aligned, as on the other targets.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <kernel/scheduler/scheduler.h>
#include <miosix.h>
#include <errno.h>
#include "interfaces/audio.h"
#include "interfaces/delays.h"
#include "at32f403a.h"

using namespace miosix;

static struct streamCtx *ctx      = NULL;
static stream_sample_t  *buf      = NULL;
static size_t            bufSize  = 0;
static size_t            pos      = 0;
static bool              circ     = false;
static volatile bool     stopReq  = false;
static volatile uint8_t  idleHalf = 1;       // half holding the last samples
static Thread           *waiting  = 0;

static void IRQstopSampling()
{
    TIM2->CR1  = 0;
    TIM2->DIER = 0;
    NVIC_DisableIRQ(TIM2_IRQn);
    if(ctx != NULL) ctx->running = 0;
}

/* RM-08 bring-up: smallest and largest sample since the last reading */
extern "C" { volatile uint16_t rm08_adcMin = 0xFFFF, rm08_adcMax = 0; }

void __attribute__((used)) rd55AdcTick()
{
    TIM2->SR = 0;

    uint16_t sample = ADC2->DR & 0x0FFF;
    if(sample < rm08_adcMin) rm08_adcMin = sample;
    if(sample > rm08_adcMax) rm08_adcMax = sample;
    ADC2->CR2 = ADC_CR2_ADON | ADC_CR2_SWTRIG | ADC_CR2_SWSTART;  // next one

    bool syncPoint = false;
    buf[pos++] = (stream_sample_t) sample;

    if(circ && (pos == bufSize / 2))
    {
        idleHalf  = 0;
        syncPoint = true;
    }
    else if(pos >= bufSize)
    {
        pos       = 0;
        idleHalf  = 1;
        syncPoint = true;
        if(!circ) stopReq = true;
    }

    if(!syncPoint) return;

    if(stopReq)
    {
        stopReq = false;
        IRQstopSampling();
    }

    if(waiting == 0) return;
    waiting->IRQwakeup();
    if(waiting->IRQgetPriority() > Thread::IRQgetCurrentThread()->IRQgetPriority())
        Scheduler::IRQfindNextThread();
    waiting = 0;
}

void __attribute__((naked, used)) TIM2_IRQHandler()
{
    saveContext();
    asm volatile("bl _Z11rd55AdcTickv");
    restoreContext();
}

extern "C" void rd55adc_init()
{
    RCC->APB2ENR |= RCC_APB2ENR_ADC2EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    __DSB();

    ADC2->SMPR2 = 3u << 6;                   // channel 2: 28.5 cycles
    ADC2->SQR3  = 2;
    ADC2->CR2   = ADC_CR2_ADON | ADC_CR2_SWTRIG;
    delayUs(50);
    // calibration, given up rather than waited for forever
    ADC2->CR2   = ADC_CR2_ADON | ADC_CR2_SWTRIG | ADC_CR2_RSTCAL;
    for(uint32_t n = 1000000u; (ADC2->CR2 & ADC_CR2_RSTCAL) && n; n--) ;
    ADC2->CR2   = ADC_CR2_ADON | ADC_CR2_SWTRIG | ADC_CR2_CAL;
    for(uint32_t n = 1000000u; (ADC2->CR2 & ADC_CR2_CAL) && n; n--) ;
}

extern "C" void rd55adc_terminate()
{
    FastInterruptDisableLock dLock;
    IRQstopSampling();
}

static int rd55adc_start(const uint8_t instance, const void *config,
                         struct streamCtx *c)
{
    (void) instance;

    if((c == NULL) || (c->buffer == NULL) || (c->bufSize < 2))
        return -EINVAL;

    if((c->running != 0) || ((ctx != NULL) && (ctx->running != 0)))
        return -EBUSY;

    {
        FastInterruptDisableLock dLock;
        ctx      = c;
        buf      = c->buffer;
        bufSize  = c->bufSize;
        circ     = (c->bufMode == BUF_CIRC_DOUBLE);
        pos      = 0;
        idleHalf = 1;
        stopReq  = false;
        waiting  = 0;
        c->running = 1;
        c->priv    = NULL;
    }

    #ifdef RM08_BOOTLOG
    {
        // bench (console S0 / S-): capture another analog input in place of
        // the receive audio (PA0 = microphone / VOX), 2026-12-06
        extern volatile int8_t rm08_capChan;
        if(rm08_capChan >= 0)
        {
            ADC2->SMPR2 |= 3u << (3 * rm08_capChan);
            config = (uint32_t) rm08_capChan;
        }
    }
    #endif
    ADC2->SQR3 = (uint32_t) config;
    ADC2->CR2  = ADC_CR2_ADON | ADC_CR2_SWTRIG | ADC_CR2_SWSTART;  // first one

    // TIM2 runs at twice the APB1 clock, that is the core clock
    extern uint32_t SystemCoreClock;
    TIM2->CR1  = 0;
    TIM2->PSC  = 0;
    TIM2->ARR  = (SystemCoreClock + c->sampleRate / 2) / c->sampleRate - 1;
    TIM2->CNT  = 0;
    TIM2->EGR  = 1;
    TIM2->SR   = 0;
    TIM2->DIER = 1;
    NVIC_ClearPendingIRQ(TIM2_IRQn);
    NVIC_SetPriority(TIM2_IRQn, 10);
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1  = 1;

    return 0;
}

static int rd55adc_data(struct streamCtx *c, stream_sample_t **b)
{
    if(c->bufMode != BUF_CIRC_DOUBLE)
    {
        *b = c->buffer;
        return c->bufSize;
    }

    *b = c->buffer + ((idleHalf == 0) ? 0 : (c->bufSize / 2));
    return c->bufSize / 2;
}

static int rd55adc_sync(struct streamCtx *c, uint8_t dirty)
{
    (void) dirty;

    FastInterruptDisableLock dLock;

    if(c->running == 0) return -1;

    Thread *cur = Thread::IRQgetCurrentThread();
    if((waiting != 0) && (waiting != cur)) return -1;

    waiting = cur;
    do
    {
        Thread::IRQwait();
        {
            FastInterruptEnableLock eLock(dLock);
            Thread::yield();
        }
    }
    while(waiting != 0);

    return 0;
}

static void rd55adc_stop(struct streamCtx *c)
{
    if(c->running == 0) return;
    stopReq = true;
}

static void rd55adc_halt(struct streamCtx *c)
{
    if(c->running == 0) return;

    FastInterruptDisableLock dLock;
    IRQstopSampling();
    if(waiting != 0)
    {
        waiting->IRQwakeup();
        waiting = 0;
    }
}

#pragma GCC diagnostic ignored "-Wpedantic"
extern "C" const struct audioDriver rd55_adc_audio_driver =
{
    .start     = rd55adc_start,
    .data      = rd55adc_data,
    .sync      = rd55adc_sync,
    .stop      = rd55adc_stop,
    .terminate = rd55adc_halt
};
#pragma GCC diagnostic pop
