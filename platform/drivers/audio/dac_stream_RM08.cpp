/*
 * Audio output stream of the Radtel RM-08 (from the RD-55 one): the
 * audio made by the MCU goes out on DAC channel 1, PA4, towards the speaker
 * and, with PC12 high, towards the modulator (open firmware, board_packet_audio).
 * DAC channel 2 is the PA power: it is never touched here.
 *
 * TIM6 paces the samples (timer 3 is the backlight PWM on this radio): its
 * update interrupt writes one sample to the DAC.
 * The 16 bit signed samples are scaled by the level set with
 * rd55dac_setLevel() and centred on DAC_MID. The stock firmware keeps its
 * audio in the bottom quarter of the DAC range (8 bit samples shifted by 2,
 * centre 512): the same centre is used here, mid scale (2048) gave a second
 * tone on the air and a deviation stuck at the limiter (user, 2026-11-16).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <kernel/scheduler/scheduler.h>
#include <miosix.h>
#include <errno.h>
#include "interfaces/audio.h"
#include "peripherals/gpio.h"
#include "hwconfig.h"
#include "at32f403a.h"

using namespace miosix;

static struct streamCtx *ctx      = NULL;
static stream_sample_t  *buf      = NULL;
static size_t            bufSize  = 0;
static size_t            pos      = 0;
static bool              circ     = false;
static volatile bool     stopReq  = false;
static volatile uint8_t  idleHalf = 1;       // half that may be filled
static Thread           *waiting  = 0;
static volatile uint16_t level    = 8;       // Q8: 256 = 16 bit sample >> 4
static const int32_t     DAC_MID  = 512;
static volatile uint32_t ticks    = 0;       // samples played since the start
static volatile uint32_t halves   = 0;       // halves played since the start

static void IRQstopPlaying()
{
    TIM6->CR1  = 0;
    TIM6->DIER = 0;
    NVIC_DisableIRQ(TIM6_IRQn);
    DAC->DHR12R1 = DAC_MID;
    if(ctx != NULL) ctx->running = 0;
}

void __attribute__((used)) rd55DacTick()
{
    TIM6->SR = 0;

    int32_t s = ((int32_t) buf[pos++] * (int32_t) level) >> 12;
    if(s >  (DAC_MID - 1)) s =  DAC_MID - 1;
    if(s < -DAC_MID)       s = -DAC_MID;
    DAC->DHR12R1 = (uint32_t) (DAC_MID + s);
    ticks++;

    bool syncPoint = false;
    if(circ && (pos == bufSize / 2))
    {
        idleHalf  = 0;                       // first half played: free again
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
    halves++;

    if(stopReq)
    {
        stopReq = false;
        IRQstopPlaying();
    }

    if(waiting == 0) return;
    waiting->IRQwakeup();
    if(waiting->IRQgetPriority() > Thread::IRQgetCurrentThread()->IRQgetPriority())
        Scheduler::IRQfindNextThread();
    waiting = 0;
}

void __attribute__((naked, used)) TIM6_IRQHandler()
{
    saveContext();
    asm volatile("bl _Z11rd55DacTickv");
    restoreContext();
}

extern "C" void rd55dac_setLevel(uint16_t q8)
{
    level = (q8 > 256) ? 256 : q8;
}

/*
 * Where the stream is: halves played since the start (a long transmission
 * keeps its audio in step with it, see the SSTV picture in OpMode_FM.cpp) and
 * samples played.
 */
extern "C" uint32_t rd55dac_halves()
{
    return halves;
}

extern "C" uint32_t rd55dac_ticks()
{
    return ticks;
}

extern "C" void rd55dac_init()
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN | RCC_APB1ENR_DACEN;
    __DSB();
}

extern "C" void rd55dac_terminate()
{
    FastInterruptDisableLock dLock;
    IRQstopPlaying();
}

static int rd55dac_start(const uint8_t instance, const void *config,
                         struct streamCtx *c)
{
    (void) instance;
    (void) config;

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
        ticks    = 0;
        halves   = 0;
        c->running = 1;
        c->priv    = NULL;
    }

    // PA4 analog, DAC channel 1 on at mid scale (channel 2 is the PA power)
    DAC->DHR12R1 = DAC_MID;
    gpio_setMode(AOUT_TX_AUDIO, ANALOG);
    DAC->CR |= 1u;

    // TIM6 runs at twice the APB1 clock, that is the core clock
    extern uint32_t SystemCoreClock;
    TIM6->CR1  = 0;
    TIM6->PSC  = 0;
    TIM6->ARR  = (SystemCoreClock + c->sampleRate / 2) / c->sampleRate - 1;
    TIM6->CNT  = 0;
    TIM6->EGR  = 1;
    TIM6->SR   = 0;
    TIM6->DIER = 1;
    NVIC_ClearPendingIRQ(TIM6_IRQn);
    NVIC_SetPriority(TIM6_IRQn, 10);
    NVIC_EnableIRQ(TIM6_IRQn);
    TIM6->CR1  = 1;

    return 0;
}

static int rd55dac_data(struct streamCtx *c, stream_sample_t **b)
{
    if(c->bufMode != BUF_CIRC_DOUBLE)
    {
        *b = c->buffer;
        return c->bufSize;
    }

    *b = c->buffer + ((idleHalf == 0) ? 0 : (c->bufSize / 2));
    return c->bufSize / 2;
}

static int rd55dac_sync(struct streamCtx *c, uint8_t dirty)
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

static void rd55dac_stop(struct streamCtx *c)
{
    if(c->running == 0) return;
    stopReq = true;
}

static void rd55dac_halt(struct streamCtx *c)
{
    if(c->running == 0) return;

    FastInterruptDisableLock dLock;
    IRQstopPlaying();
    if(waiting != 0)
    {
        waiting->IRQwakeup();
        waiting = 0;
    }
}

#pragma GCC diagnostic ignored "-Wpedantic"
extern "C" const struct audioDriver rd55_dac_audio_driver =
{
    .start     = rd55dac_start,
    .data      = rd55dac_data,
    .sync      = rd55dac_sync,
    .stop      = rd55dac_stop,
    .terminate = rd55dac_halt
};
#pragma GCC diagnostic pop
