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


/*
 * Received audio towards the Bluetooth link (2026-12-18): the samples of the
 * running capture brought down to 8 kHz (mean of the ones in between), IMA
 * ADPCM 4 bit, in blocks of 320 samples (40 ms): predictor (2, LE), index (1)
 * then 160 bytes, low nibble first. Two blocks, the interrupt fills one while
 * the link thread sends the other.
 */
#define TAP_BYTES 160
struct tapBlk { uint8_t d[3 + TAP_BYTES]; };
static struct tapBlk     tapB[2];
static volatile bool     tapOn    = false;
static volatile int8_t   tapReady = -1;
static uint8_t           tapCur = 0, tapIdx = 0;
static uint16_t          tapPos = 0;         // nibbles in the current block
static int16_t           tapPred = 0;
static uint32_t          tapAcc = 0, tapN = 0, tapRate = 8000;
static int32_t           tapSum = 0, tapDc = 2048 << 8;

static const int16_t imaStep[89] = {
    7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,
    80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,449,
    494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,
    2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,
    8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,
    27086,29794,32767 };
static const int8_t imaIdx[8] = { -1,-1,-1,-1,2,4,6,8 };

static inline void tapSample(uint16_t raw)
{
    tapDc  += ((int32_t) raw << 8) - tapDc >> 10;
    tapSum += (int32_t) raw - (tapDc >> 8);
    tapN++;
    tapAcc += 8000;
    if(tapAcc < tapRate) return;
    tapAcc -= tapRate;

    int32_t s = (tapSum * 16) / (int32_t) tapN;
    tapSum = 0; tapN = 0;
    if(s > 32767) s = 32767; else if(s < -32768) s = -32768;

    uint8_t *d = tapB[tapCur].d;
    if(tapPos == 0)
    {
        d[0] = (uint8_t) tapPred; d[1] = (uint8_t) ((uint16_t) tapPred >> 8);
        d[2] = tapIdx;
    }

    int32_t step = imaStep[tapIdx], diff = s - tapPred, vp = step >> 3;
    uint8_t c = 0;
    if(diff < 0) { c = 8; diff = -diff; }
    if(diff >= step) { c |= 4; diff -= step; vp += step; }
    step >>= 1;
    if(diff >= step) { c |= 2; diff -= step; vp += step; }
    step >>= 1;
    if(diff >= step) { c |= 1; vp += step; }
    int32_t np = tapPred + ((c & 8) ? -vp : vp);
    if(np > 32767) np = 32767; else if(np < -32768) np = -32768;
    tapPred = (int16_t) np;
    int8_t ni = (int8_t) (tapIdx + imaIdx[c & 7]);
    tapIdx = (uint8_t) ((ni < 0) ? 0 : ((ni > 88) ? 88 : ni));

    if(tapPos & 1) d[3 + (tapPos >> 1)] |= (uint8_t) (c << 4);
    else           d[3 + (tapPos >> 1)]  = c;
    if(++tapPos >= 2 * TAP_BYTES)
    {
        tapReady = (int8_t) tapCur;
        tapCur  ^= 1;
        tapPos   = 0;
    }
}

extern "C" __attribute__((section(".restext.tx"), noinline)) void rm08_audTap(bool on)
{
    if(on && !tapOn) { tapPos = 0; tapReady = -1; tapAcc = 0; tapSum = 0; tapN = 0; }
    tapOn = on;
}

/* a finished block if any (163 bytes), NULL otherwise */
extern "C" __attribute__((section(".restext.tx"), noinline)) const uint8_t *rm08_audTapTake(void)
{
    int8_t r = tapReady;
    if(r < 0) return NULL;
    tapReady = -1;
    return tapB[r].d;
}

void __attribute__((used)) rd55AdcTick()
{
    TIM2->SR = 0;

    uint16_t sample = ADC2->DR & 0x0FFF;
    if(sample < rm08_adcMin) rm08_adcMin = sample;
    if(sample > rm08_adcMax) rm08_adcMax = sample;
    ADC2->CR2 = ADC_CR2_ADON | ADC_CR2_SWTRIG | ADC_CR2_SWSTART;  // next one
    if(tapOn) tapSample(sample);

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
        tapRate  = (c->sampleRate < 8000) ? 8000 : c->sampleRate;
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
