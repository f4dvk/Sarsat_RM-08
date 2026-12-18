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
#include <string.h>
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


/*
 * Voice of the application towards the modulator (2026-12-18): blocks of
 * 320 samples at 8 kHz, IMA ADPCM (predictor 2 LE, index 1, 160 bytes, low
 * nibble first), decoded one sample a tick. Four blocks in a ring: playing
 * starts with two in hand, a hole plays the mid-scale.
 */
#define VO_BYTES 160
#define VO_RING  4
static uint8_t           voBlk[VO_RING][3 + VO_BYTES];
static volatile uint8_t  voWr = 0, voRd = 0, voCnt = 0;
static volatile bool     voOn = false;
static bool              voPlay = false;
static uint16_t          voPos = 2 * VO_BYTES;       // nibbles done in the block
static int16_t           voPred = 0;
static uint8_t           voIdx = 0;
static volatile uint16_t voLevel = 24;               // Q8 as "level": 12 = 1.7 kHz for a full-scale 1 kHz (measured)

static const int16_t voStep[89] = {
    7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,
    80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,449,
    494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,
    2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,
    8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,
    27086,29794,32767 };
static const int8_t voIdxT[8] = { -1,-1,-1,-1,2,4,6,8 };

/* DTMF of the keypad: two sines in place of the voice, phase accumulators at
 * the 8 kHz of the player; amplitudes in DAC counts x 256 for a +-127 sine */
static const int8_t      voSine[64] = {0,12,25,37,49,60,71,81,90,98,106,112,117,122,125,126,127,126,125,122,117,112,106,98,90,81,71,60,49,37,25,12,0,-12,-25,-37,-49,-60,-71,-81,-90,-98,-106,-112,-117,-122,-125,-126,-127,-126,-125,-122,-117,-112,-106,-98,-90,-81,-71,-60,-49,-37,-25,-12};
static volatile uint16_t voInc1 = 0, voInc2 = 0, voAmp1 = 0, voAmp2 = 0;
static uint16_t          voPh1 = 0, voPh2 = 0;

static inline int32_t voSin(uint16_t ph)
{
    /* 64 points and a straight line between two of them */
    uint8_t i = (uint8_t) (ph >> 10);
    int32_t a = voSine[i], b = voSine[(i + 1) & 63];
    return a * 1024 + (b - a) * (int32_t) (ph & 1023);       /* x 1024 */
}

static inline void voTick()
{
    if(voInc1 != 0)
    {
        voPh1 = (uint16_t) (voPh1 + voInc1);
        voPh2 = (uint16_t) (voPh2 + voInc2);
        /* sines brought to +-1016 first: the products stay within 32 bits */
        int32_t s = ((voSin(voPh1) >> 7) * (int32_t) voAmp1 + (voSin(voPh2) >> 7) * (int32_t) voAmp2) / (127 * 8 * 256);
        if(s >  (DAC_MID - 1)) s =  DAC_MID - 1;
        if(s < -DAC_MID)       s = -DAC_MID;
        DAC->DHR12R1 = (uint32_t) (DAC_MID + s);
        return;
    }
    if(voPos >= 2 * VO_BYTES)
    {
        if(voPlay) { voRd = (uint8_t) ((voRd + 1) % VO_RING); voCnt--; voPlay = false; }
        static bool primed = false;
        if(voCnt == 0) primed = false;
        if((voCnt >= 2) || (primed && (voCnt >= 1)))
        {
            const uint8_t *b = voBlk[voRd];
            voPred = (int16_t) (b[0] | (b[1] << 8));
            voIdx  = (b[2] > 88) ? 88 : b[2];
            voPos  = 0;
            voPlay = true;
            primed = true;
        }
        else
        {
            DAC->DHR12R1 = DAC_MID;
            return;
        }
    }
    const uint8_t *b = voBlk[voRd];
    uint8_t c = b[3 + (voPos >> 1)];
    c = (voPos & 1) ? (c >> 4) : (c & 15);
    voPos++;
    int32_t st = voStep[voIdx], d = st >> 3;
    if(c & 4) d += st;
    if(c & 2) d += st >> 1;
    if(c & 1) d += st >> 2;
    int32_t np = voPred + ((c & 8) ? -d : d);
    if(np > 32767) np = 32767; else if(np < -32768) np = -32768;
    voPred = (int16_t) np;
    int8_t ni = (int8_t) (voIdx + voIdxT[c & 7]);
    voIdx = (uint8_t) ((ni < 0) ? 0 : ((ni > 88) ? 88 : ni));

    int32_t s = (np * (int32_t) voLevel) >> 12;
    if(s >  (DAC_MID - 1)) s =  DAC_MID - 1;
    if(s < -DAC_MID)       s = -DAC_MID;
    DAC->DHR12R1 = (uint32_t) (DAC_MID + s);
}

extern "C" __attribute__((section(".restext.tx"), noinline)) void rm08_voicePut(const uint8_t *blk)
{
    if(!voOn) return;
    uint8_t w;
    {
        FastInterruptDisableLock dLock;
        if(voCnt >= VO_RING) return;
        w = voWr;
    }
    memcpy(voBlk[w], blk, 3 + VO_BYTES);
    FastInterruptDisableLock dLock;
    voWr = (uint8_t) ((w + 1) % VO_RING);
    voCnt++;
}

/* two tones (Hz, 0 = back to the voice), each with its peak in DAC counts
 * x 256 (17.5 Hz of deviation a count, measured 2026-12-18) */
extern "C" __attribute__((section(".restext.tx"), noinline)) void rm08_voiceDtmf(uint16_t f1, uint16_t f2, uint16_t a1, uint16_t a2)
{
    FastInterruptDisableLock dLock;
    voAmp1 = a1; voAmp2 = a2;
    voInc2 = (uint16_t) (((uint32_t) f2 * 65536u) / 8000u);
    voInc1 = (uint16_t) (((uint32_t) f1 * 65536u) / 8000u);
}

extern "C" __attribute__((section(".restext.tx"), noinline)) void rm08_voiceLevel(uint16_t q8) { voLevel = q8; }

/* started with the transmission, stopped with it; false if the DAC is taken */
extern "C" __attribute__((section(".restext.tx"), noinline)) bool rm08_voiceRun(bool on)
{
    FastInterruptDisableLock dLock;
    if(!on)
    {
        if(!voOn) return false;
        voOn = false;
        TIM6->CR1  = 0;
        TIM6->DIER = 0;
        NVIC_DisableIRQ(TIM6_IRQn);
        DAC->DHR12R1 = DAC_MID;
        return false;
    }
    if(voOn) return true;
    if((ctx != NULL) && (ctx->running != 0)) return false;
    voWr = voRd = voCnt = 0; voPlay = false; voPos = 2 * VO_BYTES;
    voInc1 = 0;
    voOn = true;
    DAC->DHR12R1 = DAC_MID;
    DAC->CR |= 1u;
    extern uint32_t SystemCoreClock;
    TIM6->CR1  = 0;
    TIM6->PSC  = 0;
    TIM6->ARR  = SystemCoreClock / 8000u - 1;
    TIM6->CNT  = 0;
    TIM6->EGR  = 1;
    TIM6->SR   = 0;
    TIM6->DIER = 1;
    NVIC_ClearPendingIRQ(TIM6_IRQn);
    NVIC_SetPriority(TIM6_IRQn, 10);
    NVIC_EnableIRQ(TIM6_IRQn);
    TIM6->CR1  = 1;
    return true;
}

void __attribute__((used)) rd55DacTick()
{
    TIM6->SR = 0;
    if(voOn) { voTick(); return; }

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
