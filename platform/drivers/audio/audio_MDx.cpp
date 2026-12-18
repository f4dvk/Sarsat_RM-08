/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <pthread.h>
#include "interfaces/platform.h"
#include "interfaces/delays.h"
#include "interfaces/audio.h"
#include "interfaces/radio.h"
#include "peripherals/gpio.h"
#include "hwconfig.h"
#include "core/threads.h"
#include "core/state.h"
#include "drivers/tones/toneGenerator_MDx.h"
#include "stm32_pwm.h"
#include "stm32_adc.h"

#if defined(PLATFORM_MDUV3x0) || defined (PLATFORM_DM1701)
#include "drivers/baseband/HR_C6000.h"
#include "Cx000_dac.h"
#endif


#define PATH(x,y) ((x << 4) | y)

/*
 * DM-1701 SARSAT: the ADC tap (RTX -> MCU) is wired to the AT1846S output and
 * the speaker (RTX -> SPK) is fed by the HR_C6000, two independent paths, so
 * both can be open at once: the operator hears the channel while decoding.
 */
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
#define RTXSPK_RTXMCU 1
#else
#define RTXSPK_RTXMCU 0
#endif

static const uint8_t pathCompatibilityMatrix[9][9] =
{
    // MIC-SPK MIC-RTX MIC-MCU RTX-SPK RTX-RTX RTX-MCU MCU-SPK MCU-RTX MCU-MCU
    {    0   ,   0   ,   0   ,   1   ,   0   ,   1   ,   1   ,   0   ,   1   },  // MIC-RTX
    {    0   ,   0   ,   0   ,   0   ,   1   ,   1   ,   0   ,   0   ,   1   },  // MIC-SPK
    {    0   ,   0   ,   0   ,   1   ,   1   ,   0   ,   1   ,   1   ,   0   },  // MIC-MCU
    {    0   ,   1   ,   1   ,   0   ,   0   , RTXSPK_RTXMCU, 0 ,   1   ,   1   },  // RTX-SPK
    {    1   ,   0   ,   1   ,   0   ,   0   ,   0   ,   1   ,   0   ,   1   },  // RTX-RTX
    {    1   ,   1   ,   0   , RTXSPK_RTXMCU, 0 ,   0   ,   1   ,   1   ,   0   },  // RTX-MCU
    {    0   ,   1   ,   1   ,   0   ,   1   ,   1   ,   0   ,   0   ,   0   },  // MCU-SPK
    {    0   ,   0   ,   1   ,   1   ,   0   ,   1   ,   0   ,   0   ,   0   },  // MCU-RTX
    {    1   ,   1   ,   0   ,   1   ,   1   ,   0   ,   0   ,   0   ,   0   }   // MCU-MCU
};


static void stm32pwm_startCbk()
{
    toneGen_lockBeep();
    TIM3->CCER |= TIM_CCER_CC3E;
    TIM3->CR1  |= TIM_CR1_CEN;
}

static void stm32pwm_stopCbk()
{
    TIM3->CCER &= ~TIM_CCER_CC3E;
    toneGen_unlockBeep();
}

static const struct PwmChannelCfg stm32pwm_cfg =
{
    &(TIM3->CCR3),
    stm32pwm_startCbk,
    stm32pwm_stopCbk
};

/*
 * Speaker: the amplifier follows the speaker path as in OpenRTX (powered
 * while a path to the speaker is open), the speaker mute line also follows
 * the volume knob: at its zero stop the DAC is off but the opening squelch
 * still gave an audible residue (DM-1701, 2026-11-11), so the speaker stays
 * muted there. The amplifier itself is left as before: with it switched off
 * at zero the background APRS stopped decoding (report of 2026-11-11).
 */
static volatile bool spkWanted = false;   /* a path to SINK_SPK is open      */
static volatile bool volMuted  = false;   /* knob at zero (MD-UV3x0, DM-1701) */
static bool          ampOn     = false;
static bool          spkOn     = false;
static pthread_mutex_t spkMtx  = PTHREAD_MUTEX_INITIALIZER;

static void spkApply(void)
{
    pthread_mutex_lock(&spkMtx);
    bool amp = spkWanted;
    bool spk = spkWanted && !volMuted;

    if(!spk && spkOn)
    {
        gpio_setPin(SPK_MUTE);
        spkOn = false;
    }
    if(amp != ampOn)
    {
        ampOn = amp;
        #ifndef PLATFORM_MD9600
        if(amp) gpio_setPin(AUDIO_AMP_EN);
        else    gpio_clearPin(AUDIO_AMP_EN);
        #endif
        // Anti-pop: unmute speaker after 10ms from amp. power on
        if(amp) sleepFor(0, 10);
    }
    if(spk && !spkOn)
    {
        gpio_clearPin(SPK_MUTE);
        spkOn = true;
    }
    pthread_mutex_unlock(&spkMtx);
}

#if defined(PLATFORM_MDUV3x0) || defined (PLATFORM_DM1701)
/* Last value written to the HR_C6000 DAC volume register, for the UI */
static uint8_t dacLastReg = 0;

/*
 * HR_C6000 input gain (register 0xE4, -12..+36 dB) used while receiving: the
 * bottom of the volume knob lowers it from the usual -3 dB down to -12 dB,
 * the DAC being already at its minimum there (0xA1, the first notch was
 * still too loud, 2026-11-11). It does not touch the ADC tap of the
 * decoders (AT1846S output). radio_UV3x0 applies it in RX and puts the
 * -3 dB back for the transmission (it is also the modulation input gain).
 */
static volatile int8_t rxInGain = -3;

/* DMR: register 0xE4 is also the gain of the codec input the HR_C6000 uses
 * to demodulate the 4FSK, the volume law must leave it alone (dmr_rx.c) */
extern "C" { volatile bool audio_holdInputGain = false; }

extern "C" int8_t audio_rxInputGain(void)
{
    return rxInGain;
}

extern "C" uint8_t audio_getDacReg(void)
{
    return dacLastReg;
}

/* HR_C6000 configuration registers, for the DMR test (protocols/DMR/ambe.c) */
extern "C" void audio_c6000Write(uint8_t reg, uint8_t val)
{
    C6000.writeCfgRegister(reg, val);
}

extern "C" uint8_t audio_c6000Read(uint8_t reg)
{
    return C6000.readCfgRegister(reg);
}

/*
 * Register 0x06 through its shadow (HR_Cx000.cpp): the bits in mask take
 * the value of val, the others keep what was last written. Never read back.
 */
extern "C" volatile uint8_t c6000_reg06;
static pthread_mutex_t reg06Mutex = PTHREAD_MUTEX_INITIALIZER;

extern "C" void c6000_write06(uint8_t val, uint8_t mask)
{
    pthread_mutex_lock(&reg06Mutex);
    uint8_t r = (uint8_t) ((c6000_reg06 & ~mask) | (val & mask));
    c6000_reg06 = r;
    C6000.writeCfgRegister(0x06, r);
    pthread_mutex_unlock(&reg06Mutex);
}

extern "C" uint8_t c6000_read06(void)
{
    return c6000_reg06;
}

/* page 1 (auxiliary) register */
extern "C" void audio_c6000WriteAux(uint8_t reg, uint8_t val)
{
    C6000.writeAuxRegister(reg, val);
}

/*
 * Full HR_C6000 initialisation, as the official DM-1701 firmware does it
 * when a digital channel is selected (0x080462BE -> 0x0804EC88): the FM mode
 * leaves registers the DMR setup does not rewrite (0x34 = 98 "FM band pass,
 * 25 kHz" instead of the init E0, page 1 0x50/0x51 after an FM TX...).
 * init() switches the DAC off (0xE2 = 0): back to the knob setting.
 */
extern "C" void audio_c6000DacRestore(void)
{
    /* codec on, LineIn1, LineOut2, I2S slave (fmMode, official idle C9):
     * without it the OpenMusic playback is silent (2026-11-12) */
    C6000.writeCfgRegister(0xE0, 0xC9);
    if(dacLastReg != 0) C6000.setDacVolumeRaw(dacLastReg);
    else                C6000.setDacGain(-33);
}

extern "C" void audio_c6000Reinit(void)
{
    C6000.init();
    audio_c6000DacRestore();
}

/* raw block: page command, first register, data */
extern "C" void audio_c6000Seq(const uint8_t *seq, uint32_t len)
{
    C6000.writeSequence(seq, len);
}

/* consecutive bytes of a register page (2 = DMR link control, 3 = vocoder) */
extern "C" void audio_c6000ReadBuf(uint8_t page, uint8_t reg, uint8_t *buf, uint32_t len)
{
    C6000.readBuf(static_cast< C6000_SpiOpModes >(page), reg, buf, len);
}

/* HR_C6000 DMR configuration of OpenRTX (HR_C6000_UV3x0.cpp) */
extern "C" void audio_c6000DmrMode(void)
{
    C6000.dmrMode();
}

/* register 0xE4 input (microphone) gain, -12 .. +36 dB */
extern "C" void audio_c6000InputGain(int8_t dB)
{
    C6000.setInputGain(dB);
}

static void *audio_thread(void *arg)
{
    (void) arg;

    static uint8_t oldVolume = 0xFF;
    unsigned long long now = getTick();

    Cx000dac_init(&C6000);

    while(state.devStatus != SHUTDOWN)
    {
        Cx000dac_task();


        // Test mode: the raw register value replaces the knob law
        static uint8_t oldTest = 0;
        uint8_t test = state.settings.dac_test;
        if(test != oldTest)
        {
            oldTest   = test;
            oldVolume = 0xFF;           // re-apply the knob when leaving the test
            if(test != 0)
            {
                C6000.setDacVolumeRaw(test);
                dacLastReg = test;
            }
        }

        if((test == 0) && (state.volume != oldVolume))
        {
            /*
             * HR_C6000 register 0x37 volume, mapped by ear on the radio
             * (2026-11-11): the level comes in steps of 32 values. 0x81..0x9F
             * ends far louder than 0xA0 starts, 0xBF -> 0xC0 is continuous,
             * and the top step 0xE0..0xFF starts below 0xDF: skipping 4 then
             * 8 of its values still left a drop. The knob therefore runs
             * 0xA1..0xDF only, the range heard rising without a drop. The
             * overall level is set upstream by the AT1846S RX gain (settings
             * "Gain RX").
             *
             * The knob reads ~5 at its stop, with a few counts of noise: the
             * DAC is switched off below DAC_OFF and back on above DAC_ON, so
             * that the zero position is silent and does not toggle.
             */
            const uint8_t DAC_OFF = 10;
            const uint8_t DAC_ON  = 16;
            static bool dacOn = true;

            if(dacOn && (state.volume <= DAC_OFF))      dacOn = false;
            else if(!dacOn && (state.volume >= DAC_ON)) dacOn = true;

            // knob at zero: the speaker amplifier stays off as well
            if(volMuted != !dacOn)
            {
                volMuted = !dacOn;
                spkApply();
            }

            if(!dacOn)
            {
                C6000.setDacGain(-33);           // below -32: DAC output off
                dacLastReg = 0x00;
            }
            else
            {
                /* first LOW counts of the knob: DAC at its minimum, input
                 * gain -12, -9, -6, -3 dB; then the DAC 0xA1 .. 0xDF */
                const int32_t LOW = 24;
                const int32_t TOP = 0xDF - 0xA1;              // 62 steps above 0xA1
                int32_t v    = (int32_t) state.volume - DAC_ON;
                if(v < 0) v = 0;
                int8_t  ig  = -3;
                uint8_t reg = 0xA1;
                if(v < LOW)
                {
                    ig = (int8_t) (-12 + 3 * (v / (LOW / 4)));
                    if(ig > -3) ig = -3;
                }
                else
                {
                    int32_t idx = ((v - LOW) * TOP) / (255 - DAC_ON - LOW);
                    if(idx > TOP) idx = TOP;
                    reg = (uint8_t) (0xA1 + idx);             // 0xA1 .. 0xDF
                }
                C6000.setDacVolumeRaw(reg);
                dacLastReg = reg;
                if(ig != rxInGain)
                {
                    rxInGain = ig;
                    if((radio_getStatus() != TX) && !audio_holdInputGain)
                        C6000.setInputGain(ig);
                }
            }

            oldVolume = state.volume;
        }

        now += 4;
        sleepUntil(now);
    }

    Cx000dac_terminate();

    return NULL;
}
#endif

const struct audioDevice outputDevices[] =
{
    {NULL,                    NULL,          0, SINK_MCU},
    #if defined(PLATFORM_MDUV3x0) || defined (PLATFORM_DM1701)
    {&Cx000_dac_audio_driver, NULL,          0, SINK_SPK},
    #else
    {&stm32_pwm_audio_driver, &stm32pwm_cfg, 0, SINK_SPK},
    #endif
    {&stm32_pwm_audio_driver, &stm32pwm_cfg, 0, SINK_RTX},
};

const struct audioDevice inputDevices[] =
{
    {NULL,                    0,                 0,              SOURCE_MCU},
    {&stm32_adc_audio_driver, (const void *) 13, STM32_ADC_ADC2, SOURCE_RTX},
    {&stm32_adc_audio_driver, (const void *) 3,  STM32_ADC_ADC2, SOURCE_MIC},
};

void audio_init()
{
    gpio_setMode(AIN_MIC,  ANALOG);
    gpio_setMode(SPK_MUTE, OUTPUT);
    #ifndef PLATFORM_MD9600
    gpio_setMode(AIN_RTX,      ANALOG);
    gpio_setMode(AUDIO_AMP_EN, OUTPUT);
    #ifndef MDx_ENABLE_SWD
    gpio_setMode(MIC_PWR,      OUTPUT);
    #endif
    #endif

    gpio_setMode(BEEP_OUT, INPUT);

    gpio_setPin(SPK_MUTE);          // Speaker muted
    #ifndef PLATFORM_MD9600
    gpio_clearPin(AUDIO_AMP_EN);    // Audio PA off
    #ifndef MDx_ENABLE_SWD
    gpio_clearPin(MIC_PWR);         // Mic preamp. off
    #endif
    #endif

    stm32pwm_init();
    stm32adc_init(STM32_ADC_ADC2);

    #if defined(PLATFORM_MDUV3x0) || defined (PLATFORM_DM1701)
    gpio_setMode(DMR_CLK,  OUTPUT);
    gpio_setMode(DMR_MOSI, OUTPUT);
    gpio_setMode(DMR_MISO, INPUT);
    spi_init((const struct spiDevice *) &c6000_spi);
    C6000.init();

    pthread_attr_t attr;
    pthread_t      thread;
    struct sched_param param;

    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, AUDIO_THREAD_STKSIZE);

    param.sched_priority = THREAD_PRIO_RT;
    pthread_attr_setschedparam(&attr, &param);
    pthread_create(&thread, &attr, audio_thread, NULL);
    #endif
}

void audio_terminate()
{
    gpio_setPin(SPK_MUTE);          // Speaker muted
    #ifndef PLATFORM_MD9600
    gpio_clearPin(AUDIO_AMP_EN);    // Audio PA off
    #ifndef MDx_ENABLE_SWD
    gpio_clearPin(MIC_PWR);         // Mic preamp. off
    #endif
    #endif

    stm32pwm_terminate();
    stm32adc_terminate();
}

void audio_connect(const enum AudioSource source, const enum AudioSink sink)
{
    uint32_t path = PATH(source, sink);

    switch(path)
    {
        case PATH(SOURCE_MIC, SINK_SPK):
        case PATH(SOURCE_MIC, SINK_RTX):
        case PATH(SOURCE_MIC, SINK_MCU):
            #if !defined(PLATFORM_MD9600) && !defined(MDx_ENABLE_SWD)
            gpio_setPin(MIC_PWR);
            #endif
            break;

        case PATH(SOURCE_RTX, SINK_SPK):
            radio_enableAfOutput();
            break;

        // MD-UV380 uses HR_C6000 for MCU->SPK audio output. Switching between
        // incoming FM audio and DAC output is done automatically inside the IC.
        #if !defined(PLATFORM_MDUV3x0) && !defined(PLATFORM_DM1701)
        case PATH(SOURCE_MCU, SINK_SPK):
        #endif
        case PATH(SOURCE_MCU, SINK_RTX):
            gpio_setMode(BEEP_OUT, ALTERNATE | ALTERNATE_FUNC(2));
            break;

        default:
            break;
    }

    if(sink == SINK_SPK)
    {
        spkWanted = true;
        spkApply();
    }
}

void audio_disconnect(const enum AudioSource source, const enum AudioSink sink)
{
    uint32_t path = PATH(source, sink);

    if(sink == SINK_SPK)
    {
        spkWanted = false;
        spkApply();
    }

    switch(path)
    {
        case PATH(SOURCE_MIC, SINK_SPK):
        case PATH(SOURCE_MIC, SINK_RTX):
        case PATH(SOURCE_MIC, SINK_MCU):
            #if !defined(PLATFORM_MD9600) && !defined(MDx_ENABLE_SWD)
            gpio_clearPin(MIC_PWR);
            #endif
            break;

        case PATH(SOURCE_RTX, SINK_SPK):
            radio_disableAfOutput();
            break;

        #if !defined(PLATFORM_MDUV3x0) && !defined(PLATFORM_DM1701)
        case PATH(SOURCE_MCU, SINK_SPK):
        #endif
        case PATH(SOURCE_MCU, SINK_RTX):
            gpio_setMode(BEEP_OUT, INPUT);  // Set output to Hi-Z
            break;

        default:
            break;
    }
}

bool audio_checkPathCompatibility(const enum AudioSource p1Source,
                                  const enum AudioSink   p1Sink,
                                  const enum AudioSource p2Source,
                                  const enum AudioSink   p2Sink)

{
    uint8_t p1Index = (p1Source * 3) + p1Sink;
    uint8_t p2Index = (p2Source * 3) + p2Sink;

    return pathCompatibilityMatrix[p1Index][p2Index] == 1;
}
