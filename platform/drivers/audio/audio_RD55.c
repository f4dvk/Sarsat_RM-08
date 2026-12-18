/*
 * Audio path driver for the Baofeng RD-55 Pro.
 *
 * The received audio goes from the FD6818 straight to the speaker amplifier
 * through the volume potentiometer: the only path to switch is RTX -> SPK.
 * The decoders read the same audio on ADC channel 8, see adc_stream_RD55.cpp.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "interfaces/audio.h"
#include "interfaces/radio.h"
#include "hwconfig.h"

#define PATH(x,y) ((x << 4) | y)

/*
 * The decoder input taps the received audio ahead of the speaker amplifier:
 * RTX -> SPK and RTX -> MCU run together.
 */
static const uint8_t pathCompatibilityMatrix[9][9] =
{
    // MIC-SPK MIC-RTX MIC-MCU RTX-SPK RTX-RTX RTX-MCU MCU-SPK MCU-RTX MCU-MCU
    {    0   ,   0   ,   0   ,   1   ,   0   ,   1   ,   1   ,   0   ,   1   },  // MIC-RTX
    {    0   ,   0   ,   0   ,   0   ,   1   ,   1   ,   0   ,   1   ,   1   },  // MIC-SPK
    {    0   ,   0   ,   0   ,   1   ,   1   ,   0   ,   1   ,   1   ,   0   },  // MIC-MCU
    {    0   ,   1   ,   1   ,   0   ,   0   ,   1   ,   0   ,   1   ,   1   },  // RTX-SPK
    {    1   ,   0   ,   1   ,   0   ,   0   ,   0   ,   1   ,   0   ,   1   },  // RTX-RTX
    {    1   ,   1   ,   0   ,   1   ,   0   ,   0   ,   1   ,   1   ,   0   },  // RTX-MCU
    {    0   ,   1   ,   1   ,   0   ,   1   ,   1   ,   0   ,   0   ,   0   },  // MCU-SPK
    {    1   ,   0   ,   1   ,   1   ,   0   ,   1   ,   0   ,   0   ,   0   },  // MCU-RTX
    {    1   ,   1   ,   0   ,   1   ,   1   ,   0   ,   0   ,   0   ,   0   }   // MCU-MCU
};

/* Transmit audio from the MCU: DAC channel 1 on PA4 (dac_stream_RD55.cpp) */
extern const struct audioDriver rd55_dac_audio_driver;
void rd55dac_init(void);
void rd55dac_terminate(void);

const struct audioDevice outputDevices[] =
{
    {NULL, 0, 0, SINK_MCU},
    {&rd55_dac_audio_driver, 0, 0, SINK_RTX},
    {NULL, 0, 0, SINK_SPK},
};

/* Received audio: FD6818 output on PB0, ADC channel 8 (adc_stream_RD55.cpp) */
extern const struct audioDriver rd55_adc_audio_driver;
void rd55adc_init(void);
void rd55adc_terminate(void);

const struct audioDevice inputDevices[] =
{
    {NULL,                   0,                0, SOURCE_MCU},
    {&rd55_adc_audio_driver, (const void *) 8, 0, SOURCE_RTX},
    {NULL,                   0,                0, SOURCE_MIC},
};

void audio_init()
{
    rd55adc_init();
    rd55dac_init();
}

void audio_terminate()
{
    rd55adc_terminate();
    rd55dac_terminate();
    radio_disableAfOutput();
}

void audio_connect(const enum AudioSource source, const enum AudioSink sink)
{
    // radio_enableAfOutput() also switches the speaker amplifier on
    if(PATH(source, sink) == PATH(SOURCE_RTX, SINK_SPK))
        radio_enableAfOutput();
}

void audio_disconnect(const enum AudioSource source, const enum AudioSink sink)
{
    if(PATH(source, sink) == PATH(SOURCE_RTX, SINK_SPK))
        radio_disableAfOutput();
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
