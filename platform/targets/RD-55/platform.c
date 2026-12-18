/***************************************************************************
 *   Baofeng RD-55 Pro platform support.                                   *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include "drivers/BT/bt_RD55.h"
#include <interfaces/audio.h>
#include <interfaces/platform.h>
#include <interfaces/nvmem.h>
#include <peripherals/gpio.h>
#include <hwconfig.h>
#include <pthread.h>

static pthread_mutex_t adcMutex = PTHREAD_MUTEX_INITIALIZER;

static hwInfo_t hwInfo =
{
    .vhf_maxFreq = 174,
    .vhf_minFreq = 108,    /* air band in AM; under the 136-174 front filter
                            * the sensitivity drops but stays usable */
    .vhf_band    = 1,
    .uhf_maxFreq = 480,
    .uhf_minFreq = 400,
    .uhf_band    = 1,
    .hw_version  = 0,
    .flags       = 0,
    .name        = "RD-55"
};

/* One blocking conversion of the given ADC1 channel, 12 bit. */
static uint16_t adcRead(uint8_t channel)
{
    pthread_mutex_lock(&adcMutex);
    ADC1->SQR3 = channel;
    ADC1->CR2  = 1;                     /* ADON already set: start */
    while((ADC1->SR & 2) == 0) ;
    uint16_t value = ADC1->DR & 0xFFF;
    pthread_mutex_unlock(&adcMutex);

    return value;
}

void platform_init()
{
    /*
     * Output levels of the stock firmware at power-up (function 0x080194B4),
     * except the external flash chip select, kept inactive.
     */
    gpio_setPin(FLASH_CS);
    gpio_setMode(FLASH_CS, OUTPUT);
    gpio_clearPin(TORCH_LED);
    gpio_setMode(TORCH_LED, OUTPUT);
    gpio_clearPin(AUDIO_SPK_EN);
    gpio_setMode(AUDIO_SPK_EN, OUTPUT);
    gpio_clearPin(AUDIO_FILTER);
    gpio_setMode(AUDIO_FILTER, OUTPUT);
    /* PB1: driven high by the stock firmware (port B output latch 0x1002)
     * and by the bench firmware, with which the audio on PB0 sat at mid
     * scale; function not identified */
    gpio_setPin(GPIOB, 1);
    gpio_setMode(GPIOB, 1, OUTPUT);
    gpio_clearPin(GPS_PWR);
    gpio_setMode(GPS_PWR, OUTPUT);
    gpio_clearPin(BT_PWR);
    gpio_setMode(BT_PWR, OUTPUT);
    gpio_clearPin(FM_RADIO_EN);
    gpio_setMode(FM_RADIO_EN, OUTPUT);

    gpio_setMode(PTT_SW, INPUT_PULL_UP);

    gpio_setMode(AIN_VBAT, ANALOG);
    gpio_setMode(AIN_VOLUME, ANALOG);
    gpio_setMode(AIN_RX_AUDIO, ANALOG);
    gpio_setMode(AIN_RX_AUDIO2, ANALOG);

    /* ADC1: single conversions on demand */
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    ADC1->SMPR1 = 0x00FFFFFF;           /* longest sampling time */
    ADC1->SMPR2 = 0x3FFFFFFF;
    ADC1->CR2   = 1;
    for(volatile int i = 0; i < 20000; i++) ;
    ADC1->CR2   = 1 | (1 << 3);         /* reset calibration */
    while(ADC1->CR2 & (1 << 3)) ;
    ADC1->CR2   = 1 | (1 << 2);         /* calibrate */
    while(ADC1->CR2 & (1 << 2)) ;

    nvm_init();
    audio_init();                       /* received audio input stream */
}

void platform_terminate()
{
    audio_terminate();
    gpio_clearPin(AUDIO_SPK_EN);
}

uint16_t platform_getVbat()
{
    /*
     * Battery voltage through a resistor divider. The ratio is not known
     * yet: this factor gives 8.4 V for the 2128 counts read on a charged
     * battery and has to be calibrated against a voltmeter.
     */
    uint32_t mv = (adcRead(ADC_VBAT_CH) * 3950u) / 1000u;
    return (uint16_t) mv;
}

uint8_t platform_getMicLevel()
{
    return 0;
}

uint8_t platform_getVolumeLevel()
{
    /* The potentiometer acts on the audio directly; this is only a reading.
     * It spans half of the ADC range (0..128 on 8 bits, measured by the user):
     * doubled to give the usual 0..255. */
    uint16_t v = adcRead(ADC_VOL_CH) >> 3;
    return (v > 255) ? 255 : (uint8_t) v;
}

int8_t platform_getChSelector()
{
    return 0;
}

bool platform_getPttStatus()
{
    // the Bluetooth probe uses this line as the serial input of the K plug
    if(rd55bt_probeBaud() != 0) return false;
    return (gpio_readPin(PTT_SW) == 0) ? true : false;
}

bool platform_pwrButtonStatus()
{
    /* Power is cut by the volume knob switch. */
    return true;
}

/* Both LEDs are driven by outputs of the FD6818: see radio_RD55.c */
void radio_setLed(const bool red, const bool on);

void platform_ledOn(led_t led)
{
    if(led == RED)   radio_setLed(true, true);
    if(led == GREEN) radio_setLed(false, true);
}

void platform_ledOff(led_t led)
{
    if(led == RED)   radio_setLed(true, false);
    if(led == GREEN) radio_setLed(false, false);
}

void platform_beepStart(uint16_t freq)
{
    (void) freq;
}

void platform_beepStop()
{

}

const hwInfo_t *platform_getHwInfo()
{
    return &hwInfo;
}

const struct gpsDevice *rd55gps_init(void);

const struct gpsDevice *platform_initGps()
{
    return rd55gps_init();
}

/*
 * One line on the K plug console, polled without masking the interrupts
 * (the audio sampling goes on). Used by the ISM FSK field capture
 * ("Gain dec" at 0): the FSKDUMP / FD burst traces, read back on the PC
 * to tune the slicer on real sensors.
 */
void rd55_consoleLine(const char *line)
{
    for(const char *p = line; *p != '\0'; p++)
    {
        while((USART1->SR & (1 << 7)) == 0) ;
        USART1->DR = (uint8_t) *p;
    }
    const char crlf[2] = {'\r', '\n'};
    for(uint8_t i = 0; i < 2; i++)
    {
        while((USART1->SR & (1 << 7)) == 0) ;
        USART1->DR = (uint8_t) crlf[i];
    }
}

#ifdef RD55_TRACE
/*
 * Debug trace on the K plug: a letter and hexadecimal values. Polled without
 * masking the interrupts, the audio sampling goes on.
 */
void rd55_trace(char tag, const uint16_t *v, uint8_t n)
{
    static const char hex[] = "0123456789abcdef";
    char line[48];
    uint8_t k = 0;

    line[k++] = tag;
    for(uint8_t i = 0; (i < n) && (k < 44); i++)
    {
        line[k++] = ' ';
        line[k++] = hex[(v[i] >> 12) & 15];
        line[k++] = hex[(v[i] >> 8) & 15];
        line[k++] = hex[(v[i] >> 4) & 15];
        line[k++] = hex[v[i] & 15];
    }
    line[k++] = '\r';
    line[k++] = '\n';

    for(uint8_t i = 0; i < k; i++)
    {
        while((USART1->SR & (1 << 7)) == 0) ;
        USART1->DR = line[i];
    }
}
#endif

#ifdef RD55_TRACE
uint16_t rd55_adc1(uint8_t channel)
{
    return adcRead(channel);
}
#endif
