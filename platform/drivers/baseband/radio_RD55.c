/***************************************************************************
 *   Radio driver for the Baofeng RD-55 Pro: FD6818 transceiver.           *
 *                                                                         *
 *   The FD6818 answers to the BK4819 register set (it reads 0x4819 from   *
 *   register 0) but sits on a bit-banged I2C bus, address 0x71, instead   *
 *   of the BK4819 three-wire bus. Register values come from the stock     *
 *   firmware 2.0.9 (init 0x0800B270, receive 0x0800AFE4).                 *
 *                                                                         *
 *   RF switching and LEDs go through the chip's own outputs, register     *
 *   0x33: 0x08 receive chain below 400 MHz, 0x10 receive chain above,     *
 *   0x04 red LED, 0x02 green LED, 0x40 and 0x20 the transmit chains.      *
 *                                                                         *
 *   Transmission follows the PTT routine of the stock firmware (around    *
 *   0x080175D4): transmit chain output, frequency, deviation, register    *
 *   0x30, then the PA bias (register 0x36) and at last the PA supply      *
 *   (PA1). Deviation, microphone gain and PA bias come from the factory   *
 *   calibration in the external flash, which is only read.                *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include <interfaces/radio.h>
#include <interfaces/delays.h>
#include <peripherals/gpio.h>
#include <hwconfig.h>
#include <pthread.h>
#include "drivers/NVM/nvmem_RD55.h"
#include "core/settings.h"
#include "core/dcs.h"
#include "rtx/decoders.h"

#define GPIO_RX_LOW   0x08
#define GPIO_RX_HIGH  0x10
#define GPIO_LED_RED  0x04
#define GPIO_LED_GRN  0x02
#define GPIO_TX_LOW   0x40      // transmit chain 136-390 MHz
#define GPIO_TX_HIGH  0x20      // transmit chain 400-520 MHz
/*
 * Output 6: high in the stock firmware at all times except while the MCU
 * plays audio through its DAC (beeps, voice, AFSK), where it is low together
 * with PB1. Taken as the microphone side of the audio switch: set for a
 * microphone transmission.
 */
#define GPIO_MIC      0x01

/*
 * Highest power level allowed, 0 low, 1 medium, 2 high (channel power 1 W,
 * 2.5 W, 5 W: the three positions of the Power setting).
 */
#define RD55_TX_MAX_LEVEL 2

static const rtxStatus_t *config;
static enum opstatus      radioStatus = OFF;
static uint16_t           gpioOut     = 0;      // copy of register 0x33
static bool               ready       = false;
static enum opmode        opMode      = OPMODE_FM;
static uint16_t           gainIdle    = 0x03BE; // front-end gain (reg 0x13) left by the stock init
static uint16_t           fmReg3D     = 0;      // 0x3D and 0x73 as the init left them,
static uint16_t           fmReg73     = 0;      // restored outside AM
static pthread_mutex_t    busMutex    = PTHREAD_MUTEX_INITIALIZER;

/*
 * Bit-banged I2C. The data line is switched between push-pull output and
 * input with pull-up, as the stock firmware does.
 */
static inline void i2cDelay() { delayUs(2); }
static inline void scl(bool v) { if(v) gpio_setPin(RADIO_SCL); else gpio_clearPin(RADIO_SCL); i2cDelay(); }
static inline void sda(bool v) { if(v) gpio_setPin(RADIO_SDA); else gpio_clearPin(RADIO_SDA); i2cDelay(); }
static inline void sdaOut()    { gpio_setMode(RADIO_SDA, OUTPUT); }
static inline void sdaIn()     { gpio_setMode(RADIO_SDA, INPUT_PULL_UP); i2cDelay(); }

static void i2cStart() { sda(true); sdaOut(); scl(true); sda(false); scl(false); }
static void i2cStop()  { sda(false); sdaOut(); scl(true); sda(true); }

static bool i2cWrite(uint8_t byte)
{
    sdaOut();
    for(uint8_t i = 0; i < 8; i++)
    {
        sda((byte & 0x80) != 0);
        scl(true);
        scl(false);
        byte <<= 1;
    }

    sdaIn();
    scl(true);
    bool ack = (gpio_readPin(RADIO_SDA) == 0);
    scl(false);
    return ack;
}

static uint8_t i2cRead(bool ack)
{
    uint8_t value = 0;

    sdaIn();
    for(uint8_t i = 0; i < 8; i++)
    {
        scl(true);
        value = (value << 1) | gpio_readPin(RADIO_SDA);
        scl(false);
    }

    sda(!ack);
    sdaOut();
    scl(true);
    scl(false);
    return value;
}

static void writeReg(uint8_t reg, uint16_t value)
{
    pthread_mutex_lock(&busMutex);
    i2cStart();
    i2cWrite(0xE2);
    i2cWrite(reg);
    i2cWrite(value >> 8);
    i2cWrite(value & 0xFF);
    i2cStop();
    pthread_mutex_unlock(&busMutex);
}

static uint16_t readReg(uint8_t reg)
{
    pthread_mutex_lock(&busMutex);
    i2cStart();
    i2cWrite(0xE2);
    i2cWrite(reg);
    sda(true); sdaOut(); scl(true); sda(false); scl(false);   // repeated start
    i2cWrite(0xE3);
    uint16_t value = i2cRead(true) << 8;
    value |= i2cRead(false);
    i2cStop();
    pthread_mutex_unlock(&busMutex);

    return value;
}

static void setSubAudio(uint16_t tone, uint8_t dcs, bool narrow);
static uint8_t subMode = 0;         // 0 none, 1 CTCSS, 2 DCS normal, 3 DCS inverted

/* Reference crystal error, in 0.1 ppm, applied to every frequency. */
static freq_t calFreq(freq_t f)
{
    int64_t d = ((int64_t) f * config->freqCal) / 10000000;
    return (freq_t) ((int64_t) f + d);
}

static void setFrequency(freq_t freq)
{
    uint32_t f = calFreq(freq) / 10;        // register unit: 10 Hz
    writeReg(0x39, f >> 16);
    writeReg(0x38, f & 0xFFFF);
}

void radio_setLed(const bool red, const bool on)
{
    if(!ready) return;

    uint16_t bit = red ? GPIO_LED_RED : GPIO_LED_GRN;
    uint16_t out = on ? (gpioOut | bit) : (gpioOut & ~bit);
    if(out == gpioOut) return;

    gpioOut = out;
    writeReg(0x33, gpioOut);
}

void radio_init(const rtxStatus_t *rtxState)
{
    static const uint16_t initSeq[][2] =
    {
        {0x00, 0x8000}, {0x00, 0x0000}, {0x37, 0x1D00}, {0x33, 0x0000},
        {0x34, 0x0000}, {0x35, 0x0000}, {0x7D, 0xE950}, {0x48, 0xB3B4},
        {0x1E, 0x4C58}, {0x1F, 0xA656}, {0x3E, 0xA037}, {0x3F, 0x07FE},
        {0x2A, 0x4F18}, {0x28, 0x6B00}, {0x53, 0xE678}, {0x2C, 0x5705},
        {0x4B, 0x7102}, {0x40, 0x34C0}, {0x77, 0x88EF}, {0x4E, 0x6F15},
        {0x4F, 0x3F3E}, {0x25, 0xC1BA}, {0x26, 0x13A0},
    };

    config = rtxState;

    gpio_clearPin(PA_SUPPLY);
    gpio_setMode(PA_SUPPLY, OUTPUT);

    gpio_setPin(RADIO_SCL);
    gpio_setMode(RADIO_SCL, OUTPUT);
    gpio_setPin(RADIO_SDA);
    gpio_setMode(RADIO_SDA, OUTPUT);

    writeReg(0x37, 0x0001);
    delayMs(400);
    for(size_t i = 0; i < sizeof(initSeq) / sizeof(initSeq[0]); i++)
        writeReg(initSeq[i][0], initSeq[i][1]);

    /*
     * Audio output gain: the stock value (0xB3B4) suits the speaker but
     * leaves only a few bits on the ADC input used by the decoders.
     */
    writeReg(0x48, 0xB3BA);
    writeReg(0x47, 0x6042);                 // audio output muted

    gpioOut     = 0;
    radioStatus = OFF;
    ready       = (readReg(0x00) == 0x4819);

    /*
     * Front-end gain (LNA and PGA), register 0x13: the init sequence leaves
     * the chip's own value, remembered here so that the ISM scan can push
     * the gain to the maximum above 630 MHz (the UHF band filter ends at
     * 520 MHz, every dB counts at 868) and put it back below.
     */
    if(ready)
    {
        gainIdle = readReg(0x13);
        fmReg3D  = readReg(0x3D);
        fmReg73  = readReg(0x73);
    }
}

void radio_terminate()
{
    radio_disableRtx();
    radio_disableAfOutput();
    ready = false;
}

/*
 * AM fix, the genuine algorithm of the UV-K5 firmwares (OneOfEleven's
 * am_fix, carried by egzumer then F4HWN, validated on the C62 -- same chip
 * family): in AM the automatic AGC hunts audibly between its gain steps
 * and the demodulator distorts on strong signals. The AGC is frozen
 * (register 0x7E) and the front-end gain (register 0x13) follows the
 * signal instead, through a fine table -- fast attack towards 8 dB of
 * headroom, 6 dB hysteresis and a ~300 ms hold before the gain creeps
 * back up. The RSSI reading is compensated by the gain offset in use.
 */
static const struct { uint16_t reg; int8_t dB; } amFixGain[] = {
    {0x03BE,  -7},                                  /* original setting */
    {0x0000, -93}, {0x0008, -91}, {0x0010, -88}, {0x0001, -87},
    {0x0009, -85}, {0x0011, -82}, {0x0002, -81}, {0x000A, -79},
    {0x0012, -76}, {0x0003, -75}, {0x000B, -73}, {0x0013, -70},
    {0x0004, -69}, {0x000C, -67}, {0x000D, -64}, {0x001C, -61},
    {0x001D, -58}, {0x001E, -55}, {0x001F, -52}, {0x003E, -50},
    {0x003F, -47}, {0x005E, -45}, {0x005F, -42}, {0x007E, -40},
    {0x007F, -37}, {0x009F, -34}, {0x00BF, -32}, {0x00DF, -30},
    {0x00FF, -28}, {0x01DF, -26}, {0x01FF, -24}, {0x02BF, -23},
    {0x02DF, -21}, {0x02FF, -19}, {0x035E, -17}, {0x035F, -14},
    {0x037E, -12}, {0x037F,  -9}, {0x038F,  -6}, {0x03BF,  -4},
    {0x03DF,  -2}, {0x03FF,   0},
};
#define AMFIX_N ((uint8_t)(sizeof(amFixGain) / sizeof(amFixGain[0])))

/* -89 dBm: any higher and the AM demodulator starts to clip (egzumer),
 * in the chip's raw half-dB units */
#define AMFIX_DESIRED_RSSI ((int16_t)((-89 + 160) * 2))

static uint8_t amFixIdx      = 0;
static int16_t amFixPrevRssi = 0;
static long long amFixHoldEnd = 0;  /* no gain increase before this tick, ms */
#define AMFIX_HOLD_MS 300            /* the UV-K5 hold (30 x 10 ms), in time: the
                                     * tick runs at 33 Hz in FM, 20 Hz in a decoder */

static void amFixReset(void)
{
    if(amFixIdx != 0) writeReg(0x13, amFixGain[0].reg);
    amFixIdx      = 0;
    amFixPrevRssi = 0;
    amFixHoldEnd  = 0;
}

/* RSSI display compensation: gain taken out comes back in the reading */
static int16_t amFixGainDiff(void)
{
    return (int16_t)(amFixGain[0].dB - amFixGain[amFixIdx].dB);
}

/* One regulation tick, called from the rtx thread (radio_getRssi, ~33 Hz)
 * so the bus accesses stay serialised with the rest of the driver. */
static void amFixStep(void)
{
    int16_t raw  = (int16_t)(readReg(0x67) & 0x01FF);
    int16_t rssi = (amFixPrevRssi > 0) ? (int16_t)((amFixPrevRssi + raw) / 2)
                                       : raw;
    amFixPrevRssi = raw;

    long long now = getTick();

    int16_t diff_dB = (int16_t)((rssi - AMFIX_DESIRED_RSSI) / 2);

    if(diff_dB > 0)                   /* decrease gain */
    {
        unsigned int index = amFixIdx;
        if(diff_dB >= 10)
        {
            /* jump straight to a setting 8 dB short of the target */
            int16_t desired = (int16_t)(amFixGain[index].dB - diff_dB + 8);
            while(index > 1)
                if(amFixGain[--index].dB <= desired) break;
        }
        else if(index > 1) index--;   /* slow step-by-step reduction */
        if(index < 1) index = 1;
        if(amFixIdx != index)
        {
            amFixIdx  = (uint8_t) index;
            amFixHoldEnd = now + AMFIX_HOLD_MS;
        }
    }

    if(diff_dB >= -6) amFixHoldEnd = now + AMFIX_HOLD_MS; /* 6 dB hysteresis */

    if(now >= amFixHoldEnd)                /* free to creep the gain back up */
    {
        unsigned int index = amFixIdx + 1u;
        if(index > (AMFIX_N - 1u)) index = AMFIX_N - 1u;
        amFixIdx = (uint8_t) index;
    }

    writeReg(0x13, amFixGain[amFixIdx].reg);
}

/*
 * The direct-FSK decoders take the raw discriminator output: register 0x47 AF
 * select 9 = BYP, the undemodulated discriminator line, flatter and more
 * sensitive than the FM-demod path (AF select 1). ISM/Sonde/Marine for their
 * wide, fast modulation (the M10/M20 sonde runs at 9615 Bd, well past the FM
 * audio path's response); POCSAG too -- a classic discriminator-fed NRZ mode
 * whose long symbol runs need the flat low-frequency response. Sarsat, APRS
 * and SSTV keep AF = 1. (F4HWN's sondem10 uses the same BYP select; the
 * FD6818 is a BK4819 clone, confirm on air.)
 */
static bool decoderRawDiscri(void)
{
    return (opMode == OPMODE_DECODER) &&
           ((config->decoder == DEC_ISM) || (config->decoder == DEC_SONDE) ||
            (config->decoder == DEC_MARINE) || (config->decoder == DEC_POCSAG));
}

/* an AM channel, or the ACARS decoder (air band datalink, AM) */
static bool amRx(void)
{
    return ((opMode == OPMODE_FM) && (config->fmAm != 0)) ||
           ((opMode == OPMODE_DECODER) && (config->decoder == DEC_ACARS));
}

/*
 * AM reception, with the recipe of the UV-K5 Sarsat firmware (KD8CEC base,
 * BK4819: RADIO_SetModulation / SetFilterBandwidth with the AM fix), as on
 * the C62, on top of the AF type AM and the AM fix:
 * - IF filter (0x43) 3.75 kHz, x2 in wide, the same with weak signals (the
 *   FM values narrow it to 1.7 kHz, 3.4 kHz wide, when the signal is weak);
 * - AFC off (0x73 bit 4), 0x3D = 0x2AAB;
 * - the AF DAC gain (0x48 bits 3:0, ~2 dB per step) raised by Service ->
 *   GainAM (config->amBoost): the AM detector comes out ~20 dB under the FM
 *   demodulator (C62, 2026-11-30).
 * The FM de-emphasis stays off (0x2B 0x0100).
 */
#define AM_IF_WIDE   0x49A8
#define AM_IF_NARROW 0x4808
#define AM_REG3D     0x2AAB

/*
 * IF filter, register 0x43, with the two values of the stock firmware
 * (0x0800A398): 0x3028 wide, 0x4048 narrow. The decoder modes always get the
 * wide filter, as on the other targets. AM: see above.
 */
static void setBandwidth()
{
    bool narrow = (opMode == OPMODE_FM) && (config->bandwidth == BW_12_5);
    bool am = amRx();
    if(am) writeReg(0x43, narrow ? AM_IF_NARROW : AM_IF_WIDE);
    else   writeReg(0x43, narrow ? 0x4048 : 0x3028);
    writeReg(0x3D, am ? AM_REG3D : fmReg3D);
    writeReg(0x73, am ? (uint16_t) (fmReg73 | (1u << 4)) : fmReg73);

    /*
     * RX audio filters, register 0x2B (BK4819): bit 10 disables the 300 Hz
     * high-pass, bit 9 the 3 kHz low-pass, bit 8 the de-emphasis. The
     * decoders and the "DISC" channels get the discriminator audio: no
     * high-pass and no de-emphasis (the 400 bps bi-phase beacon and the FSK
     * modes need the low frequencies); the low-pass stays, it is the
     * anti-alias filter of the ADC tap, as on the AT1846S targets.
     *
     * ISM, Sonde and Marine: the low-pass goes too (0x0700) — the ISM FSK
     * slicer reads the hiss above 5 kHz, and the M10/M20 sondes (9600 Bd)
     * and AIS (9600 Bd) modulate well past 3 kHz; the capture runs at
     * 48 kHz so nothing aliases. The other decoders keep 0x0500, validated
     * on this radio (Sarsat, APRS, SSTV, POCSAG). ACARS: 0x0300, the 300 Hz
     * high-pass takes the carrier DC off the AM detector output, the MSK
     * tones (1200 / 2400 Hz, sidebands to ~3.6 kHz) keep their top.
     */
    uint16_t r2b = 0x0000;
    if(opMode == OPMODE_DECODER)
        r2b = ((config->decoder == DEC_ISM) || (config->decoder == DEC_SONDE) ||
               (config->decoder == DEC_MARINE)) ? 0x0700 :
              (config->decoder == DEC_ACARS) ? 0x0300 : 0x0500;
    else if((opMode == OPMODE_FM) && (config->fmDiscri != 0))
        r2b = 0x0500;
    else if(am)
        r2b = 0x0100;                /* no FM de-emphasis, the 300 Hz stays */
    writeReg(0x2B, r2b);

    /* AGC, register 0x7E: in AM the automatic AGC is frozen (bit 15, fix
     * index 3 = register 0x13) and the AM fix regulates the gain itself;
     * everything else returns to the automatic AGC. */
    uint16_t r7e = readReg(0x7E);
    r7e = (uint16_t)((r7e & ~(1u << 15) & ~(7u << 12)) |
                     ((am ? 1u : 0u) << 15) | (3u << 12));
    writeReg(0x7E, r7e);
    if(!am) amFixReset();

    /*
     * Level of the audio output, which is also the ADC tap of the decoders:
     * register 0x48, bits 3:0 (output DAC gain, about 2 dB per step). The
     * decoder modes follow the "Gain dec" setting (0-15); FM keeps the value
     * validated with the APRS background decoder.
     */
    uint16_t g = (opMode == OPMODE_DECODER) ? (config->sarsatGain & 0x0F) : 0x0A;
    if(am)
    {
        g = (uint16_t) (g + config->amBoost);       /* Service -> GainAM */
        if(g > 15) g = 15;
    }
    writeReg(0x48, 0xB3B0 | g);
}

void radio_setOpmode(const enum opmode mode)
{
    opMode = mode;
    if(ready) setBandwidth();
}

/*
 * Register 0x0C, as read by the stock firmware (0x0800A3C0): bit 10 the CTCSS
 * tone found, bit 11 the 55 Hz tail tone, bits 15:14 = 1 the DCS code found,
 * 2 the inverted code. The tone or the code counts when it is there without
 * the tail.
 *
 * Tried and dropped for the DCS (2026-11-16): the interrupt flags of register
 * 0x02 (bit 9 found, bit 8 lost): the squelch opened after a loss instead.
 */
bool radio_checkRxDigitalSquelch()
{
    if(!ready || (radioStatus != RX) || (subMode == 0)) return false;

    uint16_t r = readReg(0x0C);
    if(subMode == 1) return (r & 0x0C00) == 0x0400;
    if((r & 0x0C00) != 0) return false;
    return (r >> 14) == ((subMode == 2) ? 1 : 2);
}

void radio_enableAfOutput()
{
    /*
     * Only the speaker amplifier is switched: the FD6818 audio output stays
     * on in receive, the decoders read it whatever the squelch.
     */
    gpio_setPin(AUDIO_SPK_EN);
}

void radio_disableAfOutput()
{
    gpio_clearPin(AUDIO_SPK_EN);
}

void radio_enableRx()
{
    freq_t freq = config->rxFrequency;

    // Receive chain for the band; the transmit chain bits stay cleared
    gpioOut = (gpioOut & (GPIO_LED_RED | GPIO_LED_GRN))
            | ((freq < 400000000) ? GPIO_RX_LOW : GPIO_RX_HIGH);
    writeReg(0x33, gpioOut);

    // back from an ISM dwell at 868: the front-end gain follows the VFO;
    // the AM fix starts over on a new reception (UV-K5: on a frequency
    // change), its index matching the gain written here
    amFixReset();
    writeReg(0x13, (freq > 630000000) ? 0x03FF : gainIdle);
    setFrequency(freq);
    setBandwidth();

    // CTCSS / DCS decoder, read back in radio_checkRxDigitalSquelch()
    if(opMode == OPMODE_FM)
        setSubAudio((config->rxToneEn != 0) ? config->rxTone : 0, config->rxDcs,
                    config->bandwidth == BW_12_5);
    else
        setSubAudio(0, 0, false);
    writeReg(0x32, 0x0244);
    writeReg(0x52, (subMode >= 2) ? 0x828F : 0x028F);   // stock: bit 15 with a DCS code
    writeReg(0x37, 0x1F0F);
    writeReg(0x30, 0x0200);
    writeReg(0x30, 0xBFF1);
    // AF output on: the FM demodulator, or the AM detector (air band)
    writeReg(0x47, decoderRawDiscri() ? 0x6942       // BYP: raw discriminator
                 : amRx() ? 0x6742
                                                                  : 0x6142);

    radioStatus = RX;
}

/*
 * Factory calibration, read from the external flash:
 * 0xC4C0 microphone gain (register 0x7D bits 4:0), 0xC4C3 PA gain bits for
 * the high level, 0xC4C4 / 0xC4C6 deviation narrow / wide (big endian,
 * register 0x40 bits 11:0);
 * PA bias: one table per band, an entry of 4 bytes (low, medium, high, 0xFF)
 * every 5 MHz, linear in between (stock 0x08032A7C and 0x08031AEC).
 * false when anything is missing or out of range: no transmission then.
 */
/*
 * CTCSS and DCS as the stock firmware (0x0800A5B8), the same in receive and
 * in transmit. Levels (register 0x51 bits 6:0) from the factory calibration:
 * 0xC4D8 / 0xC4D9 CTCSS narrow / wide, 0xC4DA / 0xC4DB DCS narrow / wide.
 *
 * CTCSS: tone word = Hz x 20.64888 in register 0x07, then the 55 Hz tail tone
 * word, register 0x51 = 0x9000 | level. `tone` is in tenths of Hz.
 * DCS: 134.4 Hz baud words in register 0x07, register 0x51 = 0x8000 | level
 * (0xA000 for an inverted code), the 23 bit code word of the normal code in
 * register 0x08, low 12 bits then the high ones with bit 15. `dcs` is a
 * selection of core/dcs.h and wins over the tone.
 * Nothing when the calibration cannot be read or is out of range.
 */
static void setSubAudio(uint16_t tone, uint8_t dcs, bool narrow)
{
    uint8_t t[4];
    bool cal = (rd55_flashRead(0xC4D8, t, sizeof(t)) == 0);
    uint16_t ctcLvl = narrow ? t[0] : t[1];
    uint16_t dcsLvl = narrow ? t[2] : t[3];

    if(cal && dcs_selValid(dcs) && (dcsLvl != 0) && (dcsLvl <= 0x7F))
    {
        bool     inv  = (dcs > DCS_CODE_COUNT);
        uint32_t word = dcs_codeWord(inv ? (uint8_t) (dcs - DCS_CODE_COUNT) : dcs);
        writeReg(0x07, 0x0AD7);
        writeReg(0x07, 0x4AD7);
        writeReg(0x51, (inv ? 0xA000 : 0x8000) | dcsLvl);
        writeReg(0x08, (uint16_t) (word & 0x0FFF));
        writeReg(0x08, (uint16_t) (0x8000 | ((word >> 12) & 0x0FFF)));
        subMode = inv ? 3 : 2;
    }
    else if(cal && (dcs == 0) && (tone != 0) && (ctcLvl != 0) && (ctcLvl <= 0x7F))
    {
        uint32_t word = ((uint32_t) tone * 2064888u + 500000u) / 1000000u;
        writeReg(0x07, (uint16_t) (word & 0x1FFF));
        writeReg(0x07, 0x21CE);
        writeReg(0x51, 0x9000 | ctcLvl);
        subMode = 1;
    }
    else
    {
        writeReg(0x07, 0x21CE);
        writeReg(0x51, 0x0000);
        subMode = 0;
    }
}

static bool txCalib(freq_t freq, uint8_t level, bool narrow,
                    uint16_t *dev, uint16_t *mic, uint16_t *reg36)
{
    uint8_t c[8];
    if(rd55_flashRead(0xC4C0, c, sizeof(c)) < 0) return false;

    *mic = c[0];
    *dev = narrow ? (uint16_t) ((c[4] << 8) | c[5]) : (uint16_t) ((c[6] << 8) | c[7]);
    uint8_t gain = (level < 2) ? 0x20 : c[3];
    if((*mic > 0x1F) || (*dev < 0x200) || (*dev > 0x7FF) || (gain > 0x3F)) return false;

    uint32_t table, first, last, mhz = freq / 1000000;
    if((mhz >= 136) && (mhz <= 174))      { table = 0xC000; first = 136; last = 174; }
    else if((mhz >= 400) && (mhz <= 520)) { table = 0xC084; first = 400; last = 520; }
    else return false;

    // segment of the table holding the frequency: first..140, 140..145, ...
    uint32_t lo = first, hi = first, idx = 0;
    while(mhz >= hi)
    {
        if(hi >= last) return false;
        lo  = hi;
        hi  = ((hi + 5) / 5) * 5;
        idx++;
    }

    uint8_t e[8];
    if(idx == 0) return false;
    if(rd55_flashRead(table + (idx - 1) * 4, e, sizeof(e)) < 0) return false;
    int32_t a = e[level], b = e[4 + level];
    if((e[3] != 0xFF) || (a == 0x00) || (a == 0xFF) || (b == 0x00) || (b == 0xFF)) return false;
    int32_t bias = a + ((int32_t) (mhz - lo) * (b - a)) / (int32_t) (hi - lo);
    if((bias < 0) || (bias > 0xFF)) return false;

    // Service -> PwrL / PwrM / PwrH: steps of the bias around the factory
    // value, one set for VHF and one for UHF
    bias += config->pwrTrim[((freq < 300000000) ? 0 : 3) + level];
    if(bias < 0)    bias = 0;
    if(bias > 0xFF) bias = 0xFF;

    *reg36 = (uint16_t) ((bias << 8) | 0x80 | gain);
    return true;
}

/*
 * Microphone gain, register 0x7D bits 4:0, half a dB per step: the factory
 * value moved by the "Mic" setting (dB), within what the register allows.
 */
static uint16_t txMic = 0x1B;       // factory value read at the last transmission

static uint16_t micLevel()
{
    int32_t v = (int32_t) txMic + 2 * (int32_t) config->micGain;
    if(v < 0)  v = 0;
    if(v > 31) v = 31;
    return (uint16_t) v;
}

/*
 * Audio source of the transmission, as the stock firmware switches it:
 * microphone = output 6 high and PB1 high; audio of the MCU (DAC on PA4, see
 * dac_stream_RD55.cpp) = both low.
 *
 * Level of the MCU audio: whatever the DAC amplitude, the tone came out at
 * the level set by register 0x40 (the chip levels its input), so the DAC
 * amplitude is fixed and the deviation is set with register 0x40. The
 * register is far from linear. Measured with an SDR on a 2200 Hz tone,
 * 2026-11-16, factory value 0x4D0 (1232) on that radio:
 *
 *   register   298   421   595   840   1187   1232
 *   deviation  352   496   798  1549   3950   4374 Hz
 *
 * The table below gives, in thousandths of the factory value, the register
 * for 750, 1060, 1500, 2120, 3000 and 4240 Hz (log-log interpolation of those
 * points): "Level" -12 dB to +3 dB, 3 dB per step, 0 dB = 3 kHz. From +6 dB
 * on: the factory value, 4.4 kHz. The 1750 Hz key uses the 0 dB value.
 */
void rd55dac_setLevel(uint16_t q8);

static uint16_t txDev = 0x4D0;      // factory deviation read at the last transmission

static void txSource()
{
    // checked on the air: 1020, 1476, 2027, 2856, 4241, 4372 Hz from -9 dB on.
    // -12 dB is a measured register value (595 -> 798 Hz): the interpolated
    // one (569) fell in a hole of the register, 30 Hz of deviation
    static const uint16_t lvl[15] = { 483, 560, 670, 765, 870, 989, 1000, 1000,
                                      1000, 1000, 1000, 1000, 1000, 1000, 1000 };
    if(config->txMcu == 0)
    {
        writeReg(0x40, 0x3000 | txDev);
        gpio_setPin(AUDIO_SRC_SEL);
        gpioOut |= GPIO_MIC;
    }
    else
    {
        uint8_t l = config->aprsLevel;
        if((l < 1) || (l > 15)) l = APRS_LVL_DEF;
        if(config->txMcu == 2)  l = 5;
        uint32_t dev = ((uint32_t) txDev * lvl[l - 1]) / 1000u;
        writeReg(0x40, 0x3000 | (uint16_t) dev);
        rd55dac_setLevel(8);
        gpioOut &= ~GPIO_MIC;
        gpio_clearPin(AUDIO_SRC_SEL);
    }
    writeReg(0x33, gpioOut);
}

/* called when the source changes during a transmission (1750 Hz key) */
void radio_txAudioSource()
{
    if(ready && (radioStatus == TX)) txSource();
}

static void paOff()
{
    // supply first, then the bias: nothing drives a powered amplifier
    gpio_clearPin(PA_SUPPLY);
    writeReg(0x36, 0x0020);
    gpioOut &= ~(GPIO_TX_LOW | GPIO_TX_HIGH | GPIO_MIC);
    writeReg(0x33, gpioOut);
    gpio_setPin(AUDIO_SRC_SEL);             // back to the receive state
}

void radio_enableTx()
{
    if(!ready || (config->txDisable == 1)) return;

    if(opMode != OPMODE_FM) return;

    /* AM channels are receive only, and the PA chains only cover the two
     * stock bands: outside them (air band...) nothing must transmit */
    if(config->fmAm != 0) return;
    freq_t txf = config->txFrequency;
    if(!(((txf >= 136000000) && (txf <= 174000000)) ||
         ((txf >= 400000000) && (txf <= 520000000)))) return;

    freq_t  freq   = config->txFrequency;
    bool    narrow = (config->bandwidth == BW_12_5);
    uint8_t level  = (config->txPower >= 4000) ? 2 : ((config->txPower >= 2000) ? 1 : 0);
    if(level > RD55_TX_MAX_LEVEL) level = RD55_TX_MAX_LEVEL;

    uint16_t dev, mic, reg36;
    if(!txCalib(freq, level, narrow, &dev, &mic, &reg36)) return;

    writeReg(0x47, 0x6042);                 // audio output muted

    // transmit chain for the band, the receive chains off
    gpioOut = (gpioOut & (GPIO_LED_RED | GPIO_LED_GRN))
            | ((freq < 400000000) ? GPIO_TX_LOW : GPIO_TX_HIGH);
    txDev = dev;
    txSource();                             // microphone or MCU audio: 0x33 and 0x40

    setFrequency(freq);
    setSubAudio((config->txToneEn != 0) ? config->txTone : 0, config->txDcs, narrow);
    txMic = mic;
    writeReg(0x7D, 0xE940 | micLevel());
    writeReg(0x37, 0x1D0F);
    writeReg(0x52, 0x028F);                 // stock: bit 15 cleared in transmit
    writeReg(0x30, 0x0200);
    writeReg(0x30, 0xC1FE);

    writeReg(0x36, reg36);                  // PA bias and gain
    gpio_setPin(PA_SUPPLY);                 // last: the amplifier supply

    #ifdef RD55_TRACE
    // PA register, deviation, microphone gain, and what the chip holds
    {
        void rd55_trace(char tag, const uint16_t *v, uint8_t n);
        uint16_t v[5] = { reg36, dev, mic, readReg(0x30), readReg(0x36) };
        rd55_trace('T', v, 5);
    }
    #endif

    radioStatus = TX;
}

/*
 * End of a transmission with CTCSS or DCS, as the stock firmware (0x0800BB54
 * then 300 ms before the amplifier goes off): the tone becomes the 55 Hz tail
 * tone, the DCS code the 134.4 Hz turn-off tone, so that the receiver of the
 * other station mutes before the carrier drops, without a noise burst.
 * Nothing without tone or code.
 */
static void txTail()
{
    if(subMode == 0) return;

    if(subMode == 1)
        writeReg(0x07, 0x0469);
    else
    {
        writeReg(0x07, 0x0AD7);
        writeReg(0x07, 0x4AD7);
        writeReg(0x52, 0x828F);
    }
    delayMs(300);
}

void radio_disableRtx()
{
    if(ready) amFixReset();
    if(ready && (radioStatus == TX)) txTail();
    paOff();
    writeReg(0x47, 0x6042);                 // audio output muted
    writeReg(0x30, 0x0000);
    gpioOut &= (GPIO_LED_RED | GPIO_LED_GRN);
    writeReg(0x33, gpioOut);

    radioStatus = OFF;
}

void radio_updateConfiguration()
{
    if(radioStatus == RX) radio_enableRx();
    else if(ready)
    {
        setBandwidth();
        // the "Mic" setting acts at once, also during a transmission
        // and so does the APRS "Level" while AprCal is on the air
        if(radioStatus == TX)
        {
            writeReg(0x7D, 0xE940 | micLevel());
            txSource();
        }
    }
}

rssi_t radio_getRssi()
{
    // BK4819 scale: half dB steps, -160 dBm at zero. Not calibrated here.
    int8_t cal = (config->rxFrequency < 300000000) ? config->rssiCalVhf
                                                   : config->rssiCalUhf;
    if((radioStatus == RX) && amRx())
    {
        amFixStep();
        int32_t raw = readReg(0x67) & 0x01FF;
        return (rssi_t) ((raw / 2) - 160 + cal + amFixGainDiff());
    }
    int32_t raw = readReg(0x67) & 0x01FF;
    return (rssi_t) ((raw / 2) - 160 + cal);
}

void radio_tuneRx(freq_t freq)
{
    if(radioStatus != RX) return;

    // Same band only: the receive chain stays as it is
    if((freq < 400000000) != (config->rxFrequency < 400000000)) return;

    /* the ISM scan hops between the 433 and 868 segments: full front-end
     * gain beyond the UHF band filter, the stock value below */
    writeReg(0x13, (freq > 630000000) ? 0x03FF : gainIdle);
    setFrequency(freq);
    writeReg(0x30, 0x0200);
    writeReg(0x30, 0xBFF1);
}

/*
 * A look at another frequency while receiving, about 170 ms with the audio
 * muted: true when the squelch would open there. Used before an APRS frame
 * goes out on the APRS channel while the radio listens somewhere else.
 *
 * Same rule as the squelch itself (rtx_squelchCheck): the noise figure of
 * radio_getNoise() (glitch count x 4) at or below thr - 1 on three readings
 * 30 ms apart, once the receiver has settled on the new frequency. The
 * former test said busy as soon as ONE of two readings passed ONE of three
 * gates (glitch, chip noise, RSSI): a transient of the retune was enough to
 * hold the frame back over an empty channel (user, 2026-11-28).
 */
bool radio_rd55ChannelBusy(freq_t freq, uint8_t thr)
{
    if(!ready || (radioStatus != RX)) return false;

    uint16_t rxOut = gpioOut;
    writeReg(0x47, 0x6042);
    gpioOut = (gpioOut & (GPIO_LED_RED | GPIO_LED_GRN))
            | ((freq < 400000000) ? GPIO_RX_LOW : GPIO_RX_HIGH);
    writeReg(0x33, gpioOut);
    setFrequency(freq);
    writeReg(0x30, 0x0200);
    writeReg(0x30, 0xBFF1);

    // squelch noise (glitch count x 4), three readings once settled
    delayMs(110);
    uint16_t g[3];
    uint8_t  low = 0;
    for(int i = 0; i < 3; i++)
    {
        if(i > 0) delayMs(30);
        g[i] = readReg(0x63) & 0xFF;
        uint8_t nz = (g[i] > 31) ? 127 : (uint8_t) (g[i] * 4);
        if((int) nz <= (int) thr - 1) low++;
    }

    gpioOut = (rxOut & ~(GPIO_LED_RED | GPIO_LED_GRN)) | (gpioOut & (GPIO_LED_RED | GPIO_LED_GRN));
    writeReg(0x33, gpioOut);
    setFrequency(config->rxFrequency);
    writeReg(0x30, 0x0200);
    writeReg(0x30, 0xBFF1);
    writeReg(0x47, decoderRawDiscri() ? 0x6942       // BYP: raw discriminator
                 : amRx() ? 0x6742
                                                                  : 0x6142);

    /*
     * Console traces of 2026-11-16 at 110 / 140 ms: glitch 36..126 without a
     * signal (noise 127, any level free), 0..2 on a signal (noise 0..8, busy
     * at every level). A second radio on the channel read glitch 0 while it
     * transmitted, 43 once released, and the frame then went out.
     */
    bool busy = (low == 3);

    #ifdef RD55_TRACE
    {
        void rd55_trace(char tag, const uint16_t *v, uint8_t n);
        uint16_t v[5] = { g[0], g[1], g[2], thr, (uint16_t) busy };
        rd55_trace('B', v, 5);
    }
    #endif
    return busy;
}

#ifdef RD55_TRACE
void rd55_trace(char tag, const uint16_t *v, uint8_t n);
#endif

/*
 * Squelch figure for rtx_squelchCheck(), 0 (clean signal) to 127.
 *
 * The noise reading of the chip (register 0x65) cannot be used alone: it is
 * 62..78 without signal and 10..14 on a carrier, but 50..63 on a strong
 * signal with full deviation (measured on APRS frames), which closed the
 * squelch in the middle of a frame. The glitch count (register 0x63) stays
 * at 0..2 on those frames against 17..87 without signal, so it is the figure
 * used, scaled to the range the squelch levels expect.
 */
uint8_t radio_getNoise()
{
    uint16_t glitch = readReg(0x63) & 0xFF;
    uint8_t  noise  = (glitch > 31) ? 127 : (uint8_t) (glitch * 4);

    #ifdef RD55_TRACE
    // chip noise, RSSI, IF filter register, glitch count: one line a second
    static uint8_t div = 0;
    if(++div >= 33)
    {
        div = 0;
        uint16_t v[5] = { (uint16_t) (readReg(0x65) & 0x7F),
                          (uint16_t) (readReg(0x67) & 0x1FF),
                          readReg(0x48), glitch, readReg(0x2B) };
        rd55_trace('S', v, 5);
    }
    #endif

    return noise;
}

enum opstatus radio_getStatus()
{
    return radioStatus;
}
