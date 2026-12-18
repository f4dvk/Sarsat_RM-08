/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "interfaces/delays.h"
#include "peripherals/gpio.h"
#include <type_traits>
#include "hwconfig.h"
#include "drivers/baseband/HR_Cx000.h"
#include "drivers/baseband/HR_C5000.h"
#include "drivers/baseband/HR_C6000.h"

/*
 * Extra bits kept in HR_C6000 register 0xE2 when the DAC is switched on or
 * off, set by the DMR test while it records the microphone through the codec:
 * 0x08 microphone preamplifier, 0x04 anti-pop (the official DM-1701 firmware
 * writes 0x0E in DMR). The volume knob rewrites 0xE2 at every change and
 * would otherwise switch the preamplifier off.
 */
extern "C" { volatile uint8_t c6000_e2Mic = 0; }

/*
 * Register 0x06 as last written (bit 5 V_SPI vocoder interface, bit 1
 * OpenMusic, bit 0 MCU vocoder control). It is never read back: a
 * read-modify-write of the OpenMusic bit with a wrong read cleared the V_SPI
 * bit and the next DMR TX had no voice (2026-11-13). See c6000_write06().
 */
extern "C" { volatile uint8_t c6000_reg06 = 0x20; }

template <>
void HR_Cx000< C5000_SpiOpModes >::setDacGain(int8_t gain)
{
    // TODO: "DALin" register for HR_C5000 is not documented.
    (void) gain;
}

template <>
void HR_Cx000< C6000_SpiOpModes >::setDacGain(int8_t gain)
{
    // Below the range: switch the DAC output off (volume knob at zero)
    if(gain < -32)
    {
        writeReg(C6000_SpiOpModes::CONFIG, 0xE2, c6000_e2Mic);
        return;
    }

    /*
     * Register 0x37, mapped by ear on a DM-1701 (2026-11-11): bit 7 enables
     * the volume stage, bits 5:0 are the gain as a 6-bit two's complement,
     * -32 (0xA0, quietest) .. +31 (0x9F, loudest), 0x80 = 0 dB. Bit 6 has no
     * known effect. The original code masked the gain on 5 bits and set bit
     * 6 for positive values, which lost the sign bit: -30 came out as +2.
     */
    if(gain > 31) gain = 31;
    uint8_t value = 0x80 | (((uint8_t) gain) & 0x3F);

    writeReg(C6000_SpiOpModes::CONFIG, 0x37, value);    // DAC gain
    writeReg(C6000_SpiOpModes::CONFIG, 0xE2, 0x02 | c6000_e2Mic);  // Enable DAC
}

template <>
void HR_Cx000< C5000_SpiOpModes >::setDacVolumeRaw(uint8_t value)
{
    (void) value;
}

template <>
void HR_Cx000< C6000_SpiOpModes >::setDacVolumeRaw(uint8_t value)
{
    writeReg(C6000_SpiOpModes::CONFIG, 0x37, value);
    writeReg(C6000_SpiOpModes::CONFIG, 0xE2, 0x02 | c6000_e2Mic);
}

template <>
void HR_Cx000< C5000_SpiOpModes >::setInputGain(int8_t value)
{
    /*
     * On HR_C5000 the input gain value is controlled by bits 7:3 of of register
     * 0x0F (ADLinVol): these bits allow to set the gain in a range from +12dB
     * to -34.5dB in steps of 1.5dB each.
     * The equation relating the gain in dB with register value is: Gain = reg*1.5 - 34.5
     * Its inverse is: reg = (gain + 34.5)/1.5 or, equivalently, reg = (gain/1.5) + 23
     */

    // Keep gain value in range +12dB ... -34.5dB
    if(value > 12)    value = 12;
    if(value < -34.5) value = -34.5;

    // Apply the inverse equation to obtain gain register. Gain is multiplied
    // by ten and divided by 15 to keep using integer operations.
    int16_t result = (((int16_t) value) * 10)/15 + 23;
    uint8_t regVal = ((uint8_t) result);

    if(regVal > 31) regVal = 31;
    writeReg(C5000_SpiOpModes::CONFIG, 0x0F, regVal << 3);
}

template <>
void HR_Cx000< C6000_SpiOpModes >::setInputGain(int8_t value)
{
    /*
     * On HR_C6000 the input gain in two stages: the first one is a "coarse"
     * stage capable of doing only 0dB, -6dB and -12dB. The second stage is a
     * "fine" stage ranging from 0 to +36dB in steps of 3dB.
     * Both of them are controlled by register 0xE4: bits 5:4 control the first
     * stage, while bits 4:0 control the fine stage.
     *
     * Allowable gain ranges are:
     * -  0  ... +36dB when coarse stage bits are 00
     * - -6  ... +30dB when coarse stage bits are 01
     * - -12 ... +24dB when coarse stage bits are 10 or 11
     *
     * General equation for gain is reg*3 + offset, where "offset" is the gain
     * of the coarse stage.
     * Inverse equation, given the coarse gain, is: reg = (gain - offset)/3
     *
     * In this code we use -12dB and 0dB coarse gain values, leaving the fine
     * tuning to the second stage.
     */

    uint8_t regValue = 0;
    if(value < 24)
    {
        int8_t fineGain = (value + 12)/3;    // Compute fine gain, -12dB offset
        regValue = (2 << 4)                  // Select -12dB coarse gain
                 | ((uint8_t) fineGain);     // Set fine gain bits
    }
    else
    {
        // For values starting from +24dB set coarse gain to 0dB and use
        // only fine gain
        regValue = ((uint8_t) value/3);
    }

    writeReg(C6000_SpiOpModes::CONFIG, 0xE4, regValue);
}

ScopedChipSelect::ScopedChipSelect(const struct spiDevice *spi,
                                   const struct gpioPin& cs) : spi(spi), cs(cs)
{
    spi_acquire(spi);
    gpioPin_clear(&cs);
}

ScopedChipSelect::~ScopedChipSelect()
{
    // NOTE: it seems that, without the 2us delays before and after the nCS
    // deassertion, the HR_C6000 doesn't work properly. At least this is what
    // has been observed on the Retevis RT3s.
    delayUs(2);
    gpioPin_set(&cs);
    delayUs(2);
    spi_release(spi);
}

FmConfig operator |(FmConfig lhs, FmConfig rhs)
{
    return static_cast< FmConfig >
    (
        static_cast< std::underlying_type< FmConfig >::type >(lhs) |
        static_cast< std::underlying_type< FmConfig >::type >(rhs)
    );
}
