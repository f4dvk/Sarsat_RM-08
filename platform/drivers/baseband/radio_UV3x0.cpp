/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "core/dcs.h"
#include "interfaces/delays.h"
#include "interfaces/nvmem.h"
#include "interfaces/radio.h"
#include "core/settings.h"
#include "peripherals/gpio.h"
#include "calibration/calibInfo_MDx.h"
#include "hwconfig.h"
#include <algorithm>
#include "core/utils.h"
#include "radioUtils.h"
#include "drivers/baseband/HR_C6000.h"
#include "drivers/baseband/AT1846S.h"


static const rtxStatus_t *config;                // Pointer to data structure with radio configuration

static mduv3x0Calib_t calData;                   // Calibration data
static Band    currRxBand = BND_NONE;            // Current band for RX
static Band    currTxBand = BND_NONE;            // Current band for TX
static uint8_t txpwr_lo   = 0;                   // APC voltage for TX output power control, low power
static uint8_t txpwr_hi   = 0;                   // APC voltage for TX output power control, high power
static uint8_t rxModBias  = 0;                   // VCXO bias for RX
static uint8_t txModBias  = 0;                   // VCXO bias for TX

static enum opstatus radioStatus;                // Current operating status

HR_C6000 C6000((const struct spiDevice *) &c6000_spi, { DMR_CS }); // HR_C6000 driver
static AT1846S& at1846s = AT1846S::instance();   // AT1846S driver

static freq_t calFreq(freq_t f);

void radio_init(const rtxStatus_t *rtxState)
{
    config      = rtxState;
    radioStatus = OFF;

    /*
     * Configure RTX GPIOs
     */
    gpio_setMode(VHF_LNA_EN,   OUTPUT);
    gpio_setMode(UHF_LNA_EN,   OUTPUT);
    gpio_setMode(TX_PA_EN,     OUTPUT);
    gpio_setMode(RF_APC_SW,    OUTPUT);
    gpio_setMode(PA_SEL_SW,    OUTPUT);

    gpio_clearPin(VHF_LNA_EN);
    gpio_clearPin(UHF_LNA_EN);
    gpio_clearPin(TX_PA_EN);
    gpio_clearPin(RF_APC_SW);
    gpio_clearPin(PA_SEL_SW);

    // TODO: keep audio connected to HR_C6000, for volume control
#ifndef PLATFORM_DM1701
    gpio_setMode(RX_AUDIO_MUX, OUTPUT);
    gpio_setPin(RX_AUDIO_MUX);
#endif

    /*
     * Configure and enable DAC
     */
    gpio_setMode(APC_REF, ANALOG);

    RCC->APB1ENR |= RCC_APB1ENR_DACEN;
    DAC->CR = DAC_CR_EN1;
    DAC->DHR12R1 = 0;

    /*
     * Load calibration data
     */
    nvm_readCalibData(&calData);

    /*
     * Initialize AT1846S keep AF output disabled at power on.
     * HR_C6000 is initialized in advance by the audio system.
     */
    at1846s.init();
    radio_disableAfOutput();
}

void radio_terminate()
{
    radio_disableRtx();
    C6000.terminate();
    at1846s.terminate();

    DAC->DHR12R1 = 0;
    RCC->APB1ENR &= ~RCC_APB1ENR_DACEN;
}

static bool fmFlat = false;      // AT1846S FM RX audio flat (discriminator audio)

/* AT1846S DMR reception profile under test (DMR RX screen, key 2):
 * bits 1:0 = 0 OpenGD77, 1 official DM-1701 (0x58 = 9CDD), 2 official (9CCD);
 * bit 4 = official digital band 0x30 bits 13:12 = 10 (0x6026);
 * bit 5 = official register 0x05 (0x8643 up to 455 MHz) */
static uint8_t dmrAtProfile = 0x31;
static bool    inDmr        = false;

static void applyDmrAt()
{
    uint8_t base = (uint8_t) (dmrAtProfile & 0x03);
    at1846s.setBandwidth(AT1846S_BW::_12P5);
    if(base == 0)
    {
        at1846s.setOpMode(AT1846S_OpMode::DMR);
        at1846s.dmrRxProfile();
    }
    else
    {
        at1846s.dmrRxProfileOfficial((base == 1) ? 0x9CDD : 0x9CCD);
    }
    bool low = (config->rxFrequency <= 455000000);
    at1846s.setReg05(((dmrAtProfile & 0x20) && low) ? 0x8643 : 0x8763);
    at1846s.dmrDigitalBand((dmrAtProfile & 0x10) != 0);
}

/*
 * VCXO bias (factory frequency trim) through the HR_C6000 two-point
 * modulation output, registers 0x47 / 0x48 / 0x04: set by radio_enableRx(),
 * lost when dmr_rx.c sets the HR_C6000 up again afterwards (init, module
 * reset). The official firmware writes it at every channel setup
 * (0x0802C2F8). Called by dmr_rx.c after its setup.
 */
/*
 * Official DM-1701 digital TX setup of the AT1846S (0x080645DC): 0x40 =
 * 0x0030, 0x30 = 4006 -> 4046 (12.5 kHz, NOT the digital RX band 6xxx),
 * 0x44 = 04FF. tx = false brings the DMR reception profile back.
 */
static uint16_t dmrModIQ = 0;


extern "C" void c6000irq_txKey(bool on, uint16_t apc);

/*
 * DMR TDMA: after radio_enableTx() (AT1846S in TX, PA band, APC computed),
 * the PA is keyed burst by burst by the HR_C6000 RF TX interrupt (PC2), as
 * the official firmware, instead of a continuous carrier.
 */
extern "C" void radio_dmrTxKeying(bool on)
{
    if(on) c6000irq_txKey(true, static_cast< uint16_t >(DAC->DHR12L1));
    else   c6000irq_txKey(false, 0);
}

/* I / Q amplitudes of the digital two-point modulation shown on the DMR
 * screen (I << 8 | Q) */
extern "C" uint16_t radio_dmrModIQ(void)
{
    return dmrModIQ;
}

extern "C" void radio_dmrTxProfile(bool tx)
{
    if(tx)
    {
        at1846s.dmrDigitalBand(false);
        at1846s.writeReg(0x40, 0x0030);
        at1846s.writeReg(0x44, 0x04FF);

        /*
         * Two-point modulation of the 4FSK: the official firmware (0x0804F2AC)
         * sets both magnitudes from the digital calibration, 0x45 (mod2, the
         * VCXO, low frequencies down to DC) and 0x46 (mod1); OpenRTX writes
         * 0x45 = 0, fine for FM voice, not for 4FSK.
         */
        uint8_t  calPoints  = 5;
        freq_t  *txCal      = calData.vhfCal.txFreq;
        uint8_t *iCal       = calData.vhfCal.sendIrange;
        uint8_t *qCal       = calData.vhfCal.sendQrange;
        if(currTxBand == BND_UHF)
        {
            calPoints = 9;
            txCal     = calData.uhfCal.txFreq;
            iCal      = calData.uhfCal.sendIrange;
            qCal      = calData.uhfCal.sendQrange;
        }
        uint8_t I = interpCalParameter(config->txFrequency, txCal, iCal, calPoints);
        uint8_t Q = interpCalParameter(config->txFrequency, txCal, qCal, calPoints);
        C6000.setModAmplitude(I, Q);
        dmrModIQ = (uint16_t) ((I << 8) | Q);
    }
    else if(inDmr)
    {
        applyDmrAt();
    }
}

extern "C" uint16_t radio_at1846sRead(uint8_t reg)
{
    return at1846s.readReg(reg);
}

extern "C" void radio_rxBiasApply(void)
{
    C6000.setModOffset(rxModBias);
}

/*
 * DMR TX frequency (2026-11-14, DM-1701, spectrum analyser + SDR against an
 * AT-D878 the repeater accepts): setModOffset() also writes the factory VCXO
 * trim into 0x04 (TX Q centre, mod2), which in a digital transmission ADDS
 * to the two-point bias 0x47 / 0x48: ~20 Hz per step at 431.85 MHz, and the
 * trim read on this radio is 0x00 (0x04 = 0x80, full scale) -> the DMR
 * carrier 3.2 kHz low (repeater wake-up ignored) while FM was right. 0x04 =
 * 0 brings DMR to FM's frequency (FrCali for the rest); 0x02 (TX I centre,
 * mod1) has no effect. RT3S untouched (official value) until measured.
 */
static void applyDmrTxCentre()
{
#ifdef PLATFORM_DM1701
    // Service -> DmrCal: fine trim of the DMR carrier on top of it, about
    // 20 Hz per step (0 = the 0x04 = 0 above, measured -0.4..-0.55 kHz here)
    C6000.writeCfgRegister(0x04, static_cast< uint8_t >(config->dmrTxCal));
#endif
}

/* rtx thread (dmr_rx.c): select and apply at once when in DMR */
extern "C" void radio_dmrAtProfile(uint8_t p)
{
    dmrAtProfile = p;
    if(inDmr) applyDmrAt();
}

// HR_C6000 input gain while receiving, from the volume law (audio_MDx.cpp)
extern "C" int8_t audio_rxInputGain(void);

void radio_setOpmode(const enum opmode mode)
{
    fmFlat = false;             // every profile below rewrites register 0x58
    inDmr  = (mode == OPMODE_DMR);
    if(!inDmr) at1846s.setReg05(0x8763);    // reset value, as OpenRTX has always run
    switch(mode)
    {
        case OPMODE_FM:
            at1846s.setOpMode(AT1846S_OpMode::FM);  // AT1846S in FM mode
            C6000.fmMode();                         // HR_C6000 in FM mode
            C6000.setInputGain(audio_rxInputGain()); // -3 dB as per TYT firmware, less at low volume
            // RX audio level ahead of the HR_C6000 DAC: the operator's
            // "Gain RX" (15 = the AT1846S FM default, 0x44 = 0x07FF)
            at1846s.setRxAudioGain(config->rxAudioGain, config->rxAudioGain);
            break;

        case OPMODE_DMR:
            // OpenGD77 order (GD-77, same AT1846S + HR_C6000): bandwidth
            // first, then the DMR profile, which the 12.5 kHz FM settings
            // used to overwrite (0x3A, 0x3C, 0x3F, 0x48). The HR_C6000 is
            // set by protocols/DMR/dmr_rx.c.
            applyDmrAt();
            break;

        case OPMODE_DECODER:
            // Flat discriminator audio for the 400 bps bi-phase-L beacon:
            // the "DMR" AT1846S profile bypasses every voice filter and the
            // de-emphasis, exactly what M17 needs too. The HR_C6000 stays in
            // FM so the operator can monitor the channel on the speaker.
            at1846s.setOpMode(AT1846S_OpMode::DMR);
            at1846s.setBandwidth(AT1846S_BW::_25);
            C6000.fmMode();
            C6000.setInputGain(audio_rxInputGain());   // speaker monitor, volume law
            at1846s.setRxAudioGain(config->sarsatGain, config->sarsatGain);
            break;
        case OPMODE_M17:
            at1846s.setOpMode(AT1846S_OpMode::DMR); // AT1846S in DMR mode, disables RX filter
            at1846s.setBandwidth(AT1846S_BW::_25);  // Set bandwidth to 25kHz for proper deviation
            C6000.fmMode();                         // HR_C6000 in FM mode
            #if defined(PLATFORM_DM1701)
            C6000.setInputGain(-6);                 // Input gain in dB, found experimentally
            C6000.writeCfgRegister(0x35, 0x12);     // FM deviation coefficient
            #else
            C6000.setInputGain(+6);                 // Input gain in dB, found experimentally
            #endif
            break;

        default:
            break;
    }
}

bool radio_checkRxDigitalSquelch()
{
    if(dcs_selValid(config->rxDcs))
        return at1846s.rxDcsDetected();
    return at1846s.rxCtcssDetected();
}

void radio_enableAfOutput()
{
    // Undocumented register, bits [1:0] seem to enable/disable FM audio RX.
    // TODO: AF output management for DMR mode
    // 0xFD enable FM receive.
    C6000.writeCfgRegister(0x26, 0xFD);
}

void radio_disableAfOutput()
{
    // Undocumented register, disable FM receive
    C6000.writeCfgRegister(0x26, 0xFE);
}

void radio_enableRx()
{
    gpio_clearPin(TX_PA_EN);
    gpio_clearPin(RF_APC_SW);
    gpio_clearPin(VHF_LNA_EN);
    gpio_clearPin(UHF_LNA_EN);
    DAC->DHR12R1 = 0;

    if(currRxBand == BND_NONE) return;

    C6000.setModOffset(rxModBias);
    at1846s.setFrequency(calFreq(config->rxFrequency));
    at1846s.setFuncMode(AT1846S_FuncMode::RX);

    if(currRxBand == BND_VHF)
    {
        gpio_setPin(VHF_LNA_EN);
    }
    else
    {
        gpio_setPin(UHF_LNA_EN);
    }

    // Tone squelch: DCS has priority over CTCSS, as a v6 channel holds one
    // or the other. Start clean so that a tone removed in the menu stops.
    at1846s.disableCtcss();
    if(dcs_selValid(config->rxDcs))
    {
        at1846s.enableDcs(dcs_codeWord(config->rxDcs));
    }
    else if(config->rxToneEn)
    {
        at1846s.enableRxCtcss(config->rxTone);
    }


    // SARSAT: the ADC tap level follows the AT1846S RX audio gain, re-assert
    // the operator's setting (an opmode/bandwidth reload may have reset it)
    if(config->opMode == OPMODE_DECODER)
    {
        at1846s.setRxAudioGain(config->sarsatGain, config->sarsatGain);
        C6000.setInputGain(audio_rxInputGain());
    }
    else if(config->opMode == OPMODE_FM)
    {
        // FM: same re-assert for the operator's "Gain RX", so that a change
        // in the menu applies at once (sync -> radio_updateConfiguration).
        // On an APRS frequency at least the decoders' gain ("Gain dec", as
        // the APRS mode): distant packets need the level at the ADC tap.
        uint8_t g = config->rxAudioGain;
        if(config->aprsFreq && (config->sarsatGain > g)) g = config->sarsatGain;
        at1846s.setRxAudioGain(g, g);

        // receive with the HR_C6000 input gain of the volume law
        C6000.setInputGain(audio_rxInputGain());

        // Discriminator audio (channel W/N "DISC W" / "DISC N"): flat RX
        // audio, de-emphasis and voice high-pass bypassed, the voice
        // low-pass kept (anti-alias of the ADC tap); written on a change
        // only, setOpMode() resets it
        bool flat = (config->fmDiscri != 0);
        if(flat != fmFlat)
        {
            at1846s.setFmFlat(flat);
            fmFlat = flat;
        }
    }
    radioStatus = RX;
}

/*
 * FM modulation input gain: -3 dB of the TYT firmware plus the operator's
 * Audio -> Mic (the volume law may have lowered it in RX), or the level of
 * the MCU audio.
 */
static int8_t fmTxGain()
{
    int g = -3 + config->micGain;
    if(g < -12) g = -12;
    if(g > 36)  g = 36;
    // APRS: the AFSK comes from the MCU at full scale (8-bit PWM), the
    // deviation is set here: Level 1..15 = -12..+30 dB in 3 dB steps
    if(config->txMcu)
    {
        uint8_t lvl = config->aprsLevel;
        if((lvl == 0) || (lvl > 15)) lvl = APRS_LVL_DEF;
        // the 1750 Hz key (txMcu 2) has its own fixed gain: its level is
        // set by the amplitude of the tone (OpMode_FM TONE_KEY_AMP) and must
        // not follow the AprCal setting
        if(config->txMcu == 2) lvl = TONE_KEY_LVL;
        g = -12 + 3 * (lvl - 1);
    }
    return (int8_t) g;
}

/*
 * Audio source of a running FM transmission, from config->txMcu, without
 * touching the carrier: the 1750 Hz key pressed while the PTT is held
 * (OpMode_FM) puts the tone in place of the microphone, then gives it back.
 * Same codec settings as HR_C6000 startAnalogTx().
 */
extern "C" void radio_txAudioSource(void)
{
    if((radioStatus != TX) || (config->opMode != OPMODE_FM)) return;

    C6000.setInputGain(fmTxGain());
    if(config->txMcu)
    {
        C6000.writeCfgRegister(0xE0, 0x83);         // MCU tone input
        C6000.writeCfgRegister(0x34, static_cast< uint8_t >(FmConfig::BW_25kHz));
    }
    else
    {
        FmConfig cfg = (config->bandwidth == BW_12_5) ? FmConfig::BW_12p5kHz
                                                      : FmConfig::BW_25kHz;
        C6000.writeCfgRegister(0xE0, 0xC1);         // microphone
        C6000.writeCfgRegister(0x34, static_cast< uint8_t >(cfg | FmConfig::PREEMPH_EN));
    }
}

// backlight fully on while transmitting (backlight_MDx.c): its dimming
// switches the LED current at 1 kHz, heard in the modulation
extern "C" { extern volatile bool backlight_txHold; }

void radio_enableTx()
{
    if(config->txDisable == 1) return;
    if(config->opMode == OPMODE_DECODER) return;   // receive-only mode

    backlight_txHold = true;

    gpio_clearPin(VHF_LNA_EN);
    gpio_clearPin(UHF_LNA_EN);
    gpio_clearPin(TX_PA_EN);
    gpio_clearPin(RF_APC_SW);

    C6000.setModOffset(txModBias);
    if(inDmr) applyDmrTxCentre();
    at1846s.setFrequency(calFreq(config->txFrequency));

    // the modulation input gain
    if(config->opMode == OPMODE_FM)
        C6000.setInputGain(fmTxGain());

    // transmit with the FM voice profile (pre-emphasis), RX flat comes back
    // with radio_enableRx()
    if((config->opMode == OPMODE_FM) && fmFlat)
    {
        at1846s.setFmFlat(false);
        fmFlat = false;
    }

    // Constrain output power between 1W and 5W.
    float power  = static_cast < float >(config->txPower) / 1000.0f;
          power  = std::max(std::min(power, 5.0f), 1.0f);
    float pwrHi  = static_cast< float >(txpwr_hi);
    float pwrLo  = static_cast< float >(txpwr_lo);
    float apc    = pwrLo + (pwrHi - pwrLo)/4.0f*(power - 1.0f);

    // operator's trim of the level in use (Service -> PwrL / PwrM / PwrH),
    // per band: the factory calibration can be well off the nominal power
    {
        int lvl  = (power < 1.75f) ? 0 : (power < 3.75f) ? 1 : 2;
        int band = (currTxBand == BND_VHF) ? 0 : 3;
        apc += static_cast< float >(config->pwrTrim[band + lvl]);
        apc  = std::max(std::min(apc, 255.0f), 0.0f);
    }
    DAC->DHR12L1 = static_cast< uint8_t >(apc) * 0xFF;

    switch(config->opMode)
    {
        case OPMODE_FM:
        {
            FmConfig cfg = (config->bandwidth == BW_12_5) ? FmConfig::BW_12p5kHz
                                                          : FmConfig::BW_25kHz;
            // APRS: flat 25 kHz path from the MCU (the tones are pre-emphasised
            // by the generator), otherwise the microphone
            if(config->txMcu)
                C6000.startAnalogTx(TxAudioSource::LINE_IN, FmConfig::BW_25kHz);
            else
                C6000.startAnalogTx(TxAudioSource::MIC, cfg | FmConfig::PREEMPH_EN);
        }
            break;

        case OPMODE_M17:
            C6000.startAnalogTx(TxAudioSource::LINE_IN, FmConfig::BW_25kHz);
            break;

        default:
            break;
    }

    //
    // FIXME: workaround to fix a small carrier-only gap which appears at the
    // beginning of each transmission. This problem is particularly evident in
    // M17 mode because it causes the truncation of the preamble sequence.
    //
    sleepFor(0, 50);

    at1846s.setFuncMode(AT1846S_FuncMode::TX);


    if(currTxBand == BND_VHF)
    {
        gpio_clearPin(PA_SEL_SW);
    }
    else
    {
        gpio_setPin(PA_SEL_SW);
    }

    gpio_setPin(TX_PA_EN);
    gpio_setPin(RF_APC_SW);

    at1846s.disableCtcss();
    if(config->txMcu && (config->opMode == OPMODE_FM))
    {
        // APRS frame: no sub-tone
    }
    else if(dcs_selValid(config->txDcs))
    {
        at1846s.enableDcs(dcs_codeWord(config->txDcs));
    }
    else if(config->txToneEn)
    {
        at1846s.enableTxCtcss(config->txTone);
    }

    if (config->toneEn && !config->txMcu)
    {
        at1846s.enableTone(17500);
    }

    radioStatus = TX;
}

void radio_disableRtx()
{
    gpio_clearPin(VHF_LNA_EN);
    gpio_clearPin(UHF_LNA_EN);
    gpio_clearPin(TX_PA_EN);
    gpio_clearPin(RF_APC_SW);
    DAC->DHR12L1 = 0;

    // If we are currently transmitting, stop tone and C6000 TX
    if(radioStatus == TX)
    {
        C6000.stopAnalogTx();
    }

    at1846s.disableTone();
    at1846s.disableCtcss();
    at1846s.setFuncMode(AT1846S_FuncMode::OFF);
    radioStatus = OFF;
    backlight_txHold = false;
}

void radio_updateConfiguration()
{
    currRxBand = getBandFromFrequency(config->rxFrequency);
    currTxBand = getBandFromFrequency(config->txFrequency);

    if((currRxBand == BND_NONE) || (currTxBand == BND_NONE)) return;

    /*
     * VCXO bias voltage, separated values for TX and RX to allow for cross-band
     * operation.
     */
    txModBias = calData.vhfCal.freqAdjustMid;
    rxModBias = calData.vhfCal.freqAdjustMid;
    if(currRxBand == BND_UHF) rxModBias = calData.uhfCal.freqAdjustMid;
    if(currTxBand == BND_UHF) txModBias = calData.uhfCal.freqAdjustMid;

    uint8_t calPoints    = 5;
    freq_t  *txCalPoints = calData.vhfCal.txFreq;
    uint8_t *loPwrCal    = calData.vhfCal.txLowPower;
    uint8_t *hiPwrCal    = calData.vhfCal.txHighPower;
    uint8_t *qRangeCal   = (config->opMode == OPMODE_FM)
                         ? calData.vhfCal.analogSendQrange
                         : calData.vhfCal.sendQrange;

    if(currTxBand == BND_UHF)
    {
        calPoints   = 9;
        txCalPoints = calData.uhfCal.txFreq;
        loPwrCal    = calData.uhfCal.txLowPower;
        hiPwrCal    = calData.uhfCal.txHighPower;
        qRangeCal   = (config->opMode == OPMODE_FM)
                    ? calData.uhfCal.analogSendQrange
                    : calData.uhfCal.sendQrange;
    }

    // APC voltage for TX output power control
    txpwr_lo = interpCalParameter(config->txFrequency, txCalPoints, loPwrCal,
                                                                    calPoints);
    txpwr_hi = interpCalParameter(config->txFrequency, txCalPoints, hiPwrCal,
                                                                    calPoints);

    // HR_C6000 modulation amplitude
    uint8_t Q = interpCalParameter(config->txFrequency, txCalPoints, qRangeCal,
                                                                     calPoints);
    C6000.setModAmplitude(0, Q);

    // Set bandwidth, only for analog FM mode
    if(config->opMode == OPMODE_FM)
    {
        switch(config->bandwidth)
        {
            case BW_12_5:
                at1846s.setBandwidth(AT1846S_BW::_12P5);
                break;

             case BW_25:
                at1846s.setBandwidth(AT1846S_BW::_25);
                break;

             default:
                 break;
        }
    }

    /*
     * Update VCO frequency and tuning parameters if current operating status
     * is different from OFF.
     * This is done by calling again the corresponding functions, which is safe
     * to do and avoids code duplication.
     */
    if(radioStatus == RX) radio_enableRx();
    if(radioStatus == TX) radio_enableTx();
}

rssi_t radio_getRssi()
{
    // v6 DbmCal: per band correction of the AT1846S reading
    int8_t cal = (config->rxFrequency < 300000000) ? config->rssiCalVhf : config->rssiCalUhf;
    return static_cast< rssi_t >(at1846s.readRSSI() + cal);
}

void radio_tuneRx(freq_t freq)
{
    // same band only: the LNA, the VCXO bias and the filters stay as they are
    if((radioStatus != RX) || (getBandFromFrequency(freq) != currRxBand)) return;
    at1846s.setFrequency(calFreq(freq));
}

uint8_t radio_getNoise()
{
    return at1846s.readNoise();
}

/* v6 FrCali: the reference crystal error, in 0.1 ppm, corrected on every
 * frequency written to the AT1846S (RX and TX alike). */
static freq_t calFreq(freq_t f)
{
    int64_t d = ((int64_t) f * config->freqCal) / 10000000;
    return (freq_t) ((int64_t) f + d);
}

enum opstatus radio_getStatus()
{
    return radioStatus;
}
