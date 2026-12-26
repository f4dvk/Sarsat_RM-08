/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef RTX_H
#define RTX_H

#include "core/datatypes.h"
#include <stdint.h>
#include "core/cps.h"
#include <pthread.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t opMode;         /**< Operating mode (FM, DMR, ...) */

    uint8_t bandwidth : 2,  /**< Channel bandwidth             */
            txDisable : 1,  /**< Disable TX operation          */
            scan      : 1,  /**< Scan enabled                  */
            opStatus  : 2,  /**< Operating status (OFF, ...)   */
            _padding  : 2;  /**< Padding to 8 bits             */

    freq_t rxFrequency;     /**< RX frequency, in Hz           */
    freq_t txFrequency;     /**< TX frequency, in Hz           */

    uint32_t txPower;       /**< TX power, in mW               */
    uint8_t  sqlLevel;      /**< Squelch opening level         */
    uint8_t  sarsatGain;    /**< SARSAT: RX audio gain of the AT1846S tap (0-15) */
    uint8_t  rxAudioGain;   /**< FM: RX audio gain of the AT1846S, ahead of the HR_C6000 DAC (0-15) */
    uint8_t  decoder;       /**< OPMODE_DECODER: decoder to run (enum decoderKind) */
    uint8_t  aprsListen;    /**< FM: decode APRS in the background (144-148 MHz, v6) */
    uint8_t  ismScan;       /**< ISM mode: scan the 433 MHz SRD band */
    uint8_t  afMute;        /**< decoders: speaker cut (key 1) */
    uint8_t  decVfo;        /**< RM-08: the decoder is kept on a VFO (Display -> VfoDec): speaker on the squelch, the watch goes on */
    uint8_t  decAprs;       /**< RM-08, decVfo: the APRS VFO is watched too, its frames to the APRS decoder beside */
    uint8_t  afSpectrum;    /**< FM: audio spectrum capture for the VFO screen */
    uint8_t  aprsFreq;      /**< FM: on an APRS frequency with background APRS (RX gain at least Gain dec) */
    uint8_t  fmDiscri;      /**< FM: discriminator audio, flat RX (channel W/N "DISC") */
    uint8_t  fmAm;          /**< FM: AM reception (air band), RX only (channel Mode "AM") */
    uint8_t  amBoost;       /**< AM channels and ACARS: AF DAC steps added (~2 dB, Service -> GainAM) */
    int8_t   micGain;       /**< FM TX: mic gain over the TYT level, dB */
    int8_t   rssiCalVhf;    /**< RSSI correction below 300 MHz, dB */
    int8_t   rssiCalUhf;    /**< RSSI correction above 300 MHz, dB */
    int16_t  freqCal;       /**< Frequency correction, 0.1 ppm */
    int8_t   dmrTxCal;      /**< DMR TX frequency trim, HR_C6000 0x04 steps (~20 Hz) */
    uint8_t  txMcu;         /**< FM TX: modulation from the MCU instead of the microphone, set by OpMode_FM: 1 APRS AFSK / calibration, 2 the 1750 Hz key */
    uint8_t  aprsBeacon;    /**< FM: APRS beacon period, minutes (0 = off) */
    uint8_t  aprsLevel;     /**< FM: APRS TX audio level, 1..15 */
    int8_t   pwrTrim[9];    /**< TX power trim, APC DAC steps: VHF L / M / H, UHF L / M / H,
                                 26-30 MHz L / M / H (RM-08: not saved, ui_lowTrim) */
    uint8_t  micAgc;        /**< FM voice TX: AGC of the microphone input on (RM-08, Audio -> MicAGC) */
    uint8_t  aprsDigi;      /**< FM: APRS digipeater mode (protocols/DECODERS/aprs_digi.h), 0 = off */
    uint8_t  aprsKiss;      /**< FM: KISS TNC on the USB serial port */
    uint8_t  aprsTxOk;      /**< FM: an APRS frame may be sent on this channel (txDisable also covers the menus, where the PTT is off) */

    uint16_t rxToneEn : 1,  /**< RX CTC/DCS tone enable        */
             rxTone   : 15; /**< RX CTC/DCS tone               */

    uint16_t txToneEn : 1,  /**< TX CTC/DCS tone enable        */
             txTone   : 15; /**< TX CTC/DCS tone               */

    uint8_t  rxDcs;         /**< RX DCS selection, 0 = off (see core/dcs.h) */
    uint8_t  txDcs;         /**< TX DCS selection, 0 = off (see core/dcs.h) */

    bool     toneEn;
    uint16_t toneHz;        /**< FM: frequency of the tone of the 1750 key, Hz */
    bool     tonePtt;       /**< FM: transmit (with toneEn) while a key holds the 1750 Hz tone, as the PTT would */

    uint8_t  can      : 4,  /**< M17 Channel Access Number     */
             canRxEn  : 1,  /**< M17 Check CAN on RX           */
             _unused  : 3;

    uint32_t dmrDst;        /**< DMR: TX destination, talkgroup or private ID */
    uint8_t  dmrCc;         /**< DMR: colour code (0-15) */
    uint8_t  dmrTs;         /**< DMR: timeslot, 1 or 2 */
    uint8_t  dmrPriv;       /**< DMR: private call (group call otherwise) */
    uint8_t  dmrMode;       /**< DMR: channel access mode (core/settings.h enum dmrMode) */
    uint8_t  dmrRxTs;       /**< DMR: receive timeslot, 1 or 2 (dmrTs: transmit) */

    char     source_address[10];       /**< M17 call source address    */
    char     destination_address[10];  /**< M17 call routing address   */
    bool     invertRxPhase;            /**< M17 RX phase inversion     */
    bool     lsfOk;                    /**  M17 LSF is valid           */
    char     M17_dst[10];              /**  M17 LSF destination        */
    char     M17_src[10];              /**  M17 LSF source             */
    char     M17_link[10];             /**  M17 LSF traffic originator */
    char     M17_refl[10];             /**  M17 LSF reflector module   */
    char     M17_meta_text[53];        /**< M17 Meta Text              */
}
rtxStatus_t;

/**
 * \enum bandwidth Enumeration type defining the current rtx bandwidth.
 */
enum bandwidth
{
    BW_12_5 = 0,    /**< 12.5kHz bandwidth */
    BW_25   = 1     /**< 25kHz bandwidth   */
};

/**
 * \enum opmode Enumeration type defining the current rtx operating mode.
 */
enum opmode
{
    OPMODE_NONE = 0,        /**< No opMode selected */
    OPMODE_FM   = 1,        /**< Analog FM          */
    OPMODE_DMR  = 2,        /**< DMR                */
    OPMODE_M17  = 3,        /**< M17                */
    OPMODE_DECODER = 4      /**< Receive-only decoders (SARSAT, APRS, POCSAG, sondes, SSTV, ISM), see rtx/decoders.h */
};

/**
 * \enum opstatus Enumeration type defining the current rtx operating status.
 */
enum opstatus
{
    OFF = 0,        /**< OFF          */
    RX  = 1,        /**< Receiving    */
    TX  = 2         /**< Transmitting */
};


/**
 * Initialise rtx stage.
 * @param m: pointer to the mutex protecting the shared configuration data
 * structure.
 */
void rtx_init(pthread_mutex_t *m);

/**
 * Shut down rtx stage
 */
void rtx_terminate();

/**
 * Post a new RTX configuration on the internal message queue. Data structure
 * \b must be protected by the same mutex whose pointer has been passed as a
 * parameter to rtx_init(). This driver only copies its content into the internal
 * data structure, eventual garbage collection has to be performed by caller.
 * @param cfg: pointer to a structure containing the new RTX configuration.
 */
void rtx_configure(const rtxStatus_t *cfg);

/**
 * Obtain a copy of the RTX driver's internal status data structure.
 * @return copy of the RTX driver's internal status data structure.
 */
rtxStatus_t rtx_getCurrentStatus();

/**
 * High-level code is in charge of calling this function periodically, since it
 * contains all the RTX management functionalities.
 */
void rtx_task();

/**
 * Get current RSSI in dBm.
 * @return RSSI value in dBm.
 */
rssi_t rtx_getRssi();

/**
 * Strongest RSSI reading of the last ~1.5 s, dBm: the level of a frame that
 * has just been decoded (a short burst is diluted in the 0.5 s mean of
 * rtx_getRssi(), which is also late). Falls back to rtx_getRssi().
 */
rssi_t rtx_getRssiPeak();

/**
 * Filtered noise level of the receiver (AT1846S register 0x1B, low byte):
 * high on hiss, low under a carrier. Used by the squelch.
 */
uint8_t rtx_getNoise();

/**
 * v6 squelch decision (level 0 open, 1..9) with hysteresis.
 *
 * @param level: squelch level.
 * @param open: current state.
 * @return new state.
 */
bool rtx_squelchCheck(uint8_t level, bool open);

/**
 * Noise threshold of a squelch level (open at or below thr - 1, close at
 * thr + 2).
 */
uint8_t rtx_squelchThreshold(uint8_t level);

/**
 * Get current status of the RX squelch. This function is thread-safe and can
 * be called also from threads other than the one running the RTX task.
 * @return true if RX squelch is open.
 */
bool rtx_rxSquelchOpen();

#ifdef __cplusplus
}
#endif

#endif /* RTX_H */
