/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef OPMODE_FM_H
#define OPMODE_FM_H

#include "core/audio_path.h"
#include "core/audio_stream.h"
#include "OpMode.hpp"

/**
 * Specialisation of the OpMode class for the management of analog FM operating
 * mode.
 */

class OpMode_FM : public OpMode
{
public:

    /**
     * Constructor.
     */
    OpMode_FM();

    /**
     * Destructor.
     */
    ~OpMode_FM();

    /**
     * Enable the operating mode.
     *
     * Application must ensure this function is being called when entering the
     * new operating mode and always before the first call of "update".
     */
    virtual void enable() override;

    /**
     * Disable the operating mode. This function ensures that, after being
     * called, the radio, the audio amplifier and the microphone are in OFF state.
     *
     * Application must ensure this function is being called when exiting the
     * current operating mode.
     */
    virtual void disable() override;

    /**
     * Update the internal FSM.
     * Application code has to call this function periodically, to ensure proper
     * functionality.
     *
     * @param status: pointer to the rtxStatus_t structure containing the current
     * RTX status. Internal FSM may change the current value of the opStatus flag.
     * @param newCfg: flag used inform the internal FSM that a new RTX configuration
     * has been applied.
     */
    virtual void update(rtxStatus_t *const status, const bool newCfg) override;

    /**
     * Get the mode identifier corresponding to the OpMode class.
     *
     * @return the corresponding flag from the opmode enum.
     */
    virtual opmode getID() override
    {
        return OPMODE_FM;
    }

    /**
     * Check if RX squelch is open.
     *
     * @return true if RX squelch is open.
     */
    virtual bool rxSquelchOpen() override;

private:

    bool   rfSqlOpen;   ///< Flag for RF squelch status (analog squelch).
    bool   sqlOpen;     ///< Flag for squelch status.
    bool      toneOk   = false;  ///< Filtered tone squelch (CTCSS / DCS) status.
    uint8_t   toneCnt  = 0;      ///< Consecutive polls with the tone flag set.
    long long toneLast = 0;      ///< Tick of the last poll with the tone flag set.

    bool toneFilter(bool raw, bool carrier); ///< Debounce / hold of the tone compare flag.
    void toneReset();
    bool   enterRx;     ///< Flag for RX management.
    pathId rxAudioPath; ///< Audio path ID for RX
    pathId txAudioPath; ///< Audio path ID for TX

    /*
     * Background APRS (UV-K5 v6): on 144-148 MHz the receiver audio is also
     * captured by the ADC and fed to the APRS decoder, frames go to declog.
     */
    void startCapture();
    void stopCapture();
    void startAprs();
    void stopAprs();

    pathId           aprsPath;  ///< RTX -> MCU capture path (APRS, spectrum)
    streamId         aprsId;    ///< Capture stream
    stream_sample_t *aprsBuf;   ///< Circular double buffer
    size_t           aprsHalf;  ///< Samples in half of the buffer
    bool             aprsRun;   ///< Decoder started

    /*
     * APRS beacon transmission (rtx/aprstx.h): AFSK from the MCU to the
     * transmitter, on request or on the beacon timer.
     */
    bool startAprsTx(rtxStatus_t *const status);
    void stepAprsTx(rtxStatus_t *const status);
    void endAprsTx(rtxStatus_t *const status, uint8_t result);
    bool openAprsTx(rtxStatus_t *const status);
    bool startAprsCal(rtxStatus_t *const status, bool key);
    bool startPttTone(rtxStatus_t *const status);
    void endPttTone(rtxStatus_t *const status, bool backToMic);
#ifdef PLATFORM_RD55
    // SSTV picture (rtx/sstvsend.h), on the audio path of the beacon
    bool startSstvTx(rtxStatus_t *const status);
    void stepSstvTx(rtxStatus_t *const status);
    void endSstvTx(rtxStatus_t *const status, uint8_t result);
#endif

    bool             aprsTxOn;   ///< A beacon is on the air
    uint8_t          aprsTxTail; ///< Blocks left to play after the frame
    pathId           aprsTxPath; ///< MCU -> RTX path
    streamId         aprsTxId;   ///< Output stream
    stream_sample_t *aprsTxBuf;  ///< Circular double buffer
    long long        aprsTxT0;   ///< Start of the transmission
    long long        aprsWaitT0; ///< Start of the wait for a clear channel
    long long        beaconNext; ///< Next automatic beacon, 0 = none planned
    uint8_t          beaconMin;  ///< Period the timer was armed with
    bool             sideTone;   ///< The transmission is the 1750 Hz of the key function
    bool             toneLatch;  ///< 1750 Hz stopped with the key still held: wait for its release
    bool             pttTone;    ///< 1750 Hz key during a PTT transmission: tone in place of the microphone
    bool             aprsCal;    ///< The transmission is the calibration tone
    uint8_t          aprsCalLvl; ///< Level the tone was keyed with
    uint32_t         aprsCalPh;  ///< Tone phase
    uint32_t         aprsCalMw;  ///< Carrier only at this power, 0 = 2200 Hz tone
    int8_t           aprsCalTrim[6]; ///< Power trims the carrier was keyed with
};

#endif /* OPMODE_FM_H */
