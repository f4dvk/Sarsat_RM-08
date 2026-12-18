/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef OPMODE_DMR_H
#define OPMODE_DMR_H

#include "OpMode.hpp"

/**
 * DMR operating mode, reception only for now: protocols/DMR/dmr_rx.h does
 * the HR_C6000 side, the AMBE+2 codec (protocols/DMR/ambe.h) the voice.
 */
class OpMode_DMR : public OpMode
{
public:

    OpMode_DMR() : started(false), freq(0), offset(0), txOn(false), txWait(false), cfgCc(1),
                   wakeStep(0), wakeTries(0), wakeT(0), txPrep(false), txPrepT(0) { }

    virtual ~OpMode_DMR() { }

    virtual void enable() override;

    virtual void disable() override;

    virtual void update(rtxStatus_t *const status, const bool newCfg) override;

    virtual opmode getID() override
    {
        return OPMODE_DMR;
    }

    virtual bool rxSquelchOpen() override;

private:

    bool     started;
    uint32_t freq;
    int32_t  offset;
    bool     txOn;      ///< transmitting (or ending the transmission)
    bool     txWait;    ///< TX refused or aborted: wait for the PTT release
    uint8_t  cfgCc;     ///< colour code last applied from the configuration
    uint8_t  wakeStep;  ///< repeater wake-up: 0 none, 1 sending, 2 listening
    uint8_t  wakeTries; ///< wake-up bursts sent for this PTT
    long long wakeT;    ///< start of the current wake-up step
    bool     txPrep;    ///< repeater: transmitter timing set on the repeater, TX next
    long long txPrepT;  ///< start of that preparation

    void beginTx(rtxStatus_t *const status);
    void startTx(rtxStatus_t *const status);
    void wakeEnd(bool txOff);
};

#endif /* OPMODE_DMR_H */
