/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * OpMode_Decoder.hpp -- receive-only decoder operating mode. The AT1846S is
 * put in its flat "DMR" profile (no voice filter, no de-emphasis), the
 * discriminator output is sampled by the STM32 ADC (AIN_RTX tap, M17 wire)
 * at the rate of the decoder selected by rtxStatus.decoder, and every block
 * is handed to that decoder plug-in (protocols/DECODERS/decoder.h). The
 * speaker keeps monitoring the channel, the PTT is disabled.
 */
#ifndef OPMODE_DECODER_H
#define OPMODE_DECODER_H

#include "core/audio_path.h"
#include "core/audio_stream.h"
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/ismscan.h"
#include "OpMode.hpp"

class OpMode_Decoder : public OpMode
{
public:

    OpMode_Decoder();
    ~OpMode_Decoder();

    virtual void enable() override;
    virtual void disable() override;
    virtual void update(rtxStatus_t *const status, const bool newCfg) override;

    virtual opmode getID() override
    {
        return OPMODE_DECODER;
    }

    virtual bool rxSquelchOpen() override
    {
        return rfSqlOpen;
    }

private:

    void startCapture(uint8_t kind);
    void stopCapture();
    void measureLevel(const stream_sample_t *s, size_t n);

    bool              enterRx;
    bool              rfSqlOpen;
    bool              spkOpen;
    pathId            spkPath;
    pathId            basebandPath;
    streamId          basebandId;
    stream_sample_t  *streamBuf;
    size_t            streamHalf;
    const decoder_t  *dec;
    uint8_t           kind;
    bool              running;

    /* ISM 433 MHz band scan (ismscan.h) */
    void scanStart();
    void scanStop(const rtxStatus_t *status);
    bool scanStep();
    void dwellCheck();

    bool              scanOn;
    bool              dwelling;
    uint8_t           scanCh;
    int8_t            floorDb[ISMSCAN_N];  ///< noise floor per channel, dBm
    uint8_t           busy[ISMSCAN_N];     ///< sweeps to skip (steady carrier)
    long long         sweepT0;
    long long         dwellT0;
    long long         lastCarrier;
    uint32_t          sweepNo;
    uint32_t          validMark;
};

#endif /* OPMODE_DECODER_H */
