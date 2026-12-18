/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdlib.h>
#include "emulator/emulator.h"
#include "interfaces/radio.h"
#include <cstdio>
#include <string>

static const rtxStatus_t *rtxCfg = NULL;

void radio_init(const rtxStatus_t *rtxState)
{
    rtxCfg = rtxState;
    puts("radio_linux: init() called");
}

void radio_terminate()
{
    puts("radio_linux: terminate() called");
}

void radio_setOpmode(const enum opmode mode)
{
    std::string mStr(" ");
    if(mode == OPMODE_NONE) mStr = "NONE";
    if(mode == OPMODE_FM)   mStr = "FM";
    if(mode == OPMODE_DMR)  mStr = "DMR";
    if(mode == OPMODE_M17)  mStr = "M17";

    printf("radio_linux: setting opmode to %s\n", mStr.c_str());
}

bool radio_checkRxDigitalSquelch()
{
//     puts("radio_linux: radio_checkRxDigitalSquelch(), returning 'false'");
    return false;
}

void radio_enableRx()
{
    puts("radio_linux: enableRx() called");
}

void radio_enableTx()
{
    puts("radio_linux: enableTx() called");
}

void radio_disableRtx()
{
    puts("radio_linux: disableRtx() called");
}

static freq_t tunedFreq = 0;     // radio_tuneRx(), 0 = configured frequency

void radio_updateConfiguration()
{
    puts("radio_linux: updateConfiguration() called");
    tunedFreq = 0;
}

void radio_tuneRx(freq_t freq)
{
    tunedFreq = freq;
}

uint8_t radio_getNoise()
{
    // emulator: hiss fades as the emulated RSSI rises (FM quieting), on the
    // DM-1701 scale: ~66 without signal, ~4 on a strong one, fast response
    int n = 66 - (static_cast< int >(emulator_state.RSSI) + 125) * 2;
    if(n < 4)  n = 4;
    if(n > 66) n = 66;
    // 12.5 kHz FM: hiss ~55 as on the AT1846S (TYT noise1_th 11 dB lower)
    if((rtxCfg != NULL) && (rtxCfg->opMode == OPMODE_FM) && (rtxCfg->bandwidth == BW_12_5))
        n = 4 + ((n - 4) * 51) / 62;
    return static_cast< uint8_t >(n);
}

rssi_t radio_getRssi()
{
    // Commented to reduce verbosity on Linux
    // printf("radio_linux: requested RSSI at freq %d, returning -100dBm\n", rxFreq);
    // emulator ISM scan: the emulated signal sits on 433.900-433.950 MHz,
    // the other channels read the noise floor
    if((tunedFreq != 0) && ((tunedFreq < 433895000) || (tunedFreq > 433950000)))
        return static_cast< rssi_t >(-126 + (rand() % 3));
    return static_cast< rssi_t >(emulator_state.RSSI);
}

enum opstatus radio_getStatus()
{
    return OFF;
}

// DMR transmission profile of the AT1846S (no radio chip here)
extern "C" void radio_dmrTxProfile(bool tx)
{
    (void) tx;
}

extern "C" uint16_t radio_dmrModIQ(void)
{
    return 0;
}

extern "C" void radio_dmrTxKeying(bool on)
{
    (void) on;
}
