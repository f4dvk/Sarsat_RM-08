/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "interfaces/radio.h"
#include "rtx/OpMode_DMR.hpp"
#include "protocols/DMR/dmr_rx.h"
#include "interfaces/platform.h"
#include "core/state.h"
#include "interfaces/delays.h"
#include "core/crumbs.h"

extern "C" void radio_dmrTxProfile(bool tx);
extern "C" void radio_dmrTxKeying(bool on);

void OpMode_DMR::enable()
{
    // radio_setOpmode(OPMODE_DMR) already ran (rtx.cpp): AT1846S in DMR,
    // 12.5 kHz. The HR_C6000 and the receiver start at the first update.
    started = false;
    freq    = 0;
}

void OpMode_DMR::disable()
{
    if(wakeStep == 2) wakeEnd(true);
    if(wakeStep != 0) dmrrx_wakeCancel();
    wakeStep = 0;
    if(txPrep) dmrrx_rptTxPrepCancel();
    txPrep = false;
    if(txOn)
    {
        radio_dmrTxKeying(false);
        dmrrx_txStop();
        txOn = false;
    }
    if(started) dmrrx_stop();
    started = false;
    radio_disableRtx();
}

void OpMode_DMR::update(rtxStatus_t *const status, const bool newCfg)
{
    // colour code of the channel (or of the DMR menu), when it changes: the
    // keys of the DMR screen may set another one meanwhile
    if(!started || (newCfg && (status->dmrCc != cfgCc)))
    {
        cfgCc = status->dmrCc;
        dmrrx_setCc(cfgCc);
    }

    // channel access mode and timeslots (a mode change restarts the engine)
    if(!started || newCfg)
        dmrrx_setMode(status->dmrMode, status->dmrRxTs, status->dmrTs);

    if(!started)
    {
        crumb(CR_RTX, 10);
        radio_disableRtx();
        radio_enableRx();
        crumb(CR_RTX, 11);
        dmrrx_start(cfgCc);
        crumb(CR_RTX, 12);
        started = true;
        freq    = status->rxFrequency;
        offset  = 0;
        status->opStatus = RX;
    }
    else if(newCfg && (status->rxFrequency != freq))
    {
        // retune only: the HR_C6000 keeps its DMR setup
        radio_disableRtx();
        radio_enableRx();
        freq   = status->rxFrequency;
        offset = 0;
        status->opStatus = RX;
    }

    // DMR transmission: PTT on the main screens, own DMR ID required;
    // destination and call type of the channel contact or of the DMR menu
    // (rtx configuration). Repeater mode: an idle repeater is woken first
    // (one wake-up burst on its input, then its timecode awaited on its
    // output, 600 ms, three tries, as OpenGD77).
    bool ptt = platform_getPttStatus();
    if(ptt && !txOn && !txWait && !txPrep && (wakeStep == 0) && (status->txDisable == 0))
    {
        if((status->dmrMode == DMR_MODE_RPT) && !dmrrx_rptLocked() &&
           (dmr_cfgId(&state.settings) != 0))
        {
            wakeTries = 0;
            wakeStep  = 1;
        }
        else
        {
            beginTx(status);
        }
    }

    // repeater: the receiver acquires the repeater again with the
    // transmitter in passive timing, then the transmission once the
    // timecode is locked (150 ms at least); no lock within 1 s: the repeater
    // went quiet, wake it up
    if(txPrep)
    {
        long long dt = getTick() - txPrepT;
        if(!ptt)
        {
            txPrep = false;
            dmrrx_rptTxPrepCancel();
        }
        else if((dt >= 150) && dmrrx_rptLocked())
        {
            txPrep = false;
            startTx(status);
        }
        else if(dt > 1000)
        {
            txPrep = false;
            dmrrx_rptTxPrepCancel();
            wakeTries = 0;
            wakeStep  = 1;
        }
    }

    if(wakeStep == 1)
    {
        // one CSBK burst on the repeater input
        dmrrx_wakeArm(dmr_cfgId(&state.settings));
        radio_dmrTxProfile(true);
        radio_enableTx();
        radio_dmrTxKeying(true);
        status->opStatus = TX;
        wakeTries++;
        wakeT    = getTick();
        wakeStep = 2;
    }
    else if(wakeStep == 2)
    {
        if(dmrrx_wakeSent() || ((getTick() - wakeT) > 150))
        {
            wakeEnd(true);                  // back on the repeater output
            status->opStatus = RX;
            dmrrx_wakeListen();
            wakeT    = getTick();
            wakeStep = 3;
        }
    }
    else if(wakeStep == 3)
    {
        if(!ptt)
        {
            wakeStep = 0;                   // released while waking
            dmrrx_wakeCancel();
        }
        else if(dmrrx_rptLocked())
        {
            wakeStep = 0;
            beginTx(status);                // the repeater answered
        }
        else if((getTick() - wakeT) > 600)
        {
            if(wakeTries < 3)
            {
                wakeStep = 1;
            }
            else
            {
                wakeStep = 0;
                dmrrx_wakeFailed();         // "NO REPEATER"
                txWait = true;
            }
        }
    }

    if(!ptt && txOn)
    {
        dmrrx_txStop();                     // the chip ends its bursts first
    }
    if(!ptt) txWait = false;
    if(txOn && dmrrx_txDone())
    {
        // bursts sent (or TX aborted): back to reception
        radio_dmrTxKeying(false);
        radio_disableRtx();
        radio_dmrTxProfile(false);
        radio_enableRx();
        dmrrx_txRxBack();
        status->opStatus = RX;
        txOn   = false;
        txWait = ptt;                       // aborted while held: no restart
        freq   = status->rxFrequency;
        offset = 0;
    }

    // fine receive offset of the test screen
    int32_t off = dmrrx_offset();
    if(off != offset)
    {
        offset = off;
        radio_tuneRx((freq_t) ((int32_t) freq + offset));
    }

    crumb(CR_RTX, 13);
    dmrrx_poll(20);
    crumb(CR_RTX, 14);
}

/*
 * Repeater: the HR_C6000 transmitter is enabled in passive timing (0x40 =
 * C3) while the radio still receives the repeater, so that the transmit
 * slot timing is taken from the repeater's bursts before the AT1846S
 * leaves for the input frequency. C3 written together with the switch to
 * TX left that timing free: our bursts landed 6 to 30 ms off the slot,
 * often in the other timeslot (simulated repeater, 2026-11-14).
 */
void OpMode_DMR::beginTx(rtxStatus_t *const status)
{
    if(status->dmrMode == DMR_MODE_RPT)
    {
        dmrrx_rptTxPrep();
        txPrep  = true;
        txPrepT = getTick();
    }
    else
    {
        startTx(status);
    }
}

void OpMode_DMR::startTx(rtxStatus_t *const status)
{
    uint32_t id = dmr_cfgId(&state.settings);
    if(dmrrx_txStart(id, status->dmrDst, status->dmrPriv != 0))
    {
        radio_dmrTxProfile(true);
        radio_enableTx();
        radio_dmrTxKeying(true);            // TDMA: the PA burst by burst
        status->opStatus = TX;
        txOn = true;
    }
    else
    {
        txWait = true;                      // refused: wait for the PTT release
    }
}

void OpMode_DMR::wakeEnd(bool txOff)
{
    if(txOff)
    {
        radio_dmrTxKeying(false);
        radio_disableRtx();
        radio_dmrTxProfile(false);
        radio_enableRx();
    }
}

bool OpMode_DMR::rxSquelchOpen()
{
    return dmrrx_inCall();
}
