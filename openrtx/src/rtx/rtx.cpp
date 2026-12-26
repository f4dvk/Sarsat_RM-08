/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "core/crumbs.h"
#include "interfaces/radio.h"
#include "hwconfig.h"
#include <string.h>
#include "rtx/rtx.h"
#include "rtx/OpMode_FM.hpp"
#include "rtx/OpMode_M17.hpp"
#include "rtx/OpMode_Decoder.hpp"
#ifndef CONFIG_NO_DMR
#include "rtx/OpMode_DMR.hpp"
#endif

static pthread_mutex_t   *cfgMutex;     // Mutex for incoming config messages
static const rtxStatus_t *newCnf;       // Pointer for incoming config messages
static rtxStatus_t        rtxStatus;    // RTX driver status
static rssi_t             rssi;         // Current RSSI in dBm
static uint8_t            noise;        // Current noise level (squelch)
static bool               reinitFilter; // Flag for RSSI filter re-initialisation
static int32_t            rssiSum;      // Sum of the RSSI readings of the current block

// Raw RSSI readings of the last ~1.5 s (one per rtx cycle), see rtx_getRssiPeak()
#define RSSI_HIST 48
#define RSSI_NONE (-32768)
static int16_t rssiHist[RSSI_HIST];
static uint8_t rssiHistIdx = 0;
static uint8_t            rssiCnt;      // Readings in the current block
static uint8_t            rssiSkip;     // Readings to drop after a reconfiguration

static OpMode  *currMode;               // Pointer to currently active opMode handler
static OpMode     noMode;               // Empty opMode handler for opmode::NONE
static OpMode_FM  fmMode;               // FM mode handler
static OpMode_Decoder decoderMode;       // Receive-only decoders (SARSAT, APRS, ...)
#ifndef CONFIG_NO_DMR
static OpMode_DMR dmrOpMode;             // DMR, reception for now
#endif
#ifdef CONFIG_M17
static OpMode_M17 m17Mode;              // M17 mode handler
#endif


void rtx_init(pthread_mutex_t *m)
{
    // Initialise mutex for configuration access
    cfgMutex = m;
    newCnf   = NULL;

    /*
     * Default initialisation for rtx status
     */
    rtxStatus.opMode        = OPMODE_NONE;
    rtxStatus.bandwidth     = BW_25;
    rtxStatus.txDisable     = 0;
    rtxStatus.opStatus      = OFF;
    rtxStatus.rxFrequency   = 430000000;
    rtxStatus.txFrequency   = 430000000;
    rtxStatus.txPower       = 0.0f;
    rtxStatus.sqlLevel      = 1;
    rtxStatus.sarsatGain    = 12;
    rtxStatus.rxAudioGain   = 15;
    rtxStatus.decoder       = 0;
    rtxStatus.aprsListen    = 0;
    rtxStatus.ismScan       = 0;
    rtxStatus.afSpectrum    = 0;
    rtxStatus.aprsFreq      = 0;
    rtxStatus.fmDiscri      = 0;
    rtxStatus.fmAm          = 0;
    rtxStatus.amBoost       = 6;        // AM_BOOST_DEFAULT (core/settings.h)
    rtxStatus.micGain       = 0;
    rtxStatus.txMcu         = 0;
    rtxStatus.aprsBeacon    = 0;
    rtxStatus.aprsLevel     = 0;
    rtxStatus.aprsTxOk      = 0;
    rtxStatus.aprsDigi      = 0;
    rtxStatus.aprsKiss      = 0;
    rtxStatus.tonePtt       = false;
    rtxStatus.toneHz        = 1750;
    for(uint8_t i = 0; i < RSSI_HIST; i++) rssiHist[i] = RSSI_NONE;
    memset(rtxStatus.pwrTrim, 0, sizeof(rtxStatus.pwrTrim));
    rtxStatus.rxToneEn      = 0;
    rtxStatus.rxTone        = 0;
    rtxStatus.txToneEn      = 0;
    rtxStatus.txTone        = 0;
    rtxStatus.dmrDst        = 9;
    rtxStatus.dmrCc         = 1;
    rtxStatus.dmrTs         = 1;
    rtxStatus.dmrPriv       = 0;
    rtxStatus.dmrMode       = 0;
    rtxStatus.dmrRxTs       = 1;
    rtxStatus.invertRxPhase = false;
    rtxStatus.lsfOk         = false;
    rtxStatus.M17_src[0]    = '\0';
    rtxStatus.M17_dst[0]    = '\0';
    rtxStatus.M17_link[0]   = '\0';
    rtxStatus.M17_refl[0]   = '\0';
    rtxStatus.M17_meta_text[0] = '\0';
    currMode = &noMode;

    /*
     * Initialise low-level platform-specific driver
     */
    radio_init(&rtxStatus);
    radio_updateConfiguration();

    /*
     * Initial value for RSSI filter
     */
    rssi         = radio_getRssi();
    reinitFilter = false;
}

void rtx_terminate()
{
    rtxStatus.opStatus = OFF;
    rtxStatus.opMode   = OPMODE_NONE;
    currMode->disable();
    radio_terminate();
}

void rtx_configure(const rtxStatus_t *cfg)
{
    /*
     * NOTE: an incoming configuration may overwrite a preceding one not yet
     * read by the radio task. This mechanism ensures that the radio driver
     * always gets the most recent configuration.
     */

    pthread_mutex_lock(cfgMutex);
    newCnf = cfg;
    pthread_mutex_unlock(cfgMutex);
}

rtxStatus_t rtx_getCurrentStatus()
{
    return rtxStatus;
}

void rtx_task()
{
    // Check if there is a pending new configuration and, in case, read it.
    crumb(CR_RTX, 1);
    bool reconfigure = false;
    if(pthread_mutex_trylock(cfgMutex) == 0)
    {
        if(newCnf != NULL)
        {
            // Copy new configuration and override opStatus flags
            uint8_t tmp = rtxStatus.opStatus;
            memcpy(&rtxStatus, newCnf, sizeof(rtxStatus_t));
            rtxStatus.opStatus = tmp;

            reconfigure = true;
            newCnf = NULL;
        }

        pthread_mutex_unlock(cfgMutex);
    }

    if(reconfigure)
    {
        // Force TX and RX tone squelch to off for OpModes different from FM.
        if(rtxStatus.opMode != OPMODE_FM)
        {
            rtxStatus.txToneEn = 0;
            rtxStatus.rxToneEn = 0;
        }

        /*
         * Handle change of opMode:
         * - deactivate current opMode and switch operating status to "OFF";
         * - update pointer to current mode handler to the OpMode object for the
         *   selected mode;
         * - enable the new mode handler
         */
        if(currMode->getID() != rtxStatus.opMode)
        {
            // Forward opMode change also to radio driver
            crumb(CR_RTX, 2);
            radio_setOpmode(static_cast< enum opmode >(rtxStatus.opMode));

            crumb(CR_RTX, 3);
            currMode->disable();
            rtxStatus.opStatus = OFF;

            switch(rtxStatus.opMode)
            {
                case OPMODE_NONE: currMode = &noMode;  break;
                case OPMODE_FM:   currMode = &fmMode;  break;
                case OPMODE_DECODER: currMode = &decoderMode; break;
                #ifndef CONFIG_NO_DMR
                case OPMODE_DMR:  currMode = &dmrOpMode; break;
                #endif
                #ifdef CONFIG_M17
                case OPMODE_M17:  currMode = &m17Mode; break;
                #endif
                default:   currMode = &noMode;
            }

            crumb(CR_RTX, 4);
            currMode->enable();
        }

        // Tell radio driver that there was a change in its configuration.
        crumb(CR_RTX, 5);
        radio_updateConfiguration();
    }

    /*
     * RSSI update block, run only when radio is in RX mode.
     *
     * RSSI value is the mean of 16 readings (~0.5 s at 33.3 Hz), the noise
     * goes through a short filter (squelch).
     *
     * The average skips an update step if a new configuration has
     * just been applied. This is a workaround for the AT1846S returning a
     * full-scale RSSI value immediately after one of its parameters changed,
     * thus causing the squelch to open briefly.
     *
     * Also, the RSSI filter is re-initialised every time radio stage is
     * switched back from TX/OFF to RX. This provides a workaround for some
     * radios reporting a full-scale RSSI value when transmitting.
     */
    if(rtxStatus.opStatus == RX)
    {

        if(reconfigure)
        {
            // The AT1846S reads full scale right after a change: restart the
            // average and drop the first reading.
            rssiSum  = 0;
            rssiCnt  = 0;
            rssiSkip = 1;
            // readings of the former frequency are not the level of a frame here
            for(uint8_t i = 0; i < RSSI_HIST; i++) rssiHist[i] = RSSI_NONE;
        }
        else
        {
            rssi_t raw = radio_getRssi();

            if(!reinitFilter)
            {
                noise = (uint8_t) ((3u * radio_getNoise() + noise + 2u) / 4u);

                /*
                 * RSSI shown like the UV-K5 v6: the mean of the readings over
                 * 16 cycles (~0.5 s), published twice a second, so the value
                 * is steady and follows the signal 1:1.
                 */
                if(rssiSkip > 0)
                {
                    rssiSkip--;
                }
                else
                {
                    rssiHist[rssiHistIdx] = (int16_t) raw;
                    rssiHistIdx = (uint8_t) ((rssiHistIdx + 1) % RSSI_HIST);
                    rssiSum += raw;
                    if(++rssiCnt >= 16)
                    {
                        rssi    = (rssiSum + 8) >> 4;   // Round to nearest
                        rssiSum = 0;
                        rssiCnt = 0;
                    }
                }
            }
            else
            {
                rssi  = raw;
                noise = radio_getNoise();
                rssiSum = 0;
                rssiCnt = 0;
                reinitFilter = false;
            }
        }
    }
    else
    {
        // Reinit required if current operating status is TX or OFF
        reinitFilter = true;
    }

    /*
     * Forward the periodic update step to the currently active opMode handler.
     * Call is placed after RSSI update to allow handler's code have a fresh
     * version of the RSSI level.
     */
    crumb(CR_RTX, 6);
    currMode->update(&rtxStatus, reconfigure);
}

rssi_t rtx_getRssi()
{
    return rssi;
}

rssi_t rtx_getRssiPeak()
{
    int16_t best = RSSI_NONE;
    for(uint8_t i = 0; i < RSSI_HIST; i++)
        if(rssiHist[i] > best) best = rssiHist[i];
    return (best == RSSI_NONE) ? rssi : (rssi_t) best;
}

#ifdef PLATFORM_RM08
extern "C" int16_t radio_rm08SecondRssi(void);
#endif

/* level stored with each decoded frame (protocols/DECODERS/declog.c) */
extern "C" int16_t declog_rssiNow(void)
{
    if(rtxStatus.opStatus != RX) return 0;
    #ifdef PLATFORM_RM08
    {
        /* a frame heard by the second receiver carries its level */
        int16_t r2 = radio_rm08SecondRssi();
        if(r2 != 0) return r2;
    }
    #endif
    return (int16_t) rtx_getRssiPeak();
}

uint8_t rtx_getNoise()
{
    return noise;
}

/*
 * Squelch levels of the UV-K5 v6 (0 = open, 1..9), on the AT1846S noise
 * measurement as OpenGD77 does: a real carrier quiets the receiver, plain
 * hiss does not, whatever the RSSI reads without an antenna.
 *
 * Measured on the DM-1701 (2026-11-11, Service -> SqlMes): hiss without
 * antenna ~66, weak audible signal ~62, strong local signal ~4 (+-1), the
 * reading recovers in 0.1 s after a signal. Level 1 opens on the weak
 * signal and closes on the hiss; levels 2..9 are spread down to the strong
 * signal. Open after 3 cycles (90 ms) at or below thr - 1 so that a dip of
 * the hiss does not open it, close as soon as the noise reaches thr + 2.
 * Called every rtx cycle (30 ms).
 */
#ifdef PLATFORM_RM08
/*
 * RM-08 (BK4829, glitch count of register 0x63 times 4): the thresholds
 * found with a generator on a radio of the family that has the same chip
 * and the same squelch code (user, 21/12/2026). The table above opened
 * level 1 at -124 dBm there, on an audio already clear: level 1 now opens
 * at 25 counts or less, then 22, 19, 16, 13, 10, 7, 4, and 1 at level 9
 * (threshold = 4 n + 4, closing at n + 2), from a loose squelch to a tight
 * one. Not measured on the RM-08 itself.
 */
static const uint8_t sqlThr[10] = { 0, 104, 92, 80, 68, 56, 44, 32, 20, 8 };
#else
static const uint8_t sqlThr[10] = { 0, 64, 60, 55, 49, 42, 35, 27, 19, 11 };
#endif

/*
 * 12.5 kHz FM: the AT1846S reads the noise ~11 dB lower (the TYT factory
 * noise1_th, reg 0x48, is 62/60 at 25 kHz and 51/49 at 12.5 kHz), so the
 * hiss sits near 55 and the 25 kHz table left the squelch open. Same levels
 * scaled between the narrow hiss (~55) and a strong signal (~4). The
 * decoder modes always run the chip at 25 kHz (radio_setOpmode).
 */
#ifdef PLATFORM_RM08
/* BK4829: the same counts in 12.5 kHz (not measured apart) */
static const uint8_t sqlThrN[10] = { 0, 104, 92, 80, 68, 56, 44, 32, 20, 8 };
#else
static const uint8_t sqlThrN[10] = { 0, 53, 50, 46, 41, 35, 29, 23, 16, 10 };
#endif

uint8_t rtx_squelchThreshold(uint8_t level)
{
    if(level > 9) level = 9;
    bool narrow = (rtxStatus.opMode == OPMODE_FM) && (rtxStatus.bandwidth == BW_12_5);
    return narrow ? sqlThrN[level] : sqlThr[level];
}

bool rtx_squelchCheck(uint8_t level, bool open)
{
    static uint8_t quiet = 0;         // cycles at or under the open threshold

    if(level == 0) return true;
    int thr = rtx_squelchThreshold(level);

    if(!open)
    {
        if(noise <= thr - 1)
        {
            if(++quiet >= 3)
            {
                quiet = 0;
                return true;
            }
        }
        else quiet = 0;
        return false;
    }

    return (noise < thr + 2);
}

bool rtx_rxSquelchOpen()
{
    return currMode->rxSquelchOpen();
}
