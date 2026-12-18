/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "protocols/DECODERS/dec_mem.h"
#include "interfaces/platform.h"
#include "interfaces/delays.h"
#include "interfaces/radio.h"
#include "rtx/OpMode_FM.hpp"
#include "rtx/rtx.h"
#include "rtx/decoders.h"
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"
#include "core/afspec.h"
#include "rtx/fmcap.h"
#include "rtx/aprstx.h"
#include "rtx/aprsmsg.h"
#include "protocols/DECODERS/aprs_tx.h"
#include "protocols/DECODERS/aprs_digi.h"
#include "core/state.h"
#include "core/gps.h"
#ifdef PLATFORM_RD55
#include "drivers/NVM/nvmem_RD55.h"
#include "drivers/SSTV/sstv_image_RD55.h"
#include "protocols/DECODERS/sstv_tx.h"
#include "rtx/sstvsend.h"
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(PLATFORM_TTWRPLUS)
#include "drivers/baseband/AT1846S.h"
#endif

/**
 * \internal
 * On MD-UV3x0 radios the volume knob does not regulate the amplitude of the
 * analog signal towards the audio amplifier but it rather serves to provide a
 * digital value to be fed into the HR_C6000 lineout DAC gain. We thus have to
 * provide the helper function below to keep the real volume level consistent
 * with the knob position.
 */
#if defined(PLATFORM_TTWRPLUS)
void _setVolume()
{
    static uint8_t oldVolume = 0xFF;
    uint8_t volume = platform_getVolumeLevel();

    if(volume == oldVolume)
        return;

    // AT1846S volume control is 4 bit
    AT1846S::instance().setRxAudioGain(volume / 16, volume / 16);
    oldVolume = volume;
}
#endif

/* capture diagnostics (fmcap.h), written by the rtx thread */
static fmcap_stats_t capStats;
#ifdef RD55_TRACE
extern "C" void rd55_trace(char tag, const uint16_t *v, uint8_t n);
extern "C" uint32_t declog_seq(void);
#endif
static long long     capLastGet = 0;

extern "C" void fmcap_getStats(fmcap_stats_t *s)
{
    *s = capStats;
}

/* clipping: the RM-08 input stops at ~3100 counts (ADC_TAP_TOP), not at
 * the ADC full scale; it clips at 0 first (rest 1208) */
#ifdef PLATFORM_RM08
#define CAP_CLIP_HI ((int32_t) ADC_TAP_TOP - 40)
#else
#define CAP_CLIP_HI 4087
#endif

/* returns the number of clipped samples */
static uint32_t capLevel(const stream_sample_t *d, size_t n)
{
    if(n == 0) return 0;
    int32_t sum = 0;
    for(size_t i = 0; i < n; i++) sum += d[i];
    int32_t mean = sum / (int32_t) n;
    int64_t sq = 0;
    int32_t pk = 0;
    uint32_t clip = 0;
    for(size_t i = 0; i < n; i++)
    {
        int32_t v = d[i] - mean;
        sq += (int64_t) v * v;
        if(v < 0) v = -v;
        if(v > pk) pk = v;
        if((d[i] <= 8) || (d[i] >= CAP_CLIP_HI)) clip++;
    }
    uint32_t ms = (uint32_t) (sq / (int64_t) n), r = 0;
    while((r + 1) * (r + 1) <= ms) r++;         /* small: sqrt by steps is fine */
    capStats.rms  = (uint16_t) r;
    capStats.peak = (uint16_t) pk;
    capStats.dc   = (uint16_t) mean;
    capStats.clip = (uint8_t) ((clip * 100) / n);
    return clip;
}

/*
 * APRS beacon transmission, see rtx/aprstx.h. 24 kHz, 20 samples per bit,
 * 40 ms blocks: the output stream paces the update loop while on the air.
 */
static const uint32_t APRS_TX_RATE = 24000;
static const size_t   APRS_TX_HALF = 960;
static const uint16_t APRS_TX_DELAY_MS   = 300;     // flags ahead of the frame
static const long long APRS_TX_MAX_MS    = 4500;    // a beacon is ~1 s, a repeated frame up to ~2.5 s: safety stop
static const long long APRS_WAIT_MS      = 10000;   // wait for a clear channel
static const long long APRS_FIRST_MS     = 30000;   // first automatic beacon
static const long long APRS_RETRY_MS     = 60000;   // beacon again after a busy channel
static const long long APRS_CAL_MAX_MS   = 60000;   // calibration tone: safety stop
static const int16_t   APRS_TX_AMP       = 30000;   // 2200 Hz peak, full scale for the PWM
// 1750 Hz key: the tone on the same path as the AFSK, at its own fixed input
// gain (+9 dB, TONE_KEY_LVL; the former AprCal default). 28 kHz = exactly 16 samples per cycle.
// Level like an AT-D878 (2.85 kHz measured), which opens a repeater that a
// 1.1 kHz tone at 1750 Hz did not open (2026-11-15: a Yaesu FT-2D opens it
// with 1.1 kHz, but at 1736 Hz). The HR_C6000 limits the deviation near
// 3 kHz, the level is not proportional up there (LibreSDR, steady part of
// the tone): 28500 -> 3.07 kHz, 26450 -> 2.99 kHz; the linear law (1.29 kHz
// at 30000 with 9 dB less gain) would give 3.46 and 3.21 kHz. 24200 is the
// estimate for 2.85 kHz.
static const int16_t   TONE_KEY_AMP      = 24200;
static const uint32_t  TONE_KEY_RATE     = 28000;
static const long long TONE_KEY_MAX_MS   = 30000;   // safety stop, then the key must be released

const char *const aprsSymNames[APRS_SYM_N] =
{
    "Person", "Car", "House", "Bike", "Moto", "Truck", "Van", "Boat",
    "Yagi", "Digi", "Dot", "X"
};
const char aprsSymCodes[APRS_SYM_N][2] =
{
    {'/', '['}, {'/', '>'}, {'/', '-'}, {'/', 'b'}, {'/', '<'}, {'/', 'k'},
    {'/', 'v'}, {'/', 'Y'}, {'/', 'y'}, {'/', '#'}, {'/', '/'}, {'/', '.'}
};
const uint8_t aprsBeaconMin[APRS_BCN_N] = {0, 1, 2, 5, 10, 30, 60};

#ifdef PLATFORM_RD55
/*
 * SmartBeaconing (HamHUD), as in the Sarsat UV-K5 / RP2040 firmware: the
 * beacon rate follows the GPS speed, and a change of course sends one more
 * ("corner pegging"). Profiles: low and high speed km/h, slow and fast rate
 * s, turn angle deg, turn slope, minimum time between two turn beacons s.
 * Without a GPS fix the beacon falls back to the slow rate, fixed.
 */
static const uint16_t sbProf[2][7] = {
    { 5, 90, 1200, 30, 25, 255, 25 },       // car
    { 2,  8,  600, 90, 35,  80, 45 },       // on foot
};
static long long sbLast    = 0;             // last beacon decided
static int16_t   sbCourse  = 0;             // course at that beacon
static long long sbFirstAt = 0;             // first beacon after the setting or the start
static long long sbHold    = 0;             // not before, after a busy channel
static bool      sbPending = false;         // a beacon is due, waiting for the channel

static bool sbLiveFix()
{
    return state.settings.gps_enabled &&
           (state.gps_data.fix_quality != FIX_QUALITY_NO_FIX) &&
           (state.gps_data.fix_quality != FIX_QUALITY_ESTIMATED);
}

static bool sbDue(const uint16_t *p, long long now)
{
    uint32_t v   = state.gps_data.speed;
    uint32_t sec = (uint32_t) ((now - sbLast) / 1000);
    int16_t  crs = state.gps_data.tmg_true;

    uint32_t rate = (v <= p[0]) ? p[2] : (v >= p[1]) ? p[3] : ((uint32_t) p[3] * p[1]) / v;
    bool due = (sec >= rate);

    if(!due && (v > p[0]) && (sec >= p[6]))
    {
        int16_t dc = (int16_t) (crs - sbCourse);
        if(dc < -180) dc += 360; else if(dc > 180) dc -= 360;
        if(dc < 0) dc = (int16_t) -dc;
        if(dc >= (int16_t) (p[4] + p[5] / v)) due = true;
    }

    if(due) { sbLast = now; sbCourse = crs; }
    return due;
}
#endif

static volatile bool    aprsTxReq   = false;
static volatile uint8_t aprsTxState = APRSTX_IDLE;
static volatile uint16_t aprsTxCount = 0;
static uint8_t          aprsTxFrame[APRS_TX_MAX_FRAME];
static afsk_tx_t        aprsAfsk;
static void keyAprsTx(rtxStatus_t *const status, uint32_t mW = 0, bool tone = false);

// frequency of the 1750 key tone (Service -> Tone), kept inside 1650..1850 Hz
static uint32_t toneHz(const rtxStatus_t *status)
{
    uint32_t f = status->toneHz;
    return ((f < 1650) || (f > 1850)) ? 1750 : f;
}

// audio source of a running transmission, from status->txMcu (radio_UV3x0.cpp)
#ifdef PLATFORM_RD55
extern "C" bool radio_rd55ChannelBusy(freq_t freq, uint8_t thr);
#endif
#ifdef PLATFORM_RM08
/* the tone squelch of the VFO the speaker plays, the watch included */
extern "C" bool radio_rm08ToneOn(void);
// RM-08: the APRS tones made by Tone1 of the BK4829 (radio_RM08.c), as the
// UV-K5 ports of the RP2040 project; the frame needs no audio buffer
extern "C" void radio_rm08BkTone(uint16_t hz);
extern "C" bool radio_rm08AfskStart(afsk_tx_t *t);
extern "C" bool radio_rm08AfskDone(void);
extern "C" void radio_rm08AfskStop(void);
static bool aprsBk = false;             // the frame on the air goes by Tone1
#endif
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0) || defined(PLATFORM_RD55)
extern "C" void radio_txAudioSource(void);
#ifdef PLATFORM_RM08
extern "C" void radio_rm08DtmfPoll(void);
#endif
#else
static void radio_txAudioSource(void) { }
#endif

/*
 * Frames to transmit other than the beacon: one repeated by the digipeater,
 * or one received from a KISS client on the USB serial port. One slot: it is
 * free again once the frame has been sent (or given up, channel busy).
 */
static uint8_t          aprsQFrame[330];
static volatile uint16_t aprsQLen   = 0;
static bool             aprsQOnAir  = false;
static uint8_t          aprsQSrc    = 0;       // 0 digi/KISS, 1 ack, 2 report
static aprs_digi_t      aprsDigiSt;
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
static kiss_rx_t        aprsKissRx;     // only where a USB serial port exists
#endif
static uint8_t          aprsDigiMode = 0;       // copies of the rtx status for the tap
static bool             aprsKissOn   = false;

// USB serial port (STM32 targets); the emulator has none
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
extern "C" {
ssize_t vcom_writeBlock(const void *buf, size_t len);
ssize_t vcom_readBlock(void *buf, size_t len);
bool    vcom_configured(void);
bool    vcom_reading(void);
}
static bool kissHost() { return vcom_configured() && vcom_reading(); }
#else
static ssize_t vcom_writeBlock(const void *buf, size_t len) { (void) buf; return (ssize_t) len; }
__attribute__((unused)) static ssize_t vcom_readBlock(void *buf, size_t len) { (void) buf; (void) len; return 0; }
static bool kissHost() { return false; }
#endif

// every intact frame heard by the background APRS decoder (rtx thread)
static void aprsFrameTap(const uint8_t *ax25, int len)
{
    if(aprsKissOn && kissHost())
    {
        static uint8_t k[2 * 330 + 4];
        int n = kiss_encode(ax25, len, k, sizeof(k));
        if(n > 0) vcom_writeBlock(k, (size_t) n);
    }
    if((aprsDigiMode != 0) && (aprsQLen == 0) && aprstx_callOk(state.settings.callsign))
    {
        int n = aprs_digi_process(&aprsDigiSt, aprsDigiMode, state.settings.callsign,
                                  aprs_cfgSsid(&state.settings), ax25, len,
                                  (uint32_t) getTick(), aprsQFrame, sizeof(aprsQFrame));
        if(n > 0) { aprsQLen = (uint16_t) n; aprsQSrc = 0; }
    }
}

/* when the next beacon is due (getTick, 0 = no beacon on the timer), for the
 * screen: the user interface shows the countdown */
static volatile long long aprsBcnAt = 0;

extern "C" bool aprstx_nextIn(uint32_t *secs)
{
    long long at = aprsBcnAt;
    if(at == 0) return false;
    long long left = at - getTick();
    if(left < 0) left = 0;
    if(secs != NULL) *secs = (uint32_t) ((left + 999) / 1000);
    return true;
}

/* what the digipeater did with the last frame, read by the user interface
 * (pop-up and APRS menu) */
extern "C" bool aprstx_digiTake(char *txt, int cap)
{
    uint32_t at = aprsDigiSt.last_at;
    if(at == 0) return false;
    aprsDigiSt.last_at = 0;                     /* reported once */
    if(((uint32_t) getTick() - at) > 2000u) return false;
    snprintf(txt, (size_t) cap, "%s", aprsDigiSt.last);
    return true;
}

extern "C" void aprstx_digiStats(uint32_t *repeated, uint32_t *dupes)
{
    if(repeated != NULL) *repeated = aprsDigiSt.n_repeated;
    if(dupes    != NULL) *dupes    = aprsDigiSt.n_dupes;
}

static volatile bool    aprsCalReq  = false;
static volatile bool    aprsCalAir  = false;

static volatile uint32_t aprsCalMwReq = 0;      // carrier only, mW (0: 2200 Hz tone)

extern "C" void aprstx_cal(bool on)
{
    aprsCalMwReq = 0;
    aprsCalReq   = on;
}

extern "C" void aprstx_carrier(uint32_t mW)
{
    aprsCalMwReq = mW;
    aprsCalReq   = (mW != 0);
}

extern "C" bool aprstx_calOn(void)
{
    return aprsCalAir;
}

/* identity and position of the report messages (rtx/aprsmsg.h): the same
 * resolution as the beacon, GPS fix first on the RD-55, manual Lat/Lon else */
extern "C" const char *aprsmsg_cfgCall(void)
{
    return state.settings.callsign;
}

extern "C" uint8_t aprsmsg_cfgSsid(void)
{
    return aprs_cfgSsid(&state.settings);
}

extern "C" bool aprsmsg_cfgPos(int32_t *lat_e5, int32_t *lon_e5)
{
    int32_t latCm, lonCm;
    bool ok = aprs_cfgPos(&state.settings, &latCm, &lonCm);
    if(ok)
    {
        *lat_e5 = latCm * 50 / 3;           // 0.01 arcmin -> 1e-5 degree
        *lon_e5 = lonCm * 50 / 3;
    }
#ifdef PLATFORM_RD55
    if(state.settings.gps_enabled &&
       (state.gps_data.fix_quality != FIX_QUALITY_NO_FIX) &&
       (state.gps_data.fix_quality != FIX_QUALITY_ESTIMATED))
    {
        int32_t la = state.gps_data.latitude, lo = state.gps_data.longitude;
        if((la != 0) || (lo != 0))
        {
            *lat_e5 = la / 10;              // 1e-6 -> 1e-5 degree
            *lon_e5 = lo / 10;
            ok      = true;
        }
    }
#endif
    return ok;
}

extern "C" uint8_t aprsmsg_cfgPath(void)
{
    return (state.settings.aprs_cfg >> 4) & 0x03;
}

extern "C" void aprstx_request(void)
{
    aprsTxState = APRSTX_WAIT;
    aprsTxReq   = true;
}

extern "C" uint8_t aprstx_state(void)
{
    return aprsTxState;
}

extern "C" uint16_t aprstx_count(void)
{
    return aprsTxCount;
}

#ifdef PLATFORM_RD55
/*
 * SSTV picture transmission (rtx/sstvsend.h). It borrows the transmit side of
 * the APRS beacon (buffer, MCU -> RTX path, stream) and goes out like the
 * 1750 Hz key: on the frequency in use, with its power and its tone, at the
 * fixed deviation of the key. 32 kHz divides the 128 MHz of the timer
 * exactly: the lines keep their length, the picture does not lean.
 */
static const uint32_t  SSTV_RATE   = 32000;
static const long long SSTV_MAX_MS = 150000;    // PD120 lasts 127 s: safety stop
// Blocks of 75 ms: the thread has one block of time to make the next one,
// which now and then means decoding a strip of a JPEG picture read from the
// external flash. Longer blocks would not leave room for that picture: block
// buffer, working rows and JPEG strip share the 32 KB of the decoder arena.
static const size_t    SSTV_HALF    = 2400;
static const long long SSTV_HALF_MS = 75;
static volatile uint16_t sstvLate = 0;          // blocks made too late
static long long        sstvStepT = 0;
// The audio is kept in step with the stream: block n goes in the half that
// plays n-th, whatever the number of times the thread came by. Counting the
// calls instead let the picture run ahead of the stream now and then (lines
// too short, LibreSDR 2026-11-17, once the screen was off).
static uint32_t         sstvMade  = 0;          // blocks made
static volatile uint16_t sstvEarly = 0;         // calls with nothing to make
static volatile int16_t  sstvLost  = 0;         // ms the stream fell behind the clock
extern "C" uint32_t rd55dac_halves();
extern "C" uint32_t rd55dac_ticks();

static volatile bool    sstvReq   = false;
static volatile bool    sstvStop  = false;
static volatile uint8_t sstvMode  = 0;
static volatile uint8_t sstvState = SSTVSEND_IDLE;
static volatile uint8_t sstvPct   = 0;
static bool             sstvOn    = false;      // the transmission is a picture
static sstv_tx_t       *sstv      = NULL;       // with its working rows behind
static freq_t           sstvFreq  = 0;
#ifdef PLATFORM_RM08
/*
 * RM-08: the picture made by Tone1 of the BK4829, as its APRS frames, at the
 * same deviation (radio_RM08.c, AFSK_DEV): no DAC stream. The tones go in a
 * queue the driver plays on TMR5 at 2 MHz; the thread keeps it full (at
 * least 0.36 s ahead, the shortest points of PD120) and decodes the JPEG
 * strips ahead in between.
 */
extern "C" void     radio_rm08SstvOpen(uint32_t *q, uint16_t size);
extern "C" uint16_t radio_rm08SstvRoom(void);
extern "C" void     radio_rm08SstvPut(const uint32_t *e, uint16_t n);
extern "C" bool     radio_rm08SstvGo(void);
extern "C" void     radio_rm08SstvEnd(void);
extern "C" bool     radio_rm08SstvDone(void);
extern "C" uint32_t radio_rm08SstvStats(void);
static const uint32_t SSTV_BK_RATE  = 2000000;  // TMR5 ticks
static const uint16_t SSTV_BK_Q     = 2400;     // 9.6 KB, as the DAC blocks
static const uint32_t SSTV_BK_PIECE = 20000;    // 10 ms: longer tones cut
static uint32_t        *sstvQ       = NULL;
static uint16_t         sstvBkW     = 0;        // word of the tone being queued
static uint32_t         sstvBkLeft  = 0;        // and its ticks not queued yet
static bool             sstvBkEnd   = false;    // the last tone is queued
// once per picture or slow anyway: out of the fast part of the flash
#define SSTV_COLD __attribute__((section(".restext.sstvbk"), noinline))

// the queue topped up from the generator
SSTV_COLD static void sstvBkFeed(void)
{
    uint32_t e[64];
    uint16_t room = radio_rm08SstvRoom();
    while((room != 0) && !sstvBkEnd)
    {
        uint16_t n = 0;
        while((n < 64) && (n < room))
        {
            if(sstvBkLeft == 0)
            {
                uint32_t hz, len;
                if(!sstvtx_nextTone(sstv, &hz, &len))
                {
                    sstvBkEnd = true;
                    break;
                }
                uint16_t w = (hz == 0) ? 0 : sstvtx_bkWord(hz);
                sstvBkW    = ((hz != 0) && (w == 0)) ? 1 : w;
                sstvBkLeft = len;
            }
            uint32_t pc = (sstvBkLeft > SSTV_BK_PIECE) ? SSTV_BK_PIECE : sstvBkLeft;
            e[n++] = ((uint32_t) sstvBkW << 16) | pc;
            sstvBkLeft -= pc;
        }
        if(n != 0) radio_rm08SstvPut(e, n);
        room -= n;
    }
    if(sstvBkEnd) radio_rm08SstvEnd();
}
#endif

extern "C" void sstvsend_request(uint8_t mode)
{
    sstvMode = (mode < SSTV_MODE_N) ? mode : 0;
    sstvStop = false;
    sstvPct  = 0;
    sstvReq  = true;
}

extern "C" void sstvsend_stop(void)
{
    sstvReq  = false;
    sstvStop = true;
}

extern "C" uint8_t sstvsend_state(void)
{
    return sstvState;
}

extern "C" uint8_t sstvsend_percent(void)
{
    return sstvPct;
}

extern "C" uint16_t sstvsend_late(void)
{
    return sstvLate;
}

extern "C" uint16_t sstvsend_early(void)
{
    return sstvEarly;
}

extern "C" int16_t sstvsend_lostMs(void)
{
    return sstvLost;
}

/*
 * The rows sent, for the screen: the transmitter keeps the last few rows it
 * made, 160 points across in RGB565, and the screen shows them as they go
 * out. The screen decoding the JPEG a second time during the transmission
 * left the transmitter late (stripes on the picture received); without it
 * it showed a plain band (user, 2026-12-07). In the decoder arena, with the
 * rest of the transmission.
 */
#define SSTV_PV_W 160
#define SSTV_PV_N 4
typedef struct
{
    uint16_t h;                         /* rows of the picture sent       */
    uint32_t seq;
    uint32_t at[SSTV_PV_N];             /* 0: empty                       */
    uint16_t y[SSTV_PV_N];              /* row of the picture             */
    uint16_t px[SSTV_PV_N][SSTV_PV_W];
}
sstvPv_t;
static sstvPv_t *volatile sstvPv = NULL;

static void sstvTxRow(uint16_t y, uint16_t w, uint16_t h, uint8_t *r, uint8_t *g, uint8_t *b)
{
    sstvimg_row(y, w, h, r, g, b);
    sstvPv_t *p = sstvPv;
    if((p == NULL) || (w < SSTV_PV_W)) return;
    uint8_t  i    = (uint8_t) (p->seq % SSTV_PV_N);
    uint16_t step = (uint16_t) (w / SSTV_PV_W);
    p->at[i] = 0;                       /* being written */
    for(uint16_t x = 0; x < SSTV_PV_W; x++)
    {
        uint16_t k = (uint16_t) (x * step);
        p->px[i][x] = (uint16_t) (((r[k] >> 3) << 11) | ((g[k] >> 2) << 5) | (b[k] >> 3));
    }
    p->y[i]  = y;
    p->h     = h;
    p->seq++;
    p->at[i] = p->seq;
}

/* screen row sy of `rows` (the picture shown 160 points across): true with
 * its points when the transmitter has made it and still has it */
extern "C" bool sstvsend_previewRow(uint16_t sy, uint16_t rows, uint16_t *out)
{
    sstvPv_t *p = sstvPv;
    if((p == NULL) || (p->h == 0) || (rows == 0)) return false;
    for(uint8_t i = 0; i < SSTV_PV_N; i++)
    {
        uint32_t at = p->at[i];
        if((at == 0) || (((uint32_t) p->y[i] * rows) / p->h != sy)) continue;
        memcpy(out, p->px[i], sizeof(p->px[i]));
        return p->at[i] == at;          /* not rewritten meanwhile */
    }
    return false;
}

#ifdef PLATFORM_RM08
SSTV_COLD bool OpMode_FM::startSstvTx(rtxStatus_t *const status)
{
    aprsBk = true;                          // openAprsTx: the path only
    if(!openAprsTx(status)) return false;

    // the queue, then the memory a JPEG picture needs; without it when it
    // does not fit (the logo of the firmware goes out instead)
    sstvQ = (uint32_t *) dec_alloc(SSTV_BK_Q * sizeof(uint32_t));
    size_t imgMem = SSTVIMG_MEM_TX;
    sstv = (sstvQ == NULL) ? NULL
         : (sstv_tx_t *) dec_alloc(sizeof(sstv_tx_t) + SSTV_WORK_BYTES + imgMem);
    if((sstv == NULL) && (sstvQ != NULL))
    {
        imgMem = 0;
        sstv   = (sstv_tx_t *) dec_alloc(sizeof(sstv_tx_t) + SSTV_WORK_BYTES);
    }
    if(sstv == NULL)
    {
        audioPath_release(aprsTxPath);
        aprsTxPath = -1;
        dec_free(sstvQ);
        sstvQ   = NULL;
        aprsBk  = false;
        enterRx = true;
        status->opStatus = OFF;
        return false;
    }

    uint8_t *work = (uint8_t *) (sstv + 1);
    uint16_t picW = SSTV_W, picH = SSTV_H;
    sstvtx_size(sstvMode, &picW, &picH);
    sstvimg_begin(state.settings.callsign, state.settings.sstv_noband == 0,
                  (imgMem != 0) ? (void *) (work + SSTV_WORK_BYTES) : NULL, imgMem, picW);
    sstvPv = (sstvPv_t *) dec_alloc(sizeof(sstvPv_t));     /* may not fit: no rows shown */
    if(sstvPv != NULL) memset(sstvPv, 0, sizeof(sstvPv_t));
    sstvtx_begin(sstv, sstvMode, SSTV_BK_RATE, TONE_KEY_AMP, sstvTxRow, work);
    sstv->pf = sstvimg_prefetchRow;     /* JPEG decoded ahead in the idle steps */

    // the queue full before the carrier
    sstvBkLeft = 0;
    sstvBkEnd  = false;
    radio_rm08SstvOpen(sstvQ, SSTV_BK_Q);
    sstvBkFeed();
    sstvMade  = 0;
    sstvEarly = 0;
    sstvLost  = 0;

    // carrier with Tone1 on (the leader tone), as the key tone: on the
    // frequency in use; the queue starts with the carrier alone
    sstvFreq = status->txFrequency;
    radio_rm08BkTone(1900);
    keyAprsTx(status, 0, true);
    bool ok  = radio_rm08SstvGo();
    aprsTxId = -1;

    status->opStatus = TX;
    aprsTxOn   = true;
    aprsCal    = true;          // not a beacon: its state and count are left alone
    sideTone   = false;
    sstvOn     = true;
    aprsTxTail = 0;
    aprsTxT0   = getTick();
    sstvStepT  = aprsTxT0;
    sstvLate   = 0;
    sstvPct    = 0;
    sstvState  = SSTVSEND_TX;
    if(!ok) endSstvTx(status, SSTVSEND_FAIL);
    return aprsTxOn;
}

SSTV_COLD void OpMode_FM::stepSstvTx(rtxStatus_t *const status)
{
    // stopped from the menu, by the PTT or by a change of frequency
    if(sstvStop || platform_getPttStatus() || (status->txFrequency != sstvFreq))
    {
        endSstvTx(status, SSTVSEND_STOPPED);
        return;
    }
    if(((getTick() - aprsTxT0) > SSTV_MAX_MS) ||
       (audioPath_getStatus(aprsTxPath) != PATH_OPEN))
    {
        endSstvTx(status, SSTVSEND_FAIL);
        return;
    }
    if(sstvBkEnd && radio_rm08SstvDone())
    {
        endSstvTx(status, SSTVSEND_SENT);
        return;
    }

    sstvBkFeed();
    sstvPct = sstvtx_percent(sstv);
    // tones the driver came too late for, or found missing (the line moves)
    uint32_t st = radio_rm08SstvStats();
    uint32_t nl = (st >> 16) + (st & 0xFFFFu);
    sstvLate  = (uint16_t) ((nl > 999) ? 999 : nl);
    sstvEarly = (uint16_t) (((st & 0xFFFFu) > 999) ? 999 : (st & 0xFFFFu));
    sstvStepT = getTick();

    // the JPEG ahead: one strip part a pass, two during the leader (a
    // cropped picture may need the top strips before its first line)
    if(!sstvBkEnd && sstvtx_prefetch(sstv) && (sstv->stage < 2))
        sstvtx_prefetch(sstv);
    sleepFor(0u, 20u);
}
#else
bool OpMode_FM::startSstvTx(rtxStatus_t *const status)
{
    if(!openAprsTx(status)) return false;

    // a longer buffer than the one of the beacon
    dec_free(aprsTxBuf);
    aprsTxBuf = (stream_sample_t *) dec_alloc(2 * SSTV_HALF * sizeof(stream_sample_t));
    // with the memory a JPEG picture needs; without it when it does not fit
    // (the logo of the firmware goes out instead)
    size_t imgMem = SSTVIMG_MEM_TX;
    sstv = (aprsTxBuf == NULL) ? NULL
         : (sstv_tx_t *) dec_alloc(sizeof(sstv_tx_t) + SSTV_WORK_BYTES + imgMem);
    if((sstv == NULL) && (aprsTxBuf != NULL))
    {
        imgMem = 0;
        sstv   = (sstv_tx_t *) dec_alloc(sizeof(sstv_tx_t) + SSTV_WORK_BYTES);
    }
    if(sstv == NULL)
    {
        audioPath_release(aprsTxPath);
        aprsTxPath = -1;
        dec_free(aprsTxBuf);
        aprsTxBuf = NULL;
        enterRx   = true;
        status->opStatus = OFF;
        return false;
    }

    uint8_t *work = (uint8_t *) (sstv + 1);
    uint16_t picW = SSTV_W, picH = SSTV_H;
    sstvtx_size(sstvMode, &picW, &picH);
    sstvimg_begin(state.settings.callsign, state.settings.sstv_noband == 0,
                  (imgMem != 0) ? (void *) (work + SSTV_WORK_BYTES) : NULL, imgMem, picW);
    sstvPv = (sstvPv_t *) dec_alloc(sizeof(sstvPv_t));     /* may not fit: no rows shown */
    if(sstvPv != NULL) memset(sstvPv, 0, sizeof(sstvPv_t));
    sstvtx_begin(sstv, sstvMode, SSTV_RATE, TONE_KEY_AMP, sstvTxRow, work);
    sstv->pf = sstvimg_prefetchRow;     /* JPEG decoded ahead in the idle steps */

    // the first two blocks ready before the carrier
    sstvtx_fill(sstv, aprsTxBuf, SSTV_HALF);
    sstvtx_fill(sstv, aprsTxBuf + SSTV_HALF, SSTV_HALF);
    sstvMade  = 2;
    sstvEarly = 0;
    sstvLost  = 0;

    sstvFreq = status->txFrequency;
    keyAprsTx(status, 0, true);
    aprsTxId = audioStream_start(aprsTxPath, aprsTxBuf, 2 * SSTV_HALF,
                                 SSTV_RATE, STREAM_OUTPUT | BUF_CIRC_DOUBLE);

    status->opStatus = TX;
    aprsTxOn   = true;
    aprsCal    = true;          // not a beacon: its state and count are left alone
    sideTone   = false;
    sstvOn     = true;
    aprsTxTail = 0;
    aprsTxT0   = getTick();
    sstvStepT  = aprsTxT0;
    sstvLate   = 0;
    sstvPct    = 0;
    sstvState  = SSTVSEND_TX;
    if(aprsTxId < 0) endSstvTx(status, SSTVSEND_FAIL);
    return aprsTxOn;
}

void OpMode_FM::stepSstvTx(rtxStatus_t *const status)
{
    // stopped from the menu, by the PTT or by a change of frequency
    if(sstvStop || platform_getPttStatus() || (status->txFrequency != sstvFreq))
    {
        endSstvTx(status, SSTVSEND_STOPPED);
        return;
    }
    if(((getTick() - aprsTxT0) > SSTV_MAX_MS) ||
       (audioPath_getStatus(aprsTxPath) != PATH_OPEN))
    {
        endSstvTx(status, SSTVSEND_FAIL);
        return;
    }

    stream_sample_t *idle = outputStream_getIdleBuffer(aprsTxId);
    if(idle == NULL)
    {
        endSstvTx(status, SSTVSEND_FAIL);
        return;
    }

    // the half that is free takes block (halves played + 1); read again if
    // the stream moved on meanwhile
    uint32_t h = rd55dac_halves();
    idle = outputStream_getIdleBuffer(aprsTxId);
    if(rd55dac_halves() != h)
    {
        h    = rd55dac_halves();
        idle = outputStream_getIdleBuffer(aprsTxId);
    }

    // the stream against the clock: samples it did not play
    long long now = getTick();
    long long gap = (now - aprsTxT0) - (long long) (rd55dac_ticks() / (SSTV_RATE / 1000));
    if(gap > sstvLost) sstvLost = (int16_t) ((gap > 30000) ? 30000 : gap);
    sstvStepT = now;

    if(sstvMade > h + 1)
    {
        // that half already has its block: nothing to make this time --
        // decode the next line's JPEG strip ahead (one per pass, bounded;
        // two during the leader, where a cropped picture may need the top
        // strips decoded before its first line)
        if(sstvEarly < 999) sstvEarly++;
        if(sstvtx_prefetch(sstv) && (sstv->stage < 2))
            sstvtx_prefetch(sstv);
    }
    else if(aprsTxTail == 0)
    {
        // blocks the thread came too late for are dropped: back in step
        int n = (int) SSTV_HALF;
        while((sstvMade < h + 1) && (n == (int) SSTV_HALF))
        {
            n = sstvtx_fill(sstv, idle, SSTV_HALF);
            sstvMade++;
            if(sstvLate < 999) sstvLate++;
        }
        if(n == (int) SSTV_HALF)
        {
            n = sstvtx_fill(sstv, idle, SSTV_HALF);
            sstvMade++;
        }
        sstvPct = sstvtx_percent(sstv);
        if(n < (int) SSTV_HALF) aprsTxTail = 1;      // this block, then stop
        // the JPEG ahead now, in what is left of the block being played: the
        // wait below took all of it, the idle branch above hardly ever ran,
        // and the strips were decoded whole inside the fills -- 23 late
        // blocks, stripes (2026-12-07). One part per block: fill + part
        // stays under 55 ms of the 75 (console bench J).
        else (void) sstvtx_prefetch(sstv);
    }
    else
    {
        memset(idle, 0, SSTV_HALF * sizeof(stream_sample_t));
        outputStream_sync(aprsTxId, true);
        endSstvTx(status, SSTVSEND_SENT);
        return;
    }

    // waits for the block being played: 75 ms
    if(outputStream_sync(aprsTxId, true) == false)
        sleepFor(0u, 40u);
}
#endif

void OpMode_FM::endSstvTx(rtxStatus_t *const status, uint8_t result)
{
#ifdef PLATFORM_RM08
    // the queue first: the interrupt of the driver reads it
    radio_rm08AfskStop();
    dec_free(sstvQ);
    sstvQ = NULL;
#endif
    // the stream first: its interrupt reads the buffer
    if(aprsTxId >= 0) audioStream_terminate(aprsTxId);
    aprsTxId = -1;
    sstvPv_t *pv = sstvPv;
    sstvPv = NULL;
    dec_free(pv);
    dec_free(sstv);
    sstv     = NULL;
    sstvOn   = false;
    sstvStop = false;
    endAprsTx(status, aprsTxState);
    sstvState = result;
}
#endif

OpMode_FM::OpMode_FM() : rfSqlOpen(false), sqlOpen(false), enterRx(true),
                         aprsPath(-1), aprsId(-1), aprsBuf(NULL), aprsHalf(0),
                         aprsRun(false), aprsTxOn(false), aprsTxTail(0),
                         aprsTxPath(-1), aprsTxId(-1), aprsTxBuf(NULL),
                         aprsTxT0(0), aprsWaitT0(0), beaconNext(0), beaconMin(0),
                         sideTone(false), toneLatch(false), pttTone(false), aprsCal(false), aprsCalLvl(0), aprsCalPh(0), aprsCalMw(0)
{
}

OpMode_FM::~OpMode_FM()
{
    stopAprs();
    stopCapture();
}

/*
 * RX audio capture (RTX -> MCU) at the APRS decoder rate, shared by the
 * background APRS decoder and the audio spectrum. It runs whatever the
 * squelch, only the speaker path follows it.
 */
void OpMode_FM::startCapture()
{
    const uint32_t rate = decoder_get(DEC_APRS)->rate;

    // 30 ms halves: the ADC paces the update loop at the usual 33 Hz
    aprsHalf = (rate * 3) / 100;
    aprsBuf  = (stream_sample_t *) dec_alloc(2 * aprsHalf * sizeof(stream_sample_t));
    if(aprsBuf == NULL) return;

    aprsPath = audioPath_request(SOURCE_RTX, SINK_MCU, PRIO_RX);
    if(aprsPath >= 0)
        aprsId = audioStream_start(aprsPath, aprsBuf, 2 * aprsHalf, rate,
                                   STREAM_INPUT | BUF_CIRC_DOUBLE);
    capLastGet = 0;
}

void OpMode_FM::stopCapture()
{
    if(aprsId >= 0)
        audioStream_terminate(aprsId);
    if(aprsPath >= 0)
        audioPath_release(aprsPath);
    aprsId   = -1;
    aprsPath = -1;

    dec_free(aprsBuf);
    aprsBuf = NULL;
    afspec_release();   /* its buffers are in the arena too: all of it back */
}

void OpMode_FM::startAprs()
{
    /* the spectrum gives its arena block back first and takes it again at
     * the next block of audio, above the decoder: the arena is a stack, the
     * decoder restarted above a running spectrum did not fit on the RD-55 */
    afspec_release();
    const decoder_t *dec = decoder_get(DEC_APRS);

    aprs_digi_init(&aprsDigiSt);
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
    kiss_rx_init(&aprsKissRx);
#endif
    dec_aprs_setTap(aprsFrameTap);
    dec_aprs_setOpen(true);
    if(dec->start(dec->rate) == false)
    {
        dec_aprs_setOpen(false);
        return;
    }
    aprsRun = true;
    declog_attach(DEC_APRS);
}

void OpMode_FM::stopAprs()
{
    dec_aprs_setTap(NULL);
    if(aprsRun)
    {
        decoder_get(DEC_APRS)->stop();
        dec_aprs_setOpen(false);
        declog_end();
    }
    aprsRun = false;
}

bool OpMode_FM::startAprsTx(rtxStatus_t *const status)
{
    // the frame, from the settings
    aprs_beacon_t b;
    memset(&b, 0, sizeof(b));
    strncpy(b.call, state.settings.callsign, sizeof(b.call) - 1);
    b.ssid = aprs_cfgSsid(&state.settings);
    bool posOk = aprs_cfgPos(&state.settings, &b.lat_cm, &b.lon_cm);
#ifdef PLATFORM_RD55
    // GPS on with a fix: its position, in place of the one entered by hand.
    // gps_data is in millionths of a degree, the frame wants 0.01 minute.
    if(state.settings.gps_enabled &&
       (state.gps_data.fix_quality != FIX_QUALITY_NO_FIX) &&
       (state.gps_data.fix_quality != FIX_QUALITY_ESTIMATED))
    {
        int32_t la = state.gps_data.latitude, lo = state.gps_data.longitude;
        if((la != 0) || (lo != 0))
        {
            b.lat_cm = (la / 500) * 3 + ((la % 500) * 3) / 500;
            b.lon_cm = (lo / 500) * 3 + ((lo % 500) * 3) / 500;
            posOk    = true;
        }
    }
#endif
    uint8_t sym = state.settings.aprs_cfg & 0x0F;
    if(sym >= APRS_SYM_N) sym = 0;
    b.sym_table = aprsSymCodes[sym][0];
    b.sym_code  = aprsSymCodes[sym][1];
    b.path      = (state.settings.aprs_cfg >> 4) & 0x03;
    b.comment   = NULL;
#ifdef PLATFORM_RD55
    // text entered in the APRS menu, copied: the UI may change it meanwhile
    static char btext[RD55_APRS_TEXT_LEN + 1];
    strncpy(btext, rd55_aprsText(), RD55_APRS_TEXT_LEN);
    btext[RD55_APRS_TEXT_LEN] = '\0';
    if(btext[0] != '\0') b.comment = btext;
#endif

    // a repeated frame or one from the KISS client goes first, as it is
    const uint8_t *frame = aprsTxFrame;
    int len;
    aprsQOnAir = (aprsQLen != 0);
    if(aprsQOnAir)
    {
        frame = aprsQFrame;
        len   = aprsQLen;
    }
    else
    {
        len = posOk ? aprstx_buildBeacon(&b, aprsTxFrame, sizeof(aprsTxFrame)) : 0;
        if(len == 0)
        {
            aprsTxState = APRSTX_NOCFG;
            return false;
        }
    }

    aprsBk = true;                          // openAprsTx: no audio buffer
    if(!openAprsTx(status))
    {
        aprsTxState = APRSTX_FAIL;
        return false;
    }

    // full scale for the 8-bit PWM: the level (settings aprs_lvl) is the
    // HR_C6000 input gain, see radio_enableTx()
    afsk_begin(&aprsAfsk, frame, len, APRS_TX_RATE, APRS_TX_AMP, true, APRS_TX_DELAY_MS);

    // RM-08: carrier with Tone1 on the mark, then the bits clocked out by
    // the driver (TMR5); the amplitudes of afsk_begin are not used
    status->txMcu = 1;
    radio_rm08BkTone(1200);
    keyAprsTx(status);
    {
        bool ok = radio_rm08AfskStart(&aprsAfsk);
        status->opStatus = TX;
        aprsTxOn    = true;
        aprsCal     = false;
        aprsTxTail  = 0;
        aprsTxT0    = getTick();
        aprsTxState = APRSTX_TX;
        if(!ok) endAprsTx(status, APRSTX_FAIL);
    }
    return aprsTxOn;

    // first block ready before the carrier, silence in the second one
    afsk_fill(&aprsAfsk, aprsTxBuf, APRS_TX_HALF);
    memset(aprsTxBuf + APRS_TX_HALF, 0, APRS_TX_HALF * sizeof(stream_sample_t));

    status->txMcu = 1;
    keyAprsTx(status);
    aprsTxId = audioStream_start(aprsTxPath, aprsTxBuf, 2 * APRS_TX_HALF,
                                 APRS_TX_RATE, STREAM_OUTPUT | BUF_CIRC_DOUBLE);

    status->opStatus = TX;
    aprsTxOn    = true;
    aprsCal     = false;
    aprsTxTail  = 0;
    aprsTxT0    = getTick();
    aprsTxState = APRSTX_TX;
    if(aprsTxId < 0) endAprsTx(status, APRSTX_FAIL);
    return aprsTxOn;
}

/* transmitter on with the MCU as audio source. txDisable also covers the
 * menus (PTT off there): the APRS frames have their own permission, aprsTxOk */
static void keyAprsTx(rtxStatus_t *const status, uint32_t mW, bool tone)
{
    uint8_t  dis = status->txDisable;
    uint32_t pwr = status->txPower;
    status->txMcu     = tone ? 2 : 1;       // 2: 1750 Hz key, lower input gain
    status->txDisable = 0;
    if(mW != 0) status->txPower = mW;       // power setting: the level being trimmed
#ifdef PLATFORM_RD55
    // The APRS frames always go out on the APRS channel (memory 200), whatever
    // the VFO or the memory channel in use; not the 1750 Hz key, which belongs
    // to the frequency shown. The receiver comes back to it afterwards.
    freq_t  txf = status->txFrequency;
    uint8_t ten = status->txToneEn;
    if(!tone && (mW == 0))                  // not the power trim carrier either
    {
        status->txFrequency = cps_rd55_aprsTxFreq();
        status->txToneEn    = 0;
        status->txPower     = cps_rd55_aprsTxPower();   // restored below with pwr
    }
#endif
    radio_enableTx();
#ifdef PLATFORM_RD55
    status->txFrequency = txf;
    status->txToneEn    = ten;
#endif
    status->txDisable = dis;
    status->txPower   = pwr;
}

/*
 * 1750 Hz key pressed while the PTT is held: the tone replaces the
 * microphone on the running transmission, the carrier is not touched (a
 * repeater that wants the carrier to go on after the tone).
 */
bool OpMode_FM::startPttTone(rtxStatus_t *const status)
{
    audioPath_release(txAudioPath);         // MIC -> RTX excludes MCU -> RTX
    aprsTxBuf = (stream_sample_t *) dec_alloc(2 * APRS_TX_HALF * sizeof(stream_sample_t));
    if(aprsTxBuf != NULL)
        aprsTxPath = audioPath_request(SOURCE_MCU, SINK_RTX, PRIO_TX);
    if((aprsTxBuf == NULL) || (aprsTxPath < 0))
    {
        dec_free(aprsTxBuf);
        aprsTxBuf  = NULL;
        aprsTxPath = -1;
        txAudioPath = audioPath_request(SOURCE_MIC, SINK_RTX, PRIO_TX);
        return false;
    }

    aprsCalPh = 0;
    afsk_tone(&aprsCalPh, toneHz(status), TONE_KEY_RATE, TONE_KEY_AMP, aprsTxBuf, 2 * APRS_TX_HALF);
    status->txMcu = 2;
    radio_txAudioSource();
    aprsTxId = audioStream_start(aprsTxPath, aprsTxBuf, 2 * APRS_TX_HALF, TONE_KEY_RATE,
                                 STREAM_OUTPUT | BUF_CIRC_DOUBLE);
    pttTone  = true;
    aprsTxT0 = getTick();
    if(aprsTxId < 0)
    {
        endPttTone(status, true);
        return false;
    }
    return true;
}

void OpMode_FM::endPttTone(rtxStatus_t *const status, bool backToMic)
{
    if(aprsTxId >= 0) audioStream_terminate(aprsTxId);
    if(aprsTxPath >= 0) audioPath_release(aprsTxPath);
    aprsTxId   = -1;
    aprsTxPath = -1;
    dec_free(aprsTxBuf);
    aprsTxBuf = NULL;
    pttTone   = false;

    status->txMcu = 0;
    if(backToMic)
    {
        txAudioPath = audioPath_request(SOURCE_MIC, SINK_RTX, PRIO_TX);
        radio_txAudioSource();
    }
}

/* receiver side closed, buffer and MCU -> RTX path ready */
bool OpMode_FM::openAprsTx(rtxStatus_t *const status)
{
    if(sqlOpen) audioPath_release(rxAudioPath);
    sqlOpen = false;
    stopAprs();
    stopCapture();
    radio_disableRtx();

    if(aprsBk)
    {
        // Tone1 frame: the path only, no sample buffer
        aprsTxBuf  = NULL;
        aprsTxPath = audioPath_request(SOURCE_MCU, SINK_RTX, PRIO_TX);
        if(aprsTxPath < 0)
        {
            aprsBk      = false;
            enterRx     = true;
            status->opStatus = OFF;
            return false;
        }
        return true;
    }
    aprsTxBuf = (stream_sample_t *) dec_alloc(2 * APRS_TX_HALF * sizeof(stream_sample_t));
    if(aprsTxBuf != NULL)
        aprsTxPath = audioPath_request(SOURCE_MCU, SINK_RTX, PRIO_TX);
    if((aprsTxBuf == NULL) || (aprsTxPath < 0))
    {
        dec_free(aprsTxBuf);
        aprsTxBuf   = NULL;
        aprsTxPath  = -1;
        enterRx     = true;
        status->opStatus = OFF;
        return false;
    }
    return true;
}

/* calibration: steady 2200 Hz at the level of the frames, or a plain carrier;
 * key = the 1750 Hz of the key function (a window on the screen tells it,
 * nothing in the speaker) */
bool OpMode_FM::startAprsCal(rtxStatus_t *const status, bool key)
{
    // RM-08: the 2200 Hz and the 1750 come from Tone1 of the chip, the carrier
    // needs nothing: no sample buffer, no DAC stream
    aprsBk = true;
    if(!openAprsTx(status))
    {
        aprsCalReq = false;
        return false;
    }

    aprsCalPh = 0;
    aprsCalMw = key ? 0 : aprsCalMwReq;
    status->txMcu = 1;
    aprsCalLvl    = status->aprsLevel;
    memcpy(aprsCalTrim, status->pwrTrim, sizeof(aprsCalTrim));
    radio_rm08BkTone((!key && (aprsCalMw == 0)) ? 2200 : 0);
    keyAprsTx(status, aprsCalMw, key);
    sideTone = key;
    aprsTxId = -1;

    status->opStatus = TX;
    aprsTxOn   = true;
    aprsCal    = true;
    aprsCalAir = true;
    aprsTxT0   = getTick();
    return aprsTxOn;
}

void OpMode_FM::stepAprsTx(rtxStatus_t *const status)
{
    platform_ledOff(GREEN);
    platform_ledOn(RED);

#ifdef PLATFORM_RD55
    if(sstvOn)
    {
        stepSstvTx(status);
        return;
    }
#endif

    if(aprsCal)
    {
        // tone until switched off; a new level is applied by keying again
        bool over = sideTone ? (!status->tonePtt || ((getTick() - aprsTxT0) > TONE_KEY_MAX_MS))
                             : (!aprsCalReq || ((getTick() - aprsTxT0) > APRS_CAL_MAX_MS));
        if(over || (audioPath_getStatus(aprsTxPath) != PATH_OPEN))
        {
            if(sideTone && status->tonePtt) toneLatch = true;   // stopped with the key still held
            endAprsTx(status, aprsTxState);
            return;
        }
        if(!sideTone &&
           ((status->aprsLevel != aprsCalLvl) || (aprsCalMwReq != aprsCalMw) ||
            (memcmp(aprsCalTrim, status->pwrTrim, sizeof(aprsCalTrim)) != 0)))
        {
            aprsCalLvl = status->aprsLevel;
            aprsCalMw  = aprsCalMwReq;
            memcpy(aprsCalTrim, status->pwrTrim, sizeof(aprsCalTrim));
            radio_disableRtx();
            radio_rm08BkTone((aprsCalMw == 0) ? 2200 : 0);
            keyAprsTx(status, aprsCalMw);
        }
        if(aprsBk)
        {
            sleepFor(0u, 30u);              // Tone1 or carrier: nothing to feed
            return;
        }
        stream_sample_t *idle = outputStream_getIdleBuffer(aprsTxId);
        if(idle == NULL)
        {
            endAprsTx(status, aprsTxState);
            return;
        }
        if(sideTone)
            afsk_tone(&aprsCalPh, toneHz(status), TONE_KEY_RATE, TONE_KEY_AMP, idle, APRS_TX_HALF);
        else if(aprsCalMw != 0)
            memset(idle, 0, APRS_TX_HALF * sizeof(stream_sample_t));
        else
            afsk_tone(&aprsCalPh, 2200, APRS_TX_RATE, APRS_TX_AMP, idle, APRS_TX_HALF);
        if(outputStream_sync(aprsTxId, true) == false)
            sleepFor(0u, 30u);
        return;
    }

    if(((getTick() - aprsTxT0) > APRS_TX_MAX_MS) ||
       (audioPath_getStatus(aprsTxPath) != PATH_OPEN))
    {
        endAprsTx(status, APRSTX_FAIL);
        return;
    }

    if(aprsBk)
    {
        // Tone1 frame: the interrupt sends it, off after its last flag
        if(radio_rm08AfskDone()) endAprsTx(status, APRSTX_SENT);
        else                     sleepFor(0u, 10u);
        return;
    }

    // the block the DMA is not playing: next part of the frame, or silence
    stream_sample_t *idle = outputStream_getIdleBuffer(aprsTxId);
    if(idle == NULL)
    {
        endAprsTx(status, APRSTX_FAIL);
        return;
    }

    if(aprsTxTail == 0)
    {
        int n = afsk_fill(&aprsAfsk, idle, APRS_TX_HALF);
        if(n < (int) APRS_TX_HALF) aprsTxTail = 1;      // this block, then stop
    }
    else
    {
        // silence behind the last block of the frame, off once it is played
        memset(idle, 0, APRS_TX_HALF * sizeof(stream_sample_t));
        outputStream_sync(aprsTxId, true);
        endAprsTx(status, APRSTX_SENT);
        return;
    }

    // waits for the block being played: 40 ms
    if(outputStream_sync(aprsTxId, true) == false)
        sleepFor(0u, 30u);
}

void OpMode_FM::endAprsTx(rtxStatus_t *const status, uint8_t result)
{
    radio_rm08AfskStop();
    radio_rm08BkTone(0);
    aprsBk = false;
    if(aprsTxId >= 0) audioStream_terminate(aprsTxId);
    if(aprsTxPath >= 0) audioPath_release(aprsTxPath);
    aprsTxId   = -1;
    aprsTxPath = -1;
    radio_disableRtx();
    dec_free(aprsTxBuf);
    aprsTxBuf = NULL;

    status->txMcu    = 0;
    status->opStatus = OFF;
    aprsTxOn    = false;
    enterRx     = true;
    sqlOpen     = false;
    rfSqlOpen   = false;
    // a queued frame keeps the state of the beacon untouched
    if(aprsQOnAir)
    {
        if(aprsQSrc == 1)
        {
            if(result == APRSTX_SENT) aprsmsg_ackDone();
            else                      aprsmsg_ackDrop(getTick());
        }
        aprsQSrc   = 0;
        aprsQOnAir = false;
        aprsQLen   = 0;
        result     = aprsTxState;
        if(result == APRSTX_TX) result = APRSTX_IDLE;
    }
    aprsTxState = result;
    if((result == APRSTX_SENT) && !aprsCal) aprsTxCount++;
    if(aprsCal && !sideTone) aprsCalReq = false;
    sideTone    = false;
    aprsCal     = false;
    aprsCalAir  = false;
    platform_ledOff(RED);
}

/*
 * Tone squelch (CTCSS / DCS) filter. The compare flag of the AT1846S is not
 * steady: speech puts energy under 300 Hz and the flag drops for tens to
 * hundreds of milliseconds while the station talks. Read raw, the audio was
 * chopped. So:
 *  - opening: the flag on three polls in a row (~90 ms), which also keeps
 *    noise and a neighbouring tone from opening on a single hit;
 *  - while open, a missing flag is bridged as long as the carrier is there
 *    (RF squelch open, or low noise when the squelch is at 0), up to
 *    TONE_HOLD_MS;
 *  - carrier gone (RF squelch closed) and no flag: closed after
 *    TONE_TAIL_MS, so the end of a transmission stays short.
 */
static const uint8_t   TONE_OPEN_POLLS = 3;
static const long long TONE_HOLD_MS    = 700;
static const long long TONE_TAIL_MS    = 120;

void OpMode_FM::toneReset()
{
    toneOk  = false;
    toneCnt = 0;
}

bool OpMode_FM::toneFilter(bool raw, bool carrier)
{
    long long now = getTick();
    if(raw)
    {
        toneLast = now;
        if(toneCnt < TONE_OPEN_POLLS) toneCnt++;
        if(toneCnt >= TONE_OPEN_POLLS) toneOk = true;
        return toneOk;
    }

    toneCnt = 0;
    if(toneOk)
    {
        long long hold = carrier ? TONE_HOLD_MS : TONE_TAIL_MS;
        if((now - toneLast) > hold) toneOk = false;
    }
    return toneOk;
}

void OpMode_FM::enable()
{
    aprsTxReq  = false;
    aprsCalReq = false;
    beaconNext = 0;
    beaconMin  = 0;
    aprsBcnAt  = 0;
    aprsWaitT0 = 0;
    // When starting, close squelch and prepare for entering in RX mode.
    rfSqlOpen = false;
    sqlOpen   = false;
    enterRx   = true;
    toneReset();
}

void OpMode_FM::disable()
{
    // Clean shutdown.
    platform_ledOff(GREEN);
    platform_ledOff(RED);
    if(aprsTxOn)
    {
        // mode left during a beacon: off the air at once
        rtxStatus_t dummy;
#ifdef PLATFORM_RD55
        if(sstvOn) endSstvTx(&dummy, SSTVSEND_STOPPED);
        else
#endif
        endAprsTx(&dummy, APRSTX_FAIL);
    }
    aprsTxReq  = false;
    aprsCalReq = false;
    aprsBcnAt  = 0;             // no countdown outside FM
#ifdef PLATFORM_RD55
    sstvReq    = false;
#endif
    if(pttTone)
    {
        rtxStatus_t dummy;
        endPttTone(&dummy, false);
    }
    stopAprs();
    stopCapture();
    audioPath_release(rxAudioPath);
    audioPath_release(txAudioPath);
    radio_disableRtx();
    rfSqlOpen = false;
    sqlOpen   = false;
    enterRx   = false;
}

void OpMode_FM::update(rtxStatus_t *const status, const bool newCfg)
{
    (void) newCfg;

    #if defined(PLATFORM_TTWRPLUS)
    // Set output volume by changing the HR_C6000 DAC gain
    _setVolume();
    #endif

    // APRS beacon on the air: nothing else until it is over
    if(aprsTxOn)
    {
        // a new configuration clears it; the picture goes out like the key tone
#ifdef PLATFORM_RD55
        status->txMcu = (sideTone || sstvOn) ? 2 : 1;
#else
        status->txMcu = sideTone ? 2 : 1;
#endif
        stepAprsTx(status);
        return;
    }

    // RX logic
    if(status->opStatus == RX)
    {
        // RF squelch, v6 levels on the receiver noise (see rtx_squelchCheck)
#ifdef PLATFORM_RM08
        {
            /* RM-08: a close delay (5 cycles, ~160 ms): the glitch count
             * of the BK4829 jumps for a cycle or two inside an APRS frame
             * and the speaker cut it (user, 2026-12-14) */
            static uint8_t hang = 0;
            bool open = rtx_squelchCheck(status->sqlLevel, rfSqlOpen);
            if(!rfSqlOpen || open) hang = 0;        /* closed, or open on its own */
            else if(++hang < 5)    open = true;     /* would close: not yet       */
            else                   hang = 0;
            rfSqlOpen = open;
        }
#else
        rfSqlOpen = rtx_squelchCheck(status->sqlLevel, rfSqlOpen);
#endif

        // Local flags for current RF and tone squelch status
        bool toneOn  = (status->rxToneEn == 1) || (status->rxDcs != 0);
#ifdef PLATFORM_RM08
        // The watch may be playing another VFO: its own CTCSS / DCS decides,
        // not the one of the VFO in use (user, 2026-12-16: a VFO without
        // CTCSS stayed mute, and one with CTCSS was heard without it)
        toneOn = radio_rm08ToneOn();
#endif
        bool rfSql   = ((toneOn == false) && (rfSqlOpen == true));
        // carrier present: the RF squelch, or the noise against level 1 when
        // the squelch is set to 0 (always open)
        bool carrier = (status->sqlLevel != 0) ? rfSqlOpen : rtx_squelchCheck(1, true);
        bool toneSql = toneOn && toneFilter(radio_checkRxDigitalSquelch(), carrier);
        if(!toneOn) toneReset();

        // Audio control
        if((sqlOpen == false) && (rfSql || toneSql))
        {
            rxAudioPath = audioPath_request(SOURCE_RTX, SINK_SPK, PRIO_RX);
            if(rxAudioPath > 0) sqlOpen = true;
        }

        if((sqlOpen == true) && (rfSql == false) && (toneSql == false))
        {
            audioPath_release(rxAudioPath);
            sqlOpen = false;
        }
    }
    else if((status->opStatus == OFF) && enterRx)
    {
        radio_disableRtx();

        radio_enableRx();
        status->opStatus = RX;
        enterRx = false;
    }

    // TX logic
    bool ptt = platform_getPttStatus();
#ifdef PLATFORM_RD55
    // Time-out timer: the carrier is cut after 3 minutes, until the PTT is
    // released
    {
        static long long txT0 = 0;
        static bool      tot  = false;
        if(!ptt) tot = false;
        if(ptt && (status->opStatus != TX)) txT0 = getTick();
        /* (RM-08 bench: 5 s at first, back to 3 minutes at the user's
         * request, 2026-12-14) */
        if(ptt && (status->opStatus == TX) && ((getTick() - txT0) > 180000)) tot = true;
        if(tot) ptt = false;
    }
#endif
    if(ptt && (status->opStatus != TX) &&
                                  (status->txDisable == 0))
    {
        audioPath_release(rxAudioPath);
        radio_disableRtx();

        txAudioPath = audioPath_request(SOURCE_MIC, SINK_RTX, PRIO_TX);
        radio_enableTx();

        status->opStatus = TX;
    }

#ifdef PLATFORM_RM08
    // DTMF of the keypad during a PTT transmission (radio_RM08.c)
    if(ptt && (status->opStatus == TX)) radio_rm08DtmfPoll();
#endif

    // 1750 Hz key during a PTT transmission: tone in place of the microphone
    if(!status->tonePtt) toneLatch = false;
    if(ptt && (status->opStatus == TX))
    {
        if(!pttTone && status->tonePtt && !toneLatch)
        {
            if(!startPttTone(status)) toneLatch = true;
        }
        if(pttTone)
        {
            status->txMcu = 2;              // a new configuration clears it
            stream_sample_t *idle = outputStream_getIdleBuffer(aprsTxId);
            bool over = !status->tonePtt || (idle == NULL) ||
                        ((getTick() - aprsTxT0) > TONE_KEY_MAX_MS);
            if(over)
            {
                if(status->tonePtt) toneLatch = true;
                endPttTone(status, true);   // back to the microphone, same carrier
            }
            else
            {
                afsk_tone(&aprsCalPh, toneHz(status), TONE_KEY_RATE, TONE_KEY_AMP, idle, APRS_TX_HALF);
                platform_ledOff(GREEN);
                platform_ledOn(RED);
                if(outputStream_sync(aprsTxId, true) == false) sleepFor(0u, 30u);
                return;                     // the stream paces the loop
            }
        }
    }

    if(!ptt && (status->opStatus == TX))
    {
        if(pttTone) endPttTone(status, false);
        audioPath_release(txAudioPath);
        radio_disableRtx();

        status->opStatus = OFF;
        enterRx = true;
        sqlOpen = false;  // Force squelch to be redetected.
        toneReset();
    }

    // 1750 Hz key (key function 1750) alone: the tone from the MCU, at a set
    // deviation, as long as the key is held
    if(status->tonePtt && !toneLatch && (status->opStatus == RX) && !ptt &&
       (status->txDisable == 0))
    {
        if(startAprsCal(status, true)) return;
        toneLatch = true;
    }

    // APRS calibration tone (menu Service -> AprCal)
    if(aprsCalReq && (status->opStatus == RX) && !ptt)
    {
        if(status->aprsTxOk == 0)
            aprsCalReq = false;
        else if(startAprsCal(status, false))
            return;
    }

#ifdef PLATFORM_RD55
    // SSTV picture (menu Modes -> SSTV TX), under the rule of the beacon
    if(sstvReq && (status->opStatus == RX) && !ptt)
    {
        sstvReq = false;
        if(status->aprsTxOk == 0)
            sstvState = SSTVSEND_NOTX;
        else if(startSstvTx(status))
            return;
        else
            sstvState = SSTVSEND_FAIL;
    }
#endif

    // APRS beacon: on request, or on the timer while on an APRS frequency
    {
        long long now = getTick();
        if(status->aprsBeacon != beaconMin)
        {
            beaconMin  = status->aprsBeacon;
            beaconNext = beaconMin ? now + APRS_FIRST_MS : 0;
#ifdef PLATFORM_RD55
            sbFirstAt  = now + APRS_FIRST_MS;
            sbPending  = false;
            sbHold     = 0;
#endif
        }
        bool due = (beaconNext != 0) && (now >= beaconNext);
        long long period = (long long) beaconMin * 60000;
        aprsBcnAt = beaconNext;         // the countdown of the screen
#ifdef PLATFORM_RD55
        bool sbLive = false;
        if(beaconMin >= APRS_BCN_SB_CAR)
        {
            const uint16_t *p = sbProf[(beaconMin == APRS_BCN_SB_FOOT) ? 1 : 0];
            period = (long long) p[2] * 1000;       // no fix: the slow rate
            sbLive = sbLiveFix();
            if(sbLive)
            {
                if(!sbPending)
                {
                    if((sbFirstAt != 0) && (now >= sbFirstAt))
                    {
                        // first one with a fix, then by speed and course
                        sbFirstAt = 0;
                        sbLast    = now;
                        sbCourse  = state.gps_data.tmg_true;
                        sbPending = true;
                    }
                    else if((sbFirstAt == 0) && sbDue(p, now)) sbPending = true;
                }
                due = sbPending && (now >= sbHold);
                aprsBcnAt = 0;      // by speed and turns: no countdown
            }
        }
#endif

        // digipeater and KISS TNC, where the background decoder runs
        aprsDigiMode = status->aprsDigi;
        aprsKissOn   = (status->aprsKiss != 0);
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
        if(aprsKissOn && (status->opStatus == RX))
        {
            // frames from the client: a few bytes per cycle, one frame queued
            uint8_t in[64];
            ssize_t got = (aprsQLen == 0) ? vcom_readBlock(in, sizeof(in)) : 0;
            for(ssize_t i = 0; i < got; i++)
            {
                int n = kiss_rx_byte(&aprsKissRx, in[i]);
                if((n > 0) && (aprsQLen == 0) && (status->aprsTxOk != 0))
                {
                    memcpy(aprsQFrame, aprsKissRx.buf, (size_t) n);
                    aprsQLen = (uint16_t) n;
                    aprsQSrc = 0;
                }
            }
        }
#endif
        // Report machine and auto-acks (rtx/aprsmsg.h): their frames borrow
        // the queue slot, so they go out on the APRS channel with the same
        // channel-clear wait as a digipeated frame. A transmission counts as
        // done when queued: a busy-channel give-up burns that try, the two
        // retries (30 s apart) cover it, as on the RP2040.
        aprsmsg_timeSlice(now);
        if((aprsQLen == 0) && (status->opStatus == RX))
        {
            int n = aprsmsg_ackFrame(now, aprsQFrame, sizeof(aprsQFrame));
            if(n > 0) aprsQSrc = 1;
            else if(aprsmsg_txDue(now))
            {
                n = aprsmsg_frame(aprsQFrame, sizeof(aprsQFrame));
                if(n > 0) { aprsmsg_sent(now); aprsQSrc = 2; }
            }
            if(n > 0) aprsQLen = (uint16_t) n;
        }

        bool queued = (aprsQLen != 0) && !aprsQOnAir;

        if((aprsTxReq || due || queued) && (status->opStatus == RX) && !ptt)
        {
            bool manual = aprsTxReq && !queued;
            /* Channel busy = the squelch: the user's level, or level 1 when
             * the setting is 0 (always open), the carrier test of the tone
             * squelch above. The background decoder's hiss-quieting sense
             * is not used any more: it could stay on "busy" over an empty
             * channel until the end of the next reception (user,
             * 2026-11-28). Level 1 still sees a digipeater's repeat, the
             * case that sense was added for (2026-11-20). */
            bool busy   = (status->sqlLevel != 0) ? rfSqlOpen
                                                  : rtx_squelchCheck(1, true);
#ifdef PLATFORM_RD55
            // The frame goes out on the APRS channel: when the radio listens
            // somewhere else, that channel is looked at instead (twice a
            // second at most, each look mutes the reception for 170 ms),
            // with the squelch rule at the same level as above
            if(!cps_rd55_isAprsFreq(status->rxFrequency))
            {
                static long long peekAt   = 0;
                static bool      peekBusy = false;
                if((peekAt == 0) || ((now - peekAt) > 500))
                {
                    uint8_t lvl = (status->sqlLevel != 0) ? status->sqlLevel : 1;
                    peekAt   = now;
                    peekBusy = radio_rd55ChannelBusy(cps_rd55_aprsRxFreq(),
                                                     rtx_squelchThreshold(lvl));
                }
                busy = peekBusy;
            }
#endif
            if(status->aprsTxOk == 0)
            {
                if(manual) aprsTxState = APRSTX_NOTX;
                aprsTxReq = false;
                if((aprsQLen != 0) && (aprsQSrc == 1)) aprsmsg_ackDrop(now);
                aprsQSrc  = 0;
                aprsQLen  = 0;
                if(beaconMin) beaconNext = now + period;
#ifdef PLATFORM_RD55
                sbPending = false;
#endif
            }
            else if(busy)
            {
                if(aprsWaitT0 == 0) aprsWaitT0 = now;
                if((now - aprsWaitT0) > APRS_WAIT_MS)
                {
                    if(manual) aprsTxState = APRSTX_BUSY;
                    aprsWaitT0 = 0;
                    if(queued)
                    {
                        if(aprsQSrc == 1) aprsmsg_ackDrop(now);
                        aprsQSrc = 0;
                        aprsQLen = 0;               // given up, the beacon keeps its turn
                    }
                    else
                    {
                        aprsTxReq = false;
                        if(beaconMin) beaconNext = now + APRS_RETRY_MS;
#ifdef PLATFORM_RD55
                        sbHold = now + APRS_RETRY_MS;       // still due, tried again later
#endif
                    }
                }
            }
            else
            {
                aprsWaitT0 = 0;
                if(!queued)
                {
                    aprsTxReq = false;
                    if(beaconMin) beaconNext = now + period;
#ifdef PLATFORM_RD55
                    // a beacon by hand also counts for the SmartBeaconing timing
                    sbPending = false;
                    sbLast    = now;
                    sbCourse  = state.gps_data.tmg_true;
#endif
                }
                if(startAprsTx(status)) return;
                if((aprsQLen != 0) && (aprsQSrc == 1)) aprsmsg_ackDrop(now);
                aprsQSrc = 0;
                aprsQLen = 0;                       // could not start: not kept
            }
        }
    }

    // Led control logic
    switch(status->opStatus)
    {
        case RX:
            // RM-08: green while the audio is open -- with a CTCSS / DCS
            // squelch, only on the right tone --, the red LED is the
            // transmission's (user, 2026-12-14)
            if(sqlOpen) platform_ledOn(GREEN);
            else        platform_ledOff(GREEN);
            platform_ledOff(RED);

            break;

        case TX:
            platform_ledOff(GREEN);
            platform_ledOn(RED);
            break;

        default:
            platform_ledOff(GREEN);
            platform_ledOff(RED);
            break;
    }

    // Background APRS (144-148 MHz) and audio spectrum, stopped while
    // transmitting
    bool rx       = (status->opStatus == RX);
    bool wantAprs = (status->aprsListen != 0) && rx;
    bool wantSpec = (status->afSpectrum != 0) && rx;
    bool wantCap  = wantAprs || wantSpec;
    {
        /* no longer wanted (another screen, transmitting) while the capture
         * goes on for APRS: its arena block back at once (user, 2026-12-14) */
        static bool specOn = false;
        if(specOn && !wantSpec) afspec_release();
        specOn = wantSpec;
    }
    if(wantCap && (aprsBuf == NULL)) startCapture();
    if((wantCap == false) && (aprsBuf != NULL)) stopCapture();
    if(wantAprs && (aprsRun == false) && (aprsBuf != NULL)) startAprs();
    if((wantAprs == false) && aprsRun) stopAprs();

    // inputStream_getData() waits for the next 30 ms half buffer, which
    // paces the loop like the sleep below
    if((aprsBuf != NULL) && (aprsId >= 0) && (audioPath_getStatus(aprsPath) == PATH_OPEN))
    {
        dataBlock_t block = inputStream_getData(aprsId);
        if(block.data != NULL)
        {
            long long t0 = getTick();
            if((capLastGet != 0) && ((t0 - capLastGet) > 45)) capStats.late++;
            capLastGet = t0;
            capStats.blocks++;
            uint32_t clipN = capLevel(block.data, block.len);

            if(wantSpec)
            {
                afspec_feed(block.data, block.len, decoder_get(DEC_APRS)->rate);
                /* squelch closed, the hiss clips: only real audio counts */
                if(sqlOpen && (clipN != 0)) afspec_clip();
            }
            if(aprsRun)
            {
                dec_aprs_setFlat(status->fmDiscri != 0);
                decoder_get(DEC_APRS)->feed(block.data, block.len);
            }

            long long dt = getTick() - t0;
            if(dt > capStats.procMax) capStats.procMax = (uint8_t) ((dt > 255) ? 255 : dt);
            #ifdef RD55_TRACE
            {
                // four times a second: longest block processing (ms), audio DC,
                // RMS, peak and clipping, decoded frame count, squelch state
                static uint16_t trMax = 0, trN = 0;
                if(dt > trMax) trMax = (uint16_t) dt;
                if(++trN >= 8)
                {
                    uint16_t v[7] = { trMax, capStats.dc, capStats.rms, capStats.peak,
                                      capStats.clip, (uint16_t) declog_seq(),
                                      (uint16_t) ((sqlOpen ? 1 : 0) | (rfSqlOpen ? 2 : 0)) };
                    rd55_trace('C', v, 7);
                    trN = 0;
                    trMax = 0;
                }
            }
            #endif
            return;
        }
    }

    // Sleep thread for 30ms for 33Hz update rate
    sleepFor(0u, 30u);
}

bool OpMode_FM::rxSquelchOpen()
{
    return sqlOpen;
}
