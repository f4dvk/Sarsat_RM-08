/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * OpMode_Decoder.cpp -- see OpMode_Decoder.hpp.
 */
#ifdef PLATFORM_RM08
#include <hwconfig.h>
#endif
#include "protocols/DECODERS/dec_mem.h"
#include "interfaces/platform.h"
#include "interfaces/delays.h"
#include "interfaces/radio.h"
#include "rtx/OpMode_Decoder.hpp"
#include "core/afspec.h"
#include "rtx/decoders.h"
#include "rtx/rtx.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/sstv_view.h"
#include <stdlib.h>
#include <string.h>

#ifdef PLATFORM_RM08
/* equaliser of the audio input, defined below */
static void eqStart(uint8_t kind, uint32_t rate);
static void eqBlock(stream_sample_t *s, size_t n);

/* the decoders run from a RAM overlay (overlay_RM08.h): their group is
 * loaded when they start, the area held while they run; while the
 * satellites screen holds it the decoder is tried again every 300 ms */
#include "overlay_RM08.h"
static bool      ovWait   = false;
static long long ovWaitAt = 0;
#endif

OpMode_Decoder::OpMode_Decoder() : enterRx(true), rfSqlOpen(false), spkOpen(false),
                                   spkPath(-1), basebandPath(-1), basebandId(-1),
                                   streamBuf(NULL), streamHalf(0), dec(NULL),
                                   kind(0xFF), running(false), scanOn(false),
                                   dwelling(false), scanCh(0), sweepT0(0), dwellT0(0),
                                   lastCarrier(0), sweepNo(0), validMark(0)
{
}

/*
 * ISM band scan: each step retunes the AT1846S (radio_tuneRx, two register
 * writes), waits for it to settle and keeps the highest of a few RSSI
 * readings (an OOK carrier is pulsed). A channel 10 dB over its own noise
 * floor stops the scan: the OOK decoder then runs there until the channel
 * has been quiet for 1.5 s. A steady carrier that gives no valid frame in
 * 6 s (a voice LPD, an interferer) is skipped for 30 sweeps.
 */
static constexpr int       SCAN_SETTLE_MS = 4;
static constexpr int       SCAN_READS     = 3;
static constexpr int       SCAN_HIT_DB    = 10;
static constexpr int       SCAN_HOLD_DB   = 6;
static constexpr long long SCAN_QUIET_MS  = 1500;
static constexpr long long SCAN_STEADY_MS = 6000;
static constexpr uint8_t   SCAN_SKIP      = 30;
static constexpr int8_t    FLOOR_UNKNOWN  = -128;  // readings are clamped to -127..-26

void OpMode_Decoder::scanStart()
{
    scanOn   = true;
    dwelling = false;
    scanCh   = ISMSCAN_N - 1;
    sweepNo  = 0;
    for(int i = 0; i < ISMSCAN_N; i++) { floorDb[i] = FLOOR_UNKNOWN; busy[i] = 0; }
    ismscan_begin();
    sweepT0 = getTick();
}

void OpMode_Decoder::scanStop(const rtxStatus_t *status)
{
    scanOn   = false;
    dwelling = false;
    ismscan_end();
    radio_tuneRx(status->rxFrequency);      // back to the mode frequency
}

bool OpMode_Decoder::scanStep()
{
    long long now = getTick();

    /* next channel, the ones held by a steady carrier are skipped */
    for(int k = 0; k < ISMSCAN_N; k++)
    {
        scanCh = (uint8_t) ((scanCh + 1) % ISMSCAN_N);
        if(scanCh == 0)
        {
            ismscan_sweepDone((uint16_t) ((now - sweepT0 > 65535) ? 65535 : now - sweepT0));
            sweepT0 = now;
            sweepNo++;
            for(int i = 0; i < ISMSCAN_N; i++) if(busy[i] > 0) busy[i]--;
        }
        if(busy[scanCh] == 0) break;
    }

    radio_tuneRx(ismscan_freq(scanCh));
    sleepFor(0u, SCAN_SETTLE_MS);
    int best = -127;
    for(int r = 0; r < SCAN_READS; r++)
    {
        int v = (int) radio_getRssi();
        if((v < -25) && (v > best)) best = v;     // full scale right after a retune: ignored
        if(r < SCAN_READS - 1) sleepFor(0u, 1u);
    }
    if(best < -127) best = -127;                  // int8 storage, the AT1846S reads down to -137

    /* floor: follows a lower reading at once, rises 1 dB per sweep */
    int8_t &fl = floorDb[scanCh];
    if((fl == FLOOR_UNKNOWN) || (best < fl)) fl = (int8_t) best;
    else if(best > fl)              fl = (int8_t) (fl + 1);
    ismscan_level(scanCh, (int8_t) best, fl);

    bool hit = (sweepNo >= 1) && (best >= fl + SCAN_HIT_DB) && (best >= -118);
    if(hit)
    {
        dwelling    = true;
        dwellT0     = now;
        lastCarrier = now;
        validMark   = ismscan_validCount();
        /* fresh decoder: nothing of the other channels in its buffers */
        dec->stop();
        dec->start(dec->rate);
    }
    ismscan_tuned(scanCh, hit);
    return hit;
}

void OpMode_Decoder::dwellCheck()
{
    long long now = getTick();
    int v = (int) radio_getRssi();
    if((v < -25) && (v >= floorDb[scanCh] + SCAN_HOLD_DB)) lastCarrier = now;

    bool valid = ismscan_validSince(validMark);
    bool quiet = (now - lastCarrier > SCAN_QUIET_MS);
    bool steady = !valid && (now - dwellT0 > SCAN_STEADY_MS);
    if(quiet || steady)
    {
        if(steady) busy[scanCh] = SCAN_SKIP;
        dwelling = false;
        ismscan_tuned(scanCh, false);
    }
}

#ifdef RD55_TRACE
extern "C" void rd55_trace(char tag, const uint16_t *v, uint8_t n);
extern "C" uint16_t rd55_adc1(uint8_t channel);
#endif

OpMode_Decoder::~OpMode_Decoder()
{
    stopCapture();
}

void OpMode_Decoder::enable()
{
    rfSqlOpen = false;
    spkOpen   = false;
    enterRx   = true;
    kind      = 0xFF;          // capture starts on the first update()
}

void OpMode_Decoder::disable()
{
    platform_ledOff(GREEN);
    platform_ledOff(RED);
    if(scanOn)
    {
        scanOn   = false;
        dwelling = false;
        ismscan_end();
    }
    stopCapture();
    if(spkOpen)
    {
        audioPath_release(spkPath);
        spkOpen = false;
    }
    radio_disableRtx();
    rfSqlOpen = false;
    enterRx   = false;
}

void OpMode_Decoder::startCapture(uint8_t k)
{
    stopCapture();
    afspec_release();   /* the FM spectrum buffers: the decoder needs the RAM */

    kind = k;
    dec  = decoder_get(k);
    if(k == DEC_APRS)        declog_attach(k);  // keep the frames heard in FM
    else if(k == DEC_HFAPRS) declog_attach(DEC_APRS);  // HF frames are APRS ones
    else                     declog_begin(k);

    #ifdef PLATFORM_RM08
    eqStart(k, dec->rate);
    #endif

    #ifdef PLATFORM_RM08
    ovWait = !rm08_ovDecoderBegin(rm08_ovOfDecoder(k));
    if(ovWait)
    {
        ovWaitAt = getTick();
        return;                             /* code not in the RAM: later */
    }
    #endif

    // 50 ms halves of a circular double buffer
    streamHalf = dec->rate / 20;
    streamBuf  = (stream_sample_t *) dec_alloc(2 * streamHalf * sizeof(stream_sample_t));
    if((streamBuf == NULL) || (dec->start(dec->rate) == false))
    {
        dec_free(streamBuf);
        streamBuf = NULL;
        declog_noMemory();
        #ifdef PLATFORM_RM08
        rm08_ovDecoderEnd();
        #endif
        return;
    }
    running = true;

    basebandPath = audioPath_request(SOURCE_RTX, SINK_MCU, PRIO_RX);
    basebandId   = audioStream_start(basebandPath, streamBuf, 2 * streamHalf,
                                     dec->rate, STREAM_INPUT | BUF_CIRC_DOUBLE);
    if(basebandId < 0) declog_end();
}

#ifdef PLATFORM_RM08
static void bgStop(void);
#endif

void OpMode_Decoder::stopCapture()
{
    afspec_release();   /* taken after the blocks of the decoder: given back first */
    #ifdef PLATFORM_RM08
    bgStop();           /* the APRS decoder beside: the same */
    #endif
    if(basebandId >= 0)
        audioStream_terminate(basebandId);
    if(basebandPath >= 0)
        audioPath_release(basebandPath);
    basebandId   = -1;
    basebandPath = -1;

    if(running && (dec != NULL))
        dec->stop();
    running = false;
    #ifdef PLATFORM_RM08
    rm08_ovDecoderEnd();
    ovWait = false;
    #endif

    dec_free(streamBuf);
    streamBuf = NULL;
    declog_end();
}

#ifdef PLATFORM_RM08
/*
 * RM-08: the audio of the radio chips reaches the MCU through a high-pass
 * of the board, first order, near 350 Hz (measured on the radio 2026-12-05:
 * a POCSAG frame came out as a spike at every bit change, the level falling
 * back to rest in half a millisecond; both the raw and the filtered output
 * of the chip). The decoders were written for the flat input of the RD-55:
 * at 1200 Bd nothing decoded. The inverse filter is applied to the samples
 * before the decoder: y[n] = b y[n-1] + x[n] - a x[n-1], with a for 350 Hz
 * and b for 15 Hz (below it the correction stops, or the rest level would
 * be amplified without end). Corner found by decoding recordings of the
 * radio on the PC: clean from 250 to 450 Hz.
 * Not for APRS, SSTV and ACARS: their tones are above the corner. Not here
 * for POCSAG either, which applies it to its faster speeds only.
 */
#include <math.h>
static bool    eqOn = false;
static int32_t eqA = 0, eqB = 0;            /* Q16 */
static int32_t eqPx = 0, eqPy = 0;          /* Q8, first stage  */
static int32_t eqQx = 0, eqQy = 0;          /* Q8, second stage */
static int32_t eqDc = ADC_TAP_REST << 8;    /* Q8, rest level followed slowly */

/* The audio path of the board, measured on the radio (2026-12-06, a known
 * POCSAG frame, least squares): two first-order high-passes, both near
 * 365 Hz. Two inverse stages, stopped under 20 Hz. On the AIS bench with
 * this path (tests/decoders/test_ais.c, RM08_BOARD) the two stages decode
 * as well as a radio without the high-pass; the former single stage at
 * 350 Hz lost 2 to 3 dB (6 dB SNR: 66 bursts of 240 against 179). M10 / M20
 * as good or better, SARSAT unchanged. POCSAG keeps its own single stage
 * (dec_pocsag.c): its slicer does better with it. */
/* OFF BY DEFAULT (2026-12-06): that measurement was made on the FM output
 * (AF 1, POCSAG with the HTMod setting). The decoders corrected here read
 * the raw discriminator output (AF 9), whose path is not the same: on the
 * radio, AIS frames from a LibreSDR were all lost with the two stages and
 * 29 of 30 found without them (the same audio replayed on the host: 1 of 3
 * against 3 of 3). The console still sets the corners (F0, F1). */
static uint16_t eqF0 = 0, eqF1 = 20;        /* Hz; eqF0 = 0: no correction */
static uint32_t eqRate = 0;
static uint8_t  eqKind = 0xFF;

static void eqStart(uint8_t kind, uint32_t rate)
{
    eqKind = kind;
    eqRate = rate;
    /* POCSAG does it itself: its 512 Bd demodulator wants the audio as it
     * comes (dec_pocsag.c) */
    /* ISM: the AM detector of dec_ism.c reads the edges as the high-pass
     * gives them (2026-12-06) */
    /* SARSAT: none (2026-12-06). It gains nothing from it (simulated
     * chain), and the low end lifted by the two stages took the hiss around
     * a burst down to the bottom of the scale: the engine then takes the
     * window as clipped and drops the burst -- no beacon decoded on the
     * radio, the same audio decoded on the host. */
    eqOn = dec_rawTap(kind) && (kind != DEC_POCSAG) && (kind != DEC_ISM) && (eqF0 != 0);
    if(!eqOn || (rate == 0)) { eqOn = false; return; }
    eqA  = (int32_t) (65536.0f * expf(-6.2831853f * (float) eqF0 / (float) rate));
    eqB  = (int32_t) (65536.0f * expf(-6.2831853f * (float) eqF1 / (float) rate));
    eqPx = eqPy = eqQx = eqQy = 0;
    eqDc = ADC_TAP_REST << 8;
}

#ifdef RM08_BOOTLOG
/* bench: the two corners from the console (0 for the first: no correction) */
extern "C" void rm08_eqSet(uint8_t which, uint16_t hz)
{
    if(which == 0) eqF0 = hz; else eqF1 = (hz > 0) ? hz : 1;
    eqStart(eqKind, eqRate);
}
#endif

static void eqBlock(stream_sample_t *s, size_t n)
{
    if(!eqOn) return;
    for(size_t i = 0; i < n; i++)
    {
        int32_t raw = ((int32_t) s[i]) << 8;
        eqDc += (raw - eqDc) >> 12;
        int32_t x = raw - eqDc;
        eqPy = (int32_t) (((int64_t) eqB * eqPy) >> 16) + x - (int32_t) (((int64_t) eqA * eqPx) >> 16);
        eqPx = x;
        eqQy = (int32_t) (((int64_t) eqB * eqQy) >> 16) + eqPy - (int32_t) (((int64_t) eqA * eqQx) >> 16);
        eqQx = eqPy;
        /* centred at mid-scale, not at the rest level of the input (1208):
         * the lifted low end needs room on both sides; the decoders after
         * it track their own DC, the level views read the input before */
        int32_t y = (eqQy >> 8) + 2048;
        if(y < 0)    y = 0;
        if(y > 4095) y = 4095;
        s[i] = (stream_sample_t) y;
    }
}
#endif

/* Input level of a block, ADC counts: RMS and peak around the block mean,
 * mean (DC), and the share of samples at the converter rails. */
void OpMode_Decoder::measureLevel(const stream_sample_t *s, size_t n)
{
    if(n == 0) return;
    int32_t sum = 0;
    for(size_t i = 0; i < n; i++) sum += s[i];
    int32_t mean = sum / (int32_t) n;

    uint64_t sq = 0;
    int32_t pk = 0;
    uint32_t clip = 0;
    for(size_t i = 0; i < n; i++)
    {
        int32_t d = s[i] - mean;
        sq += (uint64_t) ((int64_t) d * d);
        if(d < 0) d = -d;
        if(d > pk) pk = d;
        if((s[i] <= 8) || (s[i] >= (ADC_TAP_TOP - 8))) clip++;
    }
    uint32_t ms = (uint32_t) (sq / n), r = 0;
    /* integer square root, bit by bit (16 steps; the count-up loop took up
     * to ~2000 per block) */
    for(uint32_t b = 1u << 30; b != 0; b >>= 2)
    {
        if(ms >= (r + b)) { ms -= r + b; r = (r >> 1) + b; }
        else r >>= 1;
    }
    declog_level((uint16_t) r, (uint16_t) pk, (uint16_t) mean,
                 (uint8_t) ((clip * 100) / n));
#ifdef RD55_TRACE
    static uint8_t div = 0;
    if(++div >= 10)
    {
        div = 0;
        uint16_t v[6] = { (uint16_t) r, (uint16_t) pk, (uint16_t) mean,
                          (uint16_t) ((clip * 100) / n),
                          rd55_adc1(8), rd55_adc1(0) };
        rd55_trace('D', v, 6);
    }
#endif
}

#ifdef PLATFORM_RM08
extern "C" bool    radio_rm08ToneOn(void);
extern "C" uint8_t radio_rm08AudioSrc(void);

/*
 * A decoder kept on a VFO (Display -> VfoDec) with the APRS VFO watched: the
 * APRS decoder runs beside the one of the VFO and gets the audio while the
 * receiver is on the APRS frequency (user, 19/12/2026). It is the resident
 * one of the FM mode, at its own rate: the capture of the decoder (32 or
 * 48 kHz) is brought to 13.2 kHz -- two one-pole low-passes near 4.5 kHz,
 * then linear interpolation. Memory: its two demodulators, 15 KB of the
 * arena, taken after the blocks of the decoder; without them, no APRS.
 */
static bool     bgAprs = false, bgFail = false;
static uint32_t rsPh = 0;
static int32_t  rsL1 = 0, rsL2 = 0, rsPrev = 0;
static bool     rsRun = false;
static int16_t  rsOut[256];

static void bgStop(void)
{
    if(bgAprs)
    {
        decoder_get(DEC_APRS)->stop();
        dec_aprs_setOpen(false);
    }
    bgAprs = false;
    bgFail = false;
    rsRun  = false;
}

static void bgStart(void)
{
    afspec_release();               /* it comes back above, the arena is a stack */
    dec_aprs_setTap(NULL);
    dec_aprs_setOpen(true);
    dec_aprs_setFlat(false);
    const decoder_t *a = decoder_get(DEC_APRS);
    bgAprs = a->start(a->rate);
    if(!bgAprs)
    {
        dec_aprs_setOpen(false);
        bgFail = true;              /* no memory: not at every block */
    }
}

static void bgFeed(const stream_sample_t *d, size_t n, uint32_t rate)
{
    const decoder_t *a = decoder_get(DEC_APRS);
    const int32_t k = (rate >= 40000) ? 114 : ((rate >= 30000) ? 150 : 256);   /* Q8 */
    size_t no = 0;
    for(size_t i = 0; i < n; i++)
    {
        int32_t x = ((int32_t) d[i]) << 4;
        if(!rsRun) { rsL1 = rsL2 = rsPrev = x; rsPh = 0; rsRun = true; }
        rsL1 += ((x - rsL1) * k) >> 8;
        rsL2 += ((rsL1 - rsL2) * k) >> 8;
        /* (a loop: SARSAT captures at 12 kHz, below the rate of the APRS
         * decoder -- some inputs give two outputs) */
        uint32_t p = rsPh + a->rate;
        uint32_t at = rate;
        for(; p >= at; at += rate)
        {
            /* the output instant lies between the last two inputs */
            int32_t f = (int32_t) (((at - rsPh) << 8) / a->rate);      /* Q8, 0..256 */
            int32_t y = rsPrev + (((rsL2 - rsPrev) * f) >> 8);
            y >>= 4;
            if(y < 0)    y = 0;
            if(y > 4095) y = 4095;
            rsOut[no++] = (int16_t) y;
            if(no == (sizeof(rsOut) / sizeof(rsOut[0]))) { a->feed(rsOut, no); no = 0; }
        }
        rsPh   = p - (at - rate);
        rsPrev = rsL2;
    }
    if(no != 0) a->feed(rsOut, no);
}
#endif

/* a block of the capture to the decoder; on the RM-08, with a decoder kept
 * on a VFO, to the one the receiver is listening for */
static void feedBlock(const decoder_t *dec, uint8_t kind, const rtxStatus_t *st,
                      const stream_sample_t *d, size_t n)
{
    #ifdef PLATFORM_RM08
    if(st->decVfo != 0)
    {
        uint8_t s = radio_rm08AudioSrc();
        if(s != 1) rsRun = false;
        if(s == 2) return;                          /* another VFO is heard */
        if((s == 1) && (kind != DEC_APRS))
        {
            if(bgAprs) bgFeed(d, n, dec->rate);
            return;
        }
    }
    #else
    (void) kind; (void) st;
    #endif
    dec->feed(d, n);
}

void OpMode_Decoder::update(rtxStatus_t *const status, const bool newCfg)
{
    (void) newCfg;

    // Never transmit in this mode: force the flag so the UI shows it too
    status->txDisable = 1;

    // Decoder selection: (re)start the capture at that decoder's rate
    if(status->decoder != kind)
        startCapture(status->decoder);
    #ifdef PLATFORM_RM08
    else if(ovWait && ((getTick() - ovWaitAt) >= 300))
        startCapture(kind);                 /* the RAM area was held */
    #endif

    if(status->opStatus == RX)
    {
        // RF squelch indication only (the audio path is always open)
        rfSqlOpen = rtx_squelchCheck(status->sqlLevel, rfSqlOpen);

        // Monitor: the speaker stays on the receiver, the knob sets the level
        // (muted while the ISM scan sweeps, like a scanner).
        // The speaker is cut with the 1 key, in every decoder (user,
        // 19/12/2026): a decoder is read, not listened to.
        bool wantSpk = !(scanOn && !dwelling) && (status->afMute == 0);
        // The decoder kept on a VFO (RM-08, Display -> VfoDec): the speaker
        // follows the squelch as in FM -- the decoder reads the audio under
        // it anyway, and the VFO the watch plays is heard (user, 19/12/2026)
        // A watched VFO with a CTCSS / DCS opens on its tone only, as in FM
        #ifdef PLATFORM_RM08
        if(status->decVfo != 0)
        {
            bool open = rfSqlOpen;
            if(radio_rm08ToneOn()) open = open && radio_checkRxDigitalSquelch();
            wantSpk = wantSpk && open;
        }
        #endif
        if(spkOpen && !wantSpk)
        {
            audioPath_release(spkPath);
            spkOpen = false;
        }
        if((spkOpen == false) && wantSpk)
        {
            spkPath = audioPath_request(SOURCE_RTX, SINK_SPK, PRIO_RX);
            if(spkPath > 0) spkOpen = true;
        }
    }
    else if((status->opStatus == OFF) && enterRx)
    {
        radio_disableRtx();
        radio_enableRx();
        status->opStatus = RX;
        enterRx = false;
    }

    // ISM: 433 MHz band scan, about 40 ms of steps per call (paces the loop)
    bool wantScan = (status->ismScan != 0) && (kind == DEC_ISM) &&
                    (status->opStatus == RX) && running;
    if(wantScan && !scanOn) scanStart();
    if(!wantScan && scanOn) scanStop(status);
    if(scanOn && !dwelling)
    {
        long long t0 = getTick();
        while(!dwelling && (getTick() - t0 < 40)) scanStep();
        if(!dwelling)
        {
            if(spkOpen)
            {
                audioPath_release(spkPath);
                spkOpen = false;
            }
            platform_ledOff(GREEN);
            return;
        }
    }
    if(scanOn && dwelling) dwellCheck();

    // LEDs: green when the RF squelch would be open, i.e. a carrier is there
    if(status->opStatus == RX)
    {
        if(rfSqlOpen) platform_ledOn(GREEN);
        else          platform_ledOff(GREEN);
    }
    platform_ledOff(RED);

    // Capture: inputStream_getData() blocks until half of the double buffer
    // (50 ms) has been filled by the ADC DMA, this paces the update loop.
    if(running && (basebandId >= 0) && (audioPath_getStatus(basebandPath) == PATH_OPEN))
    {
        dataBlock_t block = inputStream_getData(basebandId);
        if(block.data != NULL)
        {
            measureLevel(block.data, block.len);
            #ifdef PLATFORM_RM08
            /* the decoder kept on a VFO: the APRS decoder beside it while
             * the APRS VFO is watched */
            {
                bool want = (status->decVfo != 0) && (status->decAprs != 0) && (kind != DEC_APRS);
                if(want && !bgAprs && !bgFail) bgStart();
                if(!want && (bgAprs || bgFail)) { afspec_release(); bgStop(); }
            }
            afspec_release();       /* no spectrum beside a decoder */
            #endif
            #if defined(PLATFORM_RM08) && defined(RM08_BOOTLOG)
            {
                /* bench: time taken by the decoder for a block (50 ms of
                 * audio) and longest wait between two blocks, every 5 s.
                 * Above 50 ms, samples are lost. */
                static long long last = 0;
                static uint32_t  n = 0, sum = 0, worst = 0, gap = 0;
                /* bench: the samples the decoder gets, 8 bits each, kept for
                 * ~1.4 s then printed in hex (console command ESC ! D 0) */
                {
                    extern volatile uint8_t rm08_dumpReq;
                    static uint8_t *dump = NULL;
                    static uint32_t dn = 0;
                    static uint32_t DUMP_N = 44800;
                    if(rm08_dumpReq == 1)
                    {
                        /* the largest that the heap gives (the sonde decoder
                         * leaves less than 44800 bytes) */
                        if(dump == NULL)
                        {
                            for(DUMP_N = 44800; DUMP_N >= 9600; DUMP_N -= 4800)
                                if((dump = (uint8_t *) malloc(DUMP_N)) != NULL) break;
                            dn = 0;
                        }
                        if(dump == NULL) { rm08_log("RM08 dump: no memory"); rm08_dumpReq = 0; }
                        else
                        {
                            for(size_t i = 0; (i < block.len) && (dn < DUMP_N); i++)
                            {
                                /* 8 counts per step, 0..2040: the tap never
                                 * goes above that with a sensible gain */
                                int32_t v = block.data[i] >> 3;
                                dump[dn++] = (uint8_t) ((v < 0) ? 0 : ((v > 255) ? 255 : v));
                            }
                            if(dn >= DUMP_N) rm08_dumpReq = 2;
                        }
                    }
                    else if((rm08_dumpReq == 2) && (dump != NULL))
                    {
                        rm08_log("RM08 dump begin %lu", (unsigned long) dn);
                        static const char hx[] = "0123456789abcdef";
                        char line[72];
                        for(uint32_t i = 0; i < dn; i += 32)
                        {
                            uint8_t k = 0;
                            for(uint32_t j = i; (j < i + 32) && (j < dn); j++)
                            {
                                line[k++] = hx[dump[j] >> 4];
                                line[k++] = hx[dump[j] & 15];
                            }
                            line[k] = 0;
                            rm08_log("D%s", line);
                        }
                        rm08_log("RM08 dump end");
                        free(dump); dump = NULL; rm08_dumpReq = 0;
                        last = 0;
                    }
                }
                long long t0 = getTick();
                if((last != 0) && ((uint32_t) (t0 - last) > gap)) gap = (uint32_t) (t0 - last);
                last = t0;
                #ifdef PLATFORM_RM08
                eqBlock(const_cast<stream_sample_t *>(block.data), block.len);
                #endif
                feedBlock(dec, kind, status, block.data, block.len);
                uint32_t dt = (uint32_t) (getTick() - t0);
                sum += dt;
                if(dt > worst) worst = dt;
                extern volatile uint8_t rm08_traceOn;
                if(++n >= 100)
                {
                    if(rm08_traceOn) rm08_log("RM08 dec %u: feed %lu ms mean, %lu worst, gap %lu, len %u",
                              (unsigned) kind, (unsigned long) (sum / n), (unsigned long) worst,
                              (unsigned long) gap, (unsigned) block.len);
                    n = 0; sum = 0; worst = 0; gap = 0;
                }
                return;
            }
            #endif
            #ifdef PLATFORM_RM08
                eqBlock(const_cast<stream_sample_t *>(block.data), block.len);
                #endif
                feedBlock(dec, kind, status, block.data, block.len);
            return;
        }
    }

    sleepFor(0u, 30u);
}
