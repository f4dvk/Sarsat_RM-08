/***************************************************************************
 *   Radio driver for the Radtel RM-08: two BK4829 transceivers.           *
 *                                                                         *
 *   The BK4829 answers to the BK4819 register set (it reads 0x4829 from   *
 *   register 0). Chip A works the VHF band (below 280 MHz), chip B the    *
 *   UHF band and the HF segment (below 70 MHz, through the antenna relay  *
 *   PC4); one RF path is enabled at a time (pinmap.h). The bus, the       *
 *   start-up register table and the paths come from an open firmware     *
 *   of this radio family (registers captured from the stock firmware).    *
 *                                                                         *
 *   Reception follows the RD-55 driver (same register set): audio filters *
 *   per decoder, raw discriminator for the FSK decoders, AM with the AM   *
 *   fix, squelch on the glitch count, look at the APRS channel. The       *
 *   received audio reaches the MCU on PA2 (adc_stream_RM08.cpp), the      *
 *   input of the stock APRS demodulator.                                  *
 *                                                                         *
 *   Transmission: see radio_enableTx (RM08_TX_ENABLE, hwconfig.h).        *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include <stdio.h>
#include <interfaces/radio.h>
#include <interfaces/delays.h>
#include <peripherals/gpio.h>
#include <hwconfig.h>
#include <pthread.h>
#include <string.h>
#include "core/settings.h"
#include "core/dcs.h"
#include "rtx/decoders.h"
#include "interfaces/platform.h"
#include "protocols/DECODERS/aprs_tx.h"

/* RM-08: the receive paths are driven high, one at a time; the stock
 * firmware sets the same lines (V0.15, 0x0801E0A4: PB0 first band, PE12 UHF,
 * PE13 HF; PB2 a fourth path this firmware leaves low). Not driven: the
 * antenna relay of other radios of the family (PC4 is a key here) and the two lines of its
 * SI4732 input (PC5, PA7), unknown on this radio. */
#define rfSet(...)  gpio_setPin(__VA_ARGS__)
#define rfClr(...)  gpio_clearPin(__VA_ARGS__)
#define rfNop(...)  ((void) 0)

/* speaker: amplifier PE4 and, on the RM-08, PB3 (pinmap.h) */
/* on: the stock audio-on state (0x08023A7C: PE1 low, PB8 high) with PB3 */
bool rm08bt_spkOff(void);               /* bt_RM08.c: the audio goes to the module only */
void rm08bt_rxAudio(bool open);
bool rm08bt_txAudio(bool on);
bool rm08bt_appVoice(void);
bool rm08_voiceRun(bool on);
static inline void spkOn(void)
{
    /* Bluetooth audio link up: the amplifier stays off, the module is told
     * that there is something to hear (stock 0x0800A5B8) */
    if(rm08bt_spkOff()) gpio_clearPin(AUDIO_AMP_PWR);
    else               gpio_setPin(AUDIO_AMP_PWR);
    rm08bt_rxAudio(true);
    gpio_setPin(AUDIO_SPK_EN);
    gpio_clearPin(AUDIO_MUTE);
    gpio_setPin(AUDIO_MIC_SEL);
}
/* off: the amplifier only. RM-08 test of 14/12 (user): PE4 low = speaker
 * silent with the audio still at the ADC (spectrum alive); PE1 high only
 * lowers the speaker, PB8 does nothing to it; PB3 low cuts the audio of the
 * chips to both. So PB3 stays high for the whole reception (startRx), low
 * out of it (init, TX, radio off): the decoders hear with the squelch closed */
static inline void spkOff(void) { gpio_clearPin(AUDIO_AMP_PWR); rm08bt_rxAudio(false); }

#define DEC_AF_BASE 0xB230      /* register 0x48 of the decoders: Gain2 = 35 */
#define FM_AF_DAC   0x05        /* FM listening: DAC gain of 0x48 (Gain2 59), see setBandwidth */

#define CHIP_A  0               /* VHF            */
#define CHIP_B  1               /* UHF and HF     */

#define VHF_TOP 280000000u      /* chip A below   */
#define HF_TOP   70000000u      /* relay below    */

static const rtxStatus_t *config;
static enum opstatus      radioStatus = OFF;
static bool               ready       = false;
static volatile bool      hfHold      = false; /* SI4732 heard, see radio_rm08HfAudio */
static bool               chipOk[2]   = { false, false };
static uint8_t            cur         = CHIP_A;     /* chip in use */
static int8_t             pathOn      = -1;         /* 0 VHF, 1 UHF, 2 HF, -1 none */
static enum opmode        opMode      = OPMODE_FM;
/* A decoder kept on the VFO in use (Display -> VfoDec) and the main chip
 * looking at another VFO: that one is received as in FM -- speech filters,
 * FM demodulator even when the decoder is in AM (ACARS), its own CTCSS. The
 * profile is some twenty register writes, about 2 ms, at the start of the
 * look and again on the way back (user, 19/12/2026). */
static bool               lookFm      = false;
static enum opmode rxMode(void) { return lookFm ? OPMODE_FM : opMode; }
static uint16_t           gainIdle    = 0x03BE;
static uint16_t           fmReg3D     = 0;
static uint16_t           fmReg73     = 0;
static pthread_mutex_t    busMutex    = PTHREAD_MUTEX_INITIALIZER;

/* ------------------------------------------------------------------------
 * Three-wire bus, shared by both chips
 * --------------------------------------------------------------------- */

/*
 * Read alignment of each chip: the data line of the radio settles slowly,
 * The open firmware samples it before the first falling clock edge and after each
 * one, and finds on register 0 (0x4829) which sixteen of the seventeen
 * samples hold the value.
 */
enum { ALIGN_UNKNOWN = 0, ALIGN_BEFORE, ALIGN_AFTER };
static uint8_t align[2] = { ALIGN_UNKNOWN, ALIGN_UNKNOWN };

static inline void csLow(uint8_t chip)
{
    if(chip == CHIP_A) gpio_clearPin(BK_CS_A);
    else               gpio_clearPin(BK_CS_B);
}

static inline void csHigh(uint8_t chip)
{
    if(chip == CHIP_A) gpio_setPin(BK_CS_A);
    else               gpio_setPin(BK_CS_B);
}

/* MSB first; the data changes with the clock low, the chip takes it on the
 * rising edge; the clock stays high after the last bit */
static void shiftOut(uint32_t value, uint8_t bits)
{
    for(uint32_t m = 1u << (bits - 1); m != 0; m >>= 1)
    {
        gpio_clearPin(BK_CLK);
        if(value & m) gpio_setPin(BK_DAT);
        else          gpio_clearPin(BK_DAT);
        delayUs(1);
        gpio_setPin(BK_CLK);
        delayUs(1);
    }
}

/* the Tone1 AFSK of the RM-08 (below) writes the chip from the TMR5
 * interrupt: a transfer of a thread is never cut by it, the interrupt
 * waits for its end (at most one transfer, ~55 us of a write) */
#define BUS_IRQ_OFF()  NVIC_DisableIRQ(TIM5_IRQn)
#define BUS_IRQ_ON()   NVIC_EnableIRQ(TIM5_IRQn)

/* one register write, no lock: the threads go through bkWrite() */
static void bkWriteRaw(uint8_t chip, uint8_t reg, uint16_t value)
{
    gpio_clearPin(BK_CLK);
    csLow(chip);
    shiftOut(((uint32_t) reg << 16) | value, 24);
    gpio_clearPin(BK_CLK);
    csHigh(chip);
    delayUs(1);
}

static void bkWrite(uint8_t chip, uint8_t reg, uint16_t value)
{
    if(hfHold && (reg == 0x47)) value = 0x6042;    /* AF muted: SI4732 heard */
    pthread_mutex_lock(&busMutex);
    BUS_IRQ_OFF();
    bkWriteRaw(chip, reg, value);
    BUS_IRQ_ON();
    pthread_mutex_unlock(&busMutex);
}

static uint32_t bkSamples(uint8_t chip, uint8_t reg)
{
    const unsigned half = 5;

    pthread_mutex_lock(&busMutex);
    BUS_IRQ_OFF();
    gpio_clearPin(BK_CLK);
    csLow(chip);
    delayUs(1);
    shiftOut(0x80u | reg, 8);
    gpio_setMode(BK_DAT, INPUT_PULL_UP);
    delayUs(half);
    uint32_t s = gpio_readPin(BK_DAT);
    for(uint8_t i = 0; i < 16; i++)
    {
        gpio_clearPin(BK_CLK);
        delayUs((i == 0) ? 2 * half : half);
        s = (s << 1) | gpio_readPin(BK_DAT);
        if(i != 15)
        {
            gpio_setPin(BK_CLK);
            delayUs(half);
        }
    }
    csHigh(chip);
    delayUs(half);
    gpio_setMode(BK_DAT, OUTPUT);
    BUS_IRQ_ON();
    pthread_mutex_unlock(&busMutex);

    return s;
}

static void bkFindAlign(uint8_t chip)
{
    uint32_t s = bkSamples(chip, 0x00);
    align[chip] = ALIGN_UNKNOWN;
    if((uint16_t) s == 0x4829u)       align[chip] = ALIGN_AFTER;
    else if((s >> 1) == 0x4829u)      align[chip] = ALIGN_BEFORE;
}

static uint16_t bkRead(uint8_t chip, uint8_t reg)
{
    if(align[chip] == ALIGN_UNKNOWN) return 0xFFFF;
    uint32_t s = bkSamples(chip, reg);
    return (uint16_t) ((align[chip] == ALIGN_BEFORE) ? (s >> 1) : s);
}

/* the chip in use */
static void     writeReg(uint8_t reg, uint16_t value) { bkWrite(cur, reg, value); }
static uint16_t readReg(uint8_t reg)                  { return bkRead(cur, reg); }

/* ------------------------------------------------------------------------
 * Chips and RF paths
 * --------------------------------------------------------------------- */

static void pathsOff(void)
{
    rfClr(RF_VHF_RX);
    rfClr(RF_VHF_TX);
    rfClr(RF_UHF_RX);
    rfClr(RF_UHF_TX);
    rfClr(RF_HF_RX);
    rfClr(RF_HF_TX);
    pathOn = -1;
}

static bool     relayHf      = false;
static long long relayChange = 0;

/* The relay is given 150 ms between two changes and 20 ms to settle */
static void setRelay(bool hf)
{
    if(relayHf == hf) return;
    long long el = getTick() - relayChange;
    if(el < 150) delayMs((unsigned) (150 - el));
    if(hf) rfNop(RF_HF_RELAY);
    else   rfNop(RF_HF_RELAY);
    relayHf     = hf;
    relayChange = getTick();
    delayMs(20);
}

/* Below hfTop the relay sends the antenna to the HF path, received by chip B
 * (as the stock firmware and the open firmware select_path: chip A is only for 70-280
 * MHz). hfTop can be moved from the console (bench, pseudo-register 0xF2) to
 * compare the two paths between 70 and 108 MHz. */
static uint32_t hfTop = HF_TOP;

/* Bench (console, pseudo-register 0xF3): chip and path forced for every
 * frequency, 0x01cp (c chip 0 A / 1 B, p path 0 VHF / 1 UHF / 2 HF), 0 =
 * as the frequency says. Not kept; dropped by a transmission. */
static uint16_t forceSel = 0;

/* Bench (console, pseudo-register 0xF4): receive pins of the UHF and HF
 * paths as the family stock firmware (0x0801CE68: >= 300 MHz PE13, 18-64 MHz
 * PE12, the open firmware has them the other way round). 0 = as the open
 * firmware. */
static bool rxSwap = false;

static void uhfRxPin(bool on)
{
    if(rxSwap) { if(on) rfSet(RF_HF_RX);  else rfClr(RF_HF_RX);  }
    else       { if(on) rfSet(RF_UHF_RX); else rfClr(RF_UHF_RX); }
}

static void hfRxPin(bool on)
{
    if(rxSwap) { if(on) rfSet(RF_UHF_RX); else rfClr(RF_UHF_RX); }
    else       { if(on) rfSet(RF_HF_RX);  else rfClr(RF_HF_RX);  }
}

static uint8_t chipFor(freq_t f)
{
    if(forceSel) return (uint8_t) ((forceSel >> 4) & 1);
    return ((f < hfTop) || (f >= VHF_TOP)) ? CHIP_B : CHIP_A;
}
static int8_t  pathFor(freq_t f)
{
    if(forceSel) return (int8_t) (((forceSel & 3) == 3) ? 2 : (forceSel & 3));
    return (f < hfTop) ? 2 : ((f < VHF_TOP) ? 0 : 1);
}

/*
 * Second receiver and watch (2026-12-06). Each band has its own chip (A:
 * VHF, B: UHF and HF): the VFO in use (X) is received by the chip of its
 * band, the "main" chip. When a VFO is chosen for APRS (Modes -> AprsVFO),
 * the APRS frequency (P) and the other VFO(s) (Y) are watched too, each by
 * the chip of its band:
 *   - a chip with one frequency stays on it;
 *   - a chip with several takes turns, 100 ms each, as the full watch of the
 *     F4HWN firmware of the UV-K5 (App/app/app.c, App/misc.c: 100 ms a
 *     toggle, 1 s after a signal, 4.2 s after a transmission); on the main
 *     chip X comes back every other slot, it has the priority;
 *   - a VFO with a signal (squelch open there) keeps its chip until 1 s
 *     after the end of the signal; a carrier on P keeps it until 300 ms
 *     after (the end of the frame).
 * The audio outputs of the two chips are summed on the MCU input and on the
 * speaker (measured 2026-12-05), so one of them is heard at a time: the VFO
 * with a signal (speaker on), else the chip on P (decoder only, speaker
 * off). The squelch of OpMode_FM sees the noise of the VFO heard
 * (radio_getNoise): of X on the main chip, of a Y held, closed during the
 * looks and on P. Each Y keeps its OWN tone squelch: its CTCSS / DCS is
 * programmed on the chip while it is looked at, and radio_rm08ToneOn()
 * tells OpMode_FM whether the VFO heard asks for one at all (before
 * 2026-12-16 the CTCSS of X was applied to every frequency: a Y without
 * CTCSS stayed mute, and X with one was heard without its tone whenever
 * another VFO was in use). The bandwidth and the mode of a Y are still
 * those of X, and the APRS frequency stays on carrier squelch.
 */
static long long scHitT = 0;         /* the scan confirmed a carrier */
#define W_VFO      1
#define W_APRS     2
#define W_SLOT     100          /* a look, ms                           */
#define W_SARGAP   3000         /* SARSAT on the VFO in use: on it between two looks */
#define W_SETTLE   60           /* from the tuning to the first reading */
#define W_HOLD     1000         /* a VFO after the end of its signal    */
#define W_AHOLD    300          /* P after the end of its carrier       */
#define W_AFTERTX  4200         /* no watch after a transmission        */

typedef struct { freq_t hz; uint8_t role; uint16_t tone; uint8_t dcs; } wMem_t;

static bool amRx(void);

static volatile freq_t   wWant[3] = { 0, 0, 0 };   /* UI: P, Y, Y (0: none) */
static volatile uint16_t wWantTone[3] = { 0, 0, 0 };  /* their CTCSS, 0.1 Hz  */
static volatile uint8_t  wWantDcs[3]  = { 0, 0, 0 };  /* their DCS selection  */
static volatile uint32_t wWantSeq = 1;
static uint32_t          wSeq     = 0;             /* applied               */
static wMem_t            wMain[2], wOth[2];        /* besides X: main chip, other chip */
static uint8_t           wMainN = 0, wOthN = 0;
static int8_t            mAt = -1;                 /* main chip: -1 on X, else a member */
/* the last VFO member looked at and found quiet, with a count: the scan of
 * the memory channels on a VFO that is not in use (ui.c) moves on with it */
static volatile freq_t   lkHz  = 0;
static volatile uint32_t lkSeq = 0;
static bool              mHold = false;            /* ...held by its signal */
static uint8_t           mNext = 0;
static long long         mT = 0, mQ = -100000;     /* arrived, last busy    */
static int8_t            oAt = -1;                 /* other chip: its member, -1 asleep */
static bool              oHold = false;
static uint8_t           oNext = 0;
static long long         oT = 0, oQ = 0;
static long long         txEnd = -100000;
static int8_t            src = 0;                  /* heard: 0 X, 1 a member of the
                                                    * main chip, 2 the other chip,
                                                    * -1 nothing for the speaker */
static bool            secOn   = false; /* the other chip is receiving        */
/* the scan of the memory channels (scanStep): the main chip is away from the
 * VFO in use, on a channel whose carrier is being confirmed */
static bool            scAway  = false;
static uint32_t        wEpoch  = 0;     /* bumps when the watch is set again  */
static freq_t          secHz   = 0;     /* its frequency                      */
static bool            afOpen  = false; /* speaker on: squelch of OpMode_FM open */
/* The SI4732 is heard (si4732_RM08.c): its audio reaches the speaker through
 * the shared amplifier (PB8 and PE4 high, PE1 low), the BK4829s keep
 * receiving with their AF output muted, and the squelch no longer switches
 * the amplifier (FerriteFW notes; 2026-12-06) */
static uint16_t afSelect(void);
static void     applyAf(void);

void radio_rm08HfAudio(bool on)
{
    hfHold = on;
    /* the watch set again by the rtx thread (radio_getRssi): none while the
     * SI4732 is heard -- a chip retuned every 100 ms clicked in the speaker
     * through the shared amplifier (user, 2026-12-07) -- and back after */
    wWantSeq++;
    if(on)
    {
        if(ready)
        {
            bkWrite(CHIP_A, 0x47, 0x6042);
            bkWrite(CHIP_B, 0x47, 0x6042);
        }
        gpio_setPin(AUDIO_MIC_SEL);
        gpio_clearPin(AUDIO_MUTE);
        spkOn();
    }
    else
    {
        if(ready && (radioStatus == RX)) applyAf();
        if(afOpen) spkOn();
        else       spkOff();
    }
}

static freq_t calFreq(freq_t f);

/* CTCSS / DCS detection, as the open firmware sets it up (level 0x46), on one chip:
 * the main one for the VFO heard there, the other one for its own VFO */
static uint8_t subMode = 0;         // 0 none, 1 CTCSS, 2 DCS normal, 3 DCS inverted
static uint8_t othSub  = 0;         // the same, on the other chip

static void setSubAudioOn(uint8_t chip, uint16_t tone, uint8_t dcs, uint8_t *mode)
{
    if(dcs_selValid(dcs))
    {
        bool     inv  = (dcs > DCS_CODE_COUNT);
        uint32_t word = dcs_codeWord(inv ? (uint8_t) (dcs - DCS_CODE_COUNT) : dcs);
        bkWrite(chip, 0x07, 0x4AD7);
        bkWrite(chip, 0x08, (uint16_t) (word & 0x0FFF));
        bkWrite(chip, 0x08, (uint16_t) (0x8000 | ((word >> 12) & 0x0FFF)));
        bkWrite(chip, 0x51, 0x0046);
        *mode = inv ? 3 : 2;
    }
    else if((dcs == 0) && (tone != 0))
    {
        uint32_t word = ((uint32_t) tone * 2064888u + 500000u) / 1000000u;
        bkWrite(chip, 0x07, (uint16_t) (word & 0x1FFF));
        bkWrite(chip, 0x07, 0x21CD);
        bkWrite(chip, 0x51, 0x1046);
        *mode = 1;
    }
    else
    {
        bkWrite(chip, 0x51, 0x0000);
        *mode = 0;
    }
}

static void setSubAudio(uint16_t tone, uint8_t dcs)
{
    setSubAudioOn(cur, tone, dcs, &subMode);
}

/* a frequency the watch can take: not on the HF path (the relay), on a
 * chip that answered */
static bool wOk(freq_t f)
{
    return (f != 0) && (pathFor(f) != 2) && chipOk[chipFor(f)];
}

/* UI thread: the frequencies watched beside the VFO in use: the APRS one
 * (0: none, or it is the VFO in use) and the other VFOs (0: none); true
 * when the APRS frequency is in the watch. Applied by the rtx thread
 * (radio_getRssi, radio_enableRx). */
bool radio_rm08Watch(freq_t aprs, freq_t y1, freq_t y2, freq_t mainHz,
                      const uint16_t yTone[2], const uint8_t yDcs[2])
{
    /* the APRS frequency is listened to on carrier squelch: every frame
     * must reach the decoder */
    uint16_t tone[3] = { 0, yTone ? yTone[0] : 0, yTone ? yTone[1] : 0 };
    uint8_t  dcs[3]  = { 0, yDcs  ? yDcs[0]  : 0, yDcs  ? yDcs[1]  : 0 };
    if((wWant[0] != aprs) || (wWant[1] != y1) || (wWant[2] != y2) ||
       (wWantTone[1] != tone[1]) || (wWantTone[2] != tone[2]) ||
       (wWantDcs[1] != dcs[1]) || (wWantDcs[2] != dcs[2]))
    {
        wWant[0] = aprs;
        wWant[1] = y1;
        wWant[2] = y2;
        for(uint8_t i = 0; i < 3; i++)
        {
            wWantTone[i] = tone[i];
            wWantDcs[i]  = dcs[i];
        }
        wWantSeq++;
    }
    return wOk(aprs) && wOk(mainHz) && (aprs != mainHz);
}

/* What the MCU input carries now, for a decoder kept on the VFO in use:
 * 0 the VFO in use, 1 the APRS frequency, 2 another VFO or nothing */
uint8_t radio_rm08AudioSrc(void)
{
    if(afOpen) return (src == 0) ? 0 : 2;
    int8_t ma = mAt, oa = oAt;
    if((ma >= 0) && (wMain[ma].role == W_APRS)) return 1;
    /* (before the look of the main chip: the input carries the frame of
     * the other chip then, see applyAf) */
    if((oa >= 0) && (wOth[oa].role == W_APRS) && oHold) return 1;
    if(ma >= 0) return 2;
    return 0;
}

/* the APRS frequency is watched (on either chip) */
bool radio_rm08SecondRxOn(void)
{
    for(uint8_t i = 0; i < wMainN; i++) if(wMain[i].role == W_APRS) return true;
    for(uint8_t i = 0; i < wOthN; i++)  if(wOth[i].role == W_APRS)  return true;
    return false;
}

/* the scan (ui.c): the count of quiet looks and the frequency of the last */
uint32_t radio_rm08Looked(freq_t *hz)
{
    *hz = lkHz;
    return lkSeq;
}

/* a watched VFO a chip holds by its carrier (0: none) */
freq_t radio_rm08Held(void)
{
    int8_t ma = mAt, oa = oAt;
    if((ma >= 0) && mHold && (wMain[ma].role == W_VFO)) return wMain[ma].hz;
    if((oa >= 0) && oHold && (wOth[oa].role == W_VFO))  return wOth[oa].hz;
    return 0;
}

/* the chip of the VFO in use also looks at other frequencies */
bool radio_rm08MainShared(void)
{
    return wMainN > 0;
}

/* a watch runs: more than the VFO in use is received */
bool radio_rm08WatchOn(void)
{
    return (wMainN + wOthN) > 0;
}

/* the frequency the speaker plays (0: none), for the screen */
freq_t radio_rm08Heard(void)
{
    if(!afOpen) return 0;
    int8_t  sa = src, ma = mAt, oa = oAt;
    if(sa == 0) return config->rxFrequency;
    if((sa == 1) && (ma >= 0)) return wMain[ma].hz;
    if((sa == 2) && (oa >= 0)) return wOth[oa].hz;
    return 0;
}

/* Level of the APRS frequency: the highest reading of the last ~1.5 s (48
 * calls of radio_getRssi()) while a chip is on it, the level of a frame
 * just decoded. 0 when the decoder is not listening to it. */
static int16_t secPeak    = 0;
static uint8_t secPeakAge = 0;

int16_t radio_rm08SecondRssi(void)
{
    bool onP = ((oAt >= 0) && (wOth[oAt].role == W_APRS)) || ((mAt >= 0) && (wMain[mAt].role == W_APRS));
    if(!onP || afOpen) return 0;
    return secPeak;
}

/* Receive path for the frequency, the chip that goes with it in use; the
 * other chip asleep with its audio output muted */
static void selectRx(freq_t f)
{
    uint8_t chip = chipFor(f);
    int8_t  path = pathFor(f);

    if(chip != cur)
    {
        bkWrite(cur, 0x47, 0x6042);
        bkWrite(cur, 0x30, 0x0000);
        cur = chip;
    }

    if(path != pathOn)
    {
        pathsOff();
        setRelay(path == 2);
        if(path == 0)      rfSet(RF_VHF_RX);
        else if(path == 1) uhfRxPin(true);
        else               hfRxPin(true);
        pathOn = path;
    }
}

static uint8_t otherChip(void) { return (cur == CHIP_A) ? CHIP_B : CHIP_A; }

/* squelch figure of a chip, as radio_getNoise */
static uint8_t noiseOf(uint8_t chip)
{
    uint16_t g = bkRead(chip, 0x63) & 0xFF;
    return (g > 31) ? 127 : (uint8_t) (g * 4);
}

uint8_t rtx_squelchThreshold(uint8_t level);
static int wThr(void)
{
    return rtx_squelchThreshold((config->sqlLevel != 0) ? config->sqlLevel : 1);
}

/* what the speaker would play now: see src */
static int8_t pickSrc(void)
{
    if(scAway) return -1;
    if(mAt >= 0) return (mHold && (wMain[mAt].role == W_VFO)) ? 1 : -1;
    bool oVoice = (oAt >= 0) && oHold && (wOth[oAt].role == W_VFO);
    if(oVoice && !(afOpen && (src == 0))) return 2;
    return 0;
}

/*
 * Audio outputs of the two chips: the one heard on the speaker; when
 * nothing is, the chip on P for the decoder, else X (background APRS on
 * the VFO in use). Muted while a chip looks at a VFO.
 */
static void applyAf(void)
{
    if(!ready || (radioStatus == TX)) return;
    uint16_t m = 0x6042, o = 0x6042;
    int8_t   sh = pickSrc();
    if(afOpen && ((sh == 0) || (sh == 1))) m = afSelect();
    else if(afOpen && (sh == 2))           o = 0x6142;
    else if((mAt >= 0) && (wMain[mAt].role == W_APRS)) m = afSelect();
    /* (a decoder kept on the VFO in use reads X: the other chip on P only
     * while a frame is there) */
    else if((oAt >= 0) && (wOth[oAt].role == W_APRS) &&
            (oHold || !((opMode == OPMODE_DECODER) && (config->decVfo != 0)))) o = 0x6142;
    else if(mAt < 0) m = afSelect();
    writeReg(0x47, m);
    if(secOn) bkWrite(otherChip(), 0x47, o);
}

/* the main chip to another frequency of its band (same path and settings as
 * X, its own tone squelch) */
static void setFrequency(freq_t freq);
static void mainTuneSub(freq_t hz, uint16_t tone, uint8_t dcs)
{
    setFrequency(hz);
    setSubAudio((rxMode() == OPMODE_FM) ? tone : 0, (rxMode() == OPMODE_FM) ? dcs : 0);
    writeReg(0x30, 0x0000);
    writeReg(0x30, 0xBFF1);
}

/* back on the VFO in use: its own CTCSS / DCS again */
static void setBandwidth(void);
static void mainTune(freq_t hz)
{
    if(lookFm)
    {
        lookFm = false;             /* the profile of the decoder again */
        setBandwidth();
    }
    mainTuneSub(hz, (config->rxToneEn != 0) ? (uint16_t) config->rxTone : 0, config->rxDcs);
}

static void mainHome(long long now)
{
    if(mAt >= 0) mainTune(config->rxFrequency);
    mAt   = -1;
    mHold = false;
    mT    = now;
    applyAf();
}

/* The audio of the other chip: a VFO as the main chip in FM (speech
 * filters, de-emphasis, its level); the APRS frequency flat (no 300 Hz
 * high-pass, no de-emphasis), at the level of the decoders ("Gain dec") */
static void othProfile(uint8_t role)
{
    uint8_t other = otherChip();
    if(role == W_VFO)
    {
        bkWrite(other, 0x2B, 0x0000);
        bkWrite(other, 0x48, 0xB3B0 | FM_AF_DAC);
    }
    else
    {
        bkWrite(other, 0x2B, 0x0500);
        bkWrite(other, 0x48, DEC_AF_BASE | (config->sarsatGain & 0x0F));
    }
}

/* The other chip: FM, wide filter, on hz with the profile of its role */
static void othSetup(const wMem_t *m)
{
    freq_t   hz = m->hz;
    uint8_t  role = m->role;
    uint8_t  other = otherChip();
    uint32_t f = calFreq(hz) / 10;
    bkWrite(other, 0x13, gainIdle);
    bkWrite(other, 0x78, 0x0000);
    bkWrite(other, 0x4F, 0x2A29);
    bkWrite(other, 0x24, 0x87FF);
    bkWrite(other, 0x31, 0x0000);
    bkWrite(other, 0x39, (uint16_t) (f >> 16));
    bkWrite(other, 0x38, (uint16_t) f);
    bkWrite(other, 0x43, 0x3028);
    bkWrite(other, 0x3D, fmReg3D);
    bkWrite(other, 0x73, fmReg73);
    othProfile(role);
    setSubAudioOn(other, m->tone, m->dcs, &othSub);
    bkWrite(other, 0x52, 0x0292);
    bkWrite(other, 0x37, 0x9F1F);
    bkWrite(other, 0x47, 0x6042);
    bkWrite(other, 0x30, 0x0000);
    bkWrite(other, 0x30, 0xBFF1);
    if(pathFor(hz) == 0) rfSet(RF_VHF_RX);
    else                 uhfRxPin(true);
    secOn = true;
    secHz = hz;
}

static void othTune(const wMem_t *m)
{
    uint8_t  other = otherChip();
    uint32_t f = calFreq(m->hz) / 10;
    bkWrite(other, 0x47, 0x6042);
    othProfile(m->role);
    bkWrite(other, 0x39, (uint16_t) (f >> 16));
    bkWrite(other, 0x38, (uint16_t) f);
    setSubAudioOn(other, m->tone, m->dcs, &othSub);
    bkWrite(other, 0x30, 0x0000);
    bkWrite(other, 0x30, 0xBFF1);
    secHz = m->hz;
}

static void othOff(void)
{
    if(secOn)
    {
        uint8_t other = otherChip();
        bkWrite(other, 0x47, 0x6042);
        bkWrite(other, 0x30, 0x0000);
        if(pathOn != 0) rfClr(RF_VHF_RX);
        if(pathOn != 1) uhfRxPin(false);
    }
    secOn  = false;
    secHz  = 0;
    oAt    = -1;
    oHold  = false;
    othSub = 0;
}

/* The members of the watch from what the UI asked, the main chip on X, the
 * other on its first member. After the main chip is set (cur, pathOn). */
/* The watch under a decoder kept on a VFO (user, 20/12/2026: faster). The
 * main chip no longer leaves the decoder for a look of W_SLOT at each turn:
 * a probe, the level of the watched frequency read in a few ms (as the
 * scan does), and the look only when that level stands out of its floor.
 * And no probe at all while the level of X itself is above its own floor:
 * a frame is coming in there (a 406 MHz beacon starts with 160 ms of plain
 * carrier, a probe every DW_GAP sees it before its data). */
#define DW_GAP    100           /* ms between two probes              */
#define DW_XOVER  8             /* X: 4 dB over its floor = busy      */
#define DW_NOFL   0xFFFFu
static uint16_t  dwFloor[2] = { DW_NOFL, DW_NOFL }, dwFalse[2] = { 0, 0 };
static uint16_t  dwXFloor = DW_NOFL, dwR = 0;
static bool      dwCand = false;
static long long dwT = 0, dwXLow = 0;
static int8_t dwProbe(long long now);

static void wReset(freq_t mainHz)
{
    long long now = getTick();
    wEpoch++;
    dwFloor[0] = dwFloor[1] = DW_NOFL;
    dwFalse[0] = dwFalse[1] = 0;
    dwXFloor   = DW_NOFL;
    dwCand     = false;
    /* the main chip was looking at a member: back on X first */
    if(mAt >= 0) mainTune(mainHz);
    wSeq   = wWantSeq;
    wMainN = 0;
    wOthN  = 0;
    /* also with a decoder kept on the VFO in use (Display -> VfoDec). That
     * decoder in AM (ACARS): the VFOs are watched all the same, the other
     * chip is set up in FM and the main one takes the FM profile for each
     * look (lookFm) */
    bool vdec   = (opMode == OPMODE_DECODER) && (config->decVfo != 0);
    bool amMain = amRx();
    bool ok = ((opMode == OPMODE_FM) || vdec) && !hfHold && wOk(mainHz) && (!amMain || vdec);
    for(uint8_t i = 0; ok && (i < 3); i++)
    {
        freq_t hz = wWant[i];
        if(!wOk(hz) || (hz == mainHz)) continue;
        bool dup = false;
        for(uint8_t k = 0; k < wMainN; k++) if(wMain[k].hz == hz) dup = true;
        for(uint8_t k = 0; k < wOthN; k++)  if(wOth[k].hz == hz)  dup = true;
        if(dup) continue;
        wMem_t mb = { hz, (uint8_t) ((i == 0) ? W_APRS : W_VFO),
                      wWantTone[i], wWantDcs[i] };
        if(chipFor(hz) == cur) { if((!amMain || vdec) && (wMainN < 2)) wMain[wMainN++] = mb; }
        else                   { if(wOthN < 2)  wOth[wOthN++]   = mb; }
    }
    mAt   = -1;
    mHold = false;
    mNext = 0;
    mT    = now;
    if(wOthN == 0) othOff();
    else
    {
        bool same = secOn && (secHz == wOth[0].hz);
        if(!same) othSetup(&wOth[0]);
        else      setSubAudioOn(otherChip(), wOth[0].tone, wOth[0].dcs, &othSub);
        oAt   = 0;
        oNext = (wOthN > 1) ? 1 : 0;
        oHold = false;
        oT    = now;
        if(!same) secPeak = 0;
    }
    applyAf();
}

/* A VFO is heard: the speaker on X, or a VFO a chip holds by its signal.
 * Then the watch stands still -- no chip looks at another frequency nor
 * takes turns -- until W_HOLD after the end: there is one audio path
 * anyway, and a chip retuned beside the one heard clicked in the speaker
 * (outputs summed; user, 2026-12-08: two VFOs in VHF and one in UHF, the
 * UHF one received) */
static long long vQ = -100000;          /* a VFO heard, last time */

static bool wVoice(long long now)
{
    if((afOpen && (src == 0)) ||
       ((mAt >= 0) && mHold && (wMain[mAt].role == W_VFO)) ||
       ((oAt >= 0) && oHold && (wOth[oAt].role == W_VFO)))
        vQ = now;
    return (now - vQ) < W_HOLD;
}

/* The main chip: on X, a look at a member every other slot */
static void mainStep(long long now)
{
    if(wMainN == 0) return;
    int thr = wThr();
    if(mAt < 0)
    {
        bool busy = (afOpen && (src == 0)) || ((now - txEnd) < W_AFTERTX);
        if(((now - mT) >= W_SETTLE) && (noiseOf(cur) <= thr - 1)) busy = true;
        if(busy) { mQ = now; return; }
        if((now - mQ) < W_HOLD) return;             /* X heard a moment ago */
        if(wVoice(now)) return;                     /* a VFO heard on the other chip */
        /* SARSAT kept on the VFO in use: a burst lasts 0.5 s every 50 s,
         * the chip leaves it for a look every 3 s only (the other chip
         * watches its own band without touching this one) */
        /* a decoder kept on the VFO in use, an APRS frame on the other
         * chip: no look meanwhile (its blocks were dropped, and the two
         * outputs are summed) */
        if((opMode == OPMODE_DECODER) && (config->decVfo != 0) && (oAt >= 0) && oHold &&
           (wOth[oAt].role == W_APRS)) return;
        bool sar = (opMode == OPMODE_DECODER) && (config->decVfo != 0) &&
                   (config->decoder == DEC_SARSAT);
        /* (the scan has just found a carrier: the VFO that scans is looked
         * at without waiting, for two seconds) */
        if(sar && (scHitT != 0) && ((now - scHitT) < 2000)) sar = false;
        dwCand = false;
        if((opMode == OPMODE_DECODER) && (config->decVfo != 0) && !amRx())
        {
            int8_t k = dwProbe(now);
            if(k < 0) return;
            mAt = k;
        }
        else
        {
        if((now - mT) < (sar ? W_SARGAP : W_SLOT)) return;
        mAt   = (int8_t) mNext;
        mNext = (uint8_t) ((mNext + 1u) % wMainN);
        }
        mHold = false;
        mT    = now;
        applyAf();
        if((opMode == OPMODE_DECODER) && (config->decVfo != 0))
        {
            lookFm = true;
            setBandwidth();
        }
        mainTuneSub(wMain[mAt].hz, wMain[mAt].tone, wMain[mAt].dcs);
        return;
    }
    if((now - mT) < W_SETTLE) return;
    uint8_t nz  = noiseOf(cur);
    bool    vfo = (wMain[mAt].role == W_VFO);
    if(!mHold)
    {
        if(nz <= thr - 1) { mHold = true; mQ = now; dwCand = false; applyAf(); }
        else if((now - mT) >= W_SLOT)
        {
            /* a level without a carrier to open the squelch (a spur): kept,
             * the probe wants more than that the next time */
            if(dwCand && (mAt < 2)) dwFalse[mAt] = dwR;
            dwCand = false;
            if(vfo) { lkHz = wMain[mAt].hz; lkSeq++; }
            mainHome(now);
        }
        return;
    }
    if(nz < thr + 2) mQ = now;
    if((now - mQ) >= (vfo ? W_HOLD : W_AHOLD)) mainHome(now);
}

/* The other chip: on its member, or taking turns between two */
static void othStep(long long now)
{
    if((wOthN == 0) || (oAt < 0)) return;
    if((now - oT) < W_SETTLE) return;
    int     thr = wThr();
    uint8_t nz  = noiseOf(otherChip());
    bool    vfo = (wOth[oAt].role == W_VFO);
    if(!oHold)
    {
        if(nz <= thr - 1) { oHold = true; oQ = now; applyAf(); return; }
        if(vfo && ((now - oT) >= W_SLOT)) { lkHz = wOth[oAt].hz; lkSeq++; }
        /* turns only while no VFO is heard (on X, or held by the main chip),
         * nor was a moment ago */
        if((wOthN > 1) && ((now - oT) >= W_SLOT) && !wVoice(now) && ((now - mQ) >= W_HOLD))
        {
            oAt   = (int8_t) oNext;
            oNext = (uint8_t) ((oNext + 1u) % wOthN);
            oT    = now;
            applyAf();
            othTune(&wOth[oAt]);
        }
        return;
    }
    if(nz < thr + 2) oQ = now;
    if((now - oQ) >= (vfo ? W_HOLD : W_AHOLD))
    {
        oHold = false;
        oT    = now - W_SLOT;               /* the next one at once */
        applyAf();
    }
}

/* ------------------------------------------------------------------------
 * Scan of the memory channels, in the rtx thread (user, 20/12/2026: "as the
 * F4HWN firmware of the UV-K5", app/chFrScanner.c, its fast scan). A channel
 * is not listened to until its squelch says something (60 ms at least): it
 * is PROBED -- the frequency alone, the receiver off and on, 3 ms, the RSSI
 * -- and only one whose level stands SC_MARGIN above the noise floor learnt
 * on the way is kept for those 60 ms. A carrier confirmed is handed to the
 * UI (radio_rm08ScanTake), which puts the scanning VFO on that channel; the
 * scan stops there until the UI starts it again.
 *
 * Each chip probes the channels of its band, a few at a time (SC_BURST: the
 * rtx thread also feeds the decoders, every 30 ms), and only when what it
 * receives is quiet:
 *   - the main chip leaves the VFO in use (X) after W_SLOT there with no
 *     carrier, and takes turns with the looks of the watch;
 *   - the other chip leaves its member (APRS, a VFO) the same way; with no
 *     member it is switched on for the scan alone and probes at every call.
 * Nothing is probed while a VFO is heard, after a transmission, nor on the
 * main chip in AM or with a decoder kept on the VFO in use.
 * --------------------------------------------------------------------- */
/* (out of the fast part of the flash: the probes wait on the chip anyway) */
#define SC_COLD __attribute__((section(".coldtext"), noinline))
#define SC_MAX     200
#define SC_BURST   5
#define SC_MARGIN  16           /* RSSI steps of 0.5 dB: 8 dB over the floor */
#define SC_WAIT_MS 3
#define SC_NOFLOOR 0xFFFFu

static freq_t           scHz[SC_MAX];
/* a channel kept for its squelch that had no carrier (a spur, a weak
 * signal under the squelch): its level then. It is not kept again until it
 * rises SC_OVER above that -- else it took 60 ms at every pass and the
 * screen stayed on it (user, 20/12/2026: "the scan stops at the end of the
 * list"). 0: never. */
#define SC_OVER    8            /* 4 dB */
static uint16_t         scFalse[SC_MAX];
static uint16_t         scCandR = 0;        /* level of the channel being confirmed */
static volatile uint8_t scN     = 0;
static volatile bool    scRun   = false;
static volatile bool    scNew   = false;
static volatile uint8_t scStart = 0;
static volatile int16_t scHitI  = -1;       /* for the UI, taken once        */
static volatile uint8_t scShow  = 0;        /* the last channel probed       */
static uint8_t          scCur[2] = { 0, 0 };            /* next one, per chip */
static uint16_t         scFloor[2] = { SC_NOFLOOR, SC_NOFLOOR };
static int16_t          scCand   = -1;      /* being confirmed               */
static uint8_t          scCandChip = 0;
static long long        scCandT  = 0;
static uint32_t         scCandEp = 0;
static bool             scOthMine = false;  /* the other chip is on for the scan alone */
static long long        scQ = -100000;      /* X busy, last time             */
static long long        scMainT = 0, scOthT = 0;        /* mT / oT left by a burst */

/* UI thread: the list (filled in place), started from a channel, stopped */
SC_COLD freq_t *radio_rm08ScanBuf(void)
{
    memset(scFalse, 0, sizeof(scFalse));    /* a new list */
    return scHz;
}

SC_COLD void radio_rm08ScanGo(uint8_t n, uint8_t at)
{
    scRun   = false;
    scN     = (n > SC_MAX) ? SC_MAX : n;
    scStart = (scN != 0) ? (uint8_t) (at % scN) : 0;
    scHitI  = -1;
    scShow  = scStart;
    scNew   = true;
    scRun   = (scN != 0);
}

SC_COLD void radio_rm08ScanStop(void)
{
    scRun = false;
}

/* a channel with a carrier (its place in the list), -1 when none */
SC_COLD int16_t radio_rm08ScanTake(void)
{
    int16_t h = scHitI;
    if(h >= 0) scHitI = -1;
    return h;
}

SC_COLD uint8_t radio_rm08ScanAt(void)
{
    return scShow;
}

SC_COLD static uint16_t scRssi(uint8_t chip, freq_t hz)
{
    uint32_t f = calFreq(hz) / 10;
    bkWrite(chip, 0x39, (uint16_t) (f >> 16));
    bkWrite(chip, 0x38, (uint16_t) f);
    bkWrite(chip, 0x30, 0x0000);
    bkWrite(chip, 0x30, 0xBFF1);
    delayMs(SC_WAIT_MS);
    (void) bkRead(chip, 0x67);              /* may still be the last channel */
    return (uint16_t) (bkRead(chip, 0x67) & 0x01FF);
}

/* the channel stands out of the noise; the floor follows the others */
SC_COLD static bool scProbe(uint8_t chip, freq_t hz, uint8_t i)
{
    uint16_t *fl = &scFloor[chip];
    if(*fl == SC_NOFLOOR)
    {
        /* no floor yet: two frequencies beside the channel, the lower one
         * (a list with one channel in the band has nothing else to compare
         * with) */
        uint16_t a = scRssi(chip, hz + 62500u), b = scRssi(chip, hz - 62500u);
        *fl = (a < b) ? a : b;
    }
    uint16_t r = scRssi(chip, hz);
    if((r >= (uint16_t) (*fl + SC_MARGIN)) &&
       ((scFalse[i] == 0) || (r >= (uint16_t) (scFalse[i] + SC_OVER))))
    {
        scCandR = r;
        return true;
    }
    /* (a channel known for its spur is left out of the floor) */
    if(r >= (uint16_t) (*fl + SC_MARGIN)) return false;
    if(r < *fl) *fl = r;
    else        *fl = (uint16_t) ((7u * *fl + r + 4u) >> 3);
    return false;
}

/* the watch under a decoder: see above mainStep. -1: nothing to look at,
 * else the member whose level stands out (the chip is on it) */
/* X is at its floor: nothing is coming in on the decoder, the chip may
 * leave it for a few ms (the probes of the watch and those of the scan) */
SC_COLD static bool dwXQuiet(long long now)
{
    uint16_t x = (uint16_t) (bkRead(cur, 0x67) & 0x01FF);
    if(dwXFloor == DW_NOFL) { dwXFloor = x; dwXLow = now; }
    if(x >= (uint16_t) (dwXFloor + DW_XOVER))
    {
        /* above for 3 s: no frame lasts that long without the squelch
         * (handled before), the floor was learnt too low */
        if((now - dwXLow) > 3000) { dwXFloor = x; dwXLow = now; }
        return false;
    }
    dwXLow   = now;
    dwXFloor = (x < dwXFloor) ? (uint16_t) ((3u * dwXFloor + x + 2u) >> 2)
                              : (uint16_t) ((7u * dwXFloor + x + 4u) >> 3);
    return true;
}

SC_COLD static int8_t dwProbe(long long now)
{
    if(!dwXQuiet(now)) { dwT = now; return -1; }
    if(((now - dwT) < DW_GAP) || ((now - mT) < W_SETTLE)) return -1;
    dwT = now;

    uint8_t k = (uint8_t) (mNext % wMainN);
    mNext = (uint8_t) ((k + 1u) % wMainN);
    if(k >= 2) return -1;
    freq_t hz = wMain[k].hz;
    bkWrite(cur, 0x47, 0x6042);
    if(dwFloor[k] == DW_NOFL)
    {
        uint16_t a = scRssi(cur, hz + 62500u), b = scRssi(cur, hz - 62500u);
        dwFloor[k] = (a < b) ? a : b;
    }
    uint16_t r = scRssi(cur, hz);
    bool over = (r >= (uint16_t) (dwFloor[k] + SC_MARGIN));
    if(over && ((dwFalse[k] == 0) || (r >= (uint16_t) (dwFalse[k] + SC_OVER))))
    {
        dwR    = r;
        dwCand = true;
        return (int8_t) k;
    }
    if(!over)
        dwFloor[k] = (r < dwFloor[k]) ? r : (uint16_t) ((7u * dwFloor[k] + r + 4u) >> 3);
    mainTune(config->rxFrequency);
    mT = now;
    applyAf();
    return -1;
}

/* a channel this chip can probe now */
SC_COLD static bool scMine(uint8_t chip, freq_t hz)
{
    if(!wOk(hz) || (chipFor(hz) != chip)) return false;
    if(chip == cur)
    {
        if(pathFor(hz) != pathOn) return false;
        if(hz == config->rxFrequency) return false;     /* X: its own squelch */
        for(uint8_t k = 0; k < wMainN; k++) if(wMain[k].hz == hz) return false;
    }
    else
        for(uint8_t k = 0; k < wOthN; k++) if(wOth[k].hz == hz) return false;
    return true;
}

/* the chip back where the watch left it */
SC_COLD static void scBack(uint8_t chip, long long now)
{
    if(chip == cur)
    {
        mainTune(config->rxFrequency);
        mT      = now;
        scMainT = now;
        scAway  = false;
    }
    else if((wOthN > 0) && (oAt >= 0))
    {
        othTune(&wOth[oAt]);
        oT     = now;
        scOthT = now;
    }
    else secHz = 0;                 /* on for the scan alone: on no member */
    applyAf();
}

/* a burst on one chip; true when a channel is kept for its squelch */
SC_COLD static bool scBurst(uint8_t chip, long long now)
{
    uint8_t n = scN, done = 0, was = scShow, last = scShow;
    bool    cand = false;
    if(chip == cur) bkWrite(chip, 0x47, 0x6042);
    for(uint8_t tries = 0; (tries < n) && (done < SC_BURST) && !cand; tries++)
    {
        uint8_t i = scCur[chip];
        if(i >= n) i = 0;
        scCur[chip] = (uint8_t) ((i + 1u) % n);
        freq_t hz = scHz[i];
        if(!scMine(chip, hz)) continue;
        done++;
        last = i;
        if(scProbe(chip, hz, i))
        {
            cand       = true;
            scCand     = (int16_t) i;
            scCandChip = chip;
            scCandT    = now;
            scCandEp   = wEpoch;
            if(chip == cur) scAway = true;
        }
    }
    /* for the screen: the channel kept, else the last one probed -- or the
     * following one when a burst covers the whole of a short list and ends
     * on the same channel every time */
    if(done != 0)
        scShow = (cand || (last != was)) ? last : (uint8_t) ((was + 1u) % n);
    if(!cand && (done != 0)) scBack(chip, now);
    else if(!cand && (chip == cur)) applyAf();
    return cand;
}

/* bit 0: the main chip is the scan's for now, bit 1: the other chip */
SC_COLD static uint8_t scanStep(long long now)
{
    uint8_t other = otherChip();
    if(!secOn) scOthMine = false;
    if(!scRun || (scN == 0))
    {
        if(scCand >= 0) { scCand = -1; scBack(scCandChip, now); }
        if(scOthMine)
        {
            if(wOthN == 0) othOff();
            scOthMine = false;
        }
        return 0;
    }
    if(scNew)
    {
        scNew = false;
        if(scCand >= 0) { scCand = -1; scBack(scCandChip, now); }
        scCur[0] = scCur[1] = scStart;
        scFloor[0] = scFloor[1] = SC_NOFLOOR;
    }

    /* a channel kept: its squelch after W_SETTLE */
    if(scCand >= 0)
    {
        bool stale = (scCandEp != wEpoch) || (scCandT < txEnd);
        if(!stale && ((now - scCandT) < W_SETTLE))
            return (scCandChip == cur) ? 1 : 2;
        bool hit = !stale && (noiseOf(scCandChip) <= wThr() - 1);
        int16_t i = scCand;
        scCand = -1;
        scBack(scCandChip, now);
        if(hit)
        {
            scHitI = i;
            scRun  = false;
            scHitT = now;
        }
        else if(!stale && (i < SC_MAX)) scFalse[i] = scCandR;
        return 0;
    }

    if(((now - txEnd) < W_AFTERTX) || wVoice(now)) return 0;
    /* the main chip: X in plain FM, there for W_SLOT and quiet, and a look
     * of the watch since the last burst when there is one to do */
    bool has = false;
    for(uint8_t k = 0; (k < scN) && !has; k++) has = scMine(cur, scHz[k]);
    /* ... or under a decoder kept on a VFO (user, 20/12/2026): the decoder
     * comes first, a burst of probes (17 ms) only while nothing comes in on
     * its frequency (dwXQuiet: a beacon starts with 160 ms of carrier) */
    bool vdec = (opMode == OPMODE_DECODER) && (config->decVfo != 0);
    if(has && ((opMode == OPMODE_FM) || vdec) && !amRx() && (mAt < 0) &&
       ((now - mT) >= W_SLOT) && ((wMainN == 0) || (mT != scMainT)) &&
       (!vdec || dwXQuiet(now)))
    {
        if(noiseOf(cur) <= wThr() - 1) scQ = now;
        else if((now - scQ) >= W_HOLD)
        {
            if(scBurst(cur, now)) return 1;
            if(mT == now) return 0;         /* it probed: enough for this call */
        }
    }

    /* the other chip: its member quiet for W_SLOT (and a turn since the last
     * burst when it has two), or on for the scan alone */
    has = false;
    for(uint8_t k = 0; (k < scN) && !has; k++) has = scMine(other, scHz[k]);
    if(!has || !chipOk[other]) return 0;
    if(wOthN == 0)
    {
        if(!secOn)
        {
            freq_t hz = 0;
            for(uint8_t k = 0; (k < scN) && (hz == 0); k++)
                if(scMine(other, scHz[k])) hz = scHz[k];
            wMem_t m = { hz, W_VFO, 0, 0 };
            othSetup(&m);
            secHz     = 0;
            scOthMine = true;
        }
        if(scBurst(other, now)) return 2;
    }
    else if((oAt >= 0) && !oHold && ((now - oT) >= W_SLOT) &&
            ((wOthN < 2) || (oT != scOthT)))
    {
        if(scBurst(other, now)) return 2;
    }
    return 0;
}

/* ------------------------------------------------------------------------
 * Frequency
 * --------------------------------------------------------------------- */

/* Reference crystal error, in 0.1 ppm, applied to every frequency. */
static freq_t calFreq(freq_t f)
{
    int64_t d = ((int64_t) f * config->freqCal) / 10000000;
    return (freq_t) ((int64_t) f + d);
}

static void setFrequency(freq_t freq)
{
    uint32_t f = calFreq(freq) / 10;        // register unit: 10 Hz
    writeReg(0x39, f >> 16);
    writeReg(0x38, f & 0xFFFF);
}

/* ------------------------------------------------------------------------
 * Start-up
 * --------------------------------------------------------------------- */

/* Register table of the stock firmware, as captured by the open firmware (repeated
 * writes and their order kept) */
static const uint16_t startup[][2] =
{
    {0x00, 0x8000}, {0x00, 0x0000}, {0x37, 0x9D1F}, {0x13, 0x03DF},
    {0x12, 0x03DB}, {0x11, 0x033A}, {0x10, 0x0318}, {0x14, 0x0210},
    {0x49, 0x2AB2}, {0x7B, 0x73DC}, {0x1C, 0x07C0}, {0x1D, 0xE555},
    {0x1E, 0x4C58}, {0x1F, 0x865A}, {0x3E, 0x94C6}, {0x3F, 0x07FE},
    {0x25, 0xC1BA}, {0x3A, 0x9A7C}, {0x19, 0x1041}, {0x28, 0x0B40},
    {0x29, 0xAA00}, {0x2A, 0x6600}, {0x2C, 0x0022}, {0x2F, 0x9890},
    {0x53, 0x2028}, {0x7E, 0x303E}, {0x46, 0x6050}, {0x4A, 0x5430},
    {0x48, 0xB3BF}, {0x49, 0x2AB2}, {0x4A, 0x5430}, {0x4D, 0xA004},
    {0x4E, 0x3815}, {0x4F, 0x3F3B}, {0x77, 0xCCEF}, {0x7E, 0x303E},
    {0x40, 0x34D2}, {0x7D, 0xE912}, {0x48, 0xB3FF}, {0x09, 0x006F},
    {0x09, 0x106B}, {0x09, 0x2067}, {0x09, 0x3062}, {0x09, 0x4050},
    {0x09, 0x5047}, {0x09, 0x603A}, {0x09, 0x702C}, {0x09, 0x8041},
    {0x09, 0x9037}, {0x09, 0xA025}, {0x09, 0xB017}, {0x09, 0xC0E4},
    {0x09, 0xD0CB}, {0x09, 0xE0B5}, {0x09, 0xF09F}, {0x74, 0xDF22},
    {0x44, 0x91C1}, {0x45, 0x3040}, {0x75, 0xE61C}, {0x54, 0x91C1},
    {0x55, 0x3040}, {0x47, 0x6042}, {0x48, 0xB2BF}, {0x30, 0x0000}
};

/*
 * Bring-up measurement (2026-12-05): does the audio of each BK4829 reach the
 * MCU input PA2, alone and together? Each chip receives noise on its band
 * with the squelch open; the level on PA2 (ADC1 channel 2) is read with the
 * AF output of the chips on or muted.
 */
uint16_t rm08_adc(uint8_t channel);

static void audTune(uint8_t chip, uint32_t hz)
{
    uint32_t f = hz / 10;
    bkWrite(chip, 0x37, 0x9F1F);
    bkWrite(chip, 0x39, (uint16_t) (f >> 16));
    bkWrite(chip, 0x38, (uint16_t) f);
    bkWrite(chip, 0x43, 0x3028);
    bkWrite(chip, 0x2B, 0x0000);
    bkWrite(chip, 0x48, 0xB3BA);
    bkWrite(chip, 0x30, 0x0000);
    bkWrite(chip, 0x30, 0xBFF1);
}

static void audMeasure(const char *what)
{
    delayMs(150);
    uint32_t sum = 0, n = 1500;
    uint16_t mn = 4095, mx = 0;
    for(uint32_t i = 0; i < n; i++)
    {
        uint16_t v = rm08_adc(2);
        sum += v;
        if(v < mn) mn = v;
        if(v > mx) mx = v;
    }
    rm08_log("RM08 audio: %-22s mean %4lu  min %4u  max %4u  p-p %4u",
              what, (unsigned long) (sum / n), mn, mx, (unsigned) (mx - mn));
}

static void audioPathTest(void)
{
    rfSet(RF_VHF_RX);
    rfSet(RF_UHF_RX);
    audTune(CHIP_A, 144800000u);
    audTune(CHIP_B, 433500000u);

    for(uint8_t mute = 0; mute < 2; mute++)
    {
        if(mute) gpio_setPin(AUDIO_MUTE); else gpio_clearPin(AUDIO_MUTE);
        rm08_log("RM08 audio: PE1 (mute) = %u", mute);
        bkWrite(CHIP_A, 0x47, 0x6042); bkWrite(CHIP_B, 0x47, 0x6042);
        audMeasure("A muted, B muted");
        bkWrite(CHIP_A, 0x47, 0x6142);
        audMeasure("A on,    B muted");
        bkWrite(CHIP_A, 0x47, 0x6042); bkWrite(CHIP_B, 0x47, 0x6142);
        audMeasure("A muted, B on");
        bkWrite(CHIP_A, 0x47, 0x6142);
        audMeasure("A on,    B on");
    }

    for(uint8_t chip = CHIP_A; chip <= CHIP_B; chip++)
    {
        bkWrite(chip, 0x47, 0x6042);
        bkWrite(chip, 0x30, 0x0000);
    }
    rfClr(RF_VHF_RX);
    rfClr(RF_UHF_RX);
    gpio_setPin(AUDIO_MUTE);
}

/*
 * RM-08 bring-up: the state of the receiver in one line, shown at the bottom
 * of the screen (display driver, RM08_RFDBG). A / B: each chip answers
 * (its alignment, 0 = no answer); c the chip in use and p the RF path
 * (0 VHF PB0, 1 UHF PE12, 2 HF PE13); r its RSSI register (0x67, 9 bits),
 * n its noise (0x65), g its AF output register (0x47); a the peak to peak
 * of the audio seen by the ADC on PA2 since the last line.
 */
extern volatile uint16_t rm08_adcMin, rm08_adcMax;
void rm08_rfDiag(char *s, size_t n)
{
    uint16_t r = 0, nz = 0, g = 0;
    if(ready && chipOk[cur])
    {
        r  = bkRead(cur, 0x67) & 0x01FFu;
        nz = bkRead(cur, 0x65) & 0x007Fu;
        g  = bkRead(cur, 0x47);
    }
    uint16_t lo = rm08_adcMin, hi = rm08_adcMax;
    rm08_adcMin = 0xFFFF;
    rm08_adcMax = 0;
    unsigned pp = (hi >= lo) ? (unsigned) (hi - lo) : 0u;

    snprintf(s, n, "c%c p%d r%u n%u g%04X a%u m%u", cur ? 'B' : 'A', (int) pathOn,
             (unsigned) r, (unsigned) nz, (unsigned) g, pp, (unsigned) ((hi + lo) / 2u));
}

static void micZeroInit(void);

void radio_init(const rtxStatus_t *rtxState)
{
    config = rtxState;
    micZeroInit();

    /* bus idle: both chips deselected, clock low, data driven */
    gpio_setPin(BK_CS_A);
    gpio_setMode(BK_CS_A, OUTPUT);
    gpio_setPin(BK_CS_B);
    gpio_setMode(BK_CS_B, OUTPUT);
    gpio_clearPin(BK_CLK);
    gpio_setMode(BK_CLK, OUTPUT);
    gpio_setPin(BK_DAT);
    gpio_setMode(BK_DAT, OUTPUT);

    pathsOff();
    rfNop(RF_HF_RELAY);
    relayHf     = false;
    relayChange = getTick();

    for(uint8_t chip = CHIP_A; chip <= CHIP_B; chip++)
    {
        for(size_t i = 0; i < sizeof(startup) / sizeof(startup[0]); i++)
            bkWrite(chip, (uint8_t) startup[i][0], startup[i][1]);
        bkFindAlign(chip);
        chipOk[chip] = (align[chip] != ALIGN_UNKNOWN);

        /* audio output muted, its gain raised for the ADC of the decoders
         * as on the RD-55 */
        bkWrite(chip, 0x48, 0xB3BA);
        bkWrite(chip, 0x47, 0x6042);
    }

    cur         = CHIP_A;
    radioStatus = OFF;
    ready       = chipOk[CHIP_A] || chipOk[CHIP_B];

    /*
     * Front-end gain (register 0x13) and the FM values of 0x3D and 0x73,
     * kept to come back from the ISM scan at 868 MHz and from AM.
     */
    uint8_t ref = chipOk[CHIP_A] ? CHIP_A : CHIP_B;
    if(ready)
    {
        gainIdle = bkRead(ref, 0x13);
        fmReg3D  = bkRead(ref, 0x3D);
        fmReg73  = bkRead(ref, 0x73);
    }

    /* received audio path open to the MCU (PE1 low), speaker off */
    spkOff();
    gpio_clearPin(AUDIO_SPK_EN);
    gpio_setPin(AUDIO_MUTE);

    /* audioPathTest(): result of 2026-12-05 -- the AF outputs of BOTH chips
     * reach PA2, summed (3100 counts p-p of noise each, 6 muted); PE1 has no
     * effect on that path. */
    (void) audioPathTest;

    rm08_log("RM08: BK4829 A %s (align %u), B %s (align %u), gain 0x%04X",
              chipOk[CHIP_A] ? "ok" : "NO ANSWER", (unsigned) align[CHIP_A],
              chipOk[CHIP_B] ? "ok" : "NO ANSWER", (unsigned) align[CHIP_B],
              (unsigned) gainIdle);
}

void radio_terminate()
{
    radio_disableRtx();
    radio_disableAfOutput();
    for(uint8_t chip = CHIP_A; chip <= CHIP_B; chip++)
        bkWrite(chip, 0x30, 0x0000);
    ready = false;
}

/* ------------------------------------------------------------------------
 * AM fix (same algorithm as the RD-55 and the C62, see radio_RD55.c)
 * --------------------------------------------------------------------- */

static const struct { uint16_t reg; int8_t dB; } amFixGain[] = {
    {0x03BE,  -7},                                  /* original setting */
    {0x0000, -93}, {0x0008, -91}, {0x0010, -88}, {0x0001, -87},
    {0x0009, -85}, {0x0011, -82}, {0x0002, -81}, {0x000A, -79},
    {0x0012, -76}, {0x0003, -75}, {0x000B, -73}, {0x0013, -70},
    {0x0004, -69}, {0x000C, -67}, {0x000D, -64}, {0x001C, -61},
    {0x001D, -58}, {0x001E, -55}, {0x001F, -52}, {0x003E, -50},
    {0x003F, -47}, {0x005E, -45}, {0x005F, -42}, {0x007E, -40},
    {0x007F, -37}, {0x009F, -34}, {0x00BF, -32}, {0x00DF, -30},
    {0x00FF, -28}, {0x01DF, -26}, {0x01FF, -24}, {0x02BF, -23},
    {0x02DF, -21}, {0x02FF, -19}, {0x035E, -17}, {0x035F, -14},
    {0x037E, -12}, {0x037F,  -9}, {0x038F,  -6}, {0x03BF,  -4},
    {0x03DF,  -2}, {0x03FF,   0},
};
#define AMFIX_N ((uint8_t)(sizeof(amFixGain) / sizeof(amFixGain[0])))
#define AMFIX_DESIRED_RSSI ((int16_t)((-89 + 160) * 2))
#define AMFIX_HOLD_MS 300

static uint8_t   amFixIdx      = 0;
static int16_t   amFixPrevRssi = 0;
static long long amFixHoldEnd  = 0;

static void amFixReset(void)
{
    if(amFixIdx != 0) writeReg(0x13, gainIdle);
    amFixIdx      = 0;
    amFixPrevRssi = 0;
    amFixHoldEnd  = 0;
}

/*
 * Gain change of the AM fix in dB, against the idle setting really used:
 * gainIdle, read from the chip (0x03DF on the RM-08: -2 dB in the table),
 * not the first entry of the table (0x03BE, -7 dB: the setting of the UV-K5
 * the table comes from). Taken from the first entry, the AM level read 5 dB
 * low on the RM-08 (user, 2026-12-11: 434.2 MHz in ACARS 5 dB under 401).
 */
static int16_t amFixGainDiff(void)
{
    if(amFixIdx == 0) return 0;
    int8_t idle = amFixGain[0].dB;
    for(unsigned int i = 1; i < (sizeof(amFixGain) / sizeof(amFixGain[0])); i++)
        if(amFixGain[i].reg == gainIdle) { idle = amFixGain[i].dB; break; }
    return (int16_t)(idle - amFixGain[amFixIdx].dB);
}

static void amFixStep(void)
{
    int16_t raw  = (int16_t)(readReg(0x67) & 0x01FF);
    int16_t rssi = (amFixPrevRssi > 0) ? (int16_t)((amFixPrevRssi + raw) / 2)
                                       : raw;
    amFixPrevRssi = raw;

    long long now = getTick();
    int16_t diff_dB = (int16_t)((rssi - AMFIX_DESIRED_RSSI) / 2);

    if(diff_dB > 0)
    {
        unsigned int index = amFixIdx;
        if(diff_dB >= 10)
        {
            int16_t desired = (int16_t)(amFixGain[index].dB - diff_dB + 8);
            while(index > 1)
                if(amFixGain[--index].dB <= desired) break;
        }
        else if(index > 1) index--;
        if(index < 1) index = 1;
        if(amFixIdx != index)
        {
            amFixIdx     = (uint8_t) index;
            amFixHoldEnd = now + AMFIX_HOLD_MS;
        }
    }

    if(diff_dB >= -6) amFixHoldEnd = now + AMFIX_HOLD_MS;

    if(now >= amFixHoldEnd)
    {
        unsigned int index = amFixIdx + 1u;
        if(index > (AMFIX_N - 1u)) index = AMFIX_N - 1u;
        amFixIdx = (uint8_t) index;
    }

    writeReg(0x13, (amFixIdx == 0) ? gainIdle : amFixGain[amFixIdx].reg);
}

/* ------------------------------------------------------------------------
 * Receive configuration (as the RD-55, radio_RD55.c)
 * --------------------------------------------------------------------- */

static bool decoderRawDiscri(void)
{
    return (rxMode() == OPMODE_DECODER) &&
           ((config->decoder == DEC_ISM) || (config->decoder == DEC_SONDE) ||
            (config->decoder == DEC_MARINE) || (config->decoder == DEC_POCSAG));
}

static bool amRx(void)
{
    return ((rxMode() == OPMODE_FM) && (config->fmAm != 0)) ||
           ((rxMode() == OPMODE_DECODER) && (config->decoder == DEC_ACARS));
}

static bool ismRx(void);

static bool pocsagRx(void)
{
    return (rxMode() == OPMODE_DECODER) && (config->decoder == DEC_POCSAG);
}

static uint16_t afSelect(void)
{
    /* AM of a VFO: AF 1, as the f4hwn firmware on the BK4829 ("AM no longer
     * needs special AF setting", the demodulator is switched by 0x31 bit 0);
     * AF 7 only for ACARS, as its ACARS application does. AF 7 was used for
     * both until 2026-12-06: squeaks now and then in the AM audio (user). */
    if(ismRx()) return 0x6742;                  /* AM detector, see ismRx() */
    /* POCSAG: AF 1, the normal FM output, as the HTMod firmware of this radio
     * (with 0x2B = 0x0700 and the FM RF filter, setBandwidth): at about
     * -91 dBm 6 frames of 9 against 2 with the raw discriminator, AF 9 and
     * the widest filter (bench, 2026-12-06) */
    if(pocsagRx()) return 0x6142;
    if(decoderRawDiscri()) return 0x6942;
    if((rxMode() == OPMODE_DECODER) && (config->decoder == DEC_ACARS)) return 0x6742;
    return 0x6142;
}

/*
 * AM (the AM of a VFO, ACARS), as the f4hwn v6 firmware does it on the same
 * chip (UV-K1, radio.c RADIO_SetModulation, itself the stock UV-K1 code):
 * on the BK4829 the AM demodulator has its own enable, bit 0 of register
 * 0x31, with 0x42 = 0x6F5C and 0x2A = 0x7434; AF output 7; the AGC of the
 * chip stays on; AFC off. The first version took the BK4819 recipe of the
 * RD-55 (AF 7 alone, IF 0x49A8, AGC frozen and stepped by software): the
 * demodulator was never enabled (2026-12-05).
 * IF filter: 0x3628 wide (25 kHz, and ACARS whose 2400 Hz tone needs it),
 * 0x345C the 8.33 kHz preset.
 */
#define AM_IF_WIDE   0x3628
#define AM_IF_NARROW 0x345C
#define AM_REG3D     0x2AAB
#define AM_REG42     0x6F5C
#define AM_REG2A     0x7434
#define FM_REG2A     0x6600             /* stock start-up table */
#define AM_REG2F     0x9990
#define FM_REG2F     0x9890             /* stock start-up table */
#define AM_REG54     0x9009
#define FM_REG54     0x91C1             /* stock start-up table */
#define AM_REG55     0x31A9
#define FM_REG55     0x3040             /* stock start-up table */
#define RM08_AM_FIX 0                  /* software AM gain steps: off */

/*
 * ISM decoder: AM detector output with the front-end gain fixed at its top
 * step, as the temp433 application of the UV-K1 does on the same chip: the
 * decoder reads the envelope of the on-off keyed bursts (dec_ism.c,
 * amSample). With the FM hiss and the AGC of the chip, strong frames gave
 * nothing: the gain dropped on the first pulse and the hiss did not come
 * back in the gaps; a gain chosen by software from the level of register
 * 0x67 did not work either, that reading jumps during a frame (2026-12-06).
 */
static bool ismRx(void)
{
    return (rxMode() == OPMODE_DECODER) && (config->decoder == DEC_ISM);
}

/* on a change of settings only: the slow half of the flash */
__attribute__((section(".coldtext.bw"), noinline))
static void setBandwidth()
{
    bool narrow = (rxMode() == OPMODE_FM) && (config->bandwidth == BW_12_5);
    bool am = amRx();
    /* Raw discriminator (sondes, ISM, Marine, POCSAG): the values proven on
     * the BK4829 of the UV-K1 (Sarsat UV-K1 RP2040, f4hwn-v6 sonde.c and
     * BK4819_EnterBypass): AF 9 (the only tap past the speech filter), wide
     * IF 0x7E2C, 0x3D = 0x2AAB, AFC off. */
    bool raw = decoderRawDiscri();
    bool sar = (rxMode() == OPMODE_DECODER) && (config->decoder == DEC_SARSAT);
    if(am)       writeReg(0x43, narrow ? AM_IF_NARROW : AM_IF_WIDE);
    else if(ismRx()) writeReg(0x43, 0x7E28);    /* widest RF filters, as temp433 */
    else if(pocsagRx()) writeReg(0x43, 0x3028); /* FM filter, as HTMod */
    /* SARSAT: as the UV-K1 firmware that decodes better on weak beacons
     * (user, 20/12/2026; f4hwn-v6 sarsat.c: BK4819_SetFilterBandwidth(WIDE,
     * true) = 0x3628). Bits 11:9 are the RF filter the chip takes on a WEAK
     * signal: 000 with 0x3028, its narrowest, exactly when the beacon is
     * weak; 011 here, the same as on a strong one */
    else if(sar) writeReg(0x43, 0x3628);
    else if(raw) writeReg(0x43, 0x7E2C);
    else         writeReg(0x43, narrow ? 0x4048 : 0x3028);
    writeReg(0x3D, (raw || am) ? AM_REG3D : fmReg3D);
    {
        static uint16_t fmReg42 = 0;        /* value of the chip out of reset */
        static uint16_t fmReg28 = 0;
        if(fmReg42 == 0) fmReg42 = readReg(0x42);
        if(fmReg28 == 0) fmReg28 = readReg(0x28);
        uint16_t r31 = readReg(0x31);
        writeReg(0x31, am ? (uint16_t) (r31 | 1u) : (uint16_t) (r31 & ~1u));
        writeReg(0x42, am ? AM_REG42 : fmReg42);
        writeReg(0x2A, am ? AM_REG2A : FM_REG2A);
        /* The rest of the AM profile of the f4hwn firmware (radio.c,
         * AUDIO_ApplyAMProfile "STOCK", 2026-12-06): 0x2F, the two RX audio
         * filter coefficients, and no RX noise gate (0x28 bit 8, set by the
         * start-up table of this radio: it chops an AM audio whose level
         * follows the signal). */
        writeReg(0x2F, am ? AM_REG2F : FM_REG2F);
        /* SARSAT: the two coefficients of the UV-K1 firmware on its SARSAT
         * screen (its "FLAT" profile, 0x9009 / 0x3200), not the start-up
         * table of this radio */
        writeReg(0x54, am ? AM_REG54 : (sar ? 0x9009 : FM_REG54));
        writeReg(0x55, am ? AM_REG55 : (sar ? 0x3200 : FM_REG55));
        writeReg(0x28, am ? (uint16_t) (fmReg28 & ~(1u << 8)) : fmReg28);
    }
    /* AFC off (bit 4) in AM and in every decoder mode: the decoders want
     * the signal where it is, not pulled by the chip (user, 2026-12-05) */
    bool dec = (rxMode() == OPMODE_DECODER);
    writeReg(0x73, (am || dec) ? (uint16_t) (fmReg73 | (1u << 4)) : fmReg73);

    /* RX audio filters, register 0x2B (bit 10: 300 Hz high-pass off, bit 9:
     * 3 kHz low-pass off, bit 8: de-emphasis off). As the v6 firmware of the
     * UV-K1 (same chip), which decodes on air: SARSAT and the sondes with
     * the three off (0x0700). SARSAT stays on AF 1 (FM), whose speech filter
     * still cuts near 3 kHz -- the 12 kHz capture needs no other anti-alias
     * filter. (A first try without the low-pass decoded worse, but the
     * decoder then ran from the slow part of the flash, 2026-12-05.) */
    uint16_t r2b = 0x0000;
    if(rxMode() == OPMODE_DECODER)
        r2b = ((config->decoder == DEC_ISM) || (config->decoder == DEC_SONDE) ||
               (config->decoder == DEC_MARINE) || (config->decoder == DEC_SARSAT) ||
               (config->decoder == DEC_POCSAG)) ? 0x0700 :
              (config->decoder == DEC_ACARS) ? 0x0300 : 0x0500;
    else if((rxMode() == OPMODE_FM) && (config->fmDiscri != 0))
        r2b = 0x0500;
    else if(am)
        r2b = 0x0500;               /* f4hwn "STOCK" AM profile (was 0x0100) */
    writeReg(0x2B, r2b);

    /* AGC, register 0x7E: frozen when the software AM fix sets the gain,
     * and in the ISM decoder (AM envelope, see ismRx) */
    bool ism = ismRx();
    uint16_t r7e = readReg(0x7E);
    r7e = (uint16_t)((r7e & ~(1u << 15) & ~(7u << 12)) |
                     ((((am && RM08_AM_FIX) || ism) ? 1u : 0u) << 15) | (3u << 12));
    writeReg(0x7E, r7e);
    if(!am) amFixReset();

    /*
     * Level of the audio output, also the ADC tap of the decoders: register
     * 0x48, Gain2 in bits 9:4 (0.5 dB per step) and the DAC gain in bits 3:0
     * (2 dB per step, the "Gain dec" setting). On this radio the input of
     * the MCU is far more sensitive than on the RD-55: with the RD-55 value
     * of Gain2 (59) the right setting was 1 of 15, with nothing left under
     * it (user, 2026-12-05). Gain2 is 12 dB lower in the decoders (35): the
     * same level is now setting 7, in the middle of the range. FM listening
     * keeps the RD-55 value: it is also what the speaker gets.
     */
    /* FM listening: 6 instead of the 10 of the RD-55 (8 dB less). At 10 the
     * open-squelch noise clipped on the MCU input (0..3100 counts around a
     * rest level of 1208, 2026-12-05), which spoiled the audio spectrum and
     * the APRS decoding on the VFO in use; the speaker is 8 dB quieter, the
     * volume knob makes up for it (asked by the user). */
    /* 6 still clipped: measured on the console on both chips, squelch closed
     * or open, 0..3100 counts on noise (2026-12-05); a noise of +-220 counts
     * at Gain2 35 / gain 2 gives +-2200 here at 6 for a rest level of 1208.
     * At 2 (8 dB less again): about +-880. */
    /* Measured 2026-12-12 (LibreSDR, 1 kHz tone, console A0): at Gain2 59
     * the level on PA2 grows linearly with the DAC gain (2 -> 4 = x2, not
     * 2 dB per step), about +-145 counts per kHz of deviation at 2, around
     * a rest level of 1208; the output stops at 0 and at ~3100 counts. At 5
     * a +-3 kHz deviation gives 138..2280 (no clipping), +-5 kHz clips on
     * the low side from 4 (at 3: 137..2277). FM listening at 5: 8 dB more
     * on the speaker than the 2 used up to now (user: as much gain as the
     * input takes). AM and the decoders keep their own levels. */
    uint16_t g = (rxMode() == OPMODE_DECODER) ? (config->sarsatGain & 0x0F)
                                            : (am ? 0x02 : FM_AF_DAC);
    if(am)
    {
        g = (uint16_t) (g + config->amBoost);
        if(g > 15) g = 15;
    }
    if(decoderRawDiscri())
    {
        /* Raw tap: the setting moves Gain2 by 0.5 dB steps around the level
         * that suits (former setting 1 = Gain2 35, DAC gain 1 = step 4 here;
         * former 2 = step 8), the DAC gain stays at 1 (2026-12-06) */
        writeReg(0x48, (uint16_t) (0xB000u | ((31u + (g & 0x0Fu)) << 4) | 1u));
    }
    else
        writeReg(0x48, ((rxMode() == OPMODE_DECODER) ? DEC_AF_BASE : 0xB3B0) | g);
}

void radio_setOpmode(const enum opmode mode)
{
    opMode = mode;
    if(ready) setBandwidth();
}

bool radio_checkRxDigitalSquelch()
{
    if(!ready || (radioStatus != RX)) return false;

    /* the watch: the chip and the tone of the VFO the speaker plays */
    uint8_t chip = cur, mode = subMode;
    if(pickSrc() == 2) { chip = otherChip(); mode = othSub; }
    if(mode == 0) return false;

    uint16_t r = bkRead(chip, 0x0C);
    if(mode == 1) return (r & 0x0C00) == 0x0400;
    if((r & 0x0C00) != 0) return false;
    return (r >> 14) == ((mode == 2) ? 1 : 2);
}

/*
 * True when the VFO the speaker plays asks for a tone squelch of its own:
 * the one in use (X), or the one a chip of the watch holds. OpMode_FM gates
 * the audio with it instead of the setting of X alone.
 */
bool radio_rm08ToneOn(void)
{
    bool x = (config->rxToneEn != 0) || (config->rxDcs != 0);
    if(!ready || (radioStatus != RX)) return x;
    int8_t s = pickSrc();
    if((s == 1) && (mAt >= 0)) return (wMain[mAt].tone != 0) || (wMain[mAt].dcs != 0);
    if((s == 2) && (oAt >= 0)) return (wOth[oAt].tone != 0) || (wOth[oAt].dcs != 0);
    return x;
}

/*
 * Speaker: amplifier supply PE4. The received audio keeps flowing to the MCU
 * whatever the squelch (PE1 low while receiving): the decoders read it.
 */
void radio_enableAfOutput()
{
    /* the speaker opens on what radio_getNoise() showed: src */
    afOpen = true;
    if(hfHold) return;
    if(ready && (radioStatus == RX)) applyAf();
    spkOn();
}

void radio_disableAfOutput()
{
    afOpen = false;
    if(hfHold) return;
    spkOff();
    if(ready && (radioStatus == RX)) applyAf();
}

/*
 * Satellites (ui_sat.c): the Doppler correction moves the receive frequency
 * by a few hundred hertz every few seconds. While radio_rm08SatFine() is
 * on, a change of the frequency alone, on the same chip and path, only
 * retunes the chip (radio_tuneRx) instead of starting the reception again.
 */
static volatile bool satFine = false;
static freq_t        rxOnHz  = 0;               /* what startRx() set up */
static uint8_t       rxOnCfg[9];

static void rxCfgSnap(uint8_t *c)
{
    c[0] = config->bandwidth;
    c[1] = config->fmAm;
    c[2] = config->fmDiscri;
    c[3] = config->rxToneEn;
    c[4] = (uint8_t) config->rxTone;
    c[5] = (uint8_t) (config->rxTone >> 8);
    c[6] = config->rxDcs;
    c[7] = config->decoder;
    c[8] = opMode;
}

void radio_rm08SatFine(bool on)
{
    satFine = on;
}

static void startRx(freq_t freq)
{
    lookFm = false;
    rxOnHz = freq;
    rxCfgSnap(rxOnCfg);
    selectRx(freq);
    amFixReset();
    writeReg(0x13, (freq > 630000000) ? 0x03FF : gainIdle);
    writeReg(0x78, 0x0000);                 /* hardware RSSI gates off */
    writeReg(0x4F, 0x2A29);
    writeReg(0x24, 0x87FF);
    writeReg(0x31, 0x0000);                 /* VOX, scramble off */
    setFrequency(freq);
    setBandwidth();
    if(opMode == OPMODE_FM)
        setSubAudio((config->rxToneEn != 0) ? config->rxTone : 0, config->rxDcs);
    else
        setSubAudio(0, 0);
    writeReg(0x52, 0x0292);
    writeReg(0x37, 0x9F1F);
    writeReg(0x30, 0x0000);
    writeReg(0x30, 0xBFF1);
    wReset(freq);
    gpio_clearPin(AUDIO_MUTE);
    gpio_setPin(AUDIO_SPK_EN);              /* RM-08: the chips' audio to the ADC */
}

void radio_enableRx()
{
    if(!ready) return;
    if(!chipOk[chipFor(config->rxFrequency)]) return;
    startRx(config->rxFrequency);
    radioStatus = RX;
}

/* ------------------------------------------------------------------------
 * Transmission (RM08_TX_ENABLE)
 *
 * Sequence and register values of the open firmware (radio_transmit()), captured from
 * the stock firmware and tried on the radio by its author: receivers off,
 * transmit path of the band, the table below, deviation, tone, frequency,
 * register 0x30 = 0xC1FE, then, last, the power on DAC channel 2 (APC).
 * The power comes down first when the transmission ends (radio_disableRtx).
 *
 * Power: the APC voltage is the 8-bit value of the factory calibration of
 * the radio, as the stock firmware uses it (family firmware 0x0801E2E0, written to
 * the 8-bit DAC register). External flash, 0xF000: three groups of four
 * 16-byte blocks -- high, medium and low power -- each group holding UHF
 * (one value per 10 MHz from 400 MHz), VHF (one per 3 MHz from 130 MHz),
 * the HF segment and 350-400 MHz. Read on the user's radio 2026-12-05:
 * about 0xDC high, 0x96 medium, 0x6F-0x80 low. Service -> PwrL / PwrM /
 * PwrH move it by 2 counts per step.
 * --------------------------------------------------------------------- */

int rd55_flashRead(uint32_t address, void *data, size_t len);
/* RM-08 (V0.15 0x08012508 loads it, 0x0801F640 looks it up; the same layout
 * in the CHIRP driver of the radio): the factory calibration at 0xF000,
 * read even with the storage off (nvmem_RM08.c). APC: three groups of four
 * 16-byte blocks, high / medium / low, each UHF (one value per 10 MHz from
 * 400 MHz), VHF (one per 3 MHz from 130 MHz), 200-300 MHz and 350-400 MHz,
 * as on other radios of the family; 18-90 MHz apart (0xF190). PA gain of the chip, the same
 * layout at 0xF300: an index 0..11 into gain36[] below, register 0x36.
 * 0xFF is an erased value (the CHIRP driver says so too): no power there.
 * The user's radio (backup of 2026-12-14): high VHF 0xD2, UHF 0xEB at 420-
 * 450 MHz and 0xFF around; medium 0xB4 / 0xC8; low 0x82 / 0x4B; PA gain
 * index 0 everywhere (0x7F, the family default). */
int rm08_calRead(uint32_t address, void *data, size_t len);
#define calRead rm08_calRead

/* once per transmission: in the slow part of the flash (.restext, after
 * _hot_end), the fast part is full (RM-08, 2026-12-14) */
#define TX_COLD __attribute__((section(".restext.tx"), noinline))

/* the APC value on the DAC now, 0 when not transmitting: the radio has no
 * power detector, the screens show this drive (ui_sat.c, the VFO meter) */
static volatile uint8_t txApcNow = 0;

uint8_t radio_rm08TxApc(void)
{
    return txApcNow;
}

/*
 * CB and 26-30 MHz (FM). V0.15 sends everything
 * below 100 MHz as its band 4 (0x08016CF4): chip B, receive path PE13,
 * transmit path PE14 (0x0801E0A4), the third antenna socket of the radio
 * (27 MHz); its transmit set-up has nothing else for that band (0x0801FF38,
 * 0x0801F0A0), only the power: the table of 18-90 MHz below.
 */
/* Transmission allowed from 26 to 30 MHz (user, 2026-12-18): the CB and the
 * 10 m band among them */
#define LOWTX_LO 26000000u
#define LOWTX_HI 30000000u

static inline bool isLowTx(freq_t f)
{
    return (f >= LOWTX_LO) && (f <= LOWTX_HI);
}

/* Levels of 26-30 MHz, set in the firmware (user, 2026-12-18: "L 1 W, M
 * 2.5 W", then "le max possible sans saturer"; 5 W the maker's figure),
 * from the high entry of the factory calibration. Measured at 27 MHz into
 * 50 ohms: 0x45 0.3 W, 0x4F 0.7 W, 0x54 1 W, 0x66 4.3 W, 0x7D 5.5 W, 0x8C
 * 5.5 W (and no more whatever the Service trim, on a supply set too low):
 * about 0.35 dB per count. On a supply set right, 7 W at 0x8C, with what
 * looked like self-oscillation; then "baisser legerement ... equivalent a -3
 * dans menu service": 3 steps of 2 under 0x8C, 0x86 (9 over the factory
 * value): "puissance Ok, max 7w". 2.5 W about 0x5F (30 under it), 1 W 0x54 (41 under it). */
#define LOWTX_H_OVER  9u
#define LOWTX_M_UNDER 30u
#define LOWTX_L_UNDER 41u

/* index in the 18-90 MHz tables (V0.15 0x0801F640): one entry for 15-23
 * MHz, one per MHz from 24 to 31, one for 32-39, one per 10 MHz above */
TX_COLD static uint32_t lowIdx(uint32_t mhz)
{
    if(mhz <= 23) return 0;
    if(mhz <= 31) return mhz - 23;
    if(mhz <= 39) return 9;
    uint32_t i = 10 + (mhz - 40) / 10;
    return (i > 15) ? 15 : i;
}

/* APC value for the frequency and the level (0 low, 1 medium, 2 high); 0
 * when the calibration cannot be read: no power then */
TX_COLD static uint8_t txApc(freq_t freq, uint8_t level)
{
    uint32_t mhz   = freq / 1000000u;
    uint32_t group = (level >= 2) ? 0 : ((level == 1) ? 1 : 2);
    uint32_t blk, idx;
    if(freq < 130000000u)
    {
        /* 18-90 MHz: 0xF190 high, 0xF1A0 medium, 0xF1B0 low (V0.15
         * 0x0801F640; the user's radio, 27 MHz: 0x7D / 0x4F / 0x45). An
         * entry left blank (0xFF: 26, 28 and 30 MHz at high on the user's
         * radio) would put the APC at its top in V0.15: the nearest one
         * instead. */
        if((freq < 18000000u) || (freq > 90000000u)) return 0;
        idx = lowIdx(mhz);
        /* 26-30 MHz: the high entry, medium and low from it (above) */
        if(isLowTx(freq)) group = 0;
        uint32_t a = 0xF190u + group * 16u;
        uint8_t v = 0xFF;
        static const int8_t near[5] = { 0, 1, -1, 2, -2 };
        for(uint8_t k = 0; (k < 5) && (v == 0xFF); k++)
        {
            int32_t i = (int32_t) idx + near[k];
            if((i < 0) || (i > 15)) continue;
            if(calRead(a + (uint32_t) i, &v, 1) != 0) return 0;
        }
        if((v == 0xFF) || (v < 0x20)) return 0;
        if(isLowTx(freq))
        {
            if(level >= 2) return (uint8_t) ((v + LOWTX_H_OVER > 0xFFu) ? 0xFFu : v + LOWTX_H_OVER);
            uint32_t under = (level == 1) ? LOWTX_M_UNDER : LOWTX_L_UNDER;
            if(v < under + 0x20u) return 0;
            v = (uint8_t) (v - under);
        }
        return v;
    }
    if(freq < VHF_TOP) { blk = 1; idx = (mhz >= 130) ? (mhz - 130) / 3 : 0; if(idx > 15) idx = 15; }
    else               { blk = 0; idx = (mhz >= 400) ? (mhz - 400) / 10 : 0; if(idx > 12) idx = 12; }

    uint8_t v = 0;
    if(calRead(0xF000u + (group * 4u + blk) * 16u + idx, &v, 1) != 0) return 0;
    if((v == 0xFF) || (v < 0x20)) return 0;         /* blank or absurd */
    /* medium and low under the factory calibration (user, 2026-12-18: "M
     * 10 W, L 5 W" on both bands; high kept, 25 W VHF, 22 W UHF). Measured
     * into 50 ohms with the factory values (this radio: VHF H D2 / M B4 / L
     * 82, UHF H EB / M C8 / L 4B): VHF 25 / 18 / 8 W, UHF 22 / 18 / 5 W. The
     * power about straight with the APC on each band; then measured: VHF
     * 0x74 5.4 W, 0x8C 9.7 W, UHF 0x7B 7.8 W (UHF bends under 18 W), and
     * set between the nearest points: VHF 10 W at 0x8D (39 under the
     * factory medium), 5 W at 0x72 (16 under the low); UHF 10 W at 0x8D
     * (59 under the medium), 5 W at the low itself. Service -> PwrL / PwrM
     * / PwrH still trims each band. */
    if(level < 2)
    {
        static const uint8_t under[2][2] = { { 0, 59 },     /* UHF: L, M */
                                             { 16, 39 } };  /* VHF: L, M */
        uint8_t u = under[blk][level];
        if(v < u + 0x20u) return 0;
        v = (uint8_t) (v - u);
    }
    return v;
}

/* register 0x36 for the frequency and the level: the PA gain index of the
 * calibration, as V0.15 0x0801FD3C (an index above 11 is taken as 11) */
TX_COLD static uint16_t txGain36(freq_t freq, uint8_t level)
{
    static const uint8_t gain36[12] = { 0x3F, 0x36, 0x2D, 0x24, 0x1B, 0x12,
                                        0x09, 0x00, 0x02, 0x03, 0x04, 0x08 };
    uint32_t mhz   = freq / 1000000u;
    uint32_t group = (level >= 2) ? 0 : ((level == 1) ? 1 : 2);
    uint32_t blk, idx;
    /* 18-90 MHz: the VHF gain tables with the index of the low band (V0.15
     * 0x0801F640 reads both from the same pointers) */
    if(freq < 130000000u) { blk = 1; idx = lowIdx(mhz); }
    else if(freq < VHF_TOP) { blk = 1; idx = (mhz >= 130) ? (mhz - 130) / 3 : 0; if(idx > 15) idx = 15; }
    else               { blk = 0; idx = (mhz >= 400) ? (mhz - 400) / 10 : 0; if(idx > 15) idx = 15; }
    uint8_t g = 0;
    if(calRead(0xF300u + (group * 4u + blk) * 16u + idx, &g, 1) != 0) g = 0;
    if(g > 11) g = 11;
    return (uint16_t) (0x40u | gain36[g]);
}

/* the same with the trim of Service -> PwrL / PwrM / PwrH (2 counts a step) */
TX_COLD static uint8_t txApcTrim(freq_t freq, uint8_t level)
{
    int32_t apc = txApc(freq, level);
    if(apc == 0) return 0;
    /* 26-30 MHz: its own trims (this session only, ui_v6.c ui_lowTrim) */
    apc += 2 * config->pwrTrim[(isLowTx(freq) ? 6 : (freq < 300000000) ? 0 : 3) + level];
    if(apc < 0)    apc = 0;
    if(apc > 0xFF) apc = 0xFF;
    return (uint8_t) apc;
}

/* 0x36 = 0x007F: PA-CTL output off, PA gains 1 and 2 at their maximum. Tried
 * 2026-12-08 with the PA-CTL output on at every bias 1..255 (Service item,
 * since removed): no change at all, 6.7 W at most in UHF with the APC at 255
 * -- the PA-CTL pin does nothing on this board, the limit is the final
 * stage. */
static const uint16_t txSetup[][2] =
{
    {0x70, 0x0000}, {0x58, 0x0000}, {0x3F, 0x0000}, {0x59, 0x0028},
    {0x24, 0x87DF}, {0x31, 0x0000}, {0x40, 0x350A}, {0x47, 0x6042},
    {0x48, 0xB2BF}, {0x37, 0x9D1F}, {0x30, 0x0000}, {0x47, 0x6142},
    {0x30, 0x0000}, {0x51, 0x0000}, {0x52, 0x0292}, {0x7D, 0xE924},
    {0x30, 0x0200}, {0x7D, 0xE93F}, {0x36, 0x007F}
};

/* a tone level of the factory calibration (0xF210 block: 0xF211 CTCSS,
 * 0xF212 DCS, as V0.15 0x0800A9F4 / 0x0800DC90 use them), def when blank */
TX_COLD static uint8_t calLevel(uint32_t a, uint8_t def)
{
    uint8_t v = 0xFF;
    if((rm08_calRead(a, &v, 1) != 0) || (v == 0xFF)) return def;
    return (uint8_t) (v & 0x7F);
}

/* 1750 key on the RM-08: Tone1 of the chip, as V0.15 sends its tone burst
 * (0x0801033C -> 0x0801FFCC(1): 0x71 = f x 10.32444, 0x70 = 0x9700, 0x30 =
 * 0xC3FA, microphone ADC off; 0x0801FF8C ends it). The stock firmware never
 * drives PC12: the DAC 1 path is not proven on this board. */
static bool bkTone = false;

/* transmit link again, with or without the microphone (V0.15 0x0801F96C:
 * 0x30 = 0, 50 us, then the new value) */
TX_COLD static void txLink(void)
{
    writeReg(0x30, 0x0000);
    delayUs(50);
    writeReg(0x30, bkTone ? 0xC3FA : 0xC1FE);
}

/*
 * RM-08: APRS AFSK made by Tone1 of the BK4829, as the UV-K5 ports of the
 * RP2040 project (firmware/f4hwn-v6, App/app/aprs.c APRS_SendTones), which
 * work on the air (user, 2026-12-17: "tu peux prendre les mêmes réglages"):
 * REG_70 = tone 1 on, one gain for both tones (64 there, from the APRS
 * level here, AFSK_DEV below); REG_71 = f x
 * 10.32444, written only when the tone changes (a run of one tone stays
 * phase continuous); the microphone ADC off (REG_30 0xC3FA, as the 1750).
 * The bits are clocked by TMR5 at 1200 Hz: the UV-K5 busy-waits on SysTick
 * for the whole frame, which would freeze every thread here. The state of
 * the frame (afsk_tx_t, aprs_tx.c) is stepped by the interrupt alone.
 */
/* Deviation of the APRS tones, set in the firmware (user, 2026-12-17: "pas
 * besoin du niveau, cela est réglé dans le firmware"): REG_40 bits 11:0,
 * Tone1 at its lowest gain (1) -- its lowest one already gave 3.5 kHz with
 * REG_40 at 0x50A. REG_40 is not linear, the deviation goes as its cube
 * (RM-08, the user's meter: 1106 -> 2.2 kHz, 1228 -> 3.0, 1276 -> 3.3,
 * 1290 -> 3.5, 1326 -> 3.6). 1228: 3.0 kHz -- the deviation is made inside
 * the chip. The SSTV tones (radio_rm08SstvGo) go out at the same level. */
#define AFSK_DEV 1228u

static afsk_tx_t *volatile afskTx   = NULL;
static volatile bool       afskDone = false;
static volatile int8_t     afskCur  = 0;
static volatile uint16_t   bkReqHz  = 0;    /* tone asked for the next key-up */

static uint16_t toneWord(uint32_t hz)
{
    return (uint16_t) ((hz * 1032444u + 50000u) / 100000u);
}

/*
 * SSTV by Tone1 (RM-08): the thread queues the tones ahead, one entry
 * (word << 16) | length in ticks of 2 MHz (at most 20000: the 16-bit dates
 * below stay apart by less than half a turn), word 0 = no tone, the carrier
 * alone. TMR5 runs free, its compare 1 comes at the start of each entry; the
 * dates are absolute: an entry the interrupt comes too late for is skipped
 * and the next ones keep their dates, the picture does not lean. The bus
 * held by a thread (a read, ~250 us) delays the write of the next tone only
 * (host bench tests/sstv_tx/bk.c, the five modes decoded, 2026-12-18).
 */
static volatile uint32_t *volatile sqBuf = NULL;
static uint16_t           sqSize = 0;
static volatile uint16_t  sqRd   = 0;
static volatile uint16_t  sqWr   = 0;
static volatile bool      sqEnd  = false;   /* the thread queued its last tone */
static volatile bool      sqDone = false;   /* and it was played             */
static uint16_t           sqDue  = 0;       /* date of the next entry        */
static uint16_t           sqCur  = 0;       /* word on the chip, 0: Tone1 off */
static volatile uint16_t  sqLate = 0;       /* entries over before their turn */
static volatile uint16_t  sqDry  = 0;       /* the queue found empty          */

static void sstvIrq(void)
{
    /* a flag left by the last pass, before the date */
    if((int16_t) (uint16_t) (sqDue - (uint16_t) TIM5->CNT) > 0) return;
    for(uint8_t k = 0; k < 16; k++)
    {
        uint16_t rd = sqRd;
        if(rd == sqWr)
        {
            if(sqEnd)
            {
                TIM5->CR1  = 0;
                TIM5->DIER = 0;
                sqDone     = true;
                return;
            }
            /* empty: the tone goes on, the timeline starts again 1 ms on */
            if(sqDry < 0xFFFFu) sqDry++;
            sqDue      = (uint16_t) (TIM5->CNT + 2000u);
            TIM5->CCR1 = sqDue;
            return;
        }
        uint32_t e   = sqBuf[rd];
        uint16_t end = (uint16_t) (sqDue + (uint16_t) e);
        sqRd  = (uint16_t) ((rd + 1u == sqSize) ? 0u : rd + 1u);
        sqDue = end;
        if((int16_t) (uint16_t) ((uint16_t) TIM5->CNT - end) >= 0)
        {
            if(sqLate < 0xFFFFu) sqLate++;
            continue;
        }
        uint16_t w = (uint16_t) (e >> 16);
        if(w != sqCur)
        {
            if(w == 0) bkWriteRaw(cur, 0x70, 0x0000);
            else
            {
                bkWriteRaw(cur, 0x71, w);
                if(sqCur == 0) bkWriteRaw(cur, 0x70, 0x8100);   /* gain 1 */
            }
            sqCur = w;
        }
        TIM5->CCR1 = end;
        if((int16_t) (uint16_t) (end - (uint16_t) TIM5->CNT) > 0) return;
    }
    TIM5->CCR1 = (uint16_t) (TIM5->CNT + 4u);   /* more to catch up: again */
}

/*
 * A tone on the speaker, in reception: the MCU has no path to the speaker,
 * only the audio outputs of the chips reach it. Tone1 of the main chip sent
 * to its audio output (REG_47 type 3, the beep of the UV-K5 firmwares:
 * BK4819_PlayTone), the receiver of that chip off for the time of the tone.
 * Asked by the UI thread, done here in the rtx thread (beepStep), between
 * two steps of the watch, which waits.
 */
#define BEEP_GAIN 40u
static volatile uint16_t beepReq = 0;       /* Hz, 0: none */
static uint16_t          beepHz  = 0;       /* on the chip */

void radio_rm08Beep(uint16_t hz)
{
    beepReq = hz;
}

TX_COLD static bool beepStep(long long now)
{
    uint16_t rq = beepReq;
    if(rq == beepHz) return (beepHz != 0);
    if(rq != 0)
    {
        if(beepHz == 0)
        {
            mainHome(now);
            if(secOn) bkWrite(otherChip(), 0x47, 0x6042);
            writeReg(0x47, 0x6342);
            writeReg(0x70, (uint16_t) (0x8000u | (BEEP_GAIN << 8)));
            writeReg(0x30, 0x0000);
            writeReg(0x30, 0x0302);         /* AF DAC, DISC mode, TX DSP */
            gpio_setPin(AUDIO_AMP_PWR);
        }
        writeReg(0x71, toneWord(rq));
    }
    else
    {
        writeReg(0x70, 0x0000);
        writeReg(0x71, 0x0000);
        writeReg(0x30, 0x0000);
        writeReg(0x30, 0xBFF1);
        if(!afOpen) gpio_clearPin(AUDIO_AMP_PWR);
        mT = now;
        applyAf();
    }
    beepHz = rq;
    return (rq != 0);
}

void TIM5_IRQHandler(void) __asm__("_Z15TIM5_IRQHandlerv");

void __attribute__((used)) TIM5_IRQHandler(void)
{
    TIM5->SR = 0;
    if(sqBuf != NULL)
    {
        sstvIrq();
        return;
    }
    afsk_tx_t *t = afskTx;
    if(t == NULL) return;
    int tone = afsk_nextTone(t);
    if(tone < 0)
    {
        TIM5->CR1  = 0;
        TIM5->DIER = 0;
        afskTx   = NULL;
        afskDone = true;
        return;
    }
    if(tone != afskCur)
    {
        afskCur = (int8_t) tone;
        bkWriteRaw(cur, 0x71, toneWord(tone ? 2200u : 1200u));
    }
}

/* the tone of the next key-up: Tone1 of the chip in place of the
 * microphone (APRS frame: its mark, then radio_rm08AfskStart; calibration:
 * 2200 Hz held); 0: the usual source */
void radio_rm08BkTone(uint16_t hz)
{
    bkReqHz = hz;
}

/* the frame t (afsk_begin done) clocked out on the running transmission */
bool radio_rm08AfskStart(afsk_tx_t *t)
{
    if(!ready || (radioStatus != TX) || !bkTone) return false;
    afskDone = false;
    afskCur  = 0;                           /* txSource left the mark on */
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
    __DSB();
    TIM5->CR1  = 0;
    TIM5->PSC  = (uint16_t) (SystemCoreClock / 1200000u - 1u);  /* 1.2 MHz */
    TIM5->ARR  = 999u;                                          /* 1200 Hz */
    TIM5->CNT  = 0;
    TIM5->EGR  = 1;
    TIM5->SR   = 0;
    afskTx     = t;
    TIM5->DIER = 1;
    NVIC_SetPriority(TIM5_IRQn, 3);
    NVIC_ClearPendingIRQ(TIM5_IRQn);
    NVIC_EnableIRQ(TIM5_IRQn);
    TIM5->CR1  = 1;
    return true;
}

bool radio_rm08AfskDone(void)
{
    return afskDone;
}

void radio_rm08AfskStop(void)
{
    if(RCC->APB1ENR & RCC_APB1ENR_TIM5EN)
    {
        TIM5->CR1  = 0;
        TIM5->DIER = 0;
        TIM5->SR   = 0;
    }
    NVIC_ClearPendingIRQ(TIM5_IRQn);
    afskTx = NULL;
    sqBuf  = NULL;
}

/* SSTV: the queue (size entries, memory of the caller), empty; the thread
 * fills it with radio_rm08SstvPut before radio_rm08SstvGo */
TX_COLD void radio_rm08SstvOpen(uint32_t *q, uint16_t size)
{
    radio_rm08AfskStop();
    sqSize = size;
    sqRd   = 0;
    sqWr   = 0;
    sqEnd  = false;
    sqDone = false;
    sqLate = 0;
    sqDry  = 0;
    sqBuf  = q;                             /* the interrupt is off: no harm */
}

/* free entries of the queue */
TX_COLD uint16_t radio_rm08SstvRoom(void)
{
    if(sqSize == 0) return 0;
    return (uint16_t) ((sqRd + sqSize - sqWr - 1u) % sqSize);
}

/* n entries behind the others (room checked by the caller) */
TX_COLD void radio_rm08SstvPut(const uint32_t *e, uint16_t n)
{
    uint16_t wr = sqWr;
    for(uint16_t i = 0; i < n; i++)
    {
        sqBuf[wr] = e[i];
        wr = (uint16_t) ((wr + 1u == sqSize) ? 0u : wr + 1u);
    }
    __DMB();
    sqWr = wr;
}

/* the queue played on the running transmission, from Tone1 as txSource left
 * it (on, at the tone of radio_rm08BkTone) */
TX_COLD bool radio_rm08SstvGo(void)
{
    if(!ready || (radioStatus != TX) || !bkTone || (sqBuf == NULL)) return false;
    sqCur = toneWord(bkReqHz);
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
    __DSB();
    TIM5->CR1   = 0;
    TIM5->DIER  = 0;
    TIM5->PSC   = (uint16_t) (SystemCoreClock / 2000000u - 1u);  /* 2 MHz */
    TIM5->ARR   = 0xFFFFu;
    TIM5->CCMR1 = 0;                        /* compare 1, no output */
    TIM5->CCER  = 0;
    TIM5->CNT   = 0;
    TIM5->EGR   = 1;
    TIM5->SR    = 0;
    sqDue       = 100;                      /* 50 us */
    TIM5->CCR1  = sqDue;
    TIM5->DIER  = 2;                        /* compare 1 interrupt */
    NVIC_SetPriority(TIM5_IRQn, 3);
    NVIC_ClearPendingIRQ(TIM5_IRQn);
    NVIC_EnableIRQ(TIM5_IRQn);
    TIM5->CR1   = 1;
    return true;
}

/* no more tones: done once the queue is played */
TX_COLD void radio_rm08SstvEnd(void)
{
    sqEnd = true;
}

TX_COLD bool radio_rm08SstvDone(void)
{
    return sqDone;
}

/* entries skipped (late) << 16 | times the queue was found empty */
TX_COLD uint32_t radio_rm08SstvStats(void)
{
    return ((uint32_t) sqLate << 16) | sqDry;
}

/* Audio source of the transmission: the microphone goes straight to the
 * chip (PB8 low selects the radio microphone, unless an accessory is
 * plugged); the tones of the MCU (1750 Hz, APRS, SSTV) are made by Tone1 of
 * the chip. The DAC 1 path of the family (PC12 high) is kept below for the
 * other sources, it is not proven on this board. */
/* the 0 dB of "Mic": 0x7D counts (half a dB each) under the factory value */
#define MIC_ZERO_UNDER 19

/* the factory 0x7D value of this radio (calibration 0xF210), read once at
 * start (radio_init) */
static uint8_t micCal = 23;

TX_COLD static void micZeroInit(void)
{
    uint8_t mb = 0xFF;
    if((rm08_calRead(0xF210u, &mb, 1) == 0) && (mb != 0xFF)) micCal = mb & 0x1F;
}

/* the 0x7D value of "Mic" 0 dB: with the AGC off, MIC_ZERO_UNDER under the
 * factory value; with the AGC on (Audio -> MicAGC), the factory value, the
 * sound of V0.15 */
TX_COLD static uint8_t micZero(bool agc)
{
    if(agc) return micCal;
    return (micCal > MIC_ZERO_UNDER) ? (uint8_t) (micCal - MIC_ZERO_UNDER) : 0;
}

/* the range of "Mic", dB: lo and hi such that 0x7D stays 0..31, the room of
 * the register around its 0 (user, 2026-12-18: "revoir la plage de reglage
 * en fonction de la capacite du registre"): AGC off -2 to +13 dB on the
 * user's radio (4 of 31), AGC on -11 to +4 dB (23 of 31) */
TX_COLD void radio_rm08MicRange(bool agc, int8_t *lo, int8_t *hi)
{
    uint8_t z = micZero(agc);
    *lo = (int8_t) -(int8_t) (z / 2u);
    *hi = (int8_t) ((31u - z) / 2u);
}

TX_COLD static void txSource(void)
{
    bool key = (config->txMcu == 2) && config->tonePtt;
    if(key || ((config->txMcu != 0) && (bkReqHz != 0)))
    {
        /* Tone1 of the chip: the 1750 key at the stock gain (0x17, V0.15
         * 0x0801FFCC), the APRS tones at the gain of the APRS level */
        uint32_t f = key ? config->toneHz : bkReqHz;
        if(key && ((f < 1650) || (f > 1850))) f = 1750;
        uint8_t  g = key ? 0x17u : 1u;
        writeReg(0x71, toneWord(f));
        writeReg(0x70, (uint16_t) (0x8000u | ((uint16_t) g << 8)));
        if(!key)
        {
            /* APRS tones: the level is the deviation (AFSK_DEV), the
             * microphone gain at its factory value so that nothing hangs on
             * the last TX */
            uint8_t  mb   = 0xFF;
            uint16_t base = 23;
            if((rm08_calRead(0xF210u, &mb, 1) == 0) && (mb != 0xFF)) base = mb & 0x1F;
            writeReg(0x7D, (uint16_t) (0xE920u | base));
            writeReg(0x40, (uint16_t) (0x3000u | AFSK_DEV));
        }
        else writeReg(0x40, 0x350A);
        gpio_clearPin(AUDIO_DAC_SEL);
        gpio_clearPin(AUDIO_MIC_SEL);
        if(!bkTone)
        {
            bkTone = true;
            if(radioStatus == TX) txLink();
        }
        return;
    }
    if(bkTone)
    {
        writeReg(0x70, 0x0000);
        writeReg(0x71, 0x0000);
        writeReg(0x40, 0x350A);             /* deviation of the voice */
        bkTone = false;
        if(radioStatus == TX) txLink();
    }
    if(config->txMcu == 0)
    {
        /* Microphone gain, register 0x7D bits 4:0, half a dB per step. The
         * stock value is the top of the register (31): the "Mic" setting
         * (dB, 0 to -15) can only bring it down. It was not applied at all:
         * the level was found too strong (user, 2026-12-05). */
        /* RM-08: the factory value of the radio, calibration 0xF210 (V0.15
         * 0x08012508 loads it, 0x0801F05C sets 0x7D bits 4:0 with it, its
         * menu moving it by 5 either way): 0x37 on the user's radio, 23 --
         * 31 was some 4 dB too strong (user, 2026-12-14) */
        /* "Mic" did not seem to act (user, 2026-12-18): the microphone AGC
         * of the chip (register 0x19 bit 15 clear, 0x1041 as V0.15 writes
         * it) brought the level back whatever 0x7D said. Off for the voice
         * (0x9041), so that the setting acts; and its 0 under the factory
         * value: 3 dB ("mettre le 0 a -3 dB de la valeur actuelle"), then
         * 3 dB more ("le micro gain 0 peut encore avoir 3db de moins,
         * laisser la plage de reglage comme elle est"), then 3.5 dB more
         * ("peux-tu encore baisser le 0 de 3 a 4 db"): 19 counts of 0x7D, 4
         * on the user's radio; "Mic" covers the rest of the register around
         * it (micZero above). */
        bool    agc = (config->micAgc != 0);
        int8_t  lo, hi;
        radio_rm08MicRange(agc, &lo, &hi);
        int32_t g = config->micGain;        /* a value of a former range */
        if(g < lo) g = lo;
        if(g > hi) g = hi;
        int32_t mic = (int32_t) micZero(agc) + 2 * g;
        if(mic < 0)  mic = 0;
        if(mic > 31) mic = 31;
        /* the voice only: the tones of the chip (APRS, SSTV, 1750) do not
         * go through the microphone input, the reception does not use it */
        writeReg(0x19, agc ? 0x1041 : 0x9041);
        writeReg(0x7D, (uint16_t) (0xE920 | mic));
        gpio_clearPin(AUDIO_DAC_SEL);
        /* voice of the Bluetooth audio link (key of the application or of
         * the headset): the radio microphone is left out, the module is
         * told to pass the voice (stock 0x08009E4C) */
        if(rm08bt_appVoice() && rm08_voiceRun(true))
        {
            /* voice of the application, sent as data: DAC of the MCU in
             * place of the microphone (chain measured 2026-12-18) */
            /* flat from 500 Hz to 3 kHz, no limiter of the chip in the way
             * (measured on a load, 2026-12-18: level 24 = 3.4 kHz for a full
             * scale): the application shapes and limits the voice, the level
             * sets the ceiling, 4.5 kHz wide and 2.25 kHz narrow */
            void rm08_voiceLevel(uint16_t q8);
            rm08_voiceLevel((config->bandwidth == BW_25) ? 32 : 16);
            gpio_setPin(AUDIO_MIC_SEL);
            gpio_setPin(AUDIO_DAC_SEL);
        }
        else if(rm08bt_txAudio(true)) gpio_setPin(AUDIO_MIC_SEL);
        else                          gpio_clearPin(AUDIO_MIC_SEL);
    }
    else
    {
        /*
         * Audio of the MCU: it goes in through the microphone input of the
         * chip, which does not level it as the FD6818 of the RD-55 does --
         * the amplitude of the DAC sets the deviation. The RD-55 value (8)
         * gave +-58 counts for a full-scale sample: the APRS frames came out
         * much weaker than those of the C62 (user, 2026-12-05). The open
         * firmware sends its packets at +-330 counts with the stock microphone gain:
         * that is level 5 (0 dB) here, the "Level" setting moves it by 3 dB
         * a step, up to what the bottom quarter of the DAC range holds.
         */
        static const uint8_t q8[15] = { 11, 16, 23, 32, 45, 64, 69, 69,
                                        69, 69, 69, 69, 69, 69, 69 };
        void rd55dac_setLevel(uint16_t q8);
        uint8_t l = config->aprsLevel;
        if((l < 1) || (l > 15)) l = 5;
        if(config->txMcu == 2)  l = 5;
        writeReg(0x19, 0x1041);             /* as before: AGC of the input on */
        writeReg(0x7D, 0xE93F);
        rd55dac_setLevel(q8[l - 1]);
        gpio_setPin(AUDIO_MIC_SEL);
        gpio_setPin(AUDIO_DAC_SEL);
    }
}

/*
 * DTMF from the keypad while transmitting. V0.15 makes it with both tones of
 * the chip (0x0801033C: 0x71 = row, 0x72 = column, 0x70 = 0xC5C5): measured
 * here 2026-12-18, the pair comes out with third-order products 17 to 19 dB
 * under the tones (1721 Hz for the 1, heard as a third tone), at 4.4 kHz
 * peak as at 3.1 kHz, and the column 7 to 11 dB over the row. So the two
 * sines are made by the MCU and sent through the DAC, the path of the voice
 * of the application, flat and linear: row 1.0 kHz, column 2.0 kHz of
 * deviation (the 6 dB an octave a receiver takes back), half in narrow.
 * Key 1..12 = 1..9, 0, *, #; 0 = none. Set by the user interface, applied
 * here by the thread of the radio.
 */
volatile uint8_t rm08_dtmfKey = 0;
static uint8_t   dtmfCur = 0;
void rm08_voiceDtmf(uint16_t f1, uint16_t f2, uint16_t a1, uint16_t a2);

TX_COLD void radio_rm08DtmfPoll(void)
{
    static const uint16_t row[12] = { 697, 697, 697, 770, 770, 770, 852, 852, 852, 941, 941, 941 };
    static const uint16_t col[12] = { 1209, 1336, 1477, 1209, 1336, 1477, 1209, 1336, 1477, 1336, 1209, 1477 };
    uint8_t k = rm08_dtmfKey;
    if(!ready || (radioStatus != TX) || (config->txMcu != 0) || config->tonePtt || (k > 12)) k = 0;
    if(k == dtmfCur) return;
    dtmfCur = k;
    if(k != 0)
    {
        if(!rm08_voiceRun(true)) { dtmfCur = 0; return; }
        bool narrow = (config->bandwidth == BW_12_5);
        /* 57 counts = 1.0 kHz */
        rm08_voiceDtmf(row[k - 1], col[k - 1], narrow ? (57u * 128u) : (57u * 256u),
                       narrow ? (114u * 128u) : (114u * 256u));
        gpio_setPin(AUDIO_MIC_SEL);
        gpio_setPin(AUDIO_DAC_SEL);
    }
    else
    {
        rm08_voiceDtmf(0, 0, 0, 0);
        if(!rm08bt_appVoice()) (void) rm08_voiceRun(false);
        txSource();                         /* the voice again, whichever it was */
    }
}

void radio_txAudioSource()
{
    if(ready && (radioStatus == TX)) txSource();
}

TX_COLD void radio_enableTx()
{
    #ifndef RM08_TX_ENABLE
    return;
    #else
    if(!ready || (config->txDisable == 1)) return;
    if(opMode != OPMODE_FM) return;
    if(config->fmAm != 0) return;

    /* the two bands of the power amplifier, and 26-30 MHz on the 27 MHz output */
    freq_t freq = config->txFrequency;
    if(!(((freq >= 136000000) && (freq <= 174000000)) ||
         ((freq >= 400000000) && (freq <= 520000000)) || isLowTx(freq))) return;
    #ifdef RM08_TX_BENCH
    /* RM-08 first transmissions, into a dummy load (hwconfig.h): the PTT
     * held, the 1750 key, or the tones of the MCU (APRS beacon, digipeater,
     * SSTV, calibration tone: Tone1 of the chip) -- the link never keys it
     * --, 144-146, 430-440 and 26-30 MHz only; the three levels
     * (VHF 25 / 10 / 5 W, UHF 22 / 10 / 5 W: txApc; 27 MHz: LOWTX_ above) */
    if(!platform_getPttStatus() && !config->tonePtt && (config->txMcu == 0)) return;
    if(!(((freq >= 144000000) && (freq <= 146000000)) ||
         ((freq >= 430000000) && (freq <= 440000000)) || isLowTx(freq))) return;
    #endif
    forceSel = 0;                           /* bench forcing never in TX */
    uint8_t chip = chipFor(freq);
    if(!chipOk[chip]) return;

    /* both receivers off, no power, speaker off, every path off */
    DAC->DHR12R2 = 0;
    txApcNow     = 0;
    for(uint8_t c = CHIP_A; c <= CHIP_B; c++)
    {
        bkWrite(c, 0x47, 0x6042);
        bkWrite(c, 0x30, 0x0000);
    }
    secOn  = false;
    secHz  = 0;
    oAt    = -1;
    oHold  = false;
    mAt    = -1;
    mHold  = false;
    wSeq   = wWantSeq - 1u;                 /* the watch set again at the next reception */
    spkOff();
    gpio_clearPin(AUDIO_SPK_EN);
    gpio_setPin(AUDIO_MUTE);
    pathsOff();
    setRelay(false);

    /* the transmission line first, as the stock firmware, and some time
     * for what it switches before anything is sent */
    gpio_setPin(RF_TX_EN);
    delayMs(10);

    cur = chip;
    int8_t txPath = pathFor(freq);
    if(txPath == 2)      rfSet(RF_HF_TX);   /* PE14: the 27 MHz output */
    else if(txPath == 0) rfSet(RF_VHF_TX);
    else                 rfSet(RF_UHF_TX);

    for(size_t i = 0; i < sizeof(txSetup) / sizeof(txSetup[0]); i++)
        writeReg((uint8_t) txSetup[i][0], txSetup[i][1]);

    /* register 0x50 = 0x3B18, the only write of it in V0.15 (0x0801F858, in
     * its transmit set-up 0x0801FF38); never written before here, the
     * microphone came out shrill (user, 2026-12-14) */
    writeReg(0x50, 0x3B18);
    /* and the FM profile V0.15 sets right after switching the transmitter
     * on (0x0801E530 -> 0x0801E318 -> 0x080092F0 -> 0x0801F1E0, mode 7):
     * 0x31 bit 0 off, 0x42 = 0x6B5A, 0x2A = 0x7400, 0x2B = 0 (bit 0 clear:
     * TX pre-emphasis on, with the 300 Hz high-pass and the low-pass). The
     * reception sets its own again (startRx -> setBandwidth). */
    writeReg(0x31, (uint16_t) (readReg(0x31) & ~1u));
    writeReg(0x42, 0x6B5A);
    writeReg(0x2A, 0x7400);
    writeReg(0x2B, 0x0000);

    /* IF filter and deviation: the captured value in 25 kHz, half in 12.5 */
    bool narrow = (config->bandwidth == BW_12_5);
    /* RM-08, as V0.15 (0x0801F0A0 sets 0x43 = 0x4008 narrow / 0x3028 wide,
     * 0x0801FD80 sets 0x40 bits 11:0 = 0x50A in both): the 12.5 kHz mode of
     * the chip (0x43 bits 5:4) already halves the deviation -- halving 0x40
     * as well left a quarter, too weak (user, 2026-12-14) */
    writeReg(0x43, narrow ? 0x4008 : 0x3028);
    writeReg(0x40, 0x350A);

    /* CTCSS / DCS, as the open firmware configure_tone() */
    if(dcs_selValid(config->txDcs))
    {
        bool     inv  = (config->txDcs > DCS_CODE_COUNT);
        uint32_t word = dcs_codeWord(inv ? (uint8_t) (config->txDcs - DCS_CODE_COUNT) : config->txDcs);
        writeReg(0x07, 0x0AD7);             /* 134.4 Hz on CTC1 as well, as V0.15 */
        writeReg(0x07, 0x4AD7);
        writeReg(0x08, (uint16_t) (word & 0x0FFF));
        writeReg(0x08, (uint16_t) (0x8000 | ((word >> 12) & 0x0FFF)));
        /* BK4829: bit 13 SET = normal code, cleared = inverted. V0.15
         * 0x0800DC90 (type 2 = N -> 0xA000, type 3 = I -> 0x8000) and the
         * family stock firmware 0x0800D3D4 agree; the opposite (open
         * firmware) went out inverted, user test 14/12: "N" only heard as "I". */
        writeReg(0x51, (uint16_t) (0x8000 | calLevel(0xF212u, 0x46) | (inv ? 0 : 0x2000)));
    }
    else if((config->txToneEn != 0) && (config->txTone != 0))
    {
        uint32_t word = ((uint32_t) config->txTone * 2064888u + 500000u) / 1000000u;
        writeReg(0x07, (uint16_t) (word & 0x1FFF));
        writeReg(0x51, (uint16_t) (0x9000 | calLevel(0xF211u, 0x46)));
    }
    else writeReg(0x51, 0x0000);

    setFrequency(freq);
    bkTone = false;                         /* txSetup cleared 0x70 */
    txSource();
    writeReg(0x30, bkTone ? 0xC3FA : 0xC1FE);
    delayMs(2);

    /* power, last */
    uint8_t level = (config->txPower >= 4000) ? 2 : ((config->txPower >= 2000) ? 1 : 0);
    writeReg(0x36, txGain36(freq, level));
    int32_t apc = txApcTrim(freq, level);
    DAC->DHR8R2 = (uint32_t) apc;
    txApcNow    = (uint8_t) apc;
    #ifdef RM08_BOOTLOG
    rm08_log("RM08 tx: %lu kHz level %u apc %ld | 36=%04X 51=%04X 07=%04X 40=%04X 7D=%04X 2B=%04X 30=%04X",
              (unsigned long) (freq / 1000u), level, (long) apc, readReg(0x36), readReg(0x51),
              readReg(0x07), readReg(0x40), readReg(0x7D), readReg(0x2B), readReg(0x30));
    #endif

    radioStatus = TX;
    #endif
}

void radio_disableRtx()
{
    if(ready) amFixReset();
    DAC->DHR12R2 = 0;                       /* PA power: none, first */
    txApcNow     = 0;
    radio_rm08AfskStop();                   /* Tone1 AFSK: no more bits */
    dtmfCur = 0;
    (void) rm08bt_txAudio(false);
    (void) rm08_voiceRun(false);
    gpio_setPin(AUDIO_MIC_SEL);
    gpio_clearPin(AUDIO_DAC_SEL);
    if(ready)
    {
        writeReg(0x47, 0x6042);             /* audio output muted */
        writeReg(0x30, 0x0000);
        if(radioStatus == TX) writeReg(0x36, 0x007F);
        if(radioStatus == TX) writeReg(0x70, 0x0000);   /* Tone1 of the 1750 key / APRS */
        if(secOn)
        {
            uint8_t other = (cur == CHIP_A) ? CHIP_B : CHIP_A;
            bkWrite(other, 0x47, 0x6042);
            bkWrite(other, 0x30, 0x0000);
        }
    }
    if(radioStatus == TX) txEnd = getTick();     /* no watch for 4.2 s */
    secOn = false;
    secHz = 0;
    oAt   = -1;
    oHold = false;
    mAt   = -1;
    mHold = false;
    wSeq  = wWantSeq - 1u;
    gpio_clearPin(AUDIO_SPK_EN);
    gpio_setPin(AUDIO_MUTE);
    pathsOff();
    /* the transmission line last, after the power and the path */
    if(gpio_readPin(RF_TX_EN)) delayMs(2);
    gpio_clearPin(RF_TX_EN);

    radioStatus = OFF;
}

void radio_updateConfiguration()
{
    if(satFine && (radioStatus == RX) && (rxOnHz != 0))
    {
        freq_t  f = config->rxFrequency;
        uint8_t c[sizeof(rxOnCfg)];
        rxCfgSnap(c);
        int32_t d = (int32_t) (f - rxOnHz);
        if((memcmp(c, rxOnCfg, sizeof(c)) == 0) && (d > -50000) && (d < 50000) &&
           (chipFor(f) == cur) && (pathFor(f) == pathOn))
        {
            if(d != 0) radio_tuneRx(f);
            rxOnHz = f;
            return;
        }
    }
    if(radioStatus == RX) radio_enableRx();
    else if(ready) setBandwidth();
}

/*
 * Level over the UHF band: the front end has not the same gain everywhere.
 * Measured by the user with a generator at -110 dBm (2026-12-11): read
 * -110 dBm at 434.2 MHz, -106 dBm at 401 MHz. dB (tenths) added to the
 * reading, linear between the points, the end values beyond; the DbmCal of
 * the band (Service) still applies on top. VHF and HF: not measured.
 */
static const struct { uint16_t mhz10; int16_t db10; } rssiUhf[] =
{
    {4010, -40}, {4342,   0},
};

static int16_t rssiCorr(freq_t f)
{
    if(f < VHF_TOP) return 0;
    const int n = (int) (sizeof(rssiUhf) / sizeof(rssiUhf[0]));
    int32_t   m = (int32_t) (f / 100000u);              /* MHz x 10 */
    int32_t   c = rssiUhf[n - 1].db10;
    if(m <= rssiUhf[0].mhz10) c = rssiUhf[0].db10;
    else
        for(int i = 0; i < n - 1; i++)
            if(m <= rssiUhf[i + 1].mhz10)
            {
                c = rssiUhf[i].db10 + (rssiUhf[i + 1].db10 - rssiUhf[i].db10) *
                    (m - rssiUhf[i].mhz10) / (rssiUhf[i + 1].mhz10 - rssiUhf[i].mhz10);
                break;
            }
    return (int16_t) ((c >= 0) ? ((c + 5) / 10) : -((5 - c) / 10));
}

rssi_t radio_getRssi()
{
    int8_t cal = (config->rxFrequency < 300000000) ? config->rssiCalVhf
                                                   : config->rssiCalUhf;
    if(!ready) return -127;
    #ifdef RM08_BOOTLOG
    /* bench: a register of the chip in use written or read from the console
     * (bt_RM08.c), done here, in the thread that owns the bus */
    {
        extern volatile uint32_t rm08_pokeReq;
        uint32_t rq = rm08_pokeReq;
        if(rq != 0)
        {
            rm08_pokeReq = 0;
            uint8_t reg = (uint8_t) (rq >> 16);
            if(reg == 0xF4)
            {
                rxSwap = ((rq & 0xFFFF) != 0);
                pathsOff();
                rm08_log("RM08 rxSwap %u (UHF RX %s, HF RX %s)", (unsigned) rxSwap,
                          rxSwap ? "PE13" : "PE12", rxSwap ? "PE12" : "PE13");
                if((radioStatus == RX) && chipOk[chipFor(config->rxFrequency)])
                    startRx(config->rxFrequency);
            }
            else if(reg == 0xF3)
            {
                uint16_t v = (uint16_t) rq;
                forceSel = (v & 0x100) ? (uint16_t) (v & 0x1FF) : 0;
                rm08_log("RM08 force %s chip %c path %u", forceSel ? "on" : "off",
                          (chipFor(config->rxFrequency) == CHIP_A) ? 'A' : 'B',
                          (unsigned) pathFor(config->rxFrequency));
                if((radioStatus == RX) && chipOk[chipFor(config->rxFrequency)])
                    startRx(config->rxFrequency);
            }
            else if(reg == 0xF2)
            {
                /* not a register: the top of the HF path, MHz (70 stock) */
                uint32_t mhz = rq & 0xFFFF;
                if((mhz >= 18) && (mhz <= 280)) hfTop = mhz * 1000000u;
                rm08_log("RM08 hfTop = %u MHz", (unsigned) (hfTop / 1000000u));
                if((radioStatus == RX) && chipOk[chipFor(config->rxFrequency)])
                    startRx(config->rxFrequency);
            }
            else if((reg == 0xF0) || (reg == 0xF1))
            {
                /* not a register: the corners of the input equaliser, Hz */
                void rm08_eqSet(uint8_t which, uint16_t hz);
                rm08_eqSet((uint8_t) (reg - 0xF0), (uint16_t) rq);
                rm08_log("RM08 eq %u = %u Hz", (unsigned) (reg - 0xF0), (unsigned) (rq & 0xFFFF));
            }
            else
            {
                if(rq & 0x01000000u) writeReg(reg, (uint16_t) rq);
                rm08_log("RM08 bk %c reg %02X = %04X", (cur == CHIP_A) ? 'A' : 'B', reg, readReg(reg));
            }
        }
    }
    #endif
    /* (A trace of the audio level, every ~3 s, was here for a while: its 600
     * conversions and its long line held the rtx thread long enough for the
     * decoders to lose a block of samples each time -- torn SSTV pictures,
     * 2026-12-05. Nothing slow may be added in this function.) */
    /* the watch: asked, changed or dropped by the UI, applied here in the
     * rtx thread, then a step of each chip (no wait: a few register
     * accesses at most) */
    if(radioStatus == RX)
    {
        long long now = getTick();
        if(wWantSeq != wSeq) wReset(config->rxFrequency);
        if(!hfHold)
        {
            /* a tone on the speaker: the watch waits */
            if(!beepStep(now))
            {
                /* the scan first: a chip on a channel it confirms is not
                 * stepped by the watch meanwhile */
                uint8_t own = scanStep(now);
                if(!(own & 1)) mainStep(now);
                if(!(own & 2)) othStep(now);
            }
        }
    }
    /* the SI4732 heard (HF screen): the BK4829 are left alone, no step of
     * the watch, no level read on the bus (user, 2026-12-07) */
    if(hfHold) return -127;
    /* the level of the APRS frequency, while a chip is on it */
    {
        int8_t onP = -1;
        if((oAt >= 0) && (wOth[oAt].role == W_APRS))       onP = (int8_t) otherChip();
        else if((mAt >= 0) && (wMain[mAt].role == W_APRS)) onP = (int8_t) cur;
        if(onP >= 0)
        {
            freq_t  ph = (onP == (int8_t) cur) ? wMain[mAt].hz : secHz;
            int8_t  c2 = (ph < 300000000) ? config->rssiCalVhf : config->rssiCalUhf;
            int32_t r2 = bkRead((uint8_t) onP, 0x67) & 0x01FF;
            int16_t v  = (int16_t) ((r2 / 2) - 160 + c2 + rssiCorr(ph));
            if((secPeak == 0) || (v >= secPeak) || (++secPeakAge >= 48))
            {
                secPeak    = v;
                secPeakAge = 0;
            }
        }
    }
    /* the level of what the speaker plays: a VFO held by the other chip */
    if((radioStatus == RX) && (pickSrc() == 2))
    {
        int8_t  c2 = (secHz < 300000000) ? config->rssiCalVhf : config->rssiCalUhf;
        int32_t r2 = bkRead(otherChip(), 0x67) & 0x01FF;
        return (rssi_t) ((r2 / 2) - 160 + c2 + rssiCorr(secHz));
    }
    if(RM08_AM_FIX && (radioStatus == RX) && amRx())
    {
        amFixStep();
        int32_t raw = readReg(0x67) & 0x01FF;
        return (rssi_t) ((raw / 2) - 160 + cal + amFixGainDiff() +
                         rssiCorr(config->rxFrequency));
    }
    /* the main chip: on the VFO in use, or on a VFO of the watch */
    freq_t  fm  = (mAt >= 0) ? wMain[mAt].hz : config->rxFrequency;
    int32_t raw = readReg(0x67) & 0x01FF;
    return (rssi_t) ((raw / 2) - 160 + cal + rssiCorr(fm));
}

void radio_tuneRx(freq_t freq)
{
    if(radioStatus != RX) return;

    // Same chip and path only: the RF switching stays as it is
    if((chipFor(freq) != cur) || (pathFor(freq) != pathOn)) return;

    writeReg(0x13, (freq > 630000000) ? 0x03FF : gainIdle);
    setFrequency(freq);
    writeReg(0x30, 0x0000);
    writeReg(0x30, 0xBFF1);
}

/*
 * A look at another frequency while receiving, about 170 ms with the audio
 * muted: true when the squelch would open there (radio_RD55.c). Only on the
 * chip and path in use; elsewhere the channel is taken as free.
 */
bool radio_rd55ChannelBusy(freq_t freq, uint8_t thr)
{
    if(!ready || (radioStatus != RX)) return false;
    if((chipFor(freq) != cur) || (pathFor(freq) != pathOn)) return false;

    writeReg(0x47, 0x6042);
    setFrequency(freq);
    writeReg(0x30, 0x0000);
    writeReg(0x30, 0xBFF1);

    delayMs(110);
    uint8_t low = 0;
    for(int i = 0; i < 3; i++)
    {
        if(i > 0) delayMs(30);
        uint16_t g = readReg(0x63) & 0xFF;
        uint8_t nz = (g > 31) ? 127 : (uint8_t) (g * 4);
        if((int) nz <= (int) thr - 1) low++;
    }

    setFrequency(config->rxFrequency);
    writeReg(0x30, 0x0000);
    writeReg(0x30, 0xBFF1);
    mAt   = -1;                                 /* the watch back on X */
    mHold = false;
    mT    = getTick();
    applyAf();

    return (low == 3);
}

/*
 * Squelch figure for rtx_squelchCheck(), 0 (clean signal) to 127: the glitch
 * count (register 0x63), see radio_RD55.c.
 */
uint8_t radio_getNoise()
{
    if(!ready || hfHold) return 127;           /* HF screen: not read */
    if(radioStatus != RX) return noiseOf(cur);
    /* the watch: the noise of what the speaker would play (src); closed
     * while a chip looks around or is on the APRS frequency */
    src = pickSrc();
    if(src < 0)  return 127;
    if(src == 2) return noiseOf(otherChip());
    return noiseOf(cur);
}

enum opstatus radio_getStatus()
{
    return radioStatus;
}
