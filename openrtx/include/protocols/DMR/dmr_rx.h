/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/*
 * DMR reception (first step): the HR_C6000 in DMR mode does the physical
 * layer, the slots and the FEC of the link control; this module follows its
 * interrupts, reads the bursts and hands the voice frames (3 x 72 bits per
 * burst) to the AMBE+2 decoder (ambe.h), played on the speaker.
 *
 * HR_C6000 interrupt lines on the DM-1701 (official firmware V02.06, EXTI
 * setup at 0x0804DC5A): PC0 timeslot, PC1 system, PC2 transmit, falling edge.
 * Register use after OpenGD77 (GPL-2.0-or-later, HR-C6000.c): system flags
 * 0x82 (cleared through 0x83), received burst status 0x51, colour code and
 * CACH 0x52, link control on page 2 (12 bytes), vocoder frames on page 3
 * (27 bytes), "receive in next timeslot" 0x41 = 0x50.
 */

#ifndef DMR_RX_H
#define DMR_RX_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint32_t sysInts;       ///< system interrupts handled
    uint32_t tsInts;        ///< timeslot interrupts handled
    uint32_t rxData;        ///< "received data" interrupts
    uint32_t crcErr;        ///< bursts with CRC error or RPI set
    uint32_t voice;         ///< voice bursts read (3 AMBE frames each)
    uint32_t lcOk;          ///< valid voice link controls
    uint32_t played;        ///< AMBE frames played
    uint32_t dropped;       ///< AMBE frames lost (queue full)
    uint32_t srcId;         ///< last caller
    uint32_t dstId;         ///< last destination (talkgroup or private)
    uint8_t  flco;          ///< 0 group call, 3 private call
    uint8_t  cc;            ///< last colour code seen (0x52)
    uint8_t  ts;            ///< last timecode from the CACH (0 = TS1, 1 = TS2)
    uint8_t  lastSync;      ///< sync class of the last burst (0 hdr, 1 voice, 2 data, 3 RC)
    uint8_t  lastType;      ///< data type / voice sequence of the last burst
    uint8_t  lastR82;       ///< last system flags
    uint8_t  bsSync;        ///< 1 base station (repeater, hotspot), 0 mobile
    uint8_t  localCc;       ///< colour code the HR_C6000 is set to (0x1F)
    uint8_t  r51, r52, r5f; ///< raw burst status, CC/CACH, sync type
    uint32_t flag[8];       ///< system flags 0x82 counted per bit (bit 0..7):
                            ///< 01 physical layer, 02 abnormal exit, 04 info,
                            ///< 08 received data, 10 post access, 20 send end,
                            ///< 40 send start, 80 send rejected
    uint32_t fNone;         ///< system interrupt with no flag
    uint8_t  cfg10, cfg40, cfg06, cfg01;   ///< HR_C6000 settings under test
    bool     gd77;          ///< OpenGD77 HR_C6000 DMR registers applied (key 6)
    uint8_t  profile;       ///< 0 OpenRTX, 1 GD77, 2 official DCDM start, 3 official DMO
    uint8_t  rxCmd;         ///< receive command written to 0x41 (key *)
    bool     vspi;          ///< AMBE frames read through SPI2 (key 8 long)
    bool     inCall;        ///< voice received in the last 300 ms
    uint32_t seqA;          ///< voice bursts A (the one with the sync pattern)
    uint32_t seqBF;         ///< voice bursts B..F (embedded signalling, no sync)
    uint8_t  phase;         ///< DMO: our slot parity inverted (ENTER, or automatic)
    uint32_t flips;         ///< automatic phase inversions
    bool     isrCmd;        ///< DMO: slot command written by the interrupt (key 1)
    uint32_t isrWrites;     ///< ... commands written by the interrupt
    uint32_t isrBusy;       ///< ... left to the thread (bus taken)
    uint16_t isrMaxUs;      ///< ... edge to end of the write, max (us)
    uint16_t latAvgUs;      ///< timeslot edge to thread handling, mean (us)
    uint16_t latMaxUs;      ///< ... max (us)
    uint16_t delayUs;       ///< DMO: slot command written this long after the edge
    uint8_t  atProf;        ///< AT1846S DMR profile (key 2): 0 GD, 1 OF, 2 OF2
    bool     aux54;         ///< page 1 0x54 = 67 during a call (key 0)
    uint8_t  pd9;           ///< PD9 (RX audio mux on MD-UV380): 0 input, 1 low, 2 high
    uint8_t  sync5f;        ///< DMO: 0x5F, C0 MS/BS, F0 all, 30 TDMA direct (key 7)
    bool     dcdm;          ///< DMO: official DCDM branch (key 9)
    uint8_t  syncType;      ///< 0x5F & 3 of the last burst received
    uint8_t  rxPct;         ///< voice bursts received / expected in the current call (%)
    uint32_t fecBad;        ///< AMBE frames the FEC flags uncorrectable (status != 0)
    uint32_t aStreams;      ///< playback streams opened
    uint32_t aFail;         ///< playback path / stream refused
    uint32_t heals;         ///< HR_C6000 restarted after a run of "send rejected" flags
    uint8_t  d40, d41, d84, d86, d88, d90, d98;   ///< read back at the last "send rejected"
    uint8_t  d5c, d10;
    uint8_t  lastV[4];      ///< first bytes of the last vocoder frame read (SPI2)
    uint32_t zeroBursts;    ///< voice bursts read back all zero / all 0xFF
    uint16_t lastUs;        ///< ... measured on the last write
    uint16_t datMin, datMax;///< received data interrupt after the TS edge (0.1 ms)
    uint16_t denMin, denMax;///< send rejected interrupt after the TS edge (0.1 ms)
    uint8_t  pins;          ///< PA14 / PE13: 0 untouched, 1 A14 high, 2 E13 high, 3 A14 low, 4 E13 low, 5 both high
    uint32_t ccRst;         ///< restarts after 8 slots of foreign colour code
    uint8_t  ccMode;        ///< 0 none, 1 official receiver restart, 2 full restart (key 4)
    uint32_t noFlag;        ///< voice bursts read without the "received data" flag
    uint8_t  txState;       ///< 0 RX, 1 TX starting, 2 transmitting, 3 ending, 4 done
    uint8_t  txErr;         ///< last TX refusal / abort: 1 no ID, 2 not running, 3 no timeslot, 4 time-out, 5 codec, 6 no I2S, 7 no repeater
    uint32_t txBursts;      ///< vocoder bursts (3 frames) written to the HR_C6000
    uint32_t txEnc;         ///< frames encoded from the microphone
    uint32_t txUnder;       ///< bursts with no frame ready (silence sent)
    uint16_t txRms;         ///< microphone level of the last frame
    uint32_t txId, txDst;   ///< source and destination of the transmission
    uint16_t txIQ;          ///< modulation magnitudes 0x45 << 8 | 0x46
    uint32_t txEdges;       ///< HR_C6000 RF TX interrupts (PC2) during the transmission
    uint8_t  bootA14, bootE13;  ///< as found: MODER << 4 | PUPDR << 2 | level
    bool     hw;            ///< false where there is no HR_C6000 (emulator)
    uint32_t otherTs;       ///< bursts of the other timeslot dropped (DCDM, repeater)
    uint8_t  mode;          ///< channel access mode in use (core/settings.h enum dmrMode)
    uint8_t  tcLock;        ///< repeater: timecode lock count (4..5 locked)
    int8_t   tc;            ///< repeater: timeslot of the slot starting (0 TS1, 1 TS2, -1 none)
    bool     waking;        ///< repeater wake-up in progress (PTT)
}
dmrRxInfo_t;

typedef struct
{
    uint8_t  profile, cfg40, rxCmd, slotMode;
    uint16_t voice, data, deny;
    uint16_t delayUs;       ///< DMO: slot command delay after the edge
    uint8_t  cfg06;         ///< 0x06 used
    uint8_t  vspi;          ///< frames read through SPI2 (1) or register page 3 (0)
    uint16_t zero;          ///< voice bursts read all zero / all FF
    uint8_t  atProf;        ///< AT1846S profile: 0 GD, 1 OF (9CDD), 2 OF (9CCD)
    uint8_t  aux54;         ///< page 1 0x54 = 67 during a call (1) or never (0)
    uint8_t  pd9;           ///< PD9: 0 input (OpenRTX), 1 low (official idle), 2 high
    uint8_t  sync5f;        ///< DMO: sync detection 0x5F (C0 MS/BS, F0 all, 30 TDMA)
    uint8_t  dcdm;          ///< DMO: official Dual Capacity Direct Mode branch
    uint8_t  pins;          ///< PA14 / PE13 variant (see dmrRxInfo_t)
    uint8_t  r1f;           ///< colour code register 0x1F of a live combo
}
dmrScanResult_t;

typedef struct
{
    bool            running;
    bool            done;
    uint8_t         idx;
    uint8_t         n;
    dmrScanResult_t res[6];
}
dmrScanInfo_t;

/** Key 5: try 24 setup variants, 3 s each, keep the best (while receiving). */
void dmrrx_scanStart(void);
void dmrrx_scanClear(void);
dmrScanInfo_t dmrrx_scanInfo(void);

/** Put the HR_C6000 in DMR receive mode, colour code cc (0..15). */
void dmrrx_start(uint8_t cc);

/** Colour code of the receiver, applied at once (0..15). */
void dmrrx_setCc(uint8_t cc);

/** Colour code currently used (kept across starts, 1 by default). */
uint8_t dmrrx_cc(void);

/** Test variants of the HR_C6000 setup, applied at once (keys 3, 4, 5):
 *  0x40 C3 / 43, 0x10 6C / 6E / 4F, 0x06 21 / 20. */
void dmrrx_nextCfg(uint8_t which);

/** Key 6: next HR_C6000 setup profile (OpenRTX, GD77, DCDM, DMO). */
void dmrrx_toggleGd77(void);

/** ENTER: invert the parity of our slot (DMO profile). */
void dmrrx_flipPhase(void);

/** Keys 3 / 4: shorter / longer slot command delay (DMO profile). */
void dmrrx_stepDelay(int dir);

/** Key 3 (DMO profile): PA14 / PE13 untouched / A14 high / E13 high / A14 low / E13 low / both high. */
void dmrrx_nextPins(void);

/**
 * DMR transmission (rtx thread, OpMode_DMR). txStart sets the HR_C6000 up as
 * the official firmware (0x40 = E3, IDs, codec) and the encoder thread; false
 * if refused (no own ID, receiver not running). txStop ends it: the chip
 * finishes its bursts, then txDone() is true; txRxBack() sets the receiver up
 * again once the radio is back in RX.
 */
bool dmrrx_txStart(uint32_t ownId, uint32_t dst, bool priv);
void dmrrx_txStop(void);
bool dmrrx_txDone(void);
void dmrrx_txRxBack(void);

/** Key 3 (DMO profile): HR_C6000 pages 4 / 1 and AT1846S registers to the USB trace. */
void dmrrx_dumpRegs(void);

/** Repeater, PTT: transmitter enabled in passive timing while still
 *  receiving the repeater (TX slot timing), cancelled if the PTT is let go. */
void dmrrx_rptTxPrep(void);
void dmrrx_rptTxPrepCancel(void);

/** Key 2 (DMO profile): next AT1846S reception profile, applied at once. */
void dmrrx_nextAtProfile(void);

/** Key 0 (DMO profile): page 1 register 0x54 switched during calls or not. */
void dmrrx_toggleAux54(void);

/** Key 0 (DMO): vocoder frames from SPI2 or register page 3; key 4: 0x06 21 / 20. */
void dmrrx_toggleVspi(void);
void dmrrx_toggle06(void);

/** Key 8 (DMO profile): PD9 input / low / high. */
void dmrrx_nextPd9(void);

/** Key 7 (DMO profile): sync detection 0x5F = C0 / F0 / 30, restart. */
void dmrrx_nextSync(void);

/** Key 9 (DMO profile): official DCDM branch on / off, restart. */
void dmrrx_toggleDcdm(void);

/** Play a 0.5 s 1 kHz tone through the DMR audio path (key 2). */
void dmrrx_testTone(void);

/** Receive scheduling (key 1): 0 every slot, 1 alternate (OpenGD77 DMO),
 *  2 only at call start / restarts. */
void    dmrrx_nextSlotMode(void);
/** Current setup profile (3 = DMO), without copying the whole info block
 * onto the UI thread stack (each dmrrx_info() temporary costs ~200 bytes). */
uint8_t dmrrx_profile(void);

uint8_t dmrrx_slotMode(void);

/** Receive frequency offset for the test (keys 7 / 9: -/+ 250 Hz, 8: 0),
 *  applied by OpMode_DMR: a carrier offset breaks the 4FSK slicing long
 *  before FM notices it. */
void    dmrrx_setOffset(int32_t hz);
int32_t dmrrx_offset(void);

/** Wake the rtx thread if it waits for an HR_C6000 interrupt (leaving). */
void dmrrx_kick(void);

/** Leave DMR (the FM mode reconfigures the chip afterwards). */
void dmrrx_stop(void);

/** Handle the HR_C6000 events for about ms milliseconds (rtx thread). */
void dmrrx_poll(uint32_t ms);

/** Snapshot of the reception state, for the screen. */
dmrRxInfo_t dmrrx_info(void);

/** What the main screens show, small enough for the UI and rtx stacks. */
typedef struct
{
    uint32_t srcId;         ///< last caller
    uint32_t dstId;         ///< last destination
    uint32_t txDst;         ///< destination of the transmission
    uint8_t  flco;          ///< 0 group call, 3 private call
    uint8_t  rxPct;         ///< voice bursts received in the current call (%)
    uint8_t  txState;       ///< 0 RX, else transmitting (see dmrRxInfo_t)
    uint8_t  txErr;         ///< last TX refusal / abort (see dmrRxInfo_t)
    uint16_t txRms;         ///< microphone level
    bool     inCall;        ///< voice received in the last 300 ms
    bool     hw;            ///< HR_C6000 present
    uint8_t  mode;          ///< channel access mode (enum dmrMode)
    uint8_t  rpt;           ///< repeater: 0 not in repeater mode, 1 no repeater signal, 2 locked, 3 waking it
}
dmrBrief_t;

void dmrrx_brief(dmrBrief_t *b);

/** Voice received in the last 300 ms. */
bool dmrrx_inCall(void);

/**
 * Channel access mode (core/settings.h enum dmrMode) and timeslots (1, 2).
 * A mode change restarts the receiver; the timeslots apply at once.
 */
void dmrrx_setMode(uint8_t mode, uint8_t rxTs, uint8_t txTs);

/** Repeater mode: the CACH timecode of an active repeater is locked. */
bool dmrrx_rptLocked(void);

/**
 * Repeater wake-up (BS_Dwn_Act CSBK, as OpenGD77): arm one burst for the
 * next timeslot (the caller keys the transmitter), dmrrx_wakeSent() once it
 * went out, then dmrrx_wakeListen() back on the repeater output.
 */
void dmrrx_wakeArm(uint32_t ownId);
bool dmrrx_wakeSent(void);
void dmrrx_wakeListen(void);
void dmrrx_wakeFailed(void);
void dmrrx_wakeCancel(void);

/** Clear the counters. */
void dmrrx_resetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* DMR_RX_H */
