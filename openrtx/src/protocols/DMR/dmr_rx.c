/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Receive state machine after OpenGD77 (firmware/source/hardware/HR-C6000.c,
 * GPL-2.0-or-later, Roger Clark VK3KYY, Daniel Caujolle-Bert F1RMB et al.).
 */

#include "protocols/DMR/dmr_rx.h"
#include "protocols/DMR/ambe.h"
#include <string.h>
#include <stdlib.h>
#include <pthread.h>
#include "interfaces/delays.h"

#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)

#include "hwconfig.h"
#include "peripherals/gpio.h"
#include "core/audio_path.h"
#include "core/audio_stream.h"
#include "core/threads.h"
#include "drivers/baseband/c6000_vspi.h"
#include "drivers/audio/c6000_i2s.h"
#include "core/dsp.h"
#include "core/state.h"
#include "core/crumbs.h"
#include "interfaces/radio.h"

void audio_c6000InputGain(int8_t dB);
extern volatile uint8_t c6000_e2Mic;
uint16_t radio_dmrModIQ(void);
extern volatile uint32_t c6000_txEdges;

void    audio_c6000Write(uint8_t reg, uint8_t val);
uint8_t audio_c6000Read(uint8_t reg);
void    c6000_write06(uint8_t val, uint8_t mask);
uint8_t c6000_read06(void);
void    audio_c6000ReadBuf(uint8_t page, uint8_t reg, uint8_t *buf, uint32_t len);
void    audio_c6000DmrMode(void);
void    audio_c6000WriteAux(uint8_t reg, uint8_t val);
void    audio_c6000Reinit(void);
void    audio_c6000DacRestore(void);
void    audio_c6000Seq(const uint8_t *seq, uint32_t len);
extern volatile bool audio_holdInputGain;

/* HR_C6000 system interrupt flags (register 0x82) */
#define SYS_POST_ACCESS     0x10
#define SYS_RECEIVED_DATA   0x08

enum { SYNC_HEADER = 0, SYNC_VOICE = 1, SYNC_DATA = 2, SYNC_RC = 3 };
enum { ST_IDLE = 0, ST_RX_1, ST_RX_2 };

/* edge counters and wake-up: platform/drivers/baseband/c6000_irq.cpp */
extern volatile uint32_t c6000_tsEdges;
extern volatile uint32_t c6000_sysEdges;
extern volatile uint32_t c6000_tsAtSys;
extern volatile uint32_t c6000_tsCyc, c6000_sysCyc, c6000_tsCycAtSys;
extern volatile uint8_t  c6000_isrOn, c6000_cmdOurs, c6000_cmdOther;
extern volatile uint8_t  c6000_refOk, c6000_phase;
extern volatile uint32_t c6000_tsRef, c6000_isrWrites, c6000_isrBusy, c6000_isrCycMax;
extern volatile uint32_t c6000_isrCycLast;
extern volatile uint16_t c6000_delayUs;
void c6000irq_timerStart(void);
void c6000irq_timerStop(void);
void radio_dmrAtProfile(uint8_t p);
void radio_rxBiasApply(void);
void c6000irq_wait(uint32_t tsSeen, uint32_t sysSeen);
void c6000irq_kick(void);
#define tsEdges  c6000_tsEdges
#define sysEdges c6000_sysEdges
static uint32_t tsSeen = 0, sysSeen = 0;
static long long lastTsAt = 0;

static dmrRxInfo_t info;
static bool        running  = false;
static uint8_t     slot     = ST_IDLE;
static bool        dmo      = true;
static long long   lastVoice = 0;
static long long   lastLevel = 0;
static uint8_t     prevLc[12];
static uint8_t     colourCode = 1;          /* most common default */
/* 0x1F colour code register override of the live scan (0xFF: colourCode << 4)
 * 2026-11-12 trace: the well demodulated bursts (0x51 = 11 20 30 40 50 60)
 * report 0x52 = 00 (colour code 0) and never raise "received data" */
static uint8_t     r1fOvr     = 0xFF;
static inline uint8_t reg1F(void)
{
    return (r1fOvr != 0xFF) ? r1fOvr : (uint8_t) (colourCode << 4);
}
/* 0 every: "receive during next timeslot" written at every timeslot
 *   interrupt, the command looks one-shot (2026-11-12: ~20 bursts out of 330
 *   in a call when written only at the call start / receiver restarts);
 * 1 alt: OpenGD77 DMO, one slot out of two after the first burst;
 * 2 once: only at start and restarts. */
static uint8_t     slotMode   = 2;          /* once: best on air (scan 2026-11-12) */
static uint8_t     cfg01      = 0xF0;       /* RX IQ swap, IF mode (OpenRTX, official dmrMode) */
static uint8_t     cfg40      = 0xC3;       /* TX + RX: best on air (scan 2026-11-12) */
static uint8_t     cfg10      = 0x6E;       /* OpenGD77 (6C official, 4F OpenRTX): best on air */
static uint8_t     cfg06      = 0x21;       /* vocoder under MCU control */
static volatile bool toneReq  = false;
static bool        gd77       = false;      /* OpenGD77 HR_C6000 DMR registers (profile 1) */
/* profile: 0 OpenRTX, 1 + OpenGD77 registers, 2 official DM-1701 RX start in
 * its Dual Capacity Direct Mode branch (0x080545E2: 41=48 56=04, TDMA direct
 * syncs 5F=30), 3 official simplex (direct mode, DCDM off), see dmoStart().
 *
 * Official DM-1701 V02.06, simplex channel (|TX - RX| <= 0x1000, flag
 * 0x2001EF51 = 0) and DCDM off (channel byte 0x1F bit 3 set, the TYT
 * inverted flag):
 * - setup 0x0802C1FE: 0x10 = 6B (Tier II, timeslot, layer 2, no relay,
 *   aligned, slot 1; 4F only on repeater channels), 0x81 = 19, 0x01 = F0,
 *   then 0x0802C4F0: 41=40 56=00 5C bit 4 off 5F=C0 (MS and BS syncs);
 * - receiver restart 0x080545AC: 40=03 41=20 41=00 40=43 41=40 83=FF, the
 *   transmitter stays off (0x40 = 43) while receiving;
 * - timeslot interrupt 0x080D6C80: "our slot" flag 0x2001EF79 toggled at every
 *   interrupt, set to 1 by the system task when a burst is received
 *   (0x0804FFCA late entry, 0x08050304 data burst);
 * - timeslot task 0x08051FE4: idle, 0x41 = 40 on our slot and 48 on the other
 *   one; in a call 0x41 = 50 ("layer 2 access success") on our slot, 40 on
 *   the other one (0x08052AFE, 0x08052520). Without the 0x50 the HR_C6000
 *   only gives the bursts carrying a sync pattern, voice A: 1 burst out of 6
 *   (2026-11-12, 7 bursts in 2.5 s). */
static uint8_t     profile    = 3;          /* official simplex */
/* "receive in next timeslot" command: 0x48 official, 0x50 OpenGD77 (bit 4,
 * "layer 2 access success", drew "send request rejected" flags), 0x40 */
static uint8_t     rxCmd      = 0x48;
static volatile bool restartReq = false;    /* set by the UI, done by the rtx thread */
static volatile bool scanReq    = false;
static bool        vspiRx     = true;       /* AMBE frames read through SPI2 (key 2 long: no) */
/* DMO profile: our slot is the one of the timeslot interrupts at an even
 * distance from tsRef, the timeslot count when the last burst came in */
static uint32_t    tsRef      = 0;
static bool        refOk      = false;
static uint8_t     phase      = 0;          /* official parity (emulation 2026-11-12) */
static uint8_t     aRun       = 0;          /* voice A bursts in a row, no B..F */
static uint32_t    sysTs      = 0;          /* timeslot count of the system event */
static long long   lastBurst  = 0;          /* last burst of the call (DMO) */
static bool        sysFromEdge = false;     /* system event seen by its edge */
static bool        isrCmd     = false;      /* DMO: 0x41 by the thread (best 2026-11-12) or TIM5 */
/* DMO, other slot during a call: 0x00 OpenGD77 (nothing), 0x40 official
 * (receive); 0xFF in the interrupt tables = no write. Idle: no write at all,
 * as OpenGD77: writing 0x48 at every slot, 16 us after the edge, kept the
 * HR_C6000 from ever locking (2026-11-12: 0 burst in a call), 0.5 ms after
 * it gave a few. */
static uint8_t     dmoOther   = 0x40;
#define CMD_NONE   0xFF
/* slot command delay after the timeslot edge (TIM5), scanned by key 5 */
/* the official writes 0x41 from a task woken by the timeslot interrupt,
 * ~50 us after the edge; our thread takes ~0.5 ms */
static const uint16_t delays[7] = {0, 50, 100, 200, 400, 800, 2000};
static uint8_t     delayIdx   = 4;          /* 400 us */
/* GD: v16 d16 r5 without CRC error, OF2 v2..11 with many (2026-11-12) */
/* AT1846S: bits 1:0 0 GD, 1 official 9CDD, 2 9CCD; bit 4 official digital
 * band (0x30 = 6026); bit 5 official 0x05 (radio_UV3x0.cpp) */
static uint8_t     atProf     = 0x31;
/* Official: page 1 register 0x54 = 0x67 when a call is taken (valid LC of
 * a header or late entry: 0x080506F2 -> 0x08050CB0, state 8), back to 0x78
 * at its end (terminator 0x080514D8, 24 slots without LC 0x080528E8). It is
 * the only HR_C6000 access of the official firmware on entering / leaving a
 * call. 2026-11-12: the official firmware decodes the AT-D878 perfectly on
 * this radio, ours took every burst as a late entry (no call tracking). */
static bool        aux54      = true;
static bool        inTrack    = false;      /* 0x54 currently at 0x67 */
/* PD9 is RX_AUDIO_MUX on the MD-UV380 (high = audio to the HR_C6000);
 * OpenRTX leaves it an input on the DM-1701, floating. The official DM-1701
 * firmware drives it: output (GPIO init 0x0804DB34, port D 0x380), low from
 * power on (0x0804E11A), high only while audio is played (0x0804432C).
 * 0 input, 1 low, 2 high. */
static uint8_t     pd9Mode    = 1;
static volatile bool pd9Req   = false;
/* Sync patterns: 0x5F bits 7..4 = detect MS, BS, TDMA direct TS1, TS2
 * (OpenGD77 F0 "MS, BS, TDMA1, TDMA2"). Official: C0 with DCDM off, 30 in
 * its DCDM branch (0x0802C4F0 / 0x0802C664: 41=48, 56=04, 5C bit 4 set,
 * receiver restart 41=48 56=04). The GD profile, 5F = F0, is the one that
 * gave audio (2026-11-12); DMO with C0 never locked: the AT-D878 may use
 * the TDMA direct mode syncs in simplex. */
static uint8_t     dmoSync    = 0xC0;
/* "exact": the official DM-1701 sequence replayed as recorded under
 * emulation of its firmware (scratchpad re/offdmr.py, 2026-11-12): channel
 * select 0x080462BE (init 0x0804EC88 + channel 0x0802BF4C, DCDM off), then
 * per slot (timeslot task 0x08051FE4, system task 0x0804FD98):
 *   idle: 0x41 = 40 / 48 alternating; header or late entry: page 1 0x54 = 67;
 *   call: 50 on our slot (the one whose timeslot edge precedes the burst
 *   interrupt), 40 on the other; terminator: 0x54 = 78, back to idle.
 * No 0x40 = C3, no module reset (0x00 = 3F), no receiver restart, 0x06 left
 * at 20 (bit 0 off), 0x5C only bit 4 cleared. */
static bool        exact      = true;
static bool        dcdm       = true;       /* best: C0 + DCDM v11 d15 r0 (2026-11-12) */
/* DMO: end of a call -> the whole start sequence again (fresh HR_C6000,
 * setup, modules reset, receiver restart). 2026-11-12: the first call after
 * a start played, the next one (PTT released and pressed again) not, with
 * only the receiver restart in between. */
static volatile bool callEndReq = false;
/* self-repair: "send rejected" flags in a row without any data -> the
 * HR_C6000 is stuck asking to transmit, start it again from scratch (3 s
 * apart at least) */
static uint16_t    denyRun    = 0;
static uint8_t     ccMis      = 0;          /* slots with a foreign colour code */
static uint8_t     rptWin     = 0;          /* repeater: interrupts in the window */
static bool        rptPrep    = false;      /* repeater: TX timing acquisition (PTT) */
static uint8_t     rptGood    = 0;          /* ... carrying our colour code */
/* foreign colour code for 8 slots: 0 nothing, 1 official receiver restart
 * (0x080545AC; 2026-11-12: the chip locks again at once on nothing, "send
 * rejected" at every slot even at -51 dBm), 2 full HR_C6000 restart (what
 * got it out of that state with a signal). Key 4. */
static uint8_t     ccMode     = 0;
static bool        fullReq    = false;
static long long   lastHeal   = 0;
/* reception quality of the call: voice bursts against one per 60 ms */
static long long   callT0     = 0;
static uint32_t    callV0     = 0;

static void pd9Apply(void)
{
#ifndef PLATFORM_DM1701
    return;                                 /* MD-UV3x0: RX_AUDIO_MUX, OpenRTX keeps it high */
#endif
    if(pd9Mode == 0)
    {
        gpio_setMode(GPIOD, 9, INPUT);
        return;
    }
    if(pd9Mode == 2) gpio_setPin(GPIOD, 9);
    else             gpio_clearPin(GPIOD, 9);
    gpio_setMode(GPIOD, 9, OUTPUT);
}
/* PA14 (wide / narrow reception switch on the MDx per the OpenRTX bsp,
 * WN_SW is PA13 on the MD-380 whose MIC_PWR is PA14, swapped here) and
 * PE13 (FM_MUTE on the MD-380): the official sets both high at power on
 * (0x0804E0D4, PA14 again 0x08045608) and never changes them; OpenRTX never
 * configures them on the DM-1701, they stay as the TYT bootloader left them.
 * 2026-11-12: both driven high at DMR RX entry rebooted the radio (power
 * cut?) -> untouched by default, one pin at a time with key 3 to find which.
 * 0 untouched, 1 A14 high, 2 E13 high, 3 A14 low, 4 E13 low, 5 both high */
static uint8_t     pinsMode   = 0;
static volatile bool pinsReq  = false;
#ifdef PLATFORM_DM1701
static bool        pinsSaved  = false;
static uint32_t    svModA, svModE, svOdrA, svOdrE, svPupA, svPupE;
static uint8_t     bootA14 = 0xFF, bootE13 = 0xFF;  /* mode<<4 | pull<<2 | level */
#endif

static void pinsRestore(void)
{
#ifdef PLATFORM_DM1701
    if(!pinsSaved) return;
    GPIOA->BSRR  = (svOdrA & (1u << 14)) ? (1u << 14) : (1u << 30);
    GPIOE->BSRR  = (svOdrE & (1u << 13)) ? (1u << 13) : (1u << 29);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << 28)) | (svPupA & (3u << 28));
    GPIOE->PUPDR = (GPIOE->PUPDR & ~(3u << 26)) | (svPupE & (3u << 26));
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 28)) | (svModA & (3u << 28));
    GPIOE->MODER = (GPIOE->MODER & ~(3u << 26)) | (svModE & (3u << 26));
#endif
}

static void pinsApply(void)
{
#ifdef PLATFORM_DM1701
    if(!pinsSaved)
    {
        svModA = GPIOA->MODER; svOdrA = GPIOA->ODR; svPupA = GPIOA->PUPDR;
        svModE = GPIOE->MODER; svOdrE = GPIOE->ODR; svPupE = GPIOE->PUPDR;
        bootA14 = (uint8_t) ((((svModA >> 28) & 3u) << 4) | (((svPupA >> 28) & 3u) << 2)
                           | ((GPIOA->IDR >> 14) & 1u));
        bootE13 = (uint8_t) ((((svModE >> 26) & 3u) << 4) | (((svPupE >> 26) & 3u) << 2)
                           | ((GPIOE->IDR >> 13) & 1u));
        pinsSaved = true;
    }
    info.pins    = pinsMode;
    info.bootA14 = bootA14;
    info.bootE13 = bootE13;
    pinsRestore();                          /* the pin not tested as found */
    if(pinsMode == 0) return;
    bool doA = (pinsMode == 1) || (pinsMode == 3) || (pinsMode == 5);
    bool doE = (pinsMode == 2) || (pinsMode == 4) || (pinsMode == 5);
    bool hi  = (pinsMode == 1) || (pinsMode == 2) || (pinsMode == 5);
    if(doA)
    {
        if(hi) gpio_setPin(GPIOA, 14); else gpio_clearPin(GPIOA, 14);
        gpio_setMode(GPIOA, 14, OUTPUT);
    }
    if(doE)
    {
        if(hi) gpio_setPin(GPIOE, 13); else gpio_clearPin(GPIOE, 13);
        gpio_setMode(GPIOE, 13, OUTPUT);
    }
#endif
}

static volatile bool atReq    = false;
static uint32_t    busySeen   = 0;
static uint32_t    latSum = 0, latN = 0;

/* hand the slot command state to the timeslot interrupt (c6000_irq.cpp) */
static void syncIsr(void)
{
    /* official: idle 40 on our slot, 48 on the other one (no reference yet:
     * 48 everywhere); in a call 50 on our slot */
    /* in a call 0x50 on our slot; the official DCDM branch writes 0x58
     * (0x08052A7A), here it stopped every reception (2026-11-12, Q 0 %) */
    bool dc = dcdm && !exact;
    c6000_cmdOurs  = (slot != ST_IDLE) ? 0x50 : (dc ? 0x48 : 0x40);
    c6000_cmdOther = (slot != ST_IDLE) ? (dc ? 0x48 : dmoOther) : 0x48;
    c6000_delayUs  = delays[delayIdx];
    c6000_tsRef    = refOk ? tsRef : 0;
    c6000_phase    = phase;
    c6000_refOk    = (refOk || exact) ? 1 : 0;   /* exact idle: 40 / 48 alternating */
    c6000_isrOn    = (running && (profile == 3) && isrCmd) ? 1 : 0;
}

/* official in-call setting: page 1 0x54 = 0x67 in a call, 0x78 idle */
static void callTrack(bool on)
{
    if(!aux54) on = false;
    if(on == inTrack) return;
    audio_c6000WriteAux(0x54, on ? 0x67 : 0x78);
    inTrack = on;
}

/* --- USB serial trace (OpenRTX vcom, 0483:5740 -> /dev/ttyACM0): one text
 *     line per event, formatted and sent by a low priority thread, so that a
 *     missing host (500 ms timeout per write) never delays the receiver; the
 *     records are then dropped (counted) --- */
#include <stdio.h>
#include <sys/types.h>
extern ssize_t vcom_writeBlock(const void *buf, size_t len);
extern uint32_t vcom_sofCount(void);
extern bool     vcom_configured(void);
extern bool     vcom_reading(void);
uint16_t radio_at1846sRead(uint8_t reg);

extern uint8_t  c6000_bootRegs[512];
extern uint8_t  c6000_bootDone;
extern uint16_t at1846s_bootRegs[128];
extern uint8_t  at1846s_bootDone;
static bool     bootSent = false;

typedef struct { uint32_t t; uint8_t k; uint8_t b[11]; } trRec_t;
#define TR_N 256
static trRec_t           trBuf[TR_N];
static volatile uint16_t trHead = 0, trTail = 0;
static uint32_t          trDrop = 0;
static bool              trRun  = false;
static pthread_t         trThr;
static volatile bool     dumpReq = false;
/* a host reads the trace (trThread): the register dumps and the TX register
 * reads are done only then. A dump takes the rtx thread ~30 ms (HR_C6000
 * pages, AT1846S over I2C): 2026-11-13, the dump 1 s into the TX cut the
 * audio even without the USB cable. */
static volatile bool     trHost  = false;
static uint8_t           lastCmd41 = 0xFF;

static inline uint16_t trFree(void)
{
    return (uint16_t) ((trTail + TR_N - trHead - 1) % TR_N);
}

/* rtx thread only (single producer) */
static void trPush(char k, const uint8_t *b, size_t n)
{
    uint16_t h  = trHead;
    uint16_t nx = (uint16_t) ((h + 1) % TR_N);
    if(nx == trTail)
    {
        trDrop++;
        return;
    }
    trRec_t *r = &trBuf[h];
    r->t = (uint32_t) getTick();
    r->k = (uint8_t) k;
    memset(r->b, 0, sizeof(r->b));
    memcpy(r->b, b, (n > sizeof(r->b)) ? sizeof(r->b) : n);
    __asm volatile("" ::: "memory");
    trHead = nx;
}

static int trFormat(char *o, size_t room, const trRec_t *r)
{
    const uint8_t *b = r->b;
    unsigned long t = (unsigned long) r->t;
    switch(r->k)
    {
        case 'S':   /* system interrupt */
            return snprintf(o, room, "S %lu 82=%02X 51=%02X 52=%02X 5F=%02X o=%u q=%u c=%02X k=%u\n",
                            t, b[0], b[1], b[2], b[3], (unsigned) (b[4] | (b[5] << 8)) * 10u,
                            b[6], b[7], (unsigned) (b[8] | (b[9] << 8)));
        case 'T':   /* timeslot: command written, ours, latency */
            return snprintf(o, room, "T %lu c=%02X o=%u k=%u l=%u\n", t, b[0], b[1],
                            (unsigned) (b[2] | (b[3] << 8)), (unsigned) (b[4] | (b[5] << 8)) * 10u);
        case 'D':   /* sub-status at "send rejected" */
            return snprintf(o, room, "D %lu 84=%02X 86=%02X 88=%02X 90=%02X 98=%02X 40=%02X 41=%02X 10=%02X 5C=%02X\n",
                            t, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8]);
        case 'R':   /* HR_C6000 register dump, 8 bytes */
            return snprintf(o, room, "R%u %lu %02X: %02X %02X %02X %02X %02X %02X %02X %02X\n",
                            b[0], t, b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9]);
        case 'P':   /* HR_C6000 power-on value, 8 bytes */
            return snprintf(o, room, "P%u %lu %02X: %02X %02X %02X %02X %02X %02X %02X %02X\n",
                            b[0], t, b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9]);
        case 'Q':   /* AT1846S after soft reset, 4 x 16 bit */
            return snprintf(o, room, "Q %lu %02X: %04X %04X %04X %04X\n", t, b[0],
                            (unsigned) (b[1] | (b[2] << 8)), (unsigned) (b[3] | (b[4] << 8)),
                            (unsigned) (b[5] | (b[6] << 8)), (unsigned) (b[7] | (b[8] << 8)));
        case 'A':   /* AT1846S registers, 4 x 16 bit */
            return snprintf(o, room, "A %lu %02X: %04X %04X %04X %04X\n", t, b[0],
                            (unsigned) (b[1] | (b[2] << 8)), (unsigned) (b[3] | (b[4] << 8)),
                            (unsigned) (b[5] | (b[6] << 8)), (unsigned) (b[7] | (b[8] << 8)));
        case 'E':   /* event */
            return snprintf(o, room, "E %lu %u %u %u %u\n", t, b[0], b[1], b[2], b[3]);
        case 'Z':   /* read self-test: single reads (0) or bursts (1) of known registers */
            return snprintf(o, room, "Z %lu %s 01=%02X 10=%02X 1F=%02X E0=%02X 81=%02X 25=%02X 26=%02X 52=%02X\n",
                            t, b[0] ? "burst " : "single", b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8]);
        case 'X':   /* TX 1 s summary */
            return snprintf(o, room, "X %lu enc=%u under=%u mic=%u bursts=%u 06=%02X E0=%02X E2=%02X\n", t,
                            (unsigned) (b[0] | (b[1] << 8)), (unsigned) (b[2] | (b[3] << 8)),
                            (unsigned) (b[4] | (b[5] << 8)), (unsigned) (b[6] | (b[7] << 8)),
                            b[8], b[9], b[10]);
        case 'Y':   /* TX codec registers */
            return snprintf(o, room, "Y %lu E4=%02X E3=%02X E5=%02X C2=%02X 21=%02X 22=%02X 25=%02X 26=%02X 01=%02X i2s=%u\n",
                            t, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8],
                            (unsigned) (b[9] | (b[10] << 8)));
        case 'I':   /* 1 s summary */
            return snprintf(o, room, "I %lu v=%u d=%u r=%u crc=%u fec=%u rssi=%d drop=%u\n", t,
                            (unsigned) (b[0] | (b[1] << 8)), (unsigned) (b[2] | (b[3] << 8)),
                            (unsigned) (b[4] | (b[5] << 8)), (unsigned) (b[6] | (b[7] << 8)),
                            (unsigned) b[8], (int) (int8_t) b[9], (unsigned) b[10]);
        default:
            return 0;
    }
}

static void *trThread(void *arg)
{
    (void) arg;
    static char out[384];
    uint32_t sofSeen = vcom_sofCount();
    for(;;)
    {
        /* only for a program reading the port: a host on the bus (start of
         * frame every 1 ms), the port open (DTR), no write timed out. A write
         * nobody reads waits 500 ms and flushes the endpoint: the radio froze
         * without a host, then on a PC with the port closed (2026-11-13). */
        uint32_t sof = vcom_sofCount();
        bool host = (sof != sofSeen) && vcom_reading();
        sofSeen = sof;
        trHost  = host;
        if(!host)
        {
            trTail = trHead;                /* drop what nobody reads */
            sleepFor(0, 20);
            continue;
        }

        size_t len = 0;
        while((trTail != trHead) && (len < (sizeof(out) - 128)))
        {
            trRec_t r = trBuf[trTail];
            __asm volatile("" ::: "memory");
            trTail = (uint16_t) ((trTail + 1) % TR_N);
            int n = trFormat(out + len, sizeof(out) - len, &r);
            if(n > 0) len += ((size_t) n < (sizeof(out) - len)) ? (size_t) n : (sizeof(out) - len - 1);
        }
        if(len == 0)
        {
            sleepFor(0, 20);
            continue;
        }
        for(size_t p = 0; p < len; p += 60)
        {
            size_t c = len - p;
            if(c > 60) c = 60;
            vcom_writeBlock(out + p, c);
        }
    }
    return NULL;
}

static void trStart(void)
{
    if(trRun) return;
    pthread_attr_t attr;
    struct sched_param param;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 2048);
    param.sched_priority = THREAD_PRIO_LOW;
    pthread_attr_setschedparam(&attr, &param);
    trRun = (pthread_create(&trThr, &attr, trThread, NULL) == 0);
}

/* repeater: timecode (0x52 bit 2) and offset after the timeslot edge
 * (ms) of the last burst received, for the TX start event 12 */
static uint8_t lastSysTc = 0xFF, lastSysOms = 0xFF;

static void trEvent(uint8_t code, uint8_t a, uint8_t b, uint8_t c)
{
    uint8_t e[4] = {code, a, b, c};
    trPush('E', e, sizeof(e));
}

/* Configuration register read: the first byte of an HR_C6000 read comes back
 * wrong at times (2026-11-13 trace: 0xF0 as 0x70, 0x21 as 0x00), the next
 * bytes of a burst are right. Read reg - 1 and reg, keep reg. */
static uint8_t cfgRead(uint8_t reg)
{
    uint8_t b[2];
    if(reg == 0)
    {
        audio_c6000ReadBuf(4, 0, b, 2);
        return b[0];
    }
    audio_c6000ReadBuf(4, (uint8_t) (reg - 1), b, 2);
    return b[1];
}

/* full register picture: HR_C6000 pages 4 and 1, AT1846S 0x00..0x7F
 * (~25 ms of SPI / I2C in the rtx thread) */
static void trBoot(void)
{
    if(bootSent) return;
    bootSent = true;
    for(int p = 0; p < 2; p++)
    {
        for(int base = 0; base < 256; base += 8)
        {
            uint8_t rec[10];
            rec[0] = (uint8_t) ((p == 0) ? 4 : 1);
            rec[1] = (uint8_t) base;
            memcpy(rec + 2, c6000_bootRegs + 256 * p + base, 8);
            if(c6000_bootDone == 0) memset(rec + 2, 0xEE, 8);
            trPush('P', rec, sizeof(rec));
        }
    }
    for(int base = 0; base < 0x80; base += 4)
    {
        uint8_t rec[9];
        rec[0] = (uint8_t) base;
        for(int k = 0; k < 4; k++)
        {
            uint16_t v = at1846s_bootDone ? at1846s_bootRegs[base + k] : 0xEEEE;
            rec[1 + 2 * k] = (uint8_t) v;
            rec[2 + 2 * k] = (uint8_t) (v >> 8);
        }
        trPush('Q', rec, sizeof(rec));
    }
}

static void trDump(void)
{
    static const uint8_t pages[2] = {4, 1};
    for(int p = 0; p < 2; p++)
    {
        for(int base = 0; base < 256; base += 8)
        {
            uint8_t rec[10];
            rec[0] = pages[p];
            rec[1] = (uint8_t) base;
            audio_c6000ReadBuf(pages[p], (uint8_t) base, rec + 2, 8);
            trPush('R', rec, sizeof(rec));
        }
    }
    for(int base = 0; base < 0x80; base += 4)
    {
        uint8_t rec[9];
        rec[0] = (uint8_t) base;
        for(int k = 0; k < 4; k++)
        {
            uint16_t v = radio_at1846sRead((uint8_t) (base + k));
            rec[1 + 2 * k] = (uint8_t) v;
            rec[2 + 2 * k] = (uint8_t) (v >> 8);
        }
        trPush('A', rec, sizeof(rec));
    }
}

static inline uint16_t cycToUs(uint32_t c)
{
    uint32_t us = c / (SystemCoreClock / 1000000u);
    return (uint16_t) ((us > 65535u) ? 65535u : us);
}

static void offStat(uint32_t cyc, uint16_t *mn, uint16_t *mx)
{
    uint32_t t = cyc / (SystemCoreClock / 10000u);      /* 0.1 ms */
    if(t > 999) return;
    if((*mx == 0) || (t < *mn)) *mn = (uint16_t) t;
    if(t > *mx) *mx = (uint16_t) t;
}

/* OpenGD77 HR-C6000.c spiInitReg0x04MultiInit / PostInitBlock2, page 4, without
 * the PLL and clock values (board specific, kept from OpenRTX) */
static const uint8_t gd77Regs[][2] =
{
    {0x11, 0x80}, {0x13, 0x00}, {0x20, 0x00}, {0x21, 0xA0}, {0x22, 0x26},
    {0x25, 0x0E}, {0x26, 0x7D}, {0x27, 0x40}, {0x28, 0x7D}, {0x29, 0x40},
    {0x2A, 0x0B}, {0x2B, 0x0B}, {0x2C, 0x17}, {0x2D, 0x05}, {0x2E, 0x04},
    {0x2F, 0x0B}, {0x32, 0x02}, {0x33, 0xFF}, {0x4B, 0x1B}, {0x4C, 0x00},
    {0x56, 0x00}, {0x5F, 0xF0}, {0x03, 0x00}, {0x05, 0x00}, {0x12, 0x15},
    {0xA1, 0x80}, {0xC0, 0x0A}, {0x0D, 0x10}, {0x0E, 0x8E}, {0x0F, 0xB8},
    {0xC2, 0x00}, {0xE1, 0x0F}, {0xE3, 0x52}, {0xE5, 0x1A},
};

/* --- interrupt lines: PC0 timeslot, PC1 system, falling edge --- */

static void irqStart(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     /* cycle counter */
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
    c6000irq_timerStart();
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    __DSB();
    gpio_setMode(GPIOC, 0, INPUT_PULL_UP);
    gpio_setMode(GPIOC, 1, INPUT_PULL_UP);
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~0x00FFu) | 0x0022u;  /* EXTI0/1 <- PC */
    EXTI->RTSR &= ~0x3u;
    EXTI->FTSR |=  0x3u;
    EXTI->PR    =  0x3u;
    EXTI->IMR  |=  0x3u;
    NVIC_ClearPendingIRQ(EXTI0_IRQn);
    NVIC_ClearPendingIRQ(EXTI1_IRQn);
    NVIC_SetPriority(EXTI0_IRQn, 14);
    NVIC_SetPriority(EXTI1_IRQn, 14);
    NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(EXTI1_IRQn);
}

static void irqStop(void)
{
    c6000irq_timerStop();
    NVIC_DisableIRQ(EXTI0_IRQn);
    NVIC_DisableIRQ(EXTI1_IRQn);
    EXTI->IMR &= ~0x3u;
    EXTI->PR   =  0x3u;
}

/* --- voice frames: rtx thread -> audio thread --- */

#define QN 32
static uint8_t           q[QN][AMBE_FRAME_BYTES];
static volatile uint8_t  qHead = 0, qTail = 0;

static void qPush(const uint8_t *f)
{
    uint8_t next = (uint8_t) ((qHead + 1) % QN);
    if(next == qTail)
    {
        info.dropped++;
        return;
    }
    memcpy(q[qHead], f, AMBE_FRAME_BYTES);
    __DMB();
    qHead = next;
}

static bool qPop(uint8_t *f)
{
    if(qTail == qHead) return false;
    memcpy(f, q[qTail], AMBE_FRAME_BYTES);
    __DMB();
    qTail = (uint8_t) ((qTail + 1) % QN);
    return true;
}

/* --- DMR transmission (official DM-1701 sequence, emulated 2026-11-12:
 *     0x0805FE78 PTT, 0x0805F7E0 destination, TS task state 7 with the
 *     main state 0x8E writing 0x41 = 0x80 at every timeslot, vocoder frames
 *     written by SPI2 cmd 0x03 reg 0, 27 bytes, I2S paced; the system task
 *     only clears 0x80 / 0x40 / 0x20) --- */
static volatile bool aStop  = false;
static void chipStart(bool fresh);
static void rptRxRestart(void);
#define TXQ_N 30
static uint8_t           txQ[TXQ_N][AMBE_FRAME_BYTES];
static volatile uint8_t  txHead = 0, txTail = 0;
static volatile uint8_t  txState = 0;       /* 0 RX, 1 start, 2 on, 3 ending, 4 done */
static volatile bool     txOn    = false;   /* encoder running */
/* A received call is played until 1 s after its last frame. In TX the
 * HR_C6000 stops taking the OpenMusic samples: a playback still open there
 * leaves the audio thread blocked in the DAC sync with OpenMusic on and the
 * microphone silent (2026-11-13: the first TX after a call had no audio).
 * The PTT therefore ends the playback first, the chip still receiving. */
static volatile bool     aPlay   = false;   /* playback stream open */
static volatile bool     aHalt   = false;   /* TX coming: no playback */
static long long         txT0 = 0, txLastW = 0, txLastTs = 0;
static uint32_t          txTs0 = 0;
static uint8_t           txStopN = 0;
static uint32_t          txEdge0 = 0;
static uint8_t           txPar   = 0;       /* our TX slot parity */

/*
 * Channel access mode (core/settings.h enum dmrMode) and timeslots.
 * - DMO: the timing of the call heard (slot parity of its bursts).
 * - DCDM / TS split: direct mode on two timeslots, each identified by its
 *   TDMA direct sync (0x5F bits 1:0: 2 TS1, 3 TS2, OpenGD77 RXSyncType; the
 *   official 0x0805222A keeps the same rule): bursts of the other timeslot
 *   dropped, our TX slot from the parity of the ones heard.
 * - Repeater: the CACH timecode (0x52 bit 2, TS of the slot starting at the
 *   timeslot interrupt), locked after 5 agreeing slots as OpenGD77
 *   HRC6000TimeslotInterruptHandler (the official 0x08052078 waits for 8
 *   alternating ones): RX keeps the bursts of rxTs, TX writes 0x41 = 80 at
 *   the interrupts of txTs, passive timing (0x40 = C3).
 */
static uint8_t           dmrMode  = 0;
static uint8_t           rxTsSel  = 1, txTsSel = 1;
static int8_t            tcode    = -1;
static uint8_t           tcLock   = 0, tcDis = 0;
static int8_t            tcAt[8];           /* timecode at each timeslot count & 7 */
static uint32_t          tcTs     = 0;      /* timeslot count of the last update */
static uint32_t          dcRef    = 0;      /* DCDM: a timeslot count of our RX slot */
static bool              dcOk     = false;
static long long         dcLastA  = 0;      /* DCDM: last voice A of our receive timeslot */
static long long         ccOkT[2] = {-100000, -100000};  /* last burst of our CC, per slot parity */
static uint8_t           ccRun[2] = {0, 0};  /* bursts of our CC in a row, per slot parity */
static long long         rptBurstT = -100000; /* repeater: last burst heard */
/* repeater wake-up: 1 armed, 2 sent (41 = 80 written), 3 done */
static volatile uint8_t  wakeState = 0;
static uint32_t          wakeId    = 0;
static uint16_t          txSlotN = 0;       /* our TX slots so far */
static bool              txTerm  = false;   /* terminator requested */
static uint8_t           txLc[9];           /* full LC: FLCO FID SO dst src */
static void offSeq(uint8_t page, uint8_t reg, const uint8_t *data, uint32_t n);
static void dcdmTxSetup(void);

static void txPush(const uint8_t *f)
{
    uint8_t nx = (uint8_t) ((txHead + 1) % TXQ_N);
    if(nx == txTail) return;                /* full: the frame is dropped */
    memcpy(txQ[txHead], f, AMBE_FRAME_BYTES);
    __asm volatile("" ::: "memory");
    txHead = nx;
}

static bool txPop(uint8_t *f)
{
    if(txTail == txHead) return false;
    memcpy(f, txQ[txTail], AMBE_FRAME_BYTES);
    __asm volatile("" ::: "memory");
    txTail = (uint8_t) ((txTail + 1) % TXQ_N);
    return true;
}

static uint8_t txCount(void)
{
    return (uint8_t) ((txHead + TXQ_N - txTail) % TXQ_N);
}

static uint16_t isqrt32(uint32_t v)
{
    uint32_t r = 0, b = 1u << 30;
    while(b > v) b >>= 2;
    while(b != 0)
    {
        if(v >= r + b) { v -= r + b; r = (r >> 1) + b; }
        else           { r >>= 1; }
        b >>= 2;
    }
    return (uint16_t) r;
}

/* audio thread: microphone digitised by the HR_C6000 (I2S), as the official
 * firmware; while the chip transmits its ADC takes the microphone */
static void txEncode(void)
{
    if(!ambe_open())
    {
        info.txErr = 5;
        sleepFor(0, 50);
        return;
    }
    pathId ip = audioPath_request(SOURCE_MIC, SINK_MCU, PRIO_TX);   /* mic power */
    if(!c6000i2s_start())
    {
        info.txErr = 6;
        if(ip >= 0) audioPath_release(ip);
        ambe_close();
        sleepFor(0, 50);
        return;
    }
    struct dcBlock dcb;
    dsp_resetState(dcb);
    uint64_t eL = 0, eR = 0;
    while(txOn && !aStop)
    {
        int16_t l[C6000I2S_FRAME], r[C6000I2S_FRAME];
        if(c6000i2s_read(l, r) < 0)
        {
            info.txErr = 6;                 /* no I2S clock */
            sleepFor(0, 20);
            continue;
        }
        uint64_t fl = 0, fr = 0;
        for(int i = 0; i < C6000I2S_FRAME; i++)
        {
            fl += (uint64_t) ((int32_t) l[i] * l[i]);
            fr += (uint64_t) ((int32_t) r[i] * r[i]);
        }
        eL = eL - (eL >> 4) + fl / C6000I2S_FRAME;
        eR = eR - (eR >> 4) + fr / C6000I2S_FRAME;
        const int16_t *src = (eR > eL) ? r : l;
        int16_t pcm[AMBE_FRAME_PCM];
        uint64_t e = 0;
        for(int i = 0; i < AMBE_FRAME_PCM; i++)
        {
            int16_t s = dsp_dcBlockFilter(&dcb, src[i]);
            pcm[i] = s;
            e += (uint64_t) ((int32_t) s * s);
        }
        info.txRms = isqrt32((uint32_t) (e / AMBE_FRAME_PCM));
        uint8_t f[AMBE_FRAME_BYTES];
        ambe_encode(pcm, f);
        txPush(f);
        info.txEnc++;
    }
    c6000i2s_stop();
    if(ip >= 0) audioPath_release(ip);
    ambe_close();
}

static uint8_t qCount(void)
{
    return (uint8_t) ((qHead + QN - qTail) % QN);
}

/* Decoding needs ~3.8 KB of stack: its own thread, the rtx one has 4 KB.
 * Playback through the HR_C6000 "OpenMusic" DAC, as the parrot test. */
static pthread_t     aThr;
static bool          aJoin  = false;

static void *audioThread(void *arg)
{
    (void) arg;
    while(!aStop)
    {
        crumb(CR_AUD, 1);
        if(txOn)
        {
            crumb(CR_AUD, 2);
            txEncode();
            continue;
        }
        if(toneReq)
        {
            /* 0.5 s 1 kHz on the same path: is the speaker reachable here? */
            toneReq = false;
            pathId tp = audioPath_request(SOURCE_MCU, SINK_SPK, PRIO_RX);
            stream_sample_t *tb = (stream_sample_t *) malloc(2 * AMBE_FRAME_PCM * sizeof(stream_sample_t));
            if((tp >= 0) && (tb != NULL))
            {
                memset(tb, 0, 2 * AMBE_FRAME_PCM * sizeof(stream_sample_t));
                streamId ts = audioStream_start(tp, tb, 2 * AMBE_FRAME_PCM, 8000,
                                                STREAM_OUTPUT | BUF_CIRC_DOUBLE);
                if(ts >= 0)
                {
                    static const int16_t sine8[8] = {0, 7071, 10000, 7071, 0, -7071, -10000, -7071};
                    outputStream_sync(ts, false);
                    for(int f = 0; f < 27; f++)
                    {
                        stream_sample_t *b = outputStream_getIdleBuffer(ts);
                        if(b == NULL) break;
                        for(int i = 0; i < AMBE_FRAME_PCM; i++)
                            b[i] = (f < 25) ? sine8[i & 7] : 0;
                        outputStream_sync(ts, true);
                    }
                    audioStream_stop(ts);
                }
            }
            if(tp >= 0) audioPath_release(tp);
            free(tb);
            continue;
        }

        /* 3 frames (one burst, 60 ms) ahead against the burst jitter */
        if(aHalt || (qCount() < 3))
        {
            sleepFor(0, 10);
            continue;
        }

        if(!ambe_open())
        {
            uint8_t f[AMBE_FRAME_BYTES];
            while(qPop(f)) info.dropped++;
            sleepFor(0, 100);
            continue;
        }

        crumb(CR_AUD, 3);
        pathId op = audioPath_request(SOURCE_MCU, SINK_SPK, PRIO_RX);
        stream_sample_t *obuf = (stream_sample_t *) malloc(2 * AMBE_FRAME_PCM * sizeof(stream_sample_t));
        streamId os = -1;
        if((op >= 0) && (obuf != NULL))
        {
            memset(obuf, 0, 2 * AMBE_FRAME_PCM * sizeof(stream_sample_t));
            os = audioStream_start(op, obuf, 2 * AMBE_FRAME_PCM, 8000,
                                   STREAM_OUTPUT | BUF_CIRC_DOUBLE);
        }
        if(os >= 0) info.aStreams++;
        else        info.aFail++;
        aPlay = (os >= 0);

        if(os >= 0)
        {
            outputStream_sync(os, false);
            int idle = 0;
            /* one stream for the whole call: a missing frame is concealed by
             * the decoder (3 at most in a row, then silence); the stream ends
             * 1 s after the last frame */
            while(!aStop && !txOn && !aHalt && (idle < 50))
            {
                crumb(CR_AUD, 4);
                stream_sample_t *b = outputStream_getIdleBuffer(os);
                crumb(CR_AUD, 5);
                if(b == NULL) break;
                uint8_t f[AMBE_FRAME_BYTES];
                if(qPop(f))
                {
                    if(ambe_decode(f, b) != 0) info.fecBad++;
                    info.played++;
                    idle = 0;
                }
                else
                {
                    if(idle < 3) ambe_decodeLost(b);
                    else         memset(b, 0, AMBE_FRAME_PCM * sizeof(stream_sample_t));
                    idle++;
                }
                outputStream_sync(os, true);
            }
            /* at once (stop waits for one more sync point): OpenMusic off */
            audioStream_terminate(os);
            aPlay = false;
        }
        else
        {
            uint8_t f[AMBE_FRAME_BYTES];
            while(qPop(f)) info.dropped++;
            sleepFor(0, 50);
        }

        if(op >= 0) audioPath_release(op);
        free(obuf);
        ambe_close();
    }
    return NULL;
}

/* --- HR_C6000 --- */

static void rxRestart(void)
{
    if((profile == 3) && exact)
    {
        /* official end of call: 0x54 back to 78, idle slot commands */
        if(slot != ST_IDLE) trEvent(3, 0, 0, 0);
        callTrack(false);
        refOk = false;
        aRun  = 0;
        slot  = ST_IDLE;
        syncIsr();
        return;
    }
    c6000_isrOn = 0;                        /* no slot command in the middle */
    refOk = false;
    aRun  = 0;
    if(profile == 3)
    {
        /* official simplex receiver restart, 0x080545AC */
        callTrack(false);
        audio_c6000Write(0x40, 0x03);
        audio_c6000Write(0x41, 0x20);
        audio_c6000Write(0x41, 0x00);
        audio_c6000Write(0x40, 0x43);       /* receiver only */
        if(dcdm)
        {
            audio_c6000Write(0x41, 0x48);
            audio_c6000Write(0x56, 0x04);
        }
        else
        {
            audio_c6000Write(0x41, 0x40);
        }
        audio_c6000Write(0x83, 0xFF);
    }
    else if(profile == 2)
    {
        /* official DM-1701 RX start */
        audio_c6000Write(0x40, 0x03);
        audio_c6000Write(0x41, 0x20);
        audio_c6000Write(0x41, 0x00);
        audio_c6000Write(0x40, cfg40);
        audio_c6000Write(0x41, rxCmd);
        audio_c6000Write(0x56, 0x04);
        audio_c6000Write(0x41, 0x40);
        audio_c6000Write(0x83, 0xFF);
    }
    else
    {
        /* OpenGD77 init_digital_DMR_RX(): DMR RX, passive timing */
        audio_c6000Write(0x40, cfg40);
        audio_c6000Write(0x41, 0x20);       /* sync fail bit (reset) */
        audio_c6000Write(0x41, 0x00);
        audio_c6000Write(0x41, 0x20);
        audio_c6000Write(0x41, rxCmd);      /* receive during next timeslot */
    }
    slot = ST_IDLE;
    syncIsr();
}

static void callStart(void)
{
    audio_c6000Write(0x41, rxCmd);
    slot = ST_RX_1;
}

static void readLc(void)
{
    uint8_t lc[12];
    audio_c6000ReadBuf(2, 0x00, lc, sizeof(lc));
    uint8_t r51 = audio_c6000Read(0x51);
    bool crcOk  = ((r51 >> 2) & 1) == 0;
    if(!crcOk || ((lc[0] != 0x00) && (lc[0] != 0x03))) return;
    if(memcmp(lc, prevLc, sizeof(lc)) == 0) return;
    memcpy(prevLc, lc, sizeof(lc));

    uint32_t dst = ((uint32_t) lc[3] << 16) | ((uint32_t) lc[4] << 8) | lc[5];
    uint32_t src = ((uint32_t) lc[6] << 16) | ((uint32_t) lc[7] << 8) | lc[8];
    if((dst == 0) || (src == 0)) return;
    info.flco  = lc[0];
    info.dstId = dst;
    info.srcId = src;
    info.lcOk++;
}

/* the 3 AMBE frames of a voice burst from the vocoder SPI (SPI2), queued */
static uint32_t    lastVoiceTs = 0xFFFFFFFF;
static long long   lastA       = -100000;   /* last voice A burst (sync, 0x51 = x1) */

static void voiceFrames(void)
{
    if(sysTs == lastVoiceTs) return;        /* once per slot */
    lastVoiceTs = sysTs;
    uint8_t v[3 * AMBE_FRAME_BYTES];
    /* vocoder frames on the second SPI (SPI2), as the official firmware;
     * page 3 of the register SPI is the OpenMusic buffer */
    if(vspiRx) vspi_read(0x83, 0x00, v, sizeof(v));
    else       audio_c6000ReadBuf(3, 0x00, v, sizeof(v));
    {
        /* an all-zero (or all-0xFF) read is no air data: the vocoder
         * SPI gave nothing; such frames decode to silence, FEC ok */
        uint8_t o = 0, a = 0xFF;
        for(size_t k = 0; k < sizeof(v); k++) { o |= v[k]; a &= v[k]; }
        if((o == 0) || (a == 0xFF)) info.zeroBursts++;
        memcpy(info.lastV, v, sizeof(info.lastV));
    }
    info.voice++;
    {
        long long el = getTick() - callT0;
        uint32_t exp = (uint32_t) (el / 60) + 1;
        uint32_t got = info.voice - callV0;
        uint32_t pct = (100u * got) / exp;
        info.rxPct = (uint8_t) ((pct > 100u) ? 100u : pct);
    }
    for(int k = 0; k < 3; k++) qPush(v + k * AMBE_FRAME_BYTES);
    lastVoice = getTick();
    info.inCall = true;
}

/* 2026-11-12 trace: the HR_C6000 raises a system interrupt for every burst
 * but "received data" (0x08) only for a few; the voice bursts of the call
 * come with 0x82 = 0 and 0x51 = voice sequence 1..6 (bit 7 a separate flag),
 * their AMBE frames in the vocoder buffer: the official reads that buffer in
 * its vocoder task (I2S paced), not on the 0x08 flag. Voice A (sync, 0x51 low
 * bits 1) gives the slot parity: the "late entries" of the empty slot gave it
 * wrong. */
static void voiceNoFlag(uint8_t r51)
{
    uint8_t seq   = (r51 >> 4) & 0x07;
    uint8_t sync  = r51 & 0x03;
    bool    crcOk = ((r51 >> 2) & 1) == 0;
    bool    rpi   = ((r51 >> 3) & 1) != 0;
    if(!crcOk || rpi || (sync == SYNC_DATA) || (seq < 1) || (seq > 6)) return;
    long long now = getTick();
    if((seq == 1) && (sync == SYNC_VOICE))
    {
        tsRef = sysTs;
        refOk = true;
        lastA = now;
        info.seqA++;
    }
    if(!refOk || (((sysTs - tsRef) & 1u) != 0)) return;     /* other slot */
    if((now - lastA) > 1440) return;        /* no voice A for 4 superframes */
    if(seq != 1) info.seqBF++;
    lastBurst = now;
    if(slot == ST_IDLE)
    {
        slot = ST_RX_1;
        callTrack(true);
        callT0 = now;
        callV0 = info.voice;
        trEvent(2, 2, (uint8_t) sysTs, 0);  /* call start on voice */
        syncIsr();
    }
    info.noFlag++;
    voiceFrames();
}

static void receivedData(void)
{
    uint8_t r51 = audio_c6000Read(0x51);
    uint8_t type   = (r51 >> 4) & 0x0F;      /* data type or voice sequence */
    uint8_t sync   = r51 & 0x03;
    bool    crcOk  = ((r51 >> 2) & 1) == 0;
    bool    rpi    = ((r51 >> 3) & 1) != 0;
    uint8_t r5f    = cfgRead(0x5F);       /* a single read is wrong (trace Z) */

    info.rxData++;
    info.r51      = r51;
    info.r5f      = r5f;
    info.lastSync = sync;
    info.lastType = type;
    info.bsSync   = ((r5f & 0x03) == 1) ? 1 : 0;   /* BS sync: repeater / hotspot */
    info.syncType = r5f & 0x03;
    dmo           = (info.bsSync == 0);

    if(!crcOk || rpi)
    {
        info.crcErr++;
        return;
    }

    /* terminator with LC: end of the call */
    if((sync == SYNC_DATA) && (type == 2))
    {
        if((profile == 3) && !exact) callEndReq = true;
        else                         rxRestart();
        return;
    }

    /* the burst came in our slot: reference of the slot parity (unless a
     * voice A gave it lately: the empty slot raises false ones) */
    if(!exact || ((getTick() - lastA) > 720))
    {
        tsRef = sysTs;
        refOk = true;
    }
    else if(((sysTs - tsRef) & 1u) != 0)
    {
        info.crcErr++;                      /* flagged burst of the empty slot */
        return;
    }
    lastBurst = getTick();

    if(slot == ST_IDLE)
    {
        if(profile != 3)
        {
            callStart();                    /* voice LC header */
            return;
        }
        slot = ST_RX_1;                     /* then the timeslot handler */
        callTrack(true);
        callT0 = getTick();
        callV0 = info.voice;
    }
    syncIsr();

    uint8_t seq = type & 0x07;
    if((sync != SYNC_DATA) && (seq >= 1) && (seq <= 6))
    {
        if(seq == 1)
        {
            info.seqA++;
            /* voice A only, three superframes in a row: the 0x50 lands on
             * the other slot, invert the parity */
            if((profile == 3) && !exact && (++aRun >= 3))
            {
                phase ^= 1;
                info.phase = phase;
                info.flips++;
                aRun = 0;
                syncIsr();
            }
        }
        else
        {
            info.seqBF++;
            aRun = 0;
        }
        voiceFrames();
    }
}

static inline bool dcdmMode(void)
{
    return (dmrMode == DMR_MODE_DCDM) || (dmrMode == DMR_MODE_SPLIT);
}

/* repeater timecode after (tsSeen - tcTs) timeslot interrupts; while
 * transmitting the downlink is not heard: prediction only */
static void tcUpdate(void)
{
    uint32_t n = tsSeen - tcTs;
    tcTs = tsSeen;
    if(n == 0) return;
    if(txState != 0)
    {
        if((tcode >= 0) && (n & 1u)) tcode = (int8_t) !tcode;
    }
    else
    {
        int8_t rtc = (int8_t) ((cfgRead(0x52) >> 2) & 0x01);
        if((tcode < 0) || (n > 4))
        {
            tcode  = rtc;
            tcLock = 0;
            tcDis  = 0;
        }
        else
        {
            if(n & 1u) tcode = (int8_t) !tcode;
            if(tcode == rtc)
            {
                if(tcLock < 5) tcLock++;
                if(tcDis > 0)  tcDis--;
            }
            else
            {
                tcDis++;
                if(tcLock > 0) tcLock--;
                if(tcDis > 3)
                {
                    tcode  = rtc;
                    tcDis  = 0;
                    tcLock = 0;
                }
            }
        }
    }
    tcAt[tsSeen & 7u] = tcode;
    info.tc     = tcode;
    info.tcLock = ((getTick() - rptBurstT) < 500) ? tcLock : 0;     /* screen: RPT SYNC */
}

/* a burst of the selected receive timeslot (DCDM, repeater); false: the
 * other one, dropped */
static bool burstOurs(uint8_t r82, uint8_t r51, uint8_t r5f, uint8_t r52)
{
    /*
     * Repeater: the timeslot of a burst is the timecode of the CACH just
     * before it, 0x52 bit 2 read at its own system interrupt (traces sim2 /
     * sim3, 2026-11-14: always right). The timecode kept per timeslot
     * interrupt (tcAt[sysTs]) is not: the interrupt of a burst comes 4.5,
     * 12 or 21 ms after a timeslot edge depending on the lock, so sysTs is
     * the burst's slot or already the next one (calls dropped after a
     * relock, or right one time in two).
     */
    if(dmrMode == DMR_MODE_RPT)
        return (tcLock >= 4) && ((int8_t) ((r52 >> 2) & 0x01) == (int8_t) (rxTsSel - 1));
    if(!dcdmMode()) return true;
    /*
     * DCDM. 0x5F bits 1:0 = type of the last sync detected (2 TDMA TS1, 3
     * TDMA TS2); it stays over the bursts without a sync of their own and
     * over the empty slot (trace dcdm1, 2026-11-13: F3 at every system
     * interrupt of a TS2 call). Hence:
     * - a real voice A (sequence 1, voice sync class, CRC ok, no RPI) gives
     *   the timeslot and, when ours, the slot parity (the empty slot raises
     *   sequence 1 bursts of class 0 that moved the reference onto it);
     * - a data burst (LC header, terminator: its own sync) must be of our
     *   timeslot, and of our slot during a call: else the headers of a call
     *   on the other timeslot started the call and showed its ID;
     * - any other burst (voice B..F, late entry, no TDMA sync type) only in
     *   the slot of a voice A of ours heard within 1440 ms.
     */
    uint8_t   seq    = (r51 >> 4) & 0x07;
    uint8_t   cls    = r51 & 0x03;
    bool      crcOk  = ((r51 >> 2) & 0x01) == 0;
    bool      rpi    = ((r51 >> 3) & 0x01) != 0;
    uint8_t   st     = r5f & 0x03;
    bool      tdma   = (st >= 2);
    bool      mine   = tdma && ((uint8_t) (st - 1) == rxTsSel);
    long long now    = getTick();
    bool      recent = dcOk && ((now - dcLastA) <= 1440);
    bool      par    = (((sysTs - dcRef) & 1u) == 0);
    if((seq == 1) && (cls == SYNC_VOICE) && crcOk && !rpi && tdma)
    {
        if(mine)
        {
            dcRef   = sysTs;
            dcOk    = true;
            dcLastA = now;
        }
        return mine;
    }
    if(tdma && ((r82 & SYS_RECEIVED_DATA) || (cls == SYNC_DATA)))
        return mine && (!recent || par);
    return recent && par;
}

static void handleSys(void)
{
    uint8_t r82 = audio_c6000Read(0x82);
    uint8_t r51now = audio_c6000Read(0x51);
    /* bursts: a single read of these gives a wrong value (trace Z, 5F
     * read 80 instead of F0 + the sync type); 0x82 / 0x51 read right */
    uint8_t r52 = cfgRead(0x52);
    uint8_t r5f = cfgRead(0x5F);
    {
        uint8_t  rec[10];
        uint32_t off = sysFromEdge ? (c6000_sysCyc - c6000_tsCycAtSys) : 0;
        uint16_t o10 = (uint16_t) (cycToUs(off) / 10u);
        lastSysTc  = (uint8_t) ((r52 >> 2) & 0x01);
        lastSysOms = (uint8_t) ((o10 / 100u > 254u) ? 254u : o10 / 100u);
        rec[0] = r82;
        rec[1] = r51now;
        rec[2] = r52;
        rec[3] = r5f;
        rec[4] = (uint8_t) o10;
        rec[5] = (uint8_t) (o10 >> 8);
        rec[6] = (uint8_t) (((sysTs - tsRef) & 1u) | (refOk ? 2u : 0u) | (sysFromEdge ? 4u : 0u)
                            | ((uint8_t) slot << 4));
        rec[7] = lastCmd41;
        rec[8] = (uint8_t) sysTs;
        rec[9] = (uint8_t) (sysTs >> 8);
        trPush('S', rec, sizeof(rec));
    }
    info.sysInts++;
    if(txState != 0)
    {
        /* official: 0x80 / 0x40 / 0x20 only cleared while transmitting */
        for(int b = 0; b < 8; b++)
            if(r82 & (1u << b)) info.flag[b]++;
        audio_c6000Write(0x83, r82);
        return;
    }
    /* a burst (data, late entry, or voice: 0x82 = 0) of the other timeslot
     * in DCDM / repeater mode: dropped */
    bool burst = (r82 == 0) || (r82 & (SYS_RECEIVED_DATA | SYS_POST_ACCESS));
    /* DCDM / repeater: the "send rejected" ones too (after our TX,
     * 2026-11-13: a fake voice A with 0x82 = 80 started a call) */
    if((dcdmMode() || (dmrMode == DMR_MODE_RPT)) && (r82 & 0x80)) burst = true;
    if(burst) rptBurstT = getTick();
    /* repeater: the receiver locked on nothing (an interrupt every slot,
     * stale or random registers, our colour code only by chance). Over 32
     * interrupts (~1 s) a sane reception carries it ~28 times (the idle and
     * voice B..F bursts), a stuck one 2..5 (trace 2026-11-14 18:25: a
     * "40 in a row" rule waited 10 s) -> receiver restarted */
    if((dmrMode == DMR_MODE_RPT) && (wakeState == 0) && !rptPrep)
    {
        if((r52 >> 4) == colourCode) rptGood++;
        if(++rptWin >= 32)
        {
            bool stuck = (rptGood < 8);
            rptWin  = 0;
            rptGood = 0;
            if(stuck)
            {
                info.heals++;
                trEvent(14, (uint8_t) info.heals, r51now, r52);
                slot = ST_IDLE;
                callTrack(false);
                rptRxRestart();
                audio_c6000Write(0x83, r82);
                return;
            }
        }
    }
    if(burst && !burstOurs(r82, r51now, r5f, r52))
    {
        info.otherTs++;
        audio_c6000Write(0x83, r82);
        return;
    }
    /*
     * Colour code (OpenGD77 checkColourCodeFilter): 0x52 bits 7:4 = CC of the
     * burst when it carries one: data (slot type) and voice B..F (EMB), read
     * as a burst (trace dcdm1 2026-11-13: CC 1 on 100 % of the voice B..F of
     * a CC 1 call; random on a voice A, which has none, and on the empty
     * slot). 2026-11-13: an AT-D878 call on CC 2 heard on CC 1 showed RX, its
     * ID and noise; then still at times: a false burst of the empty slot
     * with our CC by chance (1 in 16) validated the voice A of the other
     * call, and the LC page (the last LC decoded on air, whatever its CC)
     * gave its ID. Hence, for every system event:
     * - a burst carrying a CC (CRC ok) must have ours;
     * - any other one (voice A, CRC error, no type) is taken only after a
     *   burst of our CC in the same slot (parity) within 400 ms;
     * - the LC (caller ID) is read only on a burst of our CC (readLc);
     * - out of a call, two bursts of our CC in a row in that slot (no other
     *   CC between) before anything is taken: a single false burst of the
     *   empty slot matches our CC 1 time in 16.
     */
    bool ccVer = false;
    {
        uint8_t seq   = (r51now >> 4) & 0x07;
        uint8_t cls   = r51now & 0x03;
        bool    crcOk = ((r51now >> 2) & 0x01) == 0;
        bool    hasCc = (cls == SYNC_DATA) || (r82 & SYS_RECEIVED_DATA)
                     || ((cls != SYNC_VOICE) && (seq >= 2) && (seq <= 6));
        long long now = getTick();
        uint8_t   pr  = (uint8_t) (sysTs & 1u);
        bool      drop;
        if(crcOk && hasCc)
        {
            if(((r52 >> 4) & 0x0F) != (colourCode & 0x0F))
            {
                ccRun[pr] = 0;
                drop = true;
            }
            else
            {
                if((now - ccOkT[pr]) > 400) ccRun[pr] = 0;
                if(ccRun[pr] < 255) ccRun[pr]++;
                ccOkT[pr] = now;
                ccVer = true;
                drop  = false;
            }
        }
        else
        {
            drop = ((now - ccOkT[pr]) > 400);
        }
        if(!drop && (slot == ST_IDLE) && (ccRun[pr] < 2)) drop = true;
        if(drop)
        {
            ccVer = false;
            info.otherTs++;
            audio_c6000Write(0x83, r82);
            return;
        }
    }
    info.lastR82 = r82;
    info.r52     = r52;
    info.cc = (r52 >> 4) & 0x0F;
    for(int b = 0; b < 8; b++)
        if(r82 & (1u << b)) info.flag[b]++;
    if(r82 == 0) info.fNone++;
    if(r82 & (SYS_RECEIVED_DATA | SYS_POST_ACCESS)) denyRun = 0;
    else if((r82 & 0x80) && (denyRun < 0xFFFF)) denyRun++;
    if(r82 & 0x80)
    {
        /* what the HR_C6000 wants to send: command and mode read back,
         * send start / stop / info / abnormal sub-status (HR_C5000 doc,
         * OpenGD77 0x84 0x86 0x90 0x98) */
        info.d40 = audio_c6000Read(0x40);
        info.d41 = audio_c6000Read(0x41);
        info.d84 = audio_c6000Read(0x84);
        info.d86 = audio_c6000Read(0x86);
        info.d88 = audio_c6000Read(0x88);
        info.d90 = audio_c6000Read(0x90);
        info.d98 = audio_c6000Read(0x98);
        info.d5c = audio_c6000Read(0x5C);
        info.d10 = audio_c6000Read(0x10);
        uint8_t rec[9] = {info.d84, info.d86, info.d88, info.d90, info.d98,
                          info.d40, info.d41, info.d10, info.d5c};
        trPush('D', rec, sizeof(rec));
    }

    /* where the event falls in the slot: system edge after the last
     * timeslot edge */
    if(sysFromEdge)
    {
        uint32_t off = c6000_sysCyc - c6000_tsCycAtSys;
        if(r82 & SYS_RECEIVED_DATA) offStat(off, &info.datMin, &info.datMax);
        if(r82 & 0x80)              offStat(off, &info.denMin, &info.denMax);
    }

    /* the LC of a burst of our CC only: a voice LC header / terminator
     * (data class, type 1 / 2), or a voice burst in the slot of a call of
     * ours (voice A within 1440 ms). The LC page holds the last LC decoded
     * on air, whatever its CC; replay of trace dcdm1: the 0x08 flag of a
     * false burst (0x51 of a voice) and a stale slot reference gave reads */
    {
        uint8_t typ = (r51now >> 4) & 0x0F;
        bool    hdr = ((r51now & 0x03) == SYNC_DATA) && ((typ == 1) || (typ == 2));
        bool    our = refOk && (((sysTs - tsRef) & 1u) == 0) && ((getTick() - lastA) <= 1440);
        if(ccVer && (hdr || our)) readLc();
    }

    if(r82 & SYS_POST_ACCESS)
    {
        /* late entry into a call: the burst came in our slot (unless a voice
         * A gave the parity lately: the empty slot raises false ones) */
        if(!exact || ((getTick() - lastA) > 720))
        {
            tsRef = sysTs;
            refOk = true;
        }
        lastBurst = getTick();
        if(slot == ST_IDLE)
        {
            if(profile == 3)
            {
                slot = ST_RX_1;
                callTrack(true);
                callT0 = getTick();
                callV0 = info.voice;
                trEvent(2, 1, (uint8_t) sysTs, 0);  /* call start, late entry */
            }
            else
            {
                callStart();
            }
        }
        syncIsr();
    }
    if(r82 & SYS_RECEIVED_DATA)
        receivedData();
    else if((profile == 3) && exact)
        voiceNoFlag(r51now);

    audio_c6000Write(0x83, r82);            /* clear the flags handled */
}

/* the timeslot starting now is our TX one. Repeater: tcode is the timecode
 * read at the timeslot edge, i.e. of the previous slot, which is the one
 * 0x41 = 80 ("next slot") transmits in. Checked against a simulated
 * repeater with a steady timing (2026-11-14 17:54): with "!=" the DM-1701
 * on TS1 was heard in TS2 at every transmission, an AT-D878 on TS1 in
 * TS1. (An earlier contrary result came from a simulator slipping.) */
static inline bool txSlotNow(void)
{
    if(dmrMode == DMR_MODE_RPT) return tcode == (int8_t) (txTsSel - 1);
    return (tsSeen & 1u) == txPar;
}

static void handleTsTx(void)
{
    long long now = getTick();
    uint8_t   cmd = 0x00;
    info.tsInts++;
    txLastTs = now;
    info.txEdges = c6000_txEdges - txEdge0;
    if((txState == 1) || (txState == 2))
    {
        /* 2026-11-12: 0x80 at every timeslot (official with the main state
         * 0x8E forced in emulation) -> one burst then nothing (one RF TX
         * interrupt); the plain official TX state alternates 80 / 00:
         * one burst every 60 ms, the simplex TDMA */
        if(txState == 1)
        {
            /* DCDM: the TX timeslot from the parity of the RX one heard */
            if(dcdmMode() && dcOk)
                txPar = (uint8_t) ((dcRef + ((txTsSel != rxTsSel) ? 1u : 0u)) & 1u);
            else
                txPar = (uint8_t) (tsSeen & 1u);
        }
        bool ourTx = txSlotNow();
        cmd = ourTx ? 0x80 : 0x00;
        audio_c6000Write(0x41, cmd);
        /*
         * Next burst type in 0x50 (official TS task, 0x080537B4 ..
         * 0x08053B2E): 3 voice LC headers (0x10, the LC in page 2), then the
         * voice superframe A..F = 08 19 2B 3B 4A 58 (position << 4 | voice
         * 8 | embedded LC fragment: 1 first, 3 continuation, 2 last).
         */
        static const uint8_t vType[6] = {0x08, 0x19, 0x2B, 0x3B, 0x4A, 0x58};
        if(ourTx && (txSlotN < 3))
        {
            offSeq(0x02, 0x00, txLc, sizeof(txLc));
            audio_c6000Write(0x50, 0x10);
        }
        else if(ourTx)
        {
            audio_c6000Write(0x50, vType[(txSlotN - 3) % 6]);
        }
        if(ourTx) txSlotN++;
        if(txState == 1)
        {
            info.txIQ    = radio_dmrModIQ();
            txState      = 2;
            info.txState = 2;
            trEvent(8, 2, (uint8_t) tsSeen, 0);
        }
        /* one burst (3 frames, 60 ms) of vocoder data with each voice burst */
        if(ourTx && (txSlotN > 3))
        {
            uint8_t buf[3 * AMBE_FRAME_BYTES];
            if(txCount() >= 3)
            {
                for(int k = 0; k < 3; k++) txPop(buf + k * AMBE_FRAME_BYTES);
                vspi_write(0x03, 0x00, buf, sizeof(buf));
                info.txBursts++;
            }
            else
            {
                info.txUnder++;             /* the chip keeps its last frames */
            }
            txLastW = now;
        }
    }
    else if(txState == 3)
    {
        /* terminator with LC (0x50 = 0x20, official 0x08053BF8) on our next
         * slot, then no more transmission */
        if(!txTerm && txSlotNow())
        {
            cmd = 0x80;
            audio_c6000Write(0x41, cmd);
            offSeq(0x02, 0x00, txLc, sizeof(txLc));
            audio_c6000Write(0x50, 0x20);
            txTerm = true;
        }
        else
        {
            audio_c6000Write(0x41, cmd);    /* no more transmission */
        }
        if(++txStopN >= 5)
        {
            txState      = 4;
            info.txState = 4;
            trEvent(9, (uint8_t) info.txBursts, (uint8_t) info.txUnder, 0);
        }
    }
    uint8_t rec[6] = {cmd, 2, (uint8_t) tsSeen, (uint8_t) (tsSeen >> 8), 0, 0};
    trPush('T', rec, sizeof(rec));
}

/* repeater wake-up burst (OpenGD77 DMR_STATE_REPEATER_WAKE_1 / 2): the
 * BS_Dwn_Act CSBK (last block, CSBKO 0x38) with our ID, data type CSBK.
 * Target address FFFFFF (all base stations) as the AT-D878 sends it
 * (SDR capture 2026-11-14, b8 000000 ffffff <id>); OpenGD77 sends 000000. */
static void handleWake(void)
{
    if(wakeState == 1)
    {
        uint8_t lc[12] = {0xB8, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF,
                          (uint8_t) (wakeId >> 16), (uint8_t) (wakeId >> 8),
                          (uint8_t) wakeId, 0x00, 0x00};
        offSeq(0x02, 0x00, lc, sizeof(lc));
        audio_c6000Write(0x50, 0x30);
        audio_c6000Write(0x41, 0x80);
        wakeState = 2;
        trEvent(11, 1, (uint8_t) tsSeen, 0);
    }
    else if(wakeState == 2)
    {
        audio_c6000Write(0x41, 0x00);
        wakeState = 3;
    }
}

static void handleTs(void)
{
    if(dmrMode == DMR_MODE_RPT) tcUpdate();
    if((wakeState == 1) || (wakeState == 2))
    {
        handleWake();
        return;
    }
    if(txState != 0)
    {
        handleTsTx();
        return;
    }
    if(profile == 3)
    {
        /* official simplex slot commands (timeslot task 0x08051FE4) */
        uint32_t lat = DWT->CYCCNT - c6000_tsCyc;
        bool ours = refOk ? ((((tsSeen - tsRef) & 1u) == 0) != (phase != 0))
                          : (exact && ((tsSeen & 1u) == 0));
        uint8_t cmd;
        bool dc = dcdm && !exact;
        if(slot != ST_IDLE) cmd = ours ? 0x50 : (dc ? 0x48 : dmoOther);
        else                cmd = (ours && !dc) ? 0x40 : 0x48;
        /* repeater: receive, layer 2 access success (OpenGD77 RMO). DCDM:
         * the official writes 0x41 = 48 at every idle slot (emulated); here
         * the DMO commands, which receive (2026-11-13: no audio with 48 at
         * every slot), with the parity of our receive timeslot (burstOurs
         * drops the bursts of the other one before voiceNoFlag) */
        if(dmrMode == DMR_MODE_RPT) cmd = 0x50;
        /* official (0x0805208A .. 0x08052484): 0x52 read first; colour code
         * of the last burst != ours for 8 slots in a row -> receiver restart
         * 0x080545AC with the sync fail bit, instead of the slot command
         * (idle without signal: every 8 slots). Emulated 2026-11-12. */
        bool rst = false;
        if(exact && !c6000_isrOn && (ccMode != 0))
        {
            uint8_t c52 = audio_c6000Read(0x52);
            if((c52 & 0xF0) != (uint8_t) (colourCode << 4))
            {
                if(++ccMis >= 8)
                {
                    ccMis = 0;
                    rst   = true;
                }
            }
            else
            {
                ccMis = 0;
            }
        }
        if(rst && (ccMode == 2))
        {
            rst = false;
            info.ccRst++;
            trEvent(6, (uint8_t) info.ccRst, (uint8_t) tsSeen, 0);
            fullReq = true;                 /* done by the poll loop */
        }
        if(rst)
        {
            audio_c6000Write(0x40, 0x03);
            audio_c6000Write(0x41, 0x20);   /* sync fail: acquire again */
            audio_c6000Write(0x41, 0x00);
            audio_c6000Write(0x40, 0x43);
            audio_c6000Write(0x41, 0x40);
            audio_c6000Write(0x83, 0xFF);
            cmd = 0x40;
            info.ccRst++;
            trEvent(5, (uint8_t) info.ccRst, (uint8_t) tsSeen, 0);
        }
        /* thread mode only: else the interrupt / TIM5 write it */
        else if(!c6000_isrOn) audio_c6000Write(0x41, cmd);
        uint16_t us = cycToUs(lat);
        {
            uint16_t l10 = (uint16_t) (us / 10u);
            uint8_t rec[6] = {cmd, (uint8_t) ours, (uint8_t) tsSeen, (uint8_t) (tsSeen >> 8),
                              (uint8_t) l10, (uint8_t) (l10 >> 8)};
            trPush('T', rec, sizeof(rec));
            lastCmd41 = cmd;
        }
        latSum += us;
        latN++;
        if(latN >= 64)
        {
            info.latAvgUs = (uint16_t) (latSum / latN);
            latSum = 0;
            latN   = 0;
        }
        if(us > info.latMaxUs) info.latMaxUs = us;
        info.isrCmd    = (c6000_isrOn != 0);
        info.isrWrites = c6000_isrWrites;
        info.isrBusy   = c6000_isrBusy;
        info.isrMaxUs  = cycToUs(c6000_isrCycMax);
        info.lastUs    = cycToUs(c6000_isrCycLast);
        info.delayUs   = delays[delayIdx];
        uint8_t r52 = audio_c6000Read(0x52);
        info.tsInts++;
        info.ts = (r52 >> 2) & 0x01;
        return;
    }

    /* the slot command first, as close to the interrupt as possible */
    if(slotMode == 0) audio_c6000Write(0x41, rxCmd);

    uint8_t r52 = audio_c6000Read(0x52);
    info.tsInts++;
    info.ts = (r52 >> 2) & 0x01;

    /* simplex (DMO): OpenGD77 receives one slot out of two, the other one
     * giving random data. Here the phase depends on the order in which the
     * polled interrupts are seen and a shifted phase listened to the empty
     * slot (2026-11-12: 14 bursts in a whole call): both slots are received
     * by default, the CRC and the call state reject the rest. Key 1 on the
     * test screen brings the alternation back. */
    if(dmo && (slotMode == 1))
    {
        if(slot == ST_RX_1)
        {
            audio_c6000Write(0x41, 0x00);
            slot = ST_RX_2;
        }
        else if(slot == ST_RX_2)
        {
            audio_c6000Write(0x41, rxCmd);
            slot = ST_RX_1;
        }
    }
}

void dmrrx_setCc(uint8_t cc)
{
    colourCode   = cc & 0x0F;
    info.localCc = colourCode;
    if(running) audio_c6000Write(0x1F, reg1F());
}

uint8_t dmrrx_cc(void)
{
    return colourCode;
}

void dmrrx_nextSlotMode(void)
{
    if(profile == 3)
    {
        isrCmd = !isrCmd;                   /* DMO: interrupt / thread writes */
        if(running) syncIsr();
        info.isrCmd = (c6000_isrOn != 0);
        return;
    }
    slotMode = (uint8_t) ((slotMode + 1) % 3);
    if(running) audio_c6000Write(0x41, rxCmd);
}

void dmrrx_nextCfg(uint8_t which)
{
    static const uint8_t v10[] = {0x6C, 0x6E, 0x4F};
    if((profile == 3) && (which == 4))
    {
        dmoOther = (dmoOther == 0x00) ? 0x40 : 0x00;
        info.rxCmd = dmoOther;
        if(running) syncIsr();
        return;
    }
    if((profile == 3) && (which != 5)) return;      /* fixed official values */
    if(which == 0) cfg40 = (cfg40 == 0xC3) ? 0x43 : 0xC3;
    if(which == 1)
    {
        int k = 0;
        while((k < 3) && (v10[k] != cfg10)) k++;
        cfg10 = v10[(k + 1) % 3];
    }
    if(which == 2) cfg06 = (cfg06 == 0x21) ? 0x20 : 0x21;
    if(which == 5)
    {
        vspiRx = !vspiRx;
        info.vspi = vspiRx;
        return;
    }
    if(which == 4)
    {
        rxCmd = (rxCmd == 0x48) ? 0x50 : (rxCmd == 0x50) ? 0x40 : 0x48;
        info.rxCmd = rxCmd;
        return;
    }
    if(which == 3)
    {
        static const uint8_t v01[] = {0xF0, 0xB0, 0xF8, 0xB8, 0xBA, 0x70};
        int k = 0;
        while((k < 6) && (v01[k] != cfg01)) k++;
        cfg01 = v01[(k + 1) % 6];
        info.cfg01 = cfg01;
        if(running) audio_c6000Write(0x01, cfg01);
        return;
    }
    info.cfg10 = cfg10;
    info.cfg40 = cfg40;
    info.cfg06 = cfg06;
    if(running)
    {
        audio_c6000Write(0x10, cfg10);
        c6000_write06(cfg06, (uint8_t) ~0x02);        /* keep the OpenMusic bit */
        rxRestart();
    }
}

void dmrrx_testTone(void)
{
    toneReq = true;
}

void dmrrx_toggleGd77(void)
{
    profile = (uint8_t) ((profile + 1) % 4);
    gd77 = (profile == 1);
    info.gd77 = gd77;
    info.profile = profile;
    restartReq = true;
}

uint8_t dmrrx_profile(void)
{
    return profile;
}

uint8_t dmrrx_slotMode(void)
{
    return slotMode;
}

void dmrrx_flipPhase(void)
{
    phase ^= 1;
    info.phase = phase;
    if(running) syncIsr();
}

void dmrrx_toggleAux54(void)
{
    aux54 = !aux54;
    info.aux54 = aux54;
}

void dmrrx_toggleVspi(void)
{
    vspiRx = !vspiRx;
    info.vspi = vspiRx;
}

void dmrrx_toggle06(void)
{
    /* key 4 (DMO): foreign colour code action, 0 none / 1 official / 2 full */
    ccMode = (uint8_t) ((ccMode + 1) % 3);
    info.ccMode = ccMode;
    ccMis = 0;
}

void dmrrx_nextSync(void)
{
    dmoSync = (dmoSync == 0xC0) ? 0xF0 : (dmoSync == 0xF0) ? 0x30 : 0xC0;
    info.sync5f = dmoSync;
    restartReq = true;
}

void dmrrx_toggleDcdm(void)
{
    /* key 9: official exact sequence on / off (the DCDM branch with it off) */
    exact = !exact;
    info.dcdm = !exact;
    restartReq = true;
}

void dmrrx_nextPd9(void)
{
    pd9Mode = (uint8_t) ((pd9Mode + 1) % 3);
    info.pd9 = pd9Mode;
    pd9Req = true;                          /* applied by the rtx thread */
}

void dmrrx_nextAtProfile(void)
{
    static const uint8_t list[7] = {0x31, 0x30, 0x21, 0x11, 0x00, 0x01, 0x02};
    int k = 0;
    while((k < 7) && (list[k] != atProf)) k++;
    atProf = list[(k + 1) % 7];
    info.atProf = atProf;
    atReq = true;                           /* applied by the rtx thread */
}

void dmrrx_nextPins(void)
{
    pinsMode = (uint8_t) ((pinsMode + 1) % 6);
    info.pins = pinsMode;
    pinsReq = true;                         /* applied by the rtx thread */
}

void dmrrx_dumpRegs(void)
{
    dumpReq = true;                         /* done by the rtx thread */
}

bool dmrrx_txStart(uint32_t ownId, uint32_t dst, bool priv)
{
    if(ownId == 0)
    {
        info.txErr = 1;
        return false;
    }
    if(!running || (profile != 3) || (txState != 0))
    {
        info.txErr = 2;
        return false;
    }
    /* end the playback of the last call while the chip still receives */
    aHalt = true;
    bool playing = aPlay;
    long long tw = getTick();
    while(aPlay && ((getTick() - tw) < 120)) sleepFor(0, 2);
    tw = getTick() - tw;
    {
        uint8_t r06 = c6000_read06();
        /* OpenMusic off, the vocoder interface of the DMR setup (V_SPI) */
        c6000_write06(cfg06, 0xFF);
        /* playback open at the PTT, ms waited, 0x06 found, playback still open */
        trEvent(10, playing ? 1 : 0, (uint8_t) ((tw > 255) ? 255 : tw), r06);
    }
    /* repeater: timecode read at the last edge, timecode and edge offset of
     * the last burst received (TX slot check against a simulated repeater) */
    rptPrep = false;
    if(dmrMode == DMR_MODE_RPT)
        trEvent(12, (uint8_t) tcode, lastSysTc, lastSysOms);

    /* receiver idle */
    slot = ST_IDLE;
    callTrack(false);
    refOk = false;
    info.inCall = false;
    c6000_isrOn = 0;

    /* official PTT sequence (0x0805FE78, 0x0805F7E0): own ID (init,
     * 0x0804EDCE), transmitter on, destination, codec for the microphone */
    audio_c6000Write(0x14, (uint8_t) ownId);
    audio_c6000Write(0x15, (uint8_t) (ownId >> 8));
    audio_c6000Write(0x16, (uint8_t) (ownId >> 16));
    /* active timing (ours) in DMO and DCDM (the DCDM TX heard by the
     * AT-D878 was sent so, 2026-11-13; the slot parity of the station heard
     * is kept by txPar); passive (the repeater's) on a repeater, OpenGD77 RMO */
    bool passive = (dmrMode == DMR_MODE_RPT);
    if(dcdmMode()) dcdmTxSetup();
    audio_c6000Write(0x40, passive ? 0xC3 : 0xE3);
    audio_c6000Write(0x61, (uint8_t) dst);
    audio_c6000Write(0x62, (uint8_t) (dst >> 8));
    audio_c6000Write(0x63, (uint8_t) (dst >> 16));
    audio_c6000Write(0xE0, 0xC1);
    audio_c6000Write(0xE3, 0x52);
    audio_c6000Write(0xE5, 0x1A);
    audio_c6000Write(0xC2, 0x00);
    c6000_e2Mic = 0x0C;                     /* microphone preamplifier (parrot test) */
    audio_c6000Write(0xE2, 0x0E);
    {
        int g = -3 + state.settings.mic_gain;
        if(g < -12) g = -12;
        if(g >  36) g =  36;
        audio_c6000InputGain((int8_t) g);
    }
    audio_c6000Write(0x25, 0x0E);
    audio_c6000Write(0x26, 0xFE);
    audio_c6000Write(0x35, 0x0E);
    audio_c6000Write(0x3F, 0x04);
    /*
     * Register notes (OpenGD77 docs, G4EML): 0x01 bits 5-4 = 11 two-point
     * modulation, bit 1 = IQ balance TEST (0xBA of the emulated PTT sets it;
     * OpenRTX DMR 0xF0, FM 0xB0); 0x21 bit 1 clears the vocoder encoding
     * buffer, 0x22 bit 7 starts the vocoder encode (OpenGD77 TX start: 0x21 =
     * A2, 0x22 = 86 with 0x40 = E3). 2026-11-12 SDR capture: keyed carrier
     * with no deviation at all (0xBA, no encode start); F0 / B0 give the
     * 4FSK (outer deviation ~2 kHz), decoded by an AT-D878 with the ID, the
     * TG and the audio. Encode start kept as OpenGD77.
     */
    audio_c6000Write(0x01, 0xF0);
    audio_c6000Write(0x21, 0x02);           /* clear the vocoder encoding buffer */
    audio_c6000Write(0x22, 0x86);           /* start vocoder encode, I2S mode */
    audio_c6000Write(0x83, 0xFF);

    /* full LC as the official builder 0x08062084: FLCO 0 group / 3 private,
     * FID 0, service options 0, destination and source MSB first */
    txLc[0] = priv ? 0x03 : 0x00;
    txLc[1] = 0x00;
    txLc[2] = 0x00;
    txLc[3] = (uint8_t) (dst >> 16);
    txLc[4] = (uint8_t) (dst >> 8);
    txLc[5] = (uint8_t) dst;
    txLc[6] = (uint8_t) (ownId >> 16);
    txLc[7] = (uint8_t) (ownId >> 8);
    txLc[8] = (uint8_t) ownId;
    txSlotN = 0;
    txTerm  = false;

    txHead = txTail = 0;
    txStopN  = 0;
    txLastW  = 0;
    txT0     = getTick();
    txLastTs = txT0;
    txTs0    = tsEdges;
    txEdge0  = c6000_txEdges;
    info.txEdges  = 0;
    info.txBursts = 0;
    info.txEnc    = 0;
    info.txUnder  = 0;
    info.txErr    = 0;
    info.txId     = ownId;
    info.txDst    = dst;
    txState       = 1;
    info.txState  = 1;
    txOn          = true;                   /* the audio thread encodes */
    aHalt         = false;
    info.waking   = false;

    trEvent(8, 1, (uint8_t) dst, (uint8_t) ownId);
    return true;
}

void dmrrx_txStop(void)
{
    txOn = false;
    if((txState == 1) || (txState == 2))
    {
        txStopN      = 0;
        txState      = 3;
        info.txState = 3;
    }
}

bool dmrrx_txDone(void)
{
    return txState == 4;
}

void dmrrx_setMode(uint8_t mode, uint8_t rxTs, uint8_t txTs)
{
    rxTsSel = (rxTs == 2) ? 2 : 1;
    txTsSel = (txTs == 2) ? 2 : 1;
    if(mode > DMR_MODE_RPT) mode = DMR_MODE_DMO;
    if(mode == dmrMode) return;
    dmrMode   = mode;
    info.mode = mode;
    tcode     = -1;
    tcLock    = 0;
    dcOk      = false;
    if(running) restartReq = true;          /* the setup of the new mode */
}

bool dmrrx_rptLocked(void)
{
    /* a repeater gone quiet leaves the chip timing running and the CACH
     * timecode frozen: the lock then swings 4 / 5 and stayed "locked", the
     * PTT skipping the wake-up. Locked only with a burst within 500 ms. */
    return (dmrMode == DMR_MODE_RPT) && (tcLock >= 4) && ((getTick() - rptBurstT) < 500);
}

void dmrrx_wakeArm(uint32_t ownId)
{
    slot = ST_IDLE;
    callTrack(false);
    info.inCall = false;
    c6000_isrOn = 0;
    syncIsr();
    wakeId = ownId;
    audio_c6000Write(0x14, (uint8_t) ownId);
    audio_c6000Write(0x15, (uint8_t) (ownId >> 8));
    audio_c6000Write(0x16, (uint8_t) (ownId >> 16));
    audio_c6000Write(0x40, 0xE3);           /* TX and RX, active timing */
    audio_c6000Write(0x01, 0xF0);
    audio_c6000Write(0x83, 0xFF);
    info.waking = true;
    wakeState = 1;
}

bool dmrrx_wakeSent(void)
{
    return wakeState == 3;
}

/* receive again on the repeater output, timecode from scratch (OpenGD77
 * DMR_STATE_REPEATER_WAKE_2 / 3): after the wake-up burst, after our
 * transmission and when the receiver is stuck (see handleSys) */
static void rptRxRestart(void)
{
    audio_c6000Write(0x40, 0x43);           /* receiver, passive timing (see offChannel) */
    audio_c6000Write(0x41, 0x20);
    audio_c6000Write(0x41, 0x00);
    audio_c6000Write(0x41, 0x20);
    audio_c6000Write(0x41, 0x50);
    audio_c6000Write(0x83, 0xFF);
    tcode   = -1;
    tcLock  = 0;
    tcDis   = 0;
    tsSeen  = tsEdges;
    sysSeen = sysEdges;
    tcTs    = tsSeen;
}

void dmrrx_wakeListen(void)
{
    wakeState = 0;
    audio_c6000Write(0x40, 0x43);           /* receiver, passive timing (see offChannel) */
    audio_c6000Write(0x41, 0x20);
    audio_c6000Write(0x41, 0x00);
    audio_c6000Write(0x41, 0x20);
    audio_c6000Write(0x41, 0x50);
    audio_c6000Write(0x83, 0xFF);
    tcode   = -1;
    tcLock  = 0;
    tcDis   = 0;
    tsSeen  = tsEdges;
    sysSeen = sysEdges;
    tcTs    = tsSeen;
}

void dmrrx_wakeCancel(void)
{
    wakeState   = 0;
    info.waking = false;
}

void dmrrx_rptTxPrep(void)
{
    if(dmrMode != DMR_MODE_RPT) return;
    trEvent(13, (uint8_t) tcode, (uint8_t) tcLock, lastSysOms);
    rptPrep = true;
    /*
     * The receiver started again with the transmitter enabled in passive
     * timing (0x40 = C3), as after the wake-up: the transmit slot timing is
     * only right on a freshly acquired repeater timing (simulated repeater,
     * 2026-11-14 18:29: right after a wake-up our bursts came at +2..+7 ms
     * of TS1; on a receiver running for a while at +12..+30 ms, often in
     * TS2). The caller waits for the timecode lock (dmrrx_rptLocked).
     */
    audio_c6000Write(0x40, 0xC3);
    audio_c6000Write(0x41, 0x20);
    audio_c6000Write(0x41, 0x00);
    audio_c6000Write(0x41, 0x20);
    audio_c6000Write(0x41, 0x50);
    audio_c6000Write(0x83, 0xFF);
    tcode   = -1;
    tcLock  = 0;
    tcDis   = 0;
    tsSeen  = tsEdges;
    sysSeen = sysEdges;
    tcTs    = tsSeen;
}

void dmrrx_rptTxPrepCancel(void)
{
    rptPrep = false;
    if(dmrMode != DMR_MODE_RPT) return;
    audio_c6000Write(0x40, 0x43);           /* receiver only, as offChannel */
}

void dmrrx_wakeFailed(void)
{
    wakeState   = 0;
    info.waking = false;
    info.txErr  = 7;                        /* no repeater answered */
    trEvent(11, 0xFF, 0, 0);
}

void dmrrx_txRxBack(void)
{
    /* the radio is back in RX: receiver from scratch, microphone off */
    c6000_e2Mic  = 0x00;
    txState      = 0;
    info.txState = 0;
    slot = ST_IDLE;
    chipStart(true);
    tsSeen  = tsEdges;
    sysSeen = sysEdges;
    /* repeater: the receiver started again as after the wake-up burst (the
     * full restart alone sometimes left it locked on nothing while the
     * repeater was on: an interrupt every slot with stale or random
     * registers, no call decoded for 20-35 s, trace 2026-11-14 18:06) */
    if(dmrMode == DMR_MODE_RPT) rptRxRestart();
    trEvent(9, 0xFE, 0, 0);
}

void dmrrx_stepDelay(int dir)
{
    if(profile != 3) return;
    if((dir < 0) && (delayIdx > 0)) delayIdx--;
    if((dir > 0) && (delayIdx < 6)) delayIdx++;
    isrCmd = true;
    info.delayUs = delays[delayIdx];
    if(running) syncIsr();
    info.isrCmd = (c6000_isrOn != 0);
}

/* setups under test (profiles 0..2, keys 3, 4, 0, 6, *) */
static void testStart(void)
{
    audio_c6000DmrMode();                   /* OpenRTX UV3x0 DMR setup */
    audio_c6000Write(0x01, cfg01);
    audio_c6000Write(0xE4, 0x27);           /* official DMR input gain, +9 dB */
    audio_c6000Write(0x10, cfg10);          /* DMR mode, official DM-1701 value */
    c6000_write06(cfg06, 0xFF);             /* vocoder under MCU control (SPI) */
    audio_c6000Write(0x1F, reg1F());    /* colour code */
    if(gd77)
    {
        for(size_t k = 0; k < sizeof(gd77Regs) / sizeof(gd77Regs[0]); k++)
            audio_c6000Write(gd77Regs[k][0], gd77Regs[k][1]);
    }
    if(profile == 2)
    {
        audio_c6000Write(0x5F, 0xF0);       /* detect MS, BS and both direct mode syncs */
        audio_c6000Write(0x56, 0x04);       /* official value (OpenRTX / OpenGD77 0x00) */
    }
    audio_c6000Write(0x81, 0xFF);           /* all interrupts */
    audio_c6000Write(0x83, 0xFF);           /* clear pending flags */
    radio_rxBiasApply();
}

static void offSeq(uint8_t page, uint8_t reg, const uint8_t *data, uint32_t n)
{
    uint8_t buf[2 + 128];
    if(n > 128) n = 128;
    buf[0] = page;
    buf[1] = reg;
    memcpy(buf + 2, data, n);
    audio_c6000Seq(buf, n + 2);
}

/* official init 1 (0x0804EC88) as recorded */
static void offInit(void)
{
    static const uint8_t p4_00[6]  = {0xFF, 0xB0, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t p4_11[44] =
    {
        0x80, 0x0C, 0x22, 0x01, 0x00, 0x00, 0x33, 0xEF, 0x00, 0xFF, 0xFF,
        0xFF, 0xF0, 0xF0, 0x10, 0x00, 0x00, 0x06, 0x3B, 0xF8, 0x0E, 0xFD,
        0x40, 0xFF, 0x00, 0x0B, 0x00, 0x00, 0x00, 0x06, 0x0B, 0x00, 0x17,
        0x02, 0xFF, 0xE0, 0x14, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    static const uint8_t p1_10[32] =
    {
        0x69, 0x69, 0x96, 0x96, 0x96, 0x99, 0x99, 0x99, 0xA5, 0xA5, 0xAA,
        0xAA, 0xCC, 0xCC, 0x00, 0xF0, 0x01, 0xFF, 0x01, 0x0F, 0x00, 0x00,
        0x00, 0x00, 0x0D, 0x70, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    static const uint8_t p1_30[16] =
    {
        0x00, 0x00, 0x20, 0x3C, 0xFF, 0xFF, 0x3F, 0x50, 0x07, 0x60, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00
    };
    static const uint8_t p1_40[7] = {0x00, 0x01, 0x01, 0x02, 0x01, 0x1E, 0xF0};
    static const uint8_t p1_50[5] = {0x00, 0x08, 0xEB, 0x78, 0x67};
    uint8_t p3_00[128];
    memset(p3_00, 0x7F, sizeof(p3_00));

    audio_c6000Write(0x0A, 0x80);           /* clock from the crystal, PLL */
    audio_c6000Write(0x0B, 0x28);
    audio_c6000Write(0x0C, 0x33);
    delayMs(250);
    audio_c6000Write(0x0A, 0x00);
    audio_c6000Write(0xB9, 0x05);
    audio_c6000Write(0xBA, 0x04);
    audio_c6000Write(0xBB, 0x02);
    audio_c6000Write(0xA1, 0x80);
    audio_c6000Write(0x10, 0xF3);
    audio_c6000Write(0x40, 0x43);
    audio_c6000Write(0x07, 0x0B);           /* IF */
    audio_c6000Write(0x08, 0xB8);
    audio_c6000Write(0x09, 0x00);
    c6000_write06(0x21, 0xFF);
    offSeq(0x04, 0x00, p4_00, sizeof(p4_00));  /* 0x00 = FF: every module reset */
    audio_c6000Write(0x01, 0xF8);
    delayMs(100);
    offSeq(0x04, 0x11, p4_11, sizeof(p4_11));
    audio_c6000Write(0x00, 0x2A);
    delayMs(10);
    c6000_write06(0x22, 0xFF);
    offSeq(0x03, 0x00, p3_00, sizeof(p3_00));
    c6000_write06(0x20, 0xFF);
    audio_c6000Write(0x14, 0x00);           /* local address (DMR ID) */
    audio_c6000Write(0x15, 0x00);
    audio_c6000Write(0x16, 0x00);
    offSeq(0x01, 0x10, p1_10, sizeof(p1_10));
    offSeq(0x01, 0x30, p1_30, sizeof(p1_30));
    offSeq(0x01, 0x40, p1_40, sizeof(p1_40));
    offSeq(0x01, 0x50, p1_50, sizeof(p1_50));
    audio_c6000WriteAux(0x52, 0x08);
    audio_c6000WriteAux(0x53, 0xEB);
    audio_c6000WriteAux(0x54, 0x78);
    audio_c6000WriteAux(0x45, 0x1E);
    audio_c6000WriteAux(0x37, 0x50);
    audio_c6000WriteAux(0x35, 0xFF);
    audio_c6000Write(0x39, 0x02);
    audio_c6000Write(0x3D, 0x0A);
    audio_c6000Write(0x83, 0xFF);
    audio_c6000Write(0x87, 0x00);
    audio_c6000Write(0x65, 0x0A);
    audio_c6000Write(0x1D, 0xFF);
    audio_c6000Write(0x1E, 0xF1);
    audio_c6000Write(0xE2, 0x06);
    audio_c6000Write(0xE4, 0x27);
    audio_c6000Write(0xE3, 0x52);
    audio_c6000Write(0xE5, 0x1A);
    audio_c6000Write(0xE1, 0x0F);
    audio_c6000Write(0xD1, 0xC4);
    audio_c6000Write(0x25, 0x0E);
    audio_c6000Write(0x26, 0xFD);
    audio_c6000Write(0x64, 0x00);
}

/* DCDM registers of the official channel select, for our TX (the RX keeps
 * the DMO setup, see offChannel); the receiver is set up again after it */
static void dcdmTxSetup(void)
{
    /* TDMA direct data sync of the TX timeslot (official channel select,
     * TS1; ETSI TS2 pattern as OpenGD77 TDMA2_sync_pattern) */
    static const uint8_t p1_04t1[6] = {0xF7, 0xFD, 0xD5, 0xDD, 0xFD, 0x55};
    static const uint8_t p1_04t2[6] = {0xD7, 0x55, 0x7F, 0x5F, 0xF7, 0xF5};
    audio_c6000Write(0x56, 0x04);
    audio_c6000Write(0x5C, (uint8_t) (cfgRead(0x5C) | 0x10));
    offSeq(0x01, 0x04, (txTsSel == 2) ? p1_04t2 : p1_04t1, 6);
}

/* official digital channel setup (0x0802BF4C), simplex, DCDM off */
static void offChannel(void)
{
    static const uint8_t p1_04[6] = {0xD5, 0xD7, 0xF7, 0x7F, 0xD7, 0x57};   /* MS data sync */
    /* official channel select per channel type (emulated 2026-11-13): a
     * repeater channel only differs by 0x10 = 4F (relay bit), DCDM by
     * 0x40 = C3, 0x41 = 48, 0x56 = 04, 0x5C bit 4, 0x5F = 30 (TDMA direct
     * syncs) and the page 1 sync pattern.
     * 2026-11-13 trace (DCDM setup while receiving): calls of the other
     * station at -50 dBm gave no system interrupt at all (the chip keeps the
     * slot timing of the previous call; the official restarts its receiver
     * every 8 idle slots), and after our TX every burst raised "send
     * rejected". DCDM therefore receives with the DMO setup (any timing,
     * MS and TDMA direct syncs: 0x5F = F0, the timeslot from the sync type,
     * burstOurs); the DCDM registers are set at the PTT (dcdmTxSetup). */
    audio_c6000Write(0x10, (dmrMode == DMR_MODE_RPT) ? 0x4F : 0x6B);
    audio_c6000Write(0x81, 0x19);
    audio_c6000Write(0x01, 0xF0);
    audio_c6000Write(0xE4, 0x27);
    audio_c6000Write(0xE5, 0x1A);
    audio_c6000Write(0x25, 0x0E);
    audio_c6000Write(0x26, 0xFD);
    audio_c6000WriteAux(0x54, 0x78);
    /* the official DCDM select writes 0x40 = C3 (transmitter enabled);
     * receiving here keeps 43 of the init, as DMO: 2026-11-12 a C3 left
     * while receiving gave "send rejected" at every busy slot and no data.
     * The PTT sets C3 / E3. */
    audio_c6000Write(0x1F, reg1F());
    audio_c6000WriteAux(0x24, 0x00);
    audio_c6000WriteAux(0x25, 0x00);
    audio_c6000WriteAux(0x26, 0x00);
    audio_c6000WriteAux(0x27, 0x00);
    audio_c6000Write(0x41, 0x40);
    audio_c6000Write(0x56, 0x00);
    audio_c6000Write(0x41, cfgRead(0x41) & 0xF0);
    audio_c6000Write(0x5C, cfgRead(0x5C) & (uint8_t) ~0x10);
    /* repeater / DCDM: the BS and TDMA direct syncs too (OpenGD77 F0: MS,
     * BS, TDMA1, TDMA2) */
    audio_c6000Write(0x5F, (dmrMode == DMR_MODE_DMO) ? 0xC0 : 0xF0);
    offSeq(0x01, 0x04, p1_04, sizeof(p1_04));
    audio_c6000Write(0x11, cfgRead(0x11) & (uint8_t) ~0x01);   /* digital channel */
    audio_c6000Write(0x81, 0x19);
    audio_c6000Write(0x85, 0x00);
    /* repeater: receiver reset as OpenGD77 init_digital_DMR_RX, which also
     * enables the transmitter (0x40 = C3); here 43 of the init, passive
     * timing too: in DCDM / DMO a C3 left while receiving gave "send
     * rejected" at every burst (and heals). The PTT sets C3. */
    if(dmrMode == DMR_MODE_RPT)
    {
        audio_c6000Write(0x41, 0x20);
        audio_c6000Write(0x41, 0x00);
        audio_c6000Write(0x41, 0x20);
        audio_c6000Write(0x41, 0x50);
    }
}

/* official DM-1701 simplex setup (0x0802C1FE, 0x0804F6C8, 0x0802C4F0) */
static void dmoStart(bool fresh)
{
    /* fresh HR_C6000 first, as the official on a digital channel; not at
     * a call end, where the OpenMusic playback of its tail is running */
    if(exact)
    {
        info.cfg10 = 0x6B;
        info.cfg40 = 0x43;
        info.cfg01 = 0xF0;
        info.cfg06 = 0x20;
        info.vspi  = vspiRx;
        info.atProf = atProf;
        info.aux54  = 1;
        info.dcdm   = dcdmMode() ? 1 : 0;
        info.sync5f = (dmrMode == DMR_MODE_DMO) ? 0xC0 : 0xF0;
        inTrack = false;
        if(fresh) offInit();
        offChannel();
        radio_rxBiasApply();                /* frequency trim, as the official 0x47/0x48 */
        audio_c6000DacRestore();            /* codec + DAC for the OpenMusic playback */
        radio_dmrAtProfile(atProf);
        info.pd9 = pd9Mode;
        pd9Apply();
        pinsApply();
        return;
    }
    if(fresh) audio_c6000Reinit();
    info.rxCmd = dmoOther;
    info.cfg06 = cfg06;
    info.vspi  = vspiRx;
    info.delayUs = delays[delayIdx];
    info.atProf  = atProf;
    info.aux54   = aux54;
    inTrack      = false;
    audio_c6000WriteAux(0x54, 0x78);        /* official idle value */
    radio_dmrAtProfile(atProf);             /* AT1846S profile of the DMO test */
    info.pd9 = pd9Mode;
    pd9Apply();
    pinsApply();
    info.cfg10 = 0x6B;
    info.cfg40 = 0x43;
    info.cfg01 = 0xF0;
    audio_c6000DmrMode();                   /* = official DMR init, repeater 0x10 */
    audio_c6000Write(0x10, 0x6B);           /* direct mode: no relay, timeslot */
    audio_c6000Write(0x81, 0x19);           /* physical layer, data, late entry */
    audio_c6000Write(0x01, 0xF0);
    /* vocoder under MCU control (SPI), the OpenMusic bit of a running
     * playback kept */
    c6000_write06(cfg06, (uint8_t) ~0x02);
    audio_c6000Write(0x1F, reg1F());
    info.sync5f = dmoSync;
    info.dcdm   = dcdm;
    if(dcdm)
    {
        audio_c6000Write(0x41, 0x48);
        audio_c6000Write(0x56, 0x04);
        audio_c6000Write(0x5C, (uint8_t) ((cfgRead(0x5C) & 0xCF) | 0x10));
    }
    else
    {
        audio_c6000Write(0x41, 0x40);
        audio_c6000Write(0x56, 0x00);
        audio_c6000Write(0x5C, cfgRead(0x5C) & (uint8_t) ~0x10);
    }
    audio_c6000Write(0x5F, dmoSync);        /* sync patterns detected */
    /* the official init writes 0x40 = C3 (transmitter on) before its
     * receiver restart sets 43: never here. 2026-11-12: some starts left the
     * HR_C6000 asking to transmit ("send rejected" at every busy slot, no
     * data at all, then no system interrupt any more) */
    audio_c6000Write(0x40, 0x43);
    audio_c6000Write(0x83, 0xFF);
    audio_c6000Write(0x85, 0x00);           /* official: no send start sub-interrupts */
    radio_rxBiasApply();                    /* frequency trim lost by the re-init */
}

/* HR_C6000 (and AT1846S profile) from scratch to receiving */
static void chipStart(bool fresh)
{
    c6000_isrOn = 0;
    if(fresh)
    {
        /* a new HR_C6000 timing: DCDM slot parity and repeater timecode
         * from scratch */
        dcOk   = false;
        tcode  = -1;
        tcLock = 0;
        tcDis  = 0;
    }
    if((profile == 3) && exact)
    {
        dmoStart(fresh);
        refOk = false;
        aRun  = 0;
        slot  = ST_IDLE;
        syncIsr();
        return;
    }
    if(profile == 3) dmoStart(fresh);
    else             testStart();
    /* reset the DMR protocol and physical layer modules once set up, as the
     * official firmware and OpenGD77 (0x00 = 0x3F) */
    audio_c6000Write(0x00, 0x3F);
    rxRestart();
}

void dmrrx_start(uint8_t cc)
{
    (void) cc;                              /* the receiver keeps its own */
    memset(&info, 0, sizeof(info));
    info.mode = dmrMode;
    tcode  = -1;
    tcLock = 0;
    tcDis  = 0;
    dcOk   = false;
    wakeState = 0;
    info.localCc = colourCode;
    info.cfg10 = cfg10;
    info.cfg40 = cfg40;
    info.cfg06 = cfg06;
    info.cfg01 = cfg01;
    info.gd77  = gd77;
    info.profile = profile;
    info.rxCmd   = rxCmd;
    info.vspi    = vspiRx;
    memset(prevLc, 0, sizeof(prevLc));
    vspi_init();
    info.hw = true;
    qHead = qTail = 0;

    audio_holdInputGain = true;             /* the volume law keeps off 0xE4 */
    info.phase = phase;
    info.ccMode = ccMode;
    ccMis = 0;
    refOk = false;
    aRun  = 0;
    chipStart(true);

    tsSeen  = tsEdges;
    sysSeen = sysEdges;
    busySeen = c6000_isrBusy;
    latSum = latN = 0;
    c6000_isrCycMax = 0;
    irqStart();

    aStop = false;
    pthread_attr_t attr;
    struct sched_param param;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 7168);
    /* below the rtx thread: decoding (3 frames in ~4 ms per 60 ms) must
     * not delay the timeslot handling */
    param.sched_priority = THREAD_PRIO_NORMAL;
    pthread_attr_setschedparam(&attr, &param);
    aJoin = (pthread_create(&aThr, &attr, audioThread, NULL) == 0);

    running = true;
    syncIsr();
    info.isrCmd = (c6000_isrOn != 0);
    trStart();
    trEvent(1, exact ? 1 : 0, atProf, phase);
    dumpReq = true;                         /* registers right after the setup */
}

void dmrrx_kick(void)
{
    c6000irq_kick();
}

void dmrrx_stop(void)
{
    if(!running) return;
    running = false;
    c6000_isrOn = 0;
#ifdef PLATFORM_DM1701
    gpio_setMode(GPIOD, 9, INPUT);          /* PD9 as OpenRTX leaves it */
#endif
    pinsRestore();                          /* PA14 / PE13 as found */
    irqStop();
    audio_c6000Write(0x40, 0x00);           /* DMR TX and RX off */
    c6000_write06(0x20, 0xFF);              /* FM vocoder interface, as OpenRTX */
    audio_holdInputGain = false;            /* the FM setup restores 0xE4 */
    aStop = true;
    if(aJoin) pthread_join(aThr, NULL);
    aJoin = false;
    info.inCall = false;
}

/* --- automatic scan of the setup variants (key 5): 3 s each while the
 *     other radio transmits, the best one kept --- */

#define SCAN_N      6
#define SCAN_MS     3000
#define SCAN_SETTLE 500
static int8_t      scanIdx   = -1;
static bool        scanDone  = false;
static long long   scanT0    = 0;
static bool        scanBase  = false;
static uint32_t    bVoice, bData, bDeny, bZero;
static dmrScanResult_t scanRes[SCAN_N];

/* 2026-11-12: C0 + DCDM branch v11 d15 r0 (the "send rejected" flags
 * vanish), F0 DCDM v6, F0 dmo v4, C0 dmo v1 r35, 30 nothing (the AT-D878
 * sends MS syncs). Variants around the best one. */
/* 2026-11-12: received and decoded but silent, the SPI2 frames all zero
 * (z = voice). The official leaves 0x06 = 20 after its init (0x0804EDC0),
 * 21 only after an OpenMusic playback: vocoder frame source x 0x06. */
/* 2026-11-12 with the frequency trim: no more "send rejected", 0 Hz best
 * (v21 in 2.5 s), +-500 / +-1000 Hz worse. Slot command timing (TIM5 50 /
 * 100 / 200 / 400 us, thread p0 / p1): all v0-1 r57-89, "send rejected" back
 * in that whole power-on session, even with the settings of the good one ->
 * not the timing, something kept across the HR_C6000 resets. Now PA14 / PE13
 * (floating on OpenRTX, high on the official). */
typedef struct { uint8_t at, sync, dcdm, aux, isr, v2, r06, ex, ph; int16_t off; uint8_t di, pn, r1f, live; } scanCombo_t;
static const scanCombo_t scanTab[6] =
{
    /* 2026-11-12 USB trace: the HR_C6000 follows the superframe but gives
     * data ~2/s at -83 dBm, CC read 0/8 -> demodulation. Official AT1846S
     * digital RX (emulated 0x08064634): 0x30 = 6026 (ours 4026) and 0x05 =
     * 8643 at 434 MHz (ours 8763, never written). Thread, p0. */
    /* live (no restart, the lock is kept): colour code register 0x1F and
     * slot parity; scored on "received data" */
    {0x31, 0xC0, 0, 1, 0, 1, 0x20, 1, 0, 0, 0, 0, 0x10, 1}, /* CC1 p0 (now) */
    {0x31, 0xC0, 0, 1, 0, 1, 0x20, 1, 1, 0, 0, 0, 0x10, 1}, /* CC1 p1       */
    {0x31, 0xC0, 0, 1, 0, 1, 0x20, 1, 0, 0, 0, 0, 0x00, 1}, /* CC0 p0       */
    {0x31, 0xC0, 0, 1, 0, 1, 0x20, 1, 1, 0, 0, 0, 0x00, 1}, /* CC0 p1       */
    {0x31, 0xC0, 0, 1, 0, 1, 0x20, 1, 0, 0, 0, 0, 0x01, 1}, /* low nibble   */
    {0x31, 0xC0, 0, 1, 0, 1, 0x20, 1, 0, 0, 0, 0, 0x11, 1}, /* both nibbles */
};

static void comboSet(int i, uint8_t *prof, uint8_t *c40, uint8_t *cmd, uint8_t *slots)
{
    *prof  = 3;
    *c40   = scanTab[i].sync;
    *cmd   = scanTab[i].at;
    *slots = scanTab[i].dcdm;
}

static void comboApply(int i)
{
    uint8_t prof, c40, cmd, slots;
    if(scanTab[i].live && running && (profile == 3))
    {
        phase      = scanTab[i].ph;
        info.phase = phase;
        r1fOvr     = scanTab[i].r1f;
        audio_c6000Write(0x1F, r1fOvr);
        syncIsr();
        trEvent(7, r1fOvr, phase, (uint8_t) i);
        scanT0   = getTick();
        scanBase = false;
        return;
    }
    comboSet(i, &prof, &c40, &cmd, &slots);
    profile  = prof;
    gd77     = (profile == 1);
    if(profile == 3)
    {
        dmoOther = 0x40;
        aux54    = (scanTab[i].aux != 0);
        isrCmd   = (scanTab[i].isr != 0);
        vspiRx   = (scanTab[i].v2 != 0);
        cfg06    = scanTab[i].r06;
        exact    = (scanTab[i].ex != 0);
        phase    = scanTab[i].ph;
        dmrrx_setOffset(scanTab[i].off);
        pd9Mode  = 1;
        dmoSync  = c40;
        dcdm     = (slots != 0);
        delayIdx = scanTab[i].di;
        pinsMode = scanTab[i].pn;
        atProf   = cmd;
        radio_dmrAtProfile(atProf);         /* rtx thread: at once */
    }
    else
    {
        cfg40    = c40;
        rxCmd    = cmd;
        slotMode = slots;
    }
    /* full restart (DMR modules reset) for every variant: "every" with 0x50
     * and TX enabled left the HR_C6000 asking to transmit, denied at every
     * slot and receiving nothing, through all the following variants
     * (2026-11-12, all at v0 r90) */
    dmrrx_stop();
    dmrrx_start(0);
    scanT0   = getTick();
    scanBase = false;
}

/* settings that gave audio on 2026-11-12 */
static void defaultsApply(void)
{
    r1fOvr   = 0xFF;
    profile  = 3;
    gd77     = false;
    dmoOther = 0x40;
    isrCmd   = false;
    delayIdx = 4;
    pinsMode = 0;
    aux54    = true;
    pd9Mode  = 1;
    dmoSync  = 0xC0;
    dcdm     = true;
    atProf   = 0x31;
    vspiRx   = true;
    cfg06    = 0x21;
    exact    = true;
    phase    = 0;
    dmrrx_setOffset(0);
    radio_dmrAtProfile(atProf);
    cfg40    = 0xC3;
    rxCmd    = 0x48;
    slotMode = 2;
    dmrrx_stop();
    dmrrx_start(0);
}

static void scanStep(long long now)
{
    if(scanIdx < 0) return;
    if(!scanBase && ((now - scanT0) >= SCAN_SETTLE))
    {
        bVoice = info.voice; bData = info.rxData; bDeny = info.flag[7];
        bZero  = info.zeroBursts;
        scanBase = true;
    }
    if((now - scanT0) < SCAN_MS) return;

    dmrScanResult_t *r = &scanRes[scanIdx];
    comboSet(scanIdx, &r->profile, &r->cfg40, &r->rxCmd, &r->slotMode);
    r->delayUs = scanTab[scanIdx].isr ? 500 : 0;
    r->atProf  = r->rxCmd;
    r->aux54   = scanTab[scanIdx].aux;
    r->cfg06   = scanTab[scanIdx].r06;
    r->vspi    = scanTab[scanIdx].v2;
    r->slotMode = (uint8_t) ((scanTab[scanIdx].ex ? 2 : 0) | scanTab[scanIdx].ph);
    r->delayUs  = scanTab[scanIdx].isr ? delays[scanTab[scanIdx].di] : 0xFFFF;
    r->pins     = scanTab[scanIdx].pn;
    r->r1f      = scanTab[scanIdx].r1f;
    r->zero    = (uint16_t) (info.zeroBursts - bZero);
    r->voice = (uint16_t) (info.voice - bVoice);
    r->data  = (uint16_t) (info.rxData - bData);
    r->deny  = (uint16_t) (info.flag[7] - bDeny);

    scanIdx++;
    if(scanIdx >= SCAN_N)
    {
        int best = 0;
        for(int k = 1; k < SCAN_N; k++)
        {
            int vk = (int) scanRes[k].data + (int) scanRes[k].voice;
            int vb = (int) scanRes[best].data + (int) scanRes[best].voice;
            if(vk > vb) best = k;
        }
        scanIdx  = -1;
        scanDone = true;
        if((scanRes[best].voice == 0) && (scanRes[best].data == 0)) defaultsApply();
        else                         comboApply(best);
        return;
    }
    comboApply(scanIdx);
}

void dmrrx_scanStart(void)
{
    scanReq = true;
}

void dmrrx_scanClear(void)
{
    if(scanIdx < 0) scanDone = false;
}

dmrScanInfo_t dmrrx_scanInfo(void)
{
    dmrScanInfo_t s;
    s.running = (scanIdx >= 0);
    s.done    = scanDone;
    s.idx     = (scanIdx >= 0) ? (uint8_t) scanIdx : 0;
    s.n       = SCAN_N;
    memcpy(s.res, scanRes, sizeof(scanRes));
    return s;
}

void dmrrx_poll(uint32_t ms)
{
    if(restartReq && running)
    {
        restartReq = false;
        dmrrx_stop();
        dmrrx_start(0);
    }
    if(scanReq && running)
    {
        scanReq  = false;
        scanDone = false;
        memset(scanRes, 0, sizeof(scanRes));
        scanIdx  = 0;
        comboApply(0);
    }
    if(atReq)
    {
        atReq = false;
        radio_dmrAtProfile(atProf);
    }
    if(pinsReq)
    {
        pinsReq = false;
        pinsApply();
    }
    if(pd9Req)
    {
        pd9Req = false;
        pd9Apply();
    }
    scanStep(getTick());
    if(dumpReq && !trHost) dumpReq = false;     /* nobody reads it */
    if(dumpReq && running && (trFree() > 100))
    {
        dumpReq = false;
        trDump();
    }
    else if(!bootSent && running && (trFree() > 120))
    {
        trBoot();                           /* power-on values, once */
    }
    {
        static long long lastI = 0;
        long long t = getTick();
        if((t - lastI) >= 1000)
        {
            lastI = t;
            rssi_t rs = radio_getRssi();
            uint16_t v = (uint16_t) info.voice, d = (uint16_t) info.rxData;
            uint16_t r = (uint16_t) info.flag[7], c = (uint16_t) info.crcErr;
            uint8_t rec[11] = {(uint8_t) v, (uint8_t) (v >> 8), (uint8_t) d, (uint8_t) (d >> 8),
                               (uint8_t) r, (uint8_t) (r >> 8), (uint8_t) c, (uint8_t) (c >> 8),
                               (uint8_t) ((info.fecBad > 255) ? 255 : info.fecBad),
                               (uint8_t) (int8_t) ((rs < -127) ? -127 : rs),
                               (uint8_t) ((trDrop > 255) ? 255 : trDrop)};
            trPush('I', rec, sizeof(rec));

            /* read self-test every 10 s: single reads against bursts of
             * registers of known value (2026-11-13: single reads wrong at
             * 70 ns clock high time) */
            static uint8_t zCnt = 0;
            if(trHost && (txState == 0) && ((zCnt++ % 10) == 0))
            {
                static const uint8_t zr[8] = {0x01, 0x10, 0x1F, 0xE0, 0x81, 0x25, 0x26, 0x52};
                uint8_t z[9], zb[9];
                z[0] = 0; zb[0] = 1;
                for(int k = 0; k < 8; k++)
                {
                    z[1 + k]  = audio_c6000Read(zr[k]);
                    zb[1 + k] = cfgRead(zr[k]);
                }
                trPush('Z', z, sizeof(z));
                trPush('Z', zb, sizeof(zb));
            }

            if((txState != 0) && trHost)
            {
                /* TX summary: frames encoded, without frame, mic level,
                 * bursts, then the codec registers the microphone needs */
                uint16_t en = (uint16_t) info.txEnc, un = (uint16_t) info.txUnder;
                uint16_t rm = info.txRms, bu = (uint16_t) info.txBursts;
                uint8_t x[11] = {(uint8_t) en, (uint8_t) (en >> 8), (uint8_t) un, (uint8_t) (un >> 8),
                                 (uint8_t) rm, (uint8_t) (rm >> 8), (uint8_t) bu, (uint8_t) (bu >> 8),
                                 cfgRead(0x06), cfgRead(0xE0), cfgRead(0xE2)};
                trPush('X', x, sizeof(x));
                uint16_t ir = (uint16_t) c6000i2s_rate();
                uint8_t y[11] = {cfgRead(0xE4), cfgRead(0xE3), cfgRead(0xE5),
                                 cfgRead(0xC2), cfgRead(0x21), cfgRead(0x22),
                                 cfgRead(0x25), cfgRead(0x26), cfgRead(0x01),
                                 (uint8_t) ir, (uint8_t) (ir >> 8)};
                trPush('Y', y, sizeof(y));
            }
        }
    }

    long long end = getTick() + ms;
    do
    {
        long long now = getTick();
        bool did = false;
        crumb(CR_DMR, 1);

        /* edge seen, or the line still low (a flag left set) every 5 ms */
        bool sysLow = (GPIOC->IDR & (1u << 1)) == 0;
        if((sysSeen != sysEdges) || (sysLow && ((now - lastLevel) >= 5)))
        {
            /* timeslot count of the event: latched by the interrupt, or the
             * current one when only the level is seen */
            sysFromEdge = (sysSeen != sysEdges);
            sysTs     = sysFromEdge ? c6000_tsAtSys : tsEdges;
            sysSeen   = sysEdges;
            lastLevel = now;
            crumb(CR_DMR, 2);
            handleSys();
            did = true;
        }
        if(tsSeen != tsEdges)
        {
            tsSeen   = tsEdges;
            lastTsAt = now;
            crumb(CR_DMR, 3);
            handleTs();
            did = true;
        }
        if(info.inCall && ((now - lastVoice) > 360))
        {
            info.inCall = false;            /* no burst for 6 superframe slots */
            if(profile != 3) rxRestart();   /* DMO: 24 slots, below */
        }
        else if((slot != ST_IDLE) && ((now - lastBurst) > 1440))
        {
            /* 24 slots without burst, as the official 0x08052880 */
            if((profile == 3) && !exact) callEndReq = true;
            else                         rxRestart();
        }
        /* the official ignores "send rejected"; here a full restart after 20
         * of them (2026-11-12: the only thing that got the chip out of its
         * "send rejected" state, with a signal present) */
        /* transmission watchdogs: no timeslot interrupt (the chip does not
         * transmit), 180 s time-out, an ending that never completes */
        if((txState == 1) && ((now - txT0) > 300) && (tsEdges == txTs0))
        {
            txOn = false;
            info.txErr   = 3;
            txState      = 4;
            info.txState = 4;
            trEvent(9, 0xFF, 3, 0);
        }
        if((txState == 2) && ((now - txT0) > 180000))
        {
            info.txErr = 4;
            txOn       = false;
            txStopN    = 0;
            txState    = 3;
            info.txState = 3;
        }
        if((txState == 3) && ((now - txLastTs) > 300))
        {
            txState      = 4;
            info.txState = 4;
        }
        if((profile == 3) && (txState == 0) && (denyRun >= 20) && ((now - lastHeal) > 3000))
        {
            denyRun  = 0;
            lastHeal = now;
            info.heals++;
            trEvent(4, (uint8_t) info.heals, 0, 0);
            dumpReq = true;                 /* registers of the bad state */
            callEndReq = false;
            slot = ST_IDLE;
            chipStart(true);
            tsSeen  = tsEdges;
            sysSeen = sysEdges;
            info.inCall = false;
            did = true;
        }
        if(fullReq && (txState != 0)) fullReq = false;
        if(fullReq)
        {
            fullReq  = false;
            lastHeal = now;
            callEndReq = false;
            slot = ST_IDLE;
            chipStart(true);
            tsSeen  = tsEdges;
            sysSeen = sysEdges;
            info.inCall = false;
            did = true;
        }
        if(callEndReq)
        {
            callEndReq = false;
            chipStart(false);
            tsSeen  = tsEdges;
            sysSeen = sysEdges;
            info.inCall = false;
            did = true;
        }
        if(!did)
        {
            /* timeslot interrupts every 30 ms: block on them, unless they
             * stopped (then poll, the wait has no timeout) */
            crumb(CR_DMR, 4);
            if((now - lastTsAt) < 100) c6000irq_wait(tsSeen, sysSeen);
            else                       sleepFor(0, 1);
            crumb(CR_DMR, 5);
        }
    }
    while(getTick() < end);
}

#else /* no HR_C6000: emulator */

static dmrRxInfo_t info;
static uint8_t     colourCode = 1;

void dmrrx_setCc(uint8_t cc)
{
    colourCode   = cc & 0x0F;
    info.localCc = colourCode;
}

uint8_t dmrrx_cc(void)
{
    return colourCode;
}

static uint8_t slotMode = 1;

void dmrrx_nextSlotMode(void)
{
    slotMode = (uint8_t) ((slotMode + 1) % 3);
}

void dmrrx_nextCfg(uint8_t which)
{
    (void) which;
}

void dmrrx_testTone(void)
{
}

void dmrrx_toggleGd77(void)
{
}

void dmrrx_flipPhase(void)
{
}

void dmrrx_stepDelay(int dir)
{
    (void) dir;
}

void dmrrx_nextPins(void)
{
}

void dmrrx_dumpRegs(void)
{
}

bool dmrrx_txStart(uint32_t ownId, uint32_t dst, bool priv)
{
    (void) ownId; (void) dst; (void) priv;
    return false;
}

void dmrrx_txStop(void)
{
}

bool dmrrx_txDone(void)
{
    return true;
}

void dmrrx_txRxBack(void)
{
}

static uint8_t emuMode = 0;

void dmrrx_setMode(uint8_t mode, uint8_t rxTs, uint8_t txTs)
{
    (void) rxTs;
    (void) txTs;
    emuMode   = (mode > 3) ? 0 : mode;
    info.mode = emuMode;
}

bool dmrrx_rptLocked(void)
{
    return false;
}

void dmrrx_wakeArm(uint32_t ownId)
{
    (void) ownId;
}

bool dmrrx_wakeSent(void)
{
    return true;
}

void dmrrx_wakeListen(void)
{
}

void dmrrx_wakeFailed(void)
{
    info.txErr = 7;
}

void dmrrx_wakeCancel(void)
{
}

void dmrrx_nextAtProfile(void)
{
}

void dmrrx_rptTxPrep(void)
{
}

void dmrrx_rptTxPrepCancel(void)
{
}


void dmrrx_toggleAux54(void)
{
}

void dmrrx_nextPd9(void)
{
}

void dmrrx_nextSync(void)
{
}

void dmrrx_toggleVspi(void)
{
}

void dmrrx_toggle06(void)
{
}

void dmrrx_toggleDcdm(void)
{
}

uint8_t dmrrx_profile(void)
{
    return 0;
}

uint8_t dmrrx_slotMode(void)
{
    return slotMode;
}

void dmrrx_start(uint8_t cc)
{
    (void) cc;
    memset(&info, 0, sizeof(info));
}

void dmrrx_stop(void)
{
}

void dmrrx_kick(void)
{
}

void dmrrx_scanStart(void)
{
}

void dmrrx_scanClear(void)
{
}

dmrScanInfo_t dmrrx_scanInfo(void)
{
    dmrScanInfo_t s;
    memset(&s, 0, sizeof(s));
    s.n = 18;
    return s;
}

void dmrrx_poll(uint32_t ms)
{
    sleepFor(0, ms);
}

#endif

static volatile int32_t rxOffset = 0;

void dmrrx_setOffset(int32_t hz)
{
    if(hz >  5000) hz =  5000;
    if(hz < -5000) hz = -5000;
    rxOffset = hz;
}

int32_t dmrrx_offset(void)
{
    return rxOffset;
}

dmrRxInfo_t dmrrx_info(void)
{
    return info;
}

void dmrrx_brief(dmrBrief_t *b)
{
    b->srcId   = info.srcId;
    b->dstId   = info.dstId;
    b->txDst   = info.txDst;
    b->flco    = info.flco;
    b->rxPct   = info.rxPct;
    b->txState = info.txState;
    b->txErr   = info.txErr;
    b->txRms   = info.txRms;
    b->inCall  = info.inCall;
    b->hw      = info.hw;
    b->mode    = info.mode;
    b->rpt     = (info.mode != 3) ? 0 : info.waking ? 3 : (info.tcLock >= 4) ? 2 : 1;
}

bool dmrrx_inCall(void)
{
    return info.inCall;
}

void dmrrx_resetStats(void)
{
    dmrRxInfo_t keep = info;
    memset(&info, 0, sizeof(info));
    info.hw      = keep.hw;
    info.localCc = dmrrx_cc();
    info.cfg10   = keep.cfg10;
    info.cfg40   = keep.cfg40;
    info.cfg06   = keep.cfg06;
    info.cfg01   = keep.cfg01;
    info.vspi    = keep.vspi;
    info.gd77    = keep.gd77;
    info.profile = keep.profile;
    info.rxCmd   = keep.rxCmd;
    info.phase   = keep.phase;
    info.atProf  = keep.atProf;
    info.aux54   = keep.aux54;
    info.pd9     = keep.pd9;
    info.sync5f  = keep.sync5f;
    info.dcdm    = keep.dcdm;
}
