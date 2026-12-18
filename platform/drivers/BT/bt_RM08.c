/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Bluetooth module of the Radtel RM-08: Bluetooth audio and BLE in one part,
 * driven by text commands on USART1 (PA9 / PA10, 115200 baud).
 *
 * What the stock firmware V0.15 does with it (read in its code, 2026-12-18):
 *  - supply PB9 high, PA3 high, PC9 low, then a wait before the first command;
 *  - commands "AT+<name>[=value]\r\n", one at a time, answered by a line "OK"
 *    or "ER..."; the module also sends lines of its own, starting with '+';
 *  - roles: BLE=SLAVE with BT=RECEIVER (a phone comes to the radio: the
 *    "Bluetooth Data" mode of the stock menu), or BLE=MASTER with BT=EMITTER
 *    (the radio goes to a headset and to a BLE key: "Bluetooth Audio");
 *  - headset: PAIRCLR, SCANATCN=0, SCAN, then one line "+BTDEV:" per device
 *    found (address at 8, 12 characters; name at 21), CONN=<address>, DISCN;
 *  - lines "BT_CONN" / "BT_DISCN" (audio link), "BLEPTT_CONN" /
 *    "BLEPTT_DISCN" (BLE key), "BLE_SLAVE" / "BLE_MASTER", "BT_RECEIVER" /
 *    "BT_EMITTER", "SCAN_START" / "SCAN_STOP", after a prefix of 4
 *    characters; "+VERSION:" answers GMR;
 *  - with the audio link up: PE9 high and the speaker amplifier off (the
 *    audio goes to the module), MICGAIN= and DACGAIN= sent; PC9 high while
 *    the receiver is heard; PC8 low = the key of the headset (PC7: a second
 *    key);
 *  - what a BLE central writes comes out on the serial port as it is, and
 *    back: the link of the application (btlink_RD55.h) rides on it.
 * Not known before a first try on the radio: the name and the BLE service of
 * the module, and whether a command is taken while a BLE central is
 * connected. The last line received is kept for the menu (rm08bt_info).
 */

#include "drivers/SSTV/sstv_image_RD55.h"
#include "protocols/DECODERS/sstv_tx.h"
#include "peripherals/gpio.h"
#include "hwconfig.h"
#include "at32f403a.h"
#include "bt_RD55.h"
#include "btlink_RD55.h"
#include "core/state.h"
#include "interfaces/delays.h"
#include "protocols/DECODERS/dec_mem.h"
#include "protocols/DECODERS/declog.h"
#include "rtx/sarsat_rx.h"
#include "drivers/baseband/si4732_RM08.h"
#include <malloc.h>

uint16_t rm08_adc(uint8_t channel);        /* platform.c */

#define USART_SR_RXNE        (1u << 5)
#define USART_SR_TXE         (1u << 7)
#define USART_SR_ERRORS      0x0Fu          /* PE, FE, NE, ORE */
#define USART_CR1_RE         (1u << 2)
#define USART_CR1_TE         (1u << 3)
#define USART_CR1_RXNEIE     (1u << 5)
#define USART_CR1_UE         (1u << 13)

#define BT_BAUD 115200u          /* serial speed of the module (stock: 0x0800A440) */
#define RING    1024u           /* power of two, as on the RD-55 (224 KB of RAM now;
                                 * 128 lost blocks of a picture upload) */

static volatile uint32_t probeBaud = 0;
static volatile bool     linkOn    = false;
static uint8_t           ring[RING];
static volatile uint16_t ringIn    = 0;         /* written by the interrupt */
static uint16_t          ringOut   = 0;
static volatile uint16_t ringLost  = 0;         /* bytes that found it full */

/* Transmission through a ring emptied by the interrupt: at 9600 baud a frame
 * of the link takes up to 175 ms, the device thread must not wait for it */
#define TXRING 512u
#define USART_CR1_TXEIE      (1u << 7)
#define USART_SR_FE          (1u << 1)
#define USART_SR_TC          (1u << 6)
static uint32_t          curBaud  = BT_BAUD;    /* speed of the port */
static volatile uint32_t wantBaud = 0;          /* asked by the application */
static volatile uint16_t feCount  = 0;          /* framing errors: wrong speed */
static uint32_t          feTick   = 0;
static uint32_t          offTick  = 0;          /* when the module lost its supply */
static uint8_t           txRing[TXRING];
static volatile uint16_t txIn  = 0;
static volatile uint16_t txOut = 0;

/* The vector table is C++: its entry is the mangled name (see gps_RD55.c) */
void USART1_IRQHandler(void) __asm__("_Z17USART1_IRQHandlerv");

/* module -> console (probe) or ring */
void __attribute__((used)) USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    if(sr & (USART_SR_RXNE | USART_SR_ERRORS))
    {
        uint8_t c = (uint8_t) USART1->DR;       /* clears the flags, errors included */
        if((sr & USART_SR_FE) && (feCount < 1000)) feCount++;
        if(!(sr & USART_SR_RXNE)) return;
        if(probeBaud != 0)
        {
            (void) c;                           /* RM-08: no console */
        }
        else
        {
            uint16_t nextIn = (uint16_t) ((ringIn + 1u) & (RING - 1u));
            if(nextIn != ringOut) { ring[ringIn] = c; ringIn = nextIn; }
            else ringLost++;
        }
    }
    if((sr & USART_SR_TXE) && (USART1->CR1 & USART_CR1_TXEIE))
    {
        if(txOut != txIn)
        {
            USART1->DR = txRing[txOut];
            txOut = (uint16_t) ((txOut + 1u) & (TXRING - 1u));
        }
        else USART1->CR1 &= ~USART_CR1_TXEIE;
    }
}

/* console -> module: called by the console interrupt (USART1.cpp, on UART4)
 * for every byte received; true when the byte was taken */
#ifdef RM08_BOOTLOG
/*
 * Bring-up of the module from the PC, without the keypad: ESC '!' then
 *   'P' '0' / '1'   supply of the module (PB9) off / on
 *   'B' '0'..'5'    probe off, 9600, 19200, 38400, 57600, 115200 baud
 *   'A' '0'..'2'    audio input PA2: analog, input with pull-up, input with
 *                   pull-down; then its level is measured and printed
 * The probe and the measure are done by rd55bt_task(), in its thread.
 */
static volatile int8_t probeReq = -1;
static volatile int8_t adcReq   = -1;
/* 'W' rr vvvv (hex): writes register rr of the radio chip in use; 'R' rr 0000:
 * reads it. Bit 31 = pending, bit 24 = write, bits 23:16 = register. */
volatile uint32_t rm08_pokeReq = 0;
/* 'D' '0': the decoder keeps and prints its samples (OpMode_Decoder.cpp) */
volatile uint8_t  rm08_dumpReq = 0;
/* 'T' '1' / '0': the load of the decoder printed every 5 s, or not */
volatile uint8_t  rm08_traceOn = 0;
static volatile uint8_t ramCheckReq = 0;
static volatile uint8_t memReq = 0;
static volatile int8_t  sstvBenchReq = -1;    /* ESC ! J m: SSTV TX workload, mode m */
volatile int8_t rm08_capChan = -1;          /* bench: console S */
/* bench: SI4732 (console H + 6 hex digits: mode in the top 4 bits, value in
 * the 20 others): 0 off, 1 FM, 2 AM, 3 LSB, 4 USB (value = kHz), 5 volume,
 * 6 BFO (signed Hz), 7 filter, 8 level, 9 tune only (kHz) */
static volatile uint32_t hfReq = 0;
static bool     hfWait = false;             /* an H waits for its answer */
static uint8_t  hfOp;
static uint32_t hfVal, hfKhz, hfSeq, hfRsq0, hfLimit;
static bool consoleCommand(char c)
{
    static uint8_t st = 0;
    static char    cmd = 0;
    switch(st)
    {
        case 0: if(c == 0x1B) { st = 1; return true; } return false;
        case 1: if(c == '!')  { st = 2; return true; } st = 0; return false;
        case 2:
            cmd = c;
            st  = ((c == 'W') || (c == 'R') || (c == 'H') || (c == 'K')) ? 10 : 3;
            return true;
        case 10: case 11: case 12: case 13: case 14: case 15:
        {
            static uint32_t acc;
            uint8_t v = (c >= '0' && c <= '9') ? (uint8_t) (c - '0')
                      : (c >= 'a' && c <= 'f') ? (uint8_t) (c - 'a' + 10)
                      : (c >= 'A' && c <= 'F') ? (uint8_t) (c - 'A' + 10) : 0;
            if(st == 10) acc = 0;
            acc = (acc << 4) | v;
            if(++st == 16)
            {
                st = 0;
                if(cmd == 'H') hfReq = 0x80000000u | (acc & 0x00FFFFFFu);
                else if(cmd == 'K')
                {
                    /* bench: K + port (0A..0E) + pin (hex) + 00 / 01 */
                    static GPIO_TypeDef *const P[5] = { GPIOA, GPIOB, GPIOC, GPIOD, GPIOE };
                    uint8_t port = (uint8_t) ((acc >> 16) & 0xFF), pin = (uint8_t) ((acc >> 8) & 0x0F);
                    if((port >= 0x0A) && (port <= 0x0E))
                    {
                        gpio_setMode(P[port - 0x0A], pin, OUTPUT);
                        if(acc & 1) gpio_setPin(P[port - 0x0A], pin);
                        else        gpio_clearPin(P[port - 0x0A], pin);
                    }
                }
                else rm08_pokeReq = 0x80000000u | ((cmd == 'W') ? 0x01000000u : 0u) | (acc & 0x00FFFFFFu);
            }
            return true;
        }
        default:
            st = 0;
            if((cmd == 'P') && (c == '0')) gpio_clearPin(GPIOB, 9);
            if((cmd == 'P') && (c == '1')) gpio_setPin(GPIOB, 9);
            if((cmd == 'B') && (c >= '0') && (c <= '5')) probeReq = (int8_t) (c - '0');
            if((cmd == 'A') && (c >= '0') && (c <= '4')) adcReq = (int8_t) (c - '0');
            if((cmd == 'D') && (rm08_dumpReq == 0)) rm08_dumpReq = 1;
            if(cmd == 'C') ramCheckReq = 1;
            if(cmd == 'M') memReq = 1;
            if((cmd == 'J') && (c >= '0') && (c <= '4')) sstvBenchReq = (int8_t) (c - '0');
            /* bench (2026-12-06), the radio microphone: G0 / G1 = PB8 low
             * (radio microphone selected) / high; S0 = the decoders capture
             * PA0 instead of PA2 (from the next start of a decoder), S- back */
            if((cmd == 'G') && (c == '0')) gpio_clearPin(GPIOB, 8);
            if((cmd == 'G') && (c == '1')) gpio_setPin(GPIOB, 8);
            /* G2 / G3: speaker amplifier on and unmuted / off (SI4732 bench) */
            if((cmd == 'G') && (c == '2')) { gpio_setPin(AUDIO_AMP_PWR); gpio_setPin(AUDIO_SPK_EN); gpio_clearPin(AUDIO_MUTE); }
            if((cmd == 'G') && (c == '3')) { gpio_clearPin(AUDIO_AMP_PWR); gpio_setPin(AUDIO_MUTE); }
            if((cmd == 'S') && (c >= '0') && (c <= '3'))
            {
                /* the capture under way switches at once (SQR3 is read at
                 * every conversion), and the next ones start on it */
                gpio_setMode(GPIOA, (uint8_t) (c - '0'), ANALOG);
                rm08_capChan = (int8_t) (c - '0');
                ADC2->SMPR2 |= 3u << (3 * (c - '0'));
                ADC2->SQR3   = (uint32_t) (c - '0');
            }
            if((cmd == 'S') && (c == '-')) { rm08_capChan = -1; ADC2->SQR3 = 2; }
            if(cmd == 'T') rm08_traceOn = ((c >= '1') && (c <= '9')) ? (uint8_t) (c - '0') : 0;   /* T2: trace, and no FSK analysis in ISM */
            return true;
    }
}
#endif

bool usart1_rxTap(char c)
{
    #ifdef RM08_BOOTLOG
    if(consoleCommand(c)) return true;
    #endif
    if(probeBaud == 0) return false;
    while((USART1->SR & USART_SR_TXE) == 0) ;
    USART1->DR = (uint8_t) c;
    return true;
}

uint32_t rd55bt_probeBaud(void)
{
    return probeBaud;
}

/*
 * PB9: "LB POWER ENABLE" in an open pin map (probed on the board),
 * whose firmware holds it high; the stock initialisation leaves it low. With
 * PB9 low the module was not seen by a BLE scan although Bluetooth was on in
 * the menu (2026-12-05): tried as the supply of the module, high while the
 * link or the probe is on.
 */
#define BT_PWR GPIOB, 9
#define BT_EN  GPIOA, 3         /* high with the supply (stock 0x0800A080) */
#define BT_KEY GPIOC, 8         /* low = key of the headset */

static void portOn(uint32_t baud)
{
    gpio_clearPin(AUDIO_BT_SEL2);
    gpio_setMode(BT_EN, OUTPUT);
    gpio_setPin(BT_EN);
    gpio_setMode(BT_KEY, INPUT_PULL_UP);
    gpio_setPin(BT_PWR);
    gpio_setMode(BT_RX, INPUT_PULL_UP);
    gpio_setMode(BT_TX, ALTERNATE);

    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    __DSB();

    // USART1 is on APB2, at half the core clock
    extern uint32_t SystemCoreClock;
    uint32_t clk = SystemCoreClock / 2u;
    USART1->CR1 = 0;
    USART1->BRR = (clk + baud / 2u) / baud;
    curBaud  = baud;
    wantBaud = 0;
    feCount  = 0;
    USART1->CR2 = 0;
    USART1->CR3 = 0;
    USART1->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART1_IRQn, 14);
    NVIC_ClearPendingIRQ(USART1_IRQn);
}

static void portOff(void)
{
    NVIC_DisableIRQ(USART1_IRQn);
    USART1->CR1 = 0;
    /* both lines released: a line held high would feed the module through
     * its input (seen on the RD-55) and the cut would not reset it */
    gpio_setMode(BT_TX, INPUT);
    gpio_setMode(BT_RX, INPUT);
    gpio_clearPin(BT_PWR);
    gpio_clearPin(BT_EN);
    gpio_clearPin(AUDIO_BT_SEL);
    gpio_clearPin(AUDIO_BT_SEL2);
    offTick = (uint32_t) getTick();
}

/* the speed of the port alone: the module keeps its supply */
static void setBaud(uint32_t baud)
{
    extern uint32_t SystemCoreClock;
    uint32_t clk = SystemCoreClock / 2u;
    uint32_t cr1 = USART1->CR1;
    USART1->CR1 = cr1 & ~USART_CR1_UE;
    USART1->BRR = (clk + baud / 2u) / baud;
    USART1->CR1 = cr1;
    curBaud = baud;
    feCount = 0;
    ringIn = 0;
    ringOut = 0;
}

/* the speed of this module is fixed: the application is told so */
bool rd55bt_speed(uint8_t sel, uint8_t *cur)
{
    (void) sel; (void) cur;
    return false;
}

bool rd55bt_on(void)
{
    return linkOn;
}

void rd55bt_write(const uint8_t *data, size_t len)
{
    if(!linkOn) return;
    for(size_t i = 0; i < len; i++)
    {
        uint16_t next = (uint16_t) ((txIn + 1u) & (TXRING - 1u));
        /* ring full: 1 ms is one byte gone at 9600 baud; given up after
         * half a second (the module is not taking anything) */
        for(uint16_t w = 0; (next == txOut) && (w < 500); w++) sleepFor(0u, 1u);
        if(next == txOut) return;
        txRing[txIn] = data[i];
        txIn = next;
        USART1->CR1 |= USART_CR1_TXEIE;
    }
}


/* ------------------------------------------------------------------------
 * Commands and lines of the module
 * --------------------------------------------------------------------- */
#include "bt_RM08.h"
#include <string.h>
#include <stdio.h>

#define ATQ     8               /* commands waiting */
#define ATLEN   24
#define AT_WAIT 1500u           /* ms for the answer of a command */

static char     atQ[ATQ][ATLEN];
static uint8_t  atHead = 0, atCount = 0;
static bool     atBusy = false;
static uint32_t atTick = 0;             /* command sent, or end of a wait */
static uint32_t atHold = 0;             /* nothing sent before this tick */
static bool     atHolding = false;
static char     atLine[64];
static uint8_t  atLineN = 0;
static char     btLast[28];             /* last line of the module */
static char     btVer[16];
static uint8_t  btFail = 0;             /* commands refused or unanswered */
static uint8_t  roleBle = 0xFF, roleBt = 0xFF;  /* 1 = slave, receiver */
static uint8_t  cfgMode = 0xFF;         /* roles last asked for */
static volatile bool btAudio = false, btKeyConn = false, btScan = false;
static bool     keyArmed = false;       /* PC8 seen high since the link came up */
static rm08bt_dev_t btDev[RM08BT_DEVS];
static volatile uint8_t btDevN = 0;
static volatile uint32_t scanAsked = 0;    /* tick of the search key */
static volatile bool     scanEver  = false;
/* headsets already connected once, the latest first; mac[0] == 0: free.
 * want: the one asked for, known once the module says the link is up */
static rm08bt_dev_t known[RM08BT_KNOWN];
static rm08bt_dev_t want;
static char         linkMac[13] = "";
static bool         knownRead = false;
static volatile bool knownDirty = false;    /* to be written, by the UI thread (rm08bt_store) */
int rm08_btKnownLoad(void *buf, size_t len);
int rm08_btKnownSave(const void *buf, size_t len);

/* The storage is read and written from the UI thread only: the list of the
 * screen and rm08bt_store(), called by the status bar. The lines of the
 * module come on another thread and only mark the list as changed. */
static void knownLoad(void)
{
    if(knownRead) return;
    knownRead = true;
    if(rm08_btKnownLoad(known, sizeof(known)) < 0) memset(known, 0, sizeof(known));
    for(uint8_t i = 0; i < RM08BT_KNOWN; i++)
    {
        /* twelve hexadecimal digits, or the entry is not one of ours */
        bool ok = true;
        for(uint8_t k = 0; k < 12; k++)
        {
            char c = known[i].mac[k];
            if(!(((c >= '0') && (c <= '9')) || ((c >= 'A') && (c <= 'F')) || ((c >= 'a') && (c <= 'f')))) ok = false;
        }
        if(!ok) memset(&known[i], 0, sizeof(known[i]));
        known[i].mac[12] = '\0';
        known[i].name[16] = '\0';
    }
}
static int knownFind(const char *mac)
{
    for(uint8_t i = 0; i < RM08BT_KNOWN; i++)
        if((known[i].mac[0] != '\0') && (memcmp(known[i].mac, mac, 12) == 0)) return i;
    return -1;
}
static void knownAdd(const rm08bt_dev_t *d)
{
    if(d->mac[0] == '\0') return;
    int at = knownFind(d->mac);
    if(at == 0) return;
    uint8_t from = (at > 0) ? (uint8_t) at : (uint8_t) (RM08BT_KNOWN - 1);
    for(uint8_t i = from; i > 0; i--) known[i] = known[i - 1];
    known[0] = *d;
    knownDirty = true;
}
static uint8_t  gainSent[2] = { 0xFF, 0xFF };
/* a BLE central is connected ("+IM_BLE_CONN"): what the radio sends goes to
 * it as data, no command is taken (seen from the PC, 2026-12-18) */
static volatile bool bleConn = false;
static bool     appAudio = false;       /* audio link said open by the application */

static void atPush(const char *cmd)
{
    if(atCount >= ATQ) return;
    uint8_t i = (uint8_t) ((atHead + atCount) % ATQ);
    strncpy(atQ[i], cmd, ATLEN - 1);
    atQ[i][ATLEN - 1] = '\0';
    atCount++;
}

static void atReset(uint32_t holdMs)
{
    atHead = 0; atCount = 0; atBusy = false; atLineN = 0;
    atHold = (uint32_t) getTick() + holdMs;
    atHolding = (holdMs != 0);
    roleBle = 0xFF; roleBt = 0xFF; cfgMode = 0xFF;
    btAudio = false; btKeyConn = false; btScan = false; keyArmed = false; bleConn = false; appAudio = false;
    gainSent[0] = 0xFF; gainSent[1] = 0xFF;
    btDevN = 0; btFail = 0;
    gainSent[0] = 0xFF; gainSent[1] = 0xFF;
    btLast[0] = '\0'; btVer[0] = '\0';
    gpio_clearPin(AUDIO_BT_SEL);
    gpio_clearPin(AUDIO_BT_SEL2);
}

/* the audio of the radio to the module (stock: BT_CONN, 0x0801752E) or back
 * to the speaker; the amplifier comes back with the next opening */
static void audioTo(bool bt)
{
    /* phone mode: the module carries no audio in its receiver role, with the
     * stock firmware either (measured 2026-12-18) */
    if(rm08_btMode(&state.settings) == 0) bt = false;
    btAudio  = bt;
    keyArmed = false;
    if(bt)
    {
        if(!rm08_btSpk(&state.settings)) gpio_clearPin(AUDIO_AMP_PWR);
        gpio_setPin(AUDIO_BT_SEL);
    }
    else
    {
        gpio_clearPin(AUDIO_BT_SEL);
        gpio_clearPin(AUDIO_BT_SEL2);
    }
}

static void atEvent(const char *l)
{
    const char *p;
    if(strstr(l, "IM_BLE_CONN"))       bleConn = true;
    else if(strstr(l, "IM_BLE_DISCN")) bleConn = false;
    else if(strstr(l, "BLEPTT_CONN"))  { btKeyConn = true; keyArmed = false; }
    else if(strstr(l, "BLEPTT_DISCN")) btKeyConn = false;
    /* "+IM_BT_CONNING" (the module calling its last headset back, seen
     * 2026-12-18) is not a link yet; "+IM_READY": the module has restarted */
    else if(strstr(l, "BT_CONNING"))   { }
    else if(strstr(l, "BT_CONN"))
    {
        audioTo(true);
        /* the headset asked for is now a known one */
        if(btAudio && (want.mac[0] != '\0'))
        {
            memcpy(linkMac, want.mac, sizeof(linkMac));
            knownAdd(&want);
            want.mac[0] = '\0';
        }
        else if(btAudio && (linkMac[0] == '\0') && (known[0].mac[0] != '\0'))
            memcpy(linkMac, known[0].mac, sizeof(linkMac));    /* called back by the module: its last one */
    }
    else if(strstr(l, "BT_DISCN"))     { audioTo(false); linkMac[0] = '\0'; }
    else if(strstr(l, "BLE_SLAVE"))    roleBle = 1;
    else if(strstr(l, "BLE_MASTER"))   roleBle = 0;
    else if(strstr(l, "BT_RECEIVER"))  roleBt = 1;
    else if(strstr(l, "BT_EMITTER"))   roleBt = 0;
    else if(strstr(l, "SCAN_START"))   btScan = true;
    else if(strstr(l, "SCAN_STOP"))    { btScan = false; scanAsked = 0; }
    else if(strstr(l, "IM_READY"))     { btScan = false; scanAsked = 0; audioTo(false); }
    else if((p = strstr(l, "+VERSION:")) != NULL)
    {
        /* the stock firmware shows 14 characters from the 28th of the line */
        const char *v = (strlen(p) > 28) ? p + 28 : p + 9;
        strncpy(btVer, v, sizeof(btVer) - 1);
        btVer[sizeof(btVer) - 1] = '\0';
    }
    else if((p = strstr(l, "+STATE:")) != NULL)
    {
        /* "+STATE: 2,0" on this module: the digits after the space */
        const char *d = p + 7;
        while(*d == ' ') d++;
        if((d[0] != '\0') && (d[1] == ',') && (d[2] != '\0'))
        {
            bool a = (d[0] >= '2');
            if((a != btAudio) && !appAudio) audioTo(a);
            btKeyConn = (d[2] >= '2');
        }
    }
    else if(((p = strstr(l, "+BTDEV:")) != NULL) && (strlen(p) >= 20))
    {
        uint8_t n = btDevN;
        for(uint8_t i = 0; i < n; i++)
            if(memcmp(btDev[i].mac, p + 8, 12) == 0) return;
        if(n >= RM08BT_DEVS) return;
        memcpy(btDev[n].mac, p + 8, 12);
        btDev[n].mac[12] = '\0';
        uint8_t k = 0;
        if(strlen(p) > 21)
            for(const char *q = p + 21; (*q != '\0') && (*q != ',') && (k < sizeof(btDev[n].name) - 1); q++)
                btDev[n].name[k++] = *q;
        btDev[n].name[k] = '\0';
        btDevN = (uint8_t) (n + 1);
    }
}

static void atEndLine(void)
{
    atLine[atLineN] = '\0';
    uint8_t n = atLineN;
    atLineN = 0;
    if(n < 2) return;
    if((atLine[0] == 'O') && (atLine[1] == 'K')) { atBusy = false; return; }
    if((atLine[0] == 'E') && (atLine[1] == 'R'))
    {
        atBusy = false;
        if(btFail < 255) btFail++;
        return;
    }
    if(strchr(atLine, '+') == NULL) return;
    strncpy(btLast, atLine, sizeof(btLast) - 1);
    btLast[sizeof(btLast) - 1] = '\0';
    atEvent(atLine);
}

/* every byte of the module: its text lines are taken out, the frames of the
 * application (binary) pass beside */
static void atByte(uint8_t c)
{
    if(c == '\n') { atEndLine(); return; }
    if(c == '\r') return;
    if((c < 0x20) || (c > 0x7E)) { atLineN = 0; return; }
    if(atLineN < sizeof(atLine) - 1) atLine[atLineN++] = (char) c;
}

static const uint8_t micGainTab[6] = { 0, 3, 6, 9, 12, 14 };    /* stock 0x0802FD9D */
static const uint8_t dacGainTab[5] = { 4, 7, 10, 13, 16 };      /* stock 0x0802FD98 */

static void atTask(uint32_t now)
{
    /* roles: at power-on and when the mode of the menu changes */
    uint8_t mode = rm08_btMode(&state.settings);
    if(atHolding)
    {
        if((int32_t) (now - atHold) < 0) return;
        atHolding = false;
        /* SLEEP=0 first: left to itself the module closes its serial input
         * when no BLE central is connected ("+IM_UARTRX_DI", seen from the
         * PC on 2026-12-18) and no command passes any more */
        if(cfgMode == 0xFF) { atPush("SLEEP=0"); atPush("GMR"); }
    }
    if((cfgMode != mode) && (atCount <= ATQ - 3))
    {
        /* 0: BLE slave + receiver (stock "Data"); 1: BLE master + emitter
         * (stock "Audio"); 2: BLE slave + emitter, the application and a
         * headset at once (not a stock combination: to be seen on the radio) */
        bool recv  = (mode == 0);
        bool slave = (mode != 1);
        cfgMode = mode;
        if(roleBt  != (recv ? 1 : 0))  atPush(recv ? "BT=RECEIVER" : "BT=EMITTER");
        if(roleBle != (slave ? 1 : 0)) atPush(slave ? "BLE=SLAVE" : "BLE=MASTER");
    }
    /* the phone application says when its audio link is open: the module
     * does not, as a receiver */
    {
        extern bool btlink_appAudio(void);
        bool a = btlink_appAudio();
        if(a != appAudio)
        {
            /* the received audio goes to the application as data (BTL_AUDIO):
             * the module carries none in its receiver role */
            extern void rm08_audTap(bool on);
            appAudio = a;
            rm08_audTap(a);
            if(a && !rm08_btSpk(&state.settings)) gpio_clearPin(AUDIO_AMP_PWR);
        }
        extern void rm08bt_rxLine(void);
        rm08bt_rxLine();
    }
    /* gains of the audio link: from the start (no command passes once a BLE
     * central is connected, seen 2026-12-18) and when they change */
    if(atCount <= ATQ - 2)
    {
        uint8_t m = rm08_btMic(&state.settings), v = rm08_btVol(&state.settings);
        char c[ATLEN];
        if(gainSent[0] != m)
        {
            snprintf(c, sizeof(c), "MICGAIN=%u", (unsigned) micGainTab[m]);
            atPush(c);
            gainSent[0] = m;
        }
        if(gainSent[1] != v)
        {
            snprintf(c, sizeof(c), "DACGAIN=%u", (unsigned) dacGainTab[v]);
            atPush(c);
            gainSent[1] = v;
        }
    }
    /* the key of the headset counts once seen released */
    if((btAudio || btKeyConn) && !keyArmed && (gpio_readPin(BT_KEY) != 0)) keyArmed = true;

    if(atBusy)
    {
        if((now - atTick) < AT_WAIT) return;
        atBusy = false;                         /* no answer: the next one */
        if(btFail < 255) btFail++;
    }
    if(atCount == 0) return;
    if(bleConn) return;                         /* commands wait for the central to leave */
    const char *c = atQ[atHead];
    atHead = (uint8_t) ((atHead + 1) % ATQ);
    atCount--;
    if(c[0] == '~')
    {
        /* a wait asked between two commands */
        atHold = now + 1000u;
        atHolding = true;
        return;
    }
    if(c[0] == '!')
    {
        /* bench: sent as it is ("+++", "ATO") */
        rd55bt_write((const uint8_t *) (c + 1), strlen(c + 1));
        if(c[1] != '+') rd55bt_write((const uint8_t *) "\r\n", 2);
    }
    else
    {
        rd55bt_write((const uint8_t *) "AT+", 3);
        rd55bt_write((const uint8_t *) c, strlen(c));
        rd55bt_write((const uint8_t *) "\r\n", 2);
    }
    atBusy = true;
    atTick = now;
}

bool rm08bt_audio(void)   { return btAudio; }
/* the key of the application when it says its voice follows: it comes as data
 * and goes out through the DAC of the MCU */
bool rm08bt_appVoice(void)
{
    extern bool btlink_appVoice(void);
    return btlink_appVoice();
}
/* the speaker amplifier is to stay off: audio link up, speaker not asked */
bool rm08bt_spkOff(void)  { return (btAudio || appAudio) && !rm08_btSpk(&state.settings); }
bool rm08bt_keyLink(void) { return btKeyConn; }
/* searching: said by the module, or asked less than five seconds ago (its
 * "+IM_SCAN_START" comes more than a second after the key) */
bool rm08bt_scanning(void)
{
    uint32_t t = scanAsked;
    if(t == 0) return false;
    uint32_t age = (uint32_t) getTick() - t;
    /* said by the module, for thirty seconds at most should its end be lost */
    if(btScan) return age < 30000u;
    return age < 5000u;
}
/* 0: no search since the radio started, 1: under way, 2: finished */
uint8_t rm08bt_scanState(void)
{
    if(rm08bt_scanning()) return 1;
    return scanEver ? 2 : 0;
}

/* the key of the headset (or of the BLE key), in the headset mode only, as
 * the stock firmware does (0x08009EDC) */
static volatile bool keyDriven = false;  /* PC8 held low by the radio: transmission */

/*
 * Transmission starting (on) or over: true when the voice is the one of the
 * Bluetooth audio link -- the key that started it is the one of the
 * application or of the headset, not the one of the radio microphone. The
 * line of the key is then held low by the radio for the whole transmission,
 * as the stock firmware does (0x08009E4C): the module passes the voice.
 */
bool rm08bt_txAudio(bool on)
{
    extern bool btlink_appPtt(void);
    if(!on)
    {
        if(keyDriven)
        {
            gpio_setPin(BT_KEY);
            gpio_setMode(BT_KEY, INPUT_PULL_UP);
            keyDriven = false;
            keyArmed  = false;          /* seen high again before it counts */
        }
        return false;
    }
    if(!linkOn || !btAudio) return false;
    bool key = keyArmed && (rm08_btMode(&state.settings) != 0) && (gpio_readPin(BT_KEY) == 0);
    /* any alternat takes the microphone of the headset while the link is up
     * (user, 2026-12-18: the key of the hand microphone, speaking in the
     * earpiece); the stock firmware does not transmit at all in this mode */
    (void) btlink_appPtt;
    if(!key)
    {
        gpio_clearPin(BT_KEY);
        gpio_setMode(BT_KEY, OUTPUT);
        gpio_clearPin(BT_KEY);
        keyDriven = true;
    }
    gpio_clearPin(AUDIO_BT_SEL2);       /* not listening */
    return true;
}

bool rm08bt_ptt(void)
{
    if(keyDriven) return false;
    if(!linkOn || !keyArmed) return false;
    if(rm08_btMode(&state.settings) == 0) return false;
    if(!btAudio && !btKeyConn) return false;
    return gpio_readPin(BT_KEY) == 0;
}

/* the receiver heard or not: told to the module (stock 0x0800A5B8) */
/* the squelch as the radio last gave it: the audio link may come up, and an
 * emission may end, while it is open (user, 2026-12-18: nothing heard in
 * the phone) */
static volatile bool rxOpen = false;
void rm08bt_rxLine(void)
{
    if(rxOpen && btAudio && !keyDriven) gpio_setPin(AUDIO_BT_SEL2);
    else                                gpio_clearPin(AUDIO_BT_SEL2);
}
void rm08bt_rxAudio(bool open)
{
    rxOpen = open;
    rm08bt_rxLine();
}

/* search of the headsets around: the list is filled by the lines +BTDEV: */
void rm08bt_search(void)
{
    if(!linkOn) return;
    btDevN = 0;
    knownLoad();
    scanAsked = (uint32_t) getTick() | 1u;
    scanEver  = true;
    if(btAudio) atPush("DISCN");        /* the module does not search while linked */
    /* the pairings stay (they went at each search until 2026-12-18: the
     * known headsets are kept now) */
    atPush("SCANATCN=0");
    atPush("~");
    atPush("SCAN");
}

void rm08bt_store(void)
{
    knownLoad();
    if(!knownDirty) return;
    knownDirty = false;
    (void) rm08_btKnownSave(known, sizeof(known));
}

void rm08bt_forget(void)
{
    if(!linkOn) return;
    if(btAudio) atPush("DISCN");
    atPush("PAIRCLR");
    knownLoad();
    memset(known, 0, sizeof(known));
    knownDirty = true;
}

/* the list of the screen: known ones, then the found ones not among them */
static const rm08bt_dev_t *listAt(uint8_t i, bool *isKnown)
{
    knownLoad();
    for(uint8_t k = 0; k < RM08BT_KNOWN; k++)
        if(known[k].mac[0] != '\0')
        {
            if(i == 0) { *isKnown = true; return &known[k]; }
            i--;
        }
    uint8_t n = btDevN;
    for(uint8_t k = 0; k < n; k++)
        if(knownFind(btDev[k].mac) < 0)
        {
            if(i == 0) { *isKnown = false; return &btDev[k]; }
            i--;
        }
    return NULL;
}
uint8_t rm08bt_listCount(void)
{
    bool kn;
    uint8_t n = 0;
    while((n < RM08BT_KNOWN + RM08BT_DEVS) && (listAt(n, &kn) != NULL)) n++;
    return n;
}
bool rm08bt_listGet(uint8_t i, const char **name, uint8_t *flags)
{
    bool kn = false;
    const rm08bt_dev_t *d = listAt(i, &kn);
    if(d == NULL) return false;
    *name  = (d->name[0] != '\0') ? d->name : d->mac;
    *flags = (uint8_t) ((kn ? RM08BT_L_KNOWN : 0) |
                        ((btAudio && (memcmp(linkMac, d->mac, 12) == 0)) ? RM08BT_L_LINK : 0));
    return true;
}
void rm08bt_listConnect(uint8_t i)
{
    bool kn = false;
    const rm08bt_dev_t *d = listAt(i, &kn);
    if(!linkOn || (d == NULL)) return;
    bool same = btAudio && (memcmp(linkMac, d->mac, 12) == 0);
    if(btAudio) atPush("DISCN");
    if(same) return;                    /* the linked one: disconnected only */
    want = *d;
    char c[ATLEN];
    snprintf(c, sizeof(c), "CONN=%s", d->mac);
    atPush(c);
}
void rm08bt_listDelete(uint8_t i)
{
    bool kn = false;
    const rm08bt_dev_t *d = listAt(i, &kn);
    if((d == NULL) || !kn) return;
    if(btAudio && (memcmp(linkMac, d->mac, 12) == 0)) atPush("DISCN");
    int at = knownFind(d->mac);
    if(at < 0) return;
    for(uint8_t k = (uint8_t) at; k + 1 < RM08BT_KNOWN; k++) known[k] = known[k + 1];
    memset(&known[RM08BT_KNOWN - 1], 0, sizeof(known[0]));
    knownDirty = true;
    /* the module only forgets all its pairings at once: done with the last */
    if(known[0].mac[0] == '\0') atPush("PAIRCLR");
}

uint8_t rm08bt_devCount(void) { return btDevN; }

const rm08bt_dev_t *rm08bt_dev(uint8_t i)
{
    return (i < btDevN) ? &btDev[i] : NULL;
}

void rm08bt_connect(uint8_t i)
{
    if(!linkOn || (i >= btDevN)) return;
    want = btDev[i];
    char c[ATLEN];
    snprintf(c, sizeof(c), "CONN=%s", btDev[i].mac);
    atPush(c);
}

/* for the menu: version, last line, commands refused */
void rm08bt_info(const char **ver, const char **last, uint8_t *fail)
{
    *ver = btVer; *last = btLast; *fail = btFail;
}

void rd55bt_probe(uint32_t baud);

void rd55bt_task(void)
{
    // The BT setting is permanent (Service -> BT, user 2026-11-20): a radio
    // saved with the link on comes back with it on, so the phone application
    // can reach the APRS messages at any time. (Before, the link started off
    // whatever was saved and cut itself after a transfer or 5 min idle.)
    static bool started = false;
    if(!started)
    {
        started = true;
        // the stored picture is checked now, not when the SSTV menu opens
        sstvimg_prime();
        // the SSB patch of the SI4732: read from the SPI flash, or copied
        // there from a personal image (si4732_RM08.c)
        si4732_patchBoot();
    }

    #ifdef RM08_BOOTLOG
    if(probeReq >= 0)
    {
        static const uint32_t bauds[6] = { 0, 9600, 19200, 38400, 57600, 115200 };
        rd55bt_probe(bauds[probeReq]);
        probeReq = -1;
    }
    #endif

    #ifdef RM08_BOOTLOG
    if(sstvBenchReq >= 0)
    {
        /* bench (ESC ! J m, 2026-12-07): the work of an SSTV transmission in
         * mode m, without the transmitter -- the stored picture made into
         * blocks of 75 ms (2400 samples at 32 kHz) as OpMode_FM does: one
         * fill, and one JPEG strip decoded ahead, per block. A block made
         * later than 75 ms is a line struck in the picture received. */
        uint8_t mode = (uint8_t) sstvBenchReq;
        sstvBenchReq = -1;
        size_t   mem = sizeof(sstv_tx_t) + SSTV_WORK_BYTES + SSTVIMG_MEM_TX;
        uint8_t *m   = (uint8_t *) malloc(mem);
        int16_t *buf = (int16_t *) malloc(2400 * sizeof(int16_t));
        if((m == NULL) || (buf == NULL))
            rm08_log("RM08 sstv bench: no memory");
        else
        {
            sstv_tx_t *t    = (sstv_tx_t *) m;
            uint8_t   *work = m + sizeof(sstv_tx_t);
            uint16_t   pw = SSTV_W, ph = SSTV_H;
            sstvtx_size(mode, &pw, &ph);
            sstvimg_begin(state.settings.callsign, state.settings.sstv_noband == 0,
                          work + SSTV_WORK_BYTES, SSTVIMG_MEM_TX, pw);
            sstvtx_begin(t, mode, 32000, 8000, sstvimg_row, work);
            t->pf = sstvimg_prefetchRow;
            uint32_t blocks = 0, over = 0, fillSum = 0;
            long fillMax = 0, pfMax = 0, pairMax = 0, pfLast = 0;
            long long t0 = getTick();
            for(;;)
            {
                long long a = getTick();
                int n = sstvtx_fill(t, buf, 2400);
                long f = (long) (getTick() - a);
                blocks++;
                fillSum += (uint32_t) f;
                if(f > fillMax) fillMax = f;
                if(f + pfLast > pairMax) pairMax = f + pfLast;
                if(f + pfLast > 75) over++;
                if(n < 2400) break;
                a = getTick();
                (void) sstvtx_prefetch(t);
                pfLast = (long) (getTick() - a);
                if(pfLast > pfMax) pfMax = pfLast;
            }
            rm08_log("RM08 sstv bench: mode %u %ux%u, %lu blocks in %ld ms", mode, pw, ph,
                      (unsigned long) blocks, (long) (getTick() - t0));
            rm08_log("RM08 sstv bench: fill max %ld mean %lu, prefetch max %ld, both %ld, over 75: %lu",
                      fillMax, (unsigned long) (fillSum / (blocks ? blocks : 1)), pfMax, pairMax,
                      (unsigned long) over);
        }
        free(buf);
        free(m);
    }
    if(memReq)
    {
        /* bench (ESC ! M 0): memory of the decoders and of the heap, to
         * check that a decoder stopped gives everything back (2026-12-06) */
        size_t u, pk; unsigned nb;
        memReq = 0;
        dec_mem_stats(&u, &pk, &nb);
        struct mallinfo mi = mallinfo();
        uint32_t total = declog_total();
        rm08_log("RM08 mem: arena %lu (peak %lu, %u blocks), heap used %lu free %lu top %lu",
                  (unsigned long) u, (unsigned long) pk, nb, (unsigned long) mi.uordblks,
                  (unsigned long) mi.fordblks, (unsigned long) mi.arena);
        rm08_log("RM08 cnt: log %u%s %lu, sarsat %lu", (unsigned) declog_kind(),
                  declog_active() ? "" : " (off)", (unsigned long) total,
                  (unsigned long) sarsat_getSeq());
    }
    if(ramCheckReq)
    {
        /* bench (ESC ! C 0): the code run from the RAM against its copy in
         * the flash -- a decoder misbehaving on the radio only (2026-12-06) */
        extern unsigned char _ramcode asm("_ramcode");
        extern unsigned char _eramcode asm("_eramcode");
        extern unsigned char _data asm("_data");
        extern unsigned char _etext asm("_etext");
        ramCheckReq = 0;
        const uint32_t *r = (const uint32_t *) &_ramcode;
        const uint32_t *e = (const uint32_t *) &_eramcode;
        const uint32_t *f = (const uint32_t *) (&_etext + (&_ramcode - &_data));
        uint32_t bad = 0, first = 0;
        for(; r < e; r++, f++)
            if(*r != *f) { if(bad++ == 0) first = (uint32_t) r; }
        rm08_log("RM08 ramcode %08lx-%08lx: %lu words differ, first at %08lx",
                  (unsigned long) &_ramcode, (unsigned long) &_eramcode,
                  (unsigned long) bad, (unsigned long) first);
        /* the overlay in the RAM area against its copy (overlay_RM08.h) */
        {
            extern uint32_t rm08_ovCheck(uint8_t *id, uint32_t *bytes);
            uint8_t  g = 0;
            uint32_t n = 0, d = rm08_ovCheck(&g, &n);
            rm08_log("RM08 overlay %u: %lu bytes, %lu words differ", g,
                      (unsigned long) n, (unsigned long) d);
        }
    }
    if(hfReq)
    {
        uint32_t r = hfReq;
        hfReq = 0;
        uint8_t  op = (uint8_t) ((r >> 20) & 0x0Fu);
        uint32_t v  = r & 0x000FFFFFu;
        /* through the SI4732 service, whose thread owns the chip: the
         * request in force with one field changed, then the first reading
         * made after it is applied (2026-12-06, the HF screen) */
        si4732_req_t q;
        si4732_getRequest(&q);
        if(op == 0) q.on = 0;
        else if(op <= 4)
        {
            if(!q.on) q.vol = 63;
            q.on = 1; q.mode = op; q.khz = v; q.bfo = 0;
        }
        else if(op == 5) q.vol = (uint8_t) v;
        else if(op == 6) q.bfo = (int16_t) (uint16_t) v;
        else if(op == 7) q.bw  = (uint8_t) v;
        else if(op == 8)
        {
            /* seek: 1 up, 0 down */
            bool fm = (q.mode == SI4732_FM);
            q.seekUp   = (v != 0);
            q.seekLo   = fm ? 87500u : 520u;
            q.seekHi   = fm ? 108000u : 30000u;
            q.seekStep = fm ? 100u : 5u;
            q.seekSeq++;
        }
        else if(op == 9) q.khz = v;
        si4732_stat_t st;
        si4732_getStatus(&st);
        hfRsq0  = st.rsqSeq;
        hfSeq   = si4732_request(&q);
        hfOp    = op;
        hfVal   = v;
        hfKhz   = q.khz;
        hfLimit = (uint32_t) getTick() + ((op == 8) ? 32000u : 4000u);
        hfWait  = true;
    }
    /* the answer of the last H: logged when the service has applied it, the
     * thread not held meanwhile (a wait here froze the screen, whose redraws
     * come from this thread, 2026-12-06) */
    if(hfWait)
    {
        si4732_stat_t st;
        si4732_getStatus(&st);
        bool done = (st.state == SI4732_ST_ERR) ||
                    ((hfOp == 0) && (st.state == SI4732_ST_OFF) && (st.done == hfSeq)) ||
                    ((st.done == hfSeq) && (st.rsqSeq != hfRsq0) && (st.state == SI4732_ST_ON));
        if(done || ((int32_t) ((uint32_t) getTick() - hfLimit) >= 0))
        {
            hfWait = false;
            static const char *const where[3] = { "absent", "SPI", "image" };
            uint8_t w = si4732_patchWhere();
            rm08_log("RM08 si4732 op %u val %lu: %s, st %u, mode %u, rssi %u dBuV, snr %u dB, off %d kHz%s, f %lu, patch %s",
                      (unsigned) hfOp, (unsigned long) hfVal,
                      ((st.state == SI4732_ST_ON) || ((hfOp == 0) && (st.state == SI4732_ST_OFF))) ? "ok" : "ECHEC",
                      (unsigned) st.state, (unsigned) st.mode, st.rssi, st.snr, (int) st.off,
                      st.valid ? " valid" : "", (unsigned long) ((hfOp == 8) ? st.seekKhz : hfKhz),
                      where[(w < 3) ? w : 0]);
        }
    }
    if(adcReq >= 0)
    {
        int8_t m = adcReq;
        adcReq = -1;
        /* A0..A2: PA2 analog / pull-up / pull-down; A3, A4: PA0 (VOX of
         * the stock firmware), PA1 (battery), to look for the receive audio
         * elsewhere (2026-12-06). dif = mean |x[n] - x[n-1]|: the hiss. */
        uint8_t ch = (m >= 3) ? (uint8_t) (m - 3) : 2;
        if(m < 3) gpio_setMode(GPIOA, 2, (m == 1) ? INPUT_PULL_UP : ((m == 2) ? INPUT_PULL_DOWN : ANALOG));
        else      gpio_setMode(GPIOA, ch, ANALOG);
        sleepFor(0u, 300u);
        uint32_t sum = 0, dif = 0;
        uint16_t mn = 4095, mx = 0, prev = 0;
        for(uint16_t i = 0; i < 2000; i++)
        {
            uint16_t v = rm08_adc(ch);
            sum += v;
            if(i > 0) dif += (v > prev) ? (uint32_t) (v - prev) : (uint32_t) (prev - v);
            prev = v;
            if(v < mn) mn = v;
            if(v > mx) mx = v;
        }
        rm08_log("RM08 PA%u mode %d: mean %lu min %u max %u dif %lu", (unsigned) ch, m,
                  (unsigned long) (sum / 2000u), mn, mx, (unsigned long) (dif / 1999u));
    }
    #endif

    // the probe has the port to itself
    bool want = (state.settings.bt_enabled != 0) && (probeBaud == 0);
    if(want != linkOn)
    {
        /* a module just switched off stays off for 1.5 s: a shorter cut
         * does not reset it, and it would keep the speed it was given */
        if(want && (((uint32_t) getTick() - offTick) < 1500u)) return;
        if(want)
        {
            ringIn = 0;
            ringOut = 0;
            txIn = 0;
            txOut = 0;
            portOn(BT_BAUD);
            atReset(1000u);
            linkOn = true;
            NVIC_EnableIRQ(USART1_IRQn);
        }
        else
        {
            linkOn = false;
            atReset(0);
            if(probeBaud == 0) portOff();
        }
    }
    if(!linkOn) return;

    uint32_t now = (uint32_t) getTick();

    // speed asked by the application: once its answer is gone
    if((wantBaud != 0) && (txIn == txOut) && (USART1->SR & USART_SR_TC))
    {
        setBaud(wantBaud);
        wantBaud = 0;
        feTick   = now;
    }
    (void) feTick;
    atTask(now);
    {
        extern const uint8_t *rm08_audTapTake(void);
        const uint8_t *b = rm08_audTapTake();
        if(b != NULL) { if(bleConn) { extern bool platform_getPttStatus(void); /* squelch closed or transmitting: nothing to hear */ if(rxOpen && !platform_getPttStatus()) btlink_audio(b, 163); } else { extern void rm08_audTap(bool on); rm08_audTap(false); } }
    }
    // what came in since the last time, in the order it came. Several passes
    // per tick: 64 bytes each 5 ms capped the picture upload at ~1.5 KB/s
    // (a 202-byte DATA frame took 16 ms just to cross the ring, 2026-11-24);
    // up to 6 x 64 = 384 B/tick stays ahead of the 115200 UART (~58 B/5 ms).
    uint16_t n = 0;
    for(int pass = 0; pass < 6; pass++)
    {
        uint8_t  buf[64];
        uint16_t k  = 0;
        uint16_t in = ringIn;
        while((ringOut != in) && (k < sizeof(buf)))
        {
            buf[k++] = ring[ringOut];
            ringOut  = (uint16_t) ((ringOut + 1u) & (RING - 1u));
        }
        if(k == 0) break;
        for(uint16_t i = 0; i < k; i++) atByte(buf[i]);
        btlink_rx(buf, k, now);
        n = (uint16_t) (n + k);
    }
    (void) btlink_takeDone();       /* permanent link: a stored picture no
                                     * longer switches it off, nor idleness */
    (void) n;

    /*
     * APRS messages for the phone application: the state of the report /
     * message machine is pushed on every change (the application missing
     * them queries it again on reconnection), and a received message
     * addressed to this radio goes out as it arrives.
     */
    btlink_pushAprs();
}

void rd55bt_probe(uint32_t baud)
{
    // off first, whatever comes next
    linkOn = false;
    NVIC_DisableIRQ(USART1_IRQn);
    probeBaud = 0;

    if(baud == 0)
    {
        portOff();
        return;
    }

    portOn(baud);
    probeBaud = baud;
    NVIC_EnableIRQ(USART1_IRQn);
}
