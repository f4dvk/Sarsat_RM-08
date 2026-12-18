/***************************************************************************
 *   Copyright (C) 2026 by Sarsat RM-08 contributors                       *
 *                                                                         *
 *   This program is free software; you can redistribute it and/or modify  *
 *   it under the terms of the GNU General Public License as published by  *
 *   the Free Software Foundation; either version 3 of the License, or     *
 *   (at your option) any later version.                                   *
 ***************************************************************************/

/*
 * SI4732 of the RM-08 (see si4732_RM08.h). Command set of the Si473x
 * programming guide (Silicon Labs AN332). What the family stock firmware
 * does, read from its code (2026-12-06):
 *   - I2C bit-banged on PB6 / PB7, address 0x11 (0x22 / 0x23);
 *   - entering the radio: PC4 (antenna relay) low, PA6 low 10 ms then high;
 *   - AM: POWER_UP 0x01 0x11 0x05; SSB: POWER_UP 0x01 0x31 0x05, 550 ms,
 *     the 15 832-byte patch sent 8 bytes at a time (CTS awaited before each
 *     line), SSB_MODE (0x0101) = 0x9010 | audio bandwidth, 0x3302 = 0,
 *     0x3103 = 0x7800; volume: 0x4001 = 0 (unmuted), 0x4000 = 63.
 * The SSB patch belongs to Silicon Labs: it is not in this repository nor
 * in the published firmware. It comes from the user's own stock firmware,
 * through the phone application or tools/rm08_ssb.py, and is kept in the
 * SPI flash (see "patch" below).
 */

#include "si4732_RM08.h"
#include <peripherals/gpio.h>
#include <interfaces/delays.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <pthread.h>
#include "core/crc.h"
#include "drivers/NVM/nvmem_RD55.h"
#include "hwconfig.h"
#include "pinmap.h"

void radio_rm08HfAudio(bool on);        /* radio_RM08.c */

#define SI_SCL      GPIOB, 6
#define SI_SDA      GPIOB, 7
#define SI_RESET    GPIOA, 6
/* AM / SSB input of the SI4732: the stock firmware sets both high for AM and
 * SSB, both low for FM (0x080106D0); after the radio, PA7 high, PC5 low */
#define SI_AMSEL_A  GPIOA, 7
#define SI_AMSEL_C  GPIOC, 5
#define SI_WR       0x22
#define SI_RD       0x23

static enum si4732_mode cur = SI4732_OFF;
static uint8_t          cur_bw = 0;

/* ------------------------------------------------------------- I2C ---- */
/*
 * Half period of the clock, us: 5 (~100 kHz, the speed of the stock
 * firmware) for everything, 1 (~300 kHz; the Si4732 takes 400 kHz) while
 * the SSB patch goes down, once a reading at that speed was found to match
 * the slow one (si4732_start). Writes drive SDA high as well as low (the
 * stock firmware does too): only the pull-up would raise it otherwise, too
 * slowly for the fast clock; it is released for the ACK and the reads.
 */
#define I2C_SLOW 5u
#define I2C_FAST 1u
static uint8_t i2cT = I2C_SLOW;

static inline void dly(void) { delayUs(i2cT); }

/* waits of a millisecond or more: the thread sleeps, the others run */
static void msWait(uint32_t ms) { sleepFor(0u, ms); }

static void sdaHigh(void)  { gpio_setMode(SI_SDA, INPUT_PULL_UP); }
static void sdaLow(void)   { gpio_setMode(SI_SDA, OUTPUT); gpio_clearPin(SI_SDA); }
static void sdaDrive(void) { gpio_setPin(SI_SDA); gpio_setMode(SI_SDA, OUTPUT); }
static void sclHigh(void)  { gpio_setPin(SI_SCL); }
static void sclLow(void)   { gpio_clearPin(SI_SCL); }

static void i2cStart(void)
{
    sdaHigh(); sclHigh(); dly();
    sdaLow();  dly();
    sclLow();  dly();
}

static void i2cStop(void)
{
    sdaLow();  dly();
    sclHigh(); dly();
    sdaHigh(); dly();
}

static bool i2cWrite(uint8_t b)
{
    for(uint8_t i = 0; i < 8; i++)
    {
        if(b & 0x80) sdaDrive(); else sdaLow();
        b <<= 1;
        dly(); sclHigh(); dly(); sclLow();
    }
    sdaHigh(); dly();
    sclHigh(); dly();
    bool ack = (gpio_readPin(SI_SDA) == 0);
    sclLow(); dly();
    return ack;
}

static uint8_t i2cRead(bool ack)
{
    uint8_t v = 0;
    sdaHigh();
    for(uint8_t i = 0; i < 8; i++)
    {
        dly(); sclHigh(); dly();
        v = (uint8_t) ((v << 1) | (gpio_readPin(SI_SDA) ? 1u : 0u));
        sclLow();
    }
    if(ack) sdaLow(); else sdaHigh();
    dly(); sclHigh(); dly(); sclLow();
    sdaHigh();
    return v;
}

/* --------------------------------------------------------- commands ---- */
/* status byte (CTS = bit 7, ERR = bit 6) and the response that follows */
static bool readStatus(uint8_t *st, uint8_t *resp, uint8_t n)
{
    i2cStart();
    if(!i2cWrite(SI_RD)) { i2cStop(); return false; }
    *st = i2cRead(n > 0);
    for(uint8_t k = 0; k < n; k++) resp[k] = i2cRead(k + 1 < n);
    i2cStop();
    return true;
}

#ifdef RM08_BOOTLOG
/* where the time of a patch goes (cycle counter of the core) */
#include "at32f403a.h"

/* RM-08: the receive paths are driven high, one at a time; the stock
 * firmware sets the same lines (V0.15, 0x0801E0A4: PB0 first band, PE12 UHF,
 * PE13 HF; PB2 a fourth path this firmware leaves low). Not driven: the
 * antenna relay of other radios of the family (PC4 is a key here) and the two lines of its
 * SI4732 input (PC5, PA7), unknown on this radio. */
#define rfSet(...)  gpio_setPin(__VA_ARGS__)
#define rfClr(...)  gpio_clearPin(__VA_ARGS__)
#define rfNop(...)  ((void) 0)
static uint32_t pcSpi, pcCts, pcSend, pcPolls;
#define CYC() (DWT->CYCCNT)
#endif

static bool waitCts(uint8_t *resp, uint8_t n, uint16_t ms)
{
    /* the fast clock (patch lines) polls closely: a line is taken in some
     * tens of microseconds */
    uint32_t gap = (i2cT == I2C_FAST) ? 10u : 250u;
    uint8_t  st  = 0;
    for(uint32_t t = 0; t < ((uint32_t) ms * 1000u) / gap; t++)
    {
        #ifdef RM08_BOOTLOG
        pcPolls++;
        #endif
        if(readStatus(&st, resp, n) && (st & 0x80)) return (st & 0x40) == 0;
        delayUs(gap);
    }
    return false;
}

static bool sendRaw(const uint8_t *c, uint8_t n)
{
    i2cStart();
    bool ok = i2cWrite(SI_WR);
    for(uint8_t i = 0; ok && (i < n); i++) ok = i2cWrite(c[i]);
    i2cStop();
    return ok;
}

static bool command(const uint8_t *c, uint8_t n, uint8_t *resp, uint8_t rn)
{
    if(!waitCts(NULL, 0, 300)) return false;
    if(!sendRaw(c, n)) return false;
    return waitCts(resp, rn, 300);
}

static bool setProp(uint16_t prop, uint16_t val)
{
    const uint8_t c[6] = { 0x12, 0x00, (uint8_t) (prop >> 8), (uint8_t) prop,
                           (uint8_t) (val >> 8), (uint8_t) val };
    return command(c, 6, NULL, 0);
}

/* tune or seek complete: GET_INT_STATUS until STCINT (ms at most), then the
 * tune status with INTACK to clear it; *khz: the frequency reached (READFREQ,
 * RESP2-3; FM in 10 kHz units, given back in kHz) */
static bool waitTune(bool fm, uint32_t ms, uint32_t *khz)
{
    for(uint32_t waited = 0; waited <= ms; waited += 5)
    {
        const uint8_t c = 0x14;
        uint8_t st = 0;
        if(!command(&c, 1, NULL, 0)) return false;
        if(readStatus(&st, NULL, 0) && (st & 0x01))
        {
            const uint8_t ack[2] = { (uint8_t) (fm ? 0x22 : 0x42), 0x01 };
            uint8_t r[7];
            if(!command(ack, 2, r, 7)) return false;
            if(khz != NULL)
            {
                uint32_t f = ((uint32_t) r[1] << 8) | r[2];
                *khz = fm ? f * 10u : f;
            }
            return true;
        }
        msWait(5);
    }
    return false;
}

/* --------------------------------------------------------------- patch -- */
/*
 * Two places may hold the patch:
 *   - the end of the firmware image, where tools/rm08_ssb.py appends it to
 *     a personal image;
 *   - the area of the SPI flash kept for it (nvmem_RM08.c), which firmware
 *     updates leave alone. The patch of a personal image is copied there at
 *     start (si4732_patchBoot), and the phone application can send it over
 *     Bluetooth (si4732_patchBegin/Data/End), taken from the stock firmware
 *     file of the user, as Ferrite does: a published image never carries it.
 * The SPI copy is used first. Its layout: SPI_HDR bytes of header, then the
 * patch. The header: "SSB1", written first after the erase (the area stays
 * ours if the install is cut), then length, CRC and sum, written last: a
 * copy without them is incomplete and is not used.
 */
extern const uint8_t _image_end[];               /* linker_script.ld */

typedef struct
{
    uint32_t magic;             /* "SSBP" */
    uint16_t len;               /* bytes of patch, a multiple of 8 */
    uint16_t sum;               /* 16-bit sum of the patch bytes */
}
patchHdr_t;
#define PATCH_MAGIC 0x50425353u

typedef struct
{
    uint8_t  magic[4];          /* "SSB1" */
    uint32_t len;               /* bytes of patch */
    uint16_t crc;               /* chained CRC of 64-byte blocks (patchCrc) */
    uint16_t sum;               /* 16-bit sum of the bytes */
}
spiHdr_t;

#define SPI_HDR     64u                         /* the patch starts here */
#define PATCH_MIN   4000u                       /* 15 832 in the stock firmwares */
#define PATCH_MAX   (RM08_SSB_AREA - SPI_HDR)
static const uint8_t spiMagic[4] = { 'S', 'S', 'B', '1' };

static volatile int8_t spiState = -1;          /* -1 not read yet, 0 none, 1 valid */
static uint32_t        spiLen   = 0;
static uint16_t        spiCrc   = 0;

/* the checksum of the link (sstv_image_RD55.c, Proto.pictureCrc of the
 * application): CRC-16 of the previous value then the next 64 bytes */
static uint16_t crcStep(uint16_t sum, const uint8_t *p, uint32_t n)
{
    uint8_t b[64 + 2];
    b[0] = (uint8_t) (sum >> 8);
    b[1] = (uint8_t) sum;
    memcpy(b + 2, p, n);
    return crc_ccitt(b, n + 2);
}

/* the records of a patch download: 8 bytes, the first starting with 0x15
 * (a new block), the others with 0x15 or 0x16 */
static bool recordsOk(const uint8_t *p, uint32_t n, bool first)
{
    if(first && (p[0] != 0x15)) return false;
    for(uint32_t o = 0; o < n; o += 8)
        if((p[o] != 0x15) && (p[o] != 0x16)) return false;
    return true;
}

static bool lenOk(uint32_t len)
{
    return (len >= PATCH_MIN) && (len <= PATCH_MAX) && ((len % 8u) == 0);
}

/* the patch appended to the image, or NULL */
static const uint8_t *imagePatch(uint16_t *len)
{
    /* _etext + .data ended the image before the overlays (2026-12-07), which
     * the flash holds after .data: the patch now follows them */
    uintptr_t end = (uintptr_t) _image_end;
    end = (end + 3u) & ~(uintptr_t) 3u;
    const patchHdr_t *h = (const patchHdr_t *) end;
    if((end + sizeof(*h) > 0x08100000u) || (h->magic != PATCH_MAGIC)) return NULL;
    if(!lenOk(h->len)) return NULL;
    const uint8_t *p = (const uint8_t *) (h + 1);
    uint16_t s = 0;
    for(uint16_t i = 0; i < h->len; i++) s = (uint16_t) (s + p[i]);
    if((s != h->sum) || !recordsOk(p, h->len, true)) return NULL;
    if(len) *len = h->len;
    return p;
}

/* the patch of the SPI flash, len bytes, read again: its CRC and sum, false
 * when it cannot be read or is not made of patch records */
static bool spiScan(uint32_t len, uint16_t *crc, uint16_t *sum)
{
    uint16_t c = 0, s = 0;
    for(uint32_t o = 0; o < len; o += 64)
    {
        uint8_t  b[64];
        uint32_t n = (len - o > 64) ? 64 : len - o;
        if(rm08_ssbRead(SPI_HDR + o, b, n) < 0) return false;
        if(!recordsOk(b, n, o == 0)) return false;
        c = crcStep(c, b, n);
        for(uint32_t i = 0; i < n; i++) s = (uint16_t) (s + b[i]);
    }
    *crc = c;
    *sum = s;
    return true;
}

static bool spiCheck(void)
{
    spiHdr_t h;
    uint16_t c, s;
    bool ok = (rm08_ssbRead(0, &h, sizeof(h)) == 0) &&
              (memcmp(h.magic, spiMagic, 4) == 0) && lenOk(h.len) &&
              spiScan(h.len, &c, &s) && (c == h.crc) && (s == h.sum);
    if(ok)
    {
        spiLen = h.len;
        spiCrc = h.crc;
    }
    spiState = ok ? 1 : 0;
    return ok;
}

uint8_t si4732_patchWhere(void)
{
    if(spiState == 1) return SI4732_PATCH_SPI;
    if(imagePatch(NULL) != NULL) return SI4732_PATCH_IMAGE;
    return SI4732_PATCH_NONE;
}

void si4732_patchDiag(char *s, unsigned n)
{
    uintptr_t e = ((uintptr_t) _image_end + 3u) & ~(uintptr_t) 3u;
    const patchHdr_t *h = (const patchHdr_t *) e;
    const uint8_t    *p = (const uint8_t *) (h + 1);
    uint32_t len = (h->len <= PATCH_MAX) ? h->len : 0;
    uint16_t sum = 0;
    for(uint32_t i = 0; i < len; i++) sum = (uint16_t) (sum + p[i]);
    uint32_t bad = len;
    for(uint32_t o = 0; o < len; o += 8)
        if((p[o] != 0x15) && (p[o] != 0x16)) { bad = o; break; }
    uint32_t ff = 0;
    for(uint32_t o = bad; o < len; o++) if(p[o] == 0xFF) ff++;
    snprintf(s, n, "%08lX %u %04X/%04X b%04lX:%02X ff%lu",
             (unsigned long) h->magic, (unsigned) h->len,
             (unsigned) sum, (unsigned) h->sum, (unsigned long) bad,
             (unsigned) ((bad < len) ? p[bad] : 0), (unsigned long) ff);
}

/* --- install: from the link, or from the image at start --- */
static bool     pendOn = false;
static uint32_t pendLen = 0, pendAt = 0;
static uint16_t pendCrc = 0;

int si4732_patchBegin(uint32_t len, uint16_t crc)
{
    pendOn = false;
    if(!lenOk(len)) return -4;
    spiState = 0;                               /* what was there goes away */
    int ret = rm08_ssbErase(spiMagic);
    if(ret < 0) return (ret == -EACCES) ? -1 : -2;
    if(rm08_ssbWrite(0, spiMagic, sizeof(spiMagic)) < 0) return -2;
    pendLen = len;
    pendCrc = crc;
    pendAt  = 0;
    pendOn  = true;
    return 0;
}

int si4732_patchData(uint32_t off, const uint8_t *data, uint32_t len)
{
    if(!pendOn || (off != pendAt) || (len == 0) || (len > pendLen - pendAt)) return -4;
    if(rm08_ssbWrite(SPI_HDR + off, data, len) < 0)
    {
        pendOn = false;
        return -2;
    }
    pendAt += len;
    return 0;
}

int si4732_patchEnd(void)
{
    if(!pendOn || (pendAt != pendLen)) return -4;
    pendOn = false;

    uint16_t c, s;
    if(!spiScan(pendLen, &c, &s)) return -3;    /* not a patch */
    if(c != pendCrc) return -3;
    spiHdr_t h;
    memcpy(h.magic, spiMagic, 4);
    h.len = pendLen;
    h.crc = c;
    h.sum = s;
    if(rm08_ssbWrite(4, &h.len, sizeof(h) - 4) < 0) return -2;
    return spiCheck() ? 0 : -2;
}

void si4732_patchBoot(void)
{
    if(spiState >= 0) return;
    bool spiOk = spiCheck();

    uint16_t n = 0;
    const uint8_t *p = imagePatch(&n);
    if(p == NULL) return;
    uint16_t c = 0;
    for(uint32_t o = 0; o < n; o += 64)
        c = crcStep(c, p + o, (n - o > 64) ? 64 : n - o);
    if(spiOk && (spiLen == n) && (spiCrc == c)) return;

    /* a personal image: its patch goes to the SPI flash, where the next
     * updates (published images, without it) will find it */
    int ret = si4732_patchBegin(n, c);
    for(uint32_t o = 0; (ret == 0) && (o < n); o += 192)
        ret = si4732_patchData(o, p + o, (n - o > 192) ? 192 : n - o);
    if(ret == 0) ret = si4732_patchEnd();
    rm08_log("RM08: SSB patch of the image to the SPI flash: %s (%d)",
              (ret == 0) ? "done" : "FAILED", ret);
}

static bool patchAvail(void)
{
    return si4732_patchWhere() != SI4732_PATCH_NONE;
}

/* the request no longer wants SSB: a patch being sent is given up (the
 * bands browsed with 4 / 6 each asked for one, 2026-12-07) */
static bool ssbWanted(void);
static bool patchAborted = false;

/* one line of the patch: CTS awaited first */
static bool sendLine(const uint8_t *l)
{
    #ifdef RM08_BOOTLOG
    uint32_t c0 = CYC();
    bool ok = waitCts(NULL, 0, 100);
    uint32_t c1 = CYC();
    pcCts += c1 - c0;
    ok = ok && sendRaw(l, 8);
    pcSend += CYC() - c1;
    return ok;
    #else
    return waitCts(NULL, 0, 100) && sendRaw(l, 8);
    #endif
}

/* the patch to the chip, 8 bytes at a time: from the SPI flash, else from
 * the image */
static bool loadPatch(void)
{
    patchAborted = false;
    #ifdef RM08_BOOTLOG
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    pcSpi = pcCts = pcSend = pcPolls = 0;
    #endif

    const uint8_t *img = NULL;
    uint32_t       len = spiLen;
    if(spiState != 1)
    {
        uint16_t n = 0;
        img = imagePatch(&n);
        if(img == NULL) return false;
        len = n;
    }
    for(uint32_t o = 0; o < len; o += 64)
    {
        uint8_t        b[64];
        uint32_t       n   = (len - o > 64) ? 64 : len - o;
        const uint8_t *src = (img != NULL) ? img + o : b;
        if(img == NULL)
        {
            #ifdef RM08_BOOTLOG
            uint32_t c0 = CYC();
            #endif
            if(rm08_ssbRead(SPI_HDR + o, b, n) < 0) return false;
            #ifdef RM08_BOOTLOG
            pcSpi += CYC() - c0;
            #endif
            if(!recordsOk(b, n, o == 0)) return false;
        }
        if(!ssbWanted()) { patchAborted = true; return false; }
        for(uint32_t k = 0; k < n; k += 8)
            if(!sendLine(src + k)) return false;
    }
    return waitCts(NULL, 0, 300);
}

/* ---------------------------------------------------------------- API ---- */
uint8_t si4732_probe(void)
{
    const uint8_t c = 0x10;                     /* GET_REV */
    uint8_t r[8];
    if(!command(&c, 1, r, 8)) return 0;
    return r[0];
}

static void ioInit(void)
{
    gpio_setMode(SI_SCL, OUTPUT);
    sclHigh();
    sdaHigh();
    gpio_setMode(SI_RESET, OUTPUT);
}

bool si4732_start(enum si4732_mode mode)
{
    if(mode == SI4732_OFF) { si4732_stop(); return true; }
    bool ssb = (mode == SI4732_LSB) || (mode == SI4732_USB);
    if(mode == cur) return true;
    /* LSB <-> USB: the same patch and settings, the sideband goes with the
     * next AM_TUNE_FREQ */
    if(ssb && ((cur == SI4732_LSB) || (cur == SI4732_USB))) { cur = mode; return true; }
    if(ssb && !patchAvail()) return false;
    long long tStart = getTick();

    ioInit();
    rfNop(RF_HF_RELAY);                 /* antenna to the SI4732 */
    if(mode == SI4732_FM) { rfNop(SI_AMSEL_A); rfNop(SI_AMSEL_C); }
    else                  { rfNop(SI_AMSEL_A);   rfNop(SI_AMSEL_C); }

    /*
     * SSB: the patch goes down as soon as POWER_UP has answered (CTS), on
     * the fast clock; the 500 ms the crystal needs run meanwhile, and only
     * what is left of them is waited before tuning. A patch that fails so is
     * sent again the way of the stock firmware: 550 ms after POWER_UP, slow
     * clock. About 1 s instead of 2.6 s before the first sound (2026-12-07).
     */
    uint8_t   arg1 = (mode == SI4732_FM) ? 0x10 : (ssb ? 0x31 : 0x11);
    long long t0   = 0;
    bool      up   = false;
    for(uint8_t attempt = 0; !up && (attempt < (ssb ? 2 : 1)); attempt++)
    {
        gpio_clearPin(SI_RESET);
        msWait(10);
        gpio_setPin(SI_RESET);
        msWait(10);

        const uint8_t pu[3] = { 0x01, arg1, 0x05 };     /* analog audio out */
        if(!command(pu, 3, NULL, 0)) { cur = SI4732_OFF; return false; }
        t0 = getTick();
        if(!ssb) { up = true; break; }

        bool fast = (attempt == 0);
        if(!fast) msWait(550);
        long long p0 = getTick();
        i2cT = fast ? I2C_FAST : I2C_SLOW;
        up   = loadPatch();
        i2cT = I2C_SLOW;
        #ifdef RM08_BOOTLOG
        uint32_t kc = SystemCoreClock / 1000u;
        rm08_log("RM08 si4732: SSB patch %s, %s clock, %lu ms (spi %lu, cts %lu, send %lu ms, %lu polls)",
                  patchAborted ? "given up" : (up ? "loaded" : "FAILED"), fast ? "fast" : "slow",
                  (unsigned long) (getTick() - p0), (unsigned long) (pcSpi / kc),
                  (unsigned long) (pcCts / kc), (unsigned long) (pcSend / kc), (unsigned long) pcPolls);
        #else
        (void) p0;
        #endif
        if(patchAborted) break;             /* SSB no longer wanted */
    }
    if(!up) { si4732_stop(); return false; }

    /* the crystal, before tuning: 500 ms from POWER_UP (AN332) */
    long long left = 500 - (getTick() - t0);
    if(left > 0) msWait((uint32_t) left);

    cur = mode;
    bool ok = true;
    if(mode == SI4732_FM)
        ok = setProp(0x1100, 1);                /* 50 us de-emphasis */
    else if(ssb)
    {
        ok = setProp(0x0101, (uint16_t) (0x9010u | (cur_bw & 0x0Fu))) &&
             setProp(0x3302, 0) && setProp(0x3103, 0x7800);
    }
    else
        ok = setProp(0x3102, cur_bw);           /* AM channel filter */
    ok = ok && setProp(0x4001, 0) && setProp(0x4000, 63);
    radio_rm08HfAudio(true);
    #ifdef RM08_BOOTLOG
    rm08_log("RM08 si4732: mode %u up in %lu ms", (unsigned) mode, (unsigned long) (getTick() - tStart));
    #else
    (void) tStart;
    #endif
    return ok;
}

void si4732_stop(void)
{
    if(cur != SI4732_OFF)
    {
        const uint8_t c = 0x11;                 /* POWER_DOWN */
        (void) command(&c, 1, NULL, 0);
    }
    cur = SI4732_OFF;
    radio_rm08HfAudio(false);
    gpio_clearPin(SI_RESET);
    rfNop(SI_AMSEL_A);
    rfNop(SI_AMSEL_C);
}

enum si4732_mode si4732_current(void)
{
    return cur;
}

bool si4732_tune(uint32_t khz)
{
    if(cur == SI4732_FM)
    {
        uint16_t f = (uint16_t) (khz / 10u);    /* 10 kHz units */
        const uint8_t c[5] = { 0x20, 0x00, (uint8_t) (f >> 8), (uint8_t) f, 0x00 };
        return command(c, 5, NULL, 0) && waitTune(true, 1000, NULL);
    }
    if(cur == SI4732_OFF) return false;
    uint8_t a1 = (cur == SI4732_USB) ? 0x80 : ((cur == SI4732_LSB) ? 0x40 : 0x00);
    /* ANTCAP 1, as the stock firmware: the automatic search of the varactor
     * is for a ferrite loopstick, and here the AM input comes from the
     * whip through the LNA path (PA7 / PC5 high) */
    const uint8_t c[6] = { 0x40, a1, (uint8_t) (khz >> 8), (uint8_t) khz, 0x00, 0x01 };
    return command(c, 6, NULL, 0) && waitTune(false, 1000, NULL);
}

bool si4732_seek(bool up, uint32_t loKhz, uint32_t hiKhz, uint16_t stepKhz, uint32_t *khz)
{
    if((cur != SI4732_AM) && (cur != SI4732_FM)) return false;
    bool fm = (cur == SI4732_FM);
    /* FM: band limits and spacing in 10 kHz units; AM in kHz */
    uint16_t div  = fm ? 10u : 1u;
    uint16_t base = fm ? 0x1400 : 0x3400;
    if(!setProp(base, (uint16_t) (loKhz / div)) || !setProp((uint16_t) (base + 1), (uint16_t) (hiKhz / div)) ||
       !setProp((uint16_t) (base + 2), (uint16_t) (stepKhz / div))) return false;
    uint8_t a1 = (uint8_t) ((up ? 0x08 : 0x00) | 0x04);        /* SEEKUP, WRAP */
    bool ok;
    if(fm)
    {
        const uint8_t c[2] = { 0x21, a1 };
        ok = command(c, 2, NULL, 0);
    }
    else
    {
        const uint8_t c[6] = { 0x41, a1, 0x00, 0x00, 0x00, 0x01 };
        ok = command(c, 6, NULL, 0);
    }
    return ok && waitTune(fm, 30000, khz);
}

bool si4732_setBfo(int16_t hz)
{
    if((cur != SI4732_LSB) && (cur != SI4732_USB)) return false;
    return setProp(0x0100, (uint16_t) hz);
}

bool si4732_setVolume(uint8_t vol)
{
    if(cur == SI4732_OFF) return false;
    return setProp(0x4000, (vol > 63) ? 63 : vol);
}

bool si4732_setBandwidth(uint8_t bw)
{
    cur_bw = bw;
    if((cur == SI4732_LSB) || (cur == SI4732_USB))
        return setProp(0x0101, (uint16_t) (0x9010u | (bw & 0x0Fu)));
    if(cur == SI4732_AM)
        return setProp(0x3102, bw);
    return true;
}

static int8_t  lastOff   = 0;
static uint8_t lastValid = 0;

bool si4732_rsq(uint8_t *rssi, uint8_t *snr)
{
    if(cur == SI4732_OFF) return false;
    const uint8_t c[2] = { (uint8_t) ((cur == SI4732_FM) ? 0x23 : 0x43), 0x00 };
    /* FM_RSQ_STATUS / AM_RSQ_STATUS (AN332), the status byte read apart:
     * r[0] = RESP1; RSSI RESP4, SNR RESP5, FREQOFF RESP7 (FM only, signed
     * kHz), VALID bit 0 of RESP2 */
    uint8_t r[7] = { 0 };
    if(!command(c, 2, r, 7)) return false;
    if(rssi) *rssi = r[3];
    if(snr)  *snr  = r[4];
    lastOff   = (cur == SI4732_FM) ? (int8_t) r[6] : 0;
    lastValid = (uint8_t) (r[1] & 0x01u);
    return true;
}

int8_t si4732_freqOffset(bool *valid)
{
    if(valid) *valid = (lastValid != 0);
    return lastOff;
}

/* ------------------------------------------------------------ service ---- */
/*
 * The SI4732 has one owner, this thread: the user interface and the bench
 * console ask for a state (si4732_request), the thread applies what changed
 * and reads the signal quality every 200 ms. Powering up takes 0.5 s, the
 * SSB patch about 1.5 s more: nobody waits for it.
 */
static pthread_mutex_t svcMx   = PTHREAD_MUTEX_INITIALIZER;
static si4732_req_t    want;
static uint32_t        wantSeq = 0;
static si4732_stat_t   stat;
static bool            svcUp   = false;

static bool ssbWanted(void)
{
    pthread_mutex_lock(&svcMx);
    bool w = want.on && ((want.mode == SI4732_LSB) || (want.mode == SI4732_USB));
    pthread_mutex_unlock(&svcMx);
    return w;
}

static void *svcMain(void *arg)
{
    (void) arg;
    si4732_req_t a;                             /* what is applied */
    memset(&a, 0, sizeof(a));
    uint32_t  errSeq = 0;
    bool      err    = false;
    long long rsqAt  = 0;

    for(;;)
    {
        si4732_req_t w;
        uint32_t     seq;
        pthread_mutex_lock(&svcMx);
        w   = want;
        seq = wantSeq;
        pthread_mutex_unlock(&svcMx);

        /* a start that failed is not tried again until the request changes */
        if(err && (seq == errSeq)) { msWait(50); continue; }
        err = false;

        if(!w.on)
        {
            if(cur != SI4732_OFF) si4732_stop();
            pthread_mutex_lock(&svcMx);
            stat.state = SI4732_ST_OFF;
            stat.mode  = SI4732_OFF;
            stat.done  = seq;
            pthread_mutex_unlock(&svcMx);
            a.on = 0;
            msWait(40);
            continue;
        }

        bool force = false;
        if(cur != (enum si4732_mode) w.mode)
        {
            bool ssb = (w.mode == SI4732_LSB) || (w.mode == SI4732_USB);
            bool cold = !(ssb && ((cur == SI4732_LSB) || (cur == SI4732_USB)));
            pthread_mutex_lock(&svcMx);
            if(cold) stat.state = SI4732_ST_BUSY;
            stat.mode = w.mode;
            pthread_mutex_unlock(&svcMx);
            cur_bw = w.bw;
            if(!si4732_start((enum si4732_mode) w.mode))
            {
                if(patchAborted) continue;          /* the next request now */
                pthread_mutex_lock(&svcMx);
                stat.state = SI4732_ST_ERR;
                stat.err   = (ssb && !patchAvail()) ? SI4732_E_NOPATCH : SI4732_E_NOCHIP;
                pthread_mutex_unlock(&svcMx);
                err    = true;
                errSeq = seq;
                continue;
            }
            force = cold;
            if(!cold) a.khz = 0xFFFFFFFFu;          /* the new sideband: tune again */
        }

        bool changed = force;
        if(force || (w.bw != a.bw))   { (void) si4732_setBandwidth(w.bw); changed = true; }
        if(force || (w.khz != a.khz)) { (void) si4732_tune(w.khz);        changed = true; }
        if(force || (w.bfo != a.bfo)) { (void) si4732_setBfo(w.bfo);      changed = true; }
        if(force || (w.vol != a.vol)) { (void) si4732_setVolume(w.vol);   changed = true; }
        if(w.seekSeq != a.seekSeq)
        {
            uint32_t k = w.khz;
            pthread_mutex_lock(&svcMx);
            stat.state = SI4732_ST_SEEK;
            pthread_mutex_unlock(&svcMx);
            bool ok = si4732_seek(w.seekUp != 0, w.seekLo, w.seekHi, w.seekStep, &k);
            if(!ok) k = w.khz;
            w.khz = k;
            pthread_mutex_lock(&svcMx);
            stat.seekKhz  = k;
            stat.seekDone = w.seekSeq;
            if(want.seekSeq == w.seekSeq) want.khz = k;     /* not tuned back */
            pthread_mutex_unlock(&svcMx);
            changed = true;
        }
        a = w;

        long long now = getTick();
        uint8_t rssi = 0, snr = 0;
        bool    rd   = false;
        if(changed || ((now - rsqAt) >= 200))
        {
            rd    = si4732_rsq(&rssi, &snr);
            rsqAt = now;
        }
        pthread_mutex_lock(&svcMx);
        stat.state = SI4732_ST_ON;
        stat.mode  = (uint8_t) cur;
        stat.err   = 0;
        stat.done  = seq;
        if(rd)
        {
            stat.rssi  = rssi;
            stat.snr   = snr;
            stat.off   = lastOff;
            stat.valid = lastValid;
            stat.rsqSeq++;
        }
        pthread_mutex_unlock(&svcMx);
        msWait(20);
    }
    return NULL;
}

uint32_t si4732_request(const si4732_req_t *r)
{
    pthread_mutex_lock(&svcMx);
    if(memcmp(&want, r, sizeof(want)) != 0)
    {
        want = *r;
        wantSeq++;
    }
    uint32_t seq = wantSeq;
    if(!svcUp && r->on)
    {
        pthread_attr_t at;
        pthread_attr_init(&at);
        pthread_attr_setstacksize(&at, 2048);
        pthread_t th;
        svcUp = (pthread_create(&th, &at, svcMain, NULL) == 0);
    }
    pthread_mutex_unlock(&svcMx);
    return seq;
}

void si4732_getRequest(si4732_req_t *r)
{
    pthread_mutex_lock(&svcMx);
    *r = want;
    pthread_mutex_unlock(&svcMx);
}

void si4732_getStatus(si4732_stat_t *st)
{
    pthread_mutex_lock(&svcMx);
    *st = stat;
    pthread_mutex_unlock(&svcMx);
}
