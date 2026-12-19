/***************************************************************************
 *   Radtel RM-08: settings and VFO storage (the RD-55 driver, its         *
 *   areas moved to the free part of the external flash).                  *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

/*
 * The settings live in the external SPI flash of the radio
 * (Macronix MX25L1606E on a radio of the family, JEDEC C2 20 15; any 2 MB
 * part answering a JEDEC identifier is taken), bit-banged on the SPI2 pins
 * PB13 / PB14 / PB15, CS PB12. That flash also holds the data of the stock
 * firmware, which must stay as it is (stock flash layout of the family):
 *
 *   0x000000 - 0x011FFF   channels, VFOs, settings, APRS, calibration (0xF000)
 *   0x090000 -            power-on picture, then the fonts of the stock
 *                         firmware and of the bootloader (0x0E0000, 0x15C000..)
 *
 * The stock code names few addresses between 0x012000 and 0x08FFFF (0x7F000
 * and 0x8EA00 seen in its disassembly), none in what this firmware uses,
 * 0x040000 - 0x079FFF:
 *
 *   0x040000 - 0x05FFFF   one picture for the SSTV transmission (IMG)
 *   0x060000 - 0x061FFF   the cross-mode history (HIST)
 *   0x062000 - 0x071FFF   16 KB of emulated EEPROM for the settings, then
 *                         48 KB for the memory channels (RW window)
 *   0x072000 - 0x075FFF   the SSB patch of the SI4732 (SSB), installed from
 *                         the user's own stock firmware (si4732_RM08.c)
 *   0x076000 - 0x079FFF   the table of the satellites (SAT): elements and
 *                         frequencies sent by the application (sattable.c)
 *
 * OpenRTX only ever writes inside these areas, under the rules of the RD-55
 * driver: the only nvmDevice with write and erase operations given to the
 * rest of the firmware is the guarded one below, which refuses any range
 * that is not entirely inside the RW window; the storage is only enabled when
 * the flash answers and the settings area is either untouched (all 0x00 or
 * all 0xFF) or already formatted by this driver; the picture and history
 * areas are taken only when blank. Otherwise nothing is written and the
 * radio starts with default settings. The SSB and satellite areas are
 * taken when blank or already ours. Every write is read back.
 */

#include "core/hfmem.h"
#include "interfaces/nvmem.h"
#include "interfaces/delays.h"
#include "core/nvmem_access.h"
#include "core/nvmem_device.h"
#include "core/state.h"
#include "core/utils.h"
#include "core/crc.h"
#include "drivers/SPI/spi_bitbang.h"
#include "drivers/GPIO/gpio_air32f103.h"
#include "drivers/NVM/W25Qx.h"
#include "drivers/NVM/eeep.h"
#include "protocols/DECODERS/declog.h"
#include "rtx/aprsmsg.h"
#include "hwconfig.h"
#include "nvmem_RD55.h"
#include <string.h>
#include <errno.h>
#include <pthread.h>

#define FLASH_SIZE   0x200000u
#define SECTOR       4096u

/* The only area OpenRTX may modify: 4 sectors of emulated EEPROM, then the
 * memory channels */
#define RW_START     0x062000u
#define EE_END       0x066000u
#define RW_END       (EE_END + RD55_CH_AREA_SIZE)

_Static_assert(RW_START >= 0x012000u, "write window overlaps stock data");
_Static_assert(RW_END   <= 0x090000u, "write window overlaps stock data");
_Static_assert((RW_START % SECTOR) == 0 && (RW_END % SECTOR) == 0, "window not sector aligned");

/* The cross-mode history (HISTO): two sectors of its own, just below the
 * window, in the free run of the factory image (see declog_histNvmSave) */
#define HIST_START   0x060000u
#define HIST_END     0x062000u

_Static_assert(HIST_START >= 0x012000u, "history overlaps stock data");
_Static_assert(HIST_END   <= RW_START,  "history overlaps the settings window");
_Static_assert((HIST_END - HIST_START) == 2 * SECTOR, "two history sectors");

/* The picture area: data, then one sector for the marker */
/*
 * The picture received in SSTV, at the size it came in (sstv_shots.c): one
 * sector for the header, then 320 x 256 in RGB565 (160 KB), in the free
 * part below the transmission picture.
 */
#define RXI_START    0x012000u
#define RXI_PIX_OFF  SECTOR
#define RXI_END      (RXI_START + RXI_PIX_OFF + RD55_RXIMG_PIX)

_Static_assert(RXI_START >= 0x012000u, "received picture overlaps stock data");
_Static_assert(RXI_END   <= 0x040000u, "received picture overlaps the transmission picture");
_Static_assert((RD55_RXIMG_PIX % SECTOR) == 0, "picture not sector aligned");

#define IMG_START    0x040000u
#define IMG_END      0x060000u
#define IMG_MARK     (IMG_END - SECTOR)

_Static_assert(IMG_START >= 0x012000u,   "picture area overlaps stock data");
_Static_assert(IMG_END   <= HIST_START,  "picture area overlaps the history");
_Static_assert((IMG_START % SECTOR) == 0 && (IMG_END % SECTOR) == 0, "picture area not sector aligned");
_Static_assert(RD55_IMG_SIZE == (IMG_MARK - IMG_START), "RD55_IMG_SIZE");

/* The SSB patch of the SI4732: four sectors after the window */
#define SSB_START    0x072000u
#define SSB_END      0x076000u

_Static_assert(SSB_START >= RW_END,   "SSB patch area overlaps the window");
_Static_assert(SSB_END   <= 0x090000u, "SSB patch area overlaps stock data");
_Static_assert((SSB_END - SSB_START) == RM08_SSB_AREA, "RM08_SSB_AREA");

/* The table of the satellites (core/sattable.h): four sectors after the
 * patch */
#define SAT_START    0x076000u
#define SAT_END      0x07A000u

_Static_assert(SAT_START >= SSB_END,   "satellite area overlaps the SSB patch");
_Static_assert(SAT_END   <= 0x090000u, "satellite area overlaps stock data");
_Static_assert((SAT_END - SAT_START) == RM08_SAT_AREA, "RM08_SAT_AREA");

/* Virtual addresses of the records */
#define REC_VFO      0x0001
#define REC_SETTINGS 0x0002
#define REC_VFO_B    0x0003
#define REC_LAYOUT   0x0004
#define REC_APRSTEXT 0x0005      /* text of the APRS beacon, RD55_APRS_TEXT_LEN + 1 bytes */
#define REC_MSGTO    0x0006      /* recipient of the APRS reports, APRSMSG_TO_LEN + 1 bytes */
#define REC_MSGDIR   0x0007      /* callsign directory, APRSMSG_DIR_N x (APRSMSG_TO_LEN + 1) */
/* 0x0008..0x000B: the history items and their header of the firmwares up to
 * 2026-11-28, read once to migrate then shrunk to one byte; not to reuse */
#define REC_OLD_HIST0 0x0008
#define REC_OLD_HISTN 0x000B
/* RM-08: VFO C (state.vfo_third) */
#define REC_VFO_C    0x000C
/* RM-08: the HF screen (core/hfmem.h) */
#define REC_HF       0x000D
#define REC_BTDEV    0x000E      /* RM-08: the Bluetooth headsets already connected (bt_RM08.c) */

/* Sizes of the stored structures: records of another firmware version with a
 * different layout are ignored instead of being read into the wrong fields */
struct layout
{
    uint16_t magic;
    uint8_t  settingsSize;
    uint8_t  channelSize;
    uint8_t  vfoMemSize;
    uint8_t  pad;
};

#define LAYOUT_MAGIC 0x3552     /* "R5" */

_Static_assert(sizeof(settings_t) < 255, "settings_t does not fit an EEEP record");
_Static_assert(sizeof(channel_t)  < 255, "channel_t does not fit an EEEP record");
_Static_assert(sizeof(vfoMem_t)   < 255, "vfoMem_t does not fit an EEEP record");
_Static_assert(sizeof(hfMem_t)    < 255, "hfMem_t does not fit an EEEP record");

static const struct spiConfig spiFlashCfg =
{
    .clk       = { FLASH_CLK },
    .mosi      = { FLASH_SDO },     /* PB5, MCU to flash */
    .miso      = { FLASH_SDI },     /* PB4, flash to MCU */
    /* 1 us half-period (~500 kHz). Reverted from 0 (full GPIO speed) after a
     * boot loop on air (user, 2026-11-21): with no delay the bit-bang clocked
     * the flash too fast, corrupting the codeplug reads the boot depends on.
     * The GPIO slew on this board does not hold a clean edge at the few-MHz
     * rate clkPeriod=0 produced -- keep the 1 us delay. */
    .clkPeriod = SCK_PERIOD_FROM_FREQ(1000000),
    .flags     = 0
};

/* The settings are saved from one thread and the channels are read and
 * written from another: each flash command is sent under this lock, two
 * commands must never be mixed on the bit-banged bus. */
static pthread_mutex_t flashMutex = PTHREAD_MUTEX_INITIALIZER;

SPI_BITBANG_DEVICE_DEFINE(flash_spi, spiFlashCfg, &flashMutex)

static const struct W25QxCfg rawCfg =
{
    .spi = (const struct spiDevice *) &flash_spi,
    .cs  = { &GpioB, 12 }
};

/* Unrestricted driver: never handed out, only used through the guard */
static W25Qx_DEVICE_DEFINE(rawFlash, rawCfg)

static bool storageOk = false;
static void aprsTextLoad(void);
static void msgToLoad(void);
static void msgDirLoad(void);
static bool flashOk   = false;      /* the known flash answered at start */
static bool areaOk    = false;      /* the same, for the areas taken only when blank or ours (picture, SSB patch, satellites) */
static bool calOk     = false;      /* RM-08: the factory calibration may be read */

static bool inRange(uint32_t address, size_t len, uint32_t start, uint32_t end)
{
    if((len == 0) || (len > (end - start))) return false;
    if(address < start) return false;
    return (address - start) <= ((end - start) - len);
}

/* the settings/channels window, or the two history sectors */
static bool inWindow(uint32_t address, size_t len)
{
    return inRange(address, len, RW_START, RW_END) ||
           inRange(address, len, HIST_START, HIST_END);
}

static int guard_read(const struct nvmDevice *dev, uint32_t address, void *data, size_t len)
{
    (void) dev;
    if((address >= FLASH_SIZE) || (len > (FLASH_SIZE - address))) return -EINVAL;
    return nvm_devRead(&rawFlash, address, data, len);
}

static int guard_write(const struct nvmDevice *dev, uint32_t address, const void *data,
                       size_t len)
{
    (void) dev;
    if(!storageOk || !inWindow(address, len)) return -EACCES;

    int ret = nvm_devWrite(&rawFlash, address, data, len);
    if(ret < 0) return ret;

    /* read back */
    const uint8_t *src = (const uint8_t *) data;
    while(len > 0)
    {
        uint8_t chk[32];
        size_t  n = (len > sizeof(chk)) ? sizeof(chk) : len;
        ret = nvm_devRead(&rawFlash, address, chk, n);
        if(ret < 0) return ret;
        if(memcmp(chk, src, n) != 0) return -EIO;
        address += n;
        src     += n;
        len     -= n;
    }
    return 0;
}

static int guard_erase(const struct nvmDevice *dev, uint32_t address, size_t size)
{
    (void) dev;
    if(!storageOk || !inWindow(address, size)) return -EACCES;
    if(((address % SECTOR) != 0) || ((size % SECTOR) != 0)) return -EINVAL;
    return nvm_devErase(&rawFlash, address, size);
}

static const struct nvmOps guardOps =
{
    .read  = guard_read,
    .write = guard_write,
    .erase = guard_erase,
    .sync  = NULL
};

static const struct nvmDevice eflash =
{
    .priv = NULL,
    .ops  = &guardOps,
    .info = &W25Qx_info
};

EEEP_DEVICE_DEFINE(eeep)

static const struct nvmPartition memPartitions[] =
{
    {
        .offset = RW_START,             // Emulated EEPROM: settings and VFOs
        .size   = EE_END - RW_START
    },
    {
        .offset = EE_END,               // Memory channels (cps_io_RD55.c)
        .size   = RD55_CH_AREA_SIZE
    }
};

static const struct nvmDescriptor extMem[] =
{
    {
        .name       = "External flash",
        .dev        = &eflash,
        .baseAddr   = 0x00000000,
        .size       = FLASH_SIZE,
        .nbPart     = ARRAY_SIZE(memPartitions),
        .partitions = memPartitions
    },
    {
        .name       = "Virtual EEPROM",
        .dev        = &eeep,
        .baseAddr   = 0x00000000,
        .size       = 0xFFFFFFFF,       // Dummy value, this device has no physical size
        .nbPart     = 0,
        .partitions = NULL
    }
};

const struct nvmTable nvmTab =
{
    .areas   = extMem,
    .nbAreas = ARRAY_SIZE(extMem),
};

static uint16_t settingsCrc;
static uint16_t vfoCrc;
static uint16_t vfoBCrc;
static bool     layoutOk = false;

/* JEDEC identifier of the flash: any 2 MB or 4 MB part */
static uint8_t id[3];

static bool flashPresent(void)
{
    const uint8_t cmd = 0x9F;
    memset(id, 0, sizeof(id));

    spi_acquire(rawCfg.spi);
    gpioPin_clear(&rawCfg.cs);
    spi_send(rawCfg.spi, &cmd, 1);
    spi_receive(rawCfg.spi, id, sizeof(id));
    gpioPin_set(&rawCfg.cs);
    spi_release(rawCfg.spi);

    /* 2 MB (0x15) or 4 MB (0x16: 5E 40 16 on the user's radio, 2026-12-05) */
    return (id[0] != 0x00) && (id[0] != 0xFF) && ((id[2] == 0x15) || (id[2] == 0x16));
}

/*
 * The window may be used when it holds an emulated EEPROM (one page marked
 * active, the others in a state eeep.c writes) or when nobody ever wrote it:
 * every byte 0x00, as left by the factory, or every byte 0xFF.
 */
static bool windowUsable(void)
{
    bool active = false;
    for(uint32_t a = RW_START; a < EE_END; a += SECTOR)
    {
        uint32_t hdr;
        if(nvm_devRead(&rawFlash, a, &hdr, sizeof(hdr)) < 0) return false;
        if(hdr == 0x000000FFu) active = true;
        else if((hdr != 0xFFFFFFFFu) && (hdr != 0x00FFFFFFu) &&
                (hdr != 0x0000FFFFu) && (hdr != 0x00000000u)) return false;
    }
    if(active) return true;

    uint8_t first = 0;
    for(uint32_t a = RW_START; a < EE_END; a += 64)
    {
        uint8_t buf[64];
        if(nvm_devRead(&rawFlash, a, buf, sizeof(buf)) < 0) return false;
        if(a == RW_START)
        {
            first = buf[0];
            if((first != 0x00) && (first != 0xFF)) return false;
        }
        for(size_t i = 0; i < sizeof(buf); i++)
            if(buf[i] != first) return false;
    }
    return true;
}

#ifdef RD55_TRACE
void rd55_trace(char tag, const uint16_t *v, uint8_t n);

/* console: N <flash id> <id ok> <window usable> <storage on> <records valid> */
static void traceState(bool present, bool usable)
{
    uint16_t v[5] = { (uint16_t) ((id[0] << 8) | id[1]), id[2],
                      (uint16_t) ((present ? 1 : 0) | (usable ? 2 : 0)),
                      storageOk ? 1 : 0, layoutOk ? 1 : 0 };
    rd55_trace('N', v, 5);
}
#else
#define traceState(p, u)
#endif

void nvm_init()
{
    spiBitbang_init(&flash_spi);
    W25Qx_init(&rawFlash);
    delayMs(1);

    bool present = flashPresent();
    flashOk = present;
    calOk   = present;
    /* RM-08: settings, channels and history are kept (storageOk below: the
     * settings window was blank on the user's radio; user 2026-12-17: "on
     * garde la mémoire active"). The picture, the SSB patch and the table of
     * the satellites have their areas too (areaOk): each is taken only when
     * blank or already ours, so nothing of the stock firmware can be lost
     * there. Read on the user's radio, 2026-12-18: 0x012000 - 0x05FFFF and
     * 0x076000 - 0x07EFFF blank, the data of the stock firmware from
     * 0x07F000 to 0x082FFF. Only the raw reads of the application stay off
     * (flashOk): their addresses are those of another radio. */
    flashOk = false;
    areaOk  = present;
    bool usable  = present && windowUsable();
    storageOk = usable;
    rm08_log("RM08: flash id %02X %02X %02X, known %d, window usable %d",
              id[0], id[1], id[2], present ? 1 : 0, usable ? 1 : 0);
    if(!storageOk)
    {
        traceState(present, usable);
        return;
    }

    if(eeep_init(&eeep, 0, 0) < 0)
    {
        storageOk = false;
        traceState(present, usable);
        return;
    }

    struct layout l;
    memset(&l, 0, sizeof(l));
    layoutOk = (nvm_read(1, 0, REC_LAYOUT, &l, sizeof(l)) >= 0) &&
               (l.magic == LAYOUT_MAGIC) &&
               (l.settingsSize == sizeof(settings_t)) &&
               (l.channelSize  == sizeof(channel_t)) &&
               (l.vfoMemSize   == sizeof(vfoMem_t));
    aprsTextLoad();
    msgToLoad();
    msgDirLoad();
    traceState(present, usable);
}

/*
 * Cross-mode history (HISTO) across power cycles, in two sectors of its own
 * (HIST_START, all zeros in the factory image) written in turn: the items,
 * then a header {magic, sequence, count, item size, CRC} that validates
 * them. A power cut while writing leaves the other sector, the previous
 * copy. Items go one at a time through one static buffer: the state-task
 * stack is small and the heap is tight.
 *
 * Up to 2026-11-28 the items were EEEP records (REC_OLD_*): three items and
 * their header took the EEEP past the 8 records its page swap could carry,
 * and from the first full page no setting was saved any more. They are read
 * once into the new sectors, then shrunk to one byte each.
 */
#define HIST_A       HIST_START
#define HIST_B       (HIST_START + SECTOR)
#define HIST_MAGIC   0x54534948u                /* "HIST" */

struct histHdr
{
    uint32_t magic;
    uint32_t seq;
    uint8_t  n;
    uint8_t  pad;
    uint16_t size;
    uint16_t crc;
    uint16_t pad2;
};

_Static_assert(sizeof(struct histHdr) + DECLOG_HIST * sizeof(declog_histItem_t) <= SECTOR,
               "history does not fit one sector");

/* the stored item of the firmwares up to 2026-11-28: the same bytes, without
 * the time field appended since */
#define OLD_HIST_N     3
#define OLD_ITEM_SIZE  (offsetof(declog_histItem_t, e) + offsetof(declog_entry_t, utc))
_Static_assert(OLD_ITEM_SIZE == 248, "layout of the stored history items changed");
struct histHdrOld { uint8_t n; uint8_t size; };

static declog_histItem_t histItemBuf;
static uint32_t          histSeq = 0;       /* sequence of the copy in place */
static uint32_t          histCur = 0;       /* its sector, 0 = none           */
static bool              histOldPending = false;   /* old EEEP items migrated, not yet shrunk */

/* CRC-16/CCITT (0x1021), run over the items one after the other */
static uint16_t histCrc(uint16_t crc, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *) data;
    while(len--)
    {
        crc ^= (uint16_t) (*p++ << 8);
        for(int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t) ((crc << 1) ^ 0x1021) : (uint16_t) (crc << 1);
    }
    return crc;
}

static bool histHdrRead(uint32_t addr, struct histHdr *h)
{
    if(nvm_devRead(&eflash, addr, h, sizeof(*h)) < 0) return false;
    return (h->magic == HIST_MAGIC) && (h->n <= DECLOG_HIST) &&
           (h->size == sizeof(declog_histItem_t));
}

/* one pass over the items: their CRC against the header, or their load */
static bool histItems(uint32_t addr, const struct histHdr *h, bool load)
{
    uint16_t crc = 0xFFFF;
    for(uint8_t i = 0; i < h->n; i++)
    {
        uint32_t a = addr + sizeof(*h) + (uint32_t) i * h->size;
        if(nvm_devRead(&eflash, a, &histItemBuf, h->size) < 0) return false;
        if(load) declog_histLoadItem(histItemBuf.kind, &histItemBuf.e);
        else     crc = histCrc(crc, &histItemBuf, h->size);
    }
    return load || (crc == h->crc);
}

/* a sector the history may erase: ours (our magic in either sector, a cut
 * may have left one without a header) or still as the factory left it */
static bool histClaimable(uint32_t addr)
{
    struct histHdr h;
    if((nvm_devRead(&eflash, HIST_A, &h, sizeof(h)) >= 0) && (h.magic == HIST_MAGIC)) return true;
    if((nvm_devRead(&eflash, HIST_B, &h, sizeof(h)) >= 0) && (h.magic == HIST_MAGIC)) return true;

    uint8_t chk[64];
    for(uint32_t o = 0; o < SECTOR; o += sizeof(chk))
    {
        if(nvm_devRead(&eflash, addr + o, chk, sizeof(chk)) < 0) return false;
        for(size_t i = 0; i < sizeof(chk); i++)
            if((chk[i] != 0x00) && (chk[i] != 0xFF)) return false;
    }
    return true;
}

static void histMigrateEeep(void)
{
    struct histHdrOld h = { 0, 0 };
    if(nvm_read(1, 0, REC_OLD_HISTN, &h, sizeof(h)) < 0) return;
    if((h.n == 0) || (h.n > OLD_HIST_N) || (h.size != OLD_ITEM_SIZE)) return;

    uint8_t got = 0;
    for(uint8_t i = 0; i < h.n; i++)
    {
        memset(&histItemBuf, 0, sizeof(histItemBuf));
        if(nvm_read(1, 0, REC_OLD_HIST0 + i, &histItemBuf, OLD_ITEM_SIZE) < 0) break;
        declog_histLoadItem(histItemBuf.kind, &histItemBuf.e);
        got++;
    }
    if(got == 0) return;

    /* no flash write during the boot: the state task saves the history a
     * few seconds later, then shrinks the old records (declog_histNvmSave) */
    histOldPending = true;
    declog_histTouch();
}

/* once the items are safe in the new sectors, the old records may go */
static void histOldShrink(void)
{
    if(!histOldPending) return;
    histOldPending = false;
    uint8_t z = 0;
    for(uint16_t r = REC_OLD_HIST0; r <= REC_OLD_HISTN; r++)
        nvm_write(1, 0, r, &z, 1);
}

void declog_histNvmLoad(void)
{
    if(!storageOk) return;

    struct histHdr a, b;
    bool va = histHdrRead(HIST_A, &a);
    bool vb = histHdrRead(HIST_B, &b);

    /* newest copy first, the other one if its CRC fails */
    bool bFirst = vb && (!va || ((int32_t) (b.seq - a.seq) > 0));
    for(int k = 0; k < 2; k++)
    {
        bool useB = (k == 0) ? bFirst : !bFirst;
        if(!(useB ? vb : va)) continue;
        uint32_t addr = useB ? HIST_B : HIST_A;
        const struct histHdr *h = useB ? &b : &a;
        if(!histItems(addr, h, false)) continue;
        histItems(addr, h, true);
        histSeq = h->seq;
        histCur = addr;
        return;
    }

    histMigrateEeep();
}

int declog_histNvmSave(void)
{
    if(!storageOk) return -1;

    /* the sector not holding the copy in place */
    uint32_t addr = (histCur == HIST_A) ? HIST_B : HIST_A;
    if(!histClaimable(addr))
    {
        addr = (addr == HIST_A) ? HIST_B : HIST_A;
        if((addr == histCur) || !histClaimable(addr)) return -1;
    }
    if(nvm_devErase(&eflash, addr, SECTOR) < 0) return -1;

    uint8_t n = declog_histCount();
    if(n > DECLOG_HIST) n = DECLOG_HIST;
    uint16_t crc = 0xFFFF;
    uint8_t  k   = 0;
    for(uint8_t i = 0; i < n; i++)
    {
        if(!declog_histAt(i, &histItemBuf)) break;
        /* a frame received before the GPS gave the time gets dated now */
        histItemBuf.e.utc = declog_entryUtc(&histItemBuf.e);
        uint32_t a = addr + sizeof(struct histHdr) + (uint32_t) k * sizeof(histItemBuf);
        if(nvm_devWrite(&eflash, a, &histItemBuf, sizeof(histItemBuf)) < 0) return -1;
        crc = histCrc(crc, &histItemBuf, sizeof(histItemBuf));
        k++;
    }

    /* header last: it validates the items already in place */
    struct histHdr h = { HIST_MAGIC, histSeq + 1, k, 0,
                         (uint16_t) sizeof(declog_histItem_t), crc, 0 };
    if(nvm_devWrite(&eflash, addr, &h, sizeof(h)) < 0) return -1;
    histSeq = h.seq;
    histCur = addr;
    histOldShrink();
    return 0;
}

bool rd55_nvmReady(void)
{
    return storageOk;
}

/* RM-08: the factory calibration (0xF000 - 0xF3FF: power, PA gain), read
 * even with the storage off: a read changes nothing */
int rm08_calRead(uint32_t address, void *data, size_t len)
{
    if(!calOk) return -1;
    if((address < 0xF000u) || (address + len > 0xF400u)) return -1;
    return (nvm_devRead(&rawFlash, address, data, len) < 0) ? -1 : 0;
}

int rd55_flashRead(uint32_t address, void *data, size_t len)
{
    if(!flashOk) return -1;
    if((address >= FLASH_SIZE) || (len > (FLASH_SIZE - address))) return -1;
    return (nvm_devRead(&rawFlash, address, data, len) < 0) ? -1 : 0;
}

void nvm_terminate()
{
    if(storageOk) eeep_terminate(&eeep);
    storageOk = false;
}

void nvm_readCalibData(void *buf)
{
    (void) buf;
}

void nvm_readHwInfo(hwInfo_t *info)
{
    (void) info;
}

/*
 * Text of the APRS beacon. It lives in RAM here, set by the UI; the record is
 * written by the thread that saves the settings (the emulated EEPROM is not
 * made for two writers), which nvm_extraHash() wakes up when the text changes.
 */
static char     aprsText[RD55_APRS_TEXT_LEN + 1];
static uint16_t aprsTextCrc = 0;        /* of what the flash holds */

const char *rd55_aprsText(void)
{
    return aprsText;
}

void rd55_aprsTextSet(const char *text)
{
    char t[RD55_APRS_TEXT_LEN + 1];
    memset(t, 0, sizeof(t));
    if(text != NULL) strncpy(t, text, RD55_APRS_TEXT_LEN);
    memcpy(aprsText, t, sizeof(aprsText));
}

/* recipient of the APRS reports ("MsgTo"): the RAM copy lives in
 * rtx/aprsmsg.c, loaded and saved here next to the beacon text */
static uint16_t msgToCrc = 0;           /* of what the flash holds */

static uint16_t msgToRamCrc(void)
{
    char t[APRSMSG_TO_LEN + 1];
    memset(t, 0, sizeof(t));
    strncpy(t, aprsmsg_to(), APRSMSG_TO_LEN);
    return crc_ccitt(t, sizeof(t));
}

static void msgDirRam(char *t)      /* APRSMSG_DIR_N x (TO_LEN + 1) bytes */
{
    for(uint8_t i = 0; i < APRSMSG_DIR_N; i++)
    {
        char *e = t + (size_t) i * (APRSMSG_TO_LEN + 1);
        memset(e, 0, APRSMSG_TO_LEN + 1);
        strncpy(e, aprsmsg_dirEntry(i), APRSMSG_TO_LEN);
    }
}

static uint16_t msgDirRamCrc(void)
{
    char t[APRSMSG_DIR_N * (APRSMSG_TO_LEN + 1)];
    msgDirRam(t);
    return crc_ccitt(t, sizeof(t));
}

static uint16_t msgDirCrc = 0;          /* of what the flash holds */

uint16_t nvm_extraHash(void)
{
    uint16_t a = crc_ccitt(aprsText, sizeof(aprsText));
    uint16_t b = msgToRamCrc();
    uint16_t c = msgDirRamCrc();
    return (uint16_t) (a ^ (uint16_t) ((b << 1) | (b >> 15))
                         ^ (uint16_t) ((c << 2) | (c >> 14)));
}

static void aprsTextLoad(void)
{
    char t[RD55_APRS_TEXT_LEN + 1];
    memset(aprsText, 0, sizeof(aprsText));
    if(storageOk && (nvm_read(1, 0, REC_APRSTEXT, t, sizeof(t)) >= 0))
    {
        t[RD55_APRS_TEXT_LEN] = '\0';
        // printable characters only: anything else is not a text of ours
        bool ok = true;
        for(size_t i = 0; t[i] != '\0'; i++)
            if((t[i] < 0x20) || (t[i] > 0x7E)) ok = false;
        if(ok) rd55_aprsTextSet(t);
    }
    aprsTextCrc = crc_ccitt(aprsText, sizeof(aprsText));
}

static int aprsTextSave(void)
{
    char t[RD55_APRS_TEXT_LEN + 1];
    memcpy(t, aprsText, sizeof(t));
    uint16_t crc = crc_ccitt(t, sizeof(t));
    if(crc == aprsTextCrc) return 0;
    if(nvm_write(1, 0, REC_APRSTEXT, t, sizeof(t)) < 0) return -1;
    aprsTextCrc = crc;
    return 0;
}

static void msgToLoad(void)
{
    char t[APRSMSG_TO_LEN + 1];
    if(storageOk && (nvm_read(1, 0, REC_MSGTO, t, sizeof(t)) >= 0))
    {
        t[APRSMSG_TO_LEN] = '\0';
        bool ok = true;
        for(size_t i = 0; t[i] != '\0'; i++)
            if((t[i] < 0x20) || (t[i] > 0x7E)) ok = false;
        if(ok) aprsmsg_setTo(t);
    }
    msgToCrc = msgToRamCrc();
}

static void msgDirLoad(void)
{
    char t[APRSMSG_DIR_N * (APRSMSG_TO_LEN + 1)];
    if(storageOk && (nvm_read(1, 0, REC_MSGDIR, t, sizeof(t)) >= 0))
    {
        for(uint8_t i = 0; i < APRSMSG_DIR_N; i++)
        {
            char *e = t + (size_t) i * (APRSMSG_TO_LEN + 1);
            e[APRSMSG_TO_LEN] = '\0';
            bool ok = true;
            for(size_t k = 0; e[k] != '\0'; k++)
                if((e[k] < 0x20) || (e[k] > 0x7E)) ok = false;
            if(ok) aprsmsg_dirSet(i, e);
        }
    }
    msgDirCrc = msgDirRamCrc();
}

static int msgDirSave(void)
{
    char t[APRSMSG_DIR_N * (APRSMSG_TO_LEN + 1)];
    msgDirRam(t);
    uint16_t crc = crc_ccitt(t, sizeof(t));
    if(crc == msgDirCrc) return 0;
    if(nvm_write(1, 0, REC_MSGDIR, t, sizeof(t)) < 0) return -1;
    msgDirCrc = crc;
    return 0;
}

static int msgToSave(void)
{
    char t[APRSMSG_TO_LEN + 1];
    memset(t, 0, sizeof(t));
    strncpy(t, aprsmsg_to(), APRSMSG_TO_LEN);
    uint16_t crc = crc_ccitt(t, sizeof(t));
    if(crc == msgToCrc) return 0;
    if(nvm_write(1, 0, REC_MSGTO, t, sizeof(t)) < 0) return -1;
    msgToCrc = crc;
    return 0;
}

/* RM-08: the list of the Bluetooth headsets known to the radio, kept by
 * bt_RM08.c; written only when it changes */
int rm08_btKnownLoad(void *buf, size_t len)
{
    if(!storageOk || !layoutOk) return -1;
    return (nvm_read(1, 0, REC_BTDEV, buf, len) < 0) ? -1 : 0;
}
int rm08_btKnownSave(const void *buf, size_t len)
{
    if(!storageOk || !layoutOk) return -1;
    return (nvm_write(1, 0, REC_BTDEV, buf, len) < 0) ? -1 : 0;
}

int nvm_readVfoChannelData(channel_t *channel)
{
    if(!storageOk || !layoutOk) return -1;

    memset(channel, 0x00, sizeof(channel_t));
    if(nvm_read(1, 0, REC_VFO, channel, sizeof(channel_t)) < 0) return -1;
    vfoCrc = crc_ccitt(channel, sizeof(channel_t));
    return 0;
}

int nvm_readVfoOther(vfoMem_t *vfo)
{
    if(!storageOk || !layoutOk) return -1;

    memset(vfo, 0x00, sizeof(vfoMem_t));
    if(nvm_read(1, 0, REC_VFO_B, vfo, sizeof(vfoMem_t)) < 0) return -1;
    vfoBCrc = crc_ccitt(vfo, sizeof(vfoMem_t));
    return 0;
}

/* RM-08, VFO C: same rules as VFO B, its own record */
static uint16_t vfoCCrc = 0;

int nvm_readVfoThird(vfoMem_t *vfo)
{
    if(!storageOk || !layoutOk) return -1;

    memset(vfo, 0x00, sizeof(vfoMem_t));
    if(nvm_read(1, 0, REC_VFO_C, vfo, sizeof(vfoMem_t)) < 0) return -1;
    vfoCCrc = crc_ccitt(vfo, sizeof(vfoMem_t));
    return 0;
}

int nvm_writeVfoThird(const vfoMem_t *vfo)
{
    if(!storageOk || !layoutOk) return -1;

    uint16_t crc = crc_ccitt(vfo, sizeof(vfoMem_t));
    if(crc == vfoCCrc) return 0;
    if(nvm_write(1, 0, REC_VFO_C, vfo, sizeof(vfoMem_t)) < 0) return -1;
    vfoCCrc = crc;
    return 0;
}

/* RM-08, the HF screen: its own record, checked by its magic, version
 * and number of bands */
static uint16_t hfCrc = 0;

int nvm_readHf(hfMem_t *m)
{
    if(!storageOk || !layoutOk) return -1;

    memset(m, 0x00, sizeof(hfMem_t));
    if(nvm_read(1, 0, REC_HF, m, sizeof(hfMem_t)) < 0) return -1;
    if((m->magic != HFMEM_MAGIC) || (m->version != HFMEM_VERSION) || (m->nbands != HFMEM_BANDS))
        return -1;
    hfCrc = crc_ccitt(m, sizeof(hfMem_t));
    return 0;
}

int nvm_writeHf(const hfMem_t *m)
{
    if(!storageOk || !layoutOk) return -1;

    uint16_t crc = crc_ccitt(m, sizeof(hfMem_t));
    if(crc == hfCrc) return 0;
    if(nvm_write(1, 0, REC_HF, m, sizeof(hfMem_t)) < 0) return -1;
    hfCrc = crc;
    return 0;
}

int nvm_readSettings(settings_t *settings)
{
    if(!storageOk || !layoutOk) return -1;

    memset(settings, 0x00, sizeof(settings_t));
    if(nvm_read(1, 0, REC_SETTINGS, settings, sizeof(settings_t)) < 0) return -1;
    settingsCrc = crc_ccitt(settings, sizeof(settings_t));
    return 0;
}

int nvm_writeSettingsAndVfos(const settings_t *settings, const channel_t *vfo,
                             const vfoMem_t *other)
{
    if(!storageOk) return -1;

    int ret = 0;
    bool fresh = !layoutOk;     /* nothing valid stored yet: write everything */

    if(fresh)
    {
        const struct layout l =
        {
            .magic        = LAYOUT_MAGIC,
            .settingsSize = sizeof(settings_t),
            .channelSize  = sizeof(channel_t),
            .vfoMemSize   = sizeof(vfoMem_t),
            .pad          = 0
        };
        if(nvm_write(1, 0, REC_LAYOUT, &l, sizeof(l)) < 0) return -1;
        layoutOk = true;
    }

    uint16_t crc = crc_ccitt(vfo, sizeof(channel_t));
    if(fresh || (crc != vfoCrc))
    {
        if(nvm_write(1, 0, REC_VFO, vfo, sizeof(channel_t)) < 0) ret = -1;
        else vfoCrc = crc;
    }

    if(other != NULL)
    {
        crc = crc_ccitt(other, sizeof(vfoMem_t));
        if(fresh || (crc != vfoBCrc))
        {
            if(nvm_write(1, 0, REC_VFO_B, other, sizeof(vfoMem_t)) < 0) ret = -1;
            else vfoBCrc = crc;
        }
    }

    crc = crc_ccitt(settings, sizeof(settings_t));
    if(fresh || (crc != settingsCrc))
    {
        if(nvm_write(1, 0, REC_SETTINGS, settings, sizeof(settings_t)) < 0) ret = -1;
        else settingsCrc = crc;
    }

    if(aprsTextSave() < 0) ret = -1;
    if(msgToSave() < 0) ret = -1;
    if(msgDirSave() < 0) ret = -1;
    return ret;
}

int nvm_writeSettingsAndVfo(const settings_t *settings, const channel_t *vfo)
{
    return nvm_writeSettingsAndVfos(settings, vfo, NULL);
}

int nvm_writeSettings(const settings_t *settings)
{
    if(!storageOk || !layoutOk) return -1;

    int ret = aprsTextSave();
    if(msgToSave() < 0) ret = -1;
    if(msgDirSave() < 0) ret = -1;
    uint16_t crc = crc_ccitt(settings, sizeof(settings_t));
    if(crc == settingsCrc) return ret;
    if(nvm_write(1, 0, REC_SETTINGS, settings, sizeof(settings_t)) < 0) return -1;
    settingsCrc = crc;
    return ret;
}

/* ------------------------------------------------------- picture area -- */

static const uint8_t imgMark[8] = { 'R', 'D', '5', '5', 'I', 'M', 'G', '1' };
static uint32_t      imgOpen    = 0;        /* bytes erased for the picture being written */

static bool inImg(uint32_t off, size_t len)
{
    return (len != 0) && (len <= RD55_IMG_SIZE) && (off <= (RD55_IMG_SIZE - len));
}

static bool markAt(uint32_t address)
{
    uint8_t m[sizeof(imgMark)];
    if(nvm_devRead(&rawFlash, address, m, sizeof(m)) < 0) return false;
    return memcmp(m, imgMark, sizeof(m)) == 0;
}

static bool imgClaimed(void)
{
    return markAt(IMG_MARK);
}

static int imgMark_write(void)
{
    if(nvm_devErase(&rawFlash, IMG_MARK, SECTOR) < 0) return -EIO;
    if(nvm_devWrite(&rawFlash, IMG_MARK, imgMark, sizeof(imgMark)) < 0) return -EIO;
    return imgClaimed() ? 0 : -EIO;
}

/* Takes the area: only when nothing but 0x00 or 0xFF is in it */
static int imgClaim(void)
{
    for(uint32_t a = IMG_START; a < IMG_END; a += 64)
    {
        uint8_t buf[64];
        if(nvm_devRead(&rawFlash, a, buf, sizeof(buf)) < 0) return -EIO;
        for(size_t i = 0; i < sizeof(buf); i++)
            if((buf[i] != 0x00) && (buf[i] != 0xFF)) return -EACCES;
    }

    return imgMark_write();
}

int rd55_imgRead(uint32_t off, void *data, size_t len)
{
    if(!areaOk || !inImg(off, len)) return -1;
    return (nvm_devRead(&rawFlash, IMG_START + off, data, len) < 0) ? -1 : 0;
}

/* ------------------------------------------------- picture received ----- */

/* bytes of pixels whose sectors are erased and still unwritten */
static uint32_t rxiErased = 0;

int rd55_rxImgInfo(rd55_rxImgHdr_t *out)
{
    if(!flashOk || (out == NULL)) return -EACCES;
    if(nvm_devRead(&rawFlash, RXI_START, out, sizeof(*out)) < 0) return -EIO;
    if(out->magic != RD55_RXIMG_MAGIC) return -ENOENT;
    if((out->w == 0) || (out->w > RD55_RXIMG_W) ||
       (out->h == 0) || (out->h > RD55_RXIMG_H)) return -ENOENT;
    return 0;
}

int rd55_rxImgRead(uint32_t off, void *data, size_t len)
{
    if(!flashOk || (data == NULL) || (len == 0)) return -EACCES;
    if((off > RD55_RXIMG_PIX) || (len > (RD55_RXIMG_PIX - off))) return -EACCES;
    if(nvm_devRead(&rawFlash, RXI_START + RXI_PIX_OFF + off, data, len) < 0) return -EIO;
    return 0;
}

int32_t rd55_rxImgErase(uint32_t upTo, bool restart)
{
    if(!flashOk) return -1;
    if(restart)
    {
        /* the header goes first: the picture it describes is gone */
        if(nvm_devErase(&rawFlash, RXI_START, SECTOR) < 0) return -1;
        rxiErased = 0;
        return 0;
    }
    if(upTo > RD55_RXIMG_PIX) upTo = RD55_RXIMG_PIX;
    if(rxiErased >= upTo) return (int32_t) rxiErased;
    /* one sector per call: ~45 ms, the caller comes back */
    if(nvm_devErase(&rawFlash, RXI_START + RXI_PIX_OFF + rxiErased, SECTOR) < 0) return -1;
    rxiErased += SECTOR;
    return (int32_t) rxiErased;
}

int rd55_rxImgWrite(uint32_t off, const void *data, size_t len)
{
    if(!flashOk || (data == NULL) || (len == 0)) return -EACCES;
    if((off > RD55_RXIMG_PIX) || (len > (RD55_RXIMG_PIX - off))) return -EACCES;
    if((off + len) > rxiErased) return -EACCES;         /* not erased yet */
    if(nvm_devWrite(&rawFlash, RXI_START + RXI_PIX_OFF + off, data, len) < 0) return -EIO;
    return 0;
}

int rd55_rxImgFinish(const rd55_rxImgHdr_t *hdr)
{
    if(!flashOk || (hdr == NULL)) return -EACCES;
    if(hdr->magic != RD55_RXIMG_MAGIC) return -EINVAL;
    if(nvm_devWrite(&rawFlash, RXI_START, hdr, sizeof(*hdr)) < 0) return -EIO;
    return 0;
}

/* the reduced copy of the picture received, for the screen. Not right
 * after the satellites: the flash of a radio of the family holds stock data
 * at 0x07F000 - 0x082FFF (dump of 18/12/2026), and its code names 0x08EA00;
 * 0x083000 - 0x08CFFF is blank in that dump. */
#define RXT_START    0x083000u
#define RXT_END      (RXT_START + RD55_RXTHUMB_SIZE)
_Static_assert(RXT_START >= SAT_END,   "thumbnail overlaps the satellite table");
_Static_assert(RXT_END   <= 0x08E000u, "thumbnail overlaps stock data");
_Static_assert((RD55_RXTHUMB_SIZE % SECTOR) == 0, "thumbnail not sector aligned");

int rd55_rxThumbErase(uint8_t sector)
{
    if(!flashOk || (sector >= (RD55_RXTHUMB_SIZE / SECTOR))) return -EACCES;
    return (nvm_devErase(&rawFlash, RXT_START + (uint32_t) sector * SECTOR, SECTOR) < 0) ? -EIO : 0;
}

int rd55_rxThumbWrite(uint32_t off, const void *data, size_t len)
{
    if(!flashOk || (data == NULL) || (len == 0)) return -EACCES;
    if((off > RD55_RXTHUMB_SIZE) || (len > (RD55_RXTHUMB_SIZE - off))) return -EACCES;
    return (nvm_devWrite(&rawFlash, RXT_START + off, data, len) < 0) ? -EIO : 0;
}

int rd55_rxThumbRead(uint32_t off, void *data, size_t len)
{
    if(!flashOk || (data == NULL) || (len == 0)) return -EACCES;
    if((off > RD55_RXTHUMB_SIZE) || (len > (RD55_RXTHUMB_SIZE - off))) return -EACCES;
    return (nvm_devRead(&rawFlash, RXT_START + off, data, len) < 0) ? -EIO : 0;
}

int rd55_imgBegin(uint32_t len)
{
    imgOpen = 0;
    if(!areaOk || !inImg(0, len)) return -EACCES;

    if(!imgClaimed())
    {
        int ret = imgClaim();
        if(ret < 0) return ret;
    }

    uint32_t size = ((len + SECTOR - 1) / SECTOR) * SECTOR;
    if(nvm_devErase(&rawFlash, IMG_START, size) < 0) return -EIO;
    imgOpen = len;
    return 0;
}

int rd55_imgWrite(uint32_t off, const void *data, size_t len)
{
    /* only inside what rd55_imgBegin() erased */
    if(!areaOk || !inImg(off, len) || (len > imgOpen) || (off > (imgOpen - len))) return -EACCES;

    uint32_t address = IMG_START + off;
    if(nvm_devWrite(&rawFlash, address, data, len) < 0) return -EIO;

    /* read back */
    const uint8_t *src = (const uint8_t *) data;
    while(len > 0)
    {
        uint8_t chk[32];
        size_t  n = (len > sizeof(chk)) ? sizeof(chk) : len;
        if(nvm_devRead(&rawFlash, address, chk, n) < 0) return -EIO;
        if(memcmp(chk, src, n) != 0) return -EIO;
        address += n;
        src     += n;
        len     -= n;
    }
    return 0;
}

/* -------------------------------------- SSB patch and satellite areas -- */
/*
 * Two areas of their own, outside the window, under the same rules: read
 * anywhere inside; erased only when ours (the 4 bytes of `magic` at the
 * start: a cut during an install leaves them, the rest unfinished) or still
 * blank (nothing but 0x00 / 0xFF); every write read back.
 */
static int areaRead(uint32_t start, uint32_t end, uint32_t off, void *data, size_t len)
{
    if(!areaOk || !inRange(start + off, len, start, end)) return -EACCES;
    return (nvm_devRead(&rawFlash, start + off, data, len) < 0) ? -EIO : 0;
}

static int areaErase(uint32_t start, uint32_t end, const uint8_t magic[4])
{
    if(!areaOk) return -EACCES;

    uint8_t m[4];
    if(nvm_devRead(&rawFlash, start, m, sizeof(m)) < 0) return -EIO;
    if(memcmp(m, magic, sizeof(m)) != 0)
    {
        for(uint32_t a = start; a < end; a += 64)
        {
            uint8_t buf[64];
            if(nvm_devRead(&rawFlash, a, buf, sizeof(buf)) < 0) return -EIO;
            for(size_t i = 0; i < sizeof(buf); i++)
                if((buf[i] != 0x00) && (buf[i] != 0xFF)) return -EACCES;
        }
    }
    return (nvm_devErase(&rawFlash, start, end - start) < 0) ? -EIO : 0;
}

static int areaWrite(uint32_t start, uint32_t end, uint32_t off, const void *data, size_t len)
{
    if(!areaOk || !inRange(start + off, len, start, end)) return -EACCES;

    uint32_t address = start + off;
    if(nvm_devWrite(&rawFlash, address, data, len) < 0) return -EIO;

    /* read back */
    const uint8_t *src = (const uint8_t *) data;
    while(len > 0)
    {
        uint8_t chk[32];
        size_t  n = (len > sizeof(chk)) ? sizeof(chk) : len;
        if(nvm_devRead(&rawFlash, address, chk, n) < 0) return -EIO;
        if(memcmp(chk, src, n) != 0) return -EIO;
        address += n;
        src     += n;
        len     -= n;
    }
    return 0;
}

int rm08_ssbRead(uint32_t off, void *data, size_t len)
{
    return areaRead(SSB_START, SSB_END, off, data, len);
}

int rm08_ssbErase(const uint8_t magic[4])
{
    return areaErase(SSB_START, SSB_END, magic);
}

int rm08_ssbWrite(uint32_t off, const void *data, size_t len)
{
    return areaWrite(SSB_START, SSB_END, off, data, len);
}

int rm08_satRead(uint32_t off, void *data, size_t len)
{
    return areaRead(SAT_START, SAT_END, off, data, len);
}

int rm08_satErase(const uint8_t magic[4])
{
    return areaErase(SAT_START, SAT_END, magic);
}

int rm08_satWrite(uint32_t off, const void *data, size_t len)
{
    return areaWrite(SAT_START, SAT_END, off, data, len);
}
