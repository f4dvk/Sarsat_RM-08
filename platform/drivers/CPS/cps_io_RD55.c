/***************************************************************************
 *   Baofeng RD-55 Pro: memory channels, created from the radio.           *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

/*
 * The channels live in the external SPI flash, in the 48 KB partition that
 * nvmem_RD55.c opens for them inside its protected write window (every write
 * and erase goes through its address guard, nothing here can reach the data
 * of the stock firmware).
 *
 * Layout: 12 sectors of 4 KB. Each sector starts with an 8 byte header (magic)
 * followed by 39 slots of 104 bytes, one channel per slot:
 *
 *   state  1 byte   0xFF free, 0x7F being written, 0x0F valid, 0x00 deleted
 *   rsv    1 byte   0xFF
 *   key    2 bytes  order of the channel in the list (ascending)
 *   seq    2 bytes  write counter: the newest of two slots with the same key
 *   crc    2 bytes  CRC-CCITT of key, seq and the channel
 *   channel_t       94 bytes
 *
 * A NOR flash only clears bits without an erase, so nothing is ever rewritten
 * in place: a channel is written to a free slot and its state byte is set
 * last, the slot it replaces is then marked deleted. One sector's worth of
 * free slots is kept in reserve; when a write would go below it, the sector
 * with the most deleted slots is cleaned: its valid slots are moved to free
 * slots elsewhere and it is erased. A power cut at any point leaves either
 * the old or the new channel, and at worst a stale copy that the next start
 * removes.
 *
 * The list seen by the UI is the valid channels in key order, numbered from 0
 * without holes: a new channel goes to the end, deleting one moves the
 * following ones up.
 *
 * The APRS channel (position RD55_APRS_POS, number 200) is apart: stored under
 * a key of its own and never in that list, read as 144.800 MHz as long as
 * nothing was stored. Its name is always "APRS".
 */

#include "interfaces/cps_io.h"
#include "core/nvmem_access.h"
#include "core/crc.h"
#include "core/cps.h"
#include "drivers/NVM/nvmem_RD55.h"
#include <string.h>
#include <stdbool.h>
#include <stddef.h>

#define SECTOR        4096u
#define N_SECTORS     (RD55_CH_AREA_SIZE / SECTOR)
#define SEC_HDR       8u
#define SLOT_HDR      8u
#define SLOT_SIZE     ((SLOT_HDR + sizeof(channel_t) + 7u) & ~7u)
#define SLOTS_PER_SEC ((SECTOR - SEC_HDR) / SLOT_SIZE)
#define N_SLOTS       (N_SECTORS * SLOTS_PER_SEC)

#define ST_FREE       0xFF
#define ST_BUSY       0x7F
#define ST_VALID      0x0F
#define ST_DELETED    0x00

#define NO_SLOT       0xFFFF
#define APRS_KEY      0xFFFF        /* never the key of a channel of the list */
#define APRS_DEF_HZ   144800000u

_Static_assert(SLOTS_PER_SEC >= 8, "channel too large for this layout");
_Static_assert((N_SECTORS - 1) * SLOTS_PER_SEC >= 2 * RD55_MAX_CHANNELS,
               "not enough room: the cleaning could find nothing to reclaim");

static const uint8_t secMagic[SEC_HDR] = { 'R', '5', 'C', 'H', 0x01, 0xFF, 0xFF, 0xFF };

struct slotHdr
{
    uint8_t  state;
    uint8_t  rsv;
    uint16_t key;
    uint16_t seq;
    uint16_t crc;
};

_Static_assert(sizeof(struct slotHdr) == SLOT_HDR, "slot header layout");

/* the valid channels, in key order */
static struct { uint16_t key; uint16_t slot; } list[RD55_MAX_CHANNELS];
static uint16_t count   = 0;
static uint16_t nextSeq = 0;
static bool     ready   = false;

/* the APRS channel: its slot (NO_SLOT: never stored) and, for the transmit
 * side, its frequency kept in RAM */
static uint16_t          aprsSlot = NO_SLOT;
static volatile uint32_t aprsTxHz = APRS_DEF_HZ;
static volatile uint32_t aprsRxHz = APRS_DEF_HZ;
static volatile uint32_t aprsPwr  = 1000;       // mW, low until read

static void aprsFix(channel_t *ch)
{
    memset(ch->name, 0, sizeof(ch->name));
    memcpy(ch->name, "APRS", 4);
}

static int rd(uint32_t off, void *buf, size_t len)
{
    return nvm_read(RD55_CH_NVM_AREA, RD55_CH_NVM_PART, off, buf, len);
}

static int wr(uint32_t off, const void *buf, size_t len)
{
    return nvm_write(RD55_CH_NVM_AREA, RD55_CH_NVM_PART, off, buf, len);
}

static uint32_t slotOff(uint16_t slot)
{
    return (slot / SLOTS_PER_SEC) * SECTOR + SEC_HDR + (slot % SLOTS_PER_SEC) * SLOT_SIZE;
}

static uint16_t slotCrc(const struct slotHdr *h, const channel_t *ch)
{
    /* static buffers here and below: only the UI thread uses the channels,
     * and its stack is small */
    static uint8_t buf[4 + sizeof(channel_t)];
    memcpy(buf, &h->key, 2);
    memcpy(buf + 2, &h->seq, 2);
    memcpy(buf + 4, ch, sizeof(channel_t));
    return crc_ccitt(buf, sizeof(buf));
}

/* is every byte of [off, off + len) equal to v */
static bool areaIs(uint32_t off, size_t len, uint8_t v)
{
    static uint8_t buf[52];
    while(len > 0)
    {
        size_t n = (len > sizeof(buf)) ? sizeof(buf) : len;
        if(rd(off, buf, n) < 0) return false;
        for(size_t i = 0; i < n; i++)
            if(buf[i] != v) return false;
        off += n;
        len -= n;
    }
    return true;
}

static bool secHasMagic(uint16_t sec)
{
    uint8_t h[SEC_HDR];
    if(rd(sec * SECTOR, h, sizeof(h)) < 0) return false;
    return memcmp(h, secMagic, sizeof(h)) == 0;
}

static int secFormat(uint16_t sec)
{
    /* the magic goes first: an erase cut by a power loss must not leave a
     * sector that still looks formatted with half erased slots */
    static const uint8_t zero[SEC_HDR] = { 0 };
    wr(sec * SECTOR, zero, sizeof(zero));
    int ret = nvm_erase(RD55_CH_NVM_AREA, RD55_CH_NVM_PART, sec * SECTOR, SECTOR);
    if(ret < 0) return ret;
    return wr(sec * SECTOR, secMagic, sizeof(secMagic));
}

static bool slotBlank(uint16_t slot)
{
    return areaIs(slotOff(slot), SLOT_SIZE, 0xFF);
}

static int slotState(uint16_t slot, struct slotHdr *h)
{
    return rd(slotOff(slot), h, sizeof(*h));
}

static void slotKill(uint16_t slot)
{
    const uint8_t dead = ST_DELETED;
    wr(slotOff(slot), &dead, 1);
}

/* newer of two sequence numbers, with wrap-around */
static bool seqNewer(uint16_t a, uint16_t b)
{
    return (int16_t) (a - b) > 0;
}

static void listInsert(uint16_t key, uint16_t slot)
{
    uint16_t i = count;
    while((i > 0) && (list[i - 1].key > key))
    {
        list[i] = list[i - 1];
        i--;
    }
    list[i].key  = key;
    list[i].slot = slot;
    count++;
}

static int listFind(uint16_t key)
{
    for(uint16_t i = 0; i < count; i++)
        if(list[i].key == key) return i;
    return -1;
}

/* a valid slot found at start: into the list, or deleted when it is an older
 * or duplicate copy of a channel already there */
static void scanAdd(uint16_t slot, const struct slotHdr *h)
{
    if(h->key == APRS_KEY)
    {
        struct slotHdr other;
        if(aprsSlot == NO_SLOT) aprsSlot = slot;
        else if((slotState(aprsSlot, &other) >= 0) && seqNewer(h->seq, other.seq))
        {
            slotKill(aprsSlot);
            aprsSlot = slot;
        }
        else slotKill(slot);
        return;
    }

    int i = listFind(h->key);
    if(i < 0)
    {
        if(count < RD55_USER_CHANNELS) listInsert(h->key, slot);
        else slotKill(slot);
        return;
    }
    struct slotHdr other;
    if((slotState(list[i].slot, &other) >= 0) && seqNewer(h->seq, other.seq))
    {
        slotKill(list[i].slot);
        list[i].slot = slot;
    }
    else slotKill(slot);
}

static bool scan(void)
{
    count    = 0;
    aprsSlot = NO_SLOT;
    bool     haveSeq = false;
    uint16_t top = 0;

    for(uint16_t slot = 0; slot < N_SLOTS; slot++)
    {
        struct slotHdr h;
        if(slotState(slot, &h) < 0) return false;
        if(h.state != ST_VALID) continue;

        channel_t ch;
        if(rd(slotOff(slot) + SLOT_HDR, &ch, sizeof(ch)) < 0) return false;
        if(slotCrc(&h, &ch) != h.crc)
        {
            slotKill(slot);         /* damaged: never shown, reclaimed later */
            continue;
        }
        if(!haveSeq || seqNewer(h.seq, top)) { top = h.seq; haveSeq = true; }
        scanAdd(slot, &h);
    }
    nextSeq = haveSeq ? (uint16_t) (top + 1) : 0;
    return true;
}

/*
 * Area check and format. A sector without the magic is erased and gets it
 * when the area already belongs to this driver (a cleaning cut by a power
 * loss: its channels were copied before the erase started). An area that was
 * never formatted is only taken when it is untouched, all 0x00 as left by the
 * factory or all 0xFF.
 */
static bool prepare(void)
{
    bool any = false;
    for(uint16_t s = 0; s < N_SECTORS; s++)
        if(secHasMagic(s)) { any = true; break; }

    if(!any)
    {
        uint8_t first;
        if(rd(0, &first, 1) < 0) return false;
        if((first != 0x00) && (first != 0xFF)) return false;
        if(!areaIs(0, RD55_CH_AREA_SIZE, first)) return false;
    }

    for(uint16_t s = 0; s < N_SECTORS; s++)
    {
        if(secHasMagic(s)) continue;
        if(secFormat(s) < 0) return false;
    }
    return true;
}

/* slot counts of a sector, from the state bytes: free, valid, and garbage
 * (deleted, or left busy by a power cut) */
static void secCount(uint16_t sec, uint16_t *freeN, uint16_t *garbage, uint16_t *valid)
{
    *freeN = *garbage = *valid = 0;
    for(uint16_t i = 0; i < SLOTS_PER_SEC; i++)
    {
        uint16_t slot = (uint16_t) (sec * SLOTS_PER_SEC + i);
        struct slotHdr h;
        if(slotState(slot, &h) < 0) { (*garbage)++; continue; }
        if(h.state == ST_VALID) (*valid)++;
        else if(h.state == ST_FREE) (*freeN)++;
        else (*garbage)++;
    }
}

/* first usable free slot of a sector, NO_SLOT when it has none. A slot whose
 * state says free but that is not blank is not trusted: marked deleted. */
static uint16_t secFreeSlot(uint16_t sec)
{
    for(uint16_t i = 0; i < SLOTS_PER_SEC; i++)
    {
        uint16_t slot = (uint16_t) (sec * SLOTS_PER_SEC + i);
        struct slotHdr h;
        if(slotState(slot, &h) < 0) continue;
        if(h.state != ST_FREE) continue;
        if(slotBlank(slot)) return slot;
        slotKill(slot);
    }
    return NO_SLOT;
}

/* a free slot in any sector but `except` (NO_SLOT: any sector) */
static uint16_t anyFreeSlot(uint16_t except)
{
    for(uint16_t s = 0; s < N_SECTORS; s++)
    {
        if(s == except) continue;
        uint16_t slot = secFreeSlot(s);
        if(slot != NO_SLOT) return slot;
    }
    return NO_SLOT;
}

static int slotWrite(uint16_t slot, uint16_t key, uint16_t seq, const channel_t *ch)
{
    struct slotHdr h = { .state = ST_FREE, .rsv = 0xFF, .key = key, .seq = seq, .crc = 0 };
    h.crc = slotCrc(&h, ch);

    uint32_t off = slotOff(slot);
    const uint8_t busy = ST_BUSY, valid = ST_VALID;
    if(wr(off, &busy, 1) < 0) return -1;            /* first: no longer free */
    if(wr(off + SLOT_HDR, ch, sizeof(channel_t)) < 0) return -1;
    if(wr(off + 1, ((const uint8_t *) &h) + 1, SLOT_HDR - 1) < 0) return -1;
    if(wr(off, &valid, 1) < 0) return -1;           /* last: the slot now counts */
    return 0;
}

/*
 * Cleaning of a sector: its valid slots are moved one by one to free slots of
 * the other sectors (copy written, then the original marked deleted), then it
 * is erased. A power cut leaves at worst one channel in two identical slots,
 * which the next start reduces to one.
 */
static bool secClean(uint16_t victim)
{
    for(uint16_t i = 0; i < SLOTS_PER_SEC; i++)
    {
        uint16_t src = (uint16_t) (victim * SLOTS_PER_SEC + i);
        struct slotHdr h;
        static channel_t ch;
        if(slotState(src, &h) < 0) return false;
        if(h.state != ST_VALID) continue;
        if(rd(slotOff(src) + SLOT_HDR, &ch, sizeof(ch)) < 0) return false;
        if(slotCrc(&h, &ch) == h.crc)
        {
            uint16_t dst = anyFreeSlot(victim);
            if(dst == NO_SLOT) return false;
            if(slotWrite(dst, h.key, h.seq, &ch) < 0) { slotKill(dst); return false; }
            int li = listFind(h.key);
            if(h.key == APRS_KEY) { if(aprsSlot == src) aprsSlot = dst; }
            else if((li >= 0) && (list[li].slot == src)) list[li].slot = dst;
        }
        slotKill(src);
    }
    return secFormat(victim) >= 0;
}

/*
 * A free slot for a new write. At least one sector's worth of free slots is
 * kept in reserve: when a write would go below it, the sector with the most
 * garbage is cleaned first, which always fits in that reserve and gives its
 * garbage back as free slots.
 */
static uint16_t allocSlot(void)
{
    for(uint16_t tries = 0; tries < 2 * N_SECTORS + 2; tries++)
    {
        uint16_t total = 0, victim = NO_SLOT, worst = 0, fv = 0;
        uint16_t f[N_SECTORS], g[N_SECTORS], v[N_SECTORS];

        for(uint16_t s = 0; s < N_SECTORS; s++)
        {
            secCount(s, &f[s], &g[s], &v[s]);
            total = (uint16_t) (total + f[s]);
        }
        if(total > SLOTS_PER_SEC)
        {
            uint16_t slot = anyFreeSlot(NO_SLOT);
            if(slot != NO_SLOT) return slot;
            continue;               /* free slots that were not: counted again */
        }
        for(uint16_t s = 0; s < N_SECTORS; s++)
        {
            /* its valid slots must fit in the free slots of the others */
            if((g[s] > worst) && (v[s] <= (uint16_t) (total - f[s])))
            {
                worst  = g[s];
                victim = s;
                fv     = f[s];
            }
        }
        (void) fv;
        if(victim == NO_SLOT) return NO_SLOT;       /* full */
        if(!secClean(victim)) return NO_SLOT;
    }
    return NO_SLOT;
}

/* write a channel under a key, replacing the slot `old` (NO_SLOT: none) */
static int store(uint16_t key, const channel_t *ch, uint16_t *slotOut)
{
    uint16_t slot = allocSlot();
    if(slot == NO_SLOT) return -1;
    if(slotWrite(slot, key, nextSeq, ch) < 0)
    {
        slotKill(slot);
        return -1;
    }
    nextSeq++;
    *slotOut = slot;
    return 0;
}

int cps_open(char *cps_name)
{
    (void) cps_name;

    /* Always 0: with -1 the system would try to create a codeplug file. The
     * list is simply empty when the storage is not available. */
    ready    = false;
    count    = 0;
    aprsSlot = NO_SLOT;
    aprsTxHz = APRS_DEF_HZ;
    aprsRxHz = APRS_DEF_HZ;
    aprsPwr  = 1000;
    if(!rd55_nvmReady()) return 0;
    if(!prepare()) return 0;
    ready = scan();
    if(!ready) { count = 0; aprsSlot = NO_SLOT; }

    static channel_t ch;
    if(cps_readChannel(&ch, RD55_APRS_POS) == 0)
    {
        aprsTxHz = ch.tx_frequency;
        aprsRxHz = ch.rx_frequency;
        aprsPwr  = ch.power;
    }
    return 0;
}

void cps_close()
{
    ready    = false;
    count    = 0;
    aprsSlot = NO_SLOT;
}

int cps_create(char *cps_name)
{
    (void) cps_name;
    return -1;
}

static int slotRead(uint16_t slot, channel_t *channel)
{
    struct slotHdr h;
    if(slotState(slot, &h) < 0) return -1;
    if(rd(slotOff(slot) + SLOT_HDR, channel, sizeof(channel_t)) < 0) return -1;
    if((h.state != ST_VALID) || (slotCrc(&h, channel) != h.crc)) return -1;
    return 0;
}

int cps_readChannel(channel_t *channel, uint16_t pos)
{
    if(pos == RD55_APRS_POS)
    {
        /* always there, also without storage: 144.800 MHz when nothing
         * (readable) was stored */
        if(!ready || (aprsSlot == NO_SLOT) || (slotRead(aprsSlot, channel) < 0))
        {
            *channel = cps_getDefaultChannel();
            channel->rx_frequency = APRS_DEF_HZ;
            channel->tx_frequency = APRS_DEF_HZ;
        }
        aprsFix(channel);
        return 0;
    }

    if(!ready || (pos >= count)) return -1;
    return slotRead(list[pos].slot, channel);
}

/* replace the channel at a position of the list */
int cps_writeChannel(channel_t channel, uint16_t pos)
{
    if(pos == RD55_APRS_POS)
    {
        if(!ready) return -1;
        uint16_t slot;
        aprsFix(&channel);
        if(store(APRS_KEY, &channel, &slot) < 0) return -1;
        uint16_t old = aprsSlot;        /* read after: the cleaning may move it */
        aprsSlot = slot;
        if(old != NO_SLOT) slotKill(old);
        aprsTxHz = channel.tx_frequency;
        aprsRxHz = channel.rx_frequency;
        aprsPwr  = channel.power;
        return 0;
    }

    if(!ready || (pos >= count)) return -1;

    /* the cleaning may move the old slot: found again by its key afterwards */
    uint16_t key = list[pos].key, slot;
    if(store(key, &channel, &slot) < 0) return -1;
    int i = listFind(key);
    if(i < 0) return -1;
    uint16_t old = list[i].slot;
    list[i].slot = slot;
    slotKill(old);
    return 0;
}

/* add a channel: always at the end of the list, `pos` is not used */
int cps_insertChannel(channel_t channel, uint16_t pos)
{
    (void) pos;
    if(!ready || (count >= RD55_USER_CHANNELS)) return -1;

    uint16_t key = (count > 0) ? (uint16_t) (list[count - 1].key + 1) : 0;
    if(key == APRS_KEY) return -1;                  /* 65535 creations: not reached */
    uint16_t slot;
    if(store(key, &channel, &slot) < 0) return -1;
    listInsert(key, slot);
    return count - 1;
}

int cps_deleteChannel(channel_t channel, uint16_t pos)
{
    (void) channel;
    if(!ready || (pos >= count)) return -1;         /* the APRS channel: never */

    slotKill(list[pos].slot);
    for(uint16_t i = pos; i + 1 < count; i++) list[i] = list[i + 1];
    count--;
    return 0;
}

uint16_t cps_rd55_channelCount(void)
{
    return ready ? count : 0;
}

uint32_t cps_rd55_aprsTxFreq(void)
{
    return aprsTxHz;
}

uint32_t cps_rd55_aprsTxPower(void)
{
    return aprsPwr;
}

uint32_t cps_rd55_aprsRxFreq(void)
{
    return aprsRxHz;
}

bool cps_rd55_isAprsFreq(uint32_t rxHz)
{
    return rxHz == aprsRxHz;
}

/* Up / down through the list (channels 0..n-1, then the APRS channel),
 * wrapping around: up from the APRS channel goes back to the first one,
 * down from the first one to the APRS channel (user, 2026-11-28). */
uint16_t cps_rd55_step(uint16_t pos, int dir)
{
    uint16_t n = cps_rd55_channelCount();
    if(dir > 0)
    {
        if(pos == RD55_APRS_POS) return (n > 0) ? 0 : pos;
        return ((uint16_t) (pos + 1) < n) ? (uint16_t) (pos + 1) : RD55_APRS_POS;
    }
    if(pos == RD55_APRS_POS) return (n > 0) ? (uint16_t) (n - 1) : pos;
    if(pos >= n) return (n > 0) ? (uint16_t) (n - 1) : RD55_APRS_POS;
    return (pos > 0) ? (uint16_t) (pos - 1) : RD55_APRS_POS;
}

uint16_t cps_rd55_listPos(uint16_t idx)
{
    uint16_t n = cps_rd55_channelCount();
    if(idx < n) return idx;
    return (idx == n) ? RD55_APRS_POS : 0xFFFF;
}

/* Contacts and banks: none on this radio */

int cps_readContact(contact_t *contact, uint16_t pos)
{
    (void) contact; (void) pos;
    return -1;
}

int cps_readBankHeader(bankHdr_t *b_header, uint16_t pos)
{
    (void) b_header; (void) pos;
    return -1;
}

int cps_readBankData(uint16_t bank_pos, uint16_t pos)
{
    (void) bank_pos; (void) pos;
    return -1;
}

int cps_writeContact(contact_t contact, uint16_t pos)
{
    (void) contact; (void) pos;
    return -1;
}

int cps_writeBankHeader(bankHdr_t b_header, uint16_t pos)
{
    (void) b_header; (void) pos;
    return -1;
}

int cps_writeBankData(uint32_t ch, uint16_t bank_pos, uint16_t pos)
{
    (void) ch; (void) bank_pos; (void) pos;
    return -1;
}

int cps_insertContact(contact_t contact, uint16_t pos)
{
    (void) contact; (void) pos;
    return -1;
}

int cps_insertBankHeader(bankHdr_t b_header, uint16_t pos)
{
    (void) b_header; (void) pos;
    return -1;
}

int cps_insertBankData(uint32_t ch, uint16_t bank_pos, uint16_t pos)
{
    (void) ch; (void) bank_pos; (void) pos;
    return -1;
}

int cps_deleteContact(uint16_t pos)
{
    (void) pos;
    return -1;
}

int cps_deleteBankHeader(uint16_t pos)
{
    (void) pos;
    return -1;
}

int cps_deleteBankData(uint16_t bank_pos, uint16_t pos)
{
    (void) bank_pos; (void) pos;
    return -1;
}
