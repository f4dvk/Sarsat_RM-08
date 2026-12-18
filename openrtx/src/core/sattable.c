/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * sattable.c -- see core/sattable.h.
 */
#ifdef PLATFORM_RM08

#include <string.h>
#include <errno.h>
#include "core/sattable.h"
#include "core/crc.h"
#include "drivers/NVM/nvmem_RD55.h"

#define SPI_HDR     64u                         /* the table starts here */
#define TABLE_MAX   (RM08_SAT_AREA - SPI_HDR)

_Static_assert(SATT_HDR + SATT_MAX * SATT_REC <= TABLE_MAX, "table larger than its area");

typedef struct
{
    uint8_t  magic[4];          /* "SAT1" */
    uint32_t len;               /* bytes of table */
    uint16_t crc;               /* chained CRC of 64-byte blocks */
    uint16_t sum;               /* 16-bit sum of the bytes */
}
spiHdr_t;

static const uint8_t spiMagic[4] = { 'S', 'A', 'T', '1' };
static const uint8_t tblMagic[4] = { 'S', 'A', 'T', 'S' };

static volatile int8_t   state = -1;           /* -1 not read, 0 none, 1 valid */
static volatile uint32_t gen   = 1;
static uint8_t           count = 0;
static uint32_t          made  = 0;

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

static float rdf(const uint8_t *p)
{
    float f;
    memcpy(&f, p, sizeof(f));
    return f;
}

static double rdd(const uint8_t *p)
{
    double d;
    memcpy(&d, p, sizeof(d));
    return d;
}

/* the checksum of the link: CRC-16 of the previous value then 64 bytes */
static uint16_t crcStep(uint16_t sum, const uint8_t *p, uint32_t n)
{
    uint8_t b[64 + 2];
    b[0] = (uint8_t) (sum >> 8);
    b[1] = (uint8_t) sum;
    memcpy(b + 2, p, n);
    return crc_ccitt(b, n + 2);
}

/* the header of a table of `len` bytes: its count, 0 when not valid */
static uint8_t headerOk(const uint8_t *h, uint32_t len, uint32_t *when)
{
    if(memcmp(h, tblMagic, 4) != 0) return 0;
    if(h[4] != 1) return 0;
    uint8_t n = h[5];
    if((n == 0) || (n > SATT_MAX)) return 0;
    if((uint16_t) (h[6] | (h[7] << 8)) != SATT_REC) return 0;
    if(len != (uint32_t) SATT_HDR + (uint32_t) n * SATT_REC) return 0;
    if(when != NULL) *when = rd32(h + 8);
    return n;
}

static void check(void)
{
    spiHdr_t h;
    uint8_t  t[SATT_HDR];
    uint32_t w = 0;
    uint8_t  n = 0;
    if((rm08_satRead(0, &h, sizeof(h)) == 0) && (memcmp(h.magic, spiMagic, 4) == 0) &&
       (h.len <= TABLE_MAX) && (rm08_satRead(SPI_HDR, t, sizeof(t)) == 0))
        n = headerOk(t, h.len, &w);
    count = n;
    made  = w;
    state = (n > 0) ? 1 : 0;
}

uint8_t satt_count(uint32_t *when)
{
    if(state < 0) check();
    if(when != NULL) *when = (state == 1) ? made : 0;
    return (state == 1) ? count : 0;
}

uint32_t satt_gen(void)
{
    return gen;
}

bool satt_head(uint8_t idx, satt_head_t *h)
{
    if((state != 1) || (idx >= count)) return false;
    uint8_t r[72];
    if(rm08_satRead(SPI_HDR + SATT_HDR + (uint32_t) idx * SATT_REC, r, sizeof(r)) != 0)
        return false;
    memset(h, 0, sizeof(*h));
    memcpy(h->name, r, 16);
    h->name[16]   = '\0';
    h->norad      = rd32(r + 16);
    h->el.epoch   = rdd(r + 24);
    h->el.nRevDay = rdd(r + 32);
    h->el.inclDeg = rdf(r + 40);
    h->el.raanDeg = rdf(r + 44);
    h->el.ecc     = rdf(r + 48);
    h->el.argpDeg = rdf(r + 52);
    h->el.maDeg   = rdf(r + 56);
    h->el.bstar   = rdf(r + 60);
    h->ntx        = (r[64] <= SATT_TX) ? r[64] : SATT_TX;
    return true;
}

uint8_t satt_txs(uint8_t idx, satt_tx_t tx[SATT_TX])
{
    if((state != 1) || (idx >= count)) return 0;
    uint8_t r[SATT_TX * 24 + 1];
    uint32_t base = SPI_HDR + SATT_HDR + (uint32_t) idx * SATT_REC;
    if(rm08_satRead(base + 64, r, 1) != 0) return 0;
    if(rm08_satRead(base + 72, r + 1, SATT_TX * 24) != 0) return 0;
    uint8_t n = (r[0] <= SATT_TX) ? r[0] : SATT_TX;
    memset(tx, 0, sizeof(satt_tx_t) * SATT_TX);
    for(uint8_t i = 0; i < n; i++)
    {
        const uint8_t *p = r + 1 + i * 24;
        tx[i].downHz = rd32(p);
        tx[i].upHz   = rd32(p + 4);
        tx[i].ctcss  = (uint16_t) (p[8] | (p[9] << 8));
        tx[i].mode   = p[10];
        tx[i].flags  = p[11];
        memcpy(tx[i].label, p + 12, 12);
        tx[i].label[12] = '\0';
    }
    return n;
}

/* --- install from the link --- */
static bool     pendOn = false;
static uint32_t pendLen = 0, pendAt = 0;
static uint16_t pendCrc = 0;

static bool lenOk(uint32_t len)
{
    return (len > SATT_HDR) && (len <= SATT_HDR + SATT_MAX * SATT_REC) &&
           (((len - SATT_HDR) % SATT_REC) == 0);
}

int satt_begin(uint32_t len, uint16_t crc)
{
    pendOn = false;
    if(!lenOk(len)) return -4;
    state = 0;                                  /* what was there goes away */
    gen++;
    int ret = rm08_satErase(spiMagic);
    if(ret < 0) return (ret == -EACCES) ? -1 : -2;
    if(rm08_satWrite(0, spiMagic, sizeof(spiMagic)) < 0) return -2;
    pendLen = len;
    pendCrc = crc;
    pendAt  = 0;
    pendOn  = true;
    return 0;
}

int satt_data(uint32_t off, const uint8_t *data, uint32_t len)
{
    if(!pendOn || (off != pendAt) || (len == 0) || (len > pendLen - pendAt)) return -4;
    if(rm08_satWrite(SPI_HDR + off, data, len) < 0)
    {
        pendOn = false;
        return -2;
    }
    pendAt += len;
    return 0;
}

int satt_end(void)
{
    if(!pendOn || (pendAt != pendLen)) return -4;
    pendOn = false;

    /* read back whole: the checksum of the link, and the table header */
    uint16_t c = 0, s = 0;
    uint8_t  first[SATT_HDR];
    for(uint32_t o = 0; o < pendLen; o += 64)
    {
        uint8_t  b[64];
        uint32_t n = (pendLen - o > 64) ? 64 : pendLen - o;
        if(rm08_satRead(SPI_HDR + o, b, n) < 0) return -2;
        if(o == 0) memcpy(first, b, SATT_HDR);
        c = crcStep(c, b, n);
        for(uint32_t i = 0; i < n; i++) s = (uint16_t) (s + b[i]);
    }
    if((c != pendCrc) || (headerOk(first, pendLen, NULL) == 0)) return -3;

    spiHdr_t h;
    memcpy(h.magic, spiMagic, 4);
    h.len = pendLen;
    h.crc = c;
    h.sum = s;
    if(rm08_satWrite(4, &h.len, sizeof(h) - 4) < 0) return -2;
    check();
    gen++;
    return (state == 1) ? 0 : -2;
}

#endif /* PLATFORM_RM08 */
