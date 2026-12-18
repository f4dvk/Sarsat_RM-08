/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_ft8_ui.c -- what the FT8 decoder shares with the other threads (see
 * dec_ft8.h): the UTC clock of the slots, the decoded messages, the row of
 * the waterfall for the screen, the callsign hashes. No floating point here:
 * these functions run in the UI and device threads, whose FPU registers the
 * kernel does not save.
 */
#include <string.h>
#include <pthread.h>
#include "protocols/DECODERS/dec_ft8.h"
#include "interfaces/delays.h"
#include "ft8/message.h"

static pthread_mutex_t mx = PTHREAD_MUTEX_INITIALIZER;

/* ------------------------------------------------------------- clock ---- */
/*
 * UTC = tick + clkOff (ms). GPS: each RMC gives the second it belongs to,
 * received a little after it (the sentence follows the second): the
 * earliest arrival is the best estimate, the offset keeps the largest value
 * seen and slips back by 1 ms per sentence to follow a drift. Manual: only
 * the phase of the slots is known.
 */
#define GPS_LAG_MS 60           /* shortest delay of an RMC after its second */
#define DAY_MS     86400000LL

static long long clkOff = 0;
static uint8_t   clkSrc = FT8_CLK_NONE;
static uint16_t  slotMs = 15000;        /* FT8; 7500 while FT4 runs */

void ft8_setSlot(uint16_t ms)
{
    pthread_mutex_lock(&mx);
    slotMs = ms;
    pthread_mutex_unlock(&mx);
}

void ft8_clockGps(uint32_t sod)
{
    long long e = (long long) sod * 1000 + GPS_LAG_MS - getTick();
    pthread_mutex_lock(&mx);
    long long d = e - clkOff;
    /* the day wraps */
    if(d >  DAY_MS / 2) d -= DAY_MS;
    if(d < -DAY_MS / 2) d += DAY_MS;
    if((clkSrc != FT8_CLK_GPS) || (d > 0) || (d < -1500))
        clkOff = e;
    else
        clkOff -= 1;
    clkSrc = FT8_CLK_GPS;
    pthread_mutex_unlock(&mx);
}

void ft8_clockManual(void)
{
    long long t = getTick();
    pthread_mutex_lock(&mx);
    if(clkSrc == FT8_CLK_GPS)
    {
        /* with the GPS: only the phase is set, to the nearest slot */
        long long u = t + clkOff;
        long long r = u % slotMs;
        clkOff -= (r < slotMs / 2) ? r : (r - slotMs);
    }
    else
    {
        clkOff = -t;            /* now is a slot boundary */
        clkSrc = FT8_CLK_MANUAL;
    }
    pthread_mutex_unlock(&mx);
}

bool ft8_clockNow(long long tick, long long *utcMs, uint8_t *src)
{
    pthread_mutex_lock(&mx);
    uint8_t   s = clkSrc;
    long long u = tick + clkOff;
    pthread_mutex_unlock(&mx);
    if(src) *src = s;
    if(s == FT8_CLK_NONE) return false;
    if(s == FT8_CLK_GPS) u = ((u % DAY_MS) + DAY_MS) % DAY_MS;
    *utcMs = u;
    return true;
}

void ft8_clockAdjust(int32_t ms)
{
    pthread_mutex_lock(&mx);
    clkOff -= ms;
    pthread_mutex_unlock(&mx);
}

/* ------------------------------------------------- messages and state ---- */
static ft8_msg_t msgs[FT8_MSG_N];
static uint8_t   msgHead = 0, msgN = 0;
static uint32_t  msgSeq  = 0;
static uint8_t   uiRow[FT8_UI_BINS];
static uint32_t  rowSeq  = 0;
static bool      run = false, dec = false;
static uint8_t   lastN = 0, lastC = 0;

void ft8_pushMessage(const ft8_msg_t *m)
{
    pthread_mutex_lock(&mx);
    msgHead = (uint8_t) ((msgHead + 1) % FT8_MSG_N);
    msgs[msgHead] = *m;
    if(msgN < FT8_MSG_N) msgN++;
    msgSeq++;
    pthread_mutex_unlock(&mx);
}

uint8_t ft8_messages(ft8_msg_t *out, uint8_t max)
{
    pthread_mutex_lock(&mx);
    uint8_t n = (max < msgN) ? max : msgN;
    for(uint8_t i = 0; i < n; i++)
        out[i] = msgs[(uint8_t) ((msgHead + FT8_MSG_N - i) % FT8_MSG_N)];
    pthread_mutex_unlock(&mx);
    return n;
}

uint8_t ft8_messagesAfter(uint32_t after, ft8_msg_t *out, uint8_t max,
                          uint32_t *first, uint32_t *newest)
{
    pthread_mutex_lock(&mx);
    /* the message numbered msgSeq sits at msgHead; msgN of them are kept */
    uint32_t oldest = msgSeq - msgN + 1u;
    if(after > msgSeq) after = 0;                  /* the radio started again */
    uint32_t from = (after + 1u > oldest) ? after + 1u : oldest;
    uint8_t  n    = 0;
    for(uint32_t s = from; (s <= msgSeq) && (n < max); s++, n++)
        out[n] = msgs[(uint8_t) ((msgHead + FT8_MSG_N - (msgSeq - s)) % FT8_MSG_N)];
    *first  = from;
    *newest = msgSeq;
    pthread_mutex_unlock(&mx);
    return n;
}

void ft8_clearMessages(void)
{
    pthread_mutex_lock(&mx);
    msgN = 0;
    pthread_mutex_unlock(&mx);
}

void ft8_pushRow(const uint8_t *row)
{
    pthread_mutex_lock(&mx);
    memcpy(uiRow, row, sizeof(uiRow));
    rowSeq++;
    pthread_mutex_unlock(&mx);
}

uint32_t ft8_uiRow(uint8_t *row)
{
    pthread_mutex_lock(&mx);
    memcpy(row, uiRow, sizeof(uiRow));
    uint32_t s = rowSeq;
    pthread_mutex_unlock(&mx);
    return s;
}

void ft8_setRun(bool r, bool d, uint8_t lastCount, uint8_t lastCand)
{
    pthread_mutex_lock(&mx);
    run = r;
    dec = d;
    if(!d && r) { lastN = lastCount; lastC = lastCand; }
    pthread_mutex_unlock(&mx);
}

void ft8_info(ft8_info_t *i)
{
    long long u = 0;
    uint8_t   s = FT8_CLK_NONE;
    bool      ok = ft8_clockNow(getTick(), &u, &s);
    pthread_mutex_lock(&mx);
    i->clock     = s;
    i->running   = run;
    i->decoding  = dec;
    i->lastCount = lastN;
    i->lastCand  = lastC;
    i->msgSeq    = msgSeq;
    long long sl = slotMs;
    pthread_mutex_unlock(&mx);
    i->slotMs = ok ? (uint16_t) (((u % sl) + sl) % sl) : 0;
    i->sod    = (ok && (s == FT8_CLK_GPS)) ? (uint32_t) (u / 1000) : 0xFFFFFFFFu;
}

/* --------------------------------------------------- callsign hashes ---- */
/* the calls heard, for the messages that only carry their hash (non
 * standard calls, DXpedition): <...> until the full call was seen once */
#define HASH_N 32
static struct { uint32_t n22; char call[12]; } hashTab[HASH_N];
static uint8_t hashNext = 0;

static bool lookupHash(ftx_callsign_hash_type_t t, uint32_t h, char *call)
{
    uint8_t shift = (t == FTX_CALLSIGN_HASH_22_BITS) ? 0 : ((t == FTX_CALLSIGN_HASH_12_BITS) ? 10 : 12);
    for(uint8_t i = 0; i < HASH_N; i++)
    {
        if(hashTab[i].call[0] == '\0') continue;
        if((hashTab[i].n22 >> shift) == h)
        {
            strcpy(call, hashTab[i].call);
            return true;
        }
    }
    return false;
}

static void saveHash(const char *call, uint32_t n22)
{
    for(uint8_t i = 0; i < HASH_N; i++)
        if((hashTab[i].call[0] != '\0') && (hashTab[i].n22 == n22)) return;
    hashTab[hashNext].n22 = n22;
    strncpy(hashTab[hashNext].call, call, sizeof(hashTab[0].call) - 1);
    hashTab[hashNext].call[sizeof(hashTab[0].call) - 1] = '\0';
    hashNext = (uint8_t) ((hashNext + 1) % HASH_N);
}

static ftx_callsign_hash_interface_t hashIf = { lookupHash, saveHash };

const void *ft8_hashIf(void)
{
    return &hashIf;
}
