/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * declog.c -- see declog.h.
 */
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "interfaces/delays.h"
#include "protocols/DECODERS/declog.h"

static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static declog_t        log_;

/* Cross-mode history: kept across declog_begin()/declog_end(), so it survives
 * mode changes. Newest first; a repeat of a stored (kind,key) is refreshed in
 * place and moved to the top. */
static declog_histItem_t hist_[DECLOG_HIST];
static uint8_t           histN_;
static uint32_t          histStamp_;

/* Software UTC clock: UTC seconds at tick 0, 0 = not set. One 32-bit word,
 * written by the GPS thread and read anywhere without a lock. */
static volatile uint32_t utcBase_;

void declog_setUtc(uint32_t utc)
{
    uint32_t base = utc - (uint32_t) (getTick() / 1000);
    int32_t  d    = (int32_t) (base - utcBase_);
    /* every RMC lands within the rounding of the tick: follow it only when
     * it moves by more than a second, the shown minutes do not flicker */
    if((utcBase_ == 0) || (d > 1) || (d < -1)) utcBase_ = base;
}

uint32_t declog_utcNow(void)
{
    uint32_t base = utcBase_;
    if(base == 0) return 0;
    return base + (uint32_t) (getTick() / 1000);
}

uint64_t declog_utcNowMs(void)
{
    uint32_t base = utcBase_;
    if(base == 0) return 0;
    return (uint64_t) base * 1000u + (uint64_t) getTick();
}

uint32_t declog_entryUtc(const declog_entry_t *e)
{
    if(e->utc != 0) return e->utc;
    uint32_t now = declog_utcNow();
    if((now == 0) || (e->tick == 0)) return 0;
    return now - ((uint32_t) getTick() - e->tick) / 1000;
}

static void histPush(uint8_t kind, const declog_entry_t *e)
{
    int slot = -1;
    if(e->key != 0)
        for(int i = 0; i < histN_; i++)
            if((hist_[i].kind == kind) && (hist_[i].e.key == e->key)) { slot = i; break; }

    if(slot >= 0)
    {
        memmove(&hist_[1], &hist_[0], (size_t) slot * sizeof(hist_[0]));
    }
    else
    {
        int keep = (histN_ < DECLOG_HIST) ? histN_ : DECLOG_HIST - 1;
        memmove(&hist_[1], &hist_[0], (size_t) keep * sizeof(hist_[0]));
        if(histN_ < DECLOG_HIST) histN_++;
    }
    hist_[0].kind = kind;
    hist_[0].e    = *e;
    histStamp_++;
}

void declog_histPush(uint8_t kind, const declog_entry_t *e)
{
    pthread_mutex_lock(&mtx);
    declog_entry_t tmp = *e;
    tmp.tick  = (uint32_t) getTick();
    tmp.utc   = declog_utcNow();
    tmp.count = 1;
    if(e->key != 0)
        for(int i = 0; i < histN_; i++)
            if((hist_[i].kind == kind) && (hist_[i].e.key == e->key))
            {
                tmp.count = (uint16_t) (hist_[i].e.count + 1);
                break;
            }
    histPush(kind, &tmp);
    pthread_mutex_unlock(&mtx);
}

uint32_t declog_histStamp(void)
{
    pthread_mutex_lock(&mtx);
    uint32_t s = histStamp_;
    pthread_mutex_unlock(&mtx);
    return s;
}

void declog_histLoadItem(uint8_t kind, const declog_entry_t *e)
{
    pthread_mutex_lock(&mtx);
    if(histN_ < DECLOG_HIST)
    {
        hist_[histN_].kind   = kind;
        hist_[histN_].e      = *e;
        hist_[histN_].e.tick = 0;   /* stored frame: age unknown after boot */
        histN_++;
    }
    pthread_mutex_unlock(&mtx);
}

void declog_histClear(void)
{
    pthread_mutex_lock(&mtx);
    histN_ = 0;
    histStamp_++;
    pthread_mutex_unlock(&mtx);
}

void declog_histTouch(void)
{
    pthread_mutex_lock(&mtx);
    histStamp_++;
    pthread_mutex_unlock(&mtx);
}

__attribute__((weak)) void declog_histNvmLoad(void)
{
}

__attribute__((weak)) int declog_histNvmSave(void)
{
    return 0;
}

uint8_t declog_histCount(void)
{
    pthread_mutex_lock(&mtx);
    uint8_t n = histN_;
    pthread_mutex_unlock(&mtx);
    return n;
}

bool declog_histAt(uint8_t i, declog_histItem_t *out)
{
    pthread_mutex_lock(&mtx);
    bool ok = (i < histN_);
    if(ok) *out = hist_[i];
    pthread_mutex_unlock(&mtx);
    return ok;
}

__attribute__((weak)) bool declog_herePos(int32_t *lat_e5, int32_t *lon_e5)
{
    (void) lat_e5; (void) lon_e5;
    return false;
}

__attribute__((weak)) int16_t declog_rssiNow(void)
{
    return 0;
}

void declog_begin(uint8_t kind)
{
    pthread_mutex_lock(&mtx);
    memset(&log_, 0, sizeof(log_));
    log_.kind   = kind;
    log_.active = true;
    pthread_mutex_unlock(&mtx);
}

void declog_attach(uint8_t kind)
{
    pthread_mutex_lock(&mtx);
    if((log_.kind != kind) || (log_.seq == 0))
    {
        memset(&log_, 0, sizeof(log_));
        log_.kind = kind;
    }
    log_.active   = true;
    log_.noMemory = false;
    pthread_mutex_unlock(&mtx);
}

/* The stored entries of this decoder are dropped, the log stays open and
 * keeps its kind: what was heard before does not belong to what is listened
 * to now. The APRS frames of the ground network were shown under a
 * satellite followed, as if it had brought them (user, 19/12/2026). */
void declog_drop(uint8_t kind)
{
    pthread_mutex_lock(&mtx);
    if(log_.kind == kind)
    {
        bool act = log_.active;
        memset(&log_, 0, sizeof(log_));
        log_.kind   = kind;
        log_.active = act;
    }
    pthread_mutex_unlock(&mtx);
}

uint8_t declog_kind(void)
{
    return log_.kind;
}

void declog_end(void)
{
    pthread_mutex_lock(&mtx);
    log_.active = false;
    pthread_mutex_unlock(&mtx);
}

void declog_noMemory(void)
{
    pthread_mutex_lock(&mtx);
    log_.noMemory = true;
    log_.active   = false;
    pthread_mutex_unlock(&mtx);
}

void declog_push(const declog_entry_t *e)
{
    int16_t lvl = declog_rssiNow();         /* before the lock: reads the rtx state */
    pthread_mutex_lock(&mtx);
    int slot = -1;
    if(e->key != 0)
        for(int i = 0; i < log_.n; i++)
            if(log_.e[i].key == e->key) { slot = i; break; }

    uint16_t count = 1;
    if(slot >= 0)
    {
        count = log_.e[slot].count + 1;
        memmove(&log_.e[1], &log_.e[0], (size_t) slot * sizeof(declog_entry_t));
    }
    else
    {
        int keep = (log_.n < DECLOG_ITEMS) ? log_.n : DECLOG_ITEMS - 1;
        memmove(&log_.e[1], &log_.e[0], (size_t) keep * sizeof(declog_entry_t));
        if(log_.n < DECLOG_ITEMS) log_.n++;
    }

    log_.e[0]       = *e;
    log_.e[0].seq   = ++log_.seq;
    log_.e[0].tick  = (uint32_t) getTick();
    log_.e[0].utc   = declog_utcNow();
    log_.e[0].count = count;
    log_.e[0].rssi  = lvl;
    log_.total++;

    /* same frame into the persistent cross-mode history (kept across mode
     * changes), tagged with the decoder it came from */
    histPush(log_.kind, &log_.e[0]);
    pthread_mutex_unlock(&mtx);
}

void declog_status(const char *text)
{
    pthread_mutex_lock(&mtx);
    strncpy(log_.status, text, sizeof(log_.status) - 1);
    log_.status[sizeof(log_.status) - 1] = '\0';
    pthread_mutex_unlock(&mtx);
}

void declog_level(uint16_t rms, uint16_t peak, uint16_t dc, uint8_t clip)
{
    pthread_mutex_lock(&mtx);
    log_.rms = rms; log_.peak = peak; log_.dc = dc; log_.clip = clip;
    pthread_mutex_unlock(&mtx);
}

void declog_get(declog_t *out)
{
    pthread_mutex_lock(&mtx);
    memcpy(out, &log_, sizeof(declog_t));
    pthread_mutex_unlock(&mtx);
}

#ifdef PLATFORM_RM08
static declog_entry_t side_;
static uint8_t        sideKind_ = 0xFF;
static uint32_t       sideSeq_  = 0;

void declog_pushSide(uint8_t kind, const declog_entry_t *e)
{
    int16_t lvl = declog_rssiNow();
    pthread_mutex_lock(&mtx);
    side_       = *e;
    side_.seq   = ++sideSeq_;
    side_.tick  = (uint32_t) getTick();
    side_.utc   = declog_utcNow();
    side_.count = 1;
    side_.rssi  = lvl;
    if(e->key != 0)
        for(int i = 0; i < histN_; i++)
            if((hist_[i].kind == kind) && (hist_[i].e.key == e->key))
            {
                side_.count = (uint16_t) (hist_[i].e.count + 1);
                break;
            }
    sideKind_ = kind;
    histPush(kind, &side_);
    pthread_mutex_unlock(&mtx);
}

uint32_t declog_sideSeq(void) { return sideSeq_; }

bool declog_sideTop(uint8_t kind, declog_entry_t *out, uint32_t *total)
{
    pthread_mutex_lock(&mtx);
    bool ok = (sideSeq_ != 0) && (sideKind_ == kind);
    if(ok) *out = side_;
    if(total != NULL) *total = sideSeq_;
    pthread_mutex_unlock(&mtx);
    return ok;
}
#else
void declog_pushSide(uint8_t kind, const declog_entry_t *e) { (void) kind; declog_push(e); }
uint32_t declog_sideSeq(void) { return 0; }
bool declog_sideTop(uint8_t kind, declog_entry_t *out, uint32_t *total)
{ (void) kind; (void) out; (void) total; return false; }
#endif

bool declog_getTop(declog_entry_t *out, uint32_t *total)
{
    pthread_mutex_lock(&mtx);
    bool ok = (log_.n > 0);
    if(ok) *out = log_.e[0];
    if(total != NULL) *total = log_.total;
    pthread_mutex_unlock(&mtx);
    return ok;
}

uint32_t declog_seq(void)
{
    return log_.seq;
}

uint32_t declog_total(void)
{
    return log_.total;
}

bool declog_active(void)
{
    return log_.active;
}

/* Serialize one entry newer than *lastStamp for the Bluetooth mirror
 * (btlink DECRX), oldest first so the app sees them in order. It reads the
 * cross-mode history, not the live log: every declog_push lands there AND
 * the SARSAT report pushes there directly (declog_histPush), so the mirror
 * covers every decoder. The cursor is histStamp_ (one per push); a burst
 * deeper than the history (DECLOG_HIST) loses its oldest frames, and a
 * key-refresh reorder may repeat an entry -- the app dedups by (kind, key,
 * count). The payload is built under the lock, straight into the caller's
 * buffer: no entry copy, no static buffer (the RD-55 heap is counted in
 * bytes). */
uint8_t declog_bleTake(uint32_t *lastStamp, uint8_t *buf, uint8_t max)
{
    pthread_mutex_lock(&mtx);
    if(histStamp_ < *lastStamp) *lastStamp = 0;      /* restarted */

    uint32_t d = histStamp_ - *lastStamp;
    if((d == 0) || (histN_ == 0))
    {
        pthread_mutex_unlock(&mtx);
        return 0;
    }
    uint8_t idx = (d > histN_) ? (uint8_t) (histN_ - 1) : (uint8_t) (d - 1);
    const declog_entry_t *e = &hist_[idx].e;
    uint8_t kind = hist_[idx].kind;
    *lastStamp = histStamp_ - idx;

    int16_t lvl = e->rssi;
    if(lvl < -128) lvl = -128;
    if(lvl > 0)    lvl = 0;

    buf[0]  = kind;
    buf[1]  = e->sub;
    buf[2]  = (uint8_t) (int8_t) lvl;
    buf[3]  = (uint8_t) e->count;
    buf[4]  = (uint8_t) (e->count >> 8);
    buf[5]  = (uint8_t) e->key;
    buf[6]  = (uint8_t) (e->key >> 8);
    buf[7]  = (uint8_t) (e->key >> 16);
    buf[8]  = (uint8_t) (e->key >> 24);
    buf[9]  = e->hasGeo ? 1 : 0;
    buf[10] = (uint8_t) e->brg;
    buf[11] = (uint8_t) (e->brg >> 8);
    buf[12] = (uint8_t) e->dist_m;
    buf[13] = (uint8_t) (e->dist_m >> 8);
    buf[14] = (uint8_t) (e->dist_m >> 16);
    buf[15] = (uint8_t) (e->dist_m >> 24);
    buf[16] = (uint8_t) e->symTable;
    buf[17] = (uint8_t) e->symCode;

    uint8_t pos = 19, lines = 0;
    for(int i = 0; i < e->nlines; i++)
    {
        uint8_t len = (uint8_t) strlen(e->line[i]);
        if((uint16_t) pos + 2u + len > max) break;   /* keep what fits */
        buf[pos++] = e->color[i];
        buf[pos++] = len;
        memcpy(buf + pos, e->line[i], len);
        pos += len;
        lines++;
    }
    buf[18] = lines;
    pthread_mutex_unlock(&mtx);
    return pos;
}

void declog_init(declog_entry_t *e, uint32_t key)
{
    memset(e, 0, sizeof(*e));
    e->key = key;
}

void declog_add(declog_entry_t *e, uint8_t color, const char *fmt, ...)
{
    if(e->nlines >= DECLOG_LINES) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(e->line[e->nlines], DECLOG_CHARS, fmt, ap);
    va_end(ap);
    e->color[e->nlines] = color;
    e->nlines++;
}

/* Width of a text line on the screen, pixels. The UI gives the one of its
 * font (ui_decoder.c); this default (host bench) counts 6 per character. */
__attribute__((weak)) uint16_t declog_textWidth(const char *s)
{
    return (uint16_t) (6 * strlen(s));
}

/* the first n characters of s, in buf (DECLOG_CHARS), "..." added when asked */
static uint16_t prefixWidth(char *buf, const char *s, int n, bool dots)
{
    memcpy(buf, s, (size_t) n);
    buf[n] = '\0';
    if(dots) strcpy(&buf[n], "...");
    return declog_textWidth(buf);
}

/*
 * Wrapped on the width of the card (DECLOG_TEXT_PX), not on a count of
 * characters: the font is proportional, 25 digits or capitals ran past the
 * frame (ACARS, 2026-11-30). A line breaks on its last space, or after a
 * ',' '/' ';', when there is one in its second half.
 */
void declog_addWrapped(declog_entry_t *e, uint8_t color, const char *s)
{
    const int W = DECLOG_CHARS - 1;
    char buf[DECLOG_CHARS];
    while(*s == ' ') s++;
    while(*s && (e->nlines < DECLOG_LINES))
    {
        int len = (int) strlen(s);
        int take = 0;
        for(int n = 1; (n <= len) && (n <= W); n++)
        {
            if(prefixWidth(buf, s, n, false) > DECLOG_TEXT_PX) break;
            take = n;
        }
        if(take == 0) take = 1;
        if(take < len)
        {
            /* break on the last space of the line, or after a ',' '/' ';'
             * (ACARS fields have no spaces), when there is one in its
             * second half */
            for(int k = take; (k > 0) && (k >= take / 2); k--)
            {
                if((s[k] == ' ') || (s[k - 1] == ',') || (s[k - 1] == '/') || (s[k - 1] == ';'))
                {
                    take = k;
                    break;
                }
            }
        }

        bool last = (e->nlines == DECLOG_LINES - 1);
        if(last && (len > take))
        {
            /* the last line ends in "..." within the width */
            int n = (take > W - 3) ? W - 3 : take;
            while((n > 0) && (prefixWidth(buf, s, n, true) > DECLOG_TEXT_PX)) n--;
            prefixWidth(buf, s, n, true);
        }
        else
            prefixWidth(buf, s, take, false);
        declog_add(e, color, "%s", buf);
        s += take;
        while(*s == ' ') s++;
    }
}

void declog_fmtDeg(char *out, size_t len, int32_t e5)
{
    uint32_t a = (uint32_t) ((e5 < 0) ? -e5 : e5);
    snprintf(out, len, "%s%lu.%05lu", (e5 < 0) ? "-" : "",
             (unsigned long) (a / 100000u), (unsigned long) (a % 100000u));
}
