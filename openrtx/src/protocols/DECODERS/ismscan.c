/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ismscan.c -- see ismscan.h.
 */
#include <pthread.h>
#include <string.h>
#include "protocols/DECODERS/ismscan.h"

static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static ismscan_t       sc;
static uint32_t        nValid;

void ismscan_get(ismscan_t *out)
{
    pthread_mutex_lock(&mtx);
    memcpy(out, &sc, sizeof(sc));
    pthread_mutex_unlock(&mtx);
}

void ismscan_begin(void)
{
    pthread_mutex_lock(&mtx);
    uint32_t last = sc.lastValid;
    memset(&sc, 0, sizeof(sc));
    for(int i = 0; i < ISMSCAN_N; i++) sc.lvl[i] = sc.peak[i] = sc.floor[i] = -127;
    sc.lastValid = last;
    sc.active = true;
    pthread_mutex_unlock(&mtx);
}

void ismscan_end(void)
{
    pthread_mutex_lock(&mtx);
    sc.active = false;
    sc.dwell  = false;
    pthread_mutex_unlock(&mtx);
}

void ismscan_level(uint8_t ch, int8_t lvl, int8_t floor)
{
    if(ch >= ISMSCAN_N) return;
    pthread_mutex_lock(&mtx);
    sc.lvl[ch]   = lvl;
    sc.floor[ch] = floor;
    if(lvl >= sc.peak[ch]) sc.peak[ch] = lvl;
    pthread_mutex_unlock(&mtx);
}

void ismscan_tuned(uint8_t ch, bool dwell)
{
    pthread_mutex_lock(&mtx);
    sc.cur   = ch;
    sc.dwell = dwell;
    pthread_mutex_unlock(&mtx);
}

void ismscan_sweepDone(uint16_t ms)
{
    pthread_mutex_lock(&mtx);
    sc.sweepMs = ms;
    sc.sweeps++;
    /* peak hold decays 1 dB per sweep towards the live level */
    for(int i = 0; i < ISMSCAN_N; i++)
        if(sc.peak[i] > sc.lvl[i]) sc.peak[i]--;
    pthread_mutex_unlock(&mtx);
}

uint32_t ismscan_dwellFreq(void)
{
    return (sc.active && sc.dwell) ? ismscan_freq(sc.cur) : 0;
}

void ismscan_validFrame(void)
{
    pthread_mutex_lock(&mtx);
    nValid++;
    if(sc.active && sc.dwell)
    {
        if(sc.hits[sc.cur] < 255) sc.hits[sc.cur]++;
        sc.lastValid = ismscan_freq(sc.cur);
    }
    pthread_mutex_unlock(&mtx);
}

bool ismscan_validSince(uint32_t mark)
{
    return nValid != mark;
}

uint32_t ismscan_validCount(void)
{
    return nValid;
}
