/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_hftext.c -- text console and settings of the HF text decoders
 * (dec_hftext.h). No floating point: called from the UI thread too.
 */
#include <string.h>
#include <pthread.h>
#include "protocols/DECODERS/dec_hftext.h"

static pthread_mutex_t mx = PTHREAD_MUTEX_INITIALIZER;
static char     lines[HFT_LINES][HFT_COLS + 1];
static uint8_t  cur = 0, col = 0;          /* line being written, its length */
static char     status[40];
static uint16_t markA = 0, markB = 0;
static volatile bool lsb = false, rev = false, rst = false;

/* the stream for the application: what was written, newlines included */
static char     ring[HFT_RING];
static uint32_t ringN = 0;

static void ringPut(char c)
{
    if((c == '\n') && ((ringN == 0) || (ring[(ringN - 1u) % HFT_RING] == '\n'))) return;
    ring[ringN % HFT_RING] = c;
    ringN++;
}

uint8_t hft_textSince(uint32_t pos, char *out, uint8_t max, uint32_t *start, uint32_t *total)
{
    pthread_mutex_lock(&mx);
    uint32_t oldest = (ringN > HFT_RING) ? (ringN - HFT_RING) : 0;
    if((pos < oldest) || (pos > ringN)) pos = oldest;
    uint8_t n = 0;
    for(uint32_t i = pos; (i < ringN) && (n < max); i++) out[n++] = ring[i % HFT_RING];
    *start = pos;
    *total = ringN;
    pthread_mutex_unlock(&mx);
    return n;
}

static void newLine(void)
{
    cur = (uint8_t) ((cur + 1) % HFT_LINES);
    memset(lines[cur], 0, sizeof(lines[cur]));
    col = 0;
}

void hft_clear(void)
{
    pthread_mutex_lock(&mx);
    ringPut('\n');                      /* the application starts a line   */
    memset(lines, 0, sizeof(lines));
    cur = 0;
    col = 0;
    status[0] = '\0';
    markA = markB = 0;
    pthread_mutex_unlock(&mx);
}

void hft_putc(char c)
{
    pthread_mutex_lock(&mx);
    if((c == '\n') || (c == '\r'))
    {
        if(col > 0) newLine();
        ringPut('\n');
    }
    else if((c >= ' ') && (c <= '~'))
    {
        if((c == ' ') && (col == 0)) { pthread_mutex_unlock(&mx); return; }
        ringPut(c);
        if(col >= HFT_COLS)
        {
            /* the word goes on the next line when there is a space to cut at */
            char *sp = strrchr(lines[cur], ' ');
            char  carry[HFT_COLS + 1] = "";
            if((sp != NULL) && (sp > lines[cur]))
            {
                strcpy(carry, sp + 1);
                *sp = '\0';
            }
            newLine();
            strcpy(lines[cur], carry);
            col = (uint8_t) strlen(carry);
        }
        lines[cur][col++] = c;
        lines[cur][col] = '\0';
    }
    pthread_mutex_unlock(&mx);
}

uint8_t hft_lines(char out[][HFT_COLS + 1], uint8_t n)
{
    if(n > HFT_LINES) n = HFT_LINES;
    pthread_mutex_lock(&mx);
    for(uint8_t i = 0; i < n; i++)
        memcpy(out[i], lines[(uint8_t) ((cur + HFT_LINES - (n - 1u - i)) % HFT_LINES)], HFT_COLS + 1);
    pthread_mutex_unlock(&mx);
    return n;
}

void hft_setStatus(const char *s)
{
    pthread_mutex_lock(&mx);
    strncpy(status, s, sizeof(status) - 1);
    status[sizeof(status) - 1] = '\0';
    pthread_mutex_unlock(&mx);
}

void hft_status(char *out, uint8_t len)
{
    pthread_mutex_lock(&mx);
    strncpy(out, status, len - 1);
    out[len - 1] = '\0';
    pthread_mutex_unlock(&mx);
}

void hft_setMarks(uint16_t a, uint16_t b) { markA = a; markB = b; }
void hft_marks(uint16_t *a, uint16_t *b)  { *a = markA; *b = markB; }

void hft_setLsb(bool l)        { lsb = l; }
bool hft_lsb(void)             { return lsb; }
void hft_toggleReverse(void)   { rev = !rev; }
bool hft_reverse(void)         { return rev; }
void hft_requestReset(void)    { rst = true; }
bool hft_takeReset(void)       { bool r = rst; rst = false; return r; }
