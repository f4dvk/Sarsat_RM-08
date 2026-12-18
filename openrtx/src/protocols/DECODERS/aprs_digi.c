/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * aprs_digi.c -- see aprs_digi.h.
 */
#include <string.h>
#include <stdio.h>
#include "protocols/DECODERS/aprs_digi.h"

void aprs_digi_init(aprs_digi_t *d)
{
    memset(d, 0, sizeof(*d));
}

static uint32_t fnv(const uint8_t *p, int n, uint32_t h)
{
    for(int i = 0; i < n; i++) { h ^= p[i]; h *= 16777619u; }
    return h;
}

/* callsign of an address field equals s (space padded) */
static bool callIs(const uint8_t *a, const char *s)
{
    int i = 0;
    for(; (i < 6) && (s[i] != '\0'); i++)
        if((a[i] >> 1) != (uint8_t) s[i]) return false;
    for(; i < 6; i++)
        if((a[i] >> 1) != ' ') return false;
    return true;
}

/* address field = our own callsign and SSID (used or not) */
static bool isMine(const uint8_t *a, const char *call, uint8_t ssid)
{
    return callIs(a, call) && (((a[6] >> 1) & 0x0F) == (ssid & 0x0F));
}

/* "WIDEn" alias with n in 1..3: the level comes back in *level */
static bool wideAlias(const uint8_t *a, uint8_t *level)
{
    char c[6];
    for(int i = 0; i < 6; i++) c[i] = (char) (a[i] >> 1);
    if((c[0] != 'W') || (c[1] != 'I') || (c[2] != 'D') || (c[3] != 'E')) return false;
    if((c[4] < '1') || (c[4] > '3')) return false;
    if(c[5] != ' ') return false;               /* exactly five characters */
    *level = (uint8_t) (c[4] - '0');
    return true;
}

/* our callsign, space padded, in the six bytes at o, then the flags byte */
static void putMine(uint8_t *o, const char *call, uint8_t ssid, bool used, uint8_t extbit)
{
    int i = 0;
    for(; (i < 6) && (call[i] != '\0'); i++) o[i] = (uint8_t) (call[i] << 1);
    for(; i < 6; i++) o[i] = ' ' << 1;
    o[6] = (uint8_t) ((used ? 0x80 : 0) | 0x60 | ((ssid & 0x0F) << 1) | extbit);
}

int aprs_digi_process(aprs_digi_t *d, uint8_t mode, const char *call, uint8_t ssid,
                      const uint8_t *in, int len, uint32_t now, uint8_t *out, int cap)
{
    if((mode == APRS_DIGI_OFF) || (mode >= APRS_DIGI_COUNT)) return 0;
    if((call == NULL) || (call[0] == '\0')) return 0;
    if((len < 16) || (len > cap)) return 0;

    /* end of the address field: the first address with its extension bit set */
    int na = 0;
    while(((na + 1) * 7 <= len) && ((in[na * 7 + 6] & 0x01) == 0)) na++;
    na++;
    if((na < 3) || (na > 10) || (na * 7 + 2 > len)) return 0;     /* no path, or broken */
    if((in[na * 7] != 0x03) || (in[na * 7 + 1] != 0xF0)) return 0;  /* UI frames only   */

    /* never our own frames */
    if(isMine(in + 7, call, ssid)) return 0;

    /* never a frame our callsign is already in, used or not: it went through
     * us once already (WIDE2-N and above come back through other digis) */
    for(int i = 2; i < na; i++)
        if(isMine(in + i * 7, call, ssid)) return 0;

    /* first path address not used yet: the only one that may be acted on,
     * AX.25 source routing being strictly positional */
    int k = 2;
    while((k < na) && (in[k * 7 + 6] & 0x80)) k++;
    if(k >= na) return 0;
    const uint8_t *a = in + k * 7;

    /* WIDEn-N inside the selected level, at least one hop left */
    uint8_t level;
    if(!wideAlias(a, &level) || (level > mode)) return 0;
    uint8_t hops = (uint8_t) ((a[6] >> 1) & 0x0F);
    if(hops == 0) return 0;                      /* WIDEn-0 still unused: broken */
    hops--;

    /* the packet whatever its path: destination, source (SSID bits only),
     * information field */
    uint32_t h = fnv(in, 6, 2166136261u);
    h = fnv(in + 7, 6, h);
    uint8_t s2[2] = {(uint8_t) (in[6] & 0x1E), (uint8_t) (in[13] & 0x1E)};
    h = fnv(s2, 2, h);
    h = fnv(in + na * 7 + 2, len - na * 7 - 2, h);
    if(h == 0) h = 1;
    for(int i = 0; i < APRS_DIGI_DUPES; i++)
        if((d->hash[i] == h) && ((now - d->tick[i]) < APRS_DIGI_HOLD_MS))
        {
            d->n_dupes++;
            return 0;
        }
    d->hash[d->next] = h;
    d->tick[d->next] = now;
    d->next = (uint8_t) ((d->next + 1) % APRS_DIGI_DUPES);

    uint8_t extbit = (uint8_t) (a[6] & 0x01);
    /* room for the trace hop: AX.25 holds eight path addresses at most */
    bool trace = ((na - 2) < 8) && ((len + 7) <= cap);
    int  n     = len;

    if(trace)
    {
        /* our callsign, used, just ahead of the alias, which keeps its name
         * with one hop less (and its own H bit once nothing is left) */
        memcpy(out, in, (size_t) (k * 7));
        putMine(out + k * 7, call, ssid, true, 0);
        memcpy(out + (k + 1) * 7, in + k * 7, (size_t) (len - k * 7));
        out[(k + 1) * 7 + 6] = (uint8_t) ((hops == 0 ? 0x80 : 0) | 0x60 |
                                          (hops << 1) | extbit);
        n = len + 7;
    }
    else
    {
        /* no room: the alias itself becomes our callsign, used */
        memcpy(out, in, (size_t) len);
        putMine(out + k * 7, call, ssid, true, extbit);
    }

    /* what is left of the path, for the pop-up */
    if(hops > 0) snprintf(d->last, sizeof(d->last), "WIDE%u-%u", level, hops);
    else         snprintf(d->last, sizeof(d->last), "WIDE%u", level);
    d->last_at = now ? now : 1u;
    d->n_repeated++;
    return n;
}

/* ----------------------------------------------------------------- KISS -- */

int kiss_encode(const uint8_t *ax25, int len, uint8_t *out, int cap)
{
    int n = 0;
    if(cap < 3) return 0;
    out[n++] = KISS_FEND;
    out[n++] = 0x00;                            /* data frame, port 0 */
    for(int i = 0; i < len; i++)
    {
        uint8_t b = ax25[i];
        if(n + 3 > cap) return 0;
        if(b == KISS_FEND)      { out[n++] = KISS_FESC; out[n++] = KISS_TFEND; }
        else if(b == KISS_FESC) { out[n++] = KISS_FESC; out[n++] = KISS_TFESC; }
        else                      out[n++] = b;
    }
    out[n++] = KISS_FEND;
    return n;
}

void kiss_rx_init(kiss_rx_t *k)
{
    memset(k, 0, sizeof(*k));
}

int kiss_rx_byte(kiss_rx_t *k, uint8_t b)
{
    if(b == KISS_FEND)
    {
        int n = (k->in && !k->cmd && !k->drop) ? k->n : 0;
        k->in   = true;             /* a FEND ends a frame and starts the next */
        k->cmd  = true;             /* the next byte is the command            */
        k->esc  = false;
        k->drop = false;
        k->n    = 0;
        return (n >= 16) ? n : 0;
    }
    if(!k->in) return 0;

    if(k->cmd)
    {
        k->cmd = false;
        /* low nibble 0 = data frame; anything else is a parameter: ignored */
        if((b & 0x0F) != 0) k->drop = true;
        return 0;
    }
    if(k->drop) return 0;

    if(k->esc)
    {
        k->esc = false;
        if(b == KISS_TFEND) b = KISS_FEND;
        else if(b == KISS_TFESC) b = KISS_FESC;
    }
    else if(b == KISS_FESC)
    {
        k->esc = true;
        return 0;
    }

    if(k->n < sizeof(k->buf)) k->buf[k->n++] = b;
    else k->drop = true;                         /* too long: not a frame */
    return 0;
}
