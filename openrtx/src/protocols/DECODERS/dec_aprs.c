/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_aprs.c -- APRS plug-in: AFSK 1200 Bd demodulator and AX.25 / APRS
 * parser of the Sarsat_UV-K1-5_RP2040 project (aprs_rx.c, aprs_parse.c).
 * One card per station (key = source callsign), updated on every packet.
 *
 * Two demodulators run side by side, like the multi-decoder TNCs (Dire
 * Wolf): one on the audio as received, one with the tone twist corrected,
 * and a frame heard by both is shown once. The twist depends on the chain:
 * in the background APRS of the FM listening the AT1846S de-emphasis is on
 * (2200 Hz ~5 dB under 1200 Hz), the second path pre-emphasises it back
 * flat; in the APRS mode the chip runs flat, the second path de-emphasises
 * for the transmitters that pre-emphasise their AFSK.
 */
#include "protocols/DECODERS/dec_mem.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"
#include "rtx/decoders.h"
#include "protocols/DECODERS/aprs_rx.h"
#include "protocols/DECODERS/aprs_parse.h"
#include "protocols/DECODERS/aprs_tlm.h"
#include "rtx/aprsmsg.h"
#include "interfaces/delays.h"

static aprs_rx_t *rx  = NULL;      /* audio as received   */
static aprs_rx_t *rx2 = NULL;      /* twist corrected     */
static uint32_t   blocks, nPkt;
static int32_t    dcQ8, prev, deem;  /* second path filters */
static int32_t    agcDcQ8, agcEnvQ4; /* background AGC     */
static uint32_t   lastHash, lastTick;
static bool       openSql = false;    /* decoder always on, see dec_aprs_setOpen */
static bool       flatRx  = false;    /* flat RX audio, see dec_aprs_setFlat     */

/*
 * Background APRS during FM listening (OpMode_FM): the audio level follows
 * the RX gain and the channel de-emphasis, often under the energy gate of
 * the demodulator, so it runs in its open-squelch mode (always decoding,
 * idle hiss tracked) like the UV-K5 v6 with SQL 0.
 */
void dec_aprs_setOpen(bool open)
{
    openSql = open;
    if(rx != NULL) aprs_rx_set_sql_open(rx, open);
}

static const char *kindName(uint8_t k)
{
    switch(k)
    {
        case APRS_KIND_POSITION:  return "POS";
        case APRS_KIND_OBJECT:    return "OBJ";
        case APRS_KIND_STATUS:    return "STATUS";
        case APRS_KIND_MESSAGE:   return "MSG";
        case APRS_KIND_TELEMETRY: return "TLM";
        default:                  return "";
    }
}

/* Compact decoded-weather summary ("25C 50% 220/6 g8 990hPa p0.4"). */
static void wxSummary(const aprs_info_t *in, char *w, int cap)
{
    int o = 0;
    w[0] = '\0';
    #define WXCAT(...) do { \
        if(o < cap - 1) { int r_ = snprintf(w + o, (size_t) (cap - o), __VA_ARGS__); \
            if(r_ > 0) o += r_; if(o > cap - 1) o = cap - 1; } } while(0)
    if(in->wx_temp != WX_NONE) WXCAT("%dC ", in->wx_temp);
    if(in->wx_hum  >= 0)       WXCAT("%d%% ", in->wx_hum);
    if(in->wx_wdir >= 0)       WXCAT("%03d/%d ", in->wx_wdir, in->wx_wspd);
    if(in->wx_gust >= 0)       WXCAT("g%d ", in->wx_gust);
    if(in->wx_press >= 0)      WXCAT("%dhPa ", in->wx_press);
    if(in->wx_rain >= 0)       WXCAT("p%d.%d", in->wx_rain / 10, in->wx_rain % 10);
    #undef WXCAT
}

/*
 * Digi path lines. The card draws its first detail line beside the station
 * symbol (x 30) and the next ones from x 7, in the 6 pt font (Ubuntu 6pt):
 * the callsigns are packed by their width in that font, a line cut after a
 * comma, the next ones indented, "+N" when the path does not fit.
 */
#define VIA_LINES  4               /* most lines of the path           */
#define VIA_W1     123             /* px left on the first line        */
#define VIA_WN     146             /* px left on the next ones         */
#define VIA_W_FIX  30              /* "  (fix)"                        */
#define VIA_W_MORE 14              /* "+N"                             */

static int viaWidth(const char *s, int n)
{
    int w = 0;
    for(int i = 0; i < n; i++)
    {
        char c = s[i];
        if((c == 'M') || (c == 'W'))      w += 11;
        else if(strchr("DNOQ", c))        w += 9;
        else if(strchr("BCGHKRU", c))     w += 8;
        else if(strchr("FJLSa", c))       w += 6;
        else if(strchr("-v", c))          w += 5;
        else if(strchr("Ii, ", c))        w += 3;
        else                              w += 7;
    }
    return w;
}

static void addVia(declog_entry_t *e, const char *via, bool fixed)
{
    const char *fix = fixed ? "  (fix)" : "";
    if(via[0] == '\0')
    {
        declog_add(e, DL_DIM, "direct%s", fix);
        return;
    }

    char line[DECLOG_CHARS];
    int  len  = snprintf(line, sizeof(line), "via ");
    int  px   = viaWidth(line, len), max = VIA_W1, calls = 0, nl = 1;
    int  left = 1;
    for(const char *c = via; *c != '\0'; c++) left += (*c == ',');

    for(const char *p = via; *p != '\0'; )
    {
        const char *q = strchr(p, ',');
        int  n    = (q != NULL) ? (int) (q - p) : (int) strlen(p);
        int  take = n + ((q != NULL) ? 1 : 0);          /* with its comma */
        int  w    = viaWidth(p, take);
        bool lastLine = (nl == VIA_LINES);
        int  room = max - ((lastLine && (left > 1)) ? VIA_W_MORE : 0);
        if((calls > 0) && ((px + w > room) || (len + take >= DECLOG_CHARS)))
        {
            if(lastLine)
            {
                if(line[len - 1] == ',') line[len - 1] = ' ';
                len += snprintf(line + len, sizeof(line) - (size_t) len, "+%d", left);
                px  += VIA_W_MORE;
                break;
            }
            declog_add(e, DL_DIM, "%s", line);
            nl++;
            len   = snprintf(line, sizeof(line), "  ");
            px    = viaWidth(line, len);
            max   = VIA_WN;
            calls = 0;
            continue;
        }
        memcpy(line + len, p, (size_t) take);
        len += take;
        line[len] = '\0';
        px += w;
        calls++;
        left--;
        p += take;
    }

    /* FEC-corrected frame: "(fix)" after the path, on a line of its own if
     * the last one is full */
    bool fixFits = (px + VIA_W_FIX <= max) && (len + 7 < DECLOG_CHARS);
    if(fixed && !fixFits && (nl < VIA_LINES))
    {
        declog_add(e, DL_DIM, "%s", line);
        line[0] = '\0';
        fixFits = true;
    }
    declog_add(e, DL_DIM, "%s%s", line, fixFits ? fix : "");
}

/* every intact frame also goes to the tap: digipeater, KISS TNC (OpMode_FM) */
static void (*frameTap)(const uint8_t *ax25, int len) = NULL;

void dec_aprs_setTap(void (*tap)(const uint8_t *ax25, int len))
{
    frameTap = tap;
}

/* the frame being shown was heard on HF (dec_aprs_frameHf) */
static bool hfFrame = false;

static void onPacket(const uint8_t *ax25, int len, bool fixed, void *user);

/* the live log is the one of another decoder when APRS runs beside it
 * (RM-08, a decoder kept on a VFO): the frame is put aside */
static void logPush(const declog_entry_t *e)
{
    if(declog_kind() == DEC_APRS) declog_push(e);
    else                          declog_pushSide(DEC_APRS, e);
}

void dec_aprs_frameHf(const uint8_t *ax25, int len, bool fixed)
{
    hfFrame = true;
    onPacket(ax25, len, fixed, NULL);
    hfFrame = false;
}

static void onPacket(const uint8_t *ax25, int len, bool fixed, void *user)
{
    (void) user;
    /* the same frame from the other demodulator: already shown. Both work on
     * the same samples and deliver within a few ms; the window stays shorter
     * than any real frame so that a station sending the same packet again is
     * never dropped (only the digipeater filters repeats) */
    uint32_t h = dec_hash(ax25, (size_t) len, 0x5A5A);
    uint32_t now = (uint32_t) getTick();
    if((h == lastHash) && ((now - lastTick) < 250)) return;
    lastHash = h;
    lastTick = now;
    nPkt++;

    /* a frame that only passed after a bit repair may be wrong: shown, but
     * neither repeated nor given to a KISS client; nor one heard on HF */
    if(!fixed && !hfFrame && (frameTap != NULL)) frameTap(ax25, len);

    aprs_info_t in;
    memset(&in, 0, sizeof(in));
    bool ok = aprs_parse(ax25, len, &in);

    declog_entry_t e;
    declog_init(&e, dec_hash(in.src, strlen(in.src), 0));

    if(!ok || (in.src[0] == '\0'))
    {
        declog_init(&e, 0);
        declog_add(&e, DL_TITLE, "AX.25 %d bytes", len);
        declog_add(&e, DL_DIM, "not an APRS frame");
        logPush(&e);
        return;
    }

    /* message machine: ack of our report, auto-ack, ADRASEC request (not
     * from HF: the answer would go out on VHF) */
    if((in.kind == APRS_KIND_MESSAGE) && !hfFrame) aprsmsg_rxMessage(&in);

    /* an object/item is known by its OWN name, not the station that sent it:
     * the title, the station card and the traffic line all key on `who` so the
     * object's position (station) and its text (traffic) land together. */
    bool isObj = (in.kind == APRS_KIND_OBJECT) && (in.name[0] != '\0');
    const char *who = isObj ? in.name : in.src;

    declog_add(&e, DL_TITLE, "%-10s %s", who, kindName(in.kind));
    e.symTable = in.sym_table;      /* station symbol, drawn by the UI */
    e.symCode  = in.sym_code;
    e.sub      = (uint8_t) in.kind;

    char via[96];                   /* up to 8 digis of 9 chars + commas */
    ax25_via_str(ax25, len, via, sizeof(via));
    if(hfFrame)
    {
        /* "via HF,..." on the card, the station and the map */
        size_t l = strlen(via), k = l ? 3 : 2;
        if(l + k < sizeof(via))
        {
            memmove(via + k, via, l + 1);
            memcpy(via, "HF,", k);
        }
    }
    addVia(&e, via, fixed);

    if(in.is_adrasec)
        declog_add(&e, DL_WARN, "ADRASEC position request");

    if(in.mice_msg[0] != '\0')
        declog_add(&e, (strcmp(in.mice_msg, "Urgence") == 0) ? DL_WARN : DL_INFO,
                   "Mic-E %s", in.mice_msg);

    if(isObj)                       /* who sent the object */
        declog_add(&e, DL_INFO, "par %s", in.src);
    else if(in.kind == APRS_KIND_MESSAGE && in.name[0] != '\0')
        declog_add(&e, DL_INFO, "to %s", in.name);

    if(in.has_pos)
    {
        char la[16], lo[16];
        declog_fmtDeg(la, sizeof(la), in.lat_e5);
        declog_fmtDeg(lo, sizeof(lo), in.lon_e5);
        declog_add(&e, DL_POS, "%s %s", la, lo);

        /* distance and bearing from the radio (GPS fix, or the Lat/Lon of
         * the APRS menu): numbers on the entry, the UI draws its compass
         * rose from them (the text line it replaces is gone) */
        int32_t  hla, hlo;
        uint32_t dm;
        uint16_t brg;
        if(declog_herePos(&hla, &hlo) &&
           aprs_geo(hla, hlo, in.lat_e5, in.lon_e5, &dm, &brg))
        {
            e.hasGeo = 1;
            e.dist_m = dm;
            e.brg    = brg;
        }

    }

    /* telemetry, with the definitions of the station when heard before
     * (aprs_tlm.c); a definition message is kept for its station */
    const aprstlm_lines_t *tlm = in.has_tlm ? aprstlm_format(in.src, &in) : NULL;
    char tlmDef = (in.kind == APRS_KIND_MESSAGE) ? aprstlm_noteDef(in.name, in.text) : 0;

    /* every APRS frame heard goes to the phone as a station: the map shows
     * only those carrying a position, the station list shows them all (user
     * 2026-11-21). A message's sender is surfaced as a message, not here. */
    if((in.src[0] != '\0') && (in.kind != APRS_KIND_MESSAGE))
    {
        aprsmsg_stn_t stn;
        memset(&stn, 0, sizeof(stn));
        strncpy(stn.src, who, sizeof(stn.src) - 1);
        stn.symTable  = in.sym_table;
        stn.symCode   = in.sym_code;
        stn.course    = in.has_course ? in.course_deg : -1;
        stn.speed_kmh = in.has_course ? in.speed_kmh : -1;
        stn.alt_m     = in.has_alt ? in.alt_m : INT32_MIN;
        stn.hasPos    = in.has_pos ? 1u : 0u;
        if(in.has_pos)
        {
            stn.lat_e5 = in.lat_e5;
            stn.lon_e5 = in.lon_e5;
            stn.hasGeo = e.hasGeo;
            stn.dist_m = e.dist_m;
            stn.brg    = e.brg;
        }
        strncpy(stn.via, via, sizeof(stn.via) - 1);
        if(in.has_wx)
        {
            char w[40];
            wxSummary(&in, w, (int) sizeof(w));
            strncpy(stn.text, w, sizeof(stn.text) - 1);
        }
        else
            strncpy(stn.text, in.text, sizeof(stn.text) - 1);
        aprsmsg_noteStation(&stn);
    }

    /* chronological traffic feed for the phone: every frame, any station. The
     * MIC-E message status (En route / Urgence ...) leads the body so the frame
     * is categorised even when it carries no free text (e.g. a bare ">=" radio
     * tag), and the phone's station card shows it too (its text is this feed). */
    {
        char tl[72], c[56], body[64];
        if(in.has_wx)        wxSummary(&in, c, (int) sizeof(c));
        else if(tlm != NULL) snprintf(c, sizeof(c), "%s %s%s%s", tlm->head, tlm->vals,
                                      (in.text[0] != '\0') ? " " : "", in.text);
        else { strncpy(c, in.text, sizeof(c) - 1); c[sizeof(c) - 1] = '\0'; }
        if(in.mice_msg[0] != '\0' && c[0] != '\0')
            snprintf(body, sizeof(body), "%s %s", in.mice_msg, c);
        else if(in.mice_msg[0] != '\0')
            snprintf(body, sizeof(body), "%s", in.mice_msg);
        else
            snprintf(body, sizeof(body), "%s", c);
        if(in.kind == APRS_KIND_MESSAGE)
            snprintf(tl, sizeof(tl), "%s>%s %s", in.src, in.name, body);
        else
            snprintf(tl, sizeof(tl), "%s %s %s", who, kindName(in.kind), body);
        aprsmsg_noteTraffic(tl);
    }
    if(in.has_wx)
    {
        /* decoded weather (station symbol '_'): wind, temperature/humidity,
         * pressure/rain, each present field only (F6DDS-3 and the like) */
        if(in.wx_wdir >= 0)
        {
            if(in.wx_gust >= 0)
                declog_add(&e, DL_MOVE, "vent %03d %dkm/h raf %d",
                           in.wx_wdir, in.wx_wspd, in.wx_gust);
            else
                declog_add(&e, DL_MOVE, "vent %03d %dkm/h", in.wx_wdir, in.wx_wspd);
        }
        if((in.wx_temp != WX_NONE) && (in.wx_hum >= 0))
            declog_add(&e, DL_METEO, "temp %dC hum %d", in.wx_temp, in.wx_hum);
        else if(in.wx_temp != WX_NONE)
            declog_add(&e, DL_METEO, "temp %dC", in.wx_temp);
        else if(in.wx_hum >= 0)
            declog_add(&e, DL_METEO, "hum %d", in.wx_hum);
        if((in.wx_press >= 0) && (in.wx_rain >= 0))
            declog_add(&e, DL_METEO, "%dhPa pluie %d.%dmm",
                       in.wx_press, in.wx_rain / 10, in.wx_rain % 10);
        else if(in.wx_press >= 0)
            declog_add(&e, DL_METEO, "press %dhPa", in.wx_press);
        else if(in.wx_rain >= 0)
            declog_add(&e, DL_METEO, "pluie %d.%dmm", in.wx_rain / 10, in.wx_rain % 10);
    }
    if(in.has_course || in.has_alt)
    {
        char a[24] = "", c[24] = "";
        if(in.has_course) snprintf(c, sizeof(c), "%03d %dkm/h ", in.course_deg, in.speed_kmh);
        if(in.has_alt)    snprintf(a, sizeof(a), "alt %ldm", (long) in.alt_m);
        declog_add(&e, DL_MOVE, "%s%s", c, a);
    }
    if(tlm != NULL)
    {
        declog_add(&e, DL_INFO, "%s", tlm->head);
        if(tlm->vals[0] != '\0')  declog_addWrapped(&e, DL_METEO, tlm->vals);
        if(tlm->bits[0] != '\0')  declog_addWrapped(&e, DL_INFO, tlm->bits);
    }
    if(tlmDef != 0)
        declog_add(&e, DL_INFO, "TLM %s kept", aprstlm_defName(tlmDef));
    if(in.text[0] != '\0')
        declog_addWrapped(&e, DL_TEXT, in.text);

    logPush(&e);
}

void dec_aprs_setFlat(bool flat)
{
    flatRx = flat;
}

void dec_aprs_stats(bool *run, bool *busy, uint32_t *pkt, uint32_t *bad)
{
    aprs_rx_t *a = rx, *b = rx2;
    *run  = (a != NULL);
    *busy = (a != NULL) && (aprs_rx_carrier(a) || ((b != NULL) && aprs_rx_carrier(b)));
    *pkt  = nPkt;
    /* only frames whose AX.25 UI header is sane: hiss alone makes bad CRCs */
    uint32_t ba = (a != NULL) ? a->n_fcs_bad_ui : 0, bb = (b != NULL) ? b->n_fcs_bad_ui : 0;
    *bad  = (ba > bb) ? ba : bb;
}

static bool start(uint32_t rate)
{
    rx  = (aprs_rx_t *) dec_alloc(sizeof(aprs_rx_t));
    rx2 = (aprs_rx_t *) dec_alloc(sizeof(aprs_rx_t));
    if(rx == NULL)
    {
        dec_free(rx2);
        rx2 = NULL;
        return false;
    }
    aprs_rx_init(rx, (int) rate, onPacket, NULL);
    aprs_rx_set_sql_open(rx, openSql);
    if(rx2 != NULL)                 /* the second path is optional */
    {
        aprs_rx_init(rx2, (int) rate, onPacket, NULL);
        aprs_rx_set_sql_open(rx2, openSql);
    }
    blocks = nPkt = 0;
    dcQ8 = 2048 << 8; prev = 0; deem = 0;
    agcDcQ8 = 2048 << 8; agcEnvQ4 = 50 << 4;
    lastHash = 0; lastTick = 0;
    if(declog_kind() == DEC_APRS) declog_status("listening 1200 Bd");
    return true;
}

/*
 * Background APRS (FM listening): the audio of the ADC tap follows the
 * operator's Gain RX and the de-emphasis, measured on air at rms 43 / peak
 * ~960 ADC counts on an S9 packet (2026-11-11): AFSK of ~60 counts with
 * impulses 20 times larger, below what the demodulator needs, while the
 * APRS mode (own gain, flat profile) decoded the same packets. Here the
 * impulses are clipped at 6 x the mean level and the audio brought to a
 * mean of ~400 counts (gain 1 to 32, ~40 ms), whatever Gain RX.
 */
static uint16_t agc(uint16_t s)
{
    int32_t x = (int32_t) s;
    agcDcQ8 += ((x << 8) - agcDcQ8) >> 11;                 /* DC, ~150 ms */
    int32_t a   = x - (agcDcQ8 >> 8);
    int32_t env = agcEnvQ4 >> 4;
    if(env < 3) env = 3;
    int32_t lim = env * 6;
    if(a >  lim) a =  lim;
    if(a < -lim) a = -lim;
    int32_t m = (a < 0) ? -a : a;
    agcEnvQ4 += ((m << 4) - agcEnvQ4) >> 9;                /* mean |x|, ~40 ms */
    int32_t g = (400 << 8) / env;
    if(g < (1 << 8))  g = 1 << 8;
    if(g > (32 << 8)) g = 32 << 8;
    int32_t y = 2048 + ((a * g) >> 8);
    if(y < 0) y = 0;
    if(y > 4095) y = 4095;
    return (uint16_t) y;
}

/* Twist correction at 13.2 kHz, on the ADC counts (12 bit, DC ~2048):
 * pre-emphasis y = x - 0.9 x[-1] (+4.9 dB at 2200 Hz over 1200 Hz, the
 * inverse of the 750 us de-emphasis), or de-emphasis, one pole at ~500 Hz
 * (-4.6 dB), each scaled back to about the input level. */
static uint16_t twist(uint16_t s)
{
    int32_t x = (int32_t) s;
    dcQ8 += ((x << 8) - dcQ8) >> 10;
    int32_t a = x - (dcQ8 >> 8);
    int32_t y;
    if(openSql && !flatRx)
    {
        y = a - (prev * 230) / 256;
        y = (y * 3) / 2;
    }
    else
    {
        deem += ((a - deem) * 54) >> 8;
        y = deem * 3;
    }
    prev = a;
    y += 2048;
    if(y < 0) y = 0;
    if(y > 4095) y = 4095;
    return (uint16_t) y;
}

static void feed(const int16_t *adc, size_t n)
{
    if(rx == NULL) return;
    for(size_t i = 0; i < n; i++)
    {
        uint16_t s = (uint16_t) (adc[i] & 0x0FFF);
        if(openSql) s = agc(s);
        aprs_rx_sample(rx, s);
        if(rx2 != NULL) aprs_rx_sample(rx2, twist(s));
    }

    if((++blocks % 10) == 0)
    {
        bool car = aprs_rx_carrier(rx) || ((rx2 != NULL) && aprs_rx_carrier(rx2));
        uint32_t bad = rx->n_fcs_bad;
        char s[48];
        snprintf(s, sizeof(s), "%s  %lu pkt  %lu bad", car ? "CARRIER" : "listen",
                 (unsigned long) nPkt, (unsigned long) bad);
        if(declog_kind() == DEC_APRS) declog_status(s);
    }
}

static void stop(void)
{
    dec_free(rx);
    dec_free(rx2);
    rx  = NULL;
    rx2 = NULL;
}

const decoder_t dec_aprs = { "APRS", APRS_RX_SAMPLE_RATE_HZ, start, feed, stop };
