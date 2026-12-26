/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * See btlink_RD55.h.
 */
#include <string.h>
#include "btlink_RD55.h"
#include "bt_RD55.h"
#include "drivers/SSTV/sstv_image_RD55.h"
#include "drivers/NVM/nvmem_RD55.h"
#include "rtx/rtx.h"
#include "rtx/sstvsend.h"
#include "rtx/aprsmsg.h"
#include "rtx/decoders.h"
#include "core/crc.h"
#include "core/cps.h"
#include "interfaces/cps_io.h"
#ifdef PLATFORM_RM08
#include "drivers/display/display_RM08.h"
#include "drivers/baseband/si4732_RM08.h"
#include "core/sattable.h"
#include "protocols/DECODERS/dec_ft8.h"
#include "protocols/DECODERS/dec_hftext.h"
extern bool hf_linkState(uint8_t *dec, uint8_t *md, uint32_t *hz);     /* ui_hf.c */
#endif
#include "core/state.h"
#include "interfaces/delays.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/sstv_view.h"
#include "protocols/DECODERS/sstv_shots.h"
#include "protocols/DECODERS/sstv_tx.h"

#define FRAME_MAX   (4 + 4 + BTLINK_MAX_DATA + 2)
#define FRAME_GAP   500         /* ms: an unfinished frame is dropped       */
#define IMG_HEADER  16          /* header of the picture area (sstv_image)  */

static uint8_t  frame[FRAME_MAX];
static uint16_t have    = 0;
static uint32_t lastMs  = 0;

static bool     active  = false;        /* between BEGIN and END            */
static bool     toSsb   = false;        /* RM-08: the transfer is the SSB patch */
static bool     toSat   = false;        /* RM-08: the table of the satellites */
static uint32_t photoMs = 0;            /* last picture-protocol frame      */

static uint32_t total   = 0, next = 0;
static uint16_t stored  = 0;
static bool     done    = false;        /* a picture was stored: not told yet */
static uint32_t frameMs = 0;            /* last valid frame */

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

static void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t) v; p[1] = (uint8_t) (v >> 8); p[2] = (uint8_t) (v >> 16); p[3] = (uint8_t) (v >> 24);
}

static void sendFrame(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len)
{
    uint8_t out[4 + 168 + 2];
    if(len > 168) return;
    out[0] = BTLINK_SOF;
    out[1] = type;
    out[2] = seq;
    out[3] = len;
    memcpy(out + 4, payload, len);
    uint16_t crc = crc_ccitt(out + 1, (size_t) len + 3);
    out[4 + len] = (uint8_t) (crc >> 8);
    out[5 + len] = (uint8_t) crc;
    rd55bt_write(out, (size_t) len + 6);
}

/* a block of received audio (RM-08): its own count as sequence number */
void btlink_audio(const uint8_t *blk, uint8_t len)
{
    static uint8_t n = 0;
    sendFrame(BTL_AUDIO, n++, blk, len);
}

/* Serial speed of the module: false where it is fixed (RD-55); the RM-08
 * driver gives its own (bt_RM08.c) */
__attribute__((weak)) bool rd55bt_speed(uint8_t sel, uint8_t *cur)
{
    (void) sel; (void) cur;
    return false;
}

/* key of the application: tick of its last "on" frame, 0 = released */
static volatile uint32_t pttMs = 0;
#define BTL_PTT_TTL 1500u
/* audio link of the phone open: tick of the last frame saying so */
static volatile uint32_t audMs = 0;
bool btlink_appAudio(void)
{
    uint32_t t = audMs;
    if(t == 0) return false;
    if(((uint32_t) getTick() - t) > 5000u) { audMs = 0; return false; }
    return true;
}
static volatile bool pttVoice = false;
bool btlink_appPtt(void)
{
    uint32_t t = pttMs;
    if(t == 0) return false;
    if(((uint32_t) getTick() - t) > BTL_PTT_TTL) { pttMs = 0; return false; }
    return true;
}

bool btlink_appVoice(void) { return btlink_appPtt() && pttVoice; }

static void reply(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len)
{
    sendFrame((uint8_t) (type | 0x80), seq, payload, len);
}

/* state(1) kind(1) seq(1) tries(1) to[10] of the report / message machine */
static uint8_t msgState(uint8_t *r)
{
    r[0] = aprsmsg_state();
    r[1] = aprsmsg_kind();
    r[2] = aprsmsg_seq();
    r[3] = aprsmsg_tries();
    memset(r + 4, 0, 10);
    strncpy((char *) (r + 4), aprsmsg_curTo(), 9);
    return 14;
}

static uint8_t statusOf(int ret)
{
    switch(ret)
    {
        case 0:  return BTL_OK;
        case -1: return BTL_REFUSED;
        case -2: return BTL_FLASH;
        case -3: return BTL_CHECKSUM;
        default: return BTL_BADREQ;
    }
}

/* STNRX payload for a heard station; returns its length. */
/* Station GEOMETRY only (position, symbol, movement) -- kept small so the BLE
 * module delivers it reliably. The text (comment, telemetry) travels on the
 * reliable traffic feed instead: a big STNRX was being dropped for stations
 * with a long comment, which then showed "no position" (user 2026-11-21). */
static uint8_t stnPayload(const aprsmsg_stn_t *stn, uint8_t *r)
{
    memset(r, 0, 61);
    memcpy(r, stn->src, 9);
    r[10] = (uint8_t) stn->lat_e5;        r[11] = (uint8_t)(stn->lat_e5 >> 8);
    r[12] = (uint8_t)(stn->lat_e5 >> 16); r[13] = (uint8_t)(stn->lat_e5 >> 24);
    r[14] = (uint8_t) stn->lon_e5;        r[15] = (uint8_t)(stn->lon_e5 >> 8);
    r[16] = (uint8_t)(stn->lon_e5 >> 16); r[17] = (uint8_t)(stn->lon_e5 >> 24);
    r[18] = (uint8_t) stn->symTable;
    r[19] = (uint8_t) stn->symCode;
    r[20] = (uint8_t) stn->course;       r[21] = (uint8_t)(stn->course >> 8);
    r[22] = (uint8_t) stn->speed_kmh;    r[23] = (uint8_t)(stn->speed_kmh >> 8);
    r[24] = (uint8_t) stn->alt_m;        r[25] = (uint8_t)(stn->alt_m >> 8);
    r[26] = (uint8_t)(stn->alt_m >> 16); r[27] = (uint8_t)(stn->alt_m >> 24);
    r[28] = (uint8_t) stn->dist_m;       r[29] = (uint8_t)(stn->dist_m >> 8);
    r[30] = (uint8_t)(stn->dist_m >> 16);r[31] = (uint8_t)(stn->dist_m >> 24);
    r[32] = (uint8_t) stn->brg;          r[33] = (uint8_t)(stn->brg >> 8);
    r[34] = stn->hasGeo ? 1 : 0;
    memcpy(r + 35, stn->via, 25);
    r[60] = stn->hasPos ? 1 : 0;         /* 0 = heard, no position (list only) */
    return 61;                           /* geometry only; text goes on the traffic feed */
}

/* MSGRX payload for a received message; returns its length. */
static uint8_t msgPayload(const char *src, const char *no, const char *text, uint8_t *r)
{
    memset(r, 0, 18 + 68);
    strncpy((char *) r, src, 9);
    strncpy((char *) (r + 10), no, 7);
    size_t n = strlen(text);
    if(n > 67) n = 67;
    memcpy(r + 18, text, n);
    return (uint8_t) (18 + n);
}

/* MSGSTATE change tracking for the poll reply */
static uint8_t pollSt = 0xFF, pollSeq = 0, pollTries = 0;

/* A station's geometry (STNRX) is sent 3x: the BLE module silently drops a
 * notification now and then, and a station heard only once would otherwise
 * lose its position for good (its single STNRX gone), showing "no position" in
 * the app while the radio itself has the fix (user 2026-11-21, ON7RD et al.).
 * The app updates a station by callsign, so a duplicate is idempotent. */
static aprsmsg_stn_t stnHold;
static uint8_t       stnHoldLeft = 0;
static volatile uint8_t  scanReq     = 0xFF;     /* scan asked (BTL_SCAN): b7 on, b0-1 VFO, 3 = in use */

/* Decoder mirror cursor (declog cross-mode history, declog_bleTake) */
static uint32_t decStamp = 0;

/* Mode request of the app, consumed by the UI thread (BTL_MODESET) */
static volatile uint8_t  modeReqKind = 0xFE;     /* 0xFE = none */
static uint32_t          modeReqFreq = 0;
static uint8_t           modeReqRx   = 0xFF;     /* 0xFF = keep */
static uint32_t          modeReqMs   = 0;        /* when it was asked */
static volatile uint8_t  vfoReq      = 0xFF;     /* VFO asked (BTL_VFOSEL), 0xFF = none */

/* Channel change asked (BTL_CHWRITE / BTL_CHDEL), applied by the UI thread */
static volatile uint8_t  chOp        = 0;        /* 0 none, 1 write, 2 delete */
static uint16_t          chPos       = 0;
static uint8_t           chWire[BTL_CH_WIRE_POS];
static bool              chHasPos    = false;    /* the request carried the place */
static volatile uint8_t  chResult    = BTL_OK;
static volatile uint8_t  chSerial    = 0;

/*
 * The place of the station in ch_location (cps.h geo_t): whole degrees and
 * ten-thousandths of a degree (11 m). The sign is the whole part's, and bit 15
 * of the fraction between -1 and 0 degree, where the whole part cannot say
 * it. All zeros (a channel never given a place) = none.
 */
static void placeSet(geo_t *g, int32_t lat, int32_t lon)
{
    memset(g, 0, sizeof(*g));
    if((lat == BTL_CH_NOPOS) || (lon == BTL_CH_NOPOS)) return;
    if((lat < -90000000) || (lat > 90000000) || (lon < -180000000) || (lon > 180000000)) return;
    int32_t a = lat / 100, o = lon / 100;        /* ten-thousandths, towards zero */
    if((a == 0) && (o == 0)) o = 1;              /* exactly 0/0: kept apart from "none" */
    uint32_t ua = (uint32_t) ((a < 0) ? -a : a), uo = (uint32_t) ((o < 0) ? -o : o);
    g->ch_lat_int = (int8_t)  (a / 10000);
    g->ch_lat_dec = (uint16_t) ((ua % 10000) | (((a < 0) && (ua < 10000)) ? 0x8000 : 0));
    g->ch_lon_int = (int16_t) (o / 10000);
    g->ch_lon_dec = (uint16_t) ((uo % 10000) | (((o < 0) && (uo < 10000)) ? 0x8000 : 0));
}

bool btlink_chanPlace(const void *channel, int32_t *lat, int32_t *lon)
{
    const geo_t *g = &((const channel_t *) channel)->ch_location;
    if((g->ch_lat_int == 0) && (g->ch_lat_dec == 0) && (g->ch_lon_int == 0) && (g->ch_lon_dec == 0))
        return false;
    int32_t fa = (int32_t) (g->ch_lat_dec & 0x7FFF), fo = (int32_t) (g->ch_lon_dec & 0x7FFF);
    bool    na = (g->ch_lat_int < 0) || (g->ch_lat_dec & 0x8000);
    bool    no = (g->ch_lon_int < 0) || (g->ch_lon_dec & 0x8000);
    int32_t a  = (int32_t) ((g->ch_lat_int < 0) ? -g->ch_lat_int : g->ch_lat_int) * 10000 + fa;
    int32_t o  = (int32_t) ((g->ch_lon_int < 0) ? -g->ch_lon_int : g->ch_lon_int) * 10000 + fo;
    *lat = (na ? -a : a) * 100;
    *lon = (no ? -o : o) * 100;
    return true;
}

/* the place typed on the radio (its channel table): has false = none */
void btlink_chanPlaceSet(void *channel, bool has, int32_t lat, int32_t lon)
{
    geo_t *g = &((channel_t *) channel)->ch_location;
    if(has) placeSet(g, lat, lon);
    else    memset(g, 0, sizeof(*g));
}

static void chanToWire(const channel_t *c, uint8_t *w)
{
    int32_t lat = BTL_CH_NOPOS, lon = BTL_CH_NOPOS;
    (void) btlink_chanPlace(c, &lat, &lon);
    wr32(w + BTL_CH_WIRE, (uint32_t) lat);
    wr32(w + BTL_CH_WIRE + 4, (uint32_t) lon);
    wr32(w, c->rx_frequency);
    wr32(w + 4, c->tx_frequency);
    wr32(w + 8, c->power);
    w[12] = (uint8_t) (((c->bandwidth == BW_25) ? 1 : 0) | (c->rx_only ? 4 : 0) |
                       (c->discri ? 8 : 0) | (c->am ? 16 : 0) |
                       (c->scanList_index ? 32 : 0));       /* in the scan list */
    w[13] = c->mode;
    w[14] = (uint8_t) ((c->fm.rxToneEn ? 0x80 : 0) | c->fm.rxTone);
    w[15] = (uint8_t) ((c->fm.txToneEn ? 0x80 : 0) | c->fm.txTone);
    w[16] = c->fm.rxDcs;
    w[17] = c->fm.txDcs;
    memset(w + 18, 0, 16);
    strncpy((char *) (w + 18), c->name, 16);
}

void btlink_chanFromWire(const uint8_t *w, void *channel)
{
    channel_t *c = (channel_t *) channel;
    c->rx_frequency = rd32(w);
    c->tx_frequency = rd32(w + 4);
    c->power        = rd32(w + 8);
    c->bandwidth    = (w[12] & 1) ? BW_25 : BW_12_5;
    c->rx_only      = (w[12] & 4) ? 1 : 0;
    c->discri       = (w[12] & 8) ? 1 : 0;
    c->am           = (w[12] & 16) ? 1 : 0;
    c->scanList_index = (w[12] & 32) ? 1 : 0;
    c->mode         = (w[13] == OPMODE_FM) ? OPMODE_FM : c->mode;
    c->fm.rxToneEn  = (w[14] & 0x80) ? 1 : 0;
    c->fm.rxTone    = (uint8_t) (((w[14] & 0x7F) < CTCSS_FREQ_NUM) ? (w[14] & 0x7F) : 0);
    c->fm.txToneEn  = (w[15] & 0x80) ? 1 : 0;
    c->fm.txTone    = (uint8_t) (((w[15] & 0x7F) < CTCSS_FREQ_NUM) ? (w[15] & 0x7F) : 0);
    c->fm.rxDcs     = w[16];
    c->fm.txDcs     = w[17];
    memset(c->name, 0, sizeof(c->name));
    memcpy(c->name, w + 18, 16);
    /* the place, when the application sent it (else the channel keeps its own) */
    if(chHasPos)
        placeSet(&c->ch_location, (int32_t) rd32(w + BTL_CH_WIRE), (int32_t) rd32(w + BTL_CH_WIRE + 4));
}

bool btlink_takeChanRequest(uint8_t *op, uint16_t *pos, uint8_t wire[BTL_CH_WIRE_POS])
{
    if(chOp == 0) return false;
    *op  = chOp;
    *pos = chPos;
    memcpy(wire, chWire, BTL_CH_WIRE_POS);
    return true;
}

void btlink_chanDone(bool ok)
{
    chResult = ok ? BTL_OK : BTL_FLASH;
    chSerial++;
    chOp = 0;                                    /* last: frees the slot */
}

/* Radio status, the payload of an empty POLL reply: freq(4) rssi(2 s16)
 * kind(1) flags(1) sstvState(1) sstvPct(1). Reads of the shared state are
 * plain aligned loads: fine for a display refreshed 3x a second. */
static uint8_t statusPayload(uint8_t *r)
{
    uint32_t f  = state.channel.rx_frequency;
    int32_t  rs = (int32_t) state.rssi;
    if(rs < -32768) rs = -32768;
    if(rs > 0)      rs = 0;
    bool    dec = declog_active();
    uint8_t sst = sstvsend_state();

    r[0] = (uint8_t) f;         r[1] = (uint8_t) (f >> 8);
    r[2] = (uint8_t) (f >> 16); r[3] = (uint8_t) (f >> 24);
    r[4] = (uint8_t) rs;        r[5] = (uint8_t) (rs >> 8);
    r[6] = dec ? declog_kind() : 0xFF;
    r[7] = (uint8_t) ((dec ? 1 : 0) | ((sst == SSTVSEND_TX) ? 2 : 0));
    r[8] = sst;
    r[9] = sstvsend_percent();
    /* reception of the FM channel: modulation (FM / DISC / AM) and width,
     * what the app's VFO card mirrors; meaningless in the other opmodes */
    if(state.channel.mode == OPMODE_FM)
        r[10] = (uint8_t) ((state.channel.am ? 2 : (state.channel.discri ? 1 : 0))
                           | ((state.channel.bandwidth == BW_12_5) ? 0x10 : 0));
    else
        r[10] = 0xFF;
    #ifdef PLATFORM_RM08
    r[11] = 4;                              /* model: RM-08 (2 = the three-VFO portable) */
    r[12] = si4732_patchWhere();            /* the SSB patch of the SI4732 */
    uint32_t made = 0;
    r[13] = satt_count(&made);              /* the table of the satellites */
    wr32(r + 14, made);
    {
        uint8_t  hd, hm;
        uint32_t hz;
        r[18] = hf_linkState(&hd, &hm, &hz) ? (uint8_t) (0x80u | (hd & 7u)) : 0;
    }
    return 19;
    #else
    r[11] = 1;                              /* RD-55 Pro */
    return 12;
    #endif
}

#ifdef PLATFORM_RM08
/* HFREAD: the HF receiver, then its FT8 messages and the CW / RTTY text
 * from where the application is, as much as one frame carries (sendFrame:
 * 168 bytes); see btlink_RD55.h */
#define HF_MAX  168
static uint8_t   hfBuf[HF_MAX];
static ft8_msg_t hfMsgs[4];

static uint8_t hfPayload(const uint8_t *p, uint8_t len)
{
    uint32_t after = (len >= 4) ? rd32(p) : 0;
    uint32_t pos   = (len >= 8) ? rd32(p + 4) : 0;
    uint8_t  dec = 0, md = 0;
    uint32_t hz  = 0;
    bool     open = hf_linkState(&dec, &md, &hz);
    ft8_info_t fi;
    ft8_info(&fi);

    uint8_t *b = hfBuf;
    b[0] = (uint8_t) ((open ? 1u : 0u) | ((dec & 7u) << 1) | ((fi.clock & 3u) << 4));
    b[1] = md;
    wr32(b + 2, hz);
    /* the line of state of the text decoders (speed, tones) */
    char st[25] = "";
    if(open && ((dec == 3) || (dec == 4) || (dec == 6))) hft_status(st, sizeof(st));
    uint8_t sl = (uint8_t) strlen(st);
    b[24] = sl;
    memcpy(b + 25, st, sl);
    uint8_t k = (uint8_t) (25u + sl);

    uint32_t first = 0, newest = 0;
    uint8_t  n = ft8_messagesAfter(after, hfMsgs, 4, &first, &newest), nf = 0;
    for(; nf < n; nf++)
    {
        const ft8_msg_t *m = &hfMsgs[nf];
        const char *z = memchr(m->text, 0, sizeof(m->text));
        uint8_t tl = (uint8_t) ((z != NULL) ? (size_t) (z - m->text) : (sizeof(m->text) - 1));
        if(k + 9u + tl > HF_MAX) break;             /* the next frame */
        wr32(b + k, m->sod);
        b[k + 4] = (uint8_t) m->snr;
        b[k + 5] = (uint8_t) m->dt;
        b[k + 6] = (uint8_t) m->hz;
        b[k + 7] = (uint8_t) (m->hz >> 8);
        b[k + 8] = tl;
        memcpy(b + k + 9, m->text, tl);
        k = (uint8_t) (k + 9u + tl);
    }
    wr32(b + 6, newest);
    wr32(b + 10, first);
    b[14] = nf;

    uint32_t start = 0, total = 0;
    uint8_t  nt = hft_textSince(pos, (char *) (b + k), (uint8_t) (HF_MAX - k), &start, &total);
    wr32(b + 15, total);
    wr32(b + 19, start);
    b[23] = nt;
    return (uint8_t) (k + nt);
}
#endif

static void handle(uint8_t type, uint8_t seq, const uint8_t *p, uint8_t len)
{
    uint8_t r[20];

    /* a picture transfer owns the thin radio -> phone pipe: its frames
     * mark the moment, and the APRS pushes hold off (the station frames
     * were stealing the block acknowledgements' bandwidth). Only the
     * transfer's own frames (BEGIN + the DATA blocks) arm this -- a HELLO
     * status poll, which the app sends every few seconds, must NOT, or it
     * would stall the station pushes for 2 s each time (user, 2026-11-21:
     * "2 stations, pause, reprise"). */
    if((type == BTL_BEGIN) || (type == BTL_DATA)) photoMs = (uint32_t) getTick();

    switch(type)
    {
        case BTL_HELLO:
        {
            uint8_t  fmt = 0;
            uint32_t n   = 0;
            bool     has = sstvimg_stored(&fmt, &n);
            r[0] = 1;
            r[1] = BTLINK_MAX_DATA;
            wr32(r + 2, RD55_IMG_SIZE - IMG_HEADER);
            r[6] = has ? 1 : 0;
            r[7] = fmt;
            wr32(r + 8, n);
            reply(type, seq, r, 12);
            break;
        }

        case BTL_BEGIN:
            active = false;
            toSsb  = false;
            toSat  = false;
            if(len != 7) r[0] = BTL_BADREQ;
            #ifdef PLATFORM_RM08
            else if(p[0] == BTL_FMT_SAT)
            {
                r[0]  = statusOf(satt_begin(rd32(p + 1), (uint16_t) (p[5] | (p[6] << 8))));
                toSat = (r[0] == BTL_OK);
            }
            else if(p[0] == BTL_FMT_SSB)
            {
                /* not while the SI4732 is loading the patch from there */
                si4732_stat_t st;
                si4732_getStatus(&st);
                if(st.state == SI4732_ST_BUSY) r[0] = BTL_BUSY;
                else
                {
                    r[0]  = statusOf(si4732_patchBegin(rd32(p + 1), (uint16_t) (p[5] | (p[6] << 8))));
                    toSsb = (r[0] == BTL_OK);
                }
            }
            #endif
            else if(sstvsend_state() == SSTVSEND_TX) r[0] = BTL_BUSY;   /* the picture is on the air */
            else r[0] = statusOf(sstvimg_storeBegin(p[0], rd32(p + 1), (uint16_t) (p[5] | (p[6] << 8))));
            if(r[0] == BTL_OK)
            {
                active = true;
                total  = rd32(p + 1);
                next   = 0;
            }
            reply(type, seq, r, 1);
            break;

        case BTL_DATA:
            if(!active || (len < 5)) r[0] = BTL_BADREQ;
            else
            {
                uint32_t off = rd32(p);
                uint32_t n   = (uint32_t) len - 4;
                if((off + n) <= next) r[0] = BTL_OK;            /* sent again: already there */
                else if(off != next)  r[0] = BTL_BADREQ;        /* a block is missing */
                else
                {
                    #ifdef PLATFORM_RM08
                    if(toSsb)      r[0] = statusOf(si4732_patchData(off, p + 4, n));
                    else if(toSat) r[0] = statusOf(satt_data(off, p + 4, n));
                    else
                    #endif
                    r[0] = statusOf(sstvimg_storeData(off, p + 4, n));
                    if(r[0] == BTL_OK) next += n;
                    else if(r[0] == BTL_FLASH) active = false;
                }
            }
            wr32(r + 1, next);
            reply(type, seq, r, 5);
            break;

        case BTL_END:
            if(!active) r[0] = BTL_BADREQ;
            #ifdef PLATFORM_RM08
            else if(toSsb)
            {
                r[0]   = statusOf(si4732_patchEnd());
                active = false;
                toSsb  = false;
            }
            else if(toSat)
            {
                r[0]   = statusOf(satt_end());
                active = false;
                toSat  = false;
            }
            #endif
            else
            {
                r[0]   = statusOf(sstvimg_storeEnd());
                active = false;
                if(r[0] == BTL_OK)
                {
                    if(stored < 0xFFFF) stored++;
                    done = true;
                }
            }
            reply(type, seq, r, 1);
            break;

        case BTL_ABORT:
            active = false;
            toSsb  = false;
            toSat  = false;
            r[0]   = BTL_OK;
            reply(type, seq, r, 1);
            break;

        case BTL_MSGSTATE:
            reply(type, seq, r, msgState(r));
            break;

        case BTL_MSGSEND:
        {
            /* to[10] then the text; the radio's machine does the rest */
            char to[10], text[APRSMSG_TXT_LEN + 1];
            if(len < 11) { r[0] = BTL_BADREQ; r[1] = 0; reply(type, seq, r, 2); break; }
            memcpy(to, p, 10);
            to[9] = '\0';
            uint8_t n = (uint8_t) (len - 10);
            if(n > APRSMSG_TXT_LEN) n = APRSMSG_TXT_LEN;
            memcpy(text, p + 10, n);
            text[n] = '\0';
            r[0] = aprsmsg_startFreeTo(to, text) ? BTL_OK : BTL_REFUSED;
            r[1] = aprsmsg_seq();
            reply(type, seq, r, 2);
            break;
        }

        case BTL_RPTSEND:
            if(len < 3) { r[0] = BTL_BADREQ; r[1] = 0; }
            else
            {
                aprsmsg_setSig(p[0]);
                aprsmsg_setDir((uint16_t) (p[1] | (p[2] << 8)));
                r[0] = aprsmsg_start121() ? BTL_OK : BTL_REFUSED;
                r[1] = aprsmsg_seq();
            }
            reply(type, seq, r, 2);
            break;

        case BTL_SARSEND:
            r[0] = aprsmsg_startBeacon() ? BTL_OK : BTL_REFUSED;
            r[1] = aprsmsg_seq();
            reply(type, seq, r, 2);
            break;

        /* the app asks for the next pending item; reply with exactly one, so
         * it travels as a REPLY (the module delivers those, unlike idle
         * notifications). Priority: a message-machine change, then a station,
         * then a received message, else an empty poll reply. */
        case BTL_POLL:
        {
            uint8_t st = aprsmsg_state(), sq = aprsmsg_seq(), tr = aprsmsg_tries();
            if((st != pollSt) || (sq != pollSeq) || (tr != pollTries))
            {
                pollSt = st; pollSeq = sq; pollTries = tr;
                reply(BTL_MSGSTATE, seq, r, msgState(r));
                break;
            }
            if((stnHoldLeft > 0) || aprsmsg_takeStation(&stnHold))
            {
                if(stnHoldLeft == 0) stnHoldLeft = 3;   /* send this geometry 3x */
                uint8_t sr[61];
                uint8_t n = stnPayload(&stnHold, sr);
                reply(BTL_STNRX, seq, sr, n);
                stnHoldLeft--;
                break;
            }
            char src[10], no[8], text[68];
            if(aprsmsg_takeRx(src, no, text))
            {
                uint8_t mr[18 + 68];
                uint8_t n = msgPayload(src, no, text, mr);
                reply(BTL_MSGRX, seq, mr, n);
                break;
            }
            /* decoder mirror: one declog entry per poll. Built inside the
             * receive buffer: the POLL frame it held is fully handled, and
             * reply() copies the payload out before anything else comes in
             * -- no new stack, no new static (the RD-55 RAM is counted). */
            uint8_t n2 = declog_bleTake(&decStamp, frame + 4, 160);
            if(n2 != 0)
            {
                reply(BTL_DECRX, seq, frame + 4, n2);
                break;
            }
            char tl[64];
            if(aprsmsg_takeTraffic(tl, sizeof(tl)))
            {
                reply(BTL_TRAFFIC, seq, (const uint8_t *) tl, (uint8_t) strlen(tl));
                break;
            }
            reply(BTL_POLL, seq, r, statusPayload(r));   /* nothing pending:
                                                            the radio status */
            break;
        }

        case BTL_IMGINFO:
        {
            const sstv_view_t *v = sstv_getView();
            uint8_t ir[28];
            memset(ir, 0, sizeof(ir));
            if((v == NULL) || (v->pix == NULL)) ir[0] = 0;
            else if(v->inProgress)              ir[0] = 1;
            else                                ir[0] = (v->images > 0) ? 2 : 0;
            ir[1] = SSTV_VIEW_W;
            ir[2] = SSTV_VIEW_H;
            ir[3] = 1;                                   /* RGB332 */
            if(v != NULL)
            {
                ir[4]  = (uint8_t) v->srcLine;   ir[5] = (uint8_t) (v->srcLine >> 8);
                ir[6]  = (uint8_t) v->srcHeight; ir[7] = (uint8_t) (v->srcHeight >> 8);
                wr32(ir + 8, v->lines);
                uint32_t im = v->images;
                if(im > 0xFFFF) im = 0xFFFF;
                ir[12] = (uint8_t) im; ir[13] = (uint8_t) (im >> 8);
                strncpy((char *) (ir + 14), v->mode, 13);
            }
            reply(type, seq, ir, 28);
            break;
        }

        case BTL_IMGREAD:
        {
            const sstv_view_t *v = sstv_getView();
            uint8_t row = (len >= 1) ? p[0] : 0;
            if((v == NULL) || (v->pix == NULL) || (row >= SSTV_VIEW_H))
            {
                r[0] = row;
                reply(type, seq, r, 1);                  /* nothing to read */
                break;
            }
            /* one picture row, built in the receive buffer (see DECRX): the
             * rtx thread may be writing the row at the same moment -- a torn
             * pixel on a live image, repainted by the next pass */
            frame[4] = row;
            #ifdef SSTV_PIX_332
            memcpy(frame + 5, v->pix + ((size_t) row * SSTV_VIEW_W),
                   SSTV_VIEW_W);
            #else
            /* the link carries RGB332 rows */
            for(uint16_t i = 0; i < SSTV_VIEW_W; i++)
            {
                uint16_t c = v->pix[(size_t) row * SSTV_VIEW_W + i];
                frame[5 + i] = (uint8_t) (((c >> 13) << 5) | (((c >> 8) & 7) << 2) | ((c >> 3) & 3));
            }
            #endif
            reply(type, seq, frame + 4, 1 + SSTV_VIEW_W);
            break;
        }

        case BTL_SHOTINFO:
        {
            /* the picture kept in the flash, at the size it was received */
            sstv_shot_t sh;
            uint8_t ir[31];
            memset(ir, 0, sizeof(ir));
            bool have = sstv_shotInfo(&sh);
            const sstv_view_t *v = sstv_getView();
            ir[0] = have ? 2 : (((v != NULL) && v->inProgress) ? 1 : 0);
            if(have)
            {
                ir[1] = (uint8_t) sh.w;    ir[2] = (uint8_t) (sh.w >> 8);
                ir[3] = (uint8_t) sh.h;    ir[4] = (uint8_t) (sh.h >> 8);
                ir[5] = 0;                                  /* RGB565 LE */
                ir[6] = (uint8_t) sh.srcW; ir[7] = (uint8_t) (sh.srcW >> 8);
                ir[8] = (uint8_t) sh.srcH; ir[9] = (uint8_t) (sh.srcH >> 8);
                uint32_t rows = (sh.rows > 0xFFFF) ? 0xFFFF : sh.rows;
                ir[10] = (uint8_t) rows;   ir[11] = (uint8_t) (rows >> 8);
                wr32(ir + 12, sh.utc);
                strncpy((char *) (ir + 16), sh.mode, 14);
            }
            reply(type, seq, ir, 31);
            break;
        }

        case BTL_SHOTREAD:
        {
            uint32_t off = (len >= 4) ? ((uint32_t) p[0] | ((uint32_t) p[1] << 8) |
                                         ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24)) : 0;
            sstv_shot_t sh;
            uint32_t total = 0;
            if(sstv_shotInfo(&sh)) total = (uint32_t) sh.w * sh.h * 2u;
            if((len < 4) || (total == 0) || (off >= total))
            {
                memcpy(frame + 4, p, 4);
                reply(type, seq, frame + 4, 4);             /* nothing there */
                break;
            }
            uint32_t n = total - off;
            if(n > 184u) n = 184u;
            memcpy(frame + 4, p, 4);
            if(sstv_shotRead(off, frame + 8, n) != 0)
            {
                reply(type, seq, frame + 4, 4);
                break;
            }
            reply(type, seq, frame + 4, (uint8_t) (4 + n));
            break;
        }

        case BTL_SSTVTX:
            if(len < 1) r[0] = BTL_BADREQ;
            else if(p[0] == 0xFF) { sstvsend_stop(); r[0] = BTL_OK; }
            else if(p[0] >= SSTV_MODE_N) r[0] = BTL_BADREQ;
            else
            {
                uint8_t  fmt = 0;
                uint32_t n   = 0;
                if(!sstvimg_stored(&fmt, &n)) r[0] = BTL_REFUSED;
                else if(sstvsend_state() == SSTVSEND_TX) r[0] = BTL_BUSY;
                else { sstvsend_request(p[0]); r[0] = BTL_OK; }
            }
            reply(type, seq, r, 1);
            break;

        case BTL_MODESET:
            if(len < 5) r[0] = BTL_BADREQ;
            else if((p[0] != 0xFF) && (p[0] >= DEC_COUNT)) r[0] = BTL_BADREQ;
            else
            {
                modeReqFreq = rd32(p + 1);
                modeReqRx   = (len >= 6) ? p[5] : 0xFF;
                modeReqMs   = (uint32_t) getTick();
                modeReqKind = p[0];                      /* kind last: it arms */
                r[0] = BTL_OK;
            }
            reply(type, seq, r, 1);
            break;

        #ifdef PLATFORM_RM08
        case BTL_PANEL:
        {
            rm08Panel_t pn;
            rm08_panelGet(&pn);
            uint8_t *o = frame + 4;
            uint8_t  k = 0;
            o[k++] = pn.active;
            o[k++] = pn.status;
            o[k++] = (uint8_t) ((pn.dual ? 1 : 0) | (pn.spectrum ? 2 : 0));
            o[k++] = pn.sql;
            o[k++] = (uint8_t) pn.vbat;   o[k++] = (uint8_t) (pn.vbat >> 8);
            o[k++] = pn.charge;
            o[k++] = (uint8_t) pn.rssi;   o[k++] = (uint8_t) ((uint16_t) pn.rssi >> 8);
            wr32(o + k, pn.stepHz); k += 4;
            for(uint8_t i = 0; i < 3; i++)
            {
                const rm08Vfo_t *v = &pn.vfo[i];
                wr32(o + k, v->rxHz); k += 4;
                wr32(o + k, (uint32_t) v->txOffHz); k += 4;
                o[k++] = v->mode;
                o[k++] = (uint8_t) ((v->mr ? 1 : 0) | (v->wide ? 2 : 0) | (v->aprs ? 4 : 0) |
                                    (v->scan ? 16 : 0));
                o[k++] = (uint8_t) v->chan; o[k++] = (uint8_t) (v->chan >> 8);
                o[k++] = (uint8_t) v->pwr;
                memcpy(o + k, v->name, 12); k += 12;
            }
            /* the scan: the VFO (FF none), the channel it is on, of how many */
            {
                uint8_t sv = 0xFF;
                for(uint8_t i = 0; i < 2; i++) if(pn.vfo[i].scan) sv = i;
                o[k++] = sv;
                o[k++] = (sv < 2) ? pn.vfo[sv].scanAt : 0;
                o[k++] = (sv < 2) ? pn.vfo[sv].scanN : 0;
            }
            reply(type, seq, o, k);
            break;
        }

        case BTL_VFOSEL:
            if((len < 1) || (p[0] > 2)) r[0] = BTL_BADREQ;
            else { vfoReq = p[0]; r[0] = BTL_OK; }
            reply(type, seq, r, 1);
            break;
        #endif

        case BTL_CHLIST:
        {
            uint16_t n = cps_rd55_channelCount();
            r[0] = (uint8_t) n;                  r[1] = (uint8_t) (n >> 8);
            r[2] = (uint8_t) RD55_MAX_CHANNELS;  r[3] = (uint8_t) (RD55_MAX_CHANNELS >> 8);
            r[4] = chResult;
            r[5] = chSerial;
            reply(type, seq, r, 6);
            break;
        }

        case BTL_CHREAD:
        {
            uint8_t  *o   = frame + 4;
            uint16_t  pos = (len >= 2) ? (uint16_t) (p[0] | (p[1] << 8)) : 0xFFFF;
            channel_t ch;
            o[1] = (uint8_t) pos; o[2] = (uint8_t) (pos >> 8);
            if((len < 2) || (cps_readChannel(&ch, pos) < 0))
            {
                o[0] = BTL_BADREQ;
                reply(type, seq, o, 3);
                break;
            }
            o[0] = BTL_OK;
            chanToWire(&ch, o + 3);
            reply(type, seq, o, 3 + BTL_CH_WIRE_POS);
            break;
        }

        case BTL_CHWRITE:
        case BTL_CHDEL:
        {
            uint8_t need = (type == BTL_CHWRITE) ? (2 + BTL_CH_WIRE) : 2;
            if(len < need) r[0] = BTL_BADREQ;
            else if(chOp != 0) r[0] = BTL_BUSY;
            else
            {
                chPos = (uint16_t) (p[0] | (p[1] << 8));
                if(type == BTL_CHWRITE)
                {
                    chHasPos = (len >= 2 + BTL_CH_WIRE_POS);
                    memcpy(chWire, p + 2, chHasPos ? BTL_CH_WIRE_POS : BTL_CH_WIRE);
                }
                chOp  = (type == BTL_CHWRITE) ? 1 : 2;      /* last: it arms */
                r[0]  = BTL_OK;
            }
            reply(type, seq, r, 1);
            break;
        }

        case BTL_SPEED:
        {
            uint8_t cur = 0;
            if(!rd55bt_speed((len >= 1) ? p[0] : 0xFF, &cur)) break;    /* fixed speed: no answer */
            r[0] = ((len >= 1) && ((p[0] == 0) || (p[0] == 2) || (p[0] == 0xFF))) ? BTL_OK : BTL_BADREQ;
            r[1] = cur;
            reply(type, seq, r, 2);
            break;
        }

        case BTL_TIMESET:
            /* the clock of the phone: the satellites need the time, a radio
             * without a GPS fix has none (the GPS sets it again) */
            if((len >= 4) && (rd32(p) > 1700000000u))
            {
                declog_setUtc(rd32(p));
                r[0] = BTL_OK;
            }
            else r[0] = BTL_BADREQ;
            reply(type, seq, r, 1);
            break;

        case BTL_SCAN:
            if((len < 2) || (p[0] > 1) || ((p[1] > 1) && (p[1] != 0xFF))) r[0] = BTL_BADREQ;
            else { scanReq = (uint8_t) ((p[0] ? 0x80 : 0) | ((p[1] > 1) ? 3 : p[1])); r[0] = BTL_OK; }
            reply(type, seq, r, 1);
            break;

        #ifdef PLATFORM_RM08
        case BTL_PTT:
        {
            extern bool rm08bt_audio(void);
            bool on = (len >= 1) && (p[0] == 1);
            pttMs = on ? (((uint32_t) getTick() != 0) ? (uint32_t) getTick() : 1u) : 0u;
            /* second byte: bit 0 = the application listens (received audio
             * wanted), bit 1 = its voice follows this key (BTL_AUDIO blocks) */
            if(len >= 2) audMs = (p[1] & 1) ? (((uint32_t) getTick() != 0) ? (uint32_t) getTick() : 1u) : 0u;
            pttVoice = on && (len >= 2) && ((p[1] & 2) != 0);
            r[0] = BTL_OK;
            r[1] = rm08bt_audio() ? 1 : 0;
            reply(type, seq, r, 2);
            break;
        }
        case BTL_AUDIO:
        {
            /* voice of the application for the transmission: no answer */
            extern void rm08_voicePut(const uint8_t *blk);
            if(len == 163) rm08_voicePut(p);
            break;
        }
        case BTL_HFREAD:
            reply(type, seq, hfBuf, hfPayload(p, len));
            break;
        #endif

        default:
            break;
    }
}

bool btlink_takeVfoRequest(uint8_t *vfo)
{
    if(vfoReq == 0xFF) return false;
    *vfo   = vfoReq;
    vfoReq = 0xFF;
    return true;
}

/*
 * A request is applied only from a main screen. It used to wait there for
 * as long as the radio stayed in a menu, and fired later on its own: asked
 * while the user was in a menu, it switched the mode right after the user
 * had left the decoder he had just opened himself (user 2026-12-06: Sondes
 * shown, then the AIS asked earlier by the app after EXIT). Now it lapses
 * after BTL_MODE_TTL ms, and a mode chosen on the keypad cancels it.
 */
#define BTL_MODE_TTL 3000u

void btlink_dropModeRequest(void)
{
    modeReqKind = 0xFE;
}

bool btlink_takeModeRequest(uint8_t *kind, uint32_t *freq, uint8_t *rxmode)
{
    if(modeReqKind == 0xFE) return false;
    if((uint32_t) getTick() - modeReqMs > BTL_MODE_TTL)
    {
        modeReqKind = 0xFE;
        return false;
    }
    *kind   = modeReqKind;
    *freq   = modeReqFreq;
    *rxmode = modeReqRx;
    modeReqKind = 0xFE;
    return true;
}

/*
 * Unsolicited pushes, polled by the bt task: the machine state whenever it
 * changed (a disconnected application catches up with a MSGSTATE query),
 * and every APRS message received for this station.
 */
/*
 * The module loses radio -> phone data when pushed (measured: it drains a
 * BLE notification every ~15 ms and buffers little): unsolicited frames
 * leave one at a time, at least 120 ms apart.
 */
/*
 * Nothing is pushed unsolicited any more: the module drops radio -> phone
 * notifications when the link is idle (measured 2026-11-21: 30+ station frames
 * sent, 2 arrived). The app pulls everything with BTL_POLL instead, and the
 * replies -- which follow the phone's own write -- are delivered reliably.
 * This is only kept to release a stale picture transfer, polled by the bt task.
 */
void btlink_pushAprs(void)
{
    uint32_t now = (uint32_t) getTick();
    if(active && (photoMs != 0) && ((uint32_t) (now - photoMs) > 3000u))
        active = false;
}

bool btlink_takeScanRequest(bool *on, uint8_t *vfo)
{
    uint8_t v = scanReq;
    if(v == 0xFF) return false;
    scanReq = 0xFF;
    *on  = (v & 0x80) != 0;
    *vfo = (uint8_t) (v & 3);
    return true;
}

void btlink_rx(const uint8_t *data, size_t len, uint32_t nowMs)
{
    if((have != 0) && ((uint32_t) (nowMs - lastMs) > FRAME_GAP)) have = 0;
    if(len != 0) lastMs = nowMs;

    for(size_t i = 0; i < len; i++)
    {
        uint8_t c = data[i];
        if((have == 0) && (c != BTLINK_SOF)) continue;
        frame[have++] = c;

        if(have < 4) continue;
        uint8_t n = frame[3];
        if(n > BTLINK_MAX_DATA + 4)
        {
            // not a frame: look for a start further on in what was kept
            have = 0;
            continue;
        }
        if(have < (uint16_t) (n + 6)) continue;

        uint16_t crc = crc_ccitt(frame + 1, (size_t) n + 3);
        if((frame[4 + n] == (uint8_t) (crc >> 8)) && (frame[5 + n] == (uint8_t) crc))
        {
            frameMs = (nowMs != 0) ? nowMs : 1;
            handle(frame[1], frame[2], frame + 4, n);
        }
        have = 0;
    }
}

bool btlink_progress(uint32_t *got, uint32_t *all)
{
    if(got != NULL) *got = next;
    if(all != NULL)  *all  = total;
    return active;
}

bool btlink_takeDone(void)
{
    bool d = done;
    done = false;
    return d;
}

uint32_t btlink_lastFrame(void)
{
    return frameMs;
}

uint16_t btlink_count(void)
{
    return stored;
}
