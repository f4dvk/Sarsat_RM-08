/*
 * aprsmsg.c — see aprsmsg.h. Formats and behaviour follow the
 * Sarsat_UV-K1-5_RP2040 project (firmware/f4hwn-v6/App/app/aprs.c and
 * rp2040/src/main.c) so the two radios report the same way.
 */
#include "rtx/aprsmsg.h"
#include <stdio.h>
#include <string.h>
#include "protocols/DECODERS/aprs_tx.h"
#include "protocols/DECODERS/declog.h"

/*
 * This radio's identity and position, so the module links in the host test
 * bench too (no global state there): the firmware overrides these weak
 * defaults in OpMode_FM.cpp.
 */
__attribute__((weak)) const char *aprsmsg_cfgCall(void)
{
    return "";
}

__attribute__((weak)) uint8_t aprsmsg_cfgSsid(void)
{
    return 0;
}

__attribute__((weak)) bool aprsmsg_cfgPos(int32_t *lat_e5, int32_t *lon_e5)
{
    (void) lat_e5; (void) lon_e5;
    return false;
}

__attribute__((weak)) uint8_t aprsmsg_cfgPath(void)
{
    return APRS_PATH_W1;
}

#define MSG_TRIES     3
#define MSG_RETRY_MS  30000          /* between the (re)transmissions      */
#define MSG_WAIT_MS   300000         /* listening for the ack, in all      */

static char      msgTo[APRSMSG_TO_LEN + 1];
static char      dirEnt[APRSMSG_DIR_N][APRSMSG_TO_LEN + 1];
static char      freeText[APRSMSG_TXT_LEN + 1];
static char      curTo[APRSMSG_TO_LEN + 1];   /* recipient of the message on the air */

static struct
{
    uint8_t   state, kind, seq, tries;
    uint8_t   sig;
    uint16_t  dir;
    long long nextAt, deadline;
} s;

/* last decoded 406 beacon */
static struct
{
    char     hex[16];
    int32_t  latE5, lonE5;
    uint16_t country;
    uint8_t  hasPos, isTest, valid;
} bcn;

/* one auto-ack waiting for the rtx thread. Not one-shot: the frame is
 * rebuilt until the transmission really left (the digipeater repeating the
 * very message being acked keeps the channel busy at first, and a dropped
 * single-shot ack left the sender retrying -- first on-air test). */
#define ACK_TRIES    3
#define ACK_FIRST_MS 2000       /* listen first: the digipeaters repeat the
                                 * very message being acked right behind it
                                 * (two hops on a WIDE1-1,WIDE2-2 path)     */
#define ACK_RETRY_MS 5000
static struct
{
    char      src[10];
    char      no[8];
    uint8_t   tries;
    long long nextAt;
    volatile bool pending;
} ack;

/* last message received for this station, for the phone application */
static struct
{
    char src[10];
    char no[8];
    char text[68];
    volatile bool pending;
} rxSlot;

bool aprsmsg_peekRx(void)
{
    return rxSlot.pending;
}

bool aprsmsg_takeRx(char *src, char *no, char *text)
{
    if(!rxSlot.pending) return false;
    memcpy(src, rxSlot.src, sizeof(rxSlot.src));
    memcpy(no, rxSlot.no, sizeof(rxSlot.no));
    memcpy(text, rxSlot.text, sizeof(rxSlot.text));
    rxSlot.pending = false;
    return true;
}

/* Every station frame heard, in a plain FIFO ring drained to the phone. A
 * single-producer (rtx/decoder thread) / single-consumer (bt task) ring is
 * race-free, unlike the keyed table with dirty flags it replaces: that table,
 * scanned and flagged from both threads without a lock, lost most stations
 * while the traffic FIFO beside it kept working (user, 2026-11-21). Every
 * frame goes through (repeats included); the phone keys stations by callsign
 * and keeps the latest, so the list shows one entry per station -- positions,
 * telemetry and status alike. Oldest dropped when full. */
#define STN_RING 14            /* deeper: each station's geometry is sent 3x    */
static aprsmsg_stn_t    stnRing[STN_RING];
static volatile uint8_t stnIn = 0, stnOut = 0;

/* APRS traffic feed (chronological), drained to the phone */
#define TRAF_RING 8
#define TRAF_LEN  64            /* a line holds "src KIND <Mic-E status> text" */
static char trafRing[TRAF_RING][TRAF_LEN];
static volatile uint8_t trafIn = 0, trafOut = 0;

void aprsmsg_noteTraffic(const char *line)
{
    uint8_t next = (uint8_t) ((trafIn + 1) % TRAF_RING);
    if(next == trafOut) trafOut = (uint8_t) ((trafOut + 1) % TRAF_RING); /* drop oldest */
    strncpy(trafRing[trafIn], line, TRAF_LEN - 1);
    trafRing[trafIn][TRAF_LEN - 1] = '\0';
    trafIn = next;
}

bool aprsmsg_takeTraffic(char *out, int cap)
{
    if(trafOut == trafIn) return false;
    strncpy(out, trafRing[trafOut], (size_t) (cap - 1));
    out[cap - 1] = '\0';
    trafOut = (uint8_t) ((trafOut + 1) % TRAF_RING);
    return true;
}

void aprsmsg_noteStation(const aprsmsg_stn_t *stn)
{
    uint8_t next = (uint8_t) ((stnIn + 1) % STN_RING);
    if(next == stnOut) stnOut = (uint8_t) ((stnOut + 1) % STN_RING);  /* drop oldest */
    stnRing[stnIn] = *stn;
    stnIn = next;
}

bool aprsmsg_peekStation(void)
{
    return stnIn != stnOut;
}

bool aprsmsg_takeStation(aprsmsg_stn_t *out)
{
    if(stnIn == stnOut) return false;
    *out = stnRing[stnOut];
    stnOut = (uint8_t) ((stnOut + 1) % STN_RING);
    return true;
}

/* ADRASEC request for the sticky screen */
static aprsmsg_adr_t adr;
static volatile bool adrValid   = false;
static volatile bool adrPending = false;

/* ------------------------------------------------------------------ cfg -- */

static void copyCall(char *dst, const char *src)
{
    char t[APRSMSG_TO_LEN + 1];
    memset(t, 0, sizeof(t));
    if(src != NULL) strncpy(t, src, APRSMSG_TO_LEN);
    /* trailing spaces come from the editor: not part of the addressee */
    for(int i = (int) strlen(t) - 1; (i >= 0) && (t[i] == ' '); i--) t[i] = '\0';
    memcpy(dst, t, APRSMSG_TO_LEN + 1);
}

void aprsmsg_setTo(const char *to)
{
    copyCall(msgTo, to);
}

const char *aprsmsg_dirEntry(uint8_t i)
{
    return (i < APRSMSG_DIR_N) ? dirEnt[i] : "";
}

void aprsmsg_dirSet(uint8_t i, const char *call)
{
    if(i < APRSMSG_DIR_N) copyCall(dirEnt[i], call);
}

const char *aprsmsg_freeText(void) { return freeText; }
const char *aprsmsg_curTo(void)    { return curTo; }

const char *aprsmsg_to(void)
{
    return msgTo;
}

bool aprsmsg_canSend(void)
{
    return aprstx_callOk(aprsmsg_cfgCall()) && (msgTo[0] > ' ');
}

uint8_t  aprsmsg_sig(void)            { return s.sig; }
void     aprsmsg_setSig(uint8_t sig)  { s.sig = (sig > 9) ? 9 : sig; }
uint16_t aprsmsg_dir(void)            { return s.dir; }
void     aprsmsg_setDir(uint16_t dir) { s.dir = (dir > 359) ? 359 : dir; }

/* ------------------------------------------------------------ position -- */

/* decimal degrees with 4 decimals, signed ("43.9544", "-1.3644") */
static int deg4(char *out, int32_t e5)
{
    uint32_t a   = (e5 < 0) ? (uint32_t) (-e5) : (uint32_t) e5;
    uint32_t deg = a / 100000u;
    uint32_t f4  = (a % 100000u + 5u) / 10u;
    if(f4 >= 10000u) { deg++; f4 -= 10000u; }
    return sprintf(out, "%s%u.%04u", (e5 < 0) ? "-" : "",
                   (unsigned) deg, (unsigned) f4);
}

/* ---------------------------------------------------------------- start -- */

static void arm(void)
{
    s.seq      = (uint8_t) (s.seq % 99u) + 1u;
    s.tries    = 0;
    s.state    = APRSMSG_WAIT;
    s.nextAt   = 0;                  /* first transmission at the next pump */
    s.deadline = -1;                 /* set from `now` by the first pump    */
}

bool aprsmsg_start121(void)
{
    if(!aprsmsg_canSend()) return false;
    memcpy(curTo, msgTo, sizeof(curTo));
    s.kind = APRSMSG_K_REPORT;
    arm();
    return true;
}

bool aprsmsg_startFreeTo(const char *to, const char *text)
{
    if((to == NULL) || (to[0] <= ' ') || (text == NULL) || (text[0] == '\0') ||
       !aprstx_callOk(aprsmsg_cfgCall()))
        return false;
    copyCall(curTo, to);
    memset(freeText, 0, sizeof(freeText));
    strncpy(freeText, text, APRSMSG_TXT_LEN);
    s.kind = APRSMSG_K_FREE;
    arm();
    return true;
}

bool aprsmsg_startFree(uint8_t dirIdx, const char *text)
{
    if(dirIdx >= APRSMSG_DIR_N) return false;
    return aprsmsg_startFreeTo(dirEnt[dirIdx], text);
}

bool aprsmsg_startBeacon(void)
{
    if(!bcn.valid || !aprsmsg_canSend()) return false;
    memcpy(curTo, msgTo, sizeof(curTo));
    s.kind = APRSMSG_K_BEACON;
    arm();
    return true;
}

void aprsmsg_noteBeacon(const char *hex, int32_t lat_e5, int32_t lon_e5,
                        uint16_t country, bool hasPos, bool isTest)
{
    memset(bcn.hex, 0, sizeof(bcn.hex));
    for(int i = 0; (i < 15) && hex[i]; i++) bcn.hex[i] = hex[i];
    bcn.latE5   = hasPos ? lat_e5 : 0;
    bcn.lonE5   = hasPos ? lon_e5 : 0;
    bcn.country = country;
    bcn.hasPos  = hasPos ? 1 : 0;
    bcn.isTest  = isTest ? 1 : 0;
    bcn.valid   = 1;
}

bool        aprsmsg_beaconValid(void) { return bcn.valid != 0; }
const char *aprsmsg_beaconId(void)    { return bcn.hex; }

uint8_t aprsmsg_state(void) { return s.state; }
uint8_t aprsmsg_kind(void)  { return s.kind; }
uint8_t aprsmsg_seq(void)   { return s.seq; }
uint8_t aprsmsg_tries(void) { return s.tries; }

/* ----------------------------------------------------------------- pump -- */

void aprsmsg_timeSlice(long long now_ms)
{
    if(s.state != APRSMSG_WAIT) return;
    if(s.deadline < 0) s.deadline = now_ms + MSG_WAIT_MS;
    if(now_ms >= s.deadline) s.state = APRSMSG_FAIL;
}

bool aprsmsg_txDue(long long now_ms)
{
    return (s.state == APRSMSG_WAIT) && (s.tries < MSG_TRIES) &&
           (now_ms >= s.nextAt);
}

static int msgInfo(char *info, size_t cap)
{
    char to[APRSMSG_TO_LEN + 1];
    int n = 0;
    for(; (n < APRSMSG_TO_LEN) && curTo[n]; n++) to[n] = curTo[n];
    for(; n < APRSMSG_TO_LEN; n++) to[n] = ' ';   /* addressee is 9 chars */
    to[APRSMSG_TO_LEN] = '\0';

    if(s.kind == APRSMSG_K_FREE)
        return snprintf(info, cap, ":%s:%s{%02u", to, freeText, s.seq);

    if(s.kind == APRSMSG_K_BEACON)
    {
        char pos[26];
        if(bcn.hasPos)
        {
            int p = deg4(pos, bcn.latE5);
            pos[p++] = ' ';
            deg4(pos + p, bcn.lonE5);
        }
        else strcpy(pos, "NOPOS");
        return snprintf(info, cap, ":%s:SARSAT %.15s %s c%u%s{%02u",
                        to, bcn.hex, pos, bcn.country,
                        bcn.isTest ? " TEST" : "", s.seq);
    }

    char dir[8];
    /* signal 0 = beacon not heard: no bearing either (RP2040 rule) */
    if((s.sig == 0) || (s.dir == APRSMSG_DIR_KO)) strcpy(dir, "KO");
    else                                          sprintf(dir, "%u", s.dir);

    char pos[26];
    pos[0] = '\0';
    int32_t lat, lon;
    if(aprsmsg_cfgPos(&lat, &lon) && ((lat != 0) || (lon != 0)))
    {
        int p = sprintf(pos, " ");
        p += deg4(pos + p, lat);
        pos[p++] = ' ';
        deg4(pos + p, lon);
    }

    return snprintf(info, cap, ":%s:Report Balise 121 MHz S: %u Dir: %s%s{%02u",
                    to, s.sig, dir, pos, s.seq);
}

int aprsmsg_frame(uint8_t *out, int cap)
{
    char info[96];
    int n = msgInfo(info, sizeof(info));
    if((n <= 0) || (n >= (int) sizeof(info))) return 0;
    /* signal 0 means "no bearing heard": the text says Dir: KO */
    return aprstx_buildUi(aprsmsg_cfgCall(), aprsmsg_cfgSsid(),
                          info, 2, out, cap);
}

void aprsmsg_sent(long long now_ms)
{
    if(s.deadline < 0) s.deadline = now_ms + MSG_WAIT_MS;
    s.tries++;
    s.nextAt = now_ms + MSG_RETRY_MS;
}

int aprsmsg_ackFrame(long long now_ms, uint8_t *out, int cap)
{
    if(!ack.pending) return 0;
    if(ack.nextAt == 0)                 /* just armed: wait out the digi */
    {
        ack.nextAt = now_ms + ACK_FIRST_MS;
        return 0;
    }
    if(now_ms < ack.nextAt) return 0;
    char info[32];
    int n = snprintf(info, sizeof(info), ":%-9.9s:ack%.7s", ack.src, ack.no);
    if((n <= 0) || (n >= (int) sizeof(info))) { ack.pending = false; return 0; }
    /* the ack follows the path of the beacon: same reach as our frames */
    return aprstx_buildUiPath(aprsmsg_cfgCall(), aprsmsg_cfgSsid(),
                              info, aprsmsg_cfgPath(), out, cap);
}

void aprsmsg_ackDone(void)
{
    ack.pending = false;
}

void aprsmsg_ackDrop(long long now_ms)
{
    if(++ack.tries >= ACK_TRIES) ack.pending = false;
    else                         ack.nextAt  = now_ms + ACK_RETRY_MS;
}

/* ------------------------------------------------------------------- rx -- */

/* base callsign (before '-' / space / padding) equality */
static bool callBaseEq(const char *a, const char *b)
{
    int i = 0, j = 0;
    char ab[8], bb[8];
    for(; (i < 6) && (a[i] > ' ') && (a[i] != '-'); i++) ab[i] = a[i];
    ab[i] = '\0';
    for(; (j < 6) && (b[j] > ' ') && (b[j] != '-'); j++) bb[j] = b[j];
    bb[j] = '\0';
    return (ab[0] != '\0') && (strcmp(ab, bb) == 0);
}

/* an APRS message is addressed to one station, SSID included: "-N" absent
 * compares equal to SSID 0 (after the RP2040, user request of 2026-09-12) */
static bool callFullEq(const char *addressee, const char *call, uint8_t ssid)
{
    if(!callBaseEq(addressee, call)) return false;
    int j = 0;
    while((j < 6) && addressee[j] && (addressee[j] != '-') && (addressee[j] != ' ')) j++;
    uint8_t as = 0;
    if(addressee[j] == '-')
        for(j++; (addressee[j] >= '0') && (addressee[j] <= '9'); j++)
            as = (uint8_t) (as * 10 + (addressee[j] - '0'));
    return as == ssid;
}

uint8_t aprsmsg_rxMessage(const aprs_info_t *in)
{
    if(in->kind != APRS_KIND_MESSAGE) return APRSMSG_RX_OTHER;

    const char *myCall = aprsmsg_cfgCall();
    uint8_t     mySsid = aprsmsg_cfgSsid();

    /* the ack of our report: "ackNN" addressed to our base call (a client
     * that acks the bare call is tolerated); NN at or before our number */
    if(((s.state == APRSMSG_WAIT) || (s.state == APRSMSG_FAIL)) &&
       (strncmp(in->text, "ack", 3) == 0) && callBaseEq(in->name, myCall))
    {
        int no = 0;
        for(const char *q = in->text + 3; (*q >= '0') && (*q <= '9'); q++)
            no = no * 10 + (*q - '0');
        if((no >= 1) && (no <= (int) s.seq)) s.state = APRSMSG_ACK;
    }

    /* for the rest the message must be for this exact station */
    if(!callFullEq(in->name, myCall, mySsid)) return APRSMSG_RX_OTHER;

    /* kept for the phone application (btlink), acks left out */
    if(strncmp(in->text, "ack", 3) != 0)
    {
        memset(&rxSlot.src, 0, sizeof(rxSlot.src));
        memset(&rxSlot.no, 0, sizeof(rxSlot.no));
        memset(&rxSlot.text, 0, sizeof(rxSlot.text));
        strncpy(rxSlot.src, in->src, sizeof(rxSlot.src) - 1);
        strncpy(rxSlot.no, in->msg_no, sizeof(rxSlot.no) - 1);
        strncpy(rxSlot.text, in->text, sizeof(rxSlot.text) - 1);
        rxSlot.pending = true;
    }

    /* automatic ack of a numbered message that is not itself an ack */
    uint8_t res = APRSMSG_RX_FORUS;
    if(in->msg_no[0] && (strncmp(in->text, "ack", 3) != 0) &&
       aprstx_callOk(myCall) && !ack.pending)
    {
        res = APRSMSG_RX_ACKED;
        memset(ack.src, 0, sizeof(ack.src));
        strncpy(ack.src, in->src, sizeof(ack.src) - 1);
        memset(ack.no, 0, sizeof(ack.no));
        strncpy(ack.no, in->msg_no, sizeof(ack.no) - 1);
        ack.tries   = 0;
        ack.nextAt  = 0;
        ack.pending = true;
    }

    /* ADRASEC position request (PCT_Report): kept for the sticky screen */
    if(in->is_adrasec)
    {
        aprsmsg_adr_t a;
        memset(&a, 0, sizeof(a));
        a.lat_e5 = in->lat_e5;
        a.lon_e5 = in->lon_e5;
        strncpy(a.src, in->src, sizeof(a.src) - 1);
        int32_t hla, hlo;
        if(declog_herePos(&hla, &hlo) &&
           aprs_geo(hla, hlo, in->lat_e5, in->lon_e5, &a.dist_m, &a.brg))
            a.hasDist = true;
        adr        = a;
        adrValid   = true;
        adrPending = true;
    }
    return res;
}

bool aprsmsg_adrPending(void) { return adrPending; }
void aprsmsg_adrOpened(void)  { adrPending = false; }

bool aprsmsg_adrGet(aprsmsg_adr_t *out)
{
    if(!adrValid) return false;
    *out = adr;
    return true;
}
