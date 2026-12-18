/*
 * aprsmsg.h — APRS text messages, after the Sarsat_UV-K1-5_RP2040 project:
 *
 *  - "Report" message to a fixed recipient (the "MsgTo" setting) over
 *    WIDE1-1,WIDE2-2: either the 121.5 MHz homing report
 *    "Report Balise 121 MHz S: <0-9> Dir: <0-359|KO> [lat lon]{NN"
 *    or the last decoded 406 MHz beacon
 *    "SARSAT <15 hex> <lat lon|NOPOS> c<country>[ TEST]{NN".
 *    Three transmissions 30 s apart, then the machine keeps listening for
 *    the "ackNN" five minutes in all before giving up.
 *
 *  - the automatic ack of a received message addressed to this radio's
 *    exact callsign AND SSID (":<sender>:ackNN", one WIDE1-1 hop).
 *
 *  - the "ADRASEC" position request of PCT_Report (an APRS message whose
 *    text begins "ADRASEC" with "Lat:"/"Lon:"): kept for a sticky screen
 *    the UI opens on reception, with the distance and bearing from here.
 *
 * The machine holds no thread of its own: OpMode_FM's update loop pumps it
 * (timeSlice / txDue / frame / sent / ackFrame) and the APRS decoder feeds
 * it every received message (rxMessage).
 */
#ifndef RTX_APRSMSG_H
#define RTX_APRSMSG_H

#include <stdint.h>
#include <stdbool.h>
#include "protocols/DECODERS/aprs_parse.h"

#ifdef __cplusplus
extern "C" {
#endif

enum aprsMsgState
{
    APRSMSG_IDLE = 0,       /* nothing sent yet                           */
    APRSMSG_WAIT,           /* sent (or sending), listening for the ack   */
    APRSMSG_ACK,            /* "ackNN" received from the recipient        */
    APRSMSG_FAIL            /* no ack after the whole listening window    */
};

enum aprsMsgKind
{
    APRSMSG_K_REPORT = 0,   /* 121.5 MHz homing report                    */
    APRSMSG_K_BEACON,       /* last decoded 406 MHz beacon                */
    APRSMSG_K_FREE          /* free text to a directory callsign          */
};

#define APRSMSG_TO_LEN   9           /* APRS addressee, at most 9 chars   */
#define APRSMSG_DIR_KO   0xFFFFu     /* no bearing (signal 0)             */
#define APRSMSG_DIR_N    8           /* callsign directory entries        */
#define APRSMSG_TXT_LEN  67          /* free message text: the APRS101
                                        * limit (67 chars before the {NN)   */
#define APRSMSG_TXT_EDIT 28          /* what the radio's own editor takes */

/* this radio's identity and position, weak defaults overridden by the
 * firmware (OpMode_FM.cpp); the host test bench keeps the defaults */
const char *aprsmsg_cfgCall(void);
uint8_t     aprsmsg_cfgSsid(void);
bool        aprsmsg_cfgPos(int32_t *lat_e5, int32_t *lon_e5);
uint8_t     aprsmsg_cfgPath(void);   /* beacon path (APRS_PATH_x), for the ack */

/* recipient of the reports ("MsgTo"), RAM copy; persistence is the
 * platform's business (RD-55: an EEPROM record next to the settings) */
void        aprsmsg_setTo(const char *to);
const char *aprsmsg_to(void);

/* a report can go out: callsign and recipient both set */
bool aprsmsg_canSend(void);

/* settings of the 121 report, kept here so the menu rows share them */
uint8_t  aprsmsg_sig(void);
void     aprsmsg_setSig(uint8_t sig);
uint16_t aprsmsg_dir(void);
void     aprsmsg_setDir(uint16_t dir);

/* start a report; false when it cannot be sent */
bool aprsmsg_start121(void);
bool aprsmsg_startBeacon(void);

/* callsign directory and free text messages ("Message" tab) */
const char *aprsmsg_dirEntry(uint8_t i);
void        aprsmsg_dirSet(uint8_t i, const char *call);
bool        aprsmsg_startFree(uint8_t dirIdx, const char *text);
bool        aprsmsg_startFreeTo(const char *to, const char *text);

/* last message received for this station, for the phone application
 * (btlink): src[10] no[8] text[68], false when none is waiting */
bool aprsmsg_takeRx(char *src, char *no, char *text);
bool aprsmsg_peekRx(void);

/* every APRS frame with a position, for the map of the phone application:
 * a small ring the bt task drains (the decoder may hear several stations
 * in one digipeater burst) */
typedef struct
{
    char     src[10];
    int32_t  lat_e5, lon_e5;
    char     symTable, symCode;
    int16_t  course, speed_kmh;     /* -1 = not in the frame            */
    int32_t  alt_m;                 /* INT32_MIN = not in the frame     */
    uint32_t dist_m;                /* from the radio, when hasGeo      */
    uint16_t brg;
    uint8_t  hasGeo;
    uint8_t  hasPos;                /* a GPS position is set (else the   */
                                    /* station was only heard, no fix)   */
    char     via[26];               /* real digis, comma separated      */
    char     text[8];               /* unused on the BLE link (text goes on the
                                     * traffic feed); kept tiny                */
}
aprsmsg_stn_t;

/* Chronological feed of every APRS frame decoded (stations, telemetry,
 * status, messages between any stations): one compact text line per frame,
 * drained to the phone's "Trafic" view. A plain ring, oldest dropped when full. */
void aprsmsg_noteTraffic(const char *line);
bool aprsmsg_takeTraffic(char *out, int cap);

void aprsmsg_noteStation(const aprsmsg_stn_t *stn);
bool aprsmsg_takeStation(aprsmsg_stn_t *out);
bool aprsmsg_peekStation(void);
const char *aprsmsg_freeText(void);  /* last text, prefills the editor    */
const char *aprsmsg_curTo(void);     /* recipient of the running message  */

/* last decoded 406 beacon (fed by dec_sarsat) */
void        aprsmsg_noteBeacon(const char *hex, int32_t lat_e5, int32_t lon_e5,
                               uint16_t country, bool hasPos, bool isTest);
bool        aprsmsg_beaconValid(void);
const char *aprsmsg_beaconId(void);

/* state of the machine, for the menu row */
uint8_t aprsmsg_state(void);         /* enum aprsMsgState                 */
uint8_t aprsmsg_kind(void);          /* enum aprsMsgKind of the last one  */
uint8_t aprsmsg_seq(void);           /* message number 1..99              */
uint8_t aprsmsg_tries(void);         /* transmissions done (of 3)         */

/* rtx thread pump (OpMode_FM::update) */
void aprsmsg_timeSlice(long long now_ms);
bool aprsmsg_txDue(long long now_ms);
int  aprsmsg_frame(uint8_t *out, int cap);      /* AX.25 frame, no FCS    */
void aprsmsg_sent(long long now_ms);            /* a transmission queued  */
int  aprsmsg_ackFrame(long long now_ms, uint8_t *out, int cap); /* pending auto-ack, 0 = none */
void aprsmsg_ackDone(void);                     /* the ack frame left the air */
void aprsmsg_ackDrop(long long now_ms);         /* it could not: retried, 3 tries */

/* every received APRS message (decoder thread, dec_aprs); says whether it
 * was for this exact station, and whether an ack was queued for it */
enum aprsMsgRx { APRSMSG_RX_OTHER = 0, APRSMSG_RX_FORUS, APRSMSG_RX_ACKED };
uint8_t aprsmsg_rxMessage(const aprs_info_t *in);

/* ADRASEC position request kept for the sticky screen */
typedef struct
{
    int32_t  lat_e5, lon_e5;
    uint32_t dist_m;                 /* from here, when hasDist           */
    uint16_t brg;
    bool     hasDist;
    char     src[10];
}
aprsmsg_adr_t;

bool aprsmsg_adrPending(void);       /* a new request, screen not yet open */
void aprsmsg_adrOpened(void);        /* the UI took it                     */
bool aprsmsg_adrGet(aprsmsg_adr_t *out);

#ifdef __cplusplus
}
#endif

#endif /* RTX_APRSMSG_H */
