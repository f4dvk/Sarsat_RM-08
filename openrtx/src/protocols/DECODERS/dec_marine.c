/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_marine.c -- Marine VHF plug-in: AIS (161.975 / 162.025 MHz, GMSK
 * 9600 bit/s, ais.c) and the 1200 Bd FSK calls (dsc.c): DSC on channel 70
 * (156.525 MHz) and the ATIS identification of inland-waterway radios, sent
 * at the end of each transmission on the voice channels. The three are
 * listened to at once on the same audio; the card of a result tells which it
 * is ("AIS", "DSC", "ATIS").
 *
 * AIS: one card per ship (MMSI), the position reports and the static data
 * (name, call sign, destination, type) of the same ship are merged.
 */
#include "protocols/DECODERS/dec_mem.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "protocols/DECODERS/decoder.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/ais.h"
#include "protocols/DECODERS/dsc.h"

#define SHIPS 8

typedef struct
{
    uint32_t mmsi;
    uint32_t age;               /* use counter, the oldest entry is replaced */
    char     name[21];
    char     callsign[8];
    char     dest[21];
    uint8_t  type;
    bool     hasType, hasPos, hasNav, classB, aton;
    int32_t  lat, lon;
    uint16_t sog, cog, hdg;
}
ship_t;

typedef struct
{
    ais_t    ais;
    dsc_t    dsc;
    ship_t   ship[SHIPS];
    uint32_t uses;
    uint32_t nAis, nDsc, nAtis;
}
marine_t;

static marine_t *mr = NULL;
static dec_dc_t  dc;
static uint32_t  blocks;

/* ship and cargo type, first digit (ITU-R M.1371 table 53), a few in full */
static const char *shipType(uint8_t t)
{
    switch(t)
    {
        case 30: return "fishing";
        case 31: case 32: return "towing";
        case 35: return "military";
        case 36: return "sailing";
        case 37: return "pleasure";
        case 50: return "pilot";
        case 51: return "SAR";
        case 52: return "tug";
        case 55: return "police";
        default: break;
    }
    switch(t / 10)
    {
        case 2: return "WIG";
        case 4: return "high speed";
        case 6: return "passenger";
        case 7: return "cargo";
        case 8: return "tanker";
        default: return "";
    }
}

static ship_t *shipOf(uint32_t mmsi)
{
    ship_t *old = &mr->ship[0];
    for(int i = 0; i < SHIPS; i++)
    {
        if(mr->ship[i].mmsi == mmsi) return &mr->ship[i];
        if(mr->ship[i].age < old->age) old = &mr->ship[i];
    }
    memset(old, 0, sizeof(*old));
    old->mmsi = mmsi;
    return old;
}

static void onAis(const ais_msg_t *m, void *user)
{
    (void) user;
    ship_t *s = shipOf(m->mmsi);
    s->age = ++mr->uses;
    mr->nAis++;

    if(m->flags & AIS_F_POS) { s->lat = m->lat_e5; s->lon = m->lon_e5; s->hasPos = true; }
    if(m->flags & AIS_F_NAV) { s->sog = m->sog; s->cog = m->cog; s->hdg = m->heading; s->hasNav = true; }
    if((m->flags & AIS_F_NAME) && (m->name[0] != '\0')) snprintf(s->name, sizeof(s->name), "%s", m->name);
    if((m->flags & AIS_F_CALL) && (m->callsign[0] != '\0')) snprintf(s->callsign, sizeof(s->callsign), "%s", m->callsign);
    if((m->flags & AIS_F_DEST) && (m->dest[0] != '\0')) snprintf(s->dest, sizeof(s->dest), "%s", m->dest);
    if(m->flags & AIS_F_TYPE) { s->type = m->ship_type; s->hasType = true; }
    if((m->type == 18) || (m->type == 19) || (m->type == 24)) s->classB = true;
    if(m->type == 21) s->aton = true;

    declog_entry_t e;
    declog_init(&e, dec_hash(&m->mmsi, sizeof(m->mmsi), 0xA15));
    if(s->name[0] != '\0') declog_add(&e, DL_TITLE, "%.20s", s->name);
    else                   declog_add(&e, DL_TITLE, "MMSI %09lu", (unsigned long) m->mmsi);
    declog_add(&e, DL_DIM, "AIS %s %09lu", s->aton ? "aid" : (s->classB ? "B" : "A"),
               (unsigned long) m->mmsi);
    if(s->hasPos)
    {
        char la[14], lo[14];
        declog_fmtDeg(la, sizeof(la), s->lat);
        declog_fmtDeg(lo, sizeof(lo), s->lon);
        declog_add(&e, DL_POS, "%s %s", la, lo);
    }
    if(s->hasNav && !s->aton)
    {
        char sp[10] = "-- kn", co[8] = "---";
        if(s->sog != AIS_SOG_NA) snprintf(sp, sizeof(sp), "%u.%u kn", s->sog / 10, s->sog % 10);
        if(s->cog != AIS_COG_NA) snprintf(co, sizeof(co), "%u", s->cog / 10);
        if(s->hdg != AIS_HDG_NA) declog_add(&e, DL_MOVE, "%s  cog %s  hdg %u", sp, co, s->hdg);
        else                     declog_add(&e, DL_MOVE, "%s  cog %s", sp, co);
    }
    if(s->hasType && !s->aton && (shipType(s->type)[0] != '\0'))
        declog_add(&e, DL_INFO, "%s %s", shipType(s->type), s->callsign);
    else if(s->callsign[0] != '\0')
        declog_add(&e, DL_INFO, "call %s", s->callsign);
    if(s->dest[0] != '\0') declog_add(&e, DL_DIM, "> %.20s", s->dest);
    if(m->fixed) declog_add(&e, DL_DIM, "%u bit(s) corrected", (unsigned) m->fixed);
    declog_push(&e);
}

static const char *natureName(uint8_t n)
{
    static const char *const nm[13] =
    {
        "fire, explosion", "flooding", "collision", "grounding", "listing, capsizing",
        "sinking", "disabled, adrift", "undesignated", "abandoning ship", "piracy",
        "man overboard", "?", "EPIRB emission"
    };
    return ((n >= 100) && (n <= 112)) ? nm[n - 100] : "?";
}

static void onDsc(const dsc_msg_t *m, void *user)
{
    (void) user;
    declog_entry_t e;

    if(m->kind == DSC_KIND_ATIS)
    {
        mr->nAtis++;
        declog_init(&e, dec_hash(m->self, strlen(m->self), 0xA715));
        if(m->call[0] != '\0') declog_add(&e, DL_TITLE, "ATIS %s", m->call);
        else                   declog_add(&e, DL_TITLE, "ATIS %s", m->self);
        declog_add(&e, DL_DIM, "id %s  MID %u", m->self, m->mid);
        if(!m->ecc_ok) declog_add(&e, DL_WARN, "check failed: doubtful");
        declog_push(&e);
        return;
    }

    mr->nDsc++;
    /* a distress alert is repeated: same caller and same content = one card */
    uint32_t key = dec_hash(m->self, strlen(m->self), 0xD5C);
    key = dec_hash(m->chars, m->n_chars, key);
    declog_init(&e, key);

    bool distress = m->has_distress || (m->category == DSC_CAT_DISTRESS);
    const char *cat = distress ? "DISTRESS" :
                      (m->category == DSC_CAT_URGENCY) ? "URGENCY" :
                      (m->category == DSC_CAT_SAFETY)  ? "SAFETY"  : "routine";
    declog_add(&e, (distress || (m->category == DSC_CAT_URGENCY)) ? DL_WARN : DL_TITLE,
               "DSC %s", cat);
    declog_add(&e, DL_INFO, "from %s", m->self);
    if(m->has_dest)
        declog_add(&e, DL_INFO, m->dest_is_area ? "area %s" : "to %s", m->dest);
    else if(m->format == DSC_FMT_ALL_SHIPS)
        declog_add(&e, DL_INFO, "to all ships");
    if(m->has_distress)
    {
        declog_add(&e, DL_WARN, "%s", natureName(m->nature));
        if((m->distress_id[0] != '\0') && (strcmp(m->distress_id, m->self) != 0))
            declog_add(&e, DL_INFO, "ship %s", m->distress_id);
    }
    if(m->pos_valid)
    {
        char la[14], lo[14];
        declog_fmtDeg(la, sizeof(la), m->lat_e5);
        declog_fmtDeg(lo, sizeof(lo), m->lon_e5);
        declog_add(&e, DL_POS, "%s %s", la, lo);
    }
    if(m->time_valid && m->has_channel)
        declog_add(&e, DL_TIME, "%02u:%02u UTC  ch %u", m->hour, m->minute, m->channel);
    else if(m->time_valid)
        declog_add(&e, DL_TIME, "%02u:%02u UTC", m->hour, m->minute);
    else if(m->has_channel)
        declog_add(&e, DL_TIME, "working channel %u", m->channel);
    if(!m->ecc_ok) declog_add(&e, DL_WARN, "check failed: doubtful");
    declog_push(&e);
}

static bool start(uint32_t rate)
{
    mr = (marine_t *) dec_alloc(sizeof(marine_t));
    if(mr == NULL) return false;
    memset(mr, 0, sizeof(*mr));
    if(!ais_init(&mr->ais, rate, onAis, NULL) || !dsc_init(&mr->dsc, rate, onDsc, NULL))
    {
        dec_free(mr);
        mr = NULL;
        return false;
    }
    memset(&dc, 0, sizeof(dc));
    blocks = 0;
    declog_status("AIS  DSC  ATIS");
    return true;
}

#ifdef PLATFORM_RM08
extern volatile uint8_t rm08_traceOn;
void rm08_log(const char *fmt, ...);
#endif

static void feed(const int16_t *adc, size_t n)
{
    if(mr == NULL) return;
    #ifdef PLATFORM_RM08
    {
        /* bench (console trace T1): where the AIS receiver stops */
        static uint32_t tb = 0;
        if(rm08_traceOn && ((++tb % 100) == 0))
            rm08_log("RM08 ais: sync %lu ok %lu (fixed %lu) bad %lu msg %lu",
                      (unsigned long) mr->ais.n_sync, (unsigned long) mr->ais.n_ok,
                      (unsigned long) mr->ais.n_fixed,
                      (unsigned long) mr->ais.n_bad, (unsigned long) mr->ais.n_msg);
    }
    #endif
    for(size_t i = 0; i < n; i++)
    {
        int32_t s = dec_sample(&dc, adc[i]);
        ais_sample(&mr->ais, s);
        dsc_sample(&mr->dsc, s);
    }

    if((++blocks % 10) == 0)
    {
        char s[DECLOG_CHARS + 6];
        snprintf(s, sizeof(s), "AIS %lu  DSC %lu  ATIS %lu", (unsigned long) mr->nAis,
                 (unsigned long) mr->nDsc, (unsigned long) mr->nAtis);
        declog_status(s);
    }
}

static void stop(void)
{
    dec_free(mr);
    mr = NULL;
}

const decoder_t dec_marine = { "MARINE", 48000, start, feed, stop };
