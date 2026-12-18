/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "interfaces/platform.h"
#include "core/gps.h"
#include <minmea.h>
#include <stdio.h>
#include "core/state.h"
#include "protocols/DECODERS/declog.h"
#include <string.h>
#include <stdbool.h>

#define KNOTS2KMH(x) ((((int) x) * 1852) / 1000)

static bool gpsEnabled = false;
static uint32_t gsaNow = 0, gsaPrev = 0;   /* satellites used: this second, the one before */

/* UTC seconds since 1970 of an RMC date (two-digit year) and time; 0 when
 * the date is not plausible. Days from the civil date (H. Hinnant). */
static uint32_t rmcToUtc(const struct minmea_sentence_rmc *f)
{
    int y = 2000 + f->date.year, m = f->date.month, d = f->date.day;
    if((f->date.year < 24) || (f->date.year > 99) || (m < 1) || (m > 12) ||
       (d < 1) || (d > 31) || (f->time.hours < 0) || (f->time.hours > 23) ||
       (f->time.minutes < 0) || (f->time.minutes > 59) ||
       (f->time.seconds < 0) || (f->time.seconds > 60))
        return 0;
    y -= (m <= 2) ? 1 : 0;
    int era = y / 400;
    int yoe = y - era * 400;
    int doy = (153 * (m + ((m > 2) ? -3 : 9)) + 2) / 5 + d - 1;
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    int32_t days = era * 146097 + doe - 719468;
    return (uint32_t) days * 86400u + (uint32_t) (f->time.hours * 3600 +
           f->time.minutes * 60 + f->time.seconds);
}

#ifdef CONFIG_RTC
static bool rtcSyncDone = false;
static void syncRtc(datetime_t timestamp)
{
    if(state.settings.gpsSetTime == false) {
        rtcSyncDone = false;
        return;
    }

    if(rtcSyncDone)
        return;

    platform_setTime(timestamp);
    rtcSyncDone = true;
}
#endif

void gps_task(const struct gpsDevice *dev)
{
    char sentence[2*MINMEA_MAX_LENGTH];
    int ret;

    // No GPS, return
    if(dev == NULL)
        return;

    // Handle GPS turn on/off
    if(state.settings.gps_enabled != gpsEnabled)
    {
        gpsEnabled = state.settings.gps_enabled;

        if(gpsEnabled)
            gps_enable(dev);
        else
            gps_disable(dev);
    }

    // GPS disabled, nothing to do
    if(gpsEnabled == false)
        return;

    // Acquire a new NMEA sentence from GPS
    ret = gps_getSentence(dev, sentence, sizeof(sentence));
    if(ret <= 0)
        return;

    // Parse the sentence. Work on a local state copy to minimize the time
    // spent with the state mutex locked
    gps_t gps_data;
    pthread_mutex_lock(&state_mutex);
    gps_data = state.gps_data;
    pthread_mutex_unlock(&state_mutex);

    int32_t sId = minmea_sentence_id(sentence, false);
    switch(sId)
    {
        case MINMEA_SENTENCE_RMC:
        {
            gsaPrev = gsaNow;               /* a new second: see GSA */
            gsaNow  = 0;
            struct minmea_sentence_rmc frame;
            if (minmea_parse_rmc(&frame, sentence))
            {
                gps_data.timestamp.hour = frame.time.hours;
                gps_data.timestamp.minute = frame.time.minutes;
                gps_data.timestamp.second = frame.time.seconds;
                gps_data.timestamp.day = 0;
                gps_data.timestamp.date = frame.date.day;
                gps_data.timestamp.month = frame.date.month;
                gps_data.timestamp.year = frame.date.year;
                gps_data.speed = KNOTS2KMH(minmea_toint(&frame.speed));
                // course over ground, also given by VTG when the module sends it
                gps_data.tmg_true = minmea_toint(&frame.course);
                #ifdef CONFIG_RTC
                if(frame.valid)
                    syncRtc(gps_data.timestamp);
                #endif
                #ifdef PLATFORM_RM08
                // FT8 slots (dec_ft8.h): the time of the module, also before
                // a fix once it has seen a satellite (a year set)
                if((frame.valid || (frame.date.year >= 24)) && (frame.time.hours >= 0))
                {
                    extern void ft8_clockGps(uint32_t sod);
                    ft8_clockGps((uint32_t) (frame.time.hours * 3600 + frame.time.minutes * 60 +
                                             frame.time.seconds));
                }
                #endif
                // time of the decoded frames (declog.h), no RTC needed
                if(frame.valid)
                {
                    uint32_t utc = rmcToUtc(&frame);
                    if(utc != 0) declog_setUtc(utc);
                }
            }
        }
        break;

        case MINMEA_SENTENCE_GGA:
        {
            struct minmea_sentence_gga frame;
            if (minmea_parse_gga(&frame, sentence))
            {
                gps_data.latitude = minmea_tofixedpoint(&frame.latitude);
                gps_data.longitude = minmea_tofixedpoint(&frame.longitude);
                gps_data.fix_quality = frame.fix_quality;
                gps_data.satellites_tracked = frame.satellites_tracked;
                gps_data.altitude = minmea_toint(&frame.altitude);
            }
        }
        break;

        case MINMEA_SENTENCE_GSA:
        {
            /* One GSA per constellation on multi-constellation modules
             * (RM-08, 2026-12-14): each one used to reset the mask, the
             * bars of the GPS view changed colour in turn. The satellites
             * used are gathered over the second (from one RMC to the next)
             * and shown with those of the second before. */
            struct minmea_sentence_gsa frame;
            if (minmea_parse_gsa(&frame, sentence))
            {
                gps_data.hdop = minmea_toscaledint(&frame.hdop, 100);
                gps_data.fix_type = frame.fix_type;
                for (int i = 0; i < 12; i++)
                {
                    if (frame.sats[i] != 0 && frame.sats[i] < 31)
                    {
                        gsaNow |= 1u << (frame.sats[i] - 1);
                    }
                }
                gps_data.active_sats = gsaNow | gsaPrev;
            }
        }
        break;

        case MINMEA_SENTENCE_GSV:
        {
            // Parse only sentences 1 - 3, maximum 12 satellites
            struct minmea_sentence_gsv frame;
            if (minmea_parse_gsv(&frame, sentence) && (frame.msg_nr >= 1) && (frame.msg_nr < 3))
            {
                /* Multi-constellation modules (CASIC AT6558 of the RM-08,
                 * ATGM336H of the C62): $GPGSV and $BDGSV / $GLGSV groups
                 * come in turn, and the first sentence of each group used
                 * to clear all 12 slots -- the bars of the GPS view blinked
                 * (RM-08, 2026-12-14; same fix as the C62 of 2026-12-04).
                 * GPS in slots 0-5, any other talker in slots 6-11, the
                 * in-view total summed. A slot is only overwritten, and
                 * those left over cleared at the last sentence of a group:
                 * no blank between the sentences of a group. */
                bool alt = !((sentence[1] == 'G') && (sentence[2] == 'P'));
                static uint8_t inView[2];
                const int base = alt ? 6 : 0;

                inView[alt ? 1 : 0] = (uint8_t) frame.total_sats;
                gps_data.satellites_in_view = inView[0] + inView[1];
                int next = base + 4 * (frame.msg_nr - 1);
                for (int i = 0; (i < 4) && (next < base + 6); i++, next++)
                {
                    gps_data.satellites[next].id = frame.sats[i].nr;
                    gps_data.satellites[next].elevation = frame.sats[i].elevation;
                    gps_data.satellites[next].azimuth = frame.sats[i].azimuth;
                    gps_data.satellites[next].snr = frame.sats[i].snr;
                }
                if (frame.msg_nr >= frame.total_msgs)
                {
                    for (; next < base + 6; next++)
                        memset(&gps_data.satellites[next], 0x00, sizeof(gpssat_t));
                }
            }
        }
        break;

        case MINMEA_SENTENCE_VTG:
        {
            struct minmea_sentence_vtg frame;
            if (minmea_parse_vtg(&frame, sentence))
            {
                gps_data.speed = minmea_toint(&frame.speed_kph);
                gps_data.tmg_mag = minmea_toint(&frame.magnetic_track_degrees);
                gps_data.tmg_true = minmea_toint(&frame.true_track_degrees);
            }
        }
        break;

        // Ignore this message as we take data from RMC
        case MINMEA_SENTENCE_GLL: break;

        // These messages are never sent by the Jumpstar JS-M710 Module
        case MINMEA_SENTENCE_GST: break;
        case MINMEA_SENTENCE_ZDA: break;

        // Error handling
        case MINMEA_INVALID: break;
        case MINMEA_UNKNOWN: break;
    }

    // Update GPS data inside radio state
    pthread_mutex_lock(&state_mutex);
    state.gps_data = gps_data;
    pthread_mutex_unlock(&state_mutex);
}
