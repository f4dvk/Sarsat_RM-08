/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef SETTINGS_H
#define SETTINGS_H

#include "hwconfig.h"
#include <stdbool.h>
#include <string.h>

typedef enum
{
    TIMER_OFF =  0,
    TIMER_5S  =  1,
    TIMER_10S =  2,
    TIMER_15S =  3,
    TIMER_20S =  4,
    TIMER_25S =  5,
    TIMER_30S =  6,
    TIMER_1M  =  7,
    TIMER_2M  =  8,
    TIMER_3M  =  9,
    TIMER_4M  = 10,
    TIMER_5M  = 11,
    TIMER_15M = 12,
    TIMER_30M = 13,
    TIMER_45M = 14,
    TIMER_1H  = 15
}
display_timer_t;

typedef struct
{
    uint8_t brightness;           // Display brightness
    uint8_t contrast;             // Display contrast
    uint8_t sqlLevel;             // Squelch level
    uint8_t voxLevel;             // Vox level
    int8_t  utc_timezone;         // Timezone, in units of half hours
    bool    gps_enabled;          // GPS active
    char    callsign[10];         // Plaintext callsign
    uint8_t display_timer   : 4,  // Standby timer
            m17_can         : 4;  // M17 CAN
    uint8_t vpLevel         : 3,  // Voice prompt level
            vpPhoneticSpell : 1,  // Phonetic spell enabled
            macroMenuLatch  : 1,  // Automatic latch of macro menu
            bt_enabled      : 1,  // RD-55: Bluetooth link on (picture transfer)
            sstv_noband     : 1,  // RD-55: SSTV picture sent without the callsign band
            dw_off          : 1;  // RM-08: 1 = the other VFOs not watched (Channels -> DualW), was reserved
    bool    m17_can_rx;           // Check M17 CAN on RX
    char    m17_dest[4];          // M17 destination (no M17 here: always empty), shortened from 10
    int8_t  pwr_trim[6];          // TX power trim, APC DAC steps: VHF L / M / H, UHF L / M / H (v6 Service PwrL/M/H), was m17_dest
    bool    showBatteryIcon;      // Battery display true: icon, false: percentage
    bool    gpsSetTime;           // Use GPS to ajust RTC time
    union                         // 8 bytes, was the M17 meta text (no M17 here: only "OpenRTX" ever stored)
    {
        char M17_meta_text[8];    // M17 Meta Text, kept for the dead M17 UI
        struct                    // same layout as on the C62
        {
            uint8_t eq;           // (C62: FM TX mic equaliser; unused here)
            uint8_t magic;        // FMTX_MAGIC once set: "OpenRTX" reads as the defaults
            uint8_t amGain;       // AM channels and ACARS: AF DAC steps added, + 1 (0 = default, am_boost())
            uint8_t _spare[5];
        } __attribute__((packed)) fmtx;
    };
    uint8_t keyfn[6];             // Side keys F1 / MONI / F2, short / long: 0 = default, else function + 1
    char    bootname[12];         // Boot screen name, not NUL terminated when 12 long; empty = "MULTIRX"
    int8_t  mic_gain;             // FM TX mic gain over the TYT level, dB (3 dB steps), HR_C6000 input gain
    uint8_t dmr_id[3];            // DMR: own radio ID, 24 bit little endian (0 = not set)
    uint8_t dmr_tg[3];            // DMR: TX destination, group or private ID (0 = TG 9)
    uint8_t dmr_cc;               // DMR: colour code + 1 (0 = CC 1)
    uint8_t dmr_ts;               // DMR: timeslot - 1 (0 = TS 1)
    uint8_t dmr_call;             // DMR: call type, 0 group, 1 private
    uint8_t dmr_mode;             // DMR: 0 DMO simplex, 1 DCDM (dual TS), 2 DCDM TS split, 3 repeater
    uint8_t dmr_rxts;             // DMR: receive timeslot - 1 of the TS split (TX: dmr_ts)
    uint8_t scr_mx;               // Display: blank margin left and right, pixels (front window smaller than the LCD)
    uint8_t scr_my;               // Display: blank margin top and bottom, pixels
    uint8_t keyfn2[4];            // Front keys P1 / P2 (DM-1701), short / long: 0 = default, else function + 1
    uint8_t vfo_sel;              // VFO shown: 0 = A, 1 = B (the other one is saved apart, vfoMem_t)
    int8_t  dmr_txcal;            // DMR TX frequency trim, HR_C6000 TX Q centre 0x04 (~20 Hz steps at 432 MHz)
    uint8_t aprs_pos[6];          // APRS TX: position, SSID and "set" flag packed (aprs_cfgPos), was spare (former M17 meta text)
    uint8_t aprs_cfg;             // APRS TX: bits 3:0 symbol index, bits 5:4 path (APRS_PATH_x), was spare
    uint8_t sarsat_gain;          // SARSAT: AT1846S RX audio gain for the ADC tap (0-15)
    uint8_t audio_atten;          // FM RX audio: reduction of the AT1846S RX gain, Gain RX = 15 - this (0-15)
    uint8_t dac_test;             // 0 = volume knob, else raw HR_C6000 register 0x37 value (test)
    uint32_t vfo_offset;          // VFO TX offset, Hz (v6 TxOffs)
    uint8_t  vfo_shift;           // VFO TX offset direction: 0 off, 1 +, 2 - (v6 TxODir)
    uint8_t  vfo_step;            // VFO frequency step, index in freq_steps[] (v6 Step)
    uint8_t  decoder_last;        // Mode last opened from the modes launcher
    int8_t   rssi_cal_vhf;        // RSSI correction VHF, dB (v6 DbmCal)
    int8_t   rssi_cal_uhf;        // RSSI correction UHF, dB (v6 DbmCal)
    int16_t  freq_cal;            // Frequency correction, 0.1 ppm (v6 FrCali)
    int8_t   bat_cal;             // Battery reading correction, 10 mV (v6 BatCal)
    uint8_t  tx_lock;             // 0 TX anywhere, 1 amateur bands only (v6 F Lock)
    uint8_t  aprs_fm_off;         // 0: APRS decoded while listening on 144-148 MHz (v6), 1: off
    uint8_t  aprs_popup;          // APRS popup time, index in v6 aprsPopTimes[] (0 = 10 s)
    uint8_t  aprs_bl;             // 0: screen lit by a decoded APRS frame only (v6 "Light on frame"), 1: by the squelch
    uint8_t  afspec_off : 1,      // 0: audio spectrum on the VFO screen, 1: S-meter bar
             dec_pop    : 2,      // RM-08: sheet of a frame of the decoder kept on a VFO, APRS excepted: 0 off, 1 ten seconds, 2 until EXIT (Display -> DecPop); bits free until 20/12/2026, read 0
             _rsv_af    : 5;
    uint8_t  aprs_beacon;         // APRS TX: beacon period, index in aprsBeaconMin[] (0 = off), was spare
    uint8_t  aprs_lvl;            // APRS TX: audio level 1..15, 0 = default (APRS_LVL_DEF), was spare
    int8_t   tone_trim;           // Key function 1750: tone frequency - 1750 Hz (Service -> Tone), was spare
#ifdef PLATFORM_RM08
    uint8_t  aprs_vfo : 2,        // RM-08: VFO kept on APRS by the second receiver, 0 none, 1 = A, 2 = B, 3 = Ghost
             _rsv08a  : 1,
             vfo_dec  : 4,        // RM-08: a decoder kept on VFO A (1..6, 13) or B (7..12, 14), 0 none (Display -> VfoDec)
             dec_beep : 1;        // RM-08: a beep on a frame of the decoder kept on a VFO, APRS excepted (Audio -> DecBip)
#endif
}
__attribute__((packed)) settings_t;


static const settings_t default_settings =
{
    100,                          // Brightness
#ifdef CONFIG_SCREEN_CONTRAST
    CONFIG_DEFAULT_CONTRAST,      // Contrast
#else
    255,                          // Contrast
#endif
    4,                            // Squelch level, 4 = S3
    0,                            // Vox level
    0,                            // UTC Timezone
    true,                         // GPS enabled: a mobile on 12 V
    "N0CALL",                     // Default callsign
    TIMER_30S,                    // 30 seconds
    0,                            // M17 CAN
    0,                            // Voice prompts off
    0,                            // Phonetic spell off
    1,                            // Automatic latch of macro menu enabled
    0,                            // Bluetooth link off
    0,                            // SSTV picture with the callsign band
    0,                            // RM-08: other VFOs watched (DualW on)
    false,                        // Check M17 CAN on RX
    "",                           // Empty M17 destination
    {0},                          // TX power trim: none
    false,                        // Display battery icon
    false,                        // Update RTC with GPS
    "OpenRTX",                    // Default M17 meta text
    {0},                          // Side keys: default functions
    {0},                          // Boot screen name: default
    0,                            // Mic gain: TYT level
    {0},                          // DMR ID: not set
    {0},                          // DMR TX destination: TG 9
    0,                            // DMR CC 1
    0,                            // DMR TS 1
    0,                            // DMR group call
    0,                            // DMR mode: DMO simplex
    0,                            // DMR RX TS 1 (TS split)
    0,                            // Display margin left / right: none
    0,                            // Display margin top / bottom: none
    {0},                          // P1 / P2 keys: default functions
    0,                            // VFO A shown
    0,                            // DMR TX frequency trim: none
    {0},                          // APRS TX position: not set
    0,                            // APRS TX symbol / path: first symbol, direct
#ifdef PLATFORM_RD55
    8,                            // Decoders audio gain (FD6818 output DAC, 0-15)
#else
    12,                           // SARSAT audio gain
#endif
    0,                            // Speaker attenuation, 1.5 dB steps
    0,                            // DAC register test: off
    0,                            // VFO offset, Hz
    0,                            // VFO offset direction: off
    4,                            // VFO step: 12.5 kHz
    0,                            // Last mode: SARSAT
#ifdef PLATFORM_DM1701
    -19,                          // RSSI correction VHF: measured on a DM-1701 (bench, 2026-11-15)
    -7,                           // RSSI correction UHF: same
#else
    0,                            // RSSI correction VHF
    0,                            // RSSI correction UHF
#endif
    0,                            // Frequency correction
    0,                            // Battery correction
    0,                            // TX lock off
    0,                            // Background APRS on (144-148 MHz)
    0,                            // APRS popup 10 s
    0,                            // APRS backlight on frame
    0,                            // Audio spectrum on
    0,                            // APRS TX beacon: off
    0,                            // APRS TX level: default
    0,                            // 1750 Hz key: 1750 Hz
};

/*
 * APRS TX position: 48 bits, little endian. Bits 20:0 latitude + 540000,
 * bits 42:21 longitude + 1080000 (both in 0.01 minute, the resolution of an
 * APRS position), bits 46:43 SSID, bit 47 = position set.
 */
#ifdef PLATFORM_RD55
#define APRS_LVL_DEF 5      /* 0 dB: 3 kHz on the RD-55 (radio_RD55.c, measured) */
#else
#define APRS_LVL_DEF 7      /* +6 dB: 3 kHz without the HR_C6000 deviation limiter (+9 dB clipped the AFSK) */
#endif
#define TONE_KEY_LVL 8      /* +9 dB: gain of the 1750 Hz key, whatever AprCal is */
static inline uint64_t aprs_cfgRaw(const settings_t *s)
{
    uint64_t v = 0;
    for(int i = 5; i >= 0; i--) v = (v << 8) | s->aprs_pos[i];
    return v;
}

static inline void aprs_cfgStore(settings_t *s, uint64_t v)
{
    for(int i = 0; i < 6; i++) { s->aprs_pos[i] = (uint8_t) v; v >>= 8; }
}

/* true when a position has been entered; lat / lon in 0.01 minute */
static inline bool aprs_cfgPos(const settings_t *s, int32_t *lat_cm, int32_t *lon_cm)
{
    uint64_t v = aprs_cfgRaw(s);
    bool set = ((v >> 47) & 1) != 0;
    *lat_cm = set ? (int32_t) (v & 0x1FFFFF) - 540000 : 0;
    *lon_cm = set ? (int32_t) ((v >> 21) & 0x3FFFFF) - 1080000 : 0;
    return set;
}

static inline void aprs_cfgSetPos(settings_t *s, int32_t lat_cm, int32_t lon_cm)
{
    uint64_t v = aprs_cfgRaw(s) & ((uint64_t) 0x0F << 43);
    v |= (uint64_t) (uint32_t) (lat_cm + 540000) & 0x1FFFFF;
    v |= ((uint64_t) (uint32_t) (lon_cm + 1080000) & 0x3FFFFF) << 21;
    v |= (uint64_t) 1 << 47;
    aprs_cfgStore(s, v);
}

static inline uint8_t aprs_cfgSsid(const settings_t *s)
{
    return (uint8_t) ((aprs_cfgRaw(s) >> 43) & 0x0F);
}

static inline void aprs_cfgSetSsid(settings_t *s, uint8_t ssid)
{
    uint64_t v = aprs_cfgRaw(s) & ~((uint64_t) 0x0F << 43);
    aprs_cfgStore(s, v | ((uint64_t) (ssid & 0x0F) << 43));
}

/* DMR settings, defaults when zero: no ID, TG 9, CC 1, TS 1, group call */
static inline uint32_t dmr_cfgId(const settings_t *s)
{
    return (uint32_t) s->dmr_id[0] | ((uint32_t) s->dmr_id[1] << 8) | ((uint32_t) s->dmr_id[2] << 16);
}

static inline uint32_t dmr_cfgTg(const settings_t *s)
{
    uint32_t v = (uint32_t) s->dmr_tg[0] | ((uint32_t) s->dmr_tg[1] << 8) | ((uint32_t) s->dmr_tg[2] << 16);
    return (v == 0) ? 9 : v;
}

static inline uint8_t dmr_cfgCc(const settings_t *s)
{
    return (s->dmr_cc == 0) ? 1 : (uint8_t) ((s->dmr_cc - 1) & 0x0F);
}

static inline uint8_t dmr_cfgTs(const settings_t *s)
{
    return (s->dmr_ts != 0) ? 2 : 1;
}

/* DMR channel access modes */
enum dmrMode
{
    DMR_MODE_DMO    = 0,          // direct, simplex: the timing of the call heard
    DMR_MODE_DCDM   = 1,          // direct, two timeslots (TDMA direct syncs)
    DMR_MODE_SPLIT  = 2,          // DCDM, RX and TX on different timeslots
    DMR_MODE_RPT    = 3           // through a repeater (TX on the input frequency)
};

static inline uint8_t dmr_cfgMode(const settings_t *s)
{
    return (s->dmr_mode <= (uint8_t) DMR_MODE_RPT) ? s->dmr_mode : (uint8_t) DMR_MODE_DMO;
}

static inline uint8_t dmr_cfgRxTs(const settings_t *s)
{
    return (s->dmr_rxts != 0) ? 2 : 1;
}

static inline void dmr_put24(uint8_t *d, uint32_t v)
{
    d[0] = (uint8_t) v;
    d[1] = (uint8_t) (v >> 8);
    d[2] = (uint8_t) (v >> 16);
}

/*
 * The bytes of the old M17 meta text (fmtx, layout of the C62): "OpenRTX" is
 * stored there, so until the magic is written by the first change their
 * settings read as the defaults.
 */
#define FMTX_MAGIC 0xD7

static inline void fm_txInit(settings_t *s)
{
    if(s->fmtx.magic == FMTX_MAGIC) return;
    memset(&s->fmtx, 0, sizeof(s->fmtx));
    s->fmtx.magic = FMTX_MAGIC;
}

/*
 * AM audio level (Service -> GainAM): AF DAC steps (~2 dB) the radio adds
 * in AM, AM channels and ACARS decoder, 0..15 (the DAC stops at 15). Stored
 * + 1, so that a zero reads as the default.
 */
#define AM_BOOST_DEFAULT 6

static inline uint8_t am_boost(const settings_t *s)
{
    if((s->fmtx.magic != FMTX_MAGIC) || (s->fmtx.amGain == 0) || (s->fmtx.amGain > 16))
        return AM_BOOST_DEFAULT;
    return (uint8_t) (s->fmtx.amGain - 1);
}

static inline void am_boostSet(settings_t *s, uint8_t steps)
{
    fm_txInit(s);
    s->fmtx.amGain = (uint8_t) (((steps > 15) ? 15 : steps) + 1);
}

#ifdef PLATFORM_RM08
/*
 * RM-08: audio gain of the decoders ("Gain dec", 0..15), one for those on
 * the filtered output of the chip (sarsat_gain: SARSAT, APRS, SSTV, ACARS)
 * and one for those on its raw discriminator output (POCSAG, sondes, ISM,
 * Marine), whose level is very different (user, 2026-12-05). The second one
 * is kept in keyfn2[3], a key slot of the DM-1701 this radio does not have,
 * as value + 1; unset, it follows the first.
 */
static inline uint8_t rm08_decGain(const settings_t *s, bool raw)
{
    uint8_t v = s->keyfn2[3];
    /* Raw tap, since 2026-12-06: fine steps of 0.5 dB (the right level sat
     * at 1 or 2 of the 2 dB steps, with nothing in between -- user), kept
     * as 0x40 | step. The former value + 1 (2 dB steps) is converted: its 1
     * is step 4, its 2 step 8. */
    if(raw && ((v & 0xF0) == 0x40)) return (uint8_t) (v & 0x0F);
    if(raw && (v >= 1) && (v <= 16))
    {
        int16_t f = (int16_t) (4 * ((int16_t) v - 2) + 4);
        return (uint8_t) ((f < 0) ? 0 : ((f > 15) ? 15 : f));
    }
    if(raw) return 4;
    return (s->sarsat_gain <= 15) ? s->sarsat_gain : 15;
}

static inline void rm08_decGainSet(settings_t *s, bool raw, uint8_t g)
{
    if(g > 15) g = 15;
    if(raw) s->keyfn2[3] = (uint8_t) (0x40 | g);
    else    s->sarsat_gain = g;
}

/*
 * RM-08: correction of the level in dBm, one per band, the bands of the
 * UV-K5 (asked by the user, 2026-12-05). The 137-174 MHz and 400-470 MHz
 * bands keep the two settings there were (rssi_cal_vhf, rssi_cal_uhf); the
 * five others are in the spare bytes of fmtx.
 */
#define RM08_RSSI_BANDS 7

static inline uint8_t rm08_rssiBand(uint32_t hz)
{
    if(hz < 108000000u) return 0;
    if(hz < 137000000u) return 1;
    if(hz < 174000000u) return 2;
    if(hz < 350000000u) return 3;
    if(hz < 400000000u) return 4;
    if(hz < 470000000u) return 5;
    return 6;
}

static inline const char *rm08_rssiBandName(uint8_t band)
{
    static const char *const n[RM08_RSSI_BANDS] =
        { "<108", "108-137", "137-174", "174-350", "350-400", "400-470", ">470" };
    return n[(band < RM08_RSSI_BANDS) ? band : 0];
}

/*
 * RM-08: frequency step of 26-30 MHz, its own one (user, 2026-12-18: "un
 * reglage different pour le step... eviter de changer entre les passages de
 * 26 a 30 et VHF/UHF"): index in freq_steps[] + 1, 0 = 10 kHz. Kept in
 * dmr_rxts, a DMR byte (no DMR on this radio, no menu writes it).
 */
#define RM08_CB_STEP_DEF 3          /* 10 kHz */
static inline uint8_t rm08_cbStep(const settings_t *s)
{
    uint8_t v = s->dmr_rxts;
    return ((v == 0) || (v > 10)) ? (uint8_t) RM08_CB_STEP_DEF : (uint8_t) (v - 1);
}

static inline void rm08_cbStepSet(settings_t *s, uint8_t idx)
{
    s->dmr_rxts = (uint8_t) (((idx < 10) ? idx : RM08_CB_STEP_DEF) + 1);
}

/* Bluetooth of the RM-08, in bytes of the DMR never used here: mode (0 a
 * phone comes to the radio, 1 the radio goes to a headset and to a BLE key,
 * 2 the radio goes to a headset and the application still comes by BLE),
 * gains of the audio link (stored + 1, 0 = default), speaker kept on with
 * the audio link up (dmr_tg[0] = 1) */
#define RM08_BT_MIC_DEF 3
#define RM08_BT_VOL_DEF 3
static inline uint8_t rm08_btMode(const settings_t *s) { return (s->dmr_cc <= 2) ? s->dmr_cc : 0; }
static inline bool rm08_btSpk(const settings_t *s) { return s->dmr_tg[0] == 1; }
static inline uint8_t rm08_btMic(const settings_t *s)
{
    return ((s->dmr_ts >= 1) && (s->dmr_ts <= 6)) ? (uint8_t) (s->dmr_ts - 1) : RM08_BT_MIC_DEF;
}
static inline uint8_t rm08_btVol(const settings_t *s)
{
    return ((s->dmr_mode >= 1) && (s->dmr_mode <= 5)) ? (uint8_t) (s->dmr_mode - 1) : RM08_BT_VOL_DEF;
}

/*
 * RM-08: AGC of the microphone input of the BK4829 in voice TX (Audio ->
 * MicAGC, user 2026-12-18): 1 = on, as V0.15 (register 0x19 0x1041, "Mic"
 * acting little), 0 = off (0x9041, "Mic" acting fully), the default. Kept in
 * dmr_call, a DMR byte (no DMR on this radio, no menu writes it).
 */
static inline bool rm08_micAgc(const settings_t *s)
{
    return s->dmr_call == 1;
}

static inline void rm08_micAgcSet(settings_t *s, bool on)
{
    s->dmr_call = on ? 1 : 0;
}

/* index in fmtx._spare of the bands 0, 1, 3, 4, 6 */
static inline int8_t rm08_rssiSpare(uint8_t band)
{
    static const int8_t idx[RM08_RSSI_BANDS] = { 0, 1, -1, 2, 3, -1, 4 };
    return idx[(band < RM08_RSSI_BANDS) ? band : 0];
}

static inline int8_t rm08_rssiCal(const settings_t *s, uint8_t band)
{
    if(band == 2) return s->rssi_cal_vhf;
    if(band == 5) return s->rssi_cal_uhf;
    if(s->fmtx.magic != FMTX_MAGIC) return 0;
    int8_t v = (int8_t) s->fmtx._spare[rm08_rssiSpare(band)];
    return ((v < -40) || (v > 40)) ? 0 : v;
}

static inline void rm08_rssiCalSet(settings_t *s, uint8_t band, int8_t v)
{
    if(band == 2)      s->rssi_cal_vhf = v;
    else if(band == 5) s->rssi_cal_uhf = v;
    else
    {
        fm_txInit(s);
        s->fmtx._spare[rm08_rssiSpare(band)] = (uint8_t) v;
    }
}
#endif

#endif /* SETTINGS_H */
