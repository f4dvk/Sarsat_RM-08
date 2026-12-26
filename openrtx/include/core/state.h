/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef STATE_H
#define STATE_H

#include "core/datatypes.h"
#include "core/settings.h"
#include <pthread.h>
#include <stdbool.h>
#include "core/cps.h"
#include "core/gps.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Part of this structure has been commented because the corresponding
 * functionality is not yet implemented.
 * Uncomment once the related feature is ready
 */
typedef struct {
    uint8_t devStatus;
    datetime_t time;
    uint16_t v_bat;
    uint8_t charge;
    rssi_t rssi;
    uint8_t noise;                // receiver noise, squelch measure
    uint8_t volume;

    uint8_t ui_screen;
    uint8_t decoder;              // decoder mode to run (enum decoderKind)
    bool    ism_scan;             // ISM mode: 433 MHz band scan running
    bool    monitor;              // Side key MONITOR: squelch held open
    bool    dec_mute;             // Decoders: speaker cut with the 1 key
    bool    vfo_dec_bg;           // RM-08: the decoder runs for a VFO that is NOT the one in use (the receiver stays on it, the VFO in use is watched)
    bool    vfo_dec_on;           // RM-08: the decoder runs for the VFO in use (Display -> VfoDec), not for a decoder screen
    bool    dmr_test;             // DMR RX test screen: VFO received in DMR
    bool    chan_mem;             // the channel is a codeplug one (MEM screen last)
    uint32_t dmr_dst;             // DMR in use: TX destination (TG or private ID)
    uint8_t  dmr_cc;              // DMR in use: colour code
    uint8_t  dmr_ts;              // DMR in use: timeslot, 1 or 2
    bool     dmr_priv;            // DMR in use: private call
    uint8_t  dmr_mode;            // DMR in use: channel access mode (enum dmrMode)
    uint8_t  dmr_rxts;            // DMR in use: receive timeslot (dmr_ts: transmit)
    char     dmr_ct[17];          // DMR in use: codeplug contact name, "" none
    bool    dec_restore;          // a decoder mode retuned the channel...
    freq_t  dec_rx, dec_tx;       // ...from these frequencies (what gets saved)
    uint8_t tuner_mode;

    uint16_t channel_index;
    channel_t channel;
    channel_t vfo_channel;
    vfoMem_t  vfo_other;          // VFO A / B: the one not shown (settings.vfo_sel)
#ifdef PLATFORM_RM08
    vfoMem_t  vfo_third;          // RM-08, VFO A / B / C: the one after vfo_other
                                  // (shown = vfo_sel, other = vfo_sel + 1, third = + 2)
    bool      sat_on;             // a satellite is followed (ui_sat.c): the channel
    channel_t sat_prev;           // follows its Doppler, this one is what gets saved
#endif
    bool bank_enabled;
    uint16_t bank;
    uint8_t rtxStatus;
    bool tone_enabled;
    bool aprs_kiss;               // KISS TNC on the USB serial port (APRS menu, not kept at power-off)
    bool tone_key;                // Key function 1750: transmit with the 1750 Hz tone while the key is held

    bool emergency;
    settings_t settings;
    gps_t gps_data;
    bool gps_set_time;
    bool gpsDetected;
    bool backup_eflash;
    bool restore_eflash;
    bool txDisable;
    uint8_t step_index;
} state_t;

/* DMR channel access mode of a codeplug channel: the menu choice if any,
 * else a repeater when TX and RX differ (the official firmware: more than
 * 0x1000 x 10 Hz), else DCDM when the codeplug allows it, else DMO */
static inline uint8_t dmr_chanMode(const channel_t *ch)
{
    if(ch->dmr.mode != 0) return (uint8_t) ((ch->dmr.mode - 1) & 0x03);
    freq_t d = (ch->tx_frequency > ch->rx_frequency) ? (ch->tx_frequency - ch->rx_frequency)
                                                     : (ch->rx_frequency - ch->tx_frequency);
    if(d > 40960) return DMR_MODE_RPT;
    return ch->dmr.dcdm ? (uint8_t) DMR_MODE_DCDM : (uint8_t) DMR_MODE_DMO;
}

#ifdef PLATFORM_RM08
/* RM-08, second receiver: receive frequency of the VFO chosen for APRS
 * (settings.aprs_vfo) when it is not the VFO in use, 0 otherwise. *isActive:
 * the VFO in use is the APRS one. Call with the state mutex held or on a
 * copy of the state. */
freq_t rm08_otherRx(void);      /* ui.c: the other VFO as its block shows it */
/* the same channel (its tones too), NULL when it is not FM */
const channel_t *rm08_otherCh(void);
uint32_t cps_rd55_aprsRxFreq(void);     /* the APRS channel (memory 200) */
static inline freq_t rm08_aprsVfoFreq(const state_t *s, bool *isActive)
{
    if(isActive) *isActive = false;
    uint8_t a = s->settings.aprs_vfo;
    /* RM-08: A or B; the other one is vfo_other, on its memory channel
     * when it is on one (ui.c) */
    {
        /* 3 = "Ghost": a third VFO that is not on the screen, kept on the
         * frequency of the APRS channel by the second receiver; A and B are both free and
         * both watched (user, 19/12/2026) */
        if(a == 3)
        {
            freq_t g = cps_rd55_aprsRxFreq();
            if(g == 0) g = 144800000u;
            if(s->channel.rx_frequency == g)
            {
                if(isActive) *isActive = true;
                return 0;
            }
            return g;
        }
        if((a < 1) || (a > 2)) return 0;
        uint8_t me = (uint8_t) (((s->settings.vfo_sel <= 2) ? s->settings.vfo_sel : 0) & 1u);
        if((uint8_t) (a - 1) == me) { if(isActive) *isActive = true; return 0; }
        return rm08_otherRx();
    }
    if((a < 1) || (a > 3)) return 0;
    uint8_t sel = (s->settings.vfo_sel <= 2) ? s->settings.vfo_sel : 0;
    uint8_t d   = (uint8_t) (((a - 1) + 3 - sel) % 3);
    if(d == 0) { if(isActive) *isActive = true; return 0; }
    const vfoMem_t *v = (d == 1) ? &s->vfo_other : &s->vfo_third;
    return (v->ch.mode == OPMODE_FM) ? v->ch.rx_frequency : 0;
}

/* the channel of the other VFO whatever its mode: its memory channel when
 * it is on one (ui.c), never NULL */
const channel_t *rm08_otherChAny(void);
/* the VFO the receiver is on (0 A, 1 B): the one in use, or the one of the
 * decoder kept on a VFO while the other is in use (vfo_dec_bg) */
static inline uint8_t rm08_rxVfo(const state_t *s)
{
    uint8_t sel = (uint8_t) (((s->settings.vfo_sel <= 2) ? s->settings.vfo_sel : 0) & 1u);
    uint8_t vd  = s->settings.vfo_dec;
    if(!s->vfo_dec_bg || (vd < 1) || (vd > 14)) return sel;
    return (uint8_t) (((vd <= 12) ? (uint8_t) ((vd - 1) / 6) : (uint8_t) (vd - 13)) & 1u);
}
/* channel of the VFO d places after the one in use: two VFOs here, any d
 * but 0 is the other one */
static inline const channel_t *rm08_vfoCh(const state_t *s, uint8_t d)
{
    return (d == 0) ? &s->channel : rm08_otherChAny();
}
/* channel of VFO i (0 A, 1 B), whichever is in use */
static inline const channel_t *rm08_vfoChAbs(const state_t *s, uint8_t i)
{
    uint8_t sel = (uint8_t) (((s->settings.vfo_sel <= 2) ? s->settings.vfo_sel : 0) & 1u);
    return ((i & 1u) == sel) ? &s->channel : rm08_otherChAny();
}
/* the APRS VFO as the receiver sees it: 0 and *isActive when the receiver
 * is on it */
static inline freq_t rm08_aprsVfoFreqRx(const state_t *s, bool *isActive)
{
    if(!s->vfo_dec_bg) return rm08_aprsVfoFreq(s, isActive);
    if(isActive) *isActive = false;
    uint8_t a = s->settings.aprs_vfo;
    const channel_t *rc = rm08_vfoChAbs(s, rm08_rxVfo(s));
    if(a == 3)
    {
        freq_t g = cps_rd55_aprsRxFreq();
        if(g == 0) g = 144800000u;
        if(rc->rx_frequency == g) { if(isActive) *isActive = true; return 0; }
        return g;
    }
    if((a < 1) || (a > 2)) return 0;
    if((uint8_t) (a - 1) == rm08_rxVfo(s)) { if(isActive) *isActive = true; return 0; }
    const channel_t *c = rm08_vfoChAbs(s, (uint8_t) (a - 1));
    return (c->mode == OPMODE_FM) ? c->rx_frequency : 0;
}
#endif

extern const uint32_t freq_steps[];
extern const size_t n_freq_steps;

enum TunerMode {
    VFO = 0,
    CH,
    SCAN,
    CHSCAN,
};

enum RtxStatus {
    RTX_OFF = 0,
    RTX_RX,
    RTX_TX,
};

enum DeviceStatus {
    PWROFF = 0,
    STARTUP,
    RUNNING,
    DATATRANSFER,
    SHUTDOWN,
};

extern state_t state;
extern pthread_mutex_t state_mutex;

/**
 * Initialise radio state mutex and radio state variable, reading the
 * informations from device drivers.
 */
void state_init();

/**
 * Terminate the radio state saving persistent settings to flash and destroy
 * the state mutex.
 */
void state_terminate();

/**
 * Update radio state fetching data from device drivers.
 */
void state_task();

/**
 * Reset the fields of radio state containing user settings and VFO channel.
 */
void state_resetSettingsAndVfo();

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* STATE_H */
