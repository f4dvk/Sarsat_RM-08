/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "core/ui.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "core/event.h"
#include "core/state.h"
#include "core/battery.h"
#include "rtx/rtx.h"
#include "core/dcs.h"
#include "hwconfig.h"
#include "interfaces/platform.h"
#include "interfaces/nvmem.h"
#include "interfaces/delays.h"
#include "core/crc.h"
#include "core/crumbs.h"
#include "protocols/DECODERS/declog.h"

state_t state;
pthread_mutex_t state_mutex;
static long long int lastUpdate = 0;
static uint16_t state_hash();
static uint16_t savedHash = 0;

/* VFO A / B storage, for the platforms whose NVM driver has no room for the
 * other VFO: it then starts as a copy of the VFO shown at each boot */
__attribute__((weak)) int nvm_readVfoOther(vfoMem_t *vfo)
{
    (void) vfo;
    return -1;
}

__attribute__((weak)) int nvm_writeSettingsAndVfos(const settings_t *settings,
                                                   const channel_t *vfo,
                                                   const vfoMem_t *other)
{
    (void) other;
    return nvm_writeSettingsAndVfo(settings, vfo);
}

#ifdef PLATFORM_RM08
/* RM-08, VFO C: read at boot and written next to the settings by the NVM
 * driver (nvmem_RM08.c); nothing on the other platforms */
__attribute__((weak)) int nvm_readVfoThird(vfoMem_t *vfo)
{
    (void) vfo;
    return -1;
}

__attribute__((weak)) int nvm_writeVfoThird(const vfoMem_t *vfo)
{
    (void) vfo;
    return 0;
}
#endif

/* the VFO not shown, as the VFO shown with its TX offset and step */
static void vfoOtherFromShown(void)
{
    memset(&state.vfo_other, 0, sizeof(state.vfo_other));
    state.vfo_other.ch     = state.channel;
    state.vfo_other.offset = state.settings.vfo_offset;
    state.vfo_other.shift  = state.settings.vfo_shift;
    state.vfo_other.step   = state.settings.vfo_step;
}

/* A saved other VFO is used only when it looks like a VFO: FM or DMR, a
 * frequency, tones in range; anything else starts from the VFO shown */
static void vfoOtherCheck(void)
{
    vfoMem_t *o = &state.vfo_other;
    bool ok = ((o->ch.mode == OPMODE_FM) || (o->ch.mode == OPMODE_DMR)) &&
              (o->ch.rx_frequency >= 100000000) && (o->ch.rx_frequency <= 1000000000) &&
              (o->ch.tx_frequency >= 100000000) && (o->ch.tx_frequency <= 1000000000);
    if(!ok)
    {
        vfoOtherFromShown();
        return;
    }
    if(o->ch.mode == OPMODE_FM)
    {
        if(o->ch.fm.rxDcs > DCS_SEL_MAX) o->ch.fm.rxDcs = 0;
        if(o->ch.fm.txDcs > DCS_SEL_MAX) o->ch.fm.txDcs = 0;
    }
    if(o->shift > 2)              o->shift = 0;
    if(o->mr > 1)                 o->mr = 0;
    if(o->cur_mr > 1)             o->cur_mr = 0;
    if(o->step >= n_freq_steps)   o->step  = 4;
}

// Commonly used frequency steps, expressed in Hz
const uint32_t freq_steps[] = { 1000,  5000,  6250,  10000, 12500,
                                15000, 20000, 25000, 50000, 100000 };
const size_t n_freq_steps = sizeof(freq_steps) / sizeof(freq_steps[0]);

void state_init()
{
    pthread_mutex_init(&state_mutex, NULL);

    /*
     * Try loading settings from nonvolatile memory and default to sane values
     * in case of failure.
     */
    if (nvm_readSettings(&state.settings) < 0) {
        state.settings = default_settings;
    }

    /*
     * Try loading VFO configuration from nonvolatile memory and default to sane
     * values in case of failure.
     */
    if (nvm_readVfoChannelData(&state.channel) < 0) {
        state.channel = cps_getDefaultChannel();
    }

    /* VFO A / B: the one not shown (checked once the shown one is sane) */
    bool otherRead = (nvm_readVfoOther(&state.vfo_other) == 0);
    #ifdef PLATFORM_RM08
    vfoMem_t third;
    bool thirdRead = (nvm_readVfoThird(&third) == 0);
    #endif

    /* The DAC register test is a diagnostic: never start with the knob
     * ignored because a test value was left in the saved settings. */
    state.settings.dac_test = 0;

    /* The SARSAT receive mode is entered from its screen only: a VFO saved
     * while that screen was open must come back as plain FM. */
    if (state.channel.mode == OPMODE_DECODER) {
        state.channel.mode = OPMODE_FM;
    }

    /* After a freeze (watchdog reset) start in FM: the VFO keeps its FM
     * tones while in DMR, a codeplug channel is reloaded by its screen. */
    if (crumbs_wdtReset() && (state.channel.mode == OPMODE_DMR)) {
        state.channel.mode = OPMODE_FM;
    }

/*
     * Initialise remaining fields
     */
#ifdef CONFIG_RTC
    state.time = platform_getCurrentTime();
#endif
    state.v_bat = platform_getVbat() + state.settings.bat_cal * 10;
    state.charge = battery_getCharge(state.v_bat);
    state.rssi = -127.0f;
    state.volume = platform_getVolumeLevel();

    state.channel_index = 0; // Set default channel index (it is 0-based)
    state.bank_enabled = false;
    state.rtxStatus = RTX_OFF;
    state.emergency = false;
    state.txDisable = false;
    // VFO step persisted in the settings (v6 Step), 12.5 kHz by default
    state.step_index = (state.settings.vfo_step < n_freq_steps) ? state.settings.vfo_step : 4;
    if(state.settings.vfo_shift > 2) state.settings.vfo_shift = 0;
    #ifdef PLATFORM_RM08
    if(state.settings.vfo_sel > 2) state.settings.vfo_sel = 0;
    #else
    if(state.settings.vfo_sel > 1) state.settings.vfo_sel = 0;
    #endif
    if(state.settings.sqlLevel > 9) state.settings.sqlLevel = 9;   // v6 range 0..9
    if(state.channel.mode == OPMODE_FM)
    {
        if(state.channel.fm.rxDcs > DCS_SEL_MAX) state.channel.fm.rxDcs = 0;
        if(state.channel.fm.txDcs > DCS_SEL_MAX) state.channel.fm.txDcs = 0;
    }
    #ifdef PLATFORM_RM08
    /* VFO C: the same checks as the other one, through vfo_other */
    if(thirdRead)
    {
        vfoMem_t keep = state.vfo_other;
        state.vfo_other = third;
        vfoOtherCheck();
        third = state.vfo_other;
        state.vfo_other = keep;
    }
    else
    {
        vfoMem_t keep = state.vfo_other;
        vfoOtherFromShown();
        third = state.vfo_other;
        state.vfo_other = keep;
    }
    state.vfo_third = third;
    #endif
    if(otherRead) vfoOtherCheck();
    else          vfoOtherFromShown();
    state.vfo_channel = state.channel;

    // Force brightness field to be in range 0 - 100
    if (state.settings.brightness > 100) {
        state.settings.brightness = 100;
    }

    // What is in memory now is what was loaded: nothing to save until it changes
    savedHash = state_hash();
}

/*
 * Settings and VFO are saved when the radio is switched off, but that relies
 * on the firmware seeing the power knob go off before the supply drops. Save
 * them as well a few seconds after the last change, so that a tuned frequency
 * or an edited setting survives whatever way the radio is turned off.
 */
#define STATE_SAVE_DELAY_MS 3000

static long long dirtySince = -1;

/* What a platform keeps beside the settings and saves with them (RD-55: the
 * text of the APRS beacon): a change there also asks for a save */
__attribute__((weak)) uint16_t nvm_extraHash(void)
{
    return 0;
}

static uint16_t state_hash()
{
    uint16_t h  = crc_ccitt(&state.settings, sizeof(settings_t));
    h ^= (uint16_t) (nvm_extraHash() * 7u);
    h ^= crc_ccitt(&state.channel, sizeof(channel_t));
    h ^= (uint16_t) (crc_ccitt(&state.vfo_other, sizeof(vfoMem_t)) * 3u);
    #ifdef PLATFORM_RM08
    h ^= (uint16_t) (crc_ccitt(&state.vfo_third, sizeof(vfoMem_t)) * 11u);
    #endif
    h ^= (uint16_t) (crc_ccitt(&state.vfo_channel, sizeof(channel_t)) * 5u);
    return h;
}

/* What the flash keeps of the channel: a decoder mode is left as plain FM on
 * the frequency it was opened from, so that a power-off in a mode does not
 * leave the VFO on 144.800 or 403.000. */
static void savedChannel(channel_t *ch)
{
    // from a codeplug channel the VFO is the one put aside (MR <-> VFO)
    *ch = state.chan_mem ? state.vfo_channel : state.channel;
    #ifdef PLATFORM_RM08
    // a satellite followed: the channel as it was before (its Doppler steps
    // would write the flash every few seconds)
    if(state.sat_on && !state.chan_mem) *ch = state.sat_prev;
    #endif
    if(ch->mode == OPMODE_DECODER)
    {
        ch->mode = OPMODE_FM;
        if(state.dec_restore)
        {
            ch->rx_frequency = state.dec_rx;
            ch->tx_frequency = state.dec_tx;
        }
    }
}

static void state_autoSave()
{
    settings_t settings;
    channel_t  channel;
    vfoMem_t   other;
    #ifdef PLATFORM_RM08
    vfoMem_t   third;
    #endif
    long long  now = getTick();

    pthread_mutex_lock(&state_mutex);

    // No MCU flash write while DMR runs: programming stalls the CPU and a
    // sector erase takes 1-2 s, losing the TDMA timing and the PA keying
    // (2026-11-13: an erase 3 s after the VFO went to DMR froze the radio).
    // Saved 3 s after DMR is left, or at power-off (state_terminate).
    if(state.dmr_test || (state.channel.mode == OPMODE_DMR))
    {
        dirtySince = -1;
        pthread_mutex_unlock(&state_mutex);
        return;
    }

    uint16_t hash = state_hash();
    if(hash == savedHash)
    {
        dirtySince = -1;
        pthread_mutex_unlock(&state_mutex);
        return;
    }

    if(dirtySince < 0)
        dirtySince = now;

    bool save = (now - dirtySince) >= STATE_SAVE_DELAY_MS;
    if(save)
    {
        settings = state.settings;
        savedChannel(&channel);
        other    = state.vfo_other;
        #ifdef PLATFORM_RM08
        third    = state.vfo_third;
        #endif
    }
    pthread_mutex_unlock(&state_mutex);

    if(save == false)
        return;

    // Never store a brightness of 0 to avoid booting with a black screen
    if(settings.brightness == 0)
        settings.brightness = 5;

    #ifdef PLATFORM_RM08
    if((nvm_writeSettingsAndVfos(&settings, &channel, &other) == 0) &&
       (nvm_writeVfoThird(&third) == 0))
    #else
    if(nvm_writeSettingsAndVfos(&settings, &channel, &other) == 0)
    #endif
    {
        savedHash  = hash;
        dirtySince = -1;
    }
    else
    {
        // Failed: try again later, without hammering the flash
        dirtySince = now + 30000 - STATE_SAVE_DELAY_MS;
    }
}

#ifdef PLATFORM_RM08
#include "core/hfmem.h"
/* The HF screen (core/hfmem.h): 5 s after its last change, its record only
 * (the NVM driver skips a write of what is stored already) */
static long long hfDirtyT = -1;
static uint32_t  hfSum    = 0;

static uint32_t hfHash(const hfMem_t *m)
{
    const uint8_t *p = (const uint8_t *) m;
    uint32_t h = 2166136261u;
    for(uint32_t i = 0; i < sizeof(*m); i++) { h ^= p[i]; h *= 16777619u; }
    return h;
}

static void hfAutoSave(bool now)
{
    hfMem_t m;
    if(!hf_memSnapshot(&m)) return;
    uint32_t h = hfHash(&m);
    if(h == hfSum) { hfDirtyT = -1; return; }
    long long t = getTick();
    if(!now)
    {
        if(hfDirtyT < 0) { hfDirtyT = t; return; }
        if((t - hfDirtyT) < 5000) return;
    }
    if(nvm_writeHf(&m) == 0) hfSum = h;
    hfDirtyT = -1;
}
#endif

/* HISTO to the flash: 5 s after a new frame, then at most one write per
 * 3 min while frames keep coming (the RD-55 backend stores one EEEP record
 * per entry in the emulated-EEPROM journal, which wear-levels itself). */
static void histAutoSave()
{
    static uint32_t  histSaved   = 0;
    static long long histDirtyT  = -1;
    static long long histWroteT  = -180000;

    uint32_t stamp = declog_histStamp();
    if(stamp == histSaved)
    {
        histDirtyT = -1;
        return;
    }

    long long now = getTick();
    if(histDirtyT < 0) histDirtyT = now;
    if((now - histDirtyT) < 5000)     return;
    if((now - histWroteT) < 180000)   return;

    if(declog_histNvmSave() == 0)
    {
        histSaved  = stamp;
        histDirtyT = -1;
        histWroteT = now;
    }
    else
    {
        histDirtyT = now + 25000;       /* failed: retry in ~30 s */
    }
}

void state_terminate()
{
    // Never store a brightness of 0 to avoid booting with a black screen
    if (state.settings.brightness == 0) {
        state.settings.brightness = 5;
    }

    channel_t ch;
    savedChannel(&ch);
    nvm_writeSettingsAndVfos(&state.settings, &ch, &state.vfo_other);
    #ifdef PLATFORM_RM08
    nvm_writeVfoThird(&state.vfo_third);
    hfAutoSave(true);
    #endif
    declog_histNvmSave();
    pthread_mutex_destroy(&state_mutex);
}

void state_task()
{
    // Update radio state once every 100ms
    if ((getTick() - lastUpdate) < 100)
        return;

    lastUpdate = getTick();

    pthread_mutex_lock(&state_mutex);

    /*
     * Low-pass filtering with a time constant of 10s when updated at 1Hz
     * Original computation: state.v_bat = 0.02*vbat + 0.98*state.v_bat
     * Peak error is 18mV when input voltage is 49mV.
     *
     * NOTE: GD77 and DM-1801 already have an hardware low-pass filter on the
     * vbat pin. Adding also the digital one seems to cause more troubles than
     * benefits.
     */
    uint16_t vbat = platform_getVbat() + state.settings.bat_cal * 10;   // v6 BatCal
#if defined(PLATFORM_GD77) || defined(PLATFORM_DM1801)
    state.v_bat = vbat;
#elif defined(PLATFORM_RM08)
    /* a mobile on a supply: 1/8 a tick (about 0.8 s), the voltage set on the
     * supply readable at once -- 2 % (5 s) looked stuck (user, 2026-12-18:
     * "est-il rafraichi ?") */
    state.v_bat = (uint16_t) ((int32_t) state.v_bat +
                              ((int32_t) vbat - (int32_t) state.v_bat) / 8);
#else
    state.v_bat -= (state.v_bat * 2) / 100;
    state.v_bat += (vbat * 2) / 100;
#endif

    /*
     * Update volume level, as a 50% average between previous value and a new
     * read of the knob position. This gives a good reactivity while preventing
     * the volume level to jitter when the knob is not being moved.
     */
    uint16_t vol = platform_getVolumeLevel() + state.volume;
    state.volume = vol / 2;

    state.charge = battery_getCharge(state.v_bat);
    state.rssi = rtx_getRssi();
    state.noise = rtx_getNoise();

#ifdef CONFIG_RTC
    state.time = platform_getCurrentTime();
#endif

    pthread_mutex_unlock(&state_mutex);

    state_autoSave();
    histAutoSave();
    #ifdef PLATFORM_RM08
    hfAutoSave(false);
    #endif

    ui_pushEvent(EVENT_STATUS, 0);
}

void state_resetSettingsAndVfo()
{
    state.settings = default_settings;
    state.channel = cps_getDefaultChannel();
    state.vfo_channel = state.channel;
    vfoOtherFromShown();
}

/*
 * Position of the radio for the decoders (protocols/DECODERS/declog.h): a
 * real GPS fix when there is one (not the last position kept after the fix
 * is lost), else the Lat/Lon entered in the APRS menu -- so the distance
 * and bearing exist on a radio without GPS too (user, 2026-11-20).
 */
bool declog_herePos(int32_t *lat_e5, int32_t *lon_e5)
{
#if defined(CONFIG_GPS)
    if(state.settings.gps_enabled)
    {
        uint8_t q = state.gps_data.fix_quality;
        if((q != FIX_QUALITY_NO_FIX) && (q != FIX_QUALITY_ESTIMATED) &&
           ((state.gps_data.latitude != 0) || (state.gps_data.longitude != 0)))
        {
            *lat_e5 = state.gps_data.latitude / 10;     /* 1e-6 degrees there */
            *lon_e5 = state.gps_data.longitude / 10;
            return true;
        }
    }
#endif
    int32_t latCm, lonCm;
    if(!aprs_cfgPos(&state.settings, &latCm, &lonCm)) return false;
    if((latCm == 0) && (lonCm == 0)) return false;
    *lat_e5 = latCm * 50 / 3;                       /* 0.01 arcmin -> 1e-5 deg */
    *lon_e5 = lonCm * 50 / 3;
    return true;
}
