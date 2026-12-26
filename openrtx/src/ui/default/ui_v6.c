/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_v6.c -- VFO frequency entry and category menu working like the UV-K5
 * F4HWN v6 firmware, drawn with the HUD theme (ui_theme.h).
 *
 * Frequency entry (v6 MAIN_Key_DIGITS): one frequency only, 6 digits
 * MHz.kHz. Each digit retunes the radio at once (missing digits read as 0),
 * the frequency is clamped to the bands and rounded to the step. The entry
 * ends on the 6th digit, on MENU, or 2.7 s after the last digit; EXIT
 * deletes the last digit and restores the starting frequency when none is
 * left. The TX frequency follows from the menu offset (TxODir / TxOffs).
 *
 * Menu (v6 MENU_CAT): categories, then the items of the category with their
 * value on the right. MENU edits the selected item (amber), UP/DOWN change
 * it, MENU confirms, EXIT cancels. Items that open a screen act on MENU.
 */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "hwconfig.h"
#include "ui/ui_default.h"
#include "ui/ui_theme.h"
#include "core/state.h"
#include "core/dcs.h"
#include "core/input.h"
#include "core/utils.h"
#include "interfaces/platform.h"
#include "interfaces/delays.h"
#include "interfaces/display.h"
#include "protocols/DECODERS/declog.h"
#include "rtx/rtx.h"
#include "rtx/decoders.h"
#include "rtx/aprstx.h"
#include "rtx/aprsmsg.h"
#ifdef PLATFORM_RD55
#include "rtx/sstvsend.h"
#include "protocols/DECODERS/sstv_tx.h"
#include "drivers/SSTV/sstv_image_RD55.h"
#include "drivers/BT/bt_RD55.h"
#include "drivers/BT/btlink_RD55.h"
#ifdef PLATFORM_RM08
#include "drivers/BT/bt_RM08.h"
#endif
#endif
#include "protocols/DECODERS/aprs_tx.h"
#include "protocols/DECODERS/aprs_digi.h"
#include "core/voicePrompts.h"
#include "ui/ui_icons_data.h"
#ifndef CONFIG_NO_DMR
#include "protocols/DMR/ambe.h"
#include "protocols/DMR/dmr_rx.h"
#endif
#include "core/crumbs.h"

extern const char *display_timer_values[];
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
uint8_t audio_getDacReg(void);
#endif

#define V6_DIGITS        6
#define V6_INPUT_TIMEOUT 2700       /* ms, v6: key_input_timeout / 3     */

/* ------------------------------------------------------------------------
 * Frequency helpers
 * --------------------------------------------------------------------- */

static freq_t clampToBands(freq_t f)
{
    const hwInfo_t *hw = platform_getHwInfo();
    freq_t vmin = (freq_t) hw->vhf_minFreq * 1000000u;
    freq_t vmax = (freq_t) hw->vhf_maxFreq * 1000000u;
    freq_t umin = (freq_t) hw->uhf_minFreq * 1000000u;
    freq_t umax = (freq_t) hw->uhf_maxFreq * 1000000u;

    if(hw->vhf_band && hw->uhf_band)
    {
        if(f < vmin) return vmin;
        if((f > vmax) && (f < umin)) return ((f - vmax) < (umin - f)) ? vmax : umin;
        if(f > umax) return umax;
        return f;
    }
    if(hw->uhf_band)
    {
        if(f < umin) return umin;
        if(f > umax) return umax;
        return f;
    }
    if(f < vmin) return vmin;
    if(f > vmax) return vmax;
    return f;
}

/*
 * The step, for the arrows and the knob only (user, 2026-12-18: "lors de la
 * saisie manuelle, ne pas tenir compte du pas step. Le step sert uniquement
 * au rotateur"): a typed frequency stays as typed. 26-30 MHz have their own
 * step on the RM-08 (settings.h rm08_cbStep), the VFO one is kept for the
 * other bands.
 */
#ifdef PLATFORM_RM08
static inline bool cbBand(freq_t f)
{
    return (f >= 26000000u) && (f <= 30000000u);
}
#endif

uint8_t v6_stepIdx(const state_t *s)
{
#ifdef PLATFORM_RM08
    if(cbBand(s->channel.rx_frequency)) return rm08_cbStep(&s->settings);
#endif
    return (s->step_index < n_freq_steps) ? s->step_index : 4;
}

/*
 * One step up (dir > 0) or down from f, onto the step's grid ("remettre sur
 * les valeurs normalisees lors de l'utilisation"): a frequency off the grid
 * goes first to the nearest grid value that way. The grid is the multiples
 * of the step, but 10 kHz on 26-28 MHz is the CB one, 26.965, 26.975 ...
 * (5 kHz over the multiples).
 */
freq_t v6_stepMove(freq_t f, int dir)
{
    uint32_t st  = freq_steps[v6_stepIdx(&state)];
    uint32_t off = 0;
    if(st == 0) return f;
    if((st == 10000u) && (f >= 26000000u) && (f < 28000000u)) off = 5000u;
    if(f < off) return f;
    uint32_t q = (f - off) / st;
    uint32_t r = (f - off) % st;
    if(dir > 0) return (freq_t) ((q + 1u) * st + off);
    if(r != 0)  return (freq_t) (q * st + off);
    return (q > 0) ? (freq_t) ((q - 1u) * st + off) : f;
}

/* The menu edits the VFO (offset kept in the settings, v6 style) unless it
 * was opened from a memory channel, where the channel's own TX is edited. */
static bool memContext = false;

static bool vfoMode(void)
{
    return !memContext;
}

/* TX = RX +/- offset in VFO mode (v6 RADIO_ApplyOffset). An offset landing
 * outside the bands blocks the transmission instead of silently going
 * simplex. */
void v6_updateVfoTx(void)
{
    freq_t rx = state.channel.rx_frequency;
    int64_t tx = rx;
    if(state.settings.vfo_shift == 1) tx += state.settings.vfo_offset;
    if(state.settings.vfo_shift == 2) tx -= state.settings.vfo_offset;

    if((tx > 0) && _ui_freqValid((freq_t) tx))
    {
        state.channel.tx_frequency = (freq_t) tx;
        state.channel.rx_only      = false;
    }
    else
    {
        state.channel.tx_frequency = rx;
        state.channel.rx_only      = true;
    }
}

/* VFO A / B (v6 A/B): the VFO shown and the other one swap, each with its
 * own TX offset, shift and step, and its own VFO / MR choice like the UV-K5
 * v6: a VFO left on a memory channel comes back on that channel. */
void v6_vfoSwap(bool *sync_rtx)
{
    bool mr = (state.ui_screen == MAIN_MEM);
    if(!mr && (state.ui_screen != MAIN_VFO)) return;

    /* the decoder kept on this VFO stops: the VFO is stored in FM */
    extern void ui_vfoDecOff(bool *sync_rtx);
    ui_vfoDecOff(sync_rtx);

    vfoMem_t shown;
    memset(&shown, 0, sizeof(shown));
    shown.ch     = mr ? state.vfo_channel : state.channel;     /* its VFO frequency */
    shown.offset = state.settings.vfo_offset;
    shown.shift  = state.settings.vfo_shift;
    shown.step   = state.step_index;
    shown.mr     = mr ? 1 : 0;
    shown.chan   = state.channel_index;

    vfoMem_t o = state.vfo_other;
    state.vfo_other = shown;

    state.channel             = o.ch;
    state.settings.vfo_offset = o.offset;
    state.settings.vfo_shift  = (o.shift <= 2) ? o.shift : 0;
    state.step_index          = (o.step < n_freq_steps) ? o.step : 4;
    state.settings.vfo_step   = state.step_index;
    state.settings.vfo_sel    = state.settings.vfo_sel ? 0 : 1;
    v6_updateVfoTx();
    state.vfo_channel         = state.channel;
    state.ui_screen           = MAIN_VFO;
    *sync_rtx = true;

    /* this VFO was left on a memory channel: back on it */
    if((o.mr == 1) && (ui_loadChannel((int16_t) o.chan, sync_rtx) != -1))
        state.ui_screen = MAIN_MEM;
}

/* ------------------------------------------------------------------------
 * Frequency entry
 * --------------------------------------------------------------------- */

static void inputApply(ui_state_t *ui, bool *sync_rtx)
{
    uint32_t khz = 0;
    for(uint8_t i = 0; i < V6_DIGITS; i++)
        khz = khz * 10 + ((i < ui->v6_ndigits) ? ui->v6_digits[i] : 0);

    /* as typed, not rounded to the step (the step is the knob's) */
    freq_t f = clampToBands((freq_t) khz * 1000u);
    state.channel.rx_frequency = f;
    v6_updateVfoTx();
    *sync_rtx = true;
}

static void inputEnd(ui_state_t *ui)
{
    ui->v6_ndigits = 0;
    state.ui_screen = MAIN_VFO;
}

/* The radio stays on the former frequency while the new one is typed: it is
 * applied once complete (six digits), or by MENU with the missing digits as
 * zeros. EXIT, the arrows and the timeout leave the frequency unchanged. */
static void inputDigit(ui_state_t *ui, uint8_t digit, bool *sync_rtx)
{
    if(ui->v6_ndigits < V6_DIGITS)
        ui->v6_digits[ui->v6_ndigits++] = digit;
    ui->v6_last_digit = getTick();
    if(ui->v6_ndigits >= V6_DIGITS)
    {
        inputApply(ui, sync_rtx);
        inputEnd(ui);
    }
}

void v6_inputStart(ui_state_t *ui, uint8_t digit, bool *sync_rtx)
{
    ui->v6_backup_rx     = state.channel.rx_frequency;
    ui->v6_backup_tx     = state.channel.tx_frequency;
    ui->v6_backup_rxonly = state.channel.rx_only;
    ui->v6_ndigits       = 0;
    state.ui_screen      = MAIN_VFO_INPUT;
    inputDigit(ui, digit, sync_rtx);
}

void v6_inputKey(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx)
{
    if(msg.keys == 0) return;                       /* key release */

    if(input_isNumberPressed(msg))
    {
        if(!msg.long_press)
            inputDigit(ui, input_getPressedNumber(msg), sync_rtx);
    }
    else if(msg.keys & KEY_ENTER)
    {
        /* MENU: the digits typed so far, zeros behind */
        if(ui->v6_ndigits > 0) inputApply(ui, sync_rtx);
        inputEnd(ui);
    }
    else if(msg.keys & KEY_ESC)
    {
        if(ui->v6_ndigits > 1)
        {
            ui->v6_ndigits--;
            ui->v6_last_digit = getTick();
        }
        else
            inputEnd(ui);               /* nothing was changed */
    }
    else if(msg.keys & (KEY_UP | KEY_DOWN))
    {
        inputEnd(ui);
    }
}

void v6_inputTick(ui_state_t *ui)
{
    if((state.ui_screen == MAIN_VFO_INPUT) &&
       ((getTick() - ui->v6_last_digit) > V6_INPUT_TIMEOUT))
        inputEnd(ui);
}

/* ------------------------------------------------------------------------
 * Menu model
 * --------------------------------------------------------------------- */

enum v6Item
{
    V_STEP, V_POWER, V_RXCTCS, V_RXDCS, V_TXCTCS, V_TXDCS, V_TXODIR, V_TXOFFS,
    V_WN, V_CHLIST, V_BANKS,
    V_SQL,
    V_KF1S, V_KF1L, V_KMOS, V_KMOL, V_KF2S, V_KF2L,
    V_KP1S, V_KP1L, V_KP2S, V_KP2L,               /* key slots 6..9: P1 / P2 */
    V_GAINRX, V_VOICE, V_DACTEST, V_POTREG, V_MICG,
    V_BLMAX, V_BLTIME, V_BATTXT, V_AFSPEC, V_BOOTNM,
    V_VFODEC,                                     /* RM-08: a decoder kept on VFO A or B */
    V_M_SARSAT, V_M_APRS, V_M_POCSAG, V_M_SONDE, V_M_SSTV, V_M_ISM, V_DECGAIN,
    V_HISTO,                                      /* cross-mode history (Modes grid) */
    V_APRSFM, V_APRSPOP, V_APRSBL,
    V_SYSINF, V_TIME, V_RESET, V_ABOUT,
    V_FRCALI, V_DMRCAL, V_DBMV, V_DBMU, V_BATCAL, V_FLOCK, V_SQLMES, V_AMBE, V_M_DMR,
    V_DMRID, V_DMRTG, V_DMRCC, V_DMRTS, V_DMRCALL, V_CHMODE, V_DMRMODE, V_DMRRXTS,
    V_MARGX, V_MARGY,
    V_APCALL, V_APSSID, V_APLAT, V_APLON, V_APSYM, V_APPATH, V_APBCN, V_APLVL, V_APSEND,
    V_APRSRX,                                     /* APRS sub-menu: the receive mode */
    V_APCAL,                                      /* 2200 Hz tone on the air while edited, sets Level */
    V_PWRL, V_PWRM, V_PWRH,                       /* TX power trim, carrier on the air while edited */
    V_TONEHZ,                                     /* frequency of the 1750 key tone */
    V_APDIGI, V_APKISS,                           /* APRS digipeater, KISS TNC on USB */
    V_M_MARINE,                                   /* Marine mode: AIS, DSC, ATIS */
    V_APTXT,                                      /* text added to the APRS beacon (RD-55) */
    V_GPS, V_GPSINF,                              /* GPS receiver: on / off, information screen */
    V_CHSAVE, V_CHDEL, V_CHAPRS,                            /* memory channels made on the radio (RD-55) */
    V_SSTVTX,                                     /* SSTV picture: the mode, sent when confirmed (RD-55) */
    V_SSTVIMG,                                    /* SSTV picture: its copy in the external flash (RD-55) */
    V_BTPROBE,                                    /* Bluetooth module bridged to the K plug (RD-55) */
    V_APRSVFO,                                    /* RM-08: VFO of the second receiver, on APRS */
    V_BT,                                         /* Bluetooth link, permanent: pictures + APRS messages (RD-55) */
    V_SSTVVIEW,                                   /* SSTV picture shown on the screen (RD-55) */
    V_SSTVRX,                                     /* SSTV sub-menu: the receive mode (RD-55) */
    V_SSTVBAND,                                   /* SSTV picture: callsign band on top or not (RD-55) */
    V_APMSGTO,                                    /* recipient of the APRS reports (rtx/aprsmsg.h) */
    V_APMSG,                                      /* callsign directory + free messages */
    V_RPTSIG, V_RPTDIR,                           /* 121 MHz report: signal 0-9 (0 = KO), bearing */
    V_RPTSEND, V_RPTBCN,                          /* send the 121 report / the last 406 beacon */
    V_UTCOFS,                                     /* local time of the frames: UTC offset, 30 min steps */
    V_M_ACARS,                                    /* ACARS mode: air band datalink */
    V_AMGAIN,                                     /* AM audio level, channels and ACARS (Service) */
    V_M_HF,                                       /* RM-08: HF receiver, the SI4732 (ui_hf.c) */
    V_M_SAT,                                      /* RM-08: the satellites (ui_sat.c) */
    V_DUALW,                                      /* RM-08: the other VFOs watched or not */
    V_MICAGC,                                     /* RM-08: AGC of the microphone, voice TX */
    V_M_BT,                                       /* RM-08: the Bluetooth sub-menu */
    V_BTMODE,                                     /* RM-08: a phone comes to the radio / the radio goes to a headset */
    V_BTSRCH, V_BTDEV, V_BTFORGET,                /* RM-08: headsets around, the one to connect, pairings cleared */
    V_BTMIC, V_BTVOL,                             /* RM-08: gains of the Bluetooth audio link */
    V_BTSPK,                                      /* RM-08: speaker kept on with the audio link up */
    V_SCAN,                                       /* RM-08: scan of the marked memory channels */
    V_DECBIP,                                     /* RM-08: beep on a frame of the decoder kept on a VFO */
    V_DECPOP,                                     /* RM-08: sheet of a frame of that decoder: off, 10 s, until EXIT */
};

/* TX power trim (Service -> PwrL / PwrM / PwrH): the band is the one of the
 * TX frequency in use */
static bool isPwrItem(uint8_t id)
{
    return (id >= V_PWRL) && (id <= V_PWRH);
}
#ifdef PLATFORM_RM08
/* 26-30 MHz: levels set in the firmware (radio_RM08.c LOWTX_); Service ->
 * PwrL / PwrM / PwrH move them for this session only, carrier on the air, to
 * check them on a wattmeter (2 counts a step, the APC shown): not saved, the
 * VHF trims untouched */
int8_t ui_lowTrim[3] = { 0, 0, 0 };

static bool pwrLowTx(void)
{
    freq_t f = state.channel.tx_frequency;
    return (f >= 26000000) && (f <= 30000000);
}
#endif

static uint8_t pwrSlot(uint8_t id)
{
    return (uint8_t) (((state.channel.tx_frequency < 300000000) ? 0 : 3) + (id - V_PWRL));
}

#ifdef PLATFORM_RD55
#include "interfaces/cps_io.h"
#include "drivers/NVM/nvmem_RD55.h"
#define CHDEL_CONFIRM_MS 3000
static long long chDelArmed = -CHDEL_CONFIRM_MS;     /* Delete given once: time */
static long long chAprsArmed = -CHDEL_CONFIRM_MS;    /* ToAPRS given once: time */
#define ON_APRS_CH(ui) (((ui) != NULL) && ((ui)->last_main_state == MAIN_MEM) && \
                        (state.channel_index == RD55_APRS_POS))
static void chanSave(ui_state_t *ui);
#endif

/* APRS position entry: DDMM.hh (latitude) / DDDMM.hh (longitude) typed from
 * the left, UP / DOWN change the hemisphere */
#define CALL_LEN 6                     /* callsign editor (bn_call) */
static bool apNeg = false;
static bool isPosItem(uint8_t id)
{
    return (id == V_APLAT) || (id == V_APLON);
}
static uint8_t posDigits(uint8_t id)
{
    return (id == V_APLAT) ? 6 : 7;
}
/* typed digits (the missing ones are zeros) to 0.01 minute, -1 when wrong */
static int32_t posFromDigits(uint8_t id, const uint8_t *d, uint8_t n)
{
    uint8_t  nd = posDigits(id);
    uint32_t v = 0;
    for(uint8_t i = 0; i < nd; i++) v = v * 10 + ((i < n) ? d[i] : 0);
    uint32_t deg = v / 10000, min = (v / 100) % 100, hun = v % 100;
    uint32_t max = (id == V_APLAT) ? 90 : 180;
    if((min > 59) || (deg > max) || ((deg == max) && ((min != 0) || (hun != 0)))) return -1;
    return (int32_t) (deg * 6000 + min * 100 + hun);
}
static void posFormat(uint8_t id, int32_t v, bool neg, char *buf, size_t len)
{
    int32_t a = (v < 0) ? -v : v;
    char h = (id == V_APLAT) ? (neg ? 'S' : 'N') : (neg ? 'W' : 'E');
    if(id == V_APLAT)
        snprintf(buf, len, "%02d%02d.%02d%c", (int) (a / 6000), (int) ((a / 100) % 60), (int) (a % 100), h);
    else
        snprintf(buf, len, "%03d%02d.%02d%c", (int) (a / 6000), (int) ((a / 100) % 60), (int) (a % 100), h);
}

/* DMR ID and destination: up to 8 digits typed, the radio ID range */
#define DMR_DIGITS 8
#define DMR_ID_MAX 16776415L
static bool isDigitItem(uint8_t id)
{
    return (id == V_DMRID) || (id == V_DMRTG);
}

typedef struct { const char *name; uint8_t id; } v6item_t;
typedef struct { const char *name; const v6item_t *items; uint8_t n; } v6cat_t;

static const v6item_t catChannels[] =
{
    {"Step",   V_STEP},   {"Power",  V_POWER},
    {"RxCTCS", V_RXCTCS}, {"RxDCS",  V_RXDCS},
    {"TxCTCS", V_TXCTCS}, {"TxDCS",  V_TXDCS},
    {"TxODir", V_TXODIR}, {"TxOffs", V_TXOFFS},
    {"W/N",    V_WN},
#ifdef PLATFORM_RM08
    {"DualW",  V_DUALW},          /* the other VFO watched beside it */
    {"Scan",   V_SCAN},           /* the marked memory channels, on the VFO in use */
#endif
#ifdef PLATFORM_RD55
    {"Mode",   V_CHMODE},         /* FM / DISC / AM (air band)            */
#endif
#ifndef CONFIG_NO_DMR
    {"Mode",   V_CHMODE},
    {"DMR ID", V_DMRID},  {"DMR TG", V_DMRTG},
    {"DMR CC", V_DMRCC},  {"DMR TS", V_DMRTS},
    {"Call",   V_DMRCALL}, {"Access", V_DMRMODE},
#endif
#ifdef PLATFORM_RD55
    {"ChList", V_CHLIST},         /* no banks on these radios: the tile went (2026-12-13) */
#else
    {"ChList", V_CHLIST}, {"Banks",  V_BANKS},
#endif
#ifdef PLATFORM_RD55
    {"Save",   V_CHSAVE}, {"Delete", V_CHDEL},    /* VFO to a memory channel, channel removed */
    {"ToAPRS", V_CHAPRS},                         /* what is shown to the APRS channel (200) */
#endif
};
static const v6item_t catRadio[]   =
{
    {"Sql", V_SQL},
#ifdef PLATFORM_RD55
    /* VFO/MR and A/B are fixed; settable: the key right of A/B (P1) and the
     * two side keys (S1 = MONI, S2 = P2) */
    {"P1Shrt", V_KP1S}, {"P1Long", V_KP1L}, {"S1Shrt", V_KMOS},
    {"S1Long", V_KMOL}, {"S2Shrt", V_KP2S}, {"S2Long", V_KP2L},
#else
    {"F1Shrt", V_KF1S}, {"F1Long", V_KF1L}, {"MoShrt", V_KMOS},
    {"MoLong", V_KMOL}, {"F2Shrt", V_KF2S}, {"F2Long", V_KF2L},
#endif
#if defined(PLATFORM_DM1701) || defined(PLATFORM_LINUX)
    {"P1Shrt", V_KP1S}, {"P1Long", V_KP1L}, {"P2Shrt", V_KP2S},
    {"P2Long", V_KP2L},                           /* DM-1701 front keys */
#endif
};
static const v6item_t catAudio[]   =
{
#ifndef PLATFORM_RM08
    {"Gain RX", V_GAINRX},       /* RM-08: no RX gain setting (the knob; 0x48 fixed) */
#endif
    {"Mic", V_MICG},
#ifdef PLATFORM_RM08
    {"MicAGC", V_MICAGC},
#endif
    {"Voice", V_VOICE},
    {"Gain dec", V_DECGAIN},
#ifdef PLATFORM_RM08
    {"DecBip", V_DECBIP},         /* a beep on a frame of the decoder kept on a VFO */
#endif
#ifndef PLATFORM_RM08
    {"DAC test", V_DACTEST},      /* RM-08: nothing reads it (audio_MDx.cpp only) */
    {"Pot/reg", V_POTREG},        /* RM-08: the knob is not read, a fixed value */
#endif
};
static const v6item_t catDisplay[] =
{
    /* no BLMax any more: the dimming put a 1 kHz buzz in the audio */
#ifdef PLATFORM_RM08
    {"BLTime", V_BLTIME},             /* no voltage shown: no BatTxt */
#else
    {"BLTime", V_BLTIME}, {"BatTxt", V_BATTXT},
#endif
    {"Spectre", V_AFSPEC}, {"BootNm", V_BOOTNM},
    {"Fuseau", V_UTCOFS},
#ifdef PLATFORM_RM08
    {"VfoDec", V_VFODEC},             /* a decoder on VFO A or B */
    {"DecPop", V_DECPOP},             /* the sheet of a frame of that decoder */
#endif
};
static const v6item_t catModes[]   =
{
    {"SARSAT", V_M_SARSAT}, {"APRS", V_M_APRS}, {"POCSAG", V_M_POCSAG},
    {"Sonde", V_M_SONDE},   {"SSTV", V_M_SSTV}, {"ISM 433", V_M_ISM},
    {"Marine", V_M_MARINE}, {"ACARS", V_M_ACARS}, {"Histo", V_HISTO},
#ifdef PLATFORM_RM08
    {"HF", V_M_HF},         {"Satellites", V_M_SAT},
#endif
};
#ifdef PLATFORM_RD55
/* SSTV sub-menu, opened by Modes -> SSTV: the receive mode, then all that
 * the transmission of a picture needs */
static const v6item_t catSstv[]    =
{
    {"RX", V_SSTVRX},       {"Send", V_SSTVTX},     {"View", V_SSTVVIEW},
    {"Band", V_SSTVBAND},   {"Call", V_APCALL},     {"Image", V_SSTVIMG},
};
#endif
/* APRS sub-menu, opened by Modes -> APRS (not in the category grid): the
 * receive mode, a beacon now, the background reception, then the beacon
 * settings */
static const v6item_t catAprs[]    =
{
    {"RX", V_APRSRX},       {"Send", V_APSEND},     {"Beacon", V_APBCN},
    {"AprsFM", V_APRSFM},   {"AprsPop", V_APRSPOP}, {"AprsBL", V_APRSBL},
#ifdef PLATFORM_RM08
    {"AprsVFO", V_APRSVFO},
#endif
    {"Call", V_APCALL},     {"SSID", V_APSSID},     {"Symbol", V_APSYM},
    {"Lat", V_APLAT},       {"Lon", V_APLON},       {"Path", V_APPATH},
    {"Digi", V_APDIGI},     {"KISS", V_APKISS},
#ifdef PLATFORM_RD55
    /* GPS: with a fix the beacon carries its position, Lat / Lon otherwise */
    {"GPS", V_GPS},         {"GPSInf", V_GPSINF},   {"Text", V_APTXT},
#endif
    /* reports to the PCT, after the Sarsat UV-K1-5 RP2040: "Report" opens
     * the wizard (signal 0-9, then the bearing) */
    {"MsgTo", V_APMSGTO},   {"Report", V_RPTSEND},  {"SendSAR", V_RPTBCN},
    {"Message", V_APMSG},
};
static const v6item_t catService[] =
{
    {"SysInf", V_SYSINF},
#ifdef CONFIG_RTC
    {"Time", V_TIME},
#endif
    {"FrCali", V_FRCALI},
#ifndef CONFIG_NO_DMR
    {"DmrCal", V_DMRCAL},
#endif
#ifndef PLATFORM_RM08
    /* RM-08: the APRS tones made by Tone1 of the BK4829, their deviation
     * fixed inside the chip by the firmware (AFSK_DEV, radio_RM08.c):
     * 3.0 kHz (the user's meter, 2026-12-17), nothing to calibrate */
    {"AprCal", V_APCAL},
#endif
    {"PwrL", V_PWRL}, {"PwrM", V_PWRM}, {"PwrH", V_PWRH}, {"Tone", V_TONEHZ},
#ifdef PLATFORM_RM08
    {"DbmCal", V_DBMV},               /* the band of the frequency in use */
#else
    {"DbmVHF", V_DBMV}, {"DbmUHF", V_DBMU},
#endif
#ifdef PLATFORM_RD55
    {"GainAM", V_AMGAIN},             /* AM audio level, channels and ACARS (FD6818 0x48) */
#endif
#ifndef PLATFORM_RM08
    {"BatCal", V_BATCAL},             /* RM-08: no voltage shown */
#endif
    {"Marg H", V_MARGX}, {"Marg V", V_MARGY},
    {"F Lock", V_FLOCK}, {"SqlMes", V_SQLMES},
#ifndef CONFIG_NO_DMR
    {"AMBE", V_AMBE},
#endif
    {"Reset", V_RESET}, {"About", V_ABOUT},
#if defined(PLATFORM_RD55) && !defined(PLATFORM_RM08)   /* RM-08: a tile of its own on the grid */
    /* permanent Bluetooth link (pictures and APRS messages from the app) */
    {"BT", V_BT},
    {"BTprobe", V_BTPROBE},
#endif
};
#ifdef PLATFORM_RM08
/* Bluetooth (sub-menu of Service): the link of the application, the audio
 * link with a phone or a headset */
static const v6item_t catBt[] =
{
    {"BT", V_BT},         {"Mode", V_BTMODE},   {"Search", V_BTSRCH},
    {"Devices", V_BTDEV},  {"Forget", V_BTFORGET},
    {"BT mic", V_BTMIC},  {"BT vol", V_BTVOL},  {"Speaker", V_BTSPK},
};
static uint8_t btDevSel = 0;
#endif

#define NITEMS(a) ((uint8_t) (sizeof(a) / sizeof((a)[0])))

/*
 * Colour of each setting tile, from what it acts on rather than from its
 * category, so that a page is never all one colour: tuning cyan, TX orange
 * shades, RX green shades, memories blue, brightness yellow, battery lime,
 * VHF green and UHF violet as on the VFO screen, each decoder in its mode
 * colour, reset red.
 */
static color_t itemColor(uint8_t id)
{
    switch(id)
    {
        case V_STEP:     return th_rgb(  0, 224, 255);
        case V_POWER:    return th_rgb(255,  80,  60);
        case V_RXCTCS:   return th_rgb( 40, 255, 120);
        case V_RXDCS:    return th_rgb(  0, 230, 190);
        case V_TXCTCS:   return th_rgb(255, 176,   0);
        case V_TXDCS:    return th_rgb(255, 130,  40);
        case V_TXODIR:   return th_rgb(255,  90, 200);
        case V_TXOFFS:   return th_rgb(180, 130, 255);
        case V_WN:       return th_rgb( 90, 190, 255);
        case V_CHLIST:   return th_rgb(170, 255,  60);
        case V_BANKS:    return th_rgb( 80, 130, 255);
        case V_SQL:      return th_rgb( 40, 255, 120);
        case V_KF1S:     return th_rgb(  0, 224, 255);
        case V_KF1L:     return th_rgb( 90, 150, 255);
        case V_KMOS:     return th_rgb(255, 176,   0);
        case V_KMOL:     return th_rgb(255, 120,  40);
        case V_KF2S:     return th_rgb(255,  90, 200);
        case V_KF2L:     return th_rgb(180, 130, 255);
        case V_KP1S:     return th_rgb( 40, 255, 120);
        case V_KP1L:     return th_rgb(  0, 230, 190);
        case V_KP2S:     return th_rgb(255, 225,  40);
        case V_KP2L:     return th_rgb(255,  80,  60);
        case V_GAINRX:   return th_rgb( 40, 255, 120);
        case V_MICG:     return th_rgb(255,  80,  60);
        case V_MICAGC:   return th_rgb(255, 140,  60);
        case V_VOICE:    return th_rgb(255, 176,   0);
        case V_DECGAIN:  return th_rgb(255,  90, 200);
        case V_DACTEST:  return th_rgb(  0, 224, 255);
        case V_POTREG:   return th_rgb(255, 130,  40);
        case V_BLMAX:    return th_rgb(255, 225,  40);
        case V_BLTIME:   return th_rgb(  0, 224, 255);
        case V_BATTXT:   return th_rgb(170, 255,  60);
        case V_UTCOFS:   return th_rgb(205, 215, 230);
        case V_AFSPEC:   return th_rgb(255,  90, 200);
        case V_VFODEC:   return th_rgb(170, 255,  60);
        case V_BOOTNM:   return th_rgb(240, 250, 255);
        case V_HISTO:    return th_rgb(120, 180, 255);
        case V_M_SARSAT: return th_modeColor(DEC_SARSAT);
        case V_M_APRS: case V_APRSRX: return th_modeColor(DEC_APRS);
        case V_M_POCSAG: return th_modeColor(DEC_POCSAG);
        case V_M_SONDE:  return th_modeColor(DEC_SONDE);
        case V_M_SSTV:   return th_modeColor(DEC_SSTV);
        case V_M_ISM:    return th_modeColor(DEC_ISM);
        case V_M_MARINE: return th_modeColor(DEC_MARINE);
        case V_M_ACARS:  return th_modeColor(DEC_ACARS);
        case V_M_HF:     return th_rgb(  0, 255, 255);
        case V_M_SAT:    return th_rgb( 90, 170, 255);
        case V_M_DMR:    return th_rgb(255, 150,  40);
        case V_DMRID:    return th_rgb(255, 176,   0);
        case V_DMRTG:    return th_rgb(  0, 224, 255);
        case V_DMRCC:    return th_rgb( 40, 255, 120);
        case V_DMRTS:    return th_rgb(255,  90, 200);
        case V_DMRCALL:  return th_rgb(180, 130, 255);
        case V_CHMODE:   return th_rgb(255, 150,  40);
        case V_DMRMODE:  return th_rgb(255, 120, 200);
        case V_DMRRXTS:  return th_rgb( 40, 255, 120);
        case V_APRSFM:   return th_rgb(255, 120, 220);
        case V_APRSPOP:  return th_rgb( 90, 190, 255);
        case V_APRSBL:   return th_rgb(255, 225,  40);
        case V_SYSINF:   return th_rgb(150, 210, 255);
        case V_GPS: case V_GPSINF: return th_rgb( 60, 255, 150);
        case V_APTXT:    return th_rgb(255,  64, 200);
        case V_TIME:     return th_rgb(  0, 224, 255);
        case V_FRCALI:   return th_rgb(255, 176,   0);
        case V_DMRCAL:   return th_rgb(255, 150,  40);
        case V_DBMV:     return th_rgb( 60, 255, 150);
        case V_DBMU:     return th_rgb(190, 140, 255);
        case V_BATCAL:   return th_rgb(170, 255,  60);
        case V_FLOCK:    return th_rgb(255,  80,  60);
        case V_SQLMES:   return th_rgb(  0, 230, 190);
        case V_AMBE:     return th_rgb(255, 150,  40);
        case V_MARGX:    return th_rgb(  0, 200, 255);
        case V_MARGY:    return th_rgb(120, 160, 255);
        case V_RESET:    return th_rgb(255,  50,  70);
        case V_APCALL: case V_APSSID: case V_APMSGTO: return th_rgb(255,  64, 200);
        case V_RPTSIG: case V_RPTDIR: return th_rgb(255, 176,   0);
        case V_RPTSEND:  return th_rgb(255,  80,  60);
        case V_APMSG:    return th_rgb(  0, 224, 255);
        case V_RPTBCN:   return th_modeColor(DEC_SARSAT);
        case V_APLAT:  case V_APLON:  return th_rgb( 60, 255, 150);
        case V_APSYM:    return th_rgb(  0, 224, 255);
        case V_APPATH:   return th_rgb(180, 130, 255);
        case V_APDIGI:   return th_rgb(255, 130,  40);
        case V_APKISS:   return th_rgb( 40, 255, 120);
        case V_SSTVTX:   return th_rgb(255,  80,  60);
        case V_SSTVIMG: case V_SSTVVIEW: case V_SSTVRX: case V_SSTVBAND: return th_modeColor(DEC_SSTV);
        case V_APBCN:    return th_rgb(255, 176,   0);
        case V_APLVL:    return th_rgb(255, 130,  40);
        case V_APCAL:    return th_rgb(255,  80,  60);
        case V_TONEHZ:   return th_rgb(255, 176,   0);
        case V_AMGAIN:   return th_rgb(  0, 220, 255);
        case V_PWRL:     return th_rgb(170, 255,  60);
        case V_PWRM:     return th_rgb(255, 176,   0);
        case V_PWRH:     return th_rgb(255,  80,  60);
        case V_APSEND:   return th_rgb(255,  80,  60);
        case V_ABOUT:    return th_rgb(200, 215, 235);
        default:         return th_accent;
    }
}

static const v6cat_t cats[] =
{
    {"Channels", catChannels, NITEMS(catChannels)},
    {"Radio",    catRadio,    NITEMS(catRadio)},
    {"Audio",    catAudio,    NITEMS(catAudio)},
    {"Display",  catDisplay,  NITEMS(catDisplay)},
    {"Modes",    catModes,    NITEMS(catModes)},
    {"Service",  catService,  NITEMS(catService)},
#ifdef PLATFORM_RM08
    {"Bluetooth", catBt,      NITEMS(catBt)},         /* 7th tile of the grid, on its second page */
#endif
    {"APRS",     catAprs,     NITEMS(catAprs)},       /* sub-menu of Modes */
#ifdef PLATFORM_RD55
    {"SSTV",     catSstv,     NITEMS(catSstv)},       /* sub-menu of Modes */
#endif
};
#define NALL     NITEMS(cats)
#define CAT_MODES 4
#ifdef PLATFORM_RM08
#define NCATS    7                 /* categories of the grid: six and Bluetooth */
#define CAT_BT    6
#define CAT_APRS  7
#define CAT_SSTV  8
#else
#define NCATS    6                 /* categories of the grid */
#define CAT_APRS  6
#define CAT_SSTV  7                /* RD-55 only */
#endif
/* colour of a category, the sub-menus in the colour of their mode */
static color_t catColor(uint8_t cat)
{
    return (cat == CAT_APRS) ? th_modeColor(DEC_APRS)
         : (cat == CAT_SSTV) ? th_modeColor(DEC_SSTV) : th_catColor(cat);
}

static const uint32_t powerLevels[3] = {1000, 2500, 5000};

static void itemIcon(uint8_t id, const uint32_t **a, const uint32_t **b)
{
    switch(id)
    {
        case V_STEP:     *a = icon_step_a;     *b = icon_step_b;     break;
        case V_POWER:    *a = icon_power_a;    *b = icon_power_b;    break;
        case V_RXCTCS:   *a = icon_rxctcs_a;   *b = icon_rxctcs_b;   break;
        case V_RXDCS:    *a = icon_rxdcs_a;    *b = icon_rxdcs_b;    break;
        case V_TXCTCS:   *a = icon_txctcs_a;   *b = icon_txctcs_b;   break;
        case V_TXDCS:    *a = icon_txdcs_a;    *b = icon_txdcs_b;    break;
        case V_TXODIR:   *a = icon_txodir_a;   *b = icon_txodir_b;   break;
        case V_TXOFFS:   *a = icon_txoffs_a;   *b = icon_txoffs_b;   break;
        case V_WN:       *a = icon_wn_a;       *b = icon_wn_b;       break;
        case V_CHLIST:   *a = icon_chlist_a;   *b = icon_chlist_b;   break;
        case V_HISTO:    *a = icon_chlist_a;   *b = icon_chlist_b;   break;
        case V_BANKS:    *a = icon_banks_a;    *b = icon_banks_b;    break;
        case V_SQL:      *a = icon_sql_a;      *b = icon_sql_b;      break;
        case V_KF1S: case V_KF1L: case V_KMOS:
        case V_KMOL: case V_KF2S: case V_KF2L:
        case V_KP1S: case V_KP1L: case V_KP2S: case V_KP2L:
                         *a = icon_sidekey_a;  *b = icon_sidekey_b;  break;
        case V_GAINRX:   *a = icon_gainrx_a;   *b = icon_gainrx_b;   break;
        case V_MICG:     *a = icon_mic_a;      *b = icon_mic_b;      break;
        case V_MICAGC:   *a = icon_mic_a;      *b = icon_mic_b;      break;
        case V_VOICE:    *a = icon_voice_a;    *b = icon_voice_b;    break;
        case V_DACTEST:  *a = icon_dactest_a;  *b = icon_dactest_b;  break;
        case V_POTREG:   *a = icon_potreg_a;   *b = icon_potreg_b;   break;
        case V_DECGAIN:  *a = icon_gaindec_a;  *b = icon_gaindec_b;  break;
        case V_BLMAX:    *a = icon_blmax_a;    *b = icon_blmax_b;    break;
        case V_BLTIME:   *a = icon_bltime_a;   *b = icon_bltime_b;   break;
        case V_BATTXT:   *a = icon_battxt_a;   *b = icon_battxt_b;   break;
        case V_UTCOFS:   *a = icon_time_a;     *b = icon_time_b;     break;
        case V_AFSPEC:   *a = icon_afspec_a;   *b = icon_afspec_b;   break;
        case V_BOOTNM:   *a = icon_bootnm_a;   *b = icon_bootnm_b;   break;
        case V_M_SARSAT: *a = icon_sarsat_a;   *b = icon_sarsat_b;   break;
        case V_M_APRS: case V_APRSRX: *a = icon_aprs_a; *b = icon_aprs_b; break;
        case V_APRSFM:   *a = icon_aprs_a;     *b = icon_aprs_b;     break;
        case V_APRSPOP:  *a = icon_bltime_a;   *b = icon_bltime_b;   break;
        case V_APRSBL:   *a = icon_bltime_a;   *b = icon_bltime_b;   break;
        case V_M_POCSAG: *a = icon_pocsag_a;   *b = icon_pocsag_b;   break;
        case V_M_SONDE:  *a = icon_sonde_a;    *b = icon_sonde_b;    break;
        case V_M_SSTV:   *a = icon_sstv_a;     *b = icon_sstv_b;     break;
        case V_M_ISM:    *a = icon_ism_a;      *b = icon_ism_b;      break;
        case V_M_MARINE: *a = icon_radio_a;    *b = icon_radio_b;    break;
        case V_M_ACARS:  *a = icon_acars_a;    *b = icon_acars_b;    break;
        case V_M_HF:     *a = icon_afspec_a;   *b = icon_afspec_b;   break;
        case V_M_SAT:    *a = icon_satellites_a; *b = icon_satellites_b; break;
        case V_M_DMR:    *a = icon_mic_a;      *b = icon_mic_b;      break;
        case V_DMRID:    *a = icon_sysinf_a;   *b = icon_sysinf_b;   break;
        case V_DMRTG:    *a = icon_banks_a;    *b = icon_banks_b;    break;
        case V_DMRCC:    *a = icon_rxdcs_a;    *b = icon_rxdcs_b;    break;
        case V_DMRTS:    *a = icon_bltime_a;   *b = icon_bltime_b;   break;
        case V_DMRCALL:  *a = icon_voice_a;    *b = icon_voice_b;    break;
        case V_CHMODE:   *a = icon_voice_a;    *b = icon_voice_b;    break;
        case V_DMRMODE:  *a = icon_banks_a;    *b = icon_banks_b;    break;
        case V_DMRRXTS:  *a = icon_rxctcs_a;   *b = icon_rxctcs_b;   break;
        case V_SYSINF:   *a = icon_sysinf_a;   *b = icon_sysinf_b;   break;
        case V_GPS: case V_GPSINF: *a = icon_step_a; *b = icon_step_b; break;
        case V_APTXT:    *a = icon_sysinf_a;   *b = icon_sysinf_b;   break;
        case V_TIME:     *a = icon_time_a;     *b = icon_time_b;     break;
        case V_RESET:    *a = icon_reset_a;    *b = icon_reset_b;    break;
        case V_FRCALI:   *a = icon_frcali_a;   *b = icon_frcali_b;   break;
        case V_DMRCAL:   *a = icon_frcali_a;   *b = icon_frcali_b;   break;
        case V_DBMV: case V_DBMU: *a = icon_dbmcal_a; *b = icon_dbmcal_b; break;
        case V_BATCAL:   *a = icon_batcal_a;   *b = icon_batcal_b;   break;
        case V_FLOCK:    *a = icon_flock_a;    *b = icon_flock_b;    break;
        case V_SQLMES:   *a = icon_sqlmes_a;   *b = icon_sqlmes_b;   break;
        case V_AMBE:     *a = icon_mic_a;      *b = icon_mic_b;      break;
        case V_APCALL: case V_APSSID: case V_APMSGTO: *a = icon_sysinf_a; *b = icon_sysinf_b; break;
        case V_RPTSIG:   *a = icon_mic_a;      *b = icon_mic_b;      break;
        case V_RPTDIR:   *a = icon_frcali_a;   *b = icon_frcali_b;   break;
        case V_RPTSEND: case V_RPTBCN: *a = icon_power_a; *b = icon_power_b; break;
        case V_APMSG:    *a = icon_voice_a;    *b = icon_voice_b;    break;
        case V_APLAT:  case V_APLON:  *a = icon_step_a;   *b = icon_step_b;   break;
        case V_APSYM:    *a = icon_banks_a;    *b = icon_banks_b;    break;
        case V_APPATH:   *a = icon_rxdcs_a;    *b = icon_rxdcs_b;    break;
        case V_APDIGI:   *a = icon_banks_a;    *b = icon_banks_b;    break;
        case V_APKISS:   *a = icon_sysinf_a;   *b = icon_sysinf_b;   break;
        case V_APBCN:    *a = icon_bltime_a;   *b = icon_bltime_b;   break;
        case V_APLVL:    *a = icon_mic_a;      *b = icon_mic_b;      break;
        case V_APCAL:    *a = icon_frcali_a;   *b = icon_frcali_b;   break;
        case V_TONEHZ:   *a = icon_rxctcs_a;   *b = icon_rxctcs_b;   break;
        case V_AMGAIN:   *a = icon_gainrx_a;   *b = icon_gainrx_b;   break;
        case V_PWRL: case V_PWRM: case V_PWRH: *a = icon_power_a; *b = icon_power_b; break;
        case V_APSEND:   *a = icon_power_a;    *b = icon_power_b;    break;
        case V_SSTVTX: case V_SSTVIMG: case V_SSTVVIEW: case V_SSTVRX: case V_SSTVBAND:
            *a = icon_sstv_a; *b = icon_sstv_b; break;
        case V_MARGX: case V_MARGY: *a = icon_display_a; *b = icon_display_b; break;
        default:         *a = icon_about_a;    *b = icon_about_b;    break;
    }
}

static bool isAction(uint8_t id)
{
    switch(id)
    {
        case V_GPSINF: case V_APTXT:
        case V_CHLIST: case V_BANKS: case V_SYSINF: case V_TIME:
        case V_RESET: case V_ABOUT: case V_POTREG: case V_SQLMES: case V_BOOTNM:
        case V_AMBE: case V_APCALL: case V_APSEND:
        case V_APMSGTO: case V_RPTSEND: case V_RPTBCN: case V_APMSG:
        case V_CHSAVE: case V_CHDEL: case V_CHAPRS: case V_SSTVIMG: case V_SSTVVIEW: case V_SSTVRX:
        case V_M_SARSAT: case V_M_APRS: case V_M_POCSAG: case V_APRSRX: case V_M_MARINE: case V_M_ACARS:
        case V_M_SONDE: case V_M_SSTV: case V_M_ISM: case V_M_DMR: case V_HISTO: case V_M_HF:
        case V_M_SAT: case V_M_BT: case V_BTSRCH: case V_BTFORGET: case V_BTDEV:
            return true;
        default:
            return false;
    }
}

/* Items applied while the value is changed (EXIT restores the original) */
static bool isLive(uint8_t id)
{
    return (id == V_BLMAX) || (id == V_GAINRX) || (id == V_DACTEST) ||
           (id == V_DECGAIN) || (id == V_SQL) || (id == V_FRCALI) || (id == V_DMRCAL) ||
           (id == V_DBMV) || (id == V_DBMU) || (id == V_BATCAL) ||
           (id == V_MARGX) || (id == V_MARGY) || (id == V_APCAL) ||
           isPwrItem(id);
}

static int32_t offsetNow(void)
{
    int64_t d = (int64_t) state.channel.tx_frequency - (int64_t) state.channel.rx_frequency;
    return (int32_t) ((d < 0) ? -d : d);
}

/* A codeplug DMR channel has its own colour code and timeslot (threads.c
 * dmrResolve): opened from it, the menu edits them, like Power or W/N. The
 * VFO and the TG / call type use the DMR settings. */
static bool chanDmr(void)
{
    return !vfoMode() && (state.channel.mode == OPMODE_DMR);
}

#ifdef PLATFORM_RD55
/* speeds of the Bluetooth probe, 0 = off */
static const uint32_t btBauds[6] = { 0, 9600, 19200, 38400, 57600, 115200 };
static uint8_t sstvSel = 0;         /* SSTV mode last chosen, until power-off */
static bool      sstvView      = false;     /* SstvView: the picture alone, until EXIT */
static long long sstvImgArmed  = -100000;   /* first MENU on SstvImg */
static bool      sstvImgDone   = false;     /* a write was tried since */
static int8_t    sstvImgResult = 0;
#endif

static int32_t itemGet(uint8_t id)
{
    const fmInfo_t *fm = &state.channel.fm;
    switch(id)
    {
        case V_KF1S: case V_KF1L: case V_KMOS:
        case V_KMOL: case V_KF2S: case V_KF2L:
        case V_KP1S: case V_KP1L: case V_KP2S: case V_KP2L:
            return ui_keyFn((uint8_t) (id - V_KF1S));
        case V_STEP:   return v6_stepIdx(&state);   /* 26-30 MHz: their own */
        case V_POWER:  return (state.channel.power >= 4000) ? 2 :
                              (state.channel.power >= 2000) ? 1 : 0;
        case V_RXCTCS: return (fm->rxToneEn && !fm->rxDcs) ? fm->rxTone + 1 : 0;
        case V_RXDCS:  return fm->rxDcs;
        case V_TXCTCS: return (fm->txToneEn && !fm->txDcs) ? fm->txTone + 1 : 0;
        case V_TXDCS:  return fm->txDcs;
        case V_TXODIR:
            if(vfoMode()) return state.settings.vfo_shift;
            if(state.channel.tx_frequency > state.channel.rx_frequency) return 1;
            if(state.channel.tx_frequency < state.channel.rx_frequency) return 2;
            return 0;
        case V_TXOFFS: return vfoMode() ? (int32_t) state.settings.vfo_offset : offsetNow();
#ifdef PLATFORM_RD55              /* DISC and AM live in the Mode setting */
        case V_WN:     return (state.channel.bandwidth == BW_12_5) ? 1 : 0;
#else
        case V_WN:     return ((state.channel.bandwidth == BW_12_5) ? 1 : 0) +
                              ((state.channel.discri && (state.channel.mode == OPMODE_FM)) ? 2 : 0);
#endif
        case V_SQL:    return state.settings.sqlLevel;
        case V_GAINRX: return 15 - ((state.settings.audio_atten > 15) ? 15 : state.settings.audio_atten);
        case V_MICG:   return state.settings.mic_gain;
#ifdef PLATFORM_RM08
        case V_MICAGC: return rm08_micAgc(&state.settings) ? 1 : 0;
        case V_BTMODE: return rm08_btMode(&state.settings);
        case V_BTMIC:  return rm08_btMic(&state.settings);
        case V_BTVOL:  return rm08_btVol(&state.settings);
        case V_BTSPK:  return rm08_btSpk(&state.settings) ? 1 : 0;
        case V_BTDEV:  return (btDevSel < rm08bt_devCount()) ? btDevSel : 0;
#endif
        case V_VOICE:  return state.settings.vpLevel;
        case V_DACTEST:return state.settings.dac_test;
        case V_BLMAX:  return state.settings.brightness;
        case V_BLTIME: return state.settings.display_timer;
        case V_BATTXT: return state.settings.showBatteryIcon ? 1 : 0;
        case V_UTCOFS: return state.settings.utc_timezone;
        case V_AFSPEC: return state.settings.afspec_off ? 0 : 1;
        case V_VFODEC:
        {
            /* the list reads OFF, A x 7, B x 7; the stored value keeps SARSAT
             * at 13 on A, 14 on B */
            uint8_t d = state.settings.vfo_dec;
            if((d < 1) || (d > 14)) return 0;
            if(d >= 13) return (d == 13) ? 7 : 14;
            return (d <= 6) ? d : d + 1;
        }
        case V_DECGAIN:return state.settings.sarsat_gain;
        case V_FRCALI: return state.settings.freq_cal;
        case V_DMRCAL: return state.settings.dmr_txcal;
#ifdef PLATFORM_RM08
        case V_DBMV:   return rm08_rssiCal(&state.settings,
                                            rm08_rssiBand(state.channel.rx_frequency));
#else
        case V_DBMV:   return state.settings.rssi_cal_vhf;
#endif
        case V_DBMU:   return state.settings.rssi_cal_uhf;
        case V_BATCAL: return state.settings.bat_cal;
        case V_FLOCK:  return state.settings.tx_lock;
        case V_APRSFM: return state.settings.aprs_fm_off ? 0 : 1;
        case V_GPS:    return state.settings.gps_enabled ? 1 : 0;
        case V_APRSPOP:return (state.settings.aprs_popup < APRS_POP_N) ? state.settings.aprs_popup : 0;
        case V_APRSBL: return state.settings.aprs_bl ? 1 : 0;
        case V_DMRID:  return (int32_t) dmr_cfgId(&state.settings);
        case V_DMRTG:  return (int32_t) dmr_cfgTg(&state.settings);
        case V_DMRCC:  return chanDmr() ? state.channel.dmr.txColorCode
                                        : dmr_cfgCc(&state.settings);
        case V_DMRTS:  return chanDmr() ? ((state.channel.dmr.dmr_timeslot == 2) ? 1 : 0)
                                        : dmr_cfgTs(&state.settings) - 1;
        case V_DMRCALL:return state.settings.dmr_call ? 1 : 0;
#ifdef PLATFORM_RD55
        case V_CHMODE: return state.channel.am ? 2
                            : (state.channel.discri ? 1 : 0);
#else
        case V_CHMODE: return (state.channel.mode == OPMODE_DMR) ? 1 : 0;
#endif
        case V_DMRMODE:return chanDmr() ? dmr_chanMode(&state.channel) : dmr_cfgMode(&state.settings);
        case V_DMRRXTS:
            if(chanDmr())
            {
                uint8_t r = state.channel.dmr.rxSlot ? state.channel.dmr.rxSlot
                                                     : state.channel.dmr.dmr_timeslot;
                return (r == 2) ? 1 : 0;
            }
            return dmr_cfgRxTs(&state.settings) - 1;
        case V_MARGX:  return state.settings.scr_mx;
        case V_MARGY:  return state.settings.scr_my;
        case V_APSSID: return aprs_cfgSsid(&state.settings);
        case V_RPTSIG: return aprsmsg_sig();
        case V_RPTDIR: return aprsmsg_dir();
        case V_APDIGI: return (((state.settings.aprs_cfg >> 6) & 0x03) < APRS_DIGI_COUNT)
                              ? ((state.settings.aprs_cfg >> 6) & 0x03) : 0;
        case V_APKISS: return state.aprs_kiss ? 1 : 0;
#ifdef PLATFORM_RD55
        case V_SSTVTX: return sstvSel;
        case V_BT:     return state.settings.bt_enabled ? 1 : 0;
#ifdef PLATFORM_RM08
        case V_APRSVFO: return (state.settings.aprs_vfo <= 3) ? state.settings.aprs_vfo : 0;
        case V_DUALW:   return state.settings.dw_off ? 0 : 1;
        case V_SCAN:    { extern bool ui_scanOn(uint8_t *vfo); return ui_scanOn(NULL) ? 1 : 0; }
        case V_DECBIP:  return state.settings.dec_beep ? 1 : 0;
        case V_DECPOP:  return (state.settings.dec_pop <= 2) ? state.settings.dec_pop : 0;
#endif
        case V_SSTVBAND: return state.settings.sstv_noband ? 0 : 1;
        case V_BTPROBE:
        {
            uint32_t b = rd55bt_probeBaud();
            for(uint8_t i = 1; i < 6; i++) if(btBauds[i] == b) return i;
            return 0;
        }
#endif
        case V_TONEHZ: return state.settings.tone_trim;
        case V_AMGAIN: return am_boost(&state.settings);
        case V_PWRL: case V_PWRM: case V_PWRH:
#ifdef PLATFORM_RM08
            if(pwrLowTx()) return ui_lowTrim[id - V_PWRL];
#endif
            return state.settings.pwr_trim[pwrSlot(id)];
        case V_APLAT: case V_APLON:
        {
            int32_t la, lo;
            aprs_cfgPos(&state.settings, &la, &lo);
            return (id == V_APLAT) ? la : lo;
        }
        case V_APSYM:  return ((state.settings.aprs_cfg & 0x0F) < APRS_SYM_N)
                              ? (state.settings.aprs_cfg & 0x0F) : 0;
        case V_APPATH: return (state.settings.aprs_cfg >> 4) & 0x03;
        case V_APBCN:  return (state.settings.aprs_beacon < APRS_BCN_COUNT) ? state.settings.aprs_beacon : 0;
        case V_APLVL: case V_APCAL:
                       return ((state.settings.aprs_lvl >= 1) && (state.settings.aprs_lvl <= 15))
                              ? state.settings.aprs_lvl : APRS_LVL_DEF;
        default:       return 0;
    }
}

static void itemSet(uint8_t id, int32_t v, bool *sync_rtx)
{
    fmInfo_t *fm = &state.channel.fm;
    /* a codeplug DMR channel keeps its colour code, slot and contact where
     * the FM tones would go */
    bool tone = (id == V_RXCTCS) || (id == V_RXDCS) || (id == V_TXCTCS) || (id == V_TXDCS);
    if(tone && !vfoMode() && (state.channel.mode == OPMODE_DMR)) return;
    switch(id)
    {
        case V_KF1S: case V_KF1L: case V_KMOS:
        case V_KMOL: case V_KF2S: case V_KF2L:
        case V_KP1S: case V_KP1L: case V_KP2S: case V_KP2L:
            ui_setKeyFn((uint8_t) (id - V_KF1S), (uint8_t) v);
            break;
        case V_STEP:
#ifdef PLATFORM_RM08
            /* 26-30 MHz: their own step, the VFO one left as it is */
            if(cbBand(state.channel.rx_frequency))
            {
                rm08_cbStepSet(&state.settings, (uint8_t) v);
                break;
            }
#endif
            state.step_index        = (uint8_t) v;
            state.settings.vfo_step = (uint8_t) v;
            break;
        case V_POWER:
            state.channel.power = powerLevels[v];
            *sync_rtx = true;
            break;
        case V_RXCTCS:
            if(v == 0) fm->rxToneEn = 0;
            else { fm->rxToneEn = 1; fm->rxTone = (uint8_t) (v - 1); fm->rxDcs = 0; }
            *sync_rtx = true;
            break;
        case V_RXDCS:
            fm->rxDcs = (uint8_t) v;
            if(v != 0) fm->rxToneEn = 0;
            *sync_rtx = true;
            break;
        case V_TXCTCS:
            if(v == 0) fm->txToneEn = 0;
            else { fm->txToneEn = 1; fm->txTone = (uint8_t) (v - 1); fm->txDcs = 0; }
            *sync_rtx = true;
            break;
        case V_TXDCS:
            fm->txDcs = (uint8_t) v;
            if(v != 0) fm->txToneEn = 0;
            *sync_rtx = true;
            break;
        case V_TXODIR:
            if(vfoMode())
            {
                state.settings.vfo_shift = (uint8_t) v;
                v6_updateVfoTx();
            }
            else
            {
                int32_t off = offsetNow();
                if(off == 0) off = (int32_t) state.settings.vfo_offset;
                int64_t tx = state.channel.rx_frequency;
                if(v == 1) tx += off;
                if(v == 2) tx -= off;
                if((tx > 0) && _ui_freqValid((freq_t) tx))
                    state.channel.tx_frequency = (freq_t) tx;
            }
            *sync_rtx = true;
            break;
        case V_TXOFFS:
            if(vfoMode())
            {
                state.settings.vfo_offset = (uint32_t) v;
                v6_updateVfoTx();
            }
            else
            {
                bool minus = state.channel.tx_frequency < state.channel.rx_frequency;
                int64_t tx = (int64_t) state.channel.rx_frequency + (minus ? -v : v);
                if((tx > 0) && _ui_freqValid((freq_t) tx))
                    state.channel.tx_frequency = (freq_t) tx;
            }
            *sync_rtx = true;
            break;
        case V_WN:
            state.channel.bandwidth = (v & 1) ? BW_12_5 : BW_25;
#ifndef PLATFORM_RD55            /* on the RD-55 DISC and AM live in Mode */
            if(state.channel.mode == OPMODE_FM)      /* DISC: FM only */
                state.channel.discri = (v & 2) ? 1 : 0;
#endif
            *sync_rtx = true;
            break;
        case V_SQL:
            state.settings.sqlLevel = (uint8_t) v;
            *sync_rtx = true;
            break;
        case V_GAINRX:
            state.settings.audio_atten = (uint8_t) (15 - v);
            *sync_rtx = true;
            break;
        case V_MICG:
            state.settings.mic_gain = (int8_t) v;
            *sync_rtx = true;
            break;
#ifdef PLATFORM_RM08
        case V_MICAGC:
        {
            /* "Mic" kept inside the range of the new state */
            void radio_rm08MicRange(bool agc, int8_t *mlo, int8_t *mhi);
            int8_t mlo, mhi;
            rm08_micAgcSet(&state.settings, v != 0);
            radio_rm08MicRange(v != 0, &mlo, &mhi);
            if(state.settings.mic_gain < mlo) state.settings.mic_gain = mlo;
            if(state.settings.mic_gain > mhi) state.settings.mic_gain = mhi;
            *sync_rtx = true;
            break;
        }
#endif
        case V_VOICE:
            state.settings.vpLevel = (uint8_t) v;
            break;
        case V_DACTEST:
            state.settings.dac_test = (uint8_t) v;
            break;
        case V_BLMAX:
            state.settings.brightness = (uint8_t) v;
            display_setBacklightLevel(state.settings.brightness);
            break;
        case V_BLTIME:
            state.settings.display_timer = (uint8_t) v;
            break;
        case V_BATTXT:
            state.settings.showBatteryIcon = (v != 0);
            break;
        case V_UTCOFS:
            state.settings.utc_timezone = (int8_t) v;
            break;
        case V_VFODEC:
            if((v < 1) || (v > 14)) state.settings.vfo_dec = 0;
            else if(v == 7)         state.settings.vfo_dec = 13;
            else if(v == 14)        state.settings.vfo_dec = 14;
            else                    state.settings.vfo_dec = (uint8_t) ((v <= 6) ? v : v - 1);
            break;
        case V_AFSPEC:
            state.settings.afspec_off = v ? 0 : 1;
            *sync_rtx = true;
            break;
        case V_DECGAIN:
            state.settings.sarsat_gain = (uint8_t) v;
            *sync_rtx = true;
            break;
        case V_FRCALI:
            state.settings.freq_cal = (int16_t) v;
            *sync_rtx = true;
            break;
        case V_DMRCAL:
            state.settings.dmr_txcal = (int8_t) v;
            *sync_rtx = true;
            break;
        case V_DBMV:
#ifdef PLATFORM_RM08
            rm08_rssiCalSet(&state.settings, rm08_rssiBand(state.channel.rx_frequency), (int8_t) v);
#else
            state.settings.rssi_cal_vhf = (int8_t) v;
#endif
            *sync_rtx = true;
            break;
        case V_DBMU:
            state.settings.rssi_cal_uhf = (int8_t) v;
            *sync_rtx = true;
            break;
        case V_BATCAL:
        {
            /* shift the filtered reading at once, the next samples follow */
            int16_t d = (int16_t) ((v - state.settings.bat_cal) * 10);
            state.settings.bat_cal = (int8_t) v;
            state.v_bat = (uint16_t) ((int32_t) state.v_bat + d);
            break;
        }
        case V_DMRID:
            dmr_put24(state.settings.dmr_id, (uint32_t) v);
            break;
        case V_DMRTG:
            dmr_put24(state.settings.dmr_tg, (uint32_t) ((v < 1) ? 9 : v));
            *sync_rtx = true;
            break;
        case V_DMRCC:
            if(chanDmr())
            {
                /* this channel only, until it is reloaded */
                state.channel.dmr.rxColorCode = (uint8_t) (v & 0x0F);
                state.channel.dmr.txColorCode = (uint8_t) (v & 0x0F);
            }
            else
            {
                state.settings.dmr_cc = (uint8_t) ((v & 0x0F) + 1);
#ifndef CONFIG_NO_DMR
                dmrrx_setCc((uint8_t) v);
#endif
            }
            *sync_rtx = true;
            break;
        case V_DMRTS:
            if(chanDmr()) state.channel.dmr.dmr_timeslot = (uint8_t) (v ? 2 : 1);
            else          state.settings.dmr_ts = (uint8_t) (v ? 1 : 0);
            *sync_rtx = true;
            break;
        case V_DMRCALL:
            state.settings.dmr_call = (uint8_t) (v ? 1 : 0);
            *sync_rtx = true;
            break;
        case V_DMRMODE:
            /* a codeplug channel: this channel until reloaded, else the
             * VFO / channels without their own setting */
            if(chanDmr()) state.channel.dmr.mode = (uint8_t) ((v & 0x03) + 1);
            else          state.settings.dmr_mode = (uint8_t) (v & 0x03);
            *sync_rtx = true;
            break;
        case V_DMRRXTS:
            if(chanDmr()) state.channel.dmr.rxSlot = (uint8_t) (v ? 2 : 1);
            else          state.settings.dmr_rxts = (uint8_t) (v ? 1 : 0);
            *sync_rtx = true;
            break;
        case V_CHMODE:
#ifdef PLATFORM_RD55
            /* the mode picks the reception: FM voice, flat discriminator
             * audio (DISC), or the AM detector (air band, RX only) */
            if(state.channel.mode != OPMODE_FM)
                break;
            state.channel.discri = (v == 1) ? 1 : 0;
            state.channel.am     = (v == 2) ? 1 : 0;
            *sync_rtx = true;
            break;
#else
            /* FM or DMR on the same frequencies. The VFO keeps its FM tones
             * (its DMR setup is the DMR menu one); a codeplug channel gets
             * the DMR menu colour code and slot, no contact (DMR menu TG). */
            if((state.channel.mode != OPMODE_FM) && (state.channel.mode != OPMODE_DMR))
                break;
            if(v && (state.channel.mode != OPMODE_DMR))
            {
                state.channel.mode = OPMODE_DMR;
                if(!vfoMode())
                {
                    state.channel.dmr.rxColorCode   = dmr_cfgCc(&state.settings);
                    state.channel.dmr.txColorCode   = dmr_cfgCc(&state.settings);
                    state.channel.dmr.dmr_timeslot  = dmr_cfgTs(&state.settings);
                    state.channel.dmr.contact_index = 0;
                    state.channel.dmr.dcdm          = 0;
                    state.channel.dmr.mode          = 0;
                    state.channel.dmr.rxSlot        = 0;
                }
            }
            else if(!v && (state.channel.mode == OPMODE_DMR))
            {
                state.channel.mode = OPMODE_FM;
                if(!vfoMode()) memset(&state.channel.fm, 0, sizeof(state.channel.fm));
            }
            *sync_rtx = true;
            break;
#endif
        case V_FLOCK:
            state.settings.tx_lock = (uint8_t) v;
            *sync_rtx = true;
            break;
        case V_APRSFM:
            state.settings.aprs_fm_off = v ? 0 : 1;
            *sync_rtx = true;
            break;
        case V_GPS:
            state.settings.gps_enabled = (v != 0);
            break;
        case V_APRSPOP:
            state.settings.aprs_popup = (uint8_t) v;
            break;
        case V_APRSBL:
            state.settings.aprs_bl = v ? 1 : 0;
            break;
        case V_MARGX:
            state.settings.scr_mx = (uint8_t) v;
            break;
        case V_MARGY:
            state.settings.scr_my = (uint8_t) v;
            break;
        case V_APSSID:
            aprs_cfgSetSsid(&state.settings, (uint8_t) v);
            break;
        case V_RPTSIG:
            aprsmsg_setSig((uint8_t) v);
            break;
        case V_RPTDIR:
            aprsmsg_setDir((uint16_t) v);
            break;
        case V_PWRL: case V_PWRM: case V_PWRH:
#ifdef PLATFORM_RM08
            if(pwrLowTx())
            {
                ui_lowTrim[id - V_PWRL] = (int8_t) v;   /* the VHF trims stay as they are */
                *sync_rtx = true;
                break;
            }
#endif
            state.settings.pwr_trim[pwrSlot(id)] = (int8_t) v;
            *sync_rtx = true;
            break;
        case V_AMGAIN:
            am_boostSet(&state.settings, (uint8_t) v);
            *sync_rtx = true;
            break;
        case V_TONEHZ:
            state.settings.tone_trim = (int8_t) v;
            *sync_rtx = true;
            break;
        case V_APDIGI:
            state.settings.aprs_cfg = (uint8_t) ((state.settings.aprs_cfg & 0x3F) | ((v & 0x03) << 6));
            *sync_rtx = true;
            break;
#ifdef PLATFORM_RD55
        case V_BTPROBE:
            rd55bt_probe(btBauds[(v >= 0 && v < 6) ? v : 0]);
            break;
        case V_BT:
            state.settings.bt_enabled = (v != 0) ? 1 : 0;
            break;
#ifdef PLATFORM_RM08
        case V_APRSVFO:
            state.settings.aprs_vfo = ((v >= 0) && (v <= 3)) ? (uint8_t) v : 0;
            *sync_rtx = true;
            break;
        case V_DUALW:
            state.settings.dw_off = v ? 0 : 1;
            *sync_rtx = true;
            break;
        case V_DECBIP:
            state.settings.dec_beep = v ? 1 : 0;
            break;
        case V_DECPOP:
            state.settings.dec_pop = (v <= 2) ? (uint8_t) v : 0;
            break;
        case V_SCAN:
        {
            extern bool ui_scanStart(uint8_t vfo);
            extern void ui_scanStop(void);
            if(v) (void) ui_scanStart((uint8_t) (state.settings.vfo_sel & 1u));
            else  ui_scanStop();
            break;
        }
        case V_BTMODE: state.settings.dmr_cc   = (uint8_t) (((v >= 0) && (v <= 2)) ? v : 0); break;
        case V_BTSPK:  state.settings.dmr_tg[0] = v ? 1 : 0; break;
        case V_BTMIC:  state.settings.dmr_ts   = (uint8_t) (((v >= 0) && (v <= 5)) ? v + 1 : 0); break;
        case V_BTVOL:  state.settings.dmr_mode = (uint8_t) (((v >= 0) && (v <= 4)) ? v + 1 : 0); break;
        case V_BTDEV:
            /* validated: this headset is the one to connect */
            btDevSel = (uint8_t) ((v >= 0) ? v : 0);
            rm08bt_connect(btDevSel);
            break;
#endif
        case V_SSTVBAND:
            state.settings.sstv_noband = (v != 0) ? 0 : 1;
            break;
#endif
#ifdef PLATFORM_RD55
        case V_SSTVTX:
            /* confirming the mode sends the picture, on the frequency in use */
            sstvSel = (uint8_t) v;
            if(state.channel.mode == OPMODE_FM) sstvsend_request(sstvSel);
            break;
#endif
        case V_APKISS:
            state.aprs_kiss = (v != 0);
            *sync_rtx = true;
            break;
        case V_APLAT: case V_APLON:
        {
            int32_t la, lo;
            aprs_cfgPos(&state.settings, &la, &lo);
            if(id == V_APLAT) la = v; else lo = v;
            aprs_cfgSetPos(&state.settings, la, lo);
            break;
        }
        case V_APSYM:
            state.settings.aprs_cfg = (uint8_t) ((state.settings.aprs_cfg & 0xF0) | (v & 0x0F));
            break;
        case V_APPATH:
            state.settings.aprs_cfg = (uint8_t) ((state.settings.aprs_cfg & 0xCF) | ((v & 0x03) << 4));
            break;
        case V_APBCN:
            state.settings.aprs_beacon = (uint8_t) v;
            *sync_rtx = true;
            break;
        case V_APLVL: case V_APCAL:
            state.settings.aprs_lvl = (uint8_t) v;
            *sync_rtx = true;
            break;
        default:
            break;
    }
}

static void itemRange(uint8_t id, int32_t *lo, int32_t *hi, int32_t *step, bool *wrap)
{
    *step = 1; *wrap = true; *lo = 0;
    switch(id)
    {
        case V_STEP:   *hi = (int32_t) n_freq_steps - 1; break;
        case V_POWER:  *hi = 2; break;
        case V_RXCTCS: case V_TXCTCS: *hi = CTCSS_FREQ_NUM; break;
        case V_RXDCS:  case V_TXDCS:  *hi = DCS_SEL_MAX; break;
        case V_TXODIR: *hi = 2; break;
        case V_TXOFFS: *hi = 99990000; *step = (int32_t) freq_steps[state.step_index];
                       *wrap = false; break;
#ifdef PLATFORM_RD55
        case V_WN:     *hi = 1; break;    /* width only: DISC, AM in Mode */
#else
        case V_WN:     *hi = (state.channel.mode == OPMODE_FM) ? 3 : 1; break;   /* DISC: FM only */
#endif
        case V_SQL:    *hi = 9; *wrap = false; break;   /* v6 range */
        case V_KF1S: case V_KF1L: case V_KMOS:
        case V_KMOL: case V_KF2S: case V_KF2L:
        case V_KP1S: case V_KP1L: case V_KP2S: case V_KP2L:
                       *hi = KF_COUNT - 1; break;
        case V_GAINRX: *hi = 15; *wrap = false; break;
#if defined(PLATFORM_RM08)
        /* BK4829 register 0x7D, half a dB a count: 0 dB 9.5 dB under the
         * factory value (4 of 31 on the user's radio), AGC off; the range is
         * the room of the register around it (radio_RM08.c, -2 to +13 dB) */
        case V_MICG:
        {
            void radio_rm08MicRange(bool agc, int8_t *mlo, int8_t *mhi);
            int8_t mlo, mhi;
            radio_rm08MicRange(rm08_micAgc(&state.settings), &mlo, &mhi);
            *lo = mlo; *hi = mhi; *step = 1; *wrap = false;
            break;
        }
        case V_MICAGC: *hi = 1; break;
#elif defined(PLATFORM_RD55)
        /* FD6818 register 0x7D: 0.5 dB steps around the factory value (27 of 31) */
        case V_MICG:   *lo = -13; *hi = 2; *step = 1; *wrap = false; break;
#else
        case V_MICG:   *lo = -9; *hi = 39; *step = 3; *wrap = false; break;   /* +36 dB absolute, register max */
#endif
        case V_VOICE:  *hi = vpHigh; break;
        case V_DACTEST:*hi = 0xFF; break;
        case V_BLMAX:  *lo = 5; *hi = 100; *step = 5; *wrap = false; break;
        case V_BLTIME: *hi = TIMER_1H; break;
        case V_BATTXT: *hi = 1; break;
        case V_UTCOFS: *lo = -24; *hi = 28; *step = 1; *wrap = false; break;   /* -12 h .. +14 h */
        case V_AFSPEC: *hi = 1; break;
        case V_VFODEC: *hi = 14; break;     /* OFF, A x 7, B x 7 */
        case V_DECGAIN:*hi = 15; *wrap = false; break;
        case V_FRCALI: *lo = -200; *hi = 200; *wrap = false; break;    /* +-20.0 ppm */
        case V_DMRCAL: *lo = -100; *hi = 100; *wrap = false; break;    /* ~+-2 kHz */
        case V_DBMV: case V_DBMU: *lo = -40; *hi = 40; *wrap = false; break;
        case V_BATCAL: *lo = -100; *hi = 100; *wrap = false; break;   /* +-1.00 V */
        case V_FLOCK:  *hi = 1; break;
        case V_APRSFM: *hi = 1; break;
        case V_GPS:    *hi = 1; break;
        case V_APRSPOP:*hi = APRS_POP_N - 1; break;
        case V_APRSBL: *hi = 1; break;
        case V_DMRID:  *hi = DMR_ID_MAX; *wrap = false; break;
        case V_DMRTG:  *lo = 1; *hi = DMR_ID_MAX; *wrap = false; break;
        case V_DMRCC:  *hi = 15; break;
        case V_DMRTS:  *hi = 1; break;
        case V_DMRCALL:*hi = 1; break;
#ifdef PLATFORM_RD55
        case V_CHMODE: *hi = 2; break;    /* FM, DISC, AM */
#else
        case V_CHMODE: *hi = 1; break;
#endif
        case V_DMRMODE:*hi = 3; break;
        case V_DMRRXTS:*hi = 1; break;
        case V_MARGX:  *hi = GFX_MARGIN_MAX; *wrap = false; break;
        case V_MARGY:  *hi = 4; *wrap = false; break;    /* the layouts lose 8 rows at most */
        case V_APSSID: *hi = 15; break;
        case V_RPTSIG: *hi = 9; break;
        case V_RPTDIR: *hi = 359; break;
        case V_APDIGI: *hi = APRS_DIGI_COUNT - 1; break;
        case V_APKISS: *hi = 1; break;
#ifdef PLATFORM_RD55
        case V_SSTVTX: *hi = SSTV_MODE_N - 1; break;
        case V_BTPROBE: *hi = 5; break;
        case V_BT:      *hi = 1; break;
#ifdef PLATFORM_RM08
        case V_APRSVFO: *hi = 3; break;    /* RM-08: A, B, the hidden one */
        case V_DUALW:   *hi = 1; break;
        case V_SCAN:    *hi = 1; break;
        case V_DECBIP:  *hi = 1; break;
        case V_DECPOP:  *hi = 2; break;
        case V_BTMODE:  *hi = 2; break;
        case V_BTSPK:   *hi = 1; break;
        case V_BTMIC:   *hi = 5; break;
        case V_BTVOL:   *hi = 4; break;
        case V_BTDEV:   *hi = (rm08bt_devCount() > 0) ? (int32_t) (rm08bt_devCount() - 1) : 0; break;
#endif
        case V_SSTVBAND: *hi = 1; break;
#endif
        case V_TONEHZ: *lo = -50; *hi = 50; *wrap = false; break;
        case V_AMGAIN: *lo = 0; *hi = 15; *wrap = false; break;
        case V_PWRL: case V_PWRM: case V_PWRH: *lo = -120; *hi = 120; *wrap = false; break;
        case V_APLAT:  *lo = -540000;  *hi = 540000;  *wrap = false; break;
        case V_APLON:  *lo = -1080000; *hi = 1080000; *wrap = false; break;
        case V_APSYM:  *hi = APRS_SYM_N - 1; break;
        case V_APPATH: *hi = APRS_PATH_COUNT - 1; break;
        case V_APBCN:  *hi = APRS_BCN_COUNT - 1; break;
        case V_APLVL: case V_APCAL: *lo = 1; *hi = 15; *wrap = false; break;
        default:       *hi = 0; break;
    }
}

static int32_t itemStep(uint8_t id, int32_t v, int dir)
{
    if(id == V_DACTEST)
    {
        /* 0 (knob) then the raw register values 0x80 .. 0xFF */
        if(dir > 0) return (v == 0) ? 0x80 : (v >= 0xFF) ? 0 : v + 1;
        return (v == 0) ? 0xFF : (v <= 0x80) ? 0 : v - 1;
    }

    int32_t lo, hi, st; bool wrap;
    itemRange(id, &lo, &hi, &st, &wrap);
    v += dir * st;
    if(v > hi) v = wrap ? lo : hi;
    if(v < lo) v = wrap ? hi : lo;
    return v;
}

static void fmtFreqHz(uint32_t hz, char *buf, size_t len)
{
    snprintf(buf, len, "%lu.%05lu", (unsigned long) (hz / 1000000u),
             (unsigned long) ((hz % 1000000u) / 10u));
}

/* UI state of the screen being drawn, for the items whose text depends on it */
static const ui_state_t *fmtUi = NULL;

static void itemFormat(uint8_t id, int32_t v, char *buf, size_t len)
{
    static const char *const vpNames[] = {"OFF", "BEEP", "LOW", "MED", "HIGH"};
    switch(id)
    {
        case V_BOOTNM:
        {
            char n[BOOTNAME_LEN + 1];
            ui_bootName(n);
            snprintf(buf, len, "%s", n);
            break;
        }
        case V_KF1S: case V_KF1L: case V_KMOS:
        case V_KMOL: case V_KF2S: case V_KF2L:
        case V_KP1S: case V_KP1L: case V_KP2S: case V_KP2L:
            snprintf(buf, len, "%s", keyFnNames[(v >= 0 && v < KF_COUNT) ? v : 0]);
            break;
        case V_STEP:
        {
            uint32_t st = freq_steps[v];
            snprintf(buf, len, "%lu.%02lukHz", (unsigned long) (st / 1000),
                     (unsigned long) ((st % 1000) / 10));
            break;
        }
        case V_POWER:
            /* powers of the mobile into 50 ohms (user, 2026-12-18): VHF 25 /
             * 10 / 5 W, UHF 22 / 10 / 5 W (radio_RM08.c txApc) */
#ifdef PLATFORM_RM08
            /* 26-30 MHz (27 MHz output): set in the firmware, user 2026-12-18 */
            if(pwrLowTx())
                snprintf(buf, len, "%s", (v == 2) ? "H 7W" : (v == 1) ? "M 2.5W" : "L 1W");
            else
#endif
            if(state.channel.tx_frequency < 300000000)
                snprintf(buf, len, "%s", (v == 2) ? "H 25W" : (v == 1) ? "M 10W" : "L 5W");
            else
                snprintf(buf, len, "%s", (v == 2) ? "H 22W" : (v == 1) ? "M 10W" : "L 5W");
            break;
        case V_RXCTCS: case V_TXCTCS:
            if(v == 0) snprintf(buf, len, "OFF");
            else snprintf(buf, len, "%u.%uHz", ctcss_tone[v - 1] / 10, ctcss_tone[v - 1] % 10);
            break;
        case V_RXDCS: case V_TXDCS:
            dcs_selName((uint8_t) v, buf, len);
            break;
        case V_TXODIR:
            snprintf(buf, len, "%s", (v == 1) ? "+" : (v == 2) ? "-" : "OFF");
            break;
        case V_TXOFFS:
            fmtFreqHz((uint32_t) v, buf, len);
            break;
        case V_WN:
        {
#ifdef PLATFORM_RD55
            snprintf(buf, len, "%s", (v & 1) ? "NARROW" : "WIDE");
#else
            static const char *const wn[4] = {"WIDE", "NARROW", "DISC W", "DISC N"};
            snprintf(buf, len, "%s", wn[v & 3]);
#endif
        }
            break;
        case V_SQL: case V_GAINRX: case V_DECGAIN:
            snprintf(buf, len, "%ld", (long) v);
            break;
        case V_MICG:
            snprintf(buf, len, "%+lddB", (long) v);
            break;
        case V_VOICE:
            snprintf(buf, len, "%s", vpNames[(v >= 0 && v <= 4) ? v : 0]);
            break;
        case V_DACTEST:
            if(v == 0) snprintf(buf, len, "knob");
            else snprintf(buf, len, "0x%02lX", (unsigned long) v);
            break;
        case V_POTREG:
            #if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
            snprintf(buf, len, "%u / %02X", last_state.volume, audio_getDacReg());
            #else
            snprintf(buf, len, "%u", last_state.volume);
            #endif
            break;
        case V_BLMAX:
            snprintf(buf, len, "%ld%%", (long) v);
            break;
        case V_BLTIME:
            snprintf(buf, len, "%s", display_timer_values[(v >= 0 && v <= TIMER_1H) ? v : 0]);
            break;
        case V_BATTXT:
            snprintf(buf, len, "%s", v ? "PERCENT" : "VOLT+%");
            break;
        case V_UTCOFS:
        {
            long a = (v < 0) ? -v : v;
            if(v == 0)          snprintf(buf, len, "UTC");
            else if((a % 2) == 0) snprintf(buf, len, "%c%ldh", (v < 0) ? '-' : '+', a / 2);
            else                snprintf(buf, len, "%c%ldh30", (v < 0) ? '-' : '+', a / 2);
            break;
        }
        case V_VFODEC:
        {
            static const char *const dn[7] = {"APRS", "POCSAG", "SONDE", "ISM", "MARINE", "ACARS",
                                              "SARSAT"};
            if((v < 1) || (v > 14)) snprintf(buf, len, "OFF");
            else snprintf(buf, len, "%c %s", (v <= 7) ? 'A' : 'B', dn[(v - 1) % 7]);
            break;
        }
        case V_AFSPEC:
#ifdef PLATFORM_RM08
        case V_MICAGC:
#endif
            snprintf(buf, len, "%s", v ? "ON" : "OFF");
            break;
        case V_FRCALI:
        {
            int a = (v < 0) ? -v : v;
            snprintf(buf, len, "%s%d.%dppm", (v < 0) ? "-" : "+", a / 10, a % 10);
            break;
        }
        case V_DMRCAL:
            snprintf(buf, len, "%+ldHz", (long) (v * 20));
            break;
        case V_DBMV: case V_DBMU:
            snprintf(buf, len, "%+lddB", (long) v);
            break;
        case V_BATCAL:
        {
            int a = (v < 0) ? -v : v;
            snprintf(buf, len, "%s%d.%02dV", (v < 0) ? "-" : "+", a / 100, a % 100);
            break;
        }
        case V_DMRID:
            if(v == 0) snprintf(buf, len, "----");
            else       snprintf(buf, len, "%ld", (long) v);
            break;
        case V_DMRTG:
            snprintf(buf, len, "%ld", (long) v);
            break;
        case V_DMRCC:
            snprintf(buf, len, "%ld", (long) v);
            break;
        case V_DMRTS:
            snprintf(buf, len, "TS%ld", (long) v + 1);
            break;
        case V_DMRCALL:
            snprintf(buf, len, "%s", v ? "Private" : "Group");
            break;
        case V_CHMODE:
#ifdef PLATFORM_RD55
            snprintf(buf, len, "%s", (v == 2) ? "AM" : (v == 1) ? "DISC" : "FM");
#else
            snprintf(buf, len, "%s", v ? "DMR" : "FM");
#endif
            break;
        case V_DMRMODE:
        {
            static const char *const mn[4] = {"DMO simplex", "DCDM dual TS", "DCDM TS split",
                                              "Repeater"};
            snprintf(buf, len, "%s", mn[v & 0x03]);
            break;
        }
        case V_DMRRXTS:
            snprintf(buf, len, "TS%ld", (long) v + 1);
            break;
        case V_MARGX: case V_MARGY:
            snprintf(buf, len, "%ld px", (long) v);
            break;
        case V_FLOCK:
            snprintf(buf, len, "%s", v ? "HAM" : "OFF");
            break;
        case V_APRSFM:
            snprintf(buf, len, "%s", v ? "ON" : "OFF");
            break;
        case V_GPS:
            /* on: the fix and the satellites used, as soon as there are some */
            if(!v) snprintf(buf, len, "OFF");
            else if(last_state.gps_data.fix_quality == FIX_QUALITY_NO_FIX) snprintf(buf, len, "no fix");
            /* position kept from the last fix, none any more: as GPSInf and
             * the main screen say it (it used to read "fix n sat" here) */
            else if(last_state.gps_data.fix_quality == FIX_QUALITY_ESTIMATED) snprintf(buf, len, "fix lost");
            else snprintf(buf, len, "fix %u sat", last_state.gps_data.satellites_tracked);
            break;
        case V_GPSINF:
            snprintf(buf, len, "%s", last_state.settings.gps_enabled ? "view" : "GPS off");
            break;
#ifdef PLATFORM_RD55
        case V_APTXT:
            snprintf(buf, len, "%s", (rd55_aprsText()[0] != '\0') ? rd55_aprsText() : "none");
            break;
#endif
        case V_APRSBL:
            snprintf(buf, len, "%s", v ? "RX" : "FRAME");
            break;
        case V_APRSPOP:
        {
            uint8_t t = aprsPopTimes[(v >= 0 && v < APRS_POP_N) ? v : 0];
            if(t == 0) snprintf(buf, len, "OFF");
            else       snprintf(buf, len, "%us", t);
            break;
        }
        case V_SQLMES:
            snprintf(buf, len, "N%u", last_state.noise);
            break;
#ifndef CONFIG_NO_DMR
        case V_AMBE:
            snprintf(buf, len, "%s", (ambe_status() == AMBE_OK) ? "OK" :
                                     (ambe_status() == AMBE_BAD) ? "BAD" : "none");
            break;
#endif
        case V_APCALL:
            if(state.settings.callsign[0] == '\0') snprintf(buf, len, "----");
            else snprintf(buf, len, "%.6s", state.settings.callsign);
            break;
        case V_APSSID:
            snprintf(buf, len, "-%ld", (long) v);
            break;
        case V_APMSGTO:
            if(aprsmsg_to()[0] == '\0') snprintf(buf, len, "----");
            else snprintf(buf, len, "%.9s", aprsmsg_to());
            break;
        case V_RPTSIG:
            if(v == 0) snprintf(buf, len, "0 KO");
            else       snprintf(buf, len, "%ld", (long) v);
            break;
        case V_RPTDIR:
            if(aprsmsg_sig() == 0) snprintf(buf, len, "KO");
            else                   snprintf(buf, len, "%ld", (long) v);
            break;
        case V_APMSG:
            if((aprsmsg_state() == APRSMSG_IDLE) || (aprsmsg_kind() != APRSMSG_K_FREE))
                snprintf(buf, len, "---");
            else if(aprsmsg_state() == APRSMSG_ACK)
                snprintf(buf, len, "#%02u ACK", aprsmsg_seq());
            else if(aprsmsg_state() == APRSMSG_FAIL)
                snprintf(buf, len, "#%02u no ack", aprsmsg_seq());
            else
                snprintf(buf, len, "#%02u %u/3", aprsmsg_seq(), aprsmsg_tries());
            break;
        case V_RPTSEND:
        case V_RPTBCN:
            if((aprsmsg_state() == APRSMSG_IDLE) ||
               (aprsmsg_kind() != ((id == V_RPTBCN) ? APRSMSG_K_BEACON : APRSMSG_K_REPORT)))
                snprintf(buf, len, (id == V_RPTBCN) ?
                         (aprsmsg_beaconValid() ? "ready" : "none") : "---");
            else if(aprsmsg_state() == APRSMSG_ACK)
                snprintf(buf, len, "#%02u ACK", aprsmsg_seq());
            else if(aprsmsg_state() == APRSMSG_FAIL)
                snprintf(buf, len, "#%02u no ack", aprsmsg_seq());
            else
                snprintf(buf, len, "#%02u %u/3", aprsmsg_seq(), aprsmsg_tries());
            break;
        case V_PWRL: case V_PWRM: case V_PWRH:
            snprintf(buf, len, "%+ld", (long) v);
            break;
        case V_TONEHZ:
            snprintf(buf, len, "%ldHz", (long) (1750 + v));
            break;
        case V_AMGAIN:
            snprintf(buf, len, "+%ld dB", (long) (2 * v));
            break;
        case V_APDIGI:
        {
            static const char *const dn[APRS_DIGI_COUNT] = {"OFF", "WIDE1", "W1+W2",
                                                             "W1-2-3"};
            snprintf(buf, len, "%s", dn[(v >= 0 && v < APRS_DIGI_COUNT) ? v : 0]);
            break;
        }
#ifdef PLATFORM_RD55
        case V_BT: case V_SSTVBAND:
            snprintf(buf, len, "%s", v ? "ON" : "OFF");
            break;
#ifdef PLATFORM_RM08
        case V_APRSVFO:
        {
            static const char *const an[4] = {"OFF", "VFO A", "VFO B", "Ghost"};
            snprintf(buf, len, "%s", an[(v >= 0 && v <= 3) ? v : 0]);
            break;
        }
        case V_DUALW:
        case V_SCAN:
        case V_DECBIP:
            snprintf(buf, len, "%s", v ? "ON" : "OFF");
            break;
        case V_DECPOP:
            snprintf(buf, len, "%s", (v == 2) ? "PERSIST" : (v ? "ON" : "OFF"));
            break;
        case V_BTMODE:
            snprintf(buf, len, "%s", (v == 2) ? "Dual" : (v ? "Headset" : "Phone"));
            break;
        case V_BTSPK:
            snprintf(buf, len, "%s", v ? "ON" : "OFF");
            break;
        case V_BTMIC: case V_BTVOL:
            snprintf(buf, len, "%ld", (long) (v + 1));
            break;
#endif
        case V_BTPROBE:
            if((v <= 0) || (v > 5)) snprintf(buf, len, "OFF");
            else snprintf(buf, len, "%lu", (unsigned long) btBauds[v]);
            break;
#endif
#ifdef PLATFORM_RD55
        case V_SSTVTX:
            snprintf(buf, len, "%s", sstvModeNames[(v >= 0 && v < SSTV_MODE_N) ? v : 0]);
            break;
#endif
        case V_APKISS:
            snprintf(buf, len, "%s", v ? "ON" : "OFF");
            break;
        case V_APLAT: case V_APLON:
        {
            int32_t la, lo;
            if(!aprs_cfgPos(&state.settings, &la, &lo) && (v == 0)) snprintf(buf, len, "not set");
            else posFormat(id, v, v < 0, buf, len);
            break;
        }
        case V_APSYM:
            snprintf(buf, len, "%s", aprsSymNames[(v >= 0 && v < APRS_SYM_N) ? v : 0]);
            break;
        case V_APPATH:
        {
            static const char *const pn[APRS_PATH_COUNT] = {"DIRECT", "WIDE1-1", "W1+W2", "WIDE2-1"};
            snprintf(buf, len, "%s", pn[v & 0x03]);
            break;
        }
        case V_APBCN:
        {
            /* after the fixed periods: SmartBeaconing, car and on foot */
            if(v >= APRS_BCN_N)
            {
                snprintf(buf, len, "%s", (v == APRS_BCN_N) ? "SB car" : "SB foot");
                break;
            }
            uint8_t m = aprsBeaconMin[(v >= 0 && v < APRS_BCN_N) ? v : 0];
            if(m == 0) snprintf(buf, len, "OFF");
            else       snprintf(buf, len, "%u min", m);
            break;
        }
        case V_APLVL: case V_APCAL:
            /* HR_C6000 input gain of the AFSK, 3 dB steps */
            snprintf(buf, len, "%+lddB", (long) (-12 + 3 * (v - 1)));
            break;
        case V_APSEND:
            snprintf(buf, len, "x%u", aprstx_count());
            break;
#ifdef PLATFORM_RD55
        case V_CHSAVE:
            if(ON_APRS_CH(fmtUi)) snprintf(buf, len, "fixed");
            else if((fmtUi != NULL) && (fmtUi->last_main_state == MAIN_MEM))
                snprintf(buf, len, "update %u", (unsigned) (state.channel_index + 1));
            else
                snprintf(buf, len, "%u/%u", (unsigned) cps_rd55_channelCount(), RD55_USER_CHANNELS);
            break;
        case V_SSTVIMG:
            if((getTick() - sstvImgArmed) < CHDEL_CONFIRM_MS) snprintf(buf, len, "again=yes");
            else
            {
                uint8_t f = 0;
                snprintf(buf, len, "%s", !sstvimg_stored(&f, NULL) ? "built-in"
                                         : (f == SSTVIMG_FMT_LOGO) ? "logo" : "photo");
            }
            break;
        case V_CHAPRS:
        {
            /* the frequency the APRS frames go out on */
            uint32_t f = cps_rd55_aprsTxFreq();
            if((getTick() - chAprsArmed) < CHDEL_CONFIRM_MS) snprintf(buf, len, "again=yes");
            else snprintf(buf, len, "%lu.%03lu", (unsigned long) (f / 1000000),
                          (unsigned long) ((f / 1000) % 1000));
            break;
        }
        case V_CHDEL:
            if(ON_APRS_CH(fmtUi)) snprintf(buf, len, "fixed");
            else if((fmtUi == NULL) || (fmtUi->last_main_state != MAIN_MEM)) snprintf(buf, len, "MR only");
            else if((getTick() - chDelArmed) < CHDEL_CONFIRM_MS) snprintf(buf, len, "again=yes");
            else snprintf(buf, len, "ch %u", (unsigned) (state.channel_index + 1));
            break;
#endif
        case V_HISTO:    snprintf(buf, len, "%u trames", (unsigned) declog_histCount()); break;
        case V_M_SARSAT: snprintf(buf, len, "406"); break;
        case V_M_APRS:   snprintf(buf, len, "RX / TX"); break;
#ifdef PLATFORM_RM08
        case V_M_BT:     snprintf(buf, len, "%s", state.settings.bt_enabled ? "ON" : "OFF"); break;
        case V_BTSRCH:   snprintf(buf, len, "%u found", (unsigned) rm08bt_devCount()); break;
        case V_BTDEV:    snprintf(buf, len, "%u known", (unsigned) rm08bt_listCount()); break;
        case V_BTFORGET: snprintf(buf, len, "pairings"); break;
#endif
        case V_APRSRX:   snprintf(buf, len, "144.800"); break;
        case V_M_POCSAG: snprintf(buf, len, "VFO"); break;
        case V_M_SONDE:  snprintf(buf, len, "400-406"); break;
        case V_M_SSTV:   snprintf(buf, len, "VFO"); break;
        case V_M_ISM:    snprintf(buf, len, "433.920"); break;
        case V_M_MARINE: snprintf(buf, len, "AIS DSC"); break;
        case V_M_ACARS:  snprintf(buf, len, "131.725"); break;
        case V_M_HF:     snprintf(buf, len, "SI4732"); break;
        case V_M_SAT:    snprintf(buf, len, "Doppler"); break;
        case V_M_DMR:    snprintf(buf, len, "VFO"); break;
        default:
            buf[0] = '\0';
            break;
    }
}

#ifdef PLATFORM_RD55
/* VFO, or the memory channel shown, stored under the name typed (the receive
 * frequency when it is left empty) */
static void chanSave(ui_state_t *ui)
{
    channel_t ch = state.channel;
    size_t m = strlen(ui->bn_buf), s0 = 0;
    while((m > 0) && (ui->bn_buf[m - 1] == ' ')) m--;
    while((s0 < m) && (ui->bn_buf[s0] == ' ')) s0++;

    memset(ch.name, 0, sizeof(ch.name));
    if(m > s0) memcpy(ch.name, ui->bn_buf + s0, m - s0);
    else
        snprintf(ch.name, sizeof(ch.name), "%lu.%03lu",
                 (unsigned long) (ch.rx_frequency / 1000000),
                 (unsigned long) ((ch.rx_frequency / 1000) % 1000));

    if(ui->last_main_state == MAIN_MEM)
    {
        if(cps_writeChannel(ch, state.channel_index) == 0) state.channel = ch;
    }
    else
    {
        int pos = cps_insertChannel(ch, 0);
        if(pos >= 0) state.channel_index = (uint16_t) pos;     /* VFO/MR goes to it */
    }
}

/* the VFO, or the memory channel shown, becomes the APRS channel (200): the
 * action must be given twice. The name stays "APRS" (storage side). */
static void chanToAprs(ui_state_t *ui)
{
    if(ON_APRS_CH(ui)) return;

    long long now = getTick();
    if((now - chAprsArmed) >= CHDEL_CONFIRM_MS)
    {
        chAprsArmed = now;
        return;
    }
    chAprsArmed = -CHDEL_CONFIRM_MS;
    cps_writeChannel(state.channel, RD55_APRS_POS);
}

/* the memory channel shown is removed: the action must be given twice */
static void chanDelete(ui_state_t *ui, bool *sync_rtx)
{
    if(ui->last_main_state != MAIN_MEM) return;

    long long now = getTick();
    if((now - chDelArmed) >= CHDEL_CONFIRM_MS)
    {
        chDelArmed = now;
        return;
    }
    chDelArmed = -CHDEL_CONFIRM_MS;
    if(cps_deleteChannel(state.channel, state.channel_index) != 0) return;

    uint16_t n = cps_rd55_channelCount();
    if(state.channel_index >= n) state.channel_index = (n > 0) ? (uint16_t) (n - 1) : 0;
    if((n == 0) || (ui_loadChannel((int16_t) state.channel_index, sync_rtx) == -1))
    {
        /* no channel left: back to the VFO */
        state.channel        = state.vfo_channel;
        ui->last_main_state  = MAIN_VFO;
    }
    *sync_rtx = true;
}
#endif

static void itemAction(ui_state_t *ui, uint8_t id, bool *sync_rtx)
{
    ui->menu_selected = 0;
    switch(id)
    {
#ifdef PLATFORM_RD55
        case V_CHAPRS:
            chanToAprs(ui);
            break;
        case V_SSTVVIEW:
            /* the picture that would be sent, until EXIT */
            if(sstvsend_state() != SSTVSEND_TX) sstvView = true;
            break;
        case V_SSTVIMG:
            /* MENU twice: the logo of the firmware is written in the picture
             * area of the external flash, the first time after a check of the
             * whole area (a few seconds) */
            if(sstvsend_state() == SSTVSEND_TX) break;
            if((getTick() - sstvImgArmed) < CHDEL_CONFIRM_MS)
            {
                sstvImgArmed  = -CHDEL_CONFIRM_MS;
                sstvImgResult = (int8_t) sstvimg_install();
                sstvImgDone   = true;
            }
            else
            {
                sstvImgArmed = getTick();
                sstvImgDone  = false;
            }
            break;
        case V_CHSAVE:
            /* name of the channel in the boot name editor; MENU saves the
             * VFO as a new channel, or the memory channel shown in place */
            if(ON_APRS_CH(ui)) break;       /* fixed name, changed with ToAPRS */
            ui->bn_buf[0] = '\0';
            if(ui->last_main_state == MAIN_MEM)
                snprintf(ui->bn_buf, sizeof(ui->bn_buf), "%.12s", state.channel.name);
            ui->bn_cur = (uint8_t) strlen(ui->bn_buf);
            if(ui->bn_cur >= BOOTNAME_LEN) ui->bn_cur = BOOTNAME_LEN - 1;
            ui->bn_key  = 0;
            ui->bn_call = false;
            ui->bn_chan = true;
            ui->bn_text = false;
            ui->bn_msgto = false;
            ui->bn_dircall = false;
            ui->bn_freemsg = false;
            state.ui_screen = MENU_BOOTNAME;
            break;
        case V_CHDEL:
            chanDelete(ui, sync_rtx);
            break;
#endif
        case V_CHLIST:
#ifdef PLATFORM_RD55
            {
                extern void ui_chOrderReset(void);
                ui_chOrderReset();          /* sorted again from where the radio is */
            }
#endif
            state.ui_screen = MENU_CHANNEL;
            break;
        case V_BANKS:  state.ui_screen = MENU_BANK;    break;
        case V_SYSINF: state.ui_screen = MENU_INFO;    break;
#ifdef CONFIG_GPS
        case V_GPSINF: state.ui_screen = MENU_GPS;     break;
#endif
#ifdef CONFIG_RTC
        case V_TIME:   state.ui_screen = SETTINGS_TIMEDATE; break;
#endif
        case V_RESET:  state.ui_screen = SETTINGS_RESET2DEFAULTS; break;
        case V_ABOUT:  state.ui_screen = MENU_ABOUT;   break;
        case V_SQLMES: state.ui_screen = MENU_SQLMES;  break;
#ifndef CONFIG_NO_DMR
        case V_AMBE:   state.ui_screen = MENU_AMBE;    break;
#endif
        case V_BOOTNM:
            ui_bootName(ui->bn_buf);
            ui->bn_cur = (uint8_t) strlen(ui->bn_buf);
            if(ui->bn_cur >= BOOTNAME_LEN) ui->bn_cur = BOOTNAME_LEN - 1;
            ui->bn_key = 0;
            ui->bn_call = false;
            ui->bn_chan = false;
            ui->bn_text = false;
            ui->bn_msgto = false;
            ui->bn_dircall = false;
            ui->bn_freemsg = false;
            state.ui_screen = MENU_BOOTNAME;
            break;
#ifdef PLATFORM_RD55
        case V_APTXT:
            /* the text of the beacon in the boot name editor */
            snprintf(ui->bn_buf, sizeof(ui->bn_buf), "%.*s", RD55_APRS_TEXT_LEN, rd55_aprsText());
            ui->bn_cur = (uint8_t) strlen(ui->bn_buf);
            if(ui->bn_cur >= RD55_APRS_TEXT_LEN) ui->bn_cur = RD55_APRS_TEXT_LEN - 1;
            ui->bn_key  = 0;
            ui->bn_call = false;
            ui->bn_chan = false;
            ui->bn_text = true;
            ui->bn_msgto = false;
            ui->bn_dircall = false;
            ui->bn_freemsg = false;
            state.ui_screen = MENU_BOOTNAME;
            break;
#endif
        case V_APCALL:
            /* the callsign in the boot name editor, 6 characters */
            snprintf(ui->bn_buf, sizeof(ui->bn_buf), "%.6s", state.settings.callsign);
            if(strcmp(ui->bn_buf, "N0CALL") == 0) ui->bn_buf[0] = '\0';   /* factory value */
            ui->bn_cur = (uint8_t) strlen(ui->bn_buf);
            if(ui->bn_cur >= CALL_LEN) ui->bn_cur = CALL_LEN - 1;
            ui->bn_key = 0;
            ui->bn_call = true;
            ui->bn_chan = false;
            ui->bn_text = false;
            ui->bn_msgto = false;
            ui->bn_dircall = false;
            ui->bn_freemsg = false;
            state.ui_screen = MENU_BOOTNAME;
            break;
        case V_APSEND:
            /* one beacon now, the hint line follows it */
            if(state.channel.mode == OPMODE_FM) aprstx_request();
            break;
        case V_APMSGTO:
            /* the recipient of the reports in the boot name editor, 9 chars */
            snprintf(ui->bn_buf, sizeof(ui->bn_buf), "%.9s", aprsmsg_to());
            ui->bn_cur = (uint8_t) strlen(ui->bn_buf);
            if(ui->bn_cur >= APRSMSG_TO_LEN) ui->bn_cur = APRSMSG_TO_LEN - 1;
            ui->bn_key   = 0;
            ui->bn_call  = false;
            ui->bn_chan  = false;
            ui->bn_text  = false;
            ui->bn_msgto = true;
            ui->bn_dircall = false;
            ui->bn_freemsg = false;
            state.ui_screen = MENU_BOOTNAME;
            break;
        case V_RPTSEND:
            /* the "Send report" wizard, as on the UV-K1: signal first,
             * 0 sends at once (Dir: KO), else the bearing is asked */
            if((state.channel.mode == OPMODE_FM) && aprsmsg_canSend())
            {
                ui->rpt_step = 1;
                ui->rpt_dir  = aprsmsg_dir();
                ui->rpt_ndig = 0;
                state.ui_screen = MENU_RPTWIZ;
            }
            break;
        case V_RPTBCN:
            if(state.channel.mode == OPMODE_FM) aprsmsg_startBeacon();
            break;
        case V_APMSG:
            ui->dir_sel = 0;
            state.ui_screen = MENU_MSGDIR;
            break;
        case V_HISTO:
            ui->hist_sel    = 0;
            ui->hist_detail = false;
            ui->hist_menu   = true;     /* EXIT comes back to this tile */
            state.ui_screen = MENU_HISTORY;
            break;
        case V_M_SARSAT: _ui_openMode(DEC_SARSAT, sync_rtx); break;
        case V_M_APRS:
            /* the APRS sub-menu: receive mode, beacon, settings */
            ui->v6_cat  = CAT_APRS;
            ui->v6_item = 0;
            break;
        case V_APRSRX:   _ui_openMode(DEC_APRS,   sync_rtx); break;
#ifdef PLATFORM_RM08
        case V_M_BT:
            ui->v6_cat  = CAT_BT;
            ui->v6_item = 0;
            break;
        /* Search and Devices open the same list: the known headsets, then
         * the ones found, as they come (user, 2026-12-18) */
        case V_BTSRCH:
            btDevSel = 0;
            rm08bt_search();
            ui->menu_selected = 0;
            state.ui_screen = MENU_CONTACTS;
            break;
        case V_BTDEV:
            ui->menu_selected = 0;
            state.ui_screen = MENU_CONTACTS;
            break;
        case V_BTFORGET: rm08bt_forget(); break;
#endif
        case V_M_POCSAG: _ui_openMode(DEC_POCSAG, sync_rtx); break;
        case V_M_SONDE:  _ui_openMode(DEC_SONDE,  sync_rtx); break;
#ifdef PLATFORM_RD55
        case V_M_SSTV:
            /* the SSTV sub-menu: receive mode, transmission, picture */
            ui->v6_cat  = CAT_SSTV;
            ui->v6_item = 0;
            break;
        case V_SSTVRX:   _ui_openMode(DEC_SSTV,   sync_rtx); break;
#else
        case V_M_SSTV:   _ui_openMode(DEC_SSTV,   sync_rtx); break;
#endif
        case V_M_ISM:    _ui_openMode(DEC_ISM,    sync_rtx); break;
        case V_M_MARINE: _ui_openMode(DEC_MARINE, sync_rtx); break;
        case V_M_ACARS:  _ui_openMode(DEC_ACARS,  sync_rtx); break;
#ifdef PLATFORM_RM08
        case V_M_HF:
            /* a decoder mode in use is left first: the VFO receives FM, the
             * audio spectrum of the HF screen runs on that capture */
            if(state.channel.mode == OPMODE_DECODER) _ui_closeMode(sync_rtx);
            state.ui_screen = MENU_TOP;
            hf_open(ui, sync_rtx);
            break;
        case V_M_SAT:
            /* the VFO in FM: the screen follows a satellite with it */
            if(state.channel.mode == OPMODE_DECODER) _ui_closeMode(sync_rtx);
            state.ui_screen = MENU_TOP;
            sat_open(ui, sync_rtx);
            break;
#endif
#ifndef CONFIG_NO_DMR
        case V_M_DMR:
            /* the VFO frequency received in DMR until EXIT */
            dmrrx_setCc(dmr_cfgCc(&state.settings));
            state.dmr_test  = true;
            state.txDisable = false;        /* DMR transmission with the PTT */
            *sync_rtx       = true;
            state.ui_screen = MENU_DMRRX;
            break;
#endif
        default: break;
    }
}

/* ------------------------------------------------------------------------
 * Menu keys
 * --------------------------------------------------------------------- */

void v6_menuOpen(ui_state_t *ui)
{
    if(ui->v6_cat >= NCATS) ui->v6_cat = CAT_MODES;     /* left in the APRS sub-menu */
    ui->v6_level  = 0;
    aprstx_cal(false);
    ui->v6_edit   = false;
    ui->v6_numlen = 0;
    state.ui_screen = MENU_TOP;
}

static void editEnd(ui_state_t *ui, bool apply, bool *sync_rtx)
{
    uint8_t id = cats[ui->v6_cat].items[ui->v6_item].id;
    if(apply)
        itemSet(id, ui->v6_val, sync_rtx);
    else if(isLive(id))
        itemSet(id, ui->v6_orig, sync_rtx);
    if((id == V_APCAL) || isPwrItem(id)) aprstx_cal(false);     /* tone / carrier off */
#ifdef PLATFORM_RM08
    if(apply && (id == V_VFODEC))
    {
        /* (the stored value: the list is not in that order) */
        extern void ui_vfoDecTune(uint8_t vd, bool *sync_rtx);
        ui_vfoDecTune(state.settings.vfo_dec, sync_rtx);
    }
#endif
    ui->v6_edit   = false;
    ui->v6_numlen = 0;
}

#ifdef PLATFORM_RM08
/* RM-08 tile grids: 3 tiles a row, 2 rows a page, rows following each
 * other across the pages. The up / down arrows go one row up / down in the
 * same column (from the last row back to the first, and the other way);
 * left / right and the knob go one tile, from the end of a row to the next
 * (user 2026-12-06). */
extern volatile uint8_t rm08_knobLast;

static uint8_t gridRow(uint8_t i, uint8_t n, bool down)
{
    uint8_t col = (uint8_t) (i % 3);
    if(down)
        return ((uint16_t) i + 3 < n) ? (uint8_t) (i + 3) : ((col < n) ? col : 0);
    if(i >= 3) return (uint8_t) (i - 3);
    uint8_t last = (uint8_t) (n - 1);
    return (last >= col) ? (uint8_t) (col + 3 * ((last - col) / 3)) : last;
}
#endif

void v6_menuKey(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx)
{
    memContext = (ui->last_main_state == MAIN_MEM);
    if(msg.keys == 0) return;
#ifdef PLATFORM_RD55
    /* SSTV picture on the air: EXIT stops it, the other keys wait */
    if(sstvsend_state() == SSTVSEND_TX)
    {
        if(msg.keys & KEY_ESC) sstvsend_stop();
        return;
    }
    /* SstvView: EXIT closes the picture */
    if(sstvView)
    {
        /* EXIT only: the key that opened the picture is often still held
         * when a JPEG picture is at last drawn */
        if(msg.keys & KEY_ESC) sstvView = false;
        return;
    }
#endif
    const v6cat_t *cat = &cats[ui->v6_cat];
    bool up   = (msg.keys & (KEY_UP | KNOB_LEFT)) != 0;
    bool down = (msg.keys & (KEY_DOWN | KNOB_RIGHT)) != 0;
    #ifdef PLATFORM_RM08
    /* RM-08: the left / right arrows move like up / down (the RD-55 has no
     * such keys: with them doing nothing every tile opened the first menu) */
    if(msg.keys & KEY_LEFT)  up   = true;
    if(msg.keys & KEY_RIGHT) down = true;
    #endif

    #ifdef PLATFORM_RM08
    /* an arrow (not the knob) up or down, outside a value being set: by rows */
    bool rowKey = ((msg.keys & (KEY_UP | KEY_DOWN)) != 0) && !rm08_knobLast &&
                  !(msg.keys & (KEY_LEFT | KEY_RIGHT)) && !ui->v6_edit;
    #endif

    if(ui->v6_level == 0)
    {
        if(msg.long_press && !(up || down)) return;
        #ifdef PLATFORM_RM08
        if(rowKey)
        {
            ui->v6_cat = gridRow(ui->v6_cat, NCATS, (msg.keys & KEY_DOWN) != 0);
            return;
        }
        #endif
        if(up)   ui->v6_cat = (ui->v6_cat == 0) ? NCATS - 1 : ui->v6_cat - 1;
        if(down) ui->v6_cat = (ui->v6_cat + 1 >= NCATS) ? 0 : ui->v6_cat + 1;
        if(msg.keys & KEY_ENTER) { ui->v6_level = 1; ui->v6_item = 0; }
        if(msg.keys & KEY_ESC)   state.ui_screen = ui->last_main_state;
        /* 1..6 open a category directly */
        if(input_isNumberPressed(msg) && !msg.long_press)
        {
            uint8_t k = input_getPressedNumber(msg);
            if((k >= 1) && (k <= NCATS)) { ui->v6_cat = k - 1; ui->v6_level = 1; ui->v6_item = 0; }
        }
        return;
    }

    if(ui->v6_item >= cat->n) ui->v6_item = 0;
    uint8_t id = cat->items[ui->v6_item].id;

    if(ui->v6_edit)
    {
        #ifdef PLATFORM_RM08
        /* a value being set: the knob turned to the right sets it up (it
         * sends KEY_DOWN, the next tile when moving), the arrows unchanged */
        if(rm08_knobLast && !(msg.keys & (KEY_LEFT | KEY_RIGHT)) &&
           (msg.keys & (KEY_UP | KEY_DOWN)))
        {
            bool t = up;
            up     = down;
            down   = t;
        }
        #endif
        if((up || down) && isPosItem(id))
        {
            /* hemisphere */
            apNeg = !apNeg;
            ui->v6_val = -ui->v6_val;
        }
        else if(isPosItem(id) && input_isNumberPressed(msg) && !msg.long_press)
        {
            uint8_t nd = posDigits(id);
            if(ui->v6_numlen < nd)
                ui->v6_num[ui->v6_numlen++] = input_getPressedNumber(msg);
            int32_t a = posFromDigits(id, ui->v6_num, ui->v6_numlen);
            if(a < 0)
                ui->v6_numlen--;                  /* not a position: digit refused */
            else
            {
                ui->v6_val = apNeg ? -a : a;
                if(ui->v6_numlen >= nd) editEnd(ui, true, sync_rtx);
            }
        }
        else if(up || down)
        {
            ui->v6_numlen = 0;
            ui->v6_val = itemStep(id, ui->v6_val, up ? +1 : -1);
            if(isLive(id)) itemSet(id, ui->v6_val, sync_rtx);
        }
        else if(isDigitItem(id) && input_isNumberPressed(msg) && !msg.long_press)
        {
            /* DMR ID / destination: digits from the left, ENTER confirms */
            if(ui->v6_numlen < DMR_DIGITS)
                ui->v6_num[ui->v6_numlen++] = input_getPressedNumber(msg);
            int64_t n = 0;
            for(uint8_t i = 0; i < ui->v6_numlen; i++) n = n * 10 + ui->v6_num[i];
            if(n > DMR_ID_MAX) n = DMR_ID_MAX;
            ui->v6_val = (int32_t) n;
        }
        else if((id == V_TXOFFS) && input_isNumberPressed(msg) && !msg.long_press)
        {
            /* v6 offset entry: DDD.DDD MHz, digits from the left */
            if(ui->v6_numlen < V6_DIGITS)
                ui->v6_num[ui->v6_numlen++] = input_getPressedNumber(msg);
            uint32_t khz = 0;
            for(uint8_t i = 0; i < V6_DIGITS; i++)
                khz = khz * 10 + ((i < ui->v6_numlen) ? ui->v6_num[i] : 0);
            ui->v6_val = (int32_t) (khz * 1000u);
            if(ui->v6_numlen >= V6_DIGITS) editEnd(ui, true, sync_rtx);
        }
        else if(msg.keys & KEY_ENTER)
        {
            editEnd(ui, true, sync_rtx);
        }
        else if(msg.keys & KEY_ESC)
        {
            if(isDigitItem(id) && (ui->v6_numlen > 0))
            {
                ui->v6_numlen--;
                int64_t n = 0;
                for(uint8_t i = 0; i < ui->v6_numlen; i++) n = n * 10 + ui->v6_num[i];
                ui->v6_val = (ui->v6_numlen > 0) ? (int32_t) n : ui->v6_orig;
            }
            else if(isPosItem(id) && (ui->v6_numlen > 0))
            {
                ui->v6_numlen--;
                int32_t a = posFromDigits(id, ui->v6_num, ui->v6_numlen);
                ui->v6_val = (ui->v6_numlen > 0) ? (apNeg ? -a : a) : ui->v6_orig;
                if(ui->v6_numlen == 0) apNeg = ui->v6_orig < 0;
            }
            else if((id == V_TXOFFS) && (ui->v6_numlen > 0))
            {
                ui->v6_numlen--;
                uint32_t khz = 0;
                for(uint8_t i = 0; i < V6_DIGITS; i++)
                    khz = khz * 10 + ((i < ui->v6_numlen) ? ui->v6_num[i] : 0);
                ui->v6_val = (ui->v6_numlen > 0) ? (int32_t) (khz * 1000u) : ui->v6_orig;
            }
            else
                editEnd(ui, false, sync_rtx);
        }
        return;
    }

    #ifdef PLATFORM_RM08
    if(rowKey)
    {
        ui->v6_item = gridRow(ui->v6_item, cat->n, (msg.keys & KEY_DOWN) != 0);
        return;
    }
    #endif
    if(up)   ui->v6_item = (ui->v6_item == 0) ? cat->n - 1 : ui->v6_item - 1;
    if(down) ui->v6_item = (ui->v6_item + 1 >= cat->n) ? 0 : ui->v6_item + 1;
    if(msg.long_press) return;

    if(msg.keys & KEY_ENTER)
    {
        if(isAction(id))
            itemAction(ui, id, sync_rtx);
        else
        {
            ui->v6_edit   = true;
            ui->v6_val    = itemGet(id);
            ui->v6_orig   = ui->v6_val;
            ui->v6_numlen = 0;
            apNeg         = isPosItem(id) && (ui->v6_val < 0);
            /* Cal: 2200 Hz on the air while the level is being set */
            if((id == V_APCAL) && (state.channel.mode == OPMODE_FM)) aprstx_cal(true);
            /* PwrL / M / H: carrier at that power while the trim is being set */
            if(isPwrItem(id) && (state.channel.mode == OPMODE_FM))
                aprstx_carrier(powerLevels[id - V_PWRL]);
        }
    }
    else if(msg.keys & KEY_ESC)
    {
        if(ui->v6_cat == CAT_APRS)
        {
            /* back to Modes, on its APRS tile */
            ui->v6_cat  = CAT_MODES;
            ui->v6_item = 1;
        }
        else if(ui->v6_cat == CAT_SSTV)
        {
            ui->v6_cat  = CAT_MODES;
            ui->v6_item = 4;                /* the SSTV tile */
        }

        else
            ui->v6_level = 0;
    }
}

/* ------------------------------------------------------------------------
 * Menu drawing
 * --------------------------------------------------------------------- */




#ifdef PLATFORM_RD55
/*
 * SSTV picture on the air: the picture itself, at the size of the screen,
 * dark where it is still to be sent and at full brightness where it has been,
 * with a line at the row going out. The picture has the shape the mode sends
 * (PD120 and Robot 36 are a little less tall), black above and below.
 */
static bool     sstvShown = false;      /* the picture is on the screen */
static uint16_t sstvDone  = 0;          /* its rows already shown as sent */

/* the buffers of the picture on the screen: on the heap only while the
 * picture is shown, 3.6 kB the RD-55 needs for the rest of the time
 * (2026-12-07); given back by v6_menuDraw when it is left */
typedef struct
{
    uint8_t  row[3][SSTV_W / 2];        /* one row of the screen, R G B */
    uint16_t out[SSTV_W / 2];           /* RGB565: sent to the panel as it is */
    uint32_t mem[(SSTVIMG_MEM_VIEW + 3) / 4];   /* to decode a JPEG picture */
}
sstvDrawMem_t;
static sstvDrawMem_t *sstvDm = NULL;

static void sstvTxDraw(uint8_t mode, bool view)
{
    static sstvimg_t img;
    if(sstvDm == NULL) sstvDm = (sstvDrawMem_t *) malloc(sizeof(sstvDrawMem_t));
    if(sstvDm == NULL)
    {
        if(!sstvShown) gfx_clearScreen();
        return;                         /* tried again at the next frame */
    }
    uint8_t  (*row)[SSTV_W / 2] = sstvDm->row;
    uint16_t  *out              = sstvDm->out;
    uint32_t  *mem              = sstvDm->mem;

    /* rows of the screen the picture of the mode takes: 128 for 320 x 256,
     * 124 for PD120, 120 for Robot 36, centred */
    uint16_t pw = SSTV_W, ph = SSTV_H;
    sstvtx_size(mode, &pw, &ph);
    uint16_t rows  = (uint16_t) (((uint32_t) ph * (SSTV_W / 2)) / pw);
    if(rows > SSTV_H / 2) rows = SSTV_H / 2;
    uint16_t first = (uint16_t) ((SSTV_H / 2 - rows) / 2);
    /* screen margins set (Service -> Marg): the right and bottom edges are cut */
    uint16_t cols  = (SCREEN_W < SSTV_W / 2) ? (uint16_t) SCREEN_W : SSTV_W / 2;
    uint16_t shown = (SCREEN_H < (int16_t) (rows + first)) ? (uint16_t) (SCREEN_H - first) : rows;
    uint16_t sent  = view ? shown : (uint16_t) (((uint32_t) sstvsend_percent() * rows) / 100);
    if(sent > shown) sent = shown;

    /*
     * Nothing else draws while the picture is shown, so the frame is kept:
     * the whole picture once, dark, then only the rows sent since the last
     * time, at full brightness. A JPEG picture skips the dark pass: it would
     * read the whole file from the external flash while the transmitter
     * starts reading it too; its rows appear as they are sent.
     */
    uint16_t from, to;
    bool     dark;
    /*
     * A JPEG picture is not decoded here while it goes out: the transmitter
     * decodes the same file from the same external flash (software SPI under
     * one lock), and the two at once left it late -- lines in the picture
     * received, on several decoders (RM-08, 2026-12-07). The rows shown are
     * the ones the transmitter made (OpMode_FM keeps the last few); the
     * built-in picture costs nothing to draw.
     */
    static bool jpegTx = false;
    if(!sstvShown)
    {
        gfx_clearScreen();
        uint8_t fmt = 0;
        jpegTx = !view && sstvimg_stored(&fmt, NULL) && (fmt == SSTVIMG_FMT_JPEG);
        if(!jpegTx)
            sstvimg_open(&img, state.settings.callsign, state.settings.sstv_noband == 0,
                         mem, sizeof(sstvDm->mem), SSTV_W / 2);
        from = 0; to = shown; dark = !view && (img.jpg == NULL);
        if(!view && (img.jpg != NULL)) to = sent;
        if(jpegTx) { to = 0; dark = false; }
        sstvShown = true;
        sstvDone  = 0;
    }
    else
    {
        from = sstvDone; to = sent; dark = false;
    }
    uint16_t jpegDone = sstvDone;
    if(jpegTx)
    {
        /* the rows made since the last frame; one the transmitter no longer
         * has (the screen fell behind) stays dark */
        extern bool sstvsend_previewRow(uint16_t sy, uint16_t rows, uint16_t *out);
        for(; jpegDone < sent; jpegDone++)
        {
            if(sstvsend_previewRow(jpegDone, rows, out))
                gfx_drawRow565((int16_t) (jpegDone + first), out, cols);
            else if(jpegDone + 2 >= sent)
                break;                      /* not made yet: next frame */
        }
        to = from;                          /* nothing decoded */
    }

    for(uint8_t pass = 0; pass < 2; pass++)
    {
        for(uint16_t y = from; y < to; y++)
        {
            sstvimg_rowOf(&img, y, SSTV_W / 2, rows, row[0], row[1], row[2]);
            for(uint16_t x = 0; x < cols; x++)
            {
                uint16_t r = row[0][x], g = row[1][x], b = row[2][x];
                if(dark) { r /= 3; g /= 3; b /= 3; }
                out[x] = (uint16_t) (((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
            }
            gfx_drawRow565((int16_t) (y + first), out, cols);
        }
        if(!dark) break;
        /* first frame: the dark picture, then what is already sent */
        from = 0; to = sent; dark = false;
    }
    sstvDone = jpegTx ? jpegDone : sent;

    if(view) return;                    /* the picture alone */

    if(sent < shown)
    {
        point_t m = {0, (int16_t) (sent + first)};
        gfx_drawRect(m, cols, 1, th_amber, true);
    }

    char txt[24];
    snprintf(txt, sizeof(txt), "%s %u%%  EXIT:stop", sstvModeNames[mode], sstvsend_percent());
    th_chip(2, SCREEN_H - 14, 11, FONT_SIZE_6PT, th_panel, th_amber, txt);
}
#endif

#ifdef PLATFORM_RD55
/* the picture is shown alone (SSTV -> View): the screen stays on */
bool v6_sstvViewOn(void)
{
    return sstvView;
}
#endif

#ifdef PLATFORM_RM08
extern volatile uint8_t rm08_fbMode;
#endif

void v6_menuDraw(ui_state_t *ui)
{
    fmtUi = ui;
    char v[24], pos[28], title[12];
    memContext = (ui->last_main_state == MAIN_MEM);
#ifdef PLATFORM_RD55
    if(sstvsend_state() == SSTVSEND_TX)
    {
        sstvView = false;
        sstvTxDraw(sstvSel, false);
        return;
    }
    if(sstvView)
    {
        sstvTxDraw(SSTV_SCOTTIE1, true);
        return;
    }
    sstvShown = false;
    free(sstvDm);                       /* the picture is not shown */
    sstvDm = NULL;
#endif
    gfx_clearScreen();

    if(ui->v6_cat >= NALL) ui->v6_cat = 0;
    if((ui->v6_level == 0) && (ui->v6_cat >= NCATS)) ui->v6_cat = CAT_MODES;
    const v6cat_t *cat = &cats[ui->v6_cat];

    if(ui->v6_level == 0)
    {
        /* icon grid of the categories */
        static const uint32_t *const ia[] = { icon_channels_a, icon_radio_a, icon_audio_a,
                                              icon_display_a, icon_modes_a, icon_service_a, icon_bt_a };
        static const uint32_t *const ib[] = { icon_channels_b, icon_radio_b, icon_audio_b,
                                              icon_display_b, icon_modes_b, icon_service_b, icon_bt_b };
        th_setColor(th_catColor(ui->v6_cat));
        #ifdef PLATFORM_RM08
        rm08_fbMode = 1;               /* tiles, short hint */
        #endif
        th_statusBar("MENU", false);
        /* six tiles a page: the seventh (RM-08, Bluetooth) on a second one */
        uint8_t first = (uint8_t) ((ui->v6_cat / 6) * 6);
        for(uint8_t c = first; (c < NCATS) && (c < first + 6); c++)
            th_iconCellC((uint8_t) (c - first), c == ui->v6_cat, ia[c], ib[c], cats[c].name, th_catColor(c));
        snprintf(pos, sizeof(pos), "%u items", cats[ui->v6_cat].n);
        th_hint(pos, (NCATS > 6) ? "^v 1-7  MENU" : "^v 1-6  MENU");
        if(NCATS > 6) th_pageDots(ui->v6_cat / 6, (NCATS + 5) / 6);
        return;
    }

    /* status bar title: category name in capitals, like the v6 */
    size_t i = 0;
    for(; cat->name[i] && i < sizeof(title) - 1; i++)
        title[i] = (cat->name[i] >= 'a' && cat->name[i] <= 'z') ? cat->name[i] - 32 : cat->name[i];
    title[i] = '\0';
    th_setColor(catColor(ui->v6_cat));
    th_statusBar(title, false);

    /* tiles: six per page, icon + name + short value */
    if(ui->v6_item >= cat->n) ui->v6_item = 0;
    uint8_t page  = ui->v6_item / 6;
    uint8_t pages = (cat->n + 5) / 6;
    for(uint8_t t = 0; t < 6; t++)
    {
        uint8_t k = page * 6 + t;
        if(k >= cat->n) break;
        uint8_t id = cat->items[k].id;
        bool sel  = (k == ui->v6_item);
        bool edit = sel && ui->v6_edit;

        if(edit && isDigitItem(id) && (ui->v6_numlen > 0))
        {
            char d[DMR_DIGITS + 1];
            for(uint8_t j = 0; j < ui->v6_numlen; j++) d[j] = (char) ('0' + ui->v6_num[j]);
            d[ui->v6_numlen] = '\0';
            snprintf(v, sizeof(v), "%s_", d);
        }
        else if(edit && isPosItem(id))
        {
            /* typed digits then dashes, or the value with its hemisphere */
            if(ui->v6_numlen > 0)
            {
                char d[8];
                uint8_t nd = posDigits(id);
                for(uint8_t j = 0; j < nd; j++)
                    d[j] = (j < ui->v6_numlen) ? (char) ('0' + ui->v6_num[j]) : '-';
                char h = (id == V_APLAT) ? (apNeg ? 'S' : 'N') : (apNeg ? 'W' : 'E');
                if(id == V_APLAT)
                    snprintf(v, sizeof(v), "%c%c%c%c.%c%c%c", d[0], d[1], d[2], d[3], d[4], d[5], h);
                else
                    snprintf(v, sizeof(v), "%c%c%c%c%c.%c%c%c", d[0], d[1], d[2], d[3], d[4], d[5], d[6], h);
            }
            else
                posFormat(id, ui->v6_val, apNeg, v, sizeof(v));
        }
        else if(edit && (id == V_TXOFFS) && (ui->v6_numlen > 0))
        {
            char d[8];
            for(uint8_t j = 0; j < V6_DIGITS; j++)
                d[j] = (j < ui->v6_numlen) ? (char) ('0' + ui->v6_num[j]) : '-';
            snprintf(v, sizeof(v), "%c%c%c.%c%c%c", d[0], d[1], d[2], d[3], d[4], d[5]);
        }
        else if(isAction(id))
            itemFormat(id, 0, v, sizeof(v));
        else if((id == V_APLON) && !edit)
        {
            /* the tile holds 8 characters: no leading zero under 100 degrees */
            itemFormat(id, itemGet(id), v, sizeof(v));
            if((v[0] == '0') && (strlen(v) == 9)) memmove(v, v + 1, 9);
        }
        else if(id == V_STEP)
        {
            uint32_t st = freq_steps[edit ? ui->v6_val : itemGet(id)];
            uint32_t c  = (st % 1000) / 10;                 /* 12500 -> 12.5k */
            if(c == 0)            snprintf(v, sizeof(v), "%luk", (unsigned long) (st / 1000));
            else if(c % 10 == 0)  snprintf(v, sizeof(v), "%lu.%luk", (unsigned long) (st / 1000), (unsigned long) (c / 10));
            else                  snprintf(v, sizeof(v), "%lu.%02luk", (unsigned long) (st / 1000), (unsigned long) c);
        }
        else if(id == V_TXOFFS)
        {
            uint32_t hz = (uint32_t) (edit ? ui->v6_val : itemGet(id));
            snprintf(v, sizeof(v), "%lu.%03lu", (unsigned long) (hz / 1000000u),
                     (unsigned long) ((hz % 1000000u) / 1000u));
        }
        else if(id == V_DMRMODE)
        {
            static const char *const sn[4] = {"DMO", "DCDM", "Split", "Rptr"};
            snprintf(v, sizeof(v), "%s", sn[(edit ? ui->v6_val : itemGet(id)) & 0x03]);
        }
        else
            itemFormat(id, edit ? ui->v6_val : itemGet(id), v, sizeof(v));

        const uint32_t *ia, *ib;
        itemIcon(id, &ia, &ib);
        th_setColor(itemColor(id));
        th_tile(t, sel, edit, ia, ib, cat->items[k].name, v);
    }

    /* the hint line repeats the full value of the selected tile, in its colour */
    uint8_t sid = cat->items[ui->v6_item].id;
    th_setColor(itemColor(sid));
    int32_t cur = ui->v6_edit ? ui->v6_val : itemGet(sid);
    if((sid == V_TXOFFS) && ui->v6_edit && (ui->v6_numlen > 0))
        snprintf(pos, sizeof(pos), "0-9 MHz");
    else if(sid == V_SQLMES)
        snprintf(pos, sizeof(pos), "%ddBm N%u SQL%u %s", (int) last_state.rssi, last_state.noise,
                 last_state.settings.sqlLevel, rtx_rxSquelchOpen() ? "open" : "shut");
    else if(sid == V_FRCALI)
    {
        int32_t hz = (int32_t) (((int64_t) last_state.channel.rx_frequency * cur) / 10000000);
        snprintf(pos, sizeof(pos), "%+ld Hz @ %lu.%03lu", (long) hz,
                 (unsigned long) (last_state.channel.rx_frequency / 1000000u),
                 (unsigned long) ((last_state.channel.rx_frequency % 1000000u) / 1000u));
    }
    else if(sid == V_DMRCAL)
        snprintf(pos, sizeof(pos), "DMR TX only, step %+ld", (long) cur);
#ifdef PLATFORM_RM08
    else if(sid == V_DBMV)
        snprintf(pos, sizeof(pos), "%s MHz: %d dBm",
                 rm08_rssiBandName(rm08_rssiBand(last_state.channel.rx_frequency)),
                 (int) last_state.rssi);
#endif
    else if((sid == V_DBMV) || (sid == V_DBMU))
        snprintf(pos, sizeof(pos), "RSSI now %d dBm", (int) last_state.rssi);
    else if(sid == V_BATCAL)
        snprintf(pos, sizeof(pos), "battery %u.%02u V", last_state.v_bat / 1000,
                 (last_state.v_bat % 1000) / 10);
    else if(sid == V_FLOCK)
        snprintf(pos, sizeof(pos), cur ? "TX 144-146 430-440" : "TX on all bands");
    else if(sid == V_APRSFM)
        snprintf(pos, sizeof(pos), cur ? "APRS decoded 144-148" : "APRS only in its mode");
#ifdef PLATFORM_RM08
    else if(sid == V_MICG)
        snprintf(pos, sizeof(pos), rm08_micAgc(&state.settings) ? "TX mic gain, AGC on" : "TX mic gain, AGC off");
    else if(sid == V_MICAGC)
        snprintf(pos, sizeof(pos), cur ? "mic AGC on: stock sound" : "mic AGC off: Mic acts");
#else
    else if(sid == V_MICG)
        snprintf(pos, sizeof(pos), "TX mic gain, 0 = TYT level");
#endif
    else if((sid == V_MARGX) || (sid == V_MARGY))
        snprintf(pos, sizeof(pos), "%d px blank %s", (int) (cur & 0x07),
                 (sid == V_MARGX) ? "left + right" : "top + bottom");
#ifndef CONFIG_NO_DMR
    else if(sid == V_AMBE)
        snprintf(pos, sizeof(pos), (ambe_status() == AMBE_OK) ? "DMR codec: parrot test" :
                                   "DMR codec not flashed");
#endif
    else if((sid >= V_KF1S) && (sid <= V_KP2L))
    {
        static const char *const what[KF_COUNT] =
        {
            "key does nothing", "opens the modes", "macro menu (MONI+digit)",
            "squelch open on/off", "TX power L / M / H", "bandwidth 25 / 12.5k",
            "keypad lock on/off", "audio spectrum on/off", "VFO <-> memories",
            "opens APRS", "opens SARSAT", "screen off now",
            "not used (no dimming)", "repeats the voice prompt",
            "VFO A <-> VFO B", "sends an APRS beacon", "TX + 1750 Hz while held",
        };
        snprintf(pos, sizeof(pos), "%s", what[(cur >= 0 && cur < KF_COUNT) ? cur : 0]);
    }
    else if(sid == V_BATTXT)
        snprintf(pos, sizeof(pos), cur ? "battery: charge %% only" : "battery: volts + charge %%");
    else if(sid == V_UTCOFS)
        snprintf(pos, sizeof(pos), "heure trames");
    else if(sid == V_VFODEC)
        snprintf(pos, sizeof(pos), "decoder on a VFO");
    else if(sid == V_AFSPEC)
        snprintf(pos, sizeof(pos), cur ? "audio spectrum on VFO" : "S-meter bar on VFO");
    else if(sid == V_DECPOP)
        snprintf(pos, sizeof(pos), (cur == 2) ? "frame sheet until EXIT" : (cur ? "frame sheet for 10 s" : "no sheet on a decoded frame"));
    else if(sid == V_DECBIP)
        snprintf(pos, sizeof(pos), cur ? "beep: frame on a VFO decoder" : "no beep on a decoded frame");
    else if(sid == V_SCAN)
        snprintf(pos, sizeof(pos), cur ? "scanning (this VFO)" : "marked channels: 0 in ChList");
    else if(sid == V_DUALW)
        snprintf(pos, sizeof(pos), cur ? "other VFO watched" : "VFO in use only");
    else if(sid == V_APRSBL)
        snprintf(pos, sizeof(pos), cur ? "light on squelch" : "light on frame only");
    else if(sid == V_APSEND)
    {
        static const char *const st[] =
        {
            "MENU: send a beacon", "waiting: channel busy", "on the air...", "beacon sent",
            "not sent: channel busy", "set call and position", "TX not allowed here",
            "audio path error"
        };
        uint8_t k = aprstx_state();
        if(state.channel.mode != OPMODE_FM) snprintf(pos, sizeof(pos), "FM channel only");
        else snprintf(pos, sizeof(pos), "%s", st[(k < 8) ? k : 0]);
    }
#ifdef PLATFORM_RD55
    else if(sid == V_M_SSTV)
        snprintf(pos, sizeof(pos), "RX, send, picture");
    else if(sid == V_SSTVRX)
        snprintf(pos, sizeof(pos), "MENU: SSTV receive mode");
    else if(sid == V_SSTVVIEW)
        snprintf(pos, sizeof(pos), "MENU: show the picture");
    else if(sid == V_SSTVBAND)
        snprintf(pos, sizeof(pos), cur ? "callsign band on top" : "picture without the band");
#ifdef PLATFORM_RM08
    else if((sid == V_M_BT) || (sid == V_BT) || (sid == V_BTSRCH) || (sid == V_BTFORGET))
    {
        /* what the module says: audio link, version, its last line */
        const char *ver, *last; uint8_t fail;
        rm08bt_info(&ver, &last, &fail);
        if(!rd55bt_on()) snprintf(pos, sizeof(pos), "Bluetooth off");
        else if((sid == V_BTSRCH) && rm08bt_scanning()) snprintf(pos, sizeof(pos), "searching, %u found", (unsigned) rm08bt_devCount());
        else if(rm08bt_audio()) snprintf(pos, sizeof(pos), "audio link up%s", rm08bt_keyLink() ? ", key" : "");
        else if(last[0] != '\0') snprintf(pos, sizeof(pos), "%.22s e%u", last, (unsigned) fail);
        else snprintf(pos, sizeof(pos), "no answer yet e%u %.10s", (unsigned) fail, ver);
    }
    else if(sid == V_BTMODE)
        snprintf(pos, sizeof(pos), "%s", (cur == 2) ? "headset + application" : (cur ? "headset + BLE key" : "phone: data + audio"));
    else if(sid == V_BTSPK)
        snprintf(pos, sizeof(pos), cur ? "speaker on with BT audio" : "speaker off with BT audio");
    else if(sid == V_BTDEV)
    {
        const rm08bt_dev_t *d = rm08bt_dev((uint8_t) (ui->v6_edit ? ui->v6_val : cur));
        if(d == NULL) snprintf(pos, sizeof(pos), "Search first");
        else snprintf(pos, sizeof(pos), "%s %.12s", d->mac, d->name);
    }
    else if((sid == V_BTMIC) || (sid == V_BTVOL))
        snprintf(pos, sizeof(pos), (sid == V_BTMIC) ? "headset mic level %ld/6" : "headset volume %ld/5",
                 (long) ((ui->v6_edit ? ui->v6_val : cur) + 1));
#endif
    else if(sid == V_BT)
    {
        uint32_t done = 0, all = 0;
        if(btlink_progress(&done, &all) && (all != 0))
            snprintf(pos, sizeof(pos), "receiving %lu%% of %lu KB", (unsigned long) (done * 100 / all),
                     (unsigned long) ((all + 512) / 1024));
        else if(btlink_count() != 0)
            snprintf(pos, sizeof(pos), "%u picture(s) received", btlink_count());
        else
            snprintf(pos, sizeof(pos), cur ? "ready, off after transfer" : "picture transfer: off");
    }
    else if(sid == V_BTPROBE)
        snprintf(pos, sizeof(pos), cur ? "module on K plug, PTT off" : "Bluetooth probe: off");
    else if(sid == V_SSTVIMG)
    {
        if((getTick() - sstvImgArmed) < CHDEL_CONFIRM_MS)
            snprintf(pos, sizeof(pos), "MENU again: write logo");
        else if(sstvImgDone)
            snprintf(pos, sizeof(pos), "%s", (sstvImgResult == 0)  ? "written and checked"
                                           : (sstvImgResult == -1) ? "refused: area not blank"
                                                                   : "flash error");
        else
        {
            uint8_t  f = 0;
            uint32_t n = 0;
            if(!sstvimg_stored(&f, &n)) snprintf(pos, sizeof(pos), "MENU: logo to the flash");
            else if(f == SSTVIMG_FMT_LOGO) snprintf(pos, sizeof(pos), "logo read from the flash");
            else snprintf(pos, sizeof(pos), "photo %lu KB, MENU: logo", (unsigned long) ((n + 512) / 1024));
        }
    }
    else if(sid == V_SSTVTX)
    {
        static const char *const st[] =
        {
            "MENU: mode, then send", "", "picture sent", "stopped",
            "TX not allowed here", "audio path error"
        };
        uint8_t k = sstvsend_state();
        if(state.channel.mode != OPMODE_FM) snprintf(pos, sizeof(pos), "FM channel only");
        else if(k == SSTVSEND_TX)
            snprintf(pos, sizeof(pos), "ON AIR %u%%  EXIT: stop", sstvsend_percent());
        else if(ui->v6_edit)
            snprintf(pos, sizeof(pos), "^v mode  MENU: send %us", sstvtx_seconds((uint8_t) ui->v6_val));
        else if((k == SSTVSEND_SENT) && (sstvsend_late() != 0))
            /* audio blocks made too late and dropped: lines torn in the picture */
#ifdef PLATFORM_RM08
            /* tones played late or the queue found empty (Tone1, radio_RM08.c) */
            snprintf(pos, sizeof(pos), "sent, %u late tones", sstvsend_late());
#else
            snprintf(pos, sizeof(pos), "sent, %u late blocks", sstvsend_late());
#endif
        else snprintf(pos, sizeof(pos), "%s", st[(k < 6) ? k : 0]);
    }
#endif
    else if(sid == V_APCALL)
        snprintf(pos, sizeof(pos), "%.6s-%u  MENU: edit", state.settings.callsign,
                 aprs_cfgSsid(&state.settings));
    else if(sid == V_APMSGTO)
        snprintf(pos, sizeof(pos), "report recipient  MENU: edit");
    else if(sid == V_RPTSIG)
        snprintf(pos, sizeof(pos), "121 MHz signal, 0 = not heard");
    else if(sid == V_RPTDIR)
        snprintf(pos, sizeof(pos), "bearing of the 121 MHz beacon");
    else if(sid == V_RPTSEND)
        snprintf(pos, sizeof(pos), !aprsmsg_canSend() ? "needs Call and MsgTo" :
                 "MENU: signal, bearing, send");
    else if(sid == V_APMSG)
        snprintf(pos, sizeof(pos), "free message to a callsign");
    else if(sid == V_RPTBCN)
        snprintf(pos, sizeof(pos), !aprsmsg_canSend() ? "needs Call and MsgTo" :
                 (aprsmsg_beaconValid() ? "406: %.15s" : "no 406 beacon decoded yet"),
                 aprsmsg_beaconId());
    else if(isPosItem(sid) && ui->v6_edit)
        snprintf(pos, sizeof(pos), (sid == V_APLAT) ? "0-9 DDMM.hh  ^v N/S" : "0-9 DDDMM.hh  ^v E/W");
    else if(sid == V_APPATH)
    {
        static const char *const pl[APRS_PATH_COUNT] = {"no digipeater", "via WIDE1-1",
                                                        "via WIDE1-1,WIDE2-1", "via WIDE2-1"};
        snprintf(pos, sizeof(pos), "%s", pl[cur & 0x03]);
    }
    else if(sid == V_APBCN)
#ifdef PLATFORM_RD55
        snprintf(pos, sizeof(pos), (cur >= APRS_BCN_N) ? "by speed and turns (GPS)"
                                   : cur ? "sent on the APRS channel" : "beacon by hand only");
#else
        snprintf(pos, sizeof(pos), cur ? "beacon on APRS freq. only" : "beacon by hand only");
#endif
    else if(isPwrItem(sid))
    {
        static const char *const pwV[3] = {"5W", "10W", "25W"};
        static const char *const pwU[3] = {"5W", "10W", "22W"};
        static const char *const pwC[3] = {"1W", "2.5W", "7W"}; /* 26-30 MHz */
        freq_t tf = state.channel.tx_frequency;
        const char *const *pw = (tf < 100000000) ? pwC : (tf < 300000000) ? pwV : pwU;
        const char *b = (tf < 100000000) ? "CB" : (tf < 300000000) ? "VHF" : "UHF";
        const char *w = pw[sid - V_PWRL];
        if(!ui->v6_edit)            snprintf(pos, sizeof(pos), "MENU: %s %s carrier", b, w);
        else if(aprstx_calOn() && (tf < 100000000))
        {
            uint8_t radio_rm08TxApc(void);
            snprintf(pos, sizeof(pos), "%s %s A%02X ON AIR ^v", b, w, (unsigned) radio_rm08TxApc());
        }
        else if(aprstx_calOn())     snprintf(pos, sizeof(pos), "%s %s ON AIR  ^v trim", b, w);
        else                        snprintf(pos, sizeof(pos), "carrier off (60 s/no TX)");
    }
#ifdef PLATFORM_RD55
    else if(sid == V_CHAPRS)
    {
        /* the tile only has room for the frequency: the power of the APRS
         * frames is given here */
        uint32_t pw = cps_rd55_aprsTxPower();
        if(cps_rd55_aprsTxFreq() < 300000000)
            snprintf(pos, sizeof(pos), "APRS TX power: %s",
                     (pw >= 4000) ? "H 25W" : (pw >= 2000) ? "M 10W" : "L 5W");
        else
            snprintf(pos, sizeof(pos), "APRS TX power: %s",
                     (pw >= 4000) ? "H 22W" : (pw >= 2000) ? "M 10W" : "L 5W");
    }
#endif
    else if(sid == V_APDIGI)
    {
        /* what it repeats, and what it has done since power on */
        if(cur == 0) snprintf(pos, sizeof(pos), "digipeater off");
        else
        {
            uint32_t rpt = 0, dup = 0;
            aprstx_digiStats(&rpt, &dup);
            snprintf(pos, sizeof(pos), "up to WIDE%ld: %lu rpt, %lu dup",
                     (long) cur, (unsigned long) rpt, (unsigned long) dup);
        }
    }
    else if(sid == V_APKISS)
        snprintf(pos, sizeof(pos), cur ? "USB TNC, until power-off" : "KISS TNC on USB: off");
    else if(sid == V_TONEHZ)
        snprintf(pos, sizeof(pos), "tone of the 1750 key");
    else if(sid == V_AMGAIN)
        snprintf(pos, sizeof(pos), "AM + ACARS, 2 dB/step");
    else if(sid == V_APCAL)
    {
        if(!ui->v6_edit)            snprintf(pos, sizeof(pos), "MENU: 2200 Hz tone on air");
        else if(aprstx_calOn())     snprintf(pos, sizeof(pos), "2200 Hz ON AIR  ^v gain");
        else                        snprintf(pos, sizeof(pos), "tone off (60 s / no TX)");
    }
    else if(sid == V_APLVL)
        snprintf(pos, sizeof(pos), "TX deviation, level %ld/15", (long) cur);
    else if(sid == V_M_APRS)
        snprintf(pos, sizeof(pos), "RX, beacon, settings");
    else if(sid == V_APRSRX)
        snprintf(pos, sizeof(pos), "MENU: APRS receive mode");
    else if(isAction(sid))
        snprintf(pos, sizeof(pos), "MENU: open");
    else
    {
        itemFormat(sid, ui->v6_edit ? ui->v6_val : itemGet(sid), v, sizeof(v));
        snprintf(pos, sizeof(pos), "%s", v);
    }
    /* the calibration items need the whole line for their explanation */
    bool longHint = (sid == V_FRCALI) || (sid == V_DMRCAL) || (sid == V_DBMV) || (sid == V_DBMU) ||
                    (sid == V_BATCAL) || (sid == V_SQLMES) || (sid == V_FLOCK) ||
                    (sid == V_APRSFM) || (sid == V_APRSBL) || (sid == V_AFSPEC) || (sid == V_DUALW) || (sid == V_SCAN) || (sid == V_DECBIP) || (sid == V_DECPOP) || (sid == V_VFODEC) ||
                    (sid == V_BATTXT) || ((sid >= V_KF1S) && (sid <= V_KP2L)) ||
                    (sid == V_MICG) || (sid == V_MICAGC) || (sid == V_AMBE) || (sid == V_MARGX) || (sid == V_MARGY) ||
                    (sid == V_APSEND) || (sid == V_APCALL) || (sid == V_APBCN) || (sid == V_APLVL) ||
                    (sid == V_APPATH) || (sid == V_M_APRS) || (sid == V_APRSRX) || (sid == V_APCAL) || isPwrItem(sid) ||
                    (sid == V_APDIGI) || (sid == V_APKISS) || (sid == V_SSTVTX) || (sid == V_SSTVIMG) || (sid == V_BTPROBE) || (sid == V_BT) || (sid == V_M_SSTV) ||
                    ((sid >= V_M_BT) && (sid <= V_BTSPK)) ||
                    (sid == V_SSTVRX) || (sid == V_SSTVVIEW) || (sid == V_SSTVBAND) ||
                    (isPosItem(sid) && ui->v6_edit);
    #ifdef PLATFORM_RM08
    rm08_fbMode = longHint ? 2 : 1;    /* tiles; a long hint takes the whole line */
    #endif
    th_hint(pos, longHint ? NULL : ui->v6_edit ? "^v MENU:ok" : (isAction(sid) ? NULL : "MENU:edit"));
    th_pageDots(page, pages);
}

/* ------------------------------------------------------------------------
 * Squelch measurement (Service -> SqlMes): noise and RSSI over ~14 s,
 * thresholds of the current level, UP/DOWN change the level live.
 * --------------------------------------------------------------------- */

#define SQ_HIST  148
static uint8_t   sqNoise[SQ_HIST];
static int8_t    sqRssi[SQ_HIST];
static uint8_t   sqOpen[SQ_HIST];
static uint16_t  sqN = 0, sqHead = 0;
static long long sqLast = 0;

/* Recovery time of the noise reading: from the moment it starts rising
 * after a signal (3 units above its minimum) to its return near the hiss
 * level (hiss - 2). The hiss level is averaged while no signal is there. */
static uint16_t  sqHiss    = 0;       /* x4 */
static uint8_t   sqState   = 0;       /* 0 hiss, 1 signal, 2 rising */
static uint8_t   sqMin     = 255;
static long long sqRiseAt  = 0;
static int32_t   sqRecovMs = -1;

static void sqRecovery(uint8_t n, long long now)
{
    if(sqHiss == 0) sqHiss = (uint16_t) n * 4;
    uint8_t hiss = (uint8_t) (sqHiss / 4);
    switch(sqState)
    {
        case 0:
            if(n + 8 <= hiss) { sqState = 1; sqMin = n; }
            else sqHiss = (uint16_t) ((sqHiss * 7 + n * 4) / 8);
            break;
        case 1:
            if(n < sqMin) sqMin = n;
            if(n >= sqMin + 3) { sqState = 2; sqRiseAt = now; }
            break;
        default:
            if(n <= sqMin + 1) { sqState = 1; break; }       /* signal back */
            if(n + 2 >= hiss)
            {
                sqRecovMs = (int32_t) (now - sqRiseAt);
                sqState   = 0;
            }
            break;
    }
}

void v6_drawSqlMes(ui_state_t *ui)
{
    (void) ui;
    long long now = getTick();
    if((now - sqLast) >= 100)
    {
        sqLast = now;
        sqNoise[sqHead] = last_state.noise;
        sqRssi[sqHead]  = (int8_t) ((last_state.rssi < -127) ? -127 : last_state.rssi);
        sqOpen[sqHead]  = rtx_rxSquelchOpen() ? 1 : 0;
        sqHead = (sqHead + 1) % SQ_HIST;
        if(sqN < SQ_HIST) sqN++;
        sqRecovery(last_state.noise, now);
    }

    gfx_clearScreen();
    th_setColor(th_catColor(5));
    th_statusBar("SQUELCH", false);

    /* the graph loses height with Marg V and its oldest samples with Marg H */
    const int16_t gx = 6, gy = TH_STATUS_H + 4;
    const int16_t gh = (int16_t) (52 - (CONFIG_SCREEN_HEIGHT - SCREEN_H));
    const int16_t gw = (SCREEN_W - 12 < SQ_HIST) ? (int16_t) (SCREEN_W - 12) : SQ_HIST;
    th_panel_(gx - 2, gy - 2, gw + 4, gh + 4, th_panel, th_edge, true);

    /* time grid: a tick every second, longer every 5 s (newest at right) */
    for(int t = 0; t * 10 < gw; t++)
    {
        int16_t x = gx + gw - 1 - t * 10;
        uint16_t h = ((t % 5) == 0) ? 4 : 2;
        point_t k = {x, (int16_t) (gy + gh - h)};
        gfx_drawRect(k, 1, h, th_edge, true);
    }

    /* noise scale 0..80, thresholds of the level */
    uint8_t lvl = last_state.settings.sqlLevel;
    if(lvl > 0)
    {
        int thr = rtx_squelchThreshold(lvl);
        int16_t yo = gy + gh - 1 - (int16_t) ((thr - 1) * gh / 80);
        int16_t yc = gy + gh - 1 - (int16_t) ((thr + 2) * gh / 80);
        point_t a = {gx, yo}; gfx_drawRect(a, gw, 1, th_amber, true);
        point_t c = {gx, yc}; gfx_drawRect(c, gw, 1, th_alert, true);
    }
    for(uint16_t k = 0; k < sqN; k++)
    {
        uint16_t idx = (sqHead + SQ_HIST - sqN + k) % SQ_HIST;
        int16_t age = (int16_t) (sqN - 1 - k);
        if(age >= gw) continue;
        int16_t x = (int16_t) (gx + gw - 1 - age);
        int n = sqNoise[idx] > 80 ? 80 : sqNoise[idx];
        point_t p = {x, (int16_t) (gy + gh - 1 - (n * gh / 80))};
        gfx_setPixel(p, th_accent);
        int r = sqRssi[idx] + 130;
        if(r < 0) r = 0;
        if(r > 80) r = 80;
        point_t q = {x, (int16_t) (gy + gh - 1 - (r * gh / 80))};
        gfx_setPixel(q, th_ok);
        point_t st = {x, (int16_t) (gy + gh + 3)};
        gfx_drawRect(st, 1, 2, sqOpen[idx] ? th_ok : th_edge, true);
    }

    char s[32];
    int16_t y = gy + gh + 17;
    snprintf(s, sizeof(s), "N %u", last_state.noise);
    th_textL(4, y, FONT_SIZE_8PT, th_accent, s);
    snprintf(s, sizeof(s), "%d dBm", (int) last_state.rssi);
    th_textR(SCREEN_W - 4, y, FONT_SIZE_8PT, th_ok, s);
    y += 12;
    bool op = rtx_rxSquelchOpen();
    int thr = rtx_squelchThreshold(lvl);
    if(lvl == 0)
        snprintf(s, sizeof(s), "SQL 0 always open");
    else
        snprintf(s, sizeof(s), "SQL %u %s <%d / >%d", lvl,
                 ((last_state.channel.mode == OPMODE_FM) &&
                  (last_state.channel.bandwidth == BW_12_5)) ? "N" : "W",
                 thr - 1, thr + 1);
    th_textL(4, y, FONT_SIZE_6PT, th_text, s);
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, op ? th_ok : th_dim, op ? "OPEN" : "shut");
    y += 11;
    snprintf(s, sizeof(s), "hiss %u", sqHiss / 4);
    th_textL(4, y, FONT_SIZE_6PT, th_dim, s);
    if(sqRecovMs >= 0)
        snprintf(s, sizeof(s), "recup %ld.%ld s", (long) (sqRecovMs / 1000), (long) ((sqRecovMs % 1000) / 100));
    else if(sqState == 2)
        snprintf(s, sizeof(s), "recup ...");
    else
        snprintf(s, sizeof(s), "recup --");
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_amber, s);

    th_hint(NULL, "^v:SQL  EXIT");
    th_textL(3, SCREEN_H - 2, FONT_SIZE_6PT, th_accent, "noise");
    th_textL(36, SCREEN_H - 2, FONT_SIZE_6PT, th_ok, "rssi");
}

/* ------------------------------------------------------------------------
 * AMBE+2 codec test (Service -> AMBE): "parrot", MENU records the
 * microphone through the DMR encoder, MENU again plays the decoded frames on
 * the speaker. Nothing is transmitted. UP / DOWN change the mic gain.
 * --------------------------------------------------------------------- */

/* ------------------------------------------------------------------------
 * DMR reception test (Modes -> DMR RX): the VFO frequency in DMR, what the
 * HR_C6000 reports, the last call, voice played through the AMBE+2 codec.
 * --------------------------------------------------------------------- */

#ifndef CONFIG_NO_DMR
/*
 * Plain DMR screen: frequency and RSSI, the transmission or the call being
 * received (caller, destination), colour code / slot, reception quality or
 * microphone level, own ID and destination from Menu -> Modes.
 */
static void drawDmrPlain(const dmrRxInfo_t *d)
{
    char s[40];
    gfx_clearScreen();
    th_setColor(th_rgb(255, 150, 40));
    th_statusBar("DMR", false);

    int16_t y = TH_STATUS_H + 11;
    freq_t f = last_state.channel.rx_frequency;
    snprintf(s, sizeof(s), "%lu.%05lu", (unsigned long) (f / 1000000u),
             (unsigned long) ((f % 1000000u) / 10u));
    th_textL(4, y, FONT_SIZE_6PT, th_text, s);
    snprintf(s, sizeof(s), "%d dBm", (int) last_state.rssi);
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_dim, s);

    uint32_t myId = dmr_cfgId(&last_state.settings);
    uint32_t myTg = last_state.dmr_dst;
    bool     priv = last_state.dmr_priv;
    const int16_t xc = SCREEN_W / 2;

    /* main line: transmitting / caller / listening */
    y += 22;
    if(d->txState != 0)
    {
        snprintf(s, sizeof(s), "TX %s%lu", priv ? "" : "TG ", (unsigned long) d->txDst);
        th_textC(xc, y, FONT_SIZE_10PT, th_alert, s);
    }
    else if(ambe_status() != AMBE_OK)
    {
        th_textC(xc, y, FONT_SIZE_8PT, th_warn, "no AMBE codec");
    }
    else if(d->srcId != 0)
    {
        snprintf(s, sizeof(s), "%lu", (unsigned long) d->srcId);
        th_textC(xc, y, FONT_SIZE_10PT, d->inCall ? th_ok : th_dim, s);
    }
    else
    {
        th_textC(xc, y, FONT_SIZE_8PT, th_dim, d->hw ? "listening" : "no HR_C6000");
    }

    /* second line: destination of the call / own ID while transmitting */
    y += 16;
    if(d->txState != 0)
        snprintf(s, sizeof(s), "from %lu", (unsigned long) d->txId);
    else if(d->srcId != 0)
        snprintf(s, sizeof(s), "%s%s%lu", d->inCall ? "" : "last: ",
                 (d->flco == 3) ? "> " : "> TG ", (unsigned long) d->dstId);
    else
        s[0] = '\0';
    th_textC(xc, y, FONT_SIZE_8PT, (d->txState != 0) ? th_text : th_accent, s);

    /* colour code / slot, then quality or microphone */
    y += 15;
    snprintf(s, sizeof(s), "CC%u TS%u", dmrrx_cc(), last_state.dmr_ts);
    th_textL(4, y, FONT_SIZE_6PT, th_accent, s);
    if(d->txState != 0)
    {
        snprintf(s, sizeof(s), "mic %u", d->txRms);
        th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_amber, s);
    }
    else if(d->played > 0)
    {
        uint32_t pc = (100u * d->fecBad) / ((d->played > 0) ? d->played : 1);
        snprintf(s, sizeof(s), "Q%u%%  FEC%lu%%", d->rxPct, (unsigned long) pc);
        th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, (pc < 10) ? th_ok : th_warn, s);
    }

    /* own setup, or why the last PTT was refused */
    y += 12;
    if((d->txState == 0) && (d->txErr != 0))
    {
        static const char *const txE[8] = {"", "PTT: no DMR ID (Channels)", "PTT: receiver busy",
                                           "TX: chip silent", "TX: time-out 180 s",
                                           "TX: no codec", "TX: no I2S clock",
                                           "PTT: no repeater"};
        th_textL(4, y, FONT_SIZE_6PT, th_warn, txE[(d->txErr < 8) ? d->txErr : 0]);
    }
    else
    {
        if(myId != 0)
            snprintf(s, sizeof(s), "ID %lu > %s%lu", (unsigned long) myId, priv ? "" : "TG",
                     (unsigned long) myTg);
        else
            snprintf(s, sizeof(s), "no DMR ID (Menu > Channels)");
        th_textL(4, y, FONT_SIZE_6PT, (myId != 0) ? th_dim : th_warn, s);
    }

    th_hint(NULL, "PTT:TX  0:details  EXIT");
}
#endif /* CONFIG_NO_DMR */

/* Record of a freeze (core/crumbs.h), shown at boot after a watchdog reset:
 * where each thread was, the interrupted PC and the interrupt state */
void v6_drawCrumbs(void)
{
    static const char *const who[CR_N] = {"UI", "RTX", "DEV", "DMR", "AUD"};
    const uint32_t *r = crumbs_record();
    char s[40];
    gfx_clearScreen();
    th_setColor(th_rgb(255, 60, 80));
    th_statusBar("FREEZE", false);

    int16_t y = TH_STATUS_H + 9;
    snprintf(s, sizeof(s), "%s t=%lu R%02lX", (r[0] == 1) ? "watch 6s" : "IWDG 10s",
             (unsigned long) r[17], (unsigned long) (r[20] >> 24));
    th_textL(3, y, FONT_SIZE_6PT, th_warn, s);
    y += 9;
    snprintf(s, sizeof(s), "PC %08lX LR %08lX", (unsigned long) r[6], (unsigned long) r[7]);
    th_textL(3, y, FONT_SIZE_6PT, th_text, s);
    y += 9;
    snprintf(s, sizeof(s), "PSR %08lX IC %08lX", (unsigned long) r[8], (unsigned long) r[11]);
    th_textL(3, y, FONT_SIZE_6PT, th_text, s);
    for(int i = 0; i < CR_N; i++)
    {
        if((i & 1) == 0) y += 9;
        snprintf(s, sizeof(s), "%s %lu %lu", who[i], (unsigned long) (r[1 + i] >> 24),
                 (unsigned long) (r[1 + i] & 0xFFFFFFu));
        th_textL((i & 1) ? 82 : 3, y, FONT_SIZE_6PT, th_accent, s);
    }
    snprintf(s, sizeof(s), "TS %lu", (unsigned long) r[9]);
    th_textL(82, y, FONT_SIZE_6PT, th_dim, s);
    y += 9;
    snprintf(s, sizeof(s), "SYS %lu SCR %08lX", (unsigned long) r[10], (unsigned long) r[12]);
    th_textL(3, y, FONT_SIZE_6PT, th_dim, s);
    y += 9;
    snprintf(s, sizeof(s), "P %08lX %08lX", (unsigned long) r[13], (unsigned long) r[14]);
    th_textL(3, y, FONT_SIZE_6PT, th_dim, s);
    y += 9;
    snprintf(s, sizeof(s), "A %08lX %08lX", (unsigned long) r[15], (unsigned long) r[16]);
    th_textL(3, y, FONT_SIZE_6PT, th_dim, s);
    y += 9;
    snprintf(s, sizeof(s), "P2 %08lX K %08lX", (unsigned long) r[18], (unsigned long) r[19]);
    th_textL(3, y, FONT_SIZE_6PT, th_dim, s);
    th_hint(NULL, "photo, key: FM");
}

/* ------------------------------------------------------------------------
 * PCT_Report "ADRASEC" position request (rtx/aprsmsg.h): sticky coordinate
 * screen, decimal and degrees / minutes / seconds, the distance and bearing
 * from here when the radio knows its own position. EXIT alone closes it.
 * --------------------------------------------------------------------- */

/* 1e-5 degrees -> "D MM SS.s H" */
static void adrDms(char *o, size_t cap, int32_t e5, char pos, char neg)
{
    long v   = (e5 < 0) ? -(long) e5 : (long) e5;
    int  d   = (int) (v / 100000);
    long r   = v % 100000;
    long mx  = r * 60;                         /* arcmin * 1e5 */
    int  m   = (int) (mx / 100000);
    long sx  = (mx % 100000) * 60;             /* arcsec * 1e5 */
    int  s10 = (int) (sx / 10000);             /* arcsec * 10  */
    snprintf(o, cap, "%d %02d %02d.%d %c", d, m, s10 / 10, s10 % 10,
             (e5 < 0) ? neg : pos);
}

static void adrDec(char *o, size_t cap, int32_t e5)
{
    long v = (e5 < 0) ? -(long) e5 : (long) e5;
    snprintf(o, cap, "%s%ld.%05ld", (e5 < 0) ? "-" : "", v / 100000, v % 100000);
}

void v6_drawAdrasec(ui_state_t *ui)
{
    (void) ui;
    gfx_clearScreen();
    th_setColor(th_rgb(255, 80, 60));
    th_statusBar("PCT", false);

    aprsmsg_adr_t a;
    if(!aprsmsg_adrGet(&a))
    {
        th_textC(SCREEN_W / 2, 60, FONT_SIZE_6PT, th_dim, "no request");
        th_hint(NULL, "EXIT");
        return;
    }

    char s[28];
    int16_t y = TH_STATUS_H + 12;
    if(a.hasDist)
        snprintf(s, sizeof(s), "ADRASEC %lu.%lukm %03u",
                 (unsigned long) (a.dist_m / 1000),
                 (unsigned long) ((a.dist_m % 1000) / 100), a.brg);
    else
        snprintf(s, sizeof(s), "ADRASEC de %.9s", a.src);
    th_textC(SCREEN_W / 2, y, FONT_SIZE_8PT, th_amber, s);

    th_panel_(4, (int16_t) (y + 6), SCREEN_W - 8, 72, th_panel, th_edge, true);
    y += 19;
    adrDms(s, sizeof(s), a.lat_e5, 'N', 'S');
    th_textC(SCREEN_W / 2, y, FONT_SIZE_8PT, th_text, s);
    y += 13;
    adrDec(s, sizeof(s), a.lat_e5);
    th_textC(SCREEN_W / 2, y, FONT_SIZE_6PT, th_dim, s);
    y += 18;
    adrDms(s, sizeof(s), a.lon_e5, 'E', 'W');
    th_textC(SCREEN_W / 2, y, FONT_SIZE_8PT, th_text, s);
    y += 13;
    adrDec(s, sizeof(s), a.lon_e5);
    th_textC(SCREEN_W / 2, y, FONT_SIZE_6PT, th_dim, s);

    snprintf(s, sizeof(s), "de %.9s   EXIT", a.src);
    th_hint(NULL, s);
}

/* ------------------------------------------------------------------------
 * Callsign directory + free messages (Modes -> APRS -> Message): eight
 * stored callsigns; MENU on one opens the text editor and the message goes
 * out with the ack machine of the reports. # edits the callsign of the
 * slot (MENU on an empty slot does too), * clears it, EXIT leaves.
 * --------------------------------------------------------------------- */

static void msgDirEditCall(ui_state_t *ui)
{
    snprintf(ui->bn_buf, sizeof(ui->bn_buf), "%.9s", aprsmsg_dirEntry(ui->dir_sel));
    ui->bn_cur = (uint8_t) strlen(ui->bn_buf);
    if(ui->bn_cur >= APRSMSG_TO_LEN) ui->bn_cur = APRSMSG_TO_LEN - 1;
    ui->bn_key     = 0;
    ui->bn_call    = false;
    ui->bn_chan    = false;
    ui->bn_text    = false;
    ui->bn_msgto   = false;
    ui->bn_dircall = true;
    ui->bn_freemsg = false;
    state.ui_screen = MENU_BOOTNAME;
}

bool v6_msgDirKey(ui_state_t *ui, kbd_msg_t msg)
{
    if(msg.keys == 0) return true;
    if(msg.keys & KEY_ESC) return false;

    if(msg.keys & (KEY_UP | KNOB_LEFT))
        ui->dir_sel = (uint8_t) ((ui->dir_sel + APRSMSG_DIR_N - 1) % APRSMSG_DIR_N);
    else if(msg.keys & (KEY_DOWN | KNOB_RIGHT))
        ui->dir_sel = (uint8_t) ((ui->dir_sel + 1) % APRSMSG_DIR_N);
    else if(msg.keys & KEY_HASH)
        msgDirEditCall(ui);
    else if(msg.keys & KEY_STAR)
        aprsmsg_dirSet(ui->dir_sel, "");
    else if(msg.keys & KEY_ENTER)
    {
        if(aprsmsg_dirEntry(ui->dir_sel)[0] <= ' ')
        {
            msgDirEditCall(ui);            /* empty slot: its callsign first */
            return true;
        }
        /* write the message, prefilled with the last one sent */
        snprintf(ui->bn_buf, sizeof(ui->bn_buf), "%.28s", aprsmsg_freeText());
        ui->bn_cur = (uint8_t) strlen(ui->bn_buf);
        if(ui->bn_cur >= APRSMSG_TXT_LEN) ui->bn_cur = APRSMSG_TXT_LEN - 1;
        ui->bn_key     = 0;
        ui->bn_call    = false;
        ui->bn_chan    = false;
        ui->bn_text    = false;
        ui->bn_msgto   = false;
        ui->bn_dircall = false;
        ui->bn_freemsg = true;
        state.ui_screen = MENU_BOOTNAME;
    }
    return true;
}

void v6_drawMsgDir(ui_state_t *ui)
{
    gfx_clearScreen();
    th_setColor(th_rgb(0, 224, 255));
    th_statusBar("MESSAGES", false);

    char s[28];
    int16_t y = TH_STATUS_H + 4;
    th_panel_(2, y, SCREEN_W - 4, (int16_t) (APRSMSG_DIR_N * 11 + 6),
              th_panel, th_edge, true);
    y += 10;
    for(uint8_t i = 0; i < APRSMSG_DIR_N; i++)
    {
        const char *c = aprsmsg_dirEntry(i);
        bool sel = (i == ui->dir_sel);
        if(sel)
        {
            point_t r = {4, (int16_t) (y - 8)};
            gfx_drawRect(r, SCREEN_W - 8, 10, th_mix(th_bg, th_color(), 80), true);
        }
        snprintf(s, sizeof(s), "%u", (unsigned) (i + 1));
        th_textL(8, y, FONT_SIZE_6PT, th_dim, s);
        th_textL(22, y, FONT_SIZE_6PT,
                 (c[0] > ' ') ? (sel ? th_text : th_dim) : th_dim,
                 (c[0] > ' ') ? c : "---");
        y = (int16_t) (y + 11);
    }

    /* state of the message on the air, with its recipient */
    if((aprsmsg_state() != APRSMSG_IDLE) && (aprsmsg_kind() == APRSMSG_K_FREE))
    {
        const char *st = (aprsmsg_state() == APRSMSG_ACK) ? "ACK" :
                         (aprsmsg_state() == APRSMSG_FAIL) ? "no ack" : "";
        if(st[0] != '\0')
            snprintf(s, sizeof(s), "#%02u %s %.9s", aprsmsg_seq(), st, aprsmsg_curTo());
        else
            snprintf(s, sizeof(s), "#%02u %u/3 %.9s", aprsmsg_seq(),
                     aprsmsg_tries(), aprsmsg_curTo());
        th_textL(4, (int16_t) (y + 4), FONT_SIZE_6PT, th_amber, s);
    }

    th_hint("MENU:msg #:call *:raz", "EXIT");
}

/* ------------------------------------------------------------------------
 * "Send report" wizard (Modes -> APRS -> Report), as on the UV-K1: one
 * digit for the 121.5 MHz signal (0 = beacon not heard, the message goes
 * out at once with "Dir: KO"), then the bearing 0-359 (digits, or UP/DOWN
 * around the preset), MENU sends, EXIT cancels.
 * --------------------------------------------------------------------- */

bool v6_reportKey(ui_state_t *ui, kbd_msg_t msg)
{
    if(msg.keys == 0) return true;
    if(msg.keys & KEY_ESC) return false;

    if(ui->rpt_step == 1)
    {
        if(input_isNumberPressed(msg) && !msg.long_press)
        {
            uint8_t d = input_getPressedNumber(msg);
            aprsmsg_setSig(d);
            if(d == 0)
            {
                aprsmsg_start121();          /* not heard: no bearing asked */
                return false;
            }
            ui->rpt_step = 2;
            ui->rpt_ndig = 0;
        }
        return true;
    }

    /* step 2: the bearing */
    if(input_isNumberPressed(msg) && !msg.long_press)
    {
        uint8_t d = input_getPressedNumber(msg);
        uint16_t v = (ui->rpt_ndig == 0) ? d
                   : (uint16_t) (ui->rpt_dir * 10 + d);
        if(v > 359) v = d;                   /* a fourth digit starts over  */
        ui->rpt_dir = v;
        if(ui->rpt_ndig < 3) ui->rpt_ndig++;
    }
    else if(msg.keys & (KEY_UP | KNOB_LEFT))
        ui->rpt_dir = (uint16_t) ((ui->rpt_dir + 1) % 360);
    else if(msg.keys & (KEY_DOWN | KNOB_RIGHT))
        ui->rpt_dir = (uint16_t) ((ui->rpt_dir + 359) % 360);
    else if(msg.keys & KEY_STAR)
    {
        ui->rpt_dir  = 0;
        ui->rpt_ndig = 0;
    }
    else if(msg.keys & KEY_ENTER)
    {
        aprsmsg_setDir(ui->rpt_dir);
        aprsmsg_start121();
        return false;
    }
    return true;
}

void v6_drawReportWiz(ui_state_t *ui)
{
    gfx_clearScreen();
    th_setColor(th_rgb(255, 80, 60));
    th_statusBar("REPORT 121", false);

    char s[28];
    int16_t y = TH_STATUS_H + 14;
    th_panel_(4, (int16_t) (y - 4), SCREEN_W - 8, 58, th_panel, th_edge, true);

    if(ui->rpt_step == 1)
    {
        th_textC(SCREEN_W / 2, (int16_t) (y + 10), FONT_SIZE_8PT, th_text,
                 "Signal 0-9 ?");
        th_textC(SCREEN_W / 2, (int16_t) (y + 26), FONT_SIZE_6PT, th_dim,
                 "0 = pas entendue");
        th_textC(SCREEN_W / 2, (int16_t) (y + 38), FONT_SIZE_6PT, th_dim,
                 "(le report part aussitot)");
        snprintf(s, sizeof(s), "vers %.9s", aprsmsg_to());
        th_hint(s, "EXIT");
        return;
    }

    snprintf(s, sizeof(s), "S: %u   Dir ?", aprsmsg_sig());
    th_textC(SCREEN_W / 2, (int16_t) (y + 10), FONT_SIZE_8PT, th_text, s);
    snprintf(s, sizeof(s), "%03u", ui->rpt_dir);
    th_textC(SCREEN_W / 2, (int16_t) (y + 28), FONT_SIZE_9PT, th_amber, s);
    th_textC(SCREEN_W / 2, (int16_t) (y + 42), FONT_SIZE_6PT, th_dim,
             "0-9  ^v  *: 000");
    th_hint("MENU: envoyer", "EXIT");
}

#ifndef CONFIG_NO_DMR
void v6_drawDmrRx(ui_state_t *ui)
{
    char s[40];
    dmrRxInfo_t d = dmrrx_info();
    if(!ui->dmrDebug)
    {
        drawDmrPlain(&d);
        return;
    }

    gfx_clearScreen();
    th_setColor(th_rgb(255, 150, 40));
    th_statusBar("DMR RX", false);

    int16_t y = TH_STATUS_H + 11;
    freq_t f = last_state.channel.rx_frequency;
    snprintf(s, sizeof(s), "%lu.%05lu %+ldHz", (unsigned long) (f / 1000000u),
             (unsigned long) ((f % 1000000u) / 10u), (long) dmrrx_offset());
    th_textL(4, y, FONT_SIZE_6PT, dmrrx_offset() ? th_amber : th_text, s);
    snprintf(s, sizeof(s), "%d dBm", (int) last_state.rssi);
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_dim, s);

    y += 11;
    if(ambe_status() != AMBE_OK)
        snprintf(s, sizeof(s), "no AMBE codec");
    else if(d.srcId != 0)
        snprintf(s, sizeof(s), "%lu>%s%lu", (unsigned long) d.srcId,
                 (d.flco == 3) ? "" : "TG", (unsigned long) d.dstId);
    else
        snprintf(s, sizeof(s), "%s", d.hw ? "listening" : "no HR_C6000");
    th_textL(4, y, FONT_SIZE_6PT, d.inCall ? th_ok : th_amber, s);
    snprintf(s, sizeof(s), "CC%u/%u TS%u %s", dmrrx_cc(), d.cc, d.ts + 1, d.bsSync ? "BS" : "MS");
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_accent, s);

    dmrScanInfo_t sc = dmrrx_scanInfo();
    if(sc.running || sc.done)
    {
        /* scan of the setup variants: progress, then the best six */
        static const char *const pr[4] = {"RTX", "GD", "OF", "DMO"};
        static const char *const sl[3] = {"every", "alt", "once"};
        y += 11;
        if(sc.running)
            snprintf(s, sizeof(s), "SCAN %u/%u  keep transmitting", sc.idx + 1, sc.n);
        else
            snprintf(s, sizeof(s), "SCAN done, best kept  #:back");
        th_textL(4, y, FONT_SIZE_6PT, sc.running ? th_warn : th_ok, s);
        uint8_t used[6] = {0};
        for(int line = 0; line < 6; line++)
        {
            int best = -1;
            for(int k = 0; k < sc.n; k++)
            {
                if(used[k]) continue;
                if((best < 0) || (sc.res[k].voice > sc.res[best].voice) ||
                   ((sc.res[k].voice == sc.res[best].voice) && (sc.res[k].data > sc.res[best].data)))
                    best = k;
            }
            if(best < 0) break;
            used[best] = 1;
            const dmrScanResult_t *r = &sc.res[best];
            y += 11;
            static const char *const atS[3] = {"GD", "OF", "OF2"};
            (void) atS;
            if(r->profile == 3)
                snprintf(s, sizeof(s), "1F=%02X p%u v%u d%u r%u", r->r1f, r->slotMode & 1,
                         r->voice, r->data, r->deny);
            else
                snprintf(s, sizeof(s), "%s %02X %02X %s v%u d%u r%u", pr[r->profile % 4], r->cfg40,
                         r->rxCmd, sl[r->slotMode % 3], r->voice, r->data, r->deny);
            th_textL(4, y, FONT_SIZE_6PT, (line == 0) ? th_ok : th_text, s);
        }
        th_hint(NULL, "5:scan  #:reset  EXIT");
        return;
    }

    y += 11;
    if(d.profile == 3)
    {
        /* timeslot edge -> thread (mean / max us), commands written by the
         * interrupt, left to the thread, interrupt write time */
        /* interrupts seen (the rtx thread alive), thread latency */
        /* interrupts (thread alive); playback: streams opened / refused,
         * frames the FEC could not correct */
        snprintf(s, sizeof(s), "t%lu fec%lu h%lu nf%lu cc%u", (unsigned long) d.tsInts,
                 (unsigned long) d.fecBad, (unsigned long) d.heals, (unsigned long) d.noFlag,
                 d.ccMode);
        th_textL(4, y, FONT_SIZE_6PT, th_dim, s);
    }
    else
    {
        snprintf(s, sizeof(s), "sys %lu ts %lu", (unsigned long) d.sysInts, (unsigned long) d.tsInts);
        th_textL(4, y, FONT_SIZE_6PT, th_dim, s);
        snprintf(s, sizeof(s), "52:%02X 5F:%02X", d.r52, d.r5f);
        th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_dim, s);
    }

    /* system flags per bit: 80 send rejected, 40 send start, 20 send end,
     * 10 post access, 08 data, 04 info, 02 abnormal, 01 physical layer */
    y += 11;
    snprintf(s, sizeof(s), "80:%lu 40:%lu 20:%lu 10:%lu", (unsigned long) d.flag[7],
             (unsigned long) d.flag[6], (unsigned long) d.flag[5], (unsigned long) d.flag[4]);
    th_textL(4, y, FONT_SIZE_6PT, th_dim, s);
    y += 11;
    snprintf(s, sizeof(s), "08:%lu 04:%lu 02:%lu 01:%lu 0:%lu", (unsigned long) d.flag[3],
             (unsigned long) d.flag[2], (unsigned long) d.flag[1], (unsigned long) d.flag[0],
             (unsigned long) d.fNone);
    th_textL(4, y, FONT_SIZE_6PT, th_dim, s);

    y += 11;
    snprintf(s, sizeof(s), "data %lu crc %lu", (unsigned long) d.rxData, (unsigned long) d.crcErr);
    th_textL(4, y, FONT_SIZE_6PT, th_text, s);
    snprintf(s, sizeof(s), "51:%02X s%u t%u", d.r51, d.lastSync, d.lastType);
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_dim, s);

    y += 11;
    snprintf(s, sizeof(s), "voice %lu lc %lu", (unsigned long) d.voice, (unsigned long) d.lcOk);
    th_textL(4, y, FONT_SIZE_6PT, th_ok, s);
    snprintf(s, sizeof(s), "play %lu drop %lu", (unsigned long) d.played, (unsigned long) d.dropped);
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, d.dropped ? th_warn : th_ok, s);

    y += 11;
    /* 1 slots, 3 0x40, 4 0x10, 5 0x06 */
    static const char *const slotTxt[3] = {"every", "alt", "once"};
    /* 1 slots, 3 reg 0x40, 4 reg 0x10, 5 reg 0x06, 0 reg 0x01, 6 GD77 */
    static const char *const profTxt[3] = {"RTX", "GD", "OF"};
    if(d.profile == 3)
    {
        /* official simplex: voice A (with sync) against B..F, slot parity */
        static const char *const atName[3] = {"GD", "OF", "OF2"};
        snprintf(s, sizeof(s), "%s%s%s A%lu BF%lu Q%u%% p%u", atName[(d.atProf & 3) % 3],
                 (d.atProf & 0x10) ? "+30" : "", (d.atProf & 0x20) ? "+05" : "",
                 (unsigned long) d.seqA,
                 (unsigned long) d.seqBF, d.rxPct, d.phase);
        th_textL(4, y, FONT_SIZE_6PT, th_amber, s);
        /* registers read back at the last "send rejected" */
        y += 11;
        /* last vocoder frame read (first bytes), all-zero / all-FF bursts,
         * slot command read back at the last "send rejected" */
        /* PA14 / PE13 as found (mode pull level) and the variant applied */
        /* (this line is under the key hint: left empty) */
        if(d.txState != 0)
        {
            /* transmitting: destination, bursts sent, frames encoded,
             * bursts without a frame ready, microphone level */
            snprintf(s, sizeof(s), "TX>%lu b%lu u%lu m%u k%lu", (unsigned long) d.txDst,
                     (unsigned long) d.txBursts, (unsigned long) d.txUnder, d.txRms,
                     (unsigned long) d.txEdges);
        }
        else if(d.txErr != 0)
        {
            static const char *const txE[8] = {"", "no DMR ID (Channels)", "receiver busy",
                                               "chip silent", "time-out 180 s",
                                               "codec", "no I2S clock", "no repeater"};
            snprintf(s, sizeof(s), "TX: %s b%lu", txE[(d.txErr < 8) ? d.txErr : 0],
                     (unsigned long) d.txBursts);
        }
        else
        {
            snprintf(s, sizeof(s), "84:%02X 86:%02X 88:%02X 90:%02X 98:%02X",
                     d.d84, d.d86, d.d88, d.d90, d.d98);
        }
        th_hint(NULL, s);
        return;
    }
    snprintf(s, sizeof(s), "%s %02X/%02X/%02X/%02X %s %02X %s", slotTxt[dmrrx_slotMode() % 3],
             d.cfg40, d.cfg10, d.cfg06, d.cfg01, profTxt[d.profile % 3], d.rxCmd,
             d.vspi ? "V2" : "V1");
    th_textL(4, y, FONT_SIZE_6PT, th_amber, s);

    th_hint(NULL, "1-5 7/9:Hz ^v:CC #:rst");
}

static int ambeDb(uint16_t v)
{
    if(v == 0) return -99;
    return (int) lroundf(20.0f * log10f((float) v / 32768.0f));
}

void v6_drawAmbe(ui_state_t *ui)
{
    (void) ui;
    char s[40];
    int  cs = ambe_status();
    parrotInfo_t p = ambe_parrotInfo();
    const char *mode = (p.mode == PARROT_RAW) ? "RAW" : "AMBE";

    gfx_clearScreen();
    th_setColor(th_rgb(255, 150, 40));
    th_statusBar("AMBE+2", false);

    int16_t y = TH_STATUS_H + 12;
    th_textL(4, y, FONT_SIZE_6PT, th_dim, "codec");
    if(cs == AMBE_OK)
    {
        /* "DM-1701 noCSV V02.06": the model would run into the label */
        const char *src = ambe_source();
        if(strncmp(src, "DM-1701 ", 8) == 0) src += 8;
        snprintf(s, sizeof(s), "OK %s", src);
        th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_ok, s);
    }
    else
    {
        /* first word of the area: FFFFFFFF = nothing written there,
         * 32424D41 = header found (then the CRC or an entry is wrong) */
        snprintf(s, sizeof(s), "%s %08lX", (cs == AMBE_BAD) ? "CORRUPT" : "ABSENT",
                 (unsigned long) ambe_areaWord(0));
        th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_alert, s);
    }

    /* big state line */
    y += 18;
    switch(p.state)
    {
        case PARROT_REC:
            snprintf(s, sizeof(s), "REC %s %u.%u s", mode, p.frames / 50, (p.frames % 50) / 5);
            th_textC(SCREEN_W / 2, y, FONT_SIZE_8PT, th_alert, s);
            break;
        case PARROT_PLAY:
            snprintf(s, sizeof(s), "PLAY %s %u.%u/%u.%u", mode, p.pos / 50, (p.pos % 50) / 5,
                     p.frames / 50, (p.frames % 50) / 5);
            th_textC(SCREEN_W / 2, y, FONT_SIZE_8PT, th_ok, s);
            break;
        case PARROT_ERR:
            th_textC(SCREEN_W / 2, y, FONT_SIZE_8PT, th_alert, p.err);
            break;
        default:
            th_textC(SCREEN_W / 2, y, FONT_SIZE_8PT, th_accent, "MENU:AMBE  1:RAW");
            break;
    }

    /* microphone level, -60..0 dBFS (frame RMS, peak as a tick) */
    y += 6;
    const int16_t bx = 6, bw = SCREEN_W - 12, bh = 6;
    th_panel_(bx - 1, y - 1, bw + 2, bh + 2, th_panel, th_edge, true);
    if(p.state == PARROT_REC)
    {
        int r = ambeDb(p.rms) + 60, k = ambeDb(p.peak) + 60;
        if(r < 0) r = 0;
        if(k < 0) k = 0;
        int w = (r * bw) / 60;
        for(int x = 0; x < w; x += 3)
        {
            point_t q = {(int16_t) (bx + x), y};
            gfx_drawRect(q, 2, bh, th_heat((uint8_t) ((x * 255) / bw)), true);
        }
        point_t q = {(int16_t) (bx + (k * bw) / 60 - 1), y};
        gfx_drawRect(q, 2, bh, th_text, true);
    }

    y += bh + 12;
    snprintf(s, sizeof(s), "rms %d dB", ambeDb(p.rms));
    th_textL(4, y, FONT_SIZE_6PT, th_text, s);
    snprintf(s, sizeof(s), "peak %d dB", ambeDb(p.peak));
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_text, s);
    y += 10;
    snprintf(s, sizeof(s), "noise %d", ambeDb(p.floor));
    th_textL(4, y, FONT_SIZE_6PT, th_warn, s);
    snprintf(s, sizeof(s), "voice %d", ambeDb(p.maxRms));
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_ok, s);
    y += 10;
    if(p.src == PARROT_SRC_I2S)
    {
        /* 2: source, measured frame rate (8000 expected), channel used */
        snprintf(s, sizeof(s), "I2S %u %c", p.rate, p.chan ? 'R' : 'L');
        th_textL(4, y, FONT_SIZE_6PT, th_accent, s);
        snprintf(s, sizeof(s), "L%d R%d", ambeDb(p.rmsL), ambeDb(p.rmsR));
        th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_dim, s);
    }
    else
    {
        snprintf(s, sizeof(s), "ADC dc %u", p.adcDc);
        th_textL(4, y, FONT_SIZE_6PT, th_accent, s);
        snprintf(s, sizeof(s), "%uK free", p.heapKb);
        th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, th_dim, s);
    }
    y += 10;
    /* 3: HR_C6000 codec routing during the recording, ^v: digital gain */
    static const char *const route[PARROT_ROUTES] = {"ATX", "DMR", "V86", "keep"};
    if((p.src == PARROT_SRC_I2S) && (p.e0 != PARROT_ROUTE_KEEP))
        snprintf(s, sizeof(s), "x%u %s %+ddB", ambe_parrotGainValue(p.gain), route[p.e0 % PARROT_ROUTES], p.micDb);
    else
        snprintf(s, sizeof(s), "x%u %s", ambe_parrotGainValue(p.gain), route[p.e0 % PARROT_ROUTES]);
    th_textL(4, y, FONT_SIZE_6PT, th_amber, s);
    if(p.lost > 0)
        snprintf(s, sizeof(s), "lost %u", p.lost);
    else
        snprintf(s, sizeof(s), "enc %u.%u dec %u.%u", p.encUs / 1000, (p.encUs % 1000) / 100,
                 p.decUs / 1000, (p.decUs % 1000) / 100);
    th_textR(SCREEN_W - 4, y, FONT_SIZE_6PT, p.lost ? th_warn : th_dim, s);

    th_hint(NULL, "MENU 1:RAW 2:src 3:route ^v");
}
#endif /* CONFIG_NO_DMR */

/* ------------------------------------------------------------------------
 * Boot name editor (Display -> BootNm): the name as on the boot screen,
 * digits type letters as on a phone (2 = ABC2...), UP / DOWN go through all
 * the characters, # moves on, * deletes, MENU saves, EXIT cancels. An empty
 * name brings back MULTIRX.
 * --------------------------------------------------------------------- */

static const char *const bnKeys[10] =
{
    " 0", "-./1", "ABC2", "DEF3", "GHI4", "JKL5", "MNO6", "PQRS7", "TUV8", "WXYZ9"
};
static const char bnAll[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-./";

/* Text of the APRS beacon (RD-55): capitals then small letters on each key,
 * more punctuation on 1 */
static const char *const bnKeysText[10] =
{
    " 0", "-./1,:!?@+", "ABCabc2", "DEFdef3", "GHIghi4", "JKLjkl5", "MNOmno6",
    "PQRSpqrs7", "TUVtuv8", "WXYZwxyz9"
};
static const char bnAllText[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"
                                "0123456789-./,:!?@+";

static uint8_t bnMax(const ui_state_t *ui)
{
#ifdef PLATFORM_RD55
    if(ui->bn_text) return RD55_APRS_TEXT_LEN;
#endif
    if(ui->bn_msgto || ui->bn_dircall) return APRSMSG_TO_LEN;
    if(ui->bn_freemsg) return APRSMSG_TXT_EDIT;
    return ui->bn_call ? CALL_LEN : BOOTNAME_LEN;
}

static void bnSet(ui_state_t *ui, char c)
{
    size_t n = strlen(ui->bn_buf);
    if(ui->bn_cur >= n)
    {
        ui->bn_buf[n] = c;
        ui->bn_buf[n + 1] = '\0';
    }
    else
        ui->bn_buf[ui->bn_cur] = c;
}

bool v6_bootNameKey(ui_state_t *ui, kbd_msg_t msg)
{
    if(msg.keys == 0) return true;
    long long now = getTick();
    size_t n = strlen(ui->bn_buf);

    if(msg.keys & KEY_ESC)
        return false;
#ifdef PLATFORM_RD55
    if((msg.keys & KEY_ENTER) && ui->bn_chan)
    {
        extern bool ui_chEditNameTake(const char *name);
        if(ui_chEditNameTake(ui->bn_buf)) return false;     /* asked by the channel table */
        chanSave(ui);
        return false;
    }
    if((msg.keys & KEY_ENTER) && ui->bn_text)
    {
        /* text of the APRS beacon, without the spaces around it */
        size_t m = strlen(ui->bn_buf), s0 = 0;
        while((m > 0) && (ui->bn_buf[m - 1] == ' ')) m--;
        while((s0 < m) && (ui->bn_buf[s0] == ' ')) s0++;
        ui->bn_buf[m] = '\0';
        rd55_aprsTextSet(ui->bn_buf + s0);
        ui->bn_text = false;
        return false;
    }
#endif
    if((msg.keys & KEY_ENTER) && ui->bn_dircall)
    {
        /* a directory callsign: letters, digits and the SSID dash */
        char c[APRSMSG_TO_LEN + 1];
        size_t k = 0;
        for(size_t i = 0; (ui->bn_buf[i] != '\0') && (k < APRSMSG_TO_LEN); i++)
        {
            char ch = ui->bn_buf[i];
            if(((ch >= 'A') && (ch <= 'Z')) || ((ch >= '0') && (ch <= '9')) ||
               (ch == '-'))
                c[k++] = ch;
        }
        c[k] = '\0';
        aprsmsg_dirSet(ui->dir_sel, c);    /* saved with the settings (NVM) */
        ui->bn_dircall = false;
        return false;
    }
    if((msg.keys & KEY_ENTER) && ui->bn_freemsg)
    {
        /* free message: sent as typed, without the spaces around it */
        size_t m = strlen(ui->bn_buf), s0 = 0;
        while((m > 0) && (ui->bn_buf[m - 1] == ' ')) m--;
        while((s0 < m) && (ui->bn_buf[s0] == ' ')) s0++;
        ui->bn_buf[m] = '\0';
        if(m > s0) aprsmsg_startFree(ui->dir_sel, ui->bn_buf + s0);
        ui->bn_freemsg = false;
        return false;
    }
    if((msg.keys & KEY_ENTER) && ui->bn_msgto)
    {
        /* recipient: letters, digits and the SSID dash, the rest dropped */
        char c[APRSMSG_TO_LEN + 1];
        size_t k = 0;
        for(size_t i = 0; (ui->bn_buf[i] != '\0') && (k < APRSMSG_TO_LEN); i++)
        {
            char ch = ui->bn_buf[i];
            if(((ch >= 'A') && (ch <= 'Z')) || ((ch >= '0') && (ch <= '9')) ||
               (ch == '-'))
                c[k++] = ch;
        }
        c[k] = '\0';
        aprsmsg_setTo(c);           /* saved by the settings thread (NVM)  */
        ui->bn_msgto = false;
            ui->bn_dircall = false;
            ui->bn_freemsg = false;
        return false;
    }
    if((msg.keys & KEY_ENTER) && ui->bn_call)
    {
        /* callsign: letters and digits only, the rest is dropped */
        char c[CALL_LEN + 1];
        size_t k = 0;
        for(size_t i = 0; (ui->bn_buf[i] != '\0') && (k < CALL_LEN); i++)
        {
            char ch = ui->bn_buf[i];
            if(((ch >= 'A') && (ch <= 'Z')) || ((ch >= '0') && (ch <= '9'))) c[k++] = ch;
        }
        memset(state.settings.callsign, 0, sizeof(state.settings.callsign));
        memcpy(state.settings.callsign, c, k);
        return false;
    }
    if(msg.keys & KEY_ENTER)
    {
        memset(state.settings.bootname, 0, sizeof(state.settings.bootname));
        size_t m = strlen(ui->bn_buf);
        while((m > 0) && (ui->bn_buf[m - 1] == ' ')) m--;
        size_t s0 = 0;
        while((s0 < m) && (ui->bn_buf[s0] == ' ')) s0++;
        /* MULTIRX itself is stored as "not set" */
        if((m > s0) && !((m - s0 == 7) && (strncmp(ui->bn_buf + s0, "MULTIRX", 7) == 0)))
            memcpy(state.settings.bootname, ui->bn_buf + s0, m - s0);
        return false;
    }

    if(input_isNumberPressed(msg) && !msg.long_press)
    {
        uint8_t k = input_getPressedNumber(msg);
        const char *set = (ui->bn_text || ui->bn_freemsg) ? bnKeysText[k] : bnKeys[k];
        bool again = (ui->bn_key == k + 1) && ((now - ui->bn_ts) < 1000);
        if(again)
            ui->bn_tap = (uint8_t) ((ui->bn_tap + 1) % strlen(set));
        else
        {
            /* the letter typed before is kept: move on to the next one */
            if((ui->bn_key != 0) && (ui->bn_cur + 1 < bnMax(ui)) && (ui->bn_cur < n))
                ui->bn_cur++;
            ui->bn_tap = 0;
        }
        bnSet(ui, set[ui->bn_tap]);
        ui->bn_key = (uint8_t) (k + 1);
        ui->bn_ts  = now;
        return true;
    }

    ui->bn_key = 0;
    if(msg.keys & (KEY_UP | KNOB_LEFT | KEY_DOWN | KNOB_RIGHT))
    {
        int dir = (msg.keys & (KEY_UP | KNOB_LEFT)) ? 1 : -1;
        char c = (ui->bn_cur < n) ? ui->bn_buf[ui->bn_cur] : ' ';
        const char *all = (ui->bn_text || ui->bn_freemsg) ? bnAllText : bnAll;
        const char *p = strchr(all, c);
        int i = p ? (int) (p - all) : 0;
        int na = (int) strlen(all);
        i = (i + dir + na) % na;
        if((ui->bn_cur >= n) && (i == 0)) i = (dir > 0) ? 1 : na - 1;   /* not a space at the end */
        bnSet(ui, all[i]);
    }
    else if(msg.keys & KEY_HASH)
    {
        if((ui->bn_cur < n) && (ui->bn_cur + 1 < bnMax(ui))) ui->bn_cur++;
    }
    else if(msg.keys & KEY_STAR)
    {
        if(ui->bn_cur < n)
            memmove(ui->bn_buf + ui->bn_cur, ui->bn_buf + ui->bn_cur + 1, n - ui->bn_cur);
        else if(n > 0)
        {
            ui->bn_buf[n - 1] = '\0';
            ui->bn_cur = (uint8_t) (n - 1);
        }
    }
    return true;
}

void v6_drawBootName(ui_state_t *ui)
{
    gfx_clearScreen();
    th_setColor(th_catColor(3));
    th_statusBar(ui->bn_dircall ? "CALLSIGN"
                 : (ui->bn_freemsg ? "MESSAGE"
                 : (ui->bn_msgto ? "MSG TO"
                 : (ui->bn_text ? "TEXT"
                 : (ui->bn_chan ? "CHANNEL" : (ui->bn_call ? "CALL" : "NAME"))))), false);

    int16_t y = TH_STATUS_H + 6;
    th_panel_(4, y, SCREEN_W - 8, 46, th_panel, th_color(), true);
    bool blink = ((getTick() / 400) % 2) == 0;
    if(ui->bn_buf[0] != '\0')
        ui_drawBootName((int16_t) (y + 31), ui->bn_buf, (int8_t) ui->bn_cur, blink);
    else
    {
        th_textC(SCREEN_W / 2, y + 22, FONT_SIZE_6PT, th_dim,
                 ui->bn_dircall ? "empty: slot cleared"
                 : (ui->bn_freemsg ? "empty: nothing sent"
                 : (ui->bn_msgto ? "empty: no reports"
                 : (ui->bn_text ? "empty: no text"
                 : (ui->bn_chan ? "empty: frequency" : (ui->bn_call ? "empty: no APRS TX" : "empty: MULTIRX"))))));
        if(blink)
        {
            point_t p = {SCREEN_W / 2 - 6, (int16_t) (y + 34)};
            gfx_drawRect(p, 12, 2, th_amber, true);
        }
    }

    char s[24];
    snprintf(s, sizeof(s), "%u/%u", (unsigned) strlen(ui->bn_buf), (unsigned) bnMax(ui));
    th_textR(SCREEN_W - 9, y + 43, FONT_SIZE_6PT, th_dim, s);
    th_textL(6, y + 60, FONT_SIZE_6PT, th_text, "0-9: letters  ^v: chars");
    th_textL(6, y + 73, FONT_SIZE_6PT, th_text, "#: next      *: delete");
    th_hint("MENU:save", "EXIT");
}
