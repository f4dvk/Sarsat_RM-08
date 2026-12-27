/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef UI_DEFAULT_H
#define UI_DEFAULT_H

#include <stdbool.h>
#include "core/state.h"
#include "core/graphics.h"
#include "interfaces/keyboard.h"
#include "core/input.h"
#include <stdint.h>
#include "core/event.h"
#include "hwconfig.h"
#include "core/ui.h"

// Maximum menu entry length
#define MAX_ENTRY_LEN 21
// Frequency digits
#define FREQ_DIGITS 7
// Time & Date digits
#define TIMEDATE_DIGITS 10
// Max number of UI events
#define MAX_NUM_EVENTS 16

enum uiScreen
{
    MAIN_VFO = 0,
    MAIN_VFO_INPUT,
    MAIN_MEM,
    MODE_VFO,
    MODE_MEM,
    MENU_TOP,
    MENU_BANK,
    MENU_CHANNEL,
    MENU_CONTACTS,
    MENU_GPS,
    MENU_SETTINGS,
    MENU_BACKUP_RESTORE,
    MENU_BACKUP,
    MENU_RESTORE,
    MENU_INFO,
    MENU_ABOUT,
    SETTINGS_TIMEDATE,
    SETTINGS_TIMEDATE_SET,
    SETTINGS_DISPLAY,
    SETTINGS_GPS,
    SETTINGS_RADIO,
    SETTINGS_M17,
    SETTINGS_FM,
    SETTINGS_ACCESSIBILITY,
    SETTINGS_RESET2DEFAULTS,
    SETTINGS_SARSAT,
    SETTINGS_AFGAIN,
    MAIN_SARSAT,
    SARSAT_NOUHF,
    MODES_LAUNCHER,
    MAIN_DECODER,
    MENU_HISTORY,                 /* cross-mode history of the last frames */
    MENU_SQLMES,
    MENU_BOOTNAME,
    MENU_AMBE,
    MENU_DMRRX,
    MENU_ADRASEC,                 /* PCT_Report position request, sticky  */
    MENU_RPTWIZ,                  /* "Send report" wizard: signal, bearing */
    MENU_MSGDIR,                  /* callsign directory + free messages   */
    MAIN_HF,                      /* RM-08: HF receiver, the SI4732 (ui_hf.c) */
    MAIN_SAT,                     /* RM-08: the satellites (ui_sat.c) */
    LOW_BAT,
    MENU_CHEDIT,                  /* a memory channel edited as a table (from ChList) */
};

enum SetRxTx
{
    SET_RX = 0,
    SET_TX
};

// This enum is needed to have item numbers that match
// menu elements even if some elements may be missing (GPS)
enum menuItems
{
    M_BANK = 0,
    M_CHANNEL,
    M_CONTACTS,
    M_SARSAT,
#ifdef CONFIG_GPS
    M_GPS,
#endif
    M_SETTINGS,
    M_INFO,
    M_ABOUT
};

enum settingsItems
{
    S_DISPLAY = 0,
#ifdef CONFIG_RTC
    S_TIMEDATE,
#endif
#ifdef CONFIG_GPS
    S_GPS,
#endif
    S_RADIO,
#ifdef CONFIG_M17
    S_M17,
#endif
    S_FM,
    S_AFGAIN,
    S_SARSAT,
    S_ACCESSIBILITY,
    S_RESET2DEFAULTS,
};

enum settingsSarsatItems
{
    SA_GAIN = 0,
};

enum settingsAfGainItems
{
    AG_ATTEN = 0,
    AG_DACTEST,
    AG_MEASURE,
};

enum backupRestoreItems
{
    BR_BACKUP = 0,
    BR_RESTORE
};

enum displayItems
{
#ifdef CONFIG_SCREEN_BRIGHTNESS
    D_BRIGHTNESS = 0,
#endif
#ifdef CONFIG_SCREEN_CONTRAST
    D_CONTRAST,
#endif
    D_TIMER,
    D_BATTERY
};

#ifdef CONFIG_GPS
enum settingsGPSItems
{
    G_ENABLED = 0,
#ifdef CONFIG_RTC
    G_SET_TIME,
    G_TIMEZONE
#endif
};
#endif

enum settingsAccessibilityItems
{
    A_MACRO_LATCH = 0,
    A_LEVEL,
    A_PHONETIC,
};

enum settingsRadioItems
{
    R_OFFSET,
    R_DIRECTION,
    R_STEP,
};

enum settingsM17Items
{
    M17_CALLSIGN = 0,
    M17_METATEXT,
    M17_CAN,
    M17_CAN_RX
};

enum settingsFMItems
{
    CTCSS_Tone,
    CTCSS_Enabled
};

/**
 * Struct containing a set of positions and sizes that get
 * calculated for the selected display size.
 * Using these parameters make the UI automatically adapt
 * To displays of different sizes
 */
typedef struct layout_t
{
    uint16_t hline_h;
    uint16_t top_h;
    uint16_t line1_h;
    uint16_t line2_h;
    uint16_t line3_h;
    uint16_t line3_large_h;
    uint16_t line4_h;
    uint16_t menu_h;
    uint16_t bottom_h;
    uint16_t bottom_pad;
    uint16_t status_v_pad;
    uint16_t horizontal_pad;
    uint16_t text_v_offset;
    point_t top_pos;
    point_t line1_pos;
    point_t line2_pos;
    point_t line3_pos;
    point_t line3_large_pos;
    point_t line4_pos;
    point_t bottom_pos;
    fontSize_t top_font;
    symbolSize_t top_symbol_size;
    fontSize_t line1_font;
    symbolSize_t line1_symbol_size;
    fontSize_t line2_font;
    symbolSize_t line2_symbol_size;
    fontSize_t line3_font;
    symbolSize_t line3_symbol_size;
    fontSize_t line3_large_font;
    fontSize_t line4_font;
    symbolSize_t line4_symbol_size;
    fontSize_t bottom_font;
    fontSize_t input_font;
    fontSize_t menu_font;
    fontSize_t message_font;
} layout_t;

/**
 * This structs contains state variables internal to the
 * UI that need to be kept between executions of the UI
 * This state does not need to be saved on device poweroff
 */
typedef struct ui_state_t
{
    // Index of the currently selected menu entry
    uint8_t menu_selected;
    // If true we can change a menu entry value with UP/DOWN
    bool edit_mode;
    bool input_locked;
    // Variables used for VFO input
    uint8_t input_number;
    uint8_t input_position;
    uint8_t input_set;
    long long last_keypress;
    freq_t new_rx_frequency;
    freq_t new_tx_frequency;
    char new_rx_freq_buf[14];
    char new_tx_freq_buf[14];
    size_t m17_meta_text_scroll_position;
    long long m17_meta_text_last_scroll_tick;
    char new_meta_text[53];
    bool edit_meta_text;
#ifdef CONFIG_RTC
    // Variables used for Time & Date input
    datetime_t new_timedate;
    char new_date_buf[9];
    char new_time_buf[9];
#endif
    char new_callsign[10];
    freq_t new_offset;
    // Which state to return to when we exit menu
    uint8_t last_main_state;
    /* SARSAT screen */
    uint8_t   sarsat_view;        /* 0 = decoded text, 1 = audio level   */
    uint8_t   sarsat_scroll;      /* first visible decoded line          */
    uint8_t   sarsat_hist;        /* 0 live, n: n-th beacon of the history (left / right) */
    uint8_t   sarsat_prev_mode;   /* opmode to restore on exit           */
    uint32_t  sarsat_seq;         /* last decode sequence seen           */
    long long sarsat_flash_until; /* header flash deadline (getTick ms)  */
    /* v6 VFO frequency entry */
    uint8_t   v6_digits[6];       /* digits typed so far (MHz.kHz, 6 max) */
    uint8_t   v6_ndigits;
    freq_t    v6_backup_rx;       /* frequencies before the entry         */
    freq_t    v6_backup_tx;
    bool      v6_backup_rxonly;
    long long v6_last_digit;      /* getTick() of the last digit           */
    /* v6 menu */
    uint8_t   v6_cat;             /* selected category                    */
    uint8_t   v6_item;            /* selected item in the category        */
    uint8_t   v6_level;           /* 0 = categories, 1 = items            */
    bool      v6_edit;            /* the selected item is being edited    */
    int32_t   v6_val;             /* value being edited                   */
    int32_t   v6_orig;            /* value before the edit (EXIT)         */
    uint8_t   v6_num[8];          /* digit entry (TxOffs, DMR ID / TG)    */
    uint8_t   v6_numlen;
    bool      dmrDebug;           /* DMR screen: test details (key 0)     */
    char      bn_buf[32];         /* boot name, callsign, channel name, beacon text or message being edited */
    bool      bn_text;            /* the editor holds the text of the APRS beacon */
    uint8_t   bn_cur;             /* cursor position                      */
    uint8_t   bn_key;             /* multi-tap: last digit key + 1, 0 none */
    uint8_t   bn_tap;             /* multi-tap: index in the key letters  */
    long long bn_ts;              /* multi-tap: time of the last tap      */
    bool      bn_call;            /* the editor holds the callsign (APRS), not the boot name */
    bool      bn_msgto;           /* the editor holds the recipient of the APRS reports */
    uint8_t   rpt_step;           /* report wizard: 1 signal, 2 bearing   */
    uint16_t  rpt_dir;            /* bearing being typed                  */
    uint8_t   rpt_ndig;           /* digits typed so far (0: preset kept) */
    uint8_t   dir_sel;            /* selected callsign directory entry    */
    bool      bn_dircall;         /* the editor holds a directory callsign */
    bool      bn_freemsg;         /* the editor holds a free message text */
    bool      bn_chan;            /* the editor holds the name of the memory channel to save */
    /* decoder modes */
    uint8_t   dec_kind;           /* enum decoderKind of the open mode    */
    uint8_t   dec_cursor;         /* launcher cursor                      */
    uint8_t   dec_scroll;         /* first visible entry                  */
    uint8_t   dec_view;           /* 0 = list, 1 = level, 2 = detail      */
    bool      dec_fin;            /* frequency entry in a mode (#): digits in v6_digits / v6_ndigits */
    uint32_t  dec_seq;            /* last entry sequence seen             */
    uint8_t   hist_sel;           /* cross-mode history: selected entry   */
    bool      hist_detail;        /* history: showing the full card       */
    bool      hist_menu;          /* history opened from MENU -> Modes    */
    uint32_t  aprs_seq;           /* background APRS: last entry seen      */
    long long aprs_pop_until;     /* APRS popup deadline (getTick), 0 = none */
    char      aprs_digi[10];      /* the pop-up frame was repeated by the
                                   * digipeater: what is left of its path
                                   * ("WIDE2-1"), "" when it was not       */
    freq_t    dec_prev_rx;        /* VFO before the mode retuned it       */
    freq_t    dec_prev_tx;
    bool      dec_retuned;
#if defined(CONFIG_UI_NO_KEYBOARD)
    uint8_t macro_menu_selected;
#endif // UI_NO_KEYBOARD
}
ui_state_t;

extern layout_t layout;
extern state_t last_state;
extern bool    macro_latched;
extern const char *menu_items[];
extern const char *settings_items[];
extern const char *display_items[];
extern const char *settings_gps_items[];
extern const char *settings_radio_items[];
extern const char *settings_m17_items[];
extern const char *settings_fm_items[];
extern const char *settings_sarsat_items[];
extern const char *settings_afgain_items[];
extern const char * settings_accessibility_items[];
extern const char *backup_restore_items[];
extern const char *info_items[];
extern const char *authors[];
extern const uint8_t menu_num;
extern const uint8_t settings_num;
extern const uint8_t display_num;
extern const uint8_t settings_gps_num;
extern const uint8_t settings_radio_num;
extern const uint8_t settings_m17_num;
extern const uint8_t settings_fm_num;
extern const uint8_t settings_sarsat_num;
extern const uint8_t settings_afgain_num;
extern const uint8_t settings_accessibility_num;
extern const uint8_t backup_restore_num;
extern const uint8_t info_num;
extern const uint8_t author_num;
extern const color_t color_black;
extern const color_t color_grey;
extern const color_t color_white;
extern const color_t yellow_fab413;
extern const color_t color_green;
extern const color_t color_red;
extern const color_t color_cyan;
extern const color_t color_orange;
extern const color_t color_dkgrey;
extern const color_t color_blue;

/* ui_sarsat.c */
void _ui_drawSarsat(ui_state_t *ui_state);
void _ui_drawSarsatNoUhf(void);

/* UV-K5 style status bar: title capsule, lock, battery */
void _ui_drawStatusBar(const char *title, bool locked);

/* v6 VFO frequency entry and menu (ui_v6.c) */
void v6_inputStart(ui_state_t *ui, uint8_t digit, bool *sync_rtx);
void v6_inputKey(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx);
void v6_inputTick(ui_state_t *ui);
void v6_menuOpen(ui_state_t *ui);
void v6_menuKey(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx);
void v6_menuDraw(ui_state_t *ui);
bool v6_sstvViewOn(void);
void v6_updateVfoTx(void);
/* the frequency step of the arrows and the knob, index in freq_steps[], and
 * one step up (dir > 0) or down onto its grid (ui_v6.c) */
uint8_t v6_stepIdx(const state_t *s);
freq_t  v6_stepMove(freq_t f, int dir);
void v6_drawSqlMes(ui_state_t *ui);
void v6_drawAmbe(ui_state_t *ui);
void v6_drawDmrRx(ui_state_t *ui);
void v6_drawCrumbs(void);
void v6_drawAdrasec(ui_state_t *ui);
bool v6_reportKey(ui_state_t *ui, kbd_msg_t msg);
void v6_drawReportWiz(ui_state_t *ui);
bool v6_msgDirKey(ui_state_t *ui, kbd_msg_t msg);
void v6_drawMsgDir(ui_state_t *ui);
/* Boot name editor (Display -> BootNm): draw, keys; false when it closed */
void v6_drawBootName(ui_state_t *ui);
bool v6_bootNameKey(ui_state_t *ui, kbd_msg_t msg);

/* ui.c services used by ui_v6.c */
bool _ui_freqValid(freq_t freq);
void _ui_openMode(uint8_t kind, bool *sync_rtx);
#ifdef PLATFORM_RM08
/* the HF receiver (ui_hf.c) */
void hf_open(ui_state_t *ui, bool *sync_rtx);
void hf_key(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx);
void hf_draw(ui_state_t *ui);
/* the satellites (ui_sat.c) */
void sat_open(ui_state_t *ui, bool *sync_rtx);
void sat_key(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx);
void sat_tick(bool *sync_rtx);
void sat_draw(ui_state_t *ui);
/* a satellite followed whose uplink the radio can transmit on: the PTT is
 * allowed on its screen */
bool sat_txAllowed(void);
/* the screen is not shown (left by another way than its EXIT key) */
void sat_away(void);
#endif
void _ui_closeMode(bool *sync_rtx);

/* decoder screens (ui_decoder.c) */
typedef struct
{
    const char *name;      /* short name, status bar            */
    const char *descr;     /* launcher description              */
    uint32_t    lo, hi;    /* frequency range kept as is, Hz    */
    uint32_t    def;       /* frequency set outside it, 0: none */
}
modeDef_t;
const modeDef_t *_ui_modeDef(uint8_t kind);
void _ui_drawLauncher(ui_state_t *ui);
void _ui_drawDecoder(ui_state_t *ui);
void _ui_drawHistory(ui_state_t *ui);
/* frees the decoder screen's results snapshot (heap), off that screen */
void _ui_decoderRelease(void);

/* Background APRS popup times, s (settings.aprs_popup indexes it, 0 = 10 s
 * so that older settings get the v6 default; 0 s = no popup) */
#define APRS_POP_N 6
extern const uint8_t aprsPopTimes[APRS_POP_N];

/* Programmable keys (UV-K5 style): slots F1 short / long, MONI short /
 * long, F2 short / long (side keys), then P1 short / long, P2 short / long
 * (DM-1701 front keys); functions below, names for the menu */
enum keyFn
{
    KF_NONE = 0, KF_MODES, KF_MACRO, KF_MONITOR, KF_POWER, KF_WN, KF_LOCK,
    KF_SPECTRE, KF_VFOMR, KF_APRS, KF_SARSAT, KF_SCREEN, KF_BRIGHT, KF_VOICE,
    KF_VFOAB, KF_BEACON, KF_1750, KF_SCAN,
    KF_COUNT
};
#define KEY_SLOTS 10

/* DM-1701 front keys P1 and P2 (keyboard_DM1701.c) */
#define KEY_P1 KEY_F3
#define KEY_P2 KEY_F4

/* VFO A / B: swap the VFO shown with the other one (state.vfo_other), with
 * their TX offset and step; from a memory channel, back to the VFO screen */
void v6_vfoSwap(bool *sync_rtx);

/* Boot screen name (MENU -> Display -> BootNm), "MULTIRX" when not set;
 * out holds at least BOOTNAME_LEN + 1 chars. Drawn in AA_TITLE when it fits
 * the width, else in the smaller AA_VAL. */
#define BOOTNAME_LEN 12
void ui_bootName(char *out);
void ui_drawBootName(int16_t yBase, const char *name, int8_t cursor, bool blink);

/* About screen: logo, MULTIRX, firmware version, model, build date */
void ui_drawAbout(void);
extern const char *const keyFnNames[KF_COUNT];
/* Load a memory channel as the current one, -1 when it does not exist */
int     ui_loadChannel(int16_t channel_index, bool *sync_rtx);
uint8_t ui_keyFn(uint8_t slot);
void    ui_setKeyFn(uint8_t slot, uint8_t fn);

#endif /* UI_DEFAULT_H */
