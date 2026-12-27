/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/*
 * The graphical user interface (GUI) works by splitting the screen in
 * horizontal rows, with row height depending on vertical resolution.
 *
 * The general screen layout is composed by an upper status bar at the
 * top of the screen and a lower status bar at the bottom.
 * The central portion of the screen is filled by two big text/number rows
 * And a small row.
 *
 * Below is shown the row height for two common display densities.
 *
 *        160x128 display (MD380)            Recommended font size
 *      ┌─────────────────────────┐
 *      │  top_status_bar (16px)  │  8 pt (11 px) font with 2 px vertical padding
 *      │      top_pad (4px)      │  4 px padding
 *      │      Line 1 (20px)      │  8 pt (11 px) font with 4 px vertical padding
 *      │      Line 2 (20px)      │  8 pt (11 px) font with 4 px vertical padding
 *      │                         │
 *      │      Line 3 (40px)      │  16 pt (xx px) font with 6 px vertical padding
 *      │ RSSI+squelch bar (20px) │  20 px
 *      │      bottom_pad (4px)   │  4 px padding
 *      └─────────────────────────┘
 *
 *         128x64 display (GD-77)
 *      ┌─────────────────────────┐
 *      │  top_status_bar (11 px) │  6 pt (9 px) font with 1 px vertical padding
 *      │      top_pad (1px)      │  1 px padding
 *      │      Line 1 (10px)      │  6 pt (9 px) font without vertical padding
 *      │      Line 2 (10px)      │  6 pt (9 px) font with 2 px vertical padding
 *      │      Line 3 (18px)      │  12 pt (xx px) font with 0 px vertical padding
 *      │ RSSI+squelch bar (11px) │  11 px
 *      │      bottom_pad (1px)   │  1 px padding
 *      └─────────────────────────┘
 *
 *         128x48 display (RD-5R)
 *      ┌─────────────────────────┐
 *      │  top_status_bar (11 px) │  6 pt (9 px) font with 1 px vertical padding
 *      ├─────────────────────────┤  1 px line
 *      │      Line 2 (10px)      │  8 pt (11 px) font with 4 px vertical padding
 *      │      Line 3 (18px)      │  8 pt (11 px) font with 4 px vertical padding
 *      └─────────────────────────┘
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "ui/ui_default.h"
#include "rtx/rtx.h"
#include "rtx/aprstx.h"
#include "rtx/aprsmsg.h"
#ifdef PLATFORM_RD55
#include "rtx/sstvsend.h"
#endif
#include "interfaces/platform.h"
#include "interfaces/display.h"
#include "interfaces/cps_io.h"
#ifdef PLATFORM_RD55
#include "drivers/NVM/nvmem_RD55.h"
#include "drivers/BT/btlink_RD55.h"
#include "drivers/BT/bt_RD55.h"
#endif
#include "interfaces/nvmem.h"
#include "interfaces/delays.h"
#include <string.h>
#include "core/battery.h"
#include "core/input.h"
#include "core/utils.h"
#include "hwconfig.h"
#include "core/voicePromptUtils.h"
#include "core/beeps.h"
#include "rtx/sarsat_rx.h"
#include "rtx/decoders.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/sstv_shots.h"
#include "protocols/DECODERS/ismscan.h"
#include "protocols/DECODERS/sstv_view.h"
#ifndef CONFIG_NO_DMR
#include "protocols/DMR/ambe.h"
#include "protocols/DMR/dmr_rx.h"
#endif
#include "ui/ui_theme.h"
#include "ui/ui_font.h"
#include "ui/ui_splash.h"

/* UI main screen functions, their implementation is in "ui_main.c" */
extern void _ui_drawMainBackground();
extern void _ui_drawMainTop(ui_state_t* ui_state);
extern void _ui_drawVFOMiddle();
extern void _ui_drawMEMMiddle();
extern void _ui_drawVFOBottom();
extern void _ui_drawMEMBottom();
extern void _ui_drawMainVFO(ui_state_t* ui_state);
extern void _ui_drawMainVFOInput(ui_state_t* ui_state);
extern void _ui_drawMainMEM(ui_state_t* ui_state);
/* UI menu functions, their implementation is in "ui_menu.c" */
extern void _ui_drawMenuTop(ui_state_t* ui_state);
extern void _ui_drawMenuBank(ui_state_t* ui_state);
extern void _ui_drawMenuChannel(ui_state_t* ui_state);
#ifdef PLATFORM_RD55
/* a memory channel edited as a table (ui_menu.c) */
extern bool ui_chEditOpen(uint8_t listIndex);
extern bool ui_chEditKey(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx);
extern bool ui_chEditBack(void);
extern void _ui_drawChEdit(ui_state_t *ui);
/* ChList shown nearest first on the RM-08: entry of the list <-> storage */
extern void     ui_chOrderReset(void);
extern uint16_t ui_chListPos(uint16_t idx);
extern uint16_t ui_chListIdx(uint16_t pos);
#endif
extern void _ui_drawMenuContacts(ui_state_t* ui_state);
#ifdef CONFIG_GPS
extern void _ui_drawMenuGPS();
extern void _ui_drawSettingsGPS(ui_state_t* ui_state);
#endif
extern void _ui_drawSettingsAccessibility(ui_state_t* ui_state);
extern void _ui_drawMenuSettings(ui_state_t* ui_state);
extern void _ui_drawMenuBackupRestore(ui_state_t* ui_state);
extern void _ui_drawMenuBackup(ui_state_t* ui_state);
extern void _ui_drawMenuRestore(ui_state_t* ui_state);
extern void _ui_drawMenuInfo(ui_state_t* ui_state);
extern void _ui_drawMenuAbout(ui_state_t* ui_state);
#ifdef CONFIG_RTC
extern void _ui_drawSettingsTimeDate();
extern void _ui_drawSettingsTimeDateSet(ui_state_t* ui_state);
#endif
extern void _ui_drawSettingsDisplay(ui_state_t* ui_state);
extern void _ui_drawSettingsM17(ui_state_t* ui_state);
extern void _ui_drawSettingsFM(ui_state_t* ui_state);
extern void _ui_drawSettingsVoicePrompts(ui_state_t* ui_state);
extern void _ui_drawSettingsReset2Defaults(ui_state_t* ui_state);
extern void _ui_drawSettingsRadio(ui_state_t* ui_state);
extern void _ui_drawSettingsSarsat(ui_state_t* ui_state);
extern void _ui_drawSettingsAfGain(ui_state_t* ui_state);
extern bool _ui_drawMacroMenu(ui_state_t* ui_state);
extern void _ui_reset_menu_anouncement_tracking();
// TODO: get these from ui strings / currentLanguage
const char *menu_items[] =
{
    "Banks",
    "Channels",
    "Contacts",
    "SARSAT",
#ifdef CONFIG_GPS
    "GPS",
#endif
    "Settings",
    "Info",
    "About"
};

const char *settings_items[] =
{
    "Display",
#ifdef CONFIG_RTC
    "Time & Date",
#endif
#ifdef CONFIG_GPS
    "GPS",
#endif
    "Radio",
#ifdef CONFIG_M17
    "M17",
#endif
    "FM",
    "AF gain",
    "SARSAT",
    "Accessibility",
    "Default Settings"
};

const char *display_items[] =
{
#ifdef CONFIG_SCREEN_BRIGHTNESS
    "Brightness",
#endif
#ifdef CONFIG_SCREEN_CONTRAST
    "Contrast",
#endif
    "Timer",
    "Battery Icon"
};

#ifdef CONFIG_GPS
const char *settings_gps_items[] =
{
    "GPS Enabled",
#ifdef CONFIG_RTC
    "GPS Set Time",
    "UTC Timezone"
#endif
};
#endif

const char *settings_radio_items[] =
{
    "Offset",
    "Direction",
    "Step",
};

const char * settings_m17_items[] =
{
    "Callsign",
    "Meta Txt",
    "CAN",
    "CAN RX Check"
};

const char* settings_fm_items[] =
{
    "CTCSS Tone",
    "CTCSS En."
};
const char *settings_sarsat_items[] =
{
    "Gain audio"
};
const char *settings_afgain_items[] =
{
    "Gain RX",
    "DAC test",
    "Pot / reg"
};

const char * settings_accessibility_items[] =
{
    "Macro Latch",
    "Voice",
    "Phonetic"
};

const char *backup_restore_items[] =
{
    "Backup",
    "Restore"
};

const char *info_items[] =
{
    "Version",
    "Bat. Voltage",
    "Bat. Charge",
    "RSSI",
    "Used heap",
    "Band",
    "VHF",
    "UHF",
    "Hw Version",
#ifdef PLATFORM_TTWRPLUS
    "Radio",
    "Radio FW",
#endif
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
    "NVM save",
    "Flash opt",
#endif
};

const char *authors[] =
{
    "Niccolo' IU2KIN",
    "Silvano IU2KWO",
    "Federico IU2NUO",
    "Fred IU2NRO",
    "Joseph VK7JS",
    "Morgan ON4MOD",
    "Marco DM4RCO"
};

static const char *symbols_ITU_T_E161[] =
{
    " 0",
    ",.?1",
    "abc2ABC",
    "def3DEF",
    "ghi4GHI",
    "jkl5JKL",
    "mno6MNO",
    "pqrs7PQRS",
    "tuv8TUV",
    "wxyz9WXYZ",
    "-/*",
    "#"
};

static const char *symbols_ITU_T_E161_callsign[] =
{
    "0 ",
    "1",
    "ABC2",
    "DEF3",
    "GHI4",
    "JKL5",
    "MNO6",
    "PQRS7",
    "TUV8",
    "WXYZ9",
    "-/",
    ""
};

// Calculate number of menu entries
const uint8_t menu_num = sizeof(menu_items)/sizeof(menu_items[0]);
const uint8_t settings_num = sizeof(settings_items)/sizeof(settings_items[0]);
const uint8_t display_num = sizeof(display_items)/sizeof(display_items[0]);
#ifdef CONFIG_GPS
const uint8_t settings_gps_num = sizeof(settings_gps_items)/sizeof(settings_gps_items[0]);
#endif
const uint8_t settings_radio_num = sizeof(settings_radio_items)/sizeof(settings_radio_items[0]);
#ifdef CONFIG_M17
const uint8_t settings_m17_num = sizeof(settings_m17_items)/sizeof(settings_m17_items[0]);
#endif
const uint8_t settings_fm_num = sizeof(settings_fm_items) / sizeof(settings_fm_items[0]);
const uint8_t settings_sarsat_num = sizeof(settings_sarsat_items) / sizeof(settings_sarsat_items[0]);
const uint8_t settings_afgain_num = sizeof(settings_afgain_items) / sizeof(settings_afgain_items[0]);
const uint8_t settings_accessibility_num = sizeof(settings_accessibility_items)/sizeof(settings_accessibility_items[0]);
const uint8_t backup_restore_num = sizeof(backup_restore_items)/sizeof(backup_restore_items[0]);
const uint8_t info_num = sizeof(info_items)/sizeof(info_items[0]);
const uint8_t author_num = sizeof(authors)/sizeof(authors[0]);

const color_t color_black = {0, 0, 0, 255};
const color_t color_grey = {176, 176, 184, 255};   /* readable on the TFT, was 60 */
const color_t color_white = {255, 255, 255, 255};
const color_t yellow_fab413 = {250, 180, 19, 255};
const color_t color_green  = {40, 200, 80, 255};
const color_t color_red    = {230, 50, 50, 255};
const color_t color_cyan   = {80, 200, 230, 255};
const color_t color_orange = {250, 140, 20, 255};
const color_t color_dkgrey = {28, 28, 32, 255};
const color_t color_blue   = {70, 130, 255, 255};

layout_t layout;
state_t last_state;
bool macro_latched;
static ui_state_t ui_state;
static bool macro_menu = false;
static bool layout_ready = false;
static bool redraw_needed = true;
#ifdef PLATFORM_RD55
/* channel list: "*" given once on this entry at this time (delete asks twice) */
long long ui_chListDelAt  = -3000;
uint16_t  ui_chListDelPos = 0;
#endif

static bool standby = false;
static long long last_event_tick = 0;
static long long bl_dim_at = 0;       // v6 "Light on frame": dark at this time, 0 = none

// UI event queue
static uint8_t evQueue_rdPos;
static uint8_t evQueue_wrPos;
static event_t evQueue[MAX_NUM_EVENTS];


static void _ui_calculateLayout(layout_t *layout)
{
    // Horizontal line height
    static const uint16_t hline_h = 1;
    // Compensate for fonts printing below the start position
    static const uint16_t text_v_offset = 1;

    // Calculate UI layout depending on vertical resolution
    // Tytera MD380, MD-UV380
    #if CONFIG_SCREEN_HEIGHT > 127

    // Height and padding shown in diagram at beginning of file
    static const uint16_t top_h = 16;
    static const uint16_t top_pad = 4;
    static const uint16_t line1_h = 20;
    static const uint16_t line2_h = 20;
    static const uint16_t line3_h = 20;
    static const uint16_t line3_large_h = 40;
    static const uint16_t line4_h = 20;
    static const uint16_t menu_h = 16;
    static const uint16_t bottom_h = 23;
    static const uint16_t bottom_pad = top_pad;
    static const uint16_t status_v_pad = 2;
    static const uint16_t small_line_v_pad = 2;
    static const uint16_t big_line_v_pad = 6;
    static const uint16_t horizontal_pad = 4;

    // Top bar font: 8 pt
    static const fontSize_t   top_font = FONT_SIZE_8PT;
    static const symbolSize_t top_symbol_size = SYMBOLS_SIZE_8PT;
    // Text line font: 8 pt
    static const fontSize_t line1_font = FONT_SIZE_8PT;
    static const symbolSize_t line1_symbol_size = SYMBOLS_SIZE_8PT;
    static const fontSize_t line2_font = FONT_SIZE_8PT;
    static const symbolSize_t line2_symbol_size = SYMBOLS_SIZE_8PT;
    static const fontSize_t line3_font = FONT_SIZE_8PT;
    static const symbolSize_t line3_symbol_size = SYMBOLS_SIZE_8PT;
    static const fontSize_t line4_font = FONT_SIZE_8PT;
    static const symbolSize_t line4_symbol_size = SYMBOLS_SIZE_8PT;
    // Message font
    const fontSize_t message_font = FONT_SIZE_6PT;
    // Frequency line font: 16 pt
    static const fontSize_t line3_large_font = FONT_SIZE_16PT;
    // Bottom bar font: 8 pt
    static const fontSize_t bottom_font = FONT_SIZE_8PT;
    // TimeDate/Frequency input font
    static const fontSize_t input_font = FONT_SIZE_12PT;
    // Menu font
    static const fontSize_t menu_font = FONT_SIZE_8PT;

    // Radioddity GD-77
    #elif CONFIG_SCREEN_HEIGHT > 63

    // Height and padding shown in diagram at beginning of file
    static const uint16_t top_h = 11;
    static const uint16_t top_pad = 1;
    static const uint16_t line1_h = 10;
    static const uint16_t line2_h = 10;
    static const uint16_t line3_h = 10;
    static const uint16_t line3_large_h = 16;
    static const uint16_t line4_h = 10;
    static const uint16_t menu_h = 10;
    static const uint16_t bottom_h = 15;
    static const uint16_t bottom_pad = 0;
    static const uint16_t status_v_pad = 1;
    static const uint16_t small_line_v_pad = 1;
    static const uint16_t big_line_v_pad = 0;
    static const uint16_t horizontal_pad = 4;

    // Top bar font: 6 pt
    static const fontSize_t   top_font = FONT_SIZE_6PT;
    static const symbolSize_t top_symbol_size = SYMBOLS_SIZE_6PT;
    // Middle line fonts: 5, 8, 8 pt
    static const fontSize_t line1_font = FONT_SIZE_6PT;
    static const symbolSize_t line1_symbol_size = SYMBOLS_SIZE_6PT;
    static const fontSize_t line2_font = FONT_SIZE_6PT;
    static const symbolSize_t line2_symbol_size = SYMBOLS_SIZE_6PT;
    static const fontSize_t line3_font = FONT_SIZE_6PT;
    static const symbolSize_t line3_symbol_size = SYMBOLS_SIZE_6PT;
    static const fontSize_t line3_large_font = FONT_SIZE_10PT;
    static const fontSize_t line4_font = FONT_SIZE_6PT;
    static const symbolSize_t line4_symbol_size = SYMBOLS_SIZE_6PT;
    // Message font
    const fontSize_t message_font = FONT_SIZE_6PT;
    // Bottom bar font: 6 pt
    static const fontSize_t bottom_font = FONT_SIZE_6PT;
    // TimeDate/Frequency input font
    static const fontSize_t input_font = FONT_SIZE_8PT;
    // Menu font
    static const fontSize_t menu_font = FONT_SIZE_6PT;

    // Radioddity RD-5R
    #elif CONFIG_SCREEN_HEIGHT > 47

    // Height and padding shown in diagram at beginning of file
    static const uint16_t top_h = 11;
    static const uint16_t top_pad = 1;
    static const uint16_t line1_h = 0;
    static const uint16_t line2_h = 10;
    static const uint16_t line3_h = 10;
    static const uint16_t line3_large_h = 18;
    static const uint16_t line4_h = 10;
    static const uint16_t menu_h = 10;
    static const uint16_t bottom_h = 0;
    static const uint16_t bottom_pad = 0;
    static const uint16_t status_v_pad = 1;
    static const uint16_t small_line_v_pad = 1;
    static const uint16_t big_line_v_pad = 0;
    static const uint16_t horizontal_pad = 4;

    // Top bar font: 6 pt
    static const fontSize_t   top_font = FONT_SIZE_6PT;
    static const symbolSize_t top_symbol_size = SYMBOLS_SIZE_6PT;
    // Middle line fonts: 16, 16
    static const fontSize_t line2_font = FONT_SIZE_6PT;
    static const fontSize_t line3_font = FONT_SIZE_6PT;
    static const fontSize_t line4_font = FONT_SIZE_6PT;
    static const fontSize_t line3_large_font = FONT_SIZE_12PT;
    // TimeDate/Frequency input font
    static const fontSize_t input_font = FONT_SIZE_8PT;
    // Menu font
    static const fontSize_t menu_font = FONT_SIZE_6PT;
    // Message font
    const fontSize_t message_font = FONT_SIZE_6PT;
    // Not present on this resolution
    static const fontSize_t line1_font = 0;
    static const fontSize_t bottom_font = 0;

    #else
    #error Unsupported vertical resolution!
    #endif

    // Calculate printing positions
    static const uint16_t top_pos   = top_h - status_v_pad - text_v_offset;
    static const uint16_t line1_pos = top_h + top_pad + line1_h - small_line_v_pad - text_v_offset;
    static const uint16_t line2_pos = top_h + top_pad + line1_h + line2_h - small_line_v_pad - text_v_offset;
    static const uint16_t line3_pos = top_h + top_pad + line1_h + line2_h + line3_h - small_line_v_pad - text_v_offset;
    static const uint16_t line4_pos = top_h + top_pad + line1_h + line2_h + line3_h + line4_h - small_line_v_pad - text_v_offset;
    static const uint16_t line3_large_pos = top_h + top_pad + line1_h + line2_h + line3_large_h - big_line_v_pad - text_v_offset;
    const uint16_t bottom_pos = SCREEN_H - bottom_pad - status_v_pad - text_v_offset;

    layout_t new_layout =
    {
        hline_h,
        top_h,
        line1_h,
        line2_h,
        line3_h,
        line3_large_h,
        line4_h,
        menu_h,
        bottom_h,
        bottom_pad,
        status_v_pad,
        horizontal_pad,
        text_v_offset,
        {horizontal_pad, top_pos},
        {horizontal_pad, line1_pos},
        {horizontal_pad, line2_pos},
        {horizontal_pad, line3_pos},
        {horizontal_pad, line3_large_pos},
        {horizontal_pad, line4_pos},
        {horizontal_pad, bottom_pos},
        top_font,
        top_symbol_size,
        line1_font,
        line1_symbol_size,
        line2_font,
        line2_symbol_size,
        line3_font,
        line3_symbol_size,
        line3_large_font,
        line4_font,
        line4_symbol_size,
        bottom_font,
        input_font,
        menu_font,
        message_font
    };

    memcpy(layout, &new_layout, sizeof(layout_t));
}

static void _ui_drawLowBatteryScreen()
{
    gfx_clearScreen();
    uint16_t bat_width = SCREEN_W / 2;
    uint16_t bat_height = SCREEN_H / 3;
    point_t bat_pos = {SCREEN_W / 4, SCREEN_H / 8};
    gfx_drawBattery(bat_pos, bat_width, bat_height, 10);
    point_t text_pos_1 = {0, SCREEN_H * 2 / 3};
    point_t text_pos_2 = {0, SCREEN_H * 2 / 3 + 16};

    gfx_print(text_pos_1,
              FONT_SIZE_6PT,
              TEXT_ALIGN_CENTER,
              color_white,
              currentLanguage->forEmergencyUse);
    gfx_print(text_pos_2,
              FONT_SIZE_6PT,
              TEXT_ALIGN_CENTER,
              color_white,
              currentLanguage->pressAnyButton);
}

static freq_t _ui_freq_add_digit(freq_t freq, uint8_t pos, uint8_t number)
{
    freq_t coefficient = 100;
    for(uint8_t i=0; i < FREQ_DIGITS - pos; i++)
    {
        coefficient *= 10;
    }
    return freq += number * coefficient;
}

#ifdef CONFIG_RTC
static void _ui_timedate_add_digit(datetime_t *timedate, uint8_t pos,
                                   uint8_t number)
{
    vp_flush();
    vp_queueInteger(number);
    if (pos == 2 || pos == 4)
        vp_queuePrompt(PROMPT_SLASH);
    // just indicates separation of date and time.
    if (pos==6) // start of time.
        vp_queueString("hh:mm", vpAnnounceCommonSymbols|vpAnnounceLessCommonSymbols);
    if (pos == 8)
        vp_queuePrompt(PROMPT_COLON);
    vp_play();

    switch(pos)
    {
        // Set date
        case 1:
            timedate->date += number * 10;
            break;
        case 2:
            timedate->date += number;
            break;
        // Set month
        case 3:
            timedate->month += number * 10;
            break;
        case 4:
            timedate->month += number;
            break;
        // Set year
        case 5:
            timedate->year += number * 10;
            break;
        case 6:
            timedate->year += number;
            break;
        // Set hour
        case 7:
            timedate->hour += number * 10;
            break;
        case 8:
            timedate->hour += number;
            break;
        // Set minute
        case 9:
            timedate->minute += number * 10;
            break;
        case 10:
            timedate->minute += number;
            break;
    }
}
#endif

static bool _ui_freq_check_limits(freq_t freq)
{
    bool valid = false;
    const hwInfo_t* hwinfo = platform_getHwInfo();
    if(hwinfo->vhf_band)
    {
        // hwInfo_t frequencies are in MHz
        if(freq >= (hwinfo->vhf_minFreq * 1000000) &&
           freq <= (hwinfo->vhf_maxFreq * 1000000))
        valid = true;
    }
    if(hwinfo->uhf_band)
    {
        // hwInfo_t frequencies are in MHz
        if(freq >= (hwinfo->uhf_minFreq * 1000000) &&
           freq <= (hwinfo->uhf_maxFreq * 1000000))
        valid = true;
    }
    return valid;
}

static bool _ui_channel_valid(channel_t* channel)
{
return _ui_freq_check_limits(channel->rx_frequency) &&
       _ui_freq_check_limits(channel->tx_frequency);
}

static bool _ui_drawDarkOverlay()
{
    color_t alpha_grey = {0, 0, 0, 255};
    point_t origin = {0, 0};
    gfx_drawRect(origin, SCREEN_W, SCREEN_H, alpha_grey, true);
    return true;
}

static int _ui_fsm_loadChannel(int16_t channel_index, bool *sync_rtx);

/* memory channel for the VFO A / B swap (ui_v6.c) */
int ui_loadChannel(int16_t channel_index, bool *sync_rtx)
{
    return _ui_fsm_loadChannel(channel_index, sync_rtx);
}

static int _ui_fsm_loadChannel(int16_t channel_index, bool *sync_rtx)
{
    channel_t channel;
    int32_t selected_channel = channel_index;
    // If a bank is active, get index from current bank
    if(state.bank_enabled)
    {
        bankHdr_t bank = { 0 };
        cps_readBankHeader(&bank, state.bank);
        if((channel_index < 0) || (channel_index >= bank.ch_count))
            return -1;
        channel_index = cps_readBankData(state.bank, channel_index);
    }

    int result = cps_readChannel(&channel, channel_index);
    // Read successful and channel is valid
    if((result != -1) && _ui_channel_valid(&channel))
    {
        // Set new channel index
        state.channel_index = selected_channel;
        // Copy channel read to state
        state.channel = channel;
        *sync_rtx = true;
    }

    return result;
}



#ifdef CONFIG_SCREEN_BRIGHTNESS
static void _ui_changeBrightness(int variation)
{
    state.settings.brightness += variation;

    // Max value for brightness is 100, min value is set to 5 to avoid complete
    //  display shutdown.
    if(state.settings.brightness > 100) state.settings.brightness = 100;
    if(state.settings.brightness < 5)   state.settings.brightness = 5;

    display_setBacklightLevel(state.settings.brightness);
}
#endif

#ifdef CONFIG_SCREEN_CONTRAST
static void _ui_changeContrast(int variation)
{
    if(variation >= 0)
        state.settings.contrast =
        (255 - state.settings.contrast < variation) ? 255 : state.settings.contrast + variation;
    else
        state.settings.contrast =
        (state.settings.contrast < -variation) ? 0 : state.settings.contrast + variation;

    display_setContrast(state.settings.contrast);
}
#endif

static void _ui_changeTimer(int variation)
{
    if ((state.settings.display_timer == TIMER_OFF && variation < 0) ||
        (state.settings.display_timer == TIMER_1H && variation > 0))
    {
        return;
    }

    state.settings.display_timer += variation;
}

static void _ui_changeMacroLatch(bool newVal)
{
    state.settings.macroMenuLatch = newVal ? 1 : 0;
    vp_announceSettingsOnOffToggle(&currentLanguage->macroLatching,
                                   vp_getVoiceLevelQueueFlags(),
                                   state.settings.macroMenuLatch);
}

#ifdef CONFIG_M17
static inline void _ui_changeM17Can(int variation)
{
    uint8_t can = state.settings.m17_can;
    state.settings.m17_can = (can + variation) % 16;
}
#endif

static void _ui_changeVoiceLevel(int variation)
{
    if ((state.settings.vpLevel == vpNone && variation < 0) ||
        (state.settings.vpLevel == vpHigh && variation > 0))
        {
            return;
        }

    state.settings.vpLevel += variation;

    // Force these flags to ensure the changes are spoken for levels 1 through 3.
    enum vpQueueFlags flags = vpqInit
                         | vpqAddSeparatingSilence
                         | vpqPlayImmediately;

    if (!vp_isPlaying())
    {
        flags |= vpqIncludeDescriptions;
    }

    vp_announceSettingsVoiceLevel(flags);
}

static void _ui_changePhoneticSpell(bool newVal)
{
    state.settings.vpPhoneticSpell = newVal ? 1 : 0;

    vp_announceSettingsOnOffToggle(&currentLanguage->phonetic,
                                   vp_getVoiceLevelQueueFlags(),
                                   state.settings.vpPhoneticSpell);
}

bool _ui_checkStandby(long long time_since_last_event)
{
    if (standby)
    {
        return false;
    }

    switch (state.settings.display_timer)
    {
        case TIMER_OFF:
            return false;
        case TIMER_5S:
        case TIMER_10S:
        case TIMER_15S:
        case TIMER_20S:
        case TIMER_25S:
        case TIMER_30S:
            return time_since_last_event >= (5000 * state.settings.display_timer);
        case TIMER_1M:
        case TIMER_2M:
        case TIMER_3M:
        case TIMER_4M:
        case TIMER_5M:
            return time_since_last_event >=
                (60000 * (state.settings.display_timer - (TIMER_1M - 1)));
        case TIMER_15M:
        case TIMER_30M:
        case TIMER_45M:
            return time_since_last_event >=
                (60000 * 15 * (state.settings.display_timer - (TIMER_15M - 1)));
        case TIMER_1H:
            return time_since_last_event >= 60 * 60 * 1000;
    }

    // unreachable code
    return false;
}

static void _ui_enterStandby()
{
    if(standby)
        return;

    standby = true;
    redraw_needed = false;
    display_setBacklightLevel(0);
}

static bool _ui_exitStandby(long long now)
{
    last_event_tick = now;
    bl_dim_at       = 0;

    if(!standby)
        return false;

    standby = false;
    redraw_needed = true;
    display_setBacklightLevel(state.settings.brightness);

    return true;
}

// TODO: find a better home for this function
int _ui_handleToneSelectScroll(bool direction_up)
{
    bool tone_tx_enable = state.channel.fm.txToneEn;
    bool tone_rx_enable = state.channel.fm.rxToneEn;
    uint8_t tone_flags = tone_tx_enable << 1 | tone_rx_enable;

    if(direction_up)
        tone_flags++;
    else
        tone_flags--;

    tone_flags %= 4;
    tone_tx_enable = tone_flags >> 1;
    tone_rx_enable = tone_flags & 1;
    state.channel.fm.txToneEn = tone_tx_enable;
    state.channel.fm.rxToneEn = tone_rx_enable;

    return 1;
}

static void _ui_fsm_menuMacro(kbd_msg_t msg, bool *sync_rtx)
{
    // If there is no keyboard left and right select the menu entry to edit
#if defined(CONFIG_UI_NO_KEYBOARD)
    if (msg.keys & KNOB_LEFT)
    {
        ui_state.macro_menu_selected--;
        ui_state.macro_menu_selected += 9;
        ui_state.macro_menu_selected %= 9;
    }
    if (msg.keys & KNOB_RIGHT)
    {
        ui_state.macro_menu_selected++;
        ui_state.macro_menu_selected %= 9;
    }
    if ((msg.keys & KEY_ENTER) && !msg.long_press)
        ui_state.input_number = ui_state.macro_menu_selected + 1;
    else
        ui_state.input_number = 0;
#else // CONFIG_UI_NO_KEYBOARD
    ui_state.input_number = input_getPressedNumber(msg);
#endif // CONFIG_UI_NO_KEYBOARD
    // CTCSS Encode/Decode Selection
    enum vpQueueFlags queueFlags = vp_getVoiceLevelQueueFlags();

    switch(ui_state.input_number)
    {
        case 1:
            if(state.channel.mode == OPMODE_FM)
            {
                _ui_handleToneSelectScroll(true);
                *sync_rtx                 = true;
                vp_announceCTCSS(
                    state.channel.fm.rxToneEn, state.channel.fm.rxTone,
                    state.channel.fm.txToneEn, state.channel.fm.txTone,
                    queueFlags | vpqIncludeDescriptions);
            }
            break;
        case 2:
            if (state.channel.mode == OPMODE_FM)
            {
                if (state.channel.fm.txTone == 0)
                {
                    state.channel.fm.txTone = CTCSS_FREQ_NUM-1;
                }
                else
                {
                    state.channel.fm.txTone--;
                }

                state.channel.fm.txTone %= CTCSS_FREQ_NUM;
                state.channel.fm.rxTone = state.channel.fm.txTone;
                *sync_rtx = true;
                vp_announceCTCSS(state.channel.fm.rxToneEn,
                                 state.channel.fm.rxTone,
                                 state.channel.fm.txToneEn,
                                 state.channel.fm.txTone,
                                 queueFlags);
            }
            break;

        case 3:
            if(state.channel.mode == OPMODE_FM)
            {
                state.channel.fm.txTone++;
                state.channel.fm.txTone %= CTCSS_FREQ_NUM;
                state.channel.fm.rxTone = state.channel.fm.txTone;
                *sync_rtx = true;
                vp_announceCTCSS(state.channel.fm.rxToneEn,
                                 state.channel.fm.rxTone,
                                 state.channel.fm.txToneEn,
                                 state.channel.fm.txTone,
                                 queueFlags |vpqIncludeDescriptions);
            }
            break;
        case 4:
            if(state.channel.mode == OPMODE_FM)
            {
                state.channel.bandwidth++;
                state.channel.bandwidth %= 2;
                *sync_rtx = true;
                vp_announceBandwidth(state.channel.bandwidth, queueFlags);
            }
            break;
        case 5:
            // Cycle through radio modes. SARSAT is entered and left from its
            // own screen only: leave it alone here.
            if(state.channel.mode == OPMODE_DECODER)
                break;
            #ifdef CONFIG_M17
            if(state.channel.mode == OPMODE_FM)
                state.channel.mode = OPMODE_M17;
            else if(state.channel.mode == OPMODE_M17)
                state.channel.mode = OPMODE_FM;
            else //catch any invalid states so they don't get locked out
            #endif
                state.channel.mode = OPMODE_FM;
            *sync_rtx = true;
            vp_announceRadioMode(state.channel.mode, queueFlags);
            break;
        case 6:

            switch(state.channel.power)
            {
                case 1000:
                    state.channel.power = 2500;
                    break;

                case 2500:
                    state.channel.power = 5000;
                    break;

                default:
                    state.channel.power = 1000;
            }

            *sync_rtx = true;
            vp_announcePower(state.channel.power, queueFlags);
            break;
#ifdef CONFIG_SCREEN_BRIGHTNESS
        case 7:
            _ui_changeBrightness(-5);
            vp_announceSettingsInt(&currentLanguage->brightness, queueFlags,
                                   state.settings.brightness);
            break;
        case 8:
            _ui_changeBrightness(+5);
            vp_announceSettingsInt(&currentLanguage->brightness, queueFlags,
                                   state.settings.brightness);
            break;
#endif
        case 9:
            if (!ui_state.input_locked)
                ui_state.input_locked = true;
            else
                ui_state.input_locked = false;
            break;
    }

#if defined(PLATFORM_TTWRPLUS)
    if(msg.keys & KEY_VOLDOWN)
#else
    if(msg.keys & KEY_LEFT || msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT)
#endif // PLATFORM_TTWRPLUS
    {
#ifdef CONFIG_KNOB_ABSOLUTE // If the radio has an absolute position knob
        state.settings.sqlLevel = platform_getChSelector() - 1;
#endif // CONFIG_KNOB_ABSOLUTE
        if(state.settings.sqlLevel > 0)
        {
            state.settings.sqlLevel -= 1;
            *sync_rtx = true;
            vp_announceSquelch(state.settings.sqlLevel, queueFlags);
        }
    }

#if defined(PLATFORM_TTWRPLUS)
    else if(msg.keys & KEY_VOLUP)
#else
    else if(msg.keys & KEY_RIGHT || msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)
#endif // PLATFORM_TTWRPLUS
    {
#ifdef CONFIG_KNOB_ABSOLUTE
        state.settings.sqlLevel = platform_getChSelector() - 1;
#endif
        if(state.settings.sqlLevel < 15)
        {
            state.settings.sqlLevel += 1;
            *sync_rtx = true;
            vp_announceSquelch(state.settings.sqlLevel, queueFlags);
        }
    }
}

static void _ui_menuUp(uint8_t menu_entries)
{
    if(ui_state.menu_selected > 0)
        ui_state.menu_selected -= 1;
    else
        ui_state.menu_selected = menu_entries - 1;
    vp_playMenuBeepIfNeeded(ui_state.menu_selected==0);
}

static void _ui_menuDown(uint8_t menu_entries)
{
    if(ui_state.menu_selected < menu_entries - 1)
        ui_state.menu_selected += 1;
    else
        ui_state.menu_selected = 0;
    vp_playMenuBeepIfNeeded(ui_state.menu_selected==0);
}

static void _ui_menuBack(uint8_t prev_state)
{
    if(ui_state.edit_mode)
    {
        ui_state.edit_mode = false;
    }
    else
    {
        // Return to previous menu
        state.ui_screen = prev_state;
        // Reset menu selection
        ui_state.menu_selected = 0;
        vp_playMenuBeepIfNeeded(true);
    }
}

static void _ui_textInputReset(char *buf, size_t bufSize)
{
    ui_state.input_number = 0;
    ui_state.input_position = 0;
    ui_state.input_set = 0;
    ui_state.last_keypress = 0;
    memset(buf, 0, bufSize);
    buf[0] = '_';
}

static void _ui_textInputKeypad(char *buf, uint8_t max_len, kbd_msg_t msg,
                         bool callsign)
{
    long long now = getTick();
    // Get currently pressed number key
    uint8_t num_key = input_getPressedChar(msg);

    bool key_timeout = ((now - ui_state.last_keypress) >= input_longPressTimeout);
    bool same_key = ui_state.input_number == num_key;
    // Get number of symbols related to currently pressed key
    uint8_t num_symbols = 0;
    if(callsign)
    {
        num_symbols = strlen(symbols_ITU_T_E161_callsign[num_key]);
        if(num_symbols == 0)
            return;
    }
    else
        num_symbols = strlen(symbols_ITU_T_E161[num_key]);

    // Return if max length is reached or finished editing last character
    if((ui_state.input_position >= max_len) || ((ui_state.input_position == (max_len-1)) && (key_timeout || !same_key)))
        return;

    // Skip keypad logic for first keypress
    if(ui_state.last_keypress != 0)
    {
        // Same key pressed and timeout not expired: cycle over chars of current key
        if(same_key && !key_timeout)
        {
            ui_state.input_set = (ui_state.input_set + 1) % num_symbols;
        }
        // Different key pressed: save current char and change key
        else
        {
            ui_state.input_position += 1;
            ui_state.input_set = 0;
        }
    }
    // Show current character on buffer
    if(callsign)
        buf[ui_state.input_position] = symbols_ITU_T_E161_callsign[num_key][ui_state.input_set];
    else
    {
        buf[ui_state.input_position] = symbols_ITU_T_E161[num_key][ui_state.input_set];
    }
    // Announce the character
    vp_announceInputChar(buf[ui_state.input_position]);
    // Update reference values
    ui_state.input_number = num_key;
    ui_state.last_keypress = now;
}

static void _ui_textInputConfirm(char *buf)
{
    buf[ui_state.input_position + 1] = '\0';
}

static void _ui_textInputDel(char *buf)
{
    // announce the char about to be backspaced.
    // Note this assumes editing callsign.
    // If we edit a different buffer which allows the underline char, we may
    // not want to exclude it, but when editing callsign, we do not want to say
    // underline since it means the field is empty.
    if(buf[ui_state.input_position]
    && buf[ui_state.input_position]!='_')
        vp_announceInputChar(buf[ui_state.input_position]);

    buf[ui_state.input_position] = '\0';
    // Move back input cursor
    if(ui_state.input_position > 0)
    {
        ui_state.input_position--;
    // If we deleted the initial character, reset starting condition
    }
    else
        ui_state.last_keypress = 0;
    ui_state.input_set = 0;
}

static void _ui_numberInputKeypad(uint32_t *num, kbd_msg_t msg)
{
    long long now = getTick();

#ifdef CONFIG_UI_NO_KEYBOARD
    // If knob is turned, increment or Decrement
    if (msg.keys & KNOB_LEFT)
    {
        *num = *num + 1;
        if (*num % 10 == 0)
            *num = *num - 10;
    }

    if (msg.keys & KNOB_RIGHT)
    {
        if (*num == 0)
            *num = 9;
        else
        {
            *num = *num - 1;
            if (*num % 10 == 9)
                *num = *num + 10;
        }
    }

    // If enter is pressed, advance to the next digit
    if (msg.keys & KEY_ENTER)
    {
        uint32_t tmp = 0;
        if (!__builtin_mul_overflow(*num, 10, &tmp))
            *num = tmp;
    }

    // Announce the character
    vp_announceInputChar('0' + *num % 10);

    // Update reference values
    ui_state.input_number = *num % 10;
#else
    // Get currently pressed number key
    uint8_t num_key = input_getPressedNumber(msg);

    uint32_t tmp = 0;

    // Add a another digit onto the offset only if
    // it won't cause an overflow
    if (__builtin_mul_overflow(*num, 10, &tmp) ||
        __builtin_add_overflow(tmp, num_key, &tmp))
        return;

    *num = tmp;

    // Announce the character
    vp_announceInputChar('0' + num_key);

    // Update reference values
    ui_state.input_number = num_key;
#endif

    ui_state.last_keypress = now;
}

static void _ui_numberInputDel(uint32_t *num)
{
    // announce the digit about to be backspaced.
    vp_announceInputChar('0' + *num % 10);

    // Move back input cursor
    if(ui_state.input_position > 0)
        ui_state.input_position--;
    else
        ui_state.last_keypress = 0;

    ui_state.input_set = 0;
}

/* blank margin of Service -> Marg H / Marg V: drawing area and layout */
static void applyMargin(const settings_t *s)
{
    if(gfx_setMargin(s->scr_mx, s->scr_my))
        layout_ready = false;
}

void ui_init()
{
    last_event_tick = getTick();
    redraw_needed = true;
    _ui_calculateLayout(&layout);
    layout_ready = true;
    // Initialize struct ui_state to all zeroes
    // This syntax is called compound literal
    // https://stackoverflow.com/questions/6891720/initialize-reset-struct-to-zero-null
    ui_state = (const struct ui_state_t){ 0 };
}

void ui_bootName(char *out)
{
    size_t n = 0;
    for(; (n < BOOTNAME_LEN) && (state.settings.bootname[n] != '\0'); n++)
        out[n] = state.settings.bootname[n];
    out[n] = '\0';
    while((n > 0) && (out[n - 1] == ' ')) out[--n] = '\0';
    if(n == 0) strcpy(out, "MULTIRX");
}

/*
 * The boot name centred on the screen, white with a cyan halo, baseline
 * yBase; cursor >= 0: underline under that character (the editor), blinking.
 */
void ui_drawBootName(int16_t yBase, const char *name, int8_t cursor, bool blink)
{
    const int16_t W = SCREEN_W;
    aaFontId_t f = AA_TITLE;
    /* the title font only has capitals, digits and - . /: anything else (the
     * small letters of an APRS beacon text) goes to a complete font */
    for(const char *q = name; *q != '\0'; q++)
    {
        char ch = *q;
        bool title = (ch == ' ') || ((ch >= '-') && (ch <= '9')) || ((ch >= 'A') && (ch <= 'Z'));
        if(!title) { f = AA_VAL; break; }
    }
    if(aa_width(f, name) > W - 12) f = AA_VAL;
    if(aa_width(f, name) > W - 12) f = AA_TXT;      /* long texts (APRS beacon text) */
    int16_t w = (int16_t) aa_width(f, name);
    int16_t x = (int16_t) ((W - w) / 2);
    aa_glow(f, x, yBase, th_rgb(240, 250, 255), th_rgb(0, 130, 190), name, 0);

    if((cursor >= 0) && blink)
    {
        char pre[32];
        size_t n = strlen(name);
        size_t c = ((size_t) cursor < n) ? (size_t) cursor : n;
        if(c > sizeof(pre) - 1) c = sizeof(pre) - 1;
        memcpy(pre, name, c);
        pre[c] = '\0';
        char one[2] = { (c < n) ? name[c] : 'A', '\0' };
        int16_t cx = (int16_t) (x + aa_width(f, pre));
        int16_t cw = (int16_t) aa_width(f, one);
        point_t p = {cx, (int16_t) (yBase + 3)};
        gfx_drawRect(p, (uint16_t) (cw > 2 ? cw - 1 : 2), 2, th_amber, true);
    }
}

/* HUD background of the boot and About screens: scan lines, corner
 * brackets, the logo (globe, satellite on its orbit, beacon waves,
 * tools/splash.py) at the top */
static const color_t hudBg   = {  0,   2,   8, 255};
static const color_t hudCyan = {  0, 229, 255, 255};

static void _ui_drawHud(void)
{
    const int16_t W = SCREEN_W, H = SCREEN_H;
    const color_t brk = {  0, 150, 200, 255};

    gfx_fillScreen(hudBg);
#ifndef PLATFORM_RD55
    /* scan lines: not on the RD-55, where the user finds them unpleasant
     * on this panel (2026-11-18) */
    for(int16_t y = 1; y < H; y += 3)
    {
        point_t p = {0, y};
        gfx_drawRect(p, (uint16_t) W, 1, th_rgb(3, 10, 22), true);
    }
#endif

    /* corner brackets */
    const int16_t a = 10;
    const int16_t bx[2] = {1, (int16_t) (W - 2)}, by[2] = {1, (int16_t) (H - 2)};
    for(int i = 0; i < 2; i++)
        for(int j = 0; j < 2; j++)
        {
            point_t h = {(int16_t) ((i == 0) ? bx[0] : bx[1] - a + 1), by[j]};
            point_t v = {bx[i], (int16_t) ((j == 0) ? by[0] : by[1] - a + 1)};
            gfx_drawRect(h, (uint16_t) a, 1, brk, true);
            gfx_drawRect(v, 1, (uint16_t) a, brk, true);
        }

    /* logo: halo, globe, orbit and satellite, beacon waves */
    int16_t lx = (int16_t) ((W - SPL_LOGO_W) / 2), ly = 3;
    aa_bitmap(lx, ly, SPL_LOGO_W, SPL_LOGO_H, spl_glow,  th_rgb(0, 90, 140), 255);
    aa_bitmap(lx, ly, SPL_LOGO_W, SPL_LOGO_H, spl_globe, hudCyan, 255);
    aa_bitmap(lx, ly, SPL_LOGO_W, SPL_LOGO_H, spl_orbit, th_rgb(255, 43, 214), 255);
    aa_bitmap(lx, ly, SPL_LOGO_W, SPL_LOGO_H, spl_waves, th_rgb(255, 184, 0), 255);
}

/*
 * The boot and About screens are laid out for the full 128 rows. With a
 * vertical margin (Service -> Marg V, front window smaller than the LCD) the
 * text under the logo moves up by the rows lost, so that the last line stays
 * inside (2026-11-15: it was cut at the bottom).
 */
static int16_t _ui_hudLift(void)
{
    int16_t d = (int16_t) (128 - SCREEN_H);
    return (d > 0) ? d : 0;
}

/* the radio model */
static const char *_ui_model(void)
{
#if defined(PLATFORM_MDUV3x0)
    return "RT3S";
#elif defined(PLATFORM_RM08)
    return "RM-08";
#elif defined(PLATFORM_RD55)
    return "RD-55 Pro";
#else
    return "DM-1701";
#endif
}

/* a thin cyan line fading out to both sides */
static void _ui_drawHudLine(int16_t y)
{
    const int16_t W = SCREEN_W;
    th_hgrad(12, y, (uint16_t) (W / 2 - 12), 1, hudBg, hudCyan);
    th_hgrad((int16_t) (W / 2), y, (uint16_t) (W / 2 - 12), 1, hudCyan, hudBg);
}

static void _ui_drawCentred(aaFontId_t f, int16_t y, color_t c, const char *t)
{
    int16_t w = (int16_t) aa_width(f, t);
    aa_text(f, (int16_t) ((SCREEN_W - w) / 2), y, c, t);
}

/*
 * About screen (MENU -> Service -> About): the logo, MULTIRX, the firmware
 * version (git tag, "+" when built from modified sources), the radio model
 * and the build date, the projects it is built on.
 */
void ui_drawAbout(void)
{
    const int16_t W = SCREEN_W;
    const int16_t up = _ui_hudLift();
    _ui_drawHud();
    ui_drawBootName((int16_t) (88 - up), "MULTIRX", -1, false);

    /* "v1.0.0-dirty" -> "v1.0.0+" */
    char ver[32];
    snprintf(ver, sizeof(ver), "%s", GIT_VERSION);
    char *d = strstr(ver, "-dirty");
    if(d != NULL) strcpy(d, "+");
    const color_t amber = {255, 184, 0, 255};
    aaFontId_t vf = (aa_width(AA_VAL, ver) <= W - 16) ? AA_VAL : AA_TINY;
    int16_t vw = (int16_t) aa_width(vf, ver);
    aa_glow(vf, (int16_t) ((W - vw) / 2), (int16_t) (102 - up), amber, th_rgb(90, 56, 0), ver, 0);
    _ui_drawHudLine((int16_t) (107 - up));

    /* Build stamp, bumped by hand on every flash so the About screen tells
     * which firmware is actually running (verifies the flash took). */
    #define FW_STAMP "M"
    char line[40];
    snprintf(line, sizeof(line), "%s  build %s  %s", _ui_model(), FW_STAMP, __TIME__);
    _ui_drawCentred(AA_TINY, (int16_t) (115 - up), th_rgb(0, 255, 120), line);
    _ui_drawCentred(AA_TINY, (int16_t) (123 - up), th_dim, __DATE__ " OpenRTX");
}

/*
 * Boot screen, HUD style: the HUD background and logo, the MULTIRX title
 * with its halo, the radio model and the modes.
 */
void ui_drawSplashScreen()
{
    applyMargin(&state.settings);
    const int16_t W = SCREEN_W;
    const int16_t up = _ui_hudLift();
    _ui_drawHud();

    /* name (MENU -> Display -> BootNm) */
    char name[BOOTNAME_LEN + 1];
    ui_bootName(name);
    ui_drawBootName((int16_t) (88 - up), name, -1, false);

    /* model, a line, the modes */
    const char *model = _ui_model();
    const color_t amber = {255, 184, 0, 255};
    int16_t mw = (int16_t) aa_width(AA_VAL, model);
    aa_glow(AA_VAL, (int16_t) ((W - mw) / 2), (int16_t) (104 - up), amber, th_rgb(90, 56, 0), model, 0);
    _ui_drawHudLine((int16_t) (109 - up));
    /* the modes, each in its colour */
    /* the six modes that fit on the line */
    enum { NSPL = 6 };
    static const char *const modes[NSPL] = {"406", "APRS", "POCSAG", "SONDE", "SSTV", "ISM"};
    int16_t tw = 0;
    for(int i = 0; i < NSPL; i++) tw = (int16_t) (tw + aa_width(AA_TINY, modes[i]));
    int16_t gap = (int16_t) ((W - 14 - tw) / (NSPL - 1));
    if(gap > 6) gap = 6;
    int16_t x = (int16_t) ((W - (tw + gap * (NSPL - 1))) / 2);
    for(int i = 0; i < NSPL; i++)
    {
        aa_text(AA_TINY, x, (int16_t) (121 - up), th_modeColor((uint8_t) i), modes[i]);
        x = (int16_t) (x + aa_width(AA_TINY, modes[i]) + gap);
    }

    #ifdef PLATFORM_RM08
    {
        /* the power-on screen is drawn by the display driver, full screen */
        extern void rm08_splashSet(const char *name, const char *model, const char *version);
        rm08_splashSet(name, model, GIT_VERSION);
    }
    #endif
    vp_announceSplashScreen();
}

#ifdef PLATFORM_RM08
#include "drivers/display/display_RM08.h"

/* one VFO of the RM-08 main screen, from its channel */
static void rm08Vfo(rm08Vfo_t *v, const channel_t *ch, bool mr, uint16_t chan)
{
    memset(v, 0, sizeof(*v));
    v->rxHz    = ch->rx_frequency;
    v->txOffHz = (int32_t) ch->tx_frequency - (int32_t) ch->rx_frequency;
    if(ch->rx_only) v->txOffHz = 0;
    if(ch->mode == OPMODE_DECODER) v->mode = 3;
    else if(ch->am)                v->mode = 1;
    else if(ch->discri)            v->mode = 2;
    v->wide = (ch->bandwidth == BW_25) ? 1 : 0;
    v->aprs = 0;
    v->pwr  = (ch->power >= 4000) ? 'H' : ((ch->power >= 2000) ? 'M' : 'L');
    v->mr = mr ? 1 : 0;
    if(mr)
    {
        v->chan = (uint16_t) (chan + 1u);
        memcpy(v->name, ch->name, sizeof(v->name) - 1);
    }
}

/* the other VFO left on a memory channel: vfo_other.ch keeps its VFO
 * frequency (for V/M), the block shows the memory channel itself, read
 * from the codeplug (again when the index changes, or every 2 s for an
 * edited channel) */
static const channel_t *rm08OtherMem(uint16_t idx)
{
    static channel_t ch;
    static int32_t   cIdx  = -1;
    static uint16_t  cBank = 0xFFFF;
    static long long cT    = 0;
    static bool      ok    = false;
    long long now  = getTick();
    uint16_t  bank = last_state.bank_enabled ? last_state.bank : 0xFFFF;
    if(((int32_t) idx != cIdx) || (bank != cBank) || ((now - cT) > 2000))
    {
        cIdx = idx; cBank = bank; cT = now;
        int32_t pos = idx;
        ok = true;
        if(last_state.bank_enabled)
        {
            bankHdr_t b = { 0 };
            cps_readBankHeader(&b, last_state.bank);
            if(idx >= b.ch_count) ok = false;
            else pos = cps_readBankData(last_state.bank, idx);
        }
        if(ok) ok = (cps_readChannel(&ch, (uint16_t) pos) != -1) && _ui_channel_valid(&ch);
    }
    return ok ? &ch : NULL;
}

/* the receive frequency of the other VFO as its block shows it -- its
 * memory channel when it is on one -- for the watch (threads.c); 0 when it
 * is not FM. vfo_other.ch is its VFO frequency even on a memory: the watch
 * listened there (user 2026-12-14: "le dual watch ne commute pas") */
const channel_t *rm08_otherCh(void)
{
    const channel_t *oc = &last_state.vfo_other.ch;
    if(last_state.vfo_other.mr == 1)
    {
        oc = rm08OtherMem(last_state.vfo_other.chan);
        if(oc == NULL) return NULL;
    }
    return (oc->mode == OPMODE_FM) ? oc : NULL;
}

const channel_t *rm08_otherChAny(void)
{
    const channel_t *oc = &last_state.vfo_other.ch;
    if(last_state.vfo_other.mr == 1)
    {
        const channel_t *m = rm08OtherMem(last_state.vfo_other.chan);
        if(m != NULL) oc = m;
    }
    return oc;
}

freq_t rm08_otherRx(void)
{
    const channel_t *oc = rm08_otherCh();
    return (oc != NULL) ? oc->rx_frequency : 0;
}

/* The FM audio spectrum is computed only while a screen shows it: the VFO /
 * memory screens (and the frequency entry over them). The HF waterfall asks
 * for it on its own (threads.c, hf_isOpen). A menu, a decoder or any other
 * screen: no spectrum, its arena block is given back (user, 2026-12-14). */
bool ui_afspecShown(void)
{
    if(standby) return false;           /* screen off: nothing drawn */
    uint8_t sc = state.ui_screen;
    return (sc == MAIN_VFO) || (sc == MAIN_MEM) || (sc == MAIN_VFO_INPUT);
}

/*
 * A decoder kept on VFO A or B (Display -> VfoDec, user 19/12/2026). While that VFO is the one in use on the main screen the
 * receiver runs the decoder there, with its filters and its audio tap, as
 * the decoder screen does -- but the screen stays the one of the VFOs, the
 * last frame under the frequency. Anything else (the other VFO, a menu, a
 * mode) and the VFO is back in FM; nothing of it is saved.
 */
static const uint8_t vfoDecKinds[7] = { DEC_APRS, DEC_POCSAG, DEC_SONDE, DEC_ISM,
                                        DEC_MARINE, DEC_ACARS, DEC_SARSAT };
static const char *const vfoDecNames[7] = { "APRS", "POCSAG", "SONDE", "ISM", "MARINE", "ACARS",
                                            "SARSAT" };
/* settings.vfo_dec: 1..6 on A, 7..12 on B, then SARSAT, added later: 13 on
 * A, 14 on B (the values already stored keep their meaning) */
#define VFODEC_MAX 14
static uint8_t vdVfo(uint8_t vd) { return (vd <= 12) ? (uint8_t) ((vd - 1) / 6) : (uint8_t) (vd - 13); }
static uint8_t vdIdx(uint8_t vd) { return (vd <= 12) ? (uint8_t) ((vd - 1) % 6) : 6; }
static uint32_t vfoDecSar0 = 0;         /* SARSAT: beacons counted when it started */

static long long vdPttT = -100000;      /* last time the PTT was seen */
void ui_vfoDecOff(bool *sync_rtx)
{
    if(state.vfo_dec_bg) { state.vfo_dec_bg = false; *sync_rtx = true; }
    if(!state.vfo_dec_on) return;
    state.vfo_dec_on = false;
    if(state.channel.mode == OPMODE_DECODER)
    {
        state.channel.mode = OPMODE_FM;
        state.txDisable    = false;
        *sync_rtx = true;
    }
}

bool ui_scanOn(uint8_t *vfo);

static void vfoDecSync(bool *sync_rtx)
{
    uint8_t vd = state.settings.vfo_dec;
    uint8_t sc = state.ui_screen;
    uint8_t sv = 0;
    /* the VFO scans the memory channels: its decoder is put aside meanwhile */
    bool    scan = ui_scanOn(&sv) && (vd >= 1) && (vd <= VFODEC_MAX) && (sv == vdVfo(vd));
    bool want = ((sc == MAIN_VFO) || (sc == MAIN_MEM) || (sc == MAIN_VFO_INPUT)) &&
                (vd >= 1) && (vd <= VFODEC_MAX) && !state.sat_on &&
                ((state.settings.vfo_sel & 1u) == vdVfo(vd)) && !scan;
    /* the other VFO in use (user, 20/12/2026): the receiver stays on the VFO
     * of the decoder, the VFO in use is watched (threads.c), a scan on it
     * goes on (slower in the band of the decoder). The PTT gives the
     * receiver back to the VFO in use, until 2.5 s after the end of the
     * transmission */
    {
        long long tn = getTick();
        if(platform_getPttStatus() || state.tone_key) vdPttT = tn;
        bool bg = ((sc == MAIN_VFO) || (sc == MAIN_MEM) || (sc == MAIN_VFO_INPUT)) &&
                  (vd >= 1) && (vd <= VFODEC_MAX) && !state.sat_on &&
                  ((state.settings.vfo_sel & 1u) != vdVfo(vd)) &&
                  !scan && (state.channel.mode == OPMODE_FM) &&
                  ((tn - vdPttT) >= 2500) &&
                  (rm08_vfoChAbs(&state, vdVfo(vd))->mode == OPMODE_FM);
        if(bg)
        {
            uint8_t kind = vfoDecKinds[vdIdx(vd)];
            if(state.vfo_dec_on) ui_vfoDecOff(sync_rtx);
            if(!state.vfo_dec_bg || (state.decoder != kind))
            {
                state.vfo_dec_bg = true;
                state.decoder    = kind;
                state.ism_scan   = false;
                vfoDecSar0       = sarsat_getCount();
                *sync_rtx = true;
            }
            return;
        }
        if(state.vfo_dec_bg) { state.vfo_dec_bg = false; *sync_rtx = true; }
    }
    if(!want)
    {
        ui_vfoDecOff(sync_rtx);
        return;
    }
    uint8_t kind = vfoDecKinds[vdIdx(vd)];
    bool dec = (state.channel.mode == OPMODE_DECODER);
    if((state.channel.mode == OPMODE_FM) || (state.vfo_dec_on && dec && (state.decoder != kind)))
    {
        state.channel.mode = OPMODE_DECODER;
        state.decoder      = kind;
        state.ism_scan     = false;
        state.txDisable    = true;
        state.vfo_dec_on           = true;
        vfoDecSar0         = sarsat_getCount();
        *sync_rtx = true;
    }
}


#ifdef PLATFORM_RM08
/* ------------------------------------------------------------------------
 * Scan of the memory channels marked for it (channel_t.scanList_index, one
 * list; user, 20/12/2026). It runs on ONE VFO, the one in use when it is
 * started, and goes on when another VFO is taken: that VFO is then stepped
 * through the list as a watched VFO, at the pace of the watch.
 *   - the VFO in use: a channel every SCAN_FAST ms, SCAN_SHARED when its
 *     chip also looks at other frequencies (another VFO or APRS in the same
 *     band: they would never be read otherwise);
 *   - a VFO not in use: the next channel once the watch has looked at this
 *     one and found it quiet (radio_rm08Looked).
 * A signal keeps the channel; the scan goes on SCAN_RESUME after its end.
 * Anything received elsewhere (another VFO, an APRS frame held) makes it
 * wait. The PTT on the scanning VFO, a channel chosen by hand or VFO/MR
 * stop it. Never on the VFO kept for APRS.
 * --------------------------------------------------------------------- */
#define SCAN_MAX     200
#define SCAN_RESUME  3000
#define SCAN_CONFIRM 1500        /* a carrier found: that long to hear it (its tone) */

/* (since the evening of 20/12/2026: the channels are probed by the radio
 * driver -- radio_RM08.c, scanStep: the level of each one, a few
 * milliseconds, as the fast scan of the F4HWN firmware -- and the scanning
 * VFO only moves to a channel where a carrier was confirmed. The screen
 * shows the channel being probed.) */
extern freq_t  *radio_rm08ScanBuf(void);
extern void     radio_rm08ScanGo(uint8_t n, uint8_t at);
extern void     radio_rm08ScanStop(void);
extern int16_t  radio_rm08ScanTake(void);
extern uint8_t  radio_rm08ScanAt(void);

static uint8_t   scList[SCAN_MAX];
static uint8_t   scN = 0, scAt = 0, scVfo = 0;
static bool      scOn = false;
static bool      scRunning = false;     /* the driver probes */
static uint8_t   scShown = 0;           /* the channel on the screen while it does */
static freq_t    scKey = 0;             /* where the scanning VFO was left */
static long long scSig = -100000, scDraw = 0;
static bool      scStill = false;       /* it probes and the channel shown does not move */

bool ui_scanOn(uint8_t *vfo)
{
    if(vfo) *vfo = scVfo;
    return scOn;
}

void ui_scanStop(void)
{
    scOn      = false;
    scRunning = false;
    radio_rm08ScanStop();
}

/* the VFO may scan: A or B, not the one kept for APRS */
static bool scanVfoOk(uint8_t vfo)
{
    if(vfo > 1) return false;
    if(state.sat_on) return false;
    if(state.settings.aprs_vfo == (uint8_t) (vfo + 1)) return false;
    return true;
}

/* 0: the scanning VFO is the one in use, 1: it is the other one */
static uint8_t scanD(uint8_t vfo)
{
    uint8_t sel = (uint8_t) (((state.settings.vfo_sel <= 2) ? state.settings.vfo_sel : 0) & 1u);
    return ((vfo & 1u) != sel) ? 1 : 0;
}

/* the frequency of the scanning VFO, d places after the one in use */
static freq_t scanFreq(uint8_t d)
{
    return (d == 0) ? state.channel.rx_frequency : rm08_vfoCh(&state, d)->rx_frequency;
}

bool ui_scanStart(uint8_t vfo)
{
    if(!scanVfoOk(vfo)) return false;
    uint8_t  d   = scanD(vfo);
    /* where that VFO is now: the scan starts after it when it is in the list */
    uint16_t here = 0xFFFF;
    if(d == 0)
    {
        if((state.ui_screen == MAIN_MEM) || (ui_state.last_main_state == MAIN_MEM))
            here = state.channel_index;
    }
    else
    {
        const vfoMem_t *v = &state.vfo_other;
        if(v->mr == 1) here = v->chan;
    }
    ui_scanStop();
    freq_t  *hz = radio_rm08ScanBuf();
    uint16_t n  = cps_rd55_channelCount();
    scN  = 0;
    scAt = 0;
    bool at = false;
    for(uint16_t pos = 0; (pos < n) && (pos < 250) && (scN < SCAN_MAX); pos++)
    {
        channel_t ch;
        if(cps_readChannel(&ch, pos) != 0) continue;
        if((ch.scanList_index == 0) || (ch.mode != OPMODE_FM)) continue;
        if(pos == here) { scAt = scN; at = true; }
        hz[scN]       = ch.rx_frequency;
        scList[scN++] = (uint8_t) pos;
    }
    if(scN == 0) return false;
    if(!at) scAt = (uint8_t) (scN - 1);     /* the first channel of the list first */
    scVfo     = vfo;
    scOn      = true;
    scRunning = false;
    scShown   = scAt;
    scKey     = scanFreq(d);
    scSig     = -100000;
    return true;
}

/* a carrier on channel scAt of the list: the scanning VFO goes there */
static void scanGoTo(uint8_t d, bool *sync_rtx)
{
    uint16_t pos = scList[scAt];
    if(d == 0)
    {
        /* (a decoder kept on the VFO is put aside first: the frequency
         * saved is an FM one) */
        ui_vfoDecOff(sync_rtx);
        channel_t keep = state.channel;
        bool      mem  = (state.ui_screen == MAIN_MEM);
        state.bank_enabled = false;
        if(_ui_fsm_loadChannel((int16_t) pos, sync_rtx) != -1)
        {
            if(!mem)
            {
                state.vfo_channel = keep;
                state.ui_screen   = MAIN_MEM;
            }
        }
    }
    else
    {
        /* the other VFO: on that memory channel (rm08_otherCh reads it) */
        vfoMem_t *v = &state.vfo_other;
        v->mr   = 1;
        v->chan = pos;
        *sync_rtx = true;
    }
    scKey = scanFreq(d);
    redraw_needed = true;
}

static void scanTick(bool *sync_rtx)
{
    extern freq_t radio_rm08Held(void);
    extern freq_t radio_rm08Heard(void);
    if(!scOn) return;
    if(!scanVfoOk(scVfo) || (scN == 0)) { ui_scanStop(); return; }
    long long now = getTick();
    uint8_t   sc  = state.ui_screen;
    bool      mainScr = (sc == MAIN_VFO) || (sc == MAIN_MEM);
    uint8_t   d   = scanD(scVfo);
    bool      ptt = platform_getPttStatus() || state.tone_key;

    /* the PTT on the scanning VFO, or that VFO taken elsewhere by hand (a
     * frequency, VFO/MR, another channel): over */
    if((d == 0) && ptt) { ui_scanStop(); return; }
    freq_t f = scanFreq(d);
    if(mainScr && (f != scKey)) { ui_scanStop(); return; }

    /* a carrier confirmed by the driver (it has stopped there) */
    int16_t hit = radio_rm08ScanTake();
    if((hit >= 0) && (hit < (int16_t) scN))
    {
        scRunning = false;
        scAt      = (uint8_t) hit;
        scShown   = scAt;
        scanGoTo(d, sync_rtx);
        /* heard within SCAN_CONFIRM (a wrong tone never is), else on again */
        scSig = now - (SCAN_RESUME - SCAN_CONFIRM);
        return;
    }

    /* the scanning VFO is heard, where it is: the scan waits, and goes on
     * SCAN_RESUME after the end */
    freq_t h = radio_rm08Heard();
    if((h == f) || ((d != 0) && (radio_rm08Held() == f))) scSig = now;

    /* in a menu, a mode, the frequency entry: it waits too */
    bool want = mainScr && !ptt && ((now - scSig) >= SCAN_RESUME);
    if(want && !scRunning)
    {
        radio_rm08ScanGo(scN, (uint8_t) ((scAt + 1u) % scN));
        scRunning = true;
        scDraw    = now;
    }
    else if(!want && scRunning)
    {
        radio_rm08ScanStop();
        scRunning = false;
        scShown   = scAt;
        redraw_needed = true;
    }
    /* the channels are seen going by, ten times a second at most */
    if(scRunning && ((now - scDraw) >= 100))
    {
        uint8_t a = radio_rm08ScanAt();
        if((a < scN) && (a != scShown))
        {
            scShown = a;
            scDraw  = now;
            redraw_needed = true;
        }
    }
    /* nothing moves on the screen (one channel, a chip that waits): said so */
    bool still = scRunning && ((now - scDraw) >= 1500);
    if(still != scStill)
    {
        scStill = still;
        redraw_needed = true;
    }
}
#endif

/* The sheet of a frame of the decoder kept on a VFO (Display -> DecPop;
 * user, 20/12/2026): until when (0 none, -1 until EXIT) and which frame of
 * the list, 0 the newest. It goes before the sheet of an APRS station. */
#define DECPOP_MS 10000
static long long decPopUntil = 0;
static uint8_t   decPopAt    = 0;
static uint8_t   decPopSkip  = 0;       /* lines of that frame scrolled away */

/* The main screen of the RM-08: its VFOs, drawn by the display driver
 * (the one shown is vfo_sel, vfo_other the next one, vfo_third the one after,
 * ui_v6.c v6_vfoSwap). The framebuffer screen comes back for everything
 * else, pop-ups of the main screen included. */
static void rm08Panel(void)
{
    rm08Panel_t p;
    memset(&p, 0, sizeof(p));
    uint8_t sel = (last_state.settings.vfo_sel <= 2) ? last_state.settings.vfo_sel : 0;
    sel &= 1u;
    bool    mem = (last_state.ui_screen == MAIN_MEM);
    /* transmitting: the power amplifier is driven (APRS, SSTV and the
     * beacons included), or the PTT / 1750 key asks for it. Not
     * state.rtxStatus: nothing updates it, it stays RTX_OFF (the meter
     * never showed the power, user 2026-12-08) */
    extern uint8_t radio_rm08TxApc(void);
    uint8_t apc = radio_rm08TxApc();
    bool    tx  = (apc != 0) ||
                  ((platform_getPttStatus() || last_state.tone_key) &&
                   !last_state.txDisable && !last_state.channel.rx_only);
    long long now = getTick();
    bool    input = (last_state.ui_screen == MAIN_VFO_INPUT);
    bool    main = (last_state.ui_screen == MAIN_VFO) || mem || input;
    bool    popA = (ui_state.aprs_pop_until != 0) && (now < ui_state.aprs_pop_until) && !tx;
    bool    tone = last_state.tone_key && tx;

    /* the sheet of a frame of the decoder kept on a VFO: before the APRS one */
    bool popD = false;
    if(main && (decPopUntil != 0) && !tx && !tone)
    {
        extern bool ui_rm08DecPop(rm08Pop_t *o, uint8_t kind, const char *name, uint8_t *at,
                                   uint8_t *skip, uint8_t left);
        uint8_t left = 16;
        if(decPopUntil > 0)
        {
            long long l = decPopUntil - now;
            left = (l <= 0) ? 0 : (uint8_t) ((16 * l + DECPOP_MS - 1) / DECPOP_MS);
        }
        popD = ui_rm08DecPop(rm08_popBuf(), last_state.decoder,
                              vfoDecNames[vdIdx(last_state.settings.vfo_dec)], &decPopAt, &decPopSkip,
                              left);
        if(popD) p.popup = true;
    }
    /* the station sheet of a received APRS frame, full screen */
    if(main && popA && !tone && !popD)
    {
        extern bool ui_rm08Pop(ui_state_t *ui, rm08Pop_t *o);
        if(ui_rm08Pop(&ui_state, rm08_popBuf())) p.popup = true;
    }
    /* the pop-up, when there is one, is drawn over (kind 3 of the driver):
     * no fallback to the RD-55 screen when it cannot be built */
    /* the 1750 key keeps this screen (with its two VFOs), a plate in the
     * block of the VFO in use shows the tone (user, 2026-12-14) */
    p.native   = main;
    p.toneHz   = tone ? (uint16_t) (1750 + (int) last_state.settings.tone_trim) : 0;
    p.locked   = ui_state.input_locked;
    p.active   = sel;
    /* receiving = the squelch is open, as on the RD-55 screen */
    p.status   = tx ? 2 : (rtx_rxSquelchOpen() ? 1 : 0);
    p.spectrum = (last_state.settings.afspec_off == 0) &&
                 (last_state.channel.mode == OPMODE_FM);
    p.rssi     = (int16_t) last_state.rssi;
    p.txApc    = apc;
    p.vbat     = last_state.v_bat;
    p.charge   = last_state.charge;

    rm08Vfo(&p.vfo[sel], &last_state.channel, mem || last_state.chan_mem,
             last_state.channel_index);
    if(input)
    {
        /* frequency entry, in the block of the VFO in use only: the digits
         * typed so far, dashes for the rest (as the RD-55 screen) */
        char d[6];
        for(uint8_t i = 0; i < 6; i++)
            d[i] = (i < ui_state.v6_ndigits) ? (char) ('0' + ui_state.v6_digits[i]) : '-';
        snprintf(p.vfo[sel].input, sizeof(p.vfo[sel].input), "%c%c%c.%c%c%c",
                 d[0], d[1], d[2], d[3], d[4], d[5]);
    }
    /* two VFOs: the other one is the other block (with the three-VFO
     * arithmetic, B in use put A's block on the unused third VFO: A on a
     * memory showed a VFO frequency, user 2026-12-14) */
    {
        const channel_t *oc = &last_state.vfo_other.ch;
        if(last_state.vfo_other.mr == 1)
        {
            const channel_t *m = rm08OtherMem(last_state.vfo_other.chan);
            if(m != NULL) oc = m;
        }
        rm08Vfo(&p.vfo[sel ^ 1u], oc,
                 last_state.vfo_other.mr == 1, last_state.vfo_other.chan);
    }
    /* the scan probes: the channel it is on, on the scanning VFO (that VFO
     * itself stays where it was until a carrier is found) */
    if(scOn && scRunning && (scVfo <= 1) && (scShown < scN) && !input)
    {
        static channel_t sch;
        static uint16_t  schPos = 0xFFFF;
        uint16_t pos = scList[scShown];
        if((pos == schPos) || (cps_readChannel(&sch, pos) == 0))
        {
            schPos = pos;
            rm08Vfo(&p.vfo[scVfo], &sch, true, pos);
        }
        else schPos = 0xFFFF;
        p.vfo[scVfo].sweep = scStill ? 1 : 0;
    }
    {
        extern bool   radio_rm08WatchOn(void);
        extern freq_t radio_rm08Heard(void);
        uint8_t a = last_state.settings.aprs_vfo;
        if((a >= 1) && (a <= 3)) p.vfo[a - 1].aprs = 1;
        if(scOn && (scVfo <= 1))
        {
            p.vfo[scVfo].scan   = 1;
            p.vfo[scVfo].scanAt = (uint8_t) (scShown + 1u);
            p.vfo[scVfo].scanN  = scN;
        }
        p.dual = radio_rm08WatchOn();
        /* the watch plays another VFO than the one in use: marked (never
         * while transmitting: the meter shows the power of the VFO in use) */
        freq_t h = tx ? 0 : radio_rm08Heard();
        p.rxRow = -1;
        /* the main frequency itself (the squelch of the VFO in use is
         * open): no other row, even when the other VFO is on the same
         * frequency -- its block took the meter (RM-08, user 2026-12-14) */
        /* (a decoder on the other VFO: the VFO in use is then a watched one) */
        if((h == last_state.channel.rx_frequency) && !last_state.vfo_dec_bg) h = 0;
        for(uint8_t i = 0; (i < 3) && (h != 0); i++)
            if(((i != sel) || last_state.vfo_dec_bg) && (p.vfo[i].rxHz == h))
            { p.vfo[i].heard = 1; p.rxRow = (int8_t) i; }
    }
    /* the decoder runs on the VFO that is not in use: its name on that VFO */
    p.decBgRow = -1;
    if(last_state.vfo_dec_bg)
    {
        uint8_t vd = last_state.settings.vfo_dec;
        p.decBgRow = (int8_t) vdVfo(vd);
        snprintf(p.decBg, sizeof(p.decBg), "%s", vfoDecNames[vdIdx(vd)]);
    }
    p.stepHz = freq_steps[v6_stepIdx(&last_state)];   /* 26-30 MHz: their own */
    if(last_state.vfo_dec_on && (last_state.channel.mode == OPMODE_DECODER))
    {
        static declog_entry_t top;      /* 250 bytes: not on the stack */
        uint32_t total = 0;
        uint8_t  vd = last_state.settings.vfo_dec;
        snprintf(p.decName, sizeof(p.decName), "%s", vfoDecNames[vdIdx(vd)]);
        /* SARSAT keeps its own report: the beacon is read in the history,
         * once one came in since the decoder started on this VFO */
        if(last_state.decoder == DEC_SARSAT)
        {
            static declog_histItem_t sar;
            static uint32_t sarSeq = 0;
            static bool     sarOk  = false;
            static uint16_t sarN   = 0;         /* times this beacon came in */
            static char     sarId[DECLOG_CHARS];
            uint32_t sq = sarsat_getCount();
            if(sq == vfoDecSar0) { sarOk = false; sarN = 0; sarId[0] = '\0'; }
            else if(sq != sarSeq)
            {
                sarOk = false;
                uint8_t n = declog_histCount();
                for(uint8_t k = 0; (k < n) && !sarOk; k++)
                    sarOk = declog_histAt(k, &sar) && (sar.kind == DEC_SARSAT);
                /* (not in the history yet: asked again at the next frame) */
                if(sarOk)
                {
                    bool same = (strncmp(sarId, sar.e.line[0], sizeof(sarId)) == 0);
                    sarN = same ? (uint16_t) (sarN + (sq - sarSeq)) : 1;
                    snprintf(sarId, sizeof(sarId), "%s", sar.e.line[0]);
                    sarSeq = sq;
                }
            }
            p.decCount = (uint16_t) (sq - vfoDecSar0);
            if(sarOk)
            {
                /* the ID with the times it came in, the position next (user,
                 * 19/12/2026), then what is left of the report */
                snprintf(p.decLine[0], sizeof(p.decLine[0]), "%.19s x%u", sar.e.line[0], (unsigned) sarN);
                p.decCol[0] = sar.e.color[0];
                p.decN = 1;
                for(uint8_t pass = 0; pass < 2; pass++)
                    for(uint8_t k = 1; (k < sar.e.nlines) && (k < DECLOG_LINES) && (p.decN < 4); k++)
                    {
                        if(sar.e.line[k][0] == '\0') continue;
                        if((sar.e.color[k] == DL_POS) != (pass == 0)) continue;
                        snprintf(p.decLine[p.decN], sizeof(p.decLine[0]), "%s", sar.e.line[k]);
                        p.decCol[p.decN++] = sar.e.color[k];
                    }
            }
        }
        else
        if((declog_kind() == last_state.decoder) && declog_getTop(&top, &total))
        {
            p.decCount = (uint16_t) total;
            for(uint8_t k = 0; (k < top.nlines) && (k < DECLOG_LINES) && (p.decN < 4); k++)
            {
                if(top.line[k][0] == '\0') continue;
                snprintf(p.decLine[p.decN], sizeof(p.decLine[0]), "%s", top.line[k]);
                p.decCol[p.decN++] = top.color[k];
            }
        }
    }
    p.sql    = last_state.settings.sqlLevel;

    /* left of the status bar, where the "VFO A" tab used to be (user,
     * 2026-12-16): the GPS, the Bluetooth link and the APRS beacon */
#ifdef CONFIG_GPS
    if(last_state.settings.gps_enabled)
    {
        uint8_t q = last_state.gps_data.fix_quality;
        bool    fix = (q != FIX_QUALITY_NO_FIX) && (q != FIX_QUALITY_ESTIMATED);
        p.gps  = fix ? 2 : 1;
        p.sats = fix ? last_state.gps_data.satellites_tracked : 0;
    }
#endif
    if(rd55bt_on())
    {
        /* the module never tells whether a phone is connected: a frame of
         * the application in the last ten seconds says it is */
        uint32_t last = btlink_lastFrame();
        p.bt = ((last != 0) && (((uint32_t) now - last) < 10000u)) ? 2 : 1;
        #ifdef PLATFORM_RM08
        extern bool rm08bt_audio(void);
        extern void rm08bt_store(void);
        rm08bt_store();
        if(rm08bt_audio()) p.bt = 2;        /* audio link with a phone or a headset */
        #endif
    }
    {
        uint32_t bcn = 0;
        if((last_state.channel.mode == OPMODE_FM) && aprstx_nextIn(&bcn))
        {
            p.bcn    = 1;
            p.bcnSec = (uint16_t) ((bcn < 60000u) ? bcn : 59999u);
        }
    }
    rm08_panelSet(&p);
}
#endif

void ui_saveState()
{
    last_state = state;
    #ifdef PLATFORM_RM08
    rm08Panel();
    #endif
}

#ifdef CONFIG_GPS
static uint16_t priorGPSSpeed = 0;
static int16_t  priorGPSAltitude = 0;
static int16_t  priorGPSDirection = 500; // impossible value init.
static uint8_t  priorGPSFixQuality= 0;
static uint8_t  priorGPSFixType = 0;
static uint8_t  priorSatellitesInView = 0;
static uint32_t vpGPSLastUpdate = 0;

static enum vpGPSInfoFlags GetGPSDirectionOrSpeedChanged()
{
    if (!state.settings.gps_enabled)
        return vpGPSNone;

    uint32_t now = getTick();
    if (now - vpGPSLastUpdate < 8000)
        return vpGPSNone;

    enum vpGPSInfoFlags whatChanged = vpGPSNone;

    if (state.gps_data.fix_quality != priorGPSFixQuality)
    {
        whatChanged |= vpGPSFixQuality;
        priorGPSFixQuality= state.gps_data.fix_quality;
    }

    if (state.gps_data.fix_type != priorGPSFixType)
    {
        whatChanged |= vpGPSFixType;
        priorGPSFixType = state.gps_data.fix_type;
    }

    if (state.gps_data.speed != priorGPSSpeed)
    {
        whatChanged |= vpGPSSpeed;
        priorGPSSpeed = state.gps_data.speed;
    }

    if (state.gps_data.altitude != priorGPSAltitude)
    {
        whatChanged |= vpGPSAltitude;
        priorGPSAltitude = state.gps_data.altitude;
    }

    if (state.gps_data.tmg_true != priorGPSDirection)
    {
        whatChanged |= vpGPSDirection;
        priorGPSDirection = state.gps_data.tmg_true;
    }

    if (state.gps_data.satellites_in_view != priorSatellitesInView)
    {
        whatChanged |= vpGPSSatCount;
        priorSatellitesInView = state.gps_data.satellites_in_view;
    }

    if (whatChanged)
        vpGPSLastUpdate=now;

    return whatChanged;
}
#endif // CONFIG_GPS

/*
 * SARSAT beacon receiver: enter from the menu or the side key. The 406 MHz
 * beacons live in the UHF band, refuse to start anywhere else (the UV-K5
 * firmware of the project does the same): a manual open on a VHF channel
 * would only show hiss with no hint why.
 */
bool _ui_freqValid(freq_t freq)
{
    return _ui_freq_check_limits(freq);
}

/*
 * Decoder modes (SARSAT, APRS, POCSAG, sondes, SSTV, ISM): the channel goes
 * to the receive-only decoder opmode, the decoder kind is passed to the rtx
 * thread through state.decoder. A frequency outside the mode's range (APRS
 * off 144-146 MHz, ISM off 433 MHz...) is replaced by the mode default and
 * restored on exit, like the radio mode.
 */
const uint8_t aprsPopTimes[APRS_POP_N] = {10, 20, 30, 60, 0, 5};

/*
 * Background APRS (UV-K5 v6): the FM mode decodes 144-148 MHz while
 * listening. A new frame lights the screen and opens a popup on the main
 * screens for the time set in Modes -> AprsPop.
 */
/* FM listening where the background APRS decoder runs (threads.c aprsListen) */
static bool _ui_aprsBand(void)
{
#ifdef PLATFORM_RD55
#ifdef PLATFORM_RM08
    {
        extern bool radio_rm08SecondRxOn(void);
        bool act = false;
        (void) rm08_aprsVfoFreq(&state, &act);
        if((state.settings.aprs_fm_off == 0) && (state.channel.mode == OPMODE_FM) &&
           (act || radio_rm08SecondRxOn())) return true;
    }
#endif
    return (state.settings.aprs_fm_off == 0) && (state.channel.mode == OPMODE_FM) &&
           cps_rd55_isAprsFreq(state.channel.rx_frequency);
#else
    return (state.settings.aprs_fm_off == 0) && (state.channel.mode == OPMODE_FM) &&
           (state.channel.rx_frequency >= 144000000) &&
           (state.channel.rx_frequency <= 148000000);
#endif
}

/*
 * Open squelch that does not light the screen:
 * - in the modes (SARSAT, APRS, POCSAG, sonde, SSTV, ISM) only a decode does,
 *   so the screen goes dark after BLTime when nothing is decoded;
 * - in FM on the APRS band with AprsBL = FRAME and the popup on, as the v6
 *   "Light on frame" (popup off: the squelch lights it, as on the v6).
 */
static bool _ui_quietSquelch(void)
{
    if(state.channel.mode == OPMODE_DECODER) return true;
    uint8_t idx = (state.settings.aprs_popup < APRS_POP_N) ? state.settings.aprs_popup : 0;
    return (state.settings.aprs_bl == 0) && (aprsPopTimes[idx] != 0) && _ui_aprsBand();
}

/* Something decoded in the modes: a new log entry (APRS, POCSAG, sonde,
 * ISM), a SARSAT beacon or SSTV lines. Called on every status event so the
 * counters never go stale. */
static bool _ui_modeActivity(void)
{
    static uint32_t dl = 0, sar = 0, sstv = 0;
    bool act = false;
    uint32_t s = declog_seq();
    if(s != dl)   { dl = s;   act = true; }
    s = sarsat_getSeq();
    if(s != sar)  { sar = s;  act = true; }
    s = sstv_getView()->lines;
    if(s != sstv) { sstv = s; act = true; }
#ifdef PLATFORM_RM08
    /* APRS decoded beside the decoder kept on a VFO */
    static uint32_t side = 0;
    s = declog_sideSeq();
    if(s != side) { side = s; act = true; }
#endif
    /* whatever the mode: a frame of the background APRS in FM lights the
     * screen like one of a decoder mode (user, 19/12/2026) */
    return act;
}

/* the screen the ADRASEC request came over: EXIT goes back to it when it
 * is one that holds a mode (HF, satellites, decoder), which would otherwise
 * stay half open behind a VFO screen (inventory 2026-12-14) */
static uint8_t adrFrom = MAIN_VFO;

static void _ui_aprsTick(long long now)
{
    /* PCT_Report "ADRASEC" position request: the sticky coordinate screen
     * opens on reception whatever the popup setting, wakes the screen, and
     * only EXIT closes it (after the RP2040) */
    if(aprsmsg_adrPending() && (state.ui_screen != MENU_ADRASEC) && !standby)
    {
        aprsmsg_adrOpened();
        if((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM))
            ui_state.last_main_state = state.ui_screen;
        adrFrom         = state.ui_screen;
        state.ui_screen = MENU_ADRASEC;
        redraw_needed   = true;
    }
    if(aprsmsg_adrPending() && standby)
    {
        _ui_exitStandby(now);
        /* opened on the next tick, once the screen is awake */
    }

    if((ui_state.aprs_pop_until != 0) && (now >= ui_state.aprs_pop_until))
    {
        ui_state.aprs_pop_until = 0;
        // v6 "Light on frame": dark again ~1 s after the popup timed out
        if(_ui_quietSquelch()) bl_dim_at = now + 1000;
    }

    /* a new frame only: the log starts again from 0 when a decoder mode is
     * left (declog_attach), which used to arm a pop-up with nothing to show
     * -- on the RM-08 the RD-55 VFO screen for the pop-up time (user,
     * 2026-12-06, between decoder tests) */
#ifdef PLATFORM_RM08
    /* an APRS frame decoded beside the decoder kept on a VFO (Display ->
     * VfoDec): its station sheet, as in FM */
    {
        static uint32_t sideSeen = 0;
        uint32_t ss = declog_sideSeq();
        if(ss != sideSeen)
        {
            sideSeen = ss;
            uint8_t pi = (state.settings.aprs_popup < APRS_POP_N) ? state.settings.aprs_popup : 0;
            if((state.vfo_dec_on || state.vfo_dec_bg) && (aprsPopTimes[pi] != 0) &&
               ((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM)))
            {
                ui_state.aprs_pop_until = now + 1000LL * aprsPopTimes[pi];
                _ui_exitStandby(now);
            }
        }
    }
#endif
    uint32_t seq = declog_seq();
    if(seq == ui_state.aprs_seq) return;
    bool fresh = (seq > ui_state.aprs_seq);
    ui_state.aprs_seq = seq;
    if(!fresh) return;

    /* did the digipeater repeat this frame? Taken for every new entry, so a
     * repeat is never shown on a later frame */
    if(!aprstx_digiTake(ui_state.aprs_digi, sizeof(ui_state.aprs_digi)))
        ui_state.aprs_digi[0] = '\0';

    bool mainScr = (state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM);
    if(!mainScr || (state.channel.mode != OPMODE_FM) || (declog_kind() != DEC_APRS))
        return;
    uint8_t idx = (state.settings.aprs_popup < APRS_POP_N) ? state.settings.aprs_popup : 0;
    if(aprsPopTimes[idx] == 0) return;

    /* every decoded frame gets its popup, also the same station again a
     * few seconds later: only the digipeater filters repeats (aprs_digi.c) */
    ui_state.aprs_pop_until = now + 1000LL * aprsPopTimes[idx];
    _ui_exitStandby(now);
}

/* the mode in use was opened from the menu: leaving it goes back there, at
 * the entry it was opened from, instead of the VFO (user, 2026-11-18) */
static bool modeFromMenu = false;

void _ui_openMode(uint8_t kind, bool *sync_rtx)
{
    if(kind >= DEC_COUNT) return;
    #ifdef PLATFORM_RD55
    btlink_dropModeRequest();       /* this choice wins over an older one of the app */
    #endif
#ifdef PLATFORM_RM08
    ui_vfoDecOff(sync_rtx);         /* the decoder kept on the VFO: the mode takes over */
#endif
    const modeDef_t *m = _ui_modeDef(kind);
    modeFromMenu = (state.ui_screen == MENU_TOP);

    if((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM))
        ui_state.last_main_state = state.ui_screen;

    if(state.channel.mode != OPMODE_DECODER)
    {
        ui_state.sarsat_prev_mode = state.channel.mode;
        ui_state.dec_retuned      = false;
        state.dec_restore         = false;
    }

    freq_t f = state.channel.rx_frequency;
    /* sondes re-tuned for amateur use transmit in the 70 cm band: a VFO
     * already on 430-440 MHz is kept */
    bool hamSonde = (kind == DEC_SONDE) && (f >= 430000000) && (f <= 440000000);
    ui_state.dec_fin = false;
    if((m->def != 0) && ((f < m->lo) || (f > m->hi)) && !hamSonde && _ui_freq_check_limits(m->def))
    {
        if(!ui_state.dec_retuned)
        {
            ui_state.dec_prev_rx = state.channel.rx_frequency;
            ui_state.dec_prev_tx = state.channel.tx_frequency;
            ui_state.dec_retuned = true;
            state.dec_rx      = ui_state.dec_prev_rx;
            state.dec_tx      = ui_state.dec_prev_tx;
            state.dec_restore = true;
        }
        state.channel.rx_frequency = m->def;
        state.channel.tx_frequency = m->def;
    }

    state.channel.mode          = OPMODE_DECODER;
    state.decoder               = kind;
    state.ism_scan              = false;
    state.settings.decoder_last = kind;
    state.txDisable             = true;
    *sync_rtx = true;

    ui_state.dec_kind   = kind;
    ui_state.dec_cursor = kind;
    ui_state.dec_view   = 0;
    ui_state.dec_scroll = 0;
    ui_state.dec_seq    = declog_seq();
    ui_state.sarsat_view        = 0;
    ui_state.sarsat_scroll      = 0;
    ui_state.sarsat_hist        = 0;
    ui_state.sarsat_seq         = sarsat_getSeq();
    ui_state.sarsat_flash_until = 0;
    ui_state.menu_selected      = 0;
    state.ui_screen = (kind == DEC_SARSAT) ? MAIN_SARSAT : MAIN_DECODER;
}

#ifdef PLATFORM_RM08
/* A decoder is given to VFO A or B (Display -> VfoDec): that VFO goes on the
 * frequency of the mode, as when the mode is opened (user, 19/12/2026) */
void ui_vfoDecTune(uint8_t vd, bool *sync_rtx)
{
    if((vd < 1) || (vd > VFODEC_MAX)) return;
    uint8_t kind = vfoDecKinds[vdIdx(vd)];
    freq_t  def  = _ui_modeDef(kind)->def;
    /* POCSAG has no frequency of its own as a mode (it keeps the VFO): here
     * 173.700 MHz (user, 19/12/2026) */
    if(kind == DEC_POCSAG) def = 173700000;
    if((def == 0) || !_ui_freq_check_limits(def)) return;
    uint8_t sel = (uint8_t) (state.settings.vfo_sel & 1u);
    if(vdVfo(vd) == sel)
    {
        if(ui_state.last_main_state == MAIN_MEM)
        {
            state.channel = state.vfo_channel;
            ui_state.last_main_state = MAIN_VFO;
        }
        state.channel.rx_frequency = def;
        state.channel.tx_frequency = def;
    }
    else
    {
        /* the other VFO: off its memory channel, on the frequency */
        state.vfo_other.mr = 0;
        state.vfo_other.ch.rx_frequency = def;
        state.vfo_other.ch.tx_frequency = def;
    }
    *sync_rtx = true;
}
#endif

void _ui_closeMode(bool *sync_rtx)
{
    #ifdef PLATFORM_RD55
    btlink_dropModeRequest();
    #endif
    state.ism_scan = false;
    uint8_t prev = ui_state.sarsat_prev_mode;
    if((prev == OPMODE_DECODER) || (prev == OPMODE_NONE))
        prev = OPMODE_FM;
    state.channel.mode = prev;
    if(ui_state.dec_retuned)
    {
        state.channel.rx_frequency = ui_state.dec_prev_rx;
        state.channel.tx_frequency = ui_state.dec_prev_tx;
        ui_state.dec_retuned = false;
    }
    state.dec_restore = false;
    state.txDisable = false;
    *sync_rtx = true;
    state.ui_screen = modeFromMenu ? MENU_TOP : ui_state.last_main_state;
    modeFromMenu = false;
}

static void _ui_sarsatEnter(bool *sync_rtx)
{
    _ui_openMode(DEC_SARSAT, sync_rtx);
}

/*
 * Frequency entry inside a mode (#): six digits MHz.kHz, whatever the VFO
 * step, applied once complete or on MENU (zeros behind); EXIT deletes a
 * digit then gives up. The VFO gets its own frequency back when the mode is
 * left. lo / hi: limits of the mode (0: those of the radio only).
 */
static void _ui_decFreqKeys(kbd_msg_t msg, bool *sync_rtx, freq_t lo, freq_t hi)
{
    bool apply = false;
    if(input_isNumberPressed(msg))
    {
        if(!msg.long_press && (ui_state.v6_ndigits < 6))
            ui_state.v6_digits[ui_state.v6_ndigits++] = input_getPressedNumber(msg);
        apply = (ui_state.v6_ndigits >= 6);
    }
    else if(msg.keys & KEY_ENTER)
        apply = (ui_state.v6_ndigits > 0);
    else if(msg.keys & KEY_ESC)
    {
        if(ui_state.v6_ndigits > 1) ui_state.v6_ndigits--;
        else ui_state.dec_fin = false;
    }
    else
        ui_state.dec_fin = false;

    if(apply)
    {
        uint32_t khz = 0;
        for(uint8_t i = 0; i < 6; i++)
            khz = khz * 10 + ((i < ui_state.v6_ndigits) ? ui_state.v6_digits[i] : 0);
        freq_t nf = (freq_t) khz * 1000u;
        bool ok = _ui_freq_check_limits(nf);
        if((hi != 0) && ((nf < lo) || (nf > hi))) ok = false;
        if(ok)
        {
            if(!ui_state.dec_retuned)
            {
                ui_state.dec_prev_rx = state.channel.rx_frequency;
                ui_state.dec_prev_tx = state.channel.tx_frequency;
                ui_state.dec_retuned = true;
                state.dec_rx      = ui_state.dec_prev_rx;
                state.dec_tx      = ui_state.dec_prev_tx;
                state.dec_restore = true;
            }
            state.channel.rx_frequency = nf;
            state.channel.tx_frequency = nf;
            state.ism_scan = false;
            *sync_rtx = true;
        }
        ui_state.dec_fin = false;
    }
    if(!ui_state.dec_fin) ui_state.v6_ndigits = 0;
}

static void _ui_sarsatExit(bool *sync_rtx)
{
    _ui_closeMode(sync_rtx);
}

static void _ui_openLauncher(void)
{
    if((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM))
        ui_state.last_main_state = state.ui_screen;
    ui_state.dec_cursor = (state.settings.decoder_last < DEC_COUNT) ? state.settings.decoder_last : 0;
    state.ui_screen = MODES_LAUNCHER;
}

/* ------------------------------------------------------------------------
 * Programmable side keys, like the UV-K5 (MENU -> Radio): F1, MONI and F2,
 * each with a short and a long press function, on the VFO / MR screens.
 * A key whose long function is set runs its short one on release.
 * --------------------------------------------------------------------- */

const char *const keyFnNames[KF_COUNT] =
{
    "OFF", "MODES", "MACRO", "MON", "POWER", "W/N", "LOCK",
    "SPEC", "VFO/MR", "APRS", "SARSAT", "SCREEN", "-", "VOICE",
    "A/B", "BEACON", "1750", "SCAN"
};

/* defaults (stored 0): F1 modes / lock, MONI OpenRTX macro menu as before,
 * F2 modes / monitor, P1 VFO A/B / VFO-MR, P2 power / W-N */
#ifdef PLATFORM_RD55
/* RD-55 Pro. The VFO/MR key (F1) and the A/B key (F2) do what is printed on
 * them, at once (no long press function), and are not settable. The three
 * other keys are: P1 the key right of A/B (modes / lock), MONI and P2 the two
 * side keys (macro menu, power / W-N) */
static const uint8_t keyFnDefault[KEY_SLOTS] =
{
    /* RM-08: the "-" key (MONI): monitor on / off, held: the modes; the
     * macro menu of OpenRTX stayed latched and took the MENU key away
     * (user, 2026-12-14) */
    KF_VFOMR, KF_NONE, KF_MONITOR, KF_MODES, KF_VFOAB, KF_NONE,
    KF_MODES, KF_LOCK, KF_POWER, KF_WN
};
#define KEY_SLOT_FIXED(slot) (((slot) < 2) || (((slot) >= 4) && ((slot) < 6)))
#else
static const uint8_t keyFnDefault[KEY_SLOTS] =
{
    KF_MODES, KF_LOCK, KF_MACRO, KF_MACRO, KF_MODES, KF_MONITOR,
    KF_VFOAB, KF_VFOMR, KF_POWER, KF_WN
};
#define KEY_SLOT_FIXED(slot) (false)
#endif

/* where a slot is stored: side keys in keyfn[], P1 / P2 in keyfn2[] */
static uint8_t *keyFnStore(uint8_t slot)
{
    return (slot < 6) ? &state.settings.keyfn[slot] : &state.settings.keyfn2[slot - 6];
}

uint8_t ui_keyFn(uint8_t slot)
{
    /* the key under the PTT of the hand microphone (KEY_F5): 1750 Hz, fixed */
    if(slot == KEY_SLOTS)     return KF_1750;
    if(slot == KEY_SLOTS + 1) return KF_NONE;
    if(slot >= KEY_SLOTS) return KF_NONE;
    if(KEY_SLOT_FIXED(slot)) return keyFnDefault[slot];
    uint8_t v = *keyFnStore(slot);
    if((v == 0) || (v > KF_COUNT)) return keyFnDefault[slot];
    return (uint8_t) (v - 1);
}

void ui_setKeyFn(uint8_t slot, uint8_t fn)
{
    if((slot >= KEY_SLOTS) || (fn >= KF_COUNT) || KEY_SLOT_FIXED(slot)) return;
    *keyFnStore(slot) = (fn == keyFnDefault[slot]) ? 0 : (uint8_t) (fn + 1);
}

static void _ui_keyFnRun(uint8_t fn, bool *sync_rtx)
{
    static const uint32_t pwr[3] = {1000, 2500, 5000};

    if(ui_state.input_locked && (fn != KF_LOCK)) return;

    switch(fn)
    {
        case KF_MODES:
            _ui_openLauncher();
            break;
        case KF_MACRO:
            macro_latched = !macro_latched;
            macro_menu    = macro_latched;
            break;
        case KF_MONITOR:
            state.monitor = !state.monitor;
            *sync_rtx = true;
            break;
        case KF_POWER:
        {
            uint32_t p = state.channel.power;
            state.channel.power = (p >= 4000) ? pwr[0] : (p >= 2000) ? pwr[2] : pwr[1];
            *sync_rtx = true;
            break;
        }
        case KF_WN:
            state.channel.bandwidth = (state.channel.bandwidth == BW_12_5) ? BW_25 : BW_12_5;
            *sync_rtx = true;
            break;
        case KF_LOCK:
            ui_state.input_locked = !ui_state.input_locked;
            break;
        case KF_SPECTRE:
            state.settings.afspec_off = state.settings.afspec_off ? 0 : 1;
            *sync_rtx = true;
            break;
#ifdef PLATFORM_RM08
        case KF_SCAN:
            /* the scan of the marked memory channels, on the VFO in use */
            if(scOn) ui_scanStop();
            else if((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM))
                (void) ui_scanStart((state.settings.vfo_sel <= 2) ? state.settings.vfo_sel : 0);
            break;
#endif
        case KF_VFOMR:
            if(state.ui_screen == MAIN_VFO)
            {
                state.vfo_channel = state.channel;
                int res = _ui_fsm_loadChannel(state.channel_index, sync_rtx);
#ifdef PLATFORM_RD55
                // no channel of the user (left): the APRS one
                if(res == -1) res = _ui_fsm_loadChannel(RD55_APRS_POS, sync_rtx);
#endif
                if(res != -1)
                    state.ui_screen = MAIN_MEM;
            }
            else
            {
                state.channel = state.vfo_channel;
                *sync_rtx = true;
                state.ui_screen = MAIN_VFO;
            }
            break;
        case KF_APRS:
            _ui_openMode(DEC_APRS, sync_rtx);
            break;
        case KF_BEACON:
            /* APRS beacon on the current FM frequency */
            if(state.channel.mode == OPMODE_FM) aprstx_request();
            break;
        case KF_SARSAT:
            _ui_openMode(DEC_SARSAT, sync_rtx);
            break;
        case KF_SCREEN:
            _ui_enterStandby();
            break;
        case KF_BRIGHT:
            /* former brightness steps: the backlight is no longer dimmed
             * (1 kHz buzz in the audio); the slot keeps the numbering of
             * the stored key functions */
            break;
        case KF_VOICE:
            if(state.settings.vpLevel > vpBeep)
                vp_replayLastPrompt();
            break;
        case KF_VFOAB:
            v6_vfoSwap(sync_rtx);
            break;
        default:
            break;
    }
}

/* Returns true when the event was a side key (or P1 / P2) press / long press
 * / release handled here. MONI with the MACRO function keeps the OpenRTX
 * macro menu (MONI held + a digit, long press latches it). */
static bool _ui_sideKeys(kbd_msg_t msg, bool *sync_rtx)
{
    /* and the key under the PTT of the hand microphone, slots 10 / 11 */
    static const uint32_t mask[6] = {KEY_F1, KEY_MONI, KEY_F2, KEY_P1, KEY_P2, KEY_F5};
    const uint8_t nKeys = (uint8_t) (sizeof(mask) / sizeof(mask[0]));
    static uint8_t pending = 0;               /* key + 1 waiting for its release */
    static uint8_t toneKey = 0;               /* key + 1 holding the 1750 Hz tone */

    bool mainScr = ((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM)) &&
                   (ui_state.edit_mode == false);
    if(!mainScr || macro_menu)
    {
        pending = 0;
        if(state.tone_key) { state.tone_key = false; *sync_rtx = true; }
        toneKey = 0;
        return false;
    }

    /* function 1750: transmission with the tone as long as the key is held */
    if(toneKey != 0)
    {
        if((msg.keys & mask[toneKey - 1]) == 0)
        {
            toneKey = 0;
            state.tone_key = false;
            *sync_rtx = true;
        }
        return true;
    }

    /* release of a key that waited: its short function */
    if((pending != 0) && ((msg.keys & mask[pending - 1]) == 0))
    {
        uint8_t k = (uint8_t) (pending - 1);
        pending = 0;
        _ui_keyFnRun(ui_keyFn((uint8_t) (2 * k)), sync_rtx);
        return true;
    }

    for(uint8_t k = 0; k < nKeys; k++)
    {
        if((msg.keys & mask[k]) == 0) continue;
        uint8_t fs = ui_keyFn((uint8_t) (2 * k));
        uint8_t fl = ui_keyFn((uint8_t) (2 * k + 1));
        if((k == 1) && (fs == KF_MACRO)) return false;      /* legacy MONI */

        bool lockd = ui_state.input_locked;
        if(msg.long_press)
        {
            if(pending == k + 1)
            {
                pending = 0;
                if(fl == KF_1750)
                {
                    /* on the long press: tone from now until the release */
                    if(!lockd && (state.channel.mode == OPMODE_FM))
                    {
                        toneKey = (uint8_t) (k + 1);
                        state.tone_key = true;
                        *sync_rtx = true;
                    }
                }
                else
                    _ui_keyFnRun(fl, sync_rtx);
            }
            return true;
        }
        if(fs == KF_1750)
        {
            /* on the short press: at once, the long function is not used */
            if(!lockd && (state.channel.mode == OPMODE_FM))
            {
                toneKey = (uint8_t) (k + 1);
                state.tone_key = true;
                *sync_rtx = true;
            }
            return true;
        }
        if(fl == KF_NONE) _ui_keyFnRun(fs, sync_rtx);       /* at once */
        else              pending = (uint8_t) (k + 1);      /* on release */
        return true;
    }
    return false;
}

static bool mrRestored = false;     /* VFO / MR choice of the shown VFO restored at power-on */

/*
 * Codeplug channel or VFO: where the DMR channel settings come from (the
 * menus keep the main screen they were opened from), what the flash keeps as
 * the VFO (state.c savedChannel) and the VFO / MR choice of the VFO shown for
 * the next power-on. Run on every event: a side key that switches VFO <-> MR
 * returns before the end of the key handling, and the state then stayed
 * "VFO" until another key (2026-11-15: MR not restored after a restart, and
 * the memory channel saved as the VFO frequency).
 */
static void _ui_syncMem(bool *sync_rtx)
{
    if(!mrRestored) return;             /* not before the power-on restore */

    bool mem = state.chan_mem;
    if(state.ui_screen == MAIN_MEM) mem = true;
    if((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_VFO_INPUT)) mem = false;
    if(mem != state.chan_mem)
    {
        state.chan_mem = mem;
        *sync_rtx = true;
    }
    uint8_t cm = mem ? 1 : 0;
    if((state.vfo_other.cur_mr != cm) ||
       (mem && (state.vfo_other.cur_chan != state.channel_index)))
    {
        state.vfo_other.cur_mr   = cm;
        state.vfo_other.cur_chan = state.channel_index;
    }
}

#ifdef PLATFORM_RM08
/*
 * The VFO given to APRS (Channels -> AprsVFO) is locked on the APRS channel
 * (memory 200) for as long as it is: put there at power-on and whenever it
 * is found elsewhere, so the knob, the keypad, the frequency entry and
 * VFO / MR cannot move it (user, 19/12/2026: it had to be validated again
 * after each power-on to be on the APRS frequency). Free again with AprsVFO
 * on another choice.
 */
static void aprsVfoLock(bool *sync_rtx)
{
    uint8_t a = state.settings.aprs_vfo;
    if((a < 1) || (a > 2)) return;
    uint8_t me = (uint8_t) (((state.settings.vfo_sel <= 2) ? state.settings.vfo_sel : 0) & 1u);
    if((uint8_t) (a - 1) != me)
    {
        if((state.vfo_other.mr == 1) && (state.vfo_other.chan == RD55_APRS_POS)) return;
        state.vfo_other.mr   = 1;
        state.vfo_other.chan = RD55_APRS_POS;
        *sync_rtx = true;
        return;
    }
    uint8_t sc = state.ui_screen;
    if((sc != MAIN_VFO) && (sc != MAIN_MEM) && (sc != MAIN_VFO_INPUT)) return;
    if((sc == MAIN_MEM) && !state.bank_enabled && (state.channel_index == RD55_APRS_POS)) return;
    /* the channel could not be read: not at every pass */
    static long long failAt = -10000;
    long long now = getTick();
    if((now - failAt) < 2000) return;
    if(sc != MAIN_MEM) state.vfo_channel = state.channel;
    state.bank_enabled = false;
    if((_ui_fsm_loadChannel(RD55_APRS_POS, sync_rtx) != -1) &&
       (state.channel_index == RD55_APRS_POS))
    {
        state.ui_screen = MAIN_MEM;
        state.chan_mem  = true;
    }
    else failAt = now;
}
#endif

#ifdef PLATFORM_RM08
/* SARSAT screen, left (older) / right (newer): out of the fast part */
__attribute__((section(".coldtext"), noinline))
static void sarHistKey(bool older)
{
    extern const declog_entry_t *ui_sarHist(uint8_t nth, uint8_t *total);
    uint8_t first = (sarsat_getCount() > 0) ? 2 : 1;
    ui_state.sarsat_scroll = 0;
    if(older)
    {
        uint8_t n = (ui_state.sarsat_hist == 0) ? first : (uint8_t) (ui_state.sarsat_hist + 1);
        if(ui_sarHist(n, NULL) != NULL) ui_state.sarsat_hist = n;
    }
    else if(ui_state.sarsat_hist > 0)
    {
        ui_state.sarsat_hist--;
        if(ui_state.sarsat_hist < first) ui_state.sarsat_hist = 0;
    }
}
#endif

void ui_updateFSM(bool *sync_rtx)
{
    // Check for events
    if(evQueue_wrPos == evQueue_rdPos) return;

    // Pop an event from the queue
    uint8_t newTail = (evQueue_rdPos + 1) % MAX_NUM_EVENTS;
    event_t event   = evQueue[evQueue_rdPos];
    evQueue_rdPos   = newTail;

    // There is some event to process, we need an UI redraw.
    // UI redraw request is cancelled if we're in standby mode.
    redraw_needed = true;
    if(standby) redraw_needed = false;

    /* the SSTV picture goes to the flash as it is received (sstv_shots.c):
     * the sectors are erased from here, a sector per pass, never from the
     * thread that decodes -- an erase takes as long as half a row */
    if((state.channel.mode == OPMODE_DECODER) && (state.decoder == DEC_SSTV))
        sstv_shotPump(declog_utcNow());

#ifdef PLATFORM_RM08
    /* the satellites: passes, and the Doppler of the one followed, also
     * while the screen is in standby */
    if(state.ui_screen == MAIN_SAT) sat_tick(sync_rtx);
    else                            sat_away();
    if(state.ui_screen == MENU_CONTACTS)
    {
        /* the list of the Bluetooth headsets fills as the search goes,
         * and follows the link: drawn again when what it shows changes */
        extern uint8_t rm08bt_listCount(void);
        extern uint8_t rm08bt_scanState(void);
        extern bool rm08bt_audio(void);
        static uint8_t btSeen = 0xFF;
        uint8_t now8 = (uint8_t) ((rm08bt_listCount() << 3) | (rm08bt_scanState() << 1) | (rm08bt_audio() ? 1 : 0));
        if(now8 != btSeen) { btSeen = now8; redraw_needed = true; }
    }
#endif

#ifdef PLATFORM_RD55
    /* Remote control from the Bluetooth app (BTL_MODESET): switch the mode,
     * the screen follows -- same path as the launcher. Applied only from a
     * main screen, never from inside a menu or a text entry; the request
     * stays armed until then (the app watches the POLL status). */
    if((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM) ||
       (state.ui_screen == MAIN_DECODER) || (state.ui_screen == MAIN_SARSAT))
    {
        uint8_t  rqKind, rqRx;
        uint32_t rqFreq;
        if(btlink_takeModeRequest(&rqKind, &rqFreq, &rqRx))
        {
            if(rqKind == 0xFF)
            {
                if((state.ui_screen == MAIN_DECODER) ||
                   (state.ui_screen == MAIN_SARSAT))
                    _ui_closeMode(sync_rtx);
            }
            else
            {
                _ui_openMode(rqKind, sync_rtx);
            }
            if(rqFreq != 0)
            {
                state.channel.rx_frequency = rqFreq;
                state.channel.tx_frequency = rqFreq;
                *sync_rtx = true;
            }
            /* reception asked by the app (VFO card): FM / DISC / AM and the
             * width, same effect as the radio's own Mode and W/N settings */
            if((rqRx != 0xFF) && (state.channel.mode == OPMODE_FM))
            {
                state.channel.discri    = ((rqRx & 0x03) == 1) ? 1 : 0;
                state.channel.am        = ((rqRx & 0x03) == 2) ? 1 : 0;
                state.channel.bandwidth = (rqRx & 0x10) ? BW_12_5 : BW_25;
                *sync_rtx = true;
            }
            redraw_needed = true;
        }
        {
            /* memory channel written or removed by the app: done here, in
             * the thread that owns the list and the channel on screen */
            uint8_t  chOp, chWire[BTL_CH_WIRE_POS];
            uint16_t chPos;
            if(btlink_takeChanRequest(&chOp, &chPos, chWire))
            {
                bool      ok  = false;
                bool      mem = (state.ui_screen == MAIN_MEM) ||
                                (ui_state.last_main_state == MAIN_MEM);
                uint16_t  n   = cps_rd55_channelCount();
                channel_t ch  = cps_getDefaultChannel();
                /* the list on screen: its cursor stays on its channel when
                 * the order changes (nearest first on the RM-08) */
                bool      onList = (state.ui_screen == MENU_CHANNEL);
                uint16_t  keep   = onList ? ui_chListPos(ui_state.menu_selected) : 0;
                if(chOp == 1)
                {
                    if(chPos == 0xFFFF)
                    {
                        btlink_chanFromWire(chWire, &ch);
                        ok = (cps_insertChannel(ch, 0) >= 0);
                    }
                    else if((chPos < n) || (chPos == RD55_APRS_POS))
                    {
                        (void) cps_readChannel(&ch, chPos);     /* what the link does not carry */
                        btlink_chanFromWire(chWire, &ch);
                        ok = (cps_writeChannel(ch, chPos) == 0);
                        if(ok && mem && (state.channel_index == chPos))
                        {
                            (void) ui_loadChannel((int16_t) chPos, sync_rtx);
                            *sync_rtx = true;
                        }
                    }
                }
                else if((chOp == 2) && (chPos < n))
                {
                    ok = (cps_deleteChannel(ch, chPos) == 0);
                    if(ok && mem && (state.channel_index != RD55_APRS_POS) &&
                       (state.channel_index >= chPos))
                    {
                        uint16_t left = cps_rd55_channelCount();
                        if(state.channel_index > chPos) state.channel_index--;
                        if(state.channel_index >= left)
                            state.channel_index = (left > 0) ? (uint16_t) (left - 1) : RD55_APRS_POS;
                        (void) ui_loadChannel((int16_t) state.channel_index, sync_rtx);
                        *sync_rtx = true;
                    }
                }
                ui_chOrderReset();                  /* a locator may have changed */
                if(ok && onList)
                {
                    uint16_t left = cps_rd55_channelCount();
                    if(keep >= n)                   keep = left;        /* the APRS channel */
                    else if((chOp == 2) && (keep > chPos)) keep--;
                    else if((chOp == 2) && (keep == chPos))
                        keep = 0xFFFF;              /* it went: the cursor where it was */
                    if(keep != 0xFFFF)
                    {
                        uint16_t at = ui_chListIdx(keep);
                        ui_state.menu_selected = (uint8_t) ((at > 254) ? 254 : at);
                    }
                    else if(ui_state.menu_selected > left)
                        ui_state.menu_selected = (uint8_t) ((left > 254) ? 254 : left);
                }
                btlink_chanDone(ok);
                redraw_needed = true;
            }
        }
        #ifdef PLATFORM_RM08
        {
            /* VFO asked by the app: the A/B/C key, until it is the one */
            uint8_t rqVfo;
            if(btlink_takeVfoRequest(&rqVfo))
            {
                for(uint8_t i = 0; (i < 2) && (state.settings.vfo_sel != rqVfo); i++)
                    v6_vfoSwap(sync_rtx);
                redraw_needed = true;
            }
            /* scan asked by the app */
            bool    rqScanOn;
            uint8_t rqScanVfo;
            if(btlink_takeScanRequest(&rqScanOn, &rqScanVfo))
            {
                if(!rqScanOn) ui_scanStop();
                else (void) ui_scanStart((rqScanVfo > 1)
                                         ? ((state.settings.vfo_sel <= 2) ? state.settings.vfo_sel : 0)
                                         : rqScanVfo);
                redraw_needed = true;
            }
        }
        #endif
    }
#endif

    /* Decoder cards, SARSAT and history: redrawing these text-heavy screens
     * on every status tick (10/s) starves the AIR32 while a decoder also
     * runs, and the keys wait behind the queued redraws (user 2026-11-22,
     * reading POCSAG pages: ages ticking, keys lagging seconds). The status
     * tick redraws them ~3x a second; a key or a new frame draws at once. */
    if((event.type == EVENT_STATUS) &&
       ((state.ui_screen == MAIN_DECODER) || (state.ui_screen == MENU_HISTORY) ||
        (state.ui_screen == MAIN_SARSAT)))
    {
        static long long slowDrawT = 0;
        static uint32_t  slowSeq   = 0;
        uint32_t  seq  = declog_seq() + sarsat_getSeq();
        long long nowT = getTick();
        if((seq == slowSeq) && ((nowT - slowDrawT) < 300))
            redraw_needed = false;
        else if(redraw_needed)
        {
            slowDrawT = nowT;
            slowSeq   = seq;
        }
    }

    // Power-on: the VFO shown comes back on its memory channel when it was
    // left on one (VFO / MR kept per VFO, like the UV-K5 v6)
    if(!mrRestored && (state.ui_screen == MAIN_VFO))
    {
        mrRestored = true;
        if(state.vfo_other.cur_mr == 1)
        {
            state.vfo_channel = state.channel;
            if(_ui_fsm_loadChannel((int16_t) state.vfo_other.cur_chan, sync_rtx) != -1)
            {
                state.ui_screen = MAIN_MEM;
                state.chan_mem  = true;
            }
        }
    }
#ifdef PLATFORM_RM08
    if(mrRestored) aprsVfoLock(sync_rtx);
    if(mrRestored) vfoDecSync(sync_rtx);
    if(mrRestored) scanTick(sync_rtx);
    {
        /* a frame of the decoder kept on the VFO in use (APRS excepted): a
         * beep, when asked (Audio -> DecBip; user, 20/12/2026) */
        static uint32_t bipSeq  = 0;
        static bool     bipWas  = false;
        uint32_t sq = declog_seq() + sarsat_getSeq();
        bool     on = ((state.vfo_dec_on && (state.channel.mode == OPMODE_DECODER)) ||
                       state.vfo_dec_bg) && (state.decoder != DEC_APRS);
        /* (more frames only: the count starts again from zero each time the
         * decoder is started, after a transmission for one) */
        bool fresh = on && bipWas && (sq > bipSeq);
        if(fresh && (state.settings.dec_beep != 0))
        {
            /* the chime takes the receiver of the chip for a third of a
             * second: a frame that comes every second (a sonde) is not
             * announced each time, once in 30 s; a new one always is */
            static declog_entry_t top;
            static long long      bipT = -100000;
            uint32_t tot = 0;
            long long tn = getTick();
            bool first = (state.decoder == DEC_SARSAT) || !declog_getTop(&top, &tot) ||
                         (top.count <= 1);
            if(first || ((tn - bipT) >= 30000))
            {
                bipT = tn;
                vp_decChime();
            }
        }
        /* and its sheet, when asked (Display -> DecPop): ten seconds, or
         * until EXIT; a frame that comes while an older one is read leaves
         * that one on the screen */
        bool mainScr = (state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM);
        if(fresh && mainScr && (state.settings.dec_pop != 0))
        {
            long long tn = getTick();
            if((decPopUntil != 0) && (decPopAt > 0)) decPopAt++;
            else { decPopAt = 0; decPopSkip = 0; }
            decPopUntil = (state.settings.dec_pop >= 2) ? -1 : (tn + DECPOP_MS);
            ui_state.aprs_pop_until = 0;
            _ui_exitStandby(tn);
            redraw_needed = true;
        }
        if(decPopUntil != 0)
        {
            if(!on || ((decPopUntil > 0) && (getTick() >= decPopUntil)))
            {
                decPopUntil   = 0;
                redraw_needed = true;
            }
        }
        bipSeq = sq;
        bipWas = on;
    }
#endif
    _ui_syncMem(sync_rtx);

    // Check if battery has enough charge to operate.
    // Check is skipped if there is an ongoing transmission, since the voltage
    // drop caused by the RF PA power absorption causes spurious triggers of
    // the low battery alert.
    bool txOngoing = platform_getPttStatus() || state.tone_key;
#if !defined(PLATFORM_TTWRPLUS)
    if ((!state.emergency) && (!txOngoing) && (state.charge <= 0))
    {
        state.ui_screen = LOW_BAT;
        if(event.type == EVENT_KBD && event.payload)
        {
            state.ui_screen = MAIN_VFO;
            state.emergency = true;
        }
        return;
    }
#endif // PLATFORM_TTWRPLUS

    // Unlatch and exit from macro menu on PTT press
    if(macro_latched && txOngoing)
    {
        macro_latched = false;
        macro_menu = false;
    }

    long long now = getTick();
    // Process pressed keys
    if(event.type == EVENT_KBD)
    {
        kbd_msg_t msg;
        msg.value = event.payload;
        #ifdef PLATFORM_RM08
        {
            /* The knob sends KEY_DOWN turned to the right (clockwise): next
             * tile or line in the menus and lists, but the frequency and the
             * memory channel went down -- on these two screens the knob is
             * turned around, the arrows keep their meaning (user 2026-12-06) */
            extern volatile uint8_t rm08_knobLast;
            keyboard_t ud = msg.keys & (KEY_UP | KEY_DOWN);
            if(rm08_knobLast && ((ud == KEY_UP) || (ud == KEY_DOWN)) &&
               ((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM) ||
                (state.ui_screen == MAIN_HF)))
                msg.keys ^= (KEY_UP | KEY_DOWN);
        }
        #endif
        bool f1Handled = false;
        enum vpQueueFlags queueFlags = vp_getVoiceLevelQueueFlags();
        // If we get out of standby, we ignore the kdb event
        // unless is the MONI key for the MACRO functions
        if (_ui_exitStandby(now) && !(msg.keys & KEY_MONI))
            return;
#ifdef PLATFORM_RM08
        // sheet of a decoder frame: up / down or the knob through the list,
        // EXIT closes it; held until EXIT, the other keys do nothing
        if((decPopUntil != 0) &&
           ((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM)))
        {
            /* up / down: the lines of the frame; left / right or the knob:
             * from frame to frame (user, 20/12/2026) */
            if(msg.keys & KEY_DOWN)
            {
                decPopSkip++;               /* brought back at the last line */
                if(decPopUntil > 0) decPopUntil = now + DECPOP_MS;
            }
            else if(msg.keys & KEY_UP)
            {
                if(decPopSkip > 0) decPopSkip--;
                if(decPopUntil > 0) decPopUntil = now + DECPOP_MS;
            }
            else if(msg.keys & (KEY_RIGHT | KNOB_RIGHT | KEY_LEFT | KNOB_LEFT))
            {
                if(msg.keys & (KEY_RIGHT | KNOB_RIGHT)) decPopAt++;   /* older; brought back at the end */
                else if(decPopAt > 0)                   decPopAt--;
                decPopSkip = 0;
                if(decPopUntil > 0) decPopUntil = now + DECPOP_MS;
            }
            else if((msg.keys & KEY_ESC) || ((msg.keys != 0) && (decPopUntil > 0)))
                decPopUntil = 0;
            redraw_needed = true;
            return;
        }
#endif
        // APRS popup: a key closes it, MENU opens the APRS list
        if((ui_state.aprs_pop_until != 0) &&
           ((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM)))
        {
            if(msg.keys != 0)
            {
                ui_state.aprs_pop_until = 0;
                if(msg.keys & KEY_ENTER)
                    _ui_openMode(DEC_APRS, sync_rtx);
            }
            return;
        }
#ifdef PLATFORM_RM08
        // DTMF: a digit, * or # held while the PTT transmits in FM sends its
        // two tones in place of the microphone, as the stock firmware does
        {
            extern volatile uint8_t rm08_dtmfKey;
            static const uint32_t dk[12] = { KEY_1, KEY_2, KEY_3, KEY_4, KEY_5, KEY_6,
                                             KEY_7, KEY_8, KEY_9, KEY_0, KEY_STAR, KEY_HASH };
            uint8_t k = 0;
            if(platform_getPttStatus() && (state.channel.mode == OPMODE_FM))
            {
                for(uint8_t i = 0; i < 12; i++)
                    if(msg.keys & dk[i]) { k = (uint8_t) (i + 1); break; }
                rm08_dtmfKey = k;
                if((msg.keys & (KEY_0 | KEY_1 | KEY_2 | KEY_3 | KEY_4 | KEY_5 | KEY_6 | KEY_7 |
                                KEY_8 | KEY_9 | KEY_STAR | KEY_HASH)) != 0)
                    return;
            }
            else rm08_dtmfKey = 0;
        }
#endif
        // Programmable side keys F1 / MONI / F2 (MENU -> Radio)
        if(_ui_sideKeys(msg, sync_rtx))
            return;

        // If MONI is pressed, activate MACRO functions
        bool moniPressed = msg.keys & KEY_MONI;
        if(moniPressed || macro_latched)
        {
            macro_menu = true;

            if(state.settings.macroMenuLatch == 1)
            {
                // long press moni on its own latches function.
                if (moniPressed && msg.long_press && !macro_latched)
                {
                    macro_latched = true;
                    vp_beep(BEEP_FUNCTION_LATCH_ON, LONG_BEEP);
                }
                else if (moniPressed && macro_latched)
                {
                    macro_latched = false;
                    vp_beep(BEEP_FUNCTION_LATCH_OFF, LONG_BEEP);
                }
            }

            _ui_fsm_menuMacro(msg, sync_rtx);
            return;
        }
        else
        {
            macro_menu = false;
        }
#if defined(PLATFORM_TTWRPLUS)
        // T-TWR Plus has no KEY_MONI, using KEY_VOLDOWN long press instead
        if ((msg.keys & KEY_VOLDOWN) && msg.long_press)
        {
            macro_menu = true;
            macro_latched = true;
        }
#endif // PLA%FORM_TTWRPLUS

        if(state.tone_enabled && !(msg.keys & KEY_HASH))
        {
            state.tone_enabled = false;
            *sync_rtx = true;
        }

        // (Modes launcher on F1 / F2: side key functions, _ui_sideKeys())

        // The OpenRTX settings list is replaced by the v6 menu
        if(state.ui_screen == MENU_SETTINGS)
            state.ui_screen = MENU_TOP;

        int priorUIScreen = state.ui_screen;
        switch(state.ui_screen)
        {
            // SARSAT beacon receiver screen
            // Modes launcher (v6 F+7 list)
            case MODES_LAUNCHER:
                if(msg.keys == 0) break;
                /* cursor runs over the decoder modes plus a trailing history
                 * cell (index DEC_COUNT) */
                if(msg.keys & (KEY_UP | KNOB_LEFT))
                    ui_state.dec_cursor = (ui_state.dec_cursor == 0) ? DEC_COUNT
                                                                     : ui_state.dec_cursor - 1;
                else if(msg.keys & (KEY_DOWN | KNOB_RIGHT))
                    ui_state.dec_cursor = (ui_state.dec_cursor >= DEC_COUNT) ? 0
                                                                             : ui_state.dec_cursor + 1;
                else if(msg.long_press)
                    break;
                else if(msg.keys & KEY_ENTER)
                {
                    if(ui_state.dec_cursor >= DEC_COUNT)
                    {
                        ui_state.hist_sel    = 0;
                        ui_state.hist_detail = false;
                        ui_state.hist_menu   = false;
                        state.ui_screen      = MENU_HISTORY;
                    }
                    else
                        _ui_openMode(ui_state.dec_cursor, sync_rtx);
                }
                else if(input_isNumberPressed(msg) && (input_getPressedNumber(msg) >= 1) &&
                        (input_getPressedNumber(msg) <= DEC_COUNT))
                    _ui_openMode(input_getPressedNumber(msg) - 1, sync_rtx);
                else if(msg.keys & KEY_ESC)
                {
                    if(state.channel.mode == OPMODE_DECODER)
                        state.ui_screen = (state.decoder == DEC_SARSAT) ? MAIN_SARSAT : MAIN_DECODER;
                    else
                        state.ui_screen = ui_state.last_main_state;
                }
                break;
            case MENU_HISTORY:
                if(msg.keys == 0) break;
                if(ui_state.hist_detail)
                {
                    /* in a card: scroll keeps paging the history, EXIT/ENTER
                     * returns to the list */
                    if(msg.keys & (KEY_UP | KNOB_LEFT))
                    { if(ui_state.hist_sel > 0) ui_state.hist_sel--; }
                    else if(msg.keys & (KEY_DOWN | KNOB_RIGHT))
                    { if(ui_state.hist_sel + 1 < DECLOG_HIST) ui_state.hist_sel++; }
                    else if(msg.keys & (KEY_ESC | KEY_ENTER))
                        ui_state.hist_detail = false;
                    break;
                }
                if(msg.keys & (KEY_UP | KNOB_LEFT))
                { if(ui_state.hist_sel > 0) ui_state.hist_sel--; }
                else if(msg.keys & (KEY_DOWN | KNOB_RIGHT))
                { if(ui_state.hist_sel + 1 < DECLOG_HIST) ui_state.hist_sel++; }
                else if(msg.keys & KEY_ENTER)
                    ui_state.hist_detail = true;
                else if(msg.keys & KEY_ESC)
                {
                    /* back where it was opened: the Histo tile of MENU ->
                     * Modes (its tiles show a value line, the launcher
                     * cells do not, 2026-11-30), else the launcher cell */
                    if(ui_state.hist_menu)
                        state.ui_screen = MENU_TOP;
                    else
                    {
                        ui_state.dec_cursor = DEC_COUNT;
                        state.ui_screen     = MODES_LAUNCHER;
                    }
                }
                break;
#ifdef PLATFORM_RD55
            case MENU_CHEDIT:
                if(!ui_chEditKey(&ui_state, msg, sync_rtx))
                    state.ui_screen = MENU_CHANNEL;
                break;
#endif
            // Boot name editor (Display -> BootNm)
            case MENU_BOOTNAME:
            {
                bool toDir = ui_state.bn_dircall || ui_state.bn_freemsg;
                if(!v6_bootNameKey(&ui_state, msg))
                #ifdef PLATFORM_RD55
                    state.ui_screen = ui_chEditBack() ? MENU_CHEDIT : (toDir ? MENU_MSGDIR : MENU_TOP);
                #else
                    state.ui_screen = toDir ? MENU_MSGDIR : MENU_TOP;
                #endif
                break;
            }
            // callsign directory and free messages (Modes -> APRS -> Message)
            case MENU_MSGDIR:
                if(!v6_msgDirKey(&ui_state, msg))
                    state.ui_screen = MENU_TOP;
                break;
            // "Send report" wizard: signal then bearing, see v6_reportKey
            case MENU_RPTWIZ:
                if(!v6_reportKey(&ui_state, msg))
                    state.ui_screen = MENU_TOP;
                break;
            // PCT_Report position request: sticky, EXIT alone closes it
            case MENU_ADRASEC:
                if(msg.keys & KEY_ESC)
                {
                    uint8_t back = ui_state.last_main_state;
                    state.ui_screen = ((back == MAIN_VFO) || (back == MAIN_MEM))
                                    ? back : MAIN_VFO;
                    if((adrFrom == MAIN_HF) || (adrFrom == MAIN_SAT) ||
                       (adrFrom == MAIN_DECODER))
                        state.ui_screen = adrFrom;
                }
                break;
#ifndef CONFIG_NO_DMR
            // DMR reception test (Modes -> DMR RX)
            case MENU_DMRRX:
                if(msg.keys == 0) break;
                if(msg.keys & KEY_ESC)
                {
                    state.dmr_test  = false;
                    *sync_rtx       = true;
                    state.ui_screen = MENU_TOP;
                    dmrrx_kick();
                }
                else if(msg.keys & KEY_HASH)
                {
                    dmrrx_resetStats();
                    dmrrx_scanClear();
                }
                else if(msg.keys & KEY_0)
                {
                    /* plain screen <-> test details; the test keys below
                     * only act on the details, where they are shown */
                    ui_state.dmrDebug = !ui_state.dmrDebug;
                }
                else if(!ui_state.dmrDebug)
                {
                    /* plain screen: nothing else (colour code, ID, TG in
                     * Menu -> Modes) */
                }
                else if(msg.keys & KEY_1)
                    dmrrx_nextSlotMode();
                else if(msg.keys & KEY_2)
                {
                    if(dmrrx_profile() == 3) dmrrx_nextAtProfile();
                    else                          dmrrx_testTone();
                }
                else if(msg.keys & KEY_3)
                {
                    if(dmrrx_profile() == 3) dmrrx_dumpRegs();
                    else                          dmrrx_nextCfg(0);
                }
                else if(msg.keys & KEY_4)
                {
                    if(dmrrx_profile() == 3) dmrrx_toggle06();
                    else                          dmrrx_nextCfg(1);
                }
                else if(msg.keys & KEY_5)
                    dmrrx_scanStart();
                else if(msg.keys & KEY_6)
                    dmrrx_toggleGd77();
                else if(msg.keys & KEY_STAR)
                {
                    if(dmrrx_profile() == 3) dmrrx_testTone();
                    else                          dmrrx_nextCfg(4);
                }
                else if(msg.keys & KEY_7)
                {
                    if(dmrrx_profile() == 3) dmrrx_nextSync();
                    else                          dmrrx_setOffset(dmrrx_offset() - 250);
                }
                else if(msg.keys & KEY_9)
                {
                    if(dmrrx_profile() == 3) dmrrx_toggleDcdm();
                    else                          dmrrx_setOffset(dmrrx_offset() + 250);
                }
                else if(msg.keys & KEY_8)
                {
                    if(dmrrx_profile() == 3) dmrrx_nextPd9();
                    else                          dmrrx_nextCfg(5);
                }
                else if(msg.keys & KEY_ENTER)
                    dmrrx_flipPhase();
                else if(msg.keys & (KEY_UP | KNOB_LEFT))
                    dmrrx_setCc((uint8_t) ((dmrrx_cc() + 1) & 0x0F));
                else if(msg.keys & (KEY_DOWN | KNOB_RIGHT))
                    dmrrx_setCc((uint8_t) ((dmrrx_cc() + 15) & 0x0F));
                break;
            // AMBE+2 parrot test (Service -> AMBE)
            case MENU_AMBE:
                if(msg.keys == 0) break;
                if(msg.keys & KEY_ESC)
                {
                    ambe_parrotExit();
                    state.ui_screen = MENU_TOP;
                }
                else if(msg.keys & KEY_ENTER)
                    ambe_parrotKey(PARROT_AMBE);
                else if(msg.keys & KEY_1)
                    ambe_parrotKey(PARROT_RAW);
                else if(msg.keys & KEY_2)
                    ambe_parrotSource();
                else if(msg.keys & KEY_3)
                    ambe_parrotRouting();
                else if(msg.keys & (KEY_UP | KNOB_LEFT))
                    ambe_parrotGain(+1);
                else if(msg.keys & (KEY_DOWN | KNOB_RIGHT))
                    ambe_parrotGain(-1);
                break;
#endif /* CONFIG_NO_DMR */
            // Squelch measurement (Service -> SqlMes)
            case MENU_SQLMES:
                if(msg.keys == 0) break;
                if(msg.keys & KEY_ESC)
                    state.ui_screen = MENU_TOP;
                else if(msg.keys & (KEY_UP | KNOB_LEFT))
                {
                    if(state.settings.sqlLevel < 9) state.settings.sqlLevel++;
                    *sync_rtx = true;
                }
                else if(msg.keys & (KEY_DOWN | KNOB_RIGHT))
                {
                    if(state.settings.sqlLevel > 0) state.settings.sqlLevel--;
                    *sync_rtx = true;
                }
                break;
            // Decoder modes other than SARSAT
            case MAIN_DECODER:
                if(msg.keys == 0) break;
                if(ui_state.dec_fin)
                {
                    _ui_decFreqKeys(msg, sync_rtx, 0, 0);
                    break;
                }
                #ifdef PLATFORM_RM08
                if((msg.keys & KEY_HASH) && !msg.long_press)
                #else
                if((msg.keys & KEY_HASH) && !msg.long_press && (ui_state.dec_kind != DEC_SSTV))
                #endif
                {
                    ui_state.dec_fin    = true;
                    ui_state.v6_ndigits = 0;
                    ui_state.dec_view   = 0;
                    break;
                }
                if(msg.keys & KEY_ESC)
                {
                    if(ui_state.dec_view != 0) ui_state.dec_view = 0;
                    else                        _ui_closeMode(sync_rtx);
                }
                else if((msg.keys & KEY_F2) ||
                        ((msg.keys & KEY_F1) && (state.settings.vpLevel <= vpBeep) && !msg.long_press))
                {
                    ui_state.dec_cursor = ui_state.dec_kind;
                    state.ui_screen = MODES_LAUNCHER;
                }
                else if((msg.keys & KEY_1) && !msg.long_press)
                {
                    /* the speaker, cut or back: a decoder is read, the
                     * noise it listens to need not be heard (user,
                     * 19/12/2026) */
                    state.dec_mute = !state.dec_mute;
                    *sync_rtx = true;
                }
                else if((msg.keys & KEY_5) && !msg.long_press)
                {
                    ui_state.dec_view = (ui_state.dec_view == 1) ? 0 : 1;
                }
                else if((msg.keys & KEY_STAR) && (ui_state.dec_kind == DEC_MARINE) && !msg.long_press)
                {
                    // Marine: AIS 1 (161.975), AIS 2 (162.025), DSC channel 70
                    // (156.525), then back; ATIS is heard on the voice channel
                    // tuned before the mode was opened
                    static const freq_t ch[3] = {161975000, 162025000, 156525000};
                    uint8_t k = 0;
                    for(uint8_t i = 0; i < 3; i++)
                        if(state.channel.rx_frequency == ch[i]) k = (uint8_t) ((i + 1) % 3);
                    state.channel.rx_frequency = ch[k];
                    state.channel.tx_frequency = ch[k];
                    *sync_rtx = true;
                }
                else if((msg.keys & KEY_STAR) && (ui_state.dec_kind == DEC_ACARS) && !msg.long_press)
                {
                    // ACARS: the European channels (131.725 the busiest),
                    // then the worldwide primary 131.550, then back
                    static const freq_t ch[5] = {131725000, 131525000, 131825000,
                                                 136900000, 131550000};
                    uint8_t k = 0;
                    for(uint8_t i = 0; i < 5; i++)
                        if(state.channel.rx_frequency == ch[i]) k = (uint8_t) ((i + 1) % 5);
                    state.channel.rx_frequency = ch[k];
                    state.channel.tx_frequency = ch[k];
                    *sync_rtx = true;
                }
                else if((msg.keys & KEY_STAR) && (ui_state.dec_kind == DEC_ISM) && !msg.long_press)
                {
                    // ISM: 433 MHz band scan on / off; stopping it keeps the
                    // channel of the last valid frame
                    state.ism_scan = !state.ism_scan;
                    if(!state.ism_scan)
                    {
                        ismscan_t sc;
                        ismscan_get(&sc);
                        if(sc.lastValid != 0)
                        {
                            state.channel.rx_frequency = sc.lastValid;
                            state.channel.tx_frequency = sc.lastValid;
                        }
                    }
                    ui_state.dec_view = 0;
                    *sync_rtx = true;
                }
                else if((msg.keys & KEY_ENTER) && !msg.long_press)
                {
                    if(ui_state.dec_kind != DEC_SSTV)
                        ui_state.dec_view = (ui_state.dec_view == 2) ? 0 : 2;
                    else
                        /* SSTV: the picture kept in the flash, shown again
                         * (user, 19/12/2026) */
                        sstv_shotShow();
                }
                else if(msg.keys & (KEY_UP | KNOB_LEFT))
                {
                    if((ui_state.dec_view == 1) && (ui_state.dec_kind != DEC_SSTV))
                    {
                        #ifdef PLATFORM_RM08
                        {
                            bool    raw = dec_rawTap(ui_state.dec_kind);
                            uint8_t g   = rm08_decGain(&state.settings, raw);
                            if(g < 15) rm08_decGainSet(&state.settings, raw, (uint8_t) (g + 1));
                        }
                        #else
                        if(state.settings.sarsat_gain < 15) state.settings.sarsat_gain++;
                        #endif
                        *sync_rtx = true;
                    }
                    else if(ui_state.dec_scroll > 0)
                        ui_state.dec_scroll--;
                }
                else if(msg.keys & (KEY_DOWN | KNOB_RIGHT))
                {
                    if((ui_state.dec_view == 1) && (ui_state.dec_kind != DEC_SSTV))
                    {
                        #ifdef PLATFORM_RM08
                        {
                            bool    raw = dec_rawTap(ui_state.dec_kind);
                            uint8_t g   = rm08_decGain(&state.settings, raw);
                            if(g > 0) rm08_decGainSet(&state.settings, raw, (uint8_t) (g - 1));
                        }
                        #else
                        if(state.settings.sarsat_gain > 0) state.settings.sarsat_gain--;
                        #endif
                        *sync_rtx = true;
                    }
                    else
                        ui_state.dec_scroll++;          // clamped when drawn
                }
                break;
            case MAIN_SARSAT:
                if(ui_state.dec_fin)
                {
                    // frequency entry (#), beacons on 406.028, 406.037...
                    if(msg.keys != 0)
                        _ui_decFreqKeys(msg, sync_rtx, _ui_modeDef(DEC_SARSAT)->lo,
                                        _ui_modeDef(DEC_SARSAT)->hi);
                    break;
                }
                if((msg.keys & KEY_HASH) && !msg.long_press)
                {
                    ui_state.dec_fin     = true;
                    ui_state.v6_ndigits  = 0;
                    ui_state.sarsat_view = 0;
                }
                else if(msg.keys & KEY_ESC)
                {
                    _ui_sarsatExit(sync_rtx);
                }
                else if((msg.keys & KEY_F2) ||
                        ((msg.keys & KEY_F1) && (state.settings.vpLevel <= vpBeep) && !msg.long_press))
                {
                    ui_state.dec_cursor = DEC_SARSAT;
                    state.ui_screen = MODES_LAUNCHER;
                }
                else if((msg.keys & KEY_1) && !msg.long_press)
                {
                    state.dec_mute = !state.dec_mute;   /* the speaker */
                    *sync_rtx = true;
                }
                else if(msg.keys & KEY_5)
                {
                    ui_state.sarsat_view ^= 1;
                    ui_state.sarsat_hist  = 0;
                }
                #ifdef PLATFORM_RM08
                /* left / right: the beacons received before, from the
                 * history (user, 26/12/2026); the latest one is the live
                 * report when a beacon came in since the mode was opened */
                else if((msg.keys & (KEY_LEFT | KEY_RIGHT)) && (ui_state.sarsat_view == 0))
                    sarHistKey((msg.keys & KEY_LEFT) != 0);
                #endif
                else if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                {
                    if(ui_state.sarsat_view == 1)
                    {
                        if(state.settings.sarsat_gain < 15) state.settings.sarsat_gain++;
                        *sync_rtx = true;
                    }
                    else if(ui_state.sarsat_scroll > 0)
                        ui_state.sarsat_scroll--;
                }
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                {
                    if(ui_state.sarsat_view == 1)
                    {
                        if(state.settings.sarsat_gain > 0) state.settings.sarsat_gain--;
                        *sync_rtx = true;
                    }
                    else
                    {
                        #ifdef PLATFORM_RM08
                        extern uint8_t rm08_sarMaxScroll;
                        if(ui_state.sarsat_scroll < rm08_sarMaxScroll)
                        #endif
                        ui_state.sarsat_scroll++;   // clamped when drawn
                    }
                }
                break;
            // SARSAT refused off the UHF band: any key goes back
            case SARSAT_NOUHF:
                if(msg.keys != 0)     // a key press, not the release of the one that opened it
                    state.ui_screen = ui_state.last_main_state;
                break;
            // VFO screen
            case MAIN_VFO:
            {
                // Enable Tx in MAIN_VFO mode
                if (state.txDisable)
                {
                    state.txDisable = false;
                    *sync_rtx = true;
                }

                // Break out of the FSM if the keypad is locked but allow the
                // use of the hash key in FM mode for the 1750Hz tone.
                bool skipLock =  (state.channel.mode == OPMODE_FM)
                              && (msg.keys == KEY_HASH);

                if ((ui_state.input_locked == true) && (skipLock == false))
                    break;

                if(ui_state.edit_mode)
                {
                    #ifdef CONFIG_M17
                    if(state.channel.mode == OPMODE_M17)
                    {
                        if(msg.keys & KEY_ENTER)
                        {
                            _ui_textInputConfirm(ui_state.new_callsign);
                            // Save selected dst ID and disable input mode
                            strncpy(state.settings.m17_dest, ui_state.new_callsign, sizeof(state.settings.m17_dest) - 1);
                            ui_state.edit_mode = false;
                            *sync_rtx = true;
                            vp_announceM17Info(NULL,  ui_state.edit_mode,
                                               queueFlags);
                        }
                        else if(msg.keys & KEY_HASH)
                        {
                            // Save selected dst ID and disable input mode
                            strncpy(state.settings.m17_dest, "", 1);
                            ui_state.edit_mode = false;
                            *sync_rtx = true;
                            vp_announceM17Info(NULL,  ui_state.edit_mode,
                                               queueFlags);
                        }
                        else if(msg.keys & KEY_ESC)
                            // Discard selected dst ID and disable input mode
                            ui_state.edit_mode = false;
                        else if(msg.keys & KEY_UP || msg.keys & KEY_DOWN ||
                                msg.keys & KEY_LEFT || msg.keys & KEY_RIGHT)
                            _ui_textInputDel(ui_state.new_callsign);
                        else if(input_isCharPressed(msg))
                            _ui_textInputKeypad(ui_state.new_callsign, 9, msg, true);
                        break;
                    }
                    #endif
                }
                else
                {
                    if(msg.keys & KEY_ENTER)
                    {
                        // Save current main state
                        ui_state.last_main_state = state.ui_screen;
                        // Open the v6 category menu
                        v6_menuOpen(&ui_state);
                    }
                    #ifdef PLATFORM_RD55
                    // RD-55: EXIT only leaves the menus. On the main screen it
                    // does nothing (any key lights the screen); VFO / MR has
                    // its own key.
                    else if(msg.keys & KEY_ESC)
                    {
                    }
                    #else
                    else if(msg.keys & KEY_ESC)
                    {
                        // Save VFO channel
                        state.vfo_channel = state.channel;
                        int result = _ui_fsm_loadChannel(state.channel_index, sync_rtx);
                        // Read successful and channel is valid
                        if(result != -1)
                        {
                            // Switch to MEM screen
                            state.ui_screen = MAIN_MEM;
                            // anounce the active channel name.
                            vp_announceChannelName(&state.channel,
                                                   state.channel_index,
                                                   queueFlags);
                        }
                    }
                    #endif
                    else if(msg.keys & KEY_HASH)
                    {
                        #ifdef CONFIG_M17
                        // Only enter edit mode when using M17
                        if(state.channel.mode == OPMODE_M17)
                        {
                            // Enable dst ID input
                            ui_state.edit_mode = true;
                            // Reset text input variables
                            _ui_textInputReset(ui_state.new_callsign,
                                    sizeof(ui_state.new_callsign));
                            vp_announceM17Info(NULL,  ui_state.edit_mode,
                                               queueFlags);
                        }
                        else
                        #endif
                        {
                            if(!state.tone_enabled)
                            {
                                state.tone_enabled = true;
                                *sync_rtx = true;
                            }
                        }
                    }
                    else if((msg.keys & (KEY_UP | KNOB_RIGHT | KEY_DOWN | KNOB_LEFT)) != 0)
                    {
                        /* one step onto the step's grid, up or down: a typed
                         * frequency off the grid goes to the next grid value
                         * first (ui_v6.c v6_stepMove); TX follows RX */
                        int    dir = (msg.keys & (KEY_UP | KNOB_RIGHT)) ? 1 : -1;
                        freq_t rx  = state.channel.rx_frequency;
                        freq_t nrx = v6_stepMove(rx, dir);
                        freq_t ntx = (freq_t) ((int64_t) state.channel.tx_frequency +
                                               ((int64_t) nrx - (int64_t) rx));
                        if((nrx != rx) && _ui_freq_check_limits(nrx) && _ui_freq_check_limits(ntx))
                        {
                            state.channel.rx_frequency = nrx;
                            state.channel.tx_frequency = ntx;
                            *sync_rtx = true;
                            vp_announceFrequencies(state.channel.rx_frequency,
                                                   state.channel.tx_frequency,
                                                   queueFlags);
                        }
                    }
                    else if(msg.keys & KEY_F1)
                    {
                        if (state.settings.vpLevel > vpBeep)
                        {// quick press repeat vp, long press summary.
                            if (msg.long_press)
                                vp_announceChannelSummary(&state.channel, 0,
                                                          state.bank, vpAllInfo);
                            else
                                vp_replayLastPrompt();
                            f1Handled = true;
                        }
                    }
                    else if(input_isNumberPressed(msg) && !msg.long_press)
                    {
                        // v6: one frequency, typed digits retune at once
                        ui_state.last_main_state = MAIN_VFO;
                        v6_inputStart(&ui_state, input_getPressedNumber(msg), sync_rtx);
                    }
                }
            }
                break;
            // VFO frequency input screen
            case MAIN_VFO_INPUT:
                v6_inputKey(&ui_state, msg, sync_rtx);
                break;
            // MEM screen
            case MAIN_MEM:
                // Enable Tx in MAIN_MEM mode
                if (state.txDisable)
                {
                    state.txDisable = false;
                    *sync_rtx = true;
                }
                if (ui_state.input_locked)
                    break;
                // M17 Destination callsign input
                if(ui_state.edit_mode)
                {
                    {
                        if(msg.keys & KEY_ENTER)
                        {
                            _ui_textInputConfirm(ui_state.new_callsign);
                            // Save selected dst ID and disable input mode
                            strncpy(state.settings.m17_dest, ui_state.new_callsign, sizeof(state.settings.m17_dest) - 1);
                            ui_state.edit_mode = false;
                            *sync_rtx = true;
                        }
                        else if(msg.keys & KEY_HASH)
                        {
                            // Save selected dst ID and disable input mode
                            strncpy(state.settings.m17_dest, "", 1);
                            ui_state.edit_mode = false;
                            *sync_rtx = true;
                        }
                        else if(msg.keys & KEY_ESC)
                            // Discard selected dst ID and disable input mode
                            ui_state.edit_mode = false;
                        else if(msg.keys & KEY_F1)
                        {
                            if (state.settings.vpLevel > vpBeep)
                            {
                                // Quick press repeat vp, long press summary.
                                if (msg.long_press)
                                {
                                    vp_announceChannelSummary(
                                            &state.channel,
                                            state.channel_index,
                                            state.bank,
                                            vpAllInfo);
                                }
                                else
                                {
                                    vp_replayLastPrompt();
                                }

                                f1Handled = true;
                            }
                        }
                        else if(msg.keys & KEY_UP || msg.keys & KEY_DOWN ||
                                msg.keys & KEY_LEFT || msg.keys & KEY_RIGHT)
                            _ui_textInputDel(ui_state.new_callsign);
                        else if(input_isCharPressed(msg))
                            _ui_textInputKeypad(ui_state.new_callsign, 9, msg, true);
                        break;
                    }
                }
                else
                {
                    if(msg.keys & KEY_ENTER)
                    {
                        // Save current main state
                        ui_state.last_main_state = state.ui_screen;
                        // Open the v6 category menu
                        v6_menuOpen(&ui_state);
                    }
                    #ifdef PLATFORM_RD55
                    else if(msg.keys & KEY_ESC)
                    {
                        // RD-55: nothing, as on the VFO screen
                    }
                    #else
                    else if(msg.keys & KEY_ESC)
                    {
                        // Restore VFO channel
                        state.channel = state.vfo_channel;
                        // Update RTX configuration
                        *sync_rtx = true;
                        // Switch to VFO screen
                        state.ui_screen = MAIN_VFO;
                    }
                    #endif
                    else if(msg.keys & KEY_HASH)
                    {
                        // Only enter edit mode when using M17
                        if(state.channel.mode == OPMODE_M17)
                        {
                            // Enable dst ID input
                            ui_state.edit_mode = true;
                            // Reset text input variables
                            _ui_textInputReset(ui_state.new_callsign,
                                    sizeof(ui_state.new_callsign));
                        }
                        else
                        {
                            if(!state.tone_enabled)
                            {
                                state.tone_enabled = true;
                                *sync_rtx = true;
                            }
                        }
                    }
                    else if(msg.keys & KEY_F1)
                    {
                        if (state.settings.vpLevel > vpBeep)
                        {// quick press repeat vp, long press summary.
                            if (msg.long_press)
                            {
                                vp_announceChannelSummary(&state.channel,
                                                          state.channel_index+1,
                                                          state.bank, vpAllInfo);
                            }
                            else
                            {
                                vp_replayLastPrompt();
                            }

                            f1Handled = true;
                        }
                    }
                    else if(msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)
                    {
                        #ifdef PLATFORM_RD55
                        _ui_fsm_loadChannel(cps_rd55_step(state.channel_index, 1), sync_rtx);
                        #else
                        _ui_fsm_loadChannel(state.channel_index + 1, sync_rtx);
                        #endif
                        vp_announceChannelName(&state.channel,
                                               state.channel_index+1,
                                               queueFlags);
                    }
                    else if(msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT)
                    {
                        #ifdef PLATFORM_RD55
                        _ui_fsm_loadChannel(cps_rd55_step(state.channel_index, -1), sync_rtx);
                        #else
                        _ui_fsm_loadChannel(state.channel_index - 1, sync_rtx);
                        #endif
                        vp_announceChannelName(&state.channel,
                                               state.channel_index+1,
                                               queueFlags);
                    }
                }
                break;
            // Top menu screen
            case MENU_TOP:
                v6_menuKey(&ui_state, msg, sync_rtx);
                break;
            #ifdef PLATFORM_RM08
            // HF receiver (SI4732)
            case MAIN_HF:
                hf_key(&ui_state, msg, sync_rtx);
                break;
            // the satellites
            case MAIN_SAT:
                sat_key(&ui_state, msg, sync_rtx);
                break;
            #endif
            // Zone menu screen
            case MENU_BANK:
            // Channel menu screen
            case MENU_CHANNEL:
            // Contacts menu screen
            case MENU_CONTACTS:
                #ifdef PLATFORM_RM08
                if(state.ui_screen == MENU_CONTACTS)
                {
                    /* RM-08: the list of the Bluetooth headsets (ui_menu.c) */
                    extern uint8_t rm08bt_listCount(void);
                    extern void rm08bt_listConnect(uint8_t i);
                    extern void rm08bt_listDelete(uint8_t i);
                    extern uint8_t ui_btListDel;
                    uint8_t n = rm08bt_listCount();
                    if(ui_state.menu_selected >= n) ui_state.menu_selected = (n > 0) ? (uint8_t) (n - 1) : 0;
                    bool del = (msg.keys & KEY_HASH) && !msg.long_press;
                    if((msg.keys != 0) && !del) ui_btListDel = 0xFF;
                    if((msg.keys & KEY_UP) || (msg.keys & KNOB_LEFT))
                    {
                        if(n > 0) ui_state.menu_selected = (ui_state.menu_selected == 0) ? (uint8_t) (n - 1) : (uint8_t) (ui_state.menu_selected - 1);
                    }
                    else if((msg.keys & KEY_DOWN) || (msg.keys & KNOB_RIGHT))
                    {
                        if(n > 0) ui_state.menu_selected = (uint8_t) ((ui_state.menu_selected + 1) % n);
                    }
                    else if((msg.keys & KEY_ENTER) && !msg.long_press)
                    {
                        if(n > 0) rm08bt_listConnect(ui_state.menu_selected);
                    }
                    else if(del && (n > 0))
                    {
                        if(ui_btListDel != ui_state.menu_selected) ui_btListDel = ui_state.menu_selected;
                        else
                        {
                            rm08bt_listDelete(ui_state.menu_selected);
                            ui_btListDel = 0xFF;
                        }
                    }
                    else if(msg.keys & KEY_ESC)
                        _ui_menuBack(MENU_TOP);
                    break;
                }
                #endif
                #ifdef PLATFORM_RD55
                if((msg.keys != 0) && !(msg.keys & KEY_STAR)) ui_chListDelAt = -3000;
                #endif
                if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                {
                    #ifdef PLATFORM_RD55
                    /* the channel list goes round: up from the first one
                     * shows the last (the APRS channel) -- user, 2026-12-13 */
                    if((state.ui_screen == MENU_CHANNEL) && (ui_state.menu_selected == 0))
                    {
                        uint16_t last = cps_rd55_channelCount();
                        ui_state.menu_selected = (uint8_t) ((last > 254) ? 254 : last);
                    }
                    else
                    #endif
                    // Using 1 as parameter disables menu wrap around
                    _ui_menuUp(1);
                }
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                {
                    if(state.ui_screen == MENU_BANK)
                    {
                        bankHdr_t bank;
                        // manu_selected is 0-based
                        // bank 0 means "All Channel" mode
                        // banks (1, n) are mapped to banks (0, n-1)
                        if(cps_readBankHeader(&bank, ui_state.menu_selected) != -1)
                            ui_state.menu_selected += 1;
                    }
                    else if(state.ui_screen == MENU_CHANNEL)
                    {
                        channel_t channel;
                        #ifdef PLATFORM_RD55
                        if(cps_readChannel(&channel, cps_rd55_listPos(ui_state.menu_selected + 1)) != -1)
                        #else
                        if(cps_readChannel(&channel, ui_state.menu_selected + 1) != -1)
                        #endif
                            ui_state.menu_selected += 1;
                        #ifdef PLATFORM_RD55
                        else
                            ui_state.menu_selected = 0;         /* and down from the last, the first */
                        #endif
                    }
                    else if(state.ui_screen == MENU_CONTACTS)
                    {
                        contact_t contact;
                        if(cps_readContact(&contact, ui_state.menu_selected + 1) != -1)
                            ui_state.menu_selected += 1;
                    }
                }
                else if(msg.keys & KEY_ENTER)
                {
                    if(state.ui_screen == MENU_BANK)
                    {
                        bankHdr_t newbank;
                        int result = 0;
                        // If "All channels" is selected, load default bank
                        if(ui_state.menu_selected == 0)
                            state.bank_enabled = false;
                        else
                        {
                            state.bank_enabled = true;
                            result = cps_readBankHeader(&newbank, ui_state.menu_selected - 1);
                        }
                        if(result != -1)
                        {
                            state.bank = ui_state.menu_selected - 1;
                            // If we were in VFO mode, save VFO channel
                            if(ui_state.last_main_state == MAIN_VFO)
                                state.vfo_channel = state.channel;
                            // Load bank first channel
                            _ui_fsm_loadChannel(0, sync_rtx);
                            // Switch to MEM screen
                            state.ui_screen = MAIN_MEM;
                        }
                    }
                    if(state.ui_screen == MENU_CHANNEL)
                    {
                        // If we were in VFO mode, save VFO channel
                        if(ui_state.last_main_state == MAIN_VFO)
                            state.vfo_channel = state.channel;
                        #ifdef PLATFORM_RD55
                        _ui_fsm_loadChannel((int16_t) ui_chListPos(ui_state.menu_selected), sync_rtx);
                        #else
                        _ui_fsm_loadChannel(ui_state.menu_selected, sync_rtx);
                        #endif
                        // Switch to MEM screen
                        state.ui_screen = MAIN_MEM;
                    }
                }
#ifdef PLATFORM_RD55
                else if((state.ui_screen == MENU_CHANNEL) && (msg.keys & KEY_HASH) && !msg.long_press)
                {
                    /* edit the channel under the cursor, as a table */
                    uint16_t pos = ui_chListPos(ui_state.menu_selected);
                    if((pos < cps_rd55_channelCount()) && ui_chEditOpen((uint8_t) pos))
                        state.ui_screen = MENU_CHEDIT;
                }
#ifdef PLATFORM_RM08
                else if((state.ui_screen == MENU_CHANNEL) && (msg.keys & KEY_0) && !msg.long_press)
                {
                    /* in or out of the scan list (marked "+" in the list) */
                    uint16_t  pos = ui_chListPos(ui_state.menu_selected);
                    channel_t ch;
                    if((pos < cps_rd55_channelCount()) && (cps_readChannel(&ch, pos) == 0))
                    {
                        ch.scanList_index = ch.scanList_index ? 0 : 1;
                        if(cps_writeChannel(ch, pos) == 0)
                        {
                            ui_scanStop();      /* the list changed: the scan is started again by hand */
                        }
                    }
                }
#endif
                else if((state.ui_screen == MENU_CHANNEL) && (msg.keys & KEY_STAR) && !msg.long_press)
                {
                    /* delete the channel under the cursor: the key twice */
                    uint16_t n   = cps_rd55_channelCount();
                    uint16_t idx = ui_state.menu_selected;      /* entry shown */
                    uint16_t pos = ui_chListPos(idx);           /* in the storage */
                    long long now = getTick();
                    if(pos >= n) { /* the APRS channel stays */ }
                    else if(((now - ui_chListDelAt) >= 3000) || (ui_chListDelPos != idx))
                    {
                        ui_chListDelAt  = now;
                        ui_chListDelPos = idx;
                    }
                    else
                    {
                        channel_t ch = cps_getDefaultChannel();
                        ui_chListDelAt = -3000;
                        if(cps_deleteChannel(ch, pos) == 0)
                        {
                            bool mem = (ui_state.last_main_state == MAIN_MEM);
                            uint16_t left = cps_rd55_channelCount();
                            if(mem && (state.channel_index != RD55_APRS_POS) &&
                               (state.channel_index >= pos))
                            {
                                /* the channel of the radio moved, or it was this one */
                                if(state.channel_index > pos) state.channel_index--;
                                if(state.channel_index >= left)
                                    state.channel_index = (left > 0) ? (uint16_t) (left - 1) : RD55_APRS_POS;
                                (void) _ui_fsm_loadChannel((int16_t) state.channel_index, sync_rtx);
                                *sync_rtx = true;
                            }
                            if(ui_state.menu_selected > left) ui_state.menu_selected = (uint8_t) left;
                        }
                    }
                }
#endif
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_TOP);
                break;
#ifdef CONFIG_GPS
            // GPS menu screen
            case MENU_GPS:
                if ((msg.keys & KEY_F1) && (state.settings.vpLevel > vpBeep))
                {// quick press repeat vp, long press summary.
                    if (msg.long_press)
                        vp_announceGPSInfo(vpGPSAll);
                    else
                        vp_replayLastPrompt();
                    f1Handled = true;
                }
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_TOP);
                break;
#endif
            // Settings menu screen
            case MENU_SETTINGS:
                if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(settings_num);
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(settings_num);
                else if(msg.keys & KEY_ENTER)
                {

                    switch(ui_state.menu_selected)
                    {
                        case S_DISPLAY:
                            state.ui_screen = SETTINGS_DISPLAY;
                            break;
#ifdef CONFIG_RTC
                        case S_TIMEDATE:
                            state.ui_screen = SETTINGS_TIMEDATE;
                            break;
#endif
#ifdef CONFIG_GPS
                        case S_GPS:
                            state.ui_screen = SETTINGS_GPS;
                            break;
#endif
                        case S_RADIO:
                            state.ui_screen = SETTINGS_RADIO;
                            break;
#ifdef CONFIG_M17
                        case S_M17:
                            state.ui_screen = SETTINGS_M17;
                            break;
#endif
                        case S_FM:
                            state.ui_screen = SETTINGS_FM;
                            break;
                        case S_AFGAIN:
                            state.ui_screen = SETTINGS_AFGAIN;
                            break;
                        case S_SARSAT:
                            state.ui_screen = SETTINGS_SARSAT;
                            break;
                        case S_ACCESSIBILITY:
                            state.ui_screen = SETTINGS_ACCESSIBILITY;
                            break;
                        case S_RESET2DEFAULTS:
                            state.ui_screen = SETTINGS_RESET2DEFAULTS;
                            break;
                        default:
                            state.ui_screen = MENU_SETTINGS;
                    }
                    // Reset menu selection
                    ui_state.menu_selected = 0;
                }
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_TOP);
                break;
            // Flash backup and restore menu screen
            case MENU_BACKUP_RESTORE:
                if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(settings_num);
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(settings_num);
                else if(msg.keys & KEY_ENTER)
                {

                    switch(ui_state.menu_selected)
                    {
                        case BR_BACKUP:
                            state.ui_screen = MENU_BACKUP;
                            break;
                        case BR_RESTORE:
                            state.ui_screen = MENU_RESTORE;
                            break;
                        default:
                            state.ui_screen = MENU_BACKUP_RESTORE;
                    }
                    // Reset menu selection
                    ui_state.menu_selected = 0;
                }
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_TOP);
                break;
            case MENU_BACKUP:
            case MENU_RESTORE:
                if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_TOP);
                break;
            // Info menu screen
            case MENU_INFO:
                if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(info_num);
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(info_num);
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_TOP);
                break;
            // About screen, scroll without rollover
            case MENU_ABOUT:
                if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                {
                    if(ui_state.menu_selected > 0)
                        ui_state.menu_selected -= 1;
                }
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    ui_state.menu_selected += 1;
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_TOP);
                break;
#ifdef CONFIG_RTC
            // Time&Date settings screen
            case SETTINGS_TIMEDATE:
                if(msg.keys & KEY_ENTER)
                {
                    // Switch to set Time&Date mode
                    state.ui_screen = SETTINGS_TIMEDATE_SET;
                    // Reset input position and selection
                    ui_state.input_position = 0;
                    memset(&ui_state.new_timedate, 0, sizeof(datetime_t));
                    vp_announceBuffer(&currentLanguage->timeAndDate,
                                      true, false, "dd/mm/yy");
                }
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_SETTINGS);
                break;
            // Time&Date settings screen, edit mode
            case SETTINGS_TIMEDATE_SET:
                if(msg.keys & KEY_ENTER)
                {
                    // Save time only if all digits have been inserted
                    if(ui_state.input_position < TIMEDATE_DIGITS)
                        break;
                    // Return to Time&Date menu, saving values
                    // NOTE: The user inserted a local time, we must save an UTC time
                    datetime_t utc_time = localTimeToUtc(ui_state.new_timedate,
                                                         state.settings.utc_timezone);
                    platform_setTime(utc_time);
                    state.time = utc_time;
                    vp_announceSettingsTimeDate();
                    state.ui_screen = SETTINGS_TIMEDATE;
                }
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(SETTINGS_TIMEDATE);
                else if(input_isNumberPressed(msg))
                {
                    // Discard excess digits
                    if(ui_state.input_position > TIMEDATE_DIGITS)
                        break;
                    ui_state.input_position += 1;
                    ui_state.input_number = input_getPressedNumber(msg);
                    _ui_timedate_add_digit(&ui_state.new_timedate, ui_state.input_position,
                                            ui_state.input_number);
                }
                break;
#endif
            case SETTINGS_AFGAIN:
                if(msg.keys & KEY_LEFT || (ui_state.edit_mode &&
                   (msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT)))
                {
                    if(ui_state.menu_selected == AG_DACTEST)
                    {
                        // 0 = knob; test values run 0x80..0xFF
                        if(state.settings.dac_test == 0x80)     state.settings.dac_test = 0;
                        else if(state.settings.dac_test > 0x80) state.settings.dac_test--;
                    }
                    else if(ui_state.menu_selected == AG_ATTEN)
                    {
                        // Gain RX down = one more step of reduction
                        if(state.settings.audio_atten < 15) state.settings.audio_atten++;
                        *sync_rtx = true;
                    }
                }
                else if(msg.keys & KEY_RIGHT || (ui_state.edit_mode &&
                        (msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)))
                {
                    if(ui_state.menu_selected == AG_DACTEST)
                    {
                        if(state.settings.dac_test == 0)        state.settings.dac_test = 0x80;
                        else if(state.settings.dac_test < 0xFF) state.settings.dac_test++;
                    }
                    else if(ui_state.menu_selected == AG_ATTEN)
                    {
                        if(state.settings.audio_atten > 15) state.settings.audio_atten = 15;
                        if(state.settings.audio_atten > 0)  state.settings.audio_atten--;
                        *sync_rtx = true;
                    }
                }
                else if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(settings_afgain_num);
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(settings_afgain_num);
                else if(msg.keys & KEY_ENTER)
                    ui_state.edit_mode = !ui_state.edit_mode;
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_SETTINGS);
                break;
            case SETTINGS_SARSAT:
                if(msg.keys & KEY_LEFT || (ui_state.edit_mode &&
                   (msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT)))
                {
                    if(state.settings.sarsat_gain > 0) state.settings.sarsat_gain--;
                    *sync_rtx = true;
                }
                else if(msg.keys & KEY_RIGHT || (ui_state.edit_mode &&
                        (msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)))
                {
                    if(state.settings.sarsat_gain < 15) state.settings.sarsat_gain++;
                    *sync_rtx = true;
                }
                else if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(settings_sarsat_num);
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(settings_sarsat_num);
                else if(msg.keys & KEY_ENTER)
                    ui_state.edit_mode = !ui_state.edit_mode;
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_SETTINGS);
                break;
            case SETTINGS_DISPLAY:
                if(msg.keys & KEY_LEFT || (ui_state.edit_mode &&
                   (msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT)))
                {
                    switch(ui_state.menu_selected)
                    {
#ifdef CONFIG_SCREEN_BRIGHTNESS
                        case D_BRIGHTNESS:
                            _ui_changeBrightness(-5);
                            vp_announceSettingsInt(&currentLanguage->brightness, queueFlags,
                                                   state.settings.brightness);
                            break;
#endif
#ifdef CONFIG_SCREEN_CONTRAST
                        case D_CONTRAST:
                            _ui_changeContrast(-4);
                            vp_announceSettingsInt(&currentLanguage->brightness, queueFlags,
                                                   state.settings.contrast);
                            break;
#endif
                        case D_TIMER:
                            _ui_changeTimer(-1);
                            vp_announceDisplayTimer();
                            break;
                        case D_BATTERY:
                            state.settings.showBatteryIcon = !state.settings.showBatteryIcon;
                            break;
                        default:
                            state.ui_screen = SETTINGS_DISPLAY;
                    }
                }
                else if(msg.keys & KEY_RIGHT || (ui_state.edit_mode &&
                        (msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)))
                {
                    switch(ui_state.menu_selected)
                    {
#ifdef CONFIG_SCREEN_BRIGHTNESS
                        case D_BRIGHTNESS:
                            _ui_changeBrightness(+5);
                            vp_announceSettingsInt(&currentLanguage->brightness, queueFlags,
                                                   state.settings.brightness);
                            break;
#endif
#ifdef CONFIG_SCREEN_CONTRAST
                        case D_CONTRAST:
                            _ui_changeContrast(+4);
                            vp_announceSettingsInt(&currentLanguage->brightness, queueFlags,
                                                   state.settings.contrast);
                            break;
#endif
                        case D_TIMER:
                            _ui_changeTimer(+1);
                            vp_announceDisplayTimer();
                            break;
                        default:
                            state.ui_screen = SETTINGS_DISPLAY;
                    }
                }
                else if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(display_num);
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(display_num);
                else if(msg.keys & KEY_ENTER)
                    ui_state.edit_mode = !ui_state.edit_mode;
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_SETTINGS);
                break;
#ifdef CONFIG_GPS
            case SETTINGS_GPS:
                if(msg.keys & KEY_LEFT || msg.keys & KEY_RIGHT ||
                   (ui_state.edit_mode &&
                   (msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT ||
                    msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)))
                {
                    switch(ui_state.menu_selected)
                    {
                        case G_ENABLED:
                            if(state.settings.gps_enabled)
                                state.settings.gps_enabled = 0;
                            else
                                state.settings.gps_enabled = 1;
                            vp_announceSettingsOnOffToggle(&currentLanguage->gpsEnabled,
                                                           queueFlags,
                                                           state.settings.gps_enabled);
                            break;
#ifdef CONFIG_RTC
                        case G_SET_TIME:
                            state.settings.gpsSetTime = !state.settings.gpsSetTime;
                            vp_announceSettingsOnOffToggle(&currentLanguage->gpsSetTime,
                                                           queueFlags,
                                                           state.settings.gpsSetTime);
                            break;
                        case G_TIMEZONE:
                            if(msg.keys & KEY_LEFT || msg.keys & KEY_DOWN ||
                               msg.keys & KNOB_LEFT)
                                state.settings.utc_timezone -= 1;
                            else if(msg.keys & KEY_RIGHT || msg.keys & KEY_UP ||
                                    msg.keys & KNOB_RIGHT)
                                state.settings.utc_timezone += 1;
                            vp_announceTimeZone(state.settings.utc_timezone, queueFlags);
                            break;
#endif
                        default:
                            state.ui_screen = SETTINGS_GPS;
                    }
                }
                else if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(settings_gps_num);
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(settings_gps_num);
                else if(msg.keys & KEY_ENTER)
                    ui_state.edit_mode = !ui_state.edit_mode;
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_SETTINGS);
                break;
#endif
            // Radio Settings
            case SETTINGS_RADIO:
                // If the entry is selected with enter we are in edit_mode
                if (ui_state.edit_mode)
                {
                    switch(ui_state.menu_selected)
                    {
                        case R_OFFSET:
                            // Handle offset frequency input
#if defined(CONFIG_UI_NO_KEYBOARD)
                            if(msg.long_press && msg.keys & KEY_ENTER)
                            {
                                // Long press on CONFIG_UI_NO_KEYBOARD causes digits to advance by one
                                ui_state.new_offset /= 10;
#else
                            if(msg.keys & KEY_ENTER)
                            {
#endif
                                // Apply new offset if it is within the hardware
                                // limits of the radio
                                freq_t new_freq = state.channel.rx_frequency + ui_state.new_offset;
                                if (_ui_freq_check_limits(new_freq))
                                {
                                    state.channel.tx_frequency = new_freq;
                                    vp_queueStringTableEntry(&currentLanguage->offset);
                                    vp_queueFrequency(ui_state.new_offset);
                                    ui_state.edit_mode = false;
                                }
                            }
                            else
                            if(msg.keys & KEY_ESC)
                            {
                                // Announce old frequency offset
                                vp_queueStringTableEntry(&currentLanguage->offset);
                                vp_queueFrequency((int32_t)state.channel.tx_frequency - (int32_t)state.channel.rx_frequency);
                            }
                            else if(msg.keys & KEY_UP || msg.keys & KEY_DOWN ||
                                    msg.keys & KEY_LEFT || msg.keys & KEY_RIGHT)
                            {
                                _ui_numberInputDel(&ui_state.new_offset);
                            }
#if defined(CONFIG_UI_NO_KEYBOARD)
                            else if(msg.keys & KNOB_LEFT || msg.keys & KNOB_RIGHT || msg.keys & KEY_ENTER)
#else
                            else if(input_isNumberPressed(msg))
#endif
                            {
                                _ui_numberInputKeypad(&ui_state.new_offset, msg);
                                ui_state.input_position += 1;
                            }
                            else if (msg.long_press && (msg.keys & KEY_F1) && (state.settings.vpLevel > vpBeep))
                            {
                                vp_queueFrequency(ui_state.new_offset);
                                f1Handled=true;
                            }
                            break;
                        case R_DIRECTION:
                            if(msg.keys & KEY_UP || msg.keys & KEY_DOWN ||
                               msg.keys & KEY_LEFT || msg.keys & KEY_RIGHT ||
                               msg.keys & KNOB_LEFT || msg.keys & KNOB_RIGHT)
                            {
                                // Invert frequency offset direction
                                if (state.channel.tx_frequency >= state.channel.rx_frequency)
                                    state.channel.tx_frequency -= 2 * ((int32_t)state.channel.tx_frequency - (int32_t)state.channel.rx_frequency);
                                else // Switch to positive offset
                                    state.channel.tx_frequency -= 2 * ((int32_t)state.channel.tx_frequency - (int32_t)state.channel.rx_frequency);
                            }
                            break;
                        case R_STEP:
                            if (msg.keys & KEY_UP || msg.keys & KEY_RIGHT || msg.keys & KNOB_RIGHT)
                            {
                                // Cycle over the available frequency steps
                                state.step_index++;
                                state.step_index %= n_freq_steps;
                            }
                            else if(msg.keys & KEY_DOWN || msg.keys & KEY_LEFT || msg.keys & KNOB_LEFT)
                            {
                                state.step_index += n_freq_steps;
                                state.step_index--;
                                state.step_index %= n_freq_steps;
                            }
                            break;
                        default:
                            state.ui_screen = SETTINGS_RADIO;
                    }
                    // If ENTER or ESC are pressed, exit edit mode, R_OFFSET is managed separately
                    if((ui_state.menu_selected != R_OFFSET && msg.keys & KEY_ENTER) || msg.keys & KEY_ESC)
                        ui_state.edit_mode = false;
                }
                else if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(settings_radio_num);
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(settings_radio_num);
                else if(msg.keys & KEY_ENTER) {
                    ui_state.edit_mode = true;
                    // If we are entering R_OFFSET clear temp offset
                    if (ui_state.menu_selected == R_OFFSET)
                        ui_state.new_offset = 0;
                    // Reset input position
                    ui_state.input_position = 0;
                }
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_SETTINGS);
                break;
#ifdef CONFIG_M17
            // M17 Settings
            case SETTINGS_M17:
                if(ui_state.edit_mode)
                {
                    switch (ui_state.menu_selected)
                    {
                        case M17_CALLSIGN:
                            // Handle text input for M17 callsign
                            if(msg.keys & KEY_ENTER)
                            {
                                _ui_textInputConfirm(ui_state.new_callsign);
                                // Save selected callsign and disable input mode
                                strncpy(state.settings.callsign, ui_state.new_callsign, 10);
                                ui_state.edit_mode = false;
                                vp_announceBuffer(&currentLanguage->callsign,
                                                  false, true, state.settings.callsign);
                            }
                            else if(msg.keys & KEY_ESC)
                            {
                                // Discard selected callsign and disable input mode
                                ui_state.edit_mode = false;
                                vp_announceBuffer(&currentLanguage->callsign,
                                                  false, true, state.settings.callsign);
                            }
                            else if(msg.keys & KEY_UP || msg.keys & KEY_DOWN ||
                                     msg.keys & KEY_LEFT || msg.keys & KEY_RIGHT)
                            {
                                _ui_textInputDel(ui_state.new_callsign);
                            }
                            else if(input_isCharPressed(msg))
                            {
                                _ui_textInputKeypad(ui_state.new_callsign, 9, msg, true);
                            }
                            else if (msg.long_press && (msg.keys & KEY_F1) && (state.settings.vpLevel > vpBeep))
                            {
                                vp_announceBuffer(&currentLanguage->callsign,
                                                  true, true, ui_state.new_callsign);
                                f1Handled=true;
                            }
                            break;
                        case M17_METATEXT:
                            // Handle text input for the M17 meta text
                            if(msg.keys & KEY_ENTER)
                            {
                                _ui_textInputConfirm(ui_state.new_meta_text);
                                // Save selected message and disable input mode
                                strncpy(state.settings.M17_meta_text, ui_state.new_meta_text,
                                        sizeof(state.settings.M17_meta_text) - 1);
                                state.settings.M17_meta_text[sizeof(state.settings.M17_meta_text) - 1] = '\0';
                                ui_state.edit_meta_text = false;
                                ui_state.edit_mode = false;
                                vp_announceBuffer(&currentLanguage->metaText,
                                                  false, true, state.settings.M17_meta_text);
                            }
                            else if(msg.keys & KEY_ESC)
                            {
                                // Discard selected message and disable input mode
                                ui_state.edit_meta_text = false;
                                ui_state.edit_mode = false;
                                vp_announceBuffer(&currentLanguage->metaText,
                                                  false, true, state.settings.M17_meta_text);
                            }
                            else if(msg.keys & KEY_UP || msg.keys & KEY_DOWN ||
                                     msg.keys & KEY_LEFT || msg.keys & KEY_RIGHT)
                            {
                                _ui_textInputDel(ui_state.new_meta_text);
                            }
                            else if(input_isCharPressed(msg))
                            {
                                _ui_textInputKeypad(ui_state.new_meta_text, 52, msg, false);
                            }
                            else if (msg.long_press && (msg.keys & KEY_F1) && (state.settings.vpLevel > vpBeep))
                            {
                                vp_announceBuffer(&currentLanguage->metaText,
                                                  true, true, ui_state.new_meta_text);
                                f1Handled=true;
                            }
                            break;
                        case M17_CAN:
                            if(msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT)
                                _ui_changeM17Can(-1);
                            else if(msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)
                                _ui_changeM17Can(+1);
                            else if(msg.keys & KEY_ENTER)
                                ui_state.edit_mode = !ui_state.edit_mode;
                            else if(msg.keys & KEY_ESC)
                                ui_state.edit_mode = false;
                            break;
                        case M17_CAN_RX:
                            if(msg.keys & KEY_LEFT || msg.keys & KEY_RIGHT ||
                                (ui_state.edit_mode &&
                                 (msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT ||
                                  msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)))
                            {
                                state.settings.m17_can_rx =
                                    !state.settings.m17_can_rx;
                            }
                            else if(msg.keys & KEY_ENTER)
                                ui_state.edit_mode = !ui_state.edit_mode;
                            else if(msg.keys & KEY_ESC)
                                ui_state.edit_mode = false;
                    }
                }
                else
                {
                    if(msg.keys & KEY_ENTER)
                    {
                        // Enable edit mode
                        ui_state.edit_mode = true;

                        // If callsign input, reset text input variables
                        if(ui_state.menu_selected == M17_CALLSIGN)
                        {
                            _ui_textInputReset(ui_state.new_callsign,
                                    sizeof(ui_state.new_callsign));
                            vp_announceBuffer(&currentLanguage->callsign,
                                            true, true, ui_state.new_callsign);
                        }
                        // If message input, reset text input variables
                        if(ui_state.menu_selected == M17_METATEXT)
                        {
                            //   ui_state.edit_mode = false;
                            ui_state.edit_meta_text = true;
                            _ui_textInputReset(ui_state.new_meta_text,
                                    sizeof(ui_state.new_meta_text));
                            vp_announceBuffer(&currentLanguage->metaText,
                                            true, true, ui_state.new_meta_text);
                        }
                    }
                    else if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                        _ui_menuUp(settings_m17_num);
                    else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                        _ui_menuDown(settings_m17_num);
                    else if((msg.keys & KEY_RIGHT) && (ui_state.menu_selected == M17_CAN))
                            _ui_changeM17Can(+1);
                    else if((msg.keys & KEY_LEFT)  && (ui_state.menu_selected == M17_CAN))
                            _ui_changeM17Can(-1);
                    else if(msg.keys & KEY_ESC)
                    {
                        *sync_rtx = true;
                        _ui_menuBack(MENU_SETTINGS);
                    }
                }
                break;
#endif
            case SETTINGS_FM:
                if (ui_state.edit_mode)
                {
                    if (msg.keys & KEY_ESC)
                        ui_state.edit_mode = false;

                    switch (ui_state.menu_selected)
                    {
                        case CTCSS_Tone:
                            if (msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT)
                            {
                                if (state.channel.fm.txTone == 0)
                                {
                                    state.channel.fm.txTone =
                                        CTCSS_FREQ_NUM - 1;
                                }
                                else
                                {
                                    state.channel.fm.txTone--;
                                }
                            }
                            else if (msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)
                            {
                                state.channel.fm.txTone++;
                            } else if (msg.keys & KEY_ENTER) {
                                ui_state.edit_mode = false;
                            }
                            state.channel.fm.txTone %= CTCSS_FREQ_NUM;
                            state.channel.fm.rxTone = state.channel.fm.txTone;
                            *sync_rtx = true;
                            break;
                        case CTCSS_Enabled:
                            if (msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT)
                            {
                                _ui_handleToneSelectScroll(true);
                            } else if (msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)
                            {
                                _ui_handleToneSelectScroll(false);
                            } else if (msg.keys & KEY_ENTER) {
                                ui_state.edit_mode = false;
                            }

                            *sync_rtx = true;
                            break;
                    }
                }
                else if (msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(settings_fm_num);
                else if (msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(settings_fm_num);
                else if (msg.keys & KEY_ENTER)
                    ui_state.edit_mode = !ui_state.edit_mode;
                else if (msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_SETTINGS);
                else if (msg.keys & KEY_ENTER)
                    ui_state.edit_mode = !ui_state.edit_mode;
                else if (msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_SETTINGS);
                break;

            case SETTINGS_ACCESSIBILITY:
                if(msg.keys & KEY_LEFT || (ui_state.edit_mode &&
                   (msg.keys & KEY_DOWN || msg.keys & KNOB_LEFT)))
                {
                    switch(ui_state.menu_selected)
                    {
                        case A_MACRO_LATCH:
                            _ui_changeMacroLatch(false);
                            break;
                        case A_LEVEL:
                            _ui_changeVoiceLevel(-1);
                            break;
                        case A_PHONETIC:
                            _ui_changePhoneticSpell(false);
                            break;
                        default:
                            state.ui_screen = SETTINGS_ACCESSIBILITY;
                    }
                }
                else if(msg.keys & KEY_RIGHT || (ui_state.edit_mode &&
                        (msg.keys & KEY_UP || msg.keys & KNOB_RIGHT)))
                {
                    switch(ui_state.menu_selected)
                    {
                        case A_MACRO_LATCH:
                            _ui_changeMacroLatch(true);
                            break;
                        case A_LEVEL:
                            _ui_changeVoiceLevel(1);
                            break;
                        case A_PHONETIC:
                            _ui_changePhoneticSpell(true);
                            break;
                        default:
                            state.ui_screen = SETTINGS_ACCESSIBILITY;
                    }
                }
                else if(msg.keys & KEY_UP || msg.keys & KNOB_LEFT)
                    _ui_menuUp(settings_accessibility_num);
                else if(msg.keys & KEY_DOWN || msg.keys & KNOB_RIGHT)
                    _ui_menuDown(settings_accessibility_num);
                else if(msg.keys & KEY_ENTER)
                    ui_state.edit_mode = !ui_state.edit_mode;
                else if(msg.keys & KEY_ESC)
                    _ui_menuBack(MENU_SETTINGS);
                break;
            case SETTINGS_RESET2DEFAULTS:
                if(! ui_state.edit_mode){
                    //require a confirmation ENTER, then another
                    //edit_mode is slightly misused to allow for this
                    if(msg.keys & KEY_ENTER)
                    {
                        ui_state.edit_mode = true;
                    }
                    else if(msg.keys & KEY_ESC)
                    {
                        _ui_menuBack(MENU_SETTINGS);
                    }
                } else {
                    if(msg.keys & KEY_ENTER)
                    {
                        ui_state.edit_mode = false;
                        state_resetSettingsAndVfo();
                        _ui_menuBack(MENU_SETTINGS);
                    }
                    else if(msg.keys & KEY_ESC)
                    {
                        ui_state.edit_mode = false;
                        _ui_menuBack(MENU_SETTINGS);
                    }
                }
                break;
        }

        _ui_syncMem(sync_rtx);

        // Enable Tx only if in MAIN_VFO or MAIN_MEM states, or on the DMR
        // screen (DMR transmission with the PTT)
        bool inMemOrVfo = (state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM) ||
                          (state.ui_screen == MENU_DMRRX);
#ifdef PLATFORM_RM08
        /* and on the satellite followed, when its uplink can be sent: this
         * rule switched it off at every key, the PTT did nothing there
         * (user, 2026-12-07) */
        if((state.ui_screen == MAIN_SAT) && sat_txAllowed()) inMemOrVfo = true;
#endif
        if ((macro_menu == true) || ((inMemOrVfo == false) && (state.txDisable == false)))
        {
            state.txDisable = true;
            *sync_rtx = true;
        }
        if (!f1Handled && (msg.keys & KEY_F1) && (state.settings.vpLevel > vpBeep))
        {
            vp_replayLastPrompt();
        }
        else if ((priorUIScreen!=state.ui_screen) && state.settings.vpLevel > vpLow)
        {
            // When we switch to VFO or Channel screen, we need to announce it.
            // Likewise for information screens.
            // All other cases are handled as needed.
            vp_announceScreen(state.ui_screen);
        }
        // generic beep for any keydown if beep is enabled.
        // At vp levels higher than beep, keys will generate voice so no need
        // to beep or you'll get an unwanted click.
        if ((msg.keys &0xffff) && (state.settings.vpLevel == vpBeep))
            vp_beep(BEEP_KEY_GENERIC, SHORT_BEEP);
        // If we exit and re-enter the same menu, we want to ensure it speaks.
        if (msg.keys & KEY_ESC)
            _ui_reset_menu_anouncement_tracking();
    }
    else if(event.type == EVENT_STATUS)
    {
        // v6 frequency entry ends 2.7 s after the last digit
        v6_inputTick(&ui_state);
        _ui_aprsTick(now);

#ifdef CONFIG_GPS
        if ((state.ui_screen == MENU_GPS) &&
            (!vp_isPlaying()) &&
            (state.settings.vpLevel > vpLow) &&
            (!txOngoing && !rtx_rxSquelchOpen()))
        {// automatically read speed and direction changes only!
            enum vpGPSInfoFlags whatChanged = GetGPSDirectionOrSpeedChanged();
            if (whatChanged != vpGPSNone)
                vp_announceGPSInfo(whatChanged);
        }
#endif //            CONFIG_GPS

        // modes: a decoded frame lights the screen and restarts BLTime
        if(_ui_modeActivity())
            _ui_exitStandby(now);

        /*
         * What keeps the screen lit past BLTime (2026-11-14 review):
         * - a reception: the squelch opened by a signal, not held open by
         *   MON or Sql 0 (the screen then never went dark);
         * - the volume knob turned (see below);
         * - a transmission.
         *
         * Volume knob, zones of the audio law (audio_MDx.cpp DAC_OFF /
         * DAC_ON): at its stop the reading jumps 0..8 (user, Pot/reg,
         * 2026-11-14), the DAC is off at 10 or less and back on at 16 or
         * more. In the zero zone nothing counts; leaving it or coming back
         * to it lights the screen; above it a step of 4 or more from where
         * the screen last saw the knob.
         */
        static bool    volInit = false, volZero = false;
        static uint8_t volRef  = 0;
#ifdef PLATFORM_RD55
        /* RD-55: steady reading, 0 at the stop and audible from the first
         * step (1 of 128, here 2 of 255) */
        const uint8_t  VOL_OFF = 1, VOL_ON = 2, VOL_STEP = 4;
#else
        const uint8_t  VOL_OFF = 10, VOL_ON = 16, VOL_STEP = 4;
#endif
        uint8_t vk = state.volume;
        bool volMoved = false;
        if(!volInit)
        {
            volInit = true;
            volZero = (vk < VOL_ON);
            volRef  = vk;
        }
        else if(volZero)
        {
            if(vk >= VOL_ON) { volZero = false; volRef = vk; volMoved = true; }
        }
        else if(vk <= VOL_OFF)
        {
            volZero  = true;
            volMoved = true;
        }
        else
        {
            int dv = (int) vk - (int) volRef;
            if((dv >= VOL_STEP) || (dv <= -VOL_STEP)) { volRef = vk; volMoved = true; }
        }
        bool sqlForced = state.monitor || (state.settings.sqlLevel == 0);
        bool sqlLight = rtx_rxSquelchOpen() && !_ui_quietSquelch() && !sqlForced;
#ifdef PLATFORM_RD55
        // an SSTV picture on the air keeps the screen on: it shows its progress
        if(sstvsend_state() == SSTVSEND_TX) volMoved = true;
        // and so does the picture shown alone (SSTV -> View), until a key closes it
        if(v6_sstvViewOn()) volMoved = true;
#endif
        if (txOngoing || sqlLight || volMoved)
        {
            _ui_exitStandby(now);
            return;
        }

        if((bl_dim_at != 0) && (now >= bl_dim_at))
        {
            bl_dim_at = 0;
            if((state.settings.display_timer != TIMER_OFF) &&
               ((state.ui_screen == MAIN_VFO) || (state.ui_screen == MAIN_MEM)))
                _ui_enterStandby();
        }

        // the APRS popup stays lit for its whole time, as on the v6
        if(ui_state.aprs_pop_until != 0)
            return;
#ifdef PLATFORM_RM08
        // and the sheet of a decoder frame for its ten seconds (held until
        // EXIT, the screen goes dark as usual and the sheet stays)
        if(decPopUntil > 0)
            return;
#endif

        if (_ui_checkStandby(now - last_event_tick))
        {
            _ui_enterStandby();
        }
    }
}

bool ui_updateGUI()
{
    if(redraw_needed == false)
        return false;
    #ifdef PLATFORM_RM08
    {
        /* layout the display driver gives to this screen: plain by default,
         * the menus say they are a grid of tiles (v6_menuDraw) */
        extern volatile uint8_t rm08_fbMode;
        rm08_fbMode = 0;
        for(uint8_t i = 0; i < 6; i++) rm08_tiles[i].used = 0;
    }
    #endif

    applyMargin(&last_state.settings);
    if(!layout_ready)
    {
        _ui_calculateLayout(&layout);
        layout_ready = true;
    }
    // Draw current GUI page, in the default colour unless the screen sets one
    th_resetColor();
    // the decoder screen's snapshot goes back to the heap on any other page
    if(last_state.ui_screen != MAIN_DECODER) _ui_decoderRelease();
    switch(last_state.ui_screen)
    {
        // VFO main screen
        case MAIN_VFO:
            _ui_drawMainVFO(&ui_state);
            break;
        // VFO frequency input screen
        case MAIN_VFO_INPUT:
            _ui_drawMainVFOInput(&ui_state);
            break;
        // MEM main screen
        case MAIN_MEM:
            _ui_drawMainMEM(&ui_state);
            break;
        // Top menu screen
        case MENU_TOP:
            v6_menuDraw(&ui_state);
            break;
        #ifdef PLATFORM_RM08
        case MAIN_HF:
            hf_draw(&ui_state);
            break;
        case MAIN_SAT:
            sat_draw(&ui_state);
            break;
        #endif
        // Zone menu screen
        case MENU_BANK:
            _ui_drawMenuBank(&ui_state);
            break;
        // Channel menu screen
        case MENU_CHANNEL:
            _ui_drawMenuChannel(&ui_state);
            break;
        // Contacts menu screen
        case MENU_CONTACTS:
            _ui_drawMenuContacts(&ui_state);
            break;
#ifdef CONFIG_GPS
        // GPS menu screen
        case MENU_GPS:
            _ui_drawMenuGPS();
            break;
#endif
        // Settings menu screen
        case MENU_SETTINGS:
            v6_menuDraw(&ui_state);
            break;
        // Flash backup and restore screen
        case MENU_BACKUP_RESTORE:
            _ui_drawMenuBackupRestore(&ui_state);
            break;
        // Flash backup screen
        case MENU_BACKUP:
            _ui_drawMenuBackup(&ui_state);
            break;
        // Flash restore screen
        case MENU_RESTORE:
            _ui_drawMenuRestore(&ui_state);
            break;
        // Info menu screen
        case MENU_INFO:
            _ui_drawMenuInfo(&ui_state);
            break;
        // About menu screen
        case MENU_ABOUT:
            _ui_drawMenuAbout(&ui_state);
            break;
#ifdef CONFIG_RTC
        // Time&Date settings screen
        case SETTINGS_TIMEDATE:
            _ui_drawSettingsTimeDate();
            break;
        // Time&Date settings screen, edit mode
        case SETTINGS_TIMEDATE_SET:
            _ui_drawSettingsTimeDateSet(&ui_state);
            break;
#endif
        // Display settings screen
        case SETTINGS_DISPLAY:
            _ui_drawSettingsDisplay(&ui_state);
            break;
#ifdef CONFIG_GPS
        // GPS settings screen
        case SETTINGS_GPS:
            _ui_drawSettingsGPS(&ui_state);
            break;
#endif
#ifdef CONFIG_M17
        // M17 settings screen
        case SETTINGS_M17:
            _ui_drawSettingsM17(&ui_state);
            break;
#endif
        // FM settings screen
        case SETTINGS_FM:
            _ui_drawSettingsFM(&ui_state);
            break;
        case SETTINGS_ACCESSIBILITY:
            _ui_drawSettingsAccessibility(&ui_state);
            break;
        // Screen to support resetting Settings and VFO to defaults
        case SETTINGS_RESET2DEFAULTS:
            _ui_drawSettingsReset2Defaults(&ui_state);
            break;
        // Screen to set frequency offset and step
        case SETTINGS_RADIO:
            _ui_drawSettingsRadio(&ui_state);
            break;
        // SARSAT screens
        case MAIN_SARSAT:
            _ui_drawSarsat(&ui_state);
            break;
        case MODES_LAUNCHER:
            _ui_drawLauncher(&ui_state);
            break;
        case MAIN_DECODER:
            _ui_drawDecoder(&ui_state);
            break;
        case MENU_HISTORY:
            _ui_drawHistory(&ui_state);
            break;
        case MENU_BOOTNAME:
            v6_drawBootName(&ui_state);
            break;
#ifdef PLATFORM_RD55
        case MENU_CHEDIT:
            _ui_drawChEdit(&ui_state);
            break;
#endif
        case MENU_SQLMES:
            v6_drawSqlMes(&ui_state);
            break;
        case MENU_ADRASEC:
            v6_drawAdrasec(&ui_state);
            break;
        case MENU_RPTWIZ:
            v6_drawReportWiz(&ui_state);
            break;
        case MENU_MSGDIR:
            v6_drawMsgDir(&ui_state);
            break;
#ifndef CONFIG_NO_DMR
        case MENU_AMBE:
            v6_drawAmbe(&ui_state);
            break;
        case MENU_DMRRX:
            v6_drawDmrRx(&ui_state);
            break;
#endif
        case SARSAT_NOUHF:
            _ui_drawSarsatNoUhf();
            break;
        case SETTINGS_SARSAT:
            _ui_drawSettingsSarsat(&ui_state);
            break;
        case SETTINGS_AFGAIN:
            _ui_drawSettingsAfGain(&ui_state);
            break;
        // Low battery screen
        case LOW_BAT:
            _ui_drawLowBatteryScreen();
            break;
    }

    // If MACRO menu is active draw it
    if(macro_menu)
    {
        _ui_drawDarkOverlay();
        _ui_drawMacroMenu(&ui_state);
    }

    redraw_needed = false;
    return true;
}

bool ui_pushEvent(const uint8_t type, const uint32_t data)
{
    uint8_t newHead = (evQueue_wrPos + 1) % MAX_NUM_EVENTS;

    // Queue is full
    if(newHead == evQueue_rdPos) return false;

    // Preserve atomicity when writing the new element into the queue.
    event_t event;
    event.type    = type;
    event.payload = data;

    evQueue[evQueue_wrPos] = event;
    evQueue_wrPos = newHead;

    return true;
}

void ui_terminate()
{
}
