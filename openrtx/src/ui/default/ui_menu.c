/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * 
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include "core/utils.h"
#include "ui/ui_default.h"
#include "interfaces/nvmem.h"
#include "interfaces/cps_io.h"
#ifdef PLATFORM_RD55
#include "drivers/NVM/nvmem_RD55.h"
#include "drivers/BT/btlink_RD55.h"
#include "protocols/DECODERS/declog.h"
#include "protocols/DECODERS/aprs_parse.h"
#include "ui/ui_theme.h"
#endif
#ifdef PLATFORM_RM08
#include "drivers/display/display_RM08.h"
extern volatile uint8_t rm08_fbMode;
#endif
#include "interfaces/platform.h"
#include "interfaces/delays.h"
#include "core/memory_profiling.h"
#include "ui/ui_strings.h"
#include "core/voicePromptUtils.h"
#if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
#include "stm32f4xx.h"
#include "flash.h"
int nvmSettings_getStatus(int *activeBlock);
uint8_t audio_getDacReg(void);
#endif

#ifdef PLATFORM_TTWRPLUS
#include "drivers/baseband/SA8x8.h"
#endif

/* UI main screen helper functions, their implementation is in "ui_main.c" */
extern void _ui_drawMainBottom();
extern const char* _ui_getToneEnabledString(bool tone_tx_enable,
                            bool tone_rx_enable, bool use_abbreviation);

static char priorSelectedMenuName[MAX_ENTRY_LEN] = "\0";
static char priorSelectedMenuValue[MAX_ENTRY_LEN] = "\0";
static bool priorEditMode = false;
static uint32_t lastValueUpdate=0;

const char *display_timer_values[] =
{
    "OFF",
    "5 s",
    "10 s",
    "15 s",
    "20 s",
    "25 s",
    "30 s",
    "1 min",
    "2 min",
    "3 min",
    "4 min",
    "5 min",
    "15 min",
    "30 min",
    "45 min",
    "1 hour"
};
void _ui_reset_menu_anouncement_tracking()
 {
     *priorSelectedMenuName='\0';
     *priorSelectedMenuValue='\0';
 }

static bool DidSelectedMenuItemChange(char* menuName, char* menuValue)
{
    // menu name can't be empty.
    if ((menuName == NULL) || (*menuName == '\0'))
        return false;

    // If value is supplied it can't be empty but it does not have to be supplied.
    if ((menuValue != NULL) && (*menuValue == '\0'))
        return false;

    if (strcmp(menuName, priorSelectedMenuName) != 0)
    {
        strcpy(priorSelectedMenuName, menuName);
        if (menuValue != NULL)
            strcpy(priorSelectedMenuValue, menuValue);
        else
            *priorSelectedMenuValue = '\0'; // reset it since we've changed menu item.

        return true;
    }

    if ((menuValue != NULL) && (strcmp(menuValue, priorSelectedMenuValue) != 0))
    {
        // avoid chatter when value changes rapidly!
    uint32_t now=getTick();

        uint32_t interval=now - lastValueUpdate;
        lastValueUpdate = now;
        if (interval < 1000)
            return false;
        strcpy(priorSelectedMenuValue, menuValue);
        return true;
    }

    return false;
}
/*
Normally we determine if we should say the word menu if a menu entry has no
associated value that can be changed.
There are some menus however with no associated value which are not submenus,
e.g. the entries under Channels, contacts, Info,
which are navigable but not modifyable.
*/
static bool ScreenContainsReadOnlyEntries(int menuScreen)
{
    switch (menuScreen)
    {
    case MENU_CHANNEL:
    case MENU_CONTACTS:
    case MENU_INFO:
        return true;
    }
    return false;
}

static void announceMenuItemIfNeeded(char* name, char* value, bool editMode)
{
    if (state.settings.vpLevel < vpLow)
        return;

    if ((name == NULL) || (*name == '\0'))
        return;

    if (DidSelectedMenuItemChange(name, value) == false)
        return;

    // Stop any prompt in progress and/or clear the buffer.
    vp_flush();

    vp_announceText(name, vpqDefault);
// We determine if we should say the word Menu as follows:
// The name has no  associated value ,
// i.e. does not represent a modifyable name/value pair.
// We're not in edit mode.
// The screen is navigable but entries  are readonly.
    if (!value && !editMode && !ScreenContainsReadOnlyEntries(state.ui_screen))
        vp_queueStringTableEntry(&currentLanguage->menu);

    if (editMode)
        vp_queuePrompt(PROMPT_EDIT);
    if ((value != NULL) && (*value != '\0'))
        vp_announceText(value, vpqDefault);

    vp_play();
}

/*
 * Menu lists in the UV-K5 F4HWN v6 layout: a left column with the previous
 * entry (small), the current one (big, inverted) and the next one (small),
 * a vertical separator, the "02/15" position at the bottom left, and the
 * value of the current entry in the right column.
 */
#define MENU_SEP_X    76
#define MENU_ROW_Y(r) ((uint16_t) (16 + (r) * 16))
#define MENU_VD       (CONFIG_SCREEN_HEIGHT - SCREEN_H)    /* rows taken by Marg V */

static uint8_t menuEntryCount(int (*getCurrentEntry)(char *buf, uint8_t max_len, uint8_t index))
{
    char buf[MAX_ENTRY_LEN];
    uint8_t n = 0;
    while((n < 255) && ((*getCurrentEntry)(buf, sizeof(buf), n) == 0)) n++;
    return n;
}

/* Print a left column entry clipped to the column: 8 pt if it fits, else 6 pt */
static void menuLeftText(uint16_t baseline, color_t c, bool big, const char *text)
{
    fontSize_t font = big ? FONT_SIZE_8PT : FONT_SIZE_6PT;
    if(gfx_getTextWidth(font, text) > (MENU_SEP_X - 6))
        font = FONT_SIZE_6PT;
    point_t p = {3, baseline};
    gfx_print(p, font, TEXT_ALIGN_LEFT, c, "%s", text);
}

static void menuFrame(uint8_t selected, uint8_t count,
                      int (*getCurrentEntry)(char *buf, uint8_t max_len, uint8_t index),
                      bool editMode)
{
    char buf[MAX_ENTRY_LEN] = "";

    /* separator and dotted line, UV-K5 rows 5 */
    point_t s1 = {MENU_SEP_X, MENU_ROW_Y(0)};
    point_t s2 = {MENU_SEP_X, (uint16_t) (SCREEN_H - 1)};
    gfx_drawLine(s1, s2, color_grey);
    for(uint16_t x = 0; x < MENU_SEP_X; x += 2)
    {
        point_t d = {x, (int16_t) (MENU_ROW_Y(5) + 12 - MENU_VD)};
        gfx_drawRect(d, 1, 1, color_grey, true);
    }

    /* current entry, inverted over rows 2-3 */
    point_t r = {0, MENU_ROW_Y(2)};
    gfx_drawRect(r, MENU_SEP_X - 1, 2 * 16, editMode ? yellow_fab413 : color_white, true);
    if((*getCurrentEntry)(buf, sizeof(buf), selected) == 0)
    {
        menuLeftText(MENU_ROW_Y(2) + 21, color_black, true, buf);
        announceMenuItemIfNeeded(buf, NULL, false);
    }

    if(count > 1)
    {
        uint8_t prev = (selected == 0) ? count - 1 : selected - 1;
        uint8_t next = (selected + 1 >= count) ? 0 : selected + 1;
        if((*getCurrentEntry)(buf, sizeof(buf), prev) == 0)
            menuLeftText(MENU_ROW_Y(1) + 11, color_grey, false, buf);
        if((*getCurrentEntry)(buf, sizeof(buf), next) == 0)
            menuLeftText(MENU_ROW_Y(4) + 11, color_grey, false, buf);
    }

    sniprintf(buf, sizeof(buf), "%02u/%02u", selected + 1, count);
    point_t cp = {6, (int16_t) (MENU_ROW_Y(6) + 11 - MENU_VD)};
    gfx_print(cp, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, color_white, "%s", buf);
}

/* Value in the right column, centred, big when it fits */
static void menuRightValue(const char *value, color_t c)
{
    if(value[0] == '\0') return;
    const uint16_t area_w = SCREEN_W - MENU_SEP_X - 3;
    fontSize_t font = FONT_SIZE_12PT;
    if(gfx_getTextWidth(font, value) > area_w) font = FONT_SIZE_8PT;
    if(gfx_getTextWidth(font, value) > area_w) font = FONT_SIZE_6PT;
    uint16_t tw = gfx_getTextWidth(font, value);
    if(tw > area_w) tw = area_w;
    point_t p = {(uint16_t) (MENU_SEP_X + 2 + (area_w - tw) / 2), MENU_ROW_Y(2) + 22};
    gfx_print(p, font, TEXT_ALIGN_LEFT, c, "%s", value);
}

void _ui_drawMenuList(uint8_t selected, int (*getCurrentEntry)(char *buf, uint8_t max_len, uint8_t index))
{
    uint8_t count = menuEntryCount(getCurrentEntry);
    if(count == 0) return;
    if(selected >= count) selected = count - 1;
    menuFrame(selected, count, getCurrentEntry, false);
}

void _ui_drawMenuListValue(ui_state_t* ui_state, uint8_t selected,
                           int (*getCurrentEntry)(char *buf, uint8_t max_len, uint8_t index),
                           int (*getCurrentValue)(char *buf, uint8_t max_len, uint8_t index))
{
    char entry_buf[MAX_ENTRY_LEN] = "";
    char value_buf[MAX_ENTRY_LEN] = "";
    uint8_t count = menuEntryCount(getCurrentEntry);
    if(count == 0) return;
    if(selected >= count) selected = count - 1;

    menuFrame(selected, count, getCurrentEntry, ui_state->edit_mode);

    (*getCurrentEntry)(entry_buf, sizeof(entry_buf), selected);
    if((*getCurrentValue)(value_buf, sizeof(value_buf), selected) == 0)
    {
        menuRightValue(value_buf, ui_state->edit_mode ? yellow_fab413 : color_white);

        bool editModeChanged = priorEditMode != ui_state->edit_mode;
        priorEditMode = ui_state->edit_mode;
        if (editModeChanged)
            priorSelectedMenuName[0]='\0';
        if (!ui_state->edit_mode || editModeChanged)
            announceMenuItemIfNeeded(entry_buf, value_buf, ui_state->edit_mode);
    }
}

int _ui_getMenuTopEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= menu_num) return -1;
    sniprintf(buf, max_len, "%s", menu_items[index]);
    return 0;
}

int _ui_getSettingsEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_num) return -1;
    sniprintf(buf, max_len, "%s", settings_items[index]);
    return 0;
}

int _ui_getDisplayEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= display_num) return -1;
    sniprintf(buf, max_len, "%s", display_items[index]);
    return 0;
}

int _ui_getDisplayValueName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= display_num) return -1;
    uint8_t value = 0;
    switch(index)
    {
#ifdef CONFIG_SCREEN_BRIGHTNESS
        case D_BRIGHTNESS:
            value = last_state.settings.brightness;
            break;
#endif
#ifdef CONFIG_SCREEN_CONTRAST
        case D_CONTRAST:
            value = last_state.settings.contrast;
            break;
#endif
        case D_TIMER:
            sniprintf(buf, max_len, "%s",
                     display_timer_values[last_state.settings.display_timer]);
            return 0;
        case D_BATTERY:
            sniprintf(buf, max_len, "%s",
                     (last_state.settings.showBatteryIcon) ?
                     currentLanguage->on :
                     currentLanguage->off);
	    return 0;
    }
    sniprintf(buf, max_len, "%d", value);
    return 0;
}

#ifdef CONFIG_GPS
int _ui_getSettingsGPSEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_gps_num) return -1;
    sniprintf(buf, max_len, "%s", settings_gps_items[index]);
    return 0;
}

int _ui_getSettingsGPSValueName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_gps_num) return -1;
    switch(index)
    {
        case G_ENABLED:
            sniprintf(buf, max_len, "%s", (last_state.settings.gps_enabled) ?
                                                      currentLanguage->on  :
                                                      currentLanguage->off);
            break;
#ifdef CONFIG_RTC
        case G_SET_TIME:
            sniprintf(buf, max_len, "%s", (last_state.settings.gpsSetTime) ?
                                               currentLanguage->on :
                                               currentLanguage->off);
            break;
        case G_TIMEZONE:
        {
            int8_t tz_hr = (last_state.settings.utc_timezone / 2);
            int8_t tz_mn = (last_state.settings.utc_timezone % 2) * 5;
            char   sign  = ' ';

            if(last_state.settings.utc_timezone > 0)
            {
                sign = '+';
            }
            else if(last_state.settings.utc_timezone < 0)
            {
                sign   = '-';
                tz_hr *= (-1);
                tz_mn *= (-1);
            }

            sniprintf(buf, max_len, "%c%d.%d", sign, tz_hr, tz_mn);
        }
            break;
#endif
    }
    return 0;
}
#endif

int _ui_getRadioEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_radio_num) return -1;
    sniprintf(buf, max_len, "%s", settings_radio_items[index]);
    return 0;
}

int _ui_getRadioValueName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_radio_num)
        return -1;

    // Only returning the sign
    if(index == R_DIRECTION)
    {
        buf[0] = (last_state.channel.tx_frequency >= last_state.channel.rx_frequency) ? '+' : '-';
        buf[1] = '\0';

        return 0;
    }

    // Return an x.y string
    uint32_t value  = 0;
    switch(index)
    {
        case R_OFFSET:
        {
            uint32_t txFreq = last_state.channel.tx_frequency;
            uint32_t rxFreq = last_state.channel.rx_frequency;

            // Yes, we're basically reinventing the abs() here. The problem is
            // that abs() works on signed integers and using it would mean
            // casting values back and forth between signed and unsigned.
            if(txFreq > rxFreq)
                value = txFreq - rxFreq;
            else
                value = rxFreq - txFreq;
        }
            break;

        case R_STEP:
            value = freq_steps[last_state.step_index];
            break;
    }

    uint32_t div    = 1;
    char     prefix = ' ';

    if(value >= 1000000)
    {
        prefix = 'M';
        div    = 1000000;
    }
    else if(value >= 1000)
    {
        prefix = 'k';
        div    = 1000;
    }

    // NOTE: casts are there only to squelch -Wformat warnings on the
    // sniprintf.
    char str[16];
    sniprintf(str, sizeof(str), "%u.%u", (unsigned int)(value / div),
                                        (unsigned int)(value % div));
    stripTrailingZeroes(str);
    sniprintf(buf, max_len, "%s%cHz", str, prefix);

    return 0;
}

#ifdef CONFIG_M17
int _ui_getM17EntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_m17_num) return -1;
    sniprintf(buf, max_len, "%s", settings_m17_items[index]);
    return 0;
}

int _ui_getM17ValueName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_m17_num)
        return -1;

    switch(index)
    {
        case M17_CALLSIGN:
            sniprintf(buf, max_len, "%s", last_state.settings.callsign);
            break;

        case M17_METATEXT:
            // limit display to 8 characters
            if (strlen(last_state.settings.M17_meta_text) > 7)
            {
                char tmp[8];
                memcpy(tmp, last_state.settings.M17_meta_text, 7);
                tmp[7] = 0;
                // append asterisk to indicate more characters than displayed
                sniprintf(buf, max_len, "%s*", tmp);
            }
            else
                sniprintf(buf, max_len, "%s", last_state.settings.M17_meta_text);
        break;

        case M17_CAN:
            sniprintf(buf, max_len, "%d", last_state.settings.m17_can);
            break;
        case M17_CAN_RX:
            sniprintf(buf, max_len, "%s", (last_state.settings.m17_can_rx) ?
                                                           currentLanguage->on :
                                                           currentLanguage->off);
            break;
    }

    return 0;
}
#endif

int _ui_getSettingsSarsatEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_sarsat_num) return -1;
    sniprintf(buf, max_len, "%s", settings_sarsat_items[index]);
    return 0;
}

int _ui_getSettingsSarsatValueName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_sarsat_num) return -1;
    switch(index)
    {
        case SA_GAIN:
            sniprintf(buf, max_len, "%d", last_state.settings.sarsat_gain);
            break;
    }
    return 0;
}

int _ui_getSettingsAfGainEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_afgain_num) return -1;
    sniprintf(buf, max_len, "%s", settings_afgain_items[index]);
    return 0;
}

int _ui_getSettingsAfGainValueName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_afgain_num) return -1;
    switch(index)
    {
        case AG_ATTEN:
            sniprintf(buf, max_len, "%d/15", 15 - ((last_state.settings.audio_atten > 15)
                                                   ? 15 : last_state.settings.audio_atten));
            break;
        case AG_DACTEST:
            if(last_state.settings.dac_test == 0)
                sniprintf(buf, max_len, "bouton");
            else
                sniprintf(buf, max_len, "%02X (%d)", last_state.settings.dac_test,
                          last_state.settings.dac_test & 0x7F);
            break;
        case AG_MEASURE:
            #if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
            sniprintf(buf, max_len, "%u / %02X", last_state.volume, audio_getDacReg());
            #else
            sniprintf(buf, max_len, "%u / --", last_state.volume);
            #endif
            break;
    }
    return 0;
}

int _ui_getFMEntryName(char* buf, uint8_t max_len, uint8_t index)
{
    if (index >= settings_fm_num)
        return -1;

    sniprintf(buf, max_len, "%s", settings_fm_items[index]);
    return 0;
}

int _ui_getFMValueName(char* buf, uint8_t max_len, uint8_t index)
{
    if (index >= settings_fm_num)
        return -1;

    switch (index) {
        case CTCSS_Tone: {
            uint16_t tone = ctcss_tone[last_state.channel.fm.txTone];
            sniprintf(buf, max_len, "%d.%d", (tone / 10), (tone % 10));
            break;
        }

        case CTCSS_Enabled:
            sniprintf(buf, max_len, "%s",
                    _ui_getToneEnabledString(last_state.channel.fm.txToneEn,
                                             last_state.channel.fm.rxToneEn,
                                             false));
            break;
    }

    return 0;
}

int _ui_getAccessibilityEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_accessibility_num) return -1;
    sniprintf(buf, max_len, "%s", settings_accessibility_items[index]);
    return 0;
}

int _ui_getAccessibilityValueName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= settings_accessibility_num) return -1;
    uint8_t value = 0;
    switch(index)
    {
        case A_LEVEL:
        {
            value = last_state.settings.vpLevel;
            switch (value)
            {
                case vpNone:
                    sniprintf(buf, max_len, "%s", currentLanguage->off);
                    break;
                case vpBeep:
                    sniprintf(buf, max_len, "%s", currentLanguage->beep);
                    break;
                default:
                                    sniprintf(buf, max_len, "%d", (value-vpBeep));
                    break;
            }
            break;
        }
        case A_PHONETIC:
            sniprintf(buf, max_len, "%s", last_state.settings.vpPhoneticSpell ? currentLanguage->on : currentLanguage->off);
            break;
        case A_MACRO_LATCH:
            sniprintf(buf, max_len, "%s", last_state.settings.macroMenuLatch ? currentLanguage->on : currentLanguage->off);
            break;
    }
    return 0;
}

int _ui_getBackupRestoreEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= backup_restore_num) return -1;
    sniprintf(buf, max_len, "%s", backup_restore_items[index]);
    return 0;
}

int _ui_getInfoEntryName(char *buf, uint8_t max_len, uint8_t index)
{
    if(index >= info_num) return -1;
    sniprintf(buf, max_len, "%s", info_items[index]);
    return 0;
}

int _ui_getInfoValueName(char *buf, uint8_t max_len, uint8_t index)
{
    const hwInfo_t* hwinfo = platform_getHwInfo();
    if(index >= info_num) return -1;
    switch(index)
    {
        case 0: // Git Version
            sniprintf(buf, max_len, "%s", GIT_VERSION);
            break;
        case 1: // Battery voltage
        {
            // Compute integer part and mantissa of voltage value, adding 50mV
            // to mantissa for rounding to nearest integer
            uint16_t volt  = (last_state.v_bat + 50) / 1000;
            uint16_t mvolt = ((last_state.v_bat - volt * 1000) + 50) / 100;
            sniprintf(buf, max_len, "%d.%dV", volt, mvolt);
        }
            break;
        case 2: // Battery charge
            sniprintf(buf, max_len, "%d%%", last_state.charge);
            break;
        case 3: // RSSI
            sniprintf(buf, max_len, "%"PRIi32"dBm", last_state.rssi);
            break;
        case 4: // Heap usage
            sniprintf(buf, max_len, "%dB", getHeapSize() - getCurrentFreeHeap());
            break;
        case 5: // Band
            sniprintf(buf, max_len, "%s %s", hwinfo->vhf_band ? currentLanguage->VHF : "", hwinfo->uhf_band ? currentLanguage->UHF : "");
            break;
        case 6: // VHF
            sniprintf(buf, max_len, "%d - %d", hwinfo->vhf_minFreq, hwinfo->vhf_maxFreq);
            break;
        case 7: // UHF
            sniprintf(buf, max_len, "%d - %d", hwinfo->uhf_minFreq, hwinfo->uhf_maxFreq);
            break;
        case 8: // LCD Type
            sniprintf(buf, max_len, "%d", hwinfo->hw_version);
            break;
        #if defined(PLATFORM_DM1701) || defined(PLATFORM_MDUV3x0)
        case 9: // Settings store: last save result and active block
        {
            int blk = -9;
            int st  = nvmSettings_getStatus(&blk);
            if(st == 1)
                sniprintf(buf, max_len, "blk %d, none", blk);
            else if(st == 0)
                sniprintf(buf, max_len, "blk %d, OK", blk);
            else
                sniprintf(buf, max_len, "blk %d, err %d/%lX", blk, st,
                          (unsigned long) flash_lastError());
            break;
        }
        case 10: // Option bytes: write protection of sector 11, readout level
        {
            uint32_t opt = FLASH->OPTCR;
            sniprintf(buf, max_len, "WRP11 %s, RDP %02lX",
                      ((opt & (1u << 27)) != 0) ? "off" : "ON",
                      (unsigned long) ((opt >> 8) & 0xFF));
            break;
        }
        #endif
        #ifdef PLATFORM_TTWRPLUS
        case 9: // Radio model
            strncpy(buf, sa8x8_getModel(), max_len);
            break;
        case 10: // Radio firmware version
        {
            // Get FW version string, skip the first nine chars ("sa8x8-fw/")
            uint8_t major, minor, patch, release;
            const char *fwVer = sa8x8_getFwVersion();

            sscanf(fwVer, "sa8x8-fw/v%hhu.%hhu.%hhu.r%hhu", &major, &minor, &patch, &release);
            sniprintf(buf, max_len,"v%hhu.%hhu.%hhu.r%hhu", major, minor, patch, release);
        }
            break;
        #endif
    }
    return 0;
}

int _ui_getBankName(char *buf, uint8_t max_len, uint8_t index)
{
    int result = 0;
    // First bank "All channels" is not read from flash
    if(index == 0)
    {
        strncpy(buf, currentLanguage->allChannels, max_len);
    }
    else
    {
        bankHdr_t bank;
        result = cps_readBankHeader(&bank, index - 1);
        if(result != -1)
            sniprintf(buf, max_len, "%s", bank.name);
    }
    return result;
}

int _ui_getChannelName(char *buf, uint8_t max_len, uint8_t index)
{
    channel_t channel;
#ifdef PLATFORM_RD55
    /* the APRS channel (200) closes the list, after those of the user */
    int result = cps_readChannel(&channel, cps_rd55_listPos(index));
#else
    int result = cps_readChannel(&channel, index);
#endif
    if(result != -1)
        sniprintf(buf, max_len, "%s", channel.name);
    return result;
}

int _ui_getContactName(char *buf, uint8_t max_len, uint8_t index)
{
    contact_t contact;
    int result = cps_readContact(&contact, index);
    if(result != -1)
        sniprintf(buf, max_len, "%s", contact.name);
    return result;
}

void _ui_drawMenuTop(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "Menu" on top bar
    _ui_drawStatusBar(currentLanguage->menu, false);
    // Print menu entries
    _ui_drawMenuList(ui_state->menu_selected, _ui_getMenuTopEntryName);
}

void _ui_drawMenuBank(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "Bank" on top bar
    _ui_drawStatusBar(currentLanguage->banks, false);
    // Print bank entries
    _ui_drawMenuList(ui_state->menu_selected, _ui_getBankName);
}

#ifdef PLATFORM_RD55
extern long long ui_chListDelAt;
extern uint16_t  ui_chListDelPos;

/* "*" was given once on this entry: once more removes the channel */
static bool menuChannelDelAsked(uint8_t sel)
{
    return ((getTick() - ui_chListDelAt) < 3000) && (ui_chListDelPos == sel);
}

/* the place of a channel's station, typed on the radio (the table): kept
 * as the application gives it, see btlink_RD55.c */
static void chPlaceSet(channel_t *ch, bool has, int32_t lat, int32_t lon)
{
    btlink_chanPlaceSet(ch, has, lat, lon);
}

/* "JN18EU" (or the four first characters) to the middle of the square */
static bool chLocatorParse(const char *t, int32_t *lat, int32_t *lon)
{
    char   c[6];
    size_t n = strlen(t);
    if((n != 4) && (n != 6)) return false;
    for(size_t i = 0; i < n; i++)
        c[i] = (char) (((t[i] >= 'a') && (t[i] <= 'z')) ? t[i] - 32 : t[i]);
    if((c[0] < 'A') || (c[0] > 'R') || (c[1] < 'A') || (c[1] > 'R')) return false;
    if((c[2] < '0') || (c[2] > '9') || (c[3] < '0') || (c[3] > '9')) return false;
    int32_t lo = (c[0] - 'A') * 20000000 + (c[2] - '0') * 2000000 - 180000000;
    int32_t la = (c[1] - 'A') * 10000000 + (c[3] - '0') * 1000000 - 90000000;
    if(n == 6)
    {
        if((c[4] < 'A') || (c[4] > 'X') || (c[5] < 'A') || (c[5] > 'X')) return false;
        lo += (c[4] - 'A') * 83333 + 41667;
        la += (c[5] - 'A') * 41667 + 20833;
    }
    else { lo += 1000000; la += 500000; }
    *lat = la; *lon = lo;
    return true;
}

/*
 * Where the station of a channel is: its locator (given by the application
 * with the repeater lists) and, once the GPS has a fix, how far and in which
 * direction. Returns 0 no position, 1 the locator, 2 distance and bearing too.
 */
static uint8_t menuChannelPlace(const channel_t *ch, char loc[7], uint32_t *dist, uint16_t *brg)
{
    int32_t la, lo;                         /* millionths of a degree */
    loc[0] = '\0';
    if(!btlink_chanPlace(ch, &la, &lo)) return 0;

    uint32_t ulo = (uint32_t) (lo + 180000000), ula = (uint32_t) (la + 90000000);
    if((ulo >= 360000000u) || (ula >= 180000000u)) return 0;
    loc[0] = (char) ('A' + ulo / 20000000u);
    loc[1] = (char) ('A' + ula / 10000000u);
    loc[2] = (char) ('0' + (ulo % 20000000u) / 2000000u);
    loc[3] = (char) ('0' + (ula % 10000000u) / 1000000u);
    loc[4] = (char) ('A' + ((ulo % 2000000u) * 12u) / 1000000u);
    loc[5] = (char) ('A' + ((ula % 1000000u) * 24u) / 1000000u);
    loc[6] = '\0';

    int32_t hla, hlo;
    if(!declog_herePos(&hla, &hlo) || !aprs_geo(hla, hlo, la / 10, lo / 10, dist, brg))
        return 1;
    return 2;
}

static void menuDistText(char *t, size_t n, uint32_t dist)
{
    if(dist < 1000u)
        sniprintf(t, n, "%u m", (unsigned) dist);
    else if(dist < 100000u)
        sniprintf(t, n, "%u.%u km", (unsigned) (dist / 1000u), (unsigned) ((dist % 1000u) / 100u));
    else
        sniprintf(t, n, "%u km", (unsigned) ((dist + 500u) / 1000u));
}

static void menuFreqText(char *t, size_t n, uint32_t hz)
{
    sniprintf(t, n, "%lu.%04lu", (unsigned long) (hz / 1000000u),
              (unsigned long) ((hz % 1000000u) / 100u));
}

#ifdef PLATFORM_RM08
/*
 * ChList nearest first (user, 2026-12-13): the list is shown sorted by the
 * distance from the GPS position of the radio, the channels without a
 * locator after them in their storage order, the APRS channel last. Only
 * the display: the storage, and up/down on the memory screen, keep their
 * order. Every channel is read once when the list opens (reading them at
 * each key was slow), again when the list changed or the radio moved.
 * Without a GPS position the storage order is kept.
 */
#define CH_ORD_MOVE_M   3000u                       /* sorted again past this */

static uint32_t chOrdK[RD55_USER_CHANNELS];         /* distance /10 m << 8 | position */
static uint16_t chOrdN = 0xFFFF;                    /* entries, 0xFFFF = to build     */
static int32_t  chOrdLa, chOrdLo;                   /* sorted from there, 1e-5 deg    */
static bool     chOrdGeo;                           /* there was a position           */

void ui_chOrderReset(void)
{
    chOrdN = 0xFFFF;
}

static void chOrdBuild(void)
{
    uint16_t n = cps_rd55_channelCount();
    if(n > RD55_USER_CHANNELS) n = RD55_USER_CHANNELS;
    int32_t hla = 0, hlo = 0;
    chOrdGeo = declog_herePos(&hla, &hlo);
    chOrdLa  = hla;
    chOrdLo  = hlo;

    for(uint16_t i = 0; i < n; i++)
    {
        uint32_t  d = 0xFFFFFFu;                    /* no place: after the others */
        channel_t ch;
        int32_t   la, lo;
        uint32_t  m;
        uint16_t  b;
        if(chOrdGeo && (cps_readChannel(&ch, i) != -1) && btlink_chanPlace(&ch, &la, &lo) &&
           aprs_geo(hla, hlo, la / 10, lo / 10, &m, &b))
            d = ((m / 10u) < 0xFFFFFEu) ? (m / 10u) : 0xFFFFFEu;
        chOrdK[i] = (d << 8) | i;
    }

    /* insertion: at most 199 entries; equal distances keep the storage order */
    for(uint16_t i = 1; i < n; i++)
    {
        uint32_t k = chOrdK[i];
        uint16_t j = i;
        while((j > 0) && (chOrdK[j - 1] > k))
        {
            chOrdK[j] = chOrdK[j - 1];
            j--;
        }
        chOrdK[j] = k;
    }
    chOrdN = n;
}

/* the storage position of the entry `idx` of the list as shown */
uint16_t ui_chListPos(uint16_t idx)
{
    uint16_t n = cps_rd55_channelCount();
    if(chOrdN != n) chOrdBuild();
    if(idx < chOrdN) return (uint16_t) (chOrdK[idx] & 0xFFu);
    return cps_rd55_listPos(idx);
}

/* the entry of the list showing the storage position `pos` */
uint16_t ui_chListIdx(uint16_t pos)
{
    uint16_t n = cps_rd55_channelCount();
    if(chOrdN != n) chOrdBuild();
    if(pos >= n) return n;                          /* the APRS channel */
    for(uint16_t i = 0; i < chOrdN; i++)
        if((chOrdK[i] & 0xFFu) == pos) return i;
    return pos;
}

/* the radio moved, or got its position: sorted again, the cursor kept on
 * the channel it was on */
static void chOrdFollow(ui_state_t *ui)
{
    uint16_t n = cps_rd55_channelCount();
    if(chOrdN != n) return;                         /* built at the first use */
    int32_t  hla, hlo;
    uint32_t m;
    uint16_t b;
    bool     geo  = declog_herePos(&hla, &hlo);
    bool     redo = (geo != chOrdGeo);
    if(geo && !redo)
        redo = aprs_geo(chOrdLa, chOrdLo, hla, hlo, &m, &b) && (m >= CH_ORD_MOVE_M);
    if(!redo) return;

    uint16_t keep = ui_chListPos(ui->menu_selected);
    chOrdBuild();
    uint16_t at = ui_chListIdx(keep);
    ui->menu_selected = (uint8_t) ((at > 254) ? 254 : at);
}
#else
void     ui_chOrderReset(void)       { }
uint16_t ui_chListPos(uint16_t idx)  { return cps_rd55_listPos(idx); }
uint16_t ui_chListIdx(uint16_t pos)
{
    uint16_t n = cps_rd55_channelCount();
    return (pos >= n) ? n : pos;
}
#endif

#ifndef PLATFORM_RM08
/*
 * Right column of the channel list: the frequency of the channel under the
 * cursor, its locator and, with a GPS fix, the compass, distance and bearing.
 */
static void menuChannelInfo(uint8_t index)
{
    channel_t ch;
    if(cps_readChannel(&ch, cps_rd55_listPos(index)) == -1) return;

    const int16_t cx = (int16_t) ((MENU_SEP_X + SCREEN_W) / 2);
    char t[16], loc[7];

    if(menuChannelDelAsked(index))
    {
        th_textC(cx, 30, FONT_SIZE_8PT, th_warn, "Suppr ?");
        th_textC(cx, 43, FONT_SIZE_6PT, th_warn, "encore * = oui");
        return;
    }
    menuFreqText(t, sizeof(t), ch.rx_frequency);
    th_textC(cx, 30, FONT_SIZE_8PT, th_text, t);

    uint32_t dist = 0;
    uint16_t brg  = 0;
    uint8_t  k    = menuChannelPlace(&ch, loc, &dist, &brg);
    if(k == 0) return;
    th_textC(cx, 43, FONT_SIZE_6PT, th_color(), loc);
    if(k == 1)
    {
        th_textC(cx, (int16_t) (SCREEN_H / 2 + 16), FONT_SIZE_6PT, th_dim, "GPS ?");
        return;
    }

    th_compass(cx, (int16_t) (SCREEN_H - 53), 15, brg, dist, th_color());
    menuDistText(t, sizeof(t), dist);
    th_textC(cx, (int16_t) (SCREEN_H - 15), FONT_SIZE_8PT, th_text, t);
    sniprintf(t, sizeof(t), "Az %u", (unsigned) brg);
    th_textC(cx, (int16_t) (SCREEN_H - 4), FONT_SIZE_6PT, th_dim, t);
}

#else
/*
 * RM-08: the list drawn full screen at the panel resolution (view 5 of the
 * decoder description): the card of the channel under the cursor, then six
 * channels around it.
 */
static void menuChannelNative(uint8_t sel)
{
    channel_t ch;
    /* the APRS channel closes the list. Not counted by reading every
     * channel from the flash: with a long list each key took its time
     * (user, 2026-12-13) */
    uint16_t  count = (uint16_t) (cps_rd55_channelCount() + 1);
    if(count > 255) count = 255;
    if(sel >= count) sel = (uint8_t) (count - 1);

    rm08Dec_t *d = rm08_decBuf();
    memset(d, 0, sizeof(*d));
    color_t ac = th_color();
    d->view   = 5;
    d->accent = (uint16_t) (((ac.r >> 3) << 11) | ((ac.g >> 2) << 5) | (ac.b >> 3));
    sniprintf(d->title, sizeof(d->title), "%s", currentLanguage->channels);

    if(cps_readChannel(&ch, ui_chListPos(sel)) != -1)
    {
        char t[16], loc[7];
        sniprintf(d->line[0], sizeof(d->line[0]), "%s", ch.name);
        menuFreqText(t, sizeof(t), ch.rx_frequency);
        sniprintf(d->line[1], sizeof(d->line[1]), "%s MHz", t);

        /* shift and tone */
        int32_t off = (int32_t) ch.tx_frequency - (int32_t) ch.rx_frequency;
        char sh[12];
        if(ch.rx_only)     sniprintf(sh, sizeof(sh), "RX seul");
        else if(off == 0)  sniprintf(sh, sizeof(sh), "simplex");
        else
        {
            uint32_t ao = (uint32_t) ((off < 0) ? -off : off);
            sniprintf(sh, sizeof(sh), "%c%lu.%03lu", (off < 0) ? '-' : '+',
                      (unsigned long) (ao / 1000000u), (unsigned long) ((ao % 1000000u) / 1000u));
        }
        if((ch.mode == OPMODE_FM) && ch.fm.txToneEn && (ch.fm.txTone < CTCSS_FREQ_NUM))
            sniprintf(d->line[2], sizeof(d->line[2]), "%s   %u.%u Hz", sh,
                      (unsigned) (ctcss_tone[ch.fm.txTone] / 10u),
                      (unsigned) (ctcss_tone[ch.fm.txTone] % 10u));
        else
            sniprintf(d->line[2], sizeof(d->line[2]), "%s", sh);

        uint32_t dist = 0;
        uint16_t brg  = 0;
        uint8_t  k    = menuChannelPlace(&ch, loc, &dist, &brg);
        sniprintf(d->line[3], sizeof(d->line[3]), "%s", loc);
        if(k == 2)
        {
            d->hasGeo = 1;
            d->brg    = brg;
            d->dist_m = dist;
            menuDistText(d->line[4], sizeof(d->line[4]), dist);
        }
        else if(k == 1)
            sniprintf(d->line[4], sizeof(d->line[4]), "GPS ?");
    }

    /* six channels, the cursor on the third when the list allows */
    uint16_t first = (sel < 2) ? 0 : (uint16_t) (sel - 2);
    if(first + 6 > count) first = (count > 6) ? (uint16_t) (count - 6) : 0;
    for(uint8_t i = 0; (i < 6) && (first + i < count); i++)
    {
        if(cps_readChannel(&ch, ui_chListPos(first + i)) == -1) break;
        char t[16];
        menuFreqText(t, sizeof(t), ch.rx_frequency);
        sniprintf(d->tag[i], sizeof(d->tag[i]), "%02u", (unsigned) (first + i + 1));
        sniprintf(d->row[i], sizeof(d->row[i]), "%.15s\t%s", ch.name, t);
        /* a channel of the scan list: its number in amber */
        d->tagColor[i] = ch.scanList_index ? 0xFDA0 : 0;
        if(first + i == sel) d->selRow = i;
        d->nrows = (uint8_t) (i + 1);
    }
    if(menuChannelDelAsked(sel))
    {
        d->warn = 1;
        sniprintf(d->line[2], sizeof(d->line[2]), "Supprimer ? encore *");
        sniprintf(d->hintL, sizeof(d->hintL), "SUPPRIMER ?  encore * = oui");
    }
    else if(sel + 1 < count)
        sniprintf(d->hintL, sizeof(d->hintL), "MENU aller #editer *suppr 0 scan");
    else
        sniprintf(d->hintL, sizeof(d->hintL), "MENU aller");
    sniprintf(d->hintR, sizeof(d->hintR), "%u/%u", (unsigned) (sel + 1), (unsigned) count);
    rm08_fbMode = 4;
}
#endif
#endif

#ifdef PLATFORM_RD55
/* ------------------------------------------------------------------------
 * A memory channel edited as a table, opened with "#" from the channel list
 * (user, 2026-12-13: a table, not the Channels menu). A copy is edited: the
 * radio stays where it is, nothing is stored before "Enregistrer".
 * --------------------------------------------------------------------- */
enum { CE_NAME, CE_FREQ, CE_SHIFT, CE_TXTONE, CE_RXTONE, CE_POWER, CE_MODE, CE_LOC, CE_SCAN, CE_SAVE, CE_ROWS };

static const char *const ceLabel[CE_ROWS] =
    { "Nom", "RX", "Decal", "Ton TX", "Ton RX", "Puiss", "Mode", "Locator", "Scan", "MENU" };
static const int32_t ceShift[9] =
    { 0, -600000, 600000, -1600000, 1600000, -7600000, 7600000, -9400000, 9400000 };
static const uint32_t cePower[3] = { 1000, 2500, 5000 };

static channel_t ceCh, ceOld;       /* the copy, and it before the field was touched */
static uint16_t  cePos;             /* its position in the storage                   */
static uint8_t   ceRow;
static bool      ceEdit;            /* the field under the cursor is being changed   */
static bool      ceDirty;           /* something changed since it was read           */
static bool      ceQuit;            /* EXIT given once with changes not stored       */
static uint8_t   ceName;            /* the text editor works for the table: 1 name, 2 locator */
static char      ceNum[8];          /* digits typed: frequency or shift              */
static bool      ceNeg;             /* sign of the shift typed                       */

extern int ui_loadChannel(int16_t channel_index, bool *sync_rtx);

bool ui_chEditOpen(uint8_t listIndex)
{
    if(listIndex >= cps_rd55_channelCount()) return false;      /* not the APRS channel */
    if(cps_readChannel(&ceCh, listIndex) == -1) return false;
    cePos   = listIndex;
    ceRow   = 0;
    ceEdit  = ceDirty = ceQuit = false;
    ceName  = 0;
    return true;
}

/* the name editor closed: true when it was opened from the table */
bool ui_chEditBack(void)
{
    bool was = (ceName != 0);
    ceName = 0;
    return was;
}

/* the name typed, for the table: false when the editor was not opened by it */
bool ui_chEditNameTake(const char *name)
{
    if(ceName == 0) return false;
    size_t m = strlen(name), s0 = 0;
    while((m > 0) && (name[m - 1] == ' ')) m--;
    while((s0 < m) && (name[s0] == ' ')) s0++;
    if(ceName == 2)
    {
        /* the locator: empty removes the position, a wrong one changes nothing */
        char    t[8] = "";
        int32_t la, lo;
        geo_t   was = ceCh.ch_location;
        if(m - s0 < sizeof(t)) memcpy(t, name + s0, m - s0);
        if(m == s0) chPlaceSet(&ceCh, false, 0, 0);
        else if(chLocatorParse(t, &la, &lo)) chPlaceSet(&ceCh, true, la, lo);
        if(memcmp(&was, &ceCh.ch_location, sizeof(was)) != 0) ceDirty = true;
        return true;
    }
    if(m > s0)
    {
        if(m - s0 > sizeof(ceCh.name) - 1) m = s0 + sizeof(ceCh.name) - 1;
        memset(ceCh.name, 0, sizeof(ceCh.name));
        memcpy(ceCh.name, name + s0, m - s0);
        ceDirty = true;
    }
    return true;
}

static int32_t ceOffset(void)
{
    return (int32_t) ceCh.tx_frequency - (int32_t) ceCh.rx_frequency;
}

static void ceTone(char *o, size_t n, bool en, uint8_t tone, uint8_t dcs)
{
    if(dcs != 0)
        sniprintf(o, n, "DCS %u%c", (unsigned) ((dcs > 104) ? dcs - 104 : dcs), (dcs > 104) ? 'I' : 'N');
    else if(en && (tone < CTCSS_FREQ_NUM))
        sniprintf(o, n, "%u.%u Hz", (unsigned) (ctcss_tone[tone] / 10u), (unsigned) (ctcss_tone[tone] % 10u));
    else
        sniprintf(o, n, "aucun");
}

static void ceValue(uint8_t row, char *o, size_t n)
{
    bool typing = ceEdit && (row == ceRow) && (ceNum[0] != '\0');
    switch(row)
    {
        case CE_NAME:  sniprintf(o, n, "%.16s", ceCh.name); break;
        case CE_FREQ:
            if(typing)
            {
                /* MHz then the four digits after the point, as they come */
                size_t l = strlen(ceNum);
                if(l <= 3) sniprintf(o, n, "%s_", ceNum);
                else       sniprintf(o, n, "%.3s.%s_", ceNum, ceNum + 3);
            }
            else
            {
                char t[16];
                menuFreqText(t, sizeof(t), ceCh.rx_frequency);
                sniprintf(o, n, "%s MHz", t);
            }
            break;
        case CE_SHIFT:
            if(typing) sniprintf(o, n, "%c%s_ kHz", ceNeg ? '-' : '+', ceNum);
            else
            {
                int32_t  off = ceOffset();
                uint32_t ao  = (uint32_t) ((off < 0) ? -off : off);
                if(off == 0) sniprintf(o, n, "simplex");
                else sniprintf(o, n, "%c%lu.%03lu MHz", (off < 0) ? '-' : '+',
                               (unsigned long) (ao / 1000000u), (unsigned long) ((ao % 1000000u) / 1000u));
            }
            break;
        case CE_TXTONE: ceTone(o, n, ceCh.fm.txToneEn, ceCh.fm.txTone, ceCh.fm.txDcs); break;
        case CE_RXTONE: ceTone(o, n, ceCh.fm.rxToneEn, ceCh.fm.rxTone, ceCh.fm.rxDcs); break;
        case CE_POWER:
            sniprintf(o, n, "%s", (ceCh.power >= 4000) ? "haute" : ((ceCh.power >= 2000) ? "moyenne" : "basse"));
            break;
        /* modulation and width on one line (the line of the width went to the scan list) */
        case CE_MODE:  sniprintf(o, n, "%s %s", ceCh.am ? "AM (RX)" : (ceCh.discri ? "DISC" : "FM"),
                                 (ceCh.bandwidth == BW_12_5) ? "etroit 12.5" : "large 25"); break;
        case CE_SCAN:  sniprintf(o, n, "%s", ceCh.scanList_index ? "oui, dans la liste" : "non"); break;
        case CE_LOC:
        {
            char     loc[7];
            uint32_t d;
            uint16_t bg;
            (void) menuChannelPlace(&ceCh, loc, &d, &bg);
            sniprintf(o, n, "%s", (loc[0] != '\0') ? loc : "aucun");
            break;
        }
        default:
            sniprintf(o, n, "%s", ceDirty ? "Enregistrer" : "Enregistrer (inchange)");
            break;
    }
}

/* up or down on the field being changed */
static void ceStep(int dir)
{
    switch(ceRow)
    {
        case CE_FREQ:
        {
            int32_t off = ceOffset();
            ceCh.rx_frequency = (uint32_t) ((int32_t) ceCh.rx_frequency + dir * 12500);
            ceCh.tx_frequency = (uint32_t) ((int32_t) ceCh.rx_frequency + off);
            ceNum[0] = '\0';
            break;
        }
        case CE_SHIFT:
        {
            int32_t off = ceOffset();
            int     i   = 0;
            for(int k = 0; k < 9; k++) if(ceShift[k] == off) i = k;
            i = (i + dir + 9) % 9;
            ceCh.tx_frequency = (uint32_t) ((int32_t) ceCh.rx_frequency + ceShift[i]);
            ceNum[0] = '\0';
            break;
        }
        case CE_TXTONE:
        case CE_RXTONE:
        {
            bool tx = (ceRow == CE_TXTONE);
            int  v  = tx ? ((ceCh.fm.txToneEn && !ceCh.fm.txDcs) ? ceCh.fm.txTone + 1 : 0)
                         : ((ceCh.fm.rxToneEn && !ceCh.fm.rxDcs) ? ceCh.fm.rxTone + 1 : 0);
            v = (v + dir + CTCSS_FREQ_NUM + 1) % (CTCSS_FREQ_NUM + 1);
            if(tx)
            {
                ceCh.fm.txDcs    = 0;
                ceCh.fm.txToneEn = (v != 0) ? 1 : 0;
                if(v != 0) ceCh.fm.txTone = (uint8_t) (v - 1);
            }
            else
            {
                ceCh.fm.rxDcs    = 0;
                ceCh.fm.rxToneEn = (v != 0) ? 1 : 0;
                if(v != 0) ceCh.fm.rxTone = (uint8_t) (v - 1);
            }
            break;
        }
        case CE_POWER:
        {
            int v = (ceCh.power >= 4000) ? 2 : ((ceCh.power >= 2000) ? 1 : 0);
            ceCh.power = cePower[(v + dir + 3) % 3];
            break;
        }
        case CE_MODE:
        {
            /* FM, DISC, AM, each wide then narrow */
            int v = (ceCh.am ? 4 : (ceCh.discri ? 2 : 0)) + ((ceCh.bandwidth == BW_12_5) ? 1 : 0);
            v = (v + dir + 6) % 6;
            ceCh.discri    = ((v / 2) == 1) ? 1 : 0;
            ceCh.am        = ((v / 2) == 2) ? 1 : 0;
            ceCh.bandwidth = (v & 1) ? BW_12_5 : BW_25;
            break;
        }
        case CE_SCAN:
            ceCh.scanList_index = ceCh.scanList_index ? 0 : 1;
            break;
        default: break;
    }
}

/* the digits typed become the value of the field */
static void ceTyped(void)
{
    size_t l = strlen(ceNum);
    if(l == 0) return;
    if(ceRow == CE_FREQ)
    {
        /* "1456125" is 145.6125 MHz: missing digits are zeros */
        int32_t  off = ceOffset();
        uint32_t v   = 0;
        for(size_t i = 0; i < 7; i++) v = v * 10u + ((i < l) ? (uint32_t) (ceNum[i] - '0') : 0u);
        if(v >= 10000u)                                 /* 1 MHz at least */
        {
            ceCh.rx_frequency = v * 100u;
            ceCh.tx_frequency = (uint32_t) ((int32_t) ceCh.rx_frequency + off);
        }
    }
    else if(ceRow == CE_SHIFT)
    {
        int32_t k = (int32_t) strtol(ceNum, NULL, 10) * 1000;
        ceCh.tx_frequency = (uint32_t) ((int32_t) ceCh.rx_frequency + (ceNeg ? -k : k));
    }
    ceNum[0] = '\0';
}

/* false: the table is left, back to the list */
bool ui_chEditKey(ui_state_t *ui, kbd_msg_t msg, bool *sync_rtx)
{
    if((msg.keys == 0) || msg.long_press) return true;
    bool up   = (msg.keys & (KEY_UP | KNOB_LEFT)) != 0;
    bool down = (msg.keys & (KEY_DOWN | KNOB_RIGHT)) != 0;

    if(ceEdit)
    {
        bool num = (ceRow == CE_FREQ) || (ceRow == CE_SHIFT);
        if(msg.keys & KEY_ESC)        { ceCh = ceOld; ceEdit = false; }
        else if(msg.keys & KEY_ENTER)
        {
            ceTyped();
            ceEdit = false;
            if(memcmp(&ceCh, &ceOld, sizeof(ceCh)) != 0) ceDirty = true;
        }
        else if(up)   ceStep(1);
        else if(down) ceStep(-1);
        else if(num && input_isNumberPressed(msg))
        {
            size_t l   = strlen(ceNum);
            size_t max = (ceRow == CE_FREQ) ? 7 : 5;
            if(l < max)
            {
                ceNum[l]     = (char) ('0' + input_getPressedNumber(msg));
                ceNum[l + 1] = '\0';
            }
        }
        else if((ceRow == CE_SHIFT) && (msg.keys & KEY_HASH)) ceNeg = !ceNeg;
        else if(num && (msg.keys & KEY_STAR))
        {
            size_t l = strlen(ceNum);                   /* the last digit off */
            if(l > 0) ceNum[l - 1] = '\0';
        }
        return true;
    }

    if(msg.keys & KEY_ESC)
    {
        if(ceDirty && !ceQuit) { ceQuit = true; return true; }   /* asked once */
        return false;
    }
    ceQuit = false;
    if(up)        ceRow = (ceRow == 0) ? CE_ROWS - 1 : (uint8_t) (ceRow - 1);
    else if(down) ceRow = (ceRow + 1 >= CE_ROWS) ? 0 : (uint8_t) (ceRow + 1);
    else if(msg.keys & KEY_ENTER)
    {
        if((ceRow == CE_NAME) || (ceRow == CE_LOC))
        {
            /* the text editor of the radio, which gives the text back */
            if(ceRow == CE_NAME) sniprintf(ui->bn_buf, sizeof(ui->bn_buf), "%.12s", ceCh.name);
            else
            {
                char     loc[7];
                uint32_t d;
                uint16_t bg;
                (void) menuChannelPlace(&ceCh, loc, &d, &bg);
                sniprintf(ui->bn_buf, sizeof(ui->bn_buf), "%s", loc);
            }
            ui->bn_cur = (uint8_t) strlen(ui->bn_buf);
            if(ui->bn_cur >= BOOTNAME_LEN) ui->bn_cur = BOOTNAME_LEN - 1;
            ui->bn_key  = 0;
            ui->bn_call = false;
            ui->bn_chan = true;
            ui->bn_text = false;
            ui->bn_msgto = false;
            ui->bn_dircall = false;
            ui->bn_freemsg = false;
            ceName = (ceRow == CE_NAME) ? 1 : 2;
            state.ui_screen = MENU_BOOTNAME;
        }
        else if(ceRow == CE_SAVE)
        {
            if(ceDirty && (cps_writeChannel(ceCh, cePos) == 0) &&
               (ui->last_main_state == MAIN_MEM) && (state.channel_index == cePos))
            {
                /* the radio is on this channel: it follows */
                (void) ui_loadChannel((int16_t) cePos, sync_rtx);
                *sync_rtx = true;
            }
            /* the locator may have moved it in the list: the cursor follows */
            ui_chOrderReset();
            {
                uint16_t at = ui_chListIdx(cePos);
                ui->menu_selected = (uint8_t) ((at > 254) ? 254 : at);
            }
            return false;
        }
        else
        {
            ceOld    = ceCh;
            ceNum[0] = '\0';
            ceNeg    = (ceOffset() < 0);
            ceEdit   = true;
        }
    }
    return true;
}

void _ui_drawChEdit(ui_state_t *ui)
{
    (void) ui;
    char title[16], v[28];
    const char *hint = ceQuit ? "Non enregistre: EXIT = quitter"
                     : !ceEdit ? "MENU changer   EXIT retour"
                     : (ceRow == CE_FREQ)  ? "0-9  * efface  haut/bas  MENU ok"
                     : (ceRow == CE_SHIFT) ? "haut/bas  0-9 kHz  # signe"
                     : "haut/bas   MENU ok   EXIT annule";
    sniprintf(title, sizeof(title), "Canal %u", (unsigned) (cePos + 1));

    gfx_clearScreen();
#ifdef PLATFORM_RM08
    /* full screen at the panel resolution: the list view of the decoders,
     * the name of the field as the tag and its value as the row */
    rm08Dec_t *d = rm08_decBuf();
    memset(d, 0, sizeof(*d));
    color_t ac = th_color();
    d->view   = 4;
    d->accent = (uint16_t) (((ac.r >> 3) << 11) | ((ac.g >> 2) << 5) | (ac.b >> 3));
    sniprintf(d->title, sizeof(d->title), "%s", title);
    for(uint8_t i = 0; i < CE_ROWS; i++)
    {
        bool ed = ceEdit && (i == ceRow);
        ceValue(i, v, sizeof(v));
        sniprintf(d->tag[i], sizeof(d->tag[i]), "%s", ceLabel[i]);
        d->tagColor[i] = ed ? 0xFDA0 : 0x94B2;
        if(ed) sniprintf(d->row[i], sizeof(d->row[i]), "< %.20s >", v);
        else   sniprintf(d->row[i], sizeof(d->row[i]), "%.25s", v);
    }
    d->nrows  = CE_ROWS;
    d->selRow = ceRow;
    sniprintf(d->hintL, sizeof(d->hintL), "%s", hint);
    sniprintf(d->hintR, sizeof(d->hintR), "%u/%u", (unsigned) (ceRow + 1), (unsigned) CE_ROWS);
    rm08_fbMode = 4;
#else
    (void) hint;                    /* the small screen has its own, shorter */
    _ui_drawStatusBar(title, false);
    for(uint8_t i = 0; i < CE_ROWS; i++)
    {
        int16_t y   = (int16_t) (26 + i * 9);         /* ten rows above the hint */
        bool    sel = (i == ceRow);
        color_t fg  = th_text;
        if(sel)
        {
            point_t r = {0, (int16_t) (y - 8)};
            gfx_drawRect(r, SCREEN_W, 9, ceEdit ? yellow_fab413 : color_white, true);
            fg = color_black;
        }
        ceValue(i, v, sizeof(v));
        th_textL(3, y, FONT_SIZE_6PT, sel ? fg : th_dim, ceLabel[i]);
        th_textR((int16_t) (SCREEN_W - 3), y, FONT_SIZE_6PT, fg, v);
    }
    th_hint(ceQuit ? "Non enreg: EXIT=quitter" : (ceEdit ? "haut/bas 0-9 MENU ok" : "MENU changer"), "EXIT");
#endif
}
#endif

void _ui_drawMenuChannel(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "Channel" on top bar
    _ui_drawStatusBar(currentLanguage->channels, false);
#if defined(PLATFORM_RM08)
    /* drawn full screen at the panel resolution, the RD-55 list is not shown */
    chOrdFollow(ui_state);
    menuChannelNative(ui_state->menu_selected);
#elif defined(PLATFORM_RD55)
    {
        /* the count is known: no reading of every channel to get it */
        uint16_t count = (uint16_t) (cps_rd55_channelCount() + 1);
        if(count > 255) count = 255;
        uint8_t sel = ui_state->menu_selected;
        if(sel >= count) sel = (uint8_t) (count - 1);
        menuFrame(sel, (uint8_t) count, _ui_getChannelName, false);
        menuChannelInfo(sel);
    }
#else
    // Print channel entries
    _ui_drawMenuList(ui_state->menu_selected, _ui_getChannelName);
#endif
}

#ifdef PLATFORM_RM08
#include "drivers/BT/bt_RM08.h"
/* RM-08: this screen is the list of the Bluetooth headsets (no DMR contacts
 * on this radio). Known ones first, then the ones the search finds. */
uint8_t ui_btListDel = 0xFF;            /* entry whose deletion waits for its second key */
#endif

void _ui_drawMenuContacts(ui_state_t* ui_state)
{
    gfx_clearScreen();
#ifdef PLATFORM_RM08
    {
        /* the search: said while it runs and when it has ended (user,
         * 2026-12-18) */
        uint8_t ss = rm08bt_scanState();
        _ui_drawStatusBar((ss == 1) ? "Searching..." : ((ss == 2) ? "Search done" : "BT devices"), false);
        uint8_t n = rm08bt_listCount();
        if(n == 0)
        {
            point_t p = {4, MENU_ROW_Y(2) + 12};
            gfx_print(p, FONT_SIZE_8PT, TEXT_ALIGN_LEFT, color_white, "%s",
                      (ss == 1) ? "searching..." : ((ss == 2) ? "none found" : "no device"));
            return;
        }
        uint8_t sel = ui_state->menu_selected;
        if(sel >= n) sel = (uint8_t) (n - 1);
        /* one full line per headset (user, 2026-12-18: not the two column
         * list): five lines, the selected one inverted, its state on the
         * right; the keys and the position on the last row */
        enum { ROWS = 5, ROW_H = 18, ROW_Y0 = 18 };
        static uint8_t top = 0;
        if(sel < top) top = sel;
        if(sel >= top + ROWS) top = (uint8_t) (sel - ROWS + 1);
        if(top + ROWS > n) top = (n > ROWS) ? (uint8_t) (n - ROWS) : 0;
        uint8_t selFl = 0;
        for(uint8_t r = 0; (r < ROWS) && (top + r < n); r++)
        {
            uint8_t     i  = (uint8_t) (top + r);
            const char *name;
            uint8_t     fl = 0;
            if(!rm08bt_listGet(i, &name, &fl)) break;
            bool    on = (i == sel);
            int16_t y  = (int16_t) (ROW_Y0 + r * ROW_H);
            if(on)
            {
                selFl = fl;
                point_t rp = {0, y};
                gfx_drawRect(rp, SCREEN_W, ROW_H - 1, color_white, true);
            }
            color_t c = on ? color_black : ((fl & RM08BT_L_KNOWN) ? color_white : color_grey);
            const char *st = (on && (ui_btListDel == i)) ? "delete?" :
                             ((fl & RM08BT_L_LINK) ? "linked" : ((fl & RM08BT_L_KNOWN) ? "known" : "new"));
            uint16_t sw = gfx_getTextWidth(FONT_SIZE_6PT, st);
            point_t sp = {(int16_t) (SCREEN_W - 3 - sw), (int16_t) (y + 12)};
            gfx_print(sp, FONT_SIZE_6PT, TEXT_ALIGN_LEFT,
                      (on && (ui_btListDel == i)) ? color_black : c, "%s", st);
            /* the name, cut to what is left of the line */
            char nm[18];
            sniprintf(nm, sizeof(nm), "%s", name);
            fontSize_t f = FONT_SIZE_8PT;
            uint16_t room = (uint16_t) (SCREEN_W - 3 - sw - 8);
            if(gfx_getTextWidth(f, nm) > room) f = FONT_SIZE_6PT;
            for(size_t k = strlen(nm); (k > 1) && (gfx_getTextWidth(f, nm) > room); k--) nm[k - 1] = '\0';
            point_t np = {3, (int16_t) (y + 13)};
            gfx_print(np, f, TEXT_ALIGN_LEFT, c, "%s", nm);
        }
        {
            /* the keys by their names on the radio (user, 2026-12-18:
             * "BAND: del"); the position goes when the line would not hold
             * both, and the short wording when the keys alone do not fit */
            char b[32], pos[8];
            sniprintf(pos, sizeof(pos), "%u/%u", (unsigned) (sel + 1), (unsigned) n);
            uint16_t pw = gfx_getTextWidth(FONT_SIZE_6PT, pos);
            sniprintf(b, sizeof(b), "%s%s", (selFl & RM08BT_L_LINK) ? "MENU: unlink" : "MENU: link",
                      (selFl & RM08BT_L_KNOWN) ? "  BAND: del" : "");
            uint16_t w = gfx_getTextWidth(FONT_SIZE_6PT, b);
            if(w > SCREEN_W - 6)
            {
                sniprintf(b, sizeof(b), "%s%s", (selFl & RM08BT_L_LINK) ? "MENU: off" : "MENU: on",
                          (selFl & RM08BT_L_KNOWN) ? " BAND: del" : "");
                w = gfx_getTextWidth(FONT_SIZE_6PT, b);
            }
            if(w + pw + 12 <= SCREEN_W)
            {
                point_t cp = {3, (int16_t) (SCREEN_H - 3)};
                gfx_print(cp, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, color_grey, "%s", pos);
            }
            int16_t hx = (int16_t) (SCREEN_W - 3 - w);
            if(hx < 3) hx = 3;
            point_t hp = {hx, (int16_t) (SCREEN_H - 3)};
            gfx_print(hp, FONT_SIZE_6PT, TEXT_ALIGN_LEFT, color_grey, "%s", b);
        }
        return;
    }
#endif
    // Print "Contacts" on top bar
    _ui_drawStatusBar(currentLanguage->contacts, false);
    // Print contact entries
    _ui_drawMenuList(ui_state->menu_selected, _ui_getContactName);
}

#ifdef CONFIG_GPS
void _ui_drawMenuGPS()
{
    char *fix_buf, *type_buf;
    gfx_clearScreen();
    // Print "GPS" on top bar
    _ui_drawStatusBar(currentLanguage->gps, false);
    point_t fix_pos = {layout.line2_pos.x, SCREEN_H * 2 / 5};
    // Print GPS status, if no fix, hide details
    if(!last_state.gpsDetected)
        gfx_print(fix_pos, layout.line3_large_font, TEXT_ALIGN_CENTER,
                  color_white, currentLanguage->noGps);
    else if(!last_state.settings.gps_enabled)
        gfx_print(fix_pos, layout.line3_large_font, TEXT_ALIGN_CENTER,
                  color_white, currentLanguage->gpsOff);
    else if (last_state.gps_data.fix_quality == FIX_QUALITY_NO_FIX)
        gfx_print(fix_pos, layout.line3_large_font, TEXT_ALIGN_CENTER,
                  color_white, currentLanguage->noFix);
    else if (last_state.gps_data.fix_quality == FIX_QUALITY_ESTIMATED)
        gfx_print(fix_pos, layout.line3_large_font, TEXT_ALIGN_CENTER,
                  color_white, currentLanguage->fixLost);
    else
    {
        switch(last_state.gps_data.fix_quality)
        {
            case FIX_QUALITY_GPS:
                fix_buf = "GPS";
                break;
            case FIX_QUALITY_DGPS:
                fix_buf = "DGPS";
                break;
            case FIX_QUALITY_PPS:
                fix_buf = "PPS";
                break;
            case FIX_QUALITY_RTK:
            case FIX_QUALITY_RTK_FLOAT:
                fix_buf = "RTK";
                break;
            default:
                fix_buf = (char*)currentLanguage->error;
                break;
        }

        switch(last_state.gps_data.fix_type)
        {
            case FIX_TYPE_NOT_AVAIL:
                type_buf = "";
                break;
            case FIX_TYPE_2D:
                type_buf = "2D";
                break;
            case FIX_TYPE_3D:
                type_buf = "3D";
                break;
            default:
                type_buf = (char*)currentLanguage->error;
                break;
        }
        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_LEFT,
                  color_white, fix_buf);

        // Convert from signed longitude, to unsigned + direction
        int32_t latitude     = abs(last_state.gps_data.latitude);
        uint8_t latitude_int = latitude / 1000000;
        int32_t latitude_dec = latitude % 1000000;
        char *direction_lat  = (last_state.gps_data.latitude < 0) ? "S     " : "N     ";

        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_CENTER,
                  color_white, direction_lat);
        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_RIGHT,
                  color_white, "%d.%.6d", latitude_int, latitude_dec);
        gfx_print(layout.line2_pos, layout.top_font, TEXT_ALIGN_LEFT,
                  color_white, type_buf);

        // Convert from signed longitude, to unsigned + direction
        int32_t longitude     = abs(last_state.gps_data.longitude);
        uint8_t longitude_int = longitude / 1000000;
        int32_t longitude_dec = longitude % 1000000;
        char *direction_lon   = (last_state.gps_data.longitude < 0) ? "W     " : "E     ";

        gfx_print(layout.line2_pos, layout.top_font, TEXT_ALIGN_CENTER,
                  color_white, direction_lon);
        gfx_print(layout.line2_pos, layout.top_font, TEXT_ALIGN_RIGHT,
                  color_white, "%d.%.6d", longitude_int, longitude_dec);
        gfx_print(layout.bottom_pos, layout.bottom_font, TEXT_ALIGN_CENTER,
                  color_white, "S %dkm/h  A %dm",
                  last_state.gps_data.speed,
                  last_state.gps_data.altitude);
    }
    // Draw compass
    point_t compass_pos = {layout.horizontal_pad * 2, SCREEN_H / 2};
    gfx_drawGPScompass(compass_pos,
                       SCREEN_W / 9 + 2,
                       last_state.gps_data.tmg_true,
                       last_state.gps_data.fix_quality != 0 &&
                       last_state.gps_data.fix_quality != 6);
    // Draw satellites bar graph
    point_t bar_pos = {layout.line3_large_pos.x + SCREEN_W * 1 / 3, SCREEN_H / 2};
    gfx_drawGPSgraph(bar_pos,
                     (SCREEN_W * 2 / 3) - layout.horizontal_pad,
                     SCREEN_H / 3,
                     last_state.gps_data.satellites,
                     last_state.gps_data.active_sats);
}
#endif

void _ui_drawMenuSettings(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "Settings" on top bar
    _ui_drawStatusBar(currentLanguage->settings, false);
    // Print menu entries
    _ui_drawMenuList(ui_state->menu_selected, _ui_getSettingsEntryName);
}

void _ui_drawMenuBackupRestore(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "Backup & Restore" on top bar
    _ui_drawStatusBar(currentLanguage->backupAndRestore, false);
    // Print menu entries
    _ui_drawMenuList(ui_state->menu_selected, _ui_getBackupRestoreEntryName);
}

void _ui_drawMenuBackup(ui_state_t* ui_state)
{
    (void) ui_state;

    gfx_clearScreen();
    // Print "Flash Backup" on top bar
    _ui_drawStatusBar(currentLanguage->flashBackup, false);
    // Print backup message
    point_t line = layout.line2_pos;
    gfx_print(line, FONT_SIZE_8PT, TEXT_ALIGN_CENTER,
              color_white, currentLanguage->connectToRTXTool);
    line.y += 18;
    gfx_print(line, FONT_SIZE_8PT, TEXT_ALIGN_CENTER,
              color_white, currentLanguage->toBackupFlashAnd);
    line.y += 18;
    gfx_print(line, FONT_SIZE_8PT, TEXT_ALIGN_CENTER,
              color_white, currentLanguage->pressPTTToStart);

   if (!platform_getPttStatus())
        return;

    state.devStatus     = DATATRANSFER;
    state.backup_eflash = true;
}

void _ui_drawMenuRestore(ui_state_t* ui_state)
{
    (void) ui_state;

    gfx_clearScreen();
    // Print "Flash Restore" on top bar
    _ui_drawStatusBar(currentLanguage->flashRestore, false);
    // Print backup message
    point_t line = layout.line2_pos;
    gfx_print(line, FONT_SIZE_8PT, TEXT_ALIGN_CENTER,
              color_white, currentLanguage->connectToRTXTool);
    line.y += 18;
    gfx_print(line, FONT_SIZE_8PT, TEXT_ALIGN_CENTER,
              color_white, currentLanguage->toRestoreFlashAnd);
    line.y += 18;
    gfx_print(line, FONT_SIZE_8PT, TEXT_ALIGN_CENTER,
              color_white, currentLanguage->pressPTTToStart);

    if (!platform_getPttStatus())
        return;

    state.devStatus      = DATATRANSFER;
    state.restore_eflash = true;
}

void _ui_drawMenuInfo(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "Info" on top bar
    _ui_drawStatusBar(currentLanguage->info, false);
    // Print menu entries
    _ui_drawMenuListValue(ui_state, ui_state->menu_selected, _ui_getInfoEntryName,
                           _ui_getInfoValueName);
}

void _ui_drawMenuAbout(ui_state_t* ui_state)
{
    (void) ui_state;
    ui_drawAbout();     /* MULTIRX, logo, version (ui.c) */
}

void _ui_drawSettingsDisplay(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "Display" on top bar
    _ui_drawStatusBar(currentLanguage->display, false);
    // Print display settings entries
    _ui_drawMenuListValue(ui_state, ui_state->menu_selected, _ui_getDisplayEntryName,
                           _ui_getDisplayValueName);
}

#ifdef CONFIG_GPS
void _ui_drawSettingsGPS(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "GPS Settings" on top bar
    _ui_drawStatusBar(currentLanguage->gpsSettings, false);
    // Print display settings entries
    _ui_drawMenuListValue(ui_state, ui_state->menu_selected,
                          _ui_getSettingsGPSEntryName,
                          _ui_getSettingsGPSValueName);
}
#endif

#ifdef CONFIG_RTC
void _ui_drawSettingsTimeDate()
{
    gfx_clearScreen();
    datetime_t local_time = utcToLocalTime(last_state.time,
                                           last_state.settings.utc_timezone);
    // Print "Time&Date" on top bar
    _ui_drawStatusBar(currentLanguage->timeAndDate, false);
    // Print current time and date
    gfx_print(layout.line2_pos, layout.input_font, TEXT_ALIGN_CENTER,
              color_white, "%02d/%02d/%02d",
              local_time.date, local_time.month, local_time.year);
    gfx_print(layout.line3_large_pos, layout.input_font, TEXT_ALIGN_CENTER,
              color_white, "%02d:%02d:%02d",
              local_time.hour, local_time.minute, local_time.second);
}

void _ui_drawSettingsTimeDateSet(ui_state_t* ui_state)
{
    (void) last_state;

    gfx_clearScreen();
    // Print "Time&Date" on top bar
    _ui_drawStatusBar(currentLanguage->timeAndDate, false);
    if(ui_state->input_position <= 0)
    {
        strcpy(ui_state->new_date_buf, "__/__/__");
        strcpy(ui_state->new_time_buf, "__:__:00");
    }
    else
    {
        char input_char = ui_state->input_number + '0';
        // Insert date digit
        if(ui_state->input_position <= 6)
        {
            uint8_t pos = ui_state->input_position -1;
            // Skip "/"
            if(ui_state->input_position > 2) pos += 1;
            if(ui_state->input_position > 4) pos += 1;
            ui_state->new_date_buf[pos] = input_char;
        }
        // Insert time digit
        else
        {
            uint8_t pos = ui_state->input_position -7;
            // Skip ":"
            if(ui_state->input_position > 8) pos += 1;
            ui_state->new_time_buf[pos] = input_char;
        }
    }
    gfx_print(layout.line2_pos, layout.input_font, TEXT_ALIGN_CENTER,
              color_white, ui_state->new_date_buf);
    gfx_print(layout.line3_large_pos, layout.input_font, TEXT_ALIGN_CENTER,
              color_white, ui_state->new_time_buf);
}
#endif

#ifdef CONFIG_M17
void _ui_drawSettingsM17(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "M17 Settings" on top bar
    _ui_drawStatusBar(currentLanguage->m17settings, false);
    if((ui_state->edit_mode) && (ui_state->menu_selected == M17_CALLSIGN))
    {
        uint16_t rect_width = SCREEN_W - (layout.horizontal_pad * 2);
        uint16_t rect_height = (SCREEN_H - (layout.top_h + layout.bottom_h))/2;
        point_t rect_origin = {(SCREEN_W - rect_width) / 2,
                               (SCREEN_H - rect_height) / 2};

        gfx_printLine(1, 4, layout.top_h, SCREEN_H - layout.bottom_h,
                    layout.horizontal_pad, layout.menu_font,
                    TEXT_ALIGN_LEFT, color_white, currentLanguage->callsign);
        gfx_drawRect(rect_origin, rect_width, rect_height, color_white, false);
        // Print M17 callsign being typed
        gfx_printLine(1, 1, layout.top_h, SCREEN_H - layout.bottom_h,
                      layout.horizontal_pad, layout.input_font,
                      TEXT_ALIGN_CENTER, color_white, ui_state->new_callsign);
    }
    else
    if((ui_state->edit_meta_text) && (ui_state->menu_selected == M17_METATEXT))
    {
        const uint8_t BOX_PAD = 2;
        uint16_t rect_width = SCREEN_W - (layout.horizontal_pad * 2);
        uint16_t rect_height = (SCREEN_H - (layout.top_h + layout.bottom_h))/2;
        point_t rect_origin = {(SCREEN_W - rect_width) / 2,
            (SCREEN_H - rect_height) / 2};

        gfx_printLine(1, 4, layout.top_h, SCREEN_H - layout.bottom_h,
                    layout.horizontal_pad, layout.menu_font,
                    TEXT_ALIGN_LEFT, color_white, currentLanguage->metaText);
        gfx_drawRect(rect_origin, rect_width, rect_height, color_white, false);

        // Print the M17 meta text being typed inside the box, shifted up so
        // that the character being edited stays visible once the text grows
        // past the bottom of the box. Left alignment is required: the scroll
        // offset is computed from the same wrap decisions gfx_measureText()
        // makes, and those only match the rendered layout for left-aligned
        // text.
        uint8_t font_h    = gfx_getFontHeight(layout.message_font);
        int16_t text_x    = rect_origin.x + BOX_PAD;
        uint16_t max_x    = rect_origin.x + rect_width - BOX_PAD;
        int16_t clip_top  = rect_origin.y + 1;
        int16_t clip_bot  = rect_origin.y + rect_height - 1;
        int16_t scroll    = gfx_scrollOffsetForCursor(layout.message_font,
                                ui_state->new_meta_text,
                                ui_state->input_position, text_x, max_x,
                                clip_bot - clip_top);
        point_t text_start = {text_x, clip_top + font_h - scroll};

        gfx_printBufferClipped(text_start, layout.message_font, TEXT_ALIGN_LEFT,
                               color_white, ui_state->new_meta_text, max_x,
                               clip_top, clip_bot);
    }
    else
    {
        _ui_drawMenuListValue(ui_state, ui_state->menu_selected, _ui_getM17EntryName,
                              _ui_getM17ValueName);
    }
}
#endif

void _ui_drawSettingsSarsat(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "SARSAT" on top bar
    _ui_drawStatusBar("SARSAT", false);
    // Print SARSAT settings entries
    _ui_drawMenuListValue(ui_state, ui_state->menu_selected,
                          _ui_getSettingsSarsatEntryName,
                          _ui_getSettingsSarsatValueName);
}

void _ui_drawSettingsAfGain(ui_state_t* ui_state)
{
    gfx_clearScreen();
    _ui_drawStatusBar("AF gain", false);
    _ui_drawMenuListValue(ui_state, ui_state->menu_selected,
                          _ui_getSettingsAfGainEntryName,
                          _ui_getSettingsAfGainValueName);
}

void _ui_drawSettingsFM(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "FM Settings" on top bar
    _ui_drawStatusBar(currentLanguage->fm, false);
    // Print FM settings entries
    _ui_drawMenuListValue(ui_state, ui_state->menu_selected, _ui_getFMEntryName,
                          _ui_getFMValueName);
}

void _ui_drawSettingsAccessibility(ui_state_t* ui_state)
{
    gfx_clearScreen();
    // Print "Accessibility" on top bar
    _ui_drawStatusBar(currentLanguage->accessibility, false);
    // Print accessibility settings entries
    _ui_drawMenuListValue(ui_state, ui_state->menu_selected, _ui_getAccessibilityEntryName,
                           _ui_getAccessibilityValueName);
}

void _ui_drawSettingsReset2Defaults(ui_state_t* ui_state)
{
    (void) ui_state;

    static int drawcnt = 0;
    static long long lastDraw = 0;

    gfx_clearScreen();
    _ui_drawStatusBar(currentLanguage->resetToDefaults, false);

    // Make text flash yellow once every 1s
    color_t textcolor = drawcnt % 2 == 0 ? color_white : yellow_fab413;
    gfx_printLine(1, 4, layout.top_h, SCREEN_H - layout.bottom_h,
                  layout.horizontal_pad, layout.top_font,
                  TEXT_ALIGN_CENTER, textcolor, currentLanguage->toReset);
    gfx_printLine(2, 4, layout.top_h, SCREEN_H - layout.bottom_h,
                  layout.horizontal_pad, layout.top_font,
                  TEXT_ALIGN_CENTER, textcolor, currentLanguage->pressEnterTwice);

    if((getTick() - lastDraw) > 1000)
    {
        drawcnt++;
        lastDraw = getTick();
    }

    drawcnt++;
}

void _ui_drawSettingsRadio(ui_state_t* ui_state)
{
    gfx_clearScreen();

    // Print "Radio Settings" on top bar
    _ui_drawStatusBar(currentLanguage->radioSettings, false);

    // Handle the special case where a frequency is being input
    if ((ui_state->menu_selected == R_OFFSET) && (ui_state->edit_mode))
    {
        char buf[17] = { 0 };
        uint16_t rect_width = SCREEN_W - (layout.horizontal_pad * 2);
        uint16_t rect_height = (SCREEN_H - (layout.top_h + layout.bottom_h))/2;
        point_t rect_origin = {(SCREEN_W - rect_width) / 2,
                               (SCREEN_H - rect_height) / 2};

        gfx_drawRect(rect_origin, rect_width, rect_height, color_white, false);

        // Print frequency with the most sensible unit
        char     prefix = ' ';
        uint32_t div    = 1;
        if(ui_state->new_offset >= 1000000)
        {
            prefix = 'M';
            div    = 1000000;
        }
        else if(ui_state->new_offset >= 1000)
        {
            prefix = 'k';
            div    = 1000;
        }

        // NOTE: casts are there only to squelch -Wformat warnings on the
        // sniprintf.
        sniprintf(buf, sizeof(buf), "%u.%u", (unsigned int)(ui_state->new_offset / div),
                                            (unsigned int)(ui_state->new_offset % div));
        stripTrailingZeroes(buf);

        gfx_printLine(1, 1, layout.top_h, SCREEN_H - layout.bottom_h,
                      layout.horizontal_pad, layout.input_font,
                      TEXT_ALIGN_CENTER, color_white, "%s%cHz", buf, prefix);
    }
    else
    {
        // Print radio settings entries
        _ui_drawMenuListValue(ui_state, ui_state->menu_selected, _ui_getRadioEntryName,
                               _ui_getRadioValueName);
    }
}

void _ui_drawMacroTop()
{
    _ui_drawStatusBar(currentLanguage->macroMenu, false);
    if (macro_latched)
    {
        gfx_drawSymbol(layout.top_pos, layout.top_symbol_size, TEXT_ALIGN_LEFT,
                       color_white, SYMBOL_ALPHA_M_BOX_OUTLINE);
    }
    if(last_state.settings.gps_enabled)
    {
        if(last_state.gps_data.fix_quality > 0)
        {
            gfx_drawSymbol(layout.top_pos, layout.top_symbol_size, TEXT_ALIGN_RIGHT,
                           color_white, SYMBOL_CROSSHAIRS_GPS);
        }
        else
        {
            gfx_drawSymbol(layout.top_pos, layout.top_symbol_size, TEXT_ALIGN_RIGHT,
                           color_white, SYMBOL_CROSSHAIRS);
        }
    }
}

bool _ui_drawMacroMenu(ui_state_t* ui_state)
{
    // Header
    _ui_drawMacroTop();
    // First row
    if (last_state.channel.mode == OPMODE_FM)
    {
/*
 * If we have a keyboard installed draw all numbers, otherwise draw only the
 * currently selected number.
 */
#if defined(CONFIG_UI_NO_KEYBOARD)
        if (ui_state->macro_menu_selected == 0)
#endif  // CONFIG_UI_NO_KEYBOARD
            gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_LEFT,
                      yellow_fab413, "1");
        if (last_state.channel.mode == OPMODE_FM)
        {
            char encdec_str[9]  = {0};
            sniprintf(encdec_str, 9, "  %s",
                    _ui_getToneEnabledString(last_state.channel.fm.txToneEn,
                                             last_state.channel.fm.rxToneEn,
                                             true));

            gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_LEFT,
                      color_white, encdec_str);
            uint16_t tone = ctcss_tone[last_state.channel.fm.txTone];
            gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_LEFT,
                      color_white, "       %d.%d", (tone / 10), (tone % 10));
#if defined(CONFIG_UI_NO_KEYBOARD)
        if (ui_state->macro_menu_selected == 1)
#endif // CONFIG_UI_NO_KEYBOARD
        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_CENTER,
                  yellow_fab413, "2");
        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_CENTER,
                  color_white,   "       T-");
    }
#ifdef CONFIG_M17
    else if (last_state.channel.mode == OPMODE_M17)
    {
        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_LEFT,
                  yellow_fab413, "1");
        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_LEFT,
                  color_white, "          ");
        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_CENTER,
                  yellow_fab413, "2");
    }
#endif
#if defined(CONFIG_UI_NO_KEYBOARD)
        if (ui_state->macro_menu_selected == 2)
#endif  // CONFIG_UI_NO_KEYBOARD
            gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_RIGHT,
                      yellow_fab413, "3        ");
        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_RIGHT,
                  color_white, " T+");
    }
#ifdef CONFIG_M17
    else if (last_state.channel.mode == OPMODE_M17)
    {
        char encdec_str[9] = "        ";
        gfx_print(layout.line1_pos, layout.top_font, TEXT_ALIGN_CENTER,
                  color_white, encdec_str);
    }
#endif

    // Second row
    // Calculate symmetric second row position, line2_pos is asymmetric like main screen
    point_t pos_2 = {layout.line1_pos.x, layout.line1_pos.y +
                    (layout.line3_large_pos.y - layout.line1_pos.y)/2};

#if defined(CONFIG_UI_NO_KEYBOARD)
        if (ui_state->macro_menu_selected == 3)
#endif // CONFIG_UI_NO_KEYBOARD
    gfx_print(pos_2, layout.top_font, TEXT_ALIGN_LEFT,
              yellow_fab413, "4");

    if (last_state.channel.mode == OPMODE_FM)
    {
        char bw_str[12] = { 0 };
        switch (last_state.channel.bandwidth)
        {
            case BW_12_5:
                sniprintf(bw_str, 12, "  BW12.5");
                break;
            case BW_25:
                sniprintf(bw_str, 12, "  BW   25");
                break;
        }

        gfx_print(pos_2, layout.top_font, TEXT_ALIGN_LEFT,
                  color_white, bw_str);
    }
#ifdef CONFIG_M17
    else if (last_state.channel.mode == OPMODE_M17)
    {
        gfx_print(pos_2, layout.top_font, TEXT_ALIGN_LEFT,
                  color_white, "       ");

    }
#endif

#if defined(CONFIG_UI_NO_KEYBOARD)
        if (ui_state->macro_menu_selected == 4)
#endif // CONFIG_UI_NO_KEYBOARD
    gfx_print(pos_2, layout.top_font, TEXT_ALIGN_CENTER,
              yellow_fab413, "5");

    char mode_str[12] = "";
    switch(last_state.channel.mode)
    {
        case OPMODE_FM:
            gfx_print(pos_2, layout.top_font, TEXT_ALIGN_CENTER, color_white, "         FM");
            break;
        case OPMODE_DMR:
            gfx_print(pos_2, layout.top_font, TEXT_ALIGN_CENTER, color_white, "          DMR");
            break;
        case OPMODE_DECODER:
            gfx_print(pos_2, layout.top_font, TEXT_ALIGN_CENTER, color_white, "            SARSAT");
            break;
#ifdef CONFIG_M17
        case OPMODE_M17:
            gfx_print(pos_2, layout.top_font, TEXT_ALIGN_CENTER, color_white, "          M17");
            break;
#endif
    }

    gfx_print(pos_2, layout.top_font, TEXT_ALIGN_CENTER,
              color_white, mode_str);

#if defined(CONFIG_UI_NO_KEYBOARD)
        if (ui_state->macro_menu_selected == 5)
#endif // CONFIG_UI_NO_KEYBOARD
    gfx_print(pos_2, layout.top_font, TEXT_ALIGN_RIGHT,
              yellow_fab413, "6        ");

    // Compute x.y format for TX power avoiding to pull in floating point math.
    // Remember that power is expressed in mW!
    unsigned int power_int = (last_state.channel.power / 1000);
    unsigned int power_dec = (last_state.channel.power % 1000) / 100;

    if (power_dec == 0)
    {
        // Print power output as an integer without a decimal (i.e "5W")
        gfx_print(pos_2, layout.top_font, TEXT_ALIGN_RIGHT,
                  color_white, "%dW", power_int);
    }
    else
    {
        // Smaller font to fit larger strings on screen (i.e "2.5W")
        gfx_print(pos_2, layout.top_font - 1, TEXT_ALIGN_RIGHT,
                  color_white, "%d.%dW", power_int, power_dec);
    }

    // Third row
#if defined(CONFIG_UI_NO_KEYBOARD)
        if (ui_state->macro_menu_selected == 6)
#endif // CONFIG_UI_NO_KEYBOARD
    gfx_print(layout.line3_large_pos, layout.top_font, TEXT_ALIGN_LEFT,
              yellow_fab413, "7");
#ifdef CONFIG_SCREEN_BRIGHTNESS
    gfx_print(layout.line3_large_pos, layout.top_font, TEXT_ALIGN_LEFT,
              color_white, "  B-");
    gfx_print(layout.line3_large_pos, layout.top_font, TEXT_ALIGN_LEFT,
              color_white, "       %5d",
              state.settings.brightness);
#endif

#if defined(CONFIG_UI_NO_KEYBOARD)
        if (ui_state->macro_menu_selected == 7)
#endif // CONFIG_UI_NO_KEYBOARD
    gfx_print(layout.line3_large_pos, layout.top_font, TEXT_ALIGN_CENTER,
              yellow_fab413, "8");
#ifdef CONFIG_SCREEN_BRIGHTNESS
    gfx_print(layout.line3_large_pos, layout.top_font, TEXT_ALIGN_CENTER,
              color_white, "        B+");
#endif

#if defined(CONFIG_UI_NO_KEYBOARD)
        if (ui_state->macro_menu_selected == 8)
#endif // CONFIG_UI_NO_KEYBOARD
    gfx_print(layout.line3_large_pos, layout.top_font, TEXT_ALIGN_RIGHT,
              yellow_fab413, "9        ");
    if( ui_state->input_locked == true )
        gfx_print(layout.line3_large_pos, layout.top_font, TEXT_ALIGN_RIGHT,
                  color_white, "Unlk");
    else
        gfx_print(layout.line3_large_pos, layout.top_font, TEXT_ALIGN_RIGHT,
                    color_white, "Lck");

    // Draw S-meter bar
    _ui_drawMainBottom();
    return true;
}
