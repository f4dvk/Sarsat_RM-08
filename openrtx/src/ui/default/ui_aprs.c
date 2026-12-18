/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ui_aprs.c -- see ui_aprs.h. Symbol tables: '/' primary, '\' alternate or
 * an overlay character (drawn like the alternate symbol).
 */
#include "ui/ui_aprs.h"
#include "core/graphics.h"
#include "ui/ui_aprs_icons.h"
#include "ui/ui_aprs_colors.h"
#include "ui/ui_font.h"
#include "protocols/DECODERS/aprs_parse.h"

enum cat { C_MOVE, C_FIXED, C_NET, C_WX, C_AIR, C_EMERG, C_MSG, C_OTHER };

static const color_t catColor[] =
{
    {  0, 229, 255, 255},   /* vehicles, people   */
    {  0, 255, 160, 255},   /* fixed stations     */
    {255,  60, 220, 255},   /* digis, igates      */
    {255, 184,   0, 255},   /* weather            */
    {150, 200, 255, 255},   /* aircraft, balloons */
    {255,  60,  80, 255},   /* emergency          */
    {255, 220,  80, 255},   /* messages           */
    {200, 220, 235, 255},   /* other              */
};

typedef struct { char code; uint8_t icon; uint8_t cat; } symMap_t;

static const symMap_t primary[] =
{
    {'>', AI_CAR, C_MOVE},   {'j', AI_CAR, C_MOVE},    {'P', AI_CAR, C_EMERG},
    {'k', AI_TRUCK, C_MOVE}, {'u', AI_TRUCK, C_MOVE},  {'f', AI_TRUCK, C_EMERG},
    {'v', AI_VAN, C_MOVE},   {'R', AI_VAN, C_MOVE},    {'U', AI_VAN, C_MOVE},
    {'<', AI_MOTO, C_MOVE},  {'b', AI_BIKE, C_MOVE},   {'[', AI_PERSON, C_MOVE},
    {'e', AI_PERSON, C_MOVE},{'=', AI_TRAIN, C_MOVE},
    {'Y', AI_BOAT, C_MOVE},  {'s', AI_BOAT, C_MOVE},   {'C', AI_BOAT, C_MOVE},
    {'^', AI_PLANE, C_AIR},  {'\'', AI_PLANE, C_AIR},  {'X', AI_HELI, C_AIR},
    {'O', AI_BALLOON, C_AIR},{'S', AI_SATELLITE, C_AIR},
    {'-', AI_HOUSE, C_FIXED},{'y', AI_HOUSE, C_FIXED}, {';', AI_TENT, C_FIXED},
    {'$', AI_HT, C_FIXED},
    {'h', AI_EMERGENCY, C_EMERG}, {'a', AI_EMERGENCY, C_EMERG},
    {'+', AI_EMERGENCY, C_EMERG}, {'!', AI_EMERGENCY, C_EMERG},
    {'_', AI_WEATHER, C_WX}, {'W', AI_WEATHER, C_WX},  {'@', AI_WEATHER, C_WX},
    {'#', AI_DIGI, C_NET},   {'r', AI_ANTENNA, C_NET}, {'`', AI_ANTENNA, C_NET},
    {'n', AI_ANTENNA, C_NET},{'&', AI_IGATE, C_NET},   {'I', AI_IGATE, C_NET},
    {'l', AI_IGATE, C_NET},
};

static const symMap_t alternate[] =
{
    {'#', AI_DIGI, C_NET},   {'&', AI_IGATE, C_NET},   {'r', AI_ANTENNA, C_NET},
    {'-', AI_HOUSE, C_FIXED},{';', AI_TENT, C_FIXED},
    {'>', AI_CAR, C_MOVE},   {'k', AI_TRUCK, C_MOVE},  {'u', AI_TRUCK, C_MOVE},
    {'v', AI_VAN, C_MOVE},   {'s', AI_BOAT, C_MOVE},
    {'^', AI_PLANE, C_AIR},  {'O', AI_BALLOON, C_AIR}, {'S', AI_SATELLITE, C_AIR},
    {'_', AI_WEATHER, C_WX}, {'a', AI_EMERGENCY, C_EMERG},
};

static void lookup(const declog_entry_t *e, uint8_t *icon, uint8_t *cat)
{
    *icon = AI_PIN;
    *cat  = C_OTHER;

    if(e->sub == APRS_KIND_MESSAGE)   { *icon = AI_MESSAGE; *cat = C_MSG; return; }
    if(e->symCode == 0)
    {
        if(e->sub == APRS_KIND_TELEMETRY) { *icon = AI_ANTENNA; *cat = C_NET; }
        return;
    }

    const symMap_t *t = (e->symTable == '/') ? primary : alternate;
    size_t n = (e->symTable == '/') ? sizeof(primary) / sizeof(primary[0])
                                    : sizeof(alternate) / sizeof(alternate[0]);
    for(size_t i = 0; i < n; i++)
    {
        if(t[i].code == e->symCode)
        {
            *icon = t[i].icon;
            *cat  = t[i].cat;
            return;
        }
    }
    if(e->sub == APRS_KIND_OBJECT) *icon = AI_FLAG;
}

/* Overlay character: a digit or capital in place of the symbol table */
static bool isOverlay(char t)
{
    return ((t >= '0') && (t <= '9')) || ((t >= 'A') && (t <= 'Z'));
}

/* Standard colour of the symbol (as aprs.fi draws it), the category colour
 * when the frame carries no symbol (messages, telemetry). */
static color_t symColor(const declog_entry_t *e, uint8_t cat)
{
    if((e->sub != APRS_KIND_MESSAGE) && (e->symCode >= '!') && (e->symCode <= '~'))
    {
        int t = (e->symTable == '/') ? 0 : 1;      /* '\\' and overlays: alternate */
        const uint8_t *rgb = aprs_sym_rgb[t][e->symCode - '!'];
        if((rgb[0] | rgb[1] | rgb[2]) != 0)
        {
            color_t c = {rgb[0], rgb[1], rgb[2], 255};
            return c;
        }
    }
    return catColor[cat];
}

void ui_aprsIcon(int16_t x, int16_t y, const declog_entry_t *e, color_t *col)
{
    uint8_t icon, cat;
    lookup(e, &icon, &cat);
    color_t c = symColor(e, cat);
    if(col != NULL) *col = c;

    /* overlaid digipeater / igate: the character inside a star / diamond,
     * like aprs.fi (S#, 1#, I#, I&, R&...) */
    bool ov = isOverlay(e->symTable);
    bool inside = false;
    if(ov && (icon == AI_DIGI))  { icon = AI_STAR_O;  inside = true; }
    if(ov && (icon == AI_IGATE)) { icon = AI_DIAMOND; inside = true; }

    /* halo: the icon at +-1 px, faint, then the icon itself */
    color_t h = {(uint8_t) (c.r / 3), (uint8_t) (c.g / 3), (uint8_t) (c.b / 3), 255};
    static const int8_t off[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
    for(int i = 0; i < 4; i++)
        aa_bitmap((int16_t) (x + off[i][0]), (int16_t) (y + off[i][1]), APRS_ICON_SIZE,
                  APRS_ICON_SIZE, aprs_icon_bits[icon], h, 170);
    aa_bitmap(x, y, APRS_ICON_SIZE, APRS_ICON_SIZE, aprs_icon_bits[icon], c, 255);

    if(!ov) return;
    char ch[2] = {e->symTable, 0};
    static const color_t white = {245, 250, 255, 255};
    static const color_t dark  = {  2,   6,  14, 255};
    if(inside)
    {
        int16_t cx = (int16_t) (x + APRS_ICON_SIZE / 2);
        aa_glow(AA_TINY, (int16_t) (cx - aa_width(AA_TINY, ch) / 2), (int16_t) (y + 14),
                white, dark, ch, 0);
    }
    else
    {
        /* badge at the bottom right: filled square in the category colour */
        point_t b = {(int16_t) (x + APRS_ICON_SIZE - 8), (int16_t) (y + APRS_ICON_SIZE - 9)};
        gfx_drawRect(b, 9, 10, c, true);
        aa_text(AA_TINY, (int16_t) (b.x + 5 - aa_width(AA_TINY, ch) / 2), (int16_t) (b.y + 8),
                dark, ch);
    }
}
