/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dcs.c -- see dcs.h. Table and Golay computation from the UV-K5 firmware
 * (Copyright 2023 Dual Tachyon, Apache-2.0, as kept in F4HWN v6).
 */
#include <stdio.h>
#include "core/dcs.h"

/* Sorted DCS codes: bit 8 is clear for indices 0..63, set for 64..103. */
static const uint8_t dcsLow[DCS_CODE_COUNT] =
{
    0x13, 0x15, 0x16, 0x19, 0x1A, 0x1E, 0x23, 0x27,
    0x29, 0x2B, 0x2C, 0x35, 0x39, 0x3A, 0x3B, 0x3C,
    0x4C, 0x4D, 0x4E, 0x52, 0x55, 0x59, 0x5A, 0x5C,
    0x63, 0x65, 0x6A, 0x6D, 0x6E, 0x72, 0x75, 0x7A,
    0x7C, 0x85, 0x8A, 0x93, 0x95, 0x96, 0xA3, 0xA4,
    0xA5, 0xA6, 0xA9, 0xAA, 0xAD, 0xB1, 0xB3, 0xB5,
    0xB6, 0xB9, 0xBC, 0xC6, 0xC9, 0xCD, 0xD5, 0xD9,
    0xDA, 0xE3, 0xE6, 0xE9, 0xEE, 0xF4, 0xF5, 0xF9,
    0x09, 0x0A, 0x0B, 0x13, 0x19, 0x1A, 0x25, 0x26,
    0x2A, 0x2C, 0x2D, 0x32, 0x34, 0x35, 0x36, 0x43,
    0x46, 0x4E, 0x53, 0x56, 0x5A, 0x66, 0x75, 0x86,
    0x8A, 0x94, 0x97, 0x99, 0x9A, 0xAC, 0xB2, 0xB4,
    0xC3, 0xCA, 0xD3, 0xD9, 0xDA, 0xDC, 0xE3, 0xEC,
};

uint16_t dcs_codeValue(uint8_t index)
{
    if(index >= DCS_CODE_COUNT) return 0;
    return dcsLow[index] | ((index >= 64u) ? 0x100u : 0u);
}

/* Golay(23,12): 12 data bits (0x800 | 9-bit code) + 11 parity bits << 12 */
static uint32_t golay(uint32_t word12)
{
    uint32_t w = word12;
    for(unsigned i = 0; i < 12; i++)
    {
        w <<= 1;
        if(w & 0x1000) w ^= 0x08EA;
    }
    return word12 | ((w & 0x0FFE) << 11);
}

uint32_t dcs_codeWord(uint8_t sel)
{
    if(!dcs_selValid(sel)) return 0;
    bool inverted = (sel > DCS_CODE_COUNT);
    uint8_t index = (uint8_t) ((inverted ? sel - DCS_CODE_COUNT : sel) - 1);
    uint32_t word = golay(dcs_codeValue(index) + 0x800u);
    if(inverted) word ^= 0x7FFFFFu;
    return word;
}

void dcs_selName(uint8_t sel, char *buf, size_t len)
{
    if(!dcs_selValid(sel))
    {
        snprintf(buf, len, "OFF");
        return;
    }
    bool inverted = (sel > DCS_CODE_COUNT);
    uint8_t index = (uint8_t) ((inverted ? sel - DCS_CODE_COUNT : sel) - 1);
    snprintf(buf, len, "D%03o%c", dcs_codeValue(index), inverted ? 'I' : 'N');
}

int dcs_findCode(uint16_t value)
{
    for(int i = 0; i < DCS_CODE_COUNT; i++)
        if(dcs_codeValue((uint8_t) i) == value) return i;
    return -1;
}
