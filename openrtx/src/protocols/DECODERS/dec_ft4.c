/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * dec_ft4.c -- FT4 decoder of the RM-08 HF receiver: dec_ft8.c compiled
 * with the FT4 geometry (slots of 7.5 s, 4 tones, see its head). Its
 * messages, clock and waterfall row go through dec_ft8_ui.c as FT8's do.
 */
#define FTX_FT4 1
#include "dec_ft8.c"
