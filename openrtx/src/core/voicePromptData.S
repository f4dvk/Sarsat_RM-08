/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef VP_USE_FILESYSTEM
.section .note.GNU-stack,""
.section .rodata

.global _vpdata_start
.global _vpdata_end

_vpdata_start:
#ifndef PLATFORM_RD55
    .incbin "../voiceprompts.vpc"
#endif
/* RD-55: empty dictionary (_vpdata_start == _vpdata_end). The init sees no
 * data and keeps beeps only, which frees the 68 KB voice bank in flash while
 * every vp_announce* call site stays inert (user, 2026-11-21) */

.set _vpdata_end, .
#endif
