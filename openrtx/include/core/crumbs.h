/*
 * SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef CRUMBS_H
#define CRUMBS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Freeze diagnostics (2026-11-13: the radio froze in DMR, battery pull
 * needed). Each thread leaves its last step in an RTC backup register (kept
 * across a reset). A 10 Hz timer interrupt at the highest priority watches
 * the device thread: 5 s without it, the interrupted PC / LR / xPSR, the
 * pending and active interrupts and the HR_C6000 edge counters are written
 * there too and the MCU is reset. The independent watchdog (8 s) covers the
 * case where interrupts are off. At the next boot the record is shown and
 * the radio starts in FM.
 */

enum crumbWho
{
    CR_UI  = 0,     ///< UI thread
    CR_RTX = 1,     ///< rtx thread (rtx_task, opmode)
    CR_DEV = 2,     ///< device thread
    CR_DMR = 3,     ///< DMR engine (dmrrx_poll)
    CR_AUD = 4,     ///< DMR audio thread
    CR_N
};

/** Boot: read and clear the previous record and the reset cause. */
void crumbs_init(void);

/** Device thread start: arm the watchdogs. */
void crumbs_start(void);

/** Device thread loop: feed the watchdogs. */
void crumbs_feed(void);

/** Shutdown: stop the 10 Hz watch (the independent watchdog cannot be stopped). */
void crumbs_stop(void);

/** Last step of a thread. */
void crumb(uint8_t who, uint8_t step);

/** The previous run ended with a watchdog reset (record available). */
bool crumbs_wdtReset(void);

/**
 * Record of the previous run: [0] reason (1 timer watch, 2 independent
 * watchdog), [1..5] crumbs (step << 24 | tick), [6] PC, [7] LR, [8] xPSR,
 * [9] HR_C6000 timeslot edges, [10] system edges, [11] ICSR, [12] SCR,
 * [13..14] NVIC pending, [15..16] NVIC active, [17] tick, [18] NVIC pending
 * 64..95, [19] kernel pause nesting << 24 | missed tick << 16 | FPU frame
 * << 8 | stack pointer low byte, [20] RCC CSR.
 */
const uint32_t *crumbs_record(void);

#ifdef __cplusplus
}
#endif

#endif /* CRUMBS_H */
