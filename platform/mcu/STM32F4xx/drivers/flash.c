/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "stm32f4xx.h"
#include <stddef.h>
#include <string.h>
#include "flash.h"

/* FLASH_SR error flags: WRPERR, PGAERR, PGPERR, PGSERR (and RDERR) */
#define FLASH_SR_ERRORS 0x1F2u
/* Write-1-to-clear flags: EOP, OPERR and the errors above */
#define FLASH_SR_CLEAR  0x1F3u

/**
 * \internal
 * Utility function performing unlock of flash erase and write access.
 *
 * @true on success, false on failure.
 */
static inline bool unlock()
{
    // Flash already unlocked
    if((FLASH->CR & FLASH_CR_LOCK) == 0)
    {
        return true;
    }

    FLASH->KEYR = 0x45670123;
    FLASH->KEYR = 0xCDEF89AB;

    // Succesful unlock
    if((FLASH->CR & FLASH_CR_LOCK) == 0)
    {
        return true;
    }

    return false;
}

/**
 * \internal
 * The ART accelerator caches flash reads: after an erase or a program the
 * cached lines still hold the old content and a read-back (CRC check of the
 * settings, "is this block free" flags) sees stale data. Reset the caches,
 * as the ST HAL does after every erase.
 */
static void flushCaches()
{
    __DSB();

    if((FLASH->ACR & FLASH_ACR_DCEN) != 0)
    {
        FLASH->ACR &= ~FLASH_ACR_DCEN;
        FLASH->ACR |=  FLASH_ACR_DCRST;
        FLASH->ACR &= ~FLASH_ACR_DCRST;
        FLASH->ACR |=  FLASH_ACR_DCEN;
    }

    if((FLASH->ACR & FLASH_ACR_ICEN) != 0)
    {
        FLASH->ACR &= ~FLASH_ACR_ICEN;
        FLASH->ACR |=  FLASH_ACR_ICRST;
        FLASH->ACR &= ~FLASH_ACR_ICRST;
        FLASH->ACR |=  FLASH_ACR_ICEN;
    }

    __DSB();
    __ISB();
}

static uint32_t lastError = 0;

uint32_t flash_lastError()
{
    return lastError;
}

bool flash_eraseSector(const uint8_t secNum)
{
    if(secNum > 11) return false;
    if(unlock() == false) { lastError = 0xF0000001u; return false; }

    // Flash busy, wait until previous operation finishes
    while((FLASH->SR & FLASH_SR_BSY) != 0) ;

    // A sticky error flag from an earlier operation blocks the next one
    FLASH->SR = FLASH_SR_CLEAR;

    // x32 parallelism: the MCU runs at 3.3 V (2.7-3.6 V needed), the 128 KiB
    // erase takes ~1 s instead of ~2 s at x8, a second less of whole-CPU
    // stall (2026-11-14). Programming stays x8 (any address alignment).
    FLASH->CR &= ~FLASH_CR_PSIZE;
    FLASH->CR |= FLASH_CR_PSIZE_1;
    FLASH->CR |= FLASH_CR_SER;      // Sector erase
    FLASH->CR &= ~FLASH_CR_SNB;
    FLASH->CR |= (secNum << 3);     // Sector number
    FLASH->CR |= FLASH_CR_STRT;     // Start erase

    // Wait until erase ends
    while((FLASH->SR & FLASH_SR_BSY) != 0) ;

    FLASH->CR &= ~(FLASH_CR_SER | FLASH_CR_PSIZE);

    uint32_t err = FLASH->SR & FLASH_SR_ERRORS;
    FLASH->SR = FLASH_SR_CLEAR;
    flushCaches();

    if(err != 0)
    {
        lastError = err;
        return false;
    }

    return true;
}

bool flash_write(const uint32_t address, const void *data, const size_t len)
{
    if(unlock() == false) { lastError = 0xF0000001u; return false; }
    if((data == NULL) || (len == 0)) return false;

    // Flash busy, wait until previous operation finishes
    while((FLASH->SR & FLASH_SR_BSY) != 0) ;
    FLASH->SR = FLASH_SR_CLEAR;

    // Write data to memory, 8 bit at a time
    const uint8_t *buf = ((uint8_t *) data);
    uint8_t *mem       = ((uint8_t *) address);
    for(size_t i = 0; i < len; i++)
    {
        while((FLASH->SR & FLASH_SR_BSY) != 0) ;
        FLASH->CR = FLASH_CR_PG;        // PSIZE = x8

        *mem = buf[i];
        mem++;

        while((FLASH->SR & FLASH_SR_BSY) != 0) ;
        FLASH->CR &= ~FLASH_CR_PG;
    }

    uint32_t err = FLASH->SR & FLASH_SR_ERRORS;
    FLASH->SR = FLASH_SR_CLEAR;
    flushCaches();

    if(err != 0)
    {
        lastError = err;
        return false;
    }

    // Read back: the flash can silently ignore a write (protected sector)
    if(memcmp((const void *) address, data, len) != 0)
    {
        lastError = 0xF0000002u;
        return false;
    }

    return true;
}
