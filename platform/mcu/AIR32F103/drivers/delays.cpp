/***************************************************************************
 *   Delays for the AIR32F103 at 128 MHz (loops scale with the core clock). *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include <interfaces/delays.h>
#include <miosix.h>
#include "air32f103.h"

/* The loop below takes about 8 core cycles per iteration. */
static inline void spin(unsigned int count)
{
    asm volatile("   mov   r1, #0     \n"
                 "1: cmp   r1, %0     \n"
                 "   itt   lo         \n"
                 "   addlo r1, r1, #1 \n"
                 "   blo   1b         \n"::"r"(count):"r1","cc");
}

void delayUs(unsigned int useconds)
{
    spin(useconds * (SystemCoreClock / 8000000u));
}

void delayMs(unsigned int mseconds)
{
    const unsigned int count = SystemCoreClock / 8000u;
    for(unsigned int i = 0; i < mseconds; i++)
        spin(count);
}

void sleepFor(unsigned int seconds, unsigned int mseconds)
{
    unsigned int time = (seconds * 1000) + mseconds;
    miosix::Thread::sleep(time);
}

void sleepUntil(long long timestamp)
{
    miosix::Thread::sleepUntil(timestamp);
}

long long getTick()
{
    return miosix::getTick();
}
