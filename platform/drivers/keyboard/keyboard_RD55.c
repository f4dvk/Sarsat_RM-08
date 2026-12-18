/***************************************************************************
 *   Keypad of the Baofeng RD-55 Pro.                                      *
 *                                                                         *
 *   Matrix of five rows (PC1-PC5) by four columns (PC6-PC9), scanned in   *
 *   two phases like the stock firmware does (function 0x08010998): rows   *
 *   driven low while the columns are read with pull-ups, then columns     *
 *   driven high while the rows are read with pull-downs. The two side     *
 *   keys short PC8 or PC7 to ground without going through a row.          *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include <interfaces/keyboard.h>
#include <interfaces/delays.h>
#include <peripherals/gpio.h>
#include <hwconfig.h>
#include <pthread.h>
#include "air32f103.h"

#define ROW_MASK 0x003E     /* PC1..PC5 */
#define COL_MASK 0x03C0     /* PC6..PC9 */

/* keys[column][row], column 0 = PC6, row 0 = PC1 */
static const keyboard_t keyMap[4][5] =
{
    /* PC6: -, VFO/MR (F1), key right of A/B (F3 = P1), A/B (F2), # */
    /* PC6 */ { 0,     KEY_F1,    KEY_F3,   KEY_F2,   KEY_HASH  },
    /* PC7 */ { KEY_9, KEY_8,     KEY_7,    KEY_0,    KEY_6     },
    /* PC8 */ { KEY_5, KEY_4,     KEY_STAR, KEY_3,    KEY_2     },
    /* PC9 */ { KEY_1, KEY_ESC,   KEY_DOWN, KEY_UP,   KEY_ENTER },
};

static keyboard_t scanKeys(void);

#ifdef RD55_TRACE
void rd55_trace(char tag, const uint16_t *v, uint8_t n);
#endif

/*
 * The matrix is scanned 100 times a second by its own thread and the keys
 * seen since the last kbd_getKeys() are kept: the UI reads the keyboard once
 * per frame, a frame can take longer than a short key press.
 */
static volatile keyboard_t keysNow    = 0;
static volatile keyboard_t keysSticky = 0;
static bool                scanRun    = false;

static void *scanThread(void *arg)
{
    (void) arg;

    while(1)
    {
        keyboard_t k = scanKeys();
        __disable_irq();
        keysNow     = k;
        keysSticky |= k;
        __enable_irq();
        sleepFor(0u, 10u);
    }

    return NULL;
}

void kbd_init()
{
    if(scanRun) return;

    pthread_t      thread;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 1024);
    if(pthread_create(&thread, &attr, scanThread, NULL) == 0) scanRun = true;
}

keyboard_t kbd_getKeys()
{
    keyboard_t keys;

    if(scanRun)
    {
        __disable_irq();
        keys       = keysNow | keysSticky;
        keysSticky = 0;
        __enable_irq();
    }
    else
    {
        keys = scanKeys();
    }

    #ifdef RD55_TRACE
    static keyboard_t last = 0;
    if(keys != last)
    {
        last = keys;
        uint16_t v[2] = { (uint16_t) (keys >> 16), (uint16_t) keys };
        rd55_trace('K', v, 2);
    }
    #endif

    return keys;
}

static keyboard_t scanKeys(void)
{
    keyboard_t keys = 0;

    /* Phase 1: rows low, columns in with pull-up */
    GPIOC->BSRR = COL_MASK;
    gpio_modifyCfg(GPIOC, 0, 0xFFFFFFF0, 0x88333330);
    gpio_modifyCfg(GPIOC, 1, 0x000000FF, 0x00000088);
    GPIOC->BRR  = ROW_MASK;
    delayUs(10);
    uint32_t cols = (~GPIOC->IDR) & COL_MASK;       /* 1 = pulled low */

    /* Phase 2: columns high, rows in with pull-down */
    gpio_modifyCfg(GPIOC, 0, 0xFFFFFFF0, 0x33888880);
    gpio_modifyCfg(GPIOC, 1, 0x000000FF, 0x00000033);
    GPIOC->BSRR = COL_MASK;
    delayUs(10);
    uint32_t rows = GPIOC->IDR & ROW_MASK;          /* 1 = pulled high */

    if(rows == 0)
    {
        /* Side keys: a column to ground without any row. */
        if(cols & (1 << 8)) keys |= KEY_MONI;
        if(cols & (1 << 7)) keys |= KEY_F4;
        return keys;
    }

    for(uint8_t c = 0; c < 4; c++)
    {
        if((cols & (1 << (6 + c))) == 0) continue;
        for(uint8_t r = 0; r < 5; r++)
        {
            if(rows & (1 << (1 + r))) keys |= keyMap[c][r];
        }
    }

    return keys;
}
