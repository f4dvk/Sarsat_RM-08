/***************************************************************************
 *   Front keys, hand microphone keypad and knobs of the Radtel RM-08     *
 *   (details below).                                                      *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include <interfaces/keyboard.h>
#include <interfaces/delays.h>
#include <peripherals/gpio.h>
#include <hwconfig.h>
#include <pthread.h>

/*
 * RM-08 (bring-up, 2026-12-14). No key matrix on this mobile:
 * - six front keys, each on its own input, low = pressed: PC0..PC4 and PE0
 *   (key scan of the stock firmware V0.15, 0x08016658);
 * - the hand microphone, a keypad with its own controller: frames of 4
 *   bytes at 9600 baud on UART4 (PC11), "A5, event, key, sum of the three"
 *   (stock parser 0x080263A4). Events: 0x10 pressed, 0x40 held, 0x20
 *   repeated, 0x80 released, as for the front keys; keys 22..25 come with
 *   the event 0x30 (22/23: one notch of its knob). Only received here: the
 *   stock firmware answers "A5, state, sum", this one does not yet.
 * Which key is which is not known yet: the maps below are a first guess,
 * and the last events are shown on the screen (rm08_dbg, display driver).
 */
#define FRONT_MASK 0x001Fu          /* PC0..PC4 */

volatile uint8_t rm08_dbgMic[4]   = { 0, 0, 0, 0 };   /* last valid frame   */
volatile uint8_t rm08_dbgMicN     = 0;                /* frames received    */
volatile uint8_t rm08_dbgHist[4]  = { 255, 255, 255, 255 };  /* last keys pressed,
                                                       * newest first       */
volatile uint8_t rm08_dbgEv       = 0;                /* last event, idle frames left out */
volatile uint8_t rm08_dbgMicBad   = 0;                /* bytes thrown away  */
volatile uint8_t rm08_dbgFront    = 0;                /* PC0..PC4, PE0 = b5 */
volatile uint8_t rm08_dbgEnc      = 0;                /* PB4 PB5 PC7 PC8    */

/*
 * Front keys, bit 0 = PC0 ... bit 4 = PC4 (read on the radio, 2026-12-14):
 * bit 0 "-", bit 1 EXIT (A/B), bit 2 MENU (V/M), bit 3 BAND (SET), bit 4 the
 * push of the left knob (to be confirmed). The three keys with two names
 * give the upper one on a short press, sent when the key is let go, and
 * the lower one while they are held longer than 0.6 s (user's request).
 */
typedef struct
{
    keyboard_t press;       /* short press, or the only function */
    keyboard_t hold;        /* held: 0 = `press` as long as the key is down */
}
frontKey_t;

static const frontKey_t frontMap[5] =
{
    { KEY_MONI,  0        },    /* "-"               */
    { KEY_ESC,   KEY_F2   },    /* EXIT, held: A/B (F2 changes VFO, user 2026-12-14) */
    { KEY_ENTER, KEY_F1   },    /* MENU, held: V/M   */
    { KEY_HASH,  KEY_STAR },    /* BAND, held: SET   */
    { KEY_ENTER, 0        },    /* left knob pushed  */
};

#define HOLD_SCANS  60      /* 0.6 s at one scan every 10 ms */
#define PULSE_SCANS 4       /* length of a short press as the firmware sees it */

/* microphone keys, by the number in the frame */
static const keyboard_t micMap[26] =
{
    /* 0 unknown, 1 MENU, 2 A/B, 3 EXIT, 4 up (read on the radio, 2026-12-14);
     * 5 VFO, 6 APRS, 7 down, 8 P1, 9 P2: the order of the keys, to confirm */
    0,         KEY_ENTER, KEY_F2,   KEY_ESC,  KEY_UP,
    KEY_F1,    KEY_F3,    KEY_DOWN, KEY_LEFT, KEY_RIGHT,
    KEY_1, KEY_2, KEY_3, KEY_4, KEY_5, KEY_6, KEY_7, KEY_8, KEY_9,
    KEY_STAR, KEY_0, KEY_HASH,
    0, 0, KEY_MONI, KEY_F4
};

static volatile keyboard_t micKeys    = 0;   /* keys held on the microphone */
static volatile uint8_t    micAge     = 0;   /* scans since their last frame */
static volatile int8_t     micKnob    = 0;   /* notches of its knob          */

static volatile uint8_t    micAckDue  = 0;   /* a frame waits for its answer */
/* a key pressed on the microphone, kept until the scan has seen it: a short
 * tap could come with its "released" frame before the next scan (10 ms) and
 * be lost (user, 2026-12-18: "les touches du micro ont parfois quelques
 * loupees") */
static volatile keyboard_t micTap     = 0;

/*
 * Answer to a frame of the microphone, as the stock firmware gives it
 * (0x080263EC of V0.15): "A5, state, sum", the receiver off and PC10 driven
 * only while the three bytes go out. Without it the microphone sent each
 * key several times and the keys came late (user, 2026-12-14). From the
 * scan thread; every wait is bounded.
 */
static void micAck(void)
{
    /* the state lights the LED of the microphone: 0 idle, 3 receiving
     * (green), 2 transmitting (red), as the stock firmware sets its byte
     * 0x2000AFF0 (0x0801D91C, 0x0801D952, 0x0802021E). Here it follows the
     * two LEDs of the radio (user, 2026-12-18: no green LED on the
     * microphone while receiving). */
    /* build 76 sent 1 while receiving: no LED, the whistle of the sleeping
     * microphone went lower. The stock firmware writes 3 in its receive
     * function (0x0801E5B4 -> 0x0801E82A), 2 when it transmits, 1 in one
     * branch of the transmit function (0x0801D952). */
    uint8_t st = gpio_readPin(LED_RED) ? 2u : (gpio_readPin(LED_GREEN) ? 3u : 0u);
    const uint8_t ans[3] = { 0xA5, st, (uint8_t) (0xA5u + st) };

    UART4->CR1 = (UART4->CR1 & ~(1u << 2)) | (1u << 3);
    gpio_setMode(CPS_TX, ALTERNATE);
    for(uint8_t i = 0; i < 3; i++)
    {
        for(uint32_t t = 0; (t < 200000u) && !(UART4->SR & (1u << 7)); t++) ;
        UART4->DR = ans[i];
    }
    for(uint32_t t = 0; (t < 400000u) && !(UART4->SR & (1u << 6)); t++) ;
    gpio_setMode(CPS_TX, INPUT_PULL_UP);
    (void) UART4->SR;
    (void) UART4->DR;
    UART4->CR1 = (UART4->CR1 & ~(1u << 3)) | (1u << 2);
}

/*
 * One byte from UART4, interrupt context (USART1.cpp). The last bytes are
 * kept as a sliding window and a frame is taken wherever it starts: a byte
 * lost or damaged costs its own frame only. Before, the parser restarted at
 * the next 0xA5 after a bad frame -- the start of the following frame, then
 * thrown away as well, the key it carried missed (user, 2026-12-18).
 */
void rm08_micRx(unsigned char c)
{
    static uint8_t f[4];
    static uint8_t n = 0;

    f[n++] = c;
    for(;;)
    {
        /* a frame begins with 0xA5: drop what comes before */
        while((n > 0) && (f[0] != 0xA5))
        {
            for(uint8_t i = 1; i < n; i++) f[i - 1] = f[i];
            n--;
            rm08_dbgMicBad++;
        }
        if(n < 4) return;
        if((uint8_t) (f[0] + f[1] + f[2]) == f[3]) break;
        /* no frame from this 0xA5: look for the next one in the window */
        for(uint8_t i = 1; i < n; i++) f[i - 1] = f[i];
        n--;
        rm08_dbgMicBad++;
    }
    n = 0;

    for(uint8_t i = 0; i < 4; i++) rm08_dbgMic[i] = f[i];
    micAckDue = 1;
    if(f[2] != 0xFF)
    {
        /* the idle frames (key 255) hid the others on the screen */
        rm08_dbgMicN++;
        rm08_dbgEv = f[1];
        if((f[1] == 0x10) || (f[1] == 0x30))
        {
            for(uint8_t i = 3; i > 0; i--) rm08_dbgHist[i] = rm08_dbgHist[i - 1];
            rm08_dbgHist[0] = f[2];
        }
    }

    uint8_t ev = f[1], key = f[2];
    if(key > 25) return;
    /* the events of the microphone only: a window of damaged bytes that
     * happens to add up does not make a key */
    if((ev != 0x10) && (ev != 0x20) && (ev != 0x30) && (ev != 0x40) && (ev != 0x80))
        return;
    if(key == 22) { if(micKnob < 8)  micKnob++; return; }
    if(key == 23) { if(micKnob > -8) micKnob--; return; }
    if(ev == 0x80)
        micKeys = 0;
    else
    {
        micKeys = micMap[key];
        micAge  = 0;
        if((ev == 0x10) || (ev == 0x30)) micTap = micMap[key];
    }
}

static keyboard_t scanKeys(void)
{
    keyboard_t keys = 0;
    uint32_t   low  = (~GPIOC->IDR) & FRONT_MASK;

    static uint8_t held[5], pulse[5];
    for(uint8_t i = 0; i < 5; i++)
    {
        const frontKey_t *k = &frontMap[i];
        bool down = (low & (1u << i)) != 0;

        if(k->hold == 0)
        {
            if(down) keys |= k->press;
            continue;
        }
        if(down)
        {
            if(held[i] < HOLD_SCANS) held[i]++;
            else                     keys |= k->hold;
        }
        else
        {
            if((held[i] > 0) && (held[i] < HOLD_SCANS)) pulse[i] = PULSE_SCANS;
            held[i] = 0;
        }
        if(pulse[i] > 0)
        {
            pulse[i]--;
            keys |= k->press;
        }
    }

    /* the key under the PTT of the hand microphone, on PE3 (the PTT itself
     * is PE2; V0.15 takes both as PTT): the 1750 Hz key here, KEY_F5, a
     * fixed function in ui.c _ui_sideKeys (user, 2026-12-14) */
    if(gpio_readPin(PTT_SW) == 0) keys |= KEY_F5;
    uint8_t pwr = (gpio_readPin(KEY_PWR) == 0) ? 0x20 : 0;
    rm08_dbgFront = (uint8_t) (low | pwr);
    rm08_dbgEnc   = (uint8_t) (((GPIOB->IDR >> 4) & 3u) | (((GPIOC->IDR >> 7) & 3u) << 2));

    /* A key of the microphone stays down until its "released" frame; should
     * that frame be lost, it is let go 1.5 s after the last one (150 scans
     * of 10 ms; a held key repeats well before that). */
    __disable_irq();
    if(micKeys != 0)
    {
        if(micAge < 150) micAge++;
        else             micKeys = 0;
    }
    keys |= micKeys | micTap;
    micTap = 0;
    __enable_irq();

    return keys;
}

/*
 * Knob: quadrature decoding polled every 2 ms. Notches waiting to be handed
 * over: each one becomes a press seen by one kbd_getKeys() call, the next
 * call showing it released, so that the user interface counts every notch.
 */
static volatile int8_t knobPending = 0;
static uint8_t         knobPhase   = 0;
static int8_t          knobSteps   = 0;
static bool            knobGap     = false;

static void knobPoll(void)
{
    /* RM-08: direction checked on the radio (user, 2026-12-14) */
    static const int8_t trans[16] = { 0,  1, -1,  0, -1,  0,  0,  1,
                                      1,  0,  0, -1,  0, -1,  1,  0 };
    uint8_t ph = (uint8_t) ((GPIOB->IDR >> 4) & 3u);
    knobSteps = (int8_t) (knobSteps + trans[(knobPhase << 2) | ph]);
    knobPhase = ph;

    /* two transitions a notch on this knob (the contacts rest at 00 and 11,
     * measured 2026-12-06): with 4 it took two notches to move once */
    if(knobSteps >= 2)
    {
        knobSteps = 0;
        if(knobPending < 8) knobPending++;
    }
    else if(knobSteps <= -2)
    {
        knobSteps = 0;
        if(knobPending > -8) knobPending--;
    }
}

/*
 * The keys are scanned 100 times a second by its own thread and the keys
 * seen since the last kbd_getKeys() are kept: the UI reads the keyboard once
 * per frame, a frame can take longer than a short key press.
 */
static volatile keyboard_t keysNow    = 0;
static volatile keyboard_t keysSticky = 0;
static bool                scanRun    = false;

static void *scanThread(void *arg)
{
    (void) arg;
    uint8_t tick = 0;

    while(1)
    {
        __disable_irq();
        knobPoll();
        __enable_irq();

        if(micAckDue)
        {
            micAckDue = 0;
            micAck();
        }

        if(++tick >= 5)
        {
            tick = 0;
            keyboard_t k = scanKeys();
            __disable_irq();
            keysNow     = k;
            keysSticky |= k;
            if(micKnob > 0)      { micKnob--; if(knobPending < 8)  knobPending++; }
            else if(micKnob < 0) { micKnob++; if(knobPending > -8) knobPending--; }
            __enable_irq();
        }
        sleepFor(0u, 2u);
    }

    return NULL;
}

void kbd_init()
{
    if(scanRun) return;

    /* front keys, knobs: inputs with pull-up (PC8 is left as it is: the
     * stock firmware also drives it) */
    for(uint8_t i = 0; i < 5; i++) gpio_setMode(GPIOC, i, INPUT_PULL_UP);
    gpio_setMode(KEY_PWR, INPUT_PULL_UP);
    gpio_setMode(ENC_A, INPUT_PULL_UP);
    gpio_setMode(ENC_B, INPUT_PULL_UP);
    gpio_setMode(ENC2_A, INPUT_PULL_UP);
    knobPhase = (uint8_t) ((GPIOB->IDR >> 4) & 3u);

    pthread_t      thread;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 1024);
    if(pthread_create(&thread, &attr, scanThread, NULL) == 0) scanRun = true;
}

void kbd_terminate()
{

}

/* the knob sends KEY_UP / KEY_DOWN like the arrows: 1 when the latest of
 * them came from the knob, 0 from an arrow. The menus move one row with the
 * arrows and one tile with the knob (ui_v6.c, user 2026-12-06). */
volatile uint8_t rm08_knobLast = 0;

keyboard_t kbd_getKeys()
{
    keyboard_t keys;

    if(scanRun)
    {
        __disable_irq();
        keys       = keysNow | keysSticky;
        keysSticky = 0;
        if(keys & (KEY_UP | KEY_DOWN)) rm08_knobLast = 0;

        if(knobGap)
            knobGap = false;                /* the previous notch released */
        else if(knobPending > 0)
        {
            keys |= KEY_UP;
            knobPending--;
            knobGap = true;
            rm08_knobLast = 1;
        }
        else if(knobPending < 0)
        {
            keys |= KEY_DOWN;
            knobPending++;
            knobGap = true;
            rm08_knobLast = 1;
        }
        __enable_irq();
    }
    else
    {
        keys = scanKeys();
    }

    #ifdef RM08_BOOTLOG
    /* bring-up: every change of the keys on the console */
    static keyboard_t last = 0;
    if(keys != last)
    {
        last = keys;
        rm08_log("RM08 keys %08lX", (unsigned long) keys);
    }
    #endif

    return keys;
}
