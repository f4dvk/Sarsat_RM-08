/***************************************************************************
 *   Radtel RM-08 platform support.                                        *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include <interfaces/delays.h>
#include <interfaces/audio.h>
#include <interfaces/platform.h>
#include <interfaces/nvmem.h>
#include <peripherals/gpio.h>
#include <hwconfig.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include "drivers/NVM/nvmem_RD55.h"

void rd55_consoleLine(const char *line);

/* one line on the console, at start-up (RM08_BOOTLOG) */
void rm08_log(const char *fmt, ...)
{
    #ifdef RM08_BOOTLOG
    char line[96];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    rd55_consoleLine(line);
    #else
    (void) fmt;
    #endif
}

/* waits for bits of a register, gives up after `n` polls: no peripheral may
 * hang the start-up (the screen stays black otherwise) */
static bool waitSet(volatile uint32_t *r, uint32_t bits, uint32_t n)
{
    while(n-- > 0) if(*r & bits) return true;
    return false;
}

static bool waitClear(volatile uint32_t *r, uint32_t bits, uint32_t n)
{
    while(n-- > 0) if((*r & bits) == 0) return true;
    return false;
}

static pthread_mutex_t adcMutex = PTHREAD_MUTEX_INITIALIZER;

/*
 * Bands of the user interface (frequency entry and steps): BK4829 chip A
 * below 280 MHz (air band in AM from 108 MHz, 2 m), chip B above (70 cm, and
 * the ISM bands for the decoders).
 */
static hwInfo_t hwInfo =
{
    .vhf_maxFreq = 280,
    .vhf_minFreq = 18,
    .vhf_band    = 1,
    .uhf_maxFreq = 660,
    .uhf_minFreq = 280,
    .uhf_band    = 1,
    .hw_version  = 0,
    .flags       = 0,
    .name        = "RM-08"
};

/* One conversion of the given ADC1 channel, 12 bit, started by the software
 * trigger; 0 if it does not complete */
static uint16_t adcRead(uint8_t channel)
{
    pthread_mutex_lock(&adcMutex);
    ADC1->SQR3 = channel;
    ADC1->SR   = 0;
    ADC1->CR2  = ADC_CR2_ADON | ADC_CR2_SWTRIG | ADC_CR2_SWSTART;
    uint16_t value = 0;
    if(waitSet(&ADC1->SR, 2u, 200000u)) value = ADC1->DR & 0xFFF;
    pthread_mutex_unlock(&adcMutex);

    return value;
}

/*
 * Supply voltage, PA1 (ADC channel 1): its divider reaches the top of the ADC
 * at about 12 V, below the 13.8 V of a mobile supply. Measured 2026-12-18
 * with the 14.7 V scale of build 53: 13.75 V read 14.7 (the top of the
 * ADC), 11.2 V read 13.7, 10.2 V read 12.3: about 12.05 V full range, the
 * 12 V used before within the reading. The figure is shown as it is, up to
 * the top of the ADC (user: "laisse les valeurs afin que je regarde ou cela
 * sature"); rm08_vbatOver() tells the top of the ADC. 15 V at the top
 * ("avoir 15v affiche en max si possible"): only by changing the divider.
 */
#define VBAT_FS_MV 12050u
static volatile bool vbatOver;

bool rm08_vbatOver(void)
{
    return vbatOver;
}

/*
 * Power. The bootloader, then this firmware, hold the supply on with PA11
 * (POWER_LATCH); the power switch (PE0, low = on) is only read: the radio
 * stays on until the software lets PA11 go. The normal way is OpenRTX's
 * (platform_pwrButtonStatus, settings saved, platform_terminate). This guard
 * is the safety net, independent of the rest of the firmware: TIM7 at 20 Hz,
 * started by the BSP before the kernel, lets the supply go when the switch
 * has been off for 3 s, whatever the firmware is doing (a hang at start-up
 * left the radio on with the switch off: battery out, 2026-12-05).
 */
#define GUARD_HZ        20u
#define GUARD_OFF_TICKS (3u * GUARD_HZ)

static volatile uint8_t guardOff = 0;

void TIM7_IRQHandler(void) __asm__("_Z15TIM7_IRQHandlerv");

void __attribute__((used)) TIM7_IRQHandler(void)
{
    TIM7->SR = 0;
    /* RM-08: the power key (PE0, low = pressed) held 6 s lets the supply
     * go, whatever the firmware is doing; the key must have been seen
     * released once since the start (it is held to switch the radio on) */
    static uint8_t released = 0;
    if((GPIOE->IDR & 1u) != 0)
    {
        released = 1;
        guardOff = 0;
        return;
    }
    if(!released) return;
    if(guardOff < 2u * GUARD_OFF_TICKS)
    {
        guardOff++;
        return;
    }
    GPIOE->BRR   = 1u << 4;             /* speaker amplifier off */
    DAC->DHR12R2 = 0;                   /* PA power: none */
    GPIOC->BRR   = 1u << 15;            /* supply latch released */
}

/* Called by IRQbspInit(), interrupts still off: runs from the start of the
 * kernel on */
void rm08_powerGuardStart(void)
{
    gpio_setMode(KEY_PWR, INPUT_PULL_UP);
    RCC->APB1ENR |= RCC_APB1ENR_TIM7EN;
    __DSB();
    TIM7->CR1  = 0;
    TIM7->PSC  = (uint16_t) (SystemCoreClock / 100000u - 1u);   /* 100 kHz */
    TIM7->ARR  = (uint16_t) (100000u / GUARD_HZ - 1u);
    TIM7->CNT  = 0;
    TIM7->EGR  = 1;
    TIM7->SR   = 0;
    TIM7->DIER = 1;
    NVIC_SetPriority(TIM7_IRQn, 2);
    NVIC_ClearPendingIRQ(TIM7_IRQn);
    NVIC_EnableIRQ(TIM7_IRQn);
    TIM7->CR1  = 1;
}

static void out(GPIO_TypeDef *p, uint8_t pin, bool high)
{
    if(high) gpio_setPin(p, pin);
    else     gpio_clearPin(p, pin);
    gpio_setMode(p, pin, OUTPUT);
}

/*
 * RAM size of the AT32F403A: 96 KB by default, 224 KB when bit 0 of the
 * option byte EOPB0 (user system data, 0x1FFFF810) is 0. The user system
 * data are a block of option bytes erased as a whole; each byte is stored
 * with its complement, written by the hardware. Procedure of the Artery
 * library (flash_user_system_data_erase / _program): unlock, erase, write
 * the access protection byte back (0xA5 = no protection: left erased, the
 * flash would be read-protected), then the other bytes.
 *
 * rm08_ramReport(): what the chip holds, on the console.
 * rm08_ramSet224(): switches to 224 KB and restarts; refuses when the
 * access protection is on. Every byte that held a valid value is written
 * back as it was.
 */
#define FLS(o)      (*(volatile uint32_t *) (0x40022000u + (o)))
#define FLS_UNLOCK  FLS(0x04)
#define FLS_USDUNL  FLS(0x08)
#define FLS_STS     FLS(0x0C)
#define FLS_CTRL    FLS(0x10)
#define FLS_USD     FLS(0x1C)
#define USDW(i)     (*(volatile uint16_t *) (0x1FFFF800u + 2u * (i)))
#define USD_EOPB0   8                   /* word index of EOPB0 */

static bool usdValid(uint16_t w) { return (uint8_t) (w >> 8) == (uint8_t) ~(uint8_t) w; }

bool rm08_ram224(void)
{
    uint16_t e = USDW(USD_EOPB0);
    return usdValid(e) && ((e & 1u) == 0);
}

void rm08_ramReport(void)
{
    rm08_log("RM08 USD: %04X %04X %04X %04X  %04X %04X %04X %04X", USDW(0), USDW(1),
              USDW(2), USDW(3), USDW(4), USDW(5), USDW(6), USDW(7));
    rm08_log("RM08 USD: %04X %04X %04X %04X  %04X %04X %04X %04X", USDW(8), USDW(9),
              USDW(10), USDW(11), USDW(12), USDW(13), USDW(14), USDW(15));
    rm08_log("RM08 USD: reg %08lX (FAP %s), RAM %s", (unsigned long) FLS_USD,
              (FLS_USD & 2u) ? "ON" : "off", rm08_ram224() ? "224 KB" : "96 KB");
}

static bool flsWait(void)
{
    for(uint32_t t = 0; t < 40000000u; t++)
        if((FLS_STS & 1u) == 0) return (FLS_STS & 0x14u) == 0;     /* no PRGMERR / EPPERR */
    return false;
}

static bool usdProgram(uint8_t index, uint8_t value)
{
    FLS_CTRL |= (1u << 4);                          /* USDPRGM */
    USDW(index) = value;
    bool ok = flsWait();
    FLS_CTRL &= ~(1u << 4);
    return ok;
}

void rm08_ramSet224(void)
{
    if(rm08_ram224()) return;

    /*
     * Access protection (FAP). On the user's radio it is ON: Radtel locked
     * the chip (FAP word 0xFFFF, 2026-12-05). In that state the user system
     * data may be erased and written again, the protection staying on, but
     * the FAP byte must NEVER be written: writing 0xA5 lifts the protection
     * by erasing the whole flash, bootloader included. The Artery library
     * does the same (flash_user_system_data_erase leaves FAP alone when the
     * protection is on). FAP is only written back when it was off.
     */
    bool fapOn = (FLS_USD & 2u) != 0;

    /* the bytes to write back: every valid one except FAP (index 0, written
     * as 0xA5) and EOPB0 */
    uint8_t  val[16];
    uint16_t keep = 0;
    for(uint8_t i = 1; i < 16; i++)
    {
        uint16_t w = USDW(i);
        if((i != USD_EOPB0) && usdValid(w) && (w != 0x00FFu))
        {
            val[i] = (uint8_t) w;
            keep  |= (uint16_t) (1u << i);
        }
    }

    __disable_irq();
    FLS_UNLOCK = 0x45670123u; FLS_UNLOCK = 0xCDEF89ABu;
    FLS_USDUNL = 0x45670123u; FLS_USDUNL = 0xCDEF89ABu;
    for(uint32_t t = 0; (t < 1000000u) && !(FLS_CTRL & (1u << 9)); t++) ;
    bool ok = (FLS_CTRL & (1u << 9)) != 0;
    if(ok)
    {
        FLS_CTRL |= (1u << 5);                      /* USDERS */
        FLS_CTRL |= (1u << 6);                      /* ERSTR  */
        ok = flsWait();
        FLS_CTRL &= ~(1u << 5);
        /* access protection: off again first of all if it was off; never
         * touched if it was on (see above) */
        if(!fapOn) ok = usdProgram(0, 0xA5) && ok;
        for(uint8_t i = 1; i < 16; i++)
            if(keep & (1u << i)) ok = usdProgram(i, val[i]) && ok;
        ok = usdProgram(USD_EOPB0, 0xFE) && ok;
    }
    __enable_irq();

    rm08_log("RM08 USD: written, %s; restarting", ok ? "ok" : "ERROR");
    for(volatile uint32_t i = 0; i < 2000000u; i++) ;
    NVIC_SystemReset();                             /* the option bytes load at reset */
}

/*
 * First start on a radio still in its 96 KB mode (a new one). The image no
 * longer fits in 96 KB (.data and .bss go past 0x20018000, the decoders run
 * from the RAM): nothing of the C runtime may be used there. Called first of
 * all by Reset_Handler, on the main stack at the bottom of the RAM, with the
 * internal oscillator the chip starts on: it uses its own stack only, writes
 * EOPB0 as rm08_ramSet224() does (same rule for the access protection) and
 * restarts. If the write does not hold, it stops there rather than trying
 * again at every start: the radio is then put back in UPDATE mode (two lower
 * side keys at power-on) to be given another firmware.
 */
void rm08_ramEarly(void)
{
    /* RM-08: the supply latch (PC15 high) before anything else: the radio is
     * switched on by a push key, and the first start rewrites the option
     * bytes and restarts, which takes longer than a short press */
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    __DSB();
    GPIOC->BSRR = 1u << 15;
    GPIOC->CRH  = (GPIOC->CRH & 0x0FFFFFFFu) | 0x20000000u;   /* output, 2 MHz */

    /* RM-08 bring-up, no console on this radio: the backlight (PC6) comes on
     * at the very first instruction, the two LEDs (PC13, PC14) start off;
     * PC13 goes high once the chip is found in its 224 KB mode, PC14 in
     * platform_init(). A failed write of the option bytes blinks the
     * backlight for ever. */
    GPIOC->BRR  = (1u << 13) | (1u << 14);
    GPIOC->BSRR = 1u << 6;
    GPIOC->CRL  = (GPIOC->CRL & 0xF0FFFFFFu) | 0x02000000u;
    GPIOC->CRH  = (GPIOC->CRH & 0xF00FFFFFu) | 0x02200000u;

    #ifdef RM08_FACTORY_RETURN
    /*
     * Way back to the stock firmware (2026-12-18: V0.15 sent to a radio left
     * in its 224 KB mode stayed dark). This image does one thing: it puts the
     * RAM size back to the 96 KB the radio left the factory with, by erasing
     * the user system data and writing every other valid byte back, EOPB0
     * left erased; same rule for the access protection as below. Then it
     * stays here: backlight on and green LED = done (red LED blinking =
     * the write failed), the power key switches the radio off. The stock
     * firmware is then sent with the bootloader.
     */
    {
        bool ok = true;
        if(rm08_ram224())
        {
            bool     fapOn = (FLS_USD & 2u) != 0;
            uint8_t  val[16];
            uint16_t keep = 0;
            for(uint8_t i = 1; i < 16; i++)
            {
                uint16_t w = USDW(i);
                if((i != USD_EOPB0) && usdValid(w) && (w != 0x00FFu))
                {
                    val[i] = (uint8_t) w;
                    keep  |= (uint16_t) (1u << i);
                }
            }
            __disable_irq();
            FLS_UNLOCK = 0x45670123u; FLS_UNLOCK = 0xCDEF89ABu;
            FLS_USDUNL = 0x45670123u; FLS_USDUNL = 0xCDEF89ABu;
            for(uint32_t t = 0; (t < 1000000u) && !(FLS_CTRL & (1u << 9)); t++) ;
            ok = (FLS_CTRL & (1u << 9)) != 0;
            if(ok)
            {
                FLS_CTRL |= (1u << 5);                      /* USDERS */
                FLS_CTRL |= (1u << 6);                      /* ERSTR  */
                ok = flsWait();
                FLS_CTRL &= ~(1u << 5);
                if(!fapOn) ok = usdProgram(0, 0xA5) && ok;
                for(uint8_t i = 1; i < 16; i++)
                    if(keep & (1u << i)) ok = usdProgram(i, val[i]) && ok;
            }
            if(ok)
            {
                for(volatile uint32_t i = 0; i < 200000u; i++) ;
                NVIC_SystemReset();                 /* the option bytes load at reset */
                while(1) ;
            }
        }
        /* 96 KB (or a failed write): wait for the power key, PE0 low,
         * after it has been seen released */
        RCC->APB2ENR |= RCC_APB2ENR_IOPEEN;
        __DSB();
        GPIOE->CRL  = (GPIOE->CRL & 0xFFFFFFF0u) | 0x00000008u;    /* PE0 input */
        GPIOE->BSRR = 1u;                                          /* pull-up   */
        uint8_t  released = 0;
        uint32_t n = 0;
        while(1)
        {
            if(ok) GPIOC->BSRR = 1u << 14;
            else if((++n & 0x1FFFFu) == 0) GPIOC->ODR ^= 1u << 13;
            if((GPIOE->IDR & 1u) != 0) released = 1;
            else if(released)
            {
                for(volatile uint32_t i = 0; i < 100000u; i++) ;
                if((GPIOE->IDR & 1u) == 0) { GPIOC->BRR = (1u << 15) | (1u << 6) | (1u << 13) | (1u << 14); while(1) ; }
            }
        }
    }
    #endif

    if(rm08_ram224())
    {
        GPIOC->BSRR = 1u << 13;
        return;
    }

    bool     fapOn = (FLS_USD & 2u) != 0;
    uint8_t  val[16];
    uint16_t keep = 0;
    for(uint8_t i = 1; i < 16; i++)
    {
        uint16_t w = USDW(i);
        if((i != USD_EOPB0) && usdValid(w) && (w != 0x00FFu))
        {
            val[i] = (uint8_t) w;
            keep  |= (uint16_t) (1u << i);
        }
    }

    __disable_irq();
    FLS_UNLOCK = 0x45670123u; FLS_UNLOCK = 0xCDEF89ABu;
    FLS_USDUNL = 0x45670123u; FLS_USDUNL = 0xCDEF89ABu;
    for(uint32_t t = 0; (t < 1000000u) && !(FLS_CTRL & (1u << 9)); t++) ;
    bool ok = (FLS_CTRL & (1u << 9)) != 0;
    if(ok)
    {
        FLS_CTRL |= (1u << 5);                      /* USDERS */
        FLS_CTRL |= (1u << 6);                      /* ERSTR  */
        ok = flsWait();
        FLS_CTRL &= ~(1u << 5);
        if(!fapOn) ok = usdProgram(0, 0xA5) && ok;
        for(uint8_t i = 1; i < 16; i++)
            if(keep & (1u << i)) ok = usdProgram(i, val[i]) && ok;
        ok = usdProgram(USD_EOPB0, 0xFE) && ok;
    }
    if(!ok)
        while(1)
        {
            GPIOC->BRR  = 1u << 6;
            for(volatile uint32_t i = 0; i < 150000u; i++) ;
            GPIOC->BSRR = 1u << 6;
            for(volatile uint32_t i = 0; i < 150000u; i++) ;
        }
    for(volatile uint32_t i = 0; i < 200000u; i++) ;
    NVIC_SystemReset();                             /* the option bytes load at reset */
    while(1) ;
}

/* once at start-up: the slow half of the flash (RM-08: the fast one was
 * full after the port of the RM-08 status bar, 2026-12-17) */
__attribute__((section(".coldtext.init"), noinline))
void platform_init()
{
    rd55_consoleLine("RM08: P0");
    rm08_ramReport();
    #ifdef RM08_RAM_224K_SET
    rm08_ramSet224();
    #endif
    /*
     * Idle levels of the outputs, as the open firmware sets them (board.c gpio_setup,
     * a firmware that received and transmitted on this radio): every RF path
     * off, PA power at zero, speaker amplifier off and muted, chip selects
     * inactive, the SI4732 held in reset, the GPS off.
     */
    out(RF_VHF_RX, false);
    out(RF_VHF_TX, false);
    out(RF_UHF_RX, false);
    out(RF_UHF_TX, false);
    out(RF_HF_RX,  false);
    out(RF_HF_TX,  false);
    out(RF_SCAN_LATCH, true);
    out(GPIOB, 2, false);               /* RM-08: fourth receive path, off */
    out(RF_TX_EN, false);               /* RM-08: transmission line, off */
    out(FM_RESET, false);
    out(GPIOB, 6, true);                /* SI4732 bus clock, idle high */
    out(GPIOB, 9, false);
    out(GPIOA, 15, true);
    out(GPS_PWR, true);
    out(AUDIO_AMP_PWR, false);
    out(AUDIO_SPK_EN, false);
    out(AUDIO_BT_SEL, false);
    out(AUDIO_BT_SEL2, false);
    out(AUDIO_MUTE, true);
    out(AUDIO_MIC_SEL, true);
    out(AUDIO_DAC_SEL, false);
    out(FLASH_CS, true);
    out(LED_RED, true);                 /* RM-08 bring-up: both on from here */
    out(LED_GREEN, true);

    gpio_setMode(PTT_SW,    INPUT_PULL_UP);
    gpio_setMode(PTT_MIC,   INPUT_PULL_UP);
    gpio_setMode(KEY_PWR,   INPUT_PULL_UP);
    gpio_setMode(GPIOB, 7,  INPUT_PULL_UP);
    gpio_setMode(GPIOB, 14, INPUT_PULL_UP);

    rd55_consoleLine("RM08: P1 (outputs set)");
    gpio_setMode(AIN_VOX, ANALOG);
    gpio_setMode(AIN_VBAT, ANALOG);
    gpio_setMode(AIN_RX_AUDIO, ANALOG);
    gpio_setMode(AOUT_TX_AUDIO, ANALOG);
    gpio_setMode(RF_APC, ANALOG);

    /* DAC: channel 2 drives the PA power, held at zero from now on;
     * channel 1 (MCU audio) at its rest level */
    RCC->APB1ENR |= RCC_APB1ENR_DACEN;
    __DSB();
    DAC->DHR12R2 = 0;
    DAC->DHR12R1 = 512;
    DAC->CR     |= (1u << 16) | 1u;

    rd55_consoleLine("RM08: P2 (DAC)");
    /* ADC1: single conversions on demand (battery), software trigger */
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    __DSB();
    ADC1->SMPR1 = 0x00FFFFFF;           /* longest sampling time */
    ADC1->SMPR2 = 0x3FFFFFFF;
    ADC1->CR2   = ADC_CR2_ADON | ADC_CR2_SWTRIG;
    for(volatile int i = 0; i < 40000; i++) ;
    ADC1->CR2   = ADC_CR2_ADON | ADC_CR2_SWTRIG | ADC_CR2_RSTCAL;
    bool cal = waitClear(&ADC1->CR2, ADC_CR2_RSTCAL, 1000000u);
    ADC1->CR2   = ADC_CR2_ADON | ADC_CR2_SWTRIG | ADC_CR2_CAL;
    cal = waitClear(&ADC1->CR2, ADC_CR2_CAL, 1000000u) && cal;
    rm08_log("RM08: platform, clock %lu Hz, ADC1 cal %s",
              (unsigned long) SystemCoreClock, cal ? "ok" : "TIMEOUT");

    nvm_init();
    rm08_log("RM08: storage %s", rd55_nvmReady() ? "ok" : "off (read only)");
    {
        /* bring-up: the factory power calibration, 12 blocks of 16 bytes at
         * 0xF000 of the external flash (read only), and what follows */
        uint8_t b[16];
        for(uint32_t a = 0xF000; a < 0xF100; a += 16)
            if(rd55_flashRead(a, b, sizeof(b)) == 0)
                rm08_log("RM08 cal %04lX: %02X %02X %02X %02X %02X %02X %02X %02X  %02X %02X %02X %02X %02X %02X %02X %02X",
                          (unsigned long) a, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
                          b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
    }
    audio_init();                       /* received audio input stream */
    rm08_log("RM08: audio in, battery %u mV", (unsigned) platform_getVbat());
}

/* bring-up: one reading of an ADC1 channel */
uint16_t rm08_adc(uint8_t channel)
{
    return adcRead(channel);
}

void platform_terminate()
{
    audio_terminate();
    gpio_clearPin(AUDIO_AMP_PWR);
    gpio_clearPin(AUDIO_SPK_EN);
    gpio_setPin(AUDIO_MUTE);
    DAC->DHR12R2 = 0;

    /* RM-08: the power key itself feeds the radio while it is held. Screen
     * dark first, then the key is waited for (released for 100 ms), then
     * the latch is let go, and nothing else runs: with the latch released
     * under a held key, the firmware restarted (user, 2026-12-14). */
    gpio_clearPin(LCD_BKLIGHT);
    gpio_clearPin(LED_RED);
    gpio_clearPin(LED_GREEN);
    for(uint8_t up = 0; up < 10; )
    {
        up = (gpio_readPin(KEY_PWR) != 0) ? (uint8_t) (up + 1) : 0;
        delayMs(10);
    }
    __disable_irq();
    gpio_clearPin(POWER_LATCH);
    while(1) ;
}

uint16_t platform_getVbat()
{
    uint32_t raw = adcRead(ADC_VBAT_CH);
    if(raw >= 4080u)     vbatOver = true;      /* the top of the ADC */
    else if(raw < 4050u) vbatOver = false;
    return (uint16_t) ((raw * VBAT_FS_MV + 2047u) / 4095u);
}

uint8_t platform_getMicLevel()
{
    return 0;
}

uint8_t platform_getVolumeLevel()
{
    /* The volume knob acts on the audio directly, nothing to read. */
    return 255;
}

int8_t platform_getChSelector()
{
    return 0;
}

bool platform_getPttStatus()
{
    #ifdef RM08_TX_ENABLE
    /* the PTT of the hand microphone only: PE3, its key below, is the 1750
     * Hz key (keyboard_RM08.c, user 2026-12-14) */
    extern bool rm08bt_ptt(void);   /* key of a Bluetooth headset (bt_RM08.c) */
    extern bool btlink_appPtt(void); /* key of the phone application (btlink_RD55.c) */
    return (gpio_readPin(PTT_MIC) == 0) || rm08bt_ptt() || btlink_appPtt();
    #else
    /* Receive only for now: the PTT does nothing */
    return false;
    #endif
}

/*
 * Power switch, low while the radio is on (open firmware, board_power_on). Read
 * twenty times in a row high before the radio shuts down: the state thread
 * polls it every 20 ms or so, a glitch must not switch the radio off.
 */
bool platform_pwrButtonStatus()
{
    /* RM-08: a push key (PE0, low = pressed), held to switch the radio on.
     * Off: the key held about 1.5 s (75 readings, 20 ms apart), once it
     * has been seen released since the start. */
    static uint8_t held = 0;
    static bool    released = false;

    if(gpio_readPin(KEY_PWR) != 0)
    {
        released = true;
        held     = 0;
        return true;
    }
    if(!released) return true;
    if(held < 75) held++;
    return held < 75;
}

void platform_ledOn(led_t led)
{
    if(led == RED)   gpio_setPin(LED_RED);
    if(led == GREEN) gpio_setPin(LED_GREEN);
}

void platform_ledOff(led_t led)
{
    if(led == RED)   gpio_clearPin(LED_RED);
    if(led == GREEN) gpio_clearPin(LED_GREEN);
}

void platform_beepStart(uint16_t freq)
{
    (void) freq;
}

void platform_beepStop()
{

}

const hwInfo_t *platform_getHwInfo()
{
    return &hwInfo;
}

const struct gpsDevice *rm08gps_init(void);

const struct gpsDevice *platform_initGps()
{
    return rm08gps_init();
}

/*
 * One line on the console (programming cable, UART4), polled without masking
 * the interrupts (the audio sampling goes on). Used by the ISM FSK field
 * capture and the traces.
 */
void rd55_consoleLine(const char *line)
{
    /* RM-08: no console (UART4 only receives the microphone, its
     * transmitter is off: waiting for it would never end, 2026-12-14) */
    (void) line;
    return;

    for(const char *p = line; *p != '\0'; p++)
    {
        while((UART4->SR & (1 << 7)) == 0) ;
        UART4->DR = (uint8_t) *p;
    }
    const char crlf[2] = {'\r', '\n'};
    for(uint8_t i = 0; i < 2; i++)
    {
        while((UART4->SR & (1 << 7)) == 0) ;
        UART4->DR = (uint8_t) crlf[i];
    }
}

#ifdef RD55_TRACE
/*
 * Debug trace on the console: a letter and hexadecimal values.
 */
void rd55_trace(char tag, const uint16_t *v, uint8_t n)
{
    static const char hex[] = "0123456789abcdef";
    char line[48];
    uint8_t k = 0;

    line[k++] = tag;
    for(uint8_t i = 0; (i < n) && (k < 44); i++)
    {
        line[k++] = ' ';
        line[k++] = hex[(v[i] >> 12) & 15];
        line[k++] = hex[(v[i] >> 8) & 15];
        line[k++] = hex[(v[i] >> 4) & 15];
        line[k++] = hex[v[i] & 15];
    }
    line[k++] = '\r';
    line[k++] = '\n';

    (void) line;                        /* RM-08: no console */
}

uint16_t rd55_adc1(uint8_t channel)
{
    return adcRead(channel);
}
#endif


/*
 * Code overlays (overlay_RM08.h, linker_script.ld): one shared RAM area,
 * the group in use copied there from the flash. Who may take it is decided
 * under ovMtx: a running decoder (rtx thread) or the satellites screen (user
 * interface thread) hold it.
 */
#include "overlay_RM08.h"
#include "rtx/decoders.h"
#include <string.h>
#include <interfaces/delays.h>

#define OV_SPAN(n) extern uint8_t __load_start_##n[], __load_stop_##n[];
OV_SPAN(ov_sat) OV_SPAN(ov_hf) OV_SPAN(ov_sstv) OV_SPAN(ov_pocsag)
OV_SPAN(ov_sonde) OV_SPAN(ov_ism) OV_SPAN(ov_marine) OV_SPAN(ov_acars)
extern uint8_t _ov_vma[];

static const struct { const uint8_t *from, *to; } ovSpan[RM08_OV_COUNT] =
{
    [RM08_OV_SAT]    = { __load_start_ov_sat,    __load_stop_ov_sat    },
    [RM08_OV_HF]     = { __load_start_ov_hf,     __load_stop_ov_hf     },
    [RM08_OV_SSTV]   = { __load_start_ov_sstv,   __load_stop_ov_sstv   },
    [RM08_OV_POCSAG] = { __load_start_ov_pocsag, __load_stop_ov_pocsag },
    [RM08_OV_SONDE]  = { __load_start_ov_sonde,  __load_stop_ov_sonde  },
    [RM08_OV_ISM]    = { __load_start_ov_ism,    __load_stop_ov_ism    },
    [RM08_OV_MARINE] = { __load_start_ov_marine, __load_stop_ov_marine },
    [RM08_OV_ACARS]  = { __load_start_ov_acars,  __load_stop_ov_acars  },
};

static pthread_mutex_t  ovMtx   = PTHREAD_MUTEX_INITIALIZER;
static volatile uint8_t ovNow   = RM08_OV_NONE;
static volatile bool    ovDec   = false;    /* a decoder of the area runs  */
static volatile bool    ovSat   = false;    /* the satellites hold it      */

uint8_t rm08_ovOfDecoder(uint8_t kind)
{
    switch(kind)
    {
        case DEC_SSTV:   return RM08_OV_SSTV;
        case DEC_POCSAG: return RM08_OV_POCSAG;
        case DEC_SONDE:  return RM08_OV_SONDE;
        case DEC_ISM:    return RM08_OV_ISM;
        case DEC_MARINE: return RM08_OV_MARINE;
        case DEC_ACARS:  return RM08_OV_ACARS;
        case DEC_FT8:
        case DEC_FT4:
        case DEC_CW:
        case DEC_RTTY:
        case DEC_HFAPRS: return RM08_OV_HF;
        default:         return RM08_OV_NONE;  /* SARSAT, APRS: in the flash */
    }
}

/* under ovMtx */
static void ovCopy(uint8_t id)
{
    if(ovNow == id) return;
    ovNow = RM08_OV_NONE;
    memcpy(_ov_vma, ovSpan[id].from, (size_t) (ovSpan[id].to - ovSpan[id].from));
    __DSB();
    __ISB();
    ovNow = id;
}

bool rm08_ovDecoderBegin(uint8_t id)
{
    if((id == RM08_OV_NONE) || (id >= RM08_OV_COUNT)) return true;
    pthread_mutex_lock(&ovMtx);
    bool ok = !ovSat;
    if(ok)
    {
        ovCopy(id);
        ovDec = true;
    }
    pthread_mutex_unlock(&ovMtx);
    return ok;
}

void rm08_ovDecoderEnd(void)
{
    ovDec = false;
}

bool rm08_ovSatTry(void)
{
    pthread_mutex_lock(&ovMtx);
    ovSat = true;                           /* no decoder of the area starts */
    bool ok = !ovDec;
    if(ok) ovCopy(RM08_OV_SAT);
    pthread_mutex_unlock(&ovMtx);
    return ok;
}

void rm08_ovSatRelease(void)
{
    ovSat = false;
}

bool rm08_ovIs(uint8_t id)
{
    return ovNow == id;
}

uint32_t rm08_ovCheck(uint8_t *id, uint32_t *bytes)
{
    uint8_t g = ovNow;
    *id    = g;
    *bytes = 0;
    if((g == RM08_OV_NONE) || (g >= RM08_OV_COUNT)) return 0;
    uint32_t n = (uint32_t) (ovSpan[g].to - ovSpan[g].from);
    *bytes = n;
    uint32_t bad = 0;
    const uint32_t *r = (const uint32_t *) _ov_vma, *f = (const uint32_t *) ovSpan[g].from;
    for(uint32_t i = 0; i < n / 4u; i++) if(r[i] != f[i]) bad++;
    return bad;
}

/*
 * RM-08 (2026-12-14): the cause of a reboot by a fault (HardFault,
 * MemManage, BusFault, UsageFault, or a kernel error), kept in registers of
 * the battery domain -- BPR DT31..DT39, which a reset leaves alone -- and
 * shown on the power-on screen of the next start: the radio rebooted in the
 * ACARS mode and nothing said where. Written by the fault handlers of the
 * kernel (interrupts_cortexMx.cpp, error.cpp) just before the reset.
 */
#define BPR_DT(n)  (*(volatile uint32_t *) (0x40006C40u + ((n) - 11u) * 4u))
#define CRM_APB1EN (*(volatile uint32_t *) 0x4002101Cu)
#define PWR_CTRL   (*(volatile uint32_t *) 0x40007000u)
#define SCB_CFSR_  (*(volatile uint32_t *) 0xE000ED28u)
#define SCB_MMFAR_ (*(volatile uint32_t *) 0xE000ED34u)
#define SCB_BFAR_  (*(volatile uint32_t *) 0xE000ED38u)

static void bprOpen(void)
{
    CRM_APB1EN |= (1u << 28) | (1u << 27);      /* PWR, BPR clocks */
    (void) CRM_APB1EN;
    PWR_CTRL   |= (1u << 8);                    /* battery domain writable */
}

static void bprPut32(uint8_t n, uint32_t v)
{
    BPR_DT(n)      = v >> 16;
    BPR_DT(n + 1u) = v & 0xFFFFu;
}

static uint32_t bprGet32(uint8_t n)
{
    return ((BPR_DT(n) & 0xFFFFu) << 16) | (BPR_DT(n + 1u) & 0xFFFFu);
}

/* the main stack pointer and EXC_RETURN at the entry of a fault handler
 * (interrupts_cortexMx.cpp, RM08_CAPTURE) */
volatile uint32_t rm08_exc[2];

/* kind 1 HardFault, 2 MemManage, 3 BusFault, 4 UsageFault, 5 kernel error
 * (code: its number). The frame of the faulting code: on the thread stack
 * (PSP) when the fault came from a thread, else on the main stack, and then
 * the interrupt that ran (its number + 1, from the active bits) */
void rm08_faultNote(uint32_t kind, uint32_t code)
{
    uint32_t psp, sp, pc = 0, lr = 0, irq = 0;
    __asm volatile("mrs %0, psp" : "=r"(psp));
    bool fromThread = (kind == 5) || ((rm08_exc[1] & 4u) != 0);
    sp = fromThread ? psp : rm08_exc[0];
    if((sp >= 0x20000000u) && (sp < 0x20038000u - 32u) && ((sp & 3u) == 0))
    {
        const uint32_t *f = (const uint32_t *) sp;
        pc = f[6];
        lr = f[5];
    }
    if(!fromThread)
        for(uint32_t w = 0; (w < 3u) && (irq == 0); w++)
        {
            uint32_t a = *(volatile uint32_t *) (0xE000E300u + 4u * w);    /* NVIC IABR */
            for(uint32_t b = 0; b < 32u; b++)
                if(a & (1u << b)) { irq = 32u * w + b + 1u; break; }
        }
    uint32_t cfsr = SCB_CFSR_;
    uint32_t addr = (kind == 5) ? code : ((cfsr & 0x8000u) ? SCB_BFAR_ :
                                          ((cfsr & 0x80u) ? SCB_MMFAR_ : 0));
    bprOpen();
    bprPut32(32, pc);
    bprPut32(34, lr);
    bprPut32(36, cfsr);
    bprPut32(38, addr);
    BPR_DT(40) = fromThread ? 0xA5A5u : (irq & 0xFFu);
    BPR_DT(31) = 0xFA00u | (kind & 0xFFu);
}

static char rm08Fault[64];

/* at the start: the record of the last fault as a line of text, once (the
 * record is cleared); "" when there is none */
const char *rm08_faultText(void)
{
    static bool done = false;
    if(done) return rm08Fault;
    done = true;
    bprOpen();
    uint32_t tag = BPR_DT(31) & 0xFFFFu;
    if((tag & 0xFF00u) != 0xFA00u) return rm08Fault;
    static const char *const nm[6] = { "?", "HardFault", "MemManage", "BusFault", "UsageFault", "Erreur" };
    uint8_t k = (uint8_t) (tag & 0xFFu);
    uint16_t ctx = (uint16_t) (BPR_DT(40) & 0xFFFFu);
    char where[8];
    if(ctx == 0xA5A5u) snprintf(where, sizeof(where), "T");
    else               snprintf(where, sizeof(where), "I%u", (unsigned) ((ctx != 0) ? ctx - 1u : 0u));
    snprintf(rm08Fault, sizeof(rm08Fault), "%s %s PC %08lX LR %08lX C %08lX A %08lX",
             nm[(k < 6) ? k : 0], where, (unsigned long) bprGet32(32), (unsigned long) bprGet32(34),
             (unsigned long) bprGet32(36), (unsigned long) bprGet32(38));
    BPR_DT(31) = 0;
    return rm08Fault;
}
