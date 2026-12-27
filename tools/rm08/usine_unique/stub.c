/*
 * RM-08: way back to the Radtel firmware in ONE file. This code is added at
 * the end of the Radtel image and takes its reset vector (rm08_usine_unique.py).
 *
 * At each start: if the processor is in its 96 KB mode, as it left the
 * factory, it jumps straight to the Radtel firmware, nothing touched. If it
 * is in the 224 KB mode our firmware sets (option byte EOPB0), where the
 * Radtel firmware stays dark, it first puts the 96 KB back -- the user system
 * data erased, every other valid byte written back, EOPB0 left erased -- and
 * restarts. Same procedure and same rule for the access protection as the
 * "factory return" image (platform.c, RM08_FACTORY_RETURN, checked on a radio
 * on 2026-12-18): the FAP byte is NEVER written when the protection is on
 * (writing 0xA5 would erase the whole flash, bootloader included).
 *
 * Position independent: no data, no absolute address of its own.
 */
#include <stdint.h>

#define REG(a)      (*(volatile uint32_t *) (a))
#define FLS(o)      REG(0x40022000u + (o))
#define FLS_UNLOCK  FLS(0x04)
#define FLS_USDUNL  FLS(0x08)
#define FLS_STS     FLS(0x0C)
#define FLS_CTRL    FLS(0x10)
#define FLS_USD     FLS(0x1C)
#define USDW(i)     (*(volatile uint16_t *) (0x1FFFF800u + 2u * (i)))
#define USD_EOPB0   8
#define RCC_APB2ENR REG(0x40021018u)
#define GPIOC_CRL   REG(0x40011000u)
#define GPIOC_CRH   REG(0x40011004u)
#define GPIOC_ODR   REG(0x4001100Cu)
#define GPIOC_BSRR  REG(0x40011010u)
#define GPIOC_BRR   REG(0x40011014u)
#define SCB_AIRCR   REG(0xE000ED0Cu)

static int usdValid(uint16_t w) { return (uint8_t) (w >> 8) == (uint8_t) ~(uint8_t) w; }

static int flsWait(void)
{
    for(uint32_t t = 0; t < 40000000u; t++)
        if((FLS_STS & 1u) == 0) return (FLS_STS & 0x14u) == 0;     /* no PRGMERR / EPPERR */
    return 0;
}

static int usdProgram(uint8_t index, uint8_t value)
{
    FLS_CTRL |= (1u << 4);                          /* USDPRGM */
    USDW(index) = value;
    int ok = flsWait();
    FLS_CTRL &= ~(1u << 4);
    return ok;
}

void stub_main(void)
{
    uint16_t e = USDW(USD_EOPB0);
    if(!(usdValid(e) && ((e & 1u) == 0))) return;   /* 96 KB: the Radtel firmware */

    /* the supply latch (PC15 high): the radio is switched on by a push key,
     * and this takes longer than a short press; backlight (PC6) on, LEDs
     * (PC13 red, PC14 green) off */
    RCC_APB2ENR |= 1u << 4;
    (void) RCC_APB2ENR;
    GPIOC_BSRR = 1u << 15;
    GPIOC_CRH  = (GPIOC_CRH & 0x0FFFFFFFu) | 0x20000000u;
    GPIOC_BRR  = (1u << 13) | (1u << 14);
    GPIOC_BSRR = 1u << 6;
    GPIOC_CRL  = (GPIOC_CRL & 0xF0FFFFFFu) | 0x02000000u;
    GPIOC_CRH  = (GPIOC_CRH & 0xF00FFFFFu) | 0x02200000u;

    int      fapOn = (FLS_USD & 2u) != 0;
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
    __asm volatile("cpsid i");
    FLS_UNLOCK = 0x45670123u; FLS_UNLOCK = 0xCDEF89ABu;
    FLS_USDUNL = 0x45670123u; FLS_USDUNL = 0xCDEF89ABu;
    for(uint32_t t = 0; (t < 1000000u) && !(FLS_CTRL & (1u << 9)); t++) ;
    int ok = (FLS_CTRL & (1u << 9)) != 0;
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
        SCB_AIRCR = 0x05FA0004u;                    /* restart: the option bytes load at reset */
        while(1) ;
    }
    /* the write failed: red LED blinking, for ever (switch off by removing
     * the supply, then send a firmware again with EXIT + BAND) */
    for(uint32_t n = 0; ; n++)
        if((n & 0x1FFFFu) == 0) GPIOC_ODR ^= 1u << 13;
}
