/*
 * Minimal device header for the Artery AT32F403A of the Radtel RM-08
 * (Cortex-M4F, 1 MB flash, 96 KB SRAM in the default option bytes). Its
 * peripherals keep the STM32F103 register layout (GPIO CRL/CRH, ADC, DAC,
 * USART, timers), so the drivers of the RD-55 (AIR32F103) run on it; the clock
 * controller differs (CRM: PLL up to x64, auto step, MISC registers).
 *
 * The firmware is built for the Cortex-M3 instruction set like the RD-55 one
 * (the M4 runs it as is), the FPU stays off.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef AT32F403A_H
#define AT32F403A_H

#ifdef __cplusplus
extern "C" {
#endif

#define __CM3_REV              0x0200
#define __MPU_PRESENT          0
#define __NVIC_PRIO_BITS       4
#define __Vendor_SysTickConfig 0

/* Interrupt numbers: the STM32F103 XL-density list, the same up to 59 */
typedef enum IRQn
{
    NonMaskableInt_IRQn   = -14,
    MemoryManagement_IRQn = -12,
    BusFault_IRQn         = -11,
    UsageFault_IRQn       = -10,
    SVCall_IRQn           = -5,
    DebugMonitor_IRQn     = -4,
    PendSV_IRQn           = -2,
    SysTick_IRQn          = -1,
    WWDG_IRQn = 0, PVD_IRQn, TAMPER_IRQn, RTC_IRQn, FLASH_IRQn, RCC_IRQn,
    EXTI0_IRQn, EXTI1_IRQn, EXTI2_IRQn, EXTI3_IRQn, EXTI4_IRQn,
    DMA1_Channel1_IRQn, DMA1_Channel2_IRQn, DMA1_Channel3_IRQn,
    DMA1_Channel4_IRQn, DMA1_Channel5_IRQn, DMA1_Channel6_IRQn,
    DMA1_Channel7_IRQn, ADC1_2_IRQn, USB_HP_CAN1_TX_IRQn,
    USB_LP_CAN1_RX0_IRQn, CAN1_RX1_IRQn, CAN1_SCE_IRQn, EXTI9_5_IRQn,
    TIM1_BRK_IRQn, TIM1_UP_IRQn, TIM1_TRG_COM_IRQn, TIM1_CC_IRQn,
    TIM2_IRQn, TIM3_IRQn, TIM4_IRQn, I2C1_EV_IRQn, I2C1_ER_IRQn,
    I2C2_EV_IRQn, I2C2_ER_IRQn, SPI1_IRQn, SPI2_IRQn, USART1_IRQn,
    USART2_IRQn, USART3_IRQn, EXTI15_10_IRQn, RTCAlarm_IRQn,
    USBWakeUp_IRQn, TIM8_BRK_IRQn, TIM8_UP_IRQn, TIM8_TRG_COM_IRQn,
    TIM8_CC_IRQn, ADC3_IRQn, FSMC_IRQn, SDIO_IRQn, TIM5_IRQn, SPI3_IRQn,
    UART4_IRQn, UART5_IRQn, TIM6_IRQn, TIM7_IRQn, DMA2_Channel1_IRQn,
    DMA2_Channel2_IRQn, DMA2_Channel3_IRQn, DMA2_Channel4_5_IRQn
} IRQn_Type;

#include "core_cm3.h"
#include <stdint.h>

typedef struct
{
    __IO uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR;
} GPIO_TypeDef;

/* IOMUX: the STM32F103 AFIO, then the Artery remap registers REMAP2 (0x1C)
 * to REMAP7 (0x30); TMR3 is remapped in REMAP4 bits 11:8, SWJ in REMAP7
 * bits 18:16 (Artery library, IOMUX_MAKE_VALUE) */
typedef struct
{
    __IO uint32_t EVCR, MAPR, EXTICR[4], RESERVED0, MAPR2, REMAP3, REMAP4,
                  REMAP5, REMAP6, REMAP7;
} AFIO_TypeDef;

/* CRM, at the RCC address: the STM32F103 registers, then MISC1 (0x30),
 * MISC2 (0x50) and MISC3 (0x54, auto step of the clock switch in bits 5:4) */
typedef struct
{
    __IO uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR,
                  APB1ENR, BDCR, CSR, AHBRSTR, RESERVED0, MISC1,
                  RESERVED1[7], MISC2, MISC3;
} RCC_TypeDef;

typedef struct
{
    __IO uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR;
} USART_TypeDef;

typedef struct
{
    __IO uint32_t CR1, CR2, SR, DR, CRCPR, RXCRCR, TXCRCR, I2SCFGR, I2SPR;
} SPI_TypeDef;

typedef struct
{
    __IO uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT,
                  PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR, DCR, DMAR;
} TIM_TypeDef;

typedef struct
{
    __IO uint32_t SR, CR1, CR2, SMPR1, SMPR2, JOFR1, JOFR2, JOFR3, JOFR4,
                  HTR, LTR, SQR1, SQR2, SQR3, JSQR, JDR1, JDR2, JDR3, JDR4,
                  DR;
} ADC_TypeDef;

typedef struct
{
    __IO uint32_t CR, SWTRIGR, DHR12R1, DHR12L1, DHR8R1, DHR12R2, DHR12L2,
                  DHR8R2, DHR12RD, DHR12LD, DHR8RD, DOR1, DOR2;
} DAC_TypeDef;

typedef struct
{
    __IO uint32_t KR, PR, RLR, SR;
} IWDG_TypeDef;

/* Flash controller: PSR bit 4 = NZW_BST, faster reads of the flash beyond
 * the zero wait area (the first 256 KB) */
typedef struct
{
    __IO uint32_t PSR;
} FLASH_TypeDef;

#define TIM2   ((TIM_TypeDef *)   0x40000000)
#define TIM3   ((TIM_TypeDef *)   0x40000400)
#define TIM4   ((TIM_TypeDef *)   0x40000800)
#define TIM5   ((TIM_TypeDef *)   0x40000C00)
#define TIM6   ((TIM_TypeDef *)   0x40001000)
#define TIM7   ((TIM_TypeDef *)   0x40001400)
#define IWDG   ((IWDG_TypeDef *)  0x40003000)
#define SPI2   ((SPI_TypeDef *)   0x40003800)
#define SPI3   ((SPI_TypeDef *)   0x40003C00)
#define USART2 ((USART_TypeDef *) 0x40004400)
#define USART3 ((USART_TypeDef *) 0x40004800)
#define UART4  ((USART_TypeDef *) 0x40004C00)
#define DAC    ((DAC_TypeDef *)   0x40007400)
#define AFIO   ((AFIO_TypeDef *)  0x40010000)
#define GPIOA  ((GPIO_TypeDef *)  0x40010800)
#define GPIOB  ((GPIO_TypeDef *)  0x40010C00)
#define GPIOC  ((GPIO_TypeDef *)  0x40011000)
#define GPIOD  ((GPIO_TypeDef *)  0x40011400)
#define GPIOE  ((GPIO_TypeDef *)  0x40011800)
#define ADC1   ((ADC_TypeDef *)   0x40012400)
#define ADC2   ((ADC_TypeDef *)   0x40012800)
#define USART1 ((USART_TypeDef *) 0x40013800)
#define RCC    ((RCC_TypeDef *)   0x40021000)
#define FLASH  ((FLASH_TypeDef *) 0x40022000)

/* RCC (CRM) enable bits */
#define RCC_APB2ENR_AFIOEN   (1u << 0)
#define RCC_APB2ENR_IOPAEN   (1u << 2)
#define RCC_APB2ENR_IOPBEN   (1u << 3)
#define RCC_APB2ENR_IOPCEN   (1u << 4)
#define RCC_APB2ENR_IOPDEN   (1u << 5)
#define RCC_APB2ENR_IOPEEN   (1u << 6)
#define RCC_APB2ENR_ADC1EN   (1u << 9)
#define RCC_APB2ENR_ADC2EN   (1u << 10)
#define RCC_APB2ENR_USART1EN (1u << 14)
#define RCC_APB1ENR_TIM2EN   (1u << 0)
#define RCC_APB1ENR_TIM3EN   (1u << 1)
#define RCC_APB1ENR_TIM4EN   (1u << 2)
#define RCC_APB1ENR_TIM5EN   (1u << 3)
#define RCC_APB1ENR_TIM6EN   (1u << 4)
#define RCC_APB1ENR_TIM7EN   (1u << 5)
#define RCC_APB1ENR_SPI2EN   (1u << 14)
#define RCC_APB1ENR_USART3EN (1u << 18)
#define RCC_APB1ENR_UART4EN  (1u << 19)
#define RCC_APB1ENR_DACEN    (1u << 29)

/*
 * ADC control register 2: on the AT32F403A a conversion is started by the
 * software trigger (OCSWTRG, the SWSTART of the STM32F103) with the trigger
 * selection at 111 and the trigger enabled, never by writing ADON again (the
 * AIR32F103 of the RD-55 accepts that, the AT32 does not: the RD-55 code
 * waited forever for its first battery reading).
 */
#define ADC_CR2_ADON     (1u << 0)
#define ADC_CR2_CAL      (1u << 2)
#define ADC_CR2_RSTCAL   (1u << 3)
#define ADC_CR2_SWTRIG   ((7u << 17) | (1u << 20))  /* software trigger selected */
#define ADC_CR2_SWSTART  (1u << 22)

extern uint32_t SystemCoreClock;   /* core clock, Hz */
void SystemInit(void);
void SystemCoreClockUpdate(void);

/* Legacy CMSIS names used by the Miosix Cortex-M3 port */
#define SysTick_CTRL_ENABLE    SysTick_CTRL_ENABLE_Msk
#define SysTick_CTRL_TICKINT   SysTick_CTRL_TICKINT_Msk
#define SysTick_CTRL_CLKSOURCE SysTick_CTRL_CLKSOURCE_Msk
#define SCB_CCR_DIV_0_TRP      SCB_CCR_DIV_0_TRP_Msk
#define SCB_SHCSR_MEMFAULTENA  SCB_SHCSR_MEMFAULTENA_Msk
#define SCB_SHCSR_BUSFAULTENA  SCB_SHCSR_BUSFAULTENA_Msk
#define SCB_SHCSR_USGFAULTENA  SCB_SHCSR_USGFAULTENA_Msk
#define SCB_ICSR_PENDSVSET     SCB_ICSR_PENDSVSET_Msk

#ifdef __cplusplus
}
#endif

#endif /* AT32F403A_H */
