/*
 * Minimal device header for the AIR32F103 / MH2103A (STM32F103 register
 * compatible, Cortex-M3, no FPU) found in the Baofeng RD-55 Pro, marked
 * XL9951Q. Only the peripherals used by the RD-55 target are described.
 */
#ifndef AIR32F103_H
#define AIR32F103_H

#ifdef __cplusplus
extern "C" {
#endif

#define __CM3_REV              0x0200
#define __MPU_PRESENT          0
#define __NVIC_PRIO_BITS       4
#define __Vendor_SysTickConfig 0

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

typedef struct
{
    __IO uint32_t EVCR, MAPR, EXTICR[4], RESERVED0, MAPR2;
} AFIO_TypeDef;

typedef struct
{
    __IO uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR,
                  APB1ENR, BDCR, CSR;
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

#define TIM2   ((TIM_TypeDef *)   0x40000000)
#define TIM3   ((TIM_TypeDef *)   0x40000400)
#define TIM4   ((TIM_TypeDef *)   0x40000800)
#define IWDG   ((IWDG_TypeDef *)  0x40003000)
#define SPI2   ((SPI_TypeDef *)   0x40003800)
#define SPI3   ((SPI_TypeDef *)   0x40003C00)
#define USART2 ((USART_TypeDef *) 0x40004400)
#define USART3 ((USART_TypeDef *) 0x40004800)
#define DAC    ((DAC_TypeDef *)   0x40007400)
#define AFIO   ((AFIO_TypeDef *)  0x40010000)
#define GPIOA  ((GPIO_TypeDef *)  0x40010800)
#define GPIOB  ((GPIO_TypeDef *)  0x40010C00)
#define GPIOC  ((GPIO_TypeDef *)  0x40011000)
#define GPIOD  ((GPIO_TypeDef *)  0x40011400)
#define ADC1   ((ADC_TypeDef *)   0x40012400)
#define USART1 ((USART_TypeDef *) 0x40013800)
#define RCC    ((RCC_TypeDef *)   0x40021000)

/* RCC enable bits */
#define RCC_APB2ENR_AFIOEN   (1u << 0)
#define RCC_APB2ENR_IOPAEN   (1u << 2)
#define RCC_APB2ENR_IOPBEN   (1u << 3)
#define RCC_APB2ENR_IOPCEN   (1u << 4)
#define RCC_APB2ENR_IOPDEN   (1u << 5)
#define RCC_APB2ENR_ADC1EN   (1u << 9)
#define RCC_APB2ENR_USART1EN (1u << 14)
#define RCC_APB1ENR_TIM2EN   (1u << 0)
#define RCC_APB1ENR_TIM3EN   (1u << 1)
#define RCC_APB1ENR_SPI2EN   (1u << 14)
#define RCC_APB1ENR_DACEN    (1u << 29)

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

#endif /* AIR32F103_H */
