/***************************************************************************
 *   Baofeng RD-55 Pro (BF_5RH, hardware v1_0_4) pin map.                  *
 *   Pins found by analysis of the stock firmware 2.0.9 and checked on the *
 *   radio; names follow the STM32F103 numbering.                          *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#ifndef PINMAP_H
#define PINMAP_H

#include <air32f103.h>

/* Display: ST7735S, 160x128, on SPI2 (write only) */
#define LCD_CLK        GPIOB, 13
#define LCD_DAT        GPIOB, 15
#define LCD_CS         GPIOB, 12
#define LCD_DC         GPIOA, 12
#define LCD_RST        GPIOA, 8

/* Backlight of display and keypad: enable low, level on DAC channel 2 */
#define LCD_BKLIGHT_EN GPIOD, 2
#define LCD_BKLIGHT_AN GPIOA, 5

/* Keypad matrix */
#define KBD_ROW1       GPIOC, 1
#define KBD_ROW2       GPIOC, 2
#define KBD_ROW3       GPIOC, 3
#define KBD_ROW4       GPIOC, 4
#define KBD_ROW5       GPIOC, 5
#define KBD_COL1       GPIOC, 6
#define KBD_COL2       GPIOC, 7
#define KBD_COL3       GPIOC, 8
#define KBD_COL4       GPIOC, 9

/* PTT, active low, shared with the serial RX of the K plug */
#define PTT_SW         GPIOA, 10
#define UART_TX        GPIOA, 9

/* FD6818 transceiver (BK4819 registers), bit-banged I2C at address 0x71 */
#define RADIO_SDA      GPIOC, 15
#define RADIO_SCL      GPIOA, 14
#define PA_SUPPLY      GPIOA, 1      /* power amplifier supply, active high */

/* Audio */
#define AUDIO_SPK_EN   GPIOC, 13     /* speaker amplifier, active high      */
#define AUDIO_FILTER   GPIOB, 8      /* attenuates the speaker audio        */
#define AOUT_TX_AUDIO  GPIOA, 4      /* DAC channel 1: MCU audio to the modulator */
#define AUDIO_SRC_SEL  GPIOB, 1      /* high: normal; low while the MCU plays audio */
#define AIN_RX_AUDIO   GPIOB, 0      /* ADC channel 8: FD6818 audio output  */
#define AIN_RX_AUDIO2  GPIOA, 0      /* ADC channel 0: attenuated copy      */
#define AIN_VOLUME     GPIOA, 6      /* ADC channel 6: volume potentiometer */
#define AIN_VBAT       GPIOC, 0      /* ADC channel 10: battery voltage     */
#define DAC_AUDIO      GPIOA, 4      /* DAC channel 1: tones                */

/* External SPI flash, 16 Mbit: configuration and calibration, read only here */
#define FLASH_CLK      GPIOB, 3
#define FLASH_SDI      GPIOB, 4      /* MISO */
#define FLASH_SDO      GPIOB, 5      /* MOSI */
#define FLASH_CS       GPIOA, 15

/* Misc */
#define TORCH_LED      GPIOA, 7
#define GPS_PWR        GPIOB, 6
#define GPS_TX         GPIOA, 2      /* USART2, 9600 baud */
#define GPS_RX         GPIOA, 3
#define BT_PWR         GPIOB, 7      /* probable */
#define BT_TX          GPIOB, 10     /* USART3, 19200 baud in the stock firmware */
#define BT_RX          GPIOB, 11
#define FM_RADIO_EN    GPIOB, 14     /* broadcast FM receiver */

#endif /* PINMAP_H */
