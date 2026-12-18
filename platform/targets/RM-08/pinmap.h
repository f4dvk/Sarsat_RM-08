/***************************************************************************
 *   Radtel RM-08 pin map.                                                 *
 *                                                                         *
 *   From the disassembly of the stock firmwares of this radio family     *
 *   (RM-08 V0.15 included) and of open firmwares of the family, then     *
 *   checked on the radio.                                                 *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#ifndef PINMAP_H
#define PINMAP_H

#include <at32f403a.h>

/* Display: ST7789V, 320 x 240 (landscape), 8080 bus, data PD8..PD15 */
#define LCD_WR         GPIOD, 0
#define LCD_CS         GPIOD, 1
#define LCD_RST        GPIOD, 2
#define LCD_DC         GPIOD, 3
#define LCD_DATA_PORT  GPIOD          /* PD8..PD15 */

/* Backlight: PC6 (TMR3 channel 1, full remap) and PB3 */
#define LCD_BKLIGHT    GPIOC, 6

/* Keypad: four lines PC0..PC3 driven low in turn (open drain), four sense
 * inputs PD4..PD7 with pull-up; four keys go to ground with no line */
#define KBD_LINE_PORT  GPIOC           /* PC0..PC3 */
#define KBD_SENSE_PORT GPIOD           /* PD4..PD7 */
#define ENC_A          GPIOB, 4
#define ENC_B          GPIOB, 5
/* RM-08: six front keys, each on its own input, low = pressed (key scan of
 * the stock firmware, 0x08016658 of V0.15): PC0..PC4 and PE0, the push of
 * the right knob, which is also the power key. No key matrix. PA11/PA12 are
 * the USB lines: never driven. */
#define KEY_PWR        GPIOE, 0
#define ENC2_A         GPIOC, 7        /* read by the stock firmware with PC8 */
#define ENC2_B         GPIOC, 8

/* PTT, active low: the radio key and the accessory plug */
#define PTT_SW         GPIOE, 3
/* RM-08: a second PTT input. The stock firmware V0.15 transmits when PE2 or
 * PE3 is low (0x0800CA64; PC7 / PC8 too with an accessory setting): the
 * hand microphone is on PE2 (user, 2026-12-14: its LED turned red, PE3 alone
 * saw nothing) */
#define PTT_MIC        GPIOE, 2

/* Power: switch (low = on) and supply latch (high = keep the radio on) */
#define POWER_LATCH    GPIOC, 15       /* RM-08: high = radio kept on */

/* BK4829 transceivers: shared three-wire bus, one chip select each.
 * Chip A works the VHF band, chip B the UHF band and the HF segment. */
#define BK_CLK         GPIOE, 10
#define BK_DAT         GPIOE, 11
#define BK_CS_A        GPIOE, 8
#define BK_CS_B        GPIOE, 15

/* RF paths, active high, one at a time (open firmware, select_path) */
#define RF_VHF_RX      GPIOB, 0
#define RF_VHF_TX      GPIOB, 1
#define RF_UHF_RX      GPIOE, 12
#define RF_UHF_TX      GPIOE, 7
#define RF_HF_RX       GPIOE, 13
#define RF_HF_TX       GPIOE, 14
#define RF_APC         GPIOA, 5        /* DAC channel 2: PA power, 0 = off   */
/* RM-08: high for the whole transmission, low otherwise. The stock firmware
 * V0.15 sets it first when the PTT is pressed (0x0802595C, with PE4 low),
 * before the chip and the power, and clears it last (0x08025D84, after the
 * transmit path); output low from start-up (port E 0xFFF2, 0x08017088) */
#define RF_TX_EN       GPIOE, 6

/* Audio */
#define AUDIO_AMP_PWR  GPIOE, 4        /* speaker amplifier supply, high = on */
#define AUDIO_MUTE     GPIOE, 1        /* high = audio muted                  */
/* RM-08: PB3 high with every audio source of the stock firmware (its audio
 * manager 0x08023B18, events 0 / 5 on, 2 / 6 off); PE9 / PC9 route the audio
 * to the Bluetooth module (PE9 high, PE4 low on BT_CONN): low here */
#define AUDIO_SPK_EN   GPIOB, 3
#define AUDIO_BT_SEL   GPIOE, 9
#define AUDIO_BT_SEL2  GPIOC, 9
#define AUDIO_MIC_SEL  GPIOB, 8        /* low while the radio microphone is
                                        * used (no headset), high otherwise   */
#define AUDIO_DAC_SEL  GPIOC, 12       /* high: DAC 1 to the modulator        */
#define AOUT_TX_AUDIO  GPIOA, 4        /* DAC channel 1                        */
#define AIN_RX_AUDIO   GPIOA, 2        /* ADC channel 2: received audio, the
                                        * input of the stock APRS demodulator */
#define AIN_VBAT       GPIOA, 1        /* ADC channel 1: battery              */
#define AIN_VOX        GPIOA, 0        /* ADC channel 0: microphone envelope  */

/* External SPI flash (2 MB): configuration and factory calibration of the
 * stock firmware, fonts of the bootloader; SPI2 pins, bit-banged here */
#define FLASH_CS       GPIOB, 12
#define FLASH_CLK      GPIOB, 13
#define FLASH_SDI      GPIOB, 14       /* MISO */
#define FLASH_SDO      GPIOB, 15       /* MOSI */

/* Serial ports */
#define CPS_TX         GPIOC, 10       /* UART4: programming cable, console */
#define CPS_RX         GPIOC, 11
#define BT_TX          GPIOA, 9        /* USART1: Bluetooth LE module, 115200 */
#define BT_RX          GPIOA, 10
#define GPS_TX         GPIOB, 10       /* USART3: GPS receiver, 9600 */
#define GPS_RX         GPIOB, 11
#define GPS_PWR        GPIOA, 8        /* low = GPS on */

/* LEDs */
#define LED_RED        GPIOC, 13
#define LED_GREEN      GPIOC, 14

/* Lines driven by the RF board of the stock firmware, kept low */
#define RF_SCAN_LATCH  GPIOA, 7
#define FM_RESET       GPIOA, 6        /* SI4732 reset */

#endif /* PINMAP_H */
