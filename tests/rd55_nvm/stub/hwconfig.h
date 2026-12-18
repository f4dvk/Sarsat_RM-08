#ifndef HWCONFIG_H
#define HWCONFIG_H
extern const struct gpioDev GpioA, GpioB;
#define FLASH_CLK &GpioB, 3
#define FLASH_SDI &GpioB, 4
#define FLASH_SDO &GpioB, 5
#define CONFIG_SCREEN_WIDTH 160
#define CONFIG_SCREEN_HEIGHT 128
#define CONFIG_PIX_FMT_RGB565
#endif
