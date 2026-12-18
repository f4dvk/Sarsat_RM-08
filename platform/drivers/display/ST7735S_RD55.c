/***************************************************************************
 *   ST7735S display and backlight of the Baofeng RD-55 Pro.               *
 *                                                                         *
 *   160x128, RGB565, SPI2 in transmit-only master mode. Initialisation    *
 *   sequence taken from the stock firmware (function 0x0801501C); the     *
 *   memory access control value differs, the stock one giving an          *
 *   upside-down picture with this pixel order.                            *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include <core/fb_palette.h>
#include <stdbool.h>
#include <interfaces/display.h>
#include <interfaces/delays.h>
#include <peripherals/gpio.h>
#include <hwconfig.h>

#pragma GCC optimize("O2")

static inline void spiSend(uint8_t byte)
{
    while((SPI2->SR & (1 << 1)) == 0) ;     /* wait TXE */
    *((volatile uint8_t *) &SPI2->DR) = byte;
}

static inline void spiFlush()
{
    while((SPI2->SR & (1 << 1)) == 0) ;
    while((SPI2->SR & (1 << 7)) != 0) ;     /* wait not BSY */
}

static void sendCommand(uint8_t cmd)
{
    spiFlush();
    gpio_clearPin(LCD_DC);
    spiSend(cmd);
    spiFlush();
    gpio_setPin(LCD_DC);
}

static void setWindow(uint8_t y0, uint8_t y1)
{
    sendCommand(0x2A);
    spiSend(0); spiSend(0);
    spiSend(0); spiSend(CONFIG_SCREEN_WIDTH - 1);
    sendCommand(0x2B);
    spiSend(0); spiSend(y0);
    spiSend(0); spiSend(y1);
    sendCommand(0x2C);
}

void display_init()
{
    static const uint8_t initSeq[] =
    {
        0xB1, 3, 0x05, 0x3C, 0x3C,
        0xB2, 3, 0x05, 0x3C, 0x3C,
        0xB3, 6, 0x05, 0x3C, 0x3C, 0x05, 0x3C, 0x3C,
        0xB4, 1, 0x03,
        0xC0, 3, 0xA4, 0x04, 0x84,
        0xC1, 1, 0xC1,
        0xC2, 2, 0x0D, 0x00,
        0xC3, 2, 0x8D, 0x2A,
        0xC4, 2, 0x8D, 0xEE,
        0xC5, 1, 0x0C,
        0x36, 1, 0x60,
        0xE0, 16, 0x0B, 0x21, 0x0C, 0x16, 0x2E, 0x27, 0x1F, 0x25,
                  0x25, 0x24, 0x2C, 0x38, 0x00, 0x03, 0x00, 0x10,
        0xE1, 16, 0x0E, 0x1E, 0x0E, 0x18, 0x33, 0x2D, 0x28, 0x2A,
                  0x28, 0x26, 0x2F, 0x3C, 0x00, 0x05, 0x05, 0x10,
        0x35, 1, 0x00,
        0x3A, 1, 0x05,
        0
    };

    gpio_setPin(LCD_CS);
    gpio_setMode(LCD_CS, OUTPUT);
    gpio_setMode(LCD_DC, OUTPUT);
    gpio_setPin(LCD_RST);
    gpio_setMode(LCD_RST, OUTPUT);
    gpio_setMode(LCD_CLK, ALTERNATE);
    gpio_setMode(LCD_DAT, ALTERNATE);

    /* SPI2 on APB1 (64 MHz): master, 8 bit, mode 0, 16 MHz */
    RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
    SPI2->CR1 = (1 << 9) | (1 << 8)         /* software slave management */
              | (1 << 2)                    /* master                    */
              | (1 << 3);                   /* clock = PCLK1 / 4         */
    SPI2->CR1 |= (1 << 6);                  /* enable                    */

    /* Backlight: off until the first setBacklightLevel() */
    gpio_setPin(LCD_BKLIGHT_EN);
    gpio_setMode(LCD_BKLIGHT_EN, OUTPUT);
    gpio_setMode(LCD_BKLIGHT_AN, ANALOG);
    RCC->APB1ENR |= RCC_APB1ENR_DACEN;
    DAC->CR      |= (1 << 16);              /* channel 2 enabled */
    DAC->DHR12R2  = 0;

    gpio_setPin(LCD_RST);
    delayMs(20);
    gpio_clearPin(LCD_RST);
    delayMs(200);
    gpio_setPin(LCD_RST);
    delayMs(20);

    gpio_clearPin(LCD_CS);
    sendCommand(0x11);                      /* sleep out */
    delayMs(120);

    for(const uint8_t *p = initSeq; *p != 0; )
    {
        sendCommand(*p++);
        for(uint8_t n = *p++; n > 0; n--) spiSend(*p++);
    }

    sendCommand(0x29);                      /* display on */
    spiFlush();
    gpio_setPin(LCD_CS);
}

void display_terminate()
{
    display_setBacklightLevel(0);
    gpio_clearPin(LCD_CS);
    sendCommand(0x10);                      /* sleep in */
    spiFlush();
    gpio_setPin(LCD_CS);
}

/*
 * Only the rows that changed since the last call go to the panel: sending
 * the whole screen takes 20 ms of SPI time, most frames change a few rows.
 * A row is compared through a 32-bit hash of its pixels.
 */
static uint32_t rowHash[CONFIG_SCREEN_HEIGHT];
static bool     hashValid = false;
/* rows on the panel in full colour (display_directRow), not from the palette */
static uint8_t  directRows[(CONFIG_SCREEN_HEIGHT + 7) / 8];

static uint32_t hashOf(const uint8_t *row)
{
    const uint32_t *w = (const uint32_t *) row;
    uint32_t h = 2166136261u;
    for(uint8_t i = 0; i < CONFIG_SCREEN_WIDTH / 4; i++)
        h = (h ^ w[i]) * 16777619u;
    return h;
}

static void sendRows(uint8_t startRow, uint8_t endRow, const uint8_t *fb)
{
    /* One byte per pixel, the index of a colour of the palette */
    const uint8_t *pix = fb + (startRow * CONFIG_SCREEN_WIDTH);
    uint32_t count = (endRow - startRow + 1) * CONFIG_SCREEN_WIDTH;

    setWindow(startRow, endRow);
    for(uint16_t y = startRow; y <= endRow; y++)
        directRows[y >> 3] &= (uint8_t) ~(1 << (y & 7));

    /* The panel takes the most significant byte first. */
    for(; count > 0; count--)
    {
        uint16_t v = fbPalette[*pix++];
        spiSend(v >> 8);
        spiSend(v & 0xFF);
    }

    spiFlush();
}

void display_renderRows(uint8_t startRow, uint8_t endRow, void *fb)
{
    if(endRow >= CONFIG_SCREEN_HEIGHT) endRow = CONFIG_SCREEN_HEIGHT - 1;
    if(startRow > endRow) return;

    const uint8_t *pix = (const uint8_t *) fb;
    int16_t first = -1;

    gpio_clearPin(LCD_CS);

    for(uint16_t y = startRow; y <= endRow; y++)
    {
        uint32_t h = hashOf(pix + y * CONFIG_SCREEN_WIDTH);

        bool changed = (!hashValid) || (h != rowHash[y]);
        rowHash[y] = h;

        if(changed && (first < 0)) first = (int16_t) y;
        if(!changed && (first >= 0))
        {
            sendRows((uint8_t) first, (uint8_t) (y - 1), pix);
            first = -1;
        }
    }
    if(first >= 0) sendRows((uint8_t) first, endRow, pix);

    if((startRow == 0) && (endRow == CONFIG_SCREEN_HEIGHT - 1)) hashValid = true;

    gpio_setPin(LCD_CS);
}

/*
 * Full colour rows. The framebuffer row holds the nearest palette indexes:
 * its hash is kept as for a rendered row, so that the next render leaves the
 * row alone until something else draws on it.
 */
bool display_directWanted(uint8_t row, const void *fb, bool ifChanged)
{
    if(row >= CONFIG_SCREEN_HEIGHT) return false;
    if(!ifChanged || !hashValid) return true;
    if((directRows[row >> 3] & (1 << (row & 7))) == 0) return true;
    return hashOf((const uint8_t *) fb + row * CONFIG_SCREEN_WIDTH) != rowHash[row];
}

void display_directRow(uint8_t row, const uint16_t *pix, const void *fb)
{
    if(row >= CONFIG_SCREEN_HEIGHT) return;

    gpio_clearPin(LCD_CS);
    setWindow(row, row);
    for(uint16_t x = 0; x < CONFIG_SCREEN_WIDTH; x++)
    {
        spiSend(pix[x] >> 8);
        spiSend(pix[x] & 0xFF);
    }
    spiFlush();
    gpio_setPin(LCD_CS);

    rowHash[row] = hashOf((const uint8_t *) fb + row * CONFIG_SCREEN_WIDTH);
    directRows[row >> 3] |= (uint8_t) (1 << (row & 7));
}

void display_render(void *fb)
{
    display_renderRows(0, CONFIG_SCREEN_HEIGHT - 1, fb);
}

void display_setContrast(uint8_t contrast)
{
    (void) contrast;
}

/*
 * Backlight of display and keypad: enable line low, brightness set by the
 * voltage on DAC channel 2. The stock firmware uses 0x708 to 0x960 for its
 * four levels and 0xFFF above (function 0x0800BD00).
 */
void display_setBacklightLevel(uint8_t level)
{
    if(level > 100) level = 100;

    if(level == 0)
    {
        gpio_setPin(LCD_BKLIGHT_EN);
        DAC->DHR12R2 = 0;
        return;
    }

    DAC->DHR12R2 = 0x700 + ((0xFFF - 0x700) * level) / 100;
    gpio_clearPin(LCD_BKLIGHT_EN);
}
