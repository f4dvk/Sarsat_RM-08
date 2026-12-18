/***************************************************************************
 *   GPIO driver for the AIR32F103 / MH2103A (STM32F103-style registers).  *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include <errno.h>
#include "gpio_air32f103.h"

void gpio_setMode(const void *port, const uint8_t pin, const uint16_t mode)
{
    GPIO_TypeDef *p = (GPIO_TypeDef *)(port);
    uint32_t cfg;

    switch(mode & 0xFF)
    {
        case INPUT_PULL_UP:   cfg = 0x8; p->BSRR = (1u << pin); break;
        case INPUT_PULL_DOWN: cfg = 0x8; p->BRR  = (1u << pin); break;
        case ANALOG:          cfg = 0x0; break;
        case OUTPUT:          cfg = 0x3; break;   // push-pull, 50 MHz
        case OPEN_DRAIN:
        case OPEN_DRAIN_PU:   cfg = 0x7; break;
        case ALTERNATE:       cfg = 0xB; break;
        case ALTERNATE_OD:
        case ALTERNATE_OD_PU: cfg = 0xF; break;
        case INPUT:
        default:              cfg = 0x4; break;   // floating input
    }

    uint8_t shift = (pin & 7) * 4;
    gpio_modifyCfg(p, pin >= 8, 0xFu << shift, cfg << shift);
}

static int gpioApi_mode(const struct gpioDev *dev, const uint8_t pin,
                        const uint16_t mode)
{
    if(pin > 15)
        return -EINVAL;

    gpio_setMode((void *) dev->priv, pin, mode);
    return 0;
}

static void gpioApi_set(const struct gpioDev *dev, const uint8_t pin)
{
    gpio_setPin((void *) dev->priv, pin);
}

static void gpioApi_clear(const struct gpioDev *dev, const uint8_t pin)
{
    gpio_clearPin((void *) dev->priv, pin);
}

static bool gpioApi_read(const struct gpioDev *dev, const uint8_t pin)
{
    return gpio_readPin(dev->priv, pin) != 0;
}

static const struct gpioApi gpioApi =
{
    .mode  = gpioApi_mode,
    .set   = gpioApi_set,
    .clear = gpioApi_clear,
    .read  = gpioApi_read,
};

const struct gpioDev GpioA = { .api = &gpioApi, .priv = GPIOA };
const struct gpioDev GpioB = { .api = &gpioApi, .priv = GPIOB };
const struct gpioDev GpioC = { .api = &gpioApi, .priv = GPIOC };
const struct gpioDev GpioD = { .api = &gpioApi, .priv = GPIOD };
