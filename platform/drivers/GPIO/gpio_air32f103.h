/***************************************************************************
 *   GPIO driver for the AIR32F103 / MH2103A (STM32F103-style registers).  *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#ifndef GPIO_AIR32F103_H
#define GPIO_AIR32F103_H

#include <peripherals/gpio.h>
#include <air32f103.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern const struct gpioDev GpioA;
extern const struct gpioDev GpioB;
extern const struct gpioDev GpioC;
extern const struct gpioDev GpioD;

/**
 * Configure a pin. Pull-up or pull-down is selected through the output data
 * register, as on every STM32F1-style port. Alternate function numbers are
 * ignored: on this family the alternate function is fixed by the pin.
 */
void gpio_setMode(const void *port, const uint8_t pin, const uint16_t mode);

/**
 * Atomic update of a port configuration register (CRL when high is 0, CRH
 * otherwise). Several threads reconfigure pins of the same port (keypad scan,
 * radio I2C data line), so the read-modify-write must not be interrupted.
 */
static inline void gpio_modifyCfg(GPIO_TypeDef *p, const int high,
                                  const uint32_t mask, const uint32_t value)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if(high) p->CRH = (p->CRH & ~mask) | value;
    else     p->CRL = (p->CRL & ~mask) | value;
    __set_PRIMASK(primask);
}

static inline void gpio_setPin(const void *port, const uint8_t pin)
{
    ((GPIO_TypeDef *)(port))->BSRR = (1u << pin);
}

static inline void gpio_clearPin(const void *port, const uint8_t pin)
{
    ((GPIO_TypeDef *)(port))->BRR = (1u << pin);
}

static inline uint8_t gpio_readPin(const void *port, const uint8_t pin)
{
    return ((((GPIO_TypeDef *)(port))->IDR & (1u << pin)) != 0) ? 1 : 0;
}

#ifdef __cplusplus
}
#endif

#endif /* GPIO_AIR32F103_H */
