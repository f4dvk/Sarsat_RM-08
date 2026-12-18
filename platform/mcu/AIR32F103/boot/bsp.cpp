/***************************************************************************
 *   Board support for the AIR32F103 / MH2103A of the Baofeng RD-55 Pro.   *
 *   Derived from the AT32F423 one.                                        *
 *                                                                         *
 *   SPDX-License-Identifier: GPL-3.0-or-later                             *
 ***************************************************************************/

#include <interfaces/platform.h>
#include <peripherals/gpio.h>
#include <drivers/USART1.h>
#include <interfaces/bsp.h>
#include <kernel/kernel.h>
#include <kernel/sync.h>
#include <hwconfig.h>

namespace miosix
{

//
// Initialization
//

void IRQbspInit()
{
    SystemCoreClockUpdate();

    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN
                 |  RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN
                 |  RCC_APB2ENR_IOPDEN;

    // JTAG and SWD off: PA13, PA14, PA15, PB3 and PB4 are regular I/O on this
    // board (PA14 is the FD6818 I2C clock, PB3/PB4 the external flash SPI).
    AFIO->MAPR = 0x04000000;

    // Configure SysTick
    SysTick->LOAD = SystemCoreClock / miosix::TICK_FREQ;

    // Serial console on the K plug: PA9 TX. PA10 (RX) is shared with the PTT
    // and is left to the platform code.
    gpio_setMode(GPIOA, 9, ALTERNATE);
    usart1_init(115200);
    usart1_IRQwrite("Starting system...\r\n");
}

void bspInit2()
{

}

//
// Shutdown and reboot
//

void shutdown()
{
    reboot();
}

void reboot()
{
    disableInterrupts();
    miosix_private::IRQsystemReboot();
}

} //namespace miosix
