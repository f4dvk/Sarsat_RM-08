/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <kernel/scheduler/scheduler.h>
#include <kernel/queue.h>
#include <miosix.h>
#include <air32f103.h>
#include "USART1.h"

using namespace miosix;

static constexpr int rxQueueMin = 16;     //  Minimum queue size

static DynUnsyncQueue<char> rxQueue(128); // Queue for incoming data
static Thread *rxWaiting = 0;             // Thread waiting on RX
static bool rxIdle = true;                // Flag for RX idle
static FastMutex rxMutex;                 // Mutex locked during reception
static FastMutex txMutex;                 // Mutex locked during transmission

/**
 * \internal
 * Wait until all characters have been written to the serial port.
 * Needs to be callable from interrupts disabled (it is used in IRQwrite)
 */
static inline void waitSerialTxFifoEmpty()
{
    while ((USART1->SR & (1 << 6)) == 0)
        ;
}

/**
 * \internal
 * Interrupt handler function, called by USART1_IRQHandler.
 */
/* Taken first by whoever defines it (RD-55: the Bluetooth probe) */
extern "C" bool __attribute__((weak)) usart1_rxTap(char c)
{
    (void) c;
    return false;
}

void __attribute__((noinline)) usart1irqImpl()
{
    unsigned int status = USART1->SR;
    char c;

    // New character received
    if (status & (1 << 5)) {
        //Always read data, since this clears interrupt flags
        c = USART1->DR;

        //If no error put data in buffer, unless someone else takes it
        if (((status & (1 << 1)) == 0) && !usart1_rxTap(c)) {
            if (rxQueue.tryPut(c) == false) {
                /* TODO: fifo overflow */
                ;
            }
        }

        rxIdle = false;
    }

    // Idle line
    if (status & (1 << 4)) {
        c = USART1->DR; //clears interrupt flags
        rxIdle = true;
    }

    // Enough data in buffer or idle line, awake thread
    if ((status & (1 << 4)) || rxQueue.size() >= rxQueueMin) {
        if (rxWaiting) {
            rxWaiting->IRQwakeup();
            if (rxWaiting->IRQgetPriority()
                > Thread::IRQgetCurrentThread()->IRQgetPriority())
                Scheduler::IRQfindNextThread();
            rxWaiting = 0;
        }
    }
}

void __attribute__((naked)) USART1_IRQHandler()
{
    saveContext();
    asm volatile("bl _Z13usart1irqImplv");
    restoreContext();
}

void usart1_init(unsigned int baudrate)
{
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    __DSB();

    // USART1 is on APB2, which runs at the core clock on this board
    const unsigned int quot = (2 * SystemCoreClock) / baudrate;
    USART1->BRR = quot / 2 + (quot & 1);    // Round to nearest
    USART1->CR1 = (1 << 13)                 // Enable port
                | (1 << 3);                 // Transmission enabled
    // Reception stays off: PA10 is shared with the PTT key
}

void usart1_terminate()
{
    waitSerialTxFifoEmpty();
    USART1->CR1 &= ~(1 << 13);
    RCC->APB2ENR &= ~RCC_APB2ENR_USART1EN;
    __DSB();
}

ssize_t usart1_readBlock(void *buffer, size_t size, off_t where)
{
    (void)where;

    miosix::Lock<miosix::FastMutex> l(rxMutex);
    char *buf = reinterpret_cast<char *>(buffer);
    size_t result = 0;
    FastInterruptDisableLock dLock;

    for (;;) {
        //Try to get data from the queue
        for (; result < size; result++) {
            if (rxQueue.tryGet(buf[result]) == false)
                break;
            //This is here just not to keep IRQ disabled for the whole loop
            FastInterruptEnableLock eLock(dLock);
        }
        if (rxIdle && result > 0)
            break;
        if (result == size)
            break;
        //Wait for data in the queue
        do {
            rxWaiting = Thread::IRQgetCurrentThread();
            Thread::IRQwait();
            {
                FastInterruptEnableLock eLock(dLock);
                Thread::yield();
            }
        } while (rxWaiting);
    }

    return result;
}

ssize_t usart1_writeBlock(void *buffer, size_t size, off_t where)
{
    (void)where;

    miosix::Lock<miosix::FastMutex> l(txMutex);
    const char *buf = reinterpret_cast<const char *>(buffer);
    for (size_t i = 0; i < size; i++) {
        while ((USART1->SR & (1 << 7)) == 0)
            ;
        USART1->DR = *buf++;
    }

    return size;
}

void usart1_IRQwrite(const char *str)
{
    // We can reach here also with only kernel paused, so make sure
    // interrupts are disabled. This is important for the DMA case
    bool interrupts = areInterruptsEnabled();
    if (interrupts)
        fastDisableInterrupts();

    while (*str) {
        while ((USART1->SR & (1 << 7)) == 0)
            ;
        USART1->DR = *str++;
    }

    waitSerialTxFifoEmpty();
    if (interrupts)
        fastEnableInterrupts();
}
