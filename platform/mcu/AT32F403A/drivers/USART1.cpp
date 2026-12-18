/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <kernel/scheduler/scheduler.h>
#include <kernel/queue.h>
#include <miosix.h>
#include <at32f403a.h>
#include "USART1.h"

/*
 * RM-08: the console is the programming cable, UART4 (PC10 TX, PC11 RX,
 * the plug of the stock CPS and of the bootloader). The usart1_* names are
 * kept: the code shared with the RD-55 calls them. Defined before ANY use:
 * a first version had the transmit wait below on the real USART1 (clock
 * off, status always 0) and hung right after "Starting system...".
 */
#undef  USART1
#define USART1 UART4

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
 * Interrupt handler function, called by UART4_IRQHandler.
 */
/* Taken first by whoever defines it (RD-55: the Bluetooth probe) */
extern "C" void rm08_micRx(unsigned char c);
extern "C" bool __attribute__((weak)) usart1_rxTap(char c)
{
    (void) c;
    return false;
}

/*
 * Update by cable without the side keys: the stock updater sends
 * "PROGRAMBT9000U" (answered 0x06), then "UPDATE" (answered 0x06), and the
 * firmware restarts; the bootloader then listens to the cable for a moment
 * at start-up (an open upload tool, "upgrade" mode). Done here, in
 * the interrupt, so that it works whatever the rest of the firmware does.
 */
static void updateRequest(char c)
{
    static const char hs[] = "PROGRAMBT9000U";
    static const char up[] = "UPDATE";
    static uint8_t  pos   = 0;          // matched characters of hs, then up
    static bool     shook = false;      // hs received and answered

    const char *want = shook ? up : hs;
    uint8_t     len  = shook ? 6 : 14;

    if (c == want[pos]) {
        pos++;
    } else if (shook) {
        // not "UPDATE" (the stock CPS sends 'F'): back to the handshake
        shook = false;
        pos   = (c == hs[0]) ? 1 : 0;
        return;
    } else {
        pos = (c == hs[0]) ? 1 : 0;
    }
    if (pos < len) return;

    pos = 0;
    while ((USART1->SR & (1 << 7)) == 0) ;
    USART1->DR = 0x06;                  // ACK
    if (!shook) {
        shook = true;
        return;
    }
    while ((USART1->SR & (1 << 6)) == 0) ;   // ACK sent
    NVIC_SystemReset();                 // the bootloader takes over
}

void __attribute__((noinline)) usart1irqImpl()
{
    unsigned int status = USART1->SR;
    char c;

    // New character received
    if (status & (1 << 5)) {
        //Always read data, since this clears interrupt flags
        c = USART1->DR;
        /* RM-08: UART4 is the link of the hand microphone (9600 baud, frames
         * of 4 bytes, keyboard_RM08.c), not a console: every byte goes to
         * its decoder and nowhere else */
        if ((status & (1 << 1)) == 0) rm08_micRx((unsigned char) c);
        (void) updateRequest;

        //If no error put data in buffer, unless someone else takes it
        if (false) {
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

void __attribute__((naked)) UART4_IRQHandler()
{
    saveContext();
    asm volatile("bl _Z13usart1irqImplv");
    restoreContext();
}

void usart1_init(unsigned int baudrate)
{
    RCC->APB1ENR |= RCC_APB1ENR_UART4EN;
    __DSB();

    // UART4 is on APB1, at half the core clock
    const unsigned int quot = (2 * (SystemCoreClock / 2)) / baudrate;
    USART1->BRR = quot / 2 + (quot & 1);    // Round to nearest
    // Reception on, its interrupt enabled later by usart1_rxStart(), once
    // the kernel runs. No idle line interrupt.
    // RM-08: reception only, nothing is ever sent to the microphone
    USART1->CR1 = (1 << 13)                 // Enable port
                | (1 << 2);                 // Reception enabled
}

/* RM-08: receive interrupt of the console (update request, see above),
 * from bspInit2(), the kernel running */
void usart1_rxStart()
{
    (void) USART1->SR;
    (void) USART1->DR;
    USART1->CR1 |= (1 << 5);                // Interrupt on data received
    NVIC_SetPriority(UART4_IRQn, 15);
    NVIC_ClearPendingIRQ(UART4_IRQn);
    NVIC_EnableIRQ(UART4_IRQn);
}

void usart1_terminate()
{
    waitSerialTxFifoEmpty();
    NVIC_DisableIRQ(UART4_IRQn);
    USART1->CR1 &= ~(1 << 13);
    RCC->APB1ENR &= ~RCC_APB1ENR_UART4EN;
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
    return size;                            // RM-08: no console, see above

    miosix::Lock<miosix::FastMutex> l(txMutex);
    const char *buf = reinterpret_cast<const char *>(buffer);
    for (size_t i = 0; i < size; i++) {
        while ((USART1->SR & (1 << 7)) == 0)
            ;
        USART1->DR = *buf++;
    }

    return size;
}

/* RM-08 bring-up: "tag=XXXXXXXX" on the console, polled (any context) */
extern "C" void rm08_hex(const char *tag, unsigned int v)
{
    static const char hx[] = "0123456789ABCDEF";
    char s[40];
    unsigned int k = 0;
    while (*tag && k < 24) s[k++] = *tag++;
    s[k++] = '=';
    for (int i = 28; i >= 0; i -= 4) s[k++] = hx[(v >> i) & 15];
    s[k++] = '\r'; s[k++] = '\n'; s[k] = 0;
    usart1_IRQwrite(s);
}

void usart1_IRQwrite(const char *str)
{
    (void) str;
    return;                                 // RM-08: no console, see above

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
