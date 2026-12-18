/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Bluetooth module of the Baofeng RD-55 Pro, see bt_RD55.c.
 */
#ifndef BT_RD55_H
#define BT_RD55_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Link: the module powered, its serial port at 115200 baud (the speed the
 * module of this project was set to, `at+baud=115200`; 19200 from the
 * factory). rd55bt_task() is called by the device thread: it follows the
 * Bluetooth setting, and hands what the module sends to the picture transfer
 * (btlink_RD55.h).
 */
void rd55bt_task(void);
void rd55bt_write(const uint8_t *data, size_t len);
bool rd55bt_on(void);

/*
 * Probe: the module powered and its serial port bridged to the K plug
 * (115200 baud on the PC side), to find out what it is. baud = 0 switches the
 * module off and gives the PTT key back.
 */
void rd55bt_probe(uint32_t baud);

/* Serial speed of the probe, 0 when off. While it is on the PTT line is the
 * serial input of the K plug: the PTT key is ignored. */
uint32_t rd55bt_probeBaud(void);

/* Serial speed of the module, asked by the application (BTL_SPEED): sel 0 =
 * 9600 baud, 2 = 115200, anything else = no change; *cur = the speed in use
 * now. The change is made once what is being sent is gone. False where the
 * speed is fixed. */
bool rd55bt_speed(uint8_t sel, uint8_t *cur);

#ifdef __cplusplus
}
#endif

#endif /* BT_RD55_H */
