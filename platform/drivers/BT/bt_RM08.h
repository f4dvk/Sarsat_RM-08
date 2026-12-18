/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Bluetooth module of the RM-08: audio link, headset, key (bt_RM08.c).
 */
#ifndef BT_RM08_H
#define BT_RM08_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RM08BT_DEVS 6

typedef struct
{
    char mac[13];
    char name[17];
}
rm08bt_dev_t;

bool rm08bt_audio(void);            /* audio link up: the audio goes to the module */
bool rm08bt_keyLink(void);          /* BLE key connected */
bool rm08bt_scanning(void);
uint8_t rm08bt_scanState(void);     /* 0 none yet, 1 under way, 2 finished */
bool rm08bt_ptt(void);              /* key of the headset pressed */
void rm08bt_rxAudio(bool open);     /* receiver heard or not */
void rm08bt_search(void);
void rm08bt_forget(void);
void rm08bt_connect(uint8_t i);
uint8_t rm08bt_devCount(void);
const rm08bt_dev_t *rm08bt_dev(uint8_t i);
void rm08bt_info(const char **ver, const char **last, uint8_t *fail);

/* One list for the screen: the headsets already connected once (kept in the
 * storage), then the ones the search finds that are not among them */
#define RM08BT_KNOWN   4
#define RM08BT_L_KNOWN 1            /* flags of an entry */
#define RM08BT_L_LINK  2            /* the one the audio link is with */
void rm08bt_store(void);            /* UI thread: the known list read, written when changed */
uint8_t rm08bt_listCount(void);
bool rm08bt_listGet(uint8_t i, const char **name, uint8_t *flags);
void rm08bt_listConnect(uint8_t i);     /* or disconnects the linked one */
void rm08bt_listDelete(uint8_t i);      /* a known one: forgotten */

#ifdef __cplusplus
}
#endif

#endif /* BT_RM08_H */
