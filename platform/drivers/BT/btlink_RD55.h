/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Picture transfer over the Bluetooth link of the RD-55 Pro: the protocol.
 *
 * The module is a transparent serial bridge (BLE service FFE0, characteristic
 * FFE1): what the phone writes comes out on the serial port, what the radio
 * sends is notified to the phone. Writes of 240 bytes or more are lost by the
 * module: a frame is at most 202 bytes (a full DATA frame) and goes in one
 * write, a size proven by the transfers.
 *
 * Frame, both ways:   A5  type  seq  len  payload[len]  crc_hi  crc_lo
 * crc = CRC-16/CCITT (XMODEM: polynomial 0x1021, start 0) of type, seq, len and payload. The radio
 * answers every valid frame with type | 0x80 and the same seq; a frame with a
 * wrong checksum is dropped without an answer, the phone sends it again.
 * Numbers are little endian.
 *
 *   01 HELLO   -                    -> version(1) maxData(1) room(4) stored(1) format(1) len(4)
 *   02 BEGIN   format(1) len(4) crc(2)        -> status(1)
 *   03 DATA    offset(4) data[1..192]         -> status(1) next(4)
 *   04 END     -                              -> status(1)
 *   05 ABORT   -                              -> status(1)
 *
 * APRS messages (the application is a front end, the radio keeps the whole
 * machine: transmissions, retries, ack matching -- rtx/aprsmsg.h):
 *
 *   10 MSGSTATE -                   -> state(1) kind(1) seq(1) tries(1) to[10]
 *   11 MSGSEND  to[10] text[1..28]  -> status(1) seq(1)
 *   12 RPTSEND  sig(1) dir(2)       -> status(1) seq(1)   (dir LE, 0xFFFF = KO)
 *   13 SARSEND  -                   -> status(1) seq(1)
 *
 * The radio also sends, unsolicited (seq 0, plain type, no 0x80 -- the
 * application answers nothing):
 *
 *   10 MSGSTATE state(1) kind(1) seq(1) tries(1) to[10]   on every change
 *   14 MSGRX    src[10] msgno[8] text[...]                a message received
 *                                                          for this station
 *   15 STNRX    src[10] lat(4) lon(4) symT(1) symC(1) course(2) speed(2)
 *               alt(4) dist(4) brg(2) flags(1) via[25] hasPos(1) text[...]
 *               every station heard, for the map and the list (numbers LE and
 *               signed; flags(@34) bit0 = dist/brg set; hasPos(@60) = a GPS
 *               position is present, else list only, no map pin)
 * A reconnected application sends MSGSTATE once to catch up on the ack.
 *
 * Remote head (the app watches and drives the radio; every decode stays in
 * the radio, the app only mirrors it):
 *
 *   16 POLL, empty reply = radio status (was length 0; an old app ignores it):
 *               freq(4 Hz) rssi(2 s16 dBm) kind(1: decoder, FF = none)
 *               flags(1: b0 decoder running, b1 SSTV TX on air)
 *               sstvState(1: enum sstvSendState) sstvPct(1)
 *               rxmode(1): FM channel only, else FF -- b0-1 modulation
 *               (0 FM, 1 DISC, 2 AM), b4 narrow (0 = wide)
 *   18 DECRX    one decoder-log entry (declog), served by POLL after MSGRX,
 *               before TRAFFIC -- the mirror of the radio's decode screen:
 *               kind(1) sub(1) rssi(1 s8) count(2) key(4) geo(1) brg(2)
 *               dist(4) symT(1) symC(1) nlines(1) then nlines x
 *               [color(1) len(1) text[len]] (colors: declog.h DL_*)
 *   19 IMGINFO  -            -> state(1: 0 none, 1 receiving, 2 done) w(1)
 *               h(1) fmt(1: 1 = RGB332) srcLine(2) srcHeight(2) lines(4)
 *               images(2) mode[14]       (the SSTV picture being received)
 *   1A IMGREAD  row(1)       -> row(1) pix[w]  one picture row (RGB332);
 *               reply of length 1 = no picture to read
 *   26 SHOTINFO -            -> state(1: 0 none, 1 being written, 2 ready)
 *               w(2) h(2) fmt(1: 0 = RGB565 little endian) srcW(2) srcH(2)
 *               rows(2) utc(4) mode[14]   (the last picture received in
 *               SSTV, kept in the flash at the size it came in: the row by
 *               row transfer of IMGINFO / IMGREAD showed a picture full of
 *               holes, so the application takes this one once it is whole,
 *               in full quality -- user, 19/12/2026)
 *   28 SHOTREAD off(4)       -> off(4) pix[n]  n = 184 bytes of the picture
 *               from `off` (fewer at its end); reply of length 4 = nothing
 *               there. Rows of w points, RGB565, from the top.
 *   1B SSTVTX   mode(1: enum sstvMode, FF = stop) -> status(1)  transmit the
 *               stored picture now (the radio must sit in FM); progress and
 *               outcome travel in the POLL status (sstvState / sstvPct)
 *   1C MODESET  kind(1: enum decoderKind, FF = back to FM) freq(4, 0 = the
 *               mode's own) [rxmode(1), optional: as in the POLL status,
 *               FF = keep -- FM channels only] -> status(1)  switch the
 *               radio -- its screen follows, as if picked on the launcher;
 *               applied by the UI thread within ~100 ms when the radio sits
 *               on a main screen (not inside a menu), watch the POLL status
 *               to confirm
 *
 * RM-08: BEGIN with format BTL_FMT_SSB ('S') sends the SSB patch of the
 * SI4732 instead of a picture, with the same DATA / END and the same
 * checksum; the radio keeps it in the SPI flash (si4732_RM08.h). The
 * application takes it from the user's own stock firmware file: no published
 * file carries it. The POLL status then ends with ssb(1): 0 no patch, 1 in
 * the SPI flash, 2 only at the end of the firmware image.
 *
 * RM-08: BEGIN with format BTL_FMT_SAT ('K') sends the table of the
 * satellites (core/sattable.h: elements, transmitters) the same way; the
 * POLL status then goes on with sats(1): satellites in the table (0 none)
 * and made(4): when the application made it (UTC).
 *
 *   24 TIMESET  utc(4)                        -> status(1)
 *               the clock of the phone, for the satellites: a radio without
 *               a GPS fix has no time (the GPS sets it again at its next fix)
 *
 * RM-08, the HF receiver (Modes -> HF) and its decoders; the POLL status
 * then ends with hf(1): b7 the HF screen is open, b0-2 its decoder (0 none,
 * 1 FT8, 2 SSTV, 3 CW, 4 RTTY, 5 FT4, 6 APRS 300 Bd). SSTV goes through
 * IMGINFO / IMGREAD; the FT4 messages come as the FT8 ones, the APRS
 * frames as text (and as APRS stations, the VHF way).
 *
 *   25 HFREAD   ft8(4) txt(4)  -> flags(1: b0 HF screen open, b1-3 decoder,
 *               b4-5 FT8 clock 0 none 1 manual 2 GPS) mode(1: enum
 *               si4732_mode) hz(4) ft8Newest(4) ft8First(4) nft8(1)
 *               txtTotal(4) txtStart(4) ntxt(1) slen(1) status[slen], then
 *               nft8 x [sod(4) snr(1 s8) dt(1 s8, 0.1 s) hz(2) len(1)
 *               text[len]] (FT8 messages numbered ft8First, ft8First+1...),
 *               then ntxt characters of the CW / RTTY / APRS text from txtStart
 *               ('\n' ends a line). ft8: the number of the last FT8 message
 *               the application has (0 none); txt: the position of the next
 *               character it wants. As much as fits in a frame: the
 *               application asks again while ft8Newest or txtTotal is ahead.
 *
 * BEGIN erases the room for the picture (some seconds for a large one) and
 * answers when it is done. DATA must come in rising order: `next` is the
 * offset the radio expects, a block already written is acknowledged again, so
 * a lost answer costs nothing. END checks the whole picture against the crc of
 * BEGIN (see sstv_image_RD55.h for that checksum) and only then makes it the
 * picture of the SSTV transmission.
 */
#ifndef BTLINK_RD55_H
#define BTLINK_RD55_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BTLINK_SOF      0xA5
#define BTLINK_MAX_DATA 192
#define BTL_FMT_SSB     0x53        /* BEGIN format: the SSB patch (RM-08) */
#define BTL_FMT_SAT     0x4B        /* BEGIN format: the satellites (RM-08) */

enum btlinkType   { BTL_HELLO = 1, BTL_BEGIN, BTL_DATA, BTL_END, BTL_ABORT,
                    BTL_MSGSTATE = 0x10, BTL_MSGSEND, BTL_RPTSEND, BTL_SARSEND,
                    BTL_MSGRX, BTL_STNRX, BTL_POLL, BTL_TRAFFIC,
                    BTL_DECRX, BTL_IMGINFO, BTL_IMGREAD, BTL_SSTVTX,
                    BTL_MODESET, BTL_SPEED, BTL_PANEL, BTL_VFOSEL,
                    BTL_CHLIST, BTL_CHREAD, BTL_CHWRITE, BTL_CHDEL,
                    BTL_TIMESET, BTL_HFREAD,
                    BTL_SHOTINFO = 0x26,
                    BTL_PTT = 0x27,
                    BTL_SHOTREAD = 0x28,
                    BTL_AUDIO = 0x29,
                    BTL_SCAN = 0x2D };      /* scan of the marked channels: on(1) vfo(1) */     /* RM-08, radio -> app: received audio, pred(2) index(1) + 160 bytes IMA ADPCM 8 kHz */     /* RM-08 bench: command[..] -> state(5) and the last lines of the module */

/*
 * RM-08, 27 PTT  on(1) [audio(1)] -> status(1) audio(1: 1 = audio routed to the module)
 * audio = 1: the phone has opened its hands-free audio link to the radio (the
 * module does not tell it in this role, seen 2026-12-18): the audio of the
 * radio goes to the module until audio = 0 or 5 s without such a frame.
 * The key of the application: the radio transmits while frames with on = 1
 * keep coming (one every 500 ms or so), and stops on on = 0 or 1.5 s after
 * the last one -- a phone gone away never leaves the radio on the air. The
 * voice comes by the Bluetooth audio link of the phone (hands-free profile).
 */
bool btlink_appPtt(void);
bool btlink_appAudio(void);
void btlink_audio(const uint8_t *blk, uint8_t len);
/*
 * Memory channels (the list of the radio: positions 0..count-1, and 199, the
 * APRS channel, always there). A channel on the link, 34 bytes:
 *   rx(4 Hz) tx(4 Hz) power(4 mW: 1000 low, 2500 medium, 5000 high)
 *   flags(1: b0 25 kHz (0 = 12.5), b2 receive only, b3 DISC, b4 AM,
 *          b5 in the scan list)
 *   mode(1: enum opmode, 1 = FM)
 *   rxTone(1: b7 on, b6-0 index in the CTCSS table) txTone(1, the same)
 *   rxDcs(1) txDcs(1: 0 off, 1..104 code N, 105..208 code I)   name[16]
 * then, since the locator of the repeaters (8 more bytes, BTL_CH_WIRE_POS in
 * all): the place of the station, lat(4) lon(4), signed, in millionths of a
 * degree, both 0x7FFFFFFF when unknown. It is kept in the channel's
 * ch_location; the locator is worked out from it. An application that sends
 * only the 34 bytes leaves the place of the channel as it was.
 * BTL_CHLIST  (0x20) -                 -> count(2) max(2) result(1) serial(1)
 *             result and serial: outcome (enum btlinkStatus) and count of the
 *             changes asked so far, to know when one was applied
 * BTL_CHREAD  (0x21) pos(2)            -> status(1) pos(2) channel
 * BTL_CHWRITE (0x22) pos(2) channel    -> status(1): pos FFFF = a new channel
 *             at the end of the list, else replaces the one there
 * BTL_CHDEL   (0x23) pos(2)            -> status(1): the following ones move up
 * Changes are applied by the user interface thread a moment later (it owns
 * the list and the channel on screen): status OK = taken, BUSY = one is
 * still waiting.
 */
#define BTL_CH_WIRE 34
#define BTL_CH_WIRE_POS (BTL_CH_WIRE + 8)
#define BTL_CH_NOPOS    0x7FFFFFFF
/* The POLL status ends with model(1): 1 = RD-55 Pro, 4 = RM-08, two VFOs
 * (2 = the same screens on three VFOs, 3 = taken by the application; absent
 * on older firmware: RD-55).
 * BTL_PANEL (0x1E), RM-08: what its main screen shows, for the copy of the
 * screen in the application ->
 *   active(1: VFO in use, 0..2) status(1: 0 standby, 1 receiving, 2 TX)
 *   flags(1: b0 second receiver running, b1 audio spectrum) sql(1)
 *   vbat(2, mV) charge(1, %) rssi(2 s16 dBm) step(4, Hz), then three VFOs,
 *   A B C, 25 bytes each: rx(4 Hz) txoff(4 s32 Hz) mode(1: 0 FM, 1 AM,
 *   2 DISC, 3 decoder) flags(1: b0 memory channel, b1 25 kHz, b2 APRS VFO)
 *   chan(2) pwr(1: 'L' 'M' 'H') name[12].
 * A radio without this screen does not answer.
 * BTL_VFOSEL (0x1F) vfo(1: 0..2) -> status(1): the VFO in use, as the A/B/C
 * key of the radio (from its main screen only). */
/* BTL_SPEED (0x1D), RM-08: serial speed between the radio and its Bluetooth
 * module. sel(1: 0 = 9600 baud, 2 = 115200, FF = ask only) -> status(1)
 * cur(1: the speed in use when the reply was sent). The radio changes its
 * side once the reply is gone; the application then tells the module (20
 * bytes on its FF31 characteristic: 3F 3F 3F 3F sel, then 15 values 0..98).
 * A radio whose module has a fixed speed (RD-55) does not answer. */
/* BTL_POLL (0x16): the app asks for the next pending item; the radio replies
 * with one -- a MSGSTATE change, then a heard station (STNRX), then a received
 * message (MSGRX), then an empty POLL reply when nothing waits. The app polls
 * a few times a second: the module delivers REPLIES reliably (they follow the
 * phone's own write) whereas it drops unsolicited notifications when the link
 * is idle -- that lost every station (user 2026-11-21). */
enum btlinkStatus { BTL_OK = 0, BTL_REFUSED, BTL_FLASH, BTL_CHECKSUM, BTL_BADREQ, BTL_BUSY };

/* Bytes from the module, with the time in ms (a frame left unfinished for
 * half a second is forgotten). Answers go out through rd55bt_write(). */
void btlink_rx(const uint8_t *data, size_t len, uint32_t nowMs);

/* Transfer in progress: bytes received and expected; false when none. */
bool btlink_progress(uint32_t *done, uint32_t *total);

/* True once after each picture stored (the link is then switched off), and
 * the time in ms of the last valid frame, 0 when none yet. */
bool     btlink_takeDone(void);
uint32_t btlink_lastFrame(void);

/* Pictures received and stored since power on. */
uint16_t btlink_count(void);

/* Unsolicited APRS pushes (bt task): the machine state when it changed,
 * and the messages received for this station. */
void btlink_pushAprs(void);

/* Mode request of the app (BTL_MODESET), consumed by the UI thread from
 * ui_updateFSM: kind = enum decoderKind, 0xFF = leave the mode; freq in Hz,
 * 0 = the mode's own frequency; rxmode as in the POLL status (b0-1 FM/DISC/
 * AM, b4 narrow), 0xFF = keep. False when nothing is asked. */
bool btlink_takeModeRequest(uint8_t *kind, uint32_t *freq, uint8_t *rxmode);

/* forget a mode request not applied yet (a mode chosen on the keypad) */
void btlink_dropModeRequest(void);

/* VFO asked by the app (BTL_VFOSEL), consumed by the UI thread; false when
 * nothing is asked. */
bool btlink_takeVfoRequest(uint8_t *vfo);

/* BTL_SCAN (0x2D), RM-08: on(1: 0 stop, 1 start) vfo(1: 0..2, FF = the one
 * in use) -> status(1). The scan of the memory channels marked for it (bit
 * 5 of the flags of a channel on the link), on that VFO; a VFO that scans
 * has bit 4 in its PANEL flags. vfo of the request: 3 = the one in use. */
bool btlink_takeScanRequest(bool *on, uint8_t *vfo);

/* Channel change asked by the app (BTL_CHWRITE / BTL_CHDEL), consumed by the
 * UI thread: op 1 = write (pos 0xFFFF = add), 2 = delete; wire = the channel
 * as on the link. btlink_chanDone() reports how it went. */
bool btlink_takeChanRequest(uint8_t *op, uint16_t *pos, uint8_t wire[BTL_CH_WIRE_POS]);
void btlink_chanDone(bool ok);
/* a channel from its form on the link, over the one given (what the link
 * does not carry is kept) */
void btlink_chanFromWire(const uint8_t *w, void *channel);
/* The place of a channel's station (channel_t ch_location) in millionths of
 * a degree; false when the channel has none. */
bool btlink_chanPlace(const void *channel, int32_t *lat, int32_t *lon);
/* The same, set (from the channel table of the radio); has false = none. */
void btlink_chanPlaceSet(void *channel, bool has, int32_t lat, int32_t lon);

#ifdef __cplusplus
}
#endif

#endif /* BTLINK_RD55_H */
