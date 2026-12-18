#!/usr/bin/env python3
"""
Sends a picture to the RD-55 Pro over Bluetooth, for its SSTV transmission.
Reference for the protocol of platform/drivers/BT/btlink_RD55.h (the Android
application speaks the same).

    python3 tools/rd55_btsend.py picture.jpg            JPEG, sent as it is
    python3 tools/rd55_btsend.py logo.bin --logo        table of tools/sstv_logo.py --bin
    python3 tools/rd55_btsend.py --info                 what the radio holds

On the radio: Service -> BT -> ON. The module is found by its name,
WX_UART2BLE, or by --address. Needs the Python package bleak.
"""
import argparse, asyncio, os, struct, sys, time
from bleak import BleakClient, BleakScanner

FFE1 = "0000ffe1-0000-1000-8000-00805f9b34fb"
NAME = "WX_UART2BLE"
HELLO, BEGIN, DATA, END, ABORT = 1, 2, 3, 4, 5
STATUS = ["ok", "refused: the picture area holds foreign data", "flash error",
          "checksum: the picture did not arrive intact", "bad request", "busy: SSTV on the air"]


def crc_ccitt(data, crc=0):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def picture_crc(data):
    """checksum of the stored picture: chained over blocks of 64 bytes"""
    s = 0
    for o in range(0, len(data), 64):
        s = crc_ccitt(bytes([s >> 8, s & 0xFF]) + data[o:o + 64])
    return s


class Link:
    def __init__(self, client):
        self.c, self.buf, self.seq = client, bytearray(), 0
        self.ev = asyncio.Event()

    def on_data(self, _h, d):
        self.buf += d
        self.ev.set()

    def take(self):
        """one valid frame from what was received, or None"""
        b = self.buf
        while b:
            if b[0] != 0xA5:
                del b[0]; continue
            if len(b) < 4: return None
            n = b[3]
            if n > 16:
                del b[0]; continue
            if len(b) < n + 6: return None
            fr = bytes(b[:n + 6])
            if crc_ccitt(fr[1:4 + n]) == (fr[4 + n] << 8 | fr[5 + n]):
                del b[:n + 6]
                return fr[1], fr[2], fr[4:4 + n]
            del b[0]
        return None

    async def ask(self, typ, payload=b"", timeout=1.5, tries=6):
        """sends a frame until its answer comes; returns the answer payload"""
        self.seq = (self.seq + 1) & 0xFF
        fr = bytes([typ, self.seq, len(payload)]) + payload
        fr = b"\xA5" + fr + struct.pack(">H", crc_ccitt(fr))
        for _ in range(tries):
            await self.c.write_gatt_char(FFE1, fr, response=False)
            end = time.time() + timeout
            while time.time() < end:
                r = self.take()
                if r and r[0] == (typ | 0x80) and r[1] == self.seq:
                    return r[2]
                if r: continue
                self.ev.clear()
                try:
                    await asyncio.wait_for(self.ev.wait(), max(0.01, end - time.time()))
                except asyncio.TimeoutError:
                    pass
            self.retries = getattr(self, "retries", 0) + 1
        raise RuntimeError("no answer from the radio (Service -> BT on ON?)")


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file", nargs="?")
    ap.add_argument("--logo", action="store_true", help="the file is a logo table, not a JPEG")
    ap.add_argument("--info", action="store_true")
    ap.add_argument("--address")
    ap.add_argument("--window", type=int, default=4, help="blocks sent ahead of their acknowledgement")
    a = ap.parse_args()

    if a.address:
        dev = await BleakScanner.find_device_by_address(a.address, timeout=15)
    else:
        dev = await BleakScanner.find_device_by_name(NAME, timeout=15)
    if dev is None:
        sys.exit("radio not found: Service -> BT on ON, and no other device connected to it")

    async with BleakClient(dev, timeout=20) as c:
        try:
            await c._backend._acquire_mtu()         # BlueZ: the real size of a write
        except Exception:
            pass
        ln = Link(c)
        await c.start_notify(FFE1, ln.on_data)
        h = await ln.ask(HELLO)
        ver, maxdata, room, has, fmt, n = struct.unpack("<BBIBBI", h)
        print("radio: protocol %d, blocks of %d, room %d bytes, holds: %s"
              % (ver, maxdata, room, ("logo" if fmt == 0 else "JPEG") + " of %d bytes" % n if has else "nothing"))
        if a.info or not a.file:
            return

        data = open(a.file, "rb").read()
        if len(data) > room:
            sys.exit("picture too large: %d bytes for %d" % (len(data), room))
        if c.mtu_size - 3 < maxdata + 10:
            maxdata = c.mtu_size - 3 - 10
        t0 = time.time()
        st = (await ln.ask(BEGIN, struct.pack("<BIH", 0 if a.logo else 1, len(data), picture_crc(data)),
                           timeout=30, tries=2))[0]
        if st: sys.exit("refused: " + STATUS[st])
        t1 = time.time()
        # Blocks are sent ahead of their acknowledgements, a few at a time:
        # waiting for each one halves the speed. The radio takes them in order
        # only; when it reports another offset, or says nothing for a while,
        # sending starts again from the last offset it acknowledged.
        acked = sent = 0
        last = time.time()
        while acked < len(data):
            while sent < len(data) and sent - acked < a.window * maxdata:
                blk = data[sent:sent + maxdata]
                ln.seq = (ln.seq + 1) & 0xFF
                fr = bytes([DATA, ln.seq, len(blk) + 4]) + struct.pack("<I", sent) + blk
                await c.write_gatt_char(FFE1, b"\xA5" + fr + struct.pack(">H", crc_ccitt(fr)), response=False)
                sent += len(blk)
            r = ln.take()
            if r is None:
                ln.ev.clear()
                try:
                    await asyncio.wait_for(ln.ev.wait(), 0.2)
                except asyncio.TimeoutError:
                    pass
                if time.time() - last > 2.0:            # silence: start again from what is sure
                    sent, last = acked, time.time()
                    ln.retries = getattr(ln, "retries", 0) + 1
                continue
            if r[0] != (DATA | 0x80) or len(r[2]) < 5:
                continue
            st, nxt = r[2][0], struct.unpack("<I", r[2][1:5])[0]
            if st not in (0, 4): sys.exit("\nstopped at %d: %s" % (acked, STATUS[st]))
            if nxt > acked:
                acked, last = nxt, time.time()
                print("\r%3d %%  %d / %d" % (acked * 100 // len(data), acked, len(data)), end="", flush=True)
            elif st == 4 and sent > nxt and time.time() - last > 0.5:
                sent, last = nxt, time.time()           # a block was lost on the way
                ln.retries = getattr(ln, "retries", 0) + 1
        while ln.take(): pass
        st = (await ln.ask(END, timeout=20, tries=2))[0]
        t2 = time.time()
        print("\n%s: %d bytes, erase %.1f s, transfer %.1f s (%.0f bytes/s), %d frame(s) sent again"
              % ("stored and checked by the radio" if st == 0 else "FAILED: " + STATUS[st], len(data),
                 t1 - t0, t2 - t1, len(data) / (t2 - t1), getattr(ln, "retries", 0)))
        sys.stdout.flush()
        if st: sys.exit(1)
        os._exit(0)             # the radio cuts the link itself: no orderly disconnect to wait for

try:
    asyncio.run(main())
except Exception as e:
    # the radio switches its Bluetooth off right after a picture: the link
    # dropping at that moment is not a failure, the result is printed above
    sys.exit("Bluetooth link: %s" % (e if str(e) else type(e).__name__))
