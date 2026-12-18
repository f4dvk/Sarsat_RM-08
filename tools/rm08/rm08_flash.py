#!/usr/bin/env python3
"""Radtel RM-08 (Kediheng C8000) firmware uploader for Linux, through the radio's
USB HID bootloader. Same protocol as Radtel's BT-C8000_HidBootloader.exe v1.0.0
(read with monodis, 2026-12-14):

  frame : F0, len, cmd, arg (BE16), data, CRC16 (crc_hqx, init 0), padded to 64 with FF
  0x01  handshake, data = b"BOOTLOADER"
  0x04  total packets, data = BE16 ceil(size / 56)
  0x03  packet n (arg = n), always 56 data bytes, the last one padded with 00
  0x45  end of upgrade
  reply : same cmd, arg = status, 0x06 = OK (E1 handshake, E2 data, E3 address, E4 write)

The .binX is sent as it is: the bootloader decrypts it. A raw image must first be
encrypted with rm08_binx.py --skip. The bootloader itself is never written: if an
upgrade fails, put the radio back in flash mode and send the stock .binX again.

Flash mode: radio off, hold EXIT + BAND, switch on (screen stays dark). On USB it
shows as "KEDIHENG Tech / KD32 Custm HID" (the application is "USBHID / Custm HID").

  rm08_flash.py --dry-run file.binX     check the file and build the packets, send nothing
  rm08_flash.py file.binX               upload (needs access to /dev/hidrawN)
"""
import os, sys, struct, select, time
from binascii import crc_hqx

VIDPID = "HID_ID=0003:00002E3C:00005745"
PKT = 56


def frame(cmd, arg=0, data=b""):
    body = struct.pack(">BH", cmd, arg & 0xFFFF) + data
    f = bytes((0xF0, len(body) + 2)) + body + struct.pack(">H", crc_hqx(body, 0))
    assert len(f) <= 64
    return f.ljust(64, b"\xff")


def code_score(d):
    """Thumb-2 BL instructions whose target falls inside the image, counted in
    the part of the file the bootloader decrypts: many in code, few in noise."""
    n = 0
    for j in range(0x800, min(len(d), 0x40000) - 3, 2):
        if j % 168 < 56 or (j + 3) % 168 < 56:
            continue
        h1, h2 = struct.unpack_from("<HH", d, j)
        if (h1 & 0xF800) != 0xF000 or (h2 & 0xD000) != 0xD000:
            continue
        s, j1, j2 = (h1 >> 10) & 1, (h2 >> 13) & 1, (h2 >> 11) & 1
        off = (s << 24) | ((1 ^ j1 ^ s) << 23) | ((1 ^ j2 ^ s) << 22) | ((h1 & 0x3FF) << 12) | ((h2 & 0x7FF) << 1)
        if s:
            off -= 1 << 25
        if 0 <= j + 4 + off < len(d):
            n += 1
    return n


def decrypt(d):
    """the bootloader's decryption: from 0x800, not the last 10 packets"""
    out = bytearray(d)
    end = (-(-len(d) // PKT) - 10) * PKT
    for i in range(0x800, min(len(out), end)):
        r = i % 168
        if r < 56:
            continue
        k = (b"KDHT" if r < 112 else b"RBGI")[i % 4]
        b = out[i]
        if b in (0, 0xFF):
            continue
        x = b ^ k
        if x in (0, 0xFF):
            continue
        out[i] = x
    return bytes(out)


def check_file(d, allow_raw=False):
    if len(d) < 0x10000 or len(d) > 0xFC000:
        raise SystemExit(f"size {len(d)}: not an RM-08 application image")
    if d[0x3E0:0x3EC] != b"C8000       " or d[0x7E0:0x7EC] != b"C8000       ":
        raise SystemExit('model signature "C8000       " missing at 0x3E0 / 0x7E0')
    sp, reset = struct.unpack_from("<II", d, 0)
    if (sp & 0xFFF00000) != 0x20000000 or not (0x08004000 <= reset < 0x08100000) or not reset & 1:
        raise SystemExit(f"vectors SP {sp:#x} reset {reset:#x}: not an image linked at 0x08004000")
    raw, dec = code_score(d), code_score(decrypt(d))
    print(f"file: {len(d)} bytes, SP {sp:#010x}, reset {reset:#010x}, code score as sent {raw}, after the bootloader's decryption {dec}")
    if dec < 4 * raw and not allow_raw:
        raise SystemExit("this looks like an UNENCRYPTED image: the bootloader would scramble it. "
                         "Encrypt it with rm08_binx.py --skip first (or pass --allow-raw if you really know).")


def find_bootloader():
    for n in sorted(os.listdir("/sys/class/hidraw")):
        try:
            info = open(f"/sys/class/hidraw/{n}/device/uevent").read()
        except OSError:
            continue
        if VIDPID not in info.upper():
            continue
        usb = os.path.realpath(f"/sys/class/hidraw/{n}/device/../..")
        manuf = open(usb + "/manufacturer").read().strip() if os.path.exists(usb + "/manufacturer") else ""
        prod = open(usb + "/product").read().strip() if os.path.exists(usb + "/product") else ""
        if "KEDIHENG" not in manuf.upper() or "KD32" not in prod.upper():
            raise SystemExit(f"/dev/{n} is the radio APPLICATION ('{manuf}' / '{prod}'), not the bootloader. "
                             "Radio off, hold EXIT + BAND, switch on.")
        return "/dev/" + n
    raise SystemExit("RM-08 not found on USB")


class Link:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        while select.select([self.fd], [], [], 0.05)[0]:
            if not os.read(self.fd, 65):
                break

    def request(self, cmd, arg=0, data=b"", timeout=2.0, tries=3):
        last = "no reply"
        for _ in range(tries):
            os.write(self.fd, frame(cmd, arg, data))
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                if not select.select([self.fd], [], [], max(0.0, end - time.monotonic()))[0]:
                    break
                r = os.read(self.fd, 65)
                if len(r) < 7 or r[0] != 0xF0:
                    continue
                n = r[1]
                if n < 5 or n + 2 > len(r) or crc_hqx(r[2:n], 0) != struct.unpack_from(">H", r, n)[0]:
                    last = "reply with a bad CRC"
                    continue
                rc, st = r[2], struct.unpack_from(">H", r, 3)[0]
                if rc != cmd:
                    last = f"reply to command {rc:#04x}"
                    continue
                if st == 0x06:
                    return
                raise SystemExit(f"command {cmd:#04x} arg {arg}: radio answered error {st:#06x}")
        raise SystemExit(f"command {cmd:#04x} arg {arg}: {last} after {tries} tries")


def main(argv):
    dry = "--dry-run" in argv
    allow_raw = "--allow-raw" in argv
    files = [a for a in argv if not a.startswith("--")]
    if len(files) != 1:
        print(__doc__)
        return 2
    d = open(files[0], "rb").read()
    check_file(d, allow_raw)
    total = -(-len(d) // PKT)
    packets = [d[i * PKT:(i + 1) * PKT].ljust(PKT, b"\0") for i in range(total)]
    print(f"{total} packets of {PKT} bytes, last one padded with {total * PKT - len(d)} zero bytes")
    if dry:
        print("first data frame:", frame(0x03, 0, packets[0]).hex())
        print("dry run: nothing sent")
        return 0
    link = Link(find_bootloader())
    link.request(0x01, 0, b"BOOTLOADER")
    print("handshake OK")
    link.request(0x04, 0, struct.pack(">H", total), timeout=15.0, tries=1)
    print("total packets accepted")
    t0 = time.monotonic()
    for i, p in enumerate(packets):
        link.request(0x03, i, p)
        if i % 200 == 0 or i == total - 1:
            el = time.monotonic() - t0
            print(f"\r  {i + 1}/{total}  {100 * (i + 1) // total}%  {el:.0f} s", end="", flush=True)
    print()
    link.request(0x45, 0, b"", timeout=5.0, tries=1)
    print(f"upgrade finished in {time.monotonic() - t0:.0f} s: the radio should restart")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
