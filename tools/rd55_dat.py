#!/usr/bin/env python3
"""Package a raw firmware image as a BF_5RH update file (.dat) for the
bootloader of the Baofeng RD-55 Pro / UV-5RH Pro (hardware v1_0_4).

Format: 0x50 byte clear header ("BaoFeng", "BF_5RH", "V1.0.0.0", "V2.0.0.0",
body size as a big-endian 32 bit word at 0x40), then the image XORed with
0xC8. The image is linked at 0x08001000 and padded to a 4 kB multiple.

Usage: rd55_dat.py image.bin output.dat
"""
import struct
import sys


def field(text):
    return text.encode("ascii").ljust(16, b"\xff")


def main(src, dst):
    image = open(src, "rb").read()
    image += b"\xff" * (-len(image) % 4096)
    sp, reset = struct.unpack_from("<II", image, 0)
    if (sp & 0x2FFE0000) != 0x20000000 or not 0x08001000 <= reset < 0x08080000:
        raise SystemExit("not an RD-55 image: SP=0x%08x reset=0x%08x" % (sp, reset))
    if len(image) > 0x7F000:
        raise SystemExit("image too large: %d bytes" % len(image))
    header = field("BaoFeng") + field("BF_5RH") + field("V1.0.0.0") + field("V2.0.0.0")
    header += struct.pack(">I", len(image)) + bytes(12)
    open(dst, "wb").write(header + bytes(b ^ 0xC8 for b in image))
    print("%s: %d bytes, SP=0x%08x reset=0x%08x" % (dst, len(image), sp, reset))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
