#!/usr/bin/env python3
"""RM-08: makes, from the Radtel update file, ONE file that brings a radio
running this firmware back to the Radtel firmware.

    python3 rm08_usine_unique.py RM08_V0.15_xxxxxx.binX rm08_retour_usine_unique.binX

The Radtel firmware does not start while the processor is in the 224 KB
memory mode this firmware sets: sent as it is, the screen stays dark. This
tool adds 484 bytes of code at the end of the Radtel image (source:
usine_unique/stub.c) and makes the reset vector point to them. At each start
that code looks at the memory mode: 96 KB, it jumps to the Radtel firmware at
once; 224 KB, it first puts the 96 KB back (same procedure as the "factory
return" image) and restarts. Nothing else of the Radtel image is changed.

Send the result with the bootloader (EXIT + BAND at
power-on), as any firmware."""
import struct, sys
from rm08_binx import crypt

BASE = 0x08004000
STUB = bytes.fromhex(
    "00f018f800480047ffffffff0748084bda68d20706d4db6813f0140f0cbf0120002070470138f3d1"
    "704700bf005a620200200240624b1b8a2de9f0419db2ea43c3f30723d2b2934286b040f0b58015f0"
    "010540f0b1805b4b5b4c9a6942f010029a619b694ff400432361636823f0704343f0005363604ff4"
    "c043636140232361236823f0706343f000732360636823f07f6343f0087363604c4bdf69012302a8"
    "1e465a0002f10052a2f50062082b128892b20fd05ffa82fc6fea0c01c9b2b1eb122f07d1ff2a1fbf"
    "06fa03f22a4303f800c095b20133102be3d172b63b493c4b3c4a4a604b608a608b603b4b0a699605"
    "01d4013bfad10b69980558d50b6943f020030b610b6943f040030b61fff77eff0b69ba0723f02003"
    "06460b613fd40b6943f010030b61264ba5221a80fff76eff0b6923f010030b61014610b1311e18bf"
    "0121224f01260df1080825fa06f3db0715d53b6916f8082043f010033b61730003f10053a3f50063"
    "1a80fff74fff3b6923f010033b61a0b1003918bf01210136102ee2d199b10023144a0193019b9342"
    "09d94ff0e023124ac3f80c2dfee70146cfe70146ebe7019b01330193eee7e36883f40053e360fae7"
    "06b0bde8f08100bf00f8ff1f001002400010014000200240ab89efcd2301674540420f003f0d0300"
    "0400fa05"
)
RESET_AT = 8                      # the word of the stub that holds the Radtel reset handler


def make(stock):
    img = bytearray(crypt(stock, skip=True))
    if len(img) % 168 or len(img) < 0x1000:
        raise SystemExit("not a Radtel .binX: size %d" % len(img))
    if img[0x3E0:0x3E5] != b"C8000" or img[0x7E0:0x7E5] != b"C8000":
        raise SystemExit("not an RM-08 image: no C8000 signature")
    sp, reset = struct.unpack_from("<II", img, 0)
    if not (0x20000000 < sp <= 0x20018000) or not (BASE < reset < BASE + len(img)) or not reset & 1:
        raise SystemExit("unexpected vectors: sp %08X reset %08X (already changed?)" % (sp, reset))
    at = len(img)                 # a multiple of 4: the stub starts on a word
    stub = bytearray(STUB)
    if struct.unpack_from("<I", stub, RESET_AT)[0] != 0xFFFFFFFF:
        raise SystemExit("stub: reset word not found")
    struct.pack_into("<I", stub, RESET_AT, reset)
    img += stub
    img += b"\xff" * ((-len(img)) % 168)
    struct.pack_into("<I", img, 4, (BASE + at) | 1)
    out = crypt(bytes(img), skip=True)
    # what the bootloader will write back: exactly the image built here
    if crypt(out, skip=True) != bytes(img):
        raise SystemExit("the file does not decode back to the image")
    return out, reset, BASE + at


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    out, reset, at = make(open(sys.argv[1], "rb").read())
    open(sys.argv[2], "wb").write(out)
    print("%s: %d bytes, code at %08X, Radtel reset handler %08X" % (sys.argv[2], len(out), at, reset))
