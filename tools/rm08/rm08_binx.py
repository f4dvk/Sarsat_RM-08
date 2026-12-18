#!/usr/bin/env python3
"""Radtel RM-08 (Kediheng C8000) .binX <-> raw image.
Scheme (recovered 2026-12-14 from V0.15): from file offset 0x800, for each
byte at offset i: r = i % 168; r < 56 clear; 56 <= r < 112 XOR b"KDHT"[i % 4];
112 <= r < 168 XOR b"RBGI"[i % 4]. Option --skip: leave 0x00/0xFF (RM-08 style).
The last 10 packets of 56 bytes (560 bytes) are NOT decrypted by the bootloader
(clear in the stock V0.15 file; found 2026-12-14 on the radio: the end of an
image stayed encrypted in the flash -- the ACARS overlay, then the SSB patch):
they are left clear here. The file must be a multiple of 56 bytes (pad to 168)."""
import sys
TAIL = 10 * 56            # last packets, left clear by the bootloader


def crypt(d, skip=False, start=0x800):
    if len(d) % 56:
        raise SystemExit("size %d: not a multiple of 56 bytes (pad to 168)" % len(d))
    out = bytearray(d)
    for i in range(start, len(out) - TAIL):
        r = i % 168
        if r < 56: continue
        k = (b"KDHT" if r < 112 else b"RBGI")[i % 4]
        b = out[i]
        if skip:
            if b in (0, 0xFF): continue
            x = b ^ k
            if x in (0, 0xFF): continue
            out[i] = x
        else:
            out[i] = b ^ k
    return bytes(out)
if __name__ == "__main__":
    skip = "--skip" in sys.argv
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    open(a[1], "wb").write(crypt(open(a[0], "rb").read(), skip))
