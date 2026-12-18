#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright 2026 Sarsat_DM-1701 contributors
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Build the AMBE+2 codec area of the Sarsat DM-1701 firmware from the user's
own official Baofeng firmware. Nothing of the official firmware is stored in
this repository: this script only knows where the codec sits in the official
image, checks it by SHA-256, moves it and writes the header the firmware
looks for (openrtx/include/protocols/DMR/ambe.h).

Input: the 0x0800C000 segment of "DM-1701(noCSV)-V02.06.bin" unwrapped with
    radio_tool --unwrap -i "DM-1701(noCSV)-V02.06.bin" -o official.bin
    (-> official.bin_0x0800c000). ./build.sh dmr does all of it.
Output: a binary to flash at 0x080A0000 (a second segment of the wrapped
firmware).

The codec (DVSI AMBE+2 library) is self-contained: 186 functions in
0x080770F0-0x080867C0 plus tables in 0x080D4790-0x080E6840 (a Golay helper
lives there too), no fixed RAM, states passed by pointer, plain AAPCS. Its
absolute references are 74 literal-pool words, found by recursive-descent
disassembly from the 10 entry points and by tracing an emulated run; they
are rebased here. The relocated area was checked under emulation, alone in
an otherwise erased flash: 973 frames of speech, tones, DTMF, noise and
clipping, at 0 % and 8 % bit errors, sample-exact with the original.

usage: dmr_codec.py official.bin_0x0800c000 codec_area.bin
       dmr_codec.py --pad firmware.bin

--pad completes the firmware with 0xFF to a multiple of 1 KiB, to be done
before wrapping it with the codec as a second segment: the TYT file is
XOR-ciphered with a 1 KiB key running over all the segments one after the
other, while the radio deciphers each 1 KiB block it receives from the start
of the key. A first segment of any other length shifts the key under the
second one, which is then written scrambled (seen on the DM-1701 on
2026-11-12: "codec absent"). The official files have 1 KiB multiples.
"""

import hashlib
import struct
import sys
import zlib

SEG_BASE = 0x0800C000
SEG_SIZE = 901120
SEG_SHA = '4140c68cefd9c6768f31c7380666d456d7f960ed3fd994b617b78fab720ce40c'
SOURCE = b'DM-1701 noCSV V02.06'

C0, C1 = 0x080770F0, 0x080867C0         # code
R0, R1 = 0x080D4790, 0x080E6840         # tables
CODE_SHA = '2e3b275888d5419dada1c2e03ad12f3d34b422320d48653eca387321a84ef71f'
DATA_SHA = 'c7dda77e3d3a5d01f1fe85a504c645cdbe0acf2fa6cf9677bdbc35817c7e1560'

# entry points in the official image, order of ambeHeader_t
ENTRIES = [
    0x08077220,     # enc      encode 80 samples
    0x080776C8,     # dec      decode 80 samples
    0x08077374,     # encInit
    0x080777C0,     # decInit
    0x080775BC,     # auxInit  FEC states
    0x080775D8,     # ecc      49 -> 72 bits
    0x08077C44,     # fecDec   72 -> 49 bits + status
    0x08077938,     # encSet1
    0x080772B0,     # encSet2
    0x08077778,     # decSet
]

# literal-pool words holding an absolute address inside the code or tables
PATCH = [
    0x0807721C, 0x08077688, 0x0807768C, 0x08077B9C, 0x08077C3C, 0x08077C40,
    0x08078050, 0x08078054, 0x08078058, 0x0807805C, 0x08078134, 0x08079368,
    0x0807982C, 0x08079830, 0x0807A318, 0x0807A628, 0x0807A8B8, 0x0807AC48,
    0x0807AD4C, 0x0807AE20, 0x0807B020, 0x0807B024, 0x0807B210, 0x0807B214,
    0x0807BEFC, 0x0807BFC4, 0x0807C0B4, 0x0807CF90, 0x0807CF94, 0x0807D1A4,
    0x0807D264, 0x0807D3D8, 0x0807DBFC, 0x080803B0, 0x08080BD8, 0x08080BDC,
    0x08080BE0, 0x08080BE4, 0x08080BE8, 0x08080BEC, 0x08080BF0, 0x08080BF4,
    0x08080BF8, 0x08080BFC, 0x08080EFC, 0x080814CC, 0x08081D34, 0x08081D38,
    0x08081D3C, 0x08081D40, 0x08081D44, 0x08081D48, 0x08081D54, 0x080824F4,
    0x08082AF0, 0x08082C90, 0x08082FD0, 0x0808325C, 0x08083358, 0x080834C0,
    0x08083FF0, 0x080843F0, 0x0808501C, 0x080850D4, 0x08085190, 0x08085504,
    0x080855C0, 0x080856F0, 0x0808624C, 0x08086250, 0x0808662C, 0x08086630,
    0x08086730, 0x080DBA9C,
]

# state sizes measured under emulation (bytes written), rounded up
ENC_STATE, DEC_STATE, AUX_STATE, STACK = 0x1700, 0x800, 0x50, 3838

AREA = 0x080A0000                       # sectors 9-10, see the linker script
AREA_END = 0x080E0000                   # sector 11 = settings
MAGIC, VERSION = 0x32424D41, 1


def build(seg):
    if len(seg) != SEG_SIZE:
        sys.exit('wrong file size %d: need the 0x0800c000 segment of '
                 '"DM-1701(noCSV)-V02.06.bin" (radio_tool --unwrap)' % len(seg))
    code = bytearray(seg[C0 - SEG_BASE:C1 - SEG_BASE])
    data = bytearray(seg[R0 - SEG_BASE:R1 - SEG_BASE])
    if hashlib.sha256(code).hexdigest() != CODE_SHA or \
       hashlib.sha256(data).hexdigest() != DATA_SHA:
        sys.exit('codec not found: only DM-1701(noCSV)-V02.06 is supported')
    if hashlib.sha256(seg).hexdigest() != SEG_SHA:
        print('note: segment differs from the reference outside the codec')

    # same low 12 address bits as in the official image
    nc = AREA + 0x1000 + (C0 & 0xFFF)
    nd = ((nc + len(code)) & ~0xFFF) | (R0 & 0xFFF)
    if nd < nc + len(code):
        nd += 0x1000
    end = nd + len(data)
    assert end <= AREA_END

    def rebase(w):
        if C0 <= (w & ~1) < C1:
            return w + nc - C0
        if R0 <= w < R1:
            return w + nd - R0
        sys.exit('unexpected literal 0x%08x' % w)

    for p in PATCH:
        buf, off = (code, p - C0) if C0 <= p < C1 else (data, p - R0)
        w = struct.unpack_from('<I', buf, off)[0]
        struct.pack_into('<I', buf, off, rebase(w))

    body = bytes(code) + b'\xff' * (nd - nc - len(code)) + bytes(data)
    crc = zlib.crc32(body) & 0xFFFFFFFF
    ent = [(e + nc - C0) | 1 for e in ENTRIES]
    hdr = struct.pack('<19I32s', MAGIC, VERSION, nc, len(body), crc, *ent,
                      ENC_STATE, DEC_STATE, AUX_STATE, STACK, SOURCE)
    page = hdr + b'\xff' * (nc - AREA - len(hdr))
    out = page + body
    print('codec area 0x%08x-0x%08x (%d bytes): code 0x%08x, tables 0x%08x, '
          'crc %08x' % (AREA, AREA + len(out), len(out), nc, nd, crc))
    return out


def pad(path):
    fw = open(path, 'rb').read()
    n = -len(fw) % 1024
    open(path, 'wb').write(fw + b'\xff' * n)
    print('firmware %d -> %d bytes (1 KiB multiple)' % (len(fw), len(fw) + n))


def main():
    if len(sys.argv) == 3 and sys.argv[1] == '--pad':
        pad(sys.argv[2])
        return
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    seg = open(sys.argv[1], 'rb').read()
    open(sys.argv[2], 'wb').write(build(seg))


if __name__ == '__main__':
    main()
