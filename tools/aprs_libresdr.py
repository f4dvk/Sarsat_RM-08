#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Trames APRS d'essai (AX.25 UI, AFSK 1200 Bd : 1200 / 2200 Hz, FM +-3 kHz)
emises par un LibreSDR / PlutoSDR, pour essayer le decodeur APRS d'un poste.

    python3 tools/aprs_libresdr.py                    434,2 MHz, 10 trames, une toutes les 2 s
    python3 tools/aprs_libresdr.py --nombre 20 --gain -40

Indicatif source TEST-1 vers APRS, position fixe 49 30,00 N 3 15,00 E ; le
commentaire porte le numero de la trame : "Essai n 7".
N'emettre que la ou l'on en a le droit, a faible niveau.
Il faut : numpy, les outils libiio, et pocsag_libresdr.py a cote de ce fichier.
"""
import argparse, os, subprocess, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pocsag_libresdr import FS, OFFSET, BLOCK, tx_setup, tx_restore, tx_power

BAUD = 1200
MARK, SPACE = 1200.0, 2200.0
DEV = 3000.0                                    # excursion crete, Hz


def addr(call, last):
    name, _, ssid = call.partition("-")
    b = [(ord(c) << 1) for c in name.ljust(6)[:6]]
    b.append(0x60 | ((int(ssid or 0) & 15) << 1) | (1 if last else 0))
    return b


def fcs(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    crc ^= 0xFFFF
    return [crc & 0xFF, crc >> 8]


def frame_bits(info):
    data = addr("APRS", False) + addr("TEST-1", True) + [0x03, 0xF0] + list(info.encode("ascii"))
    data += fcs(data)
    bits, ones = [], 0
    for byte in data:                                       # poids faible d'abord, bourrage
        for k in range(8):
            b = (byte >> k) & 1
            bits.append(b)
            ones = ones + 1 if b else 0
            if ones == 5:
                bits.append(0)
                ones = 0
    flag = [0, 1, 1, 1, 1, 1, 1, 0]
    return flag * 40 + bits + flag * 3


def audio(bits, fs):
    """NRZI (un 0 change de tonalite) puis AFSK a phase continue : frequence instantanee"""
    tone, f = MARK, []
    for b in bits:
        if b == 0:
            tone = SPACE if tone == MARK else MARK
        f.append(tone)
    spb = fs / BAUD
    n = int(len(f) * spb)
    idx = np.minimum((np.arange(n) / spb).astype(np.int64), len(f) - 1)
    ph = 2 * np.pi * np.cumsum(np.asarray(f)[idx]) / fs
    return np.sin(ph)


def main():
    ap = argparse.ArgumentParser(description="Trames APRS d'essai sur LibreSDR / PlutoSDR")
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--frequence", type=float, default=434.2, help="MHz")
    ap.add_argument("--periode", type=float, default=2.0)
    ap.add_argument("--nombre", type=int, default=10)
    ap.add_argument("--gain", type=float, default=-30.0, help="attenuation de sortie, dB (0 = maximum)")
    ap.add_argument("--premier", type=int, default=1)
    a = ap.parse_args()

    parts = []
    for k in range(a.nombre):
        n = a.premier + k
        x = audio(frame_bits("!4930.00N/00315.00E-Essai n %d" % n), FS)
        lead = np.zeros(int(0.05 * FS))                     # 50 ms de porteuse
        dev = np.concatenate([lead, DEV * x, lead])
        ph = 2 * np.pi * np.cumsum(dev + OFFSET) / FS
        iq = np.zeros(2 * len(ph), dtype=np.int16)
        iq[0::2] = (0.6 * 32767 * np.cos(ph)).astype(np.int16)
        iq[1::2] = (0.6 * 32767 * np.sin(ph)).astype(np.int16)
        pad = int(a.periode * FS) - len(ph)
        if pad > 0:
            iq = np.concatenate([iq, np.zeros(2 * pad, dtype=np.int16)])
        parts.append(iq)
        print("trame %d : TEST-1 \"Essai n %d\"" % (k + 1, n))
    iq = np.concatenate(parts)
    iq = np.concatenate([iq, np.zeros(2 * ((-(len(iq) // 2)) % BLOCK), dtype=np.int16)])

    before = tx_setup(a.uri, a.frequence * 1e6, a.gain)
    print("%.4f MHz, attenuation %.0f dB, %d trames" % (a.frequence, -a.gain, a.nombre))
    try:
        tx_power(a.uri, True)
        subprocess.run(["iio_writedev", "-u", a.uri, "-b", str(BLOCK),
                        "cf-ad9361-dds-core-lpc", "voltage0", "voltage1"],
                       input=iq.tobytes(), capture_output=True)
    except KeyboardInterrupt:
        pass
    finally:
        tx_power(a.uri, False)
        tx_restore(a.uri, before)
        print("emetteur coupe")


if __name__ == "__main__":
    main()
