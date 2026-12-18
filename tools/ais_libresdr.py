#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Trames AIS d'essai (message 1, rapport de position) emises par un LibreSDR /
PlutoSDR, pour essayer le decodeur Marine d'un poste : GMSK 9600 bit/s,
BT 0,4, excursion +-2,4 kHz, HDLC (fanion, bourrage de bits, CRC-16), NRZI.
Meme emetteur que le banc tests/decoders/test_ais.c, porte en Python.

    python3 tools/ais_libresdr.py                    434,2 MHz, 10 trames, une par seconde
    python3 tools/ais_libresdr.py --nombre 30 --gain -40

Le MMSI de chaque trame porte son numero : 227000000 + n. Position fixe
49,5 N 3,25 E, 12,3 noeuds, route 45 degres.

N'emettre JAMAIS sur les canaux AIS (161,975 / 162,025 MHz) ni dans la
bande marine : 434,2 MHz par defaut, a faible niveau.
Il faut : numpy, les outils libiio, et pocsag_libresdr.py a cote de ce fichier.
"""
import argparse, os, subprocess, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pocsag_libresdr import FS, OFFSET, BLOCK, tx_setup, tx_restore, tx_power

BAUD = 9600
DEV = 2400.0


def put(bits, start, width, v):
    for i in range(width):
        bits[start + i] = (v >> (width - 1 - i)) & 1


def message1(mmsi, lat=49.5, lon=3.25, sog=123, cog=450, hdg=45):
    b = [0] * 168
    put(b, 0, 6, 1)
    put(b, 6, 2, 0)
    put(b, 8, 30, mmsi)
    put(b, 38, 4, 0)                                    # en route au moteur
    put(b, 42, 8, (-128) & 0xFF)                       # giration : non dispo
    put(b, 50, 10, sog)
    put(b, 60, 1, 1)
    put(b, 61, 28, round(lon * 600000) & ((1 << 28) - 1))
    put(b, 89, 27, round(lat * 600000) & ((1 << 27) - 1))
    put(b, 116, 12, cog)
    put(b, 128, 9, hdg)
    put(b, 137, 6, 37)
    put(b, 148, 1, 1)
    put(b, 149, 19, 0x7FFFF)
    return b


def wire(msg):
    """octets poids faible d'abord, CRC CCITT pose a 1, complemente ;
    montee, apprentissage, fanion, bourrage, fanion, tampon"""
    d = []
    crc = 0xFFFF
    for i in range(len(msg) // 8):
        byte = msg[8 * i:8 * i + 8]
        for k in range(8):
            bit = byte[7 - k]
            d.append(bit)
            top = ((crc >> 15) & 1) ^ bit
            crc = (crc << 1) & 0xFFFF
            if top:
                crc ^= 0x1021
    crc ^= 0xFFFF
    d += [(crc >> k) & 1 for k in range(15, -1, -1)]
    w = [1] * 8 + [i & 1 for i in range(24)] + [0, 1, 1, 1, 1, 1, 1, 0]
    ones = 0
    for bit in d:
        w.append(bit)
        if bit:
            ones += 1
            if ones == 5:
                w.append(0)
                ones = 0
        else:
            ones = 0
    return w + [0, 1, 1, 1, 1, 1, 1, 0] + [1] * 6


def deviation(bits, fs):
    """NRZI puis filtre gaussien BT 0,4 ; rend l'excursion en Hz"""
    spb = fs / BAUD
    level, nrz = 1, []
    for b in bits:
        if not b:
            level = -level
        nrz.append(level)
    n = int(len(nrz) * spb)
    idx = np.minimum((np.arange(n) / spb).astype(np.int64), len(nrz) - 1)
    x = np.asarray(nrz, dtype=np.float64)[idx]
    sigma = np.sqrt(np.log(2.0)) / (2 * np.pi * 0.4) * spb
    r = int(np.ceil(3.5 * sigma))
    t = np.arange(-r, r + 1)
    g = np.exp(-0.5 * (t / sigma) ** 2)
    return DEV * np.convolve(x, g / g.sum(), mode="same")


def main():
    ap = argparse.ArgumentParser(description="Trames AIS d'essai sur LibreSDR / PlutoSDR")
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--frequence", type=float, default=434.2, help="MHz (jamais la bande marine)")
    ap.add_argument("--periode", type=float, default=1.0)
    ap.add_argument("--nombre", type=int, default=10)
    ap.add_argument("--gain", type=float, default=-30.0, help="attenuation de sortie, dB (0 = maximum)")
    ap.add_argument("--premier", type=int, default=1)
    a = ap.parse_args()
    if 155.0 <= a.frequence <= 163.0:
        sys.exit("bande marine VHF : interdit")

    parts = []
    for k in range(a.nombre):
        mmsi = 227000000 + a.premier + k
        f = deviation(wire(message1(mmsi)), FS)
        lead = np.zeros(int(0.002 * FS))                       # 2 ms de porteuse
        f = np.concatenate([lead, f, lead])
        ph = 2 * np.pi * np.cumsum(f + OFFSET) / FS
        iq = np.zeros(2 * len(ph), dtype=np.int16)
        iq[0::2] = (0.6 * 32767 * np.cos(ph)).astype(np.int16)
        iq[1::2] = (0.6 * 32767 * np.sin(ph)).astype(np.int16)
        pad = int(a.periode * FS) - len(ph)
        if pad > 0:
            iq = np.concatenate([iq, np.zeros(2 * pad, dtype=np.int16)])
        parts.append(iq)
        print("trame %d : MMSI %d" % (k + 1, mmsi))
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
