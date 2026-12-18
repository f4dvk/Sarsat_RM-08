#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Salves de balise de detresse COSPAS-SARSAT 1re generation (406 MHz, C/S
T.001) emises par un LibreSDR / PlutoSDR, pour essayer le decodeur SARSAT
d'un poste : 160 ms de porteuse pure puis 144 bits (trame longue) en
Manchester (biphase-L) a 400 bit/s, modulation de phase +-1,1 rad, fronts de
150 us ; BCH-1 (82,61) et BCH-2 (38,26) calcules.

    python3 tools/sarsat_libresdr.py                    434,2 MHz, une salve / 5 s
    python3 tools/sarsat_libresdr.py --nombre 10 --gain -40 --test

Protocole « utilisateur, numero de serie », pays 227 (France), position
49,5 N 3,25 E ; le numero de serie porte le numero de la salve. --test
emet le mot de synchro d'essai (011010000) au lieu du normal.

N'emettre JAMAIS sur 406,0-406,1 MHz (bande reservee aux vraies balises) :
la frequence par defaut est 434,2 MHz, a faible niveau.
Il faut : numpy, les outils libiio, et pocsag_libresdr.py a cote de ce fichier.
"""
import argparse, os, subprocess, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pocsag_libresdr import FS, OFFSET, BLOCK, tx_setup, tx_restore, tx_power

BAUD = 400
PHI = 1.1                       # rad
RISE = 150e-6                   # s


def bits_of(v, n):
    return [(v >> (n - 1 - i)) & 1 for i in range(n)]


def bch(data, gen, r):
    """reste de data * x^r par gen (data : liste de bits, poids fort d'abord)"""
    reg = 0
    for b in data + [0] * r:
        reg = (reg << 1) | b
        if reg >> r:
            reg ^= gen
    return bits_of(reg, r)


def frame(serial, test=False):
    pdf1 = [1, 1]                                   # trame longue, protocole utilisateur
    pdf1 += bits_of(227, 10)                        # pays : France
    pdf1 += [0, 1, 1]                               # protocole : numero de serie
    pdf1 += [0, 0, 0]                               # type : EPIRB a flotteur
    pdf1 += [0]                                     # pas de certificat
    pdf1 += bits_of(serial & 0xFFFFF, 20)          # numero de serie
    pdf1 += bits_of(0, 18)                          # reserve, certificat
    pdf1 += [0, 1]                                  # dispositif auxiliaire 121,5 MHz
    pdf1 = pdf1[:61] + [0] * (61 - len(pdf1))
    lat, lon = 49.5, 3.25
    pdf2 = [0]                                      # position : externe
    pdf2 += [0] + bits_of(int(lat), 7) + bits_of(int((lat % 1) * 15 + 0.5), 4)
    pdf2 += [0] + bits_of(int(lon), 8) + bits_of(int((lon % 1) * 15 + 0.5), 4)
    pdf2 = pdf2[:26] + [0] * (26 - len(pdf2))
    sync = [1] * 15 + ([0, 1, 1, 0, 1, 0, 0, 0, 0] if test else [0, 0, 0, 1, 0, 1, 1, 1, 1])
    return sync + pdf1 + bch(pdf1, 0x26D9E3, 21) + pdf2 + bch(pdf2, 0x1539, 12)


def phase(bits, fs):
    """phase instantanee (rad) : porteuse 160 ms, 144 bits biphase-L, 30 ms de porteuse"""
    half = []
    for b in bits:
        half += [1, -1] if b else [-1, 1]
    spb2 = fs / (2 * BAUD)
    n = int(len(half) * spb2)
    idx = np.minimum((np.arange(n) / spb2).astype(np.int64), len(half) - 1)
    p = PHI * np.asarray(half, dtype=np.float64)[idx]
    k = int(RISE * fs)
    if k >= 3:                                                     # fronts en cosinus sureleve
        w = 0.5 - 0.5 * np.cos(2 * np.pi * (np.arange(k) + 0.5) / k)
        p = np.convolve(p, w / w.sum(), mode="same")
    lead = np.zeros(int(0.160 * fs)) + p[0]
    tail = np.zeros(int(0.030 * fs)) + p[-1]
    return np.concatenate([lead, p, tail])


def main():
    ap = argparse.ArgumentParser(description="Salves de balise 406 (1re generation) d'essai sur LibreSDR / PlutoSDR")
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--frequence", type=float, default=434.2, help="MHz (jamais 406,0-406,1)")
    ap.add_argument("--periode", type=float, default=5.0)
    ap.add_argument("--nombre", type=int, default=6)
    ap.add_argument("--gain", type=float, default=-30.0, help="attenuation de sortie, dB (0 = maximum)")
    ap.add_argument("--premier", type=int, default=1)
    ap.add_argument("--test", action="store_true", help="mot de synchro d'essai")
    a = ap.parse_args()
    if 405.9 <= a.frequence <= 406.2:
        sys.exit("406,0-406,1 MHz est reserve aux vraies balises de detresse")

    parts = []
    for k in range(a.nombre):
        p = phase(frame(a.premier + k, a.test), FS)
        ph = 2 * np.pi * OFFSET * np.arange(len(p)) / FS + p
        iq = np.zeros(2 * len(ph), dtype=np.int16)
        iq[0::2] = (0.6 * 32767 * np.cos(ph)).astype(np.int16)
        iq[1::2] = (0.6 * 32767 * np.sin(ph)).astype(np.int16)
        pad = int(a.periode * FS) - len(ph)
        if pad > 0:
            iq = np.concatenate([iq, np.zeros(2 * pad, dtype=np.int16)])
        parts.append(iq)
        print("salve %d : numero de serie %d" % (k + 1, a.premier + k))
    iq = np.concatenate(parts)
    iq = np.concatenate([iq, np.zeros(2 * ((-(len(iq) // 2)) % BLOCK), dtype=np.int16)])

    before = tx_setup(a.uri, a.frequence * 1e6, a.gain)
    print("%.4f MHz, attenuation %.0f dB, %d salves" % (a.frequence, -a.gain, a.nombre))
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
