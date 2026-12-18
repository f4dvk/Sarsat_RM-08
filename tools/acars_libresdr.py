#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Trames ACARS d'essai emises par un LibreSDR / PlutoSDR : porteuse modulee en
amplitude par un signal MSK 2400 bit/s (2400 Hz = meme bit, 1200 Hz = bit
change), pour essayer le decodeur ACARS d'un poste.

    python3 tools/acars_libresdr.py                    434,2 MHz, une trame toutes les 5 s
    python3 tools/acars_libresdr.py --nombre 10 --gain -20 --taux 0.8

Le texte de chaque trame porte un numero : "ACARS n 7 F4DVK".
Arret : Ctrl-C (l'emetteur du SDR est alors coupe).

Il faut : numpy, les outils libiio, et pocsag_libresdr.py a cote de ce fichier.
N'emettre que la ou l'on en a le droit (pas en bande aviation), a faible niveau.
"""
import argparse, os, subprocess, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pocsag_libresdr import FS, OFFSET, BLOCK, tx_setup, tx_restore, tx_power

BPS = 2400


def par(c):
    """parite impaire sur le bit 7"""
    c &= 0x7F
    return c | (0x80 if bin(c).count("1") % 2 == 0 else 0)


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def block(addr, label, bid, text, msgno, flight):
    body = [ord("2")] + [ord(c) for c in addr.rjust(7, ".")] + [0x15] + \
           [ord(c) for c in label] + [ord(bid), 0x02]
    body += [ord(c) for c in msgno] + [ord(c) for c in flight.ljust(6)]
    body += [ord(c) for c in text] + [0x03]
    body = [par(c) for c in body]
    crc = crc16(body)
    return [0xAB, 0x2A, 0x16, 0x16, 0x01] + body + [crc & 0xFF, crc >> 8, 0x7F]


def modulate(byts, depth, level):
    bits = [1] * 128                                   # pre-cle
    for b in byts:
        bits += [(b >> i) & 1 for i in range(8)]       # poids faible d'abord
    bits += [1] * 16
    b = np.asarray(bits)
    same = np.concatenate([[1], (b[1:] == b[:-1]).astype(int)])
    spb = FS / BPS
    n = int(len(bits) * spb)
    idx = np.minimum((np.arange(n) / spb).astype(np.int64), len(bits) - 1)
    f = np.where(same[idx] > 0, 2400.0, 1200.0)
    audio = np.cos(2 * np.pi * np.cumsum(f) / FS)      # phase continue
    lead = np.zeros(int(FS * 0.15))                    # porteuse nue avant et apres
    env = 1.0 + depth * np.concatenate([lead, audio, lead])
    ph = 2 * np.pi * OFFSET * np.arange(len(env)) / FS
    a = level * 32767 / (1.0 + depth)
    iq = np.zeros(2 * (len(env) + int(FS * 0.2)), dtype=np.int16)
    iq[0:2 * len(env):2] = (a * env * np.cos(ph)).astype(np.int16)
    iq[1:2 * len(env):2] = (a * env * np.sin(ph)).astype(np.int16)
    pad = (-(len(iq) // 2)) % BLOCK
    return np.concatenate([iq, np.zeros(2 * pad, dtype=np.int16)])


def main():
    ap = argparse.ArgumentParser(description="Trames ACARS d'essai sur LibreSDR / PlutoSDR")
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--frequence", type=float, default=434.2, help="MHz")
    ap.add_argument("--periode", type=float, default=5.0, help="secondes entre deux debuts de trame")
    ap.add_argument("--nombre", type=int, default=0, help="nombre de trames, 0 = sans fin")
    ap.add_argument("--gain", type=float, default=-30.0, help="attenuation de sortie, dB (0 = maximum)")
    ap.add_argument("--taux", type=float, default=0.8, help="taux de modulation, 0 a 1")
    ap.add_argument("--indicatif", default="F4DVK")
    ap.add_argument("--premier", type=int, default=1, help="numero de la premiere trame")
    a = ap.parse_args()

    before = tx_setup(a.uri, a.frequence * 1e6, a.gain)
    print("%.4f MHz AM, attenuation %.0f dB, taux %.0f %%, une trame toutes les %.0f s (Ctrl-C pour arreter)"
          % (a.frequence, -a.gain, a.taux * 100, a.periode))
    n = 0
    try:
        while a.nombre == 0 or n < a.nombre:
            t0 = time.time()
            n += 1
            num = n + a.premier - 1
            text = "ACARS n %d %s" % (num, a.indicatif)
            iq = modulate(block("F-TEST", "H1", str(num % 10), text, "M%02dA" % (num % 100), "TS0001"),
                          a.taux, 0.9)
            tx_power(a.uri, True)
            r = subprocess.run(["iio_writedev", "-u", a.uri, "-b", str(BLOCK),
                                "cf-ad9361-dds-core-lpc", "voltage0", "voltage1"],
                               input=iq.tobytes(), capture_output=True)
            tx_power(a.uri, False)
            took = time.time() - t0
            print("%s  trame %d : %-22s %.1f s d'antenne%s"
                  % (time.strftime("%H:%M:%S"), num, text, len(iq) / 2 / FS,
                     "" if r.returncode == 0 else "  ERREUR iio_writedev : " + r.stderr.decode()[-80:]))
            if took < a.periode:
                time.sleep(a.periode - took)
    except KeyboardInterrupt:
        pass
    finally:
        tx_power(a.uri, False)
        tx_restore(a.uri, before)
        print("emetteur coupe")


if __name__ == "__main__":
    main()
