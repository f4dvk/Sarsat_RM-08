#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Trames ISM 433 MHz d'essai (tout-ou-rien) emises par un LibreSDR / PlutoSDR,
pour essayer le decodeur ISM d'un poste :

  - une sonde meteo "Nexus" (PPM, 36 bits, 12 repetitions) dont la
    temperature porte le numero de la trame : 20,1 C = trame 1, 20,2 C = 2...
  - une telecommande EV1527 (PWM, 24 bits, 8 repetitions) dont le code porte
    le numero de la trame.

    python3 tools/ism_libresdr.py                    433,92 MHz, les deux, une trame / 5 s
    python3 tools/ism_libresdr.py --types nexus --nombre 10 --gain -20

Arret : Ctrl-C (l'emetteur du SDR est alors coupe).
Il faut : numpy, les outils libiio, et pocsag_libresdr.py a cote de ce fichier.
"""
import argparse, os, subprocess, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pocsag_libresdr import FS, OFFSET, BLOCK, tx_setup, tx_restore, tx_power


def nexus(num):
    """liste de (porteuse_us, silence_us)"""
    temp = 200 + num % 800                                 # dixiemes de degre
    v = (0xA5 << 28) | (1 << 27) | (0 << 24) | (temp << 12) | (0xF << 8) | 55
    bits = [(v >> (35 - i)) & 1 for i in range(36)]
    row = [(500, 2000 if b else 1000) for b in bits] + [(500, 4000)]
    return row * 12, "Nexus %.1f C 55 %%" % (temp / 10.0)


def ev1527(num):
    code = (0x5A300 | (num & 0xFF)) << 4 | 0x8
    bits = [(code >> (23 - i)) & 1 for i in range(24)]
    t = 320
    row = [(t, 31 * t)] + [((3 * t, t) if b else (t, 3 * t)) for b in bits]
    return row * 8 + [(t, 31 * t)], "EV1527 code %06X" % code


def modulate(pulses, level):
    env = [np.zeros(int(FS * 0.05))]
    for on, off in pulses:
        env.append(np.ones(int(FS * on / 1e6)))
        env.append(np.zeros(int(FS * off / 1e6)))
    env.append(np.zeros(int(FS * 0.2)))
    e = np.concatenate(env)
    ph = 2 * np.pi * OFFSET * np.arange(len(e)) / FS
    a = level * 32767
    iq = np.zeros(2 * len(e), dtype=np.int16)
    iq[0::2] = (a * e * np.cos(ph)).astype(np.int16)
    iq[1::2] = (a * e * np.sin(ph)).astype(np.int16)
    pad = (-len(e)) % BLOCK
    return np.concatenate([iq, np.zeros(2 * pad, dtype=np.int16)])


def main():
    ap = argparse.ArgumentParser(description="Trames ISM d'essai sur LibreSDR / PlutoSDR")
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--frequence", type=float, default=433.92, help="MHz")
    ap.add_argument("--types", default="nexus,ev1527")
    ap.add_argument("--periode", type=float, default=5.0)
    ap.add_argument("--nombre", type=int, default=0, help="nombre de trames, 0 = sans fin")
    ap.add_argument("--gain", type=float, default=-30.0, help="attenuation de sortie, dB (0 = maximum)")
    ap.add_argument("--premier", type=int, default=1)
    ap.add_argument("--hache", action="store_true",
                    help="emetteur coupe entre les trames (sinon, avec --nombre, emission continue)")
    a = ap.parse_args()
    kinds = a.types.split(",")
    before = tx_setup(a.uri, a.frequence * 1e6, a.gain)
    print("%.4f MHz tout-ou-rien, attenuation %.0f dB, %s, une trame toutes les %.0f s"
          % (a.frequence, -a.gain, kinds, a.periode))
    if a.nombre > 0 and not a.hache:
        # one stream, the transmitter on from start to end: switching it on
        # for each frame gave a burst of power at each start, read by the
        # radio as a strong signal (2026-12-06)
        parts = []
        for k in range(a.nombre):
            kind = kinds[k % len(kinds)]
            pulses, text = (nexus if kind == "nexus" else ev1527)(k + a.premier)
            iq = modulate(pulses, 0.9)
            pad = int(a.periode * FS) - len(iq) // 2
            if pad > 0:
                iq = np.concatenate([iq, np.zeros(2 * pad, dtype=np.int16)])
            parts.append(iq)
            print("trame %d : %s" % (k + a.premier, text))
        iq = np.concatenate(parts)
        iq = np.concatenate([iq, np.zeros(2 * ((-(len(iq) // 2)) % BLOCK), dtype=np.int16)])
        try:
            tx_power(a.uri, True)
            subprocess.run(["iio_writedev", "-u", a.uri, "-b", str(BLOCK),
                            "cf-ad9361-dds-core-lpc", "voltage0", "voltage1"],
                           input=iq.tobytes(), capture_output=True)
        finally:
            tx_power(a.uri, False)
            tx_restore(a.uri, before)
            print("emetteur coupe")
        return
    n = 0
    try:
        while a.nombre == 0 or n < a.nombre:
            t0 = time.time()
            kind = kinds[n % len(kinds)]
            n += 1
            num = n + a.premier - 1
            pulses, text = (nexus if kind == "nexus" else ev1527)(num)
            iq = modulate(pulses, 0.9)
            tx_power(a.uri, True)
            r = subprocess.run(["iio_writedev", "-u", a.uri, "-b", str(BLOCK),
                                "cf-ad9361-dds-core-lpc", "voltage0", "voltage1"],
                               input=iq.tobytes(), capture_output=True)
            tx_power(a.uri, False)
            print("%s  trame %d : %s%s" % (time.strftime("%H:%M:%S"), num, text,
                  "" if r.returncode == 0 else "  ERREUR iio_writedev : " + r.stderr.decode()[-80:]))
            took = time.time() - t0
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
