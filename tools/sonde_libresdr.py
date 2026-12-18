#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Trames de radiosonde Meteomodem M10 / M20 d'essai emises par un LibreSDR /
PlutoSDR (FSK, Manchester differentiel, 9615 / 9600 symboles/s), pour essayer
le decodeur de radiosondes d'un poste.

    python3 tools/sonde_libresdr.py                    434,2 MHz, M10, une trame par seconde
    python3 tools/sonde_libresdr.py --type m20 --nombre 20 --gain -40

L'altitude de chaque trame porte son numero : 1000 m + n (trame 7 = 1007 m).
Position fixe 48,85000 N 2,35000 E. Arret : Ctrl-C (l'emetteur du SDR est
alors coupe).

Format d'apres le decodeur du depot (openrtx/src/protocols/DECODERS/
sonde_m10.c, lui-meme d'apres rs1729/RS m10m20mod.c) : 32 symboles d'en-tete
puis, pour chaque bit, deux symboles ; le bit Manchester vaut 1 si le second
symbole est plus haut que le premier ; bit de trame = 1 si le bit Manchester
est egal au precedent, premier bit = 0 ; somme de controle sur les deux
derniers octets.

Il faut : numpy, les outils libiio, et pocsag_libresdr.py a cote de ce fichier.
N'emettre que la ou l'on en a le droit, a faible niveau.
"""
import argparse, os, subprocess, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pocsag_libresdr import FS, OFFSET, BLOCK, tx_setup, tx_restore, tx_power

DEV = 3000                              # excursion, Hz
HEADER = "10011001100110010100110010011001"


def checksum(data):
    c = 0
    for b in data:
        c1 = c & 0xFF
        b = ((b >> 1) | ((b & 1) << 7)) & 0xFF
        b ^= (b >> 2) & 0xFF
        t6 = (c & 1) ^ ((c >> 2) & 1) ^ ((c >> 4) & 1)
        t7 = ((c >> 1) & 1) ^ ((c >> 3) & 1) ^ ((c >> 5) & 1)
        t = (c & 0x3F) | (t6 << 6) | (t7 << 7)
        s = (c >> 7) & 0xFF
        s ^= (s >> 2) & 0xFF
        c = (c1 << 8) | (b ^ t ^ s)
    return c


def be32(v):
    return list((v & 0xFFFFFFFF).to_bytes(4, "big"))


def frame_m10(n):
    f = [0] * 101
    f[0], f[1], f[2] = 0x64, 0x9F, 0x20
    bam = 1073741824.0 / 90.0
    f[0x0A:0x0E] = be32(((12 * 3600 + n) * 1000) % (7 * 86400 * 1000))   # heure GPS
    f[0x0E:0x12] = be32(int(48.85 * bam))
    f[0x12:0x16] = be32(int(2.35 * bam))
    f[0x16:0x1A] = be32((1000 + n) * 1000)                               # altitude, mm
    f[0x1E] = 9                                                          # satellites
    f[0x5D:0x62] = [0x01, 0x00, 0x91, 0x34, 0x12]                        # numero de serie
    cs = checksum(f[:0x63])
    f[0x63], f[0x64] = cs >> 8, cs & 0xFF
    return f, 9615


def frame_m20(n):
    f = [0] * 70
    f[0], f[1] = 0x45, 0x20
    alt = (1000 + n) * 100                                               # cm, 24 bits
    f[0x08:0x0B] = list(alt.to_bytes(3, "big"))
    f[0x1C:0x20] = be32(int(48.85 * 1e6))
    f[0x20:0x24] = be32(int(2.35 * 1e6))
    cs = checksum(f[:0x44])
    f[0x44], f[0x45] = cs >> 8, cs & 0xFF
    return f, 9600


def symbols(frame):
    sym = [1, 0] * 48                                                    # preambule
    sym += [int(c) for c in HEADER]
    prev = 0
    for k, byte in enumerate(frame):
        for i in range(8):
            fb = (byte >> (7 - i)) & 1
            if k == 0 and i == 0:
                m = 0                                                    # premier bit : libre
            else:
                m = prev if fb else 1 - prev
            sym += [0, 1] if m else [1, 0]                               # 1 : second symbole plus haut
            prev = m
    return sym


def modulate(sym, baud):
    sps = FS / baud
    n = int(len(sym) * sps)
    idx = np.minimum((np.arange(n) / sps).astype(np.int64), len(sym) - 1)
    f = np.where(np.asarray(sym)[idx] > 0, DEV, -DEV).astype(np.float64)
    k = max(1, int(sps / 2))
    f = np.convolve(f, np.ones(k) / k, mode="same")                     # fronts adoucis
    lead = np.zeros(int(FS * 0.03))
    f = np.concatenate([lead, f, lead])
    ph = 2 * np.pi * np.cumsum(f + OFFSET) / FS
    iq = np.zeros(2 * len(ph), dtype=np.int16)
    iq[0::2] = (0.6 * 32767 * np.cos(ph)).astype(np.int16)
    iq[1::2] = (0.6 * 32767 * np.sin(ph)).astype(np.int16)
    return iq


def main():
    ap = argparse.ArgumentParser(description="Trames de radiosonde M10 / M20 d'essai sur LibreSDR / PlutoSDR")
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--frequence", type=float, default=434.2, help="MHz")
    ap.add_argument("--type", default="m10", choices=("m10", "m20"))
    ap.add_argument("--periode", type=float, default=1.0, help="secondes entre deux trames")
    ap.add_argument("--nombre", type=int, default=10, help="nombre de trames")
    ap.add_argument("--gain", type=float, default=-30.0, help="attenuation de sortie, dB (0 = maximum)")
    ap.add_argument("--premier", type=int, default=1, help="numero de la premiere trame")
    a = ap.parse_args()

    parts = []
    for k in range(a.nombre):
        fr, baud = (frame_m10 if a.type == "m10" else frame_m20)(k + a.premier)
        iq = modulate(symbols(fr), baud)
        pad = int(a.periode * FS) - len(iq) // 2
        if pad > 0:                                                      # porteuse pure jusqu'a la trame suivante
            ph = 2 * np.pi * OFFSET * np.arange(pad) / FS
            c = np.zeros(2 * pad, dtype=np.int16)
            c[0::2] = (0.6 * 32767 * np.cos(ph)).astype(np.int16)
            c[1::2] = (0.6 * 32767 * np.sin(ph)).astype(np.int16)
            iq = np.concatenate([iq, c])
        parts.append(iq)
        print("trame %d : %s altitude %d m" % (k + a.premier, a.type.upper(), 1000 + k + a.premier))
    iq = np.concatenate(parts)
    iq = np.concatenate([iq, np.zeros(2 * ((-(len(iq) // 2)) % BLOCK), dtype=np.int16)])

    before = tx_setup(a.uri, a.frequence * 1e6, a.gain)
    print("%.4f MHz, attenuation %.0f dB, %d trames %s, %.1f s d'emission"
          % (a.frequence, -a.gain, a.nombre, a.type.upper(), len(iq) / 2 / FS))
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
