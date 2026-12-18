#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Trames POCSAG d'essai emises par un LibreSDR / PlutoSDR (2-FSK, +-4,5 kHz),
a plusieurs debits, pour essayer le decodeur POCSAG d'un poste.

    python3 tools/pocsag_libresdr.py                      434,2 MHz, 512 / 1200 / 2400 Bd,
                                                          une trame toutes les 5 s, sans fin
    python3 tools/pocsag_libresdr.py --debits 1200 --nombre 10
    python3 tools/pocsag_libresdr.py --frequence 439.9875 --gain -20

Le texte de chaque trame porte son debit et un numero : "POCSAG 1200 Bd n 7 F4DVK" ;
en numerique (--format num) : "1200-0007".
Arret : Ctrl-C (l'emetteur du SDR est alors coupe).

Il faut : numpy, et les outils libiio (iio_attr, iio_writedev).
Emission radio : n'emettre que la ou l'on en a le droit, a faible niveau
(--gain est l'attenuation de sortie du SDR, en dB, 0 = maximum).
"""
import argparse, subprocess, sys, time
import numpy as np

FS      = 625_000           # echantillons par seconde : le filtre d'interpolation par 4 du
                            # SDR est mis en service (a 2,5 M/s la liaison ne suivait pas
                            # et l'emission etait hachee)
OFFSET  = 100_000           # la porteuse est a +100 kHz de l'oscillateur du SDR
DEV     = 4500              # excursion, Hz
BLOCK   = 65536             # echantillons par tampon envoye
SYNC, IDLE = 0x7CD215D8, 0x7A89C197


def codeword(d21):
    """21 bits de donnees -> mot de 32 bits : BCH(31,21) puis parite paire"""
    cw = d21 << 10
    for i in range(20, -1, -1):
        if cw & (1 << (i + 10)):
            cw ^= 0x769 << i
    cw = (d21 << 10) | (cw & 0x3FF)
    return (cw << 1) | (bin(cw).count("1") & 1)


NUMERIC = "0123456789*U -)("                                      # jeu numerique POCSAG


def frame_bits(ric, func, text, numeric=False):
    words = [codeword(((ric >> 3) << 2) | (func & 3))]             # adresse
    bits = []
    if numeric:
        for ch in text:                                            # 4 bits, poids faible d'abord
            c = NUMERIC.index(ch)
            bits += [(c >> i) & 1 for i in range(4)]
        while len(bits) % 20:                                      # complete par des espaces
            bits += [(12 >> i) & 1 for i in range(4)]
    for ch in ("" if numeric else text):
        c = ord(ch) & 0x7F
        bits += [(c >> i) & 1 for i in range(7)]                   # 7 bits, poids faible d'abord
    bits += [0] * ((-len(bits)) % 20)
    for i in range(0, len(bits), 20):
        v = 0
        for b in bits[i:i + 20]:
            v = (v << 1) | b
        words.append(codeword((1 << 20) | v))                      # message
    seq = [IDLE] * (2 * (ric & 7)) + words                         # place dans le lot
    seq += [IDLE] * ((-len(seq)) % 16)
    seq += [IDLE] * 16                                             # un lot vide pour finir
    out = []
    for i in range(0, len(seq), 16):
        out += [SYNC] + seq[i:i + 16]
    stream = [1, 0] * 288                                          # preambule, 576 bits
    for w in out:
        stream += [(w >> (31 - k)) & 1 for k in range(32)]
    return stream


def modulate(bits, baud):
    spb = FS / baud
    n = int(len(bits) * spb)
    idx = np.minimum((np.arange(n) / spb).astype(np.int64), len(bits) - 1)
    f = np.where(np.asarray(bits)[idx] > 0, -DEV, DEV).astype(np.float64)   # 1 = frequence basse
    k = max(1, int(FS / (baud * 4)))
    f = np.convolve(f, np.ones(k) / k, mode="same")                # fronts adoucis
    lead = np.full(int(FS * 0.15), float(DEV))                     # porteuse avant et apres
    f = np.concatenate([lead, f, lead])
    ph = 2 * np.pi * np.cumsum(f + OFFSET) / FS
    iq = np.zeros(2 * (len(ph) + int(FS * 0.2)), dtype=np.int16)   # puis 0,2 s de silence
    iq[0:2 * len(ph):2] = (0.6 * 32767 * np.cos(ph)).astype(np.int16)
    iq[1:2 * len(ph):2] = (0.6 * 32767 * np.sin(ph)).astype(np.int16)
    pad = (-(len(iq) // 2)) % BLOCK                                # tampons entiers
    return np.concatenate([iq, np.zeros(2 * pad, dtype=np.int16)])


def attr(uri, args, check=True):
    r = subprocess.run(["iio_attr", "-u", uri] + args, capture_output=True, text=True)
    if check and r.returncode != 0:
        sys.exit("iio_attr %s : %s" % (" ".join(args), (r.stderr or r.stdout).strip()))
    return r.stdout.strip().split("\n")[-1].strip() if r.returncode == 0 else ""


def tx_setup(uri, hz, gain):
    """regle l'emetteur ; rend la cadence et l'etat du filtre d'avant, pour les remettre"""
    before = (attr(uri, ["-o", "-c", "ad9361-phy", "voltage0", "sampling_frequency"], check=False),
              attr(uri, ["-o", "-c", "ad9361-phy", "voltage0", "filter_fir_en"], check=False),
              attr(uri, ["-c", "ad9361-phy", "altvoltage1", "powerdown"], check=False))
    attr(uri, ["-c", "ad9361-phy", "altvoltage1", "frequency", str(int(hz - OFFSET))])
    # sous 2,08 M/s il faut le filtre du SDR, en emission et en reception
    attr(uri, ["-o", "-c", "ad9361-phy", "voltage0", "filter_fir_en", "1"])
    attr(uri, ["-i", "-c", "ad9361-phy", "voltage0", "filter_fir_en", "1"])
    attr(uri, ["-o", "-c", "ad9361-phy", "voltage0", "sampling_frequency", str(FS)])
    attr(uri, ["-o", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", "1000000"])
    attr(uri, ["-o", "-c", "ad9361-phy", "voltage0", "hardwaregain", str(gain)])
    for ch in ("altvoltage0", "altvoltage1", "altvoltage2", "altvoltage3"):     # tonalites internes coupees
        attr(uri, ["-c", "cf-ad9361-dds-core-lpc", ch, "scale", "0"], check=False)
    return before


def tx_restore(uri, before):
    rate, fir = before[0], before[1]
    # the TX oscillator as it was found: other tools (SARSAT_FGB_TX) do not
    # switch it on themselves and stayed silent after these scripts (2026-12-06)
    if len(before) > 2 and before[2] in ("0", "1"):
        attr(uri, ["-c", "ad9361-phy", "altvoltage1", "powerdown", before[2]], check=False)
    if fir == "0" and rate.isdigit() and int(rate) >= 2_083_334:
        attr(uri, ["-o", "-c", "ad9361-phy", "voltage0", "sampling_frequency", rate], check=False)
        attr(uri, ["-o", "-c", "ad9361-phy", "voltage0", "filter_fir_en", "0"], check=False)
        attr(uri, ["-i", "-c", "ad9361-phy", "voltage0", "filter_fir_en", "0"], check=False)
    elif rate.isdigit():
        attr(uri, ["-o", "-c", "ad9361-phy", "voltage0", "sampling_frequency", rate], check=False)


def tx_power(uri, on):
    attr(uri, ["-c", "ad9361-phy", "altvoltage1", "powerdown", "0" if on else "1"], check=False)


def main():
    ap = argparse.ArgumentParser(description="Trames POCSAG d'essai sur LibreSDR / PlutoSDR")
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--frequence", type=float, default=434.2, help="MHz")
    ap.add_argument("--debits", default="512,1200,2400", help="debits a faire tourner, en bauds")
    ap.add_argument("--periode", type=float, default=5.0, help="secondes entre deux debuts de trame")
    ap.add_argument("--nombre", type=int, default=0, help="nombre de trames, 0 = sans fin")
    ap.add_argument("--gain", type=float, default=-30.0, help="attenuation de sortie, dB (0 = maximum)")
    ap.add_argument("--ric", type=int, default=1234567, help="adresse du recepteur")
    ap.add_argument("--indicatif", default="F4DVK")
    ap.add_argument("--premier", type=int, default=1, help="numero de la premiere trame")
    ap.add_argument("--format", default="alpha", choices=("alpha", "num", "mixte"),
                    help="texte, numerique (fonction 0, ex. 1200-0007), ou les deux en alternance")
    a = ap.parse_args()

    rates = [int(x) for x in a.debits.split(",")]
    for r in rates:
        if r not in (512, 1200, 2400):
            sys.exit("debit %d : 512, 1200 ou 2400" % r)
    before = tx_setup(a.uri, a.frequence * 1e6, a.gain)
    print("%.4f MHz, attenuation %.0f dB, debits %s, une trame toutes les %.0f s (Ctrl-C pour arreter)"
          % (a.frequence, -a.gain, rates, a.periode))
    n = 0
    try:
        while a.nombre == 0 or n < a.nombre:
            t0 = time.time()
            baud = rates[n % len(rates)]
            n += 1
            num = (a.format == "num") or (a.format == "mixte" and (n % 2) == 0)
            if num:
                text = "%d-%04d" % (baud, (n + a.premier - 1) % 10000)
                iq = modulate(frame_bits(a.ric, 0, text, numeric=True), baud)
            else:
                text = "POCSAG %d Bd n %d %s" % (baud, n + a.premier - 1, a.indicatif)
                iq = modulate(frame_bits(a.ric, 3, text), baud)
            tx_power(a.uri, True)
            r = subprocess.run(["iio_writedev", "-u", a.uri, "-b", str(BLOCK),
                                "cf-ad9361-dds-core-lpc", "voltage0", "voltage1"],
                               input=iq.tobytes(), capture_output=True)
            tx_power(a.uri, False)
            took = time.time() - t0
            print("%s  trame %d : %-28s %.1f s d'antenne%s"
                  % (time.strftime("%H:%M:%S"), n + a.premier - 1, text, len(iq) / 2 / FS,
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
