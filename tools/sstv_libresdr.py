#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Image SSTV d'essai en Robot 36 (320 x 240, 36 s) emise par un LibreSDR /
PlutoSDR en FM (+-3 kHz), pour essayer le decodeur SSTV d'un poste : mire de
huit barres de couleur, le numero de l'image en bandes noires et blanches en
bas (n bandes blanches).

    python3 tools/sstv_libresdr.py                    434,2 MHz, une image
    python3 tools/sstv_libresdr.py --nombre 2 --gain -40
    python3 tools/sstv_libresdr.py --wav essai.wav    l'audio seul, 48 kHz

N'emettre que la ou l'on en a le droit, a faible niveau.
Il faut : numpy, les outils libiio, et pocsag_libresdr.py a cote de ce fichier.
"""
import argparse, os, subprocess, sys, wave
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pocsag_libresdr import FS, OFFSET, BLOCK, tx_setup, tx_restore, tx_power

AFS = 48000                                     # audio, avant la modulation
DEV = 3000.0
BARS = [(255, 255, 255), (255, 255, 0), (0, 255, 255), (0, 255, 0),
        (255, 0, 255), (255, 0, 0), (0, 0, 255), (0, 0, 0)]


def picture(n):
    img = np.zeros((240, 320, 3))
    for i, c in enumerate(BARS):
        img[:200, i * 40:(i + 1) * 40] = c
    for k in range(8):                          # le numero : bandes blanches a gauche
        img[200:, k * 40 + 2:(k + 1) * 40 - 2] = 255 if k < (n % 9) else 40
    return img


def tones(img):
    """liste (frequence Hz, duree s) puis l'audio d'un Robot 36"""
    seg = [(1900, 0.300), (1200, 0.010), (1900, 0.300), (1200, 0.030)]
    vis, par = 8, 0                                       # Robot 36
    for i in range(7):
        b = (vis >> i) & 1
        par ^= b
        seg.append((1100 if b else 1300, 0.030))
    seg += [(1100 if par else 1300, 0.030), (1200, 0.030)]
    R, G, B = img[..., 0], img[..., 1], img[..., 2]
    Y = 16 + (65.738 * R + 129.057 * G + 25.064 * B) / 256
    V = 128 + (112.439 * R - 94.154 * G - 18.285 * B) / 256
    U = 128 + (-37.945 * R - 74.494 * G + 112.439 * B) / 256
    f = lambda v: 1500 + np.clip(v, 0, 255) * 800 / 255
    for line in range(240):
        seg += [(1200, 0.009), (1500, 0.003)]
        seg += [(fy, 0.088 / 320) for fy in f(Y[line])]
        even = (line % 2) == 0
        seg += [(1500 if even else 2300, 0.0045), (1900, 0.0015)]
        ch = V if even else U                     # R-Y sur les lignes paires
        c = (ch[line] + ch[line + 1 if even else line - 1]) / 2
        seg += [(fc, 0.044 / 160) for fc in f(c[::2])]
    # frequence instantanee echantillon par echantillon, a phase continue
    t_end = np.cumsum([d for _, d in seg])
    t = np.arange(int(t_end[-1] * AFS)) / AFS
    idx = np.minimum(np.searchsorted(t_end, t, side="right"), len(seg) - 1)
    freq = np.asarray([fr for fr, _ in seg], dtype=np.float64)[idx]
    return np.sin(2 * np.pi * np.cumsum(freq) / AFS).astype(np.float32)


def main():
    ap = argparse.ArgumentParser(description="Image SSTV Robot 36 d'essai sur LibreSDR / PlutoSDR")
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--frequence", type=float, default=434.2, help="MHz")
    ap.add_argument("--nombre", type=int, default=1)
    ap.add_argument("--gain", type=float, default=-30.0, help="attenuation de sortie, dB (0 = maximum)")
    ap.add_argument("--premier", type=int, default=1)
    ap.add_argument("--wav", help="ecrire l'audio dans ce fichier au lieu d'emettre")
    a = ap.parse_args()

    audio = []
    for k in range(a.nombre):
        audio += [np.zeros(int(0.5 * AFS), dtype=np.float32), tones(picture(a.premier + k))]
        print("image %d : Robot 36, mire, numero %d" % (k + 1, a.premier + k))
    audio.append(np.zeros(int(0.5 * AFS), dtype=np.float32))
    audio = np.concatenate(audio)
    if a.wav:
        w = wave.open(a.wav, "wb")
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(AFS)
        w.writeframes((audio * 16000).astype(np.int16).tobytes())
        w.close()
        return

    # au rythme du SDR, par morceaux (36 s a 625 k/s font 22 M echantillons)
    n = int(len(audio) * FS / AFS)
    n += (-n) % BLOCK
    iq = np.empty(2 * n, dtype=np.int16)
    ph0, step = 0.0, 1 << 20
    for s in range(0, n, step):
        tt = np.arange(s, min(n, s + step)) * (AFS / FS)
        dev = DEV * np.interp(tt, np.arange(len(audio)), audio, right=0.0)
        ph = ph0 + 2 * np.pi * np.cumsum(dev + OFFSET) / FS
        ph0 = float(ph[-1]) % (2 * np.pi)
        iq[2 * s:2 * (s + len(ph)):2] = (0.6 * 32767 * np.cos(ph)).astype(np.int16)
        iq[2 * s + 1:2 * (s + len(ph)):2] = (0.6 * 32767 * np.sin(ph)).astype(np.int16)

    before = tx_setup(a.uri, a.frequence * 1e6, a.gain)
    print("%.4f MHz, attenuation %.0f dB, %.0f s d'emission" % (a.frequence, -a.gain, n / FS))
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
