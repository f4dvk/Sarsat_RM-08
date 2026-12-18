#!/usr/bin/env python3
"""Compares the JPEG decoder of the radio (./test_jpgd) with PIL on pictures
written by PIL: brightness point by point at full size, means at the smaller
scales, colour by its mean over 16 x 16 blocks (PIL smooths the colour it
enlarges, the radio repeats the point). Exit code 1 on a difference too large."""
import os, subprocess, sys, tempfile
import numpy as np
from PIL import Image, ImageDraw

tmp = tempfile.mkdtemp()
J, O = os.path.join(tmp, "t.jpg"), os.path.join(tmp, "t.yuv")
rng = np.random.default_rng(3)
yy, xx = np.mgrid[0:496, 0:640]
a = np.stack([127 + 120 * np.sin(xx / 37.0 + yy / 90.0), 127 + 120 * np.cos(yy / 23.0),
              127 + 100 * np.sin((xx + yy) / 51.0)], 2)
a[100:300, 200:420] = [250, 250, 250]; a[150:250, 260:360] = [10, 10, 10]; a[380:400, :] = [255, 0, 0]
src = Image.fromarray(np.clip(a + rng.normal(0, 6, a.shape), 0, 255).astype(np.uint8))

def run(scale):
    return subprocess.run(["./test_jpgd", J, str(scale), O], capture_output=True, text=True)

bad = 0
cases = [((640, 496), 80, 2, {}), ((640, 496), 60, 2, {}), ((320, 256), 85, 2, {}), ((640, 496), 80, 0, {}),
         ((640, 496), 80, 1, {}), ((637, 491), 75, 2, {}), ((640, 496), 80, 2, {"restart_marker_blocks": 7}),
         ((320, 256), 90, "gray", {}), ((640, 496), 80, 2, {"optimize": True})]
for size, q, sub, kw in cases:
    im = src.resize(size)
    if sub == "gray":
        im.convert("L").save(J, quality=q, **kw)
        ref = np.stack([np.array(Image.open(J)).astype(int)] * 3, 2)
    else:
        im.save(J, quality=q, subsampling=sub, **kw)
        r0 = Image.open(J)
        r0.draft("YCbCr", size)             # the planes as decoded, not through RGB
        ref = np.array(r0.convert("YCbCr")).astype(int)
    for sc in range(4):
        r = run(sc)
        if r.returncode:
            print("FAIL", size, q, sub, kw, sc, r.stdout); bad += 1; continue
        k = 1 << sc
        w, h = (size[0] + k - 1) >> sc, (size[1] + k - 1) >> sc
        d = np.fromfile(O, dtype=np.uint8).reshape(3, h, w).astype(int)
        H, W = size[1] // k * k, size[0] // k * k
        e = np.abs(d[0][:H // k, :W // k] - ref[:H, :W, 0].reshape(H // k, k, W // k, k).mean(axis=(1, 3)))
        # one level at most; at 1/8 only the mean of each block is decoded, which
        # differs a little from the mean of points clipped at black or white
        lim = 2.0 if sc == 3 else 1.0
        ok = e.max() <= lim
        msg = ""
        if sc == 0 and sub != "gray":
            HH, WW = size[1] // 16 * 16, size[0] // 16 * 16
            for c in (1, 2):
                m = np.abs(d[c][:HH, :WW].reshape(HH // 16, 16, WW // 16, 16).mean(axis=(1, 3)) -
                           ref[:HH, :WW, c].reshape(HH // 16, 16, WW // 16, 16).mean(axis=(1, 3))).max()
                msg += " colour %.1f" % m
                ok = ok and m <= 4.0
        if not ok: bad += 1
        print("%s %s q%d sampling %s %s scale 1/%d: brightness max %.1f%s"
              % ("ok  " if ok else "FAIL", size, q, sub, kw or "", k, e.max(), msg))

src.resize((640, 496)).save(J, progressive=True)
r = run(0); ok = "open -2" in r.stdout; bad += not ok; print("ok  " if ok else "FAIL", "progressive picture refused")
src.resize((800, 600)).save(J)
r = run(0); ok = "open -3" in r.stdout; bad += not ok; print("ok  " if ok else "FAIL", "picture too large refused")
print("JPEG decoder: %d fault(s)" % bad)
sys.exit(1 if bad else 0)
