#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
fb_palette.py -- palette of the one byte per pixel framebuffer (RD-55).

The framebuffer keeps one byte per pixel for lack of RAM. Instead of fixed
RRRGGGBB levels, the byte is the index of one of 256 RGB565 colours chosen
for what the interface draws: the colours written in the UI sources, their
fades to the backgrounds (anti-aliased text, gradients) and an even cover of
the colour cube for the rest (spectrum, pictures).

Writes openrtx/include/core/fb_palette.h:
  fbPalette[256]   index -> RGB565
  fbLut[8192]      RGB565 reduced to 4-5-4 bits -> index
  fbFrom332[256]   RRRGGGBB -> index (pictures kept in that format)

  python3 tools/fb_palette.py            write the header, print the errors
  python3 tools/fb_palette.py --preview out.png
"""
import re, sys, glob, os
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = glob.glob(os.path.join(ROOT, "openrtx/src/ui/default/*.c"))
BACKS = [(0, 0, 0), (12, 24, 44), (26, 56, 96), (4, 8, 22), (0, 0, 96)]

def q565(c):
    """colour as the panel shows it: 5-6-5 bits, expanded back to 8"""
    c = np.asarray(c, dtype=np.int64)
    r, g, b = c[..., 0] >> 3, c[..., 1] >> 2, c[..., 2] >> 3
    return np.stack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)], -1)

def dist(a, b):
    """weighted distance between colours (the eye: green > red > blue)"""
    d = a[:, None, :].astype(np.float64) - b[None, :, :].astype(np.float64)
    return 3 * d[..., 0] ** 2 + 6 * d[..., 1] ** 2 + 1.5 * d[..., 2] ** 2

def sources():
    cols = set()
    for f in SRC:
        t = open(f, encoding="utf-8", errors="replace").read()
        for m in re.finditer(r"\{\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*255\s*\}", t):
            cols.add(tuple(int(x) for x in m.groups()))
        for m in re.finditer(r"th_rgb\(\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*\)", t):
            cols.add(tuple(int(x) for x in m.groups()))
    return sorted(c for c in cols if max(c) <= 255)

def training(base):
    pts, w = [], []
    for c in base:                                  # the colours themselves
        pts.append(c); w.append(400.0)
    for c in base:                                  # fades to the backgrounds
        for bk in BACKS:
            for k in range(1, 8):
                pts.append(tuple((c[i] * k + bk[i] * (8 - k)) / 8 for i in range(3)))
                w.append(12.0 if bk == (0, 0, 0) else 5.0)
    for r in range(8):                              # the pictures in RRRGGGBB
        for g in range(8):
            for b in range(4):
                pts.append(((r << 5) | (r << 2) | (r >> 1), (g << 5) | (g << 2) | (g >> 1), b * 85))
                w.append(1.5)
    for r in range(0, 256, 17):                     # even cover: spectrum, photos
        for g in range(0, 256, 17):
            for b in range(0, 256, 17):
                pts.append((r, g, b)); w.append(0.35)
    for v in range(0, 256, 4):                      # greys
        pts.append((v, v, v)); w.append(4.0)
    return q565(np.array(pts)), np.array(w)

def build(base):
    pts, w = training(base)
    fixed = np.unique(q565(np.array(base + BACKS + [(255, 255, 255)])), axis=0)
    free = 256 - len(fixed)
    if free < 32:
        sys.exit("too many colours in the sources: %d" % len(fixed))
    rng = np.random.default_rng(1)
    # start: the training points the fixed colours serve worst, one by one
    cen = fixed.astype(np.float64)
    d = dist(pts, cen).min(1) * w
    for _ in range(free):
        i = int(np.argmax(d))
        cen = np.vstack([cen, pts[i]])
        d = np.minimum(d, dist(pts, pts[i:i + 1])[:, 0] * w)
    nf = len(fixed)
    for _ in range(40):                             # k-means, fixed colours kept
        own = dist(pts, cen).argmin(1)
        for k in range(nf, 256):
            m = own == k
            if m.any():
                cen[k] = (pts[m] * w[m, None]).sum(0) / w[m].sum()
            else:
                cen[k] = pts[rng.integers(len(pts))]
    pal = q565(np.rint(cen).astype(np.int64))
    # order: dark to bright, index 0 = black
    lum = pal[:, 0] * 3 + pal[:, 1] * 6 + pal[:, 2]
    pal = pal[np.argsort(lum, kind="stable")]
    return pal, pts, w, fixed

def lut454(pal, fixed):
    """cell of the reduced colour -> index; a colour of the sources in the
    cell wins, so that it comes out exact"""
    r, g, b = np.meshgrid(np.arange(16), np.arange(32), np.arange(16), indexing="ij")
    cen = np.stack([(r << 4) | 8, (g << 3) | 4, (b << 4) | 8], -1).reshape(-1, 3)
    lut = dist(cen, pal).argmin(1).astype(np.int64)
    clash = 0
    seen = {}
    for c in fixed:
        cell = ((int(c[0]) >> 4) << 9) | ((int(c[1]) >> 3) << 4) | (int(c[2]) >> 4)
        idx = int(np.where((pal == c).all(1))[0][0])
        if cell in seen and seen[cell] != idx:
            clash += 1
            continue
        seen[cell] = idx
        lut[cell] = idx
    return lut, clash

def through(pal, lut, c):
    c = q565(c)
    cell = ((c[..., 0] >> 4) << 9) | ((c[..., 1] >> 3) << 4) | (c[..., 2] >> 4)
    return pal[lut[cell]]

def old332(c):
    c = q565(c)
    r, g, b = c[..., 0] >> 5, c[..., 1] >> 5, c[..., 2] >> 6
    r5 = (r << 2) | (r >> 1); g6 = (g << 3) | g; b5 = (b << 3) | (b << 1) | (b >> 1)
    return np.stack([(r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2)], -1)

def err(a, b):
    d = np.abs(a.astype(np.int64) - b.astype(np.int64)).sum(-1) / 3.0
    return d.mean(), d.max()

def main():
    base = sources()
    pal, pts, w, fixed = build(base)
    lut, clash = lut454(pal, fixed)
    from332 = np.array([0] * 256)
    for v in range(256):
        r, g, b = v >> 5, (v >> 2) & 7, v & 3
        r5 = (r << 2) | (r >> 1); g6 = (g << 3) | g; b5 = (b << 3) | (b << 1) | (b >> 1)
        c = np.array([[(r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2)]])
        from332[v] = dist(c, pal).argmin(1)[0]

    sets = {
        "colours of the sources (%d)" % len(fixed): fixed,
        "fades to the backgrounds": np.array([[(c[i] * k + bk[i] * (8 - k)) // 8 for i in range(3)]
                                              for c in base for bk in BACKS for k in range(1, 8)]),
        "pictures in RRRGGGBB": np.array([[(v >> 5) * 36, ((v >> 2) & 7) * 36, (v & 3) * 85] for v in range(256)]),
        "whole colour cube": np.array([[r, g, b] for r in range(0, 256, 15) for g in range(0, 256, 15) for b in range(0, 256, 15)]),
    }
    print("%d colours in the sources, %d kept exact, %d cells shared by two of them" % (len(base), len(fixed), clash))
    print("%-34s %19s %19s" % ("mean / worst error (levels of 255)", "RRRGGGBB before", "palette"))
    for name, s in sets.items():
        a = err(q565(s), old332(s)); b = err(q565(s), through(pal, lut, s))
        print("%-34s %8.1f / %6.1f   %8.1f / %6.1f" % (name, a[0], a[1], b[0], b[1]))

    if "--preview" in sys.argv:
        from PIL import Image
        out = sys.argv[sys.argv.index("--preview") + 1]
        rows = []
        cols = [c for c in base if max(c) > 60][:40]
        for c in cols:
            ramp = np.array([[(c[i] * k) // 63 for i in range(3)] for k in range(64)])
            rows += [q565(ramp), old332(ramp), through(pal, lut, ramp), np.zeros((64, 3), dtype=np.int64)]
        img = np.repeat(np.repeat(np.array(rows, dtype=np.uint8), 6, 0), 8, 1)
        Image.fromarray(img, "RGB").save(out)
        sw = np.repeat(np.repeat(pal.reshape(16, 16, 3).astype(np.uint8), 16, 0), 16, 1)
        Image.fromarray(sw, "RGB").save(out.replace(".png", "_palette.png"))
        return

    p565 = ((pal[:, 0] >> 3) << 11) | ((pal[:, 1] >> 2) << 5) | (pal[:, 2] >> 3)
    def table(name, typ, vals, per, fmt):
        s = "const %s %s[%d] =\n{\n" % (typ, name, len(vals))
        for i in range(0, len(vals), per):
            s += "    " + ", ".join(fmt % int(v) for v in vals[i:i + per]) + ",\n"
        return s + "};\n\n"
    h = ("/*\n * SPDX-License-Identifier: GPL-3.0-or-later\n *\n"
         " * fb_palette.h -- palette of the one byte per pixel framebuffer.\n"
         " * Written by tools/fb_palette.py from the colours of the UI sources: do not\n"
         " * edit, run the tool again after a change of the theme.\n */\n"
         "#ifndef FB_PALETTE_H\n#define FB_PALETTE_H\n\n#include <stdint.h>\n\n"
         "extern const uint16_t fbPalette[256];\nextern const uint8_t  fbLut[8192];\n"
         "extern const uint8_t  fbFrom332[256];\n\n"
         "/* the tables themselves, in the one file that defines FB_PALETTE_IMPL */\n"
         "#ifdef FB_PALETTE_IMPL\n\n"
         "/* index -> RGB565 */\n" + table("fbPalette", "uint16_t", p565, 8, "0x%04X") +
         "/* (r >> 4) << 9 | (g >> 3) << 4 | (b >> 4), 8 bit components -> index */\n" +
         table("fbLut", "uint8_t", lut, 16, "%3d") +
         "/* RRRGGGBB -> index */\n" + table("fbFrom332", "uint8_t", from332, 16, "%3d") +
         "#endif /* FB_PALETTE_IMPL */\n\n#endif /* FB_PALETTE_H */\n")
    open(os.path.join(ROOT, "openrtx/include/core/fb_palette.h"), "w").write(h)
    print("openrtx/include/core/fb_palette.h written")

if __name__ == "__main__":
    main()
