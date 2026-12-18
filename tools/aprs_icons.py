#!/usr/bin/env python3
"""APRS station symbols as neon line icons -> openrtx/include/ui/ui_aprs_icons.h

20 x 20, 4-bit alpha (ui_font.c aa_bitmap), drawn 4x larger with PIL then
reduced, so the strokes come out anti-aliased. Tinted at draw time by the
category colour (ui_aprs.c). Our own drawings, no third-party artwork.

    python3 tools/aprs_icons.py [--preview]
"""
import math
import os
import sys
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "openrtx", "include", "ui", "ui_aprs_icons.h")
N = 20
S = 4                    # supersampling
LW = int(1.7 * S)        # stroke width


def canvas():
    im = Image.new("L", (N * S, N * S), 0)
    return im, ImageDraw.Draw(im)


def P(*pts):
    return [(x * S, y * S) for x, y in pts]


def line(d, *pts, w=LW):
    d.line(P(*pts), fill=255, width=w, joint="curve")


def circle(d, cx, cy, r, w=LW, fill=False):
    box = [(cx - r) * S, (cy - r) * S, (cx + r) * S, (cy + r) * S]
    if fill:
        d.ellipse(box, fill=255)
    else:
        d.ellipse(box, outline=255, width=w)


def arc(d, cx, cy, r, a0, a1, w=LW):
    box = [(cx - r) * S, (cy - r) * S, (cx + r) * S, (cy + r) * S]
    d.arc(box, a0, a1, fill=255, width=w)


icons = {}


def icon(name):
    def deco(fn):
        im, d = canvas()
        fn(d)
        icons[name] = im
        return fn
    return deco


@icon("car")
def _(d):
    line(d, (1.5, 13), (2.5, 9.5), (6, 9), (8, 5.5), (13, 5.5), (15.5, 9), (18.5, 10), (18.5, 13), (1.5, 13))
    line(d, (8.5, 9), (14, 9))
    circle(d, 5.5, 14, 2.2, fill=True); circle(d, 14.5, 14, 2.2, fill=True)


@icon("truck")
def _(d):
    line(d, (1, 4), (11, 4), (11, 13), (1, 13), (1, 4))
    line(d, (11, 7), (15.5, 7), (19, 10.5), (19, 13), (11, 13))
    circle(d, 4.5, 14.5, 2.1, fill=True); circle(d, 15, 14.5, 2.1, fill=True)


@icon("van")
def _(d):
    line(d, (1, 5), (16, 5), (19, 9), (19, 13.5), (1, 13.5), (1, 5))
    line(d, (4, 8.5), (15, 8.5))
    circle(d, 5, 15, 2.1, fill=True); circle(d, 15, 15, 2.1, fill=True)


@icon("moto")
def _(d):
    circle(d, 4.5, 14, 3.4); circle(d, 15.5, 14, 3.4)
    d.polygon(P((5.5, 11.5), (8, 8.5), (13, 8.5), (14.5, 11.5)), fill=255)
    line(d, (4.5, 14), (6.5, 11)); line(d, (15.5, 14), (13.2, 6.5), (16, 5.5))
    line(d, (5, 8.5), (9, 8.5))


@icon("bike")
def _(d):
    circle(d, 4.5, 13.5, 3.5); circle(d, 15.5, 13.5, 3.5)
    line(d, (4.5, 13.5), (8, 7), (14, 7), (15.5, 13.5))
    line(d, (8, 7), (10, 13.5), (14, 7))
    line(d, (7, 5), (9.5, 5)); line(d, (13, 4.5), (15, 4.5))


@icon("person")
def _(d):
    circle(d, 10.5, 3.5, 2.2, fill=True)
    line(d, (10, 6.5), (9, 12))
    line(d, (9, 12), (6, 18)); line(d, (9, 12), (12.5, 15), (13, 18.5))
    line(d, (5.5, 9.5), (9.8, 7.5), (14, 10))


@icon("house")
def _(d):
    line(d, (2, 9.5), (10, 2.5), (18, 9.5))
    line(d, (4, 8), (4, 18), (16, 18), (16, 8))
    line(d, (8.5, 18), (8.5, 12.5), (11.5, 12.5), (11.5, 18))


@icon("antenna")
def _(d):
    line(d, (10, 6), (6, 18.5)); line(d, (10, 6), (14, 18.5)); line(d, (7.4, 14), (12.6, 14))
    circle(d, 10, 5, 1.6, fill=True)
    arc(d, 10, 5, 4.5, 200, 340); arc(d, 10, 5, 8, 205, 335)


@icon("digi")
def _(d):
    pts = []
    for i in range(10):
        r = 9 if i % 2 == 0 else 3.9
        a = -math.pi / 2 + i * math.pi / 5
        pts.append((10 + r * math.cos(a), 10.6 + r * math.sin(a)))
    pts.append(pts[0])
    line(d, *pts)


@icon("igate")
def _(d):
    circle(d, 10, 10, 8)
    line(d, (2, 10), (18, 10))
    d.ellipse([6 * S, 2 * S, 14 * S, 18 * S], outline=255, width=LW)
    line(d, (3.5, 5.5), (16.5, 5.5)); line(d, (3.5, 14.5), (16.5, 14.5))


@icon("weather")
def _(d):
    circle(d, 7, 7, 3.3)
    for a in range(0, 360, 45):
        r = math.radians(a)
        line(d, (7 + 4.8 * math.cos(r), 7 + 4.8 * math.sin(r)),
             (7 + 6.6 * math.cos(r), 7 + 6.6 * math.sin(r)), w=int(1.3 * S))
    cloud = [(4, 17.5), (17.5, 17.5)]
    # cloud: erase what is behind, then the outline
    for cx, cy, r in ((8, 14.5, 3.2), (12.5, 12, 4.2), (16, 14.8, 2.8)):
        d.ellipse([(cx - r - 0.9) * S, (cy - r - 0.9) * S, (cx + r + 0.9) * S, (cy + r + 0.9) * S], fill=0)
    d.rectangle([4 * S, 14.5 * S, 17.5 * S, 18.5 * S], fill=0)
    arc(d, 8, 14.5, 3.2, 150, 280); arc(d, 12.5, 12, 4.2, 200, 340); arc(d, 16, 14.8, 2.8, 270, 450)
    line(d, *cloud)
    arc(d, 6.5, 15, 2.5, 90, 200)


@icon("balloon")
def _(d):
    circle(d, 10, 7.5, 6.3)
    line(d, (5.5, 12), (8.5, 15.5)); line(d, (14.5, 12), (11.5, 15.5))
    line(d, (8, 15.5), (12, 15.5), (12, 18.5), (8, 18.5), (8, 15.5))


@icon("plane")
def _(d):
    line(d, (10, 1.5), (10, 18.5))
    line(d, (1.5, 11), (10, 7.5), (18.5, 11))
    line(d, (6.5, 18), (10, 16), (13.5, 18))


@icon("heli")
def _(d):
    line(d, (2, 3.5), (18, 3.5)); line(d, (10, 3.5), (10, 6.5))
    d.ellipse([4 * S, 6.5 * S, 13 * S, 13.5 * S], outline=255, width=LW)
    line(d, (13, 10), (19, 9)); line(d, (19, 7), (19, 11))
    line(d, (5, 16.5), (13, 16.5)); line(d, (7, 13.5), (7, 16.5)); line(d, (11, 13.5), (11, 16.5))


@icon("boat")
def _(d):
    line(d, (1.5, 13), (18.5, 13), (15.5, 17), (4.5, 17), (1.5, 13))
    line(d, (10, 13), (10, 2))
    line(d, (10, 3), (16, 11.5), (10, 11.5)); line(d, (9, 5), (4.5, 11.5), (9, 11.5))


@icon("emergency")
def _(d):
    circle(d, 10, 10, 8.3)
    d.rectangle([8.2 * S, 4.5 * S, 11.8 * S, 15.5 * S], fill=255)
    d.rectangle([4.5 * S, 8.2 * S, 15.5 * S, 11.8 * S], fill=255)


@icon("ht")
def _(d):
    line(d, (7, 1.5), (7, 6))
    d.rounded_rectangle([5 * S, 6 * S, 15 * S, 19 * S], radius=2 * S, outline=255, width=LW)
    d.rectangle([7.5 * S, 8.5 * S, 12.5 * S, 11.5 * S], fill=255)
    for y in (14, 16.5):
        line(d, (7.5, y), (12.5, y), w=int(1.2 * S))


@icon("tent")
def _(d):
    line(d, (1.5, 17.5), (10, 3), (18.5, 17.5), (1.5, 17.5))
    line(d, (10, 3), (7.5, 17.5)); line(d, (10, 3), (12.5, 17.5))
    line(d, (8.5, 1.5), (11.5, 4.5))


@icon("satellite")
def _(d):
    d.rectangle([7.5 * S, 6.5 * S, 12.5 * S, 12.5 * S], outline=255, width=LW)
    for x0, x1 in ((0.8, 5.8), (14.2, 19.2)):
        d.rectangle([x0 * S, 7.5 * S, x1 * S, 11.5 * S], outline=255, width=int(1.3 * S))
        line(d, ((x0 + x1) / 2, 7.5), ((x0 + x1) / 2, 11.5), w=int(1.1 * S))
    line(d, (5.8, 9.5), (7.5, 9.5)); line(d, (12.5, 9.5), (14.2, 9.5))
    line(d, (10, 12.5), (10, 15))
    arc(d, 10, 19, 4.5, 200, 340)


@icon("train")
def _(d):
    d.rounded_rectangle([3.5 * S, 2 * S, 16.5 * S, 15 * S], radius=3 * S, outline=255, width=LW)
    line(d, (5.5, 8), (14.5, 8))
    circle(d, 6.8, 12, 1.2, fill=True); circle(d, 13.2, 12, 1.2, fill=True)
    line(d, (6, 15), (3, 19)); line(d, (14, 15), (17, 19))


@icon("message")
def _(d):
    line(d, (1.5, 4.5), (18.5, 4.5), (18.5, 15.5), (1.5, 15.5), (1.5, 4.5))
    line(d, (1.5, 4.5), (10, 11), (18.5, 4.5))


@icon("pin")
def _(d):
    circle(d, 10, 7.5, 5.8)
    line(d, (5.2, 10.5), (10, 18.5), (14.8, 10.5))
    circle(d, 10, 7.5, 1.8, fill=True)


@icon("flag")
def _(d):
    line(d, (4, 2), (4, 18.5))
    line(d, (4, 3), (16.5, 3), (13.5, 7.5), (16.5, 12), (4, 12))

@icon("star_o")
def _(d):
    """digipeater with an overlay character: wider star, room in the middle"""
    pts = []
    for i in range(10):
        r = 9.6 if i % 2 == 0 else 5.6
        a = -math.pi / 2 + i * math.pi / 5
        pts.append((10 + r * math.cos(a), 10.8 + r * math.sin(a)))
    pts.append(pts[0])
    line(d, *pts, w=int(1.5 * S))


@icon("diamond")
def _(d):
    """igate / gateway with an overlay character (aprs.fi draws a diamond)"""
    line(d, (10, 0.8), (19.2, 10), (10, 19.2), (0.8, 10), (10, 0.8), w=int(1.6 * S))



ORDER = ["pin", "car", "truck", "van", "moto", "bike", "person", "house", "antenna",
         "digi", "igate", "weather", "balloon", "plane", "heli", "boat", "emergency",
         "ht", "tent", "satellite", "train", "message", "flag", "star_o", "diamond"]


def nibbles(im):
    small = im.resize((N, N), Image.LANCZOS)
    v = [min(15, (p + 8) // 17) for p in small.getdata()]
    return bytes((v[i] << 4) | v[i + 1] for i in range(0, len(v), 2)), small


def main():
    out = ["/* generated by tools/aprs_icons.py: 20x20 4-bit alpha APRS symbol icons */",
           "#ifndef UI_APRS_ICONS_H", "#define UI_APRS_ICONS_H", "#include <stdint.h>", "",
           "#define APRS_ICON_SIZE %d" % N, "", "enum aprsIcon", "{"]
    out += ["    AI_%s%s," % (n.upper(), " = 0" if i == 0 else "") for i, n in enumerate(ORDER)]
    out += ["    AI_COUNT", "};", "",
            "static const uint8_t aprs_icon_bits[AI_COUNT][%d] =" % (N * N // 2), "{"]
    smalls = []
    for n in ORDER:
        data, small = nibbles(icons[n])
        smalls.append(small)
        out.append("    { /* %s */" % n)
        for i in range(0, len(data), 20):
            out.append("        " + ", ".join("0x%02X" % b for b in data[i:i + 20]) + ",")
        out.append("    },")
    out += ["};", "", "#endif /* UI_APRS_ICONS_H */"]
    with open(OUT, "w") as f:
        f.write("\n".join(out) + "\n")
    if "--preview" in sys.argv:
        cols = 8; rows = (len(ORDER) + cols - 1) // cols
        pv = Image.new("RGB", (cols * 24, rows * 24), (2, 6, 14))
        for i, sm in enumerate(smalls):
            tint = Image.new("RGB", (N, N), (0, 229, 255))
            pv.paste(tint, ((i % cols) * 24 + 2, (i // cols) * 24 + 2), sm)
        pv.resize((cols * 24 * 4, rows * 24 * 4), Image.NEAREST).save("aprs_icons_preview.png")
    print("wrote", OUT)


if __name__ == "__main__":
    main()
