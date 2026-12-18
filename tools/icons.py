# 24x24 two-layer pixel icons: layer A = primary (cyan), layer B = accent (amber)
from PIL import Image, ImageDraw
import math, sys
N = 24
def new(): 
    a = Image.new("1", (N, N), 0); b = Image.new("1", (N, N), 0)
    return a, b, ImageDraw.Draw(a), ImageDraw.Draw(b)

icons = {}

# --- Channels: list of channels with a selected one
a, b, A, B = new()
for i, y in enumerate((4, 10, 16)):
    (B if i == 1 else A).rectangle([2, y, 5, y + 3], fill=1)
    (B if i == 1 else A).rectangle([8, y + 1, 21 if i != 2 else 17, y + 2], fill=1)
A.rectangle([1, 20, 22, 21], fill=1)
icons["channels"] = (a, b)

# --- Radio: antenna mast with waves
a, b, A, B = new()
A.line([12, 8, 12, 22], fill=1, width=2)
A.line([12, 10, 7, 22], fill=1); A.line([12, 10, 17, 22], fill=1)
A.line([9, 17, 15, 17], fill=1)
B.ellipse([10, 6, 14, 10], fill=1)
for r in (5, 9):
    B.arc([12 - r, 8 - r, 12 + r, 8 + r], 195, 245, fill=1, width=2)
    B.arc([12 - r, 8 - r, 12 + r, 8 + r], 295, 345, fill=1, width=2)
icons["radio"] = (a, b)

# --- Audio: speaker and waves
a, b, A, B = new()
A.rectangle([3, 9, 7, 15], fill=1)
A.polygon([(7, 9), (13, 4), (13, 20), (7, 15)], fill=1)
for r in (4, 8):
    B.arc([13 - r, 12 - r, 13 + r, 12 + r], 300, 60, fill=1, width=2 if r == 4 else 1)
icons["audio"] = (a, b)

# --- Display: screen with a sun
a, b, A, B = new()
A.rectangle([2, 3, 21, 17], outline=1, width=2)
A.rectangle([9, 18, 14, 19], fill=1); A.rectangle([6, 20, 17, 21], fill=1)
B.ellipse([9, 7, 14, 12], fill=1)
for k in range(8):
    t = k * math.pi / 4
    B.point((round(11.5 + 5 * math.cos(t)), round(9.5 + 4.2 * math.sin(t))), fill=1)
icons["display"] = (a, b)

# --- Modes: decoder, waveform into a framed grid
a, b, A, B = new()
A.rectangle([2, 2, 21, 21], outline=1, width=1)
A.line([2, 12, 21, 12], fill=1)
pts = [(3 + i, 7 + round(3 * math.sin(i / 2.2))) for i in range(18)]
B.line(pts, fill=1)
for i, x in enumerate(range(4, 20, 3)):
    A.rectangle([x, 15 + (i % 2) * 2, x + 1, 19], fill=1)
icons["modes"] = (a, b)

# --- Service: gear
a, b, A, B = new()
for k in range(8):
    t = k * math.pi / 4
    cx, cy = 11.5 + 8.5 * math.cos(t), 11.5 + 8.5 * math.sin(t)
    A.rectangle([round(cx - 1.5), round(cy - 1.5), round(cx + 1.5), round(cy + 1.5)], fill=1)
A.ellipse([4, 4, 19, 19], outline=1, width=3)
B.ellipse([9, 9, 14, 14], fill=1)
icons["service"] = (a, b)

# --- SARSAT: satellite with panels and a beam
a, b, A, B = new()
A.rectangle([9, 9, 14, 14], fill=1)
A.rectangle([1, 10, 7, 13], outline=1); A.line([4, 10, 4, 13], fill=1)
A.rectangle([16, 10, 22, 13], outline=1); A.line([19, 10, 19, 13], fill=1)
A.line([7, 11, 9, 11], fill=1); A.line([14, 11, 16, 11], fill=1)
B.line([11, 15, 11, 18], fill=1); B.line([12, 15, 12, 18], fill=1)
B.arc([6, 16, 17, 27], 220, 320, fill=1)
B.arc([3, 17, 20, 30], 225, 315, fill=1)
icons["sarsat"] = (a, b)

# --- APRS: map pin with a position dot
a, b, A, B = new()
A.ellipse([5, 2, 18, 15], fill=1)
A.polygon([(6, 11), (17, 11), (11.5, 22)], fill=1)
B.ellipse([9, 5, 14, 10], fill=1)
A.point((11, 22), fill=1)
icons["aprs"] = (a, b)

# --- POCSAG: pager with screen and text
a, b, A, B = new()
A.rounded_rectangle([2, 5, 21, 19], radius=3, outline=1, width=2)
B.rectangle([5, 8, 18, 12], outline=1)
B.line([7, 10, 15, 10], fill=1)
A.rectangle([5, 15, 7, 16], fill=1); A.rectangle([10, 15, 12, 16], fill=1); A.rectangle([15, 15, 17, 16], fill=1)
icons["pocsag"] = (a, b)

# --- Sonde: weather balloon, string and payload
a, b, A, B = new()
A.ellipse([5, 1, 18, 13], outline=1, width=2)
A.polygon([(10, 13), (13, 13), (11.5, 15)], fill=1)
A.line([11, 15, 11, 18], fill=1)
B.rectangle([8, 18, 15, 22], fill=1)
B.point((9, 5), fill=1); B.point((8, 6), fill=1)
icons["sonde"] = (a, b)

# --- SSTV: picture frame, mountains and a sun
a, b, A, B = new()
A.rectangle([1, 3, 22, 20], outline=1, width=2)
A.polygon([(3, 18), (9, 9), (13, 15), (16, 11), (20, 18)], fill=1)
B.ellipse([15, 5, 19, 9], fill=1)
icons["sstv"] = (a, b)

# --- ISM 433: key fob remote sending waves
a, b, A, B = new()
A.rounded_rectangle([3, 9, 12, 22], radius=2, outline=1, width=2)
A.rectangle([6, 12, 9, 14], fill=1); A.rectangle([6, 17, 9, 19], fill=1)
for r in (5, 9):
    B.arc([9 - r, 9 - r, 9 + r, 9 + r], 275, 355, fill=1, width=2)
icons["ism"] = (a, b)

order = ["channels", "radio", "audio", "display", "modes", "service",
         "sarsat", "aprs", "pocsag", "sonde", "sstv", "ism"]


# ======== item icons (sub-menus) ========
def arrow(D, x, y, up):
    if up:
        D.polygon([(x, y), (x - 3, y + 4), (x + 3, y + 4)], fill=1); D.rectangle([x - 1, y + 4, x + 1, y + 8], fill=1)
    else:
        D.polygon([(x, y + 8), (x - 3, y + 4), (x + 3, y + 4)], fill=1); D.rectangle([x - 1, y, x + 1, y + 4], fill=1)

def sine(D, y0, amp=4):
    pts = [(1 + i, y0 + round(amp * math.sin(i / 2.6))) for i in range(16)]
    D.line(pts, fill=1, width=2)

def square(D, y0):
    pts = [(1, y0 + 4), (4, y0 + 4), (4, y0 - 3), (8, y0 - 3), (8, y0 + 4), (10, y0 + 4), (10, y0 - 3), (13, y0 - 3), (13, y0 + 4), (16, y0 + 4)]
    D.line(pts, fill=1, width=2)

# step: staircase
a, b, A, B = new()
A.line([(2, 21), (7, 21), (7, 16), (12, 16), (12, 11), (17, 11), (17, 6), (22, 6)], fill=1, width=2)
B.polygon([(20, 1), (23, 5), (17, 5)], fill=1); B.line([20, 5, 20, 9], fill=1)
icons["step"] = (a, b)
# power: lightning
a, b, A, B = new()
A.polygon([(14, 1), (5, 13), (11, 13), (8, 23), (19, 9), (13, 9), (17, 1)], fill=1)
B.line([(14, 3), (9, 11)], fill=1)
icons["power"] = (a, b)
# CTCSS / DCS, RX (down) and TX (up)
for name, wave, up in (("rxctcs", sine, False), ("txctcs", sine, True), ("rxdcs", square, False), ("txdcs", square, True)):
    a, b, A, B = new()
    wave(A, 12)
    arrow(B, 20, 6, up)
    icons[name] = (a, b)
# TxODir: + and - with arrows
a, b, A, B = new()
A.rectangle([3, 6, 11, 8], fill=1); A.rectangle([6, 3, 8, 11], fill=1)
A.rectangle([3, 16, 11, 18], fill=1)
arrow(B, 18, 2, True); arrow(B, 18, 13, False)
icons["txodir"] = (a, b)
# TxOffs: two frequency marks and the offset between them
a, b, A, B = new()
A.rectangle([3, 3, 5, 20], fill=1); A.rectangle([18, 3, 20, 20], fill=1)
B.line([7, 11, 16, 11], fill=1, width=2)
B.polygon([(6, 11), (9, 8), (9, 14)], fill=1); B.polygon([(17, 11), (14, 8), (14, 14)], fill=1)
icons["txoffs"] = (a, b)
# W/N: channel shape and width arrows
a, b, A, B = new()
A.line([(1, 20), (5, 20), (8, 8), (15, 8), (18, 20), (22, 20)], fill=1, width=2)
B.line([5, 4, 18, 4], fill=1); B.polygon([(4, 4), (7, 2), (7, 6)], fill=1); B.polygon([(19, 4), (16, 2), (16, 6)], fill=1)
icons["wn"] = (a, b)
# ChList: list (as the category)
icons["chlist"] = icons["channels"]
# Banks: folder
a, b, A, B = new()
A.polygon([(2, 6), (9, 6), (11, 9), (21, 9), (21, 20), (2, 20)], outline=1)
A.line([2, 7, 2, 20], fill=1); A.rectangle([2, 11, 21, 20], outline=1)
B.rectangle([5, 14, 18, 16], fill=1)
icons["banks"] = (a, b)
# Sql: signal and the squelch threshold
a, b, A, B = new()
for i, h in enumerate((4, 7, 10, 13, 16)):
    A.rectangle([2 + i * 4, 21 - h, 4 + i * 4, 21], fill=1)
B.line([1, 11, 22, 11], fill=1, width=2)
icons["sql"] = (a, b)
# Gain RX: knob with its scale
a, b, A, B = new()
A.ellipse([5, 5, 18, 18], outline=1, width=2)
A.line([11, 7, 11, 11], fill=1, width=2)
B.arc([1, 1, 22, 22], 140, 400, fill=1)
icons["gainrx"] = (a, b)
# Voice: speech bubble
a, b, A, B = new()
A.rounded_rectangle([2, 3, 21, 16], radius=3, outline=1, width=2)
A.polygon([(6, 16), (11, 16), (6, 21)], fill=1)
B.line([6, 8, 17, 8], fill=1); B.line([6, 11, 14, 11], fill=1)
icons["voice"] = (a, b)
# DAC test: chip
a, b, A, B = new()
A.rectangle([6, 6, 17, 17], outline=1, width=2)
for k in range(3):
    y = 8 + k * 3
    A.line([2, y, 5, y], fill=1); A.line([18, y, 21, y], fill=1)
    A.line([8 + k * 3, 2, 8 + k * 3, 5], fill=1); A.line([8 + k * 3, 18, 8 + k * 3, 21], fill=1)
B.rectangle([9, 9, 14, 14], fill=1)
icons["dactest"] = (a, b)
# Pot/reg: potentiometer value bar
a, b, A, B = new()
A.rectangle([2, 9, 21, 14], outline=1)
B.rectangle([3, 10, 13, 13], fill=1)
A.rectangle([13, 5, 15, 18], fill=1)
icons["potreg"] = (a, b)
# Gain dec: three sliders
a, b, A, B = new()
for i, k in enumerate((14, 6, 10)):
    x = 4 + i * 7
    A.line([x, 2, x, 21], fill=1)
    B.rectangle([x - 2, k, x + 2, k + 3], fill=1)
icons["gaindec"] = (a, b)
# BLMax: brightness sun
a, b, A, B = new()
B.ellipse([7, 7, 16, 16], fill=1)
for k in range(8):
    t = k * math.pi / 4
    x1, y1 = 11.5 + 7 * math.cos(t), 11.5 + 7 * math.sin(t)
    x2, y2 = 11.5 + 10 * math.cos(t), 11.5 + 10 * math.sin(t)
    A.line([round(x1), round(y1), round(x2), round(y2)], fill=1, width=2)
icons["blmax"] = (a, b)
# BLTime: hourglass
a, b, A, B = new()
A.line([5, 2, 18, 2], fill=1, width=2); A.line([5, 21, 18, 21], fill=1, width=2)
A.line([(7, 3), (16, 3), (12, 11), (16, 20), (7, 20), (11, 11), (7, 3)], fill=1)
B.polygon([(9, 19), (14, 19), (11.5, 15)], fill=1); B.polygon([(9, 5), (14, 5), (11.5, 9)], fill=1)
icons["bltime"] = (a, b)
# BatTxt: battery
a, b, A, B = new()
A.rectangle([2, 7, 19, 16], outline=1, width=2); A.rectangle([20, 10, 21, 13], fill=1)
B.rectangle([5, 10, 13, 13], fill=1)
icons["battxt"] = (a, b)
# SysInf: i in a circle
a, b, A, B = new()
A.ellipse([2, 2, 21, 21], outline=1, width=2)
B.rectangle([10, 6, 13, 8], fill=1); B.rectangle([10, 10, 13, 17], fill=1)
icons["sysinf"] = (a, b)
# Time: clock
a, b, A, B = new()
A.ellipse([2, 2, 21, 21], outline=1, width=2)
B.line([11, 6, 11, 12], fill=1, width=2); B.line([11, 12, 16, 14], fill=1, width=2)
icons["time"] = (a, b)
# Reset: circular arrow
a, b, A, B = new()
A.arc([3, 3, 20, 20], 60, 340, fill=1, width=2)
B.polygon([(17, 2), (22, 9), (14, 9)], fill=1)
icons["reset"] = (a, b)
# About: star
a, b, A, B = new()
pts = []
for k in range(10):
    r = 10 if k % 2 == 0 else 4.2
    t = -math.pi / 2 + k * math.pi / 5
    pts.append((11.5 + r * math.cos(t), 12 + r * math.sin(t)))
A.polygon(pts, fill=1)
B.ellipse([9, 10, 14, 15], fill=1)
icons["about"] = (a, b)

order += ["step", "power", "rxctcs", "rxdcs", "txctcs", "txdcs", "txodir", "txoffs", "wn", "chlist", "banks",
          "sql", "gainrx", "voice", "dactest", "potreg", "gaindec", "blmax", "bltime", "battxt",
          "sysinf", "time", "reset", "about"]


# ======== calibration icons (Service) ========
# FrCali: quartz crystal with a tuning arrow
a, b, A, B = new()
A.rounded_rectangle([5, 6, 18, 17], radius=3, outline=1, width=2)
A.line([9, 2, 9, 6], fill=1); A.line([14, 2, 14, 6], fill=1)
A.line([9, 17, 9, 21], fill=1); A.line([14, 17, 14, 21], fill=1)
B.line([7, 14, 16, 9], fill=1, width=2); B.polygon([(17, 7), (17, 12), (13, 8)], fill=1)
icons["frcali"] = (a, b)
# DbmCal: S-meter arc with a +/- correction
a, b, A, B = new()
A.arc([2, 5, 21, 24], 200, 340, fill=1, width=2)
A.line([11, 18, 16, 9], fill=1, width=2)
B.rectangle([3, 1, 7, 2], fill=1); B.rectangle([4, 0, 6, 3], fill=1)
B.rectangle([16, 1, 20, 2], fill=1)
icons["dbmcal"] = (a, b)
# BatCal: battery with a +/- adjustment
a, b, A, B = new()
A.rectangle([2, 9, 17, 18], outline=1, width=2); A.rectangle([18, 12, 19, 15], fill=1)
B.rectangle([5, 12, 9, 15], fill=1)
B.rectangle([16, 2, 22, 3], fill=1); B.rectangle([18, 0, 20, 5], fill=1)
icons["batcal"] = (a, b)
# F Lock: padlock
a, b, A, B = new()
A.arc([6, 2, 17, 13], 180, 360, fill=1, width=2)
A.line([6, 8, 6, 11], fill=1, width=2); A.line([17, 8, 17, 11], fill=1, width=2)
A.rectangle([4, 11, 19, 21], fill=1)
B.rectangle([10, 14, 13, 18], fill=1)
icons["flock"] = (a, b)
# SqlMes: noise trace with the open / close threshold
a, b, A, B = new()
import random
r = random.Random(4)
pts = [(1 + i, 8 + r.randint(-4, 4) if i < 11 else 17 + r.randint(-1, 1)) for i in range(22)]
A.line(pts, fill=1)
B.line([1, 13, 22, 13], fill=1)
B.polygon([(1, 10), (4, 13), (1, 16)], fill=1)
icons["sqlmes"] = (a, b)
order += ["frcali", "dbmcal", "batcal", "flock", "sqlmes"]
# Spectrum: audio spectrum bars with their peak marks
a, b, A, B = new()
hs = [4, 9, 14, 17, 13, 15, 10, 7, 5, 3]
for i, h in enumerate(hs):
    x = 2 + i * 2
    A.rectangle([x, 21 - h, x, 21], fill=1)
    B.rectangle([x, 19 - h, x, 19 - h], fill=1)
A.line([1, 22, 22, 22], fill=1)
icons["afspec"] = (a, b)
order += ["afspec"]
# Side key: radio body seen from the side, the programmable keys in accent
a, b, A, B = new()
A.rounded_rectangle([7, 2, 17, 22], radius=3, outline=1, width=2)
A.line([12, 2, 12, 0], fill=1, width=2)
B.rectangle([3, 6, 5, 9], fill=1)
B.rectangle([3, 11, 5, 14], fill=1)
B.rectangle([3, 16, 5, 18], fill=1)
A.line([10, 6, 14, 6], fill=1)
icons["sidekey"] = (a, b)
order += ["sidekey"]
# Boot name: an "A" and a text cursor
a, b, A, B = new()
A.line([3, 19, 9, 3], fill=1, width=2); A.line([9, 3, 15, 19], fill=1, width=2)
A.line([6, 13, 12, 13], fill=1, width=2)
A.line([17, 7, 21, 7], fill=1); A.line([17, 19, 21, 19], fill=1); A.line([19, 7, 19, 19], fill=1)
B.rectangle([2, 21, 21, 22], fill=1)
icons["bootnm"] = (a, b)
order += ["bootnm"]
# Mic: microphone capsule on its stand, sound arcs in accent
a, b, A, B = new()
A.rounded_rectangle([8, 2, 15, 14], radius=3, outline=1, width=2)
A.arc([5, 7, 18, 18], 0, 180, fill=1, width=2)
A.line([11, 18, 11, 21], fill=1, width=2); A.line([7, 22, 16, 22], fill=1, width=2)
B.arc([1, 3, 6, 13], 120, 240, fill=1, width=1)
B.arc([17, 3, 22, 13], 300, 60, fill=1, width=1)
icons["mic"] = (a, b)
order += ["mic"]

# preview
S = 6; cols = 9
rows_ = (len(order) + cols - 1) // cols
pv = Image.new("RGB", (cols * (N + 4) * S, rows_ * (N + 4) * S), (0, 0, 0))
px = pv.load()
for k, name in enumerate(order):
    a, b = icons[name]
    ox = (k % cols) * (N + 4) * S + 2 * S; oy = (k // cols) * (N + 4) * S + 2 * S
    for y in range(N):
        for x in range(N):
            c = None
            if b.getpixel((x, y)): c = (255, 176, 0)
            elif a.getpixel((x, y)): c = (0, 224, 255)
            if c:
                for dy in range(S):
                    for dx in range(S):
                        px[ox + x * S + dx, oy + y * S + dy] = c
pv.save("preview.png")

# C header
out = ["/* generated by icons.py: 24x24 two-layer icons, bit 23 = leftmost */",
       "#ifndef UI_ICONS_DATA_H", "#define UI_ICONS_DATA_H", "#include <stdint.h>",
       "#define ICON_SIZE 24"]
names = []
for name in order:
    a, b = icons[name]
    for layer, img in (("a", a), ("b", b)):
        rows = []
        for y in range(N):
            v = 0
            for x in range(N):
                if img.getpixel((x, y)) and not (layer == "a" and b.getpixel((x, y))):
                    v |= 1 << (N - 1 - x)
            rows.append("0x%06X" % v)
        out.append("static const uint32_t icon_%s_%s[ICON_SIZE] = { %s };" % (name, layer, ", ".join(rows)))
out.append("#endif")
open("ui_icons_data.h", "w").write("\n".join(out) + "\n")
print("ok")
