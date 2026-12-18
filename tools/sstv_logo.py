#!/usr/bin/env python3
"""
Logo of the SSTV transmission (RD-55): tools/sstv/logo.jpg -> the compressed
table platform/targets/RD-55/sstv_logo.h.

The picture sent is 320 x 256: a band with the callsign on top (drawn by the
firmware, the callsign is a setting), the logo under it on white. PD120 only
sends rows 4 to 251, so the logo keeps clear of the last rows.

Format: 4 grey levels (black, 2 greys for the smooth edges, white), row after
row, one byte per run: level in bits 7..6, length - 1 in bits 5..0.

    python3 tools/sstv_logo.py [picture] [--preview out.png]
    python3 tools/sstv_logo.py picture --bin logo.bin     the table alone, for
                                                          tools/rd55_btsend.py
"""
import sys
from pathlib import Path
from PIL import Image, ImageOps

ROOT = Path(__file__).resolve().parent.parent
W, H = 320, 256
TOP = 56                    # first row of the logo area (under the band)
ROWS = H - TOP
BOX_W, BOX_H = 300, 190     # the logo fits in this box
BOX_Y = 2                   # rows 58..247 of the picture


def main():
    args = sys.argv[1:]
    preview = None
    if "--preview" in args:
        i = args.index("--preview")
        preview = args[i + 1]
        del args[i:i + 2]
    binout = None
    if "--bin" in args:
        i = args.index("--bin")
        binout = args[i + 1]
        del args[i:i + 2]
    src = Path(args[0]) if args else ROOT / "tools/sstv/logo.jpg"
    g = Image.open(src).convert("L")
    box = ImageOps.invert(g).point(lambda v: 255 if v > 40 else 0).getbbox()
    g = g.crop(box)
    k = min(BOX_W / g.width, BOX_H / g.height)
    g = g.resize((round(g.width * k), round(g.height * k)), Image.LANCZOS)
    im = Image.new("L", (W, ROWS), 255)
    im.paste(g, ((W - g.width) // 2, BOX_Y + (BOX_H - g.height) // 2))
    px = im.point(lambda v: min(3, (v + 42) // 85))     # 0..3

    out = bytearray()
    for y in range(ROWS):
        row = [px.getpixel((x, y)) for x in range(W)]
        x = 0
        while x < W:
            n = 1
            while x + n < W and row[x + n] == row[x] and n < 64:
                n += 1
            out.append((row[x] << 6) | (n - 1))
            x += n

    if binout:
        # the table alone, to be sent to the radio (tools/rd55_btsend.py):
        # the firmware keeps its own logo
        open(binout, "wb").write(out)
        print("%s: %d bytes, logo %d x %d" % (binout, len(out), g.width, g.height))
        if preview:
            prev = Image.new("L", (W, H), 128)
            prev.paste(px.point(lambda v: v * 85), (0, TOP))
            prev.save(preview)
        return

    dst = ROOT / "platform/targets/RD-55/sstv_logo.h"
    with open(dst, "w") as f:
        f.write("/* Made by tools/sstv_logo.py from %s: do not edit. */\n" % src.name)
        f.write("#ifndef SSTV_LOGO_H\n#define SSTV_LOGO_H\n\n#include <stdint.h>\n\n")
        f.write("#define SSTV_LOGO_TOP  %d\n#define SSTV_LOGO_ROWS %d\n\n" % (TOP, ROWS))
        f.write("static const uint8_t sstvLogo[%d] = {\n" % len(out))
        for i in range(0, len(out), 16):
            f.write("    " + ", ".join("0x%02X" % b for b in out[i:i + 16]) + ",\n")
        f.write("};\n\n#endif /* SSTV_LOGO_H */\n")
    print("%s: %d bytes, logo %d x %d" % (dst.relative_to(ROOT), len(out), g.width, g.height))

    if preview:
        prev = Image.new("L", (W, H), 128)
        prev.paste(px.point(lambda v: v * 85), (0, TOP))
        prev.save(preview)


if __name__ == "__main__":
    main()
