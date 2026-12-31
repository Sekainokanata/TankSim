"""Cross-sections of the ruts of data/side.json as a picture (sections.png).

    python sim/track_side/picture.py
"""
from __future__ import annotations

import json

from PIL import Image, ImageDraw, ImageFont

import build as B

ACROSS, UP, STEP = 250, 250, 5                      # points per metre, the same up and across; every so many points a dot of the old ground
COLOURS = {0: (110, 110, 110), 0.1: (42, 120, 214), 0.2: (27, 150, 110), 0.4: (215, 120, 20), 0.8: (180, 50, 60)}


def main() -> None:
    book = json.loads((B.DATA / "side.json").read_text(encoding="utf-8"))
    wide, high, left = 1020, 200, 60
    sheet = Image.new("RGB", (2 * wide, len(COLOURS) * 0 + 3 * (high + 30) + 60), "white")
    d = ImageDraw.Draw(sheet)
    font = ImageFont.load_default(16)
    d.text((left, 10), "Rut after the track went sideways to the right (m), heights not exaggerated", fill="black", font=font)
    for n, (way, c) in enumerate(COLOURS.items()):
        d.line([(left + 700 + 170 * n, 20), (left + 740 + 170 * n, 20)], fill=c, width=3)
        d.text((left + 748 + 170 * n, 10), f"{way:g} m", fill="black", font=font)
    for s, soil in enumerate(B.SOILS):
        for k, depth in enumerate(B.OLD["cases"][f"depth_{soil}"]):
            r = book[f"{soil} {depth}"]
            x0, y0 = s * wide + left, 45 + k * (high + 30) + 115
            at = lambda x, h: (x0 + (x + 1.3) * ACROSS, y0 - h / 1000 * UP)                    # noqa: E731
            d.text((x0, y0 - 105), f"{'dry field' if soil == 'field' else 'soft soil'}, {depth} mm", fill="black", font=font)
            for p in range(0, wide - 2 * left, 2 * STEP):
                d.line([(x0 + p, y0), (x0 + p + STEP, y0)], fill=(170, 170, 170))
            for way, c in reversed(COLOURS.items()):
                v = r["profiles_mm"][f"0_{way:g}"]
                start, step = r["x_m"]
                line = [at(start + step * i, h) for i, h in enumerate(v) if -1.3 <= start + step * i <= 2.2]
                d.line(line, fill=c, width=2)
    sheet.save(B.HERE / "sections.png")
    print("sections.png", sheet.size)


if __name__ == "__main__":
    main()
