"""Shaded pictures of the prints, for the report: python picture.py out.png [set ...]"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

DATA = Path(__file__).resolve().parent / "data"
BOOK = json.loads((DATA / "prints.json").read_text(encoding="utf-8"))
SOIL = {"hard": ("固い地面", (176, 168, 152)), "field": ("乾いた畑", (168, 138, 100)), "soft": ("軟らかい土", (122, 98, 74))}
NAMES = {"cad": "今の CAD の履板(横の棒 2 本)", "drawing_left": "図面と写真から読んだ履板(横の棒 1 本)"}


def height(file: str) -> np.ndarray:
    return (np.fromfile(DATA / file, "<u2").reshape(BOOK["height"], BOOK["width"]).astype(float) - 32768) * 0.01


def shaded(p: dict, long: float, mm: float, colour) -> np.ndarray:
    """Some prints in a row, seen from above, light from the front left at 35 degrees, with cast shadows; mm per point."""
    h = height(p["file"])
    x = (np.arange(0, long, mm) / p["period_mm"] * 64 - 0.5) % 64
    y = np.arange(0, 1040, mm) / 1040 * 512
    i, j = np.floor(x).astype(int), np.minimum(y.astype(int), 511)
    f = x - i
    z = h[j][:, i % 64] * (1 - f) + h[j][:, (i + 1) % 64] * f
    gy, gx = np.gradient(z, mm)
    light = np.array([0.67, -0.47, 0.57])
    lit = np.clip((-gx * light[0] - gy * light[1] + light[2]) / np.sqrt(1 + gx ** 2 + gy ** 2), 0, 1)
    dark = np.zeros(z.shape, bool)
    per = light[2] / np.hypot(light[0], light[1])
    for s in range(1, int(110 / per / mm)):
        a, b = round(s * light[0] / np.hypot(*light[:2])), round(s * light[1] / np.hypot(*light[:2]))
        moved = np.full(z.shape, -1e9)
        src = z[max(b, 0):z.shape[0] + min(b, 0), max(a, 0):z.shape[1] + min(a, 0)]
        moved[max(-b, 0):max(-b, 0) + src.shape[0], max(-a, 0):max(-a, 0) + src.shape[1]] = src
        dark |= moved - s * mm * per > z + 0.3
    value = 0.30 + 0.95 * lit * ~dark
    return np.clip(value[..., None] * np.array(colour), 0, 255).astype(np.uint8)


def main() -> None:
    out, sets = sys.argv[1], sys.argv[2:] or ["cad", "drawing_left"]
    mm, long = 2.6, 780.0
    w, t = int(np.ceil(long / mm)), int(np.ceil(1040 / mm))
    font = ImageFont.truetype("/usr/share/fonts/opentype/ipafont-gothic/ipag.ttf", 19)
    small = ImageFont.truetype("/usr/share/fonts/opentype/ipafont-gothic/ipag.ttf", 15)
    left, top, gap, block = 118, 62, 8, 3 * (t + 8) + 66
    sheet = Image.new("RGB", (left + 3 * (w + gap), len(sets) * block + 4), (250, 249, 246))
    d = ImageDraw.Draw(sheet)
    for b, name in enumerate(sets):
        y0 = b * block
        d.text((10, y0 + 8), NAMES.get(name, name) + "  進む向き →", font=font, fill=(30, 30, 30))
        for c, slip in enumerate((0, 0.1, 0.3)):
            d.text((left + c * (w + gap) + 4, y0 + 38), f"滑り {100 * slip:.0f} %(跡の間隔 {130 * (1 - slip):.0f} mm)", font=small, fill=(30, 30, 30))
        for r, (soil, (label, colour)) in enumerate(SOIL.items()):
            mine = sorted({p["depth_mm"] for p in BOOK["prints"] if p["soil"] == soil})[1]
            y = y0 + top + r * (t + gap)
            d.text((8, y + 6), f"{label}\n深さ {mine} mm", font=small, fill=(30, 30, 30))
            for c, slip in enumerate((0, 0.1, 0.3)):
                p = next(q for q in BOOK["prints"] if (q["sole"], q["soil"], q["depth_mm"], q["slip"]) == (name, soil, mine, slip))
                sheet.paste(Image.fromarray(shaded(p, long, mm, colour)), (left + c * (w + gap), y))
    sheet.save(out)


if __name__ == "__main__":
    main()
