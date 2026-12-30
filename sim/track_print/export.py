"""What the game takes from the prints (data/, made by build.py):

    python sim/track_print/export.py

  UE/TankSim/Source/TankSim/Mechanism/TigerPrintTable.h   height of the soil beside a rut
  sim/track_print/prints.png                              all prints of the soils that yield, one picture of 16 bits for terrain/ue/print.hlsl
  terrain/ue/print_table.hlsl                             where they are in it
"""
from __future__ import annotations

import json

import numpy as np
from PIL import Image

import build as B
import soles

ROOT = soles.ROOT
STEP = 50.0                                         # mm
SOILS = ("field", "soft")
CELL, EDGE = int(B.G["cells_out"]), 4               # points along, and repeated on each side so that the picture can be sampled across its seam
MIDDLE, UNIT = 32768, 0.004                         # of the picture, mm per step: +-131 mm


def main() -> None:
    book = json.loads((B.DATA / "prints.json").read_text(encoding="utf-8"))
    away = np.array(book["beside_mm"], float)
    press = json.loads((B.DATA / "press.json").read_text(encoding="utf-8"))
    prints = {(p["sole"], p["soil"], p["depth_mm"], p["slip"]): p for p in book["prints"]}
    depths = {s: B.V["cases"][f"depth_{s}"] for s in SOILS}
    slips = B.V["cases"]["slip"]

    # beside: from the nearest pressed point of the grid of 100 mm, which lies 50 mm inside the edge on average; mean over a cell
    length = int((away[-1] - 700) / STEP)
    table = []
    for s in SOILS:
        rows = [np.zeros(length)]
        for d in depths[s]:
            area = np.mean([prints[side, s, d, 0]["area_mm2"][k] for side in ("left", "right") for k in ("outer", "inner")])
            fine = np.arange(0.5, away[-1])
            h = B.beside(area, B.KINDS.index(s), press[f"{s}_{d}"], fine)
            sums = np.concatenate([[0], np.cumsum(h)])
            ends = lambda x: np.clip(x, 0, len(h)).astype(int)                             # noqa: E731
            at = np.arange(length) * STEP - 50
            a, b = ends(at - 50), ends(at + 50)
            rows.append(np.where(b > a, (sums[b] - sums[a]) / np.maximum(b - a, 1), 0) / 1000)
        table.append(rows)
    text = ["// Made by sim/track_print/export.py: soil beside a rut, m over the old ground, mean of each side.", "#pragma once", "", "namespace TigerPrint", "{",
            f"\tconstexpr int TableDepths = {len(depths['field']) + 1}, TableLength = {length};", f"\tconstexpr double TableStep = {STEP / 1000};      // m, from the nearest pressed point",
            f"\tconstexpr double TableDepth[{len(SOILS)}][TableDepths] = {{" + ", ".join("{0.0, " + ", ".join(f"{d / 1000}" for d in depths[s]) + "}" for s in SOILS) + "};      // m",
            f"\tconstexpr double TableBeside[{len(SOILS)}][TableDepths][TableLength] =", "\t{"]
    for rows in table:
        text += ["\t\t{"] + ["\t\t\t{" + ", ".join(f"{v:.5f}" for v in r) + "}," for r in rows] + ["\t\t},"]
    text += ["\t};", "}", ""]
    (ROOT / "UE/TankSim/Source/TankSim/Mechanism/TigerPrintTable.h").write_text("\n".join(text), encoding="utf-8")

    # the picture: columns left field, left soft, right field, right soft, each with its depths; rows of slips
    wide = CELL + 2 * EDGE
    columns = [(side, s, d) for side in ("left", "right") for s in SOILS for d in depths[s]]
    sheet = np.zeros((len(slips) * B.NY, len(columns) * wide))
    y = (np.arange(B.NY) + 0.5) * B.ACROSS / B.NY - B.ACROSS / 2
    inside = np.abs(y) < B.WIDTH / 2
    for c, key in enumerate(columns):
        for r, slip in enumerate(slips):
            p = prints[(*key, slip)]
            h = (np.fromfile(B.DATA / p["file"], "<u2").reshape(B.NY, CELL).astype(float) - 32768) * B.G["raw_step"]
            # over the ground as the tiles draw it: the mean depth in the rut, and beside it the mean of each line
            h = h - np.where(inside, p["mean_height_mm"], h.mean(1))[:, None]
            sheet[r * B.NY:(r + 1) * B.NY, c * wide:(c + 1) * wide] = np.pad(h, ((0, 0), (EDGE, EDGE)), mode="wrap")
    print(f"picture {sheet.shape[1]} x {sheet.shape[0]}, {sheet.min():.0f} to {sheet.max():.0f} mm")
    v = np.round(sheet / UNIT) + MIDDLE
    print(f"cut off at the ends of the scale: {100 * ((v < 0) | (v > 65535)).mean():.3f} %")
    Image.fromarray(np.clip(v, 0, 65535).astype(np.uint16)).save(B.HERE / "prints.png")
    three = lambda v: "float3(" + ", ".join(f"{float(x)}" for x in v) + ")"                # noqa: E731
    lines = ["// Made by sim/track_print/export.py: the places in prints.png (T_prints). Lengths in m.",
             f"#define PRINT_SHEET float2({sheet.shape[1]}.0, {sheet.shape[0]}.0)", f"#define PRINT_ALONG {CELL}.0", f"#define PRINT_EDGE {EDGE}.0",
             f"#define PRINT_ACROSS {B.NY}.0", f"#define PRINT_WIDE {B.ACROSS / 1000}", f"#define PRINT_SCALE {65535 * UNIT / 1000:.6f}",
             f"#define PRINT_MIDDLE {MIDDLE / 65535:.8f}", f"#define PRINT_FIELD {three(d / 1000 for d in depths['field'])}",
             f"#define PRINT_SOFT {three(d / 1000 for d in depths['soft'])}", f"#define PRINT_SLIPS {three(slips)}", ""]
    (ROOT / "terrain/ue/print_table.hlsl").write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    main()
