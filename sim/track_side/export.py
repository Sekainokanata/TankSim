"""What the game takes from data/side.json (made by build.py):

    python sim/track_side/export.py

  UE/TankSim/Source/TankSim/Mechanism/TigerSideTable.h   soil that a track moving sideways adds to TableBeside of TigerPrintTable.h
"""
from __future__ import annotations

import json

import numpy as np

import build as B

OUT = B.ROOT / "UE/TankSim/Source/TankSim/Mechanism/TigerSideTable.h"


def tables() -> tuple[np.ndarray, np.ndarray]:
    """Heights [motion][side][soil][depth][way][distance] and how much wider the rut is [motion][side][soil][depth][way], m."""
    book = json.loads((B.DATA / "side.json").read_text(encoding="utf-8"))
    count = round(B.P["cases"]["distance_most"] / B.P["cases"]["distance_step"]) + 1
    height, wider = np.zeros((2, 2, 2, 4, len(B.WAYS), count)), np.zeros((2, 2, 2, 4, len(B.WAYS)))
    for s, soil in enumerate(B.SOILS):
        for k, depth in enumerate(B.OLD["cases"][f"depth_{soil}"]):
            cases = book[f"{soil} {depth}"]["cases"]
            for motion in (0, 1):
                for w, way in enumerate(B.WAYS):
                    if way > 0:
                        c = cases[f"{motion}_{way:g}"]
                        for side in (0, 1):
                            height[motion, side, s, k + 1, w] = c["height_m"][side]
                            wider[motion, side, s, k + 1, w] = c["wider_m"][side]
    return height, wider


def braces(a: np.ndarray, depth: int, digits: int) -> list[str]:
    tab = "\t" * depth
    if a.ndim == 1:
        return [tab + "{" + ", ".join(f"{v + 0.0:.{digits}f}" for v in a.round(digits)) + "},"]
    return [tab + "{"] + [line for part in a for line in braces(part, depth + 1, digits)] + [tab + "},"]


def main() -> None:
    height, wider = tables()
    count = height.shape[-1]
    text = ["// Made by sim/track_side/export.py: soil that a track pushes aside when it moves sideways in its rut (docs/duet_report_2026-12-31_曲がるときの土.md).",
            "// Add it to TableBeside of TigerPrintTable.h, which has the depths (TableDepth) and the soils in the same order.", "#pragma once", "",
            "namespace TigerPrint", "{",
            f"\tconstexpr int SideDepths = 4, SideWays = {len(B.WAYS)}, SideLength = {count};",
            f"\tconstexpr double SideStep = {B.P['cases']['distance_step']};      // m, outwards from the edge of the rut as it is after the motion; not smoothed",
            "\tconstexpr double SideWay[SideWays] = {" + ", ".join(f"{float(w)}" for w in B.WAYS) + "};      // m sideways",
            "\t// [motion: 0 to one side, 1 to one side and back][side: 0 the one pushed first, 1 the other][soil: 0 field, 1 soft][depth][way][distance]",
            "\t// m, height after the motion less the height without it",
            "\tconstexpr double TableSide[2][2][2][SideDepths][SideWays][SideLength] ="]
    body = braces(height, 1, 4)
    body[-1] = "\t};"
    text += body
    text += ["\t// [motion][side][soil][depth][way]: how far the edge of the rut lies further out than without the motion, m", "\tconstexpr double TableWider[2][2][2][SideDepths][SideWays] ="]
    body = braces(wider, 1, 3)
    body[-1] = "\t};"
    text += body + ["}", ""]
    OUT.write_text("\n".join(text), encoding="utf-8", newline="\n")
    print(OUT.relative_to(B.ROOT), OUT.stat().st_size, "bytes; highest", height.max(), "m, lowest", height.min(), "m")


if __name__ == "__main__":
    main()
