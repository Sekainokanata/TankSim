"""Checks the prints of the track (build.py) from the files that the game will read.

    python sim/track_print/check.py <folder with the programs press and print>
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

import build as B
import soles

PROGRAM = Path(sys.argv[1]).resolve() / "print"
BOOK = json.loads((B.DATA / "prints.json").read_text(encoding="utf-8"))
PRINTS = BOOK["prints"]
DY, WIDE = B.ACROSS / B.NY, B.ACROSS / 2
RESULTS = []


def say(name: str, ok, text: str) -> None:
    RESULTS.append(bool(ok))
    print(f"{'ok  ' if ok else 'FAIL'} {name}: {text}")


def read(p: dict) -> np.ndarray:
    """mm over the old ground, [across from the outer side][along]"""
    return (np.fromfile(B.DATA / p["file"], "<u2").reshape(BOOK["height"], BOOK["width"]).astype(float) - 32768) * 0.01


H = [read(p) for p in PRINTS]
TRACK = np.abs((np.arange(B.NY) + 0.5) * DY - WIDE) < B.WIDTH / 2

mesh = soles.ROOT / "blender/export/running_gear_L.glb"
if mesh.stat().st_size > 1000:                     # not only the pointer of Git LFS
    d = np.abs(np.minimum(soles._one_link(B.X, B.Y), 100) - np.minimum(soles.from_mesh(mesh, B.X, B.Y), 100))
    say("sole against the mesh of the CAD", d.max() < 0.05, f"largest difference {d.max():.3f} mm in {d.size} points")
else:
    print("     sole against the mesh of the CAD: not checked, running_gear_L.glb is not here (git lfs pull)")

say("files", len(PRINTS) == 81 and all(h.shape == (512, 64) for h in H), f"{len(PRINTS)} pictures of 64 x 512")

# the step over the seam is no larger than the largest one inside (the flank of a grouser may lie on the seam)
worst = max(np.abs(h[:, 0] - h[:, -1]).mean() / max(np.abs(np.diff(h, axis=1)).mean(0).max(), 0.05) for h in H)
say("seam", worst < 1.1, f"step over the seam at most {worst:.2f} times the largest step inside")
say("next print the same", max(p["repeat_error_mm"] for p in PRINTS) < 0.2, f"mean difference of neighbours at most {max(p['repeat_error_mm'] for p in PRINTS):.3f} mm")

# volume: what is missing in the rut = packed + beside; soil that swells comes on top. Without slip nearly nothing swells
rows = []
for p, h in zip(PRINTS, H):
    away = np.array(BOOK["beside_mm"], float)
    shape = json.loads((B.DATA / "press.json").read_text(encoding="utf-8"))
    key = f"{p['soil']}_{p['depth_mm']}"
    s = shape.get(key) or shape["field_20"]
    fine = np.arange(WIDE - B.WIDTH / 2, 2400) + 0.5            # beside the picture, 1 mm steps
    beyond = sum(B.beside(p["area_mm2"][k], p["soil_index"], s, fine).sum() for k in ("outer", "inner"))
    in_picture = h.mean(1).sum() * DY
    a = p["area_mm2"]
    rows.append((in_picture + beyond + a["packed"], a["rut"], p))
still = [(abs(e) / r, p["file"]) for e, r, p in rows if p["slip"] == 0 and p["soil"] != "hard"]
say("volume without slip", max(still)[0] < 0.03, f"picture + beside + packed = 0 within {100 * max(still)[0]:.1f} % of the rut ({max(still)[1]})")
moved = [(e / r, p["file"]) for e, r, p in rows if p["soil"] != "hard"]
say("volume with slip", min(moved)[0] > -0.03 and max(moved)[0] < 0.12, f"soil in excess, swollen: {100 * min(moved)[0]:.1f} .. {100 * max(moved)[0]:.1f} % of the rut ({max(moved)[1]})")
hard = [abs(e) for e, r, p in rows if p["soil"] == "hard"]
say("volume on hard ground", max(hard) < 1500, f"within {max(hard):.0f} mm2, {max(hard) / 725:.1f} mm over the width of the track")

deep = [abs(h.min() + p["tip_depth_mm"]) for p, h in zip(PRINTS, H) if p["slip"] == 0]
say("tips reach their depth", max(deep) < 0.5, f"without slip the lowest point is within {max(deep):.2f} mm of the tips")
mean = {p["file"]: (h[TRACK].mean() + p["depth_mm"]) / p["depth_mm"] for p, h in zip(PRINTS, H) if p["soil"] != "hard"}
shallow = {k: v for k, v in mean.items() if k.startswith("drawing") and "_d020" in k}       # only the grousers are in the ground
rest = [v for k, v in mean.items() if k not in shallow]
say("depth of the driving model", max(map(abs, rest)) < 0.15, f"mean height in the track against the depth of TigerDrive: {100 * min(rest):+.0f} .. {100 * max(rest):+.0f} %"
    f" (drawing at 20 mm, where the link rests on its grousers: {100 * max(shallow.values()):+.0f} %)")

# how steep: along the track, in the raw 2 mm steps; resampling can only flatten
limit = {k: np.tan(np.radians(v)) for k, v in enumerate(B.S["stands_firm"])}
steep = max(np.percentile(np.abs(np.diff(h, axis=1)) / (p["period_mm"] / 64), 99.9) / limit[p["soil_index"]] for p, h in zip(PRINTS, H))
say("slopes", steep < 1.15, f"99.9 % of the slopes below {steep:.2f} times what the soil holds")

# a flat plate leaves a flat floor at its depth, and nothing swells or gets lost
section = json.loads((B.DATA / "press.json").read_text(encoding="utf-8"))
flat = np.full((B.NX, B.NY), soles.OPEN)
flat[:, B.J0:B.J1] = 0
r = B.one_print(PROGRAM, flat, 46, 1, 39, 0.0, section["field_39"])
floor = r["height"][:, B.J0 + 40:B.J1 - 40]
say("flat plate", np.abs(floor + 39).max() < 0.05 and abs(r["rut"] - 39 * (B.J1 - B.J0) * B.DY) < 5, f"floor {floor.mean():.2f} mm, {r['rut']:.0f} mm2")

# the cross-section carries the load of the driving model where it was fitted, and near it elsewhere
for k, tolerance in (("field_39", 0.1), ("soft_153", 0.1), ("soft_80", 0.15), ("soft_250", 0.15)):
    s = section[k]
    say(f"pressure at {k}", abs(s["pressure_kPa"] / s["bekker_kPa"] - 1) < tolerance, f"{s['pressure_kPa']} kPa, Bekker {s['bekker_kPa']} kPa")

for k in ("field_20", "field_80"):                  # Bekker is a straight line here, the cross-section bends: not fitted, no check
    print(f"     pressure at {k}, not checked: {section[k]['pressure_kPa']} kPa, Bekker {section[k]['bekker_kPa']} kPa")

print(f"{sum(RESULTS)} of {len(RESULTS)} passed")
sys.exit(not all(RESULTS))
