"""Build the drivetrain: OLVAR gearbox, L 600 C steering unit with brakes, final drives.

usage: python build_drivetrain.py [output_dir] [--no-check]

Writes into output_dir/drivetrain:
  parts/<part>.step / .glb   every part once
  assembly_drivetrain.json   every instance with its 4x4 transform (mm, frame of
                             assembly_left.json), the rotating body it belongs to,
                             the axis of every body and the travel of the claw
                             rings in every gear
  kinematics.csv             speed of every body per engine revolution, for all
                             gears and steering positions
  mesh_orders.csv            tooth meshes per engine revolution, same cases
  previews/*.png
  report.md                  ratios, turning radii, masses against the parts list
                             (Heft 60), interference, provenance of every parameter
"""
from __future__ import annotations

import csv
import json
import os
import sys
import tempfile
from math import isnan
from multiprocessing import get_context
from pathlib import Path

import numpy as np
from build123d import export_brep, export_step, import_brep

from build import COLORS, place, transformed, triangles
from glb import export_gltf
from section_view import render
from tiger_cad import drivetrain as dt
from tiger_cad import final_drive as fd
from tiger_cad import olvar as ol
from tiger_cad import running_gear as rg
from tiger_cad import steering as st
from tiger_cad.layout import build_layout

RHO = {"steel": rg.P["materials"].steel_density, "track_steel": rg.P["materials"].steel_density,
       "cast": rg.P["materials"].steel_density, "bronze": 8800.0, "lining": 2500.0}
COLORS = dict(COLORS, cast=(0.45, 0.52, 0.5), bronze=(0.72, 0.53, 0.25), lining=(0.32, 0.26, 0.22))
TOUCH = 1.0                                           # mm3 that count as contact only
TABLE = {1: 11.0, 2: 7.38, 3: 5.05, 4: 3.4, 5: 2.22, 6: 1.495, 7: 1.025, 8: 0.687}   # D 656/21 p.45, 66
TABLE_REVERSE = 8.35

_shapes: dict = {}
_cfg: dict = {}


def _init(folder: str, items: list) -> None:
    _cfg.update(folder=folder, items=items)


def _overlap(pair: tuple[int, int]) -> tuple[int, int, float]:
    def get(k):
        _, part, m = _cfg["items"][k]
        if part not in _shapes:
            _shapes[part] = import_brep(os.path.join(_cfg["folder"], f"{part}.brep"))
        return place(_shapes[part], m)
    r = get(pair[0]) & get(pair[1])
    vol = 0.0 if r is None else r.volume if hasattr(r, "volume") else sum(x.volume for x in r)
    return (*pair, vol)


def interference(a) -> tuple[int, list[tuple[str, str, float]]]:
    """Overlap of all pairs whose boxes touch: drivetrain, sprockets and the track near them."""
    shapes = {n: s for n, (s, _) in a.parts.items()} | {"track_link": rg.track_link()}
    items = [(i.name, i.part, i.matrix) for i in a.items]
    n_own = len(items)
    for side in ("L", "R"):
        for i in build_layout(side).instances:
            if i.part == "track_link" and np.hypot(i.matrix[0, 3] - dt.SPROCKET[0],
                                                   i.matrix[2, 3] - dt.SPROCKET[1]) < 700:
                items.append((f"{side}_{i.name}", i.part, i.matrix))
    boxes = []
    for _, part, m in items:
        b = place(shapes[part], m).bounding_box(optimal=False)
        boxes.append((np.array([*b.min]), np.array([*b.max])))
    pairs = []
    for i in range(n_own):
        for j in range(i + 1, len(items)):
            if (boxes[i][0] > boxes[j][1]).any() or (boxes[j][0] > boxes[i][1]).any():
                continue
            if items[i][0].startswith("fd_R_") and items[j][0].startswith("fd_R_"):
                continue                              # the same assembly as fd_L_
            if items[i][0].startswith("sprocket") and items[j][1] == "track_link":
                continue                              # checked by build.py
            pairs.append((i, j))
    with tempfile.TemporaryDirectory() as folder:
        for part, shape in shapes.items():
            export_brep(shape, os.path.join(folder, f"{part}.brep"))
        # spawn: OCC hangs in forked children
        with get_context("spawn").Pool(min(4, os.cpu_count() or 1), _init, (folder, items)) as pool:
            res = pool.map(_overlap, pairs, chunksize=4)
    return len(pairs), [(items[i][0], items[j][0], v) for i, j, v in res if v > TOUCH]


def cases():
    for g in range(1, 9):
        yield f"{g}", g, False
    for g in range(1, 5):
        yield f"R{g}", g, True
    yield "N", None, False


def write_kinematics(path: Path) -> None:
    bodies = list(dt.body_speeds(1))
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["gear", "steering"] + bodies)
        for label, g, rev in cases():
            for steer in dt.STEER:
                v = dt.body_speeds(g, steer, rev)
                w.writerow([label, steer] + ["" if isnan(v[b]) else round(v[b], 7) for b in bodies])


def write_mesh_orders(path: Path) -> None:
    names = list(dt.mesh_orders(1))
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["gear", "steering"] + names)
        for label, g, rev in cases():
            for steer in dt.STEER:
                v = dt.mesh_orders(g, steer, rev)
                w.writerow([label, steer] + ["" if isnan(v[n]) else round(v[n], 5) for n in names])


def main(out_dir: Path, check: bool = True) -> None:
    out_dir = out_dir / "drivetrain"
    parts_dir, prev_dir = out_dir / "parts", out_dir / "previews"
    parts_dir.mkdir(parents=True, exist_ok=True)
    prev_dir.mkdir(parents=True, exist_ok=True)

    a = dt.assembly()
    ref = {k: p for m in (fd, st, ol) for k, p in m.P["reference_mass"].items()}
    masses, tris = {}, {}
    for name, (shape, mat) in a.parts.items():
        assert shape.is_valid, name
        if name != "sprocket":                        # exported by build.py
            export_step(shape, str(parts_dir / f"{name}.step"))
            export_gltf(shape, str(parts_dir / f"{name}.glb"), binary=True,
                        linear_deflection=0.2, angular_deflection=0.3)
        masses[name] = rg.mass_kg(shape, RHO[mat])
        tris[name] = triangles(shape, tol=1.5)
    print(f"{len(a.parts)} parts, {len(a.items)} instances", flush=True)

    counts = {n: sum(i.part == n for i in a.items) for n in a.parts}
    unit = {"gearbox OLVAR": "ol_", "steering unit L 600 C, brakes, half shafts": "st_", "final drive (each)": "fd_L_"}
    unit_mass = {k: sum(masses[i.part] for i in a.items if i.name.startswith(p)) for k, p in unit.items()}

    data = {
        "units": "mm",
        "frame": "the frame of assembly_left.json: X forward, Y left, Z up",
        "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
        "motion": "turn every instance about the axis of its body by the body's speed in kinematics.csv "
                  "(right-hand rule, engine = +1). Planets turn about their own axis and travel round with "
                  "their carrier (st_planet_L*: st_out_L, fd_L_planet_*: fd_L_carrier). Claw rings slide "
                  "along X by ring_shift_mm",
        "axes": {b: {"origin": np.round(o, 4).tolist(), "direction": np.round(d, 6).tolist()}
                 for b, (o, d) in a.axes.items()},
        "ring_shift_mm": {label: dt.ring_shift(g, rev) for label, g, rev in cases()},
        "housings": sorted(a.see_through),
        "instances": [{"name": i.name, "part": i.part, "material": a.parts[i.part][1], "body": i.body,
                       "matrix": i.matrix.round(4).tolist()} for i in a.items],
    }
    (out_dir / "assembly_drivetrain.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
    write_kinematics(out_dir / "kinematics.csv")
    write_mesh_orders(out_dir / "mesh_orders.csv")

    # ---- previews --------------------------------------------------------
    def sets(prefix="", housings=False):
        return [(transformed(tris[i.part], i.matrix), COLORS[a.parts[i.part][1]]) for i in a.items
                if i.name.startswith(prefix) and (housings or i.part not in a.see_through)]
    yc, side = dt.SUS.vehicle_centre_y, dt.SUS.hull_side_y
    render(sets(housings=True), prev_dir / "drivetrain_cases.png", elev=28, azim=140)
    render(sets(), prev_dir / "drivetrain_open.png", elev=28, azim=140)
    render(sets(), prev_dir / "drivetrain_top.png", elev=90, azim=180)
    render(sets("ol_"), prev_dir / "olvar_open.png", elev=20, azim=125)
    render(sets("ol_", True), prev_dir / "olvar_section.png", elev=0, azim=90, cut=((0, 1, 0), yc))
    render(sets("st_"), prev_dir / "steering_open.png", elev=30, azim=140)
    render(sets("st_", True), prev_dir / "steering_section.png", elev=90, azim=180,
           cut=((0, 0, 1), dt.OUTPUT_AXIS[1]))
    final = sets("fd_L_", True) + sets("sprocket_L")
    render(sets("fd_L_"), prev_dir / "final_drive_open.png", elev=15, azim=-140, width=1100)
    # through the sprocket axis and the input shaft, seen from the front and above
    up = np.array((dt.OUTPUT_AXIS[0] - dt.SPROCKET[0], 0.0, dt.OUTPUT_AXIS[1] - dt.SPROCKET[1])) / fd.CENTRES
    n = np.array((up[2], 0.0, -up[0]))
    render(final, prev_dir / "final_drive_section.png", elev=float(np.degrees(np.arcsin(n[2]))),
           azim=0.0 if n[0] > 0 else 180.0, width=1100,
           cut=(n, float(n @ (dt.SPROCKET[0], side, dt.SPROCKET[1]))))

    found, n_pairs = [], 0
    if check:
        n_pairs, found = interference(a)
        print(f"interference: {n_pairs} pairs, overlap:", [(x, y, round(v)) for x, y, v in found], flush=True)

    # ---- report ----------------------------------------------------------
    gauge = dt.TRACK_GAUGE / 1000
    lines = ["# Drivetrain build report", "", "## Ratios from the tooth counts", "",
             "| gear | gearbox | table (D 656/21) | engine : sprocket | radius small (m) | radius large (m) |",
             "|---|---|---|---|---|---|"]
    for label, g, rev in cases():
        if g is None:
            continue
        table = "" if rev and g > 1 else TABLE_REVERSE if rev else TABLE[g]
        r = [dt.turning_radius(g, f"right_{k}", gauge, rev) for k in ("small", "large")]
        lines.append(f"| {label} | {abs(dt.gearbox_ratio(g, rev)):.3f} | {table} | "
                     f"{abs(1 / dt.speeds(g, reverse=rev)['sprocket_L']):.2f} | {r[0]:.1f} | {r[1]:.1f} |")
    v = dt.speeds(None, "right_large")
    lines += ["", f"- track gauge {gauge:.3f} m; radii without track slip",
              f"- turn on the spot, large-radius clutch: engine : steering unit output = "
              f"{abs(1 / v['out_L']):.1f} (British report: 117), engine : sprocket = {abs(1 / v['sprocket_L']):.0f}",
              f"- final drive {fd.ratio():.3f}",
              f"- steering unit axis x {dt.OUTPUT_AXIS[0]:.1f}, z {dt.OUTPUT_AXIS[1]:.1f} mm",
              "", "## Masses", "", "| unit | mass (kg) |", "|---|---|"]
    lines += [f"| {k} | {m:.0f} |" for k, m in unit_mass.items()]
    lines += ["", "| part | count | mass (kg) | parts list (kg) | source |", "|---|---|---|---|---|"]
    for n, m in masses.items():
        r = ref.get(n)
        lines.append(f"| {n} | {counts[n]} | {m:.2f} | " + (f"{r.value} | {r.source} |" if r else " | |"))
    if check:
        lines += ["", "## Interference", "",
                  f"{n_pairs} pairs with touching boxes (all parts, both sprockets, the track links near them; "
                  f"claw rings disengaged). Pairs that overlap by more than {TOUCH} mm3: {len(found)}"]
        lines += [f"- {x} / {y}: {o:.0f} mm3" for x, y, o in found]
    for fname, mod in (("olvar", ol), ("steering_l600c", st), ("final_drive", fd)):
        lines += ["", f"## Parameters: {fname}.yaml", "",
                  "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
        for gname, group in mod.P.items():
            for key, prm in group.items():
                lines.append(f"| {gname} | {key} | {prm.value} | {prm.unit} | {prm.status} | {prm.source} |")
    (out_dir / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    main(Path(args[0]) if args else Path("out"), check="--no-check" not in sys.argv)
