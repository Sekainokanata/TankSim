"""Build the turret of Tiger 131: parts, assembly, joints, checks.

usage: python build_turret.py [output_dir] [--no-check] [--no-render]

Writes into output_dir/turret:
  parts/<part>.step / .glb   every part once, in its own frame
  assembly_turret.json       every instance with its 4x4 transform (mm, vehicle
                             frame) with turret and gun at 0, its group
                             (hull / turret / elevating / recoiling) and the
                             joints with axes and ratios
  poses.json                 the moving instances at a few traverse, elevation
                             and recoil positions, to test an animation rig
  previews/*.png
  report.md                  masses, ratios, dimension checks, interference
                             and the provenance of every parameter
"""
from __future__ import annotations

import json
import multiprocessing as mp
import sys
import tempfile
from itertools import combinations
from math import pi, sin
from pathlib import Path

import numpy as np
from build123d import Box, Pos, export_brep, export_step, import_brep

from build import COLORS, place, transformed, triangles
from glb import export_gltf
from raster import render_solid
from tiger_cad import turret as tu

P = tu.P
DENSITY = {"steel": P["materials"].steel_density, "bronze": P["materials"].bronze_density,
           "rubber": P["materials"].rubber_density, "glass": 2.5}
COLORS = dict(COLORS, glass=(0.55, 0.75, 0.75), bronze=(0.72, 0.52, 0.25), armour=(0.66, 0.60, 0.42),
              gun=(0.42, 0.44, 0.47), drive=(0.35, 0.50, 0.62), floor=(0.50, 0.50, 0.48))
ARMOUR = {"turret_wall", "front_plate", "crossbeam", "roof", "cupola", "cupola_hatch",
          "loader_hatch", "escape_hatch", "pistol_plug", "vision_plug_left", "vision_plug_right", "mantlet", "sleeve_tube",
          "trunnion_left", "trunnion_right", "cheek_left", "cheek_right"}
GUN = {"gun_tube", "gun_jacket", "breech_ring", "breech_block", "muzzle_brake", "cradle",
       "recoil_cylinder", "recoil_rod"}
DRIVE = {"traverse_housing", "pinion_shaft", "planet", "worm_upper", "worm_lower", "power_shaft",
         "hand_shaft", "hydraulic_housing", "vane_rotor", "vane", "vane_casing",
         "elevation_housing", "elevation_pinion", "elevation_worm", "elevation_sector",
         "elevation_handwheel", "gunner_wheel", "commander_wheel", "bock", "gunner_bracket"}
FLOOR = {"turret_floor", "floor_leg_left", "floor_leg_rear", "floor_leg_front", "cross_tube"}
SECTION = {"hull_seat": (0.55, 0.55, 0.55), "toothed_ring": (0.36, 0.52, 0.66),
           "inner_race": (0.80, 0.62, 0.36), "outer_race": (0.50, 0.66, 0.42),
           "support_ring": (0.70, 0.44, 0.38), "ring_seal": (0.2, 0.2, 0.2),
           "water_tube": (0.2, 0.2, 0.2), "load_ball": (0.9, 0.9, 0.92)}
FASTENERS = ("hull_bolt", "turret_bolt", "ball_")
STATES = {"home": tu.State(),
          "up_hand": tu.State(3.3, P["elevation"].max, P["gun"].recoil_max, 1.0),
          "down_oil": tu.State(-40.0, P["elevation"].min, P["gun"].recoil_max, -10.0)}
TOUCH = 25.0  # mm3; smaller overlaps come from the straight-flank bevel gears

_SHAPES: dict = {}


def colour(part: str, material: str):
    for names, key in ((ARMOUR, "armour"), (GUN, "gun"), (DRIVE, "drive"), (FLOOR, "floor")):
        if part in names:
            return COLORS[key]
    return COLORS[material]


# ---- interference -------------------------------------------------------

def _pairs(state: tu.State, home: bool):
    """Pairs whose boxes overlap; away from home only pairs that moved."""
    inst = [i for i in tu.assembly(state) if not i[0].startswith(FASTENERS)]
    ref = {n: m for n, _, m, _ in tu.assembly()}
    boxes = []
    for _, part, m, _ in inst:
        b = place(_SHAPES[part], m).bounding_box()
        boxes.append((np.array([b.min.X, b.min.Y, b.min.Z]), np.array([b.max.X, b.max.Y, b.max.Z])))
    out = []
    for i, j in combinations(range(len(inst)), 2):
        if (boxes[i][1] < boxes[j][0]).any() or (boxes[j][1] < boxes[i][0]).any():
            continue
        (a, pa, ma, _), (b, pb, mb, _) = inst[i], inst[j]
        if not home:
            now, then = np.linalg.inv(ma) @ mb, np.linalg.inv(ref[a]) @ ref[b]
            if np.abs(now - then).max() < 1e-6:
                continue
        out.append((a, pa, ma, b, pb, mb))
    return out


def _overlap(job):
    label, (a, pa, ma, b, pb, mb) = job
    common = place(_SHAPES[pa], ma) & place(_SHAPES[pb], mb)
    return label, a, b, (common.volume if common else 0.0)


def _load(folder: str) -> None:
    for f in Path(folder).glob("*.brep"):
        _SHAPES[f.stem] = import_brep(str(f))


def interference():
    jobs = [(k, p) for k, st in STATES.items() for p in _pairs(st, k == "home")]
    # fresh processes read the parts from files: OCC's threads do not survive a fork
    with tempfile.TemporaryDirectory() as tmp:
        for name, shape in _SHAPES.items():
            export_brep(shape, str(Path(tmp) / f"{name}.brep"))
        with mp.get_context("spawn").Pool(min(4, mp.cpu_count()), _load, (tmp,)) as pool:
            res = pool.map(_overlap, jobs, chunksize=2)
    counts = {k: sum(1 for r in res if r[0] == k) for k in STATES}
    return counts, sorted((r for r in res if r[3] > 1.0), key=lambda r: -r[3])


# ---- report -------------------------------------------------------------

def dimension_checks(masses):
    pl, ri, gu, tv, hy = (P[k] for k in ("placement", "ring", "gun", "traverse", "hydraulic"))
    z0 = pl.hull_deck_z + pl.bottom_gap
    chord = ri.ball_circle * sin(pi / ri.balls)
    need = (ri.load_ball + ri.spacer_ball) / 2
    ecc, r, b = hy.eccentricity, hy.casing_ring_inner, hy.rotor_width
    rows = [
        ("trunnion height above ground", z0 + P["trunnion"].w, "mm", "2195 (Hamby, line of fire)"),
        ("turret roof above ground", z0 + P["shell"].wall_height, "mm", "2625 (B:Overall-height)"),
        ("muzzle brake tip, vehicle X", pl.axis_x + gu.tip_u, "mm", "-"),
        ("hull rear implied by the overall length", pl.axis_x + gu.tip_u - pl.overall_length, "mm",
         "8450 overall"),
        ("ring / pinion ratio", tu.pinion_ratio(), "", "-"),
        ("traverse per turn of the hand wheel", tu.hand_deg_per_turn(), "deg",
         f"{tv.hand_deg_per_turn} (D 656/22)"),
        ("hand wheel turns for 360 deg", 360 / tu.hand_deg_per_turn(), "", "720 (D 656/22)"),
        ("elevation per turn of the hand wheel", tu.elevation_deg_per_turn(), "deg",
         f"{P['elevation'].deg_per_turn} (D 656/22)"),
        ("oil motor speed at 6 deg/s", tu.motor_rpm(tv.power_deg_per_s), "rpm",
         "bevels 2 and 3 taken as 1:1"),
        ("pump delivery at full eccentricity", 4 * pi * r * ecc * b / 1000, "cm3/rev", "estimate"),
        ("space per ball on the ball circle", chord, "mm", f"{need} needed (40 and 39 mm balls)"),
        ("toothed ring mass", masses["toothed_ring"], "kg", f"{ri.toothed_ring_mass:.0f} (Heft 60)"),
    ]
    return rows


def joints():
    """Axes in the vehicle frame (turret and gun at 0) and ratios."""
    z0 = P["placement"].hull_deck_z + P["placement"].bottom_gap
    ou, ov = tu.traverse_origin()
    ax = P["placement"].axis_x
    el = P["elevation"]
    rs, rp, _, _ = tu._elevation_gear()
    return {
        "traverse": {"group": "turret, elevating, recoiling", "origin": [ax, 0, z0],
                     "axis": [0, 0, 1], "max_deg_per_s": P["traverse"].power_deg_per_s},
        "elevation": {"group": "elevating, recoiling", "parent": "turret",
                      "origin": [ax + P["trunnion"].u, 0, z0 + P["trunnion"].w],
                      "axis": [0, -1, 0], "min_deg": el.min, "max_deg": el.max},
        "recoil": {"group": "recoiling", "parent": "elevating", "slide": [-1, 0, 0],
                   "max_mm": P["gun"].recoil_max},
        "pinion_shaft": {"parent": "turret", "origin": [ax + ou, ov, z0], "axis": [0, 0, 1],
                         "ratio_to_traverse": -tu.pinion_ratio()},
        "worm_wheels": {"parent": "turret", "origin": [ax + ou, ov, z0], "axis": [0, 0, 1],
                        "rule": "pinion angle = mean of sun_wheel_upper (hand) and "
                                "sun_wheel_lower (oil)"},
        "traverse_worms": {"ratio_to_wheel": tu.worm_ratio()},
        "elevation_pinion": {"parent": "turret",
                             "origin": [ax + el.pinion_u, el.wheel_v, z0 + el.pinion_w],
                             "axis": [0, -1, 0], "ratio_to_elevation": -rs / rp},
        "elevation_handwheel": {"deg_elevation_per_turn": tu.elevation_deg_per_turn()},
        "balls": {"rule": "the ball row turns at half the traverse angle"},
        "note": "turret.py assembly(State(traverse, elevation, recoil, hand)) gives every "
                "matrix; poses.json holds samples",
    }


def write_report(path, masses, inst, mats, counts, hits):
    totals: dict[str, float] = {}
    for _, part, _, group in inst:
        totals[group] = totals.get(group, 0.0) + masses[part]
    lines = ["# Turret build report", "",
             "## Dimension and ratio checks", "", "| quantity | model | unit | source value |",
             "|---|---|---|---|"]
    lines += [f"| {a} | {b:.2f} | {c} | {d} |" for a, b, c, d in dimension_checks(masses)]
    lines += ["", "## Masses by group (modelled parts only)", "", "| group | kg |", "|---|---|"]
    lines += [f"| {k} | {v:.0f} |" for k, v in totals.items()]
    lines += ["", "Not modelled: ammunition, crew seats, sights, machine gun, balance springs, "
              "electrics, stowage, rifling.", "", "## Interference", ""]
    if counts:
        lines += [f"- {k}: {v} neighbouring pairs tested at {STATES[k]}" for k, v in counts.items()]
        big = [h for h in hits if h[3] > TOUCH]
        lines += [f"- overlaps above {TOUCH:.0f} mm3: {len(big)}", "",
                  "| pose | part | part | overlap mm3 |", "|---|---|---|---|"]
        lines += [f"| {k} | {a} | {b} | {v:.0f} |" for k, a, b, v in hits]
    else:
        lines.append("- not run (--no-check)")
    lines += ["", "## Part masses", "", "| part | material | kg |", "|---|---|---|"]
    lines += [f"| {k} | {mats[k]} | {v:.2f} |" for k, v in masses.items()]
    lines += ["", "## Parameters: turret.yaml", "",
              "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
    for gname, group in P.items():
        for key, prm in group.items():
            lines.append(f"| {gname} | {key} | {prm.value} | {prm.unit} | {prm.status} "
                         f"| {prm.source} |")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def previews(out: Path, tris, mats):
    def view(name, title, state=tu.State(), hide=(), only=None, keep=None, **kw):
        """keep: (min corner, max corner) of the box that stays; parts that
        cross it are cut as solids, so that the cut faces are closed."""
        sets = []
        for n, part, m, _ in tu.assembly(state):
            if part in hide or (only and part not in only):
                continue
            t = transformed(tris[part], m)
            if keep is not None:
                lo, hi = (np.asarray(c, float) for c in keep)
                a, b = t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
                if (b < lo).any() or (a > hi).any():
                    continue
                if (a < lo).any() or (b > hi).any():
                    piece = place(_SHAPES[part], m) & (Pos(*((lo + hi) / 2)) * Box(*(hi - lo)))
                    if not piece or not piece.solids():
                        continue
                    t = triangles(piece, tol=1.0)
            sets.append((t, SECTION.get(part, colour(part, mats[part])) if keep is not None
                         else colour(part, mats[part])))
        render_solid(sets, out / f"{name}.png", title, **kw)

    ax = P["placement"].axis_x
    skin = {"turret_wall", "roof", "cupola", "cupola_hatch", "loader_hatch", "escape_hatch",
            "pistol_plug"}
    ring = {"hull_seat", "toothed_ring", "inner_race", "outer_race", "load_ball", "spacer_ball",
            "ring_seal", "water_tube", "support_ring", "hull_bolt", "turret_bolt"}
    drive = {"pinion_shaft", "planet", "sun_wheel", "worm_upper", "worm_lower",
             "mitre_short", "mitre_joint", "mitre_joint_hand", "mitre_motor", "power_shaft",
             "hand_shaft", "hand_cross_shaft", "gunner_wheel", "chain", "sprocket",
             "commander_wheel", "vane_rotor", "vane", "vane_casing", "guide_axle",
             "input_gear_large", "input_gear_small", "toothed_ring"}
    view("turret_34", "Tiger 131 turret", elev=22, azim=-40)
    view("turret_rear", "Tiger 131 turret, from the rear left", elev=30, azim=140)
    view("turret_side", "side view, elevation 0", elev=0, azim=-90)
    view("turret_open", "wall and roof removed", hide=skin, elev=32, azim=130)
    view("turret_section", "section on the gun axis, seen from the left",
         keep=((-9000, -3000, 0), (ax + 2600, 0, 5000)), elev=0, azim=90)
    view("elevation_range", "elevation 15 deg, gun recoiled",
         state=tu.State(0, P["elevation"].max, P["gun"].recoil_max), hide=skin, elev=8, azim=-90)
    view("traverse_drive", "traverse drive without housings", only=drive, elev=28, azim=60)
    view("ring_section", "section through the turret ring at the left side",
         only=ring | {"turret_wall"}, elev=0, azim=0, width=1100,
         keep=((ax - 40, 880, 1700), (ax, 1200, 2000)))


def main(out_dir: Path, check: bool, render: bool) -> None:
    out = out_dir / "turret"
    parts_dir, prev = out / "parts", out / "previews"
    parts_dir.mkdir(parents=True, exist_ok=True)
    prev.mkdir(parents=True, exist_ok=True)
    masses, mats, tris = {}, {}, {}
    for name, (make, material) in tu.build_parts().items():
        shape = make()
        assert shape.is_valid, name
        _SHAPES[name], mats[name] = shape, material
        masses[name] = shape.volume * 1e-9 * DENSITY[material]
        export_step(shape, str(parts_dir / f"{name}.step"))
        export_gltf(shape, str(parts_dir / f"{name}.glb"), binary=True,
                    linear_deflection=0.3, angular_deflection=0.25)
        tris[name] = triangles(shape, tol=1.0)
        print(f"{name:22s} {masses[name]:8.1f} kg", flush=True)

    inst = tu.assembly()
    data = {
        "units": "mm",
        "frame": "vehicle frame: X forward, Y left, Z up; origin = first road wheel axis, "
                 "centre line, ground (tools/tank_common/vehicle_frame.yaml)",
        "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
        "joints": joints(),
        "instances": [{"name": n, "part": p, "material": mats[p], "group": g,
                       "matrix": m.round(4).tolist()} for n, p, m, g in inst],
    }
    (out / "assembly_turret.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
    home = {n: m for n, _, m, _ in inst}
    poses = {k: {"traverse_deg": s.traverse, "elevation_deg": s.elevation, "recoil_mm": s.recoil,
                 "hand_deg": s.hand,
                 "matrices": {n: m.round(4).tolist() for n, _, m, _ in tu.assembly(s)
                              if np.abs(m - home[n]).max() > 1e-6}}
             for k, s in STATES.items() if k != "home"}
    (out / "poses.json").write_text(json.dumps(poses), encoding="utf-8")

    counts, hits = interference() if check else ({}, [])
    for h in hits[:8]:
        print("overlap", h[0], h[1], h[2], round(h[3]), flush=True)
    write_report(out / "report.md", masses, inst, mats, counts, hits)
    if render:
        previews(prev, tris, mats)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    main(Path(args[0]) if args else Path("out"), check="--no-check" not in sys.argv,
         render="--no-render" not in sys.argv)
