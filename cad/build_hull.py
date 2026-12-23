"""Build the hull of Tiger 131: parts, assembly, fit against the other CAD, previews.

usage: python build_hull.py [output_dir] [--no-check] [--no-render]

Writes into output_dir/hull:
  parts/<part>.step / .glb   every part once (hull parts already lie in the vehicle frame)
  assembly_hull.json         every instance with its 4x4 transform (mm, vehicle frame),
                             the openings and the placement of the other assemblies
  previews/*.png
  cache/                     parts of the other assemblies as brep files
  report.md                  masses, dimension checks, interference and the
                             provenance of every parameter

The fit check also takes in the running gear, drivetrain, turret, engine, engine
auxiliaries and the fan drives and fuel pipes when build.py, build_drivetrain.py,
build_turret.py, build_engine_body.py, build_engine_aux.py and build_engine_bay.py
have already written into the same output_dir. The turret is tried at several angles.
"""
from __future__ import annotations

import json
import multiprocessing as mp
import sys
import tempfile
from itertools import combinations
from pathlib import Path

import numpy as np
from build123d import Box, Pos, export_brep, export_step, import_brep, import_step

from build import place, transformed, triangles
from glb import export_gltf
from raster import render_solid
from tiger_cad import hull as hu
from tiger_cad import layout as lo

P = hu.P
TOUCH = 25.0                       # mm3 that count as contact only
TURRET_ANGLES = (0, 45, 90, 135, 180, 225, 270, 315)
COLORS = {"armour": (0.66, 0.60, 0.42), "fitting": (0.56, 0.50, 0.34), "deck": (0.60, 0.56, 0.44),
          "inner": (0.72, 0.62, 0.52), "floor": (0.50, 0.52, 0.52), "cooling": (0.45, 0.58, 0.66),
          "fuel": (0.62, 0.36, 0.28), "exhaust": (0.40, 0.36, 0.34), "fender": (0.52, 0.52, 0.38),
          "running": (0.40, 0.40, 0.40), "drivetrain": (0.50, 0.56, 0.62), "turret": (0.70, 0.64, 0.46),
          "engine": (0.36, 0.48, 0.42), "auxiliaries": (0.62, 0.50, 0.30),
          "engine bay": (0.70, 0.40, 0.25), "propshaft": (0.55, 0.60, 0.72)}
HULL_SIDE = ("hull_seat", "toothed_ring", "hull_bolt")      # turret parts that stay with the hull

_SHAPES: dict = {}


def placements() -> dict[str, np.ndarray]:
    """Frames of the other assemblies in the vehicle frame."""
    shift = np.eye(4)
    shift[1, 3] = -lo.vehicle_centre_y()
    engine = np.diag([-1.0, -1.0, 1.0, 1.0])               # its X runs to the rear
    engine[:3, 3] = (P["engine_bay"].engine_x, 0, P["engine_bay"].crank_z)
    return {"running": shift, "drivetrain": shift, "turret": np.eye(4), "engine": engine,
            "auxiliaries": engine, "engine bay": np.eye(4), "propshaft": np.eye(4)}


def turret_turn(deg: float) -> np.ndarray:
    a, x = np.radians(deg), hu.turret_axis_x()
    m = np.eye(4)
    m[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    m[0, 3] = x - np.cos(a) * x
    m[1, 3] = -np.sin(a) * x
    return m


def others(out_dir: Path):
    """[(name, part key, matrix, group)] of the assemblies found in out_dir, and their part files."""
    files = {"running": ["assembly_left.json", "assembly_right.json"],
             "drivetrain": ["drivetrain/assembly_drivetrain.json"], "turret": ["turret/assembly_turret.json"],
             "engine": ["engine_body/assembly_engine_body.json"],
             "auxiliaries": ["engine_aux/assembly_engine_aux.json"],
             "engine bay": ["engine_bay/assembly_engine_bay.json"],
             "propshaft": ["propshaft/assembly_propshaft.json"]}
    inst, paths, missing = [], {}, []
    where = placements()
    for group, names in files.items():
        if not all((out_dir / n).exists() for n in names):
            missing.append(group)
            continue
        for n in names:
            f = out_dir / n
            for i in json.loads(f.read_text(encoding="utf-8"))["instances"]:
                step = f.parent / "parts" / f"{i['part']}.step"
                if not step.exists():
                    continue                              # sprockets repeated in the drivetrain list
                key = f"{group}/{i['part']}"
                paths[key] = step
                inst.append((i["name"], key, where[group] @ np.array(i["matrix"], float).reshape(4, 4), group))
    return inst, paths, missing


def _convert(job) -> None:
    step, brep = job
    export_brep(import_step(step), brep)


def read_others(paths: dict[str, Path], cache: Path) -> None:
    """Parts of the other assemblies; kept as brep files, which load much faster than STEP."""
    cache.mkdir(exist_ok=True)
    brep = {k: cache / (k.replace("/", "__") + ".brep") for k in paths}
    todo = [(str(paths[k]), str(b)) for k, b in brep.items()
            if not b.exists() or b.stat().st_mtime < paths[k].stat().st_mtime]
    if todo:
        with mp.get_context("spawn").Pool(min(4, mp.cpu_count())) as pool:
            pool.map(_convert, todo, chunksize=2)
    for k, b in brep.items():
        _SHAPES[k] = import_brep(str(b))


# ---- interference -------------------------------------------------------

def _corners(box) -> np.ndarray:
    lo_, hi = np.array([*box.min]), np.array([*box.max])
    return np.array([[x, y, z, 1.0] for x in (lo_[0], hi[0]) for y in (lo_[1], hi[1]) for z in (lo_[2], hi[2])])


def _world_box(corners: np.ndarray, m: np.ndarray):
    p = corners @ m[:3].T
    return p.min(0), p.max(0)


def _pairs(mine, theirs):
    """Neighbouring pairs: hull with hull, hull with everything else, and the
    engine auxiliaries with running gear and drivetrain."""
    corners = {k: _corners(s.bounding_box(optimal=False)) for k, s in _SHAPES.items()}
    box = lambda i: _world_box(corners[i[1]], i[2])  # noqa: E731
    a = [(i, box(i)) for i in mine]
    near = lambda p, q: (p[0] < q[1]).all() and (q[0] < p[1]).all()  # noqa: E731
    out = [("hull", i, j) for (i, bi), (j, bj) in combinations(a, 2) if near(bi, bj)]
    turns = {deg: turret_turn(deg) for deg in TURRET_ANGLES}
    for t in theirs:
        turning = t[3] == "turret" and not t[0].startswith(HULL_SIDE)
        for deg in TURRET_ANGLES if turning else (0,):
            m = turns[deg] @ t[2] if turning else t[2]
            bt = _world_box(corners[t[1]], m)
            label = f"turret {deg} deg" if turning else t[3]
            out += [(label, i, (t[0], t[1], m, t[3])) for i, bi in a if near(bi, bt)]
    boxes = [(t, box(t)) for t in theirs if t[3] in ("auxiliaries", "running", "drivetrain")]
    out += [(f"auxiliaries - {q[3]}", p, q) for p, bp in boxes if p[3] == "auxiliaries"
            for q, bq in boxes if q[3] != "auxiliaries" and near(bp, bq)]
    return out


def _load(folder: str) -> None:
    _SHAPES["folder"] = Path(folder)


def _get(key: str):
    if key not in _SHAPES:
        _SHAPES[key] = import_brep(str(_SHAPES["folder"] / (key.replace("/", "__") + ".brep")))
    return _SHAPES[key]


def _overlap(job):
    label, (a, pa, ma, _), (b, pb, mb, _) = job
    common = place(_get(pa), ma) & place(_get(pb), mb)
    vol = 0.0 if common is None else common.volume if hasattr(common, "volume") else sum(c.volume for c in common)
    where = None
    if vol > TOUCH:
        parts = [common] if hasattr(common, "bounding_box") else list(common)
        boxes = [p.bounding_box() for p in parts]
        where = [[round(min(b.min.X for b in boxes)), round(max(b.max.X for b in boxes))],
                 [round(min(b.min.Y for b in boxes)), round(max(b.max.Y for b in boxes))],
                 [round(min(b.min.Z for b in boxes)), round(max(b.max.Z for b in boxes))]]
    return label, a, b, vol, where


def interference(mine, theirs):
    jobs = _pairs(mine, theirs)
    # fresh processes read the parts from files: OCC's threads do not survive a fork
    with tempfile.TemporaryDirectory() as tmp:
        for name, shape in _SHAPES.items():
            export_brep(shape, str(Path(tmp) / (name.replace("/", "__") + ".brep")))
        with mp.get_context("spawn").Pool(min(4, mp.cpu_count()), _load, (tmp,)) as pool:
            res = pool.map(_overlap, jobs, chunksize=4)
    counts = {"hull": 0, **{t[3]: 0 for t in theirs}}          # 0: no bounding boxes touch
    for r in res:
        counts[r[0]] = counts.get(r[0], 0) + 1
    return counts, sorted((r for r in res if r[3] > TOUCH), key=lambda r: -r[3])


# ---- report -------------------------------------------------------------

def dimension_checks(masses, inst):
    o, co, fu = P["outline"], P["cooling"], P["fuel"]
    boxes = [_world_box(_corners(_SHAPES[p].bounding_box()), m) for _, p, m, _ in inst]
    x0, x1 = min(b[0][0] for b in boxes), max(b[1][0] for b in boxes)
    width = max(b[1][1] for b in boxes) - min(b[0][1] for b in boxes)
    track_front = lo.L["sprocket"].x + 466            # outer face of the track on the sprocket
    top = hu._radiator_base() + co.radiator_height
    tank = _SHAPES["upper_tank_L"].volume / 1e6
    cap = _world_box(_corners(_SHAPES["ventilator"].bounding_box()), np.eye(4))[1][0]
    z = o.deck_z + P["roof"].ventilator_gap
    inner = hu.FRONT.x(z) - o.front_deck_width + (z - o.deck_z) * (o.front_deck_width - o.front_top_width) \
        / (o.front_top_z - o.deck_z)
    hatch = np.hypot(P["roof"].hatch_x - hu.turret_axis_x(), P["roof"].hatch_y) - P["roof"].hatch_diameter / 2
    return [
        ("length without gun, track front to exhaust covers", track_front - x0, "mm",
         "6170 (D 656/21), 6316 (Hamby)"),
        ("front end of the hull (mudguard)", x1, "mm", "-"),
        ("width over the side skirts", width, "mm", "3705 (Spielberger, B:Side-skirts)"),
        ("sponson floor, upper face, at the firewall", hu.sponson_top(P["firewall"].x_front), "mm",
         "1175 (B:RecessDiag1)"),
        ("radiator top below the cover plate", co.cover_z - top, "mm", "> 0"),
        ("upper fuel tank, outer volume", tank, "L", f"{fu.upper_volume} (D 656/21, contents)"),
        ("lower fuel tank, outer volume", _SHAPES["lower_tank_L"].volume / 1e6, "L", f"{fu.lower_volume}"),
        ("gap between ventilator cap and front plate", inner - cap, "mm", "'almost up against' (B:Front-ventilator)"),
        ("crew hatch edge outside the turret wall (R1160)", hatch - 1160, "mm", "> 0 (B:Hull-crew-hatches)"),
        ("glacis angle to the horizontal", float(np.degrees(np.arctan2(o.glacis_z - o.nose_z, o.nose_x - o.glacis_x))),
         "deg", "10 (B:Hull-dims-4)"),
        ("upper nose angle to the vertical", float(np.degrees(np.arctan2(o.nose_x - o.chin_x, o.nose_z - o.chin_z))),
         "deg", "25 (B:Hull-dims-4)"),
        ("muffler mass", masses["muffler"], "kg", "32 (B:Mufflers)"),
    ]


def write_report(path, masses, inst, groups, counts, hits, missing):
    totals: dict[str, float] = {}
    for _, part, _, _ in inst:
        totals[groups[part]] = totals.get(groups[part], 0.0) + masses[part]
    lines = ["# Hull build report", "", "## Dimension checks", "", "| quantity | model | unit | source value |",
             "|---|---|---|---|"]
    lines += [f"| {a} | {b:.1f} | {c} | {d} |" for a, b, c, d in dimension_checks(masses, inst)]
    lines += ["", "## Masses by group (modelled parts only, fuel tanks counted full)", "", "| group | kg |", "|---|---|"]
    lines += [f"| {k} | {v:.0f} |" for k, v in totals.items()] + [f"| total | {sum(totals.values()):.0f} |"]
    lines += ["", "Not modelled: plate interlocks and welds, idler arms, stowage and ammunition racks, crew seats, "
              "batteries, tools and tow ropes, Feifel air filters, electrics.", "", "## Interference", ""]
    if counts:
        lines += [f"- {k}: {v} neighbouring pairs tested" for k, v in counts.items()]
        if missing:
            lines.append(f"- not built, so not tested: {', '.join(missing)}")
        lines += [f"- overlaps above {TOUCH:.0f} mm3: {len(hits)}", "",
                  "| with | hull part | other part | overlap mm3 | X, Y, Z range |", "|---|---|---|---|---|"]
        lines += [f"| {k} | {a} | {b} | {v:.0f} | {w} |" for k, a, b, v, w in hits]
    else:
        lines.append("- not run (--no-check)")
    lines += ["", "## Part masses", "", "| part | group | material | kg |", "|---|---|---|---|"]
    lines += [f"| {k} | {groups[k]} | {hu.material(k)} | {v:.1f} |" for k, v in masses.items()]
    lines += ["", "## Parameters: hull.yaml", "", "| group | name | value | unit | status | source |",
              "|---|---|---|---|---|---|"]
    for gname, group in P.items():
        for key, prm in group.items():
            lines.append(f"| {gname} | {key} | {prm.value} | {prm.unit} | {prm.status} | {prm.source} |")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---- previews -----------------------------------------------------------

def previews(out: Path, mine, theirs, groups):
    tris: dict = {}

    def tri(part):
        if part not in tris:
            tris[part] = triangles(_SHAPES[part], tol=1.0)
        return tris[part]

    def view(name, title, items, keep=None, **kw):
        """keep: (min corner, max corner) of the box that stays, cut faces closed."""
        sets = []
        for _, part, m, group in items:
            color = COLORS[groups.get(part, group)]
            if keep is not None:
                lo_, hi = (np.asarray(c, float) for c in keep)
                a, b = _world_box(_corners(_SHAPES[part].bounding_box()), m)
                if (b < lo_).any() or (a > hi).any():
                    continue
                if (a < lo_).any() or (b > hi).any():
                    piece = place(_SHAPES[part], m) & (Pos(*((lo_ + hi) / 2)) * Box(*(hi - lo_)))
                    if not piece or not piece.solids():
                        continue
                    sets.append((triangles(piece, tol=1.0), color))
                    continue
            sets.append((transformed(tri(part), m), color))
        render_solid(sets, out / f"{name}.png", title, **kw)

    skin = {"roof", "engine_hatch", "rear_cover", "air_cap", "snorkel_cap", "intake_cap", "ventilator"}
    skin |= {n + s for n in ("crew_hatch", "inlet_grille", "outlet_grille", "radiator_cover", "filler_cap")
             for s in ("_L", "_R")}
    view("hull_34", "Tiger 131 hull", mine, elev=24, azim=35)
    view("hull_rear", "Tiger 131 hull, from the rear left", mine, elev=30, azim=145)
    view("hull_top", "from above", mine, elev=90, azim=-90)
    view("hull_side", "left side", mine, elev=0, azim=90)
    view("hull_open", "roof and deck removed", [i for i in mine if i[1] not in skin], elev=42, azim=125)
    view("section_centre", "section on the centre line, seen from the left", mine,
         keep=((-9000, -3000, 0), (9000, 0, 5000)), elev=0, azim=90)
    view("section_radiator", "section through the left radiator compartment", mine,
         keep=((-5100, -200, 400), (-2700, P["cooling"].centre_y - 90, 2100)), elev=0, azim=90)
    if theirs:
        whole = mine + theirs
        view("tank_34", "hull with running gear, drivetrain, turret and engine", whole, elev=18, azim=38)
        view("tank_rear", "from the rear left", whole, elev=24, azim=140)
        view("tank_section", "section on the centre line, seen from the left", whole,
             keep=((-9000, -3000, -50), (9000, 0, 5000)), elev=0, azim=90)
        view("engine_bay", "engine and auxiliaries in the hull, roof and turret removed",
             [i for i in whole if i[1] not in skin and i[3] not in ("turret", "running", "drivetrain")],
             elev=55, azim=125)
        view("tank_open", "roof, deck and turret removed",
             [i for i in whole if i[1] not in skin and i[3] != "turret"], elev=48, azim=125)


def main(out_dir: Path, check: bool, render: bool) -> None:
    out = out_dir / "hull"
    parts_dir, prev = out / "parts", out / "previews"
    parts_dir.mkdir(parents=True, exist_ok=True)
    prev.mkdir(parents=True, exist_ok=True)
    masses, groups = {}, {}
    for name, (make, group) in hu.build_parts().items():
        shape = make()
        assert shape.is_valid, name
        _SHAPES[name], groups[name] = shape, group
        masses[name] = shape.volume * 1e-9 * hu.density(hu.material(name))
        export_step(shape, str(parts_dir / f"{name}.step"))
        export_gltf(shape, str(parts_dir / f"{name}.glb"), binary=True, linear_deflection=0.3,
                    angular_deflection=0.25)
    print(f"{len(masses)} parts", flush=True)
    mine = [(n, p, m, groups[p]) for n, p, m in hu.assembly()]
    where = {k: m.round(4).tolist() for k, m in placements().items()}
    data = {"units": "mm",
            "frame": "vehicle frame: X forward, Y left, Z up; origin = first road wheel axis, centre line, "
                     "ground (tools/tank_common/vehicle_frame.yaml)",
            "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
            "openings": hu.openings(), "placement_of_other_assemblies": where,
            "instances": [{"name": n, "part": p, "material": hu.material(p), "group": g, "matrix": m.round(4).tolist()}
                          for n, p, m, g in mine]}
    (out / "assembly_hull.json").write_text(json.dumps(data, indent=1), encoding="utf-8")

    theirs, paths, missing = others(out_dir) if check or render else ([], {}, [])
    read_others(paths, out / "cache")
    print(f"{len(theirs)} instances of other assemblies, missing: {missing}", flush=True)
    counts, hits = interference(mine, theirs) if check else ({}, [])
    for h in hits:
        print("overlap", h[0], h[1], h[2], round(h[3]), h[4], flush=True)
    write_report(out / "report.md", masses, mine, groups, counts, hits, missing)
    if render:
        previews(prev, mine, theirs, groups)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    main(Path(args[0]) if args else Path("out"), check="--no-check" not in sys.argv,
         render="--no-render" not in sys.argv)
