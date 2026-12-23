"""Build what Tiger 131 carried on the outside in April 1943: stowage bin, Feifel air cleaners,
smoke launchers, cables, spare track links, tools and brackets. Checks and previews.

usage: python build_fittings.py [output_dir] [--no-check] [--no-render]
Run build.py and build_hull.py first (track link, hull); the check also takes in the other
assemblies when they are already in the same output_dir. The turret is tried at several angles.

Writes into output_dir/fittings:
  parts/<part>.step / .glb    one file per part, already in the vehicle frame (the shackle is not)
  assembly_fittings.json      every instance with its 4x4 transform (mm, vehicle frame) and whether it turns with the turret
  previews/*.png
  report.md                   masses, dimensions, overlaps and the provenance of every parameter
"""
from __future__ import annotations

import json
import multiprocessing as mp
import sys
import time
from itertools import combinations
from pathlib import Path

import numpy as np
from build123d import export_brep, export_step, import_brep, import_step

import build_hull as bh
from glb import export_gltf
from tiger_cad import fittings as fi
from tiger_cad import hull as hu

SHARED = {"track_link": "running/track_link"}            # parts of another assembly
FINE = {"steel": 0.3, "wood": 0.3, "rope": 0.6, "bare": 0.3, "rubber": 0.3, "tool": 0.3}
RGB = {"stowage": (0.70, 0.60, 0.38), "air": (0.45, 0.58, 0.66), "smoke": (0.62, 0.36, 0.28), "tool": (0.42, 0.44, 0.46),
       "bracket": (0.56, 0.62, 0.40), "cable": (0.30, 0.30, 0.32), "antenna": (0.25, 0.25, 0.25), "track": (0.36, 0.33, 0.30)}


def make(job):
    name, parts_dir, cache = job
    shape = fi.build_parts()[name][0]()
    material = fi.build_parts()[name][2]
    assert shape.is_valid and shape.volume > 0 and all(s.volume > 0 for s in shape.solids()), name
    export_brep(shape, f"{cache}/{name}.brep")
    export_step(shape, f"{parts_dir}/{name}.step")
    export_gltf(shape, f"{parts_dir}/{name}.glb", binary=True, linear_deflection=FINE[material], angular_deflection=0.3)
    box = shape.bounding_box()
    return name, shape.area * fi.SHEET[name] if name in fi.SHEET else shape.volume, [list(box.min), list(box.max)]


# ------------------------------------------------------------------ checks --

def _start(paths):
    bh._SHAPES.update({"paths": paths})
    bh._get = _get


def _get(key):
    if key not in bh._SHAPES:
        bh._SHAPES[key] = import_brep(bh._SHAPES["paths"][key])
    return bh._SHAPES[key]


def _measure(job):
    key, brep, step = job
    if step and (not Path(brep).exists() or Path(brep).stat().st_mtime < Path(step).stat().st_mtime):
        export_brep(import_step(step), brep)
    return key, bh._corners(import_brep(brep).bounding_box(optimal=False))


def checks(out_dir: Path, cache: Path):
    """The fittings with each other and with the rest of the vehicle, the turret at every angle of
    build_hull.TURRET_ANGLES. Joints inside the other assemblies are checked by their own scripts."""
    theirs, steps, missing = bh.others(out_dir)
    hull = [(i["name"], f"hull/{i['part']}", np.array(i["matrix"], float), "hull")
            for i in json.loads((out_dir / "hull" / "assembly_hull.json").read_text(encoding="utf-8"))["instances"]]
    steps |= {p: out_dir / "hull" / "parts" / f"{p[5:]}.step" for _, p, _, _ in hull}
    keep = cache / "others"
    keep.mkdir(exist_ok=True)
    mine = [(n, SHARED.get(p, f"fittings/{p}"), m, "fittings") for n, p, m in fi.assembly()]
    paths = {f"fittings/{p}": str(cache / f"{p}.brep") for p in fi.build_parts()}
    jobs = [(k, v, "") for k, v in paths.items()]
    paths |= {k: str(keep / (k.replace("/", "__") + ".brep")) for k in steps}
    jobs += [(k, paths[k], str(steps[k])) for k in steps]
    spawn = mp.get_context("spawn")
    with spawn.Pool(min(4, mp.cpu_count())) as pool:
        corners = dict(pool.imap_unordered(_measure, jobs, 4))

    top = [i for i in mine if i[0].startswith(fi.ON_TURRET)]
    low = [i for i in mine if not i[0].startswith(fi.ON_TURRET)]
    turret = [t for t in theirs if t[3] == "turret" and not t[0].startswith(bh.HULL_SIDE)]
    fixed = hull + [t for t in theirs if t not in turret]
    box = lambda i: bh._world_box(corners[i[1]], i[2])  # noqa: E731
    near = lambda p, q: (p[0] < q[1]).all() and (q[0] < p[1]).all()  # noqa: E731
    pairs = []

    def cross(label, a, b):
        bb = [(j, box(j)) for j in b]
        for i in a:
            bi = box(i)
            pairs.extend((label(j) if callable(label) else label, i, j) for j, bj in bb if near(bi, bj))

    for group in (top, low):
        pairs += [("fittings", i, j) for i, j in combinations(group, 2) if near(box(i), box(j))]
    cross(lambda j: j[3], low, fixed)
    cross("turret, its own fittings", top, turret)
    turn = lambda items, deg: [(n, p, bh.turret_turn(deg) @ m, g) for n, p, m, g in items]  # noqa: E731
    for deg in bh.TURRET_ANGLES:
        cross(f"turret at {deg} deg", turn(top, deg), fixed + low)
        cross(f"turret at {deg} deg", low, turn(turret, deg))
    with spawn.Pool(min(4, mp.cpu_count()), _start, (paths,)) as pool:
        res = pool.map(bh._overlap, pairs, chunksize=8)
    counts: dict = {}
    for r in res:
        counts[r[0]] = counts.get(r[0], 0) + 1
    worst: dict = {}
    for r in res:
        if r[3] > bh.TOUCH and r[3] > worst.get(r[1:3], (0, 0, 0, 0))[3]:
            worst[r[1:3]] = r
    return counts, sorted(worst.values(), key=lambda r: -r[3]), missing


def figures(mass, boxes) -> list[tuple[str, float, str, str]]:
    feifel = boxes["feifel_L"]
    return [
        ("length of one tow cable", fi.cable_length() / 1000, "m", "8.2 (B:RM5001-cable-size)"),
        ("mass of one tow cable", mass["tow_cable_L"], "kg", "-"),
        ("length of the track cable", fi.smooth([(x, 0, z) for x, _, z in fi.TC.path]).length / 1000, "m", "about 15 (B:AH-side-cable)"),
        ("jack", mass["jack"], "kg", "-"),
        ("stowage bin with lids", mass["bin_body"] + mass["bin_lid_L"] + mass["bin_lid_R"], "kg", "-"),
        ("rear end of the stowage bin from the turret axis", fi.BI.outer_radius, "mm", "-"),
        ("top of the air cleaners above the deck", feifel[1][2] - hu.O.deck_z, "mm", "-"),
        ("rear end of the vehicle with air cleaners", feifel[0][0], "mm", "-"),
    ]


def write_report(path, mass, boxes, counts, hits, missing) -> None:
    parts = fi.build_parts()
    lines = ["# Fittings of Tiger 131, April 1943: build report", "", "## Figures", "", "| quantity | model | unit | source value |", "|---|---|---|---|"]
    lines += [f"| {a} | {b:.2f} | {c} | {d} |" for a, b, c, d in figures(mass, boxes)]
    lines += ["", "## Overlaps", ""]
    if counts:
        lines += [f"- {k}: {v} neighbouring pairs tested" for k, v in sorted(counts.items())]
        lines += [f"- not built, so not tested: {', '.join(missing)}"] if missing else []
        lines += [f"- overlaps above {bh.TOUCH:.0f} mm3: {len(hits)}", ""]
        if hits:
            lines += ["| with | part | other part | overlap mm3 | X, Y, Z range |", "|---|---|---|---|---|"]
            lines += [f"| {k} | {a} | {b} | {v:.0f} | {w} |" for k, a, b, v, w in hits]
    else:
        lines.append("- not run (--no-check)")
    lines += ["", "## Part masses", "", "Closed cases of thin sheet are drawn as solid bodies; the mass given is that of the sheet "
              "(fittings.SHEET): " + ", ".join(fi.SHEET) + ".", "", "| part | group | material | kg |", "|---|---|---|---|"]
    lines += [f"| {k} | {parts[k][1]} | {parts[k][2]} | {v:.2f} |" for k, v in mass.items()]
    lines += ["", "## Parameters: fittings.yaml", "", "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
    for gname, group in fi.P.items():
        lines += [f"| {gname} | {key} | {p.value} | {p.unit} | {p.status} | {p.source} |" for key, p in group.items()]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---------------------------------------------------------------- previews --

def previews(out_dir: Path, cache: Path, prev: Path) -> None:
    from tiger_cad.preview import Scene
    parts = fi.build_parts()
    mine = [(p, m, RGB[parts[p][1]] if p in parts else RGB["track"], 1.0) for _, p, m in fi.assembly()]
    hull = json.loads((out_dir / "hull" / "assembly_hull.json").read_text(encoding="utf-8"))["instances"]
    near = [(f"hull/{i['part']}", np.array(i["matrix"], float), (0.80, 0.80, 0.78), 1.0) for i in hull if i["group"] in ("armour", "fitting", "deck", "fender", "exhaust")]
    theirs, steps, _ = bh.others(out_dir)
    near += [(k, m, (0.74, 0.76, 0.78), 1.0) for n, k, m, g in theirs if g == "turret" and "seat" not in n]
    steps |= {i[0]: out_dir / "hull" / "parts" / f"{i[0][5:]}.step" for i in near if i[0].startswith("hull/")}
    shapes = {p: import_brep(str(cache / f"{p}.brep")) for p in parts}
    shapes["track_link"] = import_step(str(steps["running/track_link"]))
    shapes |= {k: import_step(str(steps[k])) for k in {i[0] for i in near}}
    sc = Scene(shapes, 0.8)
    size = (1700, 1000)
    everything = mine + near
    sc.render(everything, prev / "front.png", view=(1, 0.6, 0.45), size=size)
    sc.render(everything, prev / "rear.png", view=(-1, 0.6, 0.55), size=size)
    sc.render(everything, prev / "rear_right.png", view=(-1, -0.7, 0.35), size=size)
    sc.render(everything, prev / "top.png", view=(0, 0, 1), up=(1, 0, 0), size=size)
    sc.render(everything, prev / "left.png", view=(0, 1, 0), size=size)
    sc.render(mine, prev / "fittings.png", view=(-1, 0.7, 0.6), size=size)


# -------------------------------------------------------------------- main --

def main(out_dir: Path, check: bool, render: bool) -> None:
    out, t0 = out_dir / "fittings", time.time()
    parts_dir, prev, cache = out / "parts", out / "previews", out / "cache"
    for d in (parts_dir, prev, cache):
        d.mkdir(parents=True, exist_ok=True)
    parts = fi.build_parts()
    with mp.get_context("spawn").Pool(min(4, mp.cpu_count())) as pool:
        made = {n: (v, b) for n, v, b in pool.imap_unordered(make, [(n, str(parts_dir), str(cache)) for n in parts], 1)}
    mass = {n: made[n][0] * 1e-9 * fi.density(parts[n][2]) for n in parts}
    boxes = {n: made[n][1] for n in parts}
    print(f"{len(parts)} parts, {time.time() - t0:.0f} s", flush=True)
    data = {"units": "mm", "frame": "vehicle frame: X forward, Y left, Z up; origin = first road wheel axis, centre line, ground, turret at 12 o'clock",
            "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
            "instances": [{"name": n, "part": p, "group": parts[p][1] if p in parts else "track", "material": parts[p][2] if p in parts else "track",
                           "turret": n.startswith(fi.ON_TURRET), "matrix": np.round(m, 5).tolist()} for n, p, m in fi.assembly()]}
    (out / "assembly_fittings.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
    counts, hits, missing = checks(out_dir, cache) if check else ({}, [], [])
    for h in hits:
        print("overlap", h[0], h[1], h[2], round(h[3]), h[4], flush=True)
    write_report(out / "report.md", mass, boxes, counts, hits, missing)
    print(f"{sum(counts.values())} pairs, {len(hits)} overlaps, {time.time() - t0:.0f} s", flush=True)
    if render:
        previews(out_dir, cache, prev)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    main(Path(args[0]) if args else Path("out"), check="--no-check" not in sys.argv, render="--no-render" not in sys.argv)
