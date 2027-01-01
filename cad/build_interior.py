"""Build what is inside Tiger 131: gunner's sight, coaxial machine gun, seats, spring balancer,
ammunition racks with 92 rounds, batteries and wiring, and the crank arms of the idlers. Checks and previews.

usage: python build_interior.py [output_dir] [--no-check] [--no-render] [--only=part,part]
Run build.py, build_turret.py, build_hull.py and build_propshaft.py first; the check also takes in the
other assemblies when they are already in the same output_dir. It tries the gun at its limits and level,
run out and in full recoil, and the turret at several angles. --only checks pairs with these parts only.

Writes into output_dir/interior:
  parts/<part>.step / .glb    one file per part, in the frame named in tiger_cad/interior.py
  assembly_interior.json      every instance with its 4x4 transform (mm, vehicle frame, gun level) and what it moves with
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
from build123d import export_brep, export_step, import_brep

import build_hull as bh
from build_fittings import _measure, _start
from glb import export_gltf
from tiger_cad import hull as hu
from tiger_cad import interior as it
from tiger_cad import turret as tu

ELEVATIONS = (0.0, tu.EL.min, tu.EL.max)
FINE = {"wood": 0.3, "rubber": 0.4, "case": 0.25}
RGB = {"black": (0.16, 0.16, 0.17), "gun": (0.22, 0.23, 0.25), "ivory": (0.86, 0.82, 0.68), "grey": (0.36, 0.40, 0.43), "leather": (0.13, 0.11, 0.10), "canvas": (0.45, 0.42, 0.30),
       "steel": (0.62, 0.63, 0.65), "rubber": (0.10, 0.10, 0.10), "wood": (0.55, 0.40, 0.25), "case": (0.72, 0.56, 0.28), "shot_ap": (0.12, 0.12, 0.12), "shot_he": (0.50, 0.46, 0.24),
       "steel_painted": (0.55, 0.30, 0.22), "battery": (0.14, 0.14, 0.15), "outside": (0.70, 0.60, 0.38), "glass": (0.55, 0.75, 0.75)}


def make(job):
    name, parts_dir, cache = job
    build, _, material = it.build_parts()[name]
    shape = build()
    assert shape.is_valid and shape.volume > 0 and all(s.volume > 0 for s in shape.solids()), name
    export_brep(shape, f"{cache}/{name}.brep")
    export_step(shape, f"{parts_dir}/{name}.step")
    export_gltf(shape, f"{parts_dir}/{name}.glb", binary=True, linear_deflection=FINE.get(material, 0.3), angular_deflection=0.3)
    box = shape.bounding_box(optimal=False)
    return name, shape.volume, [list(box.min), list(box.max)]


# ------------------------------------------------------------------ checks --

def checks(out_dir: Path, cache: Path, only: set[str]):
    """The parts with each other and with the rest of the vehicle. Joints inside the other assemblies
    are checked by their own scripts."""
    theirs, steps, missing = bh.others(out_dir)
    hull = [(i["name"], f"hull/{i['part']}", np.array(i["matrix"], float), "hull")
            for i in json.loads((out_dir / "hull" / "assembly_hull.json").read_text(encoding="utf-8"))["instances"]]
    steps |= {p: out_dir / "hull" / "parts" / f"{p[5:]}.step" for _, p, _, _ in hull}
    keep = cache / "others"
    keep.mkdir(exist_ok=True)
    paths = {f"interior/{p}": str(cache / f"{p}.brep") for p in it.build_parts()}
    jobs = [(k, v, "") for k, v in paths.items()]
    paths |= {k: str(keep / (k.replace("/", "__") + ".brep")) for k in steps}
    jobs += [(k, paths[k], str(steps[k])) for k in steps]
    spawn = mp.get_context("spawn")
    with spawn.Pool(min(4, mp.cpu_count())) as pool:
        corners = dict(pool.imap_unordered(_measure, jobs, 4))

    box = lambda i: bh._world_box(corners[i[1]], i[2])  # noqa: E731
    near = lambda p, q: (p[0] < q[1]).all() and (q[0] < p[1]).all()  # noqa: E731
    wanted = lambda i, j: not only or bool({i[1][9:], j[1][9:]} & only)  # noqa: E731
    pairs = []

    def within(label, a):
        b = [(i, box(i)) for i in a]
        pairs.extend((label, i, j) for (i, bi), (j, bj) in combinations(b, 2) if near(bi, bj) and wanted(i, j))

    def cross(label, a, b):
        bb = [(j, box(j)) for j in b]
        for i in a:
            bi = box(i)
            pairs.extend((label, i, j) for j, bj in bb if near(bi, bj) and wanted(i, j))

    def mine(elevation, *moves):
        return [(n, f"interior/{p}", m, g) for n, p, m, g in it.assembly(elevation) if g in moves]

    def turret(elevation=0.0, recoil=0.0, groups=("turret", "elevating", "recoiling")):
        place = bh.placements()["turret"]
        return [(n, f"turret/{p}", place @ m, g) for n, p, m, g in tu.assembly(tu.State(elevation=elevation, recoil=recoil)) if g in groups]

    low = mine(0.0, "hull", "idler")
    fixed = hull + [t for t in theirs if t[3] != "turret"]
    ring = turret(groups=("hull",))
    within("inside the hull", low)
    cross("hull and drive", low, fixed + ring)
    still = mine(0.0, "turret")
    within("inside the turret", still)
    cross("turret", still, turret(groups=("turret",)))
    for e in ELEVATIONS:
        gun, k = mine(e, "elevating", "linked"), f"gun at {e:+.0f} deg"
        within(k, gun)
        cross(k, gun, still + turret(e))
        cross(k, still, turret(e, groups=("elevating",)))
        cross(f"{k}, recoil", gun + still, turret(e, tu.GU.recoil_max, ("recoiling",)))
    turn = lambda items, deg: [(n, p, bh.turret_turn(deg) @ m, g) for n, p, m, g in items]  # noqa: E731
    whole = [t for t in theirs if t[3] == "turret" and not t[0].startswith(bh.HULL_SIDE)]
    reach = still + mine(tu.EL.max, "elevating", "linked") + mine(tu.EL.min, "elevating", "linked")
    for deg in bh.TURRET_ANGLES:
        k = f"turret at {deg} deg"
        cross(k, turn(reach, deg), fixed + low + ring)
        cross(k, low, turn(whole, deg))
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


def figures(mass) -> list[tuple[str, float, str, str]]:
    rounds = [k for _, _, k in it._rounds()]
    crank, idler = it.crank_axis(), it.idler_axis()
    travel = it.spring_length(tu.EL.max) - it.spring_length(tu.EL.min)
    eye = [it.poses(e)["sight_body"] @ (it.SI.eye_u1, it.V_SIGHT, it.SI.eye_w1, 1) for e in ELEVATIONS]
    return [
        ("rounds of the main gun", len(rounds), "", "92 (D 656/22 and the British plan)"),
        ("mass of one round, armour piercing", mass["case"] + mass["shot_ap"], "kg", "about 16"),
        ("eyepieces behind the trunnions, gun level", -it.SI.eye_u1, "mm", "726-756 (D 656/22 Bild 6, 34)"),
        ("eyepieces, gun at -8 deg: moved up", eye[1][2] - eye[0][2], "mm", "-"),
        ("eyepieces, gun at +15 deg: moved up", eye[2][2] - eye[0][2], "mm", "-"),
        ("travel of the spring balancer from -8 to +15 deg", travel, "mm", "-"),
        ("coaxial machine gun with its mount", mass["mg34"] + mass["mg_mount"], "kg", "MG 34 alone about 12"),
        ("batteries", 2 * mass["battery"], "kg", "-"),
        ("axis of the idler crank in the hull: X", crank[0], "mm", "-"),
        ("axis of the idler crank in the hull: Z", crank[1], "mm", "640-670 (photo)"),
        ("axle of the idler: X", idler[0], "mm", "layout.py"),
    ]


def write_report(path, mass, counts, hits, missing) -> None:
    parts = it.build_parts()
    lines = ["# Inside of Tiger 131 and the idler arms: build report", "", "## Figures", "", "| quantity | model | unit | source value |", "|---|---|---|---|"]
    lines += [f"| {a} | {b:.1f} | {c} | {d} |" for a, b, c, d in figures(mass)]
    lines += ["", "## Overlaps", ""]
    if counts:
        lines += [f"- {k}: {v} neighbouring pairs tested" for k, v in counts.items()]
        lines += [f"- not built, so not tested: {', '.join(missing)}"] if missing else []
        lines += [f"- overlaps above {bh.TOUCH:.0f} mm3: {len(hits)}", ""]
        if hits:
            lines += ["| with | part | other part | overlap mm3 | X, Y, Z range |", "|---|---|---|---|---|"]
            lines += [f"| {k} | {a} | {b} | {v:.0f} | {w} |" for k, a, b, v, w in hits]
    else:
        lines.append("- not run (--no-check)")
    lines += ["", "## Part masses", "", "Hollow cases drawn as solid bodies count with a share of their volume (interior.LIGHT).", "", "| part | group | material | kg |", "|---|---|---|---|"]
    lines += [f"| {k} | {parts[k][1]} | {parts[k][2]} | {v:.2f} |" for k, v in mass.items()]
    lines += ["", "## Parameters: interior.yaml", "", "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
    for gname, group in it.P.items():
        lines += [f"| {gname} | {key} | {p.value} | {p.unit} | {p.status} | {p.source} |" for key, p in group.items()]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---------------------------------------------------------------- previews --

def previews(out_dir: Path, cache: Path, prev: Path) -> None:
    from build123d import import_step

    from tiger_cad.preview import Scene
    parts = it.build_parts()
    mine = [(p, m, RGB[parts[p][2]], 1.0, g) for _, p, m, g in it.assembly()]
    grey = lambda k: (0.80, 0.80, 0.78) if k.startswith("hull/") else (0.70, 0.73, 0.76)  # noqa: E731
    theirs, steps, _ = bh.others(out_dir)
    hull = json.loads((out_dir / "hull" / "assembly_hull.json").read_text(encoding="utf-8"))["instances"]
    plates = [(f"hull/{i['part']}", np.array(i["matrix"], float), grey("hull/"), 1.0) for i in hull if i["group"] in ("armour", "inner", "floor")]
    steps |= {k[0]: out_dir / "hull" / "parts" / f"{k[0][5:]}.step" for k in plates}
    inner = [(k, m, grey(k), 1.0) for n, k, m, g in theirs if g == "turret"]
    near = [(k, m, grey(k), 1.0) for n, k, m, g in theirs if g in ("propshaft", "drivetrain") or (g == "running" and n.startswith(("torsion", "idler")))]
    shapes = {p: import_brep(str(cache / f"{p}.brep")) for p in parts}
    keep = cache / "others"
    for k in {i[0] for i in plates + inner + near}:
        b = keep / (k.replace("/", "__") + ".brep")
        shapes[k] = import_brep(str(b)) if b.exists() else import_step(str(steps[k]))
    sc = Scene(shapes, 0.8)
    size, up = (1700, 1050), ("turret", "elevating", "linked")
    pick = lambda *g: [i[:4] for i in mine if i[4] in g]  # noqa: E731
    open_turret = [i for i in inner if i[0].split("/")[1] not in ("turret_wall", "roof", "front_plate", "crossbeam", "cupola", "cupola_hatch", "loader_hatch", "escape_hatch", "pistol_plug", "cheek_left",
                                                                 "cheek_right", "hull_seat", "toothed_ring", "sleeve_tube", "gun_tube", "muzzle_brake")]
    sc.render(pick(*up) + open_turret, prev / "turret_left.png", view=(-0.55, 0.9, 0.5), size=size)
    sc.render(pick(*up) + open_turret, prev / "turret_right.png", view=(-0.6, -0.9, 0.5), size=size)
    sc.render(pick(*up), prev / "turret_parts.png", view=(-0.8, 0.7, 0.5), size=size)
    spare = [i for i in mine if i[0].startswith(("block_box", "spare_"))]
    at = np.mean([np.array(i[1])[:3, 3] for i in spare], axis=0)
    wall = [i for i in inner if i[0].split("/")[1] in ("turret_wall", "vision_block", "vision_frame", "vision_clamp")]
    sc.render([i[:4] for i in spare] + wall, prev / "spare_glass.png", size=size, eye=tuple(at + [650, -420, 90]), focus=tuple(at), angle=42)
    sc.render(pick("hull"), prev / "hull_parts.png", view=(-0.8, 0.7, 0.8), size=size)
    lower = [i for i in plates if i[0].split("/")[1] not in ("roof", "upper_side_L", "lower_side_L", "sponson_floor_L")]
    sc.render(pick("hull", "idler") + near + lower, prev / "hull_open.png", view=(-0.35, 0.8, 0.75), size=size)
    sc.render(pick("idler") + [i for i in near if i[0].startswith("running/idler")], prev / "idler_arm.png", view=(0.7, 0.7, 0.35), size=size)
    sc.render(pick(*up, "hull", "idler") + open_turret + near + lower, prev / "all.png", view=(-0.45, 0.8, 0.6), size=size)


# -------------------------------------------------------------------- main --

def main(out_dir: Path, check: bool, render: bool, only: set[str]) -> None:
    out, t0 = out_dir / "interior", time.time()
    parts_dir, prev, cache = out / "parts", out / "previews", out / "cache"
    for d in (parts_dir, prev, cache):
        d.mkdir(parents=True, exist_ok=True)
    parts = it.build_parts()
    with mp.get_context("spawn").Pool(min(4, mp.cpu_count())) as pool:
        made = {n: (v, b) for n, v, b in pool.imap_unordered(make, [(n, str(parts_dir), str(cache)) for n in parts], 1)}
    mass = {n: made[n][0] * 1e-9 * it.density(n, parts[n][2]) for n in parts}
    print(f"{len(parts)} parts, {time.time() - t0:.0f} s", flush=True)
    data = {"units": "mm", "frame": "vehicle frame: X forward, Y left, Z up; origin = first road wheel axis, centre line, ground, turret at 12 o'clock, gun level",
            "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
            "instances": [{"name": n, "part": p, "group": parts[p][1], "material": parts[p][2], "moves": g, "matrix": np.round(m, 6).tolist()} for n, p, m, g in it.assembly()]}
    (out / "assembly_interior.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
    counts, hits, missing = checks(out_dir, cache, only) if check else ({}, [], [])
    for h in hits:
        print("overlap", h[0], h[1], h[2], round(h[3]), h[4], flush=True)
    if not only:
        write_report(out / "report.md", mass, counts, hits, missing)
    print(f"{sum(counts.values())} pairs, {len(hits)} overlaps, {time.time() - t0:.0f} s", flush=True)
    if render:
        previews(out_dir, cache, prev)
        print(f"previews, {time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    picked = next((set(a[7:].split(",")) for a in sys.argv if a.startswith("--only=")), set())
    main(Path(args[0]) if args else Path("out"), check="--no-check" not in sys.argv, render="--no-render" not in sys.argv, only=picked)
