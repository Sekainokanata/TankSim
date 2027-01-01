"""Build what the driver and the radio operator of Tiger 131 work with: steering wheel and levers, pedals, gear
selector, instrument panel, visor, radio set, hull machine gun with its sight and belts. Checks and previews.

usage: python build_controls.py [output_dir] [--no-check] [--no-render] [--only=part,part]
Run build.py, build_turret.py, build_drivetrain.py, build_hull.py, build_propshaft.py, build_fittings.py and
build_interior.py first. The check tries every control over its whole travel, the machine gun at the corners of its
field and the turret at several angles. --only checks pairs with these parts only.

Writes into output_dir/controls:
  parts/<part>.step / .glb    one file per part, in the frame named in tiger_cad/controls.py
  assembly_controls.json      every instance with its 4x4 transform (mm, vehicle frame, controls at rest)
  previews/*.png
  report.md                   figures, overlaps, masses and the provenance of every parameter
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
from build_interior import RGB
from glb import export_gltf
from tiger_cad import controls as ct
from tiger_cad import fittings as fi

RGB = RGB | {"marks": (0.92, 0.90, 0.80), "glass": (0.55, 0.75, 0.75), "leather": (0.24, 0.15, 0.10), "steel_dark": (0.42, 0.43, 0.45)}
STEPS = (0.0, 0.25, 0.5, 0.75, 1.0)                           # of the travel of a control
AIM = [(y, p) for y in (-1.0, -0.5, 0.0, 0.5, 1.0) for p in (0.0, 0.26, 0.6, 1.0)]     # of the field of the machine gun


def make(job):
    name, parts_dir, cache = job
    build, _, material = ct.build_parts()[name]
    shape = build()
    assert shape.is_valid and shape.volume > 0 and all(s.volume > 0 for s in shape.solids()), name
    export_brep(shape, f"{cache}/{name}.brep")
    export_step(shape, f"{parts_dir}/{name}.step")
    export_gltf(shape, f"{parts_dir}/{name}.glb", binary=True, linear_deflection=0.1 if material == "marks" or name == "panel_dark" else 0.25, angular_deflection=0.3)
    return name, shape.volume


# ------------------------------------------------------------------ checks --

def checks(out_dir: Path, cache: Path, only: set[str]):
    """The parts with each other and with the rest of the vehicle, at rest and over the travel of every control."""
    theirs, steps, missing = bh.others(out_dir)
    listed = lambda d: json.loads((out_dir / d / f"assembly_{d}.json").read_text(encoding="utf-8"))["instances"]  # noqa: E731
    hull = [(i["name"], f"hull/{i['part']}", np.array(i["matrix"], float), "hull") for i in listed("hull")]
    shields = [("hull_" + i[0], *i[1:3]) for i in hull if "hull_" + i[0] in ct.SHIELDS]                    # of the visor: they move with its handwheel
    hull = [i for i in hull if "hull_" + i[0] not in ct.SHIELDS]
    inside = [(i["name"], f"interior/{i['part']}", np.array(i["matrix"], float), "interior " + i["moves"]) for i in listed("interior")]
    carried = [(i["name"], f"fittings/{i['part']}", np.array(i["matrix"], float), "fittings") for i in listed("fittings") if i["part"] != "track_link"]
    for i in hull + shields + inside + carried:
        d, p = i[1].split("/")
        steps[i[1]] = out_dir / d / "parts" / f"{p}.step"
    keep = cache / "others"
    keep.mkdir(exist_ok=True)
    paths = {f"controls/{p}": str(cache / f"{p}.brep") for p in ct.build_parts()}
    jobs = [(k, v, "") for k, v in paths.items()]
    paths |= {k: str(keep / (k.replace("/", "__") + ".brep")) for k in steps}
    jobs += [(k, paths[k], str(steps[k])) for k in steps]
    spawn = mp.get_context("spawn")
    with spawn.Pool(min(4, mp.cpu_count())) as pool:
        corners = dict(pool.imap_unordered(_measure, jobs, 4))

    box = lambda i: bh._world_box(corners[i[1]], i[2])  # noqa: E731
    near = lambda p, q: (p[0] < q[1]).all() and (q[0] < p[1]).all()  # noqa: E731
    wanted = lambda i, j: not only or bool({i[1].split("/")[1], j[1].split("/")[1]} & only)  # noqa: E731
    pairs = []

    def cross(label, a, b):
        bb = [(j, box(j)) for j in b]
        for i in a:
            bi = box(i)
            pairs.extend((label, i, j) for j, bj in bb if near(bi, bj) and wanted(i, j))

    def mine(q=None, names=None):
        moved = ct.pose(q or {})
        own = [(n, f"controls/{p}", m, g) for n, p, m, g in ct.assembly(q)] + [(n, p, moved[n] @ m, "moves") for n, p, m in shields]
        return [i for i in own if names is None or i[0] in names]

    turning = lambda i: (i[3] == "turret" and not i[0].startswith(bh.HULL_SIDE)) or i[3] in ("interior turret", "interior elevating", "interior linked") or (i[3] == "fittings" and i[0].startswith(fi.ON_TURRET))  # noqa: E731
    rest = theirs + inside + carried
    turret, fixed = [i for i in rest if turning(i)], hull + [i for i in rest if not turning(i)]
    everything = mine()
    pairs += [("at rest", i, j) for i, j in combinations(everything, 2) if near(box(i), box(j)) and wanted(i, j)]
    cross("rest of the vehicle", everything, fixed)
    still = [i for i in everything if i[3] == "stands"]

    # every control on its own travel, against what stands still and against every other control on its travel
    lo, hi = ({k: v[i] for k, v in ct.LIMITS.items()} for i in (0, 1))
    by_channel: dict = {}
    for j in ct.moves():
        for c in j["terms"]:
            by_channel.setdefault(c, set()).update(j["parts"])
    gun = by_channel.pop("hullmg_yaw") | by_channel.pop("hullmg_pitch")
    at = lambda c, s: {c: lo[c] + s * (hi[c] - lo[c])}  # noqa: E731
    swept = {c: [i for s in STEPS for i in mine(at(c, s), names)] for c, names in by_channel.items()}
    swept["machine gun"] = [i for y, p in AIM for i in mine(at("hullmg_yaw", (y + 1) / 2) | at("hullmg_pitch", p), gun)]
    for c, items in swept.items():
        cross(f"travel of {c}", items, still + fixed)
    for a, b in combinations(swept, 2):                       # parts that both controls move are tried with either one
        both = by_channel.get(a, gun) & by_channel.get(b, gun)
        cross("two controls together", [i for i in swept[a] if i[0] not in both], [i for i in swept[b] if i[0] not in both])
    for c, names in by_channel.items():                      # one control: what it moves together, with everything else at rest
        for s in STEPS:
            now = mine(at(c, s))
            pairs += [(f"travel of {c}", i, j) for i, j in combinations(now, 2) if {i[0], j[0]} & names and i[3] == j[3] == "moves" and near(box(i), box(j)) and wanted(i, j)]
    for deg in bh.TURRET_ANGLES:
        cross(f"turret at {deg} deg", everything + swept["machine gun"], [(n, p, bh.turret_turn(deg) @ m, g) for n, p, m, g in turret])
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


def figures(mass) -> list[tuple[str, str, str]]:
    e = ct.eye_and_objective()
    at = lambda p: "(" + ", ".join(f"{c:.0f}" for c in p) + ") mm"  # noqa: E731
    lim = ct.LIMITS
    return [
        ("steering wheel, each way", f"{ct.WH.turn:.0f} deg", "90 (D 656/23)"),
        ("mass of one radio case", f"{mass['radio_case']:.1f} kg", "11 (TM-E 11-227)"),
        ("ball of the machine gun, centre", at(e["ball"]), "-"),
        ("muzzle of the machine gun, gun straight ahead", at(e["muzzle"]), "-"),
        ("receiver of the machine gun, middle", at(e["receiver"]), "-"),
        ("eyepiece of the KZF 2", at(e["eyepiece"]), "-"),
        ("objective of the KZF 2", at(e["objective"]), "-"),
        ("field of the machine gun, side to side", f"{lim['hullmg_yaw'][0]:+.0f} to {lim['hullmg_yaw'][1]:+.0f} deg", "estimated"),
        ("field of the machine gun, up and down", f"{lim['hullmg_pitch'][0]:+.0f} to {lim['hullmg_pitch'][1]:+.0f} deg", "estimated"),
    ]


def write_report(path, mass, counts, hits, missing) -> None:
    parts = ct.build_parts()
    lines = ["# Controls, radio and hull machine gun of Tiger 131: build report", "", "## Figures", "", "| quantity | model | source value |", "|---|---|---|"]
    lines += [f"| {a} | {b} | {c} |" for a, b, c in figures(mass)]
    lines += ["", "## Controls that move", "", "| channel | from | to | parts |", "|---|---|---|---|"]
    by: dict = {}
    for j in ct.moves():
        for c in j["terms"]:
            by.setdefault((c, *ct.LIMITS[c]), {}).update(dict.fromkeys(j["parts"]))
    lines += [f"| {c} | {lo:g} | {hi:g} | {', '.join(n)} |" for (c, lo, hi), n in by.items()]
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
    lines += ["", "## Part masses", "", "Cases whose inside is not drawn count with a share of their volume (controls.LIGHT).", "", "| part | group | material | kg |", "|---|---|---|---|"]
    lines += [f"| {k} | {parts[k][1]} | {parts[k][2]} | {v:.2f} |" for k, v in mass.items()]
    lines += ["", "## Parameters: controls.yaml", "", "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
    for gname, group in ct.P.items():
        lines += [f"| {gname} | {key} | {p.value} | {p.unit} | {p.status} | {p.source} |" for key, p in group.items()]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---------------------------------------------------------------- previews --

VIEWS = {                                                     # eye, looking at, angle, hidden parts (start of the instance name)
    "driver_eye": ((-420, 520, 1600), (300, 480, 1180), 75, ()),
    "driver_place": ((-700, 1250, 1900), (150, 400, 1100), 50, ("lower_side_L", "upper_side_L", "sponson_floor_L", "nose_", "round_")),
    "linkage": ((-350, 1700, 1050), (200, 400, 850), 50, ("lower_side_L", "upper_side_L", "sponson_floor_L", "arm_bearing_L", "bar_anchor_L", "driver_seat", "driver_cushions", "driver_floor", "round_", "brake_L")),
    "panel": ((-270, 640, 1830), (-270, 130, 1395), 40, ("upper_side",)),
    "radio": ((-330, -900, 1560), (-400, 0, 1380), 75, ("hullmg_",)),
    "operator_place": ((-900, -1500, 2100), (-50, -500, 1200), 50, ("upper_side_R", "lower_side_R", "sponson_floor_R", "splash", "hull_bag", "mg_toolbox", "bar_anchor_R")),
    "machine_gun": ((-900, 150, 1950), (0, -420, 1560), 38, ("radio", "receiver", "transmitter", "intercom", "antenna", "morse", "panel", "needle", "gearbox")),
    "belt_feed": ((-420, 560, 1820), (-20, -400, 1560), 38, ("radio", "receiver", "transmitter", "intercom", "antenna", "morse", "panel", "needle", "gearbox", "driver_", "wheel_", "hand_", "converter", "kff_plate")),
    "starting_lever": ((-150, 420, 1420), (-640, 900, 1110), 48, ("driver_seat", "driver_cushions", "panel", "arm_bearing", "gearbox")),
    "hatch_periscope": ((-520, 300, 1400), (-90, 820, 1700), 42, ()),
    "visor_outside": ((1500, 750, 2050), (350, 600, 1640), 26, ()),
    "machine_gun_outside": ((1500, -900, 1900), (330, -460, 1620), 25, ()),
}


def previews(out_dir: Path, cache: Path, prev: Path) -> None:
    from tiger_cad.preview import Scene
    parts = ct.build_parts()
    items = [(n, (p, m, RGB[parts[p][2]], 1.0)) for n, p, m, _ in ct.assembly()]
    theirs, _, _ = bh.others(out_dir)
    pick = [(n, k, m, (0.70, 0.73, 0.74)) for n, k, m, g in theirs if g in ("drivetrain", "propshaft")]
    for d, col in (("hull", (0.86, 0.84, 0.74)), ("interior", (0.62, 0.56, 0.50))):
        pick += [(i["name"], f"{d}/{i['part']}", np.array(i["matrix"], float), col) for i in json.loads((out_dir / d / f"assembly_{d}.json").read_text(encoding="utf-8"))["instances"]
                 if i.get("moves", "hull") == "hull" and not i["name"].startswith(("roof", "crew_hatch", "ventilator"))]
    shapes = {p: import_brep(str(cache / f"{p}.brep")) for p in parts}
    for _, k, _, _ in pick:
        b = cache / "others" / (k.replace("/", "__") + ".brep")
        if k not in shapes and b.exists():
            shapes[k] = import_brep(str(b))
    items += [(n, (k, m, col, 1.0)) for n, k, m, col in pick if k in shapes]
    sc = Scene(shapes, 0.5)
    for name, (eye, look, angle, hide) in VIEWS.items():
        sc.render([i for n, i in items if not n.startswith(hide or ("?",))], prev / f"{name}.png", size=(1500, 1050), eye=eye, focus=look, angle=angle)


# -------------------------------------------------------------------- main --

def main(out_dir: Path, check: bool, render: bool, only: set[str]) -> None:
    out, t0 = out_dir / "controls", time.time()
    parts_dir, prev, cache = out / "parts", out / "previews", out / "cache"
    for d in (parts_dir, prev, cache):
        d.mkdir(parents=True, exist_ok=True)
    parts = ct.build_parts()
    with mp.get_context("spawn").Pool(min(4, mp.cpu_count())) as pool:
        made = dict(pool.imap_unordered(make, [(n, str(parts_dir), str(cache)) for n in parts], 1))
    mass = {n: made[n] * 1e-9 * ct.density(n, parts[n][2]) for n in parts}
    print(f"{len(parts)} parts, {time.time() - t0:.0f} s", flush=True)
    data = {"units": "mm", "frame": "vehicle frame: X forward, Y left, Z up; origin = first road wheel axis, centre line, ground; controls at rest",
            "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)", "gun": ct.eye_and_objective(),
            "instances": [{"name": n, "part": p, "group": parts[p][1], "material": parts[p][2], "moves": g == "moves", "matrix": np.round(m, 6).tolist()} for n, p, m, g in ct.assembly()]}
    (out / "assembly_controls.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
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
