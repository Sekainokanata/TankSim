"""Build what is fixed to the walls of the engine bay of Tiger 131: the fan gearboxes
with their cardan shafts, the drives inside the fan ducts, and the fuel pipes.
Checks and previews.

usage: python build_engine_bay.py [output_dir] [--no-check] [--no-render] [--jobs N]
Run build_engine.py, build_engine_body.py and build_engine_aux.py first; the check also takes in
the running gear, drivetrain and turret when they are already in the same output_dir.
needs vtk (previews) and manifold3d (overlap test) besides build123d

Writes into output_dir/engine_bay:
  parts/<part>.step / .glb    one file per part
  assembly_engine_bay.json    every instance with its 4x4 transform (mm, vehicle frame) at rest
  previews/*.png
  report.md                   masses, speeds, checks and the provenance of every parameter
"""
from __future__ import annotations

import json
import sys
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np
from build123d import export_brep, export_step, import_brep, import_step

import build_engine_aux as ba
import build_engine_body as be
import build_hull as bh
from glb import export_gltf
from tiger_cad import engine as en
from tiger_cad import engine_aux as ea
from tiger_cad import engine_bay as bay
from tiger_cad import engine_body as eb
from tiger_cad import hull as hu

RHO = ba.RHO | {"bronze": 8800.0}
RGB = ba.RGB | {"bronze": (0.72, 0.53, 0.25), "pipe": (0.72, 0.50, 0.28), "vent": (0.35, 0.55, 0.72), "fuel": (0.70, 0.30, 0.22)}
ANGLES = (0.0, 1.7, 3.3, 5.9, 8.4, 47.0, 90.0)          # of the engine flange, deg
MIN_DEPTH = 2 * be.MESH_TOL
# hull parts too far away to matter
FAR = ("skirt", "front_", "rear_mud", "visor", "mg_", "glacis", "upper_nose", "lower_nose", "crew_hatch", "ventilator")


def make(job):
    name, parts_dir, cache = job
    if name.startswith("hull__"):                            # for the check
        export_brep(hu.build_parts()[name[6:]][0](), f"{cache}/{name}.brep")
        return name, 0.0
    shape = bay.build_parts()[name][0]()
    assert shape.is_valid and shape.volume > 0 and len(shape.solids()) == 1, name
    export_brep(shape, f"{cache}/{name}.brep")
    export_step(shape, f"{parts_dir}/{name}.step")
    export_gltf(shape, f"{parts_dir}/{name}.glb", binary=True, linear_deflection=0.15, angular_deflection=0.25)
    return name, shape.volume


# ------------------------------------------------------------------ checks --

_FILES: dict = {}
_MESH: dict = {}


def _files(files):
    _FILES.update(files)


def _mesh(part):
    if part not in _MESH:
        f = _FILES[part]
        shape = import_step(f) if f.endswith(".step") else import_brep(f)
        try:
            _MESH[part] = be._solid_mesh(shape)
        except AssertionError as e:                      # reported, not hidden
            print(f"  no exact mesh of {part}: {e}", flush=True)
            _MESH[part] = _rough_mesh(shape)
    return _MESH[part]


def _rough_mesh(shape):
    """Coarser mesh for parts of other assemblies whose fine mesh does not close."""
    from manifold3d import Manifold, Mesh
    out = Manifold()
    for s in shape.solids():
        verts, tris = s.tessellate(0.2, 0.3)
        m = Mesh(np.array([(p.X, p.Y, p.Z) for p in verts], np.float32), np.array(tris, np.uint32))
        m.merge()
        q = Manifold(m)
        assert abs(q.volume() / s.volume - 1) < 0.05, (q.volume(), s.volume)
        out += q
    return out


def _overlap(job):
    label, (a, pa, ma), rest = job
    first = _mesh(pa).transform(np.array(ma)[:3])
    out, tested = [], 0
    p = np.array(first.bounding_box())
    for b, pb, mb in rest:
        other = _mesh(pb).transform(np.array(mb)[:3])
        q = np.array(other.bounding_box())
        if (p[:3] > q[3:]).any() or (q[:3] > p[3:]).any():
            continue
        tested += 1
        c = first ^ other
        if c.is_empty():
            continue
        depth = 2 * c.volume() / c.surface_area()
        if depth > MIN_DEPTH:
            w = np.array(c.bounding_box())
            out.append((label, a, b, c.volume(), depth, ((w[:3] + w[3:]) / 2).round().tolist()))
    return label.split(" - ")[0], tested, out


def checks(out_dir: Path, cache: Path, jobs: int) -> tuple[dict, list]:
    """The parts with each other while the shafts turn, and at rest with the hull and
    everything that is found in out_dir; the turret at several angles."""
    files = {p: str(cache / f"{p}.brep") for p in bay.build_parts()}
    hull = [(n, f"hull__{p}", m) for n, p, m in hu.assembly() if not p.startswith(FAR)]
    files |= {p: str(cache / f"{p}.brep") for _, p, _ in hull}
    engine = []
    for mod, sub in ((ea, "engine_aux"), (eb, "engine_body")):
        for n, p, m in mod.assembly(0.0):
            if not p.startswith(ba.INNER):
                engine.append((n, f"{sub}/{p}", bay.ENGINE @ m))
                files[f"{sub}/{p}"] = str(out_dir / sub / "cache" / f"{p}.brep")
    theirs, paths, _ = bh.others(out_dir)
    files |= {k: str(v) for k, v in paths.items()}
    near = lambda m: -5000 < m[0, 3] < 0  # noqa: E731
    run = [(n, k, m) for n, k, m, g in theirs if g in ("running", "drivetrain") and near(m) and "track_link" not in k]
    fixed = [(n, k, m) for n, k, m, g in theirs if g == "turret" and n.startswith(bh.HULL_SIDE)]
    turret = [(n, k, m) for n, k, m, g in theirs if g == "turret" and not n.startswith(bh.HULL_SIDE)]
    jobs_ = []
    rest = [(n, p, m.tolist()) for n, p, m, _ in bay.assembly(0.0)]
    as_list = lambda items: [(n, p, np.asarray(m).tolist()) for n, p, m in items]  # noqa: E731
    for deg in ANGLES:
        now = [(n, p, m.tolist(), b) for n, p, m, b in bay.assembly(deg)]
        for k, i in enumerate(now):
            other = [j[:3] for j in now[k + 1:] if deg == 0 or i[3] or j[3]]
            jobs_.append((f"engine bay - shafts at {deg:g} deg", i[:3], other))
    groups = [("hull", hull), ("engine", engine), ("running gear and drivetrain", run), ("turret ring", fixed)]
    for label, items in groups:
        items = as_list(items)
        jobs_ += [(label, i, items) for i in rest]
    front = [i for i in rest if i[0].startswith(("valve", "vent_cock", "primer_pump", "fuel_filter", "main", "vent_pipes"))]
    for deg in bh.TURRET_ANGLES:
        items = as_list([(n, k, bh.turret_turn(deg) @ m) for n, k, m in turret])
        jobs_ += [(f"turret - {deg} deg", i, items) for i in front if items]
    jobs_ = [j for j in jobs_ if j[2]]
    counts, hits = {}, []
    with get_context("spawn").Pool(jobs, _files, (files,)) as pool:
        for label, n, found in pool.imap_unordered(_overlap, jobs_, 2):
            counts[label] = counts.get(label, 0) + n
            hits += found
    worst: dict = {}
    for h in hits:
        if h[3] > worst.get(h[1:3], h)[3] or h[1:3] not in worst:
            worst[h[1:3]] = h
    return counts, sorted(worst.values(), key=lambda h: -h[3])


def figures(mass) -> list[tuple[str, float, str, str]]:
    """Quantities that a source gives, from the model."""
    m = lambda *p: sum(mass[k] for k in p)  # noqa: E731
    box = m("wall_box_L", "wall_input_L", "wall_shaft_L", "wall_output_L") + 2 * mass["bearing_6207"] + mass["bearing_6205"] + 3 * mass["bearing_6206"]
    p = bay.P
    return [
        ("fan main shaft over cardan shaft", bay.MAIN_RATIO, "", f"{124 / 110:.4f} = 124/110 (D 656/21 p.45)"),
        ("fan over cardan shaft", bay.FAN_RATIO, "", f"{124 / 110 * 70 / 66:.4f} (same); fan speed 3580 / 3000 rpm = {3580 / 3000:.4f}"),
        ("fan speed at 3000 rpm, low / high", 3000 * bay.FAN_RATIO, "rpm", f"3580, and 5380 at the high step (same); high step {4500 * bay.FAN_RATIO:.0f}"),
        ("gearbox without cardan shaft and oil", box, "kg", f"{p['wall_gearbox'].mass} (Heft 60 pp.114-119), with oil, pump gears and fittings"),
        ("cardan shaft", 2 * m("cardan_flange", "cardan_cross") + mass["cardan_tube"], "kg", f"{p['cardan'].mass} (same)"),
        ("fan wheel", hu.fan().volume * 1e-9 * hu.density("alloy"), "kg", "2.5 (Heft 60, fan drive)"),
        ("one fan bearing housing", mass["fan_insert_L"], "kg", "3 (same)"),
        ("hollow bevel shaft with inner rings", mass["hollow_shaft_L"], "kg", "1.0 without bearings (same)"),
        ("shaft between the two fans", mass["through_shaft"], "kg", "1.3 (same)"),
        ("bend of each cardan joint", float(np.degrees(np.arccos(bay.CARDAN @ bay.OUT))), "deg", "-"),
    ]


# ---------------------------------------------------------------- previews --

def previews(out_dir: Path, cache: Path, prev: Path) -> None:
    from tiger_cad.preview import Scene
    parts = bay.build_parts()
    mine = [(p, m, RGB[parts[p][2]], 1.0) for _, p, m, _ in bay.assembly(0.0)]
    left = [(p, m, RGB[parts[p][2]], 1.0) for n, p, m, _ in bay.drive_assembly(0.0) if n.endswith("_L")]
    fuel = [i for i in mine if i[0].removesuffix("_L").removesuffix("_R") in bay.FUEL]
    grey, I = (0.74, 0.76, 0.77), np.eye(4)
    hull = {f"hull__{n}": c for n, c in {"firewall": (0.72, 0.62, 0.52), "firewall_recess": (0.72, 0.62, 0.52), "engine_wall_L": (0.72, 0.62, 0.52),
            "engine_wall_R": (0.72, 0.62, 0.52), "upper_tank_L": (0.62, 0.50, 0.42), "upper_tank_R": (0.62, 0.50, 0.42), "lower_tank_L": (0.62, 0.50, 0.42),
            "lower_tank_R": (0.62, 0.50, 0.42), "fan_duct_L": (0.62, 0.66, 0.68), "fan_duct_R": (0.62, 0.66, 0.68), "fan": (0.74, 0.70, 0.55)}.items()}
    engine = [(f"{sub}__{p}", bay.ENGINE @ m, (0.80, 0.82, 0.82) if sub == "engine_body" else (0.66, 0.70, 0.73), 1.0)
              for mod, sub in ((ea, "engine_aux"), (eb, "engine_body")) for _, p, m in mod.assembly(0.0) if not p.startswith((*ba.INNER, "head_bolt"))]
    shapes = {p: import_brep(str(cache / f"{p}.brep")) for p in [*{i[0] for i in mine}, *hull]}
    shapes |= {k: import_brep(str(out_dir / k.split("__")[0] / "cache" / (k.split("__")[1] + ".brep"))) for k in {i[0] for i in engine}}
    sc = Scene(shapes, 0.3)
    fans = [("hull__fan", m, hull["hull__fan"], 1.0) for n, p, m in hu.assembly() if p == "fan"]
    fixed = lambda *names, o=1.0: [(f"hull__{n}", I, hull[f"hull__{n}"], o) for n in names]  # noqa: E731
    up = tuple(bay.FLOW)
    side = np.cross(bay.Y, bay.FLOW)
    whole = ("cardan", "through", "hollow", "wall_input", "wall_shaft", "wall_output", "fan_shaft")
    cut = [(*i, i[0].startswith(whole)) for i in left] + fans[:2] + fixed("fan_duct_L", "engine_wall_L")
    sc.render(cut, prev / "fan_drive_section.png", view=tuple(side), up=up, size=(1700, 900), clip=[(tuple(bay.A2), tuple(-side))],
              focus=(-4269, 820, 1540), height=720)
    sc.render(left + fans[:2] + fixed("fan_duct_L", o=0.3), prev / "fan_drive.png", view=(-0.6, -0.8, 0.8), size=(1500, 1000))
    sc.render([i for i in left if i[0].startswith(("wall_", "cardan", "seal"))], prev / "wall_gearbox.png", view=(1, -1.1, 0.6), size=(1400, 1000))
    sc.render(fuel + fixed("firewall", "firewall_recess", "lower_tank_L", "lower_tank_R", "upper_tank_L", "upper_tank_R", o=0.25), prev / "fuel_pipes.png",
              view=(-1, 0.55, 0.45), size=(1700, 1100))
    sc.render(fuel, prev / "fuel_pipes_alone.png", view=(-1, 0.55, 0.45), size=(1700, 1100))
    scene = mine + engine + fans + fixed("firewall", "firewall_recess", "fan_duct_L", "fan_duct_R")
    sc.render(scene, prev / "engine_bay_rear.png", view=(-1, 0.7, 0.9), size=(1700, 1100))
    sc.render(scene, prev / "engine_bay_front.png", view=(0.7, 0.9, 1.1), size=(1700, 1100))
    sc.render(scene, prev / "engine_bay_top.png", view=(0, 0, 1), up=(1, 0, 0), size=(1700, 1100))


# -------------------------------------------------------------------- main --

def main(out_dir: Path, check: bool, render: bool, jobs: int) -> None:
    t0 = time.time()
    if not (out_dir / "engine_aux" / "cache" / "magneto.brep").exists():
        sys.exit("run build_engine_body.py and build_engine_aux.py first")
    out = out_dir / "engine_bay"
    parts_dir, prev, cache = out / "parts", out / "previews", out / "cache"
    for d in (parts_dir, prev, cache):
        d.mkdir(parents=True, exist_ok=True)
    parts = bay.build_parts()
    todo = list(parts)
    if check or render:
        todo += [f"hull__{p}" for p in hu.build_parts() if not p.startswith(FAR)]
    with get_context("spawn").Pool(jobs) as pool:
        vol = dict(pool.imap_unordered(make, [(n, str(parts_dir), str(cache)) for n in todo], 1))
    print(f"{len(parts)} parts, {time.time() - t0:.0f} s", flush=True)

    inst = bay.assembly(0.0)
    count = {n: sum(1 for _, p, _, _ in inst if p == n) for n in parts}
    mass = {n: vol[n] * 1e-9 * RHO[parts[n][1]] for n in parts}
    total = sum(mass[n] * count[n] for n in parts)
    data = {
        "units": "mm", "frame": bh_frame(), "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
        "speed_over_engine_flange": {"cardan, wall_input": 1.0, "wall_shaft": bay.SHAFT_RATIO, "wall_output, hollow and through shafts": bay.MAIN_RATIO,
                                     "fan_shaft": bay.FAN_RATIO},
        "motion": "turning parts go round their own Z axis (outwards; fan shafts: with the air); both sides turn the same way about "
                  "these axes; the joints of the cardan shaft follow tiger_cad.engine_bay.cardan_pose",
        "instances": [{"name": n, "part": p, "material": parts[p][1], "body": b,
                       "group": "fuel" if p.removesuffix("_L").removesuffix("_R") in bay.FUEL else "fan drive", "matrix": m.round(4).tolist()} for n, p, m, b in inst]}
    (out / "assembly_engine_bay.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
    fig = figures(mass)
    for a, b, c, d in fig:
        print(f"  {a}: {b:.4g} {c} ({d})")
    print(f"{len(inst)} instances, {total:.1f} kg", flush=True)
    if render:
        previews(out_dir, cache, prev)
        print(f"previews done {time.time() - t0:.0f} s", flush=True)
    counts, hits = checks(out_dir, cache, jobs) if check else ({}, [])
    print(f"interference: {counts}, {len(hits)} overlaps, {time.time() - t0:.0f} s")
    for label, a, b, v, d, c in hits:
        print(f"  {v:9.1f} mm3, mean depth {d:.2f} mm: {a} / {b} ({label}) at {c}")

    lines = ["# Engine bay build report", "", "## Checks against the sources", "", "| quantity | model | unit | source |", "|---|---|---|---|"]
    lines += [f"| {a} | {b:.4g} | {c} | {d} |" for a, b, c, d in fig]
    lines += ["", "## Interference", ""]
    if counts:
        lines += [f"Pairs whose boxes touch, on meshes with {be.MESH_TOL} mm chord error; the shafts at {len(ANGLES)} angles, the turret at {len(bh.TURRET_ANGLES)}.", ""]
        lines += [f"- {k}: {v} pairs" for k, v in counts.items()] + ["", f"Overlaps deeper than {MIN_DEPTH} mm:", ""]
        lines += [f"- {a} / {b}: {v:.1f} mm3, mean depth {d:.2f} mm ({label})" for label, a, b, v, d, _ in hits] or ["- none"]
    else:
        lines.append("- not run (--no-check)")
    lines += ["", f"## Masses ({total:.1f} kg)", "", "| part | count | mass each (kg) | material |", "|---|---|---|---|"]
    lines += [f"| {n} | {count[n]} | {mass[n]:.2f} | {parts[n][1]} |" for n in parts]
    lines += ["", "## Parameters: engine_bay.yaml", "", "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
    for gname, group in bay.P.items():
        for key, prm in group.items():
            lines.append(f"| {gname} | {key} | {prm.value} | {prm.unit} | {prm.status} | {prm.source} |")
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"done {time.time() - t0:.0f} s")


def bh_frame() -> str:
    return "vehicle frame: X forward, Y left, Z up; origin = first road wheel axis, centre line, ground"


if __name__ == "__main__":
    argv = sys.argv[1:]
    n = int(argv[argv.index("--jobs") + 1]) if "--jobs" in argv else 4
    pos = [a for i, a in enumerate(argv) if not a.startswith("--") and (i == 0 or argv[i - 1] != "--jobs")]
    main(Path(pos[0]) if pos else Path("out"), "--no-check" not in argv, "--no-render" not in argv, n)
