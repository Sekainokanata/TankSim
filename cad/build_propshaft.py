"""Build the propeller shafts of Tiger 131 and the power path to the turret: gearbox below
the turret, its cardan shaft and the claw coupling, the bilge pump and the lever of the turret drive. Checks and previews.

usage: python build_propshaft.py [output_dir] [--no-check] [--no-render] [--jobs N]
Run build_engine_body.py and build_drivetrain.py first (their flanges); the check also takes in
the running gear, engine, engine bay and turret when they are already in the same output_dir.
needs vtk (previews) and manifold3d (overlap test) besides build123d

Writes into output_dir/propshaft:
  parts/<part>.step / .glb    one file per part
  assembly_propshaft.json     every instance with its 4x4 transform (mm, vehicle frame) at rest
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

import build_engine_bay as bb
import build_hull as bh
from glb import export_gltf
from tiger_cad import hull as hu
from tiger_cad import propshaft as ps

ANGLES = (0.0, 1.9, 4.3, 7.4, 22.5, 45.0, 90.0, 137.0)          # of the crank, deg
LEVER = (0.3, 0.8, 1.2, 1.35, 1.6, 2.0)                         # lever of the turret drive: 0 turret, 1 off, 2 bilge pump
NEAR_HULL = ("firewall", "cross_strut", "long_strut", "floor", "belly", "lower_side", "arm_bearing", "bar_anchor")


def make(job):
    name, parts_dir, cache = job
    if name.startswith("hull__"):                            # for the check
        export_brep(hu.build_parts()[name[6:]][0](), f"{cache}/{name}.brep")
        return name, 0.0
    shape = ps.build_parts()[name][0]()
    assert shape.is_valid and shape.volume > 0 and len(shape.solids()) == 1, name
    export_brep(shape, f"{cache}/{name}.brep")
    export_step(shape, f"{parts_dir}/{name}.step")
    export_gltf(shape, f"{parts_dir}/{name}.glb", binary=True, linear_deflection=0.15, angular_deflection=0.25)
    return name, shape.volume


# ------------------------------------------------------------------ checks --

_BOX: dict = {}


def _box(part, m) -> np.ndarray:
    """Box in the vehicle round the box of the part; cheap, so that far parts need no mesh."""
    p = (_BOX[part] @ np.asarray(m).T)[:, :3]
    return np.array([p.min(axis=0), p.max(axis=0)])


def _measure(job):
    """Box of a part; STEP files are kept as BREP, which loads much faster."""
    part, source, brep = job
    if brep != source and (not Path(brep).exists() or Path(brep).stat().st_mtime < Path(source).stat().st_mtime):
        export_brep(import_step(source), brep)
        Path(brep + ".txt").unlink(missing_ok=True)
    known = Path(brep + ".txt")
    if brep == source or not known.exists():
        b = import_brep(brep).bounding_box(optimal=False)
        known.write_text(" ".join(str(v) for v in (*tuple(b.min), *tuple(b.max))), encoding="utf-8")
    lo, hi = np.array(known.read_text(encoding="utf-8").split(), float).reshape(2, 3)
    return part, np.array([(x, y, z, 1) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])


def _start(files, boxes):
    bb._files(files)
    _BOX.update(boxes)


def _overlap(job):
    label, first, rest = job
    p, near = _box(*first[1:]), []
    for i in rest:
        q = _box(*i[1:])
        if (p[0] <= q[1]).all() and (q[0] <= p[1]).all():
            near.append(i)
    return bb._overlap((label, first, near))


def checks(out_dir: Path, cache: Path, jobs: int) -> tuple[dict, list]:
    """The parts with each other while the shafts turn; with the hull, the engine, the running gear
    and the gearbox at rest, and with the turret at several angles."""
    files = {p: str(cache / f"{p}.brep") for p in ps.build_parts()}
    hull = [(n, f"hull__{p}", m) for n, p, m in hu.assembly() if p.startswith(NEAR_HULL)]
    files |= {p: str(cache / f"{p}.brep") for _, p, _ in hull}
    theirs, paths, missing = bh.others(out_dir)
    for g in missing:
        print(f"  not checked against: {g}")
    files |= {k: str(v) for k, v in paths.items()}
    theirs = [t for t in theirs if t[3] != "propshaft" and "track_link" not in t[1]]
    now = {(deg, s): [(n, p, m.tolist(), b) for n, p, m, b in ps.assembly(deg, s)] for deg, s in [*((d, 0.0) for d in ANGLES), *((0.0, s) for s in LEVER)]}
    jobs_ = []
    for (deg, s), inst in now.items():
        for k, i in enumerate(inst):
            other = [j[:3] for j in inst[k + 1:] if (deg == 0 and s == 0) or i[3] or j[3]]
            jobs_.append((f"propeller shafts - crank at {deg:g} deg, lever at {s:g}", i[:3], other))
    as_list = lambda items: [(n, p, np.asarray(m).tolist()) for n, p, m in items]  # noqa: E731
    rest = [i[:3] for i in now[0.0, 0.0]]
    groups = [("hull", hull)] + [(g, [t[:3] for t in theirs if t[3] == g]) for g in sorted({t[3] for t in theirs} - {"turret"})]
    turret = [t[:3] for t in theirs if t[3] == "turret" and not t[0].startswith(bh.HULL_SIDE)]
    for deg in bh.TURRET_ANGLES if turret else ():
        groups.append((f"turret - {deg} deg", [(n, k, bh.turret_turn(deg) @ m) for n, k, m in turret]))
    for label, items in groups:
        items = as_list(items)
        jobs_ += [(label, i, items) for i in rest]
    jobs_ = [j for j in jobs_ if j[2]]
    keep = cache / "others"
    keep.mkdir(exist_ok=True)
    source = dict(files)
    files = {k: v if v.endswith(".brep") else str(keep / (k.replace("/", "__") + ".brep")) for k, v in files.items()}
    with get_context("spawn").Pool(jobs) as pool:
        boxes = dict(pool.imap_unordered(_measure, [(k, source[k], files[k]) for k in files], 1))
    counts, hits = {}, []
    with get_context("spawn").Pool(jobs, _start, (files, boxes)) as pool:
        for label, n, found in pool.imap_unordered(_overlap, jobs_, 2):
            counts[label] = counts.get(label, 0) + n
            hits += found
    worst: dict = {}
    for h in hits:
        if h[1:3] not in worst or h[3] > worst[h[1:3]][3]:
            worst[h[1:3]] = h
    return counts, sorted(worst.values(), key=lambda h: -h[3])


def figures(mass) -> list[tuple[str, float, str, str]]:
    """Quantities that a source gives, from the model."""
    inst = ps.assembly(0.0)
    total = lambda start: sum(mass[p] for n, p, _, _ in inst if n.startswith(start))  # noqa: E731
    shafts = total(("rear_shaft", "front_shaft"))
    bolts = 3 * mass["main_bolts"] + mass["main_studs"]
    small, small_bolts = total("aux_shaft"), 2 * mass["aux_bolts"]
    from tiger_cad import bilge as bi
    lever = total(("clutch_lever", "pump_lever", "clutch_rod", "pump_rod", "clutch_column", "pump_column", "lever_column", "turret_drive_lever"))
    pump = total(("bilge", "suction"))
    house = sum(mass[p] for _, p, _, _ in inst) - shafts - small - lever - pump
    H = ps.HO
    return [
        ("one propeller shaft without bolts", (shafts - bolts) / 2, "kg", f"{ps.MS.mass} (Heft 60 p.105)"),
        ("small cardan shaft without bolts", small - small_bolts, "kg", f"{ps.AS.mass} (Heft 60 p.207)"),
        ("gearbox below the turret, complete", house, "kg", f"{H.mass} (same)"),
        ("its case with cap and lid", mass["housing"] + mass["clutch_cap"] + mass["housing_lid"], "kg", f"{H.case_mass} (same)"),
        ("lever of the turret drive with column and rods", lever, "kg", f"{bi.SE.mass} (same)"),
        ("rods between column and gearbox", bi.rod_length(0), "mm", "about 980 (photo, Tafel 67)"),
        ("bilge pump at 3000 rpm of the crank", 3000 * abs(ps.RATE["aux"]), "rpm", f"{bi.PU.flow} L/min at {bi.PU.speed} (D 656/21)"),
        ("length of a propeller shaft between flanges", ps.REAR.length + 2 * ps.MS.joint_gap, "mm", "-"),
        ("length of the small shaft between flanges", float(ps.PTO_FACE[0] - ps.AUX_FACE[0]), "mm", "756-820 (photo, Tafel 67)"),
        ("bend of the joints, propeller shafts", ps.REAR.bend, "deg", "-"),
        ("bend of the joints, small shaft", ps.AUX.bend, "deg", "-"),
        ("coupling in the turret floor over crank", ps.RATE["centre"], "", "-"),
    ]


# ---------------------------------------------------------------- previews --

def previews(out_dir: Path, cache: Path, prev: Path) -> None:
    from tiger_cad.preview import Scene
    parts = ps.build_parts()
    mine = [(p, m, bb.RGB[parts[p][2]], 1.0) for _, p, m, _ in ps.assembly(0.0)]
    theirs, paths, _ = bh.others(out_dir)
    near = [(k, m, (0.70, 0.74, 0.77), 1.0) for n, k, m, g in theirs
            if (k.startswith("drivetrain/") and n.startswith("ol_")) or k in ("engine/block", "engine/flywheel", "engine/oil_pan", "turret/turret_floor")
            or (g == "turret" and n.startswith(("bevel_1", "hydraulic", "pump")))]
    near = [(k, m, (0.70, 0.55, 0.36) if k.startswith("turret/") else c, 0.25 if k.endswith(("turret_floor", "ol_case")) else o) for k, m, c, o in near]
    hull = [(f"hull__{p}", m, (0.72, 0.62, 0.52), 1.0) for _, p, m in hu.assembly() if p.startswith(("firewall", "cross_strut"))]
    shapes = {p: import_brep(str(cache / f"{p}.brep")) for p in {i[0] for i in mine + hull}}
    shapes |= {k: import_step(str(paths[k])) for k in {i[0] for i in near}}
    sc = Scene(shapes, 0.3)
    size = (1700, 1000)
    box = [i for i in mine if not i[0].startswith(("main_yoke", "main_tube", "main_slider", "main_cross", "main_bolts", "main_studs"))]
    sc.render(mine, prev / "propshaft.png", view=(0.4, -1, 0.6), size=size)
    sc.render(mine + near, prev / "power_path.png", view=(0.35, -1, 0.45), size=size)
    sc.render(mine + near + hull, prev / "power_path_top.png", view=(0, 0, 1), up=(1, 0, 0), size=size)
    sc.render(box, prev / "turret_gearbox.png", view=(0.7, -1, 0.8), size=size)
    open_ = [i for i in box if i[0] not in ("housing", "housing_lid", "clutch_cap")]
    sc.render(open_, prev / "turret_gearbox_open.png", view=(0.7, -1, 0.5), size=size)
    from tiger_cad import bilge as bi
    names = set(bi.PARTS)
    pump = [i for i in mine if i[0] in names | {"housing", "bevel_shaft", "clutch_cone", "angle_right", "angle_left"}]
    wall = [(k, m, c, 0.35) for k, m, c, _ in hull if k == "hull__firewall"]
    sc.render(pump + wall, prev / "bilge_pump.png", view=(0.5, -1, 0.6), size=size)
    drive = [i for i in pump if i[0] not in ("bilge_pipe_rear", "bilge_hose", "bilge_flap", "bilge_funnel", "bilge_pipe_clip", "lever_column", "clutch_column_shaft",
                                             "pump_column_shaft", "turret_drive_lever", "clutch_rod", "pump_rod")]
    sc.render(drive, prev / "bilge_drive.png", view=(-0.5, -1, 0.35), size=size)
    sc.render([(*i, False) for i in drive], prev / "section_pump.png", view=(0, -1, 0), up=(0, 0, 1), size=size, clip=[(tuple(ps.APEX), (0, 1, 0))])
    for name, at, normal in (("section_main", ps.MID, (0, -1, 0)), ("section_aux", ps.APEX, (0, -1, 0)), ("section_cross", ps.APEX, (1, 0, 0))):
        cut = [(*i, False) for i in box]
        sc.render(cut, prev / f"{name}.png", view=normal, up=(0, 0, 1), size=size, clip=[(tuple(at), tuple(-np.array(normal, float)))])


# -------------------------------------------------------------------- main --

def main(out_dir: Path, check: bool, render: bool, jobs: int) -> None:
    t0 = time.time()
    out = out_dir / "propshaft"
    parts_dir, prev, cache = out / "parts", out / "previews", out / "cache"
    for d in (parts_dir, prev, cache):
        d.mkdir(parents=True, exist_ok=True)
    parts = ps.build_parts()
    todo = list(parts)
    if check or render:
        todo += [f"hull__{p}" for p in hu.build_parts() if p.startswith(NEAR_HULL)]
    with get_context("spawn").Pool(jobs) as pool:
        vol = dict(pool.imap_unordered(make, [(n, str(parts_dir), str(cache)) for n in todo], 1))
    print(f"{len(parts)} parts, {time.time() - t0:.0f} s", flush=True)

    inst = ps.assembly(0.0)
    count = {n: sum(1 for _, p, _, _ in inst if p == n) for n in parts}
    mass = {n: vol[n] * 1e-9 * bb.RHO[parts[n][1]] for n in parts}
    total = sum(mass[n] * count[n] for n in parts)
    data = {
        "units": "mm", "frame": bb.bh_frame(), "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
        "speed_over_crank": ps.RATE,
        "motion": "turning parts go round their own Z axis by speed_over_crank[body] (a minus sign before the body: the other way); "
                  "bodies 'joint' follow tiger_cad.propshaft.Cardan.pose",
        "instances": [{"name": n, "part": p, "material": parts[p][1], "body": b, "matrix": m.round(4).tolist()} for n, p, m, b in inst]}
    (out / "assembly_propshaft.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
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

    lines = ["# Propeller shaft build report", "", "## Checks against the sources", "", "| quantity | model | unit | source |", "|---|---|---|---|"]
    lines += [f"| {a} | {b:.4g} | {c} | {d} |" for a, b, c, d in fig]
    lines += ["", "## Interference", ""]
    if counts:
        lines += [f"Pairs whose boxes touch; the shafts at {len(ANGLES)} angles, the lever at {len(LEVER) + 1} positions, the turret at {len(bh.TURRET_ANGLES)}.", ""]
        lines += [f"- {k}: {v} pairs" for k, v in counts.items()] + ["", f"Overlaps deeper than {bb.MIN_DEPTH} mm:", ""]
        lines += [f"- {a} / {b}: {v:.1f} mm3, mean depth {d:.2f} mm ({label})" for label, a, b, v, d, _ in hits] or ["- none"]
    else:
        lines.append("- not run (--no-check)")
    lines += ["", f"## Masses ({total:.1f} kg)", "", "| part | count | mass each (kg) | material |", "|---|---|---|---|"]
    lines += [f"| {n} | {count[n]} | {mass[n]:.2f} | {parts[n][1]} |" for n in parts]
    lines += ["", "## Parameters: propshaft.yaml", "", "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
    for gname, group in ps.P.items():
        for key, prm in group.items():
            lines.append(f"| {gname} | {key} | {prm.value} | {prm.unit} | {prm.status} | {prm.source} |")
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"done {time.time() - t0:.0f} s")


if __name__ == "__main__":
    argv = sys.argv[1:]
    n = int(argv[argv.index("--jobs") + 1]) if "--jobs" in argv else 4
    pos = [a for i, a in enumerate(argv) if not a.startswith("--") and (i == 0 or argv[i - 1] != "--jobs")]
    main(Path(pos[0]) if pos else Path("out"), "--no-check" not in argv, "--no-render" not in argv, n)
