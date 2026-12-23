"""Build the auxiliaries of the HL 230 P 45: fan drive, magnetos, water pump,
oil pumps, cooler, filter, tank, fuel pumps, generator, starters, air
filters, exhaust shrouds and mounts. Checks and previews.

usage: python build_engine_aux.py [output_dir] [--no-check] [--no-render] [--jobs N]
Run build_engine_body.py first: the checks and pictures use its cache.
needs vtk (previews) and manifold3d (overlap test) besides build123d

Writes into output_dir/engine_aux:
  parts/<part>.step / .glb    one file per part
  assembly_engine_aux.json    every instance with its 4x4 transform (mm) at
                              crank angle 0; same frame as assembly_engine.json
  previews/*.png
  report.md                   masses, speeds, checks and the provenance of
                              every parameter
"""
from __future__ import annotations

import json
import sys
import time
from math import pi
from multiprocessing import get_context
from pathlib import Path

import numpy as np
from build123d import export_brep, export_step, import_brep

import build_engine_body as be
from glb import export_gltf
from tiger_cad import aux_layout as al
from tiger_cad import engine as en
from tiger_cad import engine_aux as ea
from tiger_cad import engine_body as eb

RHO = be.RHO | {"copper": 8900.0, "rubber": 1200.0, "mesh": 900.0}
RGB = {"housing": (0.52, 0.57, 0.60), "cover": (0.70, 0.72, 0.74), "steel": (0.60, 0.60, 0.62), "gear": (0.74, 0.62, 0.32),
       "electric": (0.26, 0.28, 0.31), "water": (0.25, 0.45, 0.70), "rubber": (0.14, 0.14, 0.14), "oil": (0.64, 0.52, 0.22),
       "copper": (0.75, 0.45, 0.25), "tank": (0.52, 0.50, 0.32), "fuel": (0.70, 0.30, 0.22), "filter": (0.42, 0.47, 0.36),
       "shroud": (0.62, 0.57, 0.50), "exhaust": (0.45, 0.30, 0.24), "lead": (0.10, 0.10, 0.12)}

# parts that turn with the engine; the others are tested at one crank angle only
TURNING = ("fan_shaft", "fan_input_gear", "water_pump_drive_gear", "magneto_drive_gear", "magneto_idler", "magneto_gear",
           "centre_bevel", "side_bevel", "water_pump_shaft", "water_pump_gear", "oil_pump_shaft", "oil_pump_drive_gear",
           "oil_pump_idler", "oil_pump_driven", "generator_idler", "generator_armature", "generator_gear", "ring_gear",
           "fuel_tappet")
BODY_TURNING = ("crankshaft", "crank_gear", "large_idler", "cam_idler", "cam_gear", "flywheel", "damper", "piston",
                "fork_rod", "blade_rod")
# parts of the body that no auxiliary can reach
INNER = ("valve_", "spring_", "retainer_", "guide_", "rocker", "pedestal")
# pressed together, or shafts running in their bush without drawn play
MATED = [("large_idler", "large_idler_axle"), ("crankshaft", "crank_gear")]


def make(job):
    name, parts_dir, cache = job
    shape = ea.PARTS[name][0]()
    assert shape.is_valid and shape.volume > 0, name
    export_brep(shape, f"{cache}/{name}.brep")
    export_step(shape, f"{parts_dir}/{name}.step")
    export_gltf(shape, f"{parts_dir}/{name}.glb", binary=True, linear_deflection=0.2, angular_deflection=0.25)
    return name, shape.volume


# ------------------------------------------------------------------ checks --

_C: dict = {}


def _dirs(aux_cache, body_cache):
    _C.update(aux=aux_cache, body=body_cache)


def _mesh(part):
    if part not in _C:
        folder = _C["aux"] if part in ea.PARTS else _C["body"]
        _C[part] = be._solid_mesh(import_brep(f"{folder}/{part}.brep"))
    return _C[part]


def _overlap(job):
    label, (a, pa, ma), rest = job
    first = _mesh(pa).transform(np.array(ma)[:3])
    out = []
    for b, pb, mb in rest:
        c = first ^ _mesh(pb).transform(np.array(mb)[:3])
        if c.is_empty() or c.volume() < 0.5:
            continue
        depth = 2 * c.volume() / c.surface_area()             # mean thickness of the overlap
        if depth > 2 * be.MESH_TOL:
            q = np.array(c.bounding_box())
            out.append((label, a, b, c.volume(), depth, ((q[:3] + q[3:]) / 2).round().tolist()))
    return out


def checks(shapes, cache: Path, body_cache: Path, jobs: int, angles=(0.0, 1.3, 2.9, 4.6, 6.2, 47.0, 133.0, 251.0)) -> dict:
    """Every auxiliary against its neighbours among the auxiliaries and the
    engine: all pairs at crank angle 0, pairs that move at the other angles."""
    corners = {}
    for n, s in shapes.items():
        b = s.bounding_box(optimal=False)
        corners[n] = np.array([[x, y, z, 1] for x in (b.min.X, b.max.X) for y in (b.min.Y, b.max.Y) for z in (b.min.Z, b.max.Z)])

    def bounds(i):
        q = corners[i[1]] @ i[2][:3].T
        return q.min(0) - 0.01, q.max(0) + 0.01

    todo = []
    for theta in angles:
        aux = ea.assembly(theta)
        body = [i for i in eb.assembly(theta) + en.assembly(theta) if not i[1].startswith(INNER)]
        where = [bounds(i) for i in aux + body]
        every = aux + body
        turns = [i[0].startswith(TURNING) if k < len(aux) else i[1].startswith(BODY_TURNING) for k, i in enumerate(every)]
        for k, i in enumerate(aux):
            rest = []
            for m in range(k + 1, len(every)):
                if theta and not (turns[k] or turns[m]):
                    continue
                if (where[k][0] < where[m][1]).all() and (where[m][0] < where[k][1]).all():
                    rest.append((every[m][0], every[m][1], every[m][2].tolist()))
            if rest:
                todo.append((f"{theta:g} deg", (i[0], i[1], i[2].tolist()), rest))
    todo.sort(key=lambda t: (t[1][1], -len(t[2])))
    with get_context("spawn").Pool(jobs, _dirs, (str(cache), str(body_cache))) as pool:
        found = [r for rs in pool.imap_unordered(_overlap, todo, 6) for r in rs]
    worst: dict = {}
    for label, a, b, v, d, c in found:
        if v > worst.get((a, b), (0,))[0]:
            worst[(a, b)] = (v, d, label, c)
    return {"pairs": sum(len(t[2]) for t in todo), "angles": len(angles), "worst": worst}


def figures(shapes, vol) -> list[tuple[str, float, str, str]]:
    """Quantities that a source gives, from the model."""
    tank = shapes["oil_tank"]
    b = tank.bounding_box()
    T = ea.OT
    room = (T.x1 - T.x0 - 2 * T.sheet) * (T.y1 - T.y0 - 2 * T.sheet) * (T.z1 - T.z0 - 2 * T.sheet) \
        - 0.5 * 42 * 34 * (T.x1 - T.x0) - pi * T.tube_radius ** 2 * (T.x1 - T.x0)
    m, z, w = ea.OP.pump_module, ea.OP.pump_teeth, ea.OP.pressure_width
    flow = 2 * pi * m * m * z * w * 1e-6 * al.speeds()["oil pump"] * 3000
    top = ea.FILTER_Z + ea.AF.height
    return [
        ("oil tank, inside volume", room * 1e-6, "L", "oil filling 25 (D 655/31c p.8)"),
        ("pressure pump, theoretical flow at 3000 rpm", flow, "L/min", "-"),
        ("carburettor top to underside of the air filter", ea.FILTER_Z - eb.IN.carb_flange_z - eb.IN.carb_height, "mm", "> 0"),
        ("air filter top above the crank axis", top, "mm", "883 (tiger1.info)"),
        ("fan flange speed over crank speed, low / high", al.speeds()["fan flange, low speed"], "", "1.0 / 1.5 (D 656/21: 3000 / 4500 rpm)"),
        ("generator speed over crank speed", al.speeds()["generator"], "", "1 (D 655/31c p.8)"),
        ("tank, outer end towards the flywheel", b.min.X, "mm", "-"),
    ]


# ---------------------------------------------------------------- previews --

def previews(shapes, prev: Path) -> None:
    from tiger_cad.preview import Scene
    aux = ea.assembly(0.0)
    body = [i for i in eb.assembly(0.0) + en.assembly(0.0) if not i[1].startswith((*INNER, "head_bolt"))]
    sc = Scene({p: shapes[p] for p in {i[1] for i in aux + body}}, 0.4)
    colour = lambda p: RGB[ea.PARTS[p][2]]
    engine = lambda p: (0.82, 0.82, 0.80) if "cover" in p else (0.66, 0.70, 0.67)
    mine = [(p, m, colour(p), 1.0) for _, p, m in aux]
    full = mine + [(p, m, engine(p), 1.0) for _, p, m in body]
    sc.render(full, prev / "engine_right_rear.png", view=(1, 1.3, 0.6))
    sc.render(full, prev / "engine_left_front.png", view=(-1, -1.3, 0.5))
    sc.render(full, prev / "engine_left_rear.png", view=(1, -1.3, 0.5))
    sc.render(full, prev / "engine_right_front.png", view=(-1, 1.2, 0.4))
    sc.render(full, prev / "engine_flywheel_end.png", view=(-1, 0, 0), size=(1200, 1200))
    sc.render(full, prev / "engine_damper_end.png", view=(1, 0, 0), size=(1200, 1200))
    sc.render(full, prev / "engine_top.png", view=(0, 0, 1), up=(0, 1, 0))
    sc.render(mine, prev / "auxiliaries_only.png", view=(1, -1.3, 0.6))
    gears = ("gear", "idler", "shaft", "bevel", "magneto", "ring_gear", "starter_pinion", "armature", "sprocket", "starter_chain", "inertia_wheel", "driven")
    train = [(p, m, colour(p), 1.0) for n, p, m in aux if any(g in p for g in gears) and "axle" not in p and p != "magneto"]
    train += [(p, m, (0.55, 0.58, 0.62), 1.0) for _, p, m in body if p in ("crankshaft", "crank_gear", "large_idler", "cam_idler", "cam_gear")]
    sc.render(train, prev / "gear_trains.png", view=(1, -0.9, 0.35))
    sc.render(train, prev / "gear_trains_rear.png", view=(1, 0, 0), size=(1200, 1200))
    # section on the centre line through the fan drive and the water pump
    whole = ("fan_shaft", "crankshaft", "piston", "fork_rod", "blade_rod", "water_pump_shaft", "centre_bevel")
    cut = [(p, m, c, 1.0, p.startswith(whole)) for p, m, c, _ in full if not p.startswith(("piston", "fork", "blade"))]
    sc.render(cut, prev / "section_centre.png", view=(0, 1, 0), clip=[((0, 0, 0), (0, -1, 0))], size=(1700, 1200),
              focus=(520, 0, 330), height=1250)
    # cross section through the pressure pump, seen from the flywheel
    x = ea.OP.pressure_x
    cut = [(p, m, c, 1.0, False) for p, m, c, _ in full]
    sc.render(cut, prev / "section_cross.png", view=(-1, 0, 0), clip=[((x, 0, 0), (1, 0, 0))], size=(1300, 1200),
              focus=(x, 0, 300), height=1260)


# -------------------------------------------------------------------- main --

def main(out_dir: Path, check: bool, render: bool, jobs: int) -> None:
    t0 = time.time()
    body_cache = out_dir / "engine_body" / "cache"
    if not (body_cache / "block.brep").exists():
        sys.exit("run build_engine_body.py first")
    out = out_dir / "engine_aux"
    parts_dir, prev, cache = out / "parts", out / "previews", out / "cache"
    for d in (parts_dir, prev, cache):
        d.mkdir(parents=True, exist_ok=True)
    with get_context("spawn").Pool(jobs) as pool:
        vol = dict(pool.imap_unordered(make, [(n, str(parts_dir), str(cache)) for n in ea.PARTS], 1))
    shapes = {n: import_brep(str(cache / f"{n}.brep")) for n in ea.PARTS}
    shapes |= {f.stem: import_brep(str(f)) for f in body_cache.glob("*.brep")}
    print(f"{len(vol)} parts, {time.time() - t0:.0f} s", flush=True)

    inst = ea.assembly(0.0)
    count = {n: sum(1 for _, p, _ in inst if p == n) for n in ea.PARTS}
    mass = {n: vol[n] * 1e-9 * RHO[ea.PARTS[n][1]] for n in ea.PARTS}
    total = sum(mass[n] * count[n] for n in ea.PARTS)
    steel = en.P["materials"]
    m_body = sum(shapes[p].volume * 1e-9 * be.RHO[be.PARTS[p][1]] for _, p, _ in eb.assembly(0.0))
    m_crank = sum(shapes[p].volume * 1e-9 * (steel.aluminium_density if p == "piston" else steel.steel_density)
                  for _, p, _ in en.assembly(0.0))

    zero, one = ea.shaft_angles(0.0), ea.shaft_angles(1.0)
    ratio = {k: (one[k] - zero[k]) / (one["crank"] - zero["crank"]) for k in zero}
    data = {
        "units": "mm",
        "frame": "same as assembly_engine.json: X = crank axis (+X away from the flywheel), Z = up, "
                 "Y = side of cylinders 1-6 (right side of the vehicle)",
        "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
        "crank_angle_deg": 0.0,
        "speed_over_crank": {k: round(v, 6) for k, v in ratio.items()},
        "motion": "turning parts go round their own X axis at speed_over_crank x crank speed (sign included); "
                  "side_bevel is at the low fan speed, 1.5 times that at the high one; starters, starter shaft and chain stand still "
                  "while the engine runs; fuel_tappet follows its cam on the oil pump shaft along its X axis",
        "instances": [{"name": n, "part": p, "material": ea.PARTS[p][1], "matrix": m.round(4).tolist()} for n, p, m in inst],
    }
    (out / "assembly_engine_aux.json").write_text(json.dumps(data, indent=1), encoding="utf-8")

    if render:
        previews(shapes, prev)
        print(f"previews done {time.time() - t0:.0f} s", flush=True)
    fig = figures(shapes, vol)
    for a, b, c, d in fig:
        print(f"  {a}: {b:.4g} {c} ({d})")
    whole = total + m_body + m_crank
    print(f"mass: auxiliaries {total:.0f} kg + body {m_body:.0f} kg + crank mechanism {m_crank:.0f} kg = {whole:.0f} kg", flush=True)
    ck = checks(shapes, cache, body_cache, jobs) if check else None
    if ck:
        print(f"interference: {ck['pairs']} pairs, {len(ck['worst'])} overlaps, {time.time() - t0:.0f} s")
        for (a, b), (v, d, label, c) in sorted(ck["worst"].items(), key=lambda q: -q[1][0]):
            print(f"  {v:9.1f} mm3, mean depth {d:.2f} mm: {a} / {b} ({label}) at {c}")

    lines = ["# HL 230 auxiliaries build report", "", "## Checks against the sources", "",
             "| quantity | model | unit | source |", "|---|---|---|---|"]
    lines += [f"| {a} | {b:.4g} | {c} | {d} |" for a, b, c, d in fig]
    lines += ["", f"- mass: auxiliaries {total:.0f} kg, engine body {m_body:.0f} kg, crank mechanism {m_crank:.0f} kg, together {whole:.0f} kg. "
              "Sources: 1,250 kg (D 656/21), about 1,400 kg with starters, oil cooler, generator and fan drive, without oil and water (D 655/31c).",
              "", "## Shaft speeds over crank speed", "", "| shaft | ratio |", "|---|---|"]
    lines += [f"| {k} | {v:+.4f} |" for k, v in ratio.items()]
    lines += ["", "## Interference", ""]
    if ck:
        lines += [f"{ck['pairs']} pairs of neighbours: auxiliaries with each other and with the engine body and crank mechanism at crank angle 0, "
                  f"moving pairs at {ck['angles'] - 1} more crank angles, on meshes with {be.MESH_TOL} mm chord error. "
                  f"Overlaps deeper than {2 * be.MESH_TOL} mm:", ""]
        lines += [f"- {a} / {b}: {v:.1f} mm3, mean depth {d:.2f} mm ({label})" for (a, b), (v, d, label, _) in ck["worst"].items()] or ["- none"]
    else:
        lines.append("- not run (--no-check)")
    lines += ["", "## Masses", "", "| part | count | mass each (kg) | material |", "|---|---|---|---|"]
    lines += [f"| {n} | {count[n]} | {mass[n]:.2f} | {ea.PARTS[n][1]} |" for n in ea.PARTS]
    lines += ["", "## Parameters: engine_aux.yaml", "", "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
    for gname, group in ea.A.items():
        for key, prm in group.items():
            lines.append(f"| {gname} | {key} | {prm.value} | {prm.unit} | {prm.status} | {prm.source} |")
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"done {time.time() - t0:.0f} s")


if __name__ == "__main__":
    argv = sys.argv[1:]
    n = int(argv[argv.index("--jobs") + 1]) if "--jobs" in argv else 4
    pos = [a for i, a in enumerate(argv) if not a.startswith("--") and (i == 0 or argv[i - 1] != "--jobs")]
    main(Path(pos[0]) if pos else Path("out"), "--no-check" not in argv, "--no-render" not in argv, n)
