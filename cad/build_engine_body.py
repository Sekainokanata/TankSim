"""Build the HL 230 around its crank mechanism: block, heads, valve train,
timing gears, flywheel, damper, manifolds. Checks and previews.

usage: python build_engine_body.py [output_dir] [--no-check] [--jobs N]
needs vtk (previews) and manifold3d (overlap test) besides build123d

Writes into output_dir/engine_body:
  parts/<part>.step / .glb     one file per part (_L / _R = mirrored variants)
  assembly_engine_body.json    every instance with its 4x4 transform (mm) at
                               crank angle 0; same frame as assembly_engine.json
  valve_train.csv              valve lift and rocker angle of all 12 cylinders
                               for every 1 deg of crank angle over 720 deg
  previews/*.png
  report.md                    masses, checks and the provenance of every
                               parameter
"""
from __future__ import annotations

import csv
import json
import sys
import time
from itertools import combinations
from math import degrees, pi
from multiprocessing import get_context
from pathlib import Path

import numpy as np
from build123d import Cylinder, Pos, export_brep, export_step, import_brep

from build import place
from glb import export_gltf
from tiger_cad import engine as en
from tiger_cad import engine_body as eb
from tiger_cad import valvetrain as vt

M = eb.B["materials"]
RHO = {"iron": M.iron_density, "steel": M.steel_density, "alu": M.aluminium_density}
RGB = {"block": (0.45, 0.50, 0.47), "head": (0.55, 0.60, 0.56), "cover": (0.72, 0.73, 0.74),
       "steel": (0.62, 0.62, 0.64), "gear": (0.72, 0.62, 0.36), "cam": (0.80, 0.52, 0.28),
       "rocker": (0.36, 0.50, 0.68), "valve": (0.72, 0.36, 0.32), "spring": (0.35, 0.35, 0.38),
       "alu": (0.76, 0.76, 0.78), "exhaust": (0.52, 0.36, 0.28), "crank": (0.66, 0.60, 0.50)}

# part: (function, material, colour)
PARTS = {
    "block": (eb.block, "iron", "block"),
    "oil_pan": (eb.oil_pan, "alu", "alu"),
    "liner": (eb.liner, "iron", "steel"),
    "main_bearing": (eb.main_bearing, "steel", "steel"),
    "head_L": (lambda: eb.head("left"), "iron", "head"),
    "head_R": (lambda: eb.head("right"), "iron", "head"),
    "head_cover_L": (lambda: eb.head_cover("left"), "alu", "cover"),
    "head_cover_R": (lambda: eb.head_cover("right"), "alu", "cover"),
    "head_bolt": (eb.head_bolt, "steel", "steel"),
    "camshaft_L": (lambda: eb.camshaft("left"), "steel", "cam"),
    "camshaft_R": (lambda: eb.camshaft("right"), "steel", "cam"),
    "pedestal": (eb.pedestal, "iron", "head"),
    "rocker_shaft": (eb.rocker_shaft, "steel", "steel"),
    "rocker_intake": (lambda: eb.rocker("intake"), "steel", "rocker"),
    "rocker_exhaust": (lambda: eb.rocker("exhaust"), "steel", "rocker"),
    "rocker_bush": (eb.rocker_bush, "steel", "gear"),
    "rocker_roller": (eb.rocker_roller, "steel", "steel"),
    "valve_intake": (lambda: eb.valve("intake"), "steel", "valve"),
    "valve_exhaust": (lambda: eb.valve("exhaust"), "steel", "valve"),
    "guide_intake": (lambda: eb.valve_guide("intake"), "iron", "steel"),
    "guide_exhaust": (lambda: eb.valve_guide("exhaust"), "iron", "steel"),
    "retainer_intake": (lambda: eb.retainer("intake"), "steel", "steel"),
    "retainer_exhaust": (lambda: eb.retainer("exhaust"), "steel", "steel"),
    "spring_outer": (lambda: eb.spring("outer"), "steel", "spring"),
    "spring_inner": (lambda: eb.spring("inner"), "steel", "spring"),
    "crank_gear": (eb.crank_gear, "steel", "gear"),
    "large_idler": (eb.large_idler, "steel", "gear"),
    "large_idler_axle": (eb.large_idler_axle, "steel", "steel"),
    "cam_idler": (eb.cam_idler, "steel", "gear"),
    "cam_gear": (eb.cam_gear, "steel", "gear"),
    "flywheel": (eb.flywheel, "steel", "crank"),
    "damper": (eb.damper, "steel", "crank"),
    "intake_manifold": (eb.intake_manifold, "alu", "alu"),
    "carburettor": (eb.carburettor, "alu", "alu"),
    "exhaust_closed_L": (lambda: eb.exhaust_manifold("closed", "left"), "iron", "exhaust"),
    "exhaust_closed_R": (lambda: eb.exhaust_manifold("closed", "right"), "iron", "exhaust"),
    "exhaust_outlet_L": (lambda: eb.exhaust_manifold("outlet", "left"), "iron", "exhaust"),
    "exhaust_outlet_R": (lambda: eb.exhaust_manifold("outlet", "right"), "iron", "exhaust"),
}
SLOW_FIRST = ("head_L", "head_R", "large_idler", "block", "intake_manifold")

CRANK_PARTS = {"crankshaft": en.crankshaft, "fork_rod": en.fork_rod, "blade_rod": en.blade_rod,
               "piston": en.piston, "piston_pin": en.piston_pin}


def make(job):
    name, parts_dir, cache = job
    shape = PARTS[name][0]() if name in PARTS else CRANK_PARTS[name]()
    assert shape.is_valid, name
    export_brep(shape, f"{cache}/{name}.brep")
    if name in PARTS:
        export_step(shape, f"{parts_dir}/{name}.step")
        export_gltf(shape, f"{parts_dir}/{name}.glb", binary=True, linear_deflection=0.2,
                    angular_deflection=0.25)
    return name, shape.volume


# ------------------------------------------------------------------ checks --

def compression(shapes) -> dict:
    """Clearance volume of one cylinder at TDC from the solids."""
    r, deck = en.EN.bore / 2, eb.BK.deck_height
    s = max(en.slider(a, 0, "left").piston_s for a in np.arange(25, 35, 0.25))
    v = eb.chamber() + Pos(0, 0, -30) * Cylinder(r, 30, align=eb.MIN)
    v = v - Pos(0, 0, s - deck) * shapes["piston"]
    v = max(v.solids(), key=lambda q: q.center().Z)     # without the ring grooves below
    v = v & Pos(0, 0, s - deck + en.PI.compression_height - 0.5) * Cylinder(r, 100, align=eb.MIN)
    for kind in ("intake", "exhaust"):
        g = vt.geo(kind)
        m = np.eye(4)
        m = eb.spin(m, np.arctan2(-g.axis[0], g.axis[1]))
        m[:3, 3] = (0, *g.face)
        v = v - place(shapes[f"valve_{kind}"], m)
    vc = v.volume
    vh = pi * r * r * en.EN.stroke
    return {"clearance_cm3": vc / 1e3, "swept_cm3": vh / 1e3, "ratio": (vh + vc) / vc}


MESH_TOL = 0.03   # mm, chord error of the meshes used for the overlap test
_S: dict = {}


def _solid_mesh(shape):
    """Watertight mesh of a part (one manifold per solid, joined)."""
    from manifold3d import Manifold, Mesh
    out = Manifold()
    for s in shape.solids():
        verts, tris = s.tessellate(MESH_TOL, 0.12)
        v, t = np.array([(p.X, p.Y, p.Z) for p in verts]), np.array(tris)
        for digits in (4, 3, 2):            # weld the faces along their common edges
            _, first, idx = np.unique(v.round(digits), axis=0, return_index=True, return_inverse=True)
            w = idx.ravel()[t]
            w = w[(w[:, 0] != w[:, 1]) & (w[:, 1] != w[:, 2]) & (w[:, 2] != w[:, 0])]
            m = Mesh(v[first].astype(np.float32), w.astype(np.uint32))
            try:
                q = Manifold(m)
                break
            except Exception:
                m.merge()
                try:
                    q = Manifold(m)
                    break
                except Exception:
                    q = None
        assert q is not None, "mesh is not watertight"
        assert abs(q.volume() / s.volume - 1) < 0.01, (q.volume(), s.volume)
        out = q if out.is_empty() else out + q
    return out


def _load(cache):
    _S["cache"] = cache


def _part(name):
    if name not in _S:
        _S[name] = _solid_mesh(import_brep(f"{_S['cache']}/{name}.brep"))
    return _S[name]


def _overlap(job):
    """Overlap volumes (mm3) of the listed pairs; bodies are placed once."""
    label, bodies, pairs = job
    placed = {n: _part(bodies[n][0]).transform(np.array(bodies[n][1])[:3]) for n in {x for p in pairs for x in p}}
    box = {n: np.array(m.bounding_box()) for n, m in placed.items()}
    out = []
    for a, b in pairs:
        if (box[a][:3] > box[b][3:]).any() or (box[b][:3] > box[a][3:]).any():
            continue
        c = placed[a] ^ placed[b]
        # depth: overlap volume over half its surface = mean thickness
        if c.is_empty() or c.volume() < 0.5:
            continue
        depth = 2 * c.volume() / c.surface_area()
        if depth > 2 * MESH_TOL:
            q = np.array(c.bounding_box())
            out.append((label, a, b, c.volume(), tuple((q[:3] + q[3:]) / 2), depth))
    return out


BIG = ("block", "head_", "oil_pan", "intake_manifold", "exhaust_", "crankshaft")


def bodies_at(theta: float, window) -> dict:
    """Instances of the engine that reach into the window (x0, x1)."""
    x0, x1 = window
    inst = eb.assembly(theta) + en.assembly(theta)
    out = {}
    for n, p, m in inst:
        big = p.startswith(BIG) and p != "head_bolt"
        half = 0 if big else {"main_bearing": 21, "liner": 70}.get(p, 60)
        if not big and p not in ("camshaft_L", "camshaft_R", "rocker_shaft") and not (
                x0 - half < m[0, 3] < x1 + half):
            continue
        out[n] = (p, m.tolist())
    return out


def _kind(n: str) -> str:
    return n.rstrip("0123456789")


# pairs that touch or are pressed together by design
MATED = [("spring_", "spring_"), ("large_idler", "large_idler_axle"), ("crankshaft", "crank_gear")]


def checks(cache, jobs: int) -> dict:
    """Static overlaps of the whole section of cylinders 1/7 and of the gear
    end, and a sweep over 720 deg of everything that moves there."""
    todo = []
    moving = ("valve_", "retainer_", "spring_", "rocker_", "camshaft_", "piston", "fork_rod", "blade_rod", "crankshaft",
              "cam_gear", "cam_idler", "crank_gear", "large_idler", "damper", "flywheel")
    win = (-15.0, en.EN.cylinder_pitch + 5.0)
    end = (eb.X_END - 12.0, eb.X_CASE + 20)

    def add(label, bodies, only_moving):
        pairs = []
        for a, b in combinations(bodies, 2):
            pa, pb = bodies[a][0], bodies[b][0]
            if any((pa.startswith(p) and pb.startswith(q)) or (pb.startswith(p) and pa.startswith(q))
                   for p, q in MATED):
                continue
            ma, mb = pa.startswith(moving) and pa != "rocker_shaft", pb.startswith(moving) and pb != "rocker_shaft"
            if only_moving and not (ma or mb):
                continue
            pairs.append((a, b))
        todo.append((label, bodies, pairs))

    add("cyl 1/7, 0 deg", bodies_at(0.0, win), False)
    add("gear end, 0 deg", bodies_at(0.0, end), False)
    for a in range(20, 720, 20):
        b = bodies_at(float(a), win)
        # one cylinder of each bank, and the parts that carry it
        b = {n: v for n, v in b.items() if not n.startswith(("intake_manifold", "exhaust_", "oil_pan", "head_bolt", "guide_"))}
        add(f"{a} deg", b, True)
    for a in (1.1, 2.3, 3.7, 5.2):
        b = {n: v for n, v in bodies_at(a, end).items()
             if v[0] in ("crank_gear", "large_idler", "cam_idler", "cam_gear")}
        add(f"gears, {a} deg", b, True)
    with get_context("spawn").Pool(jobs, _load, (str(cache),)) as pool:
        found = [r for rs in pool.imap_unordered(_overlap, todo, 1) for r in rs]
    worst: dict = {}
    for label, a, b, v, c, d in found:
        k = tuple(sorted((_kind(a), _kind(b))))
        if v > worst.get(k, (0,))[0]:
            worst[k] = (v, label, a, b, c, d)
    return {"jobs": len(todo), "pairs": sum(len(t[2]) for t in todo), "worst": worst}


def analytic(shapes) -> dict:
    out = {}
    g = eb.GE
    out["cam speed / crank speed"] = g.crank_teeth / g.idler_teeth * g.idler_cam_teeth / g.cam_teeth
    out["exhaust valve open at BDC (mm), book 4.2-4.6"] = vt.lift("exhaust", 180.0)
    for k in ("intake", "exhaust"):
        out[f"{k} cam pressure angle at rest (deg)"] = vt.pressure_angle(k)
        a = [degrees(vt.rocker_angle(k, vt.arm_lift(k, p))) for p in range(720)]
        out[f"{k} rocker swing (deg)"] = max(a, key=abs)
        out[f"{k} cam profile error (mm)"] = max(vt.profile_error(k, c) for c in (1, 7))
    # valve and piston: smallest gap along the bore near the gas-exchange TDC
    crown0 = eb.BK.deck_height
    for k in ("intake", "exhaust"):
        q = vt.geo(k)
        u, f = np.array(q.axis), np.array(q.face)
        low = f[1] - q.head / 2 * abs(u[0])
        gap = 1e9
        for p in np.arange(300, 421, 2.0):
            s = en.slider(vt.firing()[1] + p, 0, "left").piston_s + en.PI.compression_height
            gap = min(gap, crown0 + low - vt.lift(k, p) * u[1] - s)
        out[f"{k} valve to piston crown, smallest gap (mm)"] = gap
    return out


# ---------------------------------------------------------------- previews --

def previews(shapes, prev_dir: Path) -> None:
    from tiger_cad.preview import Scene
    every = {n: v[2] for n, v in PARTS.items()} | {n: "crank" for n in CRANK_PARTS} | {"piston": "alu"}
    sc = Scene({k: shapes[k] for k in every}, 0.4)
    inst = eb.assembly(0.0) + en.assembly(0.0)
    item = lambda p, m, alpha=1.0, whole=False: (p, m, RGB[every[p]], alpha, whole)
    full = [item(p, m) for _, p, m in inst]
    sc.render(full, prev_dir / "engine_34.png", view=(1.0, 1.3, 0.75))
    sc.render(full, prev_dir / "engine_34_flywheel.png", view=(-1.0, 1.2, 0.6))
    # section through cylinders 3 and 9, seen from the flywheel towards +X
    solid_round = ("crankshaft", "valve_", "rocker", "spring_", "retainer_", "fork", "blade", "piston", "camshaft")
    x = eb.CYL_X[2]
    cut = [item(p, m, 1.0, p.startswith(solid_round) and x - 60 < m[0, 3] < x + 90 and p != "rocker_shaft")
           for _, p, m in inst]
    sc.render(cut, prev_dir / "section_cross.png", view=(-1, 0, 0), clip=[((x, 0, 0), (1, 0, 0))],
              size=(1200, 1200), focus=(x, 0, 250), height=960)
    # lengthwise section of the left bank
    t, h = vt.bank_vectors("left")
    whole = ("crankshaft", "camshaft_L", "fork", "blade", "piston")
    cut = [item(p, m, 1.0, p.startswith(whole)) for n, p, m in inst
           if not (n.endswith("_R") or "_R" in n) and not (p.startswith(("piston", "blade", "liner", "valve", "rocker", "spring", "retainer", "guide"))
                                                           and n[-2:].isdigit() and int(n[-2:]) > 6)
           and not p.startswith(("intake_manifold", "carb", "exhaust"))]
    sc.render(cut, prev_dir / "section_bank.png", view=tuple(t), up=tuple(h),
              clip=[((0, 0, 0), tuple(-t))], size=(1600, 1100), focus=tuple(np.array([420, 0, 0]) + 230 * h), height=950)
    # valve train alone
    keep = ("camshaft", "rocker", "valve", "spring", "retainer", "crank_gear", "large_idler", "cam_", "crankshaft", "piston", "fork", "blade")
    only = [item(p, m) for _, p, m in inst if p.startswith(keep)]
    sc.render(only, prev_dir / "moving_parts.png", view=(1.0, 1.0, 0.45))
    sc.render(only, prev_dir / "gear_train.png", view=(1, 0, 0), size=(1100, 1100))
    pair = [item(p, m) for n, p, m in inst if p.startswith(keep[:5]) and "_R" not in n and
            (p == "camshaft_L" or p == "rocker_shaft" or 0 < m[0, 3] < 300) and not (n[-2:].isdigit() and int(n[-2:]) > 6)]
    sc.render(pair, prev_dir / "valve_train.png", view=(-0.7, 1.0, 0.5), focus=tuple(np.array([140, 0, 0]) + 540 * h + 20 * t), height=330)


# -------------------------------------------------------------------- main --

def main(out_dir: Path, check: bool, jobs: int) -> None:
    t0 = time.time()
    out_dir = out_dir / "engine_body"
    parts_dir, prev_dir, cache = out_dir / "parts", out_dir / "previews", out_dir / "cache"
    for d in (parts_dir, prev_dir, cache):
        d.mkdir(parents=True, exist_ok=True)
    names = sorted([*PARTS, *CRANK_PARTS], key=lambda n: n not in SLOW_FIRST)
    with get_context("spawn").Pool(jobs) as pool:
        vol = dict(pool.imap_unordered(make, [(n, str(parts_dir), str(cache)) for n in names], 1))
    shapes = {n: import_brep(str(cache / f"{n}.brep")) for n in names}
    print(f"parts done {time.time() - t0:.0f} s", flush=True)

    inst = eb.assembly(0.0)
    count = {n: sum(1 for _, p, _ in inst if p == n) for n in PARTS}
    mass = {n: vol[n] * 1e-9 * RHO[PARTS[n][1]] for n in PARTS}
    total = sum(mass[n] * count[n] for n in PARTS)
    steel = en.P["materials"]
    m_crank = sum(vol[p] * 1e-9 * (steel.aluminium_density if p == "piston" else steel.steel_density)
                  for _, p, _ in en.assembly(0.0))

    data = {
        "units": "mm",
        "frame": "same as assembly_engine.json: X = crank axis (+X away from the flywheel), Z = up, "
                 "Y = side of cylinders 1-6 (right side of the vehicle)",
        "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
        "crank_angle_deg": 0.0,
        "motion": {
            "crank_gear, flywheel, damper": "turn with the crank",
            "large_idler": f"-{eb.GE.crank_teeth}/{eb.GE.idler_teeth} x crank angle",
            "cam_idler": f"{eb.GE.crank_teeth}/{eb.GE.idler_teeth} x {eb.GE.idler_cam_teeth}/{eb.GE.cam_idler_teeth} x crank angle",
            "camshaft, cam_gear": "-1/2 x crank angle",
            "valve, retainer": "valve_train.csv lift, along -Z of the part",
            "rocker": "valve_train.csv angle, about +X of the bank frame at the rocker shaft axis; "
                      "the roller goes round the same axis",
            "springs": "scale along Z: (closed length - lift) / closed length; the matrices here already "
                       "hold it for the valves that are open at crank angle 0",
        },
        "instances": [{"name": n, "part": p, "material": PARTS[p][1], "matrix": m.round(4).tolist()}
                      for n, p, m in inst],
    }
    (out_dir / "assembly_engine_body.json").write_text(json.dumps(data, indent=1), encoding="utf-8")

    cyls = range(1, 13)
    with open(out_dir / "valve_train.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["crank_deg"] + [f"{q}_{k[:2]}_{c:02d}_{u}" for q, u in (("lift", "mm"), ("rocker", "deg"))
                                    for k in ("intake", "exhaust") for c in cyls])
        for a in range(720):
            row = [a]
            row += [round(vt.lift(k, vt.phase(c, a)), 4) for k in ("intake", "exhaust") for c in cyls]
            row += [round(degrees(vt.rocker_angle(k, vt.arm_lift(k, vt.phase(c, a)))), 4)
                    for k in ("intake", "exhaust") for c in cyls]
            w.writerow(row)

    previews(shapes, prev_dir)
    print(f"previews done {time.time() - t0:.0f} s", flush=True)

    comp = compression(shapes)
    ana = analytic(shapes)
    print("compression", {k: round(v, 2) for k, v in comp.items()}, flush=True)
    for k, v in ana.items():
        print(f"  {k}: {v:.4g}")
    print(f"mass: body {total:.0f} kg + crank mechanism {m_crank:.0f} kg", flush=True)
    ck = checks(cache, jobs) if check else None
    if ck:
        print(f"interference: {ck['pairs']} pairs, {len(ck['worst'])} overlaps, {time.time() - t0:.0f} s")
        for k, v in sorted(ck["worst"].items(), key=lambda q: -q[1][0]):
            print(f"  {v[0]:9.1f} mm3, mean depth {v[5]:.2f} mm: {v[2]} / {v[3]} ({v[1]}) at {[round(c) for c in v[4]]}")

    lines = ["# HL 230 engine body build report", "", "## Masses", "",
             "| part | count | mass each (kg) | material |", "|---|---|---|---|"]
    lines += [f"| {n} | {count[n]} | {mass[n]:.2f} | {PARTS[n][1]} |" for n in PARTS]
    lines += ["", f"- body {total:.0f} kg, crank mechanism {m_crank:.0f} kg, together {total + m_crank:.0f} kg. "
              "Sources give 1,250 kg and about 1,400 kg for the engine; the auxiliaries (fan drive, pumps, "
              "magnetos, starter, generator, air filters) are in build_engine_aux.py.", "",
              "## Compression ratio from the solids", "",
              f"- clearance volume {comp['clearance_cm3']:.1f} cm3, swept volume {comp['swept_cm3']:.1f} cm3, "
              f"ratio {comp['ratio']:.2f} (source: 6.8)", "", "## Gears and valve train", ""]
    lines += [f"- {k}: {v:.4g}" for k, v in ana.items()]
    if ck:
        lines += ["", "## Interference", "",
                  f"Section of cylinders 1 and 7 and the gear end, {ck['pairs']} pairs, crank angle every 20 deg "
                  f"over 720 deg, on meshes with {MESH_TOL} mm chord error. Overlaps deeper than {2 * MESH_TOL} mm:", ""]
        lines += [f"- {v[2]} / {v[3]}: {v[0]:.1f} mm3, mean depth {v[5]:.2f} mm ({v[1]})" for v in ck["worst"].values()] or ["- none"]
    lines += ["", "## Parameters: engine_body.yaml", "",
              "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
    for gname, group in eb.B.items():
        for key, prm in group.items():
            lines.append(f"| {gname} | {key} | {prm.value} | {prm.unit} | {prm.status} | {prm.source} |")
    (out_dir / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"done {time.time() - t0:.0f} s")


if __name__ == "__main__":
    argv = sys.argv[1:]
    n = int(argv[argv.index("--jobs") + 1]) if "--jobs" in argv else 4
    pos = [a for i, a in enumerate(argv) if not a.startswith("--") and (i == 0 or argv[i - 1] != "--jobs")]
    main(Path(pos[0]) if pos else Path("out"), "--no-check" not in argv, n)
