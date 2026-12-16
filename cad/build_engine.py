"""Build the HL 230 crank mechanism: parts, assembly, kinematics, checks.

usage: python build_engine.py [output_dir] [--no-check]

Writes into output_dir/engine:
  parts/<part>.step / .glb   crankshaft, fork_rod, blade_rod, piston, piston_pin
  assembly_engine.json       every instance with its 4x4 transform (mm) at
                             crank angle 0 (pin 1 and 6 up), and the rules to
                             move them for any crank angle
  kinematics.csv             piston travel and rod angle of all 12 cylinders
                             for every 1 deg of crank angle over 720 deg, with
                             the firing cylinder
  previews/*.png
  report.md                  masses, inertia, firing check, interference
                             sweep and the provenance of every parameter
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np
from build123d import export_gltf, export_step
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from build import COLORS, place, render, transformed, triangles
from tiger_cad import engine as en

STEEL = en.P["materials"].steel_density
ALU = en.P["materials"].aluminium_density
COLORS = dict(COLORS, alu=(0.75, 0.75, 0.78))


def inertia_x(shape, density: float) -> float:
    """Moment of inertia about the X axis through the origin, kg m^2."""
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    m = props.MatrixOfInertia()  # about the centre of mass, density 1, mm^5
    c = props.CentreOfMass()
    ixx = m.Value(1, 1) + props.Mass() * (c.Y() ** 2 + c.Z() ** 2)
    return ixx * density * 1e-15


def centre_of_mass(shape) -> np.ndarray:
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    c = props.CentreOfMass()
    return np.array([c.X(), c.Y(), c.Z()])


def main(out_dir: Path, check: bool = True) -> None:
    out_dir = out_dir / "engine"
    parts_dir, prev_dir = out_dir / "parts", out_dir / "previews"
    parts_dir.mkdir(parents=True, exist_ok=True)
    prev_dir.mkdir(parents=True, exist_ok=True)

    parts = {
        "crankshaft": (en.crankshaft(), "steel", STEEL),
        "fork_rod": (en.fork_rod(), "steel", STEEL),
        "blade_rod": (en.blade_rod(), "steel", STEEL),
        "piston": (en.piston(), "alu", ALU),
        "piston_pin": (en.piston_pin(), "steel", STEEL),
    }
    masses, tris = {}, {}
    for name, (shape, mat, rho) in parts.items():
        assert shape.is_valid, name
        export_step(shape, str(parts_dir / f"{name}.step"))
        export_gltf(shape, str(parts_dir / f"{name}.glb"), binary=True,
                    linear_deflection=0.2, angular_deflection=0.2)
        masses[name] = en.mass_kg(shape, rho)
        tris[name] = triangles(shape, tol=1.0)
        render([(tris[name], COLORS[mat])], prev_dir / f"{name}.png", name)
        print(f"{name:12s} {masses[name]:7.2f} kg", flush=True)

    crank_shape = parts["crankshaft"][0]
    i_crank = inertia_x(crank_shape, STEEL)
    unbalance = centre_of_mass(crank_shape)

    # ---- firing order ----------------------------------------------------
    fc = en.firing_check()
    print("firing check max error (deg):", fc["max_error_deg"], flush=True)

    # ---- assembly at crank angle 0 ---------------------------------------
    inst = en.assembly(0.0)
    mats = {n: parts[n][1] for n in parts}
    data = {
        "units": "mm",
        "frame": "X = crank axis (+X away from the flywheel), Z = up, Y = side of "
                 "cylinders 1-6; origin = crank axis at the flywheel-end disc",
        "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
        "crank_angle_deg": 0.0,
        "rotation": "crank turns about -X (right-hand rule); see engine.py ROTATION",
        "motion": "use kinematics.csv: piston and piston pin slide along the bore by "
                  "piston_s; rod frame = big end on the crankpin, +Z towards the "
                  "piston pin",
        "firing_deg": {str(k): v for k, v in sorted(fc["firing_deg"].items())},
        "instances": [{"name": n, "part": p, "material": mats[p],
                       "matrix": m.round(4).tolist()} for n, p, m in inst],
    }
    (out_dir / "assembly_engine.json").write_text(json.dumps(data, indent=1), encoding="utf-8")

    # ---- kinematics table ------------------------------------------------
    fire_at = {round(v) % 720: k for k, v in fc["firing_deg"].items()}
    with open(out_dir / "kinematics.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        cyls = list(range(1, 13))
        w.writerow(["crank_deg"] + [f"s_{c:02d}_mm" for c in cyls]
                   + [f"rod_{c:02d}_deg" for c in cyls] + ["firing_cyl"])
        for a in range(720):
            row_s, row_r = [], []
            for c in cyls:
                t, side = (c - 1, "left") if c <= 6 else (c - 7, "right")
                st = en.slider(a, t, side)
                row_s.append(round(st.piston_s, 3))
                row_r.append(round(np.degrees(st.rod_angle), 3))
            w.writerow([a] + row_s + row_r + [fire_at.get(a, "")])

    # ---- previews --------------------------------------------------------
    sets = [(transformed(tris[p], m), COLORS[mats[p]]) for _, p, m in inst]
    render(sets, prev_dir / "crank_mechanism_34.png", "HL 230 crank mechanism (crank 0 deg)",
           elev=20, azim=-60)
    render(sets, prev_dir / "crank_mechanism_end.png", "view along the crank axis",
           elev=0, azim=0, ortho=True)

    # ---- interference sweep (throw 1: both rods, both pistons, crank) ---
    sweep = []
    if check:
        fork_side = str(en.EN.fork_rod_bank)
        for a in range(0, 360, 15):
            crank = place(crank_shape, en.crank_matrix(a))
            bodies = {}
            for side in ("left", "right"):
                st = en.slider(a, 0, side)
                rod = "fork_rod" if side == fork_side else "blade_rod"
                bodies[f"{rod}"] = place(parts[rod][0], en.rod_matrix(st, side))
                bodies[f"piston_{side}"] = place(parts["piston"][0], en.piston_matrix(st, side))
            pairs = [("fork_rod", "blade_rod")] + [(k, "crank") for k in bodies]
            pairs += [("piston_left", "piston_right")]
            res = {}
            for p1, p2 in pairs:
                b1 = bodies[p1]
                b2 = crank if p2 == "crank" else bodies[p2]
                res[f"{p1}/{p2}"] = (b1 & b2).volume
            sweep.append((a, res))
        worst = {}
        for _, res in sweep:
            for k, v in res.items():
                worst[k] = max(worst.get(k, 0.0), v)
        print("interference (max over 0..345 deg, mm3):",
              {k: round(v) for k, v in worst.items()}, flush=True)

    # ---- report ----------------------------------------------------------
    r = en.crank_radius()
    m_rec = 2 * (masses["piston"] + masses["piston_pin"])
    lines = ["# HL 230 crank mechanism build report", "", "## Masses", "",
             "| part | mass (kg) |", "|---|---|"]
    lines += [f"| {k} | {v:.2f} |" for k, v in masses.items()]
    lines += ["", f"- crankshaft inertia about its axis: {i_crank:.3f} kg m2",
              f"- crankshaft centre of mass off the axis: {np.hypot(*unbalance[1:]):.2f} mm",
              f"- reciprocating mass per throw (2 pistons + pins, rods excluded): {m_rec:.2f} kg",
              f"- crank radius {r} mm, rod length {en.RD.length} mm, "
              f"lambda = r/l = {r / en.RD.length:.3f}", "",
              "## Firing order check", "",
              f"- max error between the firing order and geometric TDC: {fc['max_error_deg']} deg",
              "- firing angle (deg, 0..720) per cylinder: "
              + ", ".join(f"{k}: {v:.0f}" for k, v in sorted(fc["firing_deg"].items()))]
    if check:
        lines += ["", "## Interference sweep (throw 1, every 15 deg, overlap mm3)", "",
                  "| crank deg | " + " | ".join(sweep[0][1].keys()) + " |",
                  "|---|" + "---|" * len(sweep[0][1])]
        for a, res in sweep:
            lines.append(f"| {a} | " + " | ".join(f"{v:.0f}" for v in res.values()) + " |")
    lines += ["", "## Parameters: engine.yaml", "",
              "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
    for gname, group in en.P.items():
        for key, prm in group.items():
            lines.append(f"| {gname} | {key} | {prm.value} | {prm.unit} | {prm.status} | {prm.source} |")
    (out_dir / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    main(Path(args[0]) if args else Path("out"), check="--no-check" not in sys.argv)
