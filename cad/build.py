"""Build the running gear parts and the layouts of both sides, export, preview.

usage: python build.py [output_dir] [--no-check]

Writes into output_dir:
  parts/<mesh>.step   exact solids (for FEM/BEM meshing)
  parts/<mesh>.glb    meshes for Blender / Unreal (glTF, metres)
  previews/*.png      quick renders of each part and of the assembly
  assembly_left.json  every part instance of the left running gear with
                      its 4x4 transform (mm) and material
  assembly_right.json the same for the right side, in the same frame
  report.md           masses, layout results, interference checks and the
                      provenance of every parameter used
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from build123d import Location, Plane, export_step  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

from glb import export_gltf  # noqa: E402
from tiger_cad import layout as lo  # noqa: E402
from tiger_cad import running_gear as rg  # noqa: E402

STEEL = rg.P["materials"].steel_density
RUBBER = rg.P["materials"].rubber_density
COLORS = {"steel": (0.62, 0.6, 0.5), "track_steel": (0.42, 0.38, 0.34),
          "rubber": (0.18, 0.18, 0.18)}


def triangles(shape, tol=1.0):
    verts, tris = shape.tessellate(tol, 0.3)
    v = np.array([(p.X, p.Y, p.Z) for p in verts])
    return v[np.array(tris)]


def render(tri_sets, path: Path, title: str, elev=22, azim=-58, ortho=False):
    """tri_sets: list of (triangles (n,3,3), rgb)."""
    fig = plt.figure(figsize=(9, 6), dpi=110)
    ax = fig.add_subplot(projection="3d")
    if ortho:
        ax.set_proj_type("ortho")
    light = np.array([0.4, 0.5, 0.75])
    light /= np.linalg.norm(light)
    allpts = []
    for tri, base in tri_sets:
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        shade = 0.35 + 0.65 * np.abs(n @ light)
        fc = np.clip(shade[:, None] * np.array(base)[None, :], 0, 1)
        ax.add_collection3d(Poly3DCollection(tri, facecolors=fc, edgecolors="none"))
        allpts.append(tri.reshape(-1, 3))
    pts = np.vstack(allpts)
    mid = (pts.max(0) + pts.min(0)) / 2
    r = (pts.max(0) - pts.min(0)).max() / 2
    ax.set_xlim(mid[0] - r, mid[0] + r)
    ax.set_ylim(mid[1] - r, mid[1] + r)
    ax.set_zlim(mid[2] - r, mid[2] + r)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def transformed(tri: np.ndarray, m: np.ndarray) -> np.ndarray:
    flat = tri.reshape(-1, 3)
    out = flat @ m[:3, :3].T + m[:3, 3]
    return out.reshape(tri.shape)


def place(shape, m: np.ndarray):
    plane = Plane(origin=tuple(m[:3, 3]), x_dir=tuple(m[:3, 0]), z_dir=tuple(m[:3, 2]))
    return shape.moved(Location(plane))


def arm_sweep(lays: dict, arms: dict) -> dict:
    """Largest overlap (mm3) of neighbouring arms, each with its wheel between 100 mm down and 230 mm up."""
    angle0, length = np.radians(rg.SU.arm_static_angle), rg.SU.arm_length
    rises = [-100, -40, 0, 40, 80, 119, 160, 200, 230]
    out = {}
    for side, lay in lays.items():
        inst = {i.name: i for i in lay.instances if i.part.startswith("swing_arm")}

        def at(k, rise):
            i = inst[f"arm_{side}{k + 1}"]
            lead = 1.0 if lo.arm_pivot(k, side)[0] < lo.station_x(k) else -1.0
            a = lead * (np.arcsin(np.sin(angle0) - rise / length) - angle0)      # turn about +Y
            m = np.array([[np.cos(a), 0, np.sin(a), 0], [0, 1, 0, 0], [-np.sin(a), 0, np.cos(a), 0], [0, 0, 0, 1.0]])
            c = np.eye(4)
            c[0, 3], c[2, 3] = lo.arm_pivot(k, side)
            return place(arms[i.part], c @ m @ np.linalg.inv(c) @ np.asarray(i.matrix))
        for k in range(len(inst) - 1):
            out[f"{side}{k + 1}", f"{side}{k + 2}"] = max(
                [(at(k, r) & at(k + 1, 0)).volume for r in rises] + [(at(k, 0) & at(k + 1, r)).volume for r in rises] +
                [(at(k, r) & at(k + 1, q)).volume for r, q in ((-100, 119), (119, -100), (230, 119), (119, 230))])
    return out


def main(out_dir: Path, check: bool = True) -> None:
    parts_dir, prev_dir = out_dir / "parts", out_dir / "previews"
    parts_dir.mkdir(parents=True, exist_ok=True)
    prev_dir.mkdir(parents=True, exist_ok=True)

    wheel, tyre = rg.road_wheel()
    meshes = {
        "track_link": (rg.track_link(), "track_steel", STEEL),
        "sprocket": (rg.sprocket(), "steel", STEEL),
        "idler": (rg.idler(), "steel", STEEL),
        "road_wheel": (wheel, "steel", STEEL),
        "road_wheel_tyre": (tyre, "rubber", RUBBER),
        "torsion_bar": (rg.torsion_bar(), "steel", STEEL),
        "torsion_bar_end": (rg.torsion_bar(end_bar=True), "steel", STEEL),
    }
    for stub in lo.arm_stub_lengths():
        meshes[f"swing_arm_{stub}"] = (rg.swing_arm(stub), "steel", STEEL)

    masses, tris = {}, {}
    for name, (shape, mat, rho) in meshes.items():
        export_step(shape, str(parts_dir / f"{name}.step"))
        export_gltf(shape, str(parts_dir / f"{name}.glb"), binary=True,
                    linear_deflection=0.3, angular_deflection=0.3)
        masses[name] = rg.mass_kg(shape, rho)
        tris[name] = triangles(shape, tol=2.0)
        render([(tris[name], COLORS[mat])], prev_dir / f"{name}.png", name)
        print(f"{name:20s} {masses[name]:8.1f} kg", flush=True)

    # ---- layout: left, and the right side mirrored ------------------------
    frame_txt = ("X forward, Y left (outwards for the left track), Z up; origin: "
                 "first road wheel axle (X), centre of the left 520 mm track section (Y), "
                 "ground (Z). Both sides use this frame; the vehicle centre line is at "
                 f"Y = {lo.vehicle_centre_y()} mm")
    lays = {"L": lo.build_layout("L"), "R": lo.build_layout("R")}
    for side, fname in (("L", "assembly_left.json"), ("R", "assembly_right.json")):
        lay = lays[side]
        data = {"units": "mm", "frame": frame_txt,
                "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local)",
                "side": side, "notes": lay.notes,
                "instances": [i.as_dict() for i in lay.instances]}
        (out_dir / fname).write_text(json.dumps(data, indent=1), encoding="utf-8")
        print(f"layout {side}:", lay.notes, flush=True)

    # ---- previews ---------------------------------------------------------
    sets = {s_: [(transformed(tris[i.part], i.matrix), COLORS[i.material]) for i in lays[s_].instances]
            for s_ in lays}
    no_links = {s_: [t for t, i in zip(sets[s_], lays[s_].instances) if i.part != "track_link"]
                for s_ in lays}
    render(sets["L"], prev_dir / "assembly_left_side.png", "left running gear (side, from outside)",
           elev=0, azim=90, ortho=True)
    render(sets["L"], prev_dir / "assembly_left_34.png", "left running gear", elev=18, azim=60)
    render(no_links["L"], prev_dir / "assembly_left_no_track.png",
           "left running gear without track", elev=18, azim=60)
    render(sets["R"], prev_dir / "assembly_right_side.png", "right running gear (side, from outside)",
           elev=0, azim=-90, ortho=True)
    render(no_links["R"], prev_dir / "assembly_right_no_track.png",
           "right running gear without track", elev=18, azim=-60)
    bars_arms = [t for s_ in lays for t, i in zip(sets[s_], lays[s_].instances)
                 if i.part.startswith(("torsion_bar", "swing_arm"))]
    render(bars_arms, prev_dir / "suspension_both_top.png",
           "torsion bars and arms, both sides (from above)", elev=90, azim=-90, ortho=True)
    render(no_links["L"] + no_links["R"], prev_dir / "assembly_both_no_track.png",
           "both sides without track", elev=25, azim=35)

    # ---- interference checks --------------------------------------------
    checks, link_pairs, cross = {}, {}, []
    if check:
        link_shape = meshes["track_link"][0]
        for side, lay in lays.items():
            links = [i for i in lay.instances if i.part == "track_link"]
            placed_links = [place(link_shape, li.matrix) for li in links]
            res = []
            for inst in lay.instances:
                if inst.part not in ("sprocket", "idler", "road_wheel", "road_wheel_tyre"):
                    continue
                body = place(meshes[inst.part][0], inst.matrix)
                bb = body.bounding_box()
                vol = 0.0
                for li, pl in zip(links, placed_links):
                    c = li.matrix[:3, 3]
                    if bb.min.X - 150 < c[0] < bb.max.X + 150 and bb.min.Z - 150 < c[2] < bb.max.Z + 150:
                        vol += (body & pl).volume
                res.append((inst.name, vol))
            checks[side] = res
            link_pairs[side] = sum((placed_links[k] & placed_links[(k + 1) % len(links)]).volume
                                   for k in range(len(links)))
            print(f"interference {side}:", [(n, round(v)) for n, v in res if v > 1],
                  "links:", round(link_pairs[side]), flush=True)
        # torsion bars and arms of both sides: the bars cross the hull side by side
        susp = [(i.name, place(meshes[i.part][0], i.matrix)) for s_ in lays for i in lays[s_].instances
                if i.part.startswith(("torsion_bar", "swing_arm"))]
        boxes = [(n, sh, sh.bounding_box()) for n, sh in susp]
        for a_i in range(len(boxes)):
            for b_i in range(a_i + 1, len(boxes)):
                na, sa, ba = boxes[a_i]
                nb, sb, bb = boxes[b_i]
                if (ba.max.X < bb.min.X or bb.max.X < ba.min.X or ba.max.Y < bb.min.Y
                        or bb.max.Y < ba.min.Y or ba.max.Z < bb.min.Z or bb.max.Z < ba.min.Z):
                    continue
                if na.split("_")[-1][1:] == nb.split("_")[-1][1:] and na[-2] == nb[-2]:
                    continue  # an arm and its own bar are splined together
                cross.append((na, nb, (sa & sb).volume))
        swept = arm_sweep(lays, {k: v[0] for k, v in meshes.items() if k.startswith("swing_arm")})
        print("arms against their neighbours over the wheel travel:", [(*k, round(v)) for k, v in swept.items() if v > 1], flush=True)
        gap = min(abs(i.matrix[0, 3] - j.matrix[0, 3]) for i in lays["L"].instances
                  for j in lays["R"].instances
                  if i.part.startswith("torsion_bar") and j.part.startswith("torsion_bar"))
        print("bars/arms pairs with touching boxes:", len(cross),
              "overlap:", [(a_, b_, round(v)) for a_, b_, v in cross if v > 1],
              f"min left/right bar spacing {gap:.1f} mm", flush=True)

    # ---- report --------------------------------------------------------
    lines = ["# Running gear build report", "", "## Masses", "",
             "| mesh | mass (kg) |", "|---|---|"]
    lines += [f"| {k} | {v:.1f} |" for k, v in masses.items()]
    lines += ["", f"Sprocket pitch radius (pin circle): {rg.sprocket_pitch_radius():.1f} mm"]
    for side, title in (("L", "Left side layout"), ("R", "Right side layout (mirrored, trailing arms)")):
        lay = lays[side]
        pins = lay.track_pins
        lines += ["", f"## {title}", ""]
        lines += [f"- {k}: {v}" for k, v in lay.notes.items()]
        lines += [f"- track pins: {len(pins)}, lowest pin z = {pins[:, 1].min():.1f} mm"]
        pivots = [round(lo.arm_pivot(i, side)[0], 1) for i in range(int(lo.ST.count))]
        lines += [f"- arm pivot x (mm): {pivots}"]
        if check:
            lines += ["", f"### Interference with the track, {side} (overlap volume, mm3)", "",
                      "| part | overlap |", "|---|---|"]
            lines += [f"| {n} | {v:.0f} |" for n, v in checks[side]]
            lines += [f"| adjacent links (all pairs) | {link_pairs[side]:.0f} |"]
    if check:
        lines += ["", "## Torsion bars and arms, both sides", "",
                  f"- minimum fore-aft spacing between a left and a right bar: {gap:.1f} mm",
                  f"- pairs whose bounding boxes touch: {len(cross)}, "
                  f"total overlap {sum(v for *_, v in cross):.0f} mm3"]
    for fname, P in (("running_gear", rg.P), ("layout", lo.L)):
        lines += ["", f"## Parameters: {fname}.yaml", "",
                  "| group | name | value | unit | status | source |", "|---|---|---|---|---|---|"]
        for gname, group in P.items():
            for key, prm in group.items():
                lines.append(f"| {gname} | {key} | {prm.value} | {prm.unit} | {prm.status} | {prm.source} |")
    (out_dir / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    main(Path(args[0]) if args else Path("out"), check="--no-check" not in sys.argv)
