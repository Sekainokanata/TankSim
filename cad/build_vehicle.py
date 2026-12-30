"""Join the CAD assemblies of Tiger 131 into one vehicle for Blender and Unreal.

usage: python build_vehicle.py [output_dir]

Run build.py, build_engine.py, build_drivetrain.py, build_engine_body.py,
build_engine_aux.py, build_turret.py, build_engine_bay.py, build_propshaft.py, build_hull.py and build_fittings.py into the same output_dir first. Needs numpy and pyyaml only.

Writes output_dir/vehicle/looks.json (paint and materials as numbers, from params/looks.yaml) and
output_dir/vehicle/assembly_vehicle.json:
  nodes      the tree of the vehicle: groups, and the pivots of everything that
             turns or slides, each with its parent and its 4x4 frame
  meshes     every part once: glb file (relative to output_dir) and material, the name of its look
             (tiger_cad/looks.py; "camo+zone" and "zone" are split by face in Blender)
  instances  every part instance: node, mesh and 4x4 transform

All matrices are in mm in the vehicle frame (X forward, Y left, Z up, origin =
first road wheel axis, centre line, ground), row-major, column vectors. A pivot
frame has its Z axis along the axis of rotation (right-hand rule).
"""
from __future__ import annotations

import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np

from tiger_cad import looks
from tiger_cad.params import load as params


def mat4(m) -> np.ndarray:
    return np.array(m, float).reshape(4, 4)


def rigid(m: np.ndarray) -> np.ndarray:
    """Orthonormal again: the assemblies are written with 4 decimals. The engine springs
    keep their scale along the coil axis (columns stay orthogonal)."""
    out = m.copy()
    size = np.linalg.norm(m[:3, :3], axis=0)
    size[np.abs(size - 1) < 5e-4] = 1.0
    u, _, vt = np.linalg.svd(m[:3, :3] / np.linalg.norm(m[:3, :3], axis=0))
    out[:3, :3] = (u @ vt) * size
    return out


def pivot(origin, axis) -> np.ndarray:
    z = np.array(axis, float) / np.linalg.norm(axis)
    x = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 0, 1.0])
    x = x - (x @ z) * z
    x /= np.linalg.norm(x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, origin
    return m


class Vehicle:
    def __init__(self, out: Path):
        self.out, self.nodes, self.meshes, self.instances = out, {}, {}, []
        self.node("Tiger131", None)

    def node(self, name: str, parent: str | None, frame=None, kind: str = "group") -> str:
        if name not in self.nodes:
            assert parent is None or parent in self.nodes, (name, parent)
            self.nodes[name] = {"parent": parent, "kind": kind, "matrix": np.eye(4) if frame is None else frame}
        return name

    def add(self, name: str, mesh: str, glb: Path, material: str, node: str, m: np.ndarray) -> None:
        old = self.meshes.setdefault(mesh, {"glb": glb.relative_to(self.out).as_posix(), "material": material})
        assert old["material"] == material and self.out / old["glb"] == glb, (mesh, old, material)
        assert glb.exists(), glb
        assert node in self.nodes, node
        self.instances.append({"name": name, "mesh": mesh, "node": node, "matrix": rigid(m)})

    def write(self) -> Path:
        names = [i["name"] for i in self.instances]
        twice = [n for n, k in Counter([*names, *self.nodes]).items() if k > 1]
        assert not twice, twice
        r = lambda m: np.round(m, 7).tolist()  # noqa: E731
        data = {"units": "mm", "frame": "vehicle frame: X forward, Y left, Z up; origin = first road wheel axis, "
                                        "centre line, ground (tools/tank_common/vehicle_frame.yaml)",
                "matrix_order": "row-major 4x4, column vectors (p_world = M @ p_local), all in the vehicle frame",
                "nodes": {k: v | {"matrix": r(v["matrix"])} for k, v in self.nodes.items()},
                "meshes": self.meshes,
                "instances": [i | {"matrix": r(i["matrix"])} for i in self.instances]}
        path = self.out / "vehicle" / "assembly_vehicle.json"
        path.parent.mkdir(exist_ok=True)
        path.write_text(json.dumps(data, indent=1), encoding="utf-8")
        (path.parent / "looks.json").write_text(json.dumps(looks.resolved() | {
            "families": {m: f for m in self.meshes if (f := looks.family(m))}}, indent=1), encoding="utf-8")
        return path


def load(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def hull(v: Vehicle, data: dict) -> None:
    v.node("Hull", "Tiger131")
    parts = v.out / "hull" / "parts"
    for i in data["instances"]:
        node = v.node(f"Hull_{i['group']}", "Hull")
        # the skirts are one part, but every piece has its own place in the paint
        mesh = i["name"] if i["group"] == "fender" else i["part"]
        v.add(f"hull_{i['name']}", f"hull_{mesh}", parts / f"{i['part']}.glb",
              looks.HULL_PART.get(i["part"]) or looks.HULL_GROUP[i["group"]], node, mat4(i["matrix"]))


def running_gear(v: Vehicle, where: np.ndarray) -> None:
    kinds = {"link_": "Track", "wheel_": "RoadWheels", "tyre_": "RoadWheels", "arm_": "Suspension",
             "torsion_bar_": "Suspension", "sprocket": "Drive", "idler": "Drive"}
    # Tiger 131 had lost the outermost wheels of the first axle
    off = () if params("fittings")["running"].front_outer_wheels else {f"{k}_{s}1_outer_far" for k in ("wheel", "tyre") for s in "LR"}
    for side, name in (("L", "assembly_left.json"), ("R", "assembly_right.json")):
        top = v.node(f"RunningGear_{side}", "Tiger131")
        for i in load(v.out / name)["instances"]:
            if i["name"] in off:
                continue
            kind = next(k for p, k in kinds.items() if i["name"].startswith(p))
            mesh, look = i["part"], looks.gear_look(i["part"])
            if mesh == "road_wheel" and i["name"].endswith("_inner"):
                mesh, look = "road_wheel_inner", "wheel_paint_in"
            v.add(f"gear_{i['name']}", f"gear_{mesh}", v.out / "parts" / f"{i['part']}.glb", look,
                  v.node(f"{kind}_{side}", top), where @ mat4(i["matrix"]))


def drivetrain(v: Vehicle, where: np.ndarray) -> None:
    data = load(v.out / "drivetrain" / "assembly_drivetrain.json")
    top = v.node("Drivetrain", "Tiger131")
    v.node("Drivetrain_cases", top)
    v.node("Drivetrain_fixed", top)
    frames = {}
    for body, a in data["axes"].items():
        frames[body] = where @ pivot(a["origin"], a["direction"])
    # planets travel round with their carrier
    carrier = {b: "st_out_" + b[len("st_planet_")] if b.startswith("st_planet_") else b[:5] + "carrier"
               for b in frames if "_planet_" in b}
    for body in sorted(frames, key=lambda b: b in carrier):
        v.node(f"body_{body}", f"body_{carrier[body]}" if body in carrier else top, frames[body], "pivot")
    for i in data["instances"]:
        glb = v.out / "drivetrain" / "parts" / f"{i['part']}.glb"
        if i["part"] == "sprocket":                       # comes with the running gear
            continue
        node = "Drivetrain_cases" if i["part"] in data["housings"] else \
            f"body_{i['body']}" if i["body"] in frames else "Drivetrain_fixed"
        v.add(f"drive_{i['name']}", f"drive_{i['part']}", glb, looks.DRIVE_MATERIAL[i["material"]], node,
              where @ mat4(i["matrix"]))


def engine(v: Vehicle, where: np.ndarray) -> None:
    top = v.node("Engine", "Tiger131", where)
    for sub, name, node in (("engine", "assembly_engine.json", "Engine_crank"),
                            ("engine_body", "assembly_engine_body.json", "Engine_body"),
                            ("engine_aux", "assembly_engine_aux.json", "Engine_auxiliaries")):
        v.node(node, top, where)
        for i in load(v.out / sub / name)["instances"]:
            v.add(f"engine_{i['name']}", f"engine_{i['part']}", v.out / sub / "parts" / f"{i['part']}.glb",
                  looks.engine_look(i["part"], i["material"]), node, where @ mat4(i["matrix"]))


def engine_bay(v: Vehicle) -> None:
    """Fan gearboxes, cardan shafts and fuel pipes; already in the vehicle frame."""
    top = v.node("Engine_bay", "Tiger131")
    v.node("Fan_drives", top)
    v.node("Fuel_pipes", top)
    for i in load(v.out / "engine_bay" / "assembly_engine_bay.json")["instances"]:
        v.add(f"bay_{i['name']}", f"bay_{i['part']}", v.out / "engine_bay" / "parts" / f"{i['part']}.glb",
              looks.ENGINE_MATERIAL[i["material"]], "Fan_drives" if i["group"] == "fan drive" else "Fuel_pipes", mat4(i["matrix"]))


def propshaft(v: Vehicle) -> None:
    """Propeller shafts and the gearbox below the turret; already in the vehicle frame."""
    top = v.node("Propshaft", "Tiger131")
    v.node("Propshaft_case", top)
    v.node("Propshaft_shafts", top)
    for i in load(v.out / "propshaft" / "assembly_propshaft.json")["instances"]:
        v.add(f"prop_{i['name']}", f"prop_{i['part']}", v.out / "propshaft" / "parts" / f"{i['part']}.glb",
              looks.ENGINE_MATERIAL[i["material"]], "Propshaft_shafts" if i["body"] else "Propshaft_case", mat4(i["matrix"]))


def turret(v: Vehicle, where: np.ndarray) -> None:
    data = load(v.out / "turret" / "assembly_turret.json")
    j = data["joints"]
    v.node("TurretRing_hull", "Hull")
    v.node("Turret", "Tiger131", where @ pivot(j["traverse"]["origin"], j["traverse"]["axis"]), "pivot")
    elevation = where @ pivot(j["elevation"]["origin"], j["elevation"]["axis"])
    v.node("Gun_elevating", "Turret", elevation, "pivot")
    v.node("Gun_recoiling", "Gun_elevating", where @ pivot(j["elevation"]["origin"], j["recoil"]["slide"]), "slide")
    node = {"hull": "TurretRing_hull", "turret": "Turret", "elevating": "Gun_elevating", "recoiling": "Gun_recoiling"}
    for i in data["instances"]:
        v.add(f"turret_{i['name']}", f"turret_{i['part']}", v.out / "turret" / "parts" / f"{i['part']}.glb",
              looks.turret_look(i["part"], i["material"]),
              node[i["group"]], where @ mat4(i["matrix"]))


def carried(v: Vehicle) -> None:
    """Bin, air cleaners, cables, tools and the like; already in the vehicle frame."""
    v.node("Hull_carried", "Hull")
    v.node("Turret_carried", "Turret")
    for i in load(v.out / "fittings" / "assembly_fittings.json")["instances"]:
        shared = i["part"] == "track_link"                 # spare links are those of the running gear
        glb = (v.out if shared else v.out / "fittings") / "parts" / f"{i['part']}.glb"
        v.add(f"fit_{i['name']}", f"gear_{i['part']}" if shared else f"fit_{i['part']}", glb,
              looks.gear_look(i["part"]) if shared else looks.fitting_look(i["part"], i["material"]),
              "Turret_carried" if i["turret"] else "Hull_carried", mat4(i["matrix"]))


def interior(v: Vehicle) -> None:
    """Sight, machine gun, seats, ammunition and wiring, in nodes of their own because they stay when the
    covers are taken away; and the crank arms of the idlers. Already in the vehicle frame."""
    v.node("Turret_inside", "Turret")
    v.node("Hull_inside", "Hull")
    v.node("Idler_cranks", "Hull")
    nodes = {"elevating": "Gun_elevating", "linked": "Turret_inside", "turret": "Turret_inside", "hull": "Hull_inside", "idler": "Idler_cranks"}
    for i in load(v.out / "interior" / "assembly_interior.json")["instances"]:
        v.add(f"in_{i['name']}", f"in_{i['part']}", v.out / "interior" / "parts" / f"{i['part']}.glb",
              looks.interior_look(i["part"], i["material"]), nodes[i["moves"]], mat4(i["matrix"]))


def controls(v: Vehicle) -> None:
    """What driver and radio operator work with, and the hull machine gun; what moves has nodes of its own in the rig."""
    v.node("Hull_controls", "Hull")
    for i in load(v.out / "controls" / "assembly_controls.json")["instances"]:
        v.add(f"ct_{i['name']}", f"ct_{i['part']}", v.out / "controls" / "parts" / f"{i['part']}.glb",
              looks.control_look(i["part"], i["material"]), "Hull_controls", mat4(i["matrix"]))


def main(out: Path) -> None:
    v = Vehicle(out)
    data = load(out / "hull" / "assembly_hull.json")
    where = {k: mat4(m) for k, m in data["placement_of_other_assemblies"].items()}
    hull(v, data)
    running_gear(v, where["running"])
    drivetrain(v, where["drivetrain"])
    engine(v, where["engine"])
    engine_bay(v)
    propshaft(v)
    turret(v, where["turret"])
    carried(v)
    interior(v)
    controls(v)
    path = v.write()
    print(f"{path}: {len(v.instances)} instances, {len(v.meshes)} meshes, {len(v.nodes)} nodes")
    for k, n in Counter(m["material"] for m in v.meshes.values()).items():
        print(f"  {k}: {n} meshes")


if __name__ == "__main__":
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path("out"))
