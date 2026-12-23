"""Assemble the left running gear in Blender from the CAD layout.

Run inside Blender (5.1+) in a NEW EMPTY FILE (File > New, or
bpy.ops.wm.read_homefile(use_empty=True) in a separate call), e.g. through
the Blender MCP:

    import runpy
    runpy.run_path(r"D:\\TankSim\\blender\\assemble_running_gear.py",
                   run_name="__main__")

It reads cad/out/assembly_left.json and the part meshes in cad/out/parts/,
builds a scene "RunningGear_L" (or _R) with one linked duplicate per instance,
assigns materials, saves blender/running_gear_L.blend and exports
blender/export/running_gear_L.glb for Unreal.

The CAD layout is in millimetres; glTF parts arrive in metres, so only the
translation of each instance matrix is divided by 1000.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix

# Side to build: "L" (default) or "R". Pass SIDE="R" through runpy init_globals,
# or set the environment variable TANKSIM_SIDE=R.
SIDE = str(globals().get("SIDE") or os.environ.get("TANKSIM_SIDE", "L")).upper()
assert SIDE in ("L", "R"), SIDE
ROOT = Path(__file__).resolve().parent.parent
LAYOUT = ROOT / "cad" / "out" / ("assembly_left.json" if SIDE == "L" else "assembly_right.json")
PARTS = ROOT / "cad" / "out" / "parts"
BLEND_OUT = ROOT / "blender" / f"running_gear_{SIDE}.blend"
GLB_OUT = ROOT / "blender" / "export" / f"running_gear_{SIDE}.glb"

# Tiger 131 is restored in Dunkelgelb; the track is bare cast manganese steel.
MATERIALS = {
    "steel": dict(color=(0.62, 0.52, 0.33, 1), metallic=0.0, roughness=0.65),
    "track_steel": dict(color=(0.20, 0.17, 0.15, 1), metallic=0.85, roughness=0.75),
    "rubber": dict(color=(0.03, 0.03, 0.03, 1), metallic=0.0, roughness=0.9),
}
COLLECTIONS = {
    "link_": "Track", "wheel_": "RoadWheels", "tyre_": "RoadWheels",
    "arm_": "Suspension", "torsion_bar_": "Suspension",
    "sprocket": "Drive", "idler": "Drive",
}


def material(name: str) -> bpy.types.Material:
    mat = bpy.data.materials.get(name)
    if mat is None:
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        # find by type: the default node name is translated in non-English UIs
        bsdf = next(n for n in mat.node_tree.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
        sock = {s.identifier: s for s in bsdf.inputs}
        spec = MATERIALS[name]
        sock["Base Color"].default_value = spec["color"]
        sock["Metallic"].default_value = spec["metallic"]
        sock["Roughness"].default_value = spec["roughness"]
    return mat


def import_part(part: str) -> bpy.types.Mesh:
    """Import a part GLB once and return a single mesh datablock."""
    existing = bpy.data.meshes.get(part)
    if existing is not None:
        return existing
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=str(PARTS / f"{part}.glb"))
    new = [o for o in bpy.data.objects if o not in before]
    meshes = [o for o in new if o.type == "MESH"]
    for o in meshes:  # keep the part name free for the merged mesh
        o.data.name = "_imported"
    # bake the importer's object transforms and merge into one mesh
    bm = bmesh.new()
    for o in meshes:
        tmp = o.data.copy()
        tmp.transform(o.matrix_world)
        bm.from_mesh(tmp)
        bpy.data.meshes.remove(tmp)
    mesh = bpy.data.meshes.new(part)
    bm.to_mesh(mesh)
    bm.free()
    for o in new:
        bpy.data.objects.remove(o, do_unlink=True)
    return mesh


def collection_for(name: str, root: bpy.types.Collection) -> bpy.types.Collection:
    for prefix, cname in COLLECTIONS.items():
        if name.startswith(prefix):
            break
    else:
        cname = "Other"
    full = f"{cname}_{SIDE}"
    col = bpy.data.collections.get(full)
    if col is None:
        col = bpy.data.collections.new(full)
        root.children.link(col)
    return col


def main() -> dict:
    data = json.loads(LAYOUT.read_text(encoding="utf-8"))
    scene = bpy.context.scene
    scene.name = f"RunningGear_{SIDE}"
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.length_unit = "MILLIMETERS"
    root = bpy.data.collections.new(f"RunningGear_{SIDE}")
    scene.collection.children.link(root)

    report = {"instances": 0, "meshes": {}}
    done = set()
    for inst in data["instances"]:
        mesh = import_part(inst["part"])
        if mesh.name not in done:
            mesh.materials.clear()
            mesh.materials.append(material(inst["material"]))
            done.add(mesh.name)
        obj = bpy.data.objects.new(inst["name"], mesh)
        m = [inst["matrix"][i * 4:(i + 1) * 4] for i in range(4)]
        for r in range(3):
            m[r][3] /= 1000.0  # mm -> m
        obj.matrix_world = Matrix(m)
        collection_for(inst["name"], root).objects.link(obj)
        report["instances"] += 1
    for mesh in bpy.data.meshes:
        if mesh.users:
            xs = [v.co for v in mesh.vertices]
            dims = [round((max(c[i] for c in xs) - min(c[i] for c in xs)) * 1000, 1) for i in range(3)]
            report["meshes"][mesh.name] = dims

    BLEND_OUT.parent.mkdir(parents=True, exist_ok=True)
    GLB_OUT.parent.mkdir(parents=True, exist_ok=True)
    # file browsers of the start-up layout remember the home folder of the user: not for a public file
    for area in (a for screen in bpy.data.screens for a in screen.areas):
        for space in area.spaces:
            if space.type == "FILE_BROWSER" and space.params:
                space.params.directory = b"/" * 1000            # the short value alone leaves the old text behind it
                space.params.directory = b"//"
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_OUT))
    bpy.ops.export_scene.gltf(filepath=str(GLB_OUT), export_format="GLB",
                              use_active_scene=True, export_apply=False)
    report["blend"] = str(BLEND_OUT)
    report["glb"] = str(GLB_OUT)
    return report


if __name__ == "__main__":
    print(json.dumps(main(), indent=1))
