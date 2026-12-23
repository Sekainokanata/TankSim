"""Assemble the HL 230 crank mechanism in Blender from the CAD layout.

Run inside Blender (5.1+) in a NEW EMPTY FILE, e.g. through the Blender MCP:

    import runpy
    runpy.run_path(r"D:\\TankSim\\blender\\assemble_engine.py", run_name="__main__")

Reads cad/out/engine/assembly_engine.json and the part meshes in
cad/out/engine/parts/, builds a scene "EngineCrank" with one linked duplicate
per instance, assigns materials, saves blender/engine_crank.blend and exports
blender/export/engine_crank.glb for Unreal. Same approach as
assemble_running_gear.py (layout in mm, glTF parts in metres, so only the
translation of each instance matrix is divided by 1000).
"""
from __future__ import annotations

import json
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix

ROOT = Path(__file__).resolve().parent.parent
LAYOUT = ROOT / "cad" / "out" / "engine" / "assembly_engine.json"
PARTS = ROOT / "cad" / "out" / "engine" / "parts"
BLEND_OUT = ROOT / "blender" / "engine_crank.blend"
GLB_OUT = ROOT / "blender" / "export" / "engine_crank.glb"

MATERIALS = {
    "steel": dict(color=(0.55, 0.55, 0.57, 1), metallic=0.9, roughness=0.45),
    "alu": dict(color=(0.80, 0.80, 0.82, 1), metallic=0.9, roughness=0.35),
}
COLLECTIONS = {"crankshaft": "Crank", "rod_": "Rods", "piston_pin_": "Pistons", "piston_": "Pistons"}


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
        mat.diffuse_color = spec["color"]  # viewport / workbench colour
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
    for o in meshes:
        o.data.name = "_imported"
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
    col = bpy.data.collections.get(cname)
    if col is None:
        col = bpy.data.collections.new(cname)
        root.children.link(col)
    return col


def main() -> dict:
    data = json.loads(LAYOUT.read_text(encoding="utf-8"))
    scene = bpy.context.scene
    scene.name = "EngineCrank"
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.length_unit = "MILLIMETERS"
    root = bpy.data.collections.new("EngineCrank")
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
        m = [list(row) for row in inst["matrix"]]
        for r in range(3):
            m[r][3] /= 1000.0  # mm -> m
        obj.matrix_world = Matrix(m)
        collection_for(inst["name"], root).objects.link(obj)
        report["instances"] += 1
    for mesh in bpy.data.meshes:
        if mesh.users:
            xs = [v.co for v in mesh.vertices]
            report["meshes"][mesh.name] = [round((max(c[i] for c in xs) - min(c[i] for c in xs)) * 1000, 1)
                                           for i in range(3)]

    BLEND_OUT.parent.mkdir(parents=True, exist_ok=True)
    GLB_OUT.parent.mkdir(parents=True, exist_ok=True)
    # file browsers of the start-up layout remember the home folder of the user: not for a public file
    for area in (a for screen in bpy.data.screens for a in screen.areas):
        for space in area.spaces:
            if space.type == "FILE_BROWSER" and space.params:
                space.params.directory = b"/" * 1000            # the short value alone leaves the old text behind it
                space.params.directory = b"//"
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_OUT))
    # The glTF exporter reads bpy.context.active_object, which a script run through the
    # Blender MCP (no window in its context) does not have: give it the first window.
    wm = bpy.context.window_manager
    win = wm.windows[0] if wm and wm.windows else None
    override = {"window": win, "screen": win.screen} if win else {}
    with bpy.context.temp_override(**override):
        bpy.ops.export_scene.gltf(filepath=str(GLB_OUT), export_format="GLB",
                                  use_active_scene=True, export_apply=False)
    report["blend"] = str(BLEND_OUT)
    report["glb"] = str(GLB_OUT)
    return report


if __name__ == "__main__":
    print(json.dumps(main(), indent=1))
