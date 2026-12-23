"""Put the whole Tiger 131 together in Blender from the CAD.

Run inside Blender (5.1+), with the GUI, headless or through the Blender MCP:

    blender --background --factory-startup --python blender/assemble_tiger131.py
    runpy.run_path(r"D:\\TankSim\\blender\\assemble_tiger131.py", run_name="__main__")

THE OPEN FILE IS REPLACED by an empty one: save it first.

Input: cad/out/vehicle/assembly_vehicle.json (cad/build_vehicle.py) and the part
meshes it names. Another cad/out can be given in the environment variable
TANKSIM_OUT, another place for the results in TANKSIM_BLEND_DIR.

Output: tiger131.blend, export/tiger131.glb and cad/out/vehicle/mesh_boxes.json
(for the check of the Unreal import). The scene "Tiger131" holds one
empty per group and per pivot (turret, gun, recoil, every rotating body of the
drivetrain) and one linked duplicate per part instance below it. Pivots turn
about their local Z axis. The scene is in metres, X forward, Y left, Z up.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import bpy
from mathutils import Matrix

ROOT = Path(__file__).resolve().parent.parent
CAD = Path(os.environ.get("TANKSIM_OUT", ROOT / "cad" / "out"))
DEST = Path(os.environ.get("TANKSIM_BLEND_DIR", ROOT / "blender"))
SHARP_DEG = 30.0

# Placeholder looks (linear colours) until the paint and wear are done.
MATERIALS = {
    "paint": dict(color=(0.25, 0.165, 0.072, 1), metallic=0.0, roughness=0.7),
    "primer": dict(color=(0.17, 0.045, 0.025, 1), metallic=0.0, roughness=0.75),
    "bare_steel": dict(color=(0.30, 0.30, 0.31, 1), metallic=0.9, roughness=0.45),
    "track_steel": dict(color=(0.10, 0.085, 0.075, 1), metallic=0.85, roughness=0.7),
    "cast_iron": dict(color=(0.055, 0.06, 0.06, 1), metallic=0.3, roughness=0.6),
    "gearbox": dict(color=(0.13, 0.17, 0.16, 1), metallic=0.2, roughness=0.55),
    "alloy": dict(color=(0.55, 0.55, 0.57, 1), metallic=0.9, roughness=0.4),
    "bronze": dict(color=(0.45, 0.25, 0.08, 1), metallic=0.9, roughness=0.4),
    "lining": dict(color=(0.08, 0.055, 0.04, 1), metallic=0.0, roughness=0.9),
    "rubber": dict(color=(0.02, 0.02, 0.02, 1), metallic=0.0, roughness=0.9),
    "radiator": dict(color=(0.05, 0.05, 0.05, 1), metallic=0.5, roughness=0.6),
    "exhaust": dict(color=(0.12, 0.05, 0.03, 1), metallic=0.3, roughness=0.85),
}


def material(name: str) -> bpy.types.Material:
    mat = bpy.data.materials.get(name)
    if mat is None:
        spec = MATERIALS[name]
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        # find by type: the default node name is translated in non-English UIs
        bsdf = next(n for n in mat.node_tree.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
        sock = {s.identifier: s for s in bsdf.inputs}
        sock["Base Color"].default_value = spec["color"]
        sock["Metallic"].default_value = spec["metallic"]
        sock["Roughness"].default_value = spec["roughness"]
        mat.diffuse_color = spec["color"]
    return mat


def import_mesh(name: str, glb: Path, mat: str) -> bpy.types.Mesh:
    """One mesh datablock per part, in the axes of the CAD part."""
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=str(glb))
    new = [o for o in bpy.data.objects if o not in before]
    verts, faces = [], []
    for o in (o for o in new if o.type == "MESH"):
        base = len(verts)
        verts += [o.matrix_world @ v.co for v in o.data.vertices]
        faces += [[base + k for k in p.vertices] for p in o.data.polygons]
    old = {o.data for o in new if o.type == "MESH"}
    for o in new:
        bpy.data.objects.remove(o, do_unlink=True)
    for m in old:
        bpy.data.meshes.remove(m)
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    weld(mesh)
    mesh.materials.append(material(mat))
    return mesh


def weld(mesh: bpy.types.Mesh) -> None:
    """The CAD export splits the mesh at every face edge: join it, smooth within the
    curved faces and keep the edges of the part sharp."""
    import bmesh
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=1e-7)
    bm.to_mesh(mesh)
    bm.free()
    mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
    mesh.set_sharp_from_angle(angle=SHARP_DEG * 3.141592653589793 / 180)


def mat4(rows) -> Matrix:
    m = Matrix(rows)
    for r in range(3):
        m[r][3] /= 1000.0                                  # mm -> m
    return m


def main() -> dict:
    data = json.loads((CAD / "vehicle" / "assembly_vehicle.json").read_text(encoding="utf-8"))
    bpy.ops.wm.read_homefile(use_empty=True)
    scene = bpy.context.scene
    scene.name = "Tiger131"
    scene.unit_settings.system = "METRIC"

    meshes = {k: import_mesh(k, CAD / m["glb"], m["material"]) for k, m in data["meshes"].items()}
    for mat in [m for m in bpy.data.materials if m.name not in MATERIALS]:
        bpy.data.materials.remove(mat)

    top = bpy.data.collections.new("Tiger131")
    scene.collection.children.link(top)
    cols = {}
    empties, world = {}, {}
    for name, node in data["nodes"].items():
        parent = node["parent"]
        # collections for hiding: one per assembly (children of the root)
        head = name
        while data["nodes"][head]["parent"] not in (None, "Tiger131"):
            head = data["nodes"][head]["parent"]
        if head not in cols:
            cols[head] = bpy.data.collections.new(f"C_{head}")
            top.children.link(cols[head])
        obj = bpy.data.objects.new(name, None)
        obj.empty_display_type = "SINGLE_ARROW" if node["kind"] != "group" else "PLAIN_AXES"
        obj.empty_display_size = 0.15
        cols[head].objects.link(obj)
        cols[name] = cols[head]
        world[name] = mat4(node["matrix"])
        obj.parent = empties.get(parent)
        obj.matrix_basis = world[parent].inverted() @ world[name] if parent else world[name]
        empties[name] = obj
    for i in data["instances"]:
        obj = bpy.data.objects.new(i["name"], meshes[i["mesh"]])
        obj.parent = empties[i["node"]]
        obj.matrix_basis = world[i["node"]].inverted() @ mat4(i["matrix"])
        cols[i["node"]].objects.link(obj)

    bpy.context.view_layer.update()
    error = max((bpy.data.objects[i["name"]].matrix_world.translation - mat4(i["matrix"]).translation).length
                for i in data["instances"])
    assert error < 1e-5, f"placement error {error} m"

    (DEST / "export").mkdir(parents=True, exist_ok=True)
    blend, glb = DEST / "tiger131.blend", DEST / "export" / "tiger131.glb"
    # file browsers of the start-up layout remember the home folder of the user: not for a public file
    for area in (a for screen in bpy.data.screens for a in screen.areas):
        for space in area.spaces:
            if space.type == "FILE_BROWSER" and space.params:
                space.params.directory = b"/" * 1000            # the short value alone leaves the old text behind it
                space.params.directory = b"//"
    bpy.ops.wm.save_as_mainfile(filepath=str(blend), compress=True)
    # The glTF exporter reads bpy.context.active_object, which a script run through the
    # Blender MCP (no window in its context) does not have: give it the first window.
    wm = bpy.context.window_manager
    win = wm.windows[0] if wm and wm.windows else None
    with bpy.context.temp_override(**({"window": win, "screen": win.screen} if win else {})):
        bpy.ops.export_scene.gltf(filepath=str(glb), export_format="GLB", use_active_scene=True,
                                  export_apply=False, export_animations=False)
    # what cad/ue/ue_tiger131.py compares the import with (m, part axes)
    box = {k: [[min(c) for c in zip(*(v.co for v in m.vertices))], [max(c) for c in zip(*(v.co for v in m.vertices))]]
           for k, m in meshes.items()}
    (CAD / "vehicle" / "mesh_boxes.json").write_text(json.dumps(box), encoding="utf-8")
    tris = {k: sum(len(p.vertices) - 2 for p in m.polygons) for k, m in meshes.items()}
    return {"instances": len(data["instances"]), "meshes": len(meshes), "nodes": len(empties),
            "triangles_unique": sum(tris.values()), "triangles_placed": sum(tris[i["mesh"]] for i in data["instances"]),
            "heaviest": sorted(tris.items(), key=lambda t: -t[1])[:8], "placement_error_m": error,
            "blend": str(blend), "blend_MB": round(blend.stat().st_size / 1e6, 1),
            "glb": str(glb), "glb_MB": round(glb.stat().st_size / 1e6, 1)}


if __name__ == "__main__":
    print(json.dumps(main(), indent=1))
