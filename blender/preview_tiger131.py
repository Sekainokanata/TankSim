"""Pictures of the finished paint without Unreal: Cycles with the same surface code.

    python blender/preview_tiger131.py [view ...] [--width 1600] [--samples 48] [--out DIR]     (pip install bpy pillow)

Run assemble_tiger131.py first. Opens tiger131.blend from TANKSIM_BLEND_DIR (or blender/), gives every material
the surface of cad/looks/surface.hlsl as an OSL script and renders on the CPU. Nothing is saved but the pictures.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
from pathlib import Path

import bpy
import _cycles                      # exists once bpy is loaded
from mathutils import Vector
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
CAD = Path(os.environ.get("TANKSIM_OUT", ROOT / "cad" / "out"))
BLEND = Path(os.environ.get("TANKSIM_BLEND_DIR", ROOT / "blender")) / "tiger131.blend"
TEXTURES = ROOT / "cad" / "looks" / "textures"
BODY = ROOT / "cad" / "looks" / "surface.hlsl"

_LID = [f"hull_{n}" for n in ("roof", "engine_hatch", "rear_cover", "air_cap", "snorkel_cap", "intake_cap", "ventilator",
                              "cover_frame")] + \
    [f"hull_{n}_{s}" for s in "LR" for n in ("crew_hatch", "inlet_grille", "outlet_grille", "radiator_cover", "filler_cap")]
# name: camera, target (m, vehicle frame), field of view across, hidden (with all below)
VIEWS = {
    "front": ((9.5, 8.0, 4.2), (-1.6, 0, 1.25), 48, []),
    "rear": ((-14.0, 7.5, 5.5), (-2.4, 0, 1.2), 46, []),
    "side": ((-1.0, 16.0, 1.9), (-1.0, 0, 1.45), 42, []),
    "right_rear": ((-9.0, -8.5, 2.6), (-1.7, 0, 1.3), 48, []),
    "photo_1": ((7.6, 5.2, 1.7), (-0.9, 0.1, 1.45), 46, []),
    "cross": ((-1.9, 5.0, 2.0), (-1.75, 1.57, 1.72), 42, []),
    "company": ((1.5, 3.6, 2.0), (0.1, 1.57, 1.55), 40, []),
    "number": ((-3.6, 5.2, 2.7), (-2.3, 1.0, 2.2), 36, []),
    "wheels": ((0.9, 4.6, 0.9), (-0.1, 1.7, 0.65), 50, []),
    "deck": ((-7.6, 2.6, 4.3), (-3.9, 0.1, 1.85), 46, []),
    "nose": ((4.6, 2.6, 2.3), (0.75, 0.1, 1.2), 42, []),
    "muzzle": ((4.6, 2.2, 2.5), (2.9, 0, 2.2), 40, []),
    "open": ((-9.0, 6.5, 8.5), (-1.9, 0, 1.0), 48, [*_LID, "Turret", "Hull_carried"]),
}

# The first line of a picture is at t = 0: the vertical coordinate runs downwards, as in Unreal.
OSL = """
#define VEC vector
#define MAKE(a,b,c) vector(a,b,c)
#define LERP(a,b,t) mix(a,b,t)
#define lerp1(a,b,t) mix(a,b,t)
void tile(string f, vector p, vector w, float size, output float r, output float g, output float b, output float a)
{
    r = g = b = a = 0;
    float u[3] = {p[1], p[0], p[0]};
    float v[3] = {p[2], p[2], p[1]};
    for (int k = 0; k < 3; k++) {
        color c = texture(concat(f, ".rgb.png"), u[k] / size, -v[k] / size, "wrap", "periodic");
        float al = texture(concat(f, ".a.png"), u[k] / size, -v[k] / size, "wrap", "periodic");
        r += w[k] * c[0]; g += w[k] * c[1]; b += w[k] * c[2]; a += w[k] * al;
    }
}
vector slopes(string f, vector p, vector w, float size, int fine)
{
    vector s = 0;
    float u[3] = {p[1], p[0], p[0]};
    float v[3] = {p[2], p[2], p[1]};
    for (int k = 0; k < 3; k++) {
        color c = texture(concat(f, ".rgb.png"), u[k] / size, -v[k] / size, "wrap", "periodic");
        float al = texture(concat(f, ".a.png"), u[k] / size, -v[k] / size, "wrap", "periodic");
        float x = ((fine ? c[2] : c[0]) - 0.5) * 2 * w[k];
        float y = ((fine ? al : c[1]) - 0.5) * 2 * w[k];
        if (k == 0) s += vector(0, x, y);
        if (k == 1) s += vector(x, 0, y);
        if (k == 2) s += vector(x, y, 0);
    }
    return s;
}
shader tiger(vector UV = 0, %(params)s, output color oColour = 0, output float oMetal = 0, output float oRough = 0.5,
             output normal oNormalW = N, output float oCavity = 1)
{
    vector p = transform("object", P);
    vector vN = normalize(transform("object", N));
    vector w = vector(pow(fabs(vN[0]), 4), pow(fabs(vN[1]), 4), pow(fabs(vN[2]), 4));
    w /= w[0] + w[1] + w[2];
    float nBlotch, nChip, nScratch, nGrain, bBlotch, bChip, bScratch, bGrain;
    tile("%(noise)s", p, w, 0.6, nBlotch, nChip, nScratch, nGrain);
    tile("%(noise)s", p, w, 2.9, bBlotch, bChip, bScratch, bGrain);
    vector vCast = slopes("%(surface)s", p, w, 0.6, 0);
    vector vFine = slopes("%(surface)s", p, w, 0.6, 1);
    color m = texture("%(masks)s.rgb.png", UV[0], 1 - UV[1]);
    float grime0 = texture("%(masks)s.a.png", UV[0], 1 - UV[1]);
    float camo0 = m[0], dust0 = m[1], wear0 = m[2];
    color k = texture("%(marks)s.rgb.png", UV[0], 1 - UV[1]);
    float markR = k[0], markW = k[1], markB = k[2];
    vector oNormal = vN;
%(body)s
    oNormalW = normalize(transform("object", "common", normal(oNormal)));
}
"""


def script(looks: dict, folder: Path) -> tuple[Path, list, list]:
    first = next(iter(looks["looks"].values()))
    vectors = [*first["vectors"], *looks["common"]]
    scalars = list(first["scalars"])
    paths = {}
    for n in ("noise", "surface", "tiger131_masks", "tiger131_marks"):
        # OSL multiplies the colours by the alpha: give it that channel as a picture of its own
        base, im = folder / n, Image.open(TEXTURES / f"{n}.png")
        im.convert("RGB").save(f"{base}.rgb.png", compress_level=1)
        if im.mode == "RGBA":
            im.getchannel("A").save(f"{base}.a.png", compress_level=1)
        paths[n.replace("tiger131_", "")] = str(base).replace("\\", "/")
    text = OSL % {**paths, "body": BODY.read_text(encoding="utf-8"),
                  "params": ", ".join([f"color {v} = 0" for v in vectors] + [f"float {s} = 0" for s in scalars])}
    src, out = folder / "tiger.osl", folder / "tiger.oso"
    src.write_text(text, encoding="utf-8")
    if not _cycles.osl_compile(str(src), str(out)):
        raise RuntimeError("the surface code does not compile as OSL, see above")
    return out, vectors, scalars


def dress(looks: dict, oso: Path, vectors: list, scalars: list) -> None:
    for mat in bpy.data.materials:
        look = looks["looks"].get(mat.name)
        if not look:
            continue
        nt = mat.node_tree
        bsdf = next(n for n in nt.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
        node = nt.nodes.new("ShaderNodeScript")
        node.mode, node.filepath = "EXTERNAL", str(oso)
        # Blender would ask oslquery for the sockets; the bpy module does not have it
        node.inputs.new("NodeSocketVector", "UV", identifier="UV")
        for v in vectors:
            s = node.inputs.new("NodeSocketColor", v, identifier=v)
            s.default_value = (*(look["vectors"].get(v) or looks["common"][v]), 1)
        for v in scalars:
            node.inputs.new("NodeSocketFloat", v, identifier=v).default_value = look["scalars"][v]
        for kind, name in (("Color", "oColour"), ("Float", "oMetal"), ("Float", "oRough"), ("Vector", "oNormalW"), ("Float", "oCavity")):
            node.outputs.new(f"NodeSocket{kind}", name, identifier=name)
        uv = nt.nodes.new("ShaderNodeUVMap")
        uv.uv_map = "atlas"
        sock = {s.identifier: s for s in bsdf.inputs}
        nt.links.new(uv.outputs[0], node.inputs["UV"])
        nt.links.new(node.outputs["oColour"], sock["Base Color"])
        nt.links.new(node.outputs["oMetal"], sock["Metallic"])
        nt.links.new(node.outputs["oRough"], sock["Roughness"])
        nt.links.new(node.outputs["oNormalW"], sock["Normal"])


def surroundings(scene) -> None:
    sun = bpy.data.objects.new("Sun", bpy.data.lights.new("Sun", "SUN"))
    sun.data.energy, sun.data.angle, sun.data.color = 4.2, 0.01, (1, 0.95, 0.86)
    sun.rotation_euler = Vector((-0.52, -0.62, -0.78)).to_track_quat("-Z", "Y").to_euler()
    scene.collection.objects.link(sun)
    world = bpy.data.worlds.new("Sky")
    world.use_nodes = True
    back = next(n for n in world.node_tree.nodes if n.bl_idname == "ShaderNodeBackground")
    back.inputs[0].default_value, back.inputs[1].default_value = (0.56, 0.68, 0.86, 1), 0.75
    scene.world = world
    mesh = bpy.data.meshes.new("Ground")
    mesh.from_pydata([(-300, -300, 0), (300, -300, 0), (300, 300, 0), (-300, 300, 0)], [], [(0, 1, 2, 3)])
    mat = bpy.data.materials.new("Ground")
    mat.use_nodes = True
    bsdf = next(n for n in mat.node_tree.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
    noise = mat.node_tree.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value, noise.inputs["Detail"].default_value = 4000, 10
    ramp = mat.node_tree.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color, ramp.color_ramp.elements[1].color = (0.24, 0.185, 0.12, 1), (0.40, 0.32, 0.22, 1)
    ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[1].position = 0.35, 0.65
    mat.node_tree.links.new(noise.outputs[0], ramp.inputs[0])
    mat.node_tree.links.new(ramp.outputs[0], bsdf.inputs["Base Color"])
    bsdf.inputs["Roughness"].default_value = 1
    mesh.materials.append(mat)
    scene.collection.objects.link(bpy.data.objects.new("Ground", mesh))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("views", nargs="*")
    ap.add_argument("--width", type=int, default=1600)
    ap.add_argument("--samples", type=int, default=48)
    ap.add_argument("--out", type=Path, default=Path(tempfile.gettempdir()) / "tiger131_preview")
    a = ap.parse_args(sys.argv[1:])
    a.out.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=str(BLEND))
    looks = json.loads((CAD / "vehicle" / "looks.json").read_text(encoding="utf-8"))
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device, scene.cycles.shading_system = "CPU", True
    scene.cycles.samples, scene.cycles.use_denoising = a.samples, True
    scene.cycles.max_bounces = 4
    scene.render.use_persistent_data = True
    scene.render.resolution_x, scene.render.resolution_y = a.width, a.width * 9 // 16
    scene.view_settings.view_transform = "AgX"
    with tempfile.TemporaryDirectory() as tmp:
        dress(looks, *script(looks, Path(tmp)))
        surroundings(scene)
        cam = bpy.data.objects.new("View", bpy.data.cameras.new("View"))
        scene.collection.objects.link(cam)
        scene.camera = cam
        for name in a.views or ["front", "rear"]:
            eye, target, fov, hidden = VIEWS[name]
            for o in bpy.data.objects:
                up = o
                while up and up.name not in hidden:
                    up = up.parent
                o.hide_render = up is not None
            cam.location = eye
            cam.rotation_euler = (Vector(target) - Vector(eye)).to_track_quat("-Z", "Y").to_euler()
            cam.data.angle = fov * 3.14159265 / 180
            scene.render.filepath = str(a.out / f"{name}.png")
            bpy.ops.render.render(write_still=True)
            print("picture", scene.render.filepath, flush=True)


if __name__ == "__main__":
    main()
