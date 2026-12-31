"""Paint and materials of Tiger 131 in Unreal.

build() of ue_tiger131.py calls these; they can also be run alone when only the look has changed:

    import sys; sys.path.insert(0, r"D:\\TankSim\\cad\\ue")
    import ue_tiger131_looks as k
    k.looks()            # textures, one master material, one instance per look, all meshes
    k.master()           # only the master material, after a change of its graph or of surface.hlsl
    k.check_looks()      # every part has the materials that Blender gave its faces

Input: cad/looks/surface.hlsl and cad/looks/textures/*.png (in the repository), cad/out/vehicle/looks.json
(cad/build_vehicle.py) and mesh_looks.json (blender/assemble_tiger131.py).

The import of tiger131.glb brings plain materials with the names of the looks along; looks() puts the
instances MI_<look> in their place in every static mesh, so a new import does not lose the paint as long as
looks() runs after it.
"""
from __future__ import annotations

import json
from pathlib import Path

import unreal

ROOT = Path(__file__).resolve().parents[2]
VEHICLE = ROOT / "cad" / "out" / "vehicle"
SOURCE = ROOT / "cad" / "looks"
CONTENT = "/Game/TankSim/Tiger131/Looks"
MASTER = "M_Tiger"
GLASS = "M_TigerGlass"                          # for looks with an opacity
TILE_FINE, TILE_BROAD = 60.0, 290.0             # cm; the 0.6 m and 2.9 m of surface.hlsl
TEXTURES = {"noise": "T_Noise", "surface": "T_Surface", "tiger131_masks": "T_TigerMasks", "tiger131_marks": "T_TigerMarks"}

# what the shared code calls VEC, MAKE and LERP, and the sums over the three planes; the code follows
PROLOGUE = """
#define VEC float3
#define MAKE(a,b,c) float3(a,b,c)
#define LERP(a,b,t) lerp(a,b,t)
#define lerp1(a,b,t) lerp(a,b,t)
float3 vN = normalize(NormalL);
float3 pw = pow(abs(vN), 4.0);
pw /= pw.x + pw.y + pw.z;
float4 nn = NoiseX * pw.x + NoiseY * pw.y + NoiseZ * pw.z;
float4 bb = BroadX * pw.x + BroadY * pw.y + BroadZ * pw.z;
float nBlotch = nn.r, nChip = nn.g, nScratch = nn.b, nGrain = nn.a;
float bBlotch = bb.r, bChip = bb.g, bScratch = bb.b, bGrain = bb.a;
float4 sx = (SurfX * 2.0 - 1.0) * pw.x, sy = (SurfY * 2.0 - 1.0) * pw.y, sz = (SurfZ * 2.0 - 1.0) * pw.z;
float3 vCast = float3(0, sx.r, sx.g) + float3(sy.r, 0, sy.g) + float3(sz.r, sz.g, 0);
float3 vFine = float3(0, sx.b, sx.a) + float3(sy.b, 0, sy.a) + float3(sz.b, sz.a, 0);
float camo0 = Masks.r, dust0 = Masks.g, wear0 = Masks.b, grime0 = Masks.a;
float markR = Marks.r, markW = Marks.g, markB = Marks.b;
"""
EPILOGUE = """
#undef VEC
#undef MAKE
#undef LERP
#undef lerp1
return oColour;
"""
OUTPUTS = {"oMetal": 1, "oRough": 1, "oNormal": 3, "oCavity": 1}     # besides the colour; numbers of floats


def _lib():
    return unreal.MaterialEditingLibrary


def _data() -> dict:
    return json.loads((VEHICLE / "looks.json").read_text(encoding="utf-8"))


def _texture(source: str, name: str):
    """Data, not colour: no sRGB, BC7 with all four channels."""
    path = f"{CONTENT}/{name}"
    task = unreal.AssetImportTask()
    for key, value in {"filename": str(SOURCE / "textures" / f"{source}.png"), "destination_path": CONTENT,
                       "destination_name": name, "replace_existing": True, "automated": True, "save": False}.items():
        task.set_editor_property(key, value)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    tex = unreal.load_asset(path)
    if not isinstance(tex, unreal.Texture2D):
        raise RuntimeError(f"{source}.png did not arrive as {path} (is it a Git LFS pointer? run git lfs pull)")
    for key, value in {"srgb": False, "compression_settings": unreal.TextureCompressionSettings.TC_BC7,
                       "lod_group": unreal.TextureGroup.TEXTUREGROUP_WORLD, "virtual_texture_streaming": False,
                       "address_x": unreal.TextureAddress.TA_WRAP, "address_y": unreal.TextureAddress.TA_WRAP}.items():
        tex.set_editor_property(key, value)
    unreal.EditorAssetLibrary.save_asset(path)
    return tex


def _master(data: dict, tex: dict):
    """The graph: positions and pictures from ordinary nodes, all mixing in one Custom node."""
    path = f"{CONTENT}/{MASTER}"
    lib = _lib()
    if unreal.EditorAssetLibrary.does_asset_exist(path):
        mat = unreal.load_asset(path)
        lib.delete_all_material_expressions(mat)
    else:
        mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(MASTER, CONTENT, unreal.Material,
                                                                      unreal.MaterialFactoryNew())
    mat.set_editor_property("tangent_space_normal", False)
    # TigerBatch.cpp draws equal parts as instances: "local" is then not the frame of a part, "instance" always is
    mat.set_editor_property("used_with_instanced_static_meshes", True)

    def node(kind, x, y, **settings):
        e = lib.create_material_expression(mat, kind, x, y)
        for key, value in settings.items():
            e.set_editor_property(key, value)
        return e

    def join(a, b, pin="", out=""):
        if not lib.connect_material_expressions(a, out, b, pin):
            raise RuntimeError(f"{MASTER}: cannot connect {a.get_name()}.{out} to {b.get_name()}.{pin}")

    sources = {}
    local = node(unreal.MaterialExpressionLocalPosition, -2300, 0)
    for size, what, y0 in ((TILE_FINE, (("Noise", "noise"), ("Surf", "surface")), 0), (TILE_BROAD, (("Broad", "noise"),), 1500)):
        scaled = node(unreal.MaterialExpressionMultiply, -2050, y0, const_b=1.0 / size)
        join(local, scaled, "A")
        for k, (plane, channels) in enumerate((("X", "gb"), ("Y", "rb"), ("Z", "rg"))):
            pick = node(unreal.MaterialExpressionComponentMask, -1850, y0 + 260 * k,
                        **{c: c in channels for c in "rgba"})
            join(scaled, pick)
            # pictures run downwards
            turned = node(unreal.MaterialExpressionMultiply, -1700, y0 + 260 * k)
            down = node(unreal.MaterialExpressionConstant2Vector, -1850, y0 + 260 * k + 110, r=1.0, g=-1.0)
            join(pick, turned, "A")
            join(down, turned, "B")
            for j, (pin, source) in enumerate(what):
                s = node(unreal.MaterialExpressionTextureSample, -1450 + 260 * j, y0 + 260 * k, texture=tex[source],
                         sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
                         sampler_source=unreal.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS)
                join(turned, s, "UVs")
                sources[pin + plane] = (s, "RGBA")
    atlas = node(unreal.MaterialExpressionTextureCoordinate, -1700, 2400, coordinate_index=0)
    for k, (pin, source, out) in enumerate((("Masks", "tiger131_masks", "RGBA"), ("Marks", "tiger131_marks", "RGB"))):
        s = node(unreal.MaterialExpressionTextureSample, -1450, 2400 + 260 * k, texture=tex[source],
                 sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
                 sampler_source=unreal.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS)
        join(atlas, s, "UVs")
        sources[pin] = (s, out)
    normal = node(unreal.MaterialExpressionTransform, -1450, 3000,
                  transform_source_type=unreal.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_WORLD,
                  transform_type=unreal.MaterialVectorCoordTransform.TRANSFORM_INSTANCE)
    join(node(unreal.MaterialExpressionVertexNormalWS, -1700, 3000), normal)
    sources["NormalL"] = (normal, "")

    first = next(iter(data["looks"].values()))
    y = 3200
    for name, value in (first["vectors"] | data["common"]).items():
        sources[name] = (node(unreal.MaterialExpressionVectorParameter, -1450, y, parameter_name=name,
                              default_value=unreal.LinearColor(*value, 1)), "")
        y += 210
    for name, value in first["scalars"].items():
        sources[name] = (node(unreal.MaterialExpressionScalarParameter, -1200, y, parameter_name=name,
                              default_value=float(value)), "")
        y += 100

    kinds = {1: unreal.CustomMaterialOutputType.CMOT_FLOAT1, 3: unreal.CustomMaterialOutputType.CMOT_FLOAT3}
    pins, extra = [], []
    for name in sources:
        pins.append(unreal.CustomInput())
        pins[-1].set_editor_property("input_name", name)
    for name, n in OUTPUTS.items():
        extra.append(unreal.CustomOutput())
        extra[-1].set_editor_property("output_name", name)
        extra[-1].set_editor_property("output_type", kinds[n])
    code = PROLOGUE + "float3 oColour;\n" + (SOURCE / "surface.hlsl").read_text(encoding="utf-8") + EPILOGUE
    custom = node(unreal.MaterialExpressionCustom, -700, 1200, code=code, description="surface.hlsl",
                  output_type=kinds[3], inputs=pins, additional_outputs=extra)
    for name, (source, out) in sources.items():
        join(source, custom, name, out)

    world = node(unreal.MaterialExpressionTransform, -350, 1500,
                 transform_source_type=unreal.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_INSTANCE,
                 transform_type=unreal.MaterialVectorCoordTransform.TRANSFORM_WORLD)
    join(custom, world, "", "oNormal")
    prop = unreal.MaterialProperty
    for source, out, target in ((custom, "", prop.MP_BASE_COLOR), (custom, "oMetal", prop.MP_METALLIC),
                                (custom, "oRough", prop.MP_ROUGHNESS), (custom, "oCavity", prop.MP_AMBIENT_OCCLUSION),
                                (world, "", prop.MP_NORMAL)):
        # the first output of a Custom node with more outputs is called "return"
        if not (lib.connect_material_property(source, out, target) or
                (not out and lib.connect_material_property(source, "return", target))):
            raise RuntimeError(f"{MASTER}: cannot connect {out or 'result'} to {target}")
    lib.recompile_material(mat)
    unreal.EditorAssetLibrary.save_asset(path)
    return mat


def _glass():
    """Clear master for the armoured glass: colour, roughness and opacity of the look, nothing else."""
    path, lib = f"{CONTENT}/{GLASS}", _lib()
    if unreal.EditorAssetLibrary.does_asset_exist(path):
        mat = unreal.load_asset(path)
        lib.delete_all_material_expressions(mat)
    else:
        mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(GLASS, CONTENT, unreal.Material, unreal.MaterialFactoryNew())
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE)
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    colour = lib.create_material_expression(mat, unreal.MaterialExpressionVectorParameter, -400, 0)
    colour.set_editor_property("parameter_name", "colour_a")
    ok = lib.connect_material_property(colour, "", unreal.MaterialProperty.MP_BASE_COLOR)
    for name, value, y, target in (("rough", 0.06, 200, unreal.MaterialProperty.MP_ROUGHNESS), ("opacity", 0.1, 300, unreal.MaterialProperty.MP_OPACITY)):
        e = lib.create_material_expression(mat, unreal.MaterialExpressionScalarParameter, -400, y)
        e.set_editor_property("parameter_name", name)
        e.set_editor_property("default_value", value)
        ok = lib.connect_material_property(e, "", target) and ok
    if not ok:
        raise RuntimeError(f"{GLASS}: cannot connect")
    lib.recompile_material(mat)
    unreal.EditorAssetLibrary.save_asset(path)
    return mat


def master() -> None:
    """Only the master material again, with the textures and looks that are there."""
    _master(_data(), {k: unreal.load_asset(f"{CONTENT}/{v}") for k, v in TEXTURES.items()})


def _instances(data: dict, master) -> dict:
    lib, out = _lib(), {}
    glass = _glass() if any("opacity" in look for look in data["looks"].values()) else None
    for name, look in data["looks"].items():
        path = f"{CONTENT}/MI_{name}"
        if unreal.EditorAssetLibrary.does_asset_exist(path):
            mi = unreal.load_asset(path)
        else:
            mi = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
                f"MI_{name}", CONTENT, unreal.MaterialInstanceConstant, unreal.MaterialInstanceConstantFactoryNew())
        clear = "opacity" in look
        lib.set_material_instance_parent(mi, glass if clear else master)
        vectors = {"colour_a": look["vectors"]["colour_a"]} if clear else look["vectors"] | data["common"]
        for key, value in vectors.items():
            lib.set_material_instance_vector_parameter_value(mi, key, unreal.LinearColor(*value, 1))
        for key, value in ({"rough": look["scalars"]["rough"], "opacity": look["opacity"]} if clear else look["scalars"]).items():
            lib.set_material_instance_scalar_parameter_value(mi, key, value)
        lib.update_material_instance(mi)
        unreal.EditorAssetLibrary.save_asset(path)
        out[name] = mi
    return out


def _meshes() -> dict:
    """Static mesh and one of its actors, by the mesh name of the CAD."""
    rows = json.loads((VEHICLE / "assembly_vehicle.json").read_text(encoding="utf-8"))["instances"]
    actors = {a.get_actor_label(): a for a in unreal.get_editor_subsystem(unreal.EditorActorSubsystem).get_all_level_actors()}
    out = {}
    for i in rows:
        a = actors.get(i["name"])
        if a is None:
            raise RuntimeError(f"{i['name']} is not in the level: run ue_tiger131.build() first")
        out.setdefault(i["mesh"], (a.static_mesh_component.static_mesh, []))[1].append(a)
    return out


def _slot(mesh, name: str, k: int) -> int:
    """Slot of a look: by its name, else by the order of the glb."""
    names = [str(s.get_editor_property("material_slot_name")) for s in mesh.get_editor_property("static_materials")]
    for i, n in enumerate(names):
        if n == name or n == f"MI_{name}":
            return i
    return k


def looks(save: bool = True) -> dict:
    data = _data()
    want = json.loads((VEHICLE / "mesh_looks.json").read_text(encoding="utf-8"))
    tex = {k: _texture(k, v) for k, v in TEXTURES.items()}
    ready = _instances(data, _master(data, tex))
    changed = 0
    for key, (mesh, actors) in _meshes().items():
        touched = False
        for k, name in enumerate(want[key]):
            slot = _slot(mesh, name, k)
            if mesh.get_material(slot) != ready[name]:
                mesh.set_material(slot, ready[name])
                touched = True
        if touched and save:
            unreal.EditorAssetLibrary.save_loaded_asset(mesh)
        changed += touched
        for a in actors:                                    # the import may have set materials on the actor itself
            if a.static_mesh_component.get_editor_property("override_materials"):
                a.static_mesh_component.set_editor_property("override_materials", [])
    if save:
        unreal.get_editor_subsystem(unreal.LevelEditorSubsystem).save_current_level()
    out = {"looks": len(ready), "meshes_with_new_materials": changed}
    unreal.log(f"[tiger131] {out}")
    return out


def check_looks() -> dict:
    """The materials that are really drawn, their number per mesh, and the shader without errors."""
    want = json.loads((VEHICLE / "mesh_looks.json").read_text(encoding="utf-8"))
    wrong, parts = [], 0
    for key, (mesh, actors) in _meshes().items():
        slots = {_slot(mesh, name, k): name for k, name in enumerate(want[key])}
        if len(slots) != len(want[key]):
            wrong.append(f"{key}: two looks in one slot")
        for a in actors:
            parts += 1
            for slot, name in slots.items():
                m = a.static_mesh_component.get_material(slot)
                if m is None or m.get_name() != f"MI_{name}":
                    wrong.append(f"{a.get_actor_label()}[{slot}]: {m and m.get_name()} instead of MI_{name}")
    master = unreal.load_asset(f"{CONTENT}/{MASTER}")
    stats = _lib().get_statistics(master)
    # a material that does not compile has no pixel shader (the default grid is drawn instead)
    pixel = stats.get_editor_property("num_pixel_shader_instructions")
    out = {"parts": parts, "wrong": wrong[:10], "wrong_count": len(wrong), "pixel_instructions": pixel,
           "texture_samples": stats.get_editor_property("num_pixel_texture_samples"), "ok": not wrong and pixel > 0}
    (unreal.log if out["ok"] else unreal.log_error)(f"[tiger131] looks {out}")
    return out
