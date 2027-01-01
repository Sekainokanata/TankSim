"""The land around Point 174 in Unreal. Run in the Python of the editor, not while playing:

    import sys; sys.path[:0] = [r"D:\\TankSim\\terrain\\ue", r"D:\\TankSim\\cad\\ue"]
    import ue_tunisia as t
    t.land()          # pictures, plants, materials, and the level TunisiaLand: ground, far hills, sun, sky (some minutes)
    t.vehicle()       # the level Tunisia: Tiger 131 of the level Tiger131, on that land
    t.weather("clear")            # another sky and wind of terrain/tunisia.yaml (sky); t.weather() goes back to the one in use there
    t.check()         # heights against terrain/out, kinds of ground, materials; t.check_drive() drives there

First terrain/fetch.py, build_terrain.py, make_ground.py, make_plants.py, make_sky.py. After a new import of the vehicle
(ue_tiger131.build()) only vehicle() is needed. To play, open /Game/TankSim/Maps/Tunisia.

World: X east, Y south, cm; the origin is the centre of the square, Z above the sea.
"""
from __future__ import annotations

import json
import math
import shutil
import time
from pathlib import Path

import unreal

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "terrain" / "out"
CODE = ROOT / "terrain" / "ue"
CONTENT = "/Game/TankSim/Terrain"
FILES = ROOT / "UE" / "TankSim" / "Content" / "TankSim" / "Terrain"          # what TigerSoil.cpp reads
MAPS = "/Game/TankSim/Maps"
LAND, LEVEL, VEHICLE_LEVEL = f"{MAPS}/TunisiaLand", f"{MAPS}/Tunisia", f"{MAPS}/Tiger131"
WEATHER = f"{CONTENT}/MPC_Weather"                                           # the wind, for all plants
SHOTS = ROOT / "UE" / "TankSim" / "Content" / "TankSim" / "Shots" / "shots.txt"       # the air for shells and smoke (cad/build_shots.py)
NAME = "tunisia"
GROUND = ("crop", "rough", "bare", "track")
START = ("tiger_left", -137.0)       # a place of terrain.json, heading in deg from east to north: along the track to Point 151
SUN_HOUR, SUN_DAY = 15.5, 114        # by the sun, 24 April: the afternoon of the attack
LATITUDE = 36.67
TEST_GROUND = ("Floor", "TestCourse", "Road", "SoftSoil", "Sun", "SkyAtmosphere", "SkyLight", "Exposure", "ViewCamera", "PlayerStart")

_lib = unreal.MaterialEditingLibrary
_assets = unreal.EditorAssetLibrary
_prop = unreal.MaterialProperty


def _actors():
    return unreal.get_editor_subsystem(unreal.EditorActorSubsystem)


def _levels():
    return unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)


def _info() -> dict:
    return json.loads((OUT / "terrain.json").read_text(encoding="utf-8"))


def _kind(name: str | None = None) -> tuple[str, dict]:
    """A kind of weather of terrain/make_sky.py."""
    sky = json.loads((OUT / "sky.json").read_text(encoding="utf-8"))
    name = name or sky["use"]
    return name, sky["kinds"][name]


def _tool():
    return unreal.AssetToolsHelpers.get_asset_tools()


# ---- pictures and meshes ----------------------------------------------------

def _texture(file: Path, name: str, srgb: bool, clamp: bool, leaf: bool = False, normal: bool = False, whole: bool = False):
    """whole: always in memory in full; the landscape reads there where plants grow, also while it is not on the screen."""
    task = unreal.AssetImportTask()
    for key, value in {"filename": str(file), "destination_path": f"{CONTENT}/Textures", "destination_name": name,
                       "replace_existing": True, "automated": True, "save": False}.items():
        task.set_editor_property(key, value)
    _tool().import_asset_tasks([task])
    path = f"{CONTENT}/Textures/{name}"
    tex = unreal.load_asset(path)
    if not isinstance(tex, unreal.Texture2D):
        raise RuntimeError(f"{file} did not arrive as {path}")
    side = unreal.TextureAddress.TA_CLAMP if clamp else unreal.TextureAddress.TA_WRAP
    for key, value in {"srgb": srgb, "compression_settings": unreal.TextureCompressionSettings.TC_BC7, "virtual_texture_streaming": False, "never_stream": whole,
                       "lod_group": unreal.TextureGroup.TEXTUREGROUP_WORLD, "address_x": side, "address_y": side}.items():
        tex.set_editor_property(key, value)
    if leaf:                                                  # or the leaves would vanish in the smaller pictures for far away
        tex.set_editor_property("do_scale_mips_for_alpha_coverage", True)
        tex.set_editor_property("alpha_coverage_thresholds", unreal.Vector4(0, 0, 0, 0.35))
    if normal:
        tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP)
    _assets.save_asset(path)
    return tex


def _target(name: str, size, smooth: bool, colours: bool = False):
    """size: points, or (wide, high). colours: four bytes for each point instead of one."""
    wide, high = size if isinstance(size, tuple) else (size, size)
    path = f"{CONTENT}/{name}"
    rt = unreal.load_asset(path) if _assets.does_asset_exist(path) else _tool().create_asset(
        name, CONTENT, unreal.TextureRenderTarget2D, unreal.TextureRenderTargetFactoryNew())
    for key, value in {"render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA8 if colours else unreal.TextureRenderTargetFormat.RTF_R8, "clear_color": unreal.LinearColor(0, 0, 0, 0), "auto_generate_mips": False,
                       "address_x": unreal.TextureAddress.TA_CLAMP, "address_y": unreal.TextureAddress.TA_CLAMP,
                       "filter": unreal.TextureFilter.TF_BILINEAR if smooth else unreal.TextureFilter.TF_NEAREST}.items():
        rt.set_editor_property(key, value)
    # through the property a size above 2048 asks "are you sure?", and a script is answered with no
    unreal.RenderingLibrary.resize_render_target2d(rt, wide, high)
    if rt.get_editor_property("size_x") != wide or rt.get_editor_property("size_y") != high:
        raise RuntimeError(f"{path} has not the size {wide} x {high}")
    _assets.save_asset(path, only_if_is_dirty=False)          # the new size alone does not mark it as changed
    return rt


def print_textures() -> tuple:
    """What the tracks leave (TigerPrint.h): which print lies where, written by TigerSoil.cpp while it runs, and the pictures of sim/track_print."""
    where = _target("RT_Prints", (32 * 41, 16 * 41), False, True)
    sheet = _texture(ROOT / "sim/track_print/prints.png", "T_prints", False, True, whole=True)
    # heights in 16 bits: no compression, and no smaller pictures, which would mix neighbouring prints
    for key, value in {"compression_settings": unreal.TextureCompressionSettings.TC_GRAYSCALE, "mip_gen_settings": unreal.TextureMipGenSettings.TMGS_NO_MIPMAPS}.items():
        sheet.set_editor_property(key, value)
    _assets.save_asset(f"{CONTENT}/Textures/T_prints")
    return where, sheet


def print_code() -> str:
    """The shader of the prints, for a Custom node with the inputs of print_node."""
    return "".join((CODE / f).read_text(encoding="utf-8") for f in ("print_table.hlsl", "print.hlsl")) + "\nreturn Result;\n"


def _mesh(file: Path, material, collide: bool = False):
    """Import a glb with one mesh; the mesh keeps the name of the file."""
    folder = f"{CONTENT}/Meshes/{file.stem}"
    params = unreal.ImportAssetParameters()
    params.set_editor_property("is_automated", True)
    params.set_editor_property("replace_existing", True)
    manager = unreal.InterchangeManager.get_interchange_manager_scripted()
    if not manager.import_asset(folder, unreal.InterchangeManager.create_source_data(str(file)), params):
        raise RuntimeError(f"the import of {file} failed, see the output log")
    found = [m for m in (unreal.load_asset(p) for p in _assets.list_assets(folder)) if isinstance(m, unreal.StaticMesh)]
    if len(found) != 1:
        raise RuntimeError(f"{file}: one mesh expected, {len(found)} found")
    mesh = found[0]
    mesh.set_material(0, material)
    editor = unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem)
    nanite = editor.get_nanite_settings(mesh)
    if nanite.enabled:
        nanite.enabled = False
        editor.set_nanite_settings(mesh, nanite, True)
    body = mesh.get_editor_property("body_setup")
    if collide and body:
        body.set_editor_property("collision_trace_flag", unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
    _assets.save_directory(folder)
    return mesh


# ---- materials --------------------------------------------------------------

class _Graph:
    """A material that is made anew: ordinary nodes round Custom nodes with the code of this folder."""

    def __init__(self, name: str, content: str = CONTENT, **settings):
        self.name, path = name, f"{content}/{name}"
        self.path = path
        if _assets.does_asset_exist(path):
            self.mat = unreal.load_asset(path)
            _lib.delete_all_material_expressions(self.mat)
        else:
            self.mat = _tool().create_asset(name, content, unreal.Material, unreal.MaterialFactoryNew())
        for key, value in settings.items():
            self.mat.set_editor_property(key, value)
        self.y = 0

    def node(self, kind, **settings):
        self.y += 160
        e = _lib.create_material_expression(self.mat, kind, -1200, self.y)
        for key, value in settings.items():
            e.set_editor_property(key, value)
        return e

    def join(self, a, b, pin="", out=""):
        if not (_lib.connect_material_expressions(a, out, b, pin) or (not out and _lib.connect_material_expressions(a, "return", b, pin))):
            raise RuntimeError(f"{self.name}: cannot connect {a.get_name()}.{out} to {b.get_name()}.{pin}")

    def number(self, value: float):
        return self.node(unreal.MaterialExpressionConstant, r=float(value))

    def picture(self, tex, linear: bool):
        kinds = unreal.MaterialSamplerType
        return self.node(unreal.MaterialExpressionTextureObject, texture=tex,
                         sampler_type=kinds.SAMPLERTYPE_LINEAR_COLOR if linear else kinds.SAMPLERTYPE_COLOR)

    def metres(self, moved: bool = True):
        """Place in the world in m as plain floats; moved: with the bending of the plants."""
        kind = unreal.WorldPositionIncludedOffsets
        world = self.node(unreal.MaterialExpressionWorldPosition,
                          world_position_shader_offset=kind.WPT_DEFAULT if moved else kind.WPT_EXCLUDE_ALL_SHADER_OFFSETS)
        plain = self.node(unreal.MaterialExpressionTruncateLWC)
        self.join(world, plain)
        out = self.node(unreal.MaterialExpressionMultiply, const_b=0.01)
        self.join(plain, out, "A")
        return out

    def custom(self, file: str, sources: dict, width: int, extra: dict, head: str = "", tail: str = ""):
        kinds = {1: unreal.CustomMaterialOutputType.CMOT_FLOAT1, 3: unreal.CustomMaterialOutputType.CMOT_FLOAT3,
                 4: unreal.CustomMaterialOutputType.CMOT_FLOAT4}
        pins, outs = [], []
        for name in sources:
            pins.append(unreal.CustomInput())
            pins[-1].set_editor_property("input_name", name)
        for name, n in extra.items():
            outs.append(unreal.CustomOutput())
            outs[-1].set_editor_property("output_name", name)
            outs[-1].set_editor_property("output_type", kinds[n])
        code = print_code() if file == "print.hlsl" else head + (CODE / file).read_text(encoding="utf-8") + tail
        e = self.node(unreal.MaterialExpressionCustom, code=code, description=file, output_type=kinds[width], inputs=pins, additional_outputs=outs)
        for name, source in sources.items():
            source, out = source if isinstance(source, tuple) else (source, "")
            self.join(source, e, name, out)
        return e

    def out(self, source, target, pin=""):
        if not (_lib.connect_material_property(source, pin, target) or (not pin and _lib.connect_material_property(source, "return", target))):
            raise RuntimeError(f"{self.name}: cannot connect {pin or 'result'} to {target}")

    def done(self):
        _lib.recompile_material(self.mat)
        _assets.save_asset(self.path)
        return self.mat


def _sides() -> list[float]:
    """Metres that the picture of each kind of ground is wide."""
    return [float(json.loads((OUT / "ground" / f"{kind}.json").read_text(encoding="utf-8"))["side"]) for kind in GROUND]


def print_node(g: _Graph, pos, near, vertex, prints: tuple):
    """Slope of the print of the links and the light left in it, on a tile of TigerSoil.cpp; vertex: its colours."""
    where, sheet = prints
    deep = g.node(unreal.MaterialExpressionMultiply, const_b=0.3)
    g.join(vertex, deep, "A", "A")
    heights = g.node(unreal.MaterialExpressionTextureObject, texture=sheet, sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    return g.custom("print.hlsl", {
        "Pos": pos, "Local": g.node(unreal.MaterialExpressionTextureCoordinate, coordinate_index=0), "Slot": g.node(unreal.MaterialExpressionTextureCoordinate, coordinate_index=1),
        "Sight": g.node(unreal.MaterialExpressionCameraVectorWS), "Up": g.node(unreal.MaterialExpressionVertexNormalWS), "Near": near, "Deep": deep, "Soft": (vertex, "R"),
        "Prints": g.picture(where, True), "Sheet": heights}, 3, {})


def _ground(name: str, tex: dict, half: float, tile: bool, tiles=None, grass=None, prints=None):
    """The landscape (with holes where a fine tile lies, and the plants that grow on it) or the fine tiles themselves."""
    g = _Graph(name, tangent_space_normal=False,
               blend_mode=unreal.BlendMode.BLEND_OPAQUE if tile else unreal.BlendMode.BLEND_MASKED)
    pos = g.metres()
    away = g.node(unreal.MaterialExpressionPixelDepth)
    near = g.node(unreal.MaterialExpressionMultiply, const_b=0.01)
    g.join(away, near, "A")
    sources = {"Pos": pos, "Half": g.number(half), "Near": near, "Up": g.node(unreal.MaterialExpressionVertexNormalWS)}
    if tile:
        vertex = g.node(unreal.MaterialExpressionVertexColor)
        sources |= {"Trod": (vertex, "G"), "Wet": (vertex, "R"), "Print": print_node(g, pos, near, vertex, prints)}
    else:
        sources |= {"Trod": g.number(0), "Wet": g.number(0), "Print": g.node(unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(0, 0, 1))}
    sources |= {"Ground": g.picture(tex["ground"], True), "Fields": g.picture(tex["fields"], True)}
    sources["Sides"] = g.node(unreal.MaterialExpressionConstant4Vector, constant=unreal.LinearColor(*_sides()))
    for kind in GROUND:
        sources[f"{kind.capitalize()}C"] = g.picture(tex[f"{kind}_color"], False)
        sources[f"{kind.capitalize()}S"] = g.picture(tex[f"{kind}_shape"], True)
    e = g.custom("ground.hlsl", sources, 3, {"oRough": 1, "oNormal": 3, "oGrow": 4}, "float3 oColour;\n", "\nreturn oColour;\n")
    g.out(e, _prop.MP_BASE_COLOR)
    g.out(e, _prop.MP_ROUGHNESS, "oRough")
    g.out(e, _prop.MP_NORMAL, "oNormal")
    g.out(g.number(0.25), _prop.MP_SPECULAR)
    if not tile:
        code = unreal.CustomInput(), unreal.CustomInput(), unreal.CustomInput()
        for pin, label in zip(code, ("Pos", "Half", "Tiles")):
            pin.set_editor_property("input_name", label)
        hole = g.node(unreal.MaterialExpressionCustom, description="room for the fine tiles",
                      output_type=unreal.CustomMaterialOutputType.CMOT_FLOAT1, inputs=list(code),
                      code="return Texture2DSampleLevel(Tiles, TilesSampler, Pos.xy / (2.0 * Half) + 0.5, 0).r > 0.5 ? 0.0 : 1.0;")
        g.join(pos, hole, "Pos")
        g.join(sources["Half"], hole, "Half")
        g.join(g.picture(tiles, True), hole, "Tiles")
        g.out(hole, _prop.MP_OPACITY_MASK)
        inputs = []
        for label, kind in grass.items():
            inputs.append(unreal.GrassInput())
            inputs[-1].set_editor_property("name", label)
            inputs[-1].set_editor_property("grass_type", kind)
        grow = g.node(unreal.MaterialExpressionLandscapeGrassOutput, grass_types=inputs)
        for label, channel in zip(grass, "rgba"):
            pick = g.node(unreal.MaterialExpressionComponentMask, **{c: c == channel for c in "rgba"})
            g.join(e, pick, "", "oGrow")
            g.join(pick, grow, label)
    return g.done()


def course_soil(name: str, content: str, dark, light):
    """The ground of the test course (cad/ue/ue_tiger131.py) as TigerSoil.cpp draws it: squares of 5 m, kinds of ground, prints."""
    g = _Graph(name, content, tangent_space_normal=False)
    pos, vertex = g.metres(), g.node(unreal.MaterialExpressionVertexColor)
    near = g.node(unreal.MaterialExpressionMultiply, const_b=0.01)
    g.join(g.node(unreal.MaterialExpressionPixelDepth), near, "A")
    shades = [g.node(unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(*rgb)) for rgb in (dark, light)]
    e = g.custom("course_soil.hlsl", {"Pos": pos, "Dark": shades[0], "Light": shades[1], "Up": g.node(unreal.MaterialExpressionVertexNormalWS), "Wet": (vertex, "R"),
                                      "Trod": (vertex, "G"), "Road": (vertex, "B"), "Print": print_node(g, pos, near, vertex, print_textures())}, 3,
                 {"oNormal": 3}, "float3 oColour;\n", "\nreturn oColour;\n")
    g.out(e, _prop.MP_BASE_COLOR)
    g.out(e, _prop.MP_NORMAL, "oNormal")
    g.out(g.number(0.95), _prop.MP_ROUGHNESS)
    return g.done()


def _plant(name: str, kind: int, tex: dict, half: float, pressed, beyond: float = 0.0, photo=None, dry: float = 0.0):
    """beyond: m; the coarse plants for far away begin where the fine ones end. photo: colour and, as alpha, the outline of the leaves."""
    more = {"blend_mode": unreal.BlendMode.BLEND_MASKED, "opacity_mask_clip_value": 0.35} if photo else {}
    g = _Graph(name, two_sided=True, **more, shading_model=unreal.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE, used_with_instanced_static_meshes=True)
    vertex = g.node(unreal.MaterialExpressionVertexColor)
    size, fields, what = g.number(half), g.picture(tex["fields"], True), g.number(kind)
    if photo:
        look = g.node(unreal.MaterialExpressionTextureSample, texture=photo, sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR)
        e = g.custom("leaf.hlsl", {"C": (look, "RGB"), "V": (vertex, ""), "Dry": g.number(dry)}, 3,
                     {"oThrough": 3, "oRough": 1}, "float3 oColour;\n", "\nreturn oColour;\n")
        g.out(look, _prop.MP_OPACITY_MASK, "A")
    else:
        # no leaf has a shadow side (below), but a field of crop is darker than one stalk: measured in clear weather
        shade = "\noColour *= float3(0.72, 0.71, 0.64); oThrough *= float3(0.72, 0.71, 0.64);" if kind == 0 else ""
        e = g.custom("plants.hlsl", {"Pos": g.metres(), "Half": size, "Kind": what, "V": (vertex, ""), "Fields": fields}, 3,
                     {"oThrough": 3, "oRough": 1}, "float3 oColour;\n", shade + "\nreturn oColour;\n")
    g.out(e, _prop.MP_BASE_COLOR)
    g.out(e, _prop.MP_SUBSURFACE_COLOR, "oThrough")
    g.out(e, _prop.MP_ROUGHNESS, "oRough")
    g.out(g.number(0.25), _prop.MP_SPECULAR)
    # light from above on both sides of the leaves, as the normals of the models say: Unreal turns the back downwards, and under a grey sky it was black
    turned = g.node(unreal.MaterialExpressionMultiply)
    g.join(g.node(unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(0, 0, 1)), turned, "A")
    g.join(g.node(unreal.MaterialExpressionTwoSidedSign), turned, "B")
    g.out(turned, _prop.MP_NORMAL)
    local = g.node(unreal.MaterialExpressionLocalPosition)
    metres = g.node(unreal.MaterialExpressionMultiply, const_b=0.01)
    g.join(local, metres, "A")
    wind = g.node(unreal.MaterialExpressionCollectionParameter, collection=unreal.load_asset(WEATHER), parameter_name="Wind")
    eye = g.node(unreal.MaterialExpressionMultiply, const_b=0.01)
    plain = g.node(unreal.MaterialExpressionTruncateLWC)
    g.join(g.node(unreal.MaterialExpressionCameraPositionWS), plain)
    g.join(plain, eye, "A")
    bend = g.custom("bend.hlsl", {"Eye": eye, "Beyond": g.number(beyond), "Local": metres, "Pos": g.metres(False), "Half": size, "Kind": what, "V": (vertex, ""), "Fields": fields,
                                  "Pressed": g.picture(pressed, True), "Clock": g.node(unreal.MaterialExpressionTime), "Wind": wind}, 3, {})
    g.out(bend, _prop.MP_WORLD_POSITION_OFFSET)
    return g.done()


def _stone(tex: dict, half: float, pressed, photo: str = ""):
    """Limestone: the picture of the track, which is of the same rock, from three sides; photo: a scanned stone with its own picture."""
    g = _Graph(f"M_Stone{photo.capitalize()}", used_with_instanced_static_meshes=True)
    if photo:
        look = g.node(unreal.MaterialExpressionTextureSample, texture=tex[f"{photo}_color"], sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR)
        lean = g.node(unreal.MaterialExpressionTextureSample, texture=tex[f"{photo}_normal"], sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_NORMAL)
        g.out(lean, _prop.MP_NORMAL, "RGB")
        e = g.custom("scan.hlsl", {"C": (look, "RGB"), "Pos": g.metres(False)}, 3, {})
    else:
        e = g.custom("stone.hlsl", {"Pos": g.metres(), "Up": g.node(unreal.MaterialExpressionVertexNormalWS),
                                "TrackC": g.picture(tex["track_color"], False), "BareC": g.picture(tex["bare_color"], False)}, 3, {})
    g.out(e, _prop.MP_BASE_COLOR)
    g.out(g.number(0.9), _prop.MP_ROUGHNESS)
    g.out(g.number(0.25), _prop.MP_SPECULAR)
    metres = g.node(unreal.MaterialExpressionMultiply, const_b=0.01)
    g.join(g.node(unreal.MaterialExpressionLocalPosition), metres, "A")
    press = g.custom("press.hlsl", {"Local": metres, "Pos": g.metres(False), "Half": g.number(half), "Pressed": g.picture(pressed, True)}, 3, {})
    g.out(press, _prop.MP_WORLD_POSITION_OFFSET)
    return g.done()


def _outside(name: str, picture, tex: dict):
    g = _Graph(name)
    near = g.node(unreal.MaterialExpressionMultiply, const_b=0.01)
    g.join(g.node(unreal.MaterialExpressionPixelDepth), near, "A")
    e = g.custom("outside.hlsl", {"Pos": g.metres(), "Near": near, "UV": g.node(unreal.MaterialExpressionTextureCoordinate, coordinate_index=0),
                                  "Colours": g.picture(picture, False), "RoughC": g.picture(tex["rough_color"], False)}, 3, {})
    g.out(e, _prop.MP_BASE_COLOR)
    g.out(g.number(0.95), _prop.MP_ROUGHNESS)
    g.out(g.number(0.15), _prop.MP_SPECULAR)
    return g.done()


def _overcast(clouds: dict):
    """The low clouds as a volume. The numbers are those of terrain/make_sky.py."""
    picture = _texture(OUT / "clouds.png", "T_clouds", False, False, whole=True)
    g = _Graph("M_Overcast", blend_mode=unreal.BlendMode.BLEND_ADDITIVE, material_domain=unreal.MaterialDomain.MD_VOLUME, used_with_volumetric_cloud=True)
    place = g.node(unreal.MaterialExpressionCloudSampleAttribute)
    east, north = clouds["drift"]
    drift = g.node(unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(east, -north, 0))
    # the place with all offsets: the one without them stays the same along the whole ray in clouds
    e = g.custom("clouds.hlsl", {"Pos": g.metres(), "High": (place, "NormAltitudeInLayer"), "Side": g.number(clouds["side_m"]), "Deep": g.number(clouds["depth_most"]),
                                 "Tall": g.number(clouds["height_m"]), "Drift": drift, "Clock": g.node(unreal.MaterialExpressionTime), "Clouds": g.picture(picture, True)}, 1, {})
    g.out(e, _prop.MP_SUBSURFACE_COLOR)                       # of a volume: the extinction, 1/m
    g.out(g.node(unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(1, 1, 1)), _prop.MP_BASE_COLOR)      # water drops swallow no light
    # light that is scattered many times is what makes such a cloud bright from below
    g.node(unreal.MaterialExpressionVolumetricAdvancedMaterialOutput, const_phase_g=0.85, const_phase_g2=-0.2, const_phase_blend=0.3,
           multi_scattering_approximation_octave_count=2, const_multi_scattering_contribution=0.7, const_multi_scattering_occlusion=0.2,
           const_multi_scattering_eccentricity=0.3, ground_contribution=True, gray_scale_material=True)
    return g.done()


# name: meshes, plants per 100 m2, seen until m, (smallest, largest), turned at random, on the slope, shadow
# The stones are half a metre across at size 1. They have no collision, so none is larger than a track presses into the soil.
GROW = {
    # near and mid: the density that gives a grid of 0.7 and of 1.4 m, on which their drilled rows meet (make_plants.py)
    "Crop": [("crop_near", 2, 400, 45, (1.0, 1.0), False, False, True), ("crop_mid", 2, 100, 110, (1.0, 1.0), False, False, False),
             ("crop_far", 2, 110, 260, (0.95, 1.05), True, False, False)],
    "Grass": [("grass_near", 2, 300, 40, (0.7, 1.15), True, True, True), ("grass_photo", 2, 150, 35, (0.8, 1.4), True, True, True), ("grass_far", 2, 90, 170, (0.8, 1.2), True, True, False)],
    "Flowers": [("flowers", 2, 55, 60, (0.8, 1.2), True, True, True), ("bush", 2, 2.2, 260, (0.6, 1.5), True, False, True)],
    "Stones": [("stone_small", 3, 60, 70, (0.12, 0.55), True, True, True), ("stone_large", 2, 1.6, 400, (0.5, 1.1), True, True, True)],
}


# the stones of the scans have 500 and 2,500 triangles and are seen until 70 and 400 m: share of the triangles, from this height on the picture (1: all of it)
STONE_STEPS = {600: [(1.0, 1.0), (0.25, 0.035), (0.08, 0.012)], 10000: [(1.0, 1.0), (0.2, 0.08), (0.05, 0.025), (0.015, 0.008)]}


def _still(v) -> None:
    """A stone does not move in the wind: its shadow is kept, though its material (pressed down under the track) could move it."""
    v.set_editor_property("shadow_cache_invalidation_behavior", unreal.ShadowCacheInvalidationBehavior.RIGID)


def stones() -> dict:
    """Coarser forms of the stones for far away, and shadows that are kept. assets() does it as well; this alone for a project that has them already."""
    editor = unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem)
    kind = unreal.load_asset(f"{CONTENT}/Grass_Stones")
    varieties, out = list(kind.get_editor_property("grass_varieties")), {}
    for v in varieties:
        _still(v)
        mesh = v.get_editor_property("grass_mesh")
        if mesh.get_name() in out:
            continue
        steps = next(s for most, s in sorted(STONE_STEPS.items()) if mesh.get_num_triangles(0) <= most)
        options = unreal.StaticMeshReductionOptions()
        options.set_editor_property("auto_compute_lod_screen_size", False)
        rows = []
        for share, size in steps:
            row = unreal.StaticMeshReductionSettings()
            row.set_editor_property("percent_triangles", share)
            row.set_editor_property("screen_size", size)
            rows.append(row)
        options.set_editor_property("reduction_settings", rows)
        if editor.set_lods(mesh, options) != len(steps):
            raise RuntimeError(f"{mesh.get_name()}: the coarser forms could not be made")
        _assets.save_loaded_asset(mesh)
        out[mesh.get_name()] = [mesh.get_num_triangles(k) for k in range(len(steps))]
    kind.set_editor_property("grass_varieties", varieties)
    _assets.save_loaded_asset(kind)
    unreal.SystemLibrary.execute_console_command(None, "grass.FlushCache")
    unreal.log(f"[tunisia] triangles of the stones: {out}")
    return out


def _grass(meshes: dict, only=tuple(GROW)) -> dict:
    out = {}
    for name, rows in GROW.items():
        if name not in only:
            continue
        path = f"{CONTENT}/Grass_{name}"
        kind = unreal.load_asset(path) if _assets.does_asset_exist(path) else _tool().create_asset(
            f"Grass_{name}", CONTENT, unreal.LandscapeGrassType, unreal.LandscapeGrassTypeFactory())
        varieties = []
        for family, count, density, far, (small, large), turned, sloped, shadow in rows:
            if f"{family}_0" not in meshes:                    # grass_photo without use_materials.py
                continue
            for k in range(count):
                v = unreal.GrassVariety()
                share = unreal.PerPlatformFloat()
                share.set_editor_property("default", density / count)
                ends = [unreal.PerPlatformInt(), unreal.PerPlatformInt()]
                ends[0].set_editor_property("default", int(75 * far))
                ends[1].set_editor_property("default", int(100 * far))
                size = unreal.FloatInterval()
                size.set_editor_property("min", small)
                size.set_editor_property("max", large)
                for key, value in {"grass_mesh": meshes[f"{family}_{k}"], "grass_density": share, "use_grid": True,
                                   "placement_jitter": 0.0 if family in ("crop_near", "crop_mid") else 1.0, "start_cull_distance": ends[0],
                                   "end_cull_distance": ends[1], "scaling": unreal.GrassScaling.UNIFORM, "scale_x": size,
                                   "random_rotation": turned, "align_to_surface": sloped, "cast_dynamic_shadow": shadow,
                                   "receives_decals": False, "affect_distance_field_lighting": False,
                                   "instance_world_position_offset_disable_distance": 0}.items():
                    v.set_editor_property(key, value)
                if name == "Stones":
                    _still(v)
                varieties.append(v)
        kind.set_editor_property("grass_varieties", varieties)
        _assets.save_asset(path)
        out[name] = kind
    return out


def _plants(tex: dict, half: float, pressed, only: str = "") -> dict:
    ends = {family: far for rows in GROW.values() for family, _, _, far, *_ in rows}
    out = {n: _plant(f"M_{n.capitalize()}", k, tex, half, pressed) for k, n in enumerate(("crop", "grass", "flowers", "bush")) if n.startswith(only)}
    before = {"crop_mid": "crop_near", "crop_far": "crop_mid", "grass_far": "grass_near"}      # each begins where the finer one ends
    return out | {n: _plant("M_" + n.title().replace("_", ""), 0 if n.startswith("crop") else 1, tex, half, pressed, ends[finer]) for n, finer in before.items() if n.startswith(only)}


def _photo_plant(picture: str, tex: dict, half: float, pressed):
    return _plant(f"M_{picture.title().replace('_', '')}Photo", 3 if picture == "bush" else 1, tex, half, pressed,
                  photo=tex[f"{picture}_color"], dry=0.3 if picture == "bush" else 0.9)


def plant_materials() -> list[str]:
    """Only the materials that bend in the wind, from the pictures that are in Unreal already: after a change of bend.hlsl, plants.hlsl or leaf.hlsl."""
    _wind(_kind()[1])
    half, pressed = float(_info()["half"]), unreal.load_asset(f"{CONTENT}/RT_Pressed")
    photos = [n for n in ("grass_a", "grass_b", "bush") if _assets.does_asset_exist(f"{CONTENT}/Textures/T_{n}_color")]
    tex = {n: unreal.load_asset(f"{CONTENT}/Textures/T_{n}") for n in ("fields", *(f"{n}_color" for n in photos))}
    made = [*_plants(tex, half, pressed).values(), *(_photo_plant(n, tex, half, pressed) for n in photos)]
    return [m.get_name() for m in made]


def crop() -> list[str]:
    """Only the crop, after a change of make_plants.py or GROW["Crop"]: its materials, meshes and list of plants."""
    _wind(_kind()[1])
    half, pressed = float(_info()["half"]), unreal.load_asset(f"{CONTENT}/RT_Pressed")
    looks = _plants({"fields": unreal.load_asset(f"{CONTENT}/Textures/T_fields")}, half, pressed, "crop")
    meshes = {}
    for file in sorted((OUT / "plants").glob("crop_*.glb")):
        meshes[file.stem] = _mesh(file, looks[file.stem.rsplit("_", 1)[0].removesuffix("_near")])
    _grass(meshes, ("Crop",))
    unreal.SystemLibrary.execute_console_command(None, "grass.FlushCache")
    return sorted(meshes)


def assets(new: bool = False) -> dict:
    """All that is not in a level. new: terrain/out was just made anew and is to replace the soil that is in the project."""
    info = _info()
    soil = FILES / f"{NAME}_soil.r8"
    if not new and soil.exists() and soil.read_bytes() != (OUT / "soil.r8").read_bytes():
        raise RuntimeError(f"{OUT} is not of the same version as {soil.name}: run terrain/build_terrain.py; if the ground was changed on purpose, then assets(new=True) or land(new=True)")
    _wind(_kind()[1])
    half = float(info["half"])
    FILES.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(OUT / "soil.r8", soil)
    tex = {n: _texture(OUT / f"{n}.png", f"T_{n}", False, True, whole=True) for n in ("ground", "fields")}
    tex |= {n: _texture(OUT / f"{n}.png", f"T_{n}", True, True) for n in ("outside_near", "outside_far")}
    for kind in GROUND:
        tex[f"{kind}_color"] = _texture(OUT / "ground" / f"{kind}_color.png", f"T_{kind}_color", True, False, whole=True)
        tex[f"{kind}_shape"] = _texture(OUT / "ground" / f"{kind}_shape.png", f"T_{kind}_shape", False, False)
    tiles, pressed = _target("RT_Tiles", int(2 * half) // 4, False), _target("RT_Pressed", int(4 * half), True)
    plants = _plants(tex, half, pressed)
    # the photographed plants and stones of use_materials.py, if they are there
    listed = OUT / "photo/models.json"
    photos = json.loads(listed.read_text(encoding="utf-8")) if listed.exists() else {}
    for file in sorted((OUT / "photo").glob("*.png")):
        is_normal = file.stem.endswith("_normal")
        tex[file.stem] = _texture(file, f"T_{file.stem}", not is_normal, False, leaf=file.stem in ("grass_a_color", "grass_b_color", "bush_color"), normal=is_normal)
    looks = {}
    for picture in sorted(set(photos.values())):
        if f"{picture}_normal" in tex:
            looks[picture] = _stone(tex, half, pressed, picture)
        else:
            looks[picture] = _photo_plant(picture, tex, half, pressed)
    stone = _stone(tex, half, pressed)
    meshes = {}
    for file in sorted((OUT / "plants").glob("*.glb")):
        family = file.stem.rsplit("_", 1)[0].removesuffix("_near")
        key = file.stem
        if family == "stone":
            k = int(file.stem.split("_")[1])
            key = f"stone_small_{k}" if k < 3 else f"stone_large_{k - 3}"
        meshes[key] = _mesh(file, looks[photos[file.stem]] if file.stem in photos else plants.get(family, stone))
    out = {"land": _ground("M_Land", tex, half, False, tiles, _grass(meshes)), "tile": _ground("M_LandTile", tex, half, True, prints=print_textures()),
           "near": _outside("M_OutsideNear", tex["outside_near"], tex), "far": _outside("M_OutsideFar", tex["outside_far"], tex)}
    stones()
    unreal.log(f"[tunisia] {len(tex)} pictures, {len(meshes)} plants and stones")
    return out


# ---- the levels ---------------------------------------------------------------

def sun() -> tuple[float, float]:
    """Height above the horizon and direction from north over east, deg."""
    decl = math.radians(23.45 * math.sin(math.radians(360 / 365 * (SUN_DAY - 81))))
    lat, turn = math.radians(LATITUDE), math.radians(15 * (SUN_HOUR - 12))
    high = math.asin(math.sin(lat) * math.sin(decl) + math.cos(lat) * math.cos(decl) * math.cos(turn))
    south = math.atan2(math.sin(turn), math.cos(turn) * math.sin(lat) - math.tan(decl) * math.cos(lat))      # from south to west
    return math.degrees(high), (180 + math.degrees(south)) % 360


SKY = ("Sun", "SkyAtmosphere", "SkyLight", "Clouds", "Exposure")


def _wind(kind: dict) -> None:
    """The wind for the plants, kept where all their materials read it."""
    if _assets.does_asset_exist(WEATHER):
        values = unreal.load_asset(WEATHER)
    else:
        folder, name = WEATHER.rsplit("/", 1)
        values = _tool().create_asset(name, folder, unreal.MaterialParameterCollection, unreal.MaterialParameterCollectionFactoryNew())
    rows = list(values.get_editor_property("vector_parameters"))       # the same entry again: the materials know it by its number
    row = rows[0] if rows else unreal.CollectionVectorParameter()
    east, north = kind["wind"]
    row.set_editor_property("parameter_name", "Wind")
    row.set_editor_property("default_value", unreal.LinearColor(east, -north, math.hypot(east, north), kind["gust"]))
    values.set_editor_property("vector_parameters", [row])
    _assets.save_asset(WEATHER, only_if_is_dirty=False)


def _air(kind: dict) -> None:
    """The same wind and air for shells, smoke and dust."""
    new = {"air.density": [kind["density"]], "air.temperature": [kind["temperature"]], "air.wind": kind["wind"]}
    lines = SHOTS.read_text(encoding="utf-8").splitlines()
    for k, line in enumerate(lines):
        name = line.split(" ", 1)[0]
        if name in new:
            lines[k] = " ".join([name, *(f"{float(v):.9g}" for v in new.pop(name))])
    if new:
        raise RuntimeError(f"{SHOTS} has no {list(new)}")
    SHOTS.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def weather(name: str | None = None) -> str:
    """Sky, light and wind of another kind of weather (terrain/tunisia.yaml, sky); the ground and the vehicle stay. Then Tunisia is open."""
    if _levels().is_in_play_in_editor():
        raise RuntimeError("stop playing first")
    files = unreal.EditorLoadingAndSavingUtils
    if files.get_dirty_map_packages() or files.get_dirty_content_packages():
        raise RuntimeError("save or discard the changes in the editor first")
    name, kind = _kind(name)
    _wind(kind)
    _air(kind)
    if not _levels().load_level(LAND):
        raise RuntimeError(f"cannot open {LAND}")
    for a in _actors().get_all_level_actors():
        if a.get_actor_label() in SKY:
            _actors().destroy_actor(a)
    _sky(_info()["highest"], kind)
    _levels().save_current_level()
    if _assets.does_asset_exist(LEVEL):
        _levels().load_level(LEVEL)
    unreal.log(f"[tunisia] weather {name}")
    return name


def _sky(ground: float, kind: dict) -> None:
    s = _actors()
    low = kind.get("clouds")
    high, azimuth = sun()
    a = math.radians(azimuth + 180)                              # where the light goes to
    light = s.spawn_actor_from_class(unreal.DirectionalLight, unreal.Vector(0, 0, 100 * ground + 5000),
                                     unreal.Rotator(0, -high, math.degrees(math.atan2(-math.cos(a), math.sin(a)))))
    light.set_actor_label("Sun")
    c = light.light_component
    c.set_mobility(unreal.ComponentMobility.MOVABLE)
    for key, value in {"intensity": 8.0, "atmosphere_sun_light": True, "light_source_angle": 0.53, "dynamic_shadow_distance_movable_light": 40000.0,
                       "cast_cloud_shadows": bool(low)}.items():
        c.set_editor_property(key, value)
    if low:
        # the ground sees the sun only through the thin places; half of the haze below the clouds still has light, that of the clouds
        for key, value in {"cloud_shadow_strength": 1.0, "cloud_shadow_on_surface_strength": 1.0, "cloud_shadow_on_atmosphere_strength": 0.5,
                           "cloud_shadow_extent": 45.0, "cloud_shadow_map_resolution_scale": 2.0,
                           "cloud_scattered_luminance_scale": unreal.LinearColor(*(3 * [kind["cloud_light"]]))}.items():
            c.set_editor_property(key, value)
    air = s.spawn_actor_from_class(unreal.SkyAtmosphere, unreal.Vector(0, 0, 0))
    air.set_actor_label("SkyAtmosphere")
    # the photographs show hills 15 km away as a pale edge: dust and haze of a warm spring day
    c = air.get_component_by_class(unreal.SkyAtmosphereComponent)
    c.set_editor_property("mie_scattering_scale", kind["haze"])
    c.set_editor_property("mie_absorption_scale", 0.1 * kind["haze"])
    sky = s.spawn_actor_from_class(unreal.SkyLight, unreal.Vector(0, 0, 100 * ground + 3000))
    sky.set_actor_label("SkyLight")
    sky.light_component.set_mobility(unreal.ComponentMobility.MOVABLE)
    sky.light_component.set_editor_property("real_time_capture", True)
    clouds = s.spawn_actor_from_class(unreal.VolumetricCloud, unreal.Vector(0, 0, 0))
    clouds.set_actor_label("Clouds")
    if low:                                                      # otherwise the fair-weather clouds that come with Unreal
        c = clouds.get_component_by_class(unreal.VolumetricCloudComponent)
        for key, value in {"layer_bottom_altitude": low["base_m"] / 1000, "layer_height": low["height_m"] / 1000, "tracing_start_max_distance": 150.0,
                           "tracing_max_distance": 25.0, "material": _overcast(low),
                           # samples every 40 m, or a layer this thin gets three of them overhead; towards the sun only as far as the layer reaches
                           "view_sample_count_scale": 4.0, "shadow_tracing_distance": 1.5,
                           # the blue sky lights the tops, not the base: water drops are grey from below
                           "sky_light_cloud_bottom_occlusion": 0.9}.items():
            c.set_editor_property(key, value)
    look = s.spawn_actor_from_class(unreal.PostProcessVolume, unreal.Vector(0, 0, 0))
    look.set_actor_label("Exposure")
    look.set_editor_property("unbound", True)
    settings = look.get_editor_property("settings")
    settings.set_editor_property("override_auto_exposure_bias", True)
    settings.set_editor_property("auto_exposure_bias", kind["exposure"])
    look.set_editor_property("settings", settings)


def _landscape(info: dict, material):
    n, dz = info["size"], 100 * info["dz"]                       # cm per step of the file
    maker = unreal.get_editor_subsystem(unreal.LandscapeEditorSubsystem)
    # height in the world = place + (value - 32768) * scale / 128
    middle = 100 * info["z0"] + 32768 * dz
    land = maker.create_landscape(unreal.Vector(0, 0, middle), unreal.Rotator(0, 0, 0), unreal.Vector(100, 100, 128 * dz),
                                  unreal.IntPoint((n - 1) // 126, (n - 1) // 126), 2, 63, material)
    if not land:
        raise RuntimeError("no landscape was made")
    maker.import_heightmap_from_file(land, "Layer", str(OUT / "heights.r16"))
    land.set_actor_label("Land")
    land.set_editor_property("tags", [unreal.Name("SoilLand"), unreal.Name(NAME)])
    for key, value in {"collision_mip_level": 0, "simple_collision_mip_level": 0, "enable_nanite": False}.items():
        land.set_editor_property(key, value)
    return land


def land(new: bool = False) -> dict:
    """The level with the ground, the hills outside and the sky, made anew. new: as in assets()."""
    info = _info()
    made = assets(new)
    if _assets.does_asset_exist(LAND):
        _levels().load_level(LAND)
        for a in _actors().get_all_level_actors():
            _actors().destroy_actor(a)
    elif not _levels().new_level(LAND):
        raise RuntimeError(f"cannot make {LAND}")
    # the landscape asks the material where plants grow; with pictures that are not ready yet they would stand on the track and the rock
    unreal.AutomationLibrary.finish_loading_before_screenshot()
    _landscape(info, made["land"])
    for k, ring in enumerate(info["rings"]):
        mesh = _mesh(OUT / f"{ring['name']}.glb", made["near" if k == 0 else "far"], collide=k == 0)
        a = _actors().spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(0, 0, 0))
        a.set_actor_label(f"Outside_{k + 1}")
        c = a.static_mesh_component
        c.set_static_mesh(mesh)
        c.set_collision_profile_name("BlockAll" if k == 0 else "NoCollision")
        c.set_editor_property("cast_shadow", False)
    _sky(info["highest"], _kind()[1])
    _air(_kind()[1])
    _levels().save_current_level()
    out = {"actors": len(_actors().get_all_level_actors()), "sun_deg": [round(v, 1) for v in sun()]}
    unreal.log(f"[tunisia] land {out}")
    return out


def vehicle() -> dict:
    """The level to play: a copy of the level Tiger131 without its test ground, the vehicle at its place, the land below."""
    info = _info()
    if not _levels().load_level(VEHICLE_LEVEL):
        raise RuntimeError(f"cannot open {VEHICLE_LEVEL}")
    # "save as" over the old one: delete_asset() says yes but leaves the file of a level, and then nothing can be made there
    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    if not unreal.EditorLoadingAndSavingUtils.save_map(editor.get_editor_world(), LEVEL) or not _levels().load_level(LEVEL):
        raise RuntimeError(f"cannot make {LEVEL}")
    if editor.get_editor_world().get_path_name().split(".")[0] != LEVEL:       # or the test ground of Tiger131 would be taken away
        raise RuntimeError(f"{LEVEL} is not the open level")
    found = {}
    for a in _actors().get_all_level_actors():
        found.setdefault(a.get_actor_label(), []).append(a)
    for name in TEST_GROUND:
        for a in found.get(name, []):
            _actors().destroy_actor(a)
    mechanism = found["Mechanism"][0]
    top = found["Tiger131"][0]
    while top.get_attach_parent_actor():
        top = top.get_attach_parent_actor()
    p = info["places"][START[0]]
    place = unreal.Vector(100 * p["x"], -100 * p["y"], 100 * p["z"])
    top.set_actor_location_and_rotation(place, unreal.Rotator(0, 0, -START[1]), False, True)
    mechanism.set_actor_location(place, False, True)
    mechanism.set_editor_property("soil_material", unreal.load_asset(f"{CONTENT}/M_LandTile"))
    start = _actors().spawn_actor_from_class(unreal.PlayerStart, place + unreal.Vector(0, 1200, 300), unreal.Rotator(0, 0, -90))
    start.set_actor_label("PlayerStart")
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
    if not unreal.EditorLevelUtils.add_level_to_world(world, LAND, unreal.LevelStreamingAlwaysLoaded):
        raise RuntimeError(f"cannot add {LAND}")
    _levels().set_current_level_by_name("Tunisia")
    _levels().save_all_dirty_levels()
    out = {"actors": len(_actors().get_all_level_actors()), "start": START[0], "heading_deg": START[1]}
    unreal.log(f"[tunisia] vehicle {out}")
    return out


# ---- checks -------------------------------------------------------------------

def _hit(world, x: float, y: float):
    """What a trace from above meets at x east, y north (m), as TigerMechanism does it: height in m and the actor."""
    hit = unreal.SystemLibrary.line_trace_single_for_objects(world, unreal.Vector(100 * x, -100 * y, 200000), unreal.Vector(100 * x, -100 * y, -100000),
                                                             [unreal.ObjectTypeQuery.OBJECT_TYPE_QUERY1], True, [], unreal.DrawDebugTrace.NONE, True)
    if not hit:
        return None, None
    v = hit.to_dict()
    return v["impact_point"].z / 100, v["hit_actor"]


def check(points: int = 400) -> dict:
    """Heights of the landscape against the file, on its points and between them; the ring outside; the materials."""
    import array
    import random
    info = _info()
    half, n = int(info["half"]), info["size"]
    data = array.array("H", (OUT / "heights.r16").read_bytes())
    z = lambda c, r: info["z0"] + data[r * n + c] * info["dz"]  # noqa: E731
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
    rng, on, between, missed = random.Random(1), 0.0, 0.0, 0
    for _ in range(points):
        c, r = rng.randrange(1, n - 2), rng.randrange(1, n - 2)
        height, actor = _hit(world, c - half + 1e-4, half - r - 1e-4)
        if height is None or actor.get_actor_label() != "Land":
            missed += 1
            continue
        on = max(on, abs(height - z(c, r)))
        # in the middle of a square lies the edge between its two triangles: from north-west to south-east
        height, _ = _hit(world, c + 0.5 - half, half - r - 0.5)
        between = max(between, abs(height - (z(c, r) + z(c + 1, r + 1)) / 2))
    edge = max(abs(_hit(world, half + d, y)[0] - _hit(world, half - d, y)[0]) for y in range(-1000, 1001, 100) for d in (0.05,))
    pixel = {}
    photo = [p.split(".")[0].rsplit("/", 1)[1] for p in _assets.list_assets(CONTENT, recursive=False)]
    for name in (*(n for n in photo if n.startswith("M_") and (n.endswith("Photo") or n.startswith("M_Stone") and n != "M_Stone")), "M_Land", "M_LandTile", "M_Crop", "M_CropMid", "M_CropFar", "M_Grass", "M_GrassFar", "M_Flowers", "M_Bush", "M_Stone", "M_OutsideNear", "M_OutsideFar"):
        pixel[name] = _lib.get_statistics(unreal.load_asset(f"{CONTENT}/{name}")).get_editor_property("num_pixel_shader_instructions")
    out = {"on_points_cm": round(100 * on, 2), "between_cm": round(100 * between, 2), "missed": missed, "step_at_the_border_cm": round(100 * edge, 1),
           "pixel_instructions": pixel}
    grass = unreal.load_asset(WEATHER).get_editor_property("vector_parameters")[0].get_editor_property("default_value")
    smoke = next([float(v) for v in line.split()[1:]] for line in SHOTS.read_text(encoding="utf-8").splitlines() if line.startswith("air.wind "))
    out["wind_grass_smoke"] = [[round(grass.r, 2), round(-grass.g, 2)], smoke]
    out["ok"] = (on < 0.01 and between < 0.01 and not missed and edge < 0.10 and all(v > 0 for v in pixel.values())
                 and math.dist([grass.r, -grass.g], smoke) < 0.01)
    (unreal.log if out["ok"] else unreal.log_error)(f"[tunisia] check {out}")
    return out


def light(frames: int = 40) -> dict:
    """Light on a level plate above the hill, with and without the direct sun, in the units of the picture. Not in the same call as weather():
    the light of the sky needs some frames. From the two kinds of weather: terrain/tunisia.yaml, cloud_light."""
    s, world = _actors(), unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
    at = unreal.Vector(0, 0, 100 * _info()["highest"] + 6000)
    plate = s.spawn_actor_from_class(unreal.StaticMeshActor, at)
    camera = s.spawn_actor_from_class(unreal.SceneCapture2D, at + unreal.Vector(0, 0, 300), unreal.Rotator(0, -90, 0))
    try:
        body = plate.static_mesh_component
        body.set_static_mesh(unreal.load_asset("/Engine/BasicShapes/Plane"))
        body.set_material(0, unreal.load_asset("/Engine/BasicShapes/BasicShapeMaterial"))
        plate.set_actor_scale3d(unreal.Vector(20, 20, 1))
        target = unreal.RenderingLibrary.create_render_target2d(world, 32, 32, unreal.TextureRenderTargetFormat.RTF_RGBA32F)
        c = camera.capture_component2d
        # a capture has the light of the sky only with Lumen, which needs what it knew of the frames before
        lumen = c.get_editor_property("post_process_settings")
        lumen.set_editor_property("override_dynamic_global_illumination_method", True)
        lumen.set_editor_property("dynamic_global_illumination_method", unreal.DynamicGlobalIlluminationMethod.LUMEN)
        for key, value in {"texture_target": target, "capture_source": unreal.SceneCaptureSource.SCS_SCENE_COLOR_HDR, "fov_angle": 30.0,
                           "capture_every_frame": False, "capture_on_movement": False, "always_persist_rendering_state": True,
                           "post_process_settings": lumen, "post_process_blend_weight": 1.0}.items():
            c.set_editor_property(key, value)

        def look() -> float:
            for _ in range(frames):
                c.capture_scene()
            seen = unreal.RenderingLibrary.read_render_target_raw(world, target, False)      # normalized it would end at 1
            return sum(0.2126 * v.r + 0.7152 * v.g + 0.0722 * v.b for v in seen) / len(seen)
        whole = look()
        # the sun lights only what shares a channel with it. To hide it would make the sky dark as well
        body.set_lighting_channels(False, True, False)
        sky = look()
    finally:
        s.destroy_actor(camera)
        s.destroy_actor(plate)
    out = {"whole": whole, "sky": sky, "sun": whole - sky}
    unreal.log(f"[tunisia] light {out}")
    return out


def check_drive(seconds: float = 40.0) -> dict:
    """In the editor, without playing: the vehicle settles on the slope, drives off, climbs over the hill."""
    actor = [a for a in _actors().get_all_level_actors() if a.get_actor_label() == "Mechanism"][0]
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
    keep = {k: actor.get_editor_property(k) for k in ("gear", "steer", "time_scale", "throttle", "brake", "auto_shift", "soil")}
    rows = []

    def run(time):
        for _ in range(round(60 * time)):
            actor.advance(1 / 60)
            rows.append(list(actor.get_drive_state()))
    try:
        for key, value in {"time_scale": 1.0, "gear": 0, "throttle": 0.0, "brake": 1.0, "soil": True, "auto_shift": False}.items():
            actor.set_editor_property(key, value)
        if not actor.begin_drive():
            raise RuntimeError("the vehicle cannot drive, see the output log")
        run(3.0)
        still = rows[-1]
        for key, value in {"brake": 0.0, "gear": 1, "throttle": 0.7, "auto_shift": True}.items():
            actor.set_editor_property(key, value)
        run(seconds)
        worst = max(abs(r[2] - _hit(world, r[0], r[1])[0]) for r in rows[::30])
    finally:
        for key, value in keep.items():
            actor.set_editor_property(key, value)
        actor.reset_pose()
    end = rows[-1]
    out = {"rest_pitch_roll_deg": [round(math.degrees(v), 2) for v in still[3:5]], "way_m": round(math.dist(still[:2], end[:2]), 1),
           "climbed_m": round(max(r[2] for r in rows) - still[2], 2), "fastest_kmh": round(3.6 * max(r[6] for r in rows), 1),
           "sunk_mm": round(1000 * max(r[9] for r in rows), 1), "tiles": int(end[11]), "above_ground_m": round(worst, 2)}
    out["ok"] = out["way_m"] > 50 and worst < 1.0
    (unreal.log if out["ok"] else unreal.log_error)(f"[tunisia] drive {out}")
    return out


# ---- pictures -----------------------------------------------------------------

# seen from the vehicle: camera and target, m ahead, left and up; degrees
VIEWS = {
    "front": ((11.0, 7.0, 2.4), (-1.5, 0, 1.4), 50),
    "rear": ((-17.0, 7.0, 5.0), (12.0, -1.0, 1.0), 60),
    "photo": ((8.5, -5.0, 1.6), (-1.5, 0.5, 1.5), 48),           # as in the photographs of May 1943
    "crew": ((-1.6, 0.6, 3.6), (100.0, 0.0, -3.0), 75),
    "wide": ((-70.0, 45.0, 24.0), (60.0, -10.0, 0.0), 65),
    "north": ((-2.0, -9.0, 2.2), (-2.0, 60.0, 3.0), 60),
}


def view(name: str) -> None:
    eye, target, fov = VIEWS[name]
    p = _info()["places"][START[0]]
    a = math.radians(START[1])
    to = lambda v: unreal.Vector(100 * (p["x"] + v[0] * math.cos(a) - v[1] * math.sin(a)),  # noqa: E731
                                 -100 * (p["y"] + v[0] * math.sin(a) + v[1] * math.cos(a)), 100 * (p["z"] + v[2]))
    look = unreal.MathLibrary.find_look_at_rotation(to(eye), to(target))
    cam = [c for c in _actors().get_all_level_actors() if c.get_actor_label() == "ViewCamera"]
    cam = cam[0] if cam else _actors().spawn_actor_from_class(unreal.CameraActor, to(eye))
    cam.set_actor_label("ViewCamera")
    cam.set_actor_location_and_rotation(to(eye), look, False, False)
    cam.camera_component.set_editor_property("field_of_view", float(fov))
    unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).set_level_viewport_camera_info(to(eye), look)


_waiting, _keep = set(), [True]                 # pictures that are not taken yet; the setting of the editor before the first one


def shot(name: str, width: int = 1920, height: int = 1080, frames: int = 40, seconds: float = 6.0) -> str:
    """Takes the picture after some frames, also while another window is in front. In the first frames of a level that was just opened the
    light of the sky does not know the clouds yet and the ground is blue; behind other windows Unreal draws no frames, and it stayed so.
    The plants round a new place of the camera need some seconds more."""
    path = OUT / "shots" / f"ue_tunisia_{name}.png"
    path.parent.mkdir(exist_ok=True)
    cam = [c for c in _actors().get_all_level_actors() if c.get_actor_label() == "ViewCamera"][0]
    speed = unreal.find_object(None, "/Script/UnrealEd.Default__EditorPerformanceSettings")      # the class has no name in Python
    if not _waiting:
        _keep[0] = speed.get_editor_property("bThrottleCPUWhenNotForeground")
    _waiting.add(name)
    speed.set_editor_property("bThrottleCPUWhenNotForeground", False)
    state, ready = {"left": frames, "task": None}, time.monotonic() + seconds

    def tick(_):
        state["left"] -= 1
        if state["left"] == 0 and time.monotonic() < ready:
            state["left"] = 1
        try:
            if state["left"] == 0:
                state["task"] = unreal.AutomationLibrary.take_high_res_screenshot(width, height, str(path), cam)
            if state["left"] > 0 or (state["left"] > -600 and state["task"] and not state["task"].is_task_done()):
                return
        except Exception as error:
            unreal.log_error(f"[tunisia] picture {name}: {error}")
        unreal.unregister_slate_post_tick_callback(handle)
        _waiting.discard(name)
        if not _waiting:
            speed.set_editor_property("bThrottleCPUWhenNotForeground", _keep[0])
    handle = unreal.register_slate_post_tick_callback(tick)
    return str(path)
