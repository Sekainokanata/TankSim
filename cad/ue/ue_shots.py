"""Materials for the shots (Source/TankSim/Shots/TigerShots.cpp), and a check while playing. Run in the Python of the editor:

    import sys; sys.path.insert(0, r"D:\\TankSim\\cad\\ue")
    import ue_shots as s
    s.materials()     # /Game/TankSim/Shots: M_ShotCloud, M_ShotBall, M_ShotClod, M_ShotTracer; not while playing
    s.check()         # while playing (Tiger131 or Tunisia): fires both guns, writes what happened to the log and to s.RESULT

cad/build_shots.py has to have written Content/TankSim/Shots/shots.txt before.
"""
from __future__ import annotations

from pathlib import Path

import unreal

CODE = Path(__file__).resolve().parent
CONTENT = "/Game/TankSim/Shots"
_lib = unreal.MaterialEditingLibrary
_assets = unreal.EditorAssetLibrary
_prop = unreal.MaterialProperty
_float = {1: unreal.CustomMaterialOutputType.CMOT_FLOAT1, 3: unreal.CustomMaterialOutputType.CMOT_FLOAT3}
RESULT: dict = {}


class _Graph:
    """A material that is made anew."""

    def __init__(self, name: str, **settings):
        self.name, self.path, self.y = name, f"{CONTENT}/{name}", 0
        if _assets.does_asset_exist(self.path):
            self.mat = unreal.load_asset(self.path)
            _lib.delete_all_material_expressions(self.mat)
        else:
            self.mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(name, CONTENT, unreal.Material, unreal.MaterialFactoryNew())
        for key, value in settings.items():
            self.mat.set_editor_property(key, value)

    def node(self, kind: str, **settings):
        self.y += 140
        e = _lib.create_material_expression(self.mat, getattr(unreal, f"MaterialExpression{kind}"), -1200, self.y)
        for key, value in settings.items():
            e.set_editor_property(key, value)
        return e

    def join(self, a, b, pin: str = "", out: str = ""):
        if not _lib.connect_material_expressions(a, out, b, pin):
            raise RuntimeError(f"{self.name}: cannot connect {a.get_name()}.{out} to {b.get_name()}.{pin}")

    def after(self, kind: str, source, **settings):
        e = self.node(kind, **settings)
        self.join(source, e)
        return e

    def instance(self, first: int, three: bool):
        """Numbers of the instance, by way of the vertices."""
        kind = "PerInstanceCustomData3Vector" if three else "PerInstanceCustomData"
        return self.after("VertexInterpolator", self.node(kind, data_index=first))

    def view(self) -> dict:
        """What both clouds want to know of the ray and the light (the sun as on the ground: lower faces of a box lie in the ground, where it is dark)."""
        return {"Eye": self.after("TruncateLWC", self.node("CameraPositionWS")), "World": self.after("TruncateLWC", self.node("WorldPosition")),
                "Depth": self.node("SceneDepth"), "Pixel": self.node("PixelDepth"), "Facing": self.node("TwoSidedSign"),
                "Sun": self.node("SkyAtmosphereLightIlluminanceOnGround"), "SunWay": self.node("SkyAtmosphereLightDirection"),
                "Sky": self.node("SkyAtmosphereDistantLightScatteredLuminance")}

    def cloud(self, file: str, sources: dict):
        """Colour and cover from the code of this folder."""
        pins = []
        for name in sources:
            pins.append(unreal.CustomInput())
            pins[-1].set_editor_property("input_name", name)
        cover = unreal.CustomOutput()
        cover.set_editor_property("output_name", "oAlpha")
        cover.set_editor_property("output_type", _float[1])
        code = "".join((CODE / f).read_text(encoding="utf-8") for f in ("shot_light.hlsl", file))
        e = self.node("Custom", code=code, description=file, output_type=_float[3], inputs=pins, additional_outputs=[cover])
        for name, source in sources.items():
            self.join(source, e, name)
        self.out(e, _prop.MP_EMISSIVE_COLOR, "return")
        self.out(e, _prop.MP_OPACITY, "oAlpha")

    def out(self, source, target, pin: str = ""):
        if not (_lib.connect_material_property(source, pin, target) or _lib.connect_material_property(source, "", target)):
            raise RuntimeError(f"{self.name}: cannot connect {pin or 'result'} to {target}")

    def done(self):
        _lib.recompile_material(self.mat)
        _assets.save_asset(self.path, only_if_is_dirty=False)


_CLOUD = {"shading_model": unreal.MaterialShadingModel.MSM_UNLIT, "blend_mode": unreal.BlendMode.BLEND_ALPHA_COMPOSITE, "two_sided": True,
          "disable_depth_test": True, "use_translucency_vertex_fog": False}


def materials() -> None:
    g = _Graph("M_ShotCloud", **_CLOUD)
    empty = unreal.load_asset("/Engine/EngineResources/DefaultVolumeTexture")
    kinds = unreal.MaterialSamplerType                       # as the picture that stands in until the game puts in its own
    kind = kinds.SAMPLERTYPE_COLOR if empty.get_editor_property("srgb") else kinds.SAMPLERTYPE_LINEAR_COLOR
    pins = {}
    for n in "AB":
        pins[f"Vol{n}"] = g.node("TextureObjectParameter", parameter_name=f"Vol{n}", texture=empty, sampler_type=kind)
        corner = g.node("VectorParameter", parameter_name=f"Corner{n}")
        pins[f"Corner{n}"] = g.after("ComponentMask", corner, r=True, g=True, b=True, a=False)
        pins[f"Side{n}"] = g.node("ScalarParameter", parameter_name=f"Side{n}", default_value=1.0)
    for name, value in (("Blend", 0.0), ("Fade", 0.0), ("Dense", 1.0)):
        pins[name] = g.node("ScalarParameter", parameter_name=name, default_value=value)
    g.cloud("shot_cloud.hlsl", pins | g.view())
    g.done()

    g = _Graph("M_ShotBall", used_with_instanced_static_meshes=True, **_CLOUD)
    g.cloud("shot_ball.hlsl", {"Middle": g.instance(0, True), "Sigma": g.instance(3, False), "SmokeIn": g.instance(4, False),
                               "DustIn": g.instance(5, False)} | g.view())
    g.done()

    g = _Graph("M_ShotClod", used_with_instanced_static_meshes=True)
    pin = unreal.CustomInput()
    pin.set_editor_property("input_name", "Kind")
    colour = g.node("Custom", description="rock, dry field, wet soil", output_type=_float[3], inputs=[pin],
                    code="return Kind < 0.5 ? float3(0.42, 0.38, 0.31) : Kind < 1.5 ? float3(0.24, 0.18, 0.115) : float3(0.12, 0.085, 0.055);")
    g.join(g.instance(0, False), colour, "Kind")
    g.out(colour, _prop.MP_BASE_COLOR)
    g.out(g.node("Constant", r=0.95), _prop.MP_ROUGHNESS)
    g.out(g.node("Constant", r=0.2), _prop.MP_SPECULAR)
    g.done()

    g = _Graph("M_ShotTracer", used_with_instanced_static_meshes=True, shading_model=unreal.MaterialShadingModel.MSM_UNLIT)
    g.out(g.instance(0, True), _prop.MP_EMISSIVE_COLOR)
    g.done()
    unreal.log("[shots] 4 materials")


NAMES = ("in_the_air", "impacts", "clouds", "clods_flying", "shell", "distance", "time", "speed", "bounced", "burst", "x", "y", "z", "slowest_ms")


def check(seconds: float = 26.0) -> None:
    """Fires Pzgr. 39, then Sprgr., then the machine gun for 2 s; the gun stays where it points. Ends by itself; see RESULT."""
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
    if not world:
        raise RuntimeError("not playing")
    tiger = unreal.GameplayStatics.get_actor_of_class(world, unreal.TigerMechanism)
    shots = tiger.get_editor_property("shots")
    RESULT.clear()
    RESULT.update(done=False, impacts=[], frames=0, longest_frame_ms=0.0)
    todo = [(0.5, lambda: shots.next_shell()), (0.6, tiger.fire), (8.0, tiger.fire), (16.0, lambda: tiger.set_coax_trigger(True)),
            (18.0, lambda: tiger.set_coax_trigger(False))]
    state = {"t": 0.0, "seen": 0}

    def tick(dt: float) -> None:
        try:
            state["t"] += dt
            while todo and state["t"] >= todo[0][0]:
                todo.pop(0)[1]()
            now = dict(zip(NAMES, shots.get_shot_state()))
            RESULT["frames"] += 1
            if state["t"] > 0.5:
                RESULT["longest_frame_ms"] = max(RESULT["longest_frame_ms"], 1000 * dt)
            if int(now["impacts"]) > state["seen"]:
                state["seen"] = int(now["impacts"])
                RESULT["impacts"].append({"at": round(state["t"], 2), **{k: round(v, 3) for k, v in now.items()}})
            if state["t"] < seconds:
                return
            RESULT.update(done=True, mean_fps=round(RESULT["frames"] / state["t"], 1), slowest_cloud_step_ms=now["slowest_ms"])
            unreal.log(f"[shots] {RESULT}")
        except Exception as error:                       # the game has ended
            RESULT.update(done=True, error=str(error))
        unreal.unregister_slate_post_tick_callback(handle)

    handle = unreal.register_slate_post_tick_callback(tick)
