"""Materials for the shots (Source/TankSim/Shots/TigerShots.cpp), and a check while playing. Run in the Python of the editor:

    import sys; sys.path.insert(0, r"D:\\TankSim\\cad\\ue")
    import ue_shots as s
    s.materials()     # /Game/TankSim/Shots: M_ShotCloud, M_ShotBall, M_ShotClod, M_ShotTracer, M_ShotShadow; not while playing
    s.check()         # while playing (Tiger131 or Tunisia): aims, fires both guns, writes what happened to the log and to s.RESULT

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
        cover = unreal.CustomOutput()
        cover.set_editor_property("output_name", "oAlpha")
        cover.set_editor_property("output_type", _float[1])
        code = "".join((CODE / f).read_text(encoding="utf-8") for f in ("shot_light.hlsl", file))
        e = self.custom(sources, code, description=file, output_type=_float[3], additional_outputs=[cover])
        self.out(e, _prop.MP_EMISSIVE_COLOR, "return")
        self.out(e, _prop.MP_OPACITY, "oAlpha")

    def custom(self, sources: dict, code: str, **settings):
        pins = []
        for name in sources:
            pins.append(unreal.CustomInput())
            pins[-1].set_editor_property("input_name", name)
        e = self.node("Custom", code=code, inputs=pins, **settings)
        for name, source in sources.items():
            self.join(source, e, name)
        return e

    def volumes(self, more: str = "") -> dict:
        """Where the two states of a cloud lie, and what they hold; more: its number, when a material knows several."""
        empty = unreal.load_asset("/Engine/EngineResources/DefaultVolumeTexture")
        kinds = unreal.MaterialSamplerType                   # as the picture that stands in until the game puts in its own
        kind = kinds.SAMPLERTYPE_COLOR if empty.get_editor_property("srgb") else kinds.SAMPLERTYPE_LINEAR_COLOR
        pins = {}
        for n in "AB":
            pins[f"Vol{n}{more}"] = self.node("TextureObjectParameter", parameter_name=f"Vol{n}{more}", texture=empty, sampler_type=kind)
            pins[f"Corner{n}{more}"] = self.three(f"Corner{n}{more}")
            pins[f"Side{n}{more}"] = self.node("ScalarParameter", parameter_name=f"Side{n}{more}", default_value=1.0)
        for name in ("BoxLow", "BoxHigh"):
            pins[name + more] = self.three(name + more)
        pins[f"Blend{more}"] = self.node("ScalarParameter", parameter_name=f"Blend{more}", default_value=0.0)
        return pins

    def three(self, name: str):
        return self.after("ComponentMask", self.node("VectorParameter", parameter_name=name), r=True, g=True, b=True, a=False)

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
    pins = g.volumes()
    for name, value in (("Fade", 0.0), ("Dense", 1.0), ("White", 0.97)):
        pins[name] = g.node("ScalarParameter", parameter_name=name, default_value=value)
    g.cloud("shot_cloud.hlsl", pins | g.view())
    g.done()

    g = _Graph("M_ShotBall", used_with_instanced_static_meshes=True, **_CLOUD)
    g.cloud("shot_ball.hlsl", {"Middle": g.instance(0, True), "Sigma": g.instance(3, False), "SmokeIn": g.instance(4, False),
                               "DustIn": g.instance(5, False), "White": g.instance(6, False)} | g.view())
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
    # of the sun, while playing (UTigerShots)
    g = _Graph("M_ShotShadow", material_domain=unreal.MaterialDomain.MD_LIGHT_FUNCTION)
    pins = {"World": g.after("TruncateLWC", g.node("WorldPosition")), "SunWay": g.three("SunWay")}
    for k in range(8):                                       # CloudCount in TigerShots.cpp
        pins |= g.volumes(str(k))
        pins[f"Shade{k}"] = g.node("ScalarParameter", parameter_name=f"Shade{k}", default_value=0.0)
    g.out(g.custom(pins, (CODE / "shot_shadow.hlsl").read_text(encoding="utf-8"), description="shot_shadow.hlsl", output_type=_float[1]), _prop.MP_EMISSIVE_COLOR)
    g.done()
    unreal.log("[shots] 5 materials")


NAMES = ("in_the_air", "impacts", "clouds", "clods_flying", "shell", "distance", "time", "speed", "bounced", "burst", "x", "y", "z", "slowest_ms",
         "game_ms", "step_ms", "pictures_ms", "steps", "balls", "on_card", "coax_rounds", "hull_rounds")
# where the gun points for the check: to the right of the bow and up (deg); past the hills of the course, and into the land before the tank
AIM = {"Tiger131": (10.0, 0.0), "Tunisia": (0.0, -7.2)}


def check(right: float | None = None, up: float | None = None, seconds: float = 26.0, draw: bool = True, cores: int = 64, solve: bool = True,
          sound: bool = True, card: bool = True, shadow: bool = True, hull: tuple[float, float] | None = None,
          fire: bool = True, profile: bool = False) -> None:
    """Turns the gun (AIM, unless told), fires Pzgr. 39, then Sprgr., then the machine gun for 2 s. Ends by itself; see RESULT.

    RESULT["each_second"] tells what the frames cost while clods fly, clouds are drawn or nothing happens (the seconds before 0: aiming).
    draw=False: the clouds are solved but not drawn; the difference is what the graphics card needs for them.
    cores: for each cloud that is being solved (64: all there are).
    solve=False: clouds are drawn but stand still, nothing is solved; the difference is what the solving costs, wherever it costs it.
    card=False: the processor solves the clouds, as it did before the graphics card could; cores counts only then.
    shadow=False: the clouds throw no shadow.
    sound=False: the sound of the vehicle and the shots is off.
    hull=(yaw, pitch): the machine gun in the hull points there (deg, + = left, up) and fires for 2 s as well, half a second after the other one.
    fire=False: the same seconds without a shot, to compare.
    profile=True: writes them with the CSV profiler as well (Saved/Profiling/CSV); python cad/ue/ue_fps.py <file.csv> ... shows where the time goes.
    """
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
    if not world:
        raise RuntimeError("not playing")
    tiger = unreal.GameplayStatics.get_actor_of_class(world, unreal.TigerMechanism)
    shots = tiger.get_editor_property("shots")
    shots.set_editor_property("draw_clouds", draw)
    shots.set_editor_property("cloud_cores", cores)
    shots.set_editor_property("solve_clouds", solve)
    shots.set_editor_property("clouds_on_card", card)
    shots.set_editor_property("cloud_shadows", shadow)
    heard = tiger.get_editor_property("hearing")
    if not sound:
        tiger.set_editor_property("hearing", unreal.TigerHearing.OFF)
    aim = AIM.get(unreal.GameplayStatics.get_current_level_name(world), (0.0, 0.0))
    goal = {"hand": -(aim[0] if right is None else right), "elevation": aim[1] if up is None else up}
    rate = {"hand": "hand_traverse_rate", "elevation": "elevation_rate"}
    names = [str(n) for n in tiger.get_channel_names()]
    RESULT.clear()
    RESULT.update(done=False, aim=goal, draw=draw, cores=cores, solve=solve, card=card, shadow=shadow, fire=fire, sound=sound and heard != unreal.TigerHearing.OFF, impacts=[], each_second=[], frames=0, longest_frame_ms=0.0)
    todo = [(0.5, lambda: shots.next_shell()), (0.6, tiger.fire), (8.0, tiger.fire), (16.0, lambda: tiger.set_coax_trigger(True)),
            (18.0, lambda: tiger.set_coax_trigger(False))]
    if hull:
        tiger.set_editor_property("hull_gun_yaw", hull[0])
        tiger.set_editor_property("hull_gun_pitch", hull[1])
        todo[-1:] = [(16.5, lambda: tiger.set_hull_gun_trigger(True)), todo[-1], (18.5, lambda: tiger.set_hull_gun_trigger(False))]
    if not fire:
        todo.clear()
    state = {"t": 0.0, "seen": int(dict(zip(NAMES, shots.get_shot_state()))["impacts"]), "aimed": False, "waited": 0.0}
    second = {"at": 0, "frames": 0, "time": 0.0, "longest": 0.0}

    def point(dt: float) -> bool:
        """Turns the hand wheels; true when the gun points there, or after 20 s."""
        now = dict(zip(names, tiger.get_channels()))
        off = {k: goal[k] - (now[k] + (now["oil"] if k == "hand" else 0.0)) for k in goal}
        state["waited"] += dt
        there = all(abs(x) < 0.02 for x in off.values()) or state["waited"] > 20
        for k, x in off.items():
            tiger.set_editor_property(rate[k], 0.0 if there else max(-5.0, min(5.0, 4 * x)))
        if there:
            RESULT["points"] = {k: round(goal[k] - x, 2) for k, x in off.items()}
        return there

    def tick(dt: float) -> None:
        try:
            if not state["aimed"]:
                state["aimed"] = point(dt)
                if state["aimed"] and profile:
                    unreal.SystemLibrary.execute_console_command(world, "csvprofile start")
                return
            state["t"] += dt
            while todo and state["t"] >= todo[0][0]:
                todo.pop(0)[1]()
            now = dict(zip(NAMES, shots.get_shot_state()))
            RESULT["frames"] += 1
            RESULT["longest_frame_ms"] = max(RESULT["longest_frame_ms"], 1000 * dt)
            second["frames"] += 1
            second["time"] += dt
            second["longest"] = max(second["longest"], 1000 * dt)
            if int(state["t"]) > second["at"]:
                RESULT["each_second"].append({"to": int(state["t"]), "fps": round(second["frames"] / second["time"], 1), "longest_ms": round(second["longest"], 1),
                                              **{k: round(now[k], 2) for k in ("clouds", "clods_flying", "balls", "game_ms")}})
                second.update(at=int(state["t"]), frames=0, time=0.0, longest=0.0)
            if int(now["impacts"]) > state["seen"]:
                state["seen"] = int(now["impacts"])
                RESULT["impacts"].append({"at": round(state["t"], 2), **{k: round(v, 3) for k, v in now.items()}})
            if state["t"] < seconds:
                return
            if profile:
                unreal.SystemLibrary.execute_console_command(world, "csvprofile stop")
            RESULT.update(done=True, rounds={k: now[k] for k in ("coax_rounds", "hull_rounds")}, mean_fps=round(RESULT["frames"] / state["t"], 1), slowest_cloud_state_ms=now["slowest_ms"], cloud_step_ms=now["step_ms"],
                          cloud_steps=now["steps"], cloud_pictures_ms=now["pictures_ms"])
            shots.set_editor_property("draw_clouds", True)
            shots.set_editor_property("cloud_cores", 64)
            shots.set_editor_property("solve_clouds", True)
            shots.set_editor_property("clouds_on_card", True)
            shots.set_editor_property("cloud_shadows", True)
            tiger.set_editor_property("hearing", heard)
            unreal.log(f"[shots] {RESULT}")
        except Exception as error:                       # the game has ended
            RESULT.update(done=True, error=str(error))
        unreal.unregister_slate_post_tick_callback(handle)

    handle = unreal.register_slate_post_tick_callback(tick)
