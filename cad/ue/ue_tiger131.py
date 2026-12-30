"""Bring the whole Tiger 131 into Unreal: one level, one actor tree.

Run inside the Unreal Editor (Python), no play session running:

    import sys; sys.path.insert(0, r"D:\\TankSim\\cad\\ue")
    import ue_tiger131 as t
    t.build()            # level /Game/TankSim/Maps/Tiger131 from blender/export/tiger131.glb
    t._looks().check_looks()   # paint and materials (ue_tiger131_looks.py; build() puts them on)
    t.check()            # every part against assembly_vehicle.json and mesh_boxes.json
    t.check_pose()       # turret, gun and recoil against turret/poses.json, then back to 0
    t.mechanism()        # the actor that moves all gears together (build() does this too when rig.json exists)
    t.check_mechanism()  # every part in the states of rig_samples.json, all gears and steering positions
    t.course()           # ground pattern and test course of cad/build_course.py
    t.check_drive()      # drives in the editor: standing still, over the course, back to the start
    t.view("front")      # hides what the view leaves out and places the camera; see VIEWS
    t.shot("front")      # writes blender/export/ue_tiger131_front.png a few frames later
    t.view(None)         # everything visible again

build() can be run again after the CAD has changed: it replaces the vehicle in
the level and imports over the same assets.

The actors keep the tree of blender/assemble_tiger131.py. The root sits at the
origin of the vehicle frame: UE X = 100 X, UE Y = -100 Y, UE Z = 100 Z (m -> cm;
Unreal is left-handed). Pivots turn about their local Z axis; because of the
mirrored Y a right-hand angle of the CAD is a negative yaw here.
"""
from __future__ import annotations

import json
import math
import shutil
import time
from pathlib import Path

import unreal

ROOT = Path(__file__).resolve().parents[2]
CAD = ROOT / "cad" / "out"
GLB = ROOT / "blender" / "export" / "tiger131.glb"
SHOTS = ROOT / "blender" / "export"
LEVEL = "/Game/TankSim/Maps/Tiger131"
CONTENT = "/Game/TankSim/Tiger131"
TOP = "Tiger131"
MECHANISM = "Mechanism"
RIG = CAD / "vehicle" / "rig.json"                      # cad/build_rig.py
COURSE = CAD / "course" / "course.glb"                  # cad/build_course.py
COURSE_CONTENT = "/Game/TankSim/Course"
RIG_COPY = ROOT / "UE" / "TankSim" / "Content" / "TankSim" / "Rig" / "tiger131_rig.json"
SCENE = "Tiger131_scene"    # the glTF scene comes in as one more actor above the root node, with the same name

_SKIN = [f"hull_{n}" for n in ("roof", "engine_hatch", "rear_cover", "air_cap", "snorkel_cap", "intake_cap",
                               "ventilator")] + \
    [f"hull_{n}_{s}" for s in "LR" for n in ("crew_hatch", "inlet_grille", "outlet_grille", "radiator_cover",
                                            "filler_cap")]
_OPEN = [*_SKIN, "Hull_carried", "Turret"]
# name: (camera, target) in m in the vehicle frame, field of view, hidden actors (with all below them)
VIEWS = {
    "front": ((9.5, 8.0, 4.2), (-1.6, 0, 1.25), 48, []),
    "rear": ((-14.0, 7.5, 5.5), (-2.4, 0, 1.2), 46, []),
    "side": ((-1.0, 16.0, 1.9), (-1.0, 0, 1.45), 42, []),
    "open": ((-9.0, 6.5, 8.5), (-1.9, 0, 1.0), 48, _OPEN),
    "engine": ((-7.0, 2.6, 3.6), (-3.7, 0, 1.1), 52, _OPEN),
    "engine_alone": ((-6.0, 2.3, 2.4), (-3.75, 0, 1.1), 46,
                     ["Hull", "Turret", "Drivetrain", "RunningGear_L", "RunningGear_R"]),
    "drivetrain": ((3.4, 3.4, 2.9), (0.3, 0, 0.95), 48,
                   [*_OPEN, "hull_glacis", "hull_front_plate", "hull_upper_nose", "hull_upper_side_L",
                    "hull_lower_side_L", "Hull_fitting", "Hull_fender", "Drivetrain_cases", "RunningGear_L"]),
}


def _actors():
    return unreal.get_editor_subsystem(unreal.EditorActorSubsystem)


def _levels():
    return unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)


def _by_label() -> dict:
    """Actors of the vehicle by label; labels must be unique."""
    out = {}
    for a in _actors().get_all_level_actors():
        out.setdefault(a.get_actor_label(), []).append(a)
    return out


def _find(names) -> dict:
    have, found, wrong = _by_label(), {}, []
    for n in names:
        hit = have.get(n, [])
        if len(hit) == 1:
            found[n] = hit[0]
        else:
            wrong.append((n, len(hit)))
    if wrong:
        raise RuntimeError(f"{len(wrong)} actors missing or repeated: {wrong[:10]}")
    return found


def _below(actor) -> list:
    out = [actor]
    for a in actor.get_attached_actors():
        out += _below(a)
    return out


def _data() -> dict:
    return json.loads((CAD / "vehicle" / "assembly_vehicle.json").read_text(encoding="utf-8"))


# ---- build ----------------------------------------------------------------

def _ground_material(name: str, dark, light, kinds: bool = False):
    """Squares of 5 m in two shades close to each other, so that one sees the vehicle move.
    kinds: with the vertex colours of TigerSoil.cpp (red soft soil, green pressed, blue road)."""
    path = f"{COURSE_CONTENT}/{name}"
    if unreal.EditorAssetLibrary.does_asset_exist(path):
        return unreal.load_asset(path)
    mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(name, COURSE_CONTENT, unreal.Material,
                                                                  unreal.MaterialFactoryNew())
    lib = unreal.MaterialEditingLibrary

    def node(kind, x, y, **inputs):
        e = lib.create_material_expression(mat, kind, x, y)
        for pin, source in inputs.items():
            if not lib.connect_material_expressions(source, "", e, "" if pin == "one" else pin):
                raise RuntimeError(f"{name}: cannot connect {pin} of {kind.__name__}")
        return e

    size = node(unreal.MaterialExpressionConstant, -1300, 150)
    size.set_editor_property("r", 1000.0)
    square = node(unreal.MaterialExpressionFrac, -1000, 0, one=node(
        unreal.MaterialExpressionDivide, -1150, 0, A=node(unreal.MaterialExpressionWorldPosition, -1300, 0), B=size))
    halves = []
    for k, axis in enumerate("rg"):
        mask = node(unreal.MaterialExpressionComponentMask, -850, 150 * k, one=square)
        for c in "rgba":
            mask.set_editor_property(c, c == axis)
        half = node(unreal.MaterialExpressionConstant, -850, 80 + 150 * k)
        half.set_editor_property("r", 0.5)
        halves.append(node(unreal.MaterialExpressionStep, -700, 150 * k, X=mask, Y=half))
    odd = node(unreal.MaterialExpressionAbs, -400, 0, one=node(unreal.MaterialExpressionSubtract, -550, 0, A=halves[0], B=halves[1]))
    colors = []
    for k, rgb in enumerate((dark, light)):
        colors.append(node(unreal.MaterialExpressionConstant3Vector, -400, 150 + 150 * k))
        colors[-1].set_editor_property("constant", unreal.LinearColor(*rgb, 1))
    base = node(unreal.MaterialExpressionLinearInterpolate, -200, 0, A=colors[0], B=colors[1], Alpha=odd)
    if kinds:
        vertex = node(unreal.MaterialExpressionVertexColor, -400, 500)
        # share of the colour that is left: soft soil is dark and moist, pressed soil darker, the road grey
        for k, (channel, rgb) in enumerate((("r", (0.50, 0.42, 0.34)), ("b", (1.25, 1.35, 1.5)), ("g", (0.62, 0.60, 0.57)))):
            mask = node(unreal.MaterialExpressionComponentMask, -200, 500 + 150 * k, one=vertex)
            for c in "rgba":
                mask.set_editor_property(c, c == channel)
            one, left = (node(unreal.MaterialExpressionConstant3Vector, -200, y + 150 * k) for y in (550, 600))
            one.set_editor_property("constant", unreal.LinearColor(1, 1, 1, 1))
            left.set_editor_property("constant", unreal.LinearColor(*rgb, 1))
            share = node(unreal.MaterialExpressionLinearInterpolate, 0, 500 + 150 * k, A=one, B=left, Alpha=mask)
            base = node(unreal.MaterialExpressionMultiply, 150 + 150 * k, 0, A=base, B=share)
    lib.connect_material_property(base, "", unreal.MaterialProperty.MP_BASE_COLOR)
    rough = node(unreal.MaterialExpressionConstant, -200, 300)
    rough.set_editor_property("r", 0.95)
    lib.connect_material_property(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    lib.recompile_material(mat)
    unreal.EditorAssetLibrary.save_asset(path)
    return mat


def _floor_material():
    """Of the brightness of dry ground, so that the exposure suits the vehicle."""
    return _ground_material("M_Ground", (0.135, 0.125, 0.11), (0.175, 0.165, 0.15))


def _soil() -> None:
    """Which ground gives way (TigerSoil.h): the floor is a dry field; a road to the left, soft soil to the right."""
    floor = _find(["Floor"])["Floor"]
    floor.set_editor_property("tags", [unreal.Name("SoilFirm")])
    areas = json.loads((COURSE.parent / "course.json").read_text(encoding="utf-8"))["areas"]
    for name, a in areas.items():
        have = _by_label().get(name, [])
        actor = have[0] if have else _actors().spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(0, 0, 0))
        actor.set_actor_label(name)
        (x0, x1), (y0, y1) = a["x"], a["y"]
        actor.static_mesh_component.set_static_mesh(unreal.load_asset("/Engine/BasicShapes/Cube"))     # 1 m, never drawn
        actor.static_mesh_component.set_collision_profile_name("NoCollision")
        actor.static_mesh_component.set_editor_property("visible", False)
        actor.set_actor_location_and_rotation(unreal.Vector(50 * (x0 + x1), -50 * (y0 + y1), -100), unreal.Rotator(0, 0, 0), False, False)
        actor.set_actor_scale3d(unreal.Vector(x1 - x0, y1 - y0, 0.1))
        actor.set_editor_property("tags", [unreal.Name(a["tag"])])
    _find([MECHANISM])[MECHANISM].set_editor_property("soil_material",
                                                      _ground_material("M_Soil", (0.135, 0.125, 0.11), (0.175, 0.165, 0.15), True))


def _surroundings() -> None:
    """Light, sky and a plain floor. The scenery comes later."""
    s = _actors()
    sun = s.spawn_actor_from_class(unreal.DirectionalLight, unreal.Vector(0, 0, 800), unreal.Rotator(0, -42, 145))
    sun.set_actor_label("Sun")                                  # from the left front, the side the views look at
    c = sun.light_component
    c.set_mobility(unreal.ComponentMobility.MOVABLE)
    c.set_editor_property("intensity", 8.0)
    c.set_editor_property("atmosphere_sun_light", True)
    s.spawn_actor_from_class(unreal.SkyAtmosphere, unreal.Vector(0, 0, 0)).set_actor_label("SkyAtmosphere")
    sky = s.spawn_actor_from_class(unreal.SkyLight, unreal.Vector(0, 0, 500))
    sky.set_actor_label("SkyLight")
    sky.light_component.set_mobility(unreal.ComponentMobility.MOVABLE)
    sky.light_component.set_editor_property("real_time_capture", True)
    floor = s.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(0, 0, -50))
    floor.set_actor_label("Floor")
    floor.static_mesh_component.set_static_mesh(unreal.load_asset("/Engine/BasicShapes/Cube"))
    floor.static_mesh_component.set_material(0, _floor_material())
    floor.static_mesh_component.set_editor_property("cast_shadow", False)       # streaks of shadow far away
    floor.set_actor_scale3d(unreal.Vector(5000, 5000, 1))        # to the horizon: below it the sky is black
    ppv = s.spawn_actor_from_class(unreal.PostProcessVolume, unreal.Vector(0, 0, 0))
    ppv.set_actor_label("Exposure")
    ppv.set_editor_property("unbound", True)
    look = ppv.get_editor_property("settings")
    look.set_editor_property("override_auto_exposure_bias", True)
    look.set_editor_property("auto_exposure_bias", 0.4)         # the default of 1 burns out the paint and the alloy
    ppv.set_editor_property("settings", look)
    start = s.spawn_actor_from_class(unreal.PlayerStart, unreal.Vector(900, -700, 100), unreal.Rotator(0, 0, 142))
    start.set_actor_label("PlayerStart")


def _looks():
    """The module beside this one, read again so that a changed file counts."""
    import importlib
    import ue_tiger131_looks
    return importlib.reload(ue_tiger131_looks)


def build(nanite: bool = True) -> dict:
    if not GLB.exists():
        raise RuntimeError(f"{GLB} is missing: run blender/assemble_tiger131.py")
    if unreal.EditorAssetLibrary.does_asset_exist(LEVEL):
        if not _levels().load_level(LEVEL):
            raise RuntimeError(f"cannot open {LEVEL}")
        old = [a for n in (SCENE, TOP) for a in _by_label().get(n, []) if a.get_attach_parent_actor() is None]
        for top in old:
            for a in reversed(_below(top)):
                _actors().destroy_actor(a)
    else:
        if not _levels().new_level(LEVEL):
            raise RuntimeError(f"cannot make {LEVEL}")
        _surroundings()

    before = set(_actors().get_all_level_actors())
    params = unreal.ImportAssetParameters()
    params.set_editor_property("is_automated", True)
    params.set_editor_property("replace_existing", True)
    manager = unreal.InterchangeManager.get_interchange_manager_scripted()
    source = unreal.InterchangeManager.create_source_data(str(GLB))
    if not manager.import_scene(CONTENT, source, params):
        raise RuntimeError("the scene import failed, see the output log")

    new = [a for a in _actors().get_all_level_actors() if a not in before]
    for a in new:
        if a.get_actor_label() == TOP and a.get_attach_parent_actor() is None:
            a.set_actor_label(SCENE)
    meshes = {}
    for a in new:
        root = a.root_component
        if root:
            root.set_mobility(unreal.ComponentMobility.MOVABLE)
        if isinstance(a, unreal.StaticMeshActor):
            comp = a.static_mesh_component
            comp.set_collision_profile_name("NoCollision")      # physics gets its own shapes later
            mesh = comp.static_mesh
            if mesh:
                meshes[mesh.get_path_name()] = mesh
    if nanite:
        editor = unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem)
        for mesh in meshes.values():
            settings = editor.get_nanite_settings(mesh)
            # Nanite draws no translucent material: the glass of the visor goes without
            want = not any("glass" in str(s.get_editor_property("material_slot_name")) for s in mesh.get_editor_property("static_materials"))
            if settings.enabled != want:
                settings.enabled = want
                editor.set_nanite_settings(mesh, settings, True)
    # the glb brings plain materials: put the paint back before saving
    out = {"actors": len(new), "meshes": len(meshes)} | _looks().looks(save=False)
    unreal.EditorAssetLibrary.save_directory(CONTENT)
    _levels().save_current_level()
    if RIG.exists():
        out |= mechanism()
    if COURSE.exists():
        out |= course()
    unreal.log(f"[tiger131] {out}")
    return out


# ---- checks ---------------------------------------------------------------

def _frame(m) -> tuple:
    """CAD matrix (mm) -> columns of the UE rotation with scale, and location in cm."""
    f = (1.0, -1.0, 1.0)
    cols = [[m[r][c] * f[r] * f[c] for r in range(3)] for c in range(3)]
    return cols, [m[r][3] * f[r] / 10.0 for r in range(3)]


def _error(actor, m) -> tuple[float, float]:
    """Distance of the origin (cm) and largest difference of the axes (1 = 100 %)."""
    cols, t = _frame(m)
    w = actor.get_actor_transform()
    o = w.transform_location(unreal.Vector(0, 0, 0))
    e_axis = 0.0
    for c in range(3):
        p = w.transform_location(unreal.Vector(*[100.0 if k == c else 0.0 for k in range(3)]))
        d = ((p.x - o.x) / 100, (p.y - o.y) / 100, (p.z - o.z) / 100)
        e_axis = max(e_axis, *(abs(d[r] - cols[c][r]) for r in range(3)))
    return math.dist((o.x, o.y, o.z), t), e_axis


def check() -> dict:
    """Position, axes and mesh of every instance and pivot."""
    data = _data()
    boxes = json.loads((CAD / "vehicle" / "mesh_boxes.json").read_text(encoding="utf-8"))
    found = _find([i["name"] for i in data["instances"]] + list(data["nodes"]))
    worst = {"location_cm": (0.0, ""), "axes": (0.0, ""), "mesh_size_cm": (0.0, "")}

    def note(key, value, name):
        if value > worst[key][0]:
            worst[key] = (round(value, 5), name)

    for name, node in data["nodes"].items():
        t, r = _error(found[name], node["matrix"])
        note("location_cm", t, name)
        note("axes", r, name)
    wrong_parent, no_material, tris = [], [], 0
    for i in data["instances"]:
        a = found[i["name"]]
        t, r = _error(a, i["matrix"])
        note("location_cm", t, i["name"])
        note("axes", r, i["name"])
        parent = a.get_attach_parent_actor()
        if parent is None or parent.get_actor_label() != i["node"]:
            wrong_parent.append(i["name"])
        mesh = a.static_mesh_component.static_mesh
        lo, hi = boxes[i["mesh"]]
        b = mesh.get_bounding_box()
        want = (lo[0], -hi[1], lo[2], hi[0], -lo[1], hi[2])
        have = (b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z)
        note("mesh_size_cm", max(abs(h - 100 * w) for h, w in zip(have, want)), i["name"])
        if not a.static_mesh_component.get_material(0):
            no_material.append(i["name"])
        tris += mesh.get_num_triangles(0)
    out = {"instances": len(data["instances"]), "nodes": len(data["nodes"]), "worst": worst,
           "wrong_parent": wrong_parent[:10], "no_material": no_material[:10], "triangles_lod0": tris}
    ok = worst["location_cm"][0] < 0.01 and worst["axes"][0] < 1e-3 and worst["mesh_size_cm"][0] < 0.05 \
        and not wrong_parent and not no_material
    out["ok"] = ok
    (unreal.log if ok else unreal.log_error)(f"[tiger131] check {out}")
    return out


def check_pose() -> dict:
    """Turn the turret, raise the gun and let it recoil as in the CAD; all rigid parts must follow."""
    poses = json.loads((CAD / "turret" / "poses.json").read_text(encoding="utf-8"))
    pivots = _find(["Turret", "Gun_elevating", "Gun_recoiling"])
    home = {k: a.root_component.get_relative_transform() for k, a in pivots.items()}
    # everything on the gun, and turret parts that no gear or link moves
    parts = [i["name"] for i in _data()["instances"] if i["node"] in ("Gun_elevating", "Gun_recoiling")]
    parts += ["turret_turret_wall", "turret_roof", "turret_cupola", "turret_turret_floor", "turret_front_plate"]
    actors = _find(parts)
    out = {}

    def local(name, rotation, shift):
        delta = unreal.Transform(location=unreal.Vector(0, 0, shift), rotation=rotation)
        pivots[name].root_component.set_relative_transform(delta.multiply(home[name]), False, False)

    try:
        for key, pose in poses.items():
            local("Turret", unreal.Rotator(0, 0, -pose["traverse_deg"]), 0)          # roll, pitch, yaw
            local("Gun_elevating", unreal.Rotator(0, 0, -pose["elevation_deg"]), 0)
            local("Gun_recoiling", unreal.Rotator(0, 0, 0), pose["recoil_mm"] / 10)
            err = {n: _error(a, pose["matrices"][n[len("turret_"):]]) for n, a in actors.items()
                   if n[len("turret_"):] in pose["matrices"]}
            t = max(err, key=lambda n: err[n][0])
            out[key] = {"parts": len(err), "location_cm": round(err[t][0], 5), "worst": t,
                        "axes": round(max(e[1] for e in err.values()), 6)}
    finally:
        for k, a in pivots.items():
            a.root_component.set_relative_transform(home[k], False, False)
    unreal.log(f"[tiger131] poses {out}")
    return out


# ---- mechanism ------------------------------------------------------------

def mechanism() -> dict:
    """Place the actor of TigerMechanism.h and give it the part actors."""
    RIG_COPY.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(RIG, RIG_COPY)
    have = _by_label().get(MECHANISM, [])
    actor = have[0] if have else _actors().spawn_actor_from_class(unreal.TigerMechanism, unreal.Vector(0, 0, 0))
    actor.set_actor_label(MECHANISM)
    names = [str(n) for n in actor.get_part_names()]
    if not names:
        raise RuntimeError(f"cannot read {RIG_COPY}")
    found = _find(names)
    if not actor.bind(names, [found[n] for n in names]):
        raise RuntimeError("the mechanism could not take all parts, see the output log")
    actor.reset_pose()
    _levels().save_current_level()
    out = {"mechanism_parts": len(names)}
    unreal.log(f"[tiger131] {out}")
    return out


def course() -> dict:
    """The obstacles of build_course.py and the ground pattern, in the level of the vehicle."""
    if not COURSE.exists():
        raise RuntimeError(f"{COURSE} is missing: run cad/build_course.py")
    params = unreal.ImportAssetParameters()
    params.set_editor_property("is_automated", True)
    params.set_editor_property("replace_existing", True)
    manager = unreal.InterchangeManager.get_interchange_manager_scripted()
    if not manager.import_asset(COURSE_CONTENT, unreal.InterchangeManager.create_source_data(str(COURSE)), params):
        raise RuntimeError("the import of the course failed, see the output log")
    paths = [p for p in unreal.EditorAssetLibrary.list_assets(COURSE_CONTENT)
             if isinstance(unreal.load_asset(p), unreal.StaticMesh)]
    if len(paths) != 1:
        raise RuntimeError(f"one mesh expected: {paths}")
    mesh = unreal.load_asset(paths[0])
    mesh.set_material(0, _ground_material("M_Course", (0.20, 0.165, 0.115), (0.25, 0.21, 0.15)))
    # with Nanite the collision is the reduced fallback mesh, up to 13 cm below the ground that one sees
    editor = unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem)
    nanite = editor.get_nanite_settings(mesh)
    if nanite.enabled:
        nanite.enabled = False
        editor.set_nanite_settings(mesh, nanite, True)
    mesh.get_editor_property("body_setup").set_editor_property("collision_trace_flag",
                                                               unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
    unreal.EditorAssetLibrary.save_directory(COURSE_CONTENT)
    have = _by_label().get("TestCourse", [])
    actor = have[0] if have else _actors().spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(0, 0, 0))
    actor.set_actor_label("TestCourse")
    actor.static_mesh_component.set_static_mesh(mesh)
    actor.static_mesh_component.set_collision_profile_name("BlockAll")
    _find(["Floor"])["Floor"].static_mesh_component.set_material(0, _floor_material())
    _soil()
    _levels().save_current_level()

    want = json.loads((COURSE.parent / "course.json").read_text(encoding="utf-8"))["box"]
    box = mesh.get_bounding_box()
    have = (box.min.x, -box.max.y, box.min.z, box.max.x, -box.min.y, box.max.z)
    error = max(abs(h - 100 * w) for h, w in zip(have, want[0] + want[1]))
    out = {"course_size_error_cm": round(error, 4), "ok": error < 0.05}
    (unreal.log if out["ok"] else unreal.log_error)(f"[tiger131] {out}")
    return out


def check_mechanism() -> dict:
    """Every part against the matrices of build_rig.py; then the running of the gears by itself."""
    rig = json.loads(RIG.read_text(encoding="utf-8"))
    actor = _find([MECHANISM])[MECHANISM]
    names = [str(n) for n in actor.get_channel_names()]
    parts = _find([i["name"] for i in _data()["instances"]])
    keep = {k: actor.get_editor_property(k) for k in ("engine_rpm", "gear", "steer", "time_scale", "fan_stage",
                                                      "traverse_rate", "hand_traverse_rate", "elevation_rate")}
    out, ok = {"poses": []}, names == rig["channels"]
    links = sum(len(t["links"]) for t in rig["tracks"].values())
    place = {n: k for k, n in enumerate(rig["motion_channels"])}
    try:
        for s in json.loads((RIG.parent / "rig_samples.json").read_text(encoding="utf-8")):
            actor.set_channels(s["channels"])
            err = {n: _error(parts[n], [m[0:4], m[4:8], m[8:12]]) for n, m in s["matrices"].items()}
            t, r = max(err, key=lambda n: err[n][0]), max(err, key=lambda n: err[n][1])
            out["poses"].append({"parts": len(err), "location_cm": round(err[t][0], 5), "part": t,
                                 "axes": round(err[r][1], 6), "axes_part": r})
            # without the links where the arms stand off the CAD position
            ok &= len(err) in (len(parts), len(parts) - links) and err[t][0] < 0.005 and err[r][1] < 1e-3

        actor.reset_pose()
        for k in ("traverse_rate", "hand_traverse_rate", "elevation_rate"):
            actor.set_editor_property(k, 0.0)
        actor.set_editor_property("time_scale", 1.0)
        actor.set_editor_property("engine_rpm", 1700.0)
        steers = [unreal.TigerSteer.STRAIGHT, unreal.TigerSteer.LEFT_LARGE, unreal.TigerSteer.LEFT_SMALL,
                  unreal.TigerSteer.RIGHT_LARGE, unreal.TigerSteer.RIGHT_SMALL]
        ix = {n: k for k, n in enumerate(names)}
        rate_error, claw_error, speeds = 0.0, 0.0, {}
        for g, gear in enumerate(rig["gears"]):
            for s, steer in enumerate(steers):
                actor.set_editor_property("gear", gear)
                actor.set_editor_property("steer", steer)
                for _ in range(100):                             # through the shift, in uneven frames
                    actor.advance(0.0171)
                a = actor.get_channels()
                actor.advance(0.5)
                b = actor.get_channels()
                crank = b[ix["crank"]] - a[ix["crank"]]
                case = g * len(steers) + s
                row, by = rig["motion"][case], (1.0, *rig["sides"][case])
                want = {n: sum(row[3 * place[n] + j] * by[j] for j in range(3)) if n in place else 0.0 for n in ix}
                rate_error = max([rate_error] + [abs((b[k] - a[k]) / crank - want[n]) for n, k in ix.items()
                                                 if n not in ("crank", "fan", "shaft") and not n.startswith("needle_")])   # needles come after their value
                for c in rig["claws"][g]:
                    off = (b[ix[c["a"]]] - b[ix[c["b"]]] - c["at"]) / rig["claw_pitch"]
                    claw_error = max(claw_error, abs(off - round(off)) * rig["claw_pitch"])
                if s == 0:
                    speeds[gear] = round(actor.get_speed_kmh(), 2)
        out |= {"rate_error": rate_error, "claw_error_deg": claw_error, "kmh_at_1700_rpm": speeds}
        ok &= rate_error < 1e-8 and claw_error < 1e-4
    finally:
        for k, v in keep.items():
            actor.set_editor_property(k, v)
        actor.reset_pose()
    out["ok"] = ok
    (unreal.log if ok else unreal.log_error)(f"[tiger131] mechanism {out}")
    return out


def check_drive(seconds: float = 60.0) -> dict:
    """Drive in the editor without playing: rest, first gear on the flat, on over the course, then home."""
    actor = _find([MECHANISM])[MECHANISM]
    data = _data()
    parts = _find([i["name"] for i in data["instances"]])
    keep = {k: actor.get_editor_property(k) for k in ("gear", "steer", "time_scale", "throttle", "brake", "auto_shift", "fan_stage", "soil", "turret_lever",
                                                      "traverse_rate", "hand_traverse_rate", "elevation_rate")}
    step, out = 1 / 60, {}
    # what the engine turns while the vehicle stands: by its joints, or below a node that it turns
    rig = json.loads(RIG.read_text(encoding="utf-8"))
    neutral = rig["motion"][rig["gears"].index(0) * len(rig["steers"])]
    turning = {"crank", "fan", "shaft"} | {n for n in rig["channels"] if n.startswith("needle_")} | {n for k, n in enumerate(rig["motion_channels"]) if neutral[3 * k]}

    def runs(name, node):
        joints = rig["movers"].get(name, {"joints": []})["joints"]
        return any(turning & set(j["terms"]) for j in joints) or (node and runs(node, data["nodes"][node]["parent"]))
    still = {i["name"] for i in data["instances"] if not runs(i["name"], i["node"])}

    def worst(names):
        err = {i["name"]: _error(parts[i["name"]], i["matrix"]) for i in data["instances"] if i["name"] in names}
        n = max(err, key=lambda k: err[k][0])
        return round(err[n][0], 4), n

    def run(time):
        rows = []
        for _ in range(round(time / step)):
            actor.advance(step)
            rows.append(list(actor.get_drive_state()))
        return rows

    try:
        for k in ("traverse_rate", "hand_traverse_rate", "elevation_rate", "throttle", "brake"):
            actor.set_editor_property(k, 0.0)
        actor.set_editor_property("time_scale", 1.0)
        actor.set_editor_property("fan_stage", 1)
        actor.set_editor_property("steer", unreal.TigerSteer.STRAIGHT)
        actor.set_editor_property("gear", 0)
        actor.set_editor_property("auto_shift", False)
        actor.set_editor_property("soil", False)
        if not actor.begin_drive():
            raise RuntimeError("the vehicle cannot drive, see the output log")
        run(2.0)
        out["standing_parts"] = len(still)
        out["standing_cm"] = worst(still)
        actor.set_editor_property("gear", 1)
        actor.set_editor_property("throttle", 0.6)
        out["x_after_8_s"] = round(run(8.0)[-1][0], 4)          # sim/drive_check gives the same on flat ground
        actor.set_editor_property("auto_shift", True)
        start = time.perf_counter()
        rows = run(seconds)
        out["ms_per_frame"] = round(1000 * (time.perf_counter() - start) / len(rows), 3)
        out["course"] = {"x": round(rows[-1][0], 2), "y": round(rows[-1][1], 3), "highest": round(max(r[2] for r in rows), 3),
                         "pitch_deg": [round(math.degrees(f(r[3] for r in rows)), 1) for f in (min, max)],
                         "roll_deg": [round(math.degrees(f(r[4] for r in rows)), 1) for f in (min, max)],
                         "fastest_kmh": round(3.6 * max(r[6] for r in rows), 1)}

        # the same start on the field, where the tracks sink in; then the turret by its oil gear and the lever to the bilge pump
        actor.reset_pose()
        actor.set_editor_property("soil", True)
        actor.set_editor_property("auto_shift", False)
        actor.set_editor_property("gear", 0)
        actor.begin_drive()
        run(2.0)
        actor.set_editor_property("gear", 1)
        actor.set_editor_property("throttle", 0.6)
        rows = run(8.0)
        out["field"] = {"x_after_8_s": round(rows[-1][0], 4), "sunk_mm": round(1000 * rows[-1][9], 1),      # as sim/drive_check on soil:1:flat
                        "ruts_kN": round(rows[-1][10] / 1000, 2), "tiles": int(rows[-1][11])}
        actor.set_editor_property("throttle", 0.0)
        actor.set_editor_property("brake", 1.0)
        actor.set_editor_property("gear", 0)
        run(4.0)
        names = [str(n) for n in actor.get_channel_names()]
        ix = {n: names.index(n) for n in ("oil", "selector", "shaft", "bilge")}

        def rate(channel, time):
            a = actor.get_channels()[ix[channel]]
            run(time)
            return (actor.get_channels()[ix[channel]] - a) / time
        actor.set_editor_property("traverse_rate", 6.0)
        run(3.0)
        out["turret"] = {"deg_per_s_idling": round(rate("oil", 2.0), 3)}                                    # 2.5 in sim/drive_check
        actor.set_editor_property("turret_lever", 1)
        run(8.0)
        out["turret"]["deg_per_s_lever_off"] = round(rate("oil", 1.0), 4)
        actor.set_editor_property("traverse_rate", 0.0)
        actor.set_editor_property("turret_lever", 2)
        run(8.0)
        out["turret"] |= {"lever": actor.get_channels()[ix["selector"]], "pump_over_shaft": round(rate("bilge", 1.0) / rate("shaft", 1.0), 3)}
    finally:
        for k, v in keep.items():
            actor.set_editor_property(k, v)
        actor.reset_pose()
    out["home_cm"] = worst(set(parts))
    # right after loading the level the ground is not yet there for the traces: the vehicle then misses the hill (4 m)
    out["felt_the_course"] = out["course"]["highest"] > 3.5
    ok = out["standing_cm"][0] < 0.1 and out["home_cm"][0] < 0.01 and out["felt_the_course"]
    t = out["turret"]
    ok = ok and 20 < out["field"]["sunk_mm"] < 60 and 2 < t["deg_per_s_idling"] < 3 and abs(t["deg_per_s_lever_off"]) < 0.05
    ok = ok and t["lever"] == 2 and abs(t["pump_over_shaft"] - 1) < 0.05
    out["ok"] = ok
    (unreal.log if ok else unreal.log_error)(f"[tiger131] drive {out}")
    return out


# ---- pictures ---------------------------------------------------------------

def view(name: str | None) -> None:
    top = _find([TOP])[TOP]
    for a in _below(top):
        a.set_is_temporarily_hidden_in_editor(False)
    if name is None:
        return
    eye, target, fov, hidden = VIEWS[name]
    for a in _find(hidden).values():
        for b in _below(a):
            b.set_is_temporarily_hidden_in_editor(True)
    to_ue = lambda p: unreal.Vector(100 * p[0], -100 * p[1], 100 * p[2])  # noqa: E731
    look = unreal.MathLibrary.find_look_at_rotation(to_ue(eye), to_ue(target))
    cam = _by_label().get("ViewCamera")
    cam = cam[0] if cam else _actors().spawn_actor_from_class(unreal.CameraActor, to_ue(eye))
    cam.set_actor_label("ViewCamera")
    cam.set_actor_location_and_rotation(to_ue(eye), look, False, False)
    cam.camera_component.set_editor_property("field_of_view", float(fov))
    unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).set_level_viewport_camera_info(to_ue(eye), look)


def shot(name: str, width: int = 2560, height: int = 1440) -> str:
    path = SHOTS / f"ue_tiger131_{name}.png"
    unreal.AutomationLibrary.take_high_res_screenshot(width, height, str(path), _find(["ViewCamera"])["ViewCamera"])
    return str(path)
