"""Paint, materials and weathering of the vehicle: which part gets which look, and
the layout of the texture maps of the outside (the atlas).

Values and sources are in params/looks.yaml. `resolved()` turns them into plain
numbers for build_vehicle.py, which writes them to out/vehicle/looks.json; Blender
and Unreal read only that file.

The atlas holds flat pictures (charts) of the vehicle, taken along the axes:
the hull, the turret with the gun and its stowage bin from the left, right, top, front, rear (and
the hull from below), and the parts of the running gear from their two sides.
A face belongs to the chart that it faces most, so the texture coordinates follow
from the position of the part alone and stay right when the CAD changes a little.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml

PARAMS = Path(__file__).resolve().parent.parent / "params" / "looks.yaml"
ATLAS_PX = 4096
MM_PER_PX = 3.2

# name: (family, direction it is seen from, axis to the right, axis up, corner lower left (mm along the two axes),
#        size (mm), place of the upper left corner in the atlas (mm), enlargement)
_X, _Y, _Z = np.eye(3)
CHARTS = {
    "hull_top":     ("hull", _Z, _X, _Y, (-5070, -1870), (6330, 3740), (0, 0), 1),
    "hull_front":   ("hull", _X, _Y, _Z, (-1870, 460), (3740, 1520), (6400, 0), 1),
    "hull_rear":    ("hull", -_X, -_Y, _Z, (-1870, 460), (3740, 1520), (6400, 1580), 1),
    "hull_left":    ("hull", _Y, -_X, _Z, (-1250, 460), (6330, 1520), (0, 3800), 1),
    "hull_right":   ("hull", -_Y, _X, _Z, (-5070, 460), (6330, 1520), (0, 5380), 1),
    "hull_bottom":  ("hull", -_Z, _X, -_Y, (-5070, -1870), (6330, 3740), (10200, 0), 0.4),
    "turret_top":   ("turret", _Z, _X, _Y, (-3110, -1180), (6500, 2360), (6400, 3160), 1),
    "turret_front": ("turret", _X, _Y, _Z, (-1180, 1790), (2360, 1120), (6400, 5580), 1),
    "turret_rear":  ("turret", -_X, -_Y, _Z, (-1180, 1790), (2360, 1120), (8820, 5580), 1),
    "turret_left":  ("turret", _Y, -_X, _Z, (-3390, 1790), (6500, 1120), (0, 6960), 1),
    "turret_right": ("turret", -_Y, _X, _Z, (-3110, 1790), (6500, 1120), (6560, 6960), 1),
    "bin_top":      ("bin", _Z, _X, _Y, (-3520, -770), (900, 1540), (8700, 9850), 1),
    "bin_rear":     ("bin", -_X, -_Y, _Z, (-770, 1930), (1540, 760), (9640, 9850), 1),
    "bin_left":     ("bin", _Y, -_X, _Z, (2860, 1930), (680, 760), (11220, 9850), 1),
    "bin_right":    ("bin", -_Y, _X, _Z, (-3520, 1930), (680, 760), (11940, 9850), 1),
    "wheel_out":    ("wheel", _Z, _X, _Y, (-405, -405), (810, 810), (0, 8140), 2.6),
    "wheel_in":     ("wheel", -_Z, _X, -_Y, (-405, -405), (810, 810), (2160, 8140), 2.6),
    "sprocket_out": ("sprocket", _Z, _X, _Y, (-460, -460), (920, 920), (4320, 8140), 2.3),
    "sprocket_in":  ("sprocket", -_Z, _X, -_Y, (-460, -460), (920, 920), (6490, 8140), 2.3),
    "idler_out":    ("idler", _Z, _X, _Y, (-355, -355), (710, 710), (8660, 8140), 2.3),
    "idler_in":     ("idler", -_Z, _X, -_Y, (-355, -355), (710, 710), (10350, 8140), 2.3),
    "link_inside":  ("link", _Z, _Y, -_X, (-367, -100), (734, 200), (0, 10320), 4),
    "link_ground":  ("link", -_Z, _Y, _X, (-367, -100), (734, 200), (0, 11180), 4),
    "link_front":   ("link", _X, _Y, _Z, (-367, -102), (734, 202), (3000, 10320), 4),
    "link_rear":    ("link", -_X, -_Y, _Z, (-367, -102), (734, 202), (3000, 11180), 4),
    "arm_632_out":  ("arm_632", _Y, -_X, _Z, (-450, -70), (520, 140), (6000, 10320), 2.3),
    "arm_632_side": ("arm_632", _Z, _X, _Y, (-70, -10), (520, 850), (6000, 10700), 1),
    "arm_749_out":  ("arm_749", _Y, -_X, _Z, (-450, -70), (520, 140), (7300, 10320), 2.3),
    "arm_749_side": ("arm_749", _Z, _X, _Y, (-70, -10), (520, 850), (6600, 10700), 1),
}
IN_PLACE = ("hull", "turret", "bin")          # families whose charts lie in the vehicle, not in the part
TURRET_FAMILY = {"turret_wall", "front_plate", "crossbeam", "roof", "cupola", "cupola_hatch", "loader_hatch",
                 "escape_hatch", "pistol_plug", "vision_plug_left", "vision_plug_right", "mantlet", "sleeve_tube", "cheek_left", "cheek_right",
                 "trunnion_left", "trunnion_right", "gun_tube", "gun_jacket", "muzzle_brake"}

# ---- which part gets which look ---------------------------------------------
# "zone": the inside colour of the place where a face is, see INSIDE; "camo+zone": paint on the faces that one
# sees from outside, zone on the others (split in blender/assemble_tiger131.py)
HULL_GROUP = {"armour": "camo+zone", "fitting": "camo+zone", "deck": "camo+zone", "fender": "camo",
              "inner": "zone", "floor": "floor", "cooling": "primer", "fuel": "primer", "exhaust": "exhaust"}
HULL_PART = {"radiator_L": "radiator", "radiator_R": "radiator", "fan": "alloy", "fan_duct_L": "alloy",
             "fan_duct_R": "alloy", "exhaust_shield_L": "camo", "exhaust_shield_R": "camo",
             "exhaust_guard_L": "camo", "exhaust_guard_R": "camo"}
TURRET_PART = {p: "camo+zone" for p in TURRET_FAMILY} | {"gun_tube": "camo", "gun_jacket": "camo", "muzzle_brake": "camo"} | {
    p: "ivory" for p in ("bock", "elevation_housing", "traverse_housing", "hydraulic_housing", "cross_tube", "cradle",
                         "floor_leg_left", "floor_leg_rear", "floor_leg_front", "gunner_bracket", "breech_ring",
                         "recoil_cylinder", "balance_arm", "balance_bracket", "balance_link", "balance_roof_arm",
                         "support_ring", "elevation_sector")} | {
    p: "enamel_black" for p in ("gunner_wheel", "commander_wheel", "elevation_handwheel", "vision_block", "vision_clamp", "vision_frame", "vision_cover")} | {"turret_floor": "floor"}
GEAR_PART = {"sprocket": "wheel_paint", "idler": "wheel_paint", "road_wheel": "wheel_paint", "road_wheel_tyre": "tyre",
             "swing_arm": "wheel_paint", "torsion_bar": "primer", "torsion_bar_end": "primer", "track_link": "track"}
DRIVE_MATERIAL = {"steel": "machined", "cast": "gearbox", "bronze": "bronze", "lining": "lining"}
ENGINE_MATERIAL = {"steel": "machined", "iron": "engine_black", "alu": "alloy", "copper": "bronze", "bronze": "bronze",
                   "rubber": "rubber", "mesh": "machined"}
ENGINE_PART = {"air_filter": "engine_black", "oil_tank": "primer", "oil_filler": "primer", "liner": "cast_iron",
               "guide_intake": "cast_iron", "guide_exhaust": "cast_iron"} | {
    f"exhaust_{k}_{s}": "exhaust" for k in ("shroud", "elbow", "link", "outlet", "closed") for s in "LR"}
# The big stowage bin has its place in the camouflage, the small fittings have one colour.
FITTING_PART = {"bin_body": "camo", "bin_lid_L": "camo", "bin_lid_R": "camo", "antenna": "enamel_black"}
FITTING_MATERIAL = {"steel": "fitting", "wood": "wood", "rope": "rope", "tool": "tool_steel", "rubber": "rubber", "bare": "tool_steel"}
# What is inside: sheet below the floor is primed like the hull there. The arms of the idlers are outside.
INTERIOR_PART = {"tool_bin": "primer", "round_bin": "primer"}
INTERIOR_MATERIAL = {"black": "enamel_black", "gun": "gunmetal", "ivory": "ivory", "grey": "seat_grey", "leather": "leather", "canvas": "canvas",
                     "steel": "machined", "rubber": "rubber", "wood": "wood", "case": "shell_case", "shot_ap": "shot_black", "shot_he": "shot_olive",
                     "steel_painted": "primer", "battery": "engine_black", "outside": "fitting", "glass": "glass"}
# Controls, radio and hull machine gun: as inside, and the light faces of dials and plates, the armoured glass of the visor,
# levers of blackened steel. The ball of the machine gun is painted with the hull.
CONTROL_MATERIAL = INTERIOR_MATERIAL | {"marks": "dial_white", "steel_dark": "tool_steel"}
# Inside colours of the hull (mm): ivory in front of the firewall and above the floor of the sponsons, primer
# elsewhere (D. Byrden in params/looks.yaml). The turret is ivory.
INSIDE = {"firewall_x": -2932.0, "ivory_above_z": 1100.0}


def turret_look(part: str, material: str) -> str:
    return TURRET_PART.get(part) or {"steel": "machined"}.get(material, material)


def gear_look(part: str) -> str:
    return GEAR_PART["swing_arm" if part.startswith("swing_arm") else part]


def engine_look(part: str, material: str) -> str:
    return ENGINE_PART.get(part) or ENGINE_MATERIAL[material]


def fitting_look(part: str, material: str) -> str:
    return FITTING_PART.get(part) or FITTING_MATERIAL[material]


def interior_look(part: str, material: str) -> str:
    return INTERIOR_PART.get(part) or INTERIOR_MATERIAL[material]


def control_look(part: str, material: str) -> str:
    return CONTROL_MATERIAL[material]


def family(mesh: str) -> str | None:
    """Charts of a mesh of assembly_vehicle.json."""
    group, part = mesh.split("_", 1)
    if group == "hull":
        return "hull"
    if group == "turret":
        return "turret" if part in TURRET_FAMILY else None
    if group == "fit":
        return "bin" if FITTING_PART.get(part) == "camo" else None
    if group == "gear":
        for start, name in (("road_wheel", "wheel"), ("sprocket", "sprocket"), ("idler", "idler"), ("track_link", "link"),
                            ("swing_arm_632", "arm_632"), ("swing_arm_749", "arm_749")):
            if part.startswith(start):
                return name
    return None


# ---- numbers ----------------------------------------------------------------

def linear(srgb) -> list[float]:
    c = np.array(srgb, float) / 255
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4).round(5).tolist()


def raw() -> dict:
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


SCALARS = ("metal", "rough", "rough_var", "fine", "cast", "dust", "wear", "grime", "rust", "mud", "atlas", "chip_metal")
DEFAULT = {"chip_a": "primer_8012", "chip_b": "steel_dark", "chip_metal": 0.8, "rust": 0.0, "mud": 0.0}


def resolved() -> dict:
    """Everything that Blender and Unreal need, as numbers (colours linear)."""
    p = raw()
    colours = {k: linear(v["value"]) for k, v in p["colours"].items()}
    looks = {}
    for name, look in p["looks"].items():
        s = DEFAULT | look
        s.setdefault("colour_b", s["colour_a"])
        pick = lambda c: colours[c] if isinstance(c, str) else linear(c)  # noqa: E731
        looks[name] = {"vectors": {k: pick(s[k]) for k in ("colour_a", "colour_b", "chip_a", "chip_b")},
                       "scalars": {k: float(s[k]) for k in SCALARS}}
        if "opacity" in s:                                    # one sees through it: a material of its own in Unreal
            looks[name]["opacity"] = float(s["opacity"])
    common = {"dust_colour": colours["dust"], "mud_colour": colours["mud"], "rust_colour": colours["rust"],
              "mark_red": colours["marking_red"], "mark_white": colours["marking_white"], "mark_black": colours["marking_black"]}
    size = ATLAS_PX * MM_PER_PX
    charts = {n: {"family": f, "from": d.tolist(), "right": u.tolist(), "up": v.tolist(), "low": list(lo), "size": list(s),
                  "at": list(at), "scale": k} for n, (f, d, u, v, lo, s, at, k) in CHARTS.items()}
    return {"looks": looks, "common": common, "in_place": list(IN_PLACE), "atlas": {"size_mm": size, "px": ATLAS_PX, "charts": charts}, "inside": INSIDE}


def check_charts() -> None:
    """No chart may reach over another one or over the edge."""
    size = ATLAS_PX * MM_PER_PX
    boxes = {n: (at[0], at[1], at[0] + s[0] * k, at[1] + s[1] * k) for n, (_, _, _, _, _, s, at, k) in CHARTS.items()}
    names = list(boxes)
    for i, a in enumerate(names):
        assert max(boxes[a]) <= size, (a, boxes[a], size)
        for b in names[i + 1:]:
            p, q = boxes[a], boxes[b]
            assert p[2] <= q[0] or q[2] <= p[0] or p[3] <= q[1] or q[3] <= p[1], (a, b, p, q)




check_charts()
