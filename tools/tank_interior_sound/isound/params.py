"""Parameter access for the interior sound model (params/interior.yaml)."""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]          # .../tank_interior_sound
PROJ = ROOT.parent                                   # /mnt/project-files
CACHE = ROOT / "cache"
OUT = ROOT / "out"


@lru_cache(None)
def frame():
    """The common vehicle frame (../tank_common/vframe.py, owned by the coordinate thread), loaded once."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("vframe", PROJ / "tank_common" / "vframe.py")
    vf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vf)
    return vf.load()


def _normal_str(v):
    """[0, 0, 1] -> '+z' (the openings' normal as interior.yaml writes it)."""
    i = max(range(3), key=lambda k: abs(float(v[k])))
    if abs(float(v[i])) < 0.999 or sum(abs(float(x)) for x in v) > 1.001:
        raise ValueError(f"hatch normal not along an axis: {v}")
    return ("+" if float(v[i]) > 0 else "-") + "xyz"[i]


# interior.yaml opening -> vehicle_frame.yaml hatches item
HATCH_OF = {"commander_hatch": "commander", "loader_hatch": "loader", "driver_hatch": "driver",
            "radio_hatch": "radio", "escape_hatch": "escape", "ring_gap": "ring_gap", "vision_slits": "vision_slits"}
# where each position comes from (2026-12-18, 本拠レビュー v4 の 1): interior.yaml keeps the
# values as a copy, these are read from the common frame at load time
FRAME_READ = {
    "openings.*.pos / normal": "hatches.<name> (turret ones at azimuth 0)",
    "paths.mount_points_firewall": "mounts.engine_firewall",
    "paths.mount_points_floor": "mounts.engine_floor",
    "paths.gearbox_mount_points": "mounts.gearbox",
    "paths.engine_mount_spacing": "mounts.engine_foot_spacing",
    "paths.pump_floor_point": "interior.pump_floor_point",
    "paths.sprocket_point (x, z)": "interior.sprocket_mount",
    "paths.arm_bearing_z": "interior.arm_bearing.z",
    "crew.head_out": "interior.head_out",
    "head_out.hull_edge_z": "hull_inner.sponson_outer_top_edge[1]",
    "geometry.turret_centre_x / ring_z": "turret.axis_x / hull.deck_z",
    "geometry.solids (centre: / attach: turret)": "drivetrain.<centre> / turret.axis_x, axis_y",
    "panels (turret_roof)": "turret.axis_x, rear_radius, front_x_offset - armor",
    "panels (floor, side_low, sponson_bot, side_up, front, glacis, front_upper, firewall, roof)":
        "hull_inner.floor_z / lower_half_width / upper_half_width / roof_underside_z / firewall_front_x",
}


def _put(d, key, v):
    if isinstance(d[key], dict) and "value" in d[key]:
        d[key]["value"] = v
    else:
        d[key] = v


def _apply_frame(d):
    F = frame()
    op = d["openings"]["value"]
    for name, item in HATCH_OF.items():
        e = F.entry("hatches", item)
        op[name]["pos"] = [float(x) for x in F.value("hatches", item)]
        op[name]["normal"] = _normal_str(e["normal"])
    pa = d["paths"]
    _put(pa, "mount_points_firewall", [[float(x) for x in p] for p in F.value("mounts", "engine_firewall")])
    _put(pa, "mount_points_floor", [[float(x) for x in p] for p in F.value("mounts", "engine_floor")])
    _put(pa, "gearbox_mount_points", [[float(x) for x in p] for p in F.value("mounts", "gearbox")])
    _put(pa, "engine_mount_spacing", float(F.value("mounts", "engine_foot_spacing")))
    _put(pa, "pump_floor_point", [float(x) for x in F.value("interior", "pump_floor_point")])
    sm = F.value("interior", "sprocket_mount")
    _put(pa, "sprocket_point", [float(sm[0]), None, float(sm[2])])
    _put(pa, "arm_bearing_z", float(F.value("interior", "arm_bearing")["z"]))
    _put(d["crew"], "head_out", [float(x) for x in F.value("interior", "head_out")])
    _put(d["head_out"], "hull_edge_z", float(F.value("hull_inner", "sponson_outer_top_edge")[1]))
    ax, ay = float(F.value("turret", "axis_x")), float(F.value("turret", "axis_y"))
    ge = d["geometry"]
    _put(ge, "turret_centre_x", ax)
    _put(ge, "ring_z", float(F.value("hull", "deck_z")))
    so = ge["solids"]["value"]
    for name, b in so.items():
        if not isinstance(b, dict):
            continue
        if b.get("attach") == "turret":                 # turret forward, like the turret air mesh
            (u0, u1), (v0, v1), wz = b["box"]
            so[name] = [[ax + u0, ax + u1], [ay + v0, ay + v1], list(wz)]
        else:
            c = F.value("drivetrain", b["centre"])
            so[name] = [[c[i] - b["size"][i] / 2, c[i] + b["size"][i] / 2] for i in range(3)]
    # inner walls of the panels (hull_inner = outer shape - armour, vehicle_frame.yaml); the
    # sponson floor 1.275, the front ends, the nose, glacis and front plate and the turret
    # roof's height stay as interior.yaml writes them (no frame item)
    fw = float(F.value("hull_inner", "firewall_front_x"))
    lo = float(F.value("hull_inner", "lower_half_width"))
    up = float(F.value("hull_inner", "upper_half_width"))
    fl = float(F.value("hull_inner", "floor_z"))
    rf = float(F.value("hull_inner", "roof_underside_z"))
    pn = d["panels"]["value"]

    def wall(name, plane=None, u=None, v=None):
        q = pn[name]
        if plane is not None:
            q["plane"][1] = plane
        if u is not None:
            q["u"][1], q["u"][2] = u
        if v is not None:
            q["v"][1], q["v"][2] = v
    wall("floor", fl, (fw, pn["floor"]["u"][2]), (-lo, lo))
    for sd, sg in (("L", 1), ("R", -1)):
        wall(f"side_low_{sd}", sg * lo, (fw, pn[f"side_low_{sd}"]["u"][2]), (fl, pn[f"side_low_{sd}"]["v"][2]))
        wall(f"sponson_bot_{sd}", None, (fw, pn[f"sponson_bot_{sd}"]["u"][2]), (lo, up) if sg > 0 else (-up, -lo))
        wall(f"side_up_{sd}", sg * up, (fw, pn[f"side_up_{sd}"]["u"][2]), (pn[f"side_up_{sd}"]["v"][1], rf))
    wall("front", None, (-lo, lo), (fl, pn["front"]["v"][2]))
    wall("glacis", None, None, (-lo, lo))
    wall("front_upper", None, (-up, up), (pn["front_upper"]["v"][1], rf))
    wall("firewall", fw, (-up, up), (fl, rf))
    r_in = float(F.value("turret", "rear_radius")) - float(F.value("armor", "turret_wall"))
    wall("turret_roof", None, (ax - r_in, ax + float(F.value("turret", "front_x_offset")) - float(F.value("armor", "turret_front"))),
         (ay - r_in, ay + r_in))
    wall("roof", rf, (fw, pn["roof"]["u"][2]), (-up, up))
    return d


@lru_cache(None)
def _raw():
    return _apply_frame(yaml.safe_load((ROOT / "params" / "interior.yaml").read_text(encoding="utf-8")))


def P(*keys):
    """P('geometry', 'grid') -> value (the 'value' field when present)."""
    d = _raw()
    for k in keys:
        if isinstance(d, dict) and k not in d and "value" in d:
            d = d["value"]
        d = d[k]
    if isinstance(d, dict) and "value" in d:
        return d["value"]
    return d


FS = int(P("common", "fs"))
C_AIR = float(P("common", "c_air"))
RHO = float(P("common", "rho_air"))
RHOC = RHO * C_AIR
