"""車内の音源の位置(共通座標 vehicle、m)。2026-12-17。

点の定義は tank_common/vehicle_frame.yaml の weapon_interior 節(2026-12-18 に weapon.yaml の interior_layout から移設)。
書くのは vehicle_frame.yaml の基準点
(砲耳 gun.trunnion、砲口先端 gun.muzzle_tip、旋回軸 turret.axis_x/axis_y、天板 turret.roof_z)
からのずれだけを書く。ここで vehicle 座標に直し、砲塔の旋回 az と砲の俯仰 el にも付いて動かす。

    from wsound import layout
    layout.point("breech_face")              # 砲塔 0°、俯仰 0°
    layout.point("breech_face", az=90, el=5)
    layout.turret_uvw("case_floor")          # 砲塔座標(旋回軸から前 u、左 v、高さ w)
"""
from __future__ import annotations

import math

from .params import P, _load_vframe, _num

_F = _load_vframe()

if _F is None:
    raise ImportError("tank_common/vehicle_frame.yaml が読めない。車内の点(weapon_interior)はそこにしか無い。"
                      "TANK_COMMON で tank_common の場所を指定する")


def _v(*keys):
    return _F.value(*keys)


def _ref(name):
    """砲塔の寸法の基準(vehicle_frame.yaml の turret 節)。名前の前の - は符号。"""
    if not name:
        return 0.0
    sign = -1.0 if name.startswith("-") else 1.0
    name = name.lstrip("+-")
    if name == "front":
        return sign * _v("turret", "front_x_offset")
    if name == "rear_radius":
        return sign * _v("turret", "rear_radius")
    if name == "roof":
        return sign * _v("turret", "roof_z")
    if name == "mid":
        return sign * 0.5 * (_v("turret", "bottom_z") + _v("turret", "roof_z"))
    raise ValueError(f"知らない基準 {name}")


# 車体機銃の点は weapon.yaml の positions に CAD の値がある(2026-12-30)。vehicle_frame.yaml の hull_mg_receiver は古い推定
_OWN = ("hull_mg_receiver", "hull_mg_plate")


def _spec(name):
    if name in _OWN:
        return {"attach": "hull", "xyz": P("positions", name)}
    return _num(_F.value("weapon_interior", name))


def attach(name) -> str:
    return _spec(name)["attach"]


def gun_svw(name):
    """砲に付く点の (s, v, w): s = 砲耳から砲の軸に沿って前、v = 左、w = 砲の軸から上。"""
    sp = _spec(name)
    if sp["attach"] != "gun":
        raise ValueError(f"{name} は砲に付く点ではない")
    if "rel" in sp:
        s0, v0, w0 = gun_svw(sp["rel"])
    elif sp.get("s_ref"):
        tr = _v("gun", "trunnion")
        pt = _v("gun", sp["s_ref"])
        s0, v0, w0 = pt[0] - tr[0], pt[1] - tr[1], pt[2] - tr[2]
    else:
        s0 = v0 = w0 = 0.0
    return [s0 + float(sp.get("ds", 0.0)), v0 + float(sp.get("v", 0.0)), w0 + float(sp.get("w", 0.0))]


def turret_uvw(name, el=0.0):
    """砲塔座標 (u, v, w): u = 旋回軸から前、v = 左、w = 地面からの高さ(砲塔 0° のとき vehicle と同じ向き)。
    砲に付く点は俯仰 el(度、上が +)の分だけ砲耳を中心に回す。"""
    sp = _spec(name)
    ax, ay = _v("turret", "axis_x"), _v("turret", "axis_y")
    if sp["attach"] == "gun":
        tr = _v("gun", "trunnion")
        s, v, w = gun_svw(name)
        e = math.radians(el)
        return [tr[0] - ax + s * math.cos(e) - w * math.sin(e),
                tr[1] - ay + v,
                tr[2] + s * math.sin(e) + w * math.cos(e)]
    if sp["attach"] == "turret":
        return [float(sp.get("u", 0.0)) + _ref(sp.get("u_ref")),
                float(sp.get("v", 0.0)) + _ref(sp.get("v_ref")),
                float(sp.get("w", 0.0)) + _ref(sp.get("w_ref"))]
    raise ValueError(f"{name} は車体に付く点(砲塔座標は無い)")


def point(name, az=0.0, el=0.0):
    """vehicle 座標(m)。az = 砲塔の旋回(度、上から見て反時計回り +)、el = 砲の俯仰(度)。"""
    sp = _spec(name)
    if sp["attach"] == "hull":
        return [float(c) for c in sp["xyz"]]
    u, v, w = turret_uvw(name, el)
    a = math.radians(az)
    ax, ay = _v("turret", "axis_x"), _v("turret", "axis_y")
    return [round(ax + math.cos(a) * u - math.sin(a) * v, 6),
            round(ay + math.sin(a) * u + math.cos(a) * v, 6),
            round(w, 6)]


def vehicle_to_turret_uvw(p):
    """砲塔 0° の vehicle 座標の点を砲塔座標に(装甲の面など、yaml に vehicle 座標で書いてある点用)。"""
    return [float(p[0]) - _v("turret", "axis_x"), float(p[1]) - _v("turret", "axis_y"), float(p[2])]


def names():
    return list(_F.entry("weapon_interior").keys())


# positions: のうち weapon_interior から計算する点(yaml の value: は控え)
_POSITIONS_FROM_LAYOUT = {
    "breech": "breech_face",
    "case_floor": "case_floor",
    "loader_hatch": "loader_hatch",
    "coax_receiver": "coax_receiver",
}


_ARMOR = ["mantlet", "front", "side_L", "side_R", "rear", "roof"]


def normal(name, az=0.0, el=0.0):
    """面の外向き法線(vehicle 座標)。weapon_interior の normal は砲塔 0°・俯仰 0° の値。"""
    n = [float(c) for c in _spec(name).get("normal", [0, 0, 0])]
    if _spec(name)["attach"] == "gun":
        e = math.radians(el)
        n = [n[0] * math.cos(e) - n[2] * math.sin(e), n[1], n[0] * math.sin(e) + n[2] * math.cos(e)]
    if _spec(name)["attach"] != "hull":
        a = math.radians(az)
        n = [math.cos(a) * n[0] - math.sin(a) * n[1], math.sin(a) * n[0] + math.cos(a) * n[1], n[2]]
    return [round(c, 6) for c in n]


def sync_positions():
    """weapon.yaml の positions: のうち weapon_interior から決まる点と、turret_armor の pos・normal を
    vehicle_frame.yaml の weapon_interior(砲塔 0°、俯仰 0°)から埋める。weapon.yaml には座標を書かない
    (2026-12-18 から value: null、pos・normal なし)。params.py の読み込みの最後に呼ばれる。"""
    pos = P.raw["positions"]
    for key, name in _POSITIONS_FROM_LAYOUT.items():
        v = point(name)
        P.resolved[f"positions.{key}"] = (pos[key].get("value"), v)
        pos[key]["value"] = v
    arm = P.raw["turret_armor"]
    for face in _ARMOR:
        name = f"armor_{face}"
        arm[face]["value"]["pos"] = point(name)
        arm[face]["value"]["normal"] = [float(c) for c in _spec(name)["normal"]]
        P.resolved[f"turret_armor.{face}.pos"] = (None, arm[face]["value"]["pos"])
