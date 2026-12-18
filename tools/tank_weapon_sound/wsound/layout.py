"""車内の音源の位置(共通座標 vehicle、m)。2026-12-17。

weapon.yaml の interior_layout には座標を書かず、vehicle_frame.yaml の基準点
(砲耳 gun.trunnion、砲口先端 gun.muzzle_tip、旋回軸 turret.axis_x/axis_y、天板 turret.roof_z)
からのずれだけを書く。ここで vehicle 座標に直し、砲塔の旋回 az と砲の俯仰 el にも付いて動かす。

    from wsound import layout
    layout.point("breech_face")              # 砲塔 0°、俯仰 0°
    layout.point("breech_face", az=90, el=5)
    layout.turret_uvw("case_floor")          # 砲塔座標(旋回軸から前 u、左 v、高さ w)
"""
from __future__ import annotations

import math

from .params import P, _load_vframe

_F = _load_vframe()

# vehicle_frame.yaml が読めないときの控え(2026-12-17 の値)
_FALLBACK = {
    ("gun", "trunnion"): [-0.600, 0.0, 2.195],
    ("gun", "muzzle_tip"): [3.396, 0.0, 2.195],
    ("turret", "axis_x"): -1.300,
    ("turret", "axis_y"): 0.0,
    ("turret", "roof_z"): 2.625,
    ("turret", "bottom_z"): 1.790,
    ("turret", "front_x_offset"): 1.060,
    ("turret", "rear_radius"): 1.370,
}


def _v(*keys):
    if _F is not None:
        return _F.value(*keys)
    return _FALLBACK[keys]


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


def _spec(name):
    return P("interior_layout", name)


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
    return list(P.raw["interior_layout"].keys())


# positions: のうち interior_layout から計算する点(yaml の value: は控え)
_POSITIONS_FROM_LAYOUT = {
    "breech": "breech_face",
    "case_floor": "case_floor",
    "loader_hatch": "loader_hatch",
    "coax_receiver": "coax_receiver",
    "hull_mg_receiver": "hull_mg_receiver",
}


_ARMOR = ["mantlet", "front", "side_L", "side_R", "rear", "roof"]


def normal(name, az=0.0, el=0.0):
    """面の外向き法線(vehicle 座標)。interior_layout の normal は砲塔 0°・俯仰 0° の値。"""
    n = [float(c) for c in _spec(name).get("normal", [0, 0, 0])]
    if _spec(name)["attach"] == "gun":
        e = math.radians(el)
        n = [n[0] * math.cos(e) - n[2] * math.sin(e), n[1], n[0] * math.sin(e) + n[2] * math.cos(e)]
    if _spec(name)["attach"] != "hull":
        a = math.radians(az)
        n = [math.cos(a) * n[0] - math.sin(a) * n[1], math.sin(a) * n[0] + math.cos(a) * n[1], n[2]]
    return [round(c, 6) for c in n]


def sync_positions():
    """weapon.yaml の positions: の該当する点を interior_layout(砲塔 0°、俯仰 0°)の値で置き換える。
    控えと 1 mm 以上違えば警告する。params.py の読み込みの最後に呼ばれる。"""
    import warnings
    pos = P.raw["positions"]
    for key, name in _POSITIONS_FROM_LAYOUT.items():
        v = point(name)
        old = [float(c) for c in pos[key]["value"]]
        if max(abs(a - b) for a, b in zip(v, old)) > 1e-3:
            warnings.warn(f"positions.{key}: 控え {old} と interior_layout の {v} が違う。interior_layout を使う")
        P.resolved[f"positions.{key}"] = (old, v)
        pos[key]["value"] = v
    arm = P.raw["turret_armor"]
    for face in _ARMOR:
        v = point(f"armor_{face}")
        old = [float(c) for c in arm[face]["value"]["pos"]]
        if max(abs(a - b) for a, b in zip(v, old)) > 1e-3:
            warnings.warn(f"turret_armor.{face}: 控え {old} と interior_layout の {v} が違う。interior_layout を使う")
        P.resolved[f"turret_armor.{face}.pos"] = (old, v)
        arm[face]["value"]["pos"] = v
