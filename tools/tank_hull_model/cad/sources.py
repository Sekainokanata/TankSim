"""Acoustic source positions and crew ear positions (hull frame, mm),
written to out/sources.json in the hull frame (mm; / 1000 = the common vehicle frame)."""
from __future__ import annotations
import json, sys
from math import cos, sin, radians
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from tiger_hull import hull as H
from tiger_hull.params import load

P = load("hull")
OUT = Path(__file__).resolve().parent.parent / "out"


_FRAME = Path(__file__).resolve().parents[2] / "tank_common" / "vehicle_frame.yaml"


def _frame() -> dict:
    import yaml
    return yaml.safe_load(_FRAME.read_text(encoding="utf-8"))


def _same(a, b, what, tol=1.0):
    if any(abs(x - y) > tol for x, y in zip(a, b)):
        raise ValueError(f"{what}: vehicle_frame.yaml {a} differs from the hull CAD {b} (mm)")


def turret_point(local_xyz, az_deg):
    """Point given in the turret frame (axis at origin, turret forward) to hull frame."""
    x, y, z = local_xyz
    a = radians(az_deg)
    ax = P["turret_ring"].axis_x
    return (ax + x * cos(a) - y * sin(a), x * sin(a) + y * cos(a), z)


def sources(az_deg: float = 0.0) -> dict:
    deck = P["overall"].hull_height
    mx = P["exhaust"].muffler_x
    my = P["exhaust"].muffler_y
    oz = P["exhaust"].outlet_z
    yo = 1411 + 362.5  # outer edge of the 725 mm track
    # 2026-12-17 (本拠レビュー v2 T1): 機関室デッキの音源点は共通座標 tank_common/vehicle_frame.yaml の
    # engine_deck を正とする(m → mm)。車体 CAD の寸法から出る位置とずれていないかだけ確かめる。
    ed = _frame()["engine_deck"]
    ex = [[round(v * 1000, 1) for v in q] for q in ed["exhaust_outlets"]["value"]]
    for q, sg in zip(ex, (1, -1)):
        _same(q, (mx, sg * my, oz + 60), "exhaust")
    s = {
        "exhaust_L": (tuple(ex[0]), "マフラー上端の出口の 60 mm 上(vehicle_frame engine_deck.exhaust_outlets)"),
        "exhaust_R": (tuple(ex[1]), "同上、右"),
        "intake": (tuple(round(v * 1000, 1) for v in ed["intake_grille"]["value"]),
                   "エンジンの吸気の出口 = 天板の吸気スリット(vehicle_frame engine_deck.intake_grille、天板 + フード 約 70)"),
    }
    cad_fans = list(P["engine_deck"].fan_positions)
    for q in ed["fan_outlets"]["value"]:
        x, y, z = (round(v * 1000, 1) for v in q)
        if not any(abs(x - cx) < 1 and abs(y - cy) < 1 for cx, cy in cad_fans):
            raise ValueError(f"fan ({x}, {y}) in vehicle_frame.yaml is not a fan of hull.yaml")
        _same((x, y, z), (x, y, deck + 60), "fan")
        side = "L" if y > 0 else "R"
        tag = "front" if abs(y) < 1030 else "rear"          # inner / outer fan of the side
        s[f"fan_{side}_{tag}"] = ((x, y, z), "冷却ファンの格子の 60 mm 上(vehicle_frame engine_deck.fan_outlets)")
    for side, sg in (("L", 1), ("R", -1)):
        s[f"sprocket_{side}"] = ((690 + 457 + 76 + 60, sg * 1411, 797), "起動輪に巻いた履帯の前端の 60 mm 前(噛合い・最終減速機の代表点)")
        s[f"idler_{side}"] = ((-4220.1 - 350 - 76 - 60, sg * 1411, 670), "誘導輪に巻いた履帯の後端の 60 mm 後ろ")
        s[f"track_side_{side}"] = ((-1800, sg * (yo + 60), 500), "履帯・転輪の外側面の中央(第4〜5転輪の間)の 60 mm 外")
        s[f"track_ground_{side}"] = ((-1800, sg * (yo + 60), 60), "接地部の外縁の 60 mm 外・地面から 60 mm")
    (xf, zf), (xn, zn) = H.lower_profile()[0][4], H.lower_profile()[0][3]
    s["transmission_front"] = ((round((xf + xn) / 2 + 10), 0, round((zf + zn) / 2 + 60)),
                               "グラシスの中央の 60 mm 上(変速機・操向装置の前板からの放射の代表点)")
    s["hull_mg"] = ((P["hull_mg"].ball_mount[0] + 60, *P["hull_mg"].ball_mount[1:]), "車体機銃の球形銃架の 60 mm 前")
    tip = P["gun"].muzzle_tip_x_turret_forward - P["turret_ring"].axis_x
    s["muzzle"] = (turret_point((tip - P["muzzle_brake"].vent_centre_from_tip, 0, P["overall"].line_of_fire), az_deg),
                   "砲口制退器の左右の窓の中央。砲塔の向きで動く")
    s["coax_mg"] = (turret_point((P["turret"].mantlet_front_x + 60, -455, P["overall"].line_of_fire + 70), az_deg),
                    "防盾の右の同軸機銃の口(前面の 60 mm 前。孔は砲身の右 455・上 70、砲塔 CAD)")
    return s


def crew(az_deg: float = 0.0) -> dict:
    c = {}
    for k, prm in P["crew"].items():
        x, y, z = prm.value
        if k in ("gunner", "commander", "loader"):      # turret frame in hull.yaml
            x, y, z = turret_point((x, y, z), az_deg)
        c[k] = (x, y, z)
    return c


if __name__ == "__main__":
    data = {"frame_hull_mm": "X forward (0 = first road-wheel axle), Y left (0 = vehicle centre line), Z up (0 = ground), mm",
            "frame_vehicle_m": "hull_mm / 1000 = the common vehicle frame (tank_common/vehicle_frame.yaml). "
                               "The old sound-folder frame (sound_m, Y = 0 at the left track) was removed 2026-12-18 (review v3)",
            "turret": {}}
    for az in (0, 90, 180, 270):
        src = sources(az); cr = crew(az)
        data["turret"][str(az)] = {
            "sources": {k: {"hull_mm": [round(v, 1) for v in p], "note": note} for k, (p, note) in src.items()},
            "crew_ears": {k: {"hull_mm": [round(v, 1) for v in p]} for k, p in cr.items()},
        }
    (OUT / "sources.json").write_text(json.dumps(data, indent=1, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(data["turret"]["0"]["sources"], ensure_ascii=False)[:1500])
