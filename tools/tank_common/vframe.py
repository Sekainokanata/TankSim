"""共通の車両座標 vehicle_frame.yaml を読む小さな道具(Python 3、PyYAML)。

    import sys; sys.path.insert(0, "/mnt/project-files/tank_common")   # PC では D:\\TankSim\\tools\\tank_common
    import vframe
    F = vframe.load()
    F.value("hull", "deck_z")            -> 1.78
    F.from_sound_legacy([-3.2, -0.26, 1.95])   -> [-3.2, 1.151, 1.95]
    F.muzzle_position(az_deg=30, el_deg=5)
    F.source("exhaust_L", az=0)          -> sources.json の hull_mm / 1000

座標は X 前・Y 左・Z 上、原点は第1転輪軸・車体中心線・地面(m)。詳しくは README.md。
"""
from __future__ import annotations

import json
import math
import os
from typing import Sequence

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PATH = os.path.join(HERE, "vehicle_frame.yaml")

# 旧「音のフォルダ」座標(左履帯中心 Y = 0)との差。yaml の legacy_frames.sound_left_track_m.y_shift と同じ。
SOUND_LEGACY_Y_SHIFT = 1.411


class Frame:
    def __init__(self, data: dict, path: str):
        self.data = data
        self.path = path
        self._sources = None

    # ---- 値の取り出し
    def entry(self, *keys):
        d = self.data
        for k in keys:
            d = d[k]
        return d

    def value(self, *keys):
        e = self.entry(*keys)
        return e["value"] if isinstance(e, dict) and "value" in e else e

    # ---- 旧座標から
    def from_sound_legacy(self, p: Sequence[float]) -> list[float]:
        shift = self.value("legacy_frames", "sound_left_track_m", "y_shift")
        return [float(p[0]), float(p[1]) + shift, float(p[2])]

    def to_sound_legacy(self, p: Sequence[float]) -> list[float]:
        shift = self.value("legacy_frames", "sound_left_track_m", "y_shift")
        return [float(p[0]), float(p[1]) - shift, float(p[2])]

    @staticmethod
    def from_hull_mm(p: Sequence[float]) -> list[float]:
        return [float(v) / 1000.0 for v in p]

    def from_running_gear_cad_mm(self, p: Sequence[float], side: str = "L") -> list[float]:
        y = (float(p[1]) / 1000.0) + self.value("legacy_frames", "running_gear_cad_mm", "y_shift")
        return [float(p[0]) / 1000.0, y if side == "L" else -y, float(p[2]) / 1000.0]

    @staticmethod
    def to_ue_cm(p: Sequence[float], actor_origin: Sequence[float] = (0.0, 0.0, 0.0)) -> list[float]:
        x, y, z = (float(p[i]) - float(actor_origin[i]) for i in range(3))
        return [100.0 * x, -100.0 * y, 100.0 * z]

    # ---- 砲塔と砲
    def turret_to_vehicle(self, uvw: Sequence[float], az_deg: float) -> list[float]:
        a = math.radians(az_deg)
        ax, ay = self.value("turret", "axis_x"), self.value("turret", "axis_y")
        u, v, w = (float(c) for c in uvw)
        return [ax + math.cos(a) * u - math.sin(a) * v, ay + math.sin(a) * u + math.cos(a) * v, w]

    def muzzle_position(self, az_deg: float = 0.0, el_deg: float = 0.0, point: str = "muzzle_brake_center") -> list[float]:
        """砲口(既定は制退器の中央)の位置。砲耳を中心に俯仰、旋回軸を中心に旋回。"""
        tr = self.value("gun", "trunnion")
        pt = self.value("gun", point)
        ax = self.value("turret", "axis_x")
        L = pt[0] - tr[0]                      # 砲耳から点までの距離(俯仰 0 で X 方向)
        e = math.radians(el_deg)
        u = (tr[0] - ax) + L * math.cos(e)     # 砲塔座標(旋回軸から前へ)
        w = tr[2] + L * math.sin(e)
        return self.turret_to_vehicle([u, pt[1] - tr[1], w], az_deg)

    def gun_direction(self, az_deg: float = 0.0, el_deg: float = 0.0) -> list[float]:
        a, e = math.radians(az_deg), math.radians(el_deg)
        return [math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)]

    # ---- 音源(tank_hull_model/out/sources.json)
    def sources(self) -> dict:
        if self._sources is None:
            ref = self.data["sources_ref"]["file"]
            path = os.path.normpath(os.path.join(os.path.dirname(self.path), ref))
            with open(path, encoding="utf-8") as f:
                self._sources = json.load(f)
        return self._sources

    def source(self, name: str, az: int = 0) -> list[float]:
        t = self.sources()["turret"][str(az)]
        rec = t["sources"].get(name) or t["crew_ears"][name]
        return self.from_hull_mm(rec["hull_mm"])


# ---- 駆動系の部品(2026-12-17 追加)
def _drivetrain(self, name: str) -> list[float]:
    """駆動系の部品の位置(共通座標、m)。vehicle_frame.yaml の drivetrain 節。"""
    return [float(v) for v in self.value("drivetrain", name)]


def _drivetrain_positions(self) -> dict:
    return {k: _drivetrain(self, k) for k in self.data["drivetrain"]}


Frame.drivetrain = _drivetrain
Frame.drivetrain_positions = _drivetrain_positions


def load(path: str | None = None) -> Frame:
    path = path or os.environ.get("TANK_VEHICLE_FRAME", DEFAULT_PATH)
    with open(path, encoding="utf-8") as f:
        return Frame(yaml.safe_load(f), path)


if __name__ == "__main__":
    F = load()
    print("deck_z", F.value("hull", "deck_z"))
    print("muzzle az0 el0", F.muzzle_position())
    print("sources.json muzzle", F.source("muzzle"))
    print("muzzle az90", F.muzzle_position(90), "sources.json", F.source("muzzle", 90))
    print("legacy fan", F.from_sound_legacy([-3.2, -0.26, 1.95]), "sources.json", F.source("fan_L_front"))
    print("drivetrain hull_front", F.drivetrain("hull_front"), "sources.json", F.source("transmission_front"))
    print("drivetrain", F.drivetrain_positions())
