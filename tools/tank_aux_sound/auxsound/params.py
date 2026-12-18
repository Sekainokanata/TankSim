"""Flat access to params/auxiliary.yaml (value/unit/status/source per entry)."""
from __future__ import annotations

import os
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]          # tank_aux_sound/


# 共通の車両座標(tank_common/vehicle_frame.yaml)。2026-12-17 から位置はすべてこの座標
# (X 前・第1転輪軸が 0、Y 左・車体中心線が 0、Z 上・地面が 0、m)。
# yaml の値に "@group.key" または "@group.key+0.06" / "@group.key[2]" と書くと共通ファイルの値になる。
COMMON_DIR = Path(os.environ.get("TANK_COMMON_DIR", ROOT.parent / "tank_common"))
COMMON = yaml.safe_load((COMMON_DIR / "vehicle_frame.yaml").read_text(encoding="utf-8"))
_REF = re.compile(r"^@([A-Za-z0-9_.]+)(?:\[(\d+)\])?\s*(?:([+-])\s*([0-9.eE+-]+))?$")


def common(path: str):
    node = COMMON
    for k in path.split("."):
        node = node[k]
    if isinstance(node, dict) and "value" in node:
        node = node["value"]
    return node


def common_source(name: str, az: int = 0):
    """tank_hull_model/out/sources.json の音源・耳の位置(hull_mm ÷ 1000 = 共通座標)。"""
    import json
    path = (COMMON_DIR / COMMON["sources_ref"]["file"]).resolve()
    t = json.loads(path.read_text(encoding="utf-8"))["turret"][str(az)]
    rec = t["sources"].get(name) or t["crew_ears"][name]
    return [v / 1000.0 for v in rec["hull_mm"]]


def _resolve(s: str):
    m = _REF.match(s.strip())
    if not m:
        raise ValueError(f"共通座標の参照が読めない: {s}")
    v = common(m.group(1))
    if m.group(2) is not None:
        v = v[int(m.group(2))]
    if m.group(3):
        d = float(m.group(4))
        v = float(v) + (d if m.group(3) == "+" else -d)
    return v


def _num(x):
    if isinstance(x, str):
        if x.startswith("@"):
            return _num(_resolve(x))
        try:
            return float(x)                          # PyYAML reads 1e9 as a string
        except ValueError:
            return x
    if isinstance(x, list):
        return [_num(v) for v in x]
    return x


class Params:
    def __init__(self, path: Path = ROOT / "params" / "auxiliary.yaml"):
        self.raw = yaml.safe_load(path.read_text(encoding="utf-8"))

    def __call__(self, *keys):
        node = self.raw
        for k in keys:
            node = node[k]
        if isinstance(node, dict) and "value" in node:
            node = node["value"]
        return _num(node)


P = Params()
FS = int(P("common", "fs"))
BLOCK = int(P("common", "block"))
RHO = P("common", "rho_air")
C_AIR = P("common", "c_air")
RHO_C = RHO * C_AIR
YC = P("common", "vehicle_centre_y")              # 共通座標では 0(車体中心線)
