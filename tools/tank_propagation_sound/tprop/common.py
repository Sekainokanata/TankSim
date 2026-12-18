"""共通の車両座標(tank_common/vehicle_frame.yaml)の読み出し。2026-12-17 追加。

座標: X 前・第 1 転輪の軸が 0、Y 左・車体中心線が 0、Z 上・地面が 0、単位 m。
params/propagation.yaml の値に "@group.key" / "@group.key[1]" / "@group.key+0.06" / "-@group.key"(符号反転)と書くと
共通ファイルの値に置き換わる(tank_aux_sound/auxsound/params.py と同じ書き方)。
共通ファイルの場所は環境変数 TANK_COMMON_DIR で変えられる(既定: このフォルダの隣の tank_common)。
"""
from __future__ import annotations

import json
import os
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]                      # tank_propagation_sound/
COMMON_DIR = Path(os.environ.get("TANK_COMMON_DIR", ROOT.parent / "tank_common"))
COMMON = yaml.safe_load((COMMON_DIR / "vehicle_frame.yaml").read_text(encoding="utf-8"))
_REF = re.compile(r"^@([A-Za-z0-9_.]+)(?:\[(\d+)\])?\s*(?:([+-])\s*([0-9.eE+-]+))?$")

# 旧座標(左履帯の中心が Y 0)→ 共通座標: Y に足す量
LEGACY_Y_SHIFT = None          # common() の定義の後で入れる


def common(path: str):
    node = COMMON
    for k in path.split("."):
        if isinstance(node, dict) and k not in node and "value" in node:
            node = node["value"]                  # {value: {x: ...}} の中へ
        node = node[k]
    if isinstance(node, dict) and "value" in node:
        node = node["value"]
    return node


LEGACY_Y_SHIFT = float(common("legacy_frames.sound_left_track_m.y_shift"))


def _ref(s: str):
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


def resolve(node):
    """yaml の木の中の "@..." をすべて共通ファイルの値にする。"""
    if isinstance(node, str) and node.startswith("@"):
        return resolve(_ref(node))
    if isinstance(node, str) and node.startswith("-@"):          # 符号を反転: "-@track.outer_edge_y"
        return -float(resolve(_ref(node[1:])))
    if isinstance(node, dict):
        return {k: resolve(v) for k, v in node.items()}
    if isinstance(node, list):
        return [resolve(v) for v in node]
    return node


def from_sound_legacy(p):
    """旧座標(左履帯の中心が Y 0、右履帯 -2.822)の点を共通座標へ。"""
    return [float(p[0]), float(p[1]) + LEGACY_Y_SHIFT, float(p[2])]


def common_source(name: str, az: int = 0):
    """tank_hull_model/out/sources.json の音源・乗員の耳の位置(hull_mm / 1000 = 共通座標)。"""
    path = (COMMON_DIR / COMMON["sources_ref"]["file"]).resolve()
    t = json.loads(path.read_text(encoding="utf-8"))["turret"][str(az)]
    rec = t["sources"].get(name) or t["crew_ears"][name]
    return [v / 1000.0 for v in rec["hull_mm"]]
