"""Flat access to params/weapon.yaml (value/unit/status/source per entry)."""
from __future__ import annotations

from pathlib import Path

import os
import sys
import warnings

import yaml

ROOT = Path(__file__).resolve().parents[1]          # tank_weapon_sound/
# 共通座標(2026-12-17)。TANK_COMMON で場所を変えられる。無ければ yaml の value: を使う
COMMON_DIR = Path(os.environ.get("TANK_COMMON", ROOT.parent / "tank_common"))


def _load_vframe():
    try:
        if str(COMMON_DIR) not in sys.path:
            sys.path.insert(0, str(COMMON_DIR))
        import vframe                                  # noqa: E402
        return vframe.load()
    except Exception as e:                             # pragma: no cover
        warnings.warn(f"tank_common/vframe が読めないので weapon.yaml の控えの値を使う: {e}")
        return None


def _num(x):
    if isinstance(x, str):
        try:
            return float(x)
        except ValueError:
            return x
    if isinstance(x, list):
        return [_num(v) for v in x]
    if isinstance(x, dict):
        return {k: _num(v) for k, v in x.items()}
    return x


class Params:
    def __init__(self, path: Path = ROOT / "params" / "weapon.yaml"):
        self.raw = yaml.safe_load(path.read_text(encoding="utf-8"))
        self.resolved = {}            # ref で読み直した値: key -> (控え, 読んだ値)
        self._resolve_refs()

    def _resolve_refs(self):
        """ref: {source: name} は sources.json(砲塔 0°)、ref: {vframe: [keys...]} は
        vehicle_frame.yaml の値で value を置き換える。控えと 1 mm 以上違えば警告する。"""
        frame = None
        for sec, node in self.raw.items():
            if not isinstance(node, dict):
                continue
            for key, ent in node.items():
                if not (isinstance(ent, dict) and "ref" in ent):
                    continue
                frame = frame or _load_vframe()
                if frame is None:
                    return
                ref = ent["ref"]
                if "layout" in ref:           # vehicle_frame の weapon_interior から(layout.sync_positions が読み直す)
                    continue
                if "source" in ref:
                    v = frame.source(ref["source"], int(ref.get("turret", 0)))
                else:
                    v = frame.value(*ref["vframe"])
                v = [round(float(x), 6) for x in v]
                old = _num(ent["value"])
                if max(abs(a - b) for a, b in zip(v, old)) > 1e-3:
                    warnings.warn(f"{sec}.{key}: 控え {old} と共通座標 {v} が違う。共通座標を使う")
                self.resolved[f"{sec}.{key}"] = (old, v)
                ent["value"] = v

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
OS = int(P("common", "oversample"))
P0 = P("common", "p0")
RHO = P("common", "rho_air")
C_AIR = P("common", "c_air")
RHO_C = RHO * C_AIR
GAMMA = P("common", "gamma")
YC = P("common", "vehicle_centre_y")
TEMP_C = P("common", "temp_c")
RH = P("common", "rh")

# 車内の点(positions: の一部と turret_armor の pos)を vehicle_frame の weapon_interior から計算し直す(2026-12-17、2026-12-18 移設)
from . import layout as _layout   # noqa: E402  (P を定義した後に読む)
_layout.sync_positions()
