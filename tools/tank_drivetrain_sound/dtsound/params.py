"""Flat access to params/drivetrain.yaml and params/gear_teeth.yaml."""
from __future__ import annotations

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]          # tank_drivetrain_sound/
FS = 48000
RHO_C = 413.0          # air, 20 °C
C_AIR = 343.0
G = 9.81


def _val(node):
    v = node["value"] if isinstance(node, dict) and "value" in node else node
    if isinstance(v, str):
        try:
            return float(v)            # PyYAML reads 8.0e6 as a string
        except ValueError:
            return v
    if isinstance(v, list):
        return [float(x) if isinstance(x, str) and x.replace('.', '', 1).replace('e', '', 1).replace('-', '').isdigit() else x for x in v]
    return v


class Params:
    def __init__(self, path: Path = ROOT / "params" / "drivetrain.yaml"):
        self.raw = yaml.safe_load(path.read_text(encoding="utf-8"))

    def __call__(self, *keys):
        node = self.raw
        for k in keys:
            node = node[k]
        return _val(node)


P = Params()
TEETH = yaml.safe_load((ROOT / "params" / "gear_teeth.yaml").read_text(encoding="utf-8"))
