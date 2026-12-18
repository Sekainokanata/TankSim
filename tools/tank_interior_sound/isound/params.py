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
def _raw():
    return yaml.safe_load((ROOT / "params" / "interior.yaml").read_text())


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
