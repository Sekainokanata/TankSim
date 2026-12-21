"""Where the Python prototypes (tank_common, tank_*_sound, ...) are.

1. The environment variable TANKSND_PY_ROOT, when it is set.
2. The repository layout: ThirdParty/tanksnd next to tools/tank_*.
3. The folder that holds this library, when the prototypes are its siblings.
"""
import os
from pathlib import Path


def _find() -> Path:
    env = os.environ.get("TANKSND_PY_ROOT")
    if env:
        return Path(env)
    lib = Path(__file__).resolve().parents[1]
    candidates = [lib.parents[1] / "tools", lib.parent]
    for c in candidates:
        if (c / "tank_common" / "vehicle_frame.yaml").is_file():
            return c
    raise FileNotFoundError("tank_common/vehicle_frame.yaml not found in "
                            + ", ".join(str(c) for c in candidates) + "; set TANKSND_PY_ROOT")


PY_ROOT = _find()
