"""Bake the weapon parameters for the C++ library.

    python3 tools/bake_weapons.py      -> data/weapons.json

Reads (never writes) tank_weapon_sound: params/weapon.yaml as wsound.params resolves it
(positions from tank_common), plus the decimation filter of wsound.dsp.bl_event
(scipy.signal.resample_poly, up 1, down = common.oversample, Kaiser beta 10: firwin of
2 * 10 * os + 1 taps), so the C++ band-limited events are the Python ones.
"""
import os
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
WS = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_weapon_sound"


def main():
    sys.path.insert(0, str(WS))
    sys.dont_write_bytecode = True
    from scipy.signal import firwin
    from wsound.params import P, OS, _num
    from wsound import blast
    half = 10 * OS
    h = firwin(2 * half + 1, 1.0 / OS, window=("kaiser", 10.0))
    out = {"about": "tank_weapon_sound params/weapon.yaml (as wsound.params resolves it), baked by tools/bake_weapons.py",
           "params": _num(P.raw),
           "check": {a: blast.energy_budget(a) for a in P.raw["ammo"]},
           "bl_event": {"oversample": OS, "fir": [float(v) for v in h], "fir_centre": half,
                        "note": "y[n] = sum_j fir[j] x_os[os*n + centre - j] (resample_poly with up 1)"}}
    (HERE / "data" / "weapons.json").write_text(json.dumps(out, ensure_ascii=False, default=str), encoding="utf-8")
    print("wrote data/weapons.json", len(h), "taps")


if __name__ == "__main__":
    main()
