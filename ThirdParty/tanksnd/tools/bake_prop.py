"""Bake the outdoor propagation parameters into JSON for the C++ library.

    python3 tools/bake_prop.py      -> data/propagation.json

Reads (never writes) <PY_ROOT>/tank_propagation_sound/ (tprop.render.PAR,
the hull and turret screening boxes as render.py builds them). The C++ side
(PropagationParams::load) reads params.*; the raw yaml with status / source is
kept under "yaml" for reference.
"""
import json
import sys
from pathlib import Path

import numpy as np
from pyroot import PY_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
TP = PY_ROOT / "tank_propagation_sound"
sys.path.insert(0, str(TP))

from tprop import render as R  # noqa: E402


def val(x):
    return x["value"] if isinstance(x, dict) and "value" in x else x


def conv(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    return str(o)


def main():
    P = R.PAR
    grounds = {k: {"sigma": v["sigma"], "layer_m": v["layer_m"]} for k, v in P["grounds"].items()}
    dirs = {}
    for k, v in P["directivity"].items():
        d = {"kind": v["kind"]}
        if v["kind"] != "omni":
            d.update(radius_m=float(v["radius_m"]), floor_db=float(v["floor_db"]), axis=[float(a) for a in v["axis"]])
        dirs[k] = d
    names = ("hull_box", "turret_box")
    boxes = {n: {"x": [float(lo[0]), float(hi[0])], "y": [float(lo[1]), float(hi[1])], "z": [float(lo[2]), float(hi[2])]}
             for n, (lo, hi) in zip(names, R.BOXES)}
    boxes["max_attenuation_db"] = float(R.MAX_DB)
    atm = {k: float(val(P["atmosphere"][k])) for k in ("temperature_c", "humidity_rh", "pressure_kpa")}
    out = {
        "about": "tank_propagation_sound/tprop PAR baked by tools/bake_prop.py",
        "params": {"grounds": grounds, "directivity": dirs, "hull_screen": boxes, "atmosphere": atm,
                   "terrain": {k: float(val(v)) for k, v in P["terrain"].items()},
                   "listener_head_radius_m": float(val(P["listener"]["head_radius"])),
                   "fft": int(R.NFFT), "hop": int(R.HOP), "fs": int(R.FS)},
        "yaml": P,
    }
    assert R.FS == 48000 and R.HOP == 256 and R.NFFT == 2048 and R.PRE == 128
    (HERE / "data" / "propagation.json").write_text(json.dumps(out, default=conv, ensure_ascii=False, indent=1), encoding="utf-8")
    print("wrote data/propagation.json")


if __name__ == "__main__":
    main()
