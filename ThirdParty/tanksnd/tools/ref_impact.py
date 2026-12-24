"""Reference values for tests/test_impact.cpp, from tank_weapon_sound wsound/impact.py (read only).

    python3 tools/ref_impact.py        -> tests/ref/impact.json
"""
import json
import sys
from pathlib import Path

import numpy as np
from pyroot import PY_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parents[1]


def main():
    sys.path.insert(0, str(PY_ROOT / "tank_weapon_sound"))
    sys.dont_write_bytecode = True
    from wsound import impact
    from wsound.params import FS, P
    mg = {"calibre": P("mg34", "bullet_d"), "length": P("mg34", "bullet_length"), "mass": P("mg34", "bullet_mass"),
          "twist": P("impact", "twist_mg"), "v0": P("mg34", "v0")}

    def shell(name):
        a = P.raw["ammo"][name]
        return {"calibre": P("gun", "calibre"), "length": a["length"]["value"], "mass": a["projectile_mass"]["value"],
                "twist": P("impact", "twist_gun"), "v0": a["v0"]["value"]}
    n, density = 4800, P("impact", "soil_density")
    out = {"fs": FS, "bursts": [], "blows": [], "whines": []}
    for ammo in ("Sprgr", "Pzgr39"):
        for depth in (0.0, 0.1, 1.0, 4.0):
            for r in (50, 300, 1500):
                _, pk, T = impact.burst(ammo, depth, r)
                out["bursts"].append({"ammo": ammo, "depth": depth, "r": r, "peak": pk, "T": T})
    for ammo, soil, speed, stop, volume, energy in (("Pzgr39", 1, 640, 0.012, 0.05, 2.5e5), ("Pzgr39", 0, 640, 0.004, 0.01, 2e5),
                                                    ("Sprgr", 2, 450, 2e-4, 0.13, 3e5), ("sS", 1, 420, 0.003, 1.2e-4, 60)):
        s = mg if ammo == "sS" else shell(ammo)
        e = impact.entry(s["calibre"], s["length"], speed, stop, soil == 0, n)
        d = impact.soil(volume, energy, density[soil], n)
        out["blows"].append({"ammo": ammo, "soil": soil, "speed": speed, "stop": stop, "thrown": volume, "energy": energy,
                             "entry": [float(e.max()), float(e.min()), float((e ** 2).sum())],
                             "dome": [float(d.max()), float(d.min()), float((d ** 2).sum())]})
    for ammo, v, to in (("sS", (300, 0, 60), (-400, 10, 1)), ("Pzgr39", (420, 30, 60), (-600, 0, 1)), ("Pzgr39", (100, 300, 40), (-300, -100, 1))):
        s = mg if ammo == "sS" else shell(ammo)
        y, info = impact.ricochet(s["calibre"], s["length"], s["mass"], s["twist"], s["v0"], v, to, 0.8)
        out["whines"].append({"ammo": ammo, "leaves": v, "to_listener": to, **info,
                              "rms": [float(np.sqrt((y[k:k + 4800] ** 2).mean())) for k in range(0, len(y), 4800)]})
    (HERE / "tests" / "ref" / "impact.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
