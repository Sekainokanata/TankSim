"""Python references for the C++ hull directivity lookup (tests/test_hull.cpp).

    python3 tools/ref_hull.py     -> tests/ref/hull.json

Random listener positions, sources and turret angles through tools/hull_lookup.py
(the written-down rule of tank_hull_model/bem/README.md 3), plus the source positions
at a few turret angles.
"""
import os
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / "tools"))
from hull_lookup import Hull  # noqa: E402

F = [5.0, 20.0, 22.0, 25.0, 30.0, 47.0, 100.0, 180.0, 250.0, 300.0, 1000.0, 8000.0]


def main():
    h = Hull()
    rng = np.random.default_rng(5)
    q = []
    for k in range(400):
        si = int(rng.integers(len(h.names)))
        r = float(rng.uniform(3, 300))
        a = float(rng.uniform(-np.pi, np.pi))
        z = float(rng.choice([0.0, 1.6, rng.uniform(-2, 60)]))
        L = [-1.3 + r * np.cos(a), r * np.sin(a), z]
        t = float(rng.choice([0.0, 90.0, 180.0, 270.0, rng.uniform(-400, 400)]))
        b = h.band_db(h.names[si], L, t)
        g = h.gain_db(h.names[si], L, t, F)
        q.append({"src": h.names[si], "L": L, "turret": t, "band": [float(v) for v in b], "gain": [float(v) for v in g]})
    # completed tables at turret 90 band 50 (filled) for one source, as a direct check
    pos = {}
    import json as js
    s = js.loads((Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_hull_model/out/sources.json").read_text(encoding="utf-8"))
    for ta in ("0", "90", "180", "270"):
        pos[ta] = {n: [v / 1000 for v in s["turret"][ta]["sources"][n]["hull_mm"]] for n in ("muzzle", "coax_mg", "exhaust_L")}
    (HERE / "tests" / "ref" / "hull.json").write_text(json.dumps({"f": F, "queries": q, "positions": pos}), encoding="utf-8")
    print("wrote tests/ref/hull.json:", len(q), "queries")


if __name__ == "__main__":
    main()
