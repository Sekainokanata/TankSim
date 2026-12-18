"""Bake the hull BEM directivity tables and the source positions for the C++ library.

    python3 tools/bake_hull.py      -> data/hull.json

Reads (never writes) tank_hull_model/bem/tables/directivity.json (A_db, dLw_db) and
tank_hull_model/out/sources.json (hull_mm / 1000 = the vehicle frame of
tank_common/vehicle_frame.yaml). The tables are kept as computed; the completion
for missing turret angles is done at load time by the C++ code, with the same rule as
tools/hull_lookup.py.
"""
import os
import json
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
HM = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_hull_model"


def main():
    d = json.loads((HM / "bem" / "tables" / "directivity.json").read_text(encoding="utf-8"))
    s = json.loads((HM / "out" / "sources.json").read_text(encoding="utf-8"))
    names = d["sources"]
    tables = []
    for key, t in d["data"].items():
        tables.append({"turret_deg": int(key[6:9]), "band_hz": float(key.split("_band")[1]),
                       "mesh_h_m": t["mesh_h_m"], "A_db": [t["A_db"][n] for n in names],
                       "dLw_db": [t["dLw_db"][n] for n in names]})
    pos0 = {n: [v / 1000.0 for v in s["turret"]["0"]["sources"][n]["hull_mm"]] for n in names}
    moves = [n for n in names if s["turret"]["90"]["sources"][n]["hull_mm"] != s["turret"]["0"]["sources"][n]["hull_mm"]]
    out = {"about": "tank_hull_model BEM tables (A = tank / bare rigid ground) baked by tools/bake_hull.py",
           "observation_centre_m": [-1.3, 0.0, 0.0], "az_obs_deg": d["az_obs_deg"], "el_obs_deg": d["el_obs_deg"],
           "bands_hz": d["bands_hz"], "turret_angles_deg": d["turret_angles_deg"], "sources": names,
           "position_m_turret0": [pos0[n] for n in names], "turns_with_turret": [n in moves for n in names],
           "turret_axis_m": [-1.3, 0.0], "tables": tables}
    (HERE / "data" / "hull.json").write_text(json.dumps(out), encoding="utf-8")
    print("wrote data/hull.json:", len(tables), "tables,", len(names), "sources; turning:", moves)


if __name__ == "__main__":
    main()
