"""Python reference for compare.py: the isound scenes (driver, hatches closed) without the weapons.

    python3 sound/vehicle_check/make_reference.py inside  <reference dir> [scene ...]
    python3 sound/vehicle_check/make_reference.py outside <reference dir> [idle|4th|7th ...]

inside:  <scene>.npz (every source, dry), <scene>_driver.npy (ears, Pa), meta.json
outside: out_<scene>.json: Leq per source group at 10 m in front / left / behind (make_full_mix.py)
Needs tools/tank_hull_model/out/stl (cad/build_hull.py writes it).
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
TOOLS = Path(__file__).resolve().parents[2] / "tools"


def inside(ref, only):
    sys.path.insert(0, str(TOOLS / "tank_interior_sound"))
    from isound import paths as PA, render as R, sources as S
    S.weapons = lambda *a, **k: []
    crew = {"driver": R._crew_positions()[0]["driver"]}
    room = PA.Interior({})
    f = ref / "meta.json"
    for name, sc in R._scripts().items():
        if only and name not in only:
            continue
        src, info, n = R.build_sources(name, sc)
        np.savez(ref / f"{name}.npz", **{s.name: s.sig[:n].astype(np.float32) for s in src})
        y, _ = R.render_positions(src, n, room, crew)["driver"]
        np.save(ref / f"{name}_driver.npy", y.astype(np.float32))
        meta = json.loads(f.read_text()) if f.exists() else {}
        meta[name] = {"n": n, "info": info, "script": {k: v for k, v in sc["dt"].items() if k != "note"}}
        f.write_text(json.dumps(meta, default=float, indent=1))
        print(name, flush=True)


def outside(ref, only):
    sys.path.insert(0, str(TOOLS / "tank_propagation_sound"))
    from tprop import render as R, sources as SR
    from dtsound import scenarios as DS
    sys.path.insert(0, str(TOOLS / "tank_engine_v1"))
    from v1entry import engine as V1
    # the scenes and the source groups of tank_propagation_sound/scripts/make_full_mix.py
    DS.SCENARIOS["mix_idle"] = dict(pre=1.5, duration=9.0, throttle=[(0, 0)], pedal=[(0, 0)], gear0=0, note="")
    DS.SCENARIOS["mix_4th"] = DS._cruise(4, 25.0, 9.0, "")
    DS.SCENARIOS["mix_7th"] = DS._cruise(7, 40.0, 9.0, "")
    xc = 0.5 * (SR.CF.common("hull.front_x") + SR.CF.common("hull.rear_x"))
    c = R.atmos.sound_speed(R.PAR["atmosphere"]["temperature_c"]["value"])

    def group(name):
        return ("drivetrain" if name.startswith("dt_") else "track" if name.startswith("track")
                else "engine" if name.startswith(("exhaust", "intake", "valvetrain")) else "aux")
    for scene in only or ("idle", "4th", "7th"):
        sc = DS.SCENARIOS[f"mix_{scene}"]
        dt, inp = SR.drivetrain(f"mix_{scene}")
        n = len(inp["rpm"])
        load = V1.load_from_torque(np.maximum(inp["rpm"], 300.0), inp["T_eng"])
        en, _, _ = SR.engine_v1(n, inp["rpm"], load)
        src = en + SR.track(inp["vx"], "grass") + SR.aux(inp["rpm"] * np.pi / 30) + dt
        for s in src:
            s.sig = np.pad(np.asarray(s.sig, float)[:n], (0, max(0, n - len(s.sig))))
        a = R.PAR["atmosphere"]
        cond = R.Conditions(a["temperature_c"]["value"], a["humidity_rh"]["value"], a["pressure_kpa"]["value"], "grass", [])
        out = {"script": {k: v for k, v in sc.items() if k != "note"}, "ears_db": {}}
        for side, (ux, uy, yaw) in {"front": (1, 0, np.pi), "left": (0, 1, -np.pi / 2), "rear": (-1, 0, 0.0)}.items():
            pos = np.array([xc + 10 * ux, 10 * uy, 1.6])
            y, parts = R.render(src, R.parked(0.0, 0.0), R.Listener(pos, yaw), cond, 2.5 + 10 / c, 4.0, return_parts=True)
            g = {}
            for k, p in parts.items():
                g[group(k)] = g.get(group(k), 0) + p
            lv = {k: [round(10 * np.log10(np.mean(p[:, e] ** 2) / 4e-10 + 1e-30), 2) for e in (0, 1)] for k, p in g.items()}
            lv["all"] = [round(10 * np.log10(np.mean(y[:, e] ** 2) / 4e-10), 2) for e in (0, 1)]
            out["ears_db"][side] = {"pos": pos.tolist(), "yaw_deg": float(np.degrees(yaw)), "left_right": lv}
        (ref / f"out_{scene}.json").write_text(json.dumps(out, default=float, indent=1))
        print(scene, flush=True)


if __name__ == "__main__":
    ref = Path(sys.argv[2])
    ref.mkdir(parents=True, exist_ok=True)
    {"inside": inside, "outside": outside}[sys.argv[1]](ref, sys.argv[3:])
