"""Python reference renders for the intake / start-to-idle port.

    python3 tools/ref_estart.py   -> tests/ref/estart_<scene>.json, estart_uniforms_<seed>.json

Runs the scenarios of tank_track_sound/engine_start (read only) and stores,
per scene: decimated traces (rpm, starter rpm, plenum, throttle) every 48
samples, the cylinder events, the throttle reflection the prototype used,
and per stem (each carburettor, hiss, starter, stand-ins) at 1 m: RMS and
third-octave levels, plus one sample-exact window of the deterministic
stems (carburettors, exhaust stand-in).
"""
import json
import sys
from pathlib import Path

import numpy as np
from pyroot import PY_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
ES = PY_ROOT / "tank_track_sound/engine_start"
sys.path.insert(0, str(ES))
sys.path.insert(0, str(HERE / "tools"))

from estart import acoustics as A  # noqa: E402
from estart import model as M  # noqa: E402
from estart import scenarios as S  # noqa: E402
from sigstats import stats  # noqa: E402

FS = M.FS
OUT = HERE / "tests" / "ref"
DEC = 48
WIN = 4096


def per_carb(r):
    """acoustics.intake_sound split per carburettor, dist 1 m, no hiss."""
    mth = r["mdot_throttle"]
    n = mth.shape[0]
    u = A.hp(mth / A.RHO, 15.0)
    L1, L2 = M.IN["duct_length"], M.IN["outlet_length"]
    d1, d2 = max(int(L1 / A.C * FS), 2), max(int(L2 / A.C * FS), 2)
    Ar = np.pi * M.IN["duct_diameter"] ** 2 / 4
    f_box = A.C / (2 * np.pi) * np.sqrt(Ar / (M.IN["cleaner_volume"] * (L2 + 0.03)))
    r_closed = 0.92 - 0.3 * float(np.mean(np.clip(r["throttle"], 0, 1)))
    outs = []
    for k in range(4):
        a = A._tube(np.ascontiguousarray(u[:, k]), d1, r_closed, 0.55, 0.995)
        b = A.lp(a, max(f_box * 3, 200.0), 1) * 0.7 + A.lp(a, f_box, 2) * 0.3
        c = A._tube(np.ascontiguousarray(b), d2, 0.5, 0.45, 0.995)
        outs.append(A.RHO / (4 * np.pi) * np.gradient(c) * FS)
    total, hiss = A.intake_sound(r, dist=1.0)
    return outs, hiss, r_closed


def scene(name):
    if name == "electric":
        r, ev, st = S.electric(); seed = 4; kind = "electric"
        starter = A.electric_starter_sound(r, ev, dist=1.0)
    elif name == "inertia":
        r, ev, st = S.inertia(); seed = 7; kind = "inertia"
        starter = A.inertia_starter_sound(r, ev, dist=1.0)
    elif name == "idle":
        r = S.idle(dur=14.0); ev = {}; seed = 9; kind = "electric"; starter = None
    else:
        r = S.idle(blip=True, dur=9.0); ev = {}; seed = 9; kind = "electric"; starter = None
    carbs, hiss, r_closed = per_carb(r)
    exh = A.exhaust_standin(r, dist=1.0)
    ticks = A.valvetrain_ticks(r, dist=1.0)
    n = len(r["rpm"])
    w0 = n // 2 if name != "inertia" else int(50 * FS)      # the engine runs
    stems = {f"carb{k + 1}": c for k, c in enumerate(carbs)}
    stems.update({"hiss": hiss, "exhaust_standin": exh, "valvetrain_standin": ticks})
    if starter is not None:
        stems["starter"] = starter
    # windows of 1 s for the starter (event-heavy) are judged over the whole scene
    out = {
        "scene": name, "seed": seed, "starter_kind": kind, "n": n, "r_closed": r_closed,
        "events_cmd": {k: [int(v) for v in vs] for k, vs in ev.items()},
        "trace_every": DEC,
        "rpm": r["rpm"][::DEC].tolist(), "starter_rpm": r["starter_rpm"][::DEC].tolist(),
        "plenum_kPa": (r["p_plenum"].mean(1)[::DEC] / 1000).tolist(), "throttle": r["throttle"][::DEC].tolist(),
        "ev_sample": r["ev_sample"].tolist(), "ev_cyl": r["ev_cyl"].tolist(), "ev_fired": r["ev_fired"].tolist(),
        "max_cyl_pressure_bar": float(r["p_cyl"].max() / 1e5),
        "stems": {k: stats(v) for k, v in stems.items()},
        "window_start": w0,
        "windows": {k: stems[k][w0:w0 + WIN].tolist() for k in ("carb1", "carb3", "exhaust_standin")},
    }
    (OUT / f"estart_{name}.json").write_text(json.dumps(out), encoding="utf-8")
    u = np.random.default_rng(seed).random(5000)
    (OUT / f"estart_uniforms_{seed}.json").write_text(json.dumps(u.tolist()), encoding="utf-8")
    print(name, "n", n, "first fired", next((s for s, f in zip(r["ev_sample"], r["ev_fired"]) if f), None),
          "peak rpm", round(float(r["rpm"].max())), "r_closed", round(r_closed, 4))


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    for s in (sys.argv[1:] or ["electric", "inertia", "idle", "blip"]):
        scene(s)
