"""Run-up WAVs of engine v1 with several exhaust-pipe losses (gas.wall_loss_scale), for
本拠 to compare with videos (review 2026-12-17 v2, item (2)).

    cd /tmp && python3 /mnt/project-files/tank_engine_v1/v1entry/runup_compare.py [4 8 12]

Run-up: 1 s at 800 rpm, 800 -> 2,500 rpm in 12 s, 1 s at 2,500 rpm, load 0.4 throughout
(the same ramp and load as sound/cpp_check/compare.py's ramp WAV). Exhaust only (both muffler
outlets of v1); the other sounds do not change with this setting and are left out so the
difference is easy to hear.

Listeners (all through the other folders' code, which is only called, never changed):
  ext_rear10m : tank_propagation_sound (tprop.render), parked on grass, ears 1.6 m high,
                10 m behind the hull's rear end (hull.rear_x), facing the tank
  ext_side10m : the same, 10 m to the left of the hull centreline at the hull centre, facing it
  int_driver  : tank_interior_sound (isound.paths / isound.render), driver's ears, hatches closed

Output: sound/out/wall_loss_runup/<listener>__wall_loss_<v>.wav (stereo, 48 kHz, 32-bit) on one
scale per listener group (exterior / interior, full scale written in the report), plus
report.json with Leq, the loudest 0.5 s and where it falls (rpm), for each file."""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.io import wavfile

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PROJ = ROOT.parent
sys.path.insert(0, str(ROOT))
from v1entry import engine as V1  # noqa: E402

FS = V1.FS
OUT = ROOT / "sound" / "out" / "wall_loss_runup"
HOLD0, RAMP_S, HOLD1 = 1.0, 12.0, 1.0
LEAD = 1.0   # extra 800 rpm rendered first and cut off, so filter start-up does not land in the WAV
RPM0, RPM1, LOAD = 800.0, 2500.0, 0.4
FULL_SCALE = {"ext": 10.0, "int": 1.0}       # Pa at 1.0. Interior uses 1 Pa, not the interior folder's 400 Pa, because exhaust alone peaks near 0.04 Pa (400 Pa would be -80 dBFS)


def runup():
    n0, n1, n2 = int(HOLD0 * FS), int(RAMP_S * FS), int(HOLD1 * FS)
    return np.concatenate([np.full(n0, RPM0), np.linspace(RPM0, RPM1, n1), np.full(n2, RPM1)])


def exterior(L, R):
    sys.path.insert(0, str(PROJ / "tank_propagation_sound"))
    from tprop import render as TR, sources as TS
    src = TS.engine_from_outlets(L, R, np.zeros_like(L))[:2]          # exhausts only
    a = TR.PAR["atmosphere"]
    cond = TR.Conditions(a["temperature_c"]["value"], a["humidity_rh"]["value"], a["pressure_kpa"]["value"], "grass")
    c = TR.atmos.sound_speed(a["temperature_c"]["value"])
    rear_x = TS.CF.common("hull.rear_x")
    xc = 0.5 * (TS.CF.common("hull.front_x") + rear_x)
    traj = TR.parked(0.0, 0.0)
    lis = {"ext_rear10m": (np.array([rear_x - 10.0, 0.0, 1.6]), 0.0),
           "ext_side10m": (np.array([xc, 10.0, 1.6]), -np.pi / 2)}
    out = {}
    for k, (pos, facing) in lis.items():
        t0 = 12.0 / c
        dur = len(L) / FS - t0
        out[k] = TR.render(src, traj, TR.Listener(pos, facing), cond, t0, dur)
    return out, {k: [round(float(v), 3) for v in p] for k, (p, _) in lis.items()}


def interior(L, R, pos):
    sys.path.insert(0, str(PROJ / "tank_interior_sound"))
    from isound import paths as PA, render as IR, sources as IS
    n = len(L)
    src = [IS.Src("exhaust_L", "ext_ac", L, tuple(pos["exhaust_L"]), group="engine"),
           IS.Src("exhaust_R", "ext_ac", R, tuple(pos["exhaust_R"]), group="engine")]
    crew, _ = IR._crew_positions()
    I = PA.Interior({})
    res = IR.render_positions(src, n, I, {"driver": crew["driver"]})
    return res["driver"][0], [round(float(v), 3) for v in crew["driver"]]


def stats(y, rpm):
    m = np.mean(y ** 2, axis=1)
    w = int(0.5 * FS)
    c = np.convolve(m, np.ones(w) / w, "valid")
    i = int(np.argmax(c))
    k = min(i + w // 2, len(rpm) - 1)
    return {"Leq_dB": round(10 * math.log10(np.mean(m) / 4e-10), 1),
            "Lmax_0.5s_dB": round(10 * math.log10(c[i] / 4e-10), 1),
            "Lmax_at_rpm": int(round(rpm[k])),
            "peak_Pa": round(float(np.max(np.abs(y))), 2)}


def main(values):
    t0 = time.time()
    OUT.mkdir(parents=True, exist_ok=True)
    rpm = runup()
    rpm_full = np.concatenate([np.full(int(LEAD * FS), RPM0), rpm])
    rep = {"note": "v1 exhaust only. 1 s lead-in at 800 rpm rendered and cut off. Run-up 1 s at 800 rpm, 800->2500 rpm in 12 s, 1 s at 2500 rpm, load 0.4. "
                   "Exterior: tank_propagation_sound, grass, ears 1.6 m. Interior: tank_interior_sound, driver, hatches closed.",
           "full_scale_Pa": FULL_SCALE, "files": {}}
    for v in values:
        r = V1.render(rpm_full, LOAD, overrides={"gas.wall_loss_scale": float(v)})
        ext, lis = exterior(r.exhaust_L, r.exhaust_R)
        drv, dpos = interior(r.exhaust_L, r.exhaust_R, r.positions)
        rep["listeners_m"] = dict(lis, int_driver=dpos)
        sides = {"L_1m_dB": round(r.spl_db(r.exhaust_L), 1), "R_1m_dB": round(r.spl_db(r.exhaust_R), 1)}
        for k, y in list(ext.items()) + [("int_driver", drv)]:
            fsk = FULL_SCALE["int" if k.startswith("int") else "ext"]
            name = f"{k}__wall_loss_{v:g}"
            y = y[-len(rpm):]                 # drop the lead-in; every file is the same 14 s, aligned to rpm
            ry = rpm
            st = stats(y, ry)
            st.update(wall_loss_scale=float(v), full_scale_Pa=fsk, clipped=bool(st["peak_Pa"] > fsk), source_1m=sides)
            wavfile.write(OUT / f"{name}.wav", FS, (np.clip(y / fsk, -1, 1) * (2 ** 31 - 1)).astype(np.int32))
            rep["files"][name] = st
            print(name, st, f"{time.time() - t0:.0f} s", flush=True)
    (OUT / "report.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main([float(a) for a in sys.argv[1:]] or [4.0, 8.0, 12.0])
