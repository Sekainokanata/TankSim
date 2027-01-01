"""Checks what the driver's controls and gauges show (UE/TankSim/Source/TankSim/Mechanism/Controls.cpp).

usage: python sim/controls_check/check.py     (after cad/build_rig.py)
"""
from __future__ import annotations

import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / "sim" / "out" / "controls_check"
RIG = json.loads((ROOT / "cad" / "out" / "vehicle" / "rig.json").read_text(encoding="utf-8"))
VALUES = RIG["controls"]


def built() -> Path:
    for args in (["cmake", "-S", str(Path(__file__).parent), "-B", str(BUILD)], ["cmake", "--build", str(BUILD), "--config", "Release"]):
        subprocess.run(args, check=True, stdout=subprocess.DEVNULL)
    return next(p for p in (BUILD / "controls_check", BUILD / "Release" / "controls_check.exe", BUILD / "controls_check.exe") if p.exists())


def run(*states) -> list[dict]:
    text = "".join(f"value {k} {len(v)} {' '.join(map(repr, v))}\n" for k, v in VALUES.items())
    rest = dict(gear=1, steer=0, shifting=0, runs=1, starts=0, throttle=0, hand=0, brake=0, clutch=0, rpm=800, kmh=0, heat=0, water=0, oil=0, handbrake=0, lever_l=0, lever_r=0, visor=0)
    for s in states:
        q = rest | s
        text += "run " + " ".join(str(q[k]) for k in ("seconds", *rest)) + "\n"
    out = subprocess.run([str(EXE)], input=text, capture_output=True, text=True, check=True).stdout.splitlines()
    return [{a: float(b) for a, b in zip(line.split()[::2], line.split()[1::2])} for line in out]


def near(got, want, off=0.02):
    assert abs(got - want) <= off, (got, want)


EXE = built()
stands, goes, left, changes, back, off = run(
    dict(seconds=2), dict(seconds=2, throttle=0.7, clutch=1, rpm=2000, kmh=12, gear=4), dict(seconds=2, steer=1, clutch=1, rpm=2000, kmh=12, gear=4),
    dict(seconds=2, steer=4, clutch=0, shifting=1, gear=5, rpm=2000), dict(seconds=2, gear=-2, hand=0.4, clutch=1, kmh=-5), dict(seconds=7200, gear=0, runs=0, rpm=0, brake=1))
near(stands["pedal_clutch"], 1); near(stands["wheel"], 0); near(stands["needle_oil"], VALUES["oil_idle"][1]); near(stands["needle_temp"], VALUES["water"][0])
near(goes["pedal_gas"], 0.7); near(goes["pedal_clutch"], 0); near(goes["gear_select"], 3); near(goes["direction"], 1); near(goes["needle_rev"], 2000, 2); near(goes["needle_speed"], 12)
assert goes["needle_oil"] > 3.5                              # D 656/23 p. 45
near(left["wheel"], VALUES["wheel_large"][0])
near(changes["wheel"], -VALUES["wheel_small"][0]); near(changes["pedal_clutch"], 0); near(changes["gear_select"], 4)
near(back["direction"], -1); near(back["gear_select"], 1); near(back["pedal_gas"], 0.4); near(back["hand_gas"], 0.4); near(back["needle_speed"], 5)
near(off["direction"], 0); near(off["gear_select"], 1); near(off["pedal_brake"], 1); near(off["pedal_clutch"], 0); near(off["needle_oil"], 0)
assert 20 < off["needle_temp"] < 35

# the hands: levers in their time, the visor from the rest place of the CAD to both ends, and the shields that belong to it
cab, eased, shut, wide = run(dict(seconds=0.15, handbrake=1), dict(seconds=1, handbrake=1, lever_r=0.5), dict(seconds=5, visor=-1), dict(seconds=7, visor=1))
near(cab["hand_brake"], 0.15 / VALUES["lever_time"][0], 0.06); near(eased["hand_brake"], 1); near(eased["lever_R"], 0.5); near(eased["lever_L"], 0); near(eased["open"], 0.5)
near(shut["hand_brake"], 0); near(shut["lever_R"], 0); near(shut["visor_wheel"], VALUES["visor_limits"][0]); near(shut["open"], 0)
near(wide["visor_wheel"], VALUES["visor_limits"][1]); near(wide["open"], 1)
# the heat from outside
cold, = run(dict(seconds=3, rpm=1000, heat=1, water=25, oil=6.5))
near(cold["needle_temp"], 25); near(cold["needle_oil"], 6.5)
# the lever of the starting device: pulled for a cold engine only, back some seconds after it runs
cranks, runs, done, warm = run(dict(seconds=2, runs=0, starts=1, rpm=120, heat=1, water=15), dict(seconds=VALUES["choke_hold"][0] - 1, rpm=900, heat=1, water=18), dict(seconds=3, rpm=900, heat=1, water=20),
                               dict(seconds=2, runs=0, starts=1, rpm=120, heat=1, water=80))
near(cranks["choke"], 1); near(runs["choke"], 1); near(done["choke"], 0); near(warm["choke"], 0)
for q in (stands, goes, left, changes, back, off, cab, eased, shut, wide, cranks):          # within what the rig allows
    for k, v in q.items():
        if k == "open":
            continue
        lo, hi = RIG["limits"][k]
        assert k.startswith("needle") or lo - 1e-6 <= v <= hi + 1e-6, (k, v)
print("controls: all right")
