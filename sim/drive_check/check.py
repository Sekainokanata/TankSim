"""Checks the driving model (TigerDrive.cpp) without Unreal, against the CAD and the manuals.

    python cad/build_rig.py cad/out                      (writes out/vehicle/drive.txt)
    cmake -S sim/drive_check -B sim/out && cmake --build sim/out --config Release
    python sim/drive_check/check.py <drive_check program> cad/out/vehicle/drive.txt
"""
from __future__ import annotations

import csv
import io
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "cad"))
from tiger_cad import layout as lo                       # noqa: E402

PROGRAM, VALUES = str(Path(sys.argv[1]).resolve()), sys.argv[2]
P = {k: [float(x) for x in v] for k, _, *v in (line.split() for line in Path(VALUES).read_text().splitlines())}
PITCH_RADIUS = P["pitch"][0] * P["sprocket_teeth"][0] / (2 * np.pi)
RESULTS = []


def run(ground: str, events: str) -> dict[str, np.ndarray]:
    p = subprocess.run([PROGRAM, VALUES, ground, *events.split()], capture_output=True, text=True, check=True)
    rows = list(csv.reader(io.StringIO(p.stdout)))
    data = np.array(rows[1:], float)
    assert np.isfinite(data).all()
    r = dict(zip(rows[0], data.T))
    r["cost"] = [float(p.stderr.split("motion ")[1].split()[0]), float(p.stderr.split("both tracks ")[1].split()[0])]
    assert r["track_ok"].all(), "track shape not found"
    return r


def say(name: str, ok, text: str) -> None:
    RESULTS.append(bool(ok))
    print(f"{'ok  ' if ok else 'FAIL'} {name}: {text}")


def belt():
    travel = [0, 0.25, 0.5, 0.75, 7.3, -3.6]
    p = subprocess.run([PROGRAM, VALUES, "belt", *map(str, travel)], capture_output=True, text=True, check=True)
    worst = 0
    for t, line in zip(travel, p.stdout.splitlines()):
        got = np.array(line.split(), float).reshape(-1, 2)[:-1] * 1000
        want = np.roll(lo.track_phase(t - np.floor(t))[:len(got)], -int(np.floor(t)), axis=0)
        worst = max(worst, np.abs(got - want).max())
    return "track against the CAD", worst < 0.05, f"largest difference of a pin {worst:.4f} mm"


def rest():
    r = run("flat", "t=0 t=5 end=1")
    move = max(np.abs(r[k]).max() for k in ("x", "z", "rise_l1", "rise_l8"))
    return "standing on flat ground", move < 1e-4, f"moves {move * 1000:.4f} mm in 5 s, loads {r['load_l1'][-1]:.0f} to {r['load_l8'][-1]:.0f} N"


def top():
    r = run("flat", "t=0 gear=1 throttle=1 t=2.5 gear=2 t=4.5 gear=3 t=7 gear=4 t=10 gear=5 t=14 gear=6 t=20 gear=7 t=32 gear=8 "
            "t=65 throttle=0 brake=1 t=73 end=1")
    v = r["speed"].max() * 3.6
    t20 = r["t"][np.argmax(r["speed"] > 20 / 3.6)]
    at = np.searchsorted(r["t"], 65)
    stop = r["x"].max() - r["x"][at]
    ratio = r["rpm"][at - 5] / (30 / np.pi) / r["side_l"][at - 5]
    exact = P["gear_ratio"][12] * sum(P["main_per_side"])
    say("8th gear, crank over sprocket", abs(ratio / exact - 1) < 1e-4, f"{ratio:.4f}, CAD {exact:.4f}")
    say("cost", True, f"{r['cost'][0]:.2f} ms motion, {r['cost'][1]:.2f} ms tracks per frame at 60 Hz")
    # Tiger 131 at 2600 rpm (governor); the manual gives 45.4 km/h at 3000 rpm
    return "top speed", 37 < v < 41, f"{v:.1f} km/h, 20 km/h after {t20:.0f} s, full braking {stop:.1f} m, nose down {np.degrees(r['pitch'].max()):.1f} deg"


def turning(gear: int, steer: int):
    at = [0, 2.5, 4.5, 7, 10, 14, 20, 32]
    start = at[gear - 1] + 6
    up = " ".join(f"t={at[g - 1]} gear={g}" for g in range(1, gear + 1))
    r = run("flat", f"t=0 throttle=1 {up} t={start} steer={steer} t={start + 12} end=1")
    late = r["t"] > start + 7
    measured = abs(r["speed"][late].mean() / r["yaw_rate"][late].mean())
    a, b = r["side_l"][late].mean(), r["side_r"][late].mean()
    return gear, steer, P["track_y"][0] * abs((a + b) / (a - b)), measured


def neutral():
    out = []
    for s in (2, 4):
        r = run("flat", f"t=0 throttle=0.6 steer={s} t=12 end=1")
        out.append(np.degrees(r["yaw_rate"][-1]))
    return "neutral turn", out[0] > 4 and abs(sum(out)) < 0.2, f"{out[0]:.1f} deg/s to the left, {out[1]:.1f} to the right"


def slope(angle: int, climbs: bool):
    r = run(f"slope:{angle}", "t=0 gear=1 throttle=1 t=40 throttle=0 brake=1 t=45 end=1")
    up = r["z"].max()
    slip = abs(r["x"][-1] - r["x"][np.searchsorted(r["t"], 43)])
    return f"slope {angle} deg", (up > 5) == climbs and (not climbs or slip < 0.01), f"climbs {up:.1f} m, on the brake creeps {slip * 1000:.1f} mm in 2 s"


def step():
    # the manual: climbs 0.79 m
    r = run("step:6:0.79", "t=0 gear=1 throttle=1 t=25 end=1")
    return "step 0.79 m", r["x"][-1] > 11 and abs(r["z"][-1] - 0.79) < 0.02, f"at x = {r['x'][-1]:.1f} m, nose up {np.degrees(-r['pitch'].min()):.0f} deg"


def one_side():
    r = run("one:8:1.5:0.15", "t=0 gear=1 throttle=0.6 t=2.5 gear=2 t=20 end=1")
    used = r["rise_l3"].max() - r["rise_l3"].min()
    return "bump under the left track", used > 0.08 and r["track_ok"].all(), \
        f"third wheel moves {used * 1000:.0f} mm, hull rolls {np.degrees(np.abs(r['roll']).max()):.1f} deg, right wheel {np.ptp(r['rise_r3']) * 1000:.0f} mm"


def shot():
    r = run("flat", "t=1 fire=1 t=6 end=1")
    return "shot", np.degrees(-r["pitch"].min()) > 0.2 and abs(r["pitch"][-1]) < 1e-3, \
        f"nose rises {np.degrees(-r['pitch'].min()):.2f} deg, rolls back {-r['x'].min() * 1000:.0f} mm"


def gentle():
    r = run("flat", "t=0 hold=1 auto=1 gear=1 throttle=0.2 t=8 end=1")
    return "moving off with little throttle", r["x"][-1] > 1.5, f"{r['x'][-1]:.1f} m in 8 s"


def hill_start():
    r = run("slope:20", "t=0 hold=1 auto=1 gear=1 throttle=1 t=20 throttle=0 t=27 throttle=0.7 t=35 end=1")
    at = [np.searchsorted(r["t"], t) for t in (22, 26.9, 34.9)]
    x = r["x"][at]
    return "stop and start on 20 deg by itself", abs(x[1] - x[0]) < 0.05 and x[2] > x[1] + 2 and x[0] > 13, \
        f"at x = {x[0]:.1f} m rolls {1000 * (x[1] - x[0]):.0f} mm in 5 s, then {x[2] - x[1]:.1f} m in 8 s in gear {r['gear'][-1]:.0f}"


def downhill():
    r = run("slope:-20", "t=0 hold=1 auto=1 gear=1 throttle=1 t=25 end=1")
    return "20 deg down with full throttle", r["rpm"].max() < 3000, f"engine at most {r['rpm'].max():.0f} rpm, {r['speed'].max() * 3.6:.1f} km/h"


if __name__ == "__main__":
    jobs = [belt, rest, top, neutral, step, one_side, shot, gentle, hill_start, downhill, lambda: slope(20, True), lambda: slope(35, False), lambda: slope(30, True)]
    turns = [(g, s) for g in range(1, 9) for s in (1, 2)]
    with ThreadPoolExecutor(3) as pool:
        for r in pool.map(lambda f: f(), jobs):
            say(*r)
        print("turning radius to the middle of the vehicle, m (gears / with the slip of the tracks)")
        rows = list(pool.map(lambda a: turning(*a), turns))
    for g in range(1, 9):
        c, b = [next(x for x in rows if x[:2] == (g, s)) for s in (1, 2)]
        print(f"  gear {g}: large {c[2]:6.1f} / {c[3]:6.1f}   small {b[2]:5.1f} / {b[3]:5.1f}")
    # D 656/23, rounded there: large 11 to 173 m, small 3.5 to 57 m
    ends = [next(x for x in rows if x[:2] == k)[2] for k in ((1, 1), (8, 1), (1, 2), (8, 2))]
    say("turning radii against the manual", all(b - r - 0.04 * b < a < b + r + 0.04 * b for a, b, r in
                                                   zip(ends, (11, 173, 3.5, 57), (0.5, 0.5, 0.05, 0.5))), " ".join(f"{x:.1f}" for x in ends))
    sys.exit(0 if all(RESULTS) else 1)
