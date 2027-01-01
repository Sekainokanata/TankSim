"""Checks the driving model (TigerDrive.cpp) without Unreal, against the CAD and the manuals.

    python cad/build_rig.py cad/out                      (writes out/vehicle/drive.txt)
    cmake -S sim/drive_check -B sim/out && cmake --build sim/out --config Release
    python sim/drive_check/check.py <drive_check program> cad/out/vehicle/drive.txt
"""
from __future__ import annotations

import csv
import json
import io
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "cad"))
from tiger_cad import hull_contact                       # noqa: E402
from tiger_cad import layout as lo                       # noqa: E402

PROGRAM, VALUES = str(Path(sys.argv[1]).resolve()), sys.argv[2]
P = {k: [float(x) for x in v] for k, _, *v in (line.split() for line in Path(VALUES).read_text().splitlines())}
FOLDER = tempfile.TemporaryDirectory()


def write(name: str, values: dict[str, list[float]]) -> str:
    path = Path(FOLDER.name) / name
    path.write_text("".join(f"{k} {len(v)} {' '.join(map(repr, v))}\n" for k, v in values.items()), encoding="utf-8")
    return str(path)


if "hull_spots" not in P:                                # a rig file from before params/hull_contact.yaml
    P.update(hull_contact.values())
    VALUES = write("drive.txt", P)
PITCH_RADIUS = P["pitch"][0] * P["sprocket_teeth"][0] / (2 * np.pi)
RESULTS = []


def run(ground: str, events: str, values: str = "") -> dict[str, np.ndarray]:
    p = subprocess.run([PROGRAM, values or VALUES, ground, *events.split()], capture_output=True, text=True, check=True)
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


def hand_brake():
    """Up a slope, then the engine off and the gears out: the hand brake holds the vehicle, and without it it rolls back."""
    up = "t=0 gear=1 throttle=1 t=20 throttle=0 brake=1 t=23 gear=0 engine=0"
    held, free = (run("slope:20", f"{up} hand={h} t=24 brake=0 t=34 end=1") for h in (1, 0))
    k = np.searchsorted(held["t"], 25)
    creep, back = (abs(r["x"][-1] - r["x"][k]) for r in (held, free))
    return "hand brake on 20 deg, engine off", creep < 0.01 and back > 5, f"creeps {creep * 1000:.1f} mm in 9 s; without it {back:.1f} m back"


def losses():
    """The engine runs out from full speed: friction, fans (clutches out, stage 1, stage 2) and cold oil hold it back as the numbers say; then the idling with them."""
    worst, power, idle = 0, [], []
    for fan, cold in ((0, 0), (1, 0), (2, 0), (0, 80), (1, 80)):
        r = run("flat", f"t=0 fan={fan} cold={cold} t=1 throttle=1 t=8 engine=0 t=20 end=1")
        k = np.searchsorted(r["t"], 8.05)
        rpm = r["rpm"][k:k + 60]
        fans = (P["fan_power"][fan - 1] if fan else 0) * (rpm / P["fan_ref_rpm"][0]) ** 3 / (rpm * np.pi / 30)
        want = P["engine_friction"][0] + P["engine_friction_per_rpm"][0] * rpm + fans + cold
        far = rpm > 300
        worst = max(worst, np.abs(-r["torque"][k:k + 60] / want - 1)[far].max())
        power.append((-r["torque"][k] - P["engine_friction"][0] - P["engine_friction_per_rpm"][0] * rpm[0] - cold) * (rpm[0] * np.pi / 30) * (P["fan_ref_rpm"][0] / rpm[0]) ** 3 / 1000)
        idle.append(run("flat", f"t=0 fan={fan} cold={cold} t=10 end=1")["rpm"][-1])
    ok = worst < 0.01 and abs(power[0]) < 0.3 and abs(power[3]) < 0.3 and min(idle) > 0.97 * max(idle)
    return "fans and cold oil", ok, f"torque within {worst * 100:.2f} %, fans {power[0]:.1f} / {power[1]:.1f} / {power[2]:.1f} kW, idling at {min(idle):.0f} to {max(idle):.0f} rpm"


def lever(gear: int, side: str):
    """Emergency steering (D 656/23 p. 28) on the field: one track braked, the other one runs faster."""
    up = "t=0 gear=1 throttle=1" + "".join(f" t={3 * (g - 1)} gear={g}" for g in range(2, gear + 1))
    r = run("soil:1:flat", f"{up} t=14 lever_{side}=1 t=20 end=1")
    a, b = np.searchsorted(r["t"], (13.8, 19.5))
    braked, other = (r[f"side_{k}"][b] / r["side_l"][a] for k in (side, "r" if side == "l" else "l"))
    rate = r["yaw_rate"][b] * (1 if side == "l" else -1)
    radius = r["speed"][b] / abs(rate)
    return f"emergency lever {side.upper()} in gear {gear}", braked < 0.9 and other > 1.1 and rate > 0.05 and radius < 15, \
        f"braked track {100 * braked:.0f} %, other one {100 * other:.0f} % of the speed before, radius {radius:.0f} m"


def both_levers():
    r = run("flat", "t=0 gear=1 throttle=0.7 t=2.5 gear=2 t=5 gear=3 t=14 throttle=0 lever_l=1 lever_r=1 t=20 end=1")
    k = np.searchsorted(r["t"], 14)
    return "both levers together", r["speed"][-1] < 0.01 and abs(np.degrees(r["yaw"][-1] - r["yaw"][k])) < 1, f"stands after {r['x'][-1] - r['x'][k]:.1f} m, straight"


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


def part_throttle():
    """The driver shifts for the torque he asks for: no stall in a gear that only full throttle would hold."""
    r = run("slope:20", "t=0 hold=1 auto=1 gear=1 throttle=0.6 t=40 end=1")
    return "20 deg with 60 % throttle", r["x"][-1] > 25 and r["speed"][-1] > 0.5, \
        f"at x = {r['x'][-1]:.1f} m after 40 s, {3.6 * r['speed'][-1]:.1f} km/h in gear {r['gear'][-1]:.0f}"


def deep_ruts():
    """Dropped 3 m on the field: the tracks press deep holes, and the vehicle drives out of them."""
    r = run("soil:1:step:14:-3", "t=0 auto=1 gear=1 throttle=1 t=25 end=1")
    deep = max(r[f"sink_{s}{i}"].max() for s in "lr" for i in range(1, 9))
    return "out of its own holes after a drop of 3 m on the field", deep > 0.3 and r["x"][-1] > 40 and r["speed"][-1] > 4, \
        f"holes {1000 * deep:.0f} mm, at x = {r['x'][-1]:.0f} m after 25 s, {3.6 * r['speed'][-1]:.0f} km/h"


def downhill():
    r = run("slope:-20", "t=0 hold=1 auto=1 gear=1 throttle=1 t=25 end=1")
    return "20 deg down with full throttle", r["rpm"].max() < 3000, f"engine at most {r['rpm'].max():.0f} rpm, {r['speed'].max() * 3.6:.1f} km/h"


def at(r, name, t):
    return r[name][np.searchsorted(r["t"], t - 1e-6)]


def traverse():
    out = []
    for throttle in (0, 1):
        r = run("flat", f"t=0 gear=0 throttle={throttle} t=4 traverse=1 t=12 traverse=0 t=14 end=1")
        out.append((at(r, "rpm", 11), np.degrees(at(r, "turret_rate", 11)), np.degrees(at(r, "turret_rate", 13.9))))
    # 6 deg/s, the 60 s per turn of D 656/22, at the 2000 rpm of the traverse sound
    ratio = [rate / rpm * 2000 for rpm, rate, _ in out]
    ok = all(5.7 < x < 6.5 for x in ratio) and all(rest == 0 for *_, rest in out)
    return "turret with the engine", ok, ", ".join(f"{b:.1f} deg/s at {a:.0f} rpm" for a, b, _ in out)


def traverse_clutch():
    r = run("flat", "t=0 throttle=1 t=3 traverse=1 t=6 turret=0 t=14 turret=1 t=18 end=1")
    v = [np.degrees(at(r, "turret_rate", t)) for t in (5.9, 13.9, 17.9)]
    return "turret without its drive", v[1] < 0.02 * v[0] and abs(v[2] / v[0] - 1) < 0.02, \
        f"{v[0]:.1f} deg/s, clutch out {v[1]:.2f}, in again {v[2]:.1f}"


def gun_stop():
    """A lowered gun stops at the air cleaners behind, from both sides; a level one goes round."""
    floor, e = np.degrees(P["gun_floor"]), -5.0
    shut = np.flatnonzero(floor > e)
    out = [np.degrees(run("flat", f"t=0 throttle=1 elevation={x} t=3 traverse={s} t=45 traverse=0 t=46 end=1")["turret"][-1])
           for x, s in ((e, 1), (e, -1), (0, 1))]
    want = (shut[0], shut[-1] - 360)
    return "gun lowered to -5 deg", abs(out[0] - want[0]) < 1.2 and abs(out[1] - want[1]) < 1.2 and out[2] > 230, \
        f"stops at {out[0]:.1f} and {out[1]:.1f} deg (CAD {want[0]} and {want[1]}), level it is at {out[2]:.0f} deg"


def antenna():
    """The gun turns past the antenna both ways: pushed down, never inside the gun, upright again afterwards."""
    low, deep, end, ms = [], [], [], 0
    for sweep in ("8 0 285 140", "8 0 140 400", "2 15 285 140", "8 -2 140 400"):
        p = subprocess.run([PROGRAM, VALUES, "antenna", *sweep.split()], capture_output=True, text=True, check=True)
        r = np.array([line.split() for line in p.stdout.splitlines()], float)
        low.append(r[:, 4].min())
        deep.append(r[:, 5].max())
        end.append(r[-1, 4])
        ms = max(ms, float(p.stderr.split()[2]))
    lean = np.degrees(np.arcsin(low))
    return "antenna under the gun", max(low) < 0.5 and max(deep) < 1e-3 and min(end) > 0.999, \
        f"down to {min(lean):.0f}-{max(lean):.0f} deg over the roof, at most {1000 * max(deep):.1f} mm in the gun, upright after 3 s, {ms:.2f} ms per frame"


def antenna_sway():
    out = []
    for ground, events in (("flat", "t=0 t=5 end=1"), ("flat", "t=0 auto=1 gear=1 throttle=1 t=30 throttle=0 brake=1 t=36 end=1"),
                           ("waves:6:0.6", "t=0 auto=1 gear=1 throttle=1 t=25 end=1"), ("step:14:-1.5", "t=0 auto=1 gear=1 throttle=1 t=20 end=1")):
        r = run(ground, events)
        out.append(np.degrees(np.arcsin(np.hypot(r["antenna_x"], r["antenna_y"]).max())))
    return "antenna on the move", out[0] < 0.01 and all(0.2 < x < 60 for x in out[1:]), \
        "leans at most {:.1f} deg on flat ground with full braking, {:.1f} on waves, {:.1f} after a drop of 1.5 m".format(*out[1:])


def wheel_limit():
    """The track over a lifted wheel must not go through the floor of the sponson."""
    r = run("step:6:0.79", "t=0 gear=1 throttle=1 t=25 end=1")
    past = {(s, i): 1000 * (r[f"rise_{s}{i + 1}"].max() - P["max_travel"][i]) for s in "lr" for i in range(8)}
    (s, i), most = max(past.items(), key=lambda x: x[1])
    return "road wheels at their upper limit", most < 25, f"at most {most:.0f} mm past it ({s}{i + 1}, step of 0.79 m)"


def traverse_slope():
    # the gun is the heavy end: from straight ahead it goes downhill easily, and not uphill where the valves open
    down, up = [run("side:15", f"t=0 throttle=1 brake=1 t=4 traverse={s} t=10 end=1") for s in (-1, 1)]
    a, b, oil = [np.degrees(r["turret"][-1]) for r in (down, up)] + [up["oil"][-1]]
    return "turret on a 15 deg side slope", a < -40 and abs(b) < 5 and oil > P["relief_pressure"][0], \
        f"{a:.0f} deg downhill in 6 s, uphill {b:.1f} deg with {oil / 1e5:.1f} bar at the safety valve"


def soil(kind: int):
    """Depth of the rut under a standing vehicle against Bekker's formula, and the force of making it against its work."""
    name = ("hard", "firm field", "soft ground")[kind]
    # the work in a gear that holds: on soft ground the automatic one goes up and down and the vehicle nods, then the mean sinkage is not enough
    r = run(f"soil:{kind}:flat", "t=0 hold=1 gear=1 t=2 throttle=1 t=5 gear=2 t=8 gear=3 t=40 end=1")
    drives = run(f"soil:{kind}:flat", "t=0 hold=1 auto=1 gear=1 t=2 throttle=1 t=40 end=1")
    k, n, b, l = P["soil_modulus"][kind], P["soil_exponent"][kind], P["track_width"][0], P["patch_length"][0]
    # it is put down with the loads of level hard ground
    sink, load = r["sink_l8"][0], run("flat", "t=0.1 end=1")["load_l8"][0]
    want = (load / (b * l * k)) ** (1 / n)
    late = r["t"] > 35
    work = 2 * b * k / (n + 1) * r["sink_l8"][late].mean() ** (n + 1)
    force = r["compaction"][late].mean()
    ok = abs(sink / want - 1) < 0.03 and 0.95 < force / work < 1.1
    return name, ok, f"ruts {1000 * sink:.0f} mm (formula {1000 * want:.0f}), {force / 1000:.1f} kN to make them, {drives['speed'][drives['t'] > 25].mean() * 3.6:.1f} km/h by itself after 25 s, gears {drives['gear'][drives['t'] > 25].min():.0f} to {drives['gear'][drives['t'] > 25].max():.0f}"


def second_pass():
    # out, back to the start in the same ruts
    r = run("soil:2:flat", "t=0 hold=1 gear=1 throttle=1 t=3 gear=2 t=20 throttle=0 brake=1 t=24 brake=0 gear=-2 throttle=0.7 t=40 end=1")
    k = (r["x"] > 7) & (r["x"] < 12)
    first, back = [r["compaction"][k & c].mean() for c in (r["speed"] > 0.3, r["speed"] < -0.3)]
    return "back in its own ruts", back < 0.5 * first, f"{first / 1000:.1f} kN the first time, {back / 1000:.1f} kN the second"


def pull():
    # uphill the pull of the ground goes over the idler to the sprocket and lifts the last wheels
    r = run("slope:20", "t=0 gear=1 throttle=1 t=30 end=1")
    k = r["t"] > 25
    load = [(r[f"load_l{i}"][k] + r[f"load_r{i}"][k]).mean() for i in range(1, 9)]
    want = P["mass"][0] * 9.81 * np.cos(np.radians(20))
    return "loads on 20 deg uphill", abs(sum(load) / want - 1) < 0.01, "kN " + " ".join(f"{x / 1000:.0f}" for x in load)


def turret_weight():
    r = run("flat", "t=0 throttle=1 t=3 traverse=1 t=26 end=1")
    k = np.searchsorted(r["turret"], np.pi)
    front = [r["load_l1"][i] + r["load_r1"][i] for i in (100, k)]
    lean = np.degrees(r["pitch"][k])
    return "gun to the rear", front[1] < 0.8 * front[0] and lean < -0.3, f"first wheels {front[0] / 1000:.0f} to {front[1] / 1000:.0f} kN, nose up {-lean:.2f} deg"


GROUNDS = ("hard", "field", "soft")
TIPPED = "t=0 brake=1 t=16 end=1"                                                    # it stands, and the ground under its right half falls away
DRIVEN = "t=0 gear=3 throttle=1 t=12 throttle=0 brake=1 t=24 end=1"                   # it drives aslant over the edge of a terrace


def fall(r, height: float, since: float = 0) -> dict[str, float]:
    """What a fall comes to: speeds of the centre of gravity (m/s), energy made (kJ), time until it lies still (s), depth of hull and turret in the ground (m)."""
    k = r["t"] >= since
    t, z = r["t"][k], r["e_height"][k] * 1000 / (P["mass"][0] * 9.81)
    v, there = np.gradient(z, t), (r["e_sum"] - r["e_engine"])[k]
    down = int(v.argmin())
    moves = np.flatnonzero(r["e_motion"][k] > 0.1)
    return {"down": -v[down], "up": v[down:].max(), "free": np.sqrt(2 * 9.81 * height), "made": (there - np.minimum.accumulate(there)).max(),
            "still": t[moves[-1]] - t[down], "deep": r["body_depth"][k].max(), "left": r["body_depth"][-1], "ends": r["up"][-1], "high": z[-1] - z[0]}


def sideways(soil: int, ground: str, height: float):
    """Over the side of a terrace: it lands with less than it fell with, comes to rest and does not sink in."""
    tips = ground == "trap"
    f = fall(run(f"soil:{soil}:" + (f"trap:0.3:{height}" if tips else f"edge:2.5:{height}:{ground}"), TIPPED if tips else DRIVEN), height, 0 if tips else 3)
    fell = P["mass"][0] * 9.81 * height / 1000
    ok = f["made"] < 0.04 * fell and f["up"] < 0.5 * f["free"] and f["still"] < 10 and f["left"] <= 0.3
    return f"{'tips' if tips else f'drives at {ground} deg'} off {height} m, {GROUNDS[soil]}", ok, \
        f"down {f['down']:.1f}, then up {f['up']:.1f} m/s ({100 * f['up'] / f['free']:.0f} % of a free fall), still after {f['still']:.1f} s with up = {f['ends']:.2f}, " \
        f"{1000 * f['left']:.0f} mm in the ground (at most {1000 * f['deep']:.0f}), energy made {f['made']:.0f} of {fell:.0f} kJ"


def as_in_the_game():
    """The same falls over heights that are kept every 0.1 m, as Unreal does: a wall is a slope of 0.1 m."""
    text, ok = [], True
    for soil, ground, height in ((0, "trap:0.3", 1.5), (0, "trap:0.3", 4), (1, "trap:0.3", 4), (0, "edge:2.5", 4)):
        tips = ground.startswith("trap")
        f = fall(run(f"soil:{soil}:grid:{ground}:{height}" + ("" if tips else ":30"), TIPPED if tips else DRIVEN), height, 0 if tips else 3)
        ok &= f["made"] < 0.04 * P["mass"][0] * 9.81 * height / 1000 and f["up"] < 0.5 * f["free"] and f["still"] < 10 and f["left"] <= 0.3
        text.append(f"{GROUNDS[soil]} {height} m up {f['up']:.1f} m/s, still after {f['still']:.1f} s, made {f['made']:.0f} kJ")
    return "falls over heights on a grid", ok, "; ".join(text)


def mirrored():
    """To the left as to the right, once what differs between the sides of the vehicle is made the same."""
    even = dict(P, pivot_x_right=P["pivot_x_left"], turret_offset=[P["turret_offset"][0], 0.0])
    even["main_per_side"] = [P["main_per_side"][0]] * 2
    even["support_per_side"] = [P["support_per_side"][0], -P["support_per_side"][0]]
    even["steer_ratio"] = [0.0] + P["steer_ratio"][1:]
    spots = np.array(P["turret_spots"]).reshape(-1, 5)
    round_ = 6                                           # of them are even anyway: the edge round the rear
    spots[round_:, 1] = [0.8, -0.8, 0.8, 0.8, -0.8, -0.8, 0.4, 0, -0.4, 0, 0.5, -0.5, 0]
    even["turret_spots"] = spots.ravel().tolist()
    path = write("even.txt", even)
    off = []
    for height, until in ((1.5, 10), (4, 1.2)):          # a vehicle that rolls over balances on an edge for a moment: there the smallest rounding decides how it rocks
        a, b = (run(f"soil:0:{kind}:0.3:{height}", f"t=0 brake=1 t={until} end=1", path) for kind in ("trap", "trapl"))
        off.append(1000 * max(np.abs(a["z"] - b["z"]).max(), np.abs(a["y"] + b["y"]).max()))
    return "falls to the left as to the right", max(off) < 1, f"{off[0]:.4f} mm apart off 1.5 m until it lies still, {off[1]:.4f} off 4 m until it lands"


def finer():
    """Half the step gives the same fall."""
    text, ok = [], True
    for soil, height in ((0, 1.5), (0, 4), (1, 4)):
        a, b = (fall(run(f"soil:{soil}:trap:0.3:{height}", f"t=0 step={s} brake=1 t=16 end=1"), height) for s in (0.5, 0.25))
        ok &= abs(a["up"] - b["up"]) < 0.15 * a["free"] and abs(a["ends"] - b["ends"]) < 0.1 and abs(a["high"] - b["high"]) < 0.3
        text.append(f"{GROUNDS[soil]} {height} m: up {a['up']:.2f} / {b['up']:.2f} m/s, ends {a['high']:.2f} / {b['high']:.2f} m lower")
    return "fall with half the step", ok, "; ".join(text)


def straight():
    """Put down from above, upright: springs, stops and dampers alone."""
    text, ok = [], True
    for soil in (0, 1):
        for height in (0.5, 1, 2, 4):
            f = fall(run(f"soil:{soil}:drop:{height}", "t=0 brake=1 t=10 end=1"), height)
            ok &= f["up"] < 0.65 * f["free"] and f["made"] < 0.02 * P["mass"][0] * 9.81 * height / 1000 and f["ends"] > 0.999 and f["still"] < 5
            text.append(f"{GROUNDS[soil]} {height} m {f['up']:.1f}")
    return "dropped upright", ok, "up again with m/s: " + ", ".join(text)


def no_body():
    """Without the spots (an older rig file) it still drives."""
    path = write("bare.txt", {k: v for k, v in P.items() if not k.startswith(("hull_spots", "track_spots", "turret_spots", "spot_", "lean_"))})
    r, q = (run("step:6:0.5", "t=0 gear=1 throttle=1 t=20 end=1", v) for v in (path, VALUES))
    return "without hull contact in the values", abs(r["x"][-1] - q["x"][-1]) < 0.05, f"over a step of 0.5 m to x = {r['x'][-1]:.2f} m, with it {q['x'][-1]:.2f}"


def wall(name: str):
    """Force of the soil on the side of a track against the slip-line sums of sim/track_side, without and with the soil heaped up there. Nothing is fitted."""
    case = json.loads((Path(__file__).resolve().parents[2] / "sim/track_side/data/side.json").read_text(encoding="utf-8"))[name]
    kind = {"field": 1, "soft": 2}[name.split()[0]]
    ways = (0.05, 0.1, 0.2, 0.4, 0.8)
    out = subprocess.run([PROGRAM, VALUES, "wall", str(kind), str(case["depth_m"]), "0.8", "80"], capture_output=True, text=True, check=True).stdout
    rows = np.array([line.split() for line in out.splitlines()], float)
    at = [round(w / 0.01) - 1 for w in ways]
    want = np.array([case["cases"][f"0_{w:g}"]["ahead_N"] for w in ways])
    bare, heaped = rows[at, 2], rows[at, 3]
    off = [np.exp(np.abs(np.log(want / f)).mean()) for f in (bare, heaped)]
    ok = off[1] < off[0] and (rows[:, 4] == rows[:, 2]).all() and (np.diff(rows[:, 3]) > -1).all()
    return (f"soil beside a track, {name} mm", ok, f"kN/m without the heap {bare[0] / 1000:.1f}, with it " + " ".join(f"{x / 1000:.1f}" for x in heaped)
            + ", sum " + " ".join(f"{x / 1000:.1f}" for x in want) + f"; off by a factor of {off[0]:.2f} / {off[1]:.2f} in the mean")


def soft_turns(kind: int):
    """It keeps turning in every gear in which it can go on that ground."""
    at, text, ok = [0, 2.5, 4.5, 7], [], True
    for gear in range(1, 5):
        for steer in (1, 2):
            start = at[gear - 1] + 5
            up = " ".join(f"t={at[g - 1]} gear={g}" for g in range(1, gear + 1))
            r = run(f"soil:{kind}:flat", f"t=0 hold=1 throttle=1 {up} t={start} steer={steer} t={start + 12} end=1")
            k = r["t"] > start + 4
            ok &= r["speed"][k].min() > 0.3 * r["speed"][k].mean() > 0 and r["yaw_rate"][k].min() > 0
            text.append(f"{abs(r['speed'][k].mean() / r['yaw_rate'][k].mean()):.1f}")
    return f"turns on {GROUNDS[kind]}", ok, "radius in gears 1 to 4, large and small, m: " + " ".join(text)


def soft_side():
    """Across a slope and after a turn (once it has rocked itself out): no creeping where it stands, no shaking where it drives."""
    text, ok = [], True
    for kind in (1, 2):
        stands = run(f"soil:{kind}:side:20", "t=0 brake=1 t=20 end=1")
        drives = run(f"soil:{kind}:side:15", "t=0 hold=1 auto=1 gear=1 throttle=1 t=25 end=1")
        turned = run(f"soil:{kind}:flat", "t=0 hold=1 gear=1 throttle=1 t=6 steer=2 t=12 throttle=0 brake=1 steer=0 t=40 end=1")
        creep = [1000 * max(np.ptp(r[a][r["t"] > r["t"][-1] - 8]) for a in "xy") for r in (stands, turned)]
        shake = np.degrees(drives["yaw_rate"][drives["t"] > 20].std())
        ok &= max(creep) < 1 and shake < 0.2
        text.append(f"{GROUNDS[kind]}: in 8 s on 20 deg {creep[0]:.2f} mm, after a turn {creep[1]:.2f} mm, yaw rate across 15 deg +-{shake:.3f} deg/s")
    return "soil beside the tracks at rest", ok, "; ".join(text)


def along_its_own_ruts():
    """Straight on, and back in its own ruts: the soil beside them pushes it nowhere."""
    text, ok = [], True
    for kind in (1, 2):
        r = run(f"soil:{kind}:flat", "t=0 hold=1 gear=1 throttle=1 t=3 gear=2 t=14 throttle=0 brake=1 t=18 brake=0 gear=-2 throttle=0.7 t=28 end=1")
        ok &= np.abs(r["y"]).max() < 0.02 and np.degrees(np.abs(r["yaw_rate"]).max()) < 0.1
        text.append(f"{GROUNDS[kind]} {1000 * np.abs(r['y']).max():.1f} mm aside, at most {np.degrees(np.abs(r['yaw_rate']).max()):.3f} deg/s")
    return "straight on and back in its ruts", ok, "; ".join(text)


if __name__ == "__main__":
    falls = [(s, g, h) for s in (0, 1) for g, h in (("trap", 1.5), ("trap", 2), ("trap", 3), ("trap", 4), ("trap", 5), (10, 4), (30, 1.5), (30, 4))]
    jobs = [*(lambda a=a: sideways(*a) for a in falls), as_in_the_game, mirrored, finer, straight, no_body, *(lambda n=n: wall(n) for n in ("field 20", "field 39", "field 80", "soft 80", "soft 153", "soft 250")), lambda: soft_turns(1), lambda: soft_turns(2), soft_side, along_its_own_ruts, losses, hand_brake, lambda: lever(1, "l"), lambda: lever(3, "r"), both_levers, belt, rest, top, neutral, step, one_side, shot, gentle, hill_start, part_throttle, downhill, traverse, traverse_clutch, gun_stop, antenna, antenna_sway, wheel_limit, traverse_slope, turret_weight, lambda: soil(1), lambda: soil(2), second_pass, pull, deep_ruts, lambda: slope(20, True), lambda: slope(35, False), lambda: slope(30, True)]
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
