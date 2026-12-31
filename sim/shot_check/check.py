"""Checks the shots against the firing table and the measurements: python sim/shot_check/check.py <shot_check program>"""
from __future__ import annotations

import csv
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
VALUES = HERE.parents[1] / "UE" / "TankSim" / "Content" / "TankSim" / "Shots" / "shots.txt"
failed = 0


def ask(lines: list[str]) -> list[str]:
    run = subprocess.run([sys.argv[1], str(VALUES)], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    return run.stdout.splitlines()


def named(line: str) -> dict[str, float]:
    words = line.split()
    return {words[k]: float(words[k + 1]) for k in range(0, len(words), 2)}


def expect(what: str, value: float, low: float, high: float) -> None:
    global failed
    good = low <= value <= high
    failed += not good
    print(f"{'ok  ' if good else 'FAIL'} {what}: {value:.4g} ({low:.4g} .. {high:.4g})")


def flight() -> None:
    table = [r for r in csv.reader(x for x in open(HERE / "firing_table.csv", encoding="utf-8") if x[0] != "#")][1:]
    shells = {"he": (1, []), "ap": (0, ["set ap.mass 9.65", "set ap.speed 810"])}      # the shell of the table, not the later Pzgr. 39
    for name, (kind, change) in shells.items():
        rows = [[float(x or "nan") for x in r[1:]] for r in table if r[0] == name]
        # the angle is rounded to 1/16 degree in the table: the one that brings the shell to the range, from a sweep
        steps = [k * 0.02 for k in range(1, 2100 if name == "he" else 160)]
        paths = [[float(x) for x in line.split()] for line in ask(["set air.wind 0 0", "set air.density 1.22"] + change + [f"fly {kind} {e}" for e in steps])]
        worst = {"angle": 0.0, "time": 0.0, "speed": 0.0, "drift": 0.0}
        for row in rows:
            k = next(k for k in range(len(paths)) if paths[k][0] >= row[0])
            if k == 0:
                continue
            a = (row[0] - paths[k - 1][0]) / (paths[k][0] - paths[k - 1][0])
            x = [p + a * (q - p) for p, q in zip(paths[k - 1], paths[k])]
            if row[0] > 11500:                     # the gun of the tank ends at 15 degrees, 10,500 m; near the limit every error grows
                continue
            worst["angle"] = max(worst["angle"], abs(steps[k - 1] + 0.02 * a - row[1]))
            worst["time"] = max(worst["time"], abs(x[2] - row[3]) / max(row[3], 1.0))
            worst["speed"] = max(worst["speed"], abs(x[5] - row[6]) / row[6])
            worst["drift"] = max(worst["drift"], abs(x[1] / row[0] * 1000 - row[2] * 0.9817))
        print(f"{name}: {len(rows)} lines of the firing table, to {rows[-1][0]:.0f} m")
        expect("  largest difference of the elevation, deg (the table has steps of 0.0625)", worst["angle"], 0, 0.09)
        expect("  of the time of flight, part", worst["time"], 0, 0.05)          # ap: the times of the table are shorter than its own speeds allow, 3 %
        expect("  of the speed there, part", worst["speed"], 0, 0.012)
        expect("  of the drift, mrad (steps of 1)", worst["drift"], 0, 2.5)


def ground() -> None:
    # .50 M33 into sand (ADA293257): speed left over, and the angle to the ground at which it leaves
    bullet = ["set mg.mass 0.0459", "set mg.calibre 0.01295", "set mg.length 0.0587", "set mg.nose 0.030"]
    seen = {5: ((0.66, 0.86), (6, 16)), 10: ((0.47, 0.70), (14, 34)), 15: ((0.28, 0.50), (25, 50)), 20: ((0.0, 0.25), (30, 66))}
    for (angle, (speed, up)), line in zip(seen.items(), ask(bullet + [f"ground 2 1 860 {a}" for a in seen])):
        h = named(line)
        expect(f"M33 at {angle} deg: speed left over", h["speed"] / 860, *speed)
        expect(f"M33 at {angle} deg: leaves at, deg", h["angle"], *up)
    steep = [named(x) for x in ask(bullet + ["ground 2 1 860 30", "ground 2 1 860 60"])]
    expect("M33 at 30 and 60 deg: leave (0: stay in)", sum(h["leaves"] for h in steep), 0, 0)

    shell = [named(x) for x in ask([f"ground 0 1 700 {a}" for a in (0.5, 2, 5, 30)] + ["ground 1 1 700 2", "ground 0 0 700 2"])]
    expect("Pzgr. 39 at 0.5, 2 and 5 deg on the field: leaves", sum(h["leaves"] for h in shell[:3]), 3, 3)
    expect("Pzgr. 39 at 30 deg: stays in", shell[3]["leaves"], 0, 0)
    expect("Sprgr. at 2 deg: bursts", shell[4]["bursts"], 1, 1)
    expect("Sprgr.: crater, m3", shell[4]["volume"], 0.05, 0.15)
    # 105 mm high explosive, 2.3 kg TNT, in the dry season 0.10 (at rest) to 0.20 m3 (fired), ADA135412
    expect("105 mm: crater, m3", named(ask(["burst 2.3 0 1"])[0])["volume"], 0.10, 0.22)
    bullet_hits = [named(x) for x in ask(["ground 2 1 600 3", "ground 2 1 600 30"])]
    print("     s.S. at 3 and 30 deg throws", *(f"{1000 * h['thrown']:.0f} g" for h in bullet_hits))
    print("     deepest", *(f"{h['deepest']:.3f} m" for h in bullet_hits))


def thrown() -> None:
    for name, kind in (("Pzgr. 39", 0), ("Sprgr.", 1), ("s.S.", 2)):
        hit, pieces = ask([f"ground {kind} 1 650 2", f"throw {kind} 1 650 2 400"])
        words = pieces.split()
        print(f"{name}: {hit}\n     {pieces}")
        expect(f"{name}: energy of the pieces over what the soil gets", float(words[3]) / named(hit)["joule"], 0.1, 1.5)     # the finest and the largest are left out


def cloud() -> None:
    gas = ask(["gas"])
    m = named(gas[0])
    puffs = [line.split() for line in gas[1:]]
    # all gas together keeps its momentum, forward 45 % and to the rear 55 % x sin 40 deg
    forward = sum(float(q[5]) * float(q[11]) for q in puffs)
    expect("gas of the gun: momentum, N s (sound of the gun: 3090)", m["momentum"], 2800, 3800)
    expect("  forward after the brake, over what the shares say", forward / (m["momentum"] * (0.45 - 0.55 * 0.6428)), 0.97, 1.03)
    expect("  heat, MJ (energy of the charge 9.1)", m["heat"] / 1e6, 1.5, 5.5)
    near, far = (float(x) for x in ask(["dust 3.5e6 2.2 1", "dust 3.5e6 6 1"]))
    expect("dust under the muzzle, kg/m2", near, 0.002, 0.03)
    expect("  6 m away, over that", far / near, 0.0, 0.6)
    lines = [named(x) for x in ask(["cloud 1 2.2 3 0.22 -"]) if x.startswith("time")]
    expect("cloud: smoke kept after 3 s", lines[-1]["smoke"] / lines[0]["smoke"], 0.97, 1.01)
    expect("  divergence left over (speed / cube)", max(x["leak"] / (x["fastest"] / x["cell"]) for x in lines), 0, 0.03)
    expect("  slower at the end, m/s", lines[-1]["fastest"], 2, 15)
    print("     time of one step, ms", f"{sum(x['ms'] for x in lines) / len(lines):.0f}")
    # the passes for the graphics card (ShotCloud.ush) against FCloud: the same steps, then their own ones with sums that come late
    for name, kind, side in (("gun", 0, 0.22), ("impact", 1, 0.16)):
        cpu, gpu = ([named(x[4:]) for x in ask([f"card {kind} 0.08 {side} - same"]) if x.startswith(w)][-1] for w in ("cpu", "gpu"))
        expect(f"card, {name}, same steps: largest difference of place and size, m", max(abs(cpu[k] - gpu[k]) for k in ("x", "y", "z", "wide", "deep", "high", "top")), 0, 0.01)
        expect("  light taken, over that of FCloud", gpu["takes"] / cpu["takes"], 0.998, 1.002)
        expect("  fastest, over that", gpu["fastest"] / cpu["fastest"], 0.995, 1.005)
        lines = ask([f"card {kind} 2 {side} -"])
        cpu, gpu = ([named(x[4:]) for x in lines if x.startswith(w)] for w in ("cpu", "gpu"))
        expect("  sums read before there are any", lines.count("outside"), 0, 0)
        expect("  after 2 s with its own steps: smoke kept", gpu[-1]["smoke"] / gpu[0]["smoke"], 0.98, 1.02)
        expect("  highest place, over that", gpu[-1]["top"] / cpu[-1]["top"], 0.8, 1.25)
        expect("  width, over that", gpu[-1]["wide"] / cpu[-1]["wide"], 0.8, 1.25)
        expect("  light taken at the border of the grid", max(x["border"] for x in cpu + gpu), 0, 0.004)
        expect("  cubes to be seen outside the box that is drawn", max(float(x.split()[6]) for x in lines if x.startswith("steps")), 0, 0)
    expect("sums from the card that can not be true and have an effect", named(ask(["nonsense"])[0])["wrong"], 0, 0)
    lines = ask(["stream 2 3 0.1 -"])
    jet = [named(x.replace(" card ", " ")) for x in lines if x.startswith("shade")]
    expect("machine gun in the grid of the card, 2 s: smoke kept", jet[-1]["takes"] / jet[-1]["smoke_given"] / (jet[0]["takes"] / jet[0]["smoke_given"]), 0.97, 1.03)
    expect("  fastest air 5 m ahead while it fires, m/s (steady jet 11, shot by shot more)", sum(x["speed_5m"] for x in jet[1:4]) / 3, 8, 18)
    expect("  shadow on the ground, over the light the smoke takes", jet[-1]["shade"] / jet[-1]["takes"], 0.75, 1.02)
    expect("  shots outside the grid, cubes seen outside the box that is drawn", lines.count("outside") + jet[-1]["missed"], 0, 0)
    # a steady round jet of 30 shots in 2 s (80 N) has 57 / x m/s in its middle and half of that over its width: 5.7 m/s at 5 m
    jet = named(ask(["jet 2 2 0"])[0])
    expect("machine gun, 2 s: momentum kept", jet["has"] / jet["given"], 0.999, 1.001)
    expect("  speed of the air 5 m ahead, m/s", jet["at_5m"], 3, 8)
    expect("  light it takes from the side at the thickest place", 1 - 2.718 ** -jet["thick"], 0.1, 0.5)
    for name, kind, angle in (("Pzgr. 39", 0, 2), ("Sprgr.", 1, 5), ("s.S.", 2, 3)):
        h = named(ask([f"puff {kind} 1 600 {angle} 16 1"])[0])
        print(f"     {name}: dust {h['dust'] * 1000:.1f} g, smoke {h['smoke'] * 1000:.1f} g, after 1 s {h['top']:.1f} m high")
        expect(f"{name}: height of the dust after 1 s, m", h["top"], *{0: (1, 8), 1: (3, 14), 2: (0.2, 2)}[kind])


flight()
ground()
thrown()
cloud()
print("all good" if not failed else f"{failed} failed")
sys.exit(failed > 0)
