"""Checks the gunner's sight: python sim/sight_check/check.py <sight_check program> [folder for pictures]"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

CONTENT = Path(__file__).resolve().parents[2] / "UE" / "TankSim" / "Content" / "TankSim"
failed = 0


def ask(lines: list[str]) -> list[list[float]]:
    run = subprocess.run([sys.argv[1], str(CONTENT / "Shots" / "shots.txt"), str(CONTENT / "Crew" / "crew.txt")],
                         input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    return [[float(x) for x in line.split()] for line in run.stdout.splitlines() if not line.endswith((".pgm", ".ppm"))]


def expect(what: str, value: float, low: float, high: float) -> None:
    global failed
    good = low <= value <= high
    failed += not good
    print(f"{'ok  ' if good else 'FAIL'} {what}: {value:.4g} ({low:.4g} .. {high:.4g})")


gun, mg = range(100, 4001, 50), range(100, 1201, 50)
print("range set on the plate, spike on a target there: how far beside it the shell passes")
expect("  Pzgr. 39, 100 to 4000 m, worst, m", max(abs(r[0]) for r in ask([f"shoot 0 0 {r} {r}" for r in gun])), 0, 0.1)
expect("  s.S., 100 to 1200 m, worst, m", max(abs(r[0]) for r in ask([f"shoot 1 2 {r} {r}" for r in mg])), 0, 0.1)

back = ask([f"turn 0 {r}" for r in gun] + [f"turn 1 {r}" for r in mg])
expect("range read back from the plate, worst, m", max(abs(b[2] - r) for b, r in zip(back, [*gun, *mg])), 0, 0.5)
expect("the right scale is under the pointer (1 = yes)", float(all(b[3] == (k >= len(gun)) for k, b in enumerate(back))), 1, 1)

turn = [k * 0.5 for k in range(0, 672)]
drop = [r[0] for r in ask([f"drop {t}" for t in turn])]
expect("spikes go down over the whole scale of the gun (1 = yes)", float(all(b > a for t, a, b in zip(turn, drop, drop[1:]) if t < 175)), 1, 1)
expect("largest step of the spikes for half a degree of the plate, mil", max(abs(b - a) for a, b in zip(drop, drop[1:])), 0, 1.0)
# The marks were measured on the sight, the fall of the shell was computed: a cam that is a plain spiral would tie both together.
marks = [r[:2] for r in ask([f"turn 0 {r}" for r in range(0, 4001, 100)])]
slope = sum(a * b for a, b in marks) / sum(b * b for _, b in marks)
expect("marks of the real plate against the computed fall, rms, deg of the plate", (sum((a - slope * b) ** 2 for a, b in marks) / len(marks)) ** 0.5, 0, 4)

light = [r[0] for r in ask([f"light {m}" for m in (0, 60, 100, 217)])]
expect("light in the middle", light[0], 1, 1)
expect("light at the edge", light[3], 0.4, 0.7)

slow, fast = ask(["wheels 1.5 0.5 3", "wheels 60 60 1"])
expect("hand wheels: 1.5 deg wanted, turned", slow[0], 1.499, 1.501)
expect("  fastest traverse by hand, deg/s", fast[2], 0.9, 1.1)
expect("  fastest elevation by hand, deg/s", fast[3], 1.8, 2.0)

near = ask([f"ball {r}" for r in (100, 200, 300, 400, 600)])
expect("KZF 2: bullet at 200 m above the spike, m", near[1][0], -0.02, 0.02)
expect("  to the right of it, m", near[1][1], -0.02, 0.02)
expect("  half of the field, deg", near[0][2] * 360 / 6400, 8.99, 9.01)
print("machine gun in the hull, spike on the target: the bullet passes")
for r, (up, right, _) in zip((100, 200, 300, 400, 600), near):
    print(f"  at {r} m: {up:+.2f} m up, {right:+.2f} m to the right")

print("high-explosive shell: range to set on the scale of the 8.8 cm (made for the Pzgr. 39)")
for (r, h) in zip(range(500, 4001, 500), ask([f"other 1 {r}" for r in range(500, 4001, 500)])):
    print(f"  target at {r:4d} m: set {h[0]:4.0f} m")
if len(sys.argv) > 2:
    for name, t in (("0", 0), ("1000", 32.5), ("2500", 98.1), ("mg_600", 252.2)):
        subprocess.run([sys.argv[1], str(CONTENT / "Shots" / "shots.txt"), str(CONTENT / "Crew" / "crew.txt")],
                       input=f"draw {t} 1080 1000 {Path(sys.argv[2]) / f'sight_{name}.ppm'}\n", text=True, check=True, stdout=subprocess.DEVNULL)
    ask([f"drawball 720 {Path(sys.argv[2]) / 'sight_kzf2.pgm'}"])
print("all good" if not failed else f"{failed} failed")
sys.exit(failed > 0)
