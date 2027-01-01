"""What the clutch of the cooling fans changes: levels with it in and out, and how long they take.  (numpy, under a minute)

    python sound/vehicle_check/fans.py <fan_check> [data dir] [interior dir]

Without an interior dir (ThirdParty/tanksnd/data/interior, tools/bake_interior.py) the driver's seat is left out.
The engine's speed and fuel are those of the driving model (TigerDrive FuelToTurn with the values of tiger131_rig.json).
"""
import json
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DRIVE = json.loads((ROOT / "UE/TankSim/Content/TankSim/Rig/tiger131_rig.json").read_text(encoding="utf-8"))["drive"]
FS, ALL, AUX = 48000, 31, 8


def fuel(rpm: float, stage: int) -> float:
    """Part of the full torque curve that holds the speed; stage 0: no fans."""
    loss = DRIVE["engine_friction"][0] + DRIVE["engine_friction_per_rpm"][0] * rpm
    power = DRIVE["fan_power"][stage - 1] * (rpm / DRIVE["fan_ref_rpm"][0]) ** 3 if stage else 0.0
    return (loss + power / (rpm * np.pi / 30)) / (np.interp(rpm, DRIVE["curve_rpm"], DRIVE["curve_nm"]) + loss)


def levels(x: np.ndarray) -> tuple[float, float]:
    """dB and dB(A), mean power of both ears."""
    n = len(x)
    p = np.abs(np.fft.rfft(x, axis=0)) ** 2
    p = p.mean(1) * 2 / n / n / 4e-10
    f2 = np.fft.rfftfreq(n, 1 / FS) ** 2
    a = 12194 ** 2 * f2 ** 2 / ((f2 + 20.6 ** 2) * np.sqrt((f2 + 107.7 ** 2) * (f2 + 737.9 ** 2)) * (f2 + 12194 ** 2)) * 10 ** 0.1
    p[0] = 0
    return 10 * np.log10(p.sum() + 1e-12), 10 * np.log10((p * a * a).sum() + 1e-12)


def main() -> None:
    exe = str(Path(sys.argv[1]).resolve())
    data = sys.argv[2] if len(sys.argv) > 2 else str(ROOT / "ThirdParty/tanksnd/data")
    places = {"20 m": "-"} | ({"driver": sys.argv[3]} if len(sys.argv) > 3 else {})
    with tempfile.TemporaryDirectory() as tmp:
        def play(job: tuple) -> np.ndarray:
            place, rpm, stage, groups, seconds, *switch = job
            out = Path(tmp) / f"{abs(hash(job))}.f32"
            subprocess.run([exe, data, places[place], out, str(groups), str(seconds), str(rpm), str(fuel(rpm, stage)), str(fuel(rpm, 0)),
                            str(stage), *switch], check=True)
            x = np.fromfile(out, "<f4").reshape(-1, 4)
            out.unlink()
            return x

        speeds, stages = (800, 1500, 3000), (1, 2)
        steady = [(w, r, s, g, 4, "0", c) for w in places for s in stages for r in speeds for c in ("on", "off") for g in (ALL, AUX)]
        switch = [("20 m", r, s, AUX, 24, "0", "on", "1", "off", "17", "on") for s in stages for r in speeds]
        with ThreadPoolExecutor(4) as pool:
            long = pool.map(play, switch)
            got = dict(zip(steady, pool.map(lambda j: levels(play(j)[FS:, :2]), steady)))
            long = list(long)
    print("place    stage   rpm |  in: dB  dB(A) | out: dB  dB(A) | drop: dB  dB(A) | auxiliaries in dB(A)  out")
    for w in places:
        for s in stages:
            for r in speeds:
                a, b, c, d = (got[w, r, s, g, 4, "0", k] for k, g in (("on", ALL), ("off", ALL), ("on", AUX), ("off", AUX)))
                print(f"{w:8s} {s:5d} {r:5d} | {a[0]:7.1f} {a[1]:6.1f} | {b[0]:7.1f} {b[1]:6.1f} | {a[0] - b[0]:8.1f} {a[1] - b[1]:6.1f} | {c[1]:19.1f} {d[1]:5.1f}")
    print("\nstage   rpm | at rest after  sound -20 dB(A) after | 90 % of the speed after  with the engine after | load N m  highest while it slips")
    for (_, r, s, *_), x in zip(switch, long):
        v, n = x[:, 2], FS // 10
        full, off, on = v[FS // 2], FS, 17 * FS
        rest = np.argmax(v[off:] == 0) / FS
        heard = np.array([levels(x[i:i + n, :2])[1] for i in range(FS // 2, on, n)])
        quiet = np.argmax(heard[5:] < heard[:4].mean() - 20) / 10
        up = [np.argmax(v[on:] > k * full) / FS for k in (0.9, 0.999)]
        print(f"{s:5d} {r:5d} | {rest:13.1f} {quiet:27.1f} | {up[0]:23.1f} {up[1]:22.1f} | {x[FS // 2, 3]:8.1f} {x[on:, 3].max():24.1f}")


if __name__ == "__main__":
    main()
