"""Compare the C++ whole-vehicle sound inside the tank with the Python scenes (isound).

    python3 sound/vehicle_check/compare.py <vehicle_check> <reference dir> <interior dir> [scene ...]
    python3 sound/vehicle_check/compare.py <vehicle_check> <reference dir> outside    (10 m, tprop)

reference dir: <scene>.npz (dry signal of every isound source), <scene>_driver.npy (stereo Pa, hatches
closed), meta.json (scripts), made by sound/vehicle_check/make_reference.py. Prints the level of every
interior point and of the ears (octaves); the random parts differ, so levels are compared, not samples.
"""
import json
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
FS, NB = 48000, 256
OCT = (31.5, 63, 125, 250, 500, 1000, 2000, 4000, 8000)


def db(x):
    return 10 * np.log10(np.mean(np.asarray(x, float) ** 2) / 4e-10 + 1e-30)


def octaves(y):
    Y = np.abs(np.fft.rfft(y, axis=0)) ** 2
    Y = Y.mean(axis=1) if Y.ndim > 1 else Y
    f = np.fft.rfftfreq(len(y), 1 / FS)
    return np.array([10 * np.log10(2 * Y[(f >= c / 2 ** .5) & (f < c * 2 ** .5)].sum() / len(y) ** 2 / 4e-10 + 1e-30) for c in OCT])


def scene_text(m, name):
    s = m["script"]
    out = [f"pre {s['pre']}", f"duration {m['n'] / FS}"]
    out += [f"throttle {t} {v}" for t, v in s["throttle"]] + [f"clutch {t} {v}" for t, v in s["pedal"]]
    out += [f"gear {t} {g}" for t, g in s.get("shifts", [])]
    if name == "traverse":
        out += ["traverse 1 1", "traverse 5 0", "traverse 7 0.3", "traverse 9 0", "traverse 10.5 -1", "traverse 12.5 0"]
    if name == "smoke_fan":
        out += ["smoke 1 1", "smoke 6 0"]
    return "\n".join(out) + "\n"


def one(exe, ref, bank, name):
    m = json.loads((ref / "meta.json").read_text())[name]
    z = np.load(ref / f"{name}.npz")
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        (td / "s.txt").write_text(scene_text(m, name))
        (td / "dry.txt").write_text("\n".join(z.files))
        log = subprocess.run([exe, td / "s.txt", ROOT / "ThirdParty/tanksnd/data", bank, td / "o.f32", "--dry", td / "dry"],
                             check=True, capture_output=True, text=True).stdout
        y = np.fromfile(td / "o.f32", "<f4").reshape(-1, 2)
        d = np.fromfile(td / "dry", "<f4").reshape(-1, len(z.files), NB)
    r = np.load(ref / f"{name}_driver.npy")
    n = min(len(r), len(y))
    k = int(0.3 * FS)
    text, bad = [f"== {name}: {log.strip().splitlines()[-1]}", f"{'point':22s} {'Python':>7s} {'C++':>7s} {'diff':>6s}"], 0
    for i, s in enumerate(z.files):
        a, b = db(z[s][k:n]), db(d[:, i].ravel()[k:n])
        if a < 0 and b < 0:
            continue
        text.append(f"{s:22s} {a:7.1f} {b:7.1f} {b - a:6.1f}{'  <--' if abs(b - a) > 1.5 else ''}")
    oa, ob = octaves(r[k:n]), octaves(y[k:n])
    text.append(f"{'ears, whole':22s} {db(r[k:n]):7.1f} {db(y[k:n]):7.1f} {db(y[k:n]) - db(r[k:n]):6.1f}")
    text += [f"  {c:g} Hz octave".ljust(22) + f" {a:7.1f} {b:7.1f} {b - a:6.1f}" for c, a, b in zip(OCT, oa, ob)]
    return "\n".join(text)


def outside(exe, ref, scene, side, groups):
    d = json.loads((ref / f"out_{scene}.json").read_text())
    e = d["ears_db"][side]
    m = {"script": d["script"], "n": int(6.6 * FS)}
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        x, y, z = e["pos"]
        (td / "s.txt").write_text(scene_text(m, scene) + f"hold 1\nground 4\nlistener {x} {y} {z} {e['yaw_deg']}\n")
        subprocess.run([exe, td / "s.txt", ROOT / "ThirdParty/tanksnd/data", "-", td / "o.f32", "--hull", "0", "--groups", str(groups)],
                       check=True, capture_output=True)
        y = np.fromfile(td / "o.f32", "<f4").reshape(-1, 2)[int(2.6 * FS):int(6.6 * FS)]
    name = {15: "all", 1: "engine", 2: "track", 4: "drivetrain", 8: "aux"}[groups]
    p, q = e["left_right"][name], [db(y[:, 0]), db(y[:, 1])]
    return f"{scene:5s} {side:6s} {name:11s} Python {p[0]:6.1f} {p[1]:6.1f}   C++ {q[0]:6.1f} {q[1]:6.1f}   diff {q[0] - p[0]:5.1f} {q[1] - p[1]:5.1f}"


if __name__ == "__main__":
    exe, ref, bank = sys.argv[1], Path(sys.argv[2]), sys.argv[3]
    if bank == "outside":
        jobs = [(s, "left", g) for s in ("idle", "4th", "7th") for g in (15, 1, 2, 4, 8) if (s, g) != ("idle", 2)]
        jobs += [(s, w, 15) for s in ("idle", "4th") for w in ("front", "rear")]
        with ThreadPoolExecutor(3) as ex:
            for t in ex.map(lambda q: outside(exe, ref, *q), jobs):
                print(t, flush=True)
        sys.exit()
    names = sys.argv[4:] or list(json.loads((ref / "meta.json").read_text()))
    with ThreadPoolExecutor(3) as ex:
        for t in ex.map(lambda q: one(exe, ref, bank, q), names):
            print(t, "\n")
