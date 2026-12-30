"""Slopes and hills: the model against the parabolic equation; writes the values the C++ test reads.

    python tools/tank_propagation_sound/scripts/terrain_check.py [--write]      (about a minute on 4 cores)
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from tprop import terrain as T  # noqa: E402

BANDS = [63, 125, 250, 500, 1000]
TONES = [b * 2 ** (o / 12) for b in BANDS for o in (-1.5, -0.5, 0.5, 1.5)]        # four in every third octave
SOURCE, LISTENERS, WHERE = 1.9, [1.6, 4.0], [50, 100, 200, 300, 400, 600]
SOIL = 200.0


def hill(height, at, width):
    return lambda x: height * np.exp(-((x - at) / width) ** 2)


def bend(slope, at, width):
    return lambda x: slope * width * np.logaddexp(0, (x - at) / width)


GROUNDS = {
    "level": lambda x: 0 * x,
    "hill 20 m": hill(20, 250, 60), "hill 10 m": hill(10, 150, 40), "hill 40 m": hill(40, 400, 120), "bump 3 m": hill(3, 120, 20),
    "two hills": lambda x: hill(12, 150, 40)(x) + hill(15, 380, 50)(x), "down 15 % from 150 m": bend(-0.15, 150, 15),
    "valley 20 m": hill(-20, 300, 80), "valley 5 m": hill(-5, 150, 60), "waves 2 m": lambda x: 2 * np.sin(x / 50),
    "up 10 % from 150 m": bend(0.10, 150, 15),
}


def reference(job):
    name, f = job
    x, level = T.pe(f, GROUNDS[name], 620, SOURCE, LISTENERS, SOIL, top=max(80.0, 60 * (340 / f) ** 0.5))
    return job, [[float(level[np.argmin(abs(x - w)), m]) for m in range(len(LISTENERS))] for w in WHERE]


def bands(level):
    return 10 * np.log10((10 ** (np.asarray(level) / 10)).reshape(len(BANDS), -1).mean(1))


def floor(level):
    return 10 * np.log10(10 ** (level / 10) + 10 ** (-T.MAX_DB / 10))


def main():
    with ProcessPoolExecutor() as pool:
        ref = dict(pool.map(reference, [(n, f) for n in GROUNDS for f in TONES], chunksize=4))
    out, worst = {"source": SOURCE, "listeners": LISTENERS, "sigma": SOIL, "bands_hz": BANDS, "floor_db": -T.MAX_DB, "cases": []}, []
    print(f"{'ground':24s} {'model - reference':>24s}   level ground - reference   [dB, 63 to 1000 Hz, 50 to 600 m]")
    for n, ground in GROUNDS.items():
        err, flat = [], []
        for i, w in enumerate(WHERE):
            h = ground(np.linspace(0, w, T.M))
            for m, zr in enumerate(LISTENERS):
                pe = bands([ref[(n, f)][i][m] for f in TONES])
                mo = bands(T.model(TONES, w, h, SOURCE, zr, SOIL))
                err.append(floor(mo) - floor(pe))
                flat.append(floor(bands(T.model(TONES, w, 0 * h, SOURCE, zr, SOIL))) - floor(pe))
                out["cases"].append({"ground": n, "distance": w, "listener": m, "heights": [round(float(v - h[0]), 4) for v in h],
                                     "pe": [round(float(v), 2) for v in pe], "model": [round(float(v), 2) for v in mo]})
        err, flat = np.array(err), np.array(flat)
        worst.append(err)
        print(f"{n:24s} mean {err.mean():5.1f}  rms {np.sqrt((err ** 2).mean()):4.1f}     mean {flat.mean():5.1f}  rms {np.sqrt((flat ** 2).mean()):4.1f}")
    e = np.array(worst)
    print(f"all: rms {np.sqrt((e ** 2).mean()):.1f} dB, half of them within {np.median(abs(e)):.1f} dB")
    if "--write" in sys.argv:
        f = HERE.parents[1] / "ThirdParty" / "tanksnd" / "tests" / "ref" / "terrain.json"
        f.write_text(json.dumps(out), encoding="utf-8", newline="\n")
        print("wrote", f)


if __name__ == "__main__":
    main()
