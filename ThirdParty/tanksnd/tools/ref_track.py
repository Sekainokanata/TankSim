"""Python reference of the track model, per source and side, as statistics
(tests/ref/track_<scene>.json). The sources are captured before the
listening stand-in (_emit), i.e. as pressure at 1 m - the same signal the
C++ TrackSide outputs. 2026-12-17: times R.TRIM (level.provisional_trim_db),
which Python applies in _emit and the C++ applies to its source outputs."""
import os
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
TRK = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_track_sound"
sys.path.insert(0, str(TRK / "track_sound"))
sys.path.insert(0, str(HERE / "tools" / "_stubs"))
sys.path.insert(0, str(HERE / "tools"))
from tsound import render as R  # noqa: E402
import sigstats  # noqa: E402

SCENES = {
    # name: (ground, kmh or (k0, k1), dur, seed, bump)
    "concrete_15": ("concrete", 15, 8.0, 15, None),
    "concrete_30": ("concrete", 30, 8.0, 30, None),
    "gravel_15": ("gravel", 15, 8.0, 15, None),
    "soil_05": ("soil", 5, 8.0, 5, None),
    "mud_15": ("mud", 15, 8.0, 15, None),
    "ramp_0-40": ("concrete", (0.5, 40), 14.0, 3, None),
    "bump_10": ("concrete", 10, 5.0, 5, {"x0": 1.4, "height": 0.20, "length": 0.7}),
}


def capture(scene):
    got = {}
    orig = R._emit

    def emit(sc, out, name, sig, pos, side):
        key = f"{side}/{name}"
        got[key] = got.get(key, 0) + np.asarray(sig, float) * R.TRIM
    R._emit = emit
    try:
        n = len(scene.speed)
        out = np.zeros((n, 2))
        for side in ("L", "R"):
            R.render_side(scene, side, out)
    finally:
        R._emit = orig
    return got


def main(only=None):
    for name, (g, k, dur, seed, bump) in SCENES.items():
        if only and name not in only:
            continue
        sp = R.constant(k, dur) if not isinstance(k, tuple) else R.ramp(k[0], k[1], dur)
        sc = R.Scene(dur, sp, g, seed=seed, bump=bump)
        sig = capture(sc)
        st = {k2: sigstats.stats(v) for k2, v in sig.items()}
        if bump:
            st["_max_travel_m"] = sc.stems.get("max_travel_m")
        (HERE / "tests" / "ref" / f"track_{name}.json").write_text(json.dumps(st), encoding="utf-8")
        print(name, len(st), "sources", flush=True)


if __name__ == "__main__":
    main(sys.argv[1:] or None)
