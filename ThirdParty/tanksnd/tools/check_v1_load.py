"""C++ engine sound v1 load (tanksnd_drivetrain_v1_load) vs v1entry.engine.load_from_torque.

    python3 tools/check_v1_load.py path/to/tanksnd_render [scene ...]

2026-12-18 (review v3): v1's load_from_torque low-passes the torque at 10 Hz (one-pole
forward and backward, twice: zero phase). C++ runs the same four poles causally. This runs
the C++ drivetrain scenes, takes C++'s own full-rate T_eng and rpm, puts them through the
Python function and compares the loads: mean over the second half of each scene (tolerance
0.005) and the largest difference after the C++ load is moved back by its 64 ms lag
(reported, not a pass mark: a step of the throttle shows the lag as a difference).
Reads tank_engine_v1 (TANKSND_PY_ROOT, default /mnt/project-files) read only.
"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files"))
sys.path.insert(0, str(ROOT / "tank_engine_v1"))
from v1entry import engine as V1  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
FS = 48000
LAG = int(round(4 / (2 * np.pi * 10.0) * FS))
TOL_MEAN = 0.005


def main():
    exe, sel = sys.argv[1], sys.argv[2:]
    import json
    scenes = sel or list(json.loads((HERE / "data" / "drivetrain.json").read_text(encoding="utf-8"))["scenarios"])
    bad = 0
    for sc in scenes:
        with tempfile.TemporaryDirectory() as d:
            r = subprocess.run([exe, "drivetrain", sc, "--raw", d, "--data", str(HERE / "data")], capture_output=True, text=True)
            if r.returncode:
                print(sc, "C++ failed", r.stderr[-300:]); bad += 1; continue
            T = np.fromfile(Path(d) / "v1_T_eng.f32", np.float32).astype(float)
            rpm = np.fromfile(Path(d) / "v1_rpm.f32", np.float32).astype(float)
            lc = np.fromfile(Path(d) / "v1_load.f32", np.float32).astype(float)
        lp = V1.load_from_torque(np.maximum(rpm, 0.0), T)
        h = len(lp) // 2
        dm = float(lc[h:].mean() - lp[h:].mean())
        dmax = float(np.max(np.abs(lc[h + LAG:] - lp[h:len(lp) - LAG]))) if len(lp) > 2 * LAG else 0.0
        ok = abs(dm) <= TOL_MEAN
        bad += not ok
        print(f"{sc:18s} load mean Python {lp[h:].mean():.4f}  C++ {lc[h:].mean():.4f}  ({dm:+.4f}, tol {TOL_MEAN})"
              f"  max |diff| after {LAG / FS * 1000:.0f} ms lag {dmax:.4f}  {'ok' if ok else 'FAIL'}")
    print("outside tolerance:", bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
