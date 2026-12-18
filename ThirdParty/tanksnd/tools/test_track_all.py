"""Runs the C++ renderer for every track reference scene and compares.
    python3 tools/test_track_all.py <path to tanksnd_render>"""
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / "tools"))
import compare_track  # noqa: E402

SCENES = {
    "concrete_15": ["--ground", "concrete", "--kmh", "15", "--dur", "8", "--seed", "15"],
    "concrete_30": ["--ground", "concrete", "--kmh", "30", "--dur", "8", "--seed", "30"],
    "gravel_15": ["--ground", "gravel", "--kmh", "15", "--dur", "8", "--seed", "15"],
    "soil_05": ["--ground", "soil", "--kmh", "5", "--dur", "8", "--seed", "5"],
    "mud_15": ["--ground", "mud", "--kmh", "15", "--dur", "8", "--seed", "15"],
    "ramp_0-40": ["--ground", "concrete", "--ramp", "0.5", "40", "--dur", "14", "--seed", "3"],
    "bump_10": ["--ground", "concrete", "--kmh", "10", "--dur", "5", "--seed", "5", "--bump", "1.4", "0.20", "0.7"],
}


def main(exe, only=None):
    bad = 0
    for name, args in SCENES.items():
        if only and name not in only:
            continue
        with tempfile.TemporaryDirectory() as d:
            r = subprocess.run([exe, "track", "--data", str(HERE / "data"), "--raw", d] + args,
                               capture_output=True, text=True)
            print(r.stdout.strip())
            bad += compare_track.main(name, d)
    print("track scenes outside tolerance:", bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2:] or None))
