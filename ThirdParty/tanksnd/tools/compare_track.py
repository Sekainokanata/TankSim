"""Compare the C++ track output (raw per-source files from tanksnd_render)
with the Python reference statistics (tests/ref/track_<scene>.json).

    python3 tools/compare_track.py <scene> <raw dir>
Exit code 0 when every source is within tolerance."""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / "tools"))
import sigstats  # noqa: E402

# tolerances (dB): periodic impact sources follow the same pulses and modes,
# random sources (Poisson slaps, grains, noise bursts) only statistically.
# wheel1-8 (2026-12-17, T3 modes up to 5.7 kHz, 157 wheel modes): the worst third-octave band of
# the eight wheels scatters -2.9 .. +3.2 dB over seeds 15-18 at concrete 15 km/h (C++ vs the same
# Python reference; the joint jitter and per-link wear are random), RMS within 1.5 dB -> band 3.5 dB.
TOL = {"default": (1.5, 3.0), "wheel": (1.5, 3.5), "slap": (4.0, 10.0), "grains": (2.5, 5.0), "hull": (2.5, 3.5), "suction": (2.0, 4.0),
       "scrape": (1.5, 3.0), "rub": (1.0, 2.0), "bump_stop": (3.0, 6.0), "ht90": (3.0, 6.0)}

# 2026-12-31: the lowest mode of the new link is 306 Hz (180 Hz before), so the 157 Hz band of the wheels and
# of the top run holds no mode any more, only what the random part of the pulses leaves there (15-21 dB under the
# loudest band). One source scatters there by 1.2 dB (sd over seeds), in Python 1.1 dB, so the difference of two
# single runs reaches 4-5 dB; the mean over six seeds and all sources agrees within 0.3 dB in every band.
# So such a band gets 2 dB more for one source, and the sum over the sources of a kind is judged tightly.
QUIET = {"wheel": (12.0, 2.0), "top": (12.0, 2.0)}
POOL = {"wheel": (0.5, 1.5), "top": (0.5, 1.5)}       # RMS, worst band of the summed power


def pooled(stats):
    p = lambda v: 10 ** (np.array(v, float) / 10)
    return {"rms_db": float(10 * np.log10(sum(p(s["rms_db"]) for s in stats))),
            "bands_db": [float(x) for x in 10 * np.log10(sum(p(s["bands_db"]) for s in stats))]}


# Scenes with too few top-run slaps for a level comparison (Poisson, rate
# 4/s x (v / 30 km/h)^2: 2-15 slaps per side). Their slap rows are shown but not judged.
FEW_SLAPS = {"concrete_15", "gravel_15", "soil_05", "mud_15", "bump_10", "ramp_0-40"}


def tol_for(name, scene=""):
    if name == "slap" and scene in FEW_SLAPS:
        return (99.0, 99.0)
    for k, v in TOL.items():
        if name.startswith(k):
            return v
    return TOL["default"]


def main(scene, raw):
    ref = json.loads((HERE / "tests" / "ref" / f"track_{scene}.json").read_text(encoding="utf-8"))
    raw = Path(raw)
    rows, bad = [], 0
    merged, pool = {}, {}
    for f in sorted(raw.glob("*.f32")):
        side, name = f.stem.split("_", 1)
        x = np.fromfile(f, dtype=np.float32).astype(float)[128:]       # remove the C++ latency
        if name.startswith("bump_stop"):
            name = "bump_stop"
        if name in ("ht90_front", "ht90_rear"):
            name = "ht90"
        key = f"{side}/{name}"
        merged[key] = merged.get(key, 0) + x
    for key, x in sorted(merged.items()):
        if key not in ref:
            if np.sqrt((x ** 2).mean()) > 1e-9:
                rows.append((key, "C++ only", np.nan, np.nan, None, False))
            continue
        got = sigstats.stats(x)
        tr, tb = tol_for(key.split("/")[1], scene)
        ok, d, wb, wfc = sigstats.compare(ref[key], got, tr, tb, quiet=next((v for k, v in QUIET.items()
                                                                                   if key.split("/")[1].startswith(k)), (0.0, 0.0)))
        for k in POOL:
            if key.split("/")[1].startswith(k) and got["bands_db"][0] is not None and ref[key]["bands_db"][0] is not None:
                pool.setdefault(k, []).append((ref[key], got))
        bad += not ok
        rows.append((key, f"{ref[key]['rms_db']:.1f}", d, wb, wfc, ok))
    for k, pairs in pool.items():
        a, b = pooled([r for r, _ in pairs]), pooled([g for _, g in pairs])
        ok, d, wb, wfc = sigstats.compare(a, b, *POOL[k])
        bad += not ok
        rows.append((f"all {k} ({len(pairs)})", f"{a['rms_db']:.1f}", d, wb, wfc, ok))
    for key in ref:
        if not key.startswith("_") and key not in merged:
            rows.append((key, "missing in C++", np.nan, np.nan, None, False)); bad += 1
    print(f"scene {scene}: source, Python RMS dB(1 m), C++ - Python RMS dB, worst band diff dB @ Hz")
    for key, r, d, wb, wfc, ok in rows:
        print(f"  {'ok ' if ok else 'BAD'} {key:<18} {r:>8}  {d:+6.2f}  {wb:+6.2f} @ {wfc if wfc else '-'}")
    print(f"scene {scene}: {len(rows) - bad} ok, {bad} outside tolerance")
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
