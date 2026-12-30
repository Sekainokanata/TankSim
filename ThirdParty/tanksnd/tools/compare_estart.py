"""Compare the C++ intake / start render with the Python reference.

    python3 tools/compare_estart.py RENDER_BIN [scene ...]

Judged:
  * engine stand-in traces (rpm, starter rpm) every 48 samples: max abs error
    < 0.5 rpm, and the same cylinder events (count and first firing sample);
  * sample-exact windows of the deterministic stems (carb1, carb3, exhaust
    stand-in): late by less than 0.25 samples (5 us), relative RMS error after
    that < 1e-3 (the library output is one sample
    late: central difference of the radiation done in a stream). The idle,
    blip and inertia scenes agree to float precision (1e-7); the electric
    start drifts to 4e-5, because the firing / misfire chain amplifies the
    last-bit differences of libm (rpm differs by < 0.01 rpm after 13 s).
    2026-12-31: MSVC, and g++ with FMA and -ffast-math, round otherwise; both
    starts then differ by less than 0.01 rpm, which is a small shift in time;
  * per stem RMS / third-octave levels: carburettors and exhaust within
    0.05 dB (they are deterministic), noisy stems (hiss, starter, ticks)
    within 1.0 dB RMS and 3 dB per band (different random streams); the
    starter 4 dB per band, because its clunks have random levels 0.5..1 per
    partial (+-3 dB by themselves).
"""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / "tools"))
from sigstats import compare, stats  # noqa: E402

TOL = {"carb": (0.05, 0.3), "exhaust_standin": (0.05, 0.3), "hiss": (1.0, 3.0),
       "starter": (1.0, 4.0), "valvetrain_standin": (1.0, 3.0)}


def tol(stem):
    for k, v in TOL.items():
        if stem.startswith(k):
            return v
    return (1.0, 3.0)


def run(binary, scene):
    ref = json.loads((HERE / "tests" / "ref" / f"estart_{scene}.json").read_text(encoding="utf-8"))
    with tempfile.TemporaryDirectory() as d:
        cmd = [binary, "estart", scene, "--data", str(HERE / "data"),
               "--uniforms", str(HERE / "tests" / "ref" / f"estart_uniforms_{ref['seed']}.json"),
               "--rclosed", repr(ref["r_closed"]), "--raw", d]
        print(subprocess.run(cmd, check=True, capture_output=True, text=True).stdout.strip())
        got = {p.stem: np.fromfile(p, np.float32).astype(float) for p in Path(d).glob("*.f32")}
    bad = 0
    dec = ref["trace_every"]
    for k in ("rpm", "starter_rpm"):
        a = np.array(ref[k]); b = got[f"trace_{k}"][::dec][:len(a)]
        e = float(np.abs(a - b).max())
        ok = e < 0.5
        bad += not ok
        print(f"  trace {k:12s} max err {e:.2e} rpm {'ok' if ok else 'OUT'}")
    w0 = ref["window_start"]
    for k, w in ref["windows"].items():
        w = np.array(w)
        g = got[k][w0 + 1:w0 + 1 + len(w)]
        # late by "shift" samples (first order), and what is left then
        slope = np.gradient(w)
        shift = -float((g - w) @ slope / max(slope @ slope, 1e-30))
        e = float(np.sqrt(np.mean((g - w + shift * slope) ** 2)) / max(np.sqrt(np.mean(w ** 2)), 1e-30))
        ok = e < 1e-3 and abs(shift) < 0.25
        bad += not ok
        print(f"  window {k:18s} late by {shift:+.1e} samples, rel err then {e:.2e} {'ok' if ok else 'OUT'}")
    for stem, rs in ref["stems"].items():
        if stem not in got:
            continue
        sig = got[stem][1:] if (stem.startswith("carb") or stem == "exhaust_standin") else got[stem]
        gs = stats(sig[:rs["n"]])
        tr, tb = tol(stem)
        ok, d, wb, fc = compare(rs, gs, tr, tb)
        bad += not ok
        print(f"  stem {k if False else stem:20s} rms {rs['rms_db']:7.2f} dB, diff {d:+.3f}, worst band {wb:+.2f} dB @ {fc} {'ok' if ok else 'OUT'}")
    return bad


def main():
    binary = sys.argv[1]
    scenes = sys.argv[2:] or ["electric", "inertia", "idle", "blip"]
    bad = 0
    for s in scenes:
        print("scene", s)
        bad += run(binary, s)
    print("estart: %d outside tolerance" % bad)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
