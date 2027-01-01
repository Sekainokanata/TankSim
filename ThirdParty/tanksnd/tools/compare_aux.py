"""C++ auxiliary units vs the Python prototype (tests/ref/aux_*.json from ref_aux.py).

    python3 tools/compare_aux.py path/to/tanksnd_render [scene ...]

Checks per scene:
  1. literal parts: fan speed and clutch slip per side, the 9 traverse
     mechanics outputs (traces every 1 ms) and the generator relay switching
     samples (exact).
  2. drive-point force levels (RMS of every modal-bank input).
  3. every source: RMS and third-octave levels. Noise, jitter and event
     amplitudes use this library's RNG, so this check is statistical. The
     tolerance per source comes from the Python reference itself: ref_aux.py
     --scatter renders three other seed sets; tolerance = 1.5 x the largest
     difference seen there, at least (0.5 dB rms, 2 dB band).
Exit code 1 if anything is outside its tolerance.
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

REF = HERE / "tests" / "ref"
TRACE_REL = 2e-6          # of the trace's range or level (float32 output)
MIN_TOL = (0.5, 2.0)
WINDOW = 25.0
# 2026-12-18 (review v4, fan_stage_switch_2000rpm): Python switches the fan stage at sample
# round(t * FS), tanksnd at the first 256-sample block that starts at or after t (as UE calls
# tanksnd_aux_set_fan_stage between blocks), so the C++ switch is up to one block (5.3 ms) late
# (3.0 s -> +128 samples; 8.0 s falls on a block boundary). For SWITCH_WINDOW s after each switch
# a trace sample may match the Python trace anywhere within +-SHIFT_MS; elsewhere sample by sample.
SWITCH_WINDOW = 1.0
SHIFT_MS = 6
TRACE_DT = 1e-3            # traces are written every 48 samples


def shift_err(got, ref, s):
    """Distance of each sample of got from the range ref takes within +-s samples."""
    from numpy.lib.stride_tricks import sliding_window_view as swv
    w = swv(np.pad(ref, s, mode="edge"), 2 * s + 1)
    return np.maximum(0.0, np.maximum(w.min(1) - got, got - w.max(1)))
# Tolerance = SCATTER_K x the largest difference between the Python reference
# and three other Python seeds.  Three seeds underestimate the spread, and the
# reference seed itself can be an outlier (all_aux_idle traverse_gearbox at
# 1 kHz: Python seeds -1.7..-3.0 dB from the reference, C++ seeds 0..5 -1.4..-4.7).
SCATTER_K = 2.0
# force points: (dB tolerance) by kind.
#  deterministic given the literal parts: ring contact, spur, relay, slots,
#  vane ripple (random phases only -> level fixed), fan gearbox meshes;
#  random-amplitude pulses / noise: wider.
FORCE_TOL = {"default": 0.3, "random": 2.0, "grit": 4.0}
FORCE_RANDOM = ("/race_", "/relief", "/worm", "/chain", "/detent", "/brush", "/mount")


# The two fans of one side turn at the same speed, so at an inlet their blade
# tones add with a fixed random phase between them (chosen by the noise seed).
# Two equal tones give anything from cancellation to +3 dB over the power sum,
# so one Python render and one C++ render can differ by several dB in level
# and much more in a tone band.  Measured: C++ seeds 1..8 give inlet levels
# 63.8..66.8 dB, Python seeds 63.3..65.1 dB (fan_stage1_idle).
COHERENT = {"fan_inlet_L": (4.0, 12.0), "fan_inlet_R": (4.0, 12.0)}
# The blade tones of the outlets waver at random (8 Hz), which moves the level of one render by 0.13 dB (one sigma: Python
# seeds 100..111, C++ seeds 0..15 of fan_stage2_high, means 102.35 and 102.38 dB), so two differ by more than 0.5 dB once in a
# hundred times, and there are 32 pairs. 0.7 dB is 3.6 sigma of the difference.
COHERENT |= {f"fan{i}_outlet": (0.7, 2.0) for i in (1, 2, 3, 4)}


def ftol(name):
    # race forces are dominated by 60..90 sparse grit hits whose sizes are spread over a decade
    # (log-uniform) and which fall on one of three points at random. The rms of one point is so
    # scattered that one seed says little (traverse_manual, 2026-12-23: C++ seeds 0..39 0.84..2.14,
    # Python 0..399 0.78..2.09 for 99 %), so the three are compared as one (2.1..3.2 and 1.8..3.1).
    if "/race_" in name:
        return FORCE_TOL["grit"]
    return FORCE_TOL["random"] if any(s in name for s in FORCE_RANDOM) else FORCE_TOL["default"]


def join_races(forces):
    """race_a, race_b, race_c -> their power sum race_abc."""
    out = {k: v for k, v in forces.items() if "/race_" not in k}
    for k in forces:
        if k.endswith("/race_a"):
            out[k + "bc"] = sum(forces.get(k[:-1] + c, 0.0) ** 2 for c in "abc") ** 0.5
    return out


def scatter_tol(R, src):
    tr, tb = 0.0, 0.0
    ref = R["sources"][src]
    for alt in R.get("scatter", []):
        if src not in alt:
            continue
        _, d, w, _ = compare(ref, alt[src], 1e9, 1e9, WINDOW)
        tr, tb = max(tr, abs(d)), max(tb, abs(w))
    rmin, bmin = MIN_TOL
    if src in COHERENT:
        rmin, bmin = COHERENT[src]
    return max(rmin, SCATTER_K * tr), max(bmin, SCATTER_K * tb), tr, tb


def main():
    global SCN
    SCN = json.loads((HERE / "data" / "auxiliary.json").read_text(encoding="utf-8")).get("scenes", {})
    exe = sys.argv[1]
    sel = sys.argv[2:]
    bad = 0
    for f in sorted(REF.glob("aux_*.json")):
        R = json.loads(f.read_text(encoding="utf-8"))
        name = R["scene"]
        if sel and name not in sel:
            continue
        switches = [float(t) for t, _ in SCN.get(name, {}).get("stage_switch", [])]
        with tempfile.TemporaryDirectory() as d:
            r = subprocess.run([exe, "aux", name, "--raw", d, "--data", str(HERE / "data")], capture_output=True,
                               text=True, encoding="utf-8", errors="replace")
            if r.returncode != 0:
                print(r.stdout, r.stderr); bad += 1; continue
            perf = [l for l in r.stdout.splitlines() if "real time" in l]
            print(f"== {name}  ({perf[0].split(':', 1)[1].strip() if perf else ''})")
            # ---- 1. traces + relay
            for k, ref in R["traces"].items():
                ref = np.asarray(ref)
                got = np.fromfile(Path(d) / f"trace_{k}.f32", np.float32).astype(float)
                m = min(len(ref), len(got))
                rng = max(float(ref.max() - ref.min()), float(np.max(np.abs(ref))) if m else 0.0, 1e-12)
                e = np.abs(got[:m] - ref[:m])
                if switches and m:
                    near = np.zeros(m, bool)
                    tt = np.arange(m) * TRACE_DT
                    for ts in switches:
                        near |= (tt >= ts) & (tt < ts + SWITCH_WINDOW)
                    e = np.where(near, shift_err(got[:m], ref[:m], SHIFT_MS), e)
                err = float(np.max(e)) if m else 0.0
                ok = len(ref) == len(got) and err <= TRACE_REL * rng + 1e-9
                bad += not ok
                if not ok or "-v" in sys.argv:
                    print(f"  trace {k:9s} max err {err:.3g} (range {rng:.3g}) {'ok' if ok else 'FAIL'}")
            ftxt = (Path(d) / "forces_rms.txt").read_text(encoding="utf-8").splitlines()
            relay = [int(l.split()[1]) for l in ftxt if l.startswith("#relay")]
            if R["kind"] in ("gen", "all"):
                ok = relay == R["relay"]
                bad += not ok
                print(f"  relay switching samples {relay} {'ok' if ok else 'FAIL vs ' + str(R['relay'])}")
            # ---- 2. force levels
            fc = join_races({l.split()[0]: float(l.split()[1]) for l in ftxt if not l.startswith("#")})
            worst = (0.0, "")
            for k, v in join_races(R["forces"]).items():
                if k not in fc:
                    print(f"  force {k}: missing in C++"); bad += 1; continue
                if v <= 1e-9 and fc[k] <= 1e-9:
                    continue
                dd = 20 * np.log10(max(fc[k], 1e-30) / max(v, 1e-30))
                ok = abs(dd) <= ftol(k)
                bad += not ok
                if not ok:
                    print(f"  force {k}: {dd:+.2f} dB (tol {ftol(k)}) FAIL")
                if abs(dd) > abs(worst[0]):
                    worst = (dd, k)
            print(f"  forces: {len(R['forces'])} points, largest difference {worst[0]:+.2f} dB ({worst[1]})")
            # ---- 3. sources
            for s in R["silent"]:
                p = Path(d) / f"{s}.f32"
                if p.exists() and np.any(np.fromfile(p, np.float32) != 0):
                    print(f"  {s}: should be silent FAIL"); bad += 1
            for s, ref in R["sources"].items():
                got = stats(np.fromfile(Path(d) / f"{s}.f32", np.float32).astype(float))
                tr, tb, sr, sb = scatter_tol(R, s)
                ok, dr, wb, wfc = compare(ref, got, tr, tb, WINDOW)
                bad += not ok
                print(f"  {s:17s} rms {got['rms_db']:6.1f} dB ({dr:+.2f}, tol {tr:.2f}; Python scatter {sr:.2f})"
                      f"  worst band {wb:+.2f} dB at {wfc} Hz (tol {tb:.1f}; scatter {sb:.1f}) {'ok' if ok else 'FAIL'}")
    print("outside tolerance:", bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
