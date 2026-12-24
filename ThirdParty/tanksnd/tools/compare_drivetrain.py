"""C++ drivetrain vs the Python prototype (tests/ref/dt_*.json from ref_drivetrain.py).

    python3 tools/compare_drivetrain.py path/to/tanksnd_render [01 03 ...]

Checks per scenario:
  1. chain + sequencer: traces every 1 ms (engine, gearbox, sprocket speeds,
     vehicle speed, yaw, clutch / dog / half-shaft / brake / steering-clutch /
     synchro torques), hyd and gear per block, every sequencer event (time and
     value), the number of ratchet ticks. Literal port -> tight tolerances.
  2. deterministic sources (final drives): one 4096-sample window, relative error.
  3. every source: RMS and third-octave levels over the clip (random parts
     use another RNG, so these are statistical; tolerances per source below).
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
# (rms dB, band dB) per source.
#
# The chain, the sequencer, the force *levels* and the deterministic final
# drives are checked tightly (traces, events, forces_rms, sample windows).
# The radiated sound of the other sources is checked statistically, with the
# tolerance set by how much the Python reference itself moves (measured
# 2026-12-16, see 作業メモ_2026-12-16_cpp.md §駆動系):
#  - loose-gear rattle is chaotic: scaling w2/w3 by (1 + 1e-12) in Python moves
#    hull_front in 06_pivot by +1.7 dB rms and -7.0 dB in one third-octave,
#    gearbox_case by up to 5.1 dB in a band. The C++ chain matches Python to
#    ~1e-7 relative, so only statistics can be compared.
#  - friction and churn noise use another random generator (xoshiro, not
#    numpy). Python with seeds 8/9/10 instead of 7 moves single bands by up to
#    4.4 dB (main_clutch), 4.8 dB (brake_R), 5.2 dB (steering_case).
#  - linkage events draw random amplitudes per event (Python: up to 5.3 dB rms).
# Tolerances = a little above the largest Python self-scatter seen.
# 2026-12-18 (v3, auxiliary load in the chain): 06_pivot gearbox_case moved with the new
# engine speed history; Python itself with J_e x (1 + {0, +-1e-12, 3e-12}) gives 96.54-97.06 dB
# (0.52 dB), C++ 97.25 dB vs 96.59 (+0.66). gearbox_case rms tolerance 0.6 -> 1.0 dB.
# 2026-12-22 (gearbox of D 656/21): main_clutch 1.5 -> 2.5 dB rms: the plates' friction is now
# quieter, so in 01_launch one release click with a random amplitude (0.8..1.2) sets the level.
# brake_R 7 -> 8 dB per band: at 794 Hz the reference (seed 7) lies 3.3-5.7 dB below Python's own
# seeds 8-11.
TOL = {
    "gearbox_case": (1.0, 6.0), "steering_case": (1.0, 6.0), "final_drive_L": (0.05, 0.3),
    "final_drive_R": (0.05, 0.3), "hull_front": (3.0, 8.0), "main_clutch": (2.5, 5.5),
    "brake_L": (1.5, 8.0), "brake_R": (1.5, 8.0), "linkage": (6.0, 10.0), "hydraulics": (1.0, 3.0),
    "coupling_L": (0.5, 2.0), "coupling_R": (0.5, 2.0),
}
# force points whose level depends on random event amplitudes
FORCE_LOOSE = ("linkage/", "/valve", "/fork", "/synchro", "/release")
FORCE_TOL_DB, FORCE_LOOSE_TOL_DB = 1.0, 4.0
# 2026-12-18 (MSVC): in 04_brake the 1st-gear main mesh only rattles at standstill, so its level
# is set by a few strikes. With chain parameters scaled by (1 +- 1e-13) it moves -0.03 .. +3.01 dB
# (C++ g++ build vs Python +0.48 dB). Checked with the loose tolerance there.
# 2026-12-24: the same for wheels 5 and 6 at idle in neutral, where every pair only rattles. The same source
# gives -0.35 dB (g++ -O2), +0.77 (with FMA), +1.57 (-O3 -ffast-math) and +1.05 (MSVC); no other point there
# leaves +-0.2 dB.
FORCE_RATTLE = {"04_brake": ("gearbox/mesh_1_2",), "05_idle_neutral": ("gearbox/mesh_5_6",)}
WINDOW_MIN_DB = 0.0       # below 20 uPa the sample-window check is meaningless
# The Kv limiter (gears.kv_limit) is non-causal in Python (centred running max,
# zero-phase smoothing); the C++ one is causal, so its slowly varying gain lags
# by ~10-20 ms. Where Python's limiter acts on a final-drive mesh, the sample
# window can only match to a few per cent; the rms / band tolerances still hold.
WINDOW_KV_TOL = 0.1
# 2026-12-17 v2: with stiffness_force_scale 0.12 the 8th-gear final drive sits on the limiter
# all the time and the window error came out at 0.1003 (rms still within 0.01 dB). Where the
# limiter acts more than half the time, allow 0.15 (causal envelope in C++ vs non-causal in Python).
WINDOW_KV_TOL_FULL = 0.15
KV_FD_TOL = (0.3, 0.5)          # rms, band dB of a final drive where the limiter acts
NEAR_SILENT_TOL = (1.0, 3.0)   # final drive below 20 uPa (idle in neutral): rms, band
# both below: silent source, nothing to compare. 2026-12-22: -100 -> -15 dB SPL. A final drive at
# standstill in neutral only holds the ring-out of the start-up step (about 1e-6 Pa after the
# 1 s lead-in), and that step differs with the causal Kv limiter (-24 vs -22 dB).
SILENT_DB = -15.0


# 2026-12-18 (本拠の MSVC ビルド): 04_brake fails the sample-by-sample trace check on MSVC
# (T_dog 10 / 9,200, T_bL 2.2 / 4,080) and passes on g++. The cause is not the brake friction
# (LuGre, continuous, no stick/slip threshold) but the standstill rattle that follows: with the
# tank braked and the dog clutch in its backlash, the shafts creep and strike the dog / barrel
# coupling gaps at times set by that slow creep. Scaling one chain parameter (J_e, M or the brake
# mu) by (1 + 1e-13) moves those strikes in this build by the same amount (T_dog up to 8.8e-3 of
# its range, 2-24 samples out of 27,003); every other scenario stays within 1e-6. So a trace
# that fails sample by sample is checked by its statistics instead: the share of samples outside
# the sample tolerance, its rms and its mean. Real errors (a parameter off by 1e-4) fail these
# by far (thousands of samples, rms 1e-5 to 1e-4). See 作業メモ_2026-12-17_cpp.md §13.
STAT_MAX_BAD_SHARE = 0.01   # samples outside the sample tolerance
STAT_RMS_TOL = 1e-5         # relative rms difference
STAT_MEAN_TOL = 1e-5        # mean difference relative to the reference rms


def trace_stats_ok(got, ref, tol):
    nbad = int(np.count_nonzero(np.abs(got - ref) > tol))
    rr = float(np.sqrt(np.mean(ref ** 2)))
    if rr < 1e-12:
        return False, nbad, 0.0, 0.0
    drms = float(np.sqrt(np.mean(got ** 2))) / rr - 1.0
    dmean = float(np.mean(got) - np.mean(ref)) / rr
    ok = (nbad <= STAT_MAX_BAD_SHARE * len(ref) and abs(drms) <= STAT_RMS_TOL
          and abs(dmean) <= STAT_MEAN_TOL)
    return ok, nbad, drms, dmean


def tr_tol(name, ref):
    scale = max(float(np.max(np.abs(ref))), 1e-9)
    return 1e-6 * scale + 1e-6


def main():
    exe = sys.argv[1]
    sel = sys.argv[2:]
    bad = 0
    for f in sorted(REF.glob("dt_*.json")):
        R = json.loads(f.read_text(encoding="utf-8"))
        name = R["scenario"]
        if sel and not any(name.startswith(x) for x in sel):
            continue
        with tempfile.TemporaryDirectory() as d:
            r = subprocess.run([exe, "drivetrain", name, "--raw", d, "--data", str(HERE / "data")],
                               capture_output=True, text=True, encoding="utf-8", errors="replace")
            if r.returncode != 0:
                print(r.stdout, r.stderr); bad += 1; continue
            perf = [l for l in r.stdout.splitlines() if "real time" in l]
            print(f"== {name}  ({perf[0].strip() if perf else ''})")
            # ---- 1. traces
            worst = []
            for k, ref in R["traces"].items():
                ref = np.asarray(ref)
                got = np.fromfile(Path(d) / f"trace_{k}.f32", np.float32).astype(float)
                m = min(len(ref), len(got))
                err = float(np.max(np.abs(got[:m] - ref[:m]))) if m else 0.0
                scale = max(float(np.max(np.abs(ref))), 1e-9)
                # float32 storage: 1e-6 relative of the trace's range is the floor
                tol = 2e-4 * scale + 1e-6
                ok = err <= tol
                note = ""
                if not ok and m:
                    sok, nbad, drms, dmean = trace_stats_ok(got[:m], ref[:m], tol)
                    note = (f" (statistics: {nbad} of {m} samples outside, rms {drms:+.1e}, mean {dmean:+.1e}"
                            + (" -> ok)" if sok else " !!)"))
                    ok = sok
                worst.append((k, err, scale, ok, note))
                bad += 0 if ok else 1
            txt = ", ".join(f"{k} {e:.2g}/{s:.3g}" + n + ("" if ok else " !!") for k, e, s, ok, n in worst)
            print("  traces max error / range:", txt)
            for key in ("hyd", "gear"):
                ref = np.asarray(R[key])
                got = np.fromfile(Path(d) / f"trace_{key}.f32", np.float32).astype(float)
                e = float(np.max(np.abs(got[:len(ref)] - ref)))
                ok = e < 1e-5
                bad += 0 if ok else 1
                print(f"  {key} per block: max error {e:.2g}" + ("" if ok else " !!"))
            lines = [l.split() for l in (Path(d) / "events.txt").read_text(encoding="utf-8").splitlines() if l and not l.startswith("#")]
            nr = int((Path(d) / "events.txt").read_text(encoding="utf-8").splitlines()[0].split()[-1])
            got_ev = [(float(a), b, float(c)) for a, b, c in lines if b != "dog_engage"]
            ref_ev = [(t, n, v) for t, n, v in R["events"] if n != "dog_engage"]
            ev_ok = len(got_ev) == len(ref_ev) and all(
                g[1] == r_[1] and abs(g[0] - r_[0]) < 1e-6 and abs(g[2] - r_[2]) <= 1e-3 * max(1, abs(r_[2]))
                for g, r_ in zip(got_ev, ref_ev))
            r_ok = abs(nr - R["ratchet"]) <= max(1, 0.02 * R["ratchet"])
            bad += (0 if ev_ok else 1) + (0 if r_ok else 1)
            print(f"  events: {len(got_ev)} (Python {len(ref_ev)})" + ("" if ev_ok else " !! differ")
                  + f", ratchet ticks {nr} (Python {R['ratchet']})" + ("" if r_ok else " !!"))
            if not ev_ok:
                for g, r_ in list(zip(got_ev, ref_ev))[:40]:
                    if g[1] != r_[1] or abs(g[0] - r_[0]) > 1e-6:
                        print("    C++", g, " Python", r_)
            # ---- 2 + 3. sources
            for s, ref in R["sources"].items():
                got_sig = np.fromfile(Path(d) / f"{s}.f32", np.float32).astype(float)
                g = stats(got_sig)
                if ref["rms_db"] < SILENT_DB and g["rms_db"] < SILENT_DB:
                    print(f"  {s:14s} silent in both"); continue
                tol_s = TOL[s]
                kvl = 0.0
                if "window" in ref:
                    kvl = max(R.get("kv_limited", {}).get(f"fd_spur_{s[-1]}", 0.0),
                              R.get("kv_limited", {}).get(f"fd_planet_{s[-1]}", 0.0))
                    if kvl > 1e-3:
                        tol_s = KV_FD_TOL
                if "window" in ref and ref["rms_db"] < WINDOW_MIN_DB and g["rms_db"] < WINDOW_MIN_DB:
                    tol_s = NEAR_SILENT_TOL
                ok, dr, wb, wfc = compare(ref, g, *tol_s)
                extra = ""
                if "window" in ref and ref["rms_db"] > WINDOW_MIN_DB:
                    wtol = (WINDOW_KV_TOL_FULL if kvl > 0.5 else WINDOW_KV_TOL) if kvl > 1e-3 else 2e-3
                    w0 = ref["window_start"]
                    a = np.asarray(ref["window"]); b = got_sig[w0:w0 + len(a)]
                    rel = float(np.sqrt(((b - a) ** 2).mean() / max((a ** 2).mean(), 1e-30)))
                    wok = rel < wtol
                    ok = ok and wok
                    extra = f", window rel. error {rel:.2g}" + (f" (Kv limiter acts {kvl:.1%} of the time, tol {wtol:g})" if kvl > 1e-3 else "") + ("" if wok else " !!")
                bad += 0 if ok else 1
                print(f"  {s:14s} rms {g['rms_db']:6.1f} dB (Python {ref['rms_db']:6.1f}, {dr:+.2f}), "
                      f"worst band {wb:+.2f} dB @ {wfc:.0f} Hz" + extra + ("" if ok else "   !! outside tolerance")
                      if wfc else f"  {s:14s} rms {dr:+.2f}" + extra)
            # ---- 4. force levels per input point (render.DEBUG)
            fr = dict(l.split() for l in (Path(d) / "forces_rms.txt").read_text(encoding="utf-8").splitlines())
            fbad = []
            for key, rv in R.get("forces_rms", {}).items():
                gv = float(fr.get(key, "nan"))
                if not (rv > 1e-6 or gv > 1e-6):
                    continue
                dd = 20 * np.log10(max(gv, 1e-30) / max(rv, 1e-30))
                tol = FORCE_LOOSE_TOL_DB if (any(x in key for x in FORCE_LOOSE)
                                             or key in FORCE_RATTLE.get(name, ())) else FORCE_TOL_DB
                if abs(dd) > tol:
                    fbad.append(f"{key} {dd:+.2f} dB")
            bad += len(fbad)
            print(f"  force levels: {len(R.get('forces_rms', {}))} points" +
                  (", outside: " + "; ".join(fbad) if fbad else ", all within tolerance"))
    print("outside tolerance:", bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
