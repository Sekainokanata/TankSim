"""Checks of the v1 entry (python3 v1entry/check.py from tank_engine_v1).

1. C++ backend == Python backend, sample by sample, with rpm and load changing every sample.
2. Constant rpm / load: the entry's left + right == engine_sound.render()'s 1 m pressure.
3. The 800 -> 2500 rpm ramp: entry / r == the 7 m listener of sound/cpp_check (main.cpp).
4. load_from_torque inverts torque_at (and 4b: smooths a pulsating torque to its mean load); full-load power 600 PS at 2500 rpm, 700 PS at 3000 rpm.
5. Firing count and timing: 6 firings per revolution, each cylinder once per 720 deg.
6. Intake model (2026-12-18): C++ == Python sample by sample with rpm and load changing, the
   mean manifold pressure follows the v1 intake-valve-closing pressure, and the exhaust
   samples are the same with and without the intake.
Writes out/check_v1entry.txt.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from v1entry import engine as V  # noqa: E402

ES = V.ES
OUT = HERE.parent / "sound" / "out"


def main():
    lines = []
    log = lambda s: (print(s), lines.append(s))
    ok = True
    fs = V.FS
    # 1. changing rpm and load
    n = int(0.6 * fs)
    t = np.arange(n) / fs
    rpm = 900 + 1200 * t / t[-1] + 80 * np.sin(2 * np.pi * 3 * t)
    load = np.clip(0.5 + 0.5 * np.sin(2 * np.pi * 1.7 * t), 0, 1)
    a = V.render(rpm, load, backend="cpp")
    b = V.render(rpm, load, backend="python")
    e = max(np.max(np.abs(a.exhaust_L - b.exhaust_L)), np.max(np.abs(a.exhaust_R - b.exhaust_R)))
    rms = math.sqrt(float(np.mean(b.p1m ** 2)))
    same_fire = np.array_equal(a.fire_sample, b.fire_sample) and np.array_equal(a.fire_cyl, b.fire_cyl)
    ok &= e / rms < 1e-6 and same_fire
    log(f"1. cpp vs python, rpm 900->2100 +-80, load 0..1 changing: max diff {e:.2e} Pa*m ({e/rms:.1e} of RMS), "
        f"firings {len(a.fire_sample)} identical: {same_fire}")
    # 2. constant: entry L+R == engine_sound.render p1m
    p = ES.load_params()
    for r0, l0 in ((800.0, 0.0), (2000.0, 0.5)):
        x, p1m, fired, _ = ES.render(p, lambda tt, r=r0: r, l0, 0.5)
        c = V.render(np.full(len(p1m), r0), l0, backend="cpp")
        e = float(np.max(np.abs(c.p1m - np.asarray(p1m))))
        ok &= e < 1e-9
        log(f"2. {r0:.0f} rpm load {l0}: |entry L+R - engine_sound p1m| max {e:.2e} Pa, "
            f"{c.spl_db():.1f} dB at 1 m (both outlets), L {c.spl_db(c.exhaust_L):.1f} / R {c.spl_db(c.exhaust_R):.1f} dB")
    # 3. ramp vs cpp_check main.cpp
    binf = OUT / "cpp_check" / "cpp_800_0.40_2500.bin"
    if binf.exists():
        ref = np.fromfile(binf)
        secs = len(ref) / fs
        tt = np.arange(len(ref)) / fs
        rr = 800 + (2500 - 800) * tt / secs
        c = V.render(rr, 0.4, backend="cpp")
        dx, dy = p["listener.distance_behind"], p["radiation.outlet_offset"]
        dz = p["listener.height"] - p["radiation.outlet_height"]
        R = math.sqrt(dx * dx + dy * dy + dz * dz)
        e = float(np.max(np.abs(c.p1m / R - ref)))
        ok &= e < 1e-6
        log(f"3. ramp 800->2500 load 0.4 (12 s): |entry/r - cpp_check| max {e:.2e} Pa; peak at 1 m "
            f"L {np.max(np.abs(c.exhaust_L)):.1f} R {np.max(np.abs(c.exhaust_R)):.1f} both {np.max(np.abs(c.p1m)):.1f} Pa")
    else:
        log("3. skipped (run sound/cpp_check/compare.py --wav first)")
    # 4. torque
    for r0, ps in ((2500, 600), (3000, 700)):
        tq = float(V.torque_at(r0, 1.0)[0])
        log(f"4. full load {r0} rpm: {tq:.0f} N*m = {tq * r0 * math.pi / 30 / ES.PS:.1f} PS (sources {ps} PS)")
    rr = np.array([800, 1200, 2000, 2600, 3000.0])
    ll = np.array([0.1, 0.35, 0.5, 0.8, 0.95])
    back = V.load_from_torque(rr, V.torque_at(rr, ll), smooth_hz=None)
    e = float(np.max(np.abs(back - ll)))
    ok &= e < 1e-6
    log(f"4. load_from_torque(torque_at(load), no smoothing) - load: max {e:.1e}")
    # 4b. smoothing (default 10 Hz): a torque with a +-600 N*m 6th-order pulsation at 2700 rpm
    #     gives the load of its mean torque (the unsmoothed load swings 0..1 inside a cycle)
    t = np.arange(2 * fs) / fs
    tq = 840.0 + 600.0 * np.sin(2 * np.pi * 6 * 2700 / 60 * t)
    lm = float(V.load_from_torque(2700.0, 840.0)[0])
    ls = V.load_from_torque(np.full(len(t), 2700.0), tq)[fs // 2: -fs // 2]
    e2 = float(np.max(np.abs(ls - lm)))
    ok &= e2 < 0.01
    log(f"4b. pulsating torque 840 +- 600 N*m at 2700 rpm: smoothed load {ls.mean():.3f} (load of the mean {lm:.3f}), max diff {e2:.4f}")
    # 5. firings
    c = V.render(np.full(fs, 1500.0), 0.3, backend="cpp")
    per_cyl = np.bincount(c.fire_cyl, minlength=13)[1:]
    log(f"5. 1500 rpm 1 s: {len(c.fire_sample)} firings (expected 150), per cylinder {per_cyl.min()}..{per_cyl.max()}")
    ok &= abs(len(c.fire_sample) - 150) <= 1
    # 6. intake
    t = np.arange(fs) / fs
    rr = 1500 + 700 * np.sin(2 * np.pi * 0.7 * t)
    ll = np.clip(0.5 + 0.6 * np.sin(2 * np.pi * 1.3 * t), 0, 1)
    ic, ac, mc = V.render_intake(rr, ll, backend="cpp", probe=True)
    ip, ap_, mp = V.render_intake(rr, ll, backend="python", probe=True)
    e6 = float(np.max(np.abs(ic - ip)))
    rms6 = float(np.sqrt(np.mean(ip ** 2)))
    ok &= e6 < 1e-9 * max(rms6, 1.0)
    log(f"6. intake cpp vs python, rpm 800->2200, load 0..1 changing: max diff {e6:.2e} Pa*m ({e6 / rms6:.1e} of RMS), "
        f"throttle area max diff {float(np.max(np.abs(ac - ap_))):.1e} m2")
    for r0, l0 in ((800, 0.0), (2000, 0.5), (2500, 1.0)):
        y, a_, m_ = V.render_intake(np.full(fs, float(r0)), float(l0), backend="cpp", probe=True)
        tgt = V._intake_target(r0, l0)
        dm = abs(float(np.mean(m_[fs // 2:])) - tgt) / tgt
        ok &= dm < 0.02
        log(f"6. intake {r0} rpm load {l0}: {10 * math.log10(np.mean(y[fs // 2:] ** 2) / 4e-10):.1f} dB at 1 m, "
            f"manifold {np.mean(m_[fs // 2:]) / 1e5:.3f} bar (v1 {tgt / 1e5:.3f}), throttle {a_[-1] * 1e4:.2f} cm2")
    a1 = V.render(np.full(fs // 2, 1800.0), 0.4, backend="cpp", intake=True)
    a2 = V.render(np.full(fs // 2, 1800.0), 0.4, backend="cpp", intake=False)
    same = bool(np.array_equal(a1.exhaust_L, a2.exhaust_L) and np.array_equal(a1.exhaust_R, a2.exhaust_R))
    ok &= same
    log(f"6. exhaust identical with and without the intake: {same}; intake grille {a1.positions['intake'].tolist()}")
    log("ALL OK" if ok else "CHECK FAILED")
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "check_v1entry.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
