"""Listening files for the intake side and the starts.

    python -m estart.scenarios          writes ../out/*.wav, traces and a report

Files (48 kHz, 16-bit stereo; one common gain for all, so loudness compares):
  start_electric.wav          electric starter -> first firings -> idle 800 rpm
  start_inertia.wav           hand-cranked inertia starter -> engage -> idle
  intake_idle_800rpm.wav      intake only, warm idle
  intake_blip.wav             intake only, idle -> throttle blip -> idle
  *_intake_only.wav, *_starter_only.wav, *_exhaust_only.wav   stems of the two starts
  (exhaust: engine sound v1 once the engine runs, stand-in before; 2026-12-17)
  traces/*.csv, *_events.json             crank speed, angle, starter state,
                                          firing events (for the v1 hookup)
"""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path

import numpy as np
from scipy.io import wavfile

from . import acoustics as A
from . import model as M
from .model import FS

OUT = M.ROOT / "out"

# 2026-12-17: exhaust from engine sound v1 (tank_engine_v1/v1entry) once the
# engine runs; the stand-in exhaust stays below that (v1 has no start model).
# ESTART_EXHAUST=standin gives the first version.
V1_DIR = Path(os.environ.get("TANK_ENGINE_V1_DIR", M.ROOT.parent.parent / "tank_engine_v1"))
USE_V1 = os.environ.get("ESTART_EXHAUST", "v1") == "v1"
V1_RPM_MIN, V1_RPM_FULL = 300.0, 450.0      # v1 table starts at 300 rpm; full v1 from 450 (= "caught")


def _v1():
    sys.path.insert(0, str(V1_DIR))
    from v1entry import engine as V1          # noqa: E402
    return V1


def _smooth(x, sec):
    k = max(1, secs(sec))
    return np.convolve(x, np.ones(k) / k, mode="same")


def exhaust(r, dist=8.0):
    """Exhaust at `dist` m. Returns (left outlet, right outlet, info). Before the
    first firing and below 300 rpm: the stand-in (put half on each outlet);
    from 300 to 450 rpm a cross-fade; above: v1. v1's load comes from the net
    crank torque J dw/dt (the engine runs free, no drive line), averaged over
    0.15 s (about two crank turns at idle)."""
    sb = A.exhaust_standin(r, dist)
    if not USE_V1:
        return 0.5 * sb, 0.5 * sb, {"exhaust": "standin"}
    V1 = _v1()
    rpm = r["rpm"]
    w = np.clip((rpm - V1_RPM_MIN) / (V1_RPM_FULL - V1_RPM_MIN), 0, 1)
    fired = r["ev_fired"]
    if fired.any():
        w[:int(r["ev_sample"][np.argmax(fired)])] = 0.0
    else:
        w[:] = 0.0
    w = _smooth(w, 0.05)
    omega = rpm * 2 * np.pi / 60
    T = M.EN["inertia"] * _smooth(np.gradient(_smooth(omega, 0.15)) * FS, 0.15)
    rpm_v = np.maximum(rpm, V1_RPM_MIN)
    load, rep = V1.load_from_torque(rpm_v, T, report=True)
    res = V1.render(rpm_v, load)
    xl, xr = res.exhaust_L / dist, res.exhaust_R / dist
    info = {"exhaust": "v1 above 300-450 rpm after the first firing, stand-in before",
            "v1_load_max": round(float(load.max()), 3), "v1_load_report": rep}
    return (1 - w) * 0.5 * sb + w * xl, (1 - w) * 0.5 * sb + w * xr, info


def secs(x):
    return int(round(x * FS))


def electric():
    dur = 13.0
    n = secs(dur)
    t = np.arange(n) / FS
    engage = 0.8
    thr = np.full(n, M.IN["throttle_start"])
    st = np.where(t > engage, M.ELECTRIC, M.OFF)
    ign = np.ones(n)
    r = M.run(thr, st, ign, warm=0.0, seed=4)
    catch = np.argmax(r["rpm"] > 450)
    rel = catch + secs(0.15)
    st[rel:] = M.OFF
    thr[rel + secs(2.0):] = -1.0                 # back to the idle setting
    r = M.run(thr, st, ign, warm=0.0, seed=4)
    ev = {"engage": [secs(engage)], "release": [rel]}
    return r, ev, A.electric_starter_sound(r, ev)


def inertia():
    dur = 24.0
    n = secs(dur)
    t = np.arange(n) / FS
    spin0, spin1, eng = 0.6, 13.6, 14.3
    st = np.full(n, M.OFF)
    st[(t >= spin0) & (t < spin1)] = M.INERTIA_SPIN
    st[t >= eng] = M.INERTIA_ENGAGE
    thr = np.full(n, M.IN["throttle_start"])
    ign = (t > 13.9).astype(int)
    r = M.run(thr, st, ign, warm=0.0, seed=7)
    catch = np.argmax(r["rpm"] > 450) if (r["rpm"] > 450).any() else n - 1
    rel = catch + secs(0.3)
    st[rel:] = M.OFF
    thr[rel + secs(2.0):] = -1.0
    r = M.run(thr, st, ign, warm=0.0, seed=7)
    ev = {"crank_on": [secs(spin0)], "engage": [secs(eng)], "release": [rel]}
    return r, ev, A.inertia_starter_sound(r, ev)


def idle(warm=1.0, dur=10.0, blip=False):
    n = secs(dur)
    t = np.arange(n) / FS
    thr = np.full(n, -1.0)
    if blip:
        on = (t > 4.0) & (t < 5.6)
        ramp = np.clip((t - 4.0) / 0.25, 0, 1) * np.clip((5.6 - t) / 0.15, 0, 1)
        thr[on] = 0.008 + 0.055 * ramp[on]
    st = np.full(n, M.OFF)
    r = M.run(thr, st, np.ones(n), warm=warm, seed=9, omega0=800 * 2 * np.pi / 60)
    return r


def stereo(*parts):
    """parts: (mono, pan 0..1). Simple constant-power pan."""
    n = len(parts[0][0])
    out = np.zeros((n, 2))
    for x, pan in parts:
        out[:, 0] += x * np.cos(pan * np.pi / 2)
        out[:, 1] += x * np.sin(pan * np.pi / 2)
    return out


def fade(x, t_in=0.05, t_out=0.3):
    n = len(x)
    w = np.ones(n)
    a, b = secs(t_in), secs(t_out)
    w[:a] = np.linspace(0, 1, a)
    w[-b:] = np.linspace(1, 0, b)
    return x * w[:, None]


def trace(name, r):
    (OUT / "traces").mkdir(parents=True, exist_ok=True)
    step = FS // 1000
    cols = {
        "t_s": np.arange(0, len(r["rpm"]), step) / FS,
        "rpm": r["rpm"][::step], "cycle_angle_deg": r["theta_deg"][::step],
        "starter_torque_Nm": r["starter_torque"][::step], "starter_rpm": r["starter_rpm"][::step],
        "clutch_slip_rpm": r["clutch_slip_rpm"][::step], "throttle": r["throttle"][::step],
        "plenum_kPa": r["p_plenum"][::step].mean(1) / 1000,
    }
    hdr = ",".join(cols)
    np.savetxt(OUT / "traces" / f"{name}.csv", np.column_stack(list(cols.values())),
               delimiter=",", header=hdr, comments="", fmt="%.5g")
    ev = [{"t_s": round(int(s) / FS, 5), "cylinder": int(c), "fired": bool(f)}
          for s, c, f in zip(r["ev_sample"], r["ev_cyl"], r["ev_fired"])]
    (OUT / "traces" / f"{name}_events.json").write_text(json.dumps(ev), encoding="utf-8")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    files, info = {}, {}
    for name, fn in (("start_electric", electric), ("start_inertia", inertia)):
        r, ev, starter = fn()
        intake, _ = A.intake_sound(r)
        exl, exr, exinfo = exhaust(r)
        ticks = A.valvetrain_ticks(r)
        files[name] = fade(stereo((intake, 0.55), (starter, 0.5), (exl, 0.15), (exr, 0.35), (ticks, 0.5)))
        files[name + "_exhaust_only"] = fade(stereo((exl, 0.15), (exr, 0.35)))
        last = slice(-secs(2.0), None)            # idle at the end of the file
        lv = lambda x: (round(float(10 * np.log10(np.mean(x[last] ** 2) / 4e-10)), 1) if np.any(x[last]) else None)  # noqa: E731
        files[name + "_intake_only"] = fade(stereo((intake, 0.5)))
        files[name + "_starter_only"] = fade(stereo((starter, 0.5)))
        trace(name, r)
        fired = r["ev_fired"]
        first = int(r["ev_sample"][np.argmax(fired)]) if fired.any() else -1
        info[name] = {
            "first_firing_s": round(first / FS, 3) if first >= 0 else None,
            "cranking_rpm_mean": round(float(np.median(r["rpm"][(r["starter_torque"] > 0)
                                                               & (r["rpm"] > 20)])), 1)
            if (r["starter_torque"] > 0).any() else None,
            "peak_rpm": round(float(r["rpm"].max())),
            "final_rpm": round(float(r["rpm"][-secs(1):].mean())),
            "misfires_before_idle": int((fired[:60] == 0).sum()),
            "peak_cyl_pressure_bar": round(float(r["p_cyl"].max() / 1e5), 1),
            "idle_plenum_kPa": round(float(r["p_plenum"][-secs(1):].mean() / 1000), 1),
            **exinfo,
            "idle_last2s_db_spl_at_8m": {"exhaust_L_plus_R": lv(exl + exr), "intake": lv(intake),
                                         "starter": lv(starter), "ticks": lv(ticks),
                                         "all": lv(intake + starter + exl + exr + ticks)},
        }
        print(name, info[name], flush=True)
    r = idle(dur=14.0)
    cut = secs(4.0)
    rr = {k: (v[cut:] if isinstance(v, np.ndarray) and v.ndim and len(v) == len(r["rpm"]) else v)
          for k, v in r.items()}
    files["intake_idle_800rpm"] = fade(stereo((A.intake_sound(rr)[0], 0.5)), t_in=0.4)
    info["intake_idle_800rpm"] = {"rpm_mean": round(float(rr["rpm"].mean())),
                                  "plenum_kPa": round(float(rr["p_plenum"].mean() / 1000), 1)}
    r = idle(blip=True, dur=9.0)
    files["intake_blip"] = fade(stereo((A.intake_sound(r)[0], 0.5))[secs(2.0):], t_in=0.4)
    info["intake_blip"] = {"peak_rpm": round(float(r["rpm"].max()))}
    trace("intake_blip", r)
    # two groups, each with one common gain: full mixes and starter stems,
    # and the intake-only files (much quieter; own gain so they can be heard)
    groups = {"mix": [k for k in files if "intake" not in k],
              "intake": [k for k in files if "intake" in k]}
    for gname, names in groups.items():
        peak = max(np.abs(files[k]).max() for k in names)
        gain = 10 ** (-1 / 20) / peak
        for name in names:
            wavfile.write(OUT / f"{name}.wav", FS, (files[name] * gain * 32767).astype(np.int16))
        info[f"common_gain_db_{gname}"] = round(20 * np.log10(gain), 2)
    (OUT / "report.json").write_text(json.dumps(info, indent=1), encoding="utf-8")
    return info


if __name__ == "__main__":
    main()
