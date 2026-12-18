"""Listening WAVs: the existing dry sources (track, engine stand-in, aux)
through the propagation chain.  Writes out/common/*.wav (32-bit PCM, one gain for all
files, so loudness compares between files), out/normalized/*.wav (each file
at -20 dBFS RMS) and out/render_report.json.
Run from outside the shared folder (numba cache):  cd /tmp && python3 <path>/scripts/make_wavs.py
Options:
  --quick               one file only (dist_050m_concrete)
  (default)             engine v1 exhausts (tank_engine_v1), 2,000 rpm, no load; intake and
                        valvetrain ticks stay the stand-in's (v1 has no model of them)
  --engine-standin      the old stand-in engine (tank_track_sound/engine_start) for everything
  --engine-npz FILE     engine outlets from a file instead (exhaust_L, exhaust_R, intake
                        [, valvetrain] [, rpm] as Pa*m at 48 kHz; see INTERFACE.md)
  --no-drivetrain       skip the drivetrain files (dt_*)
Positions: common vehicle frame (tank_common/vehicle_frame.yaml), 2026-12-17."""
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.io import wavfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tprop import render as R, sources as SR  # noqa: E402

FS = R.FS
SC = R.PAR["scenarios"]
V = SC["passby_speed_kmh"]["value"] / 3.6
OFF = SC["passby_offset_m"]["value"]
HALF = SC["passby_half_length_m"]["value"]
DISTS = SC["distances_m"]["value"]
T_SRC = 2 * HALF / V + 4.0           # source duration (s)
TC = T_SRC / 2                       # tank centre passes x = 0 at source time TC
XC = 0.5 * (SR.CF.common("hull.front_x") + SR.CF.common("hull.rear_x"))   # hull centre X = -1.908 (was -1.6, a guess)
PRE = 1.5                            # engine stand-in start-up transient, dropped
C = R.atmos.sound_speed(R.PAR["atmosphere"]["temperature_c"]["value"])
OUT = ROOT / "out"
quick = "--quick" in sys.argv

t_all = time.time()
n = int(T_SRC * FS)
npre = int(PRE * FS)
if "--engine-npz" in sys.argv:              # engine outlets from a file
    en, rpm = SR.engine_npz(sys.argv[sys.argv.index("--engine-npz") + 1], n)
    if any(len(s.sig) < n for s in en):
        sys.exit(f"engine npz shorter than {T_SRC:.1f} s")
    rpm = np.full(n, 2000.0) if rpm is None else rpm
    engine_kind = "npz"
elif "--engine-standin" in sys.argv:        # the old stand-in for both outlets
    en, rpm = SR.engine(n + npre)
    for s in en:
        s.sig = s.sig[npre:]
    rpm = rpm[npre:]
    engine_kind = "stand-in (tank_track_sound/engine_start)"
else:                                        # default since 2026-12-17: engine v1, 2,000 rpm, no load
    en, rpm, engine_kind = SR.engine_v1(n, 2000.0, 0.0)
ax = [s for s in SR.aux(rpm * np.pi / 30) if np.sqrt(np.mean(s.sig ** 2)) > 1e-4]
base = en + ax
tracks = {}
for g in ("concrete", "soil"):
    tracks[g] = SR.track(np.full(n, V), g)
print(f"sources ready {time.time() - t_all:.0f} s, rpm {rpm.mean():.0f}", flush=True)


def srcs(ground):
    return tracks[SR.TRACK_GROUND[ground]] + base


def road():                                    # hull centreline on world Y = 0, moving +X
    return R.straight(-XC - V * TC, -SR.YC, V)   # SR.YC = 0 in the common frame


def cond(g, walls=None):
    a = R.PAR["atmosphere"]
    return R.Conditions(a["temperature_c"]["value"], a["humidity_rh"]["value"], a["pressure_kpa"]["value"],
                        g, walls or [])


jobs = []
for g in ("concrete", "grass"):
    for D in DISTS:
        jobs.append((f"dist_{D:03d}m_{g}", g, np.array([0.0, float(D), 1.6]), -np.pi / 2,
                     TC - 4 + D / C, 8.0, None, road()))
jobs.append(("dist_200m_snow", "snow", np.array([0.0, 200.0, 1.6]), -np.pi / 2, TC - 4 + 200 / C, 8.0, None, road()))
for g in ("concrete", "grass"):
    jobs.append((f"passby_{OFF:.0f}m_{g}", g, np.array([0.0, float(OFF), 1.6]), -np.pi / 2,
                 TC - HALF / V + 0.5, 2 * HALF / V - 1.0, None, road()))
w = R.PAR["terrain_screen_example"]["wall"]
jobs.append((f"passby_{OFF:.0f}m_grass_berm", "grass", np.array([0.0, float(OFF), 1.6]), -np.pi / 2,
             TC - HALF / V + 0.5, 2 * HALF / V - 1.0, [(w["p1"], w["p2"], w["top_m"])], road()))
# drive-away seen from behind: listener on the path, 15 m behind the centre at the start
x_l = -15.0
jobs.append(("driveaway_rear_concrete", "concrete", np.array([x_l, 0.0, 1.6]), 0.0, TC + 15 / C, 8.0, None, road()))
# drivetrain (tank_drivetrain_sound) through the same chain: drivetrain sources ONLY (no engine,
# track or aux), so the gear and clutch sounds can be judged outside.  10 m to the left of the hull centre.
dt_src = {}
if not quick and "--no-drivetrain" not in sys.argv:
    for scen in ("05_idle_neutral", "02_shift_1-2-3", "08_7th_27kmh", "09_8th_40kmh"):
        src, inp = SR.drivetrain(scen)
        # hull centre starts at world X 0; the steady runs in 7th/8th (2026-12-17) start half the
        # clip's travel before it, so they pass the listener at mid-clip
        x_mid = 0.5 * float(np.sum(inp["vx"])) / FS if scen[:2] in ("08", "09") else 0.0
        dt_src[scen] = (src, SR.drivetrain_path(inp, x0=-XC - x_mid))
        dur = len(inp["vx"]) / FS - 0.2
        jobs.append((f"dt_{scen}_side10m_grass", "grass", np.array([0.0, 10.0, 1.6]), -np.pi / 2,
                     10 / C + 0.1, dur - 10 / C, None, dt_src[scen][1]))
if quick:
    jobs = [j for j in jobs if j[0] in ("dist_050m_concrete",)]

res, rep = {}, {"files": {}, "note": "Leq/peak in Pa at the ears (mean of the two ears); levels follow the "
                                         "source folders' provisional 1 m levels",
               "frame": "common vehicle frame (tank_common/vehicle_frame.yaml), 2026-12-17", "engine": engine_kind}
for name, g, pos, facing, t0, dur, walls, traj in jobs:
    t = time.time()
    s_in = dt_src[name[3:].rsplit("_side", 1)[0]][0] if name.startswith("dt_") else srcs(g)
    out, parts = R.render(s_in, traj, R.Listener(pos, facing), cond(g, walls), t0, dur, return_parts=True)
    f = int(0.05 * FS)
    out[:f] *= np.linspace(0, 1, f)[:, None]
    out[-f:] *= np.linspace(1, 0, f)[:, None]
    res[name] = out
    groups = {}
    for k, p in parts.items():
        gk = "track" if k.startswith("track") else ("exhaust" if k.startswith("exhaust") else
             ("intake/deck" if ("intake" in k or "engine_bay" in k) else ("fans" if k.startswith("fan") else k)))
        groups[gk] = groups.get(gk, 0.0) + float(np.mean(p ** 2))
    rep["files"][name] = {
        "ground": g, "listener": pos.tolist(), "duration_s": dur,
        "leq_db_spl": round(10 * np.log10(np.mean(out ** 2) / 4e-10), 1),
        "lmax_fast_db_spl": round(float(np.max(10 * np.log10(np.convolve(np.mean(out ** 2, 1), np.ones(6000) / 6000, "valid") / 4e-10))), 1),
        "peak_pa": round(float(np.max(np.abs(out))), 4),
        "groups_leq_db_spl": {k: round(10 * np.log10(v / 4e-10 + 1e-30), 1) for k, v in groups.items()},   # 2026-12-17: was v / 2 (3 dB low); parts are (n, 2), np.mean already averages the ears
        "render_s": round(time.time() - t, 1)}
    print(name, rep["files"][name]["leq_db_spl"], f"{time.time() - t:.0f} s", flush=True)

peak = max(np.max(np.abs(o)) for o in res.values())
gain = 0.89 / peak
rep["common_gain_dbfs_per_pa"] = round(20 * np.log10(gain), 2)
for sub in ("common", "normalized"):
    (OUT / sub).mkdir(parents=True, exist_ok=True)
for name, o in res.items():
    # 32-bit PCM: the far files sit 40-50 dB below the near ones at the common gain
    wavfile.write(OUT / "common" / f"{name}.wav", FS, np.int32(np.clip(o * gain, -1, 1) * 2147483000))
    rms = np.sqrt(np.mean(o ** 2))
    gn = min(0.1 / rms, 0.89 / np.max(np.abs(o)))
    wavfile.write(OUT / "normalized" / f"{name}.wav", FS, np.int16(np.clip(o * gn, -1, 1) * 32767))
    rep["files"][name]["normalized_gain_db_re_common"] = round(20 * np.log10(gn / gain), 1)
(OUT / ("render_report_quick.json" if quick else "render_report.json")).write_text(json.dumps(rep, indent=1, ensure_ascii=False), encoding="utf-8")
print("done", f"{time.time() - t_all:.0f} s")
