"""Full-mix scenes (本拠レビュー v2 T4, 2026-12-17): engine v1 + track + drivetrain + aux,
heard at 10 / 30 / 100 m in front of, beside (left) and behind the hull centre, for
idle (neutral, clutch in), 4th gear (full throttle, ~8.4 km/h) and 7th gear (full throttle,
~27 km/h on the governor).  Writes out/full_mix/common/*.wav (one gain for all 27 files),
out/full_mix/normalized/*.wav (-20 dBFS RMS each), out/full_mix/full_mix_report.json and
out/full_mix/寄与の表.md (Leq of each source group at the ears, dB SPL).

How the scenes are made
- The drivetrain run (tank_drivetrain_sound, that folder's own code) gives engine speed,
  engine torque and forward speed per sample.  The same traces drive engine v1
  (rpm, load = v1entry.engine.load_from_torque(rpm, T_eng)), the track model (speed) and
  the aux sources (engine speed).  So all four sources belong to one running state.
- The vehicle is held still relative to the listener (no Doppler, fixed distance):
  the table is about how loud each source is at a given distance and side, not a pass-by.
  The sources still sound as at their running speed.
- Ground: grass (track model: soil).  Atmosphere: params/propagation.yaml.
- Window: 5 s from 2.5 s after the clip start (after the drivetrain's own 1 s lead), at the
  propagation delay of the distance, so every source is in its steady state.
Run from outside the shared folder (numba cache):
  cd /tmp && python3 /mnt/project-files/tank_propagation_sound/scripts/make_full_mix.py [--quick]
"""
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
OUT = ROOT / "out" / "full_mix"
GROUND = "grass"
DISTS = (10, 30, 100)
SIDES = {"front": (1.0, 0.0, np.pi), "side": (0.0, 1.0, -np.pi / 2), "rear": (-1.0, 0.0, 0.0)}
XC = 0.5 * (SR.CF.common("hull.front_x") + SR.CF.common("hull.rear_x"))   # hull centre X
C = R.atmos.sound_speed(R.PAR["atmosphere"]["temperature_c"]["value"])
T_START, DUR = 2.5, 5.0
quick = "--quick" in sys.argv

from dtsound import scenarios as DS  # noqa: E402  (path set up by tprop.sources)
DS.SCENARIOS["mix_idle"] = dict(pre=1.5, duration=9.0, throttle=[(0, 0)], pedal=[(0, 0)], gear0=0,
                                note="中立でアイドリング、クラッチはつないだまま(全体ミックス用)")
DS.SCENARIOS["mix_4th"] = DS._cruise(4, 25.0, 9.0, "4 速で全開の定常(約 8.4 km/h、全体ミックス用)")
DS.SCENARIOS["mix_7th"] = DS._cruise(7, 40.0, 9.0, "7 速で全開の定常(約 27 km/h、調速、全体ミックス用)")
SCENES = {"idle": "mix_idle", "4th": "mix_4th", "7th": "mix_7th"}
if quick:
    SCENES = {"idle": "mix_idle"}


def group(name):
    if name.startswith("dt_"):
        return "drivetrain"
    if name.startswith("track"):
        return "track"
    if name.startswith("exhaust"):
        return "engine_exhaust"
    if name.startswith(("intake", "valvetrain", "engine_bay", "carb", "hiss", "starter")):
        return "engine_intake_bay"
    return "aux"


def cond():
    a = R.PAR["atmosphere"]
    return R.Conditions(a["temperature_c"]["value"], a["humidity_rh"]["value"], a["pressure_kpa"]["value"], GROUND, [])


def db(ms):
    return round(10 * np.log10(ms / 4e-10 + 1e-30), 1)


t_all = time.time()
sys.path.insert(0, str(SR.PF / "tank_engine_v1"))
from v1entry import engine as V1  # noqa: E402

res, rep = {}, {"note": __doc__.split("Run from")[0].strip(), "ground": GROUND,
                "frame": "common vehicle frame (tank_common/vehicle_frame.yaml)", "scenes": {}, "files": {}}
for scene, key in SCENES.items():
    t = time.time()
    dt, inp = SR.drivetrain(key)
    n = len(inp["rpm"])
    rpm = inp["rpm"]
    load = V1.load_from_torque(np.maximum(rpm, 300.0), inp["T_eng"])
    en, _, info = SR.engine_v1(n, rpm, load)
    tr = SR.track(inp["vx"], GROUND)
    ax = SR.aux(rpm * np.pi / 30)
    src = en + tr + ax + dt
    for s in src:
        s.sig = np.asarray(s.sig, float)[:n]
        if len(s.sig) < n:
            s.sig = np.pad(s.sig, (0, n - len(s.sig)))
    k0, k1 = int(T_START * FS), int((T_START + DUR) * FS)
    rep["scenes"][scene] = {
        "drivetrain_scenario": key, "note": DS.SCENARIOS[key]["note"],
        "engine_rpm_mean": round(float(rpm[k0:k1].mean())), "speed_kmh_mean": round(float(inp["vx"][k0:k1].mean() * 3.6), 2),
        "engine_torque_nm_mean": round(float(inp["T_eng"][k0:k1].mean()), 1),
        "v1_load_mean": round(float(np.mean(load[k0:k1])), 3), "engine": info["engine"],
        "sources_1m_leq_db": {s.name: db(np.mean(s.sig[k0:k1] ** 2)) for s in src}}
    print(scene, "sources", f"{time.time() - t:.0f} s", rep["scenes"][scene]["engine_rpm_mean"], "rpm",
          rep["scenes"][scene]["speed_kmh_mean"], "km/h", flush=True)
    traj = R.parked(-XC, 0.0)                     # hull centre at world (0, 0), still
    for side, (ux, uy, facing) in SIDES.items():
        for D in DISTS:
            name = f"mix_{scene}_{side}_{D:03d}m"
            t = time.time()
            pos = np.array([ux * D, uy * D, 1.6])
            out, parts = R.render(src, traj, R.Listener(pos, facing), cond(), T_START + D / C, DUR, return_parts=True)
            f = int(0.05 * FS)
            out[:f] *= np.linspace(0, 1, f)[:, None]
            out[-f:] *= np.linspace(1, 0, f)[:, None]
            res[name] = out
            g = {}
            for kname, p in parts.items():
                gk = group(kname)
                g[gk] = g.get(gk, 0.0) + float(np.mean(p ** 2))         # parts are (n, 2): the mean is over both ears
            rep["files"][name] = {"scene": scene, "side": side, "distance_m": D, "listener": pos.tolist(),
                                  "leq_db_spl": db(np.mean(out ** 2)),
                                  "groups_leq_db_spl": {k: db(v) for k, v in sorted(g.items())},
                                  "render_s": round(time.time() - t, 1)}
            print(name, rep["files"][name]["leq_db_spl"], rep["files"][name]["groups_leq_db_spl"], flush=True)

peak = max(np.max(np.abs(o)) for o in res.values())
gain = 0.89 / peak
rep["common_gain_dbfs_per_pa"] = round(20 * np.log10(gain), 2)
for sub in ("common", "normalized"):
    (OUT / sub).mkdir(parents=True, exist_ok=True)
for name, o in res.items():
    wavfile.write(OUT / "common" / f"{name}.wav", FS, np.int32(np.clip(o * gain, -1, 1) * 2147483000))
    rms = np.sqrt(np.mean(o ** 2))
    gn = min(0.1 / rms, 0.89 / np.max(np.abs(o)))
    wavfile.write(OUT / "normalized" / f"{name}.wav", FS, np.int16(np.clip(o * gn, -1, 1) * 32767))
    rep["files"][name]["normalized_gain_db_re_common"] = round(20 * np.log10(gn / gain), 1)
(OUT / ("full_mix_report_quick.json" if quick else "full_mix_report.json")).write_text(
    json.dumps(rep, indent=1, ensure_ascii=False), encoding="utf-8")

# ---- table
G = ["engine_exhaust", "engine_intake_bay", "track", "drivetrain", "aux"]
JP = {"engine_exhaust": "排気", "engine_intake_bay": "吸気・機関室", "track": "履帯", "drivetrain": "駆動系", "aux": "補機"}
lines = ["# 全体ミックスの各音源の寄与(dB SPL、両耳の平均の Leq、5 s)", "",
         f"草地、車両は止めて置いた(ドップラーなし)。距離は車体中心から。作成 {time.strftime('%Y-%m-%d %H:%M UTC', time.gmtime())}、"
         "`scripts/make_full_mix.py`。太字は各行でいちばん大きい音源。各音源は単独の Leq で、左右の排気どうしなどが干渉するので、足し合わせは「全体」と 1〜2 dB ずれることがある。— は音が出ていない(止まっているときの履帯)。", ""]
for scene in SCENES:
    sc = rep["scenes"][scene]
    lines += [f"## {scene}: {sc['note']}", "",
              f"エンジン {sc['engine_rpm_mean']} rpm、{sc['speed_kmh_mean']} km/h、トルク {sc['engine_torque_nm_mean']} N·m(v1 の負荷 {sc['v1_load_mean']})", "",
              "| 位置 | 全体 | " + " | ".join(JP[g] for g in G) + " |", "|---|---|" + "---|" * len(G)]
    for side in SIDES:
        for D in DISTS:
            f = rep["files"][f"mix_{scene}_{side}_{D:03d}m"]
            gv = f["groups_leq_db_spl"]
            top = max(G, key=lambda x: gv.get(x, -999))
            cells = [(f"**{gv[x]}**" if x == top else f"{gv[x]}") if gv.get(x, -999) > -100 else "—" for x in G]
            lines.append(f"| {side} {D} m | {f['leq_db_spl']} | " + " | ".join(cells) + " |")
    lines.append("")
(OUT / ("寄与の表_quick.md" if quick else "寄与の表.md")).write_text("\n".join(lines) + "\n", encoding="utf-8")
print("done", f"{time.time() - t_all:.0f} s")
