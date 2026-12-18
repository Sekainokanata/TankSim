"""Python references for the C++ propagation (tests/test_prop.cpp).

    python3 tools/ref_prop.py     -> tests/ref/prop_core.json, tests/ref/prop_scenes.json

prop_core.json: the building blocks at fixed inputs (scipy wofz, j1, ISO 9613-1
alpha, surface impedance, q_numpy, directivity gain, body / wall screening).
prop_scenes.json: tprop.render.render(..., ears=False) (mono, head centre) for a
few scenes, with a deterministic noise source that test_prop.cpp regenerates
(64-bit LCG, below). Each scene keeps per-segment statistics (RMS and FFT-binned
third-octave levels of 4096-sample segments) and one 1024-sample excerpt.
The C++ output is the Python one delayed by prop::LATENCY = 1408 samples.
"""
import os
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
TP = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_propagation_sound"
sys.path.insert(0, str(TP))

from scipy.special import j1, wofz  # noqa: E402
from tprop import atmos, directivity, ground, screen  # noqa: E402
from tprop import render as R  # noqa: E402

FS = R.FS
SEG = 4096
TAIL = 3072           # Python ends the frames at n (zero padding, last screening frame): not compared
BANDS = [1000 * 2 ** (i / 3) for i in range(-13, 13)]   # 50 Hz .. 16 kHz


def lcg_noise(n, seed):
    """Uniform in [-1, 1): state = state * 6364136223846793005 + 1442695040888963407 mod 2^64,
    value = (state >> 11) / 2^53 * 2 - 1 (after the update)."""
    M = (1 << 64) - 1
    s = seed & M
    out = np.empty(n)
    for i in range(n):
        s = (s * 6364136223846793005 + 1442695040888963407) & M
        out[i] = (s >> 11) / float(1 << 53) * 2.0 - 1.0
    return out


def seg_stats(y):
    rows = []
    nseg = (len(y) - TAIL) // SEG
    f = np.fft.rfftfreq(SEG, 1 / FS)
    for s in range(nseg):
        x = y[s * SEG:(s + 1) * SEG]
        X = np.abs(np.fft.rfft(x)) ** 2
        bands = []
        for fc in BANDS:
            lo, hi = fc * 2 ** (-1 / 6), fc * 2 ** (1 / 6)
            m = (f >= lo) & (f < hi)
            bands.append(float(X[m].sum()))
        rows.append({"start": s * SEG, "energy": float(np.sum(x * x)), "bands": bands})
    return rows


SCENES = [
    # name, source pos (vehicle), kind, traj (x0, y0, speed, yaw), listener, conditions, dur, seed, block
    dict(name="grass10_turret_omni", pos=[-3.8, 0.0, 1.95], kind="omni", traj=[0.0, 0.0, 0.0, 0.0],
         lis=[10.0, 0.0, 1.6], cond=dict(ground="grass"), dur=1.0, seed=11, block=256),
    dict(name="concrete50_exhaust", pos=[-4.9, 0.4, 1.6], kind="exhaust", traj=[0.0, 0.0, 0.0, 0.4],
         lis=[-50.0, 10.0, 1.6], cond=dict(ground="concrete"), dur=1.0, seed=12, block=480),
    dict(name="snow200_grille", pos=[-3.5, 0.0, 1.80], kind="grille", traj=[0.0, 0.0, 0.0, 0.0],
         lis=[200.0, 30.0, 1.6], cond=dict(ground="snow", temp_c=-5.0, rh=80.0), dur=1.5, seed=13, block=256),
    dict(name="passby15_grass", pos=[-3.0, 0.9, 1.2], kind="omni", traj=[-12.0, 0.0, 15 / 3.6, 0.2],
         lis=[0.0, 15.0, 1.6], cond=dict(ground="grass"), dur=4.0, seed=14, block=333),
    dict(name="wall_gravel", pos=[0.0, 0.0, 2.0], kind="omni", traj=[0.0, 0.0, 0.0, 0.6],
         lis=[0.0, 30.0, 1.6], cond=dict(ground="gravel", body_screen=False, walls=[((-100.0, 6.0), (100.0, 6.0), 2.5)]),
         dur=1.0, seed=15, block=256),
    dict(name="passby_noreflect", pos=[-4.9, -0.4, 1.6], kind="exhaust", traj=[20.0, -8.0, -30 / 3.6, 0.0],
         lis=[0.0, 0.0, 1.6], cond=dict(ground="soil", reflection=False), dur=2.0, seed=16, block=256),
]


def run_scene(sc):
    n = int(round(sc["dur"] * FS))
    sig = lcg_noise(n + 48000, sc["seed"])        # longer than needed (C++ reads ahead of the Python end)
    src = R.Source("s", sig, np.array(sc["pos"], float), sc["kind"])
    x0, y0, v, yaw = sc["traj"]
    traj = R.straight(x0, y0, v, yaw)
    lis = R.Listener(np.array(sc["lis"], float), 0.0)
    cond = R.Conditions(**sc["cond"])
    y = R.render([src], traj, lis, cond, 0.0, sc["dur"], ears=False)[:, 0]
    out = dict(sc)
    out["cond"] = {k: v for k, v in sc["cond"].items() if k != "walls"}
    out["walls"] = [[w[0][0], w[0][1], w[1][0], w[1][1], w[2]] for w in sc["cond"].get("walls", [])]
    out["n"] = n
    out["segments"] = seg_stats(y)
    e0 = n // 2
    out["excerpt_start"] = e0
    out["excerpt"] = [float(v) for v in y[e0:e0 + 1024]]
    out["rms_db"] = float(10 * np.log10(np.mean(y[:n - TAIL] ** 2) + 1e-300))
    return out


def core():
    c = atmos.sound_speed(15.0)
    zs = [complex(a, b) for a, b in [(0.3, 0.2), (2.0, 0.5), (5.0, -1.0), (15.0, -3.0), (40.0, 10.0), (150.0, -60.0),
                                       (0.05, 0.01), (3.0, 3.0), (8.0, 0.0), (60.0, -59.0), (1.0, 6.0), (0.0, 0.0)]]
    w = [wofz(z) for z in zs]
    xj = [0.0, 0.3, 1.0, 3.8, 7.9, 8.1, 12.0, 30.0, 120.0, -4.2]
    f = [20.0, 63.0, 250.0, 1000.0, 4000.0, 8000.0, 16000.0, 24000.0]
    alpha = {f"{t}_{h}": [float(a) for a in atmos.alpha(f, t, h, 101.325)] for t, h in [(15.0, 70.0), (-5.0, 80.0), (30.0, 20.0)]}
    zsurf = {}
    q = {}
    for g in ("grass", "snow", "concrete"):
        G = R.PAR["grounds"][g]
        zsurf[g] = [[float(z.real), float(z.imag)] for z in ground.surface_impedance(f, G["sigma"], G["layer_m"], c)]
        rows = []
        for sp, R2 in [(0.017, 200.0), (0.3, 10.0), (0.05, 50.0)]:
            qq = ground.q_numpy(f, sp, R2, G["sigma"], G["layer_m"], c)[0]
            rows.append({"sin_psi": sp, "R2": R2, "q": [[float(z.real), float(z.imag)] for z in qq]})
        q[g] = rows
    dgain = []
    for kind in ("exhaust", "grille"):
        d = R.PAR["directivity"][kind]
        for dv in ([0, 0, 1], [1, 0, 0], [0.6, 0, -0.8], [-0.3, 0.4, 0.866], [0, 0, -1]):
            dv = np.array(dv, float) / np.linalg.norm(dv)
            g = directivity.gain(d["kind"], np.array(d["axis"], float), dv[None, :], np.array(f), c, d["radius_m"], d["floor_db"])[0]
            dgain.append({"kind": kind, "dir": dv.tolist(), "gain": [float(x) for x in g]})
    fc = R.FC
    body = []
    for S, L in [([-3.8, 0, 1.95], [10, 0, 1.6]), ([-3.0, 0.9, 1.2], [5, 15, 1.6]), ([-4.9, 0.4, 1.6], [30, 2, 1.6]),
                 ([0.5, 1.9, 1.0], [-20, -10, 1.6]), ([-3.5, 0, 1.8], [200, 30, 1.6]), ([-1.0, 0.0, 2.8], [-9, 0, 1.5]),
                 ([-3.0, 0.9, 1.2], [-3.0, 30, 1.6])]:
        sv = screen.push_out(np.array(S, float), R.BOXES)
        a = screen.body_attenuation_db(sv, np.array(L, float), R.BOXES, fc, c, R.MAX_DB)
        body.append({"S": S, "L": L, "pushed": [float(v) for v in sv], "att": [float(v) for v in a]})
    walls = [((-100.0, 6.0), (100.0, 6.0), 2.5)]
    wall = []
    for S, L in [([0, 0, 2.0], [0, 30, 1.6]), ([1, 0, 1.0], [-3, 9, 3.0]), ([0, 0, 2.0], [0, 7, 4.0])]:
        a = screen.wall_attenuation_db(np.array(S, float), np.array(L, float), walls, fc, c)
        wall.append({"S": S, "L": L, "att": [float(v) for v in a]})
    return {"c15": float(c), "wofz": [[z.real, z.imag, v.real, v.imag] for z, v in zip(zs, w)],
            "j1": [[x, float(j1(x))] for x in xj], "f": f, "alpha": alpha, "zsurf": zsurf, "q": q,
            "directivity": dgain, "fc": [float(v) for v in fc], "body": body,
            "walls": [[-100.0, 6.0, 100.0, 6.0, 2.5]], "wall": wall}


def main():
    ref = HERE / "tests" / "ref"
    (ref / "prop_core.json").write_text(json.dumps(core()), encoding="utf-8")
    scenes = [run_scene(sc) for sc in SCENES]
    for s in scenes:
        print(f"{s['name']:24s} rms {s['rms_db']:7.2f} dB  segments {len(s['segments'])}")
    (ref / "prop_scenes.json").write_text(json.dumps({"seg": SEG, "tail": TAIL, "bands": BANDS, "latency": 1408,
                                                       "scenes": scenes}), encoding="utf-8")


if __name__ == "__main__":
    main()
