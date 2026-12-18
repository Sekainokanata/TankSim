"""Exhaust only, stand-in vs engine v1, 1/3-octave levels (2026-12-17, decision 10).

Renders just the two muffler outlets of each engine through the same chain as
make_wavs.py (same trajectory, listener, ground, time window) and prints the
received 1/3-octave levels, plus the source levels at 1 m.  Writes
out/check/exhaust_bands.json.  Usage: python3 scripts/compare_exhaust_bands.py
"""
import json, sys, pathlib
import numpy as np
from scipy import signal
ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tprop import render as R, sources as SR  # noqa: E402

FS = R.FS
SC = R.PAR["scenarios"]
V = SC["passby_speed_kmh"]["value"] / 3.6
HALF = SC["passby_half_length_m"]["value"]
T_SRC = 2 * HALF / V + 4.0
TC = T_SRC / 2
XC = 0.5 * (SR.CF.common("hull.front_x") + SR.CF.common("hull.rear_x"))
C = R.atmos.sound_speed(R.PAR["atmosphere"]["temperature_c"]["value"])
n = int(T_SRC * FS)
npre = int(1.5 * FS)

en_s, _ = SR.engine(n + npre)
for s in en_s:
    s.sig = s.sig[npre:]
en_v, _, _ = SR.engine_v1(n, 2000.0, 0.0)
ex = {"standin": [s for s in en_s if s.name.startswith("exhaust")],
      "v1": [s for s in en_v if s.name.startswith("exhaust")]}

fc = 1000 * 2 ** (np.arange(-17, 14) / 3)          # 20 Hz .. 20 kHz nominal
def bands(x):
    f, p = signal.welch(x, FS, nperseg=1 << 15, scaling="spectrum" if False else "density")
    df = f[1] - f[0]
    out = []
    for c in fc:
        m = (f >= c / 2 ** (1 / 6)) & (f < c * 2 ** (1 / 6))
        out.append(10 * np.log10(np.sum(p[m]) * df / 4e-10 + 1e-30))
    return np.array(out)

def cond(g):
    a = R.PAR["atmosphere"]
    return R.Conditions(a["temperature_c"]["value"], a["humidity_rh"]["value"], a["pressure_kpa"]["value"], g, [])

road = R.straight(-XC - V * TC, -SR.YC, V)
jobs = [("dist_200m_snow", "snow", 200.0), ("dist_200m_grass", "grass", 200.0),
        ("dist_500m_grass", "grass", 500.0), ("dist_010m_concrete", "concrete", 10.0)]
res = {"fc_hz": [round(float(c), 1) for c in fc], "source_1m": {}, "received": {}}
for k, srcs in ex.items():
    res["source_1m"][k] = {s.name: bands(s.sig).round(1).tolist() for s in srcs}
for name, g, D in jobs:
    res["received"][name] = {}
    for k, srcs in ex.items():
        out = R.render(srcs, road, R.Listener(np.array([0.0, D, 1.6]), -np.pi / 2), cond(g),
                       TC - 4 + D / C, 8.0)
        m = np.mean(out, 1)
        res["received"][name][k] = {"leq": round(float(10 * np.log10(np.mean(out ** 2) / 4e-10)), 1),
                                    "bands": bands(np.sqrt(0.5) * (out[:, 0])).round(1).tolist(),
                                    "bands_R": bands(np.sqrt(0.5) * (out[:, 1])).round(1).tolist()}
        print(name, k, res["received"][name][k]["leq"], flush=True)
(ROOT / "out" / "check").mkdir(parents=True, exist_ok=True)
(ROOT / "out" / "check" / "exhaust_bands.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
