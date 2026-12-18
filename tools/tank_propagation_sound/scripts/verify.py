"""Checks of the propagation parts. Writes out/verify_report.json.
Run from a directory outside the shared folder:  cd /tmp && python3 <path>/scripts/verify.py"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tprop import atmos, ground, screen, render as R  # noqa: E402

rep = {}
FS = R.FS

# 1 ISO 9613-1 against ISO 9613-2 Table 2 (dB/km)
f = np.array([63, 125, 250, 500, 1000, 2000, 4000, 8000.])
tab = {"20C_70": [0.1, 0.3, 1.1, 2.8, 5.0, 9.0, 22.9, 76.6],
       "10C_70": [0.1, 0.4, 1.0, 1.9, 3.7, 9.7, 32.8, 117.0],
       "15C_80": [0.1, 0.3, 1.1, 2.4, 4.1, 8.3, 23.7, 82.8]}
cond = {"20C_70": (20, 70), "10C_70": (10, 70), "15C_80": (15, 80)}
iso = {}
for k, (T, h) in cond.items():
    a = atmos.alpha(f, T, h) * 1000
    iso[k] = {"computed": a.round(2).tolist(), "table": tab[k],
              "max_rel_err_above_250Hz": float(np.max(np.abs(a[2:] - tab[k][2:]) / np.array(tab[k][2:])))}
rep["iso9613_1"] = iso

# 2 identity of the filter bank (H = 1): output == input
rng = np.random.default_rng(1)
x = rng.standard_normal(FS)
nk = len(x) // R.HOP + 1
y = R.stft_filter(x, np.ones((nk, R.FREQ.size)), len(x))
m = slice(R.NWIN, len(x) - R.NWIN)
rep["ola_identity_max_err"] = float(np.max(np.abs(y[m] - x[m])))

# 3 spherical spreading: parked tone source, no ground, no air (low frequency)
def tone_level(dist, f0=125.0, refl=False, gname="grass"):
    t = np.arange(4 * FS) / FS
    src = R.Source("t", np.sin(2 * np.pi * f0 * t), np.array([0.0, 0.0, 1.0]))
    lis = R.Listener(np.array([0.0, dist, 1.0]), -np.pi / 2)
    cnd = R.Conditions(ground=gname, reflection=refl, body_screen=False)
    out = R.render([src], R.parked(0, 0), lis, cnd, t0=dist / 343 + 0.5, dur=2.0, ears=False)
    return float(np.sqrt(np.mean(out[FS // 2:-FS // 2, 0] ** 2)))
l10, l20, l40 = tone_level(10), tone_level(20), tone_level(40)
rep["spreading_db_per_doubling"] = [round(20 * np.log10(l10 / l20), 3), round(20 * np.log10(l20 / l40), 3)]
rep["level_at_10m_vs_expected"] = [l10, 1 / np.sqrt(2) / 10]

# 4 Doppler: 500 Hz tone on a vehicle at 20 m/s, listener 5 m off the line
v, f0 = 20.0, 500.0
t = np.arange(12 * FS) / FS
src = R.Source("t", np.sin(2 * np.pi * f0 * t), np.array([0.0, 0.0, 1.0]))
lis = R.Listener(np.array([0.0, 5.0, 1.0]), -np.pi / 2)
traj = R.straight(-120.0, 0.0, v)
cnd = R.Conditions(reflection=False, body_screen=False)
out = R.render([src], traj, lis, cnd, t0=1.0, dur=10.0, ears=False)[:, 0]
c = atmos.sound_speed(15.0)


def peak_freq(seg):
    w = np.hanning(len(seg))
    sp = np.abs(np.fft.rfft(seg * w, 8 * len(seg)))
    fr = np.fft.rfftfreq(8 * len(seg), 1 / FS)
    return float(fr[np.argmax(sp)])
fa = peak_freq(out[int(1.0 * FS):int(2.0 * FS)])     # approaching, ~100 m away
fb = peak_freq(out[int(9.0 * FS):int(10.0 * FS)])    # receding
rep["doppler"] = {"approach_measured": fa, "approach_expected_axial": f0 / (1 - v / c),
                  "recede_measured": fb, "recede_expected_axial": f0 / (1 + v / c),
                  "note": "at 1-2 s and 9-10 s the source is 80-100 m from the closest point, cos(angle) > 0.99"}

# 5 causality of the ground reflection (grass, hs 1 m, hr 1.6 m, d 10 m)
fr = np.fft.rfftfreq(4096, 1 / FS)
fr[0] = 1.0
R2 = np.hypot(10, 2.6)
q = ground.q_numpy(fr, np.array([2.6 / R2]), np.array([R2]), 200, None, c)[0]
ir = np.fft.irfft(q, 4096)
rep["ground_Q_ir_energy_in_second_half"] = float(np.sum(ir[2048:] ** 2) / np.sum(ir ** 2))

# 6 ground excess attenuation, hs 1.8, hr 1.5, d 100 (dB re free field; + = louder)
ff = np.array([50, 100, 200, 300, 400, 500, 700, 1000, 2000, 4000.])
rep["excess_attenuation_db_hs1.8_hr1.5_d100"] = {
    k: ground.excess_attenuation_db(ff, 1.8, 1.5, 100, g["sigma"], g["layer_m"], c).round(1).tolist()
    for k, g in R.PAR["grounds"].items()}
rep["excess_attenuation_freqs"] = ff.tolist()

# 7 barrier: thin wall, path difference 0.34 m (N = 1 at 500 Hz)
fb_ = np.array([125, 250, 500, 1000, 2000, 4000.])
h = np.sqrt(((20 + 0.34) / 2) ** 2 - 100)
wa = screen.wall_attenuation_db(np.array([0, -10, 0.]), np.array([0, 10, 0.]), [((-50, 0), (50, 0), h)], fb_, 340.)
rep["thin_wall_N1_at_500Hz_db"] = {"computed": wa.round(1).tolist(),
                                   "iso_expected_500Hz": round(10 * np.log10(3 + 20 * 0.34 / 0.68), 1)}
# hull: right-track source heard from the left side at 20 m
lo, hi = R.BOXES[0]
# common vehicle frame (2026-12-17): tracks at Y = +/-1.411, listener 20 m out from the left track
src_r = screen.push_out(np.array([-2.0, -1.411, 0.48]), R.BOXES)
src_l = screen.push_out(np.array([-2.0, 1.411, 0.48]), R.BOXES)
L = np.array([-2.0, 21.411, 1.6])
rep["hull_screen_db_f"] = fb_.tolist()
rep["hull_screen_right_track_from_left_20m"] = screen.body_attenuation_db(src_r, L, R.BOXES, fb_, 340.).round(1).tolist()
rep["hull_screen_left_track_from_left_20m"] = screen.body_attenuation_db(src_l, L, R.BOXES, fb_, 340.).round(1).tolist()

out_p = ROOT / "out" / "verify_report.json"
out_p.write_text(json.dumps(rep, indent=1, ensure_ascii=False), encoding="utf-8")
print(json.dumps(rep, indent=1, ensure_ascii=False))
