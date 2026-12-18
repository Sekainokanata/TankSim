"""Offline listening mix for the auxiliary sounds (a stand-in for UE +
Steam Audio, NOT to be ported). Conventions follow tank_drivetrain_sound:
sources are pressure at 1 m (Pa*m), mono, placed at their positions in the
common vehicle frame ../tank_common/vehicle_frame.yaml (X forward from road
wheel 1, Y left from the vehicle centre line, Z up from the ground; since
2026-12-17, before that Y = 0 was the left track); one common gain per
listening position.
"""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, fftconvolve, lfilter

from . import fan, generator, smoke_fan, turret
from .params import C_AIR, FS, ROOT, YC, common_source

OUT = ROOT / "out"
POS = {**fan.POSITIONS, **turret.POSITIONS, **generator.POSITIONS, **smoke_fan.POSITIONS}   # smoke fan: turret 0 deg

# where each source is heard and how (gain dB, low-pass Hz or None)
# (2026-12-17: the exterior ears are where they were, converted to the common frame;
#  the interior ear is now the gunner's ear of tank_hull_model/out/sources.json, was (-0.85, 0.40, 1.45))
EARS = {
    "exterior_rear": np.array([-13.0, YC + 4.0, 1.6]),   # ~8 m behind-left of the rear plate, standing
    "exterior_side": np.array([-1.25, YC + 9.411, 1.6]), # ~9.4 m left of the turret (old frame Y = 8.0)
    "interior": np.array(common_source("gunner")),       # gunner's head (left of the gun), (-0.85, 0.52, 2.05)
}
ROUTE = {
    "exterior": {
        "fan_outlet": (0.0, None), "fan_inlet": (0.0, None),
        "fan_gearbox": (-15.0, 2500.0),                  # inside the engine bay, through the deck grilles
        "generator": (-15.0, 2500.0),
        "turret_ring": (0.0, None),                      # ring mesh + race (was part of turret_shell, same route)
        "turret_shell": (0.0, None),                     # the shell radiates outward too
        "traverse_pump": (-35.0, 700.0), "traverse_gearbox": (-35.0, 700.0), "handwheel": (-35.0, 700.0),
        "smoke_fan_outlet": (0.0, None),                 # above the roof, under the cover
        "smoke_fan_inlet": (-30.0, 700.0),               # inside the turret, through the roof (as the traverse parts)
    },
    "interior": {
        "fan_outlet": (-28.0, 700.0), "fan_inlet": (-25.0, 800.0),   # through roof and firewall
        "fan_gearbox": (-25.0, 1200.0), "generator": (-25.0, 1200.0),
        "turret_ring": (0.0, None), "turret_shell": (0.0, None), "traverse_pump": (0.0, None),
        "traverse_gearbox": (0.0, None), "handwheel": (0.0, None),
        "smoke_fan_inlet": (0.0, None),                  # suction side and motor are in the turret
        "smoke_fan_outlet": (-30.0, 700.0),              # through the 25 mm roof
    },
}


def _route_key(name):
    for k in ("fan_outlet", "fan_inlet"):
        if name.startswith(k.split("_")[0]) and k.split("_")[1] in name:
            return k
    return name


def _lp(x, fc, order=2):
    b, a = butter(order, fc / (FS / 2))
    return lfilter(b, a, x)


def _emit(out, sig, pos, ear, gain=1.0):
    d = np.asarray(pos, float) - ear
    r = max(float(np.linalg.norm(d)), 0.3)
    k = int(round(r / C_AIR * FS))
    s = np.zeros_like(sig)
    s[k:] = sig[:len(sig) - k] * gain / r
    az = math.atan2(d[1], abs(d[0]) + 1e-6)
    pan = 0.5 - 0.5 * math.sin(az)
    out[:, 0] += s * math.cos(pan * math.pi / 2)
    out[:, 1] += s * math.sin(pan * math.pi / 2)


@lru_cache(None)
def _cabin_ir():
    rng = np.random.default_rng(5)
    L = int(0.35 * FS)
    t = np.arange(L) / FS
    ir = rng.standard_normal((L, 2)) * np.exp(-6.9 * t / 0.25)[:, None]
    b, a = butter(1, 4000 / (FS / 2))
    ir = lfilter(b, a, ir, axis=0)
    return ir / np.sqrt((ir ** 2).sum(axis=0)) * 0.5


def mix(src, ear_name):
    where = "interior" if ear_name == "interior" else "exterior"
    ear = EARS[ear_name]
    n = len(next(iter(src.values())))
    out = np.zeros((n, 2))
    for k, sig in src.items():
        g_db, fc = ROUTE[where][_route_key(k)]
        x = _lp(sig, fc) if fc else sig
        _emit(out, x, POS[k], ear, 10 ** (g_db / 20))
    if where == "interior":
        m = out.mean(axis=1)
        ir = _cabin_ir()
        out[:, 0] += fftconvolve(m, ir[:, 0])[:n]
        out[:, 1] += fftconvolve(m, ir[:, 1])[:n]
    fade = int(0.05 * FS)
    out[:fade] *= np.linspace(0, 1, fade)[:, None]
    out[-fade:] *= np.linspace(1, 0, fade)[:, None]
    return out


def write(name_to_mix, report_extra=None):
    """name = '<group>_..._<ear>' -> stereo Pa. One common gain per group and
    listening position (groups: fan, traverse, generator, all), so loudness
    compares between files of the same group and ear. The gains are in the
    report, so absolute levels can be compared across groups too."""
    OUT.mkdir(parents=True, exist_ok=True)
    report = {"files": {}, "gain_dbfs_per_pa": {}}
    groups = sorted({k.split("_")[0] for k in name_to_mix})
    for g in groups:
        for ear in EARS:
            items = {k: v for k, v in name_to_mix.items() if k.startswith(g + "_") and k.endswith(ear)}
            if not items:
                continue
            peak = max(np.abs(x).max() for x in items.values())
            gain = 10 ** (-1 / 20) / peak
            report["gain_dbfs_per_pa"][f"{g}/{ear}"] = round(20 * np.log10(gain), 2)
            for k, x in items.items():
                wavfile.write(OUT / f"{k}.wav", FS, np.round(x * gain * 32767).astype(np.int16))
                report["files"][k] = {"peak_pa": round(float(np.abs(x).max()), 4),
                                      "leq_db_spl": round(float(10 * np.log10((x ** 2).mean() / 4e-10)), 1),
                                      "peak_dbfs": round(float(20 * np.log10(np.abs(x).max() * gain)), 2)}
    if report_extra:
        report.update(report_extra)
    return report
