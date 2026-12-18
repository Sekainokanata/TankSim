"""Turret armour vibration from the muzzle blast and the recoil, radiated
into the fighting compartment (design doc 7.1 last item, 9章).

Each turret face is one modal bank (thick-plate modes, Mindlin corrected;
roof 25 mm as a thin plate). The blast loads each face at four sub-area
points (quarters of the face): free-field blast from blast.py at that point,
with its own arrival time (shock speed in the near field), times the
reflection factor for normal incidence
    R = (8 Ps + 14 p0) / (Ps + 7 p0)       (Rankine-Hugoniot, ideal gas)
blended to 1 at grazing incidence, times a 0.5 shadow factor on faces that
look away from the muzzle (estimate). Force = p * A / 4.
The recoil reaction (buffer + recuperator, from gunmech) goes into the
mantlet and front plate at the trunnions.

Output: Pa*m at 1 m from each face, towards the inside (one-sided radiation).
The open-hatch case adds the direct blast through the hatch opening
(hatch_leak): a circular aperture of radius a seen at distance d,
    H(f) = j k S / (2 pi d) / (1 + j k a)
(low frequencies: monopole of the aperture volume flow; high: geometrical
transmission S / (2 pi a d)), provisional.
"""
from __future__ import annotations

import math

import numpy as np

from . import blast, modal
from .dsp import bl_event
from .params import C_AIR, FS, P, P0

FACES = ["mantlet", "front", "side_L", "side_R", "rear", "roof"]


def banks(seed=20):
    rng = np.random.default_rng(seed)
    eta = P("turret_armor", "eta")
    out = {}
    for k, name in enumerate(FACES):
        d = P("turret_armor", name)
        a, b, h = d["size"]
        if h >= 0.05:
            f, M, r = modal.thick_plate_modes(a, b, h, f_max=10000, n_max=30)
        else:
            f, M, r = modal.plate_modes(a, b, h, 10000, 40, rng)
        f = f * rng.uniform(0.97, 1.03, len(f))
        e = P("turret_armor", "eta_roof") if name == "roof" else eta
        out[name] = modal.Bank(name, f, M, r * math.sqrt(0.5), e)     # one side radiates inward
    return out


def _subpoints(face):
    d = P("turret_armor", face)
    a, b, h = d["size"]
    c = np.asarray(d["pos"], float)
    nrm = np.asarray(d["normal"], float)
    # in-plane axes
    t1 = np.cross(nrm, [0, 0, 1.0])
    if np.linalg.norm(t1) < 1e-6:
        t1 = np.array([1.0, 0, 0])
    t1 /= np.linalg.norm(t1)
    t2 = np.cross(nrm, t1)
    pts = [c + sa * a / 4 * t1 + sb * b / 4 * t2 for sa in (-1, 1) for sb in (-1, 1)]
    return pts, nrm, a * b / 4


def reflection_factor(Ps, cos_inc):
    Rn = (8 * Ps + 14 * P0) / (Ps + 7 * P0)
    return 1 + (Rn - 1) * max(cos_inc, 0.0) ** 2


def blast_loads(E, muzzle, bore, n, t_shot=0.0):
    """{face: {point: force [N]}} and a small info table."""
    loads, info = {}, {}
    for face in FACES:
        pts, nrm, A = _subpoints(face)
        fd = {}
        for j, p in enumerate(pts):
            c, s_el, r = blast.direction_terms(muzzle, bore, p)
            f, inf = blast.muzzle_event(E, r, c, s_el)
            ray = (p - np.asarray(muzzle)) / r
            cos_inc = float(-ray @ nrm)
            R = reflection_factor(inf["peak_pa"], cos_inc)
            shadow = 1.0 if cos_inc > 0 else 0.5
            ta = blast.arrival_time(r, inf["E_dir"])
            g = R * shadow * A
            fd[f"q{j}"] = bl_event(lambda t, f=f, g=g: g * f(t), t_shot + ta, 0.03, n)
            if j == 0:
                info[face] = {"r_m": round(r, 2), "free_peak_kpa": round(inf["peak_pa"] / 1e3, 1),
                              "refl": round(R, 2), "shadow": shadow, "arrival_ms": round(ta * 1e3, 2),
                              "force_peak_kN": round(g * inf["peak_pa"] / 1e3, 1)}
        loads[face] = fd
    return loads, info


def interior(E, muzzle, bore, n, trunnion_force=None, t_shot=0.0):
    """Pa*m sources (one per face) and their positions."""
    B = banks()
    loads, info = blast_loads(E, muzzle, bore, n, t_shot)
    if trunnion_force is not None:
        Ft = np.zeros(n)
        m = min(n, len(trunnion_force))
        Ft[:m] = trunnion_force[:m]
        loads["mantlet"]["trunnion"] = 0.6 * Ft
        loads["front"]["trunnion"] = 0.4 * Ft
    src = {f"armor_{k}": B[k].respond(v, n) for k, v in loads.items()}
    pos = {f"armor_{k}": P("turret_armor", k)["pos"] for k in FACES}
    return src, pos, info


def hatch_leak_tf(freqs, d, a=None):
    """Complex transfer from the free-field pressure outside the open hatch
    to the pressure at distance d inside."""
    if a is None:
        a = P("gun", "hatch_radius")
    k = 2 * np.pi * np.asarray(freqs, float) / C_AIR
    S = math.pi * a * a
    return (1j * k * S / (2 * math.pi * d)) / (1 + 1j * k * a)
