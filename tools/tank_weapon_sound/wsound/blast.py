"""Muzzle blast (design doc 7.1).

Waveform: Friedlander p(t) = P (1 - t/T) exp(-t/T) (doc 7.1, decay constant 1,
zero net impulse, so the far field has no DC).

P(r), T(r): the design doc names Salomons' ANX model. Its exact formulas are
not in our sources, so this version uses the same idea (peak and positive
duration fixed by the blast energy and the distance, waveform moving to lower
frequencies with distance) with the Kinney & Graham (1985) free-air curves,
scaled by TNT-equivalent energy (Sachs / cube-root scaling). The doc's
characteristic length r* = 0.73 (E / rho c^2)^(1/3) is reported for reference.
-> [estimated] Replace with the ANX equations or the CFD near field
   (tank_hull_model thread) when they are available.

Non-linear -> linear hand-off: the waveform is evaluated at the listener's
distance up to r_h (overpressure 1 % of p0); beyond r_h the shape is frozen
and only 1/r spreading (plus absorption, ground, etc. in the propagation
chain) applies. Kinney's curves are already 1/r there, so the join is smooth.

Directivity: energy weighting by direction (placeholder table in weapon.yaml)
until the muzzle-brake CFD table exists.
"""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from scipy.optimize import brentq

from .params import C_AIR, GAMMA, P, P0, RHO

E_TNT = P("blast", "tnt_energy")


# ------------------------------------------------------------------ energy budget
def energy_budget(ammo: str) -> dict:
    a = P("ammo", ammo)
    m_c = a["charge_mass"]["value"]
    m_p = a["projectile_mass"]["value"]
    v0 = a["v0"]["value"]
    E_chem = m_c * P("blast", "propellant_energy")
    E_proj = 0.5 * m_p * v0 ** 2
    E_heat = P("blast", "barrel_heat_frac") * E_chem
    # gas kinetic energy is part of the residual (muzzle exit) energy
    E_rest = max(E_chem - E_proj - E_heat, 0.05 * E_chem)
    E_blast = P("blast", "blast_frac_of_rest") * E_rest
    # air column ahead of the projectile (precursor)
    A = math.pi * (P("gun", "calibre") / 2) ** 2
    m_air = RHO * A * P("gun", "tube_length")
    E_pre = 0.5 * m_air * v0 ** 2
    return {"E_chem": E_chem, "E_projectile": E_proj, "E_heat": E_heat, "E_rest": E_rest,
            "E_blast": E_blast, "E_precursor": E_pre,
            "r_star_doc": 0.73 * (E_blast / (RHO * C_AIR ** 2)) ** (1 / 3)}


# ------------------------------------------------------------------ Kinney & Graham
def kinney_ratio(Z):
    """Peak side-on overpressure / p0 for TNT at scaled distance Z [m/kg^1/3]."""
    Z = np.asarray(Z, float)
    return 808 * (1 + (Z / 4.5) ** 2) / (np.sqrt(1 + (Z / 0.048) ** 2) * np.sqrt(1 + (Z / 0.32) ** 2)
                                         * np.sqrt(1 + (Z / 1.35) ** 2))


def kinney_td(Z):
    """Positive-phase duration per cube-root kg [s/kg^1/3]."""
    Z = np.asarray(Z, float)
    return 1e-3 * 980 * (1 + (Z / 0.54) ** 10) / ((1 + (Z / 0.02) ** 3) * (1 + (Z / 0.74) ** 6)
                                                  * np.sqrt(1 + (Z / 6.9) ** 2))


def peak_and_duration(r, E):
    W = E / E_TNT
    s = W ** (1 / 3)
    Z = np.asarray(r, float) / s
    return P0 * kinney_ratio(Z), kinney_td(Z) * s


@lru_cache(None)
def handoff_radius(E):
    target = P("blast", "handoff_overpressure")
    f = lambda r: kinney_ratio(r / (E / E_TNT) ** (1 / 3)) - target
    return brentq(f, 1e-3, 1e5)


# ------------------------------------------------------------------ directivity
def _has_vertical(table):
    try:
        return P(table, "directivity_db_vertical") is not None
    except KeyError:
        return False


def _table_db(theta_deg, table="blast", key="directivity_db"):
    th = np.asarray(P(table, "directivity_theta"), float)
    db = np.asarray(P(table, key), float)
    return np.interp(theta_deg, th, db)


def _lin(theta_deg, sin_elev, table):
    """Energy factor. With a vertical table (CFD, 2026-12-17):
    E = E_h cos^2(phi) + E_v sin^2(phi), phi = angle around the bore from the port plane
    (the ports open left/right, so the port plane is the horizontal plane through the bore)."""
    eh = 10 ** (_table_db(theta_deg, table) / 10)
    if not _has_vertical(table):
        return eh
    ev = 10 ** (_table_db(theta_deg, table, "directivity_db_vertical") / 10)
    s2 = np.asarray(sin_elev, float) ** 2
    return eh * (1 - s2) + ev * s2


@lru_cache(None)
def _norm_db(table):
    # mean of the energy factor over the sphere -> 0 dB
    th = np.linspace(0, 180, 721)
    w = np.sin(np.radians(th))
    if _has_vertical(table):
        lin = 0.5 * (_lin(th, 0.0, table) + _lin(th, 1.0, table))
    else:
        lin = 10 ** (_table_db(th, table) / 10)
    return 10 * math.log10(np.sum(lin * w) / np.sum(w))


def directivity_db(cos_theta, sin_elev=0.0, table="blast"):
    """Energy weighting [dB] for a direction at angle theta from the bore and
    elevation (around the bore, from the horizontal plane through the bore)."""
    th = math.degrees(math.acos(float(np.clip(cos_theta, -1, 1))))
    if _has_vertical(table):
        return 10 * math.log10(float(_lin(th, sin_elev, table))) - _norm_db(table)
    L = float(_table_db(th, table)) - _norm_db(table)
    if table == "blast" and L > 0:
        L *= 1 - P("blast", "lobe_horizontal") * sin_elev ** 2
    return L


def direction_terms(src, bore, dest):
    """cos(theta) from the bore and sin(elevation) around it, for a ray from
    src to dest. bore: unit vector of the gun axis."""
    d = np.asarray(dest, float) - np.asarray(src, float)
    r = float(np.linalg.norm(d))
    u = d / max(r, 1e-9)
    b = np.asarray(bore, float) / np.linalg.norm(bore)
    c = float(u @ b)
    perp = u - c * b
    pn = np.linalg.norm(perp)
    if pn < 1e-9:
        return c, 0.0, r
    # 'up' around the bore: world z with the bore part removed
    up = np.array([0, 0, 1.0]) - b[2] * b
    up /= np.linalg.norm(up)
    s_el = float(abs(perp @ up) / pn)
    return c, s_el, r


# ------------------------------------------------------------------ waveform
def rise_time(dp):
    tau = P("blast", "rise_time_ref") * 1000.0 / max(dp, 1e-6)
    return float(np.clip(tau, 2e-5, 3e-3))


def friedlander(P_pk, T, tau):
    """Return f(t) for bl_event: Friedlander with a finite rise (1 - exp(-t/tau))
    applied to the positive spike only (keeps the zero net impulse closely)."""
    def f(t):
        t = np.asarray(t, float)
        x = np.where(t >= 0, P_pk * (1 - t / T) * np.exp(-np.maximum(t, 0) / T), 0.0)
        return x * np.where(t >= 0, 1 - np.exp(-np.maximum(t, 0) / tau), 0.0)
    return f


def blast_params(r, E_dir):
    """Peak [Pa], duration [s] at distance r for direction-weighted energy,
    with the hand-off beyond r_h: 1/r spreading plus the weak-shock
    lengthening (stretch_factor)."""
    r_h = handoff_radius(E_dir)
    re = min(max(r, 0.3), r_h)
    Pk, T = peak_and_duration(re, E_dir)
    Pk = float(Pk) * re / max(r, re)
    T = float(T)
    if r > r_h and P("blast", "weak_shock_stretch"):
        S = stretch_factor(r, r_h, P("blast", "handoff_overpressure") * P0, T)
        Pk, T = Pk / S, T * S
    return Pk, T, r_h


def stretch_factor(r, r_h, P_h, T_h):
    """Weak-shock lengthening of a spherical pulse beyond the hand-off
    (Whitham 1974, ch. 9; DuMond et al. 1946): with eps = P_h / (rho c^2),
    beta = (gamma + 1) / 2 and the pulse length L = c T_h,
        S = sqrt(1 + 2 beta eps r_h / L * ln(r / r_h)),
    duration x S and peak / S (the positive impulse stays ~ 1/r)."""
    eps = P_h / (RHO * C_AIR ** 2)
    beta = (GAMMA + 1) / 2
    return math.sqrt(1 + 2 * beta * eps * r_h / (C_AIR * T_h) * math.log(r / r_h))


def muzzle_event(E, r, cos_theta, sin_elev=0.0, table="blast"):
    """(f(t), info) of the blast seen at distance r in a direction."""
    L = directivity_db(cos_theta, sin_elev, table)
    E_dir = E * 10 ** (L / 10)
    Pk, T, r_h = blast_params(r, E_dir)
    tau = rise_time(Pk)
    return friedlander(Pk, T, tau), {"peak_pa": Pk, "T_s": T, "dir_db": L, "r_handoff": r_h,
                                     "rise_s": tau, "E_dir": E_dir}


def source_equivalent(E, r_listener, cos_theta, sin_elev=0.0, table="blast"):
    """For the linear propagation chain (which applies 1/r): the Pa*m signal
    that gives the right non-linear waveform at the listener distance."""
    f, info = muzzle_event(E, r_listener, cos_theta, sin_elev, table)
    return (lambda t: f(t) * r_listener), info


def arrival_time(r, E_dir):
    """Time for the blast front to reach r [s]. Inside the hand-off radius the
    front runs at the shock Mach number Ms = sqrt(1 + (g+1)/(2g) Ps/p0)
    (Rankine-Hugoniot), beyond it at c."""
    r_h = handoff_radius(E_dir)
    r0 = 0.3
    rr = np.linspace(r0, max(min(r, r_h), r0 + 1e-6), 200)
    Ps = np.array([peak_and_duration(x, E_dir)[0] for x in rr])
    Ms = np.sqrt(1 + (GAMMA + 1) / (2 * GAMMA) * Ps / P0)
    t = float(np.trapezoid(1.0 / (Ms * C_AIR), rr)) + r0 / C_AIR / 3.0
    if r > r_h:
        t += (r - r_h) / C_AIR
    return t
