"""Projectile shock wave (design doc 7.2).

Ballistics: point mass with drag Cd(M) (weapon.yaml shock.cd_supersonic times
ammo cd_scale) and gravity, RK4 at 0.5 ms. The shock heard at a listener is
emitted where the Mach cone touches it: the arrival time
t_arr(t_e) = t_e + |L - x(t_e)| / c has a stationary minimum there
(v cos(angle) = c). If the minimum sits at the muzzle (listener behind the
cone) or past the supersonic part, there is no shock.

Amplitude and duration (Whitham / DuMond, far field):
  dp = k p0 (M^2-1)^(1/8) d / (b^(3/4) l^(1/4))
  T  = 1.82 M b^(1/4) d / (c (M^2-1)^(3/8) l^(1/4))
with b the perpendicular distance from the trajectory (b = r_ray sin(acos(1/M))).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import brentq

from .params import C_AIR, P, P0, RHO

G = P("shock", "gravity")
_CD = np.asarray(P("shock", "cd_supersonic"), float)


def cd(M, scale=1.0):
    return scale * np.interp(M, _CD[:, 0], _CD[:, 1])


@dataclass
class Trajectory:
    t: np.ndarray
    x: np.ndarray        # (n, 3)
    v: np.ndarray        # (n, 3)
    d: float
    l: float

    @property
    def speed(self):
        return np.linalg.norm(self.v, axis=1)


def fly(muzzle, direction, v0, mass, d, length, cd_scale=1.0, t_max=6.0, dt=5e-4):
    A = math.pi * d * d / 4
    k = 0.5 * RHO * A / mass

    def acc(v):
        s = np.linalg.norm(v)
        return -k * cd(s / C_AIR, cd_scale) * s * v + np.array([0, 0, -G])

    u = np.asarray(direction, float)
    u /= np.linalg.norm(u)
    x = np.asarray(muzzle, float).copy()
    v = v0 * u
    ts, xs, vs = [0.0], [x.copy()], [v.copy()]
    t = 0.0
    while t < t_max:
        # RK4 on (x, v)
        k1v = acc(v); k1x = v
        k2v = acc(v + 0.5 * dt * k1v); k2x = v + 0.5 * dt * k1v
        k3v = acc(v + 0.5 * dt * k2v); k3x = v + 0.5 * dt * k2v
        k4v = acc(v + dt * k3v); k4x = v + dt * k3v
        x = x + dt / 6 * (k1x + 2 * k2x + 2 * k3x + k4x)
        v = v + dt / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
        t += dt
        ts.append(t); xs.append(x.copy()); vs.append(v.copy())
        if x[2] < -50:
            break
    return Trajectory(np.array(ts), np.array(xs), np.array(vs), d, length)


def aim_elevation(muzzle, azimuth_dir, target_range, ammo):
    """Elevation [rad] so that the trajectory is back at muzzle height at the range."""
    a = P("ammo", ammo)
    m, v0 = a["projectile_mass"]["value"], a["v0"]["value"]
    d, l, cs = P("gun", "calibre"), a["length"]["value"], a["cd_scale"]["value"]
    h0 = np.asarray(muzzle, float)[2]
    az = np.asarray(azimuth_dir, float)
    az = az / np.linalg.norm(az[:2]) if np.linalg.norm(az[:2]) > 0 else az

    def miss(el):
        u = np.array([az[0] * math.cos(el), az[1] * math.cos(el), math.sin(el)])
        tr = fly(muzzle, u, v0, m, d, l, cs, t_max=8.0)
        rng = np.linalg.norm(tr.x[:, :2] - np.asarray(muzzle)[:2], axis=1)
        i = np.searchsorted(rng, target_range)
        if i >= len(rng):
            return -1e3
        return float(np.interp(target_range, rng[i - 1:i + 1], tr.x[i - 1:i + 1, 2]) - h0)

    return brentq(miss, 0.0, 0.2)


def trajectory_for(ammo, muzzle, direction):
    a = P("ammo", ammo)
    return fly(muzzle, direction, a["v0"]["value"], a["projectile_mass"]["value"],
               P("gun", "calibre"), a["length"]["value"], a["cd_scale"]["value"])


def arrival(tr: Trajectory, L):
    """Shock arrival at L: dict(t_emit, t_arr, x_emit, M, r_ray, b) or None."""
    L = np.asarray(L, float)
    sp = tr.speed
    sup = sp > C_AIR * 1.0005
    n_sup = int(np.argmin(sup)) if not sup.all() else len(sp)
    if n_sup < 3:
        return None
    R = np.linalg.norm(L - tr.x[:n_sup], axis=1)
    ta = tr.t[:n_sup] + R / C_AIR
    i = int(np.argmin(ta))
    if i == 0 or i >= n_sup - 1:
        return None
    # parabolic refinement
    y0, y1, y2 = ta[i - 1], ta[i], ta[i + 1]
    den = y0 - 2 * y1 + y2
    frac = 0.5 * (y0 - y2) / den if den > 0 else 0.0
    frac = float(np.clip(frac, -1, 1))
    j = i + frac
    def lerp(a):
        k = int(math.floor(j)); w = j - k
        return a[k] * (1 - w) + a[min(k + 1, len(a) - 1)] * w
    xe = lerp(tr.x); te = float(lerp(tr.t)); M = float(lerp(sp)) / C_AIR
    r_ray = float(np.linalg.norm(L - xe))
    b = r_ray * math.sqrt(max(1 - 1 / M ** 2, 0.0))
    return {"t_emit": te, "t_arr": te + r_ray / C_AIR, "x_emit": xe, "M": M,
            "r_ray": r_ray, "b": b, "dir": (L - xe) / r_ray}


def whitham(M, b, d, l):
    b = max(b, P("shock", "b_min"))
    m2 = M * M - 1
    dp = P("shock", "whitham_k") * P0 * m2 ** 0.125 * d / (b ** 0.75 * l ** 0.25)
    T = P("shock", "duration_k") * M * b ** 0.25 * d / (C_AIR * m2 ** 0.375 * l ** 0.25)
    return dp, T


def n_wave(dp, T, tau):
    """f(t) of an N-wave starting at t = 0 with smoothed shocks (tanh, width tau)."""
    t0 = 3 * tau

    def f(t):
        t = np.asarray(t, float) - t0
        s1 = 0.5 * (1 + np.tanh(t / tau))
        s2 = 0.5 * (1 + np.tanh((T - t) / tau))
        return dp * (1 - 2 * np.clip(t, 0, T) / T) * s1 * s2
    return f, t0
