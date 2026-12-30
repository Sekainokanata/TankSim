"""Sound over slopes and hills (2026-12-30, W7): the model of ThirdParty/tanksnd/src/terrain.cpp, and the reference it was
fitted to and is checked against.

model()   the two pictures (open way with one image source; way over a ridge), blended per frequency
pe()      parabolic equation: wide-angle Crank-Nicolson, the terrain laid flat by a shift map (Donohue & Kuttler, IEEE Trans.
          Antennas Propag. 48, 2000), axisymmetric, still and even air, the same ground impedance (Miki) as everywhere here.
          Good for slopes up to about 15 deg.
All levels in dB over the free field at the straight distance. Heights: the ground, evenly spaced from the foot of the source to
the foot of the listener; zs, zr: heights of both over their own ground.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml
from numba import njit
from scipy.special import wofz

M = 129                  # points of a section
C = 340.3
_PAR = yaml.safe_load((Path(__file__).resolve().parents[1] / "params" / "propagation.yaml").read_text(encoding="utf-8"))
FIT_HZ, ROUND, CLEAR, STEADY = (_PAR["terrain"][k]["value"] for k in ("plane_fit_hz", "round_share", "clear_factor", "steady_share"))
MAX_DB = _PAR["hull_screen"]["max_attenuation_db"]["value"]


def impedance(f, sigma):
    x = np.asarray(f, float) / sigma
    return 1 + 5.50 * x ** -0.632 + 8.43j * x ** -0.632


def q_ground(f, sine, r2, sigma):
    """Spherical-wave reflection coefficient, exp(-i w t)."""
    if sigma >= 1e7:
        return np.ones(len(f), complex)
    k, b = 2 * np.pi * f / C, 1 / impedance(f, sigma)
    rp, w = (sine - b) / (sine + b), np.sqrt(0.5j * k * r2) * (sine + b)
    return rp + (1 - rp) * (1 + 1j * np.sqrt(np.pi) * w * wofz(w))


def ridge_db(delta, lam):
    return np.maximum(10 * np.log10(np.maximum(3 + 40 * delta / lam, 1)), 0)


def _fit(x, h, w):
    w = w / w.sum()
    mx, mh = (w * x).sum(), (w * h).sum()
    b = (w * (x - mx) * (h - mh)).sum() / ((w * (x - mx) ** 2).sum() + 1e-9)
    a = mh - b * mx
    return a, b, np.sqrt((w * (h - a - b * x) ** 2).sum())


def _above(p, x, z):
    return (z - p[0] - p[1] * x) / np.hypot(1, p[1])


def section(d, h, zs, zr):
    """Section::analyse"""
    h = np.interp(np.linspace(0, 1, M), np.linspace(0, 1, len(h)), h)
    h = h - h[0]
    step = d / (M - 1)
    x, S, E = np.arange(M) * step, zs, h[-1] + zr
    R, xi, hi = np.hypot(d, E - S), x[1:-1], h[1:-1]
    g = dict(x=x, h=h, d=d, S=S, E=E, R=R, prom=max((h - h[-1] * x / d)[1:-1].max(), 0.0))
    up, back = (hi - S) / xi, (hi - E) / (d - xi)
    i, j = int(up.argmax()), len(back) - 1 - int(back[::-1].argmax())
    if up[i] > (E - S) / d:
        g["ridge_x"] = np.clip((E + back[j] * d - S) / (up[i] + back[j]), step, d - step)
        g["ridge_z"] = S + up[i] * g["ridge_x"]
        hull = []
        for q in range(i, j + 1):
            while len(hull) >= 2 and (hull[-1] - hull[-2]) * (hi[q] - hi[hull[-2]]) - (hi[hull[-1]] - hi[hull[-2]]) * (q - hull[-2]) >= 0:
                hull.pop()
            hull.append(q)
        way = np.hypot(xi[i], hi[i] - S) + np.hypot(d - xi[j], hi[j] - E) + np.hypot(np.diff(xi[hull]), np.diff(hi[hull])).sum()
        g.update(delta=max(way - R, 0.0), arc=(j - i) * step, turn=max(np.arctan(up[i]) + np.arctan(back[j]), 1e-6))
    else:
        v = R - np.hypot(xi, hi - S) - np.hypot(d - xi, hi - E)
        i = int(v.argmax())
        g.update(delta=v[i], ridge_x=xi[i], ridge_z=hi[i], arc=0.0, turn=1.0)
    return g


def _open(g):
    x, h, d = g["x"], g["h"], g["d"]
    p, lam, rough = (0.0, h[-1] / d), C / FIT_HZ, 0.0
    for _ in range(3):
        a, b = max(_above(p, 0, g["S"]), 0.1), max(_above(p, d, g["E"]), 0.1)
        sine = (a + b) / np.hypot(d, a + b)
        half = min(np.sqrt(lam * d / 4 + lam * lam / 16) / sine, 4 * d)
        w = np.exp(-((x - d * a / (a + b)) / half) ** 2) + 1e-6
        w[[0, -1]] *= 0.5
        *p, rough = _fit(x, h, w)
    return p, rough


def _round_db(g, lam):
    if g["arc"] <= 0:
        return 0 * lam
    r, between = g["arc"] / g["turn"], max(g["ridge_x"] * (g["d"] - g["ridge_x"]) / g["d"], 1 / g["d"])
    q = np.cbrt(np.pi * r / lam)
    m, n = r / between / q, g["turn"] * between * q * q / r
    t = np.where(m * n <= 4, 7.2 * m ** .5 - (2 - 12.5 * n) * m + 3.6 * m ** 1.5 - 0.8 * m * m,
                 -6 - 20 * np.log10(m * n) + 7.2 * m ** .5 - (2 - 17 * n) * m + 3.6 * m ** 1.5 - 0.8 * m * m)
    return ROUND * np.maximum(t, 0)


def model(f, d, h, zs, zr, sigma):
    """Level [dB] at the frequencies f."""
    f = np.asarray(f, float)
    g, lam, k = section(d, np.asarray(h, float), zs, zr), C / f, 2 * np.pi * f / C
    R = g["R"]
    p, rough = _open(g)
    a, b = max(_above(p, 0, g["S"]), 0.02), max(_above(p, d, g["E"]), 0.02)
    r2 = np.sqrt(R * R + 4 * a * b)
    sine = (a + b) / r2
    clear, q = np.exp(-2 * (k * rough * sine) ** 2), q_ground(f, sine, r2, sigma) * R / r2
    free = np.sqrt(1 + (1 - clear ** 2) * abs(q) ** 2) + clear * q * np.exp(1j * k * (r2 - R))
    edge = ridge_db(g["delta"], lam)
    between = max(g["ridge_x"] * (d - g["ridge_x"]), 1e-3) / d
    over = (1 - np.exp(-CLEAR * g["prom"] ** 2 / (lam * between))) * np.minimum(edge / (10 * np.log10(3)), 1)
    hidden = np.sqrt(10 ** (-np.minimum(edge + _round_db(g, lam), 40) / 10) + 10 ** (-MAX_DB / 10))
    for listener in (False, True):
        s = (g["x"] - g["ridge_x"] if listener else g["ridge_x"] - g["x"]) / (d / (M - 1))
        pl = _fit(g["x"], g["h"], np.clip(s + 1, 0, 1) + 1e-9)
        x0, z0 = (d, g["E"]) if listener else (0.0, g["S"])
        lo, hi = max(_above(pl, x0, z0), 0.02), max(_above(pl, g["ridge_x"], g["ridge_z"]), 0.02)
        r = np.hypot(g["ridge_x"] - x0, g["ridge_z"] - z0)
        rr = np.sqrt(r * r + 4 * lo * hi)
        other = max(_above(pl, 0, g["S"]) if listener else _above(pl, d, g["E"]), 0)
        last = rr - r - (np.sqrt(R * R + 4 * lo * other) - R)
        q = q_ground(f, (lo + hi) / rr, rr, sigma) * 10 ** (-(ridge_db(g["delta"] + last, lam) - edge) / 20)
        hidden = hidden * np.sqrt(1 + (1 - STEADY ** 2) * abs(q) ** 2) * (1 + STEADY * q * np.exp(1j * k * (rr - r)))
    return 20 * np.log10(abs((1 - over) * free + over * hidden) + 1e-9)


# ---------------------------------------------------------------- reference
@njit(cache=True)
def _march(u, bend, dx, dz, k, beta, sponge, heights):
    n, h = len(u), 1 / (k * k * dz * dz)
    p, q = 0.25 - 0.25j * k * dx, 0.25 + 0.25j * k * dx
    g = 2j * k * dz * beta                       # the point under the ground: u[-1] = u[1] + g u[0]
    c, r = np.empty(n, np.complex128), np.empty(n, np.complex128)
    out = np.empty((len(bend), len(heights)), np.complex128)
    for s in range(len(bend)):
        for j in range(n):
            v = sponge[j] - 2 * j * dz * bend[s]
            if j == 0:
                y, lo, di, hi = h * (2 * u[1] - 2 * u[0] + g * u[0]), 0.0, h * (g - 2) + v, 2 * h
            elif j == n - 1:
                y, lo, di, hi = h * (u[j - 1] - 2 * u[j]), h, -2 * h + v, 0.0
            else:
                y, lo, di, hi = h * (u[j - 1] - 2 * u[j] + u[j + 1]), h, -2 * h + v, h
            y, a, b, e = u[j] + q * (y + v * u[j]), p * lo, 1 + p * di, p * hi
            if j == 0:
                c[0], r[0] = e / b, y / b
            else:
                m = b - a * c[j - 1]
                c[j], r[j] = e / m, (y - a * r[j - 1]) / m
        u[n - 1] = r[n - 1]
        for j in range(n - 2, -1, -1):
            u[j] = r[j] - c[j] * u[j + 1]
        for m in range(len(heights)):
            out[s, m] = u[heights[m]]
    return out


def pe(f, ground, far, zs, zr, sigma, top=80.0):
    """ground: function x -> height, smooth. Returns distances and levels (len(x), len(zr))."""
    k, lam = 2 * np.pi * f / C, C / f
    dz, dx = lam / 10, lam / 4
    z, x = np.arange(int(1.5 * top / dz)) * dz, np.arange(1, int(far / dx) + 1) * dx
    e, mid = 0.5, x - dx / 2
    bend = (ground(mid + e) - 2 * ground(mid) + ground(mid - e)) / e ** 2
    beta = 0j if sigma >= 1e7 else complex(1 / impedance(f, sigma))
    slope = float(ground(np.array([e]))[0] - ground(np.array([-e]))[0]) / (2 * e)
    start = lambda s: (1.4467 - 0.4201 * (k * s) ** 2) * np.exp(-(k * s) ** 2 / 3.0512)     # Greene's source  # noqa: E731
    mirror = (np.sin(0.5) - beta) / (np.sin(0.5) + beta)
    u = np.sqrt(k) * (start(z - zs) + mirror * start(z + zs)) * np.exp(-1j * k * z * slope)
    sponge = 0.1j * np.clip((z - top) / (0.5 * top), 0, 1) ** 2
    at = np.array([int(round(v / dz)) for v in zr])
    out = _march(u.astype(complex), bend, dx, dz, k, beta, sponge, at)
    rise = ground(x) - ground(np.zeros(1))[0]
    r = np.sqrt(x[:, None] ** 2 + (rise[:, None] + at * dz - zs) ** 2)
    return x, 20 * np.log10(np.abs(out) / np.sqrt(x)[:, None] * r)
