"""What is heard where a projectile arrives (2026-12-24). The way there and what the ground does with it is
worked out by the game (UE/TankSim/Source/TankSim/Shots, cad/params/shots.yaml); this makes the sound of it:

  burst     the filling as an explosion on the ground: Kinney-Graham (blast.py) with the energy that the case
            leaves it (Fisher) and the ground sends back, weakened by the soil above it when it bursts deep
  entry     the ground opens behind the nose: a source of volume that starts within the way of the nose and ends
            with the projectile's stop
  soil      the thrown soil lifts off as a dome: the second derivative of its volume
  ricochet  what flies on tumbles. Its force on the air turns with it: a dipole at twice the rate of the tumbling,
            one at the rate of the spin (a lopsided bullet whines) and the noise of its wake, all with the
            Doppler effect and falling with the speed

Everything is in Pa*m above ground as if there was no ground: the outdoor path adds the ground's reflection.
So a burst, whose energy goes into the half space, gets half of the pressure there.
tanksnd: src/impact.cpp (compared by tests/test_impact.cpp with tools/ref_impact.py).
"""
from __future__ import annotations

import math

import numpy as np

from . import blast
from .params import C_AIR, FS, P, RHO


def _i(k):
    return P("impact", k)


def yield_energy(ammo):
    """J of a bare charge in free air that is as loud as this shell on the ground."""
    W = _i(f"fill_{ammo}")
    case = P("ammo", ammo, "projectile_mass") - W
    a = _i("case_a")
    return W * (a + (1 - a) / (1 + case / W)) * _i("ground_yield") * blast.E_TNT


def cover_db(ammo, depth):
    """How much the soil over a burst takes away [dB]."""
    return min(_i("cover_db") * max(depth, 0.0) / _i(f"fill_{ammo}") ** (1 / 3), _i("cover_max_db"))


def burst(ammo, depth, r):
    """(function of time [Pa*m], peak pressure on the ground at r, duration)."""
    Pk, T, _ = blast.blast_params(r, yield_energy(ammo))
    g = 10 ** (-cover_db(ammo, depth) / 20)
    return blast.friedlander(Pk * g * r / 2, T, blast.rise_time(Pk * g)), Pk * g, T


def _steps(Q, n):
    """Samples of rho / 4 pi dQ/dt, each the mean over its length: shorter pulses stay in the band."""
    t = (np.arange(n + 1) - 0.5) / FS
    return RHO / (4 * math.pi) * np.diff(Q(t)) * FS


def entry(calibre, length, speed, stop, hard, n):
    """Q = area x speed within the way of the nose (rock lets it in no further than a calibre), then dying away."""
    t1 = (calibre if hard else _i("nose") * length) / speed
    q0 = math.pi / 4 * calibre ** 2 * speed
    t2 = max(stop / 3, 2 * t1)

    def Q(t):
        u = np.clip(t / t1, 0, 1)
        return q0 * (u - np.sin(2 * math.pi * u) / (2 * math.pi)) * np.exp(-np.maximum(t - t1, 0) / t2)
    return _steps(Q, n)


def soil(volume, energy, density, n):
    """The dome grows by the thrown volume in the time that its speed needs for its size."""
    if volume <= 0 or energy <= 0:
        return np.zeros(n)
    v = min(math.sqrt(2 * energy / (density * volume)), C_AIR)
    T = 2 * volume ** (1 / 3) / v

    def Q(t):
        u = np.clip(t / T, 0, 1)
        return volume / T * (1 - np.cos(2 * math.pi * u))
    return _steps(Q, n)


def ricochet(calibre, length, mass, twist, v0, velocity, to_listener, dur=2.0, seed=0):
    """Pa*m as it arrives, time from the bounce without the way r / c. to_listener: vector [m]."""
    rng = np.random.default_rng(seed)
    side = 0.8 * calibre * length
    spin = v0 / twist * _i("rebound")
    tumble = spin * (0.5 * (calibre / 2) ** 2) / (length ** 2 / 12 + (calibre / 4) ** 2)
    drag = RHO * _i("tumble_drag") * side / (2 * mass)
    x, v = np.zeros(3), np.asarray(velocity, float)
    L = np.asarray(to_listener, float)
    r0, n = float(np.linalg.norm(L)), int(dur * FS)
    out, a, b, w1, w2 = np.zeros(n), rng.uniform(0, 6.28), rng.uniform(0, 6.28), 0.0, 0.0
    noise = rng.standard_normal(n)
    late = 0.0
    for k in range(n):
        if k % 256 == 0:
            d = L - x
            r, s = float(np.linalg.norm(d)), float(np.linalg.norm(v))
            D = max(1 - float(v @ d) / (r * C_AIR), 0.25)
            F = _i("tumble_force") * 0.5 * RHO * s * s * side
            g = r0 / r / (4 * math.pi * C_AIR) / D
            fw = 0.2 * s / (0.5 * (calibre + length))
            K = math.tan(min(math.pi * fw / D / FS, 1.4))
            c = 1 / (1 + 1.414 * K + K * K)
            nw = _i("wake") * F * 2 * math.pi * fw * g * math.sqrt(FS / (2 * 2.22 * fw / D))
        a += 2 * math.pi * 2 * tumble / D / FS
        b += 2 * math.pi * spin / D / FS
        hp = (noise[k] - (1.414 + K) * w1 - w2) * c
        bp = K * hp + w1
        w1 = K * hp + bp
        lp = K * bp + w2
        w2 = K * bp + lp
        out[k] = g * F * 2 * math.pi * (2 * tumble * math.cos(a) + _i("lopsided") * spin * math.cos(b)) + nw * 1.414 * bp
        dt = 1 / FS / D
        x = x + v * dt
        v = v * (1 - drag * float(np.linalg.norm(v)) * dt)
        v[2] -= 9.81 * dt
    return out, {"spin": spin, "tumble": tumble}
