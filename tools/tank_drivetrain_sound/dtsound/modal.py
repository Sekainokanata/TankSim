"""Modal radiators: housings (boxes of ribbed cast walls), thick hull
plates, free circular discs (clutch plates, brake discs) and rods (gear
lever and linkage). Same idea as tank_track_sound ModalBody: unit-free
mode shapes, modal mass, 2-pole velocity resonator per mode (impulse
invariance), radiated pressure at 1 m = rho c * sum rad_i * v_i with
rad_i = sqrt(sigma_i * A_i / 2 pi) (sigma = radiation efficiency).

C++: FModalBank with per-mode (b0, b1, a1, a2) and per-input gain rows."""
from __future__ import annotations

import math
import zlib

import numpy as np
from numba import njit

from .params import C_AIR, FS, RHO_C

E_STEEL, NU, RHO = 210e9, 0.29, 7850.0


def sigma_plate(f, a, b, h, h_bend=None, mass_factor=1.0):
    """Radiation efficiency of a baffled plate (Maidanik-type estimate).
    h_bend / mass_factor: ribbed plate (bending stiffness of a plate of
    thickness h_bend, mass of h * mass_factor) -> critical frequency
    fc = c^2 / (2 pi) * sqrt(m'' / D)."""
    hb = h if h_bend is None else h_bend
    D = E_STEEL * hb ** 3 / (12 * (1 - NU ** 2))
    fc = C_AIR ** 2 / (2 * math.pi) * math.sqrt(RHO * h * mass_factor / D)
    S, Pm = a * b, 2 * (a + b)
    f = np.asarray(f, float)
    s = np.where(f >= fc, 1.0, (Pm * C_AIR / fc) / (math.pi ** 2 * S) * np.sqrt(f / fc))
    return np.clip(s, 1e-4, 1.0)


def plate_modes(a, b, h, f_max=9000.0, n_max=60, rng=None, h_bend=None, mass_factor=1.0):
    hb = h if h_bend is None else h_bend
    D = E_STEEL * hb ** 3 / (12 * (1 - NU ** 2))
    k = math.sqrt(D / (RHO * h * mass_factor))
    fs = []
    for m in range(1, 60):
        for n in range(1, 60):
            f = 0.5 * math.pi * k * ((m / a) ** 2 + (n / b) ** 2)
            if f < f_max:
                fs.append(f)
    fs = np.sort(np.array(fs))
    w = np.ones(len(fs))
    if len(fs) > n_max:            # keep n_max, scale to keep the energy
        rng = rng or np.random.default_rng(0)
        keep = np.sort(rng.choice(len(fs), n_max, replace=False))
        keep[0] = 0
        w = np.full(n_max, math.sqrt(len(fs) / n_max))
        fs = fs[keep]
    M = RHO * h * mass_factor * a * b / 4
    rad = np.sqrt(sigma_plate(fs, a, b, h, hb, mass_factor) * a * b / (2 * math.pi)) * w
    return fs, np.full(len(fs), M), rad


FREE_DISC_L2 = [5.25, 9.08, 12.23, 20.52, 21.6, 33.1, 35.2, 38.5, 46.7, 52.9, 59.9, 61.8, 75.3]


def disc_modes(a, h, f_max=12000.0):
    D = E_STEEL * h ** 3 / (12 * (1 - NU ** 2))
    k = math.sqrt(D / (RHO * h)) / (2 * math.pi * a * a)
    fs = np.array([l * k for l in FREE_DISC_L2])
    fs = fs[fs < f_max]
    S = math.pi * a * a
    M = RHO * h * S / 4
    rad = np.sqrt(sigma_plate(fs, 1.77 * a, 1.77 * a, h) * S / (2 * math.pi))
    return fs, np.full(len(fs), M), rad


def rod_modes(L, d, f_max=9000.0):
    EI = E_STEEL * math.pi * d ** 4 / 64
    rA = RHO * math.pi * d * d / 4
    bl = [1.875, 4.694, 7.855, 10.996, 14.137, 17.279, 20.420, 23.562]
    fs = np.array([(x / L) ** 2 / (2 * math.pi) * math.sqrt(EI / rA) for x in bl])
    fs = fs[fs < f_max]
    M = rA * L / 4
    rad = np.sqrt(np.clip((fs * math.pi * d / C_AIR) ** 2, 1e-4, 1) * d * L / (2 * math.pi))
    return fs, np.full(len(fs), M), rad


class Bank:
    """Modes + drive gains for named input points."""

    def __init__(self, name, f, M, rad, eta, seed=0, pattern=None):
        self.name = name
        self.pattern = pattern or name       # names the random mode shape values
        self.f = np.asarray(f, float)
        self.M = np.asarray(M, float)
        self.rad = np.asarray(rad, float)
        self.eta = np.broadcast_to(np.asarray(eta, float), self.f.shape).copy()
        self.rng = np.random.default_rng(seed)
        w = 2 * np.pi * self.f
        s = self.eta * w / 2
        wd = np.sqrt(np.maximum(w ** 2 - s ** 2, 1.0))
        T = 1.0 / FS
        e = np.exp(-s * T)
        self.b0 = np.full_like(w, T)
        self.b1 = -T * e * (np.cos(wd * T) + s / wd * np.sin(wd * T))
        self.a1 = -2 * e * np.cos(wd * T)
        self.a2 = e ** 2
        self.points = {}
        self.panel = None      # for a box: which wall each mode belongs to

    @staticmethod
    def box(name, dims, h, eta, seed=0, f_max=9000.0, n_panel=40, rib=None, pattern=None, space=2.0):
        """Housing as 6 walls. rib = None: plain simply supported plates
        (first version). rib = dict(stiffness_factor, mass_factor, scatter):
        ribbed casting. Each wall bends like a plate of thickness
        stiffness_factor * h and weighs mass_factor * (plain wall); the
        mode frequencies are then scattered by +-scatter (random, fixed
        per seed), because a cast wall with ribs, bosses and flanges has
        no regular plate mode pattern.
        space: solid angle / pi the walls radiate into. 2 = each wall sits in a
        large baffle (a case bolted to the hull side); 4 = a free-standing case:
        the pressure at 1 m averaged over the sphere, which carries the same power
        as the walls. The cabin model (tank_interior_sound) takes Pa*m of a free
        point source, so the cases inside the hull need 4 (2026-12-22, was 2 for
        all: 3 dB too much power into the cabin)."""
        L, W, H = dims
        rng = np.random.default_rng(seed)
        hb = h * (rib["stiffness_factor"] if rib else 1.0)
        mf = rib["mass_factor"] if rib else 1.0
        sc = rib["scatter"] if rib else 0.03
        fs, Ms, rads, pan = [], [], [], []
        for i, (a, b) in enumerate([(L, W), (L, W), (L, H), (L, H), (W, H), (W, H)]):
            f, M, r = plate_modes(a, b, h, f_max, n_panel, rng, hb, mf)
            f = f * rng.uniform(1 - sc, 1 + sc, len(f))
            fs.append(f); Ms.append(M); rads.append(r * math.sqrt(2.0 / space)); pan.append(np.full(len(f), i))
        bk = Bank(name, np.concatenate(fs), np.concatenate(Ms), np.concatenate(rads), eta, seed, pattern)
        bk.panel = np.concatenate(pan)
        return bk

    def point(self, key):
        """Mode shape values at a drive point (random, unit mean square,
        fixed per key), divided by modal mass."""
        if key not in self.points:
            r = np.random.default_rng(zlib.crc32(f"{self.pattern}/{key}".encode()))   # same every run
            # random point on the structure: shape values with mean square 1/4
            # (sin*sin of a simply supported plate), divided by the modal mass
            g = r.normal(0, 0.5, len(self.f)) / self.M
            if self.panel is not None:
                # a drive point (bearing boss, valve, ...) sits on one wall;
                # the other walls only get what crosses the edges (est. -16 dB)
                home = r.integers(6)
                g = g * np.where(self.panel == home, 1.0, 0.16)
            self.points[key] = g
        return self.points[key]

    def respond(self, inputs: dict, out_len: int):
        """inputs: {point key: force array (N)} -> pressure at 1 m (Pa*m)."""
        keys = [k for k in inputs if np.ndim(inputs[k]) == 1]
        if not keys:
            return np.zeros(out_len)
        F = np.stack([np.asarray(inputs[k], float)[:out_len] for k in keys])
        Gm = np.stack([self.point(k) for k in keys])       # (n_in, n_modes)
        # radiated: rms surface velocity of mode i = q_dot * rms(shape) = q_dot / 2
        return RHO_C * 0.5 * _bank(F, Gm, self.b0, self.b1, self.a1, self.a2, self.rad)


@njit(cache=True, parallel=False)
def _bank(F, Gm, b0, b1, a1, a2, rad):
    n_in, n = F.shape
    nm = len(b0)
    out = np.zeros(n)
    for i in range(nm):
        x1 = 0.0
        y1 = 0.0
        y2 = 0.0
        g = Gm[:, i]
        bb0, bb1, aa1, aa2, rr = b0[i], b1[i], a1[i], a2[i], rad[i]
        if rr == 0.0:
            continue
        for t in range(n):
            x = 0.0
            for j in range(n_in):
                x += g[j] * F[j, t]
            y = bb0 * x + bb1 * x1 - aa1 * y1 - aa2 * y2
            x1 = x
            y2 = y1
            y1 = y
            out[t] += rr * y
    return out
