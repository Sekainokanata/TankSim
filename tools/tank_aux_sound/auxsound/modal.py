"""Modal radiators for the auxiliary units. Same method as
tank_drivetrain_sound/dtsound/modal.py and tank_track_sound ModalBody
(copied here so this folder stands alone; the C++ side should use one
shared FModalBank): unit-free mode shapes, modal mass, 2-pole velocity
resonator per mode (impulse invariance), pressure at 1 m =
rho c * 1/2 * sum rad_i * v_i, rad_i = sqrt(sigma_i * A_i / 2 pi).

Added here: free in-plane flexural modes of a ring (turret race / ring gear)."""
from __future__ import annotations

import math
import zlib

import numpy as np
from numba import njit

from .params import C_AIR, FS, RHO_C

E_STEEL, NU, RHO = 210e9, 0.29, 7850.0


def sigma_plate(f, a, b, h):
    cl = math.sqrt(E_STEEL / (RHO * (1 - NU ** 2)))
    fc = C_AIR ** 2 / (1.8 * cl * h)
    S, Pm = a * b, 2 * (a + b)
    f = np.asarray(f, float)
    s = np.where(f >= fc, 1.0, (Pm * C_AIR / fc) / (math.pi ** 2 * S) * np.sqrt(f / fc))
    return np.clip(s, 1e-4, 1.0)


def plate_modes(a, b, h, f_max=9000.0, n_max=40, rng=None):
    D = E_STEEL * h ** 3 / (12 * (1 - NU ** 2))
    k = math.sqrt(D / (RHO * h))
    fs = []
    for m in range(1, 80):
        for n in range(1, 80):
            f = 0.5 * math.pi * k * ((m / a) ** 2 + (n / b) ** 2)
            if f < f_max:
                fs.append(f)
    fs = np.sort(np.array(fs))
    w = np.ones(len(fs))
    if len(fs) > n_max:
        rng = rng or np.random.default_rng(0)
        keep = np.sort(rng.choice(len(fs), n_max, replace=False))
        keep[0] = 0
        w = np.full(n_max, math.sqrt(len(fs) / n_max))
        fs = fs[keep]
    M = RHO * h * a * b / 4
    rad = np.sqrt(sigma_plate(fs, a, b, h) * a * b / (2 * math.pi)) * w
    return fs, np.full(len(fs), M), rad


def ring_modes(R, b_axial, h_radial, f_max=9000.0):
    """In-plane flexural modes n = 2.. of a free thin ring:
    f_n = n(n^2-1)/sqrt(n^2+1) * sqrt(EI/(rho A R^4)) / 2pi.
    The ring itself radiates little (narrow); rad from its edge area."""
    A = b_axial * h_radial
    I = b_axial * h_radial ** 3 / 12
    k = math.sqrt(E_STEEL * I / (RHO * A * R ** 4))
    fs = []
    for n in range(2, 80):
        f = n * (n * n - 1) / math.sqrt(n * n + 1) * k / (2 * math.pi)
        if f > f_max:
            break
        fs.append(f)
    fs = np.array(fs)
    M = RHO * A * 2 * math.pi * R / 2
    S = b_axial * 2 * math.pi * R
    lam = C_AIR / fs
    sig = np.clip((2 * math.pi * h_radial / lam) ** 2, 1e-4, 1.0)      # narrow strip ~ line source
    rad = np.sqrt(sig * S / (2 * math.pi))
    return fs, np.full(len(fs), M), rad


class Bank:
    """Modes + drive gains for named input points (as dtsound.modal.Bank)."""

    def __init__(self, name, f, M, rad, eta, group=None):
        self.name = name
        self.f = np.asarray(f, float)
        self.M = np.asarray(M, float)
        self.rad = np.asarray(rad, float)
        self.eta = np.broadcast_to(np.asarray(eta, float), self.f.shape).copy()
        self.group = np.zeros(len(self.f), int) if group is None else np.asarray(group)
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
        self.couple = {}            # point -> per-group gain

    @staticmethod
    def assemble(name, parts, seed=0):
        """parts: list of (f, M, rad, eta). Each part is a group."""
        f = np.concatenate([p[0] for p in parts])
        M = np.concatenate([p[1] for p in parts])
        r = np.concatenate([p[2] for p in parts])
        eta = np.concatenate([np.broadcast_to(p[3], p[0].shape) for p in parts])
        grp = np.concatenate([np.full(len(p[0]), i) for i, p in enumerate(parts)])
        rng = np.random.default_rng(seed)
        f = f * rng.uniform(0.98, 1.02, len(f))       # real parts are not ideal
        return Bank(name, f, M, r, eta, grp)

    @staticmethod
    def box(name, dims, h, eta, seed=0, f_max=9000.0, n_panel=30):
        L, W, H = dims
        rng = np.random.default_rng(seed)
        parts = []
        for a, b in [(L, W), (L, W), (L, H), (L, H), (W, H), (W, H)]:
            f, M, r = plate_modes(a, b, h, f_max, n_panel, rng)
            parts.append((f, M, r, eta))
        bk = Bank.assemble(name, parts, seed)
        return bk

    def point(self, key, group_gain=None):
        """Mode-shape values at a drive point / modal mass. group_gain: dict
        group -> gain (how much of the force reaches that part). For a box
        the default puts the point on one random wall, others -16 dB."""
        if key not in self.points:
            r = np.random.default_rng(zlib.crc32(f"{self.name}/{key}".encode()))
            g = r.normal(0, 0.5, len(self.f)) / self.M
            if group_gain is None:
                ng = int(self.group.max()) + 1
                home = r.integers(ng)
                gg = np.where(self.group == home, 1.0, 0.16 if ng > 1 else 1.0)
            else:
                gg = np.array([group_gain.get(int(k), 0.0) for k in self.group])
            self.points[key] = g * gg
        return self.points[key]

    def respond(self, inputs: dict, out_len: int, groups=None):
        """inputs: {point key: force array (N)} -> pressure at 1 m (Pa*m).
        groups: only the modes of these groups radiate (None = all). The modes are
        linear and independent, so responses of disjoint group sets add up to the
        all-group response exactly (2026-12-17: used to place the turret ring and
        the turret shell at different points)."""
        keys = [k for k in inputs if np.ndim(inputs[k]) == 1]
        if not keys:
            return np.zeros(out_len)
        F = np.stack([np.asarray(inputs[k], float)[:out_len] for k in keys])
        Gm = np.stack([self.points[k] if k in self.points else self.point(k) for k in keys])
        if groups is not None:
            Gm = Gm * np.isin(self.group, list(groups))[None, :]
        return RHO_C * 0.5 * _bank(F, Gm, self.b0, self.b1, self.a1, self.a2, self.rad)


@njit(cache=True)
def _bank(F, Gm, b0, b1, a1, a2, rad):
    n_in, n = F.shape
    nm = len(b0)
    out = np.zeros(n)
    for i in range(nm):
        x1 = 0.0
        y1 = 0.0
        y2 = 0.0
        bb0, bb1, aa1, aa2, rr = b0[i], b1[i], a1[i], a2[i], rad[i]
        if rr == 0.0:
            continue
        g = Gm[:, i]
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
