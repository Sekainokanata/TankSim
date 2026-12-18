"""Building blocks of the track sound model, written so that each maps to a
small C++ class with explicit state (see ../INTERFACE.md):

  Params        flat access to params/track_sound.yaml
  hc_pulse      Hunt-Crossley contact force pulse (precomputed table)
  dip_pulse     force of a rubber-tyred wheel rolling over a link joint
  PulseBank     pulses precomputed on a speed grid, picked per event
  ModalBody     bank of 2-pole velocity resonators (one per mode)
  events        event times from the integrated track position
  place         overlap-add of pulses at fractional sample times

The offline renderer (render.py) runs these vectorised over whole signals;
the real-time version runs the same recursions per 256-sample block.
"""
from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml
from scipy.signal import lfilter, resample_poly

ROOT = Path(__file__).resolve().parents[2]          # tank_track_sound/
TS = ROOT / "track_sound"
FS = 48000
RHO_C = 413.0          # air, 20 °C
C_AIR = 343.0


class Params:
    def __init__(self, path: Path = TS / "params" / "track_sound.yaml"):
        self.raw = yaml.safe_load(path.read_text(encoding="utf-8"))

    def __call__(self, *keys):
        node = self.raw
        for k in keys:
            node = node[k]
        val = node["value"] if isinstance(node, dict) and "value" in node else node
        if isinstance(val, str):
            try:
                return float(val)       # PyYAML reads 8.0e6 as a string
            except ValueError:
                return val
        return val


P = Params()

# 2026-12-17: far-field normalisation of the radiated pressure. Radiated power
# W = rho c sigma int <v_n^2> dA, and p_rms(r)^2 = rho c W Q / (4 pi r^2), so the
# pressure at 1 m is rho c sqrt(sigma) sqrt(int v_n^2 dA) sqrt(Q / 4 pi). The
# first version used sigma (not sqrt(sigma)) and left out sqrt(Q / 4 pi).
# TSOUND_STEPS (env) lists the 2026-12-17 corrections to apply, for the
# step-by-step table in the work memo: rad, contact, idler, trim (default all).
import os as _os
STEPS = set((_os.environ.get("TSOUND_STEPS") or "rad,contact,idler,trim").split(","))
RAD_Q = float(P("radiation", "directivity_q"))
RAD_NORM = float(np.sqrt(RAD_Q / (4 * np.pi))) if "rad" in STEPS else 1.0


def _sig_pow(sigma):
    """sqrt(sigma) (correct) or sigma (first version, for the step table)."""
    return np.sqrt(sigma) if "rad" in STEPS else sigma


# --------------------------------------------------------------- contact
def hc_pulse(m: float, k: float, n: float, e: float, v_in: float,
             fs: int = FS, over: int = 16, t_max: float = 0.08) -> np.ndarray:
    """Force (N) of a mass m hitting a surface at v_in with the
    Hunt-Crossley law F = k d^n (1 + 3(1-e)/2 * d'/v_in), d >= 0.
    Integrated with RK4 at fs*over, low-passed and decimated to fs."""
    if v_in <= 1e-6:
        return np.zeros(1)
    dt = 1.0 / (fs * over)
    a = 1.5 * (1.0 - e) / v_in

    def acc(d, dd):
        if d <= 0:
            return 0.0, 0.0
        f = k * d ** n * (1.0 + a * dd)
        f = max(f, 0.0)
        return -f / m, f

    d, dd = 0.0, v_in
    out = []
    for _ in range(int(t_max / dt)):
        a1, f = acc(d, dd)
        a2, _ = acc(d + 0.5 * dt * dd, dd + 0.5 * dt * a1)
        a3, _ = acc(d + 0.5 * dt * (dd + 0.5 * dt * a1), dd + 0.5 * dt * a2)
        a4, _ = acc(d + dt * (dd + 0.5 * dt * a2), dd + dt * a3)
        d += dt * (dd + dt / 6 * (a1 + a2 + a3))
        dd += dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4)
        out.append(f)
        if d <= 0 and len(out) > 4:
            break
    f = np.array(out + [0.0] * (4 * over))
    return resample_poly(f, 1, over)


def dip_pulse(v: float, m: float, k_s: float, k_t: float, zeta_t: float,
              depth: float, length: float, fs: int = FS, over: int = 8) -> np.ndarray:
    """Dynamic contact force (N, deviation from the static load) of a
    wheel (mass m, spring k_s to the hull, tyre k_t with damping ratio
    zeta_t) rolling at speed v over a joint dip (depth, length): steep
    edges (20 % of the length each) and a flat bottom. Linear model."""
    if v <= 1e-6:
        return np.zeros(1)
    T = length / v
    dt = 1.0 / (fs * over)
    c = 2 * zeta_t * np.sqrt(k_t * m)
    nT = int(T / dt) + 1
    tail = int(0.06 / dt)
    t = np.arange(nT + tail) * dt
    u = np.clip(t / T, 0, 1)
    edge = 0.2
    r = np.where(u < edge, -depth * 0.5 * (1 - np.cos(np.pi * u / edge)),
                 np.where(u > 1 - edge, -depth * 0.5 * (1 - np.cos(np.pi * (1 - u) / edge)),
                          -depth))
    r[t > T] = 0.0
    rd = np.gradient(r, dt)
    y = yd = 0.0
    f = np.empty_like(t)
    for i in range(len(t)):
        ft = k_t * (y - r[i]) + c * (yd - rd[i])
        ydd = (-k_s * y - ft) / m
        yd += ydd * dt
        y += yd * dt
        f[i] = -ft      # positive = extra load on the link
    return resample_poly(f, 1, over)


class PulseBank:
    """Pulses on a speed grid; pick(v) returns the nearest one. C++: a
    table of float arrays indexed by speed bin."""

    def __init__(self, fn, v_grid):
        self.v = np.asarray(v_grid, float)
        self.pulses = [fn(v) for v in self.v]

    def pick(self, v: float) -> np.ndarray:
        return self.pulses[int(np.argmin(np.abs(self.v - v)))]


SPEED_GRID = np.array([0.3, 0.6, 1.0, 1.5, 2.2, 3.0, 4.0, 5.5, 7.0, 8.5, 10.0, 12.5])  # m/s


# --------------------------------------------------------------- modal bodies
class ModalBody:
    """Bank of modes. respond(force, point) -> radiated pressure at 1 m
    (Pa*m) for a force (N) applied at `point` along its direction.

    Mode i: q'' + eta_i w_i q' + w_i^2 q = phi_i(point) F, unit modal mass;
    radiated pressure at 1 m = rho c * sum_i rad_i * q'_i, with
    rad_i = sqrt(int (phi_i.n)^2 dA) * sqrt(sigma_i) * sqrt(Q/4pi) (see
    RAD_NORM). Velocity resonator by impulse invariance."""

    def __init__(self, name, f, eta, gains: dict, rad, max_f=16000.0):
        f = np.asarray(f, float)
        keep = (f > 0) & (f < max_f)
        self.name, self.f = name, f[keep]
        self.eta = np.broadcast_to(np.asarray(eta, float), f.shape)[keep]
        self.gain = {k: np.asarray(v, float)[keep] for k, v in gains.items()}
        self.rad = np.asarray(rad, float)[keep]
        w = 2 * np.pi * self.f
        s = self.eta * w / 2
        wd = np.sqrt(np.maximum(w ** 2 - s ** 2, 1.0))
        T = 1.0 / FS
        e = np.exp(-s * T)
        self.b = np.stack([np.full_like(w, T), -T * e * (np.cos(wd * T) + s / wd * np.sin(wd * T))], 1)
        self.a = np.stack([np.ones_like(w), -2 * e * np.cos(wd * T), e ** 2], 1)

    @classmethod
    def from_fem(cls, name, path=None, extra_eta=0.0, compact_radius=None):
        d = json.loads(Path(path or ROOT / "fem" / "out" / f"modes_{name}.json").read_text(encoding="utf-8"))
        f = np.asarray(d["f_hz"], float)
        if "rad_surface" in d:
            surf, sig = np.asarray(d["rad_surface"]), np.asarray(d["sigma"])
        else:           # json of the first version: rad = surface * sigma
            sig = 1 / (1 + (d["coincidence_hz"] / np.maximum(f, 1.0)) ** 2)
            surf = np.asarray(d["rad"]) / sig
        if compact_radius and "rad" in STEPS:
            # parts smaller than the wavelength radiate less than the plate law
            # says (unbaffled small body): pulsating-sphere factor (ka)^2/(1+(ka)^2)
            ka = 2 * np.pi * f / C_AIR * compact_radius
            sig = sig * ka ** 2 / (1 + ka ** 2)
        rad = surf * _sig_pow(sig)
        return cls(name, f, d["eta"] + extra_eta, d["gain"], rad * RAD_NORM)

    def respond(self, force: np.ndarray, point: str) -> np.ndarray:
        g = self.gain[point]
        out = np.zeros(len(force))
        for i in range(len(self.f)):
            if g[i] == 0 or self.rad[i] == 0:
                continue
            out += self.rad[i] * g[i] * lfilter(self.b[i], self.a[i], force)
        return RHO_C * out


def plate_body(Lx, Ly, h, eta, E=210e9, nu=0.29, rho=7850.0, f_max=4000.0,
               drive=(0.37, 0.43)):
    """Simply supported rectangular plate: modes, driving-point shape and
    radiation weight (surface rms of the unit-modal-mass shape x radiation
    efficiency below/above coincidence)."""
    D = E * h ** 3 / (12 * (1 - nu ** 2))
    mass = rho * h * Lx * Ly
    fc = C_AIR ** 2 / (2 * np.pi) * np.sqrt(rho * h / D)
    fs, g, rad = [], [], []
    for m in range(1, 30):
        for n in range(1, 30):
            f = np.pi / 2 * np.sqrt(D / (rho * h)) * ((m / Lx) ** 2 + (n / Ly) ** 2)
            if f > f_max:
                continue
            amp = 2 / np.sqrt(mass)       # unit modal mass
            fs.append(f)
            g.append(amp * np.sin(m * np.pi * drive[0] / Lx) * np.sin(n * np.pi * drive[1] / Ly))
            sigma = 1 / (1 + (fc / f) ** 2) * (1.0 if (m * n) % 2 else 0.3)  # even modes radiate less
            rad.append(amp / 2 * np.sqrt(Lx * Ly) * _sig_pow(sigma) * RAD_NORM)
    order = np.argsort(fs)
    return ModalBody("hull_plate", np.array(fs)[order], eta, {"drive": np.array(g)[order]},
                     np.array(rad)[order])


def beam_body(L, hgt, wid, eta, E=210e9, rho=7850.0):
    """Clamped-free beam (swing arm), bending in its stiff and soft plane."""
    beta = np.array([1.8751, 4.6941, 7.8548, 10.9955, 14.1372])
    A = hgt * wid
    m = rho * A * L
    fs, g, rad = [], [], []
    for I, w_rad in ((wid * hgt ** 3 / 12, wid), (hgt * wid ** 3 / 12, hgt)):
        for b in beta:
            fs.append((b / L) ** 2 * np.sqrt(E * I / (rho * A)) / (2 * np.pi))
            g.append(2 / np.sqrt(m))          # tip of a cantilever: |phi| = 2 / sqrt(m)
            rad.append(1 / np.sqrt(m) * np.sqrt(L * w_rad) * 0.3 * RAD_NORM)
    return ModalBody("swing_arm", fs, eta, {"tip": g}, rad)


# --------------------------------------------------------------- events
def track_position(v: np.ndarray) -> np.ndarray:
    """Integrated track travel s(t) (m) for a per-sample speed array."""
    return np.cumsum(v) / FS


def event_times(s: np.ndarray, pitch: float, offset: float = 0.0):
    """Sample times (float) at which s crosses offset + k*pitch, and k."""
    k0 = int(np.ceil((s[0] - offset) / pitch))
    k1 = int(np.floor((s[-1] - offset) / pitch))
    if k1 < k0:
        return np.zeros(0), np.zeros(0, int)
    ks = np.arange(k0, k1 + 1)
    targets = offset + ks * pitch
    t = np.interp(targets, s, np.arange(len(s)))
    return t, ks


def place(out: np.ndarray, pulse: np.ndarray, t: float, gain: float = 1.0):
    """Overlap-add `pulse` starting at fractional sample t (linear
    interpolation of the start), C++: same with a ring buffer."""
    i = int(t)
    fr = t - i
    n = min(len(pulse), len(out) - i - 1)
    if n <= 0 or i < 0:
        return
    out[i:i + n] += gain * (1 - fr) * pulse[:n]
    out[i + 1:i + 1 + n] += gain * fr * pulse[:n]


def delay_gain(sig: np.ndarray, delay_s: float, gain: float) -> np.ndarray:
    """Fractional delay (linear interpolation) and gain."""
    d = delay_s * FS
    i, fr = int(d), d - int(d)
    out = np.zeros_like(sig)
    if i < len(sig):
        out[i:] += (1 - fr) * sig[:len(sig) - i]
        out[i + 1:] += fr * sig[:len(sig) - i - 1]
    return gain * out


def lowpass1(sig, fc):
    a = np.exp(-2 * np.pi * fc / FS)
    return lfilter([1 - a], [1, -a], sig)


def bandnoise(n, lo, hi, rng):
    from scipy.signal import butter, sosfilt
    sos = butter(2, [lo, hi], btype="band", fs=FS, output="sos")
    return sosfilt(sos, rng.standard_normal(n))


@lru_cache(maxsize=None)
def hf_grains(seed=7, n_grains=8, length=0.03):
    """Decaying high-frequency noise grains (4-12 kHz) that stand in for the
    modes above the FEM range (dense, statistical region)."""
    rng = np.random.default_rng(seed)
    t = np.arange(int(length * FS)) / FS
    grains = []
    for _ in range(n_grains):
        x = bandnoise(len(t), 4000, 12000, rng) * np.exp(-t / 0.004)
        grains.append(x / np.sqrt((x ** 2).sum()))
    return grains
