"""DSP helpers for the weapon sounds.

C++ mapping (see INTERFACE.md):
  bl_event()       -> FBlepEvent: analytic waveform sampled at OS x 48 kHz and decimated here;
                      in C++ a precomputed band-limited step (BLEP) table corrects the jumps.
  iso9613_alpha()  -> shared with tank_propagation_sound (atmos.py); copied so this folder stands alone.
  min_phase()      -> offline only (builds per-path filters for the listening scenes).
  svf_noise()      -> FTimeVaryingSVF: Chamberlin/TPT state-variable band-pass, fc and Q per sample.
  hertz_pulse()    -> FContactPulse: half-sine force of Hertz duration, same as tank_track_sound.
"""
from __future__ import annotations

import math

import numpy as np
from numba import njit
from scipy.signal import resample_poly

from .params import C_AIR, FS, OS, RHO_C


# ------------------------------------------------------------------ band-limited events
def bl_event(func, t_start, dur, n_total, os=OS):
    """Sample func(t) (t in s from the event start, 0 before) at os*FS from
    t_start for dur seconds and decimate to FS into an array of n_total
    samples. func must accept a numpy array and return 0 for t < 0."""
    fs_hi = FS * os
    pre = 64 / FS                                  # room for the decimation filter
    # 2026-12-18 (本拠レビュー v3): the oversampled grid is laid on the 48 kHz
    # output grid (first sample at i0/FS, i0 = floor), so output sample m is
    # exactly time (i0 + m)/FS and the fractional part of t_start is kept.
    # Before: grid from t_start - pre and i0 = round(...), i.e. the event start
    # was rounded to a whole 48 kHz sample (up to +-10.4 us).
    i0 = int(math.floor((t_start - pre) * FS))
    t0 = i0 / FS
    n_hi = int(math.ceil((dur + 2 * pre + 1 / FS) * fs_hi))
    t = t0 + np.arange(n_hi) / fs_hi - t_start
    x = func(t)
    y = resample_poly(x, 1, os, window=("kaiser", 10.0))
    out = np.zeros(n_total)
    a, b = max(i0, 0), min(i0 + len(y), n_total)
    if b > a:
        out[a:b] = y[a - i0:b - i0]
    return out


def delay_frac(x, d, n_out):
    """x delayed by d samples (d >= 0, fractional allowed), n_out samples.
    Whole part by shifting, the rest by a linear phase on a zero-padded FFT
    (2026-12-18, 本拠レビュー v3: no whole-sample steps in the interaural time)."""
    x = np.asarray(x, float)
    k = int(math.floor(d))
    u = d - k
    if u > 1e-9:
        nf = 1 << int(math.ceil(math.log2(len(x) + 64)))
        X = np.fft.rfft(x, nf)
        f = np.fft.rfftfreq(nf)
        x = np.fft.irfft(X * np.exp(-2j * np.pi * f * u), nf)[: len(x) + 1]
    y = np.zeros(n_out)
    m = min(len(x), n_out - k)
    if m > 0:
        y[k:k + m] = x[:m]
    return y


# ------------------------------------------------------------------ air absorption (ISO 9613-1)
def iso9613_alpha(f, temp_c=15.0, rh=70.0, p_kpa=101.325):
    """Pure-tone attenuation coefficient [dB/m], ISO 9613-1:1993 eq. (3)-(5)."""
    f = np.asarray(f, float)
    T = temp_c + 273.15
    T0, T01, pr = 293.15, 273.16, 101.325
    pa = p_kpa
    C = -6.8346 * (T01 / T) ** 1.261 + 4.6151
    psat = 10 ** C
    h = rh * psat * pr / pa
    frO = pa / pr * (24 + 4.04e4 * h * (0.02 + h) / (0.391 + h))
    frN = pa / pr * (T / T0) ** -0.5 * (9 + 280 * h * math.exp(-4.170 * ((T / T0) ** (-1 / 3) - 1)))
    a = 8.686 * f ** 2 * (1.84e-11 * (pr / pa) * (T / T0) ** 0.5
                          + (T / T0) ** -2.5 * (0.01275 * math.exp(-2239.1 / T) / (frO + f ** 2 / frO)
                                                 + 0.1068 * math.exp(-3352.0 / T) / (frN + f ** 2 / frN)))
    return a


# ------------------------------------------------------------------ ground (Miki model, plane-wave reflection)
# ------------------------------------------------------------------ minimum phase
def min_phase(mag, n_fft):
    """Minimum-phase spectrum (rfft bins) from a magnitude on the same bins."""
    m = np.maximum(np.asarray(mag, float), 1e-9)
    full = np.concatenate([m, m[-2:0:-1]])
    c = np.fft.ifft(np.log(full)).real
    w = np.zeros(n_fft)
    w[0] = 1
    w[1:n_fft // 2] = 2
    w[n_fft // 2] = 1
    return np.exp(np.fft.fft(c * w))[: n_fft // 2 + 1]


def head_shadow(f, cos_theta, a=0.0875):
    """Brown & Duda (1998) one-pole/one-zero head shadow. cos_theta = cosine
    of the angle between the ear axis (pointing out of this ear) and the
    direction to the source."""
    theta = math.degrees(math.acos(np.clip(cos_theta, -1, 1)))
    alpha = 1.05 + 0.95 * math.cos(math.radians(theta / 150.0 * 180.0)) if theta < 150 else 0.1
    w0 = C_AIR / a
    jw = 1j * 2 * np.pi * np.asarray(f, float)
    return (1 + alpha * jw / (2 * w0)) / (1 + jw / (2 * w0))


# ------------------------------------------------------------------ contact
E_STEEL, NU_STEEL = 210e9, 0.29
MATERIALS = {"steel": (210e9, 0.29, 7850.0), "brass": (110e9, 0.34, 8500.0),
             "rubber_mat": (0.02e9, 0.45, 1200.0), "bronze": (100e9, 0.34, 8800.0)}


def hertz_duration(m_eff, R_eff, v, mat1="steel", mat2="steel"):
    E1, n1, _ = MATERIALS[mat1]
    E2, n2, _ = MATERIALS[mat2]
    Es = 1.0 / ((1 - n1 ** 2) / E1 + (1 - n2 ** 2) / E2)
    v = max(v, 1e-3)
    return 2.868 * (m_eff ** 2 / (R_eff * Es ** 2 * v)) ** 0.2


def hertz_pulse(force, t0, J, tc):
    """Add a half-sine force pulse of impulse J [N s] and duration tc [s]
    starting at t0 [s] into the force array (sample rate FS). Area exact."""
    n = len(force)
    i0 = int(math.floor(t0 * FS))
    n_s = max(int(math.ceil(tc * FS)) + 2, 2)
    t = (i0 + np.arange(n_s + 1)) / FS - t0                   # sample edges
    # integral of (pi J /(2 tc)) sin(pi t / tc) over [0, tc] -> cumulative
    tt = np.clip(t, 0, tc)
    cum = J * 0.5 * (1 - np.cos(np.pi * tt / tc))
    seg = np.diff(cum) * FS                                    # mean force per sample
    a, b = max(i0, 0), min(i0 + n_s, n)
    if b > a:
        force[a:b] += seg[a - i0:b - i0]


# ------------------------------------------------------------------ time-varying band noise
@njit(cache=True)
def _svf(x, fc, q):
    n = len(x)
    y = np.zeros(n)
    ic1 = 0.0
    ic2 = 0.0
    for i in range(n):
        g = math.tan(math.pi * min(fc[i], 0.45 * 48000.0) / 48000.0)
        k = 1.0 / q[i]
        a1 = 1.0 / (1.0 + g * (g + k))
        a2 = g * a1
        a3 = g * a2
        v3 = x[i] - ic2
        v1 = a1 * ic1 + a2 * v3
        v2 = ic2 + a2 * ic1 + a3 * v3
        ic1 = 2 * v1 - ic1
        ic2 = 2 * v2 - ic2
        y[i] = v1 * k          # unity-peak band-pass
    return y


def svf_noise(rms, fc, q, seed):
    """Band noise with per-sample rms (of the band-passed output), centre
    frequency fc and quality q."""
    rng = np.random.default_rng(seed)
    n = len(rms)
    w = rng.standard_normal(n)
    fc = np.broadcast_to(np.asarray(fc, float), (n,)).copy()
    q = np.broadcast_to(np.asarray(q, float), (n,)).copy()
    y = _svf(w, fc, q)
    # unity-variance input through a unity-peak band-pass of quality q: variance ~ pi fc/(q FS) * 2
    norm = np.sqrt(np.maximum(np.pi * fc / (q * FS) * 2.0, 1e-12))
    return y / norm * rms


def onepole_lp(x, fc):
    a = math.exp(-2 * math.pi * fc / FS)
    from scipy.signal import lfilter
    return lfilter([1 - a], [1, -a], x)


def ground_q(f, sin_psi, R2, sigma_kpa=200.0):
    """Spherical-wave reflection coefficient Q = Rp + (1 - Rp) F(w) of a point
    source over a locally reacting ground (Miki impedance), in numpy's FFT
    convention. Same formulas as tank_propagation_sound/tprop/ground.py
    (Attenborough, Li & Horoshenkov 2007, ch. 2), copied so that this package
    stands alone. At grazing incidence Rp -> -1 and the ground wave F keeps
    the low frequencies from cancelling."""
    from scipy.special import wofz
    f = np.maximum(np.asarray(f, float), 1.0)
    X = f / sigma_kpa
    Zc = 1.0 + 5.50 * X ** -0.632 + 1j * 8.43 * X ** -0.632     # exp(-i w t) convention
    beta = 1.0 / Zc
    k = 2 * np.pi * f / C_AIR
    Rp = (sin_psi - beta) / (sin_psi + beta)
    w = np.sqrt(0.5j * k * R2) * (sin_psi + beta)
    F = 1.0 + 1j * np.sqrt(np.pi) * w * wofz(w)
    return np.conj(Rp + (1.0 - Rp) * F)
