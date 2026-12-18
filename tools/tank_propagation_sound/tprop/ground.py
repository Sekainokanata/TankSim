"""Ground reflection: impedance model and spherical-wave reflection coefficient.

Convention inside this module: physical time factor exp(-i w t), so a wave
travelling a distance R is exp(+i k R)/R (Attenborough, Li & Horoshenkov,
"Predicting Outdoor Sound", 2007, ch. 2).  The renderer works with numpy's
FFT convention (a delay tau multiplies by exp(-i w tau)), which is the complex
conjugate; use q_numpy() there.

Impedance: Miki (1990) form of Delany-Bazley, sigma = effective flow
resistivity in kPa s m^-2 (cgs rayl), f in Hz:
    Zc = 1 + 5.50 X^-0.632 + i 8.43 X^-0.632        X = f / sigma
    kc = k0 (1 + 7.81 X^-0.618 + i 11.41 X^-0.618)
Semi-infinite ground: Zs = Zc.  Rigid-backed layer of depth d: Zs = i Zc cot(kc d).

Reflection of a point source (normalised admittance beta = 1/Zs, grazing angle psi):
    Rp = (sin psi - beta) / (sin psi + beta)
    w  = sqrt(i k R2 / 2) (sin psi + beta)                 numerical distance
    F  = 1 + i sqrt(pi) w W(w),  W(z) = exp(-z^2) erfc(-i z) (Faddeeva)
    Q  = Rp + (1 - Rp) F
"""
from __future__ import annotations

import numpy as np
from scipy.special import wofz


def surface_impedance(f, sigma, layer_m=None, c=340.0):
    f = np.maximum(np.asarray(f, float), 1.0)
    X = f / sigma
    Zc = 1.0 + 5.50 * X ** -0.632 + 1j * 8.43 * X ** -0.632
    if layer_m is None:
        return Zc
    k0 = 2 * np.pi * f / c
    kc = k0 * (1.0 + 7.81 * X ** -0.618 + 1j * 11.41 * X ** -0.618)
    kd = kc * layer_m
    return 1j * Zc / np.tan(kd)


def q_phys(f, sin_psi, R2, sigma, layer_m=None, c=340.0):
    """Spherical-wave reflection coefficient (exp(-i w t) convention).
    f: (nf,), sin_psi and R2: scalars or (nt,) -> (nt, nf)."""
    f = np.asarray(f, float)
    sin_psi = np.atleast_1d(np.asarray(sin_psi, float))[:, None]
    R2 = np.atleast_1d(np.asarray(R2, float))[:, None]
    if sigma is None or sigma >= 1e7:
        return np.ones((sin_psi.shape[0], f.size), complex)
    beta = 1.0 / surface_impedance(f, sigma, layer_m, c)[None, :]
    k = 2 * np.pi * np.maximum(f, 1.0) / c
    Rp = (sin_psi - beta) / (sin_psi + beta)
    w = np.sqrt(0.5j * k * R2) * (sin_psi + beta)
    F = 1.0 + 1j * np.sqrt(np.pi) * w * wofz(w)
    return Rp + (1.0 - Rp) * F


def q_numpy(*a, **k):
    """Same, in numpy's FFT convention (conjugate)."""
    return np.conj(q_phys(*a, **k))


def excess_attenuation_db(f, hs, hr, d, sigma, layer_m=None, c=340.0):
    """Level of (direct + reflected) relative to free field, dB (check helper)."""
    R1 = np.hypot(d, hs - hr)
    R2 = np.hypot(d, hs + hr)
    sp = (hs + hr) / R2
    Q = q_phys(f, sp, R2, sigma, layer_m, c)[0]
    k = 2 * np.pi * np.asarray(f, float) / c
    ratio = 1.0 + Q * R1 / R2 * np.exp(1j * k * (R2 - R1))
    return 20 * np.log10(np.abs(ratio))
