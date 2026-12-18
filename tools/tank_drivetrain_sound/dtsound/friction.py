"""Friction noise of the slipping elements (design doc 5.5): main clutch
(dry), steering clutches (wet, in oil), brakes (dry discs), synchro.

Two parts, both forces on the friction surface (N):
1. the macroscopic stick-slip that the LuGre chain already computes at
   48 kHz: the friction torque minus its slow part (> 30 Hz), / radius.
   This is the judder at launch and the stick-slip near zero slip.
2. surface roughness: the normal force fluctuates by `roughness`, the
   friction force follows; its spectrum reaches up to v_slip / lambda
   (lambda = 0.4 mm asperity spacing, estimate), so the noise brightens
   with the slip speed and disappears when the element sticks.
The force drives the plate's own modes (friction squeal-like ringing) and
the housing.

C++: FFrictionNoise = 1 high-pass state + 1 varying low-pass state + RNG."""
from __future__ import annotations

import math

import numpy as np
from numba import njit
from scipy.signal import butter, lfilter

from .params import FS, P

ROUGH = P("friction_noise", "roughness")
LAMBDA = 0.4e-3


def highpass(x, fc):
    b, a = butter(2, fc / (FS / 2), "high")
    return lfilter(b, a, x)


@njit(cache=True)
def _var_lowpass(x, fc):
    """1-pole low-pass with a cutoff that changes per sample."""
    y = np.zeros_like(x)
    s = 0.0
    for i in range(len(x)):
        f = min(max(fc[i], 20.0), 0.45 * FS)
        a = math.exp(-2 * math.pi * f / FS)
        s = a * s + (1 - a) * x[i]
        y[i] = s
    return y


def friction_force(T, slip_v, N, mu, r, rng, rough=ROUGH, stick_v=0.005):
    """T: friction torque from the chain (N m); slip_v: sliding speed at the
    friction radius (m/s); N: normal force (N). Returns force (N)."""
    n = len(T)
    # torque ripple only counts while the surfaces are slipping or switching
    # between stick and slip (a locked clutch just passes the engine's
    # ripple on; that is not a friction noise)
    a = np.exp(-1 / (0.02 * FS))
    macro = np.abs(lfilter([1 - a], [1, -a], slip_v))     # bristle micro-slip averages out
    near = np.clip(macro / stick_v, 0.0, 1.0)
    sliding = np.clip(macro / stick_v - 1.0, 0.0, 1.0)
    stick = highpass(T, 30.0) / r * near
    noise = rng.standard_normal(n)
    fc = np.abs(slip_v) / LAMBDA
    noise = _var_lowpass(noise, fc)
    noise = _var_lowpass(noise, fc)                     # 2nd order
    # keep the level independent of the bandwidth (power ~ fc)
    noise *= np.sqrt(np.clip(fc, 20.0, 0.45 * FS) / 2000.0) * 2.5
    return stick + rough * mu * np.abs(N) * sliding * noise
