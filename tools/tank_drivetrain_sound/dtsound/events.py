"""Shift and steering events -> forces and small direct sounds.

Each event from sequence.simulate (time, name, value) becomes a short force
pulse on a structure (lever rod, gearbox case, steering case) or, for the
oil, a direct pressure at 1 m. The dog clunk itself is NOT here: it comes
from the chain's dog torque (backlash spring), see render.py.

Pulse = half-sine of duration tau and peak F (a stiff contact). Peaks and
durations are estimates (contact of small steel parts: 0.1-0.6 ms).

C++: FEventSink keyed by name -> (target bank, input point, F, tau)."""
from __future__ import annotations

import numpy as np
from scipy.signal import butter, lfilter

from .params import FS

# name: (target, point, peak N, tau s)
TABLE = {
    "lever_start":         ("linkage", "lever", 150.0, 0.0012),
    "reverse_lever_start": ("linkage", "lever", 200.0, 0.0012),
    "lever_detent":        ("linkage", "detent", 450.0, 0.0003),
    "lever_end":           ("linkage", "stop", 1800.0, 0.0006),
    "valve_open":          ("gearbox", "valve", 350.0, 0.0002),
    "valve_close":         ("gearbox", "valve", 250.0, 0.0002),
    "clutch_released":     ("main_clutch", "release", 300.0, 0.0008),
    "clutch_bite":         ("main_clutch", "release", 500.0, 0.0006),
    "dog_out":             ("gearbox", "fork", 900.0, 0.0004),
    "synchro_start":       ("gearbox", "synchro", 600.0, 0.0005),
    "synchro_end":         ("gearbox", "synchro", 300.0, 0.0005),
    "ratchet":             ("gearbox", "dog", 2500.0, 0.00025),
    "steer_valve":         ("steering", "valve", 300.0, 0.0002),
}


def half_sine(F, tau):
    L = max(2, int(tau * FS))
    return F * np.sin(np.pi * (np.arange(L) + 0.5) / L)


def place(x, pulse, k):
    k = int(k)
    if k >= len(x):
        return
    m = min(len(pulse), len(x) - k)
    x[k:k + m] += pulse[:m]


def event_forces(events, n, rng):
    """-> {(target, point): force array}"""
    out = {}
    for t, name, val in events:
        if name not in TABLE:
            continue
        tgt, pt, F, tau = TABLE[name]
        if name == "ratchet":
            F *= min(abs(val) / 15.0, 1.5) + 0.2
        F *= rng.uniform(0.8, 1.2)
        arr = out.setdefault((tgt, pt), np.zeros(n))
        place(arr, half_sine(F, tau * rng.uniform(0.85, 1.15)), t * FS)
        if name == "lever_end":                     # lever bounces once on its stop
            place(arr, half_sine(F * 0.25, tau), t * FS + rng.uniform(0.006, 0.012) * FS)
    # sleeve sliding on the splines: a 30-40 ms rough scrape
    for t, name, val in events:
        if name != "sleeve_slide":
            continue
        L = int(rng.uniform(0.03, 0.04) * FS)
        b, a = butter(2, [800 / (FS / 2), 6000 / (FS / 2)], "band")
        s = lfilter(b, a, rng.standard_normal(L)) * np.hanning(L) * 60.0
        place(out.setdefault(("gearbox", "fork"), np.zeros(n)), s, t * FS)
    return out


def oil_hiss(hyd, steer_frac_sum_rate, rng, n):
    """Oil flow through the control valves while the clutch cylinder fills or
    empties and while a steering clutch fills: band noise ~ |flow|.
    Returns direct pressure at 1 m (Pa*m)."""
    flow = np.abs(np.gradient(hyd)) * FS                 # 1/s
    flow = flow / 8.0 + np.abs(steer_frac_sum_rate) / 4.0
    b, a = butter(2, [1500 / (FS / 2), 9000 / (FS / 2)], "band")
    noise = lfilter(b, a, rng.standard_normal(n))
    noise /= noise.std() + 1e-12
    a = np.exp(-1 / (0.03 * FS))
    env = lfilter([1 - a], [1, -a], np.clip(flow, 0, 3))
    return 0.10 * env * noise


def pump_force(theta_pump, teeth, rng):
    """Gear pump pressure ripple as a force on the steering case (N)."""
    u = teeth * theta_pump / (2 * np.pi)
    f = 4.0 * np.cos(2 * np.pi * u) + 1.5 * np.cos(4 * np.pi * u + 1.1) + 0.6 * np.cos(6 * np.pi * u + 2.3)
    return f * (1 + 0.05 * rng.standard_normal(len(u)))
