"""Sound of the intake side and of the start (design doc ch. 3 and 6).

Chain for each carburettor (as in engine sound v1: valve flow -> waveguide
-> radiation):
  throttle mass flow (model.py) -> volume velocity at the carburettor mouth
  -> duct (digital waveguide) -> air cleaner (lumped volume) -> outlet duct
  -> deck grille, radiated as a monopole p = rho/(4 pi r) dU/dt
plus throttle hiss (flow noise ~ flow x pressure drop).

Starter sounds: electric (solenoid, pinion engagement, motor whine at the
commutator and pinion mesh rates, overrun and release), inertia starter
(geared flywheel whine while cranked by hand, clutch slip squeal,
engagement clack). A stand-in exhaust (exhaust valve flow -> pipe ->
tailpipe) and valvetrain ticks are included only so the listening files are
complete; on the PC they are replaced by the engine sound v1.
"""
from __future__ import annotations

import numpy as np
from numba import njit
from scipy.signal import butter, lfilter, sosfilt

from .model import FS, IN, SE, SI

RHO = 1.2
C = 343.0


def hp(x, fc, order=2):
    return sosfilt(butter(order, fc, "highpass", fs=FS, output="sos"), x, axis=0)


def bp(x, lo, hi, order=2):
    return sosfilt(butter(order, [lo, hi], "bandpass", fs=FS, output="sos"), x, axis=0)


def lp(x, fc, order=2):
    return sosfilt(butter(order, fc, "lowpass", fs=FS, output="sos"), x, axis=0)


@njit(cache=True)
def _tube(u_in, n_delay, r_closed, r_open_a, loss):
    """Uniform tube, volume velocity u_in injected at the closed-ish end
    (reflection r_closed), open far end with reflection -lowpass(r_open_a).
    Returns the volume velocity leaving the open end."""
    n = u_in.shape[0]
    fwd = np.zeros(n_delay)
    bwd = np.zeros(n_delay)
    out = np.zeros(n)
    lpst = 0.0
    i_w = 0
    for i in range(n):
        j = i_w
        arrive_open = fwd[j] * loss
        # open end: reflection is minus a one-pole lowpass of the arriving wave
        lpst = (1 - r_open_a) * arrive_open + r_open_a * lpst
        refl = -lpst
        out[i] = arrive_open - refl          # u ~ (p+ - p-) / Z0
        arrive_closed = bwd[j] * loss
        fwd[j] = r_closed * arrive_closed + u_in[i]
        bwd[j] = refl
        i_w = (i_w + 1) % n_delay
    return out


def intake_sound(res, dist=8.0):
    """Pressure at `dist` m from the deck grilles (mono) and the hiss part."""
    mth = res["mdot_throttle"]                     # (n, 4)
    pm = res["p_plenum"]
    n = mth.shape[0]
    u = hp(mth / RHO, 15.0)                        # fluctuating volume velocity
    L1, L2 = IN["duct_length"], IN["outlet_length"]
    d1 = max(int(L1 / C * FS), 2)
    d2 = max(int(L2 / C * FS), 2)
    out = np.zeros(n)
    A = np.pi * IN["duct_diameter"] ** 2 / 4
    # air cleaner volume as a Helmholtz-type low-pass between the ducts
    f_box = C / (2 * np.pi) * np.sqrt(A / (IN["cleaner_volume"] * (L2 + 0.03)))
    for k in range(mth.shape[1]):
        thr = np.clip(res["throttle"], 0, 1)
        r_closed = 0.92 - 0.3 * float(np.mean(thr))   # nearly closed throttle reflects
        a = _tube(np.ascontiguousarray(u[:, k]), d1, r_closed, 0.55, 0.995)
        b = lp(a, max(f_box * 3, 200.0), 1) * 0.7 + lp(a, f_box, 2) * 0.3
        c = _tube(np.ascontiguousarray(b), d2, 0.5, 0.45, 0.995)
        out += c
    p = RHO / (4 * np.pi * dist) * np.gradient(out) * FS
    # throttle hiss: flow through a large pressure drop
    rng = np.random.default_rng(11)
    drop = np.clip(1 - pm / 101325.0, 0, 1)
    hiss_env = (mth * drop ** 1.5).sum(1)
    hiss = bp(rng.standard_normal(n), 1800, 9000) * lp(hiss_env, 30.0, 1)
    hiss *= 0.5 * IN["hiss_gain"] / dist
    return p + hiss, hiss


def electric_starter_sound(res, events, dist=8.0):
    """events: dict with 'engage' and 'release' sample indices."""
    n = len(res["rpm"])
    rng = np.random.default_rng(21)
    rpm_m = res["starter_rpm"]
    load = np.abs(res["starter_torque"]) / 800.0
    on = (rpm_m > 1) | (load > 0)
    ph = np.cumsum(rpm_m / 60.0) / FS
    seg, pin = SE["commutator_segments"], SE["pinion_teeth"]
    whine = (0.6 * np.sin(2 * np.pi * seg * ph) + 0.5 * np.sin(2 * np.pi * pin * ph)
             + 0.25 * np.sin(2 * np.pi * 2 * pin * ph) + 0.15 * np.sin(2 * np.pi * ph))
    whine *= (0.25 + load) * on
    brush = bp(rng.standard_normal(n), 2500, 8000) * 0.15 * on * (0.3 + load)
    # motor current surge with each compression (load) -> low growl
    growl = bp(load * on, 20, 400) * 0.0
    sig = whine + brush + growl
    sig = lp(sig, 6000)
    for s in events.get("engage", []):
        sig += _clunk(n, s, 0.9, [210, 540, 1220, 2650], rng)            # solenoid pull-in
        sig += _clunk(n, s + int(0.045 * FS), 1.3, [780, 1900, 3400, 5200], rng)  # pinion into ring
    for s in events.get("release", []):
        sig += _clunk(n, s, 0.7, [180, 460, 1500, 3100], rng)
        tail = np.zeros(n)
        L = int(0.25 * FS)
        tt = np.arange(L) / FS
        if s + L < n:                                     # pinion run-down rattle
            tail[s:s + L] = bp(rng.standard_normal(L), 1500, 6000) * np.exp(-tt / 0.06) * 0.3
        sig += tail
    return sig * 0.08 / dist * 8.0


def stage_ratios():
    """Speed of the planet carriers over the flywheel's; a fixed ring gear of Z teeth meshes Z times a turn
    of its carrier. Two equal stages of the step-up behind the chain (24:18), and the reduction to the pinion."""
    i = (SI["step_up_ratio"] / (24 / 18)) ** 0.5
    return [1 / i, 1 / i ** 2, 1 / (SI["engage_ratio"] / (113 / 12))]


def inertia_starter_sound(res, events, dist=8.0):
    n = len(res["rpm"])
    rng = np.random.default_rng(31)
    rpm_f = res["starter_rpm"]
    ph = np.cumsum(rpm_f / 60.0) / FS
    teeth = [int(t) for t in str(SI["gear_teeth"]).split(",")]
    whine = np.zeros(n)
    ratios = stage_ratios()
    for t, rr in zip(teeth, ratios):
        f = t * rr * rpm_f / 60.0
        whine += np.sin(2 * np.pi * t * rr * ph) * f ** 2 / (f ** 2 + 600.0 ** 2)   # a case of 9 cm radius: ka = 1 at 600 Hz
    lvl = np.clip(rpm_f / 10000.0, 0, 1.2)
    # the hand crank pulses the load: two pushes per crank turn
    crank = np.cumsum(rpm_f / SI["step_up_ratio"] / 60.0) / FS
    push = 0.7 + 0.3 * np.cos(2 * np.pi * 2 * crank) ** 2
    whine *= lvl ** 1.5 * push
    hum = bp(rng.standard_normal(n), 300, 3000) * 0.08 * lvl
    slip = res["clutch_slip_rpm"]
    squeal = bp(rng.standard_normal(n), 1200, 4200) * np.clip(slip / 3000.0, 0, 1) * 0.6
    squeal += 0.25 * np.sin(2 * np.pi * np.cumsum(1800 + 0.1 * slip) / FS) * np.clip(slip / 3000, 0, 1)
    sig = whine * 0.5 + hum + squeal
    for s in events.get("engage", []):
        sig += _clunk(n, s, 1.5, [320, 880, 2100, 4300], rng)
    for s in events.get("crank_on", []):
        sig += _clunk(n, s, 0.4, [600, 1700, 3900], rng)
    for s in events.get("release", []):
        sig += _clunk(n, s, 0.6, [250, 700, 1900], rng)
    return lp(sig, 7000) * 0.05 / dist * 8.0


def _clunk(n, s, amp, freqs, rng):
    x = np.zeros(n)
    L = int(0.25 * FS)
    if s < 0 or s >= n:
        return x
    L = min(L, n - s)
    tt = np.arange(L) / FS
    y = np.zeros(L)
    for f in freqs:
        y += np.sin(2 * np.pi * f * tt + rng.random() * 6) * np.exp(-tt * f / 25.0) * rng.uniform(0.5, 1)
    y += bp(rng.standard_normal(L), 800, 7000) * np.exp(-tt / 0.004) * 0.6
    x[s:s + L] = amp * y
    return x


def exhaust_standin(res, dist=8.0):
    """Stand-in only: exhaust valve flow of each bank -> 1.6 m pipe -> silencer."""
    mex = res["mdot_exhaust_bank"]
    u = hp(mex / 0.45, 15.0)                       # hot gas density ~0.45 kg/m3
    out = np.zeros(len(u))
    for k in range(2):
        a = _tube(np.ascontiguousarray(u[:, k]), int(1.6 / 520 * FS), 0.7, 0.5, 0.99)
        out += lp(a, 1200, 2)
    return RHO / (4 * np.pi * dist) * np.gradient(out) * FS * 0.6


def valvetrain_ticks(res, dist=8.0):
    """Light mechanical ticks at each cylinder event (stand-in)."""
    n = len(res["rpm"])
    rng = np.random.default_rng(41)
    x = np.zeros(n)
    rpm = res["rpm"]
    for s in res["ev_sample"]:
        a = 0.02 + 0.00002 * rpm[s]
        if s + 400 < n:
            tt = np.arange(400) / FS
            x[s:s + 400] += a * np.sin(2 * np.pi * rng.uniform(2500, 4500) * tt) * np.exp(-tt / 0.0015)
    return x / dist * 8.0
