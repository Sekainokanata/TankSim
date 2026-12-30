"""MG 34 (coaxial in the mantlet, and in the hull ball mount), design doc 7.4.

Per round, at the cycle rate with a small period jitter:
  muzzle blast   Kinney-Graham with blast_energy and the rifle directivity
                 (render.py places it, as for the main gun)
  bullet shock   Whitham N-wave on the bullet trajectory (shock.py)
  change         a new belt (change): the 150 rounds of one are through
  mechanics      inside the vehicle, by modal synthesis: bolt hits the rear
                 buffer, case is ejected and hits the chute, the feed pawl
                 pulls the belt (link clicks), bolt runs forward and locks.
                 Radiators: receiver tube (thin steel shell) and the mount
                 (gun cradle for the coax, hull front plate around the ball
                 mount for the bow gun). Impact energies are capped as in
                 gunmech (vib_energy_frac).
"""
from __future__ import annotations

import math

import numpy as np

from . import modal
from .dsp import hertz_duration, hertz_pulse, svf_noise
from .params import FS, P

MOUNTS = {
    "coax": {"muzzle": "coax_muzzle", "receiver": "coax_receiver", "bore": [1.0, 0.0, 0.0]},
    "hull": {"muzzle": "hull_mg_muzzle", "receiver": "hull_mg_receiver", "bore": [1.0, 0.0, -0.02]},
}


def _m(k):
    return P("mg34", k)


def shot_times(n_rounds, t0=0.0, seed=0):
    rng = np.random.default_rng(seed)
    T = 60.0 / _m("rate")
    per = T * (1 + _m("rate_jitter") * rng.standard_normal(n_rounds))
    return t0 + np.concatenate([[0.0], np.cumsum(per[:-1])]), T


def banks(mount, seed=5):
    rng = np.random.default_rng(seed)
    R, h, L = _m("receiver_tube")
    f, M, r = modal.shell_modes(R, h, L, "steel", f_max=16000)
    # 2026-12-24, as gunmech._bodies: the shell also loses what it radiates, and what stands free in the turret
    # radiates into 4 pi (the cabin model takes Pa*m of a free point source)
    eta = 0.003 + modal.RHO_C * r ** 2 / (f * 2 * math.pi * R * L * h * modal.MAT["steel"][2])
    B = {"receiver": modal.Bank("mg_receiver", f, M, r, eta)}
    if mount == "coax":
        B["mount"] = modal.Bank.box("mg_cradle", (0.6, 0.15, 0.15), 0.008, 0.006, seed=seed)
    else:
        f, M, r = modal.thick_plate_modes(1.8, 0.6, 0.10, f_max=8000, n_max=25)
        B["mount"] = modal.Bank("mg_hullplate", f * rng.uniform(0.97, 1.03, len(f)), M,
                                r, 0.004)
    lf, lM, lr = modal.plate_modes(0.05, 0.02, 0.0008, 14000, 10, rng)
    B["link"] = modal.Bank("mg_link", lf, lM, lr, 0.02)
    cf, cM, cr = modal.plate_modes(0.30, 0.12, 0.0015, 12000, 25, rng)
    B["chute"] = modal.Bank("mg_chute", cf, cM, cr, 0.01)                # case chute / bag frame
    for bank in B.values():
        bank.rad = bank.rad / math.sqrt(2)
    return B


def belt_rattle(on, seed):
    return svf_noise(on * 0.4, 3500.0, 0.7, seed)


def _strike(B, F, n, bank, point, t0, J, tc, ke):
    """Impulse J [N s] on a bank within tc [s]; the vibration gets no more than its share of ke [J]."""
    bk = B[bank]
    x = bk.f * tc
    S = np.abs(np.cos(np.pi * x) / np.maximum(np.abs(1 - 4 * x * x), 1e-3))
    E_mod = float(np.sum(bk.M * (J * bk.point(point) * S) ** 2) / 2)
    E_max = P("gun", "vib_energy_frac") * ke
    if E_mod > E_max:
        J *= math.sqrt(E_max / E_mod)
    hertz_pulse(F[bank].setdefault(point, np.zeros(n)), t0, J, tc)


def change(seed=0, mount="coax"):
    """A new belt, from the last round of the old one: name -> Pa*m, change_time long (the bolt running home on
    the empty chamber is the lock of mechanics). What is struck, when and how hard: mg34.change_events."""
    n = int(_m("change_time") * FS)
    rng = np.random.default_rng(seed)
    B = banks(mount)
    a, b, h = _m("cover_plate")
    f, M, r = modal.plate_modes(a, b, h, 12000, 25, np.random.default_rng(6))
    B["cover"] = modal.Bank("mg_cover", f, M, r / math.sqrt(2), 0.006)
    F = {k: {} for k in B}
    for t, bank, m, v, R, e in _m("change_events"):
        v *= rng.uniform(0.85, 1.15)
        _strike(B, F, n, bank, "change", t + rng.uniform(-0.03, 0.03), m * v * e, hertz_duration(m, R, v), 0.5 * m * v ** 2)
    m = _m("case_mass") + _m("bullet_mass")
    for t0, t1, rate in _m("change_rattle"):
        for t in np.sort(rng.uniform(t0, t1, rng.poisson(rate * (t1 - t0)))):
            v = 0.15 * rng.exponential()
            _strike(B, F, n, "link" if rng.uniform() < 0.7 else "cover", "belt", t, m * v, hertz_duration(m, 0.004, max(v, 1e-3), "brass", "steel"),
                    0.5 * m * v ** 2)
    out = {f"mg_{k}": B[k].respond(v, n) for k, v in F.items() if v}
    out["mg_receiver"] = out["mg_receiver"] + out.pop("mg_cover")          # the cover lies on it
    return out


def mechanics(mount, times, dur, seed=5, lock=None):
    """lock: None = everything; True = only the bolt running home (it belongs to the next round);
    False = everything but that and the rattle of the belt."""
    n = int(dur * FS)
    rng = np.random.default_rng(seed)
    B = banks(mount)                                         # the same gun whatever the seed of the rounds
    F = {k: {} for k in B}
    T = 60.0 / _m("rate")

    def add(bank, point, t0, J, tc, ke):
        if lock is None or lock == (point == "lock"):
            _strike(B, F, n, bank, point, t0, J, tc, ke)

    mb, vb, vl = _m("bolt_mass"), _m("bolt_buffer_speed"), _m("bolt_lock_speed")
    mc = _m("case_mass")
    mbul, v0 = _m("bullet_mass"), _m("v0")
    for k, t in enumerate(times):
        j = lambda: rng.uniform(0.9, 1.1)
        # recoil impulse on the mount (bullet + gas), spread over ~1 ms
        I_rec = mbul * v0 + _m("charge_mass") * 1.6 * v0
        add("mount", "recoil", t, I_rec * 0.5 * j(), 1.0e-3, 0.5 * 12.0 * (I_rec / 12.0) ** 2)
        add("receiver", "breech", t, I_rec * 0.3 * j(), 0.3e-3, 0.5 * 2.0 * (I_rec / 2.0) ** 2)
        tb = t + _m("phase_buffer") * T * j()
        tcb = hertz_duration(mb, 0.01, vb)
        add("receiver", "buffer", tb, mb * vb * 1.3 * j(), tcb, 0.5 * mb * vb ** 2)
        add("mount", "buffer", tb, mb * vb * 0.8 * j(), tcb, 0.5 * mb * vb ** 2)
        te = t + _m("phase_eject") * T * j()
        add("receiver", "eject", te, mc * 8.0 * j(), 0.08e-3, 0.5 * mc * 64)
        tch = te + 0.006 + rng.uniform(0, 0.003)
        add("chute", f"c{k % 4}", tch, mc * 8.0 * 1.3 * j(), hertz_duration(mc, 0.005, 8.0, "brass", "steel"),
            0.5 * mc * 64)
        tf = t + _m("phase_feed") * T * j()
        for q in range(3):                                   # pawl + two link joints
            add("link", f"l{q}", tf + q * 0.0025 + rng.uniform(0, 0.001), 0.012 * j(), 0.05e-3, 0.004)
            add("receiver", "feed", tf + q * 0.0025, 0.01 * j(), 0.08e-3, 0.004)
        tl = t + _m("phase_lock") * T * j()
        tcl = hertz_duration(mb, 0.01, vl)
        add("receiver", "lock", tl, mb * vl * 1.2 * j(), tcl, 0.5 * mb * vl ** 2)
        add("mount", "lock", tl, mb * vl * 0.6 * j(), tcl, 0.5 * mb * vl ** 2)
    # belt swing / rattle while firing
    tt = np.arange(n) / FS
    on = ((tt > times[0]) & (tt < times[-1] + T)).astype(float)
    if lock is None:
        F["link"]["rattle"] = belt_rattle(on, seed + 1)
    src = {f"mg_{k}": B[k].respond(v, n) for k, v in F.items() if v}
    return src
