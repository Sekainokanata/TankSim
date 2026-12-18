"""Muzzle gas outflow (blow-down) after the projectile leaves: the barrel
empties as an under-expanded hot jet that the muzzle brake turns sideways and
back. The blast (blast.py) is the shock of the first release; this is the
turbulent jet noise of the outflow that follows for some tens of ms (the
"roar" after the crack). Added 2026-12-16 after the user's listening found
the blast alone sounds like a click.

Reservoir (bore + chamber, volume V) with the gas at the muzzle-exit state:
    U0 = E_rest (internal energy, the heat loss already removed), m = charge,
    T0 = U0 / (m cv), Pg0 = m R T0 / V
isentropic emptying through the bore area A:
    choked   mdot = A Pg sqrt(g/(R T)) (2/(g+1))^((g+1)/(2(g-1)))
    subsonic mdot = A Pg sqrt(2g/((g-1) R T) (pr^(2/g) - pr^((g+1)/g))), pr = p0/Pg
fully expanded jet speed U = sqrt(2g/(g-1) R T (1 - pr^((g-1)/g))),
jet power W = mdot U^2 / 2, acoustic power Wa = eta(U) W with
eta = eta_s * min(1, (U / (2 c0))^5) (hot supersonic jets ~0.5 %, Lighthill's
U^8 law below), peak frequency f_p = St U / D_j (D_j = fully expanded
diameter), a broad spectrum of four bands around f_p.
Output: Pa*m at 1 m (rms per sample) as a time signal, before directivity.
"""
from __future__ import annotations

import math

import numpy as np

from .dsp import svf_noise
from .params import C_AIR, FS, P, P0, RHO


def _j(k):
    return P("jet", k)


def blowdown(ammo="Pzgr39", dt=1e-5, t_max=0.4):
    from .blast import energy_budget
    eb = energy_budget(ammo)
    a = P("ammo", ammo)
    g, R = _j("gas_gamma"), _j("gas_R")
    cv = R / (g - 1)
    d = P("gun", "calibre")
    A = math.pi * d * d / 4
    V = _j("chamber_volume") + A * P("gun", "tube_length")
    m0 = a["charge_mass"]["value"]
    T0 = eb["E_rest"] / (m0 * cv)
    Pg0 = m0 * R * T0 / V
    crit = (2 / (g + 1)) ** ((g + 1) / (2 * (g - 1)))
    t, m = 0.0, m0
    rows = []
    while t < t_max:
        Pg = Pg0 * (m / m0) ** g
        T = T0 * (m / m0) ** (g - 1)
        pr = P0 / Pg
        if pr >= 0.999:
            break
        if pr < (2 / (g + 1)) ** (g / (g - 1)):
            mdot = A * Pg * math.sqrt(g / (R * T)) * crit
        else:
            mdot = A * Pg * math.sqrt(max(2 * g / ((g - 1) * R * T) * (pr ** (2 / g) - pr ** ((g + 1) / g)), 0))
        U = math.sqrt(max(2 * g / (g - 1) * R * T * (1 - pr ** ((g - 1) / g)), 0))
        Tj = T * pr ** ((g - 1) / g)
        rho_j = P0 / (R * Tj)
        Dj = math.sqrt(4 * mdot / (math.pi * rho_j * max(U, 1.0)))
        W = 0.5 * mdot * U * U
        eta = _j("efficiency") * min(1.0, (U / (2 * C_AIR)) ** 5)
        rows.append((t, Pg, T, mdot, U, Dj, W, eta * W, _j("strouhal") * U / max(Dj, 1e-3)))
        m -= mdot * dt
        t += dt
        if m <= 0:
            break
    arr = np.array(rows)
    keys = ["t", "Pg", "T", "mdot", "U", "Dj", "W", "Wa", "fp"]
    return {k: arr[:, i] for i, k in enumerate(keys)} | {"T0": T0, "Pg0": Pg0, "V": V}


def source_signal(ammo, n, t_exit, seed=0):
    """Pa*m at 1 m (omnidirectional mean) from t_exit [s], n samples."""
    bd = blowdown(ammo)
    t = np.arange(n) / FS - t_exit
    on = (t >= 0) & (t <= bd["t"][-1])
    Wa = np.where(on, np.interp(t, bd["t"], bd["Wa"]), 0.0)
    fp = np.interp(t, bd["t"], bd["fp"], left=bd["fp"][0], right=bd["fp"][-1])
    p_rms = np.sqrt(RHO * C_AIR * Wa / (4 * math.pi))
    out = np.zeros(n)
    mult = [0.35, 0.7, 1.4, 2.8]
    wts = np.array([0.5, 1.0, 0.8, 0.4])
    wts = np.sqrt(wts / wts.sum())
    for k, (mu, w) in enumerate(zip(mult, wts)):
        fc = np.clip(fp * mu, 30.0, 16000.0)
        # unit-envelope band noise, normalised to rms 1 over the active span
        # (svf_noise's analytic normalisation reads ~3-4 dB low at q=0.9),
        # then shaped by the blowdown envelope
        y = svf_noise(np.ones(n), fc, 0.9, seed + 31 + k)
        y /= max(np.sqrt(np.mean(y[on] ** 2)), 1e-12) if on.any() else 1.0
        out += y * p_rms * w
    return out, bd
