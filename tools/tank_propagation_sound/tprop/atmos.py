"""Air: sound speed and atmospheric absorption (ISO 9613-1:1993, eq. 3-5).

All functions are vectorised over frequency.  alpha() returns the pure-tone
attenuation coefficient in dB per metre.
"""
from __future__ import annotations

import numpy as np

T0 = 293.15        # reference temperature [K]
T01 = 273.16       # triple point of water [K]
PR = 101.325       # reference pressure [kPa]


def sound_speed(temp_c: float) -> float:
    """Dry air, c = 331.3 sqrt(1 + T/273.15) m/s."""
    return 331.3 * np.sqrt(1.0 + temp_c / 273.15)


def alpha(f, temp_c=15.0, rh=70.0, p_kpa=101.325):
    """ISO 9613-1 absorption coefficient [dB/m] at frequency f [Hz]."""
    f = np.asarray(f, float)
    T = temp_c + 273.15
    pa = p_kpa
    # molar concentration of water vapour h [%] (Annex B)
    C = -6.8346 * (T01 / T) ** 1.261 + 4.6151
    psat_pr = 10.0 ** C
    h = rh * psat_pr * (PR / pa)
    frO = (pa / PR) * (24.0 + 4.04e4 * h * (0.02 + h) / (0.391 + h))
    frN = (pa / PR) * (T / T0) ** -0.5 * (9.0 + 280.0 * h * np.exp(-4.170 * ((T / T0) ** (-1 / 3) - 1.0)))
    f2 = f * f
    a = 8.686 * f2 * (1.84e-11 * (PR / pa) * (T / T0) ** 0.5
                      + (T / T0) ** -2.5 * (0.01275 * np.exp(-2239.1 / T) / (frO + f2 / frO)
                                            + 0.1068 * np.exp(-3352.0 / T) / (frN + f2 / frN)))
    return a


def absorption_gain(f, r, temp_c=15.0, rh=70.0, p_kpa=101.325):
    """Linear amplitude gain over a path of length r [m] (zero phase)."""
    return 10.0 ** (-alpha(f, temp_c, rh, p_kpa) * np.asarray(r, float)[..., None] / 20.0)
