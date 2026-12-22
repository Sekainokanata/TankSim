"""Shaft positions of the HL 230 auxiliaries, from the teeth of their gears.

Only numbers, no shapes: engine_body.py (openings of the block) and
engine_aux.py (the parts) both read them. All positions are (y, z) in the
engine frame.
"""
from __future__ import annotations

from math import hypot, sqrt

import numpy as np

from .params import load

A = load("engine_aux")
_GE = load("engine_body")["gears"]
FD, MG, OP, GN, ST, FP = (A[k] for k in ("fan_drive", "magneto", "oil_pump", "generator", "starter", "fuel_pump"))
M = _GE.module_crank                              # every spur gear of the auxiliaries

IDLER = np.array([0.0, M * (_GE.crank_teeth + _GE.idler_teeth) / 2])     # large idler


def radius(teeth: float, module: float = M) -> float:
    return module * teeth / 2


def _between(p, rp, q, rq) -> np.ndarray:
    """The two centres at distance rp from p and rq from q."""
    p, q = np.asarray(p, float), np.asarray(q, float)
    d = q - p
    L = hypot(*d)
    a = (rp ** 2 - rq ** 2 + L ** 2) / (2 * L)
    h = sqrt(rp ** 2 - a ** 2)
    n = np.array([-d[1], d[0]]) / L
    return np.array([p + a * d / L + k * h * n for k in (-1, 1)])


# fan drive shaft: straight above the large idler
FAN = IDLER + (0, radius(_GE.idler_teeth + FD.input_teeth))

# water pump shaft below it, in the tunnel of the intake casting
PUMP = FAN - (0, radius(FD.pump_drive_teeth + FD.pump_shaft_teeth))

# the magneto idler lies on the centre line and drives both magnetos
MAG_IDLER = FAN + (0, radius(FD.magneto_drive_teeth + FD.magneto_idler_teeth))
_dz = sqrt(radius(FD.magneto_idler_teeth + FD.magneto_teeth) ** 2 - (MG.spacing / 2) ** 2)
MAGNETOS = [MAG_IDLER + (k * MG.spacing / 2, _dz) for k in (1, -1)]

# oil pump shaft, driven by the crank gear through an idler above the line of centres
OIL = np.array([OP.shaft_y, OP.shaft_z])
OIL_IDLER = max(_between((0, 0), radius(_GE.crank_teeth + OP.idler_teeth),
                         OIL, radius(OP.idler_teeth + OP.gear_teeth)), key=lambda p: p[1])

# generator, driven by the large idler through an idler on the outer side
GEN = np.array([GN.y, GN.z])
GEN_IDLER = min(_between(IDLER, radius(_GE.idler_teeth + GN.idler_teeth),
                         GEN, radius(GN.idler_teeth + GN.teeth)), key=lambda p: p[1])

# starter pinions, in mesh with the ring gear when pushed forward
_c = radius(ST.ring_teeth + ST.pinion_teeth, ST.ring_module)
PINION = {"inertia": np.array([sqrt(_c ** 2 - ST.upper_z ** 2), ST.upper_z]),
          "electric": np.array([sqrt(_c ** 2 - ST.lower_z ** 2), ST.lower_z])}

FUEL_FLANGE_Y = OP.shaft_y - FP.cam_base_radius - FP.tappet + 0.75        # preload 0.5 to 1 mm (book p.126)


def speeds() -> dict[str, float]:
    """Speed of each shaft over the crank speed (absolute values)."""
    fan = _GE.crank_teeth / FD.input_teeth
    return {
        "fan drive shaft": fan,
        "fan flange, low speed": fan * FD.bevel_ratio,
        "fan flange, high speed": fan * FD.bevel_ratio * 1.5,
        "magneto": fan * FD.magneto_drive_teeth / FD.magneto_teeth,
        "water pump": fan * FD.pump_drive_teeth / FD.pump_shaft_teeth,
        "oil pump": _GE.crank_teeth / OP.gear_teeth,
        "generator": _GE.crank_teeth / GN.teeth,
        "ring gear / starter pinion": ST.ring_teeth / ST.pinion_teeth,
    }
