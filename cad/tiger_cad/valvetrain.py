"""Valve train kinematics of the Maybach HL 230 (pure numpy, no CAD).

Everything here lives in the bank frame of params/engine_body.yaml:
x = engine X, t = outwards from the V, h = up along the bore from the deck.
The mechanism is planar (t, h).

Chain: crank angle -> valve lift law -> rocker angle -> roller centre ->
cam profile (envelope of the roller in the camshaft frame).

Sense of rotation: the crank turns the negative way about +X (engine.py
ROTATION). HL 230 has two idlers between crank and camshaft (large idler and
camshaft idler), so the camshaft turns the opposite way, at half speed.
In the left bank (cylinders 1-6) that is counter-clockwise in (t, h), in the
right bank clockwise, hence the different left and right camshafts.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from math import atan2, cos, degrees, pi, radians, sin

import numpy as np

from . import engine as en
from .params import load

B = load("engine_body")
VA, CS, RK = B["valve"], B["camshaft"], B["rocker"]

CAM_SPEED = -0.5 * en.ROTATION  # camshaft angle about +X per crank angle


def unit(deg: float) -> np.ndarray:
    """Unit vector in (t, h), angle measured from the bore axis outwards."""
    a = radians(deg)
    return np.array([sin(a), cos(a)])


def rot2(a: float) -> np.ndarray:
    return np.array([[cos(a), -sin(a)], [sin(a), cos(a)]])


@dataclass(frozen=True)
class ValveGeo:
    kind: str
    axis: tuple        # unit vector from the head towards the stem tip
    tip: tuple         # stem tip, valve closed
    face: tuple        # centre of the valve face (bottom), valve closed
    head: float
    stem: float
    length: float
    x_rocker: float    # x of roller and rocker hub, from the cylinder centre
    roller: tuple      # roller centre, valve closed (roller on the base circle)
    sense: int         # rotation of the rocker in (t, h) that opens the valve


@lru_cache
def geo(kind: str) -> ValveGeo:
    g = lambda k: getattr(VA, f"{kind}_{k}")
    u = unit(g("axis"))
    tip = np.array([g("tip_t"), g("tip_h")])
    pivot = np.array([RK.shaft_t, RK.shaft_h])
    cam = np.array([CS.t, CS.h])
    dist = CS.base_radius + RK.roller_diameter / 2
    if kind == "exhaust":
        # measured centre, moved radially onto the base circle
        c = np.array([RK.exhaust_roller_t, RK.exhaust_roller_h])
        roller = cam + dist * (c - cam) / np.linalg.norm(c - cam)
        sense, x = -1, RK.x_offset
    else:
        # arm length from the photo ratio; angle from the distance to the cam
        arm = RK.intake_roller_arm
        d = pivot - cam
        D = float(np.linalg.norm(d))
        a = (dist ** 2 - arm ** 2 + D ** 2) / (2 * D)
        q = (dist ** 2 - a ** 2) ** 0.5
        n = np.array([d[1], -d[0]]) / D          # to the outer side of the bank
        roller = cam + a * d / D + q * n
        sense, x = +1, -RK.x_offset
    return ValveGeo(kind, tuple(u), tuple(tip), tuple(tip - g("length") * u),
                    g("head"), g("stem"), g("length"), x, tuple(roller), sense)


def events(kind: str) -> tuple[float, float]:
    """(opening, closing) in degrees after the firing TDC."""
    if kind == "exhaust":
        return 180.0 - VA.exhaust_open, 360.0 + VA.exhaust_close
    return 360.0 - VA.intake_open, 540.0 + VA.intake_close


def lift(kind: str, phi: float) -> float:
    """Valve lift (mm), phi = crank angle after the firing TDC."""
    o, c = events(kind)
    p = phi % 720.0
    if not o < p < c:
        return 0.0
    return VA.max_lift * sin(pi * (p - o) / (c - o)) ** 2


def arm_lift(kind: str, phi: float) -> float:
    """Travel of the rocker pad along the valve axis: the clearance is taken up
    on a ramp before the valve opens and given back after it closes."""
    o, c = events(kind)
    p, r, s = phi % 720.0, CS.ramp_angle, VA.clearance
    if o <= p <= c:
        return s + lift(kind, p)
    d = o - p if p < o else p - c
    return s * 0.5 * (1 + cos(pi * d / r)) if d < r else 0.0


def _pad_centre(g: ValveGeo) -> np.ndarray:
    """Centre of the pad radius, rocker at rest (clearance at the stem tip)."""
    return np.array(g.tip) + (VA.clearance + RK.pad_radius) * np.array(g.axis)


@lru_cache(maxsize=200000)
def rocker_angle(kind: str, travel: float) -> float:
    """Rocker rotation (rad, + = counter-clockwise in (t, h)) for a pad travel."""
    if travel == 0.0:
        return 0.0
    g = geo(kind)
    pivot, u = np.array([RK.shaft_t, RK.shaft_h]), np.array(g.axis)
    v = _pad_centre(g) - pivot
    a = 0.0
    for _ in range(30):
        w = rot2(a) @ v
        f = -(w - v) @ u - travel
        df = -(np.array([-w[1], w[0]]) @ u)
        step = f / df
        a -= step
        if abs(step) < 1e-12:
            break
    return a


def roller_centre(kind: str, travel: float) -> np.ndarray:
    pivot = np.array([RK.shaft_t, RK.shaft_h])
    return pivot + rot2(rocker_angle(kind, travel)) @ (np.array(geo(kind).roller) - pivot)


# ------------------------------------------------------------ engine frame --

def bank_vectors(side: str) -> tuple[np.ndarray, np.ndarray]:
    """(t, h) unit vectors of a bank in the engine frame."""
    h = en.bank_axis(side)
    s = 1.0 if side == "left" else -1.0
    c, d = cos(radians(en.EN.bank_angle / 2)), sin(radians(en.EN.bank_angle / 2))
    return np.array([0.0, s * c, -d]), h


def to_engine(side: str, x: float, p) -> np.ndarray:
    t, h = bank_vectors(side)
    v = p[0] * t + (B["bank"].deck_height + p[1]) * h
    v[0] = x
    return v


@lru_cache
def firing() -> dict:
    return en.firing_check()["firing_deg"]


def phase(cyl: int, theta: float) -> float:
    """Crank angle after the firing TDC of this cylinder."""
    return (theta - firing()[cyl]) % 720.0


@lru_cache(maxsize=64)
def cam_profile(kind: str, cyl: int, n: int = 360) -> np.ndarray:
    """Closed lobe outline (n, 2) in the engine (y, z) axes about the camshaft
    axis, camshaft at crank angle 0. Envelope of the roller."""
    side = "left" if cyl <= 6 else "right"
    r = RK.roller_diameter / 2
    axis = to_engine(side, 0.0, (CS.t, CS.h))
    th = np.arange(n) * 720.0 / n

    def centre(theta):
        c = to_engine(side, 0.0, roller_centre(kind, arm_lift(kind, phase(cyl, theta)))) - axis
        return rot2(-radians(CAM_SPEED * theta)) @ c[1:]

    path = np.array([centre(a) for a in th])
    e = 0.05
    tan = np.array([centre(a + e) - centre(a - e) for a in th])
    tan /= np.linalg.norm(tan, axis=1, keepdims=True)
    nrm = np.stack([tan[:, 1], -tan[:, 0]], axis=1)
    flip = np.sign((nrm * path).sum(1))
    return path - r * nrm * flip[:, None]


def profile_error(kind: str, cyl: int) -> float:
    """Largest gap or overlap (mm) between the roller and the finished lobe,
    over 720 deg: 0 when the profile has no undercut."""
    prof = cam_profile(kind, cyl)
    fine = np.concatenate([prof + (np.roll(prof, -1, 0) - prof) * k / 8 for k in range(8)])
    side = "left" if cyl <= 6 else "right"
    axis = to_engine(side, 0.0, (CS.t, CS.h))
    worst = 0.0
    for a in np.arange(0, 720, 2.0):
        c = to_engine(side, 0.0, roller_centre(kind, arm_lift(kind, phase(cyl, a)))) - axis
        q = rot2(-radians(CAM_SPEED * a)) @ c[1:]
        worst = max(worst, abs(np.linalg.norm(fine - q, axis=1).min() - RK.roller_diameter / 2))
    return worst


def pressure_angle(kind: str) -> float:
    """Angle (deg) between the push of the cam and the roller path, at rest."""
    g = geo(kind)
    a = np.array(g.roller) - np.array([CS.t, CS.h])
    b = np.array(g.roller) - np.array([RK.shaft_t, RK.shaft_h])
    m = g.sense * np.array([-b[1], b[0]])
    return degrees(abs(atan2(a[0] * m[1] - a[1] * m[0], a @ m)))
