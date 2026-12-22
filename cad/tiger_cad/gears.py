"""Gear shapes shared by the turret drives: involute spur and internal gears,
worms, helical worm wheels and straight bevel gears.

Units are millimetres. Every gear has its axis on Z and a tooth centred on
+X (angle 0) unless noted, so that the meshing phase can be computed.
"""
from __future__ import annotations

from math import acos, atan2, ceil, cos, degrees, hypot, pi, radians, sin, tan

import numpy as np
from build123d import Face, Solid, Vector, Wire, extrude

ALPHA = radians(20)  # pressure angle


def _inv(a: float) -> float:
    return tan(a) - a


def polygon(points) -> Wire:
    return Wire.make_polygon([Vector(*p) if len(p) == 3 else Vector(p[0], p[1], 0)
                              for p in points], close=True)


def gear_points(z: int, m: float, x: float, r_tip: float, r_root: float,
                thinning: float = 0.0, flank: int = 5, skew: bool = False) -> list:
    """Outline of a spur gear, counter-clockwise, tooth 0 centred on +X.

    thinning: tooth thickness taken off at the pitch circle (backlash)."""
    r, rb = m * z / 2, m * z / 2 * cos(ALPHA)
    half = (pi * m / 2 + 2 * x * m * tan(ALPHA) - thinning) / (2 * r)

    def angle(rad: float) -> float:  # half tooth angle at a radius
        a = acos(rb / rad) if rad > rb else 0.0
        return half + _inv(ALPHA) - _inv(a)

    r0 = max(r_root, rb)
    rads = [r0 + (r_tip - r0) * i / (flank - 1) for i in range(flank)]
    if r_root < r0 - 1e-6:
        rads = [r_root] + rads
    pts = []
    for k in range(z):
        c = 2 * pi * k / z
        for rad in rads:
            pts.append((rad * cos(c - angle(rad)), rad * sin(c - angle(rad))))
        for rad in reversed(rads):
            pts.append((rad * cos(c + angle(rad)), rad * sin(c + angle(rad))))
    return pts


def spur(z, m, x, width, r_tip=None, r_root=None, thinning=0.1):
    """External spur gear standing on Z = 0..width."""
    r = m * z / 2
    r_tip = r_tip or r + m * (1 + x)
    r_root = r_root or r - m * (1.25 - x)
    return extrude(Face(polygon(gear_points(z, m, x, r_tip, r_root, thinning))), width,
                   dir=(0, 0, 1))


def internal_teeth(z, m, x, width, r_outside, thinning=0.1):
    """Ring with internal teeth, tooth SPACE centred on +X, Z = 0..width."""
    r = m * z / 2
    outline = gear_points(z, m, x, r + m * (1.25 + x), r - m * (1 - x), -thinning)
    face = Face(Wire.make_circle(r_outside), [polygon(outline)])
    return extrude(face, width, dir=(0, 0, 1))


def worm(starts: int, m: float, d: float, length: float, thinning=0.15, steps=6):
    """Right-hand worm, centred on Z = 0. The section is twisted along Z.

    A thread crest points to +X at Z = 0 (the outline is drawn there)."""
    lead = pi * m * starts
    r = d / 2
    radii = [r - 1.25 * m + 2.25 * m * i / (steps - 1) for i in range(steps)]
    pts = []
    for k in range(starts):
        c = 2 * pi * k / starts
        hw = [(pi * m / 4 - (q - r) * tan(ALPHA) - thinning / 2) * 2 * pi / lead for q in radii]
        pts += [(q * cos(c - h), q * sin(c - h)) for q, h in zip(radii, hw)]
        n = 5 if starts == 1 else 3  # crest
        pts += [(radii[-1] * cos(c + a), radii[-1] * sin(c + a))
                for a in np.linspace(-hw[-1], hw[-1], n)[1:-1]]
        pts += [(q * cos(c + h), q * sin(c + h)) for q, h in zip(radii[::-1], hw[::-1])]
        gap0, gap1 = c + hw[0], c + 2 * pi / starts - hw[0]
        pts += [(radii[0] * cos(a), radii[0] * sin(a)) for a in np.linspace(gap0, gap1, n)[1:-1]]
    face = Face(polygon(pts))
    return Solid.extrude_linear_with_rotation(
        face, Vector(0, 0, -length / 2), Vector(0, 0, length), 360 * length / lead)


def worm_wheel(z: int, m: float, starts: int, d_worm: float, width: float, thinning=0.15):
    """Helical wheel for `worm`, centred on Z = 0, tooth centred on +X at Z = 0.

    The real wheels are throated; a plain helical wheel gives the same ratio
    and touches the worm in one point."""
    r = m * z / 2
    lead_angle = atan2(starts * m, d_worm)
    twist = degrees(width * tan(lead_angle) / r)
    face = Face(polygon(gear_points(z, m, 0.0, r + m, r - 1.25 * m, thinning, flank=4)))
    # the outline keeps its angle at Z = 0, where it was drawn
    return Solid.extrude_linear_with_rotation(
        face, Vector(0, 0, -width / 2), Vector(0, 0, width), twist)


def bevel(z: int, z_mate: int, m: float, face: float, thinning=0.15):
    """Straight bevel gear (shafts at 90 deg). Apex at the origin, teeth
    towards +Z, tooth 0 centred on +X. Flanks are straight (crown rack)."""
    delta = atan2(z, z_mate)
    re = m / 2 * hypot(z, z_mate)
    heights = [-1.2 * m, 0.0, m]
    pts = []
    for k in range(z):
        c = 2 * pi * k / z
        rows = []
        for y in heights:
            dl = delta + y / re
            half = (pi * m / 4 - y * tan(ALPHA) - thinning / 2) / (re * sin(dl))
            rows.append((re * cos(delta) * tan(dl), half))
        pts += [(r * cos(c - h), r * sin(c - h)) for r, h in rows]
        pts += [(r * cos(c + h), r * sin(c + h)) for r, h in rows[::-1]]
    h = re * cos(delta)
    k = 1 - face / re
    big = polygon([(x, y, h) for x, y in pts])
    small = polygon([(x * k, y * k, h * k) for x, y in pts])
    return Solid.make_loft([small, big], ruled=True)


def bevel_height(z: int, z_mate: int, m: float) -> float:
    """Distance from the apex to the back face of `bevel`."""
    return m * z_mate / 2


def arc_steps(a0: float, a1: float, step: float = 2.0) -> np.ndarray:
    return np.linspace(a0, a1, max(2, ceil(abs(a1 - a0) / step) + 1))
