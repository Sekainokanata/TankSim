"""Toothed parts: involute spur, helical and internal gears, bevel gears.

Every gear has its axis along local Z, its mid-plane (bevel gears: the pitch
apex) at z = 0 and the centre of one tooth (internal gears: of one tooth
space) on the local +X axis at that plane. `mesh_phase` gives the angle by
which the mating gear has to be turned, so that the teeth mesh in the assembly.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from math import acos, atan, atan2, cos, degrees, hypot, pi, radians, sin, sqrt, tan

from build123d import (Circle, Edge, Face, Plane, Pos, Solid, Vector, Wire,
                       extrude)

BACKLASH = 0.03   # tooth thinning per gear, in modules (estimated)
CLEARANCE = 0.25  # bottom clearance, in modules (DIN 867)


def inv(a: float) -> float:
    return tan(a) - a


@dataclass(frozen=True)
class Gear:
    """Transverse data of a gear; `m` is the transverse module."""
    z: int
    m: float
    width: float
    beta: float = 0.0          # helix angle, deg; > 0 = right hand
    alpha_n: float = 20.0      # normal pressure angle, deg
    m_n: float | None = None   # normal module (tooth height)
    internal: bool = False

    @property
    def r(self) -> float:
        return self.z * self.m / 2

    @property
    def alpha_t(self) -> float:
        return atan(tan(radians(self.alpha_n)) / cos(radians(self.beta)))

    @property
    def height_module(self) -> float:
        return self.m_n or self.m

    @property
    def r_tip(self) -> float:
        return self.r + (-1 if self.internal else 1) * self.height_module

    @property
    def r_root(self) -> float:
        return self.r + (1 if self.internal else -1) * (1 + CLEARANCE) * self.height_module

    def half_angle(self, r: float) -> float:
        """Half the angular width of a tooth (internal: of a space) at radius r."""
        rb = self.r * cos(self.alpha_t)
        base = pi / (2 * self.z)
        thin = BACKLASH * self.m / self.r
        base += thin if self.internal else -thin
        a = acos(min(1.0, rb / max(r, rb)))
        return base + inv(self.alpha_t) - inv(a)


def outline(g: Gear, r_low: float | None = None, r_high: float | None = None,
            phase: float = 0.0, z: float = 0.0, points: int = 5, thin: float = 0.0,
            twist: Callable[[float], float] = lambda r: 0.0) -> Wire:
    """Closed outline: one tooth (or space) per 360/z deg between two radii.
    thin: extra angle taken off each flank, rad; twist: angle added at radius r."""
    lo = r_low if r_low is not None else min(g.r_tip, g.r_root)
    hi = r_high if r_high is not None else max(g.r_tip, g.r_root)
    rb = g.r * cos(g.alpha_t)
    start = max(lo, rb)
    radii = [start + (hi - start) * (i / (points - 1)) ** 1.3 for i in range(points)]
    flank = [(r, max(g.half_angle(r) - thin, 0.0006)) for r in radii]
    radial = lo < rb - 1e-6   # radial flank below the base circle

    def pt(r, a):
        a += twist(r)
        return Vector(r * cos(a), r * sin(a), z)

    edges, first, last = [], None, None
    for k in range(g.z):
        c = phase + 2 * pi * k / g.z
        up = [pt(r, c - h) for r, h in flank]
        down = [pt(r, c + h) for r, h in reversed(flank)]
        if radial:
            foot_a, foot_b = pt(lo, c - flank[0][1]), pt(lo, c + flank[0][1])
        else:
            foot_a, foot_b = up[0], down[-1]
        if last is not None:
            edges.append(Edge.make_line(last, foot_a))
        else:
            first = foot_a
        if radial:
            edges.append(Edge.make_line(foot_a, up[0]))
        edges.append(Edge.make_spline(up))
        edges.append(Edge.make_line(up[-1], down[0]))
        edges.append(Edge.make_spline(down))
        if radial:
            edges.append(Edge.make_line(down[-1], foot_b))
        last = foot_b
    edges.append(Edge.make_line(last, first))
    return Wire(edges)


def toothed_disc(g: Gear) -> Solid:
    """Solid gear body without a bore."""
    w = g.width
    if not g.beta:
        return Solid.extrude(Face(outline(g, z=-w / 2)), Vector(0, 0, w))
    twist = degrees(tan(radians(g.beta)) * w / g.r)
    sections = 5
    wires = []
    for i in range(sections):
        s = i / (sections - 1) - 0.5
        wires.append(outline(g, phase=radians(twist) * s, z=w * s, points=4))
    return Solid.make_loft(wires, ruled=True)


def ring_gear(g: Gear, outer_diameter: float):
    """Internal gear ring."""
    assert g.internal
    ring = Face(Wire.make_circle(outer_diameter / 2, Plane.XY.offset(-g.width / 2)),
                [outline(g, z=-g.width / 2)])
    return Solid.extrude(ring, Vector(0, 0, g.width))


@dataclass(frozen=True)
class Bevel:
    """Bevel gear for 90 deg shafts; the pitch apex is the local origin and
    the gear lies on the +Z side of it."""
    z: int
    z_mate: int
    m: float                # outer transverse module
    width: float            # face width along the cone
    height_module: float    # module that sets the tooth height
    spiral: float = 0.0     # mean spiral angle, deg; > 0 = right hand
    relief: float = 0.0     # extra thinning of each flank, in modules

    @property
    def cone_angle(self) -> float:
        return atan2(self.z, self.z_mate)

    @property
    def r(self) -> float:
        return self.z * self.m / 2

    @property
    def cone_distance(self) -> float:
        return self.r / sin(self.cone_angle)

    @property
    def heel_z(self) -> float:
        return self.cone_distance * cos(self.cone_angle)


def bevel_gear(b: Bevel) -> Solid:
    """Teeth between toe and heel as a ruled loft of scaled sections."""
    d, ro, h = b.cone_angle, b.cone_distance, b.heel_z
    tip = h * tan(d + atan(b.height_module / ro))
    root = h * tan(d - atan((1 + CLEARANCE) * b.height_module / ro))
    n = 6 if b.spiral else 2
    g = Gear(b.z, b.m, 1.0)
    wires = []
    for i in range(n):
        k = 1 - b.width / ro * (1 - i / (n - 1))      # scale towards the apex
        # the spiral follows the true distance from the apex: in a plane across
        # the axis the tip of a tooth lies further out on the cone than its root
        rm = ro - b.width / 2
        rate = tan(radians(b.spiral)) / (rm * sin(d))
        w = outline(g, r_low=root, r_high=tip, points=4, thin=b.relief * b.m / b.r,
                    twist=lambda r, k=k: rate * (k * hypot(h, r) - rm))
        wires.append(w.scale(k).moved(Pos(0, 0, h * k)))
    return Solid.make_loft(wires, ruled=True)


def mesh_phase(theta: float, phase_a: float, a: Gear | Bevel, b: Gear | Bevel) -> float:
    """Angle (rad) of gear b that meshes with gear a.

    theta is the direction from the centre of a to the centre of b, phase_a
    the angle of a tooth of gear a, both in the common transverse plane."""
    pitch = 2 * pi / a.z
    da = (phase_a - theta + pitch / 2) % pitch - pitch / 2   # tooth of a off the line
    if getattr(b, "internal", False):
        # b surrounds a: contact on the far side from the centre of b
        ca = theta + pi
        da = (phase_a - ca + pitch / 2) % pitch - pitch / 2
        return ca + da * a.z / b.z
    return theta + pi - da * a.z / b.z + pi / b.z


def planet_position_ok(z_sun: int, z_ring: int, n: int) -> bool:
    return (z_sun + z_ring) % n == 0


def centre_distance(a: Gear, b: Gear) -> float:
    return abs(b.r - a.r) if b.internal else a.r + b.r


def third_axis(p, q, rp: float, rq: float, side: int) -> tuple[float, float]:
    """Point at distance rp from p and rq from q; side = +1/-1 picks the
    solution left/right of the direction p -> q."""
    dx, dy = q[0] - p[0], q[1] - p[1]
    d = hypot(dx, dy)
    a = (rp ** 2 - rq ** 2 + d ** 2) / (2 * d)
    h = sqrt(rp ** 2 - a ** 2)
    return (p[0] + (a * dx - side * h * dy) / d, p[1] + (a * dy + side * h * dx) / d)
