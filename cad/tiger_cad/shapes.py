"""Machine elements shared by the drivetrain parts, and the assembly container.

All rotating parts have their axis along local Z. `axis_x`, `axis_y` give the
frames that put local Z on the world X or Y axis; angles in the transverse
plane are then measured in (Y, Z) for X shafts and (Z, X) for Y shafts.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import cos, pi, radians, sin

import numpy as np
from build123d import (Align, Axis, Box, Circle, Compound, Cylinder, Plane, Polygon, Pos,
                       Rot, extrude, revolve)

from .drive_gears import Gear, toothed_disc
from .layout import frame

MIN = (Align.CENTER, Align.CENTER, Align.MIN)


def rev(*rz):
    """Solid of revolution about Z from a closed (r, z) polygon."""
    return revolve(Plane.XZ * Polygon(*rz, align=None), Axis.Z)


def tube(ro: float, ri: float, z0: float, z1: float):
    c = Pos(0, 0, z0) * Cylinder(ro, z1 - z0, align=MIN)
    if ri > 0:
        c -= Pos(0, 0, z0 - 1) * Cylinder(ri, z1 - z0 + 2, align=MIN)
    return c


def rod(r: float, z0: float, z1: float):
    return tube(r, 0, z0, z1)


def holes(r_pitch: float, n: int, d: float, z0: float, z1: float, phase: float = 0.0):
    """n drills on a pitch circle, as one tool body."""
    out = None
    for k in range(n):
        a = radians(phase) + 2 * pi * k / n
        c = Pos(r_pitch * cos(a), r_pitch * sin(a), z0) * Cylinder(d / 2, z1 - z0, align=MIN)
        out = c if out is None else out + c
    return out


def bolts(r_pitch: float, n: int, d: float, z: float, phase: float = 0.0, up: int = 1):
    """Hexagon heads sitting on the plane z, heads towards up * Z."""
    from build123d import RegularPolygon
    head = extrude(RegularPolygon(d * 0.95, 6), amount=0.65 * d * up)
    out = None
    for k in range(n):
        a = radians(phase) + 2 * pi * k / n
        c = Pos(r_pitch * cos(a), r_pitch * sin(a), z) * head
        out = c if out is None else out + c
    return out


def size(text: str) -> tuple[float, float, float]:
    """'50x110x27' -> bore, outside diameter, width."""
    d, D, b = (float(v) for v in str(text).split("x"))
    return d, D, b


def bearing(text: str):
    """Rolling bearing centred on z = 0: two rings and a row of rollers."""
    d, D, b = size(text)
    t = (D - d) / 2
    ri, ro = d / 2 + 0.28 * t, D / 2 - 0.28 * t
    rr = (ro - ri) / 2
    rm = (ro + ri) / 2
    n = int(2 * pi * rm / (2.5 * rr))
    parts = [tube(ri, d / 2, -b / 2, b / 2), tube(D / 2, ro, -b / 2, b / 2)]
    for k in range(n):
        a = 2 * pi * k / n
        parts.append(Pos(rm * cos(a), rm * sin(a), 0) * Cylinder(rr, 0.8 * b))
    return Compound(children=parts)


def bored_gear(g: Gear, bore: float, hub_r: float = 0.0, hub: tuple[float, float] | None = None,
               web: float = 0.0, rim: float = 0.0, lightening: int = 0):
    """Gear with a bore, an optional hub (z range) and a recessed web.

    web: thickness of the web between hub and rim (0 = solid disc),
    rim: thickness of the rim below the tooth roots."""
    s = toothed_disc(g)
    half = g.width / 2
    if web:
        r_in, r_out = max(hub_r, bore) + 3, g.r_root - rim
        for side in (-1, 1):
            z0, z1 = (web / 2, half + 1) if side > 0 else (-half - 1, -web / 2)
            s = s - tube(r_out, r_in, z0, z1)
        if lightening:
            d = 0.55 * (r_out - r_in)
            s = s - holes((r_out + r_in) / 2, lightening, d, -half, half, phase=20)
    if hub:
        s = s + tube(hub_r, 0, *hub)
    z0 = min(-half, hub[0] if hub else 0) - 1
    z1 = max(half, hub[1] if hub else 0) + 1
    return s - rod(bore, z0, z1)


def splined_rod(teeth: int, r_out: float, depth: float, z0: float, z1: float):
    """Straight sided external spline."""
    s = rod(r_out - depth, z0, z1)
    w = pi * (r_out - depth / 2) / teeth
    for k in range(teeth):
        s += Rot(0, 0, 360 * k / teeth) * Pos(r_out - depth - 1, 0, z0) * Box(
            depth + 1, w, z1 - z0, align=(Align.MIN, Align.CENTER, Align.MIN))
    return s & rod(r_out, z0, z1)


def claw_ring(ro: float, ri: float, width: float, claws: int, height: float,
              faces: tuple[int, ...] = (-1, 1), phase: float = 0.0):
    """Dog clutch ring centred on z = 0; claws stand `height` proud of the body
    of the given width on the chosen faces."""
    s = tube(ro, ri, -width / 2, width / 2)
    half = 180.0 / claws / 2 - 0.6     # half the claw angle, with side clearance
    for f in faces:
        z0 = width / 2 if f > 0 else -width / 2 - height
        ring = tube(ro, ri, z0, z0 + height)
        cut = None
        for k in range(claws):
            a = radians(phase + (k + 0.5) * 360 / claws)
            h = radians(180.0 / claws - half)
            far = 1.5 * ro
            wedge = Polygon((0, 0), (far * cos(a - h), far * sin(a - h)),
                            (far * cos(a + h), far * sin(a + h)), align=None)
            w = Pos(0, 0, z0 - (0 if f > 0 else 1)) * extrude(wedge, amount=height + 1)
            cut = w if cut is None else cut + w
        s += ring - cut
    return s


# --------------------------------------------------------------------------
# assembly
# --------------------------------------------------------------------------
def axis_x(x: float, y: float, z: float, angle: float = 0.0) -> np.ndarray:
    """Local Z -> +X; local X at `angle` (rad) in the (Y, Z) plane."""
    c, s = cos(angle), sin(angle)
    return frame((x, y, z), (0, c, s), (0, -s, c), (1, 0, 0))


def axis_y(x: float, y: float, z: float, angle: float = 0.0, flip: bool = False) -> np.ndarray:
    """Local Z -> +Y (flip: -Y); local X at `angle` in the (Z, X) plane."""
    c, s = cos(angle), sin(angle)
    xd = np.array((s, 0.0, c))
    zd = np.array((0.0, -1.0 if flip else 1.0, 0.0))
    return frame((x, y, z), xd, np.cross(zd, xd), zd)


@dataclass
class Item:
    name: str
    part: str
    matrix: np.ndarray
    body: str          # rotating body the instance belongs to, or "case"


@dataclass
class Assembly:
    parts: dict = field(default_factory=dict)      # part -> (shape, material)
    items: list[Item] = field(default_factory=list)
    axes: dict = field(default_factory=dict)       # body -> (origin, direction)
    see_through: set = field(default_factory=set)  # housings, left out of the views

    def part(self, name: str, shape, material: str = "steel", housing: bool = False) -> str:
        assert name not in self.parts, name
        self.parts[name] = (shape, material)
        if housing:
            self.see_through.add(name)
        return name

    def put(self, name: str, part: str, matrix: np.ndarray, body: str = "case") -> None:
        assert part in self.parts, part
        assert np.linalg.det(matrix[:3, :3]) > 0.999, name
        self.items.append(Item(name, part, matrix, body))

    def axis(self, body: str, origin, direction) -> None:
        self.axes[body] = (tuple(map(float, origin)), tuple(map(float, direction)))

    def merge(self, other: "Assembly", m: np.ndarray, prefix: str = "") -> None:
        """Add another assembly, moved by m; bodies and names get the prefix."""
        self.parts.update(other.parts)
        self.see_through |= other.see_through
        for i in other.items:
            body = i.body if i.body == "case" else prefix + i.body
            self.items.append(Item(prefix + i.name, i.part, m @ i.matrix, body))
        for b, (o, d) in other.axes.items():
            self.axes[prefix + b] = (tuple((m @ np.array([*o, 1.0]))[:3]),
                                     tuple(m[:3, :3] @ np.array(d)))
