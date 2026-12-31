"""Turret of Tiger 131: armour, turret ring, traverse gear with the hydraulic
drive, gun, mantlet and elevation gear.

Units are millimetres. Frames:
  * turret frame: u = forward (X), v = left (Y), w = up (Z). Origin on the
    traverse axis at the bottom edge of the turret wall. Parts are modelled in
    this frame unless a local frame is named in their docstring.
  * trunnion frame: the same axes, origin where the trunnion axis meets the
    gun axis. Everything that elevates is modelled here, gun level.
  * vehicle frame: X forward, Y left, Z up, see params/turret.yaml placement.

Drive (D 656/22 Bild 36): engine > floor coupling > bevel 1 > vane pump and
vane motor > bevel 2 > jointed shaft > bevel 3 > lower worm. The hand wheels of
gunner and commander turn the upper worm. Both worm wheels carry a bevel gear
of a differential whose two planets sit on the pinion shaft, so the pinion
turns at the mean of the two wheels: traverse by hand and by oil can overlap.

`assembly(state)` returns every instance with its transform for any traverse,
elevation, recoil and hand-wheel angle; `JOINTS` lists the ratios.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from math import acos, atan2, cos, degrees, hypot, pi, radians, sin, sqrt, tan

import numpy as np
from build123d import (
    Align, Axis, Box, Compound, Cone, Cylinder, Edge, Face, Location, Part, Plane, Pos,
    RectangleRounded, RegularPolygon, Rot, Solid, Sphere, Torus, Vector, Wire, extrude,
    fillet, revolve,
)

from . import gears as g
from .params import load

P = load("turret")
PL, SH, CH, TR, MA, SL, GU, BR, MB, CR = (P[k] for k in (
    "placement", "shell", "cheeks", "trunnion", "mantlet", "sleeve_tube", "gun", "breech",
    "muzzle_brake", "cradle"))
RI, SE, TV, HY, HW, EL, BA, CU, HA, FL = (P[k] for k in (
    "ring", "seat", "traverse", "hydraulic", "handwheels", "elevation", "balance", "cupola",
    "hatches", "floor"))

VB, SP = P["vision_block"], P["side_ports"]

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
BIG = 4000.0


# ---- helpers ------------------------------------------------------------

def side(points, v0: float, v1: float):
    """Prism from an outline in the (u, w) plane, from v0 to v1 (v0 < v1)."""
    face = Face(Wire.make_polygon([Vector(u, v1, w) for u, w in points], close=True))
    return extrude(face, v1 - v0, dir=(0, -1, 0))


def plan(points, w0: float, w1: float):
    """Prism from an outline in the (u, v) plane, from w0 to w1."""
    face = Face(Wire.make_polygon([Vector(u, v, w0) for u, v in points], close=True))
    return extrude(face, w1 - w0, dir=(0, 0, 1))


def spin(profile):
    """Solid of revolution about w from an (R, w) outline."""
    face = Face(Wire.make_polygon([Vector(r, 0, w) for r, w in profile], close=True))
    return revolve(face, Axis.Z)


def lathe_u(profile):
    """Solid of revolution about the u axis from a (u, radius) outline."""
    face = Face(Wire.make_polygon([Vector(u, 0, r) for u, r in profile], close=True))
    return revolve(face, Axis.X)


def rod(a, b, d: float):
    """Round bar between two points."""
    a, b = Vector(*a), Vector(*b)
    return Solid.make_cylinder(d / 2, (b - a).length, Plane(a, z_dir=(b - a)))


def cyl_u(r, u0, u1, v=0.0, w=0.0):
    return rod((u0, v, w), (u1, v, w), 2 * r)


def cyl_v(r, v0, v1, u=0.0, w=0.0):
    return rod((u, v0, w), (u, v1, w), 2 * r)


def fuse(*shapes):
    out = shapes[0]
    for s in shapes[1:]:
        out = out + s
    return out


def solid(shape):
    """A clean Part/Solid from the result of boolean operations."""
    items = shape.solids()
    return items[0] if len(items) == 1 else Compound(children=[]) if not items else Part(items)


def mat(origin=(0, 0, 0), z=(0, 0, 1), x=None) -> np.ndarray:
    """4x4 frame with a given origin, Z axis and (approximate) X axis."""
    z = np.asarray(z, float) / np.linalg.norm(z)
    if x is None:
        x = (1, 0, 0) if abs(z[0]) < 0.9 else (0, 1, 0)
    x = np.asarray(x, float)
    x = x - z * (x @ z)
    x /= np.linalg.norm(x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, origin
    return m


def rz(deg: float) -> np.ndarray:
    c, s = cos(radians(deg)), sin(radians(deg))
    m = np.eye(4)
    m[:2, :2] = [[c, -s], [s, c]]
    return m


def elev(deg: float) -> np.ndarray:
    """Rotation that lifts the muzzle (about the axis -v)."""
    c, s = cos(radians(deg)), sin(radians(deg))
    m = np.eye(4)
    m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, -s, s, c
    return m


def trans(u=0.0, v=0.0, w=0.0) -> np.ndarray:
    m = np.eye(4)
    m[:3, 3] = (u, v, w)
    return m


T0 = trans(TR.u, 0, TR.w)  # trunnion frame in the turret


# ---- armour -------------------------------------------------------------

def _outline(radius: float, u_front: float):
    """Horseshoe outline of the wall at one radius, as a wire at w = 0."""
    a, b = radians(SH.left_angle), radians(SH.right_angle)
    left = lambda u: (radius - u * sin(a)) / cos(a)  # noqa: E731
    right = lambda u: -(radius - u * sin(b)) / cos(b)  # noqa: E731
    p0, p1 = (u_front, left(u_front), 0), (radius * sin(a), radius * cos(a), 0)
    q1, q0 = (radius * sin(b), -radius * cos(b), 0), (u_front, right(u_front), 0)
    return Wire([Edge.make_line(p0, p1), Edge.make_three_point_arc(p1, (-radius, 0, 0), q1),
                 Edge.make_line(q1, q0), Edge.make_line(q0, p0)])


def wall_v(u: float, radius: float, left: bool) -> float:
    ang = radians(SH.left_angle if left else SH.right_angle)
    if u < radius * sin(ang):
        v = sqrt(max(radius**2 - u**2, 0.0))
    else:
        v = (radius - u * sin(ang)) / cos(ang)
    return v if left else -v


def roof_top(u: float) -> float:
    return SH.wall_height - max(0.0, u - SH.roof_break_u) * tan(radians(SH.roof_slope))


def _nose():
    """Front edge of the side walls: lower corner, arc, upper corner."""
    r, t = SH.nose_radius, SH.nose_axis_tilt
    up = t + SH.nose_line_angle  # direction of the upper line
    dn = t - SH.nose_line_angle
    n_up, n_dn = up - 90, dn + 90  # directions of the tangent points
    pt = lambda ang: (TR.u + r * cos(radians(ang)), TR.w + r * sin(radians(ang)))  # noqa: E731
    pu, pd = pt(n_up), pt(n_dn)
    k = (SH.front_lower_w - pd[1]) / sin(radians(dn))
    low = (pd[0] + k * cos(radians(dn)), SH.front_lower_w)
    # upper line meets the sloping roof line
    s = tan(radians(SH.roof_slope))
    d = (cos(radians(up)), sin(radians(up)))
    k = (roof_top(pu[0]) - pu[1]) / (d[1] + s * d[0])
    top = (pu[0] + k * d[0], pu[1] + k * d[1])
    return low, pd, pt((n_up + n_dn) / 2), pu, top


def _profile_prism(drop: float = 0.0):
    """Side silhouette of the turret as a wide prism (lowered by `drop`)."""
    low, pd, mid, pu, top = _nose()
    dz = lambda p: Vector(p[0], BIG / 2, p[1])  # noqa: E731
    line = [(low[0], low[1]), (SH.front_step_u, SH.front_lower_w), (SH.front_step_u, 0),
            (-1300, 0), (-1300, SH.wall_height - drop), (SH.roof_break_u, SH.wall_height - drop),
            (top[0], top[1] - drop), (pu[0], pu[1])]
    edges = [Edge.make_line(dz(a), dz(b)) for a, b in zip(line, line[1:])]
    edges.append(Edge.make_three_point_arc(dz(pu), dz(mid), dz(pd)))
    edges.append(Edge.make_line(dz(pd), dz(low)))
    return extrude(Face(Wire(edges)), BIG, dir=(0, -1, 0))


def _prism(radius: float, u_front=1450.0):
    return extrude(Face(_outline(radius, u_front)), SH.wall_height + 50, dir=(0, 0, 1))


def _escape_axis():
    a = radians(180 + HA.escape_angle)
    return cos(a), sin(a)


def _port_axis():
    a = radians(180 - HA.port_angle)
    return cos(a), sin(a)


def _escape_cutter(gap=0.0):
    """Stepped plug of the escape hatch (outer half wider)."""
    c, s = _escape_axis()
    mid = (SH.wall_outer_radius + SH.wall_inner_radius) / 2
    p = lambda r: (r * c, r * s, HA.escape_w)  # noqa: E731
    return (rod(p(mid + gap), p(mid + 200), HA.escape_outer - 2 * gap)
            + rod(p(mid - 160), p(mid + gap), HA.escape_inner - 2 * gap))


def _port_cutter(gap=0.0):
    c, s = _port_axis()
    p = lambda r: (r * c, r * s, HA.port_w)  # noqa: E731
    return rod(p(1000), p(1300), HA.port_diameter - 2 * gap)


@lru_cache(None)
def _raw_wall():
    shell = (_prism(SH.wall_outer_radius) - _prism(SH.wall_inner_radius)) & _profile_prism()
    under = spin([(1000, -1), (SH.undercut_low_radius, -1), (SH.undercut_top_radius,
                  SH.undercut_top_w), (1000, SH.undercut_top_w)])
    return shell - under - _low_front()


def _low_front():
    """What is cut away below the front: the lower edge steps up outside a circle round the turret axis,
    so that the turret passes over the rods and cables on the hull roof."""
    r = SH.front_step_u
    return spin([(r, -1), (3000, -1), (3000, SH.front_lower_w), (r, SH.front_lower_w)])


def turret_wall():
    """Side and rear armour: one bent 80 mm plate."""
    s = _raw_wall() - _escape_cutter() - _port_cutter() - _side_port_cutter(True) - _side_port_cutter(False)
    for left in (True, False):
        v = wall_v(TR.u, SH.wall_outer_radius, left)
        s -= cyl_v(TR.pin_diameter / 2, min(0, 2 * v), max(0, 2 * v), TR.u, TR.w)
    return solid(s)


def front_plate():
    """100 mm front plate, leaning back 5 deg, open for the mantlet drum."""
    t = tan(radians(SH.front_plate_tilt))
    c = cos(radians(SH.front_plate_tilt))
    f = lambda w: TR.u + SH.front_plate_face - (w - TR.w) * t  # noqa: E731
    d = SH.front_plate_thickness / c
    pts = [(f(0), 0), (f(900), 900), (f(900) - d, 900), (f(0) - d, 0)]
    s = side(pts, -1200, 1200) & _prism(SH.wall_inner_radius) & _profile_prism()
    s &= side([(0, SH.front_lower_w), (2000, SH.front_lower_w), (2000, 900), (0, 900)], -1200, 1200)
    return solid(s - cyl_v(SH.front_opening_radius, -1200, 1200, TR.u, TR.w))


def crossbeam():
    """Beam round the ring that closes the turret below, with the floor in front of it up to the walls and
    the front plate. On the centre line it is the beam of D 656/22 Bild 6."""
    t = tan(radians(SH.front_plate_tilt))
    rear = TR.u + SH.front_plate_face - (SH.front_lower_w - TR.w) * t \
        - SH.front_plate_thickness / cos(radians(SH.front_plate_tilt)) - 3
    inside = spin([(0, -1), (SH.beam_u0, -1), (SH.beam_u0, SH.beam_top_w + 1), (0, SH.beam_top_w + 1)])
    s = side([(0, 0), (SH.front_step_u, 0), (SH.front_step_u, SH.front_lower_w), (rear, SH.front_lower_w),
              (rear, SH.beam_top_w), (0, SH.beam_top_w)], -1200, 1200) & _prism(SH.wall_inner_radius)
    under = spin([(1000, -1), (SH.undercut_low_radius, -1),
                  (SH.undercut_top_radius, SH.undercut_top_w), (1000, SH.undercut_top_w)])
    return solid(s - inside - under - _low_front() - support_ring())


def roof():
    """Roof plate, set flush between the walls, with the cupola base ring."""
    s = (_prism(SH.wall_inner_radius) & _profile_prism()) - _profile_prism(SH.roof_thickness)
    t = tan(radians(SH.front_plate_tilt))
    rear = TR.u + SH.front_plate_face - (roof_top(1100) - TR.w) * t \
        - SH.front_plate_thickness / cos(radians(SH.front_plate_tilt))
    s &= side([(-1300, 400), (rear - 4, 400), (rear - 4, 900), (-1300, 900)], -1300, 1300)
    s -= Pos(CU.u, CU.v, 0) * Cylinder(CU.roof_hole / 2, 3000)
    hole = extrude(RectangleRounded(HA.loader_length, HA.loader_width, HA.loader_radius), 3000)
    s -= Pos(HA.loader_u, HA.loader_v, 0) * hole
    # the edge of the cupola hole runs into the wall; the base ring stands on both
    return solid(s)


def cheek(left: bool):
    """Block welded to the inside of a side wall that holds the trunnion."""
    face = CH.left_face if left else CH.right_face
    step = CH.left_step if left else CH.right_step
    h = CH.height / 2
    arc = [(CH.front * cos(a), CH.front * sin(a)) for a in np.linspace(-0.62, 0.62, 13)]
    pts = [(-CH.rear, -h), (60, -h)] + arc + [(60, h), (-CH.rear, h)]
    pts = [(TR.u + u, TR.w + w) for u, w in pts]
    s = side(pts, face, 1000) - side([(TR.u - 200, 0), (TR.u + CH.step_u, 0),
                                      (TR.u + CH.step_u, 900), (TR.u - 200, 900)], face - 1, step)
    if not left:
        s = s.mirror(Plane.XZ)
    s = s & _prism(SH.wall_inner_radius)
    s -= cyl_v(TR.pin_diameter / 2, -1200, 1200, TR.u, TR.w)
    return solid(s)


def trunnion(left: bool):
    """Pin through wall and cheek. Its outer end is the lifting stud."""
    sgn = 1 if left else -1
    out = abs(wall_v(TR.u, SH.wall_outer_radius, left))
    face = CH.left_face if left else CH.right_face
    inner = face - MA.end_gap - TR.bush_width
    c = lambda d, a, b: cyl_v(d / 2, min(sgn * a, sgn * b), max(sgn * a, sgn * b),  # noqa: E731
                              TR.u, TR.w)
    end = out + TR.protrusion
    return solid(c(TR.journal_diameter, inner, face + 5) + c(TR.pin_diameter, face, end - 20)
                 + c(TR.head_diameter, end - 24, end))


def cupola():
    """Early drum cupola with five vision slits. Local frame of the turret."""
    w0 = SH.wall_height
    r0, r1, (low, high) = CU.base_diameter / 2, CU.drum_diameter / 2, CU.drum_step
    wall, bulge, recess = CU.inner_steps
    rim, rim_high = CU.rim
    under, lug = CU.base_inner
    hole, t = CU.hatch_opening / 2, SH.roof_thickness
    s = spin([(under, w0 - t), (CU.roof_hole / 2 - 1, w0 - t), (CU.roof_hole / 2 - 1, w0), (rim, w0), (rim, w0 + rim_high), (r0, w0 + rim_high + 3),
              (r0, w0 + low), (r1, w0 + high), (r1, w0 + CU.height - 14), (r1 - 14, w0 + CU.height), (hole, w0 + CU.height),
              (hole, w0 + CU.height - CU.top_thickness), (recess[0], w0 + recess[1]), (recess[0], w0 + bulge[1]), (bulge[0], w0 + bulge[1]),
              (bulge[0], w0 + wall[1]), (wall[0], w0 + wall[1]), (wall[0], w0), (under, w0)])
    # base ring below: lugs between the slits with two bolts each
    turn = 360 / CU.slits
    lugs = spin([(lug, w0 - t), (under + 2, w0 - t), (under + 2, w0 - 0.2), (lug, w0 - 0.2)])
    for i in range(CU.slits):
        mid = (i + 0.5) * turn
        s += lugs & _wedge(mid, CU.base_lug, w0 - t - 1, w0 + 1)
        for k in (-0.5, 0.5):
            d, h = CU.bolt_head
            s += Rot(0, 0, mid + k * CU.bolts[1]) * Pos(CU.bolts[0], 0, w0 - t - h) * extrude(RegularPolygon(d / sqrt(3), 6), h + 1)
    z = w0 + CU.slit_height
    for i in range(1, CU.slits):
        s -= _slit(z, CU.slit_gap / 2, CU.slit_gap / 2, i * turn)
    # the one in front is higher inside, for the most to see up and down, and has a wire outside to aim the gun with
    s -= _slit(z, CU.slit_gap / 2, CU.slit_front_inner / 2, 0)
    out, wide, tall = CU.wire
    s += Pos(r0 + out / 2 - 1, 0, z) * Box(out + 2, wide, tall)
    d, dz, slope = CU.drain
    for i in range(2 * CU.slits):
        a = radians((i + 0.5) * turn / 2)
        at = np.array([r1 * cos(a), r1 * sin(a), w0 + dz])
        way = np.array([cos(a) * cos(radians(slope)), sin(a) * cos(radians(slope)), -sin(radians(slope))])
        s -= rod(at - 80 * way, at + 20 * way, d)
    # the ring reaches over the inner edge of the wall; keep the wall whole
    # bracket and pin of the hatch
    top = w0 + CU.height
    s += _hinge((0, 32), (-30, 30), (-1, CU.hinge_height + 11)) + _hinge_pin(CU.hinge_pin / 2, 60)
    s = Pos(CU.u, CU.v, 0) * s
    below = s & (Pos(0, 0, w0 - 500) * Box(BIG, BIG, 1000))
    return solid(s - (below - _prism(SH.wall_inner_radius)))


def _wedge(mid: float, width: float, z0: float, z1: float):
    """Sector of the space round the axis, deg."""
    a = [radians(mid + k * width) for k in (-0.5, 0.0, 0.5)]
    face = Face(Wire.make_polygon([Vector(0, 0, z0)] + [Vector(700 * cos(x), 700 * sin(x), z0) for x in a], close=True))
    return extrude(face, z1 - z0, dir=(0, 0, 1))


def _slit(z: float, outer: float, inner: float, deg: float):
    """Vision slit: half its height at the outer face and at the inner one; its ends point to the middle of the cupola."""
    r0, r1 = CU.base_diameter / 2, CU.inner_steps[0][0]
    h = lambda r: inner + (outer - inner) * (r - r1) / (r0 - r1)  # noqa: E731
    a, b = r1 - 25, r0 + 5
    s = side([(a, z - h(a)), (b, z - h(b)), (b, z + h(b)), (a, z + h(a))], -200, 200)
    half = degrees(atan2(CU.slit_width / 2, r0))
    return Rot(0, 0, deg) * (s & _wedge(0, 2 * half, z - 50, z + 50))


def _hinge(r, t, h):
    """Block at the hinge of the commander's hatch, about the middle of the cupola: from the edge of the lid outwards,
    along the pin, up from the top of the cupola."""
    at = CU.hatch_diameter / 2 + 3
    return Pos(0, 0, SH.wall_height + CU.height) * Rot(0, 0, CU.hinge_angle) * Pos(at + sum(r) / 2, sum(t) / 2, sum(h) / 2) \
        * Box(r[1] - r[0], t[1] - t[0], h[1] - h[0])


def _hinge_pin(radius, half):
    return Pos(0, 0, SH.wall_height + CU.height + CU.hinge_height) * Rot(0, 0, CU.hinge_angle) * Pos(CU.hinge_radius, 0, 0) \
        * Rot(90, 0, 0) * Cylinder(radius, 2 * half)


def hatch_hinge() -> tuple[np.ndarray, np.ndarray]:
    """A point of the hinge of the commander's hatch and its direction, turret frame; a right-hand turn opens."""
    a = radians(CU.hinge_angle)
    return (np.array([CU.u + CU.hinge_radius * cos(a), CU.v + CU.hinge_radius * sin(a), SH.wall_height + CU.height + CU.hinge_height]),
            np.array([-sin(a), cos(a), 0.0]))


def cupola_hatch():
    w = SH.wall_height + CU.height + 0.5
    s = Pos(CU.u, CU.v, w) * Cylinder(CU.hatch_diameter / 2, 15, align=MIN)
    s += Pos(CU.u, CU.v, w - CU.top_thickness) * Cylinder(CU.hatch_opening / 2 - 2,
                                                          CU.top_thickness + 1, align=MIN)
    eye = _hinge_pin(13, 55) - _hinge_pin(13.5, 31) - _hinge_pin(CU.hinge_pin / 2 + 0.4, 100)
    arms = [_hinge((-70, CU.hinge_radius - CU.hatch_diameter / 2 - 3), t, (15, CU.hinge_height + 8)) - _hinge_pin(CU.hinge_pin / 2 + 0.4, 100) for t in ((-55, -31), (31, 55))]
    s += Pos(CU.u, CU.v, 0) * (eye + arms[0] + arms[1])
    return solid(s)


def loader_hatch():
    w = SH.wall_height + 0.5
    lid = extrude(RectangleRounded(HA.loader_length + 50, HA.loader_width + 50,
                                   HA.loader_radius + 25), HA.loader_lid)
    rim = extrude(RectangleRounded(HA.loader_length - 6, HA.loader_width - 6,
                                   HA.loader_radius - 3), SH.roof_thickness)
    return solid(Pos(HA.loader_u, HA.loader_v, w) * lid
                 + Pos(HA.loader_u, HA.loader_v, w - SH.roof_thickness + 1) * rim)


# ---- vision blocks: X outwards, Z up, 0 in the middle of the front face ------------------

def vision_block():
    """Sheet metal box of the armoured glass with its flange on the side of the crew."""
    d, t = VB.depth, VB.shell
    s = _box((-d, 0), VB.body_width, VB.height) + _box((-d, -d + 2 * t), VB.width, VB.flange_height)
    s -= _box((-d + 1, -t), VB.body_width - 2 * t, VB.height - 2 * t)
    s -= _box((-d - 1, -d + 3), *VB.window) + _box((-t - 1, 1), VB.body_width - 10, VB.height - 10)
    return solid(s)


def vision_glass():
    t = VB.shell
    return solid(_box((-t - 0.2 - VB.glass + 1, -t - 0.2), VB.body_width - 2 * t - 0.6, VB.height - 2 * t - 0.6))


def _box(x, wide, high):
    return Pos((x[0] + x[1]) / 2, 0, 0) * Box(x[1] - x[0], wide, high)


def _slit_frame(i: int):
    a = radians(360 * i / CU.slits)
    out = np.array([cos(a), sin(a), 0.0])
    return mat(np.array([CU.u, CU.v, SH.wall_height + CU.slit_height]) + CU.block_front * out, (0, 0, 1), out)


def vision_clamp():
    """Two plates on the wall of the cupola that hold a vision block between them."""
    r, t = CU.inner_steps[0][0], VB.clamp
    ring = Pos(-CU.block_front, 0, 0) * Cylinder(r - 0.3, 300)
    s = None
    for k in (1, -1):
        p = Pos(0, 0, k * (VB.height / 2 + 0.3 + t / 2)) * _box((-VB.depth + 2 * VB.shell + 0.5, 30), VB.body_width - 20, t) & ring
        s = p if s is None else s + p
    return Part([k for k in s.solids()])


def aiming_wire():
    """Upright wire before the glass in front, to be seen over the wire outside."""
    return solid(Pos(-VB.depth - CU.wire_inside / 2 - 0.2, 0, 0) * Cylinder(CU.wire_inside / 2, VB.flange_height))


def side_port(left: bool) -> np.ndarray:
    """Place of the vision block in the side wall: 0 is where its front face is."""
    u = SP.u[0 if left else 1]
    a = radians(SH.left_angle if left else SH.right_angle)
    out = np.array([sin(a), cos(a) if left else -cos(a), 0.0])
    at = np.array([u, wall_v(u, SH.wall_outer_radius, left), SP.w])
    inner = at - (SH.wall_outer_radius - SH.wall_inner_radius) * out
    return mat(inner + (SP.seat - SP.rubber) * out, (0, 0, 1), out)


def _at(m: np.ndarray) -> Location:
    return Location(Plane(tuple(m[:3, 3]), x_dir=tuple(m[:3, 0]), z_dir=tuple(m[:3, 2])))


def _to_wall() -> tuple[float, float]:
    """Inner and outer face of the wall in the frame of a side port."""
    x = -(SP.seat - SP.rubber)
    return x, x + SH.wall_outer_radius - SH.wall_inner_radius


def _side_port_cutter(left: bool, gap: float = 0.0):
    x0, x1 = _to_wall()
    s = rod((x0 - 60, 0, 0), (x1 + 60, 0, 0), SP.hole - 2 * gap) + rod((x1 - SP.head_in + gap, 0, 0), (x1 + 60, 0, 0), SP.head - 2 * gap)
    return _at(side_port(left)) * s


def vision_plug(left: bool):
    """Mushroom of armour in the hole of the side wall with the slit through it."""
    x0, x1 = _to_wall()
    end, r = x1 + SP.head_out, SP.head / 2 - 0.5
    pts = [(0, x0), (SP.hole / 2 - 0.5, x0), (SP.hole / 2 - 0.5, x1 - SP.head_in + 0.5), (r, x1 - SP.head_in + 0.5), (r, x1 + 0.35 * SP.head_out),
           (0.94 * r, x1 + 0.72 * SP.head_out), (0.78 * r, x1 + 0.94 * SP.head_out), (0.62 * r, end), (0, end)]
    s = Rot(0, 90, 0) * spin(pts)
    s -= _box((x0 - 1, x0 + SP.seat), *SP.frame_opening)
    # from the outer face inwards; the slit goes through the middle of the seat and comes out lower
    back = x0 + SP.seat
    steps = [*SP.slit_steps, [end - back + 1, 0, 0]]
    cut = None
    for (d, a, b), (e, _, _) in zip(steps, steps[1:]):
        lo, hi = (d - 20 if d == 0 else d), e
        q = side([(end - lo, -a / 2), (end - lo, a / 2), (end - hi, b / 2), (end - hi, -b / 2)], -SP.slit_width / 2, SP.slit_width / 2)
        cut = q if cut is None else cut + q
    s -= Pos(back, 0, 0) * Rot(0, SP.slit_tilt, 0) * Pos(-back, 0, 0) * cut
    return solid(_at(side_port(left)) * s)


def vision_frame():
    """Frame for the block on the inside of the wall."""
    x0, _ = _to_wall()
    w, h = SP.frame_opening
    t = SP.frame_wall
    x = (-VB.depth + 2 * VB.shell + 0.5, x0 - 1.8)            # behind the bend the wall comes a little nearer
    return solid(_box(x, w + 2 * t, h + 2 * t) - _box((x[0] - 1, x[1] + 1), w, h))


def vision_cover():
    """Plate that presses the block outwards; its hinge is below and a thumb screw stands at each side."""
    w, h, t = SP.cover
    x = -VB.depth - 0.3
    s = _box((x - t, x), w, h) - _box((x - t - 1, x + 1), *VB.window)
    s = fillet(s.edges().filter_by(Axis.X).group_by(lambda e: abs(e.center().Y))[-1], 20)
    s += Pos(x - 4, 0, -h / 2 - 3) * Rot(90, 0, 0) * Cylinder(6, 0.7 * w)
    for k in (1, -1):
        s += rod((x - t - 14, k * (w / 2 - 14), 0), (x - t + 1, k * (w / 2 - 14), 0), 30) + rod((x - t - 20, k * (w / 2 - 14), 0), (x - t, k * (w / 2 - 14), 0), 12)
    return solid(s)


def escape_hatch():
    return solid(_raw_wall() & _escape_cutter(1.0))


def pistol_plug():
    c, s = _port_axis()
    r = SH.wall_outer_radius
    return solid((_raw_wall() & _port_cutter(1.0))
                 + rod(((r - 4) * c, (r - 4) * s, HA.port_w),
                       ((r + 25) * c, (r + 25) * s, HA.port_w), HA.port_diameter - 10))


# ---- turret ring --------------------------------------------------------

def toothed_ring():
    """Internal gear bolted to the hull; the inner race sits on it."""
    body = spin(RI.toothed_profile)
    teeth = g.internal_teeth(RI.teeth, RI.module, RI.profile_shift,
                             RI.tooth_w1 - RI.tooth_w0, 942)
    s = body + Pos(0, 0, RI.tooth_w0) * teeth
    s -= Torus(RI.tube_circle, RI.tube_radius + 0.5).moved(Location((0, 0, RI.tube_w)))
    return solid(s - _bolt_holes(RI.hull_bolt_circle, RI.hull_bolts, SE.bolt_hole, -10, 14.6))


def _bolt_holes(circle, n, d, w0, w1, phase=0.0):
    hole = Pos(circle / 2, 0, w0) * Cylinder(d / 2, w1 - w0, align=MIN)
    return Part([Rot(0, 0, phase + 360 * i / n) * hole for i in range(n)])


def _race(profile):
    r = RI.ball_circle / 2
    groove = Torus(r, RI.load_ball / 2 + 0.25).moved(Location((0, 0, RI.ball_w)))
    return spin(profile) - groove


def inner_race():
    s = _race(RI.inner_profile)
    return solid(s - _bolt_holes(RI.hull_bolt_circle, RI.hull_bolts, RI.bolt_diameter, 14, 34))


def outer_race():
    s = _race(RI.outer_profile)
    return solid(s - _bolt_holes(RI.turret_bolt_circle, RI.turret_bolts, RI.bolt_diameter, 90, 111))


def ball(d: float):
    return Sphere(d / 2)


def support_ring():
    """Tragring: ring and closing plate welded into the bottom of the turret."""
    s = spin(RI.support_profile)
    p = np.array(RI.support_profile)
    top, low = p[:, 1].max(), p[0][1]
    plate = (Pos(0, 0, low) * extrude(Face(_outline(SH.wall_inner_radius, SH.beam_u0 - 1)),
                                      top - low, dir=(0, 0, 1)))
    plate -= Cylinder(p[:, 0].min(), 1000)
    s = (s & _prism(SH.wall_inner_radius)) + plate
    return solid(s - _bolt_holes(RI.turret_bolt_circle, RI.turret_bolts,
                                 RI.bolt_diameter + 1, 90, 140))


def ring_seal():
    return solid(spin(RI.seal_profile))


def water_tube():
    r = RI.tube_circle
    s = Torus(r, RI.tube_radius) - Torus(r, RI.tube_radius - RI.tube_wall)
    return solid(s.moved(Location((0, 0, RI.tube_w))))


def hull_seat():
    """Ring welded into the hull roof; it carries the toothed ring."""
    r0, r1 = SE.inner_radius, SE.inner_radius + SE.width
    t, low = SE.thickness, -SE.thickness - SE.deck_thickness
    s = spin([(r0, low), (SE.land_radius, low), (SE.hull_hole_radius - 6, -t), (r1, -t), (r1, 0),
              (r0 + 5, 0), (r0, -5)])
    return solid(s - _bolt_holes(RI.hull_bolt_circle, RI.hull_bolts, SE.bolt_hole, low - 1, 1))


def bolt(length: float):
    """Hexagon bolt: head on Z = 0..11, shank downwards."""
    d = RI.bolt_diameter
    head = extrude(RegularPolygon(0.9 * d, 6), 11)
    return solid(head + Pos(0, 0, -length) * Cylinder(d / 2, length + 1, align=MIN))


# ---- traverse gear ------------------------------------------------------
# Local frame: origin on the pinion axis at the height of the turret bottom,
# axes parallel to the turret frame.

def traverse_origin() -> tuple[float, float]:
    a = radians(90 + TV.axis_angle)
    return TV.axis_radius * cos(a), TV.axis_radius * sin(a)


def _wmid() -> float:
    return (TV.upper_worm_w + TV.lower_worm_w) / 2


UPPER_WORM = (-105.0, 100.0)  # ends of the upper worm housing along u
LOWER_WORM = (-142.0, 100.0)  # ends of the lower worm housing along v


def traverse_housing():
    base = np.array(RI.support_profile)[:, 1].max()  # top of the Tragring
    floor = base + TV.base_plate
    r, t = TV.housing_radius, TV.housing_wall
    o, wu, wl = TV.worm_offset, TV.upper_worm_w, TV.lower_worm_w
    top = TV.housing_top_w
    out = Pos(0, 0, floor) * Cylinder(r, top - floor, align=MIN)
    out += Pos(0, 0, top) * Cone(r, 58, 34, align=MIN)
    out += Pos(0, 0, top) * Cylinder(48, TV.cover_top_w - top, align=MIN)
    out += Pos(0, 0, TV.neck_bottom_w) * Cylinder(TV.neck_radius, floor - TV.neck_bottom_w + 5,
                                                  align=MIN)
    out += cyl_u(42, *UPPER_WORM, v=o, w=wu) + cyl_v(42, *LOWER_WORM, u=o, w=wl)
    # flange on the Tragring: out to the wall
    ou, ov = traverse_origin()
    disc = Pos(-ou, -ov, base) * (Cylinder(SH.wall_inner_radius - 4, floor + 12 - base, align=MIN)
                                  - Cylinder(np.array(RI.support_profile)[:, 0].min() + 2, 100))
    out += disc & (Rot(0, 0, TV.axis_angle) * Pos(0, 120, 0) * Box(254, 400, 2000))
    room = Pos(0, 0, floor + t) * Cylinder(r - t, top - floor - t - 6, align=MIN)
    room += cyl_u(32, UPPER_WORM[0] - 1, UPPER_WORM[1] + 1, v=o, w=wu)
    room += cyl_v(32, LOWER_WORM[0] - 1, LOWER_WORM[1] + 1, u=o, w=wl)
    room += Cylinder(TV.shaft_diameter / 2 + 0.5, 2000)
    out -= room
    # clear the bolts of the outer race
    return solid(out - _moved(_ring_bolt_heads(), -ou, -ov))


def _moved(s, u, v, w=0.0):
    return Pos(u, v, w) * s


def _ring_bolt_heads():
    top = np.array(RI.support_profile)[:, 1].max()
    return _bolt_holes(RI.turret_bolt_circle, RI.turret_bolts, 34, top - 1, top + 40, phase=7.5)


def pinion_shaft():
    """Pinion, vertical shaft and the cross of the differential (one part)."""
    w0, w1 = TV.pinion_w0, TV.pinion_w1
    s = Pos(0, 0, w0) * g.spur(TV.pinion_teeth, RI.module, RI.profile_shift, w1 - w0, thinning=0.3)
    s += Pos(0, 0, w0 - 22) * Cylinder(TV.shaft_diameter / 2, TV.cover_top_w - 8 - w0 + 22,
                                       align=MIN)
    s += Pos(0, 0, w0 - 45) * extrude(RegularPolygon(32, 6), 26)
    s += Pos(0, 0, _wmid()) * Cylinder(44, 26)
    s += cyl_u(9, -100, 100, w=_wmid())
    return solid(s)


def planet():
    """Small bevel gear of the differential. Apex at origin, axis = Z."""
    zs, zp, m = TV.sun_teeth, TV.planet_teeth, TV.bevel_module
    back = g.bevel_height(zp, zs, m)
    s = g.bevel(zp, zs, m, TV.bevel_face) + Pos(0, 0, back - 1) * Cylinder(20, 9, align=MIN)
    return solid(s - Cylinder(9.3, 500))


def sun_wheel():
    """Worm wheel with its bevel gear. Apex at origin, gear above it (+Z);
    the lower wheel is the same part upside down."""
    zs, zp, m = TV.sun_teeth, TV.planet_teeth, TV.bevel_module
    h = TV.upper_worm_w - _wmid()  # height of the wheel centre
    width = TV.wheel_width
    wheel = Pos(0, 0, h) * g.worm_wheel(TV.wheel_teeth, TV.worm_module, TV.worm_starts,
                                        TV.worm_diameter, width)
    # the wheel rim reaches over the planets: hollow it below the root cone
    re = m / 2 * hypot(zs, zp)
    root = atan2(zs, zp) - 1.2 * m / re
    rim = 98.0
    wheel -= spin([(0, -1), (rim, -1), (rim, rim / tan(root)), (0, 0)])
    s = g.bevel(zs, zp, m, TV.bevel_face)
    s += spin([(52, 52 / tan(root) - 0.01), (90, 90 / tan(root) - 0.01), (90, h), (52, h)])
    s += wheel
    s += Pos(0, 0, 14) * Cylinder(43, h + width / 2 - 14, align=MIN)
    # recess of the wheel around the hub, for the slip clutch
    s -= Pos(0, 0, h + 6) * (Cylinder(84, 60, align=MIN) - Cylinder(46, 60, align=MIN))
    return solid(s - Cylinder(TV.shaft_diameter / 2 + 0.6, 500))


def traverse_worm(front: float, back: float):
    """Worm with its shaft on Z, from -back to +front."""
    core = g.worm(TV.worm_starts, TV.worm_module, TV.worm_diameter, 76)
    return solid(core + Pos(0, 0, -back) * Cylinder(14, front + back, align=MIN))


# ---- hydraulic drive ----------------------------------------------------
# Local frame: origin on the floor plate below the centre of the unit; the
# pump and motor shaft runs along v at `shaft_height`. Pump inboard (-v).

def _chambers():
    t, mid = HY.wall, HY.mid_wall
    return [(-HY.length / 2 + t, -mid / 2), (mid / 2, HY.length / 2 - t)]


def hydraulic_housing():
    h, w, b = HY.shaft_height, HY.width, HY.length
    s = Pos(0, 0, 0) * Box(w, b, HY.height, align=MIN)
    top = cyl_v(w / 2, -b / 2, b / 2, w=h) + Pos(0, 0, 0) * Box(w, b, h, align=MIN)
    s &= top + Pos(0, 0, 0) * Box(w * 0.86, b, HY.height, align=MIN)
    for u in (-1, 1):
        for v in (-1, 1):
            s += Pos(u * (w / 2 + 12), v * (b / 2 - 25), 0) * Cylinder(20, 22, align=MIN)
    s -= Pos(0, 0, HY.wall) * Box(w - 2 * HY.wall, b - 2 * HY.wall, HY.reservoir_height - HY.wall,
                                  align=MIN)
    for v0, v1 in _chambers():
        s -= cyl_v(HY.chamber_radius, v0, v1, w=h)
    s -= cyl_v(HY.axle_radius + 0.2, -b / 2 + 5, b / 2 - 5, w=h)
    s -= cyl_v(HY.shaft_diameter / 2 + 0.3, -b, b, w=h)
    for u in (-1, 1):  # the two oil channels in the middle wall
        s -= Pos(u * 9, 0, h - 40) * Cylinder(4, 80, align=(Align.CENTER,) * 3)
    s += Pos(0, 0, HY.height - 1) * Cylinder(16, 14, align=MIN)  # filler and eye bolt base
    return solid(s)


def guide_axle():
    """Leitachse: fixed axle with the two oil channels. Axis = Z, centred."""
    length = 2 * (_chambers()[1][0] + HY.rotor_width + 8)
    s = Cylinder(HY.axle_radius, length)
    for u in (-1, 1):
        s -= Pos(u * 9, 0, 0) * Cylinder(5, length - 16)
        for v in (-1, 1):
            z = v * (HY.mid_wall / 2 + 4 + HY.rotor_width / 2)
            s -= Pos(u * 16, 0, z) * Box(16, 9, HY.rotor_width - 14)
    return solid(s)


def vane_rotor():
    """Fluegelrad: hub with the vane slots. Axis = Z, centred; one shaft end."""
    s = Cylinder(HY.rotor_radius, HY.rotor_width)
    s -= Cylinder(HY.axle_radius + 0.3, HY.rotor_width + 2)
    for i in range(HY.vanes):
        a = 360 / HY.vanes * i
        s -= Rot(0, 0, a) * Pos(HY.rotor_radius - 9, 0, 0) \
            * Box(26, HY.vane_thickness + 0.3, HY.rotor_width + 2)
        s -= Rot(0, 0, a + 180 / HY.vanes) * Pos(HY.rotor_radius - 14, 0, 0) \
            * Rot(0, 90, 0) * Cylinder(4, 40)
    # cup that carries the drive shaft past the end of the fixed axle
    s += Pos(0, 0, HY.rotor_width / 2 - 1) * (Cylinder(28, 16, align=MIN)
                                              - Cylinder(HY.axle_radius + 0.3, 11, align=MIN))
    return solid(s)


def vane():
    """One vane; the sliding direction is +X, origin at its outer edge."""
    return solid(Pos(-10, 0, 0) * Box(20, HY.vane_thickness, HY.rotor_width - 0.6))


def vane_casing():
    """Umlaufgehaeuse: turning ring that is shifted off centre to set the
    delivery. Axis = Z, centred."""
    ring = Cylinder(HY.casing_ring_outer, HY.rotor_width) - Cylinder(HY.casing_ring_inner,
                                                                     HY.rotor_width + 2)
    return solid(ring)


# ---- small drive parts --------------------------------------------------

def mitre(stub: float):
    """1:1 bevel gear with a shaft stub of the given length behind it."""
    z, m = HY.mitre_teeth, HY.mitre_module
    back = g.bevel_height(z, z, m)
    return solid(g.bevel(z, z, m, HY.mitre_face)
                 + Pos(0, 0, back - 1) * Cylinder(HY.shaft_diameter / 2, stub + 1, align=MIN))


def input_gear(large: bool):
    z1, z2, m = HY.input_small_teeth, HY.input_large_teeth, HY.mitre_module
    z, zm = (z2, z1) if large else (z1, z2)
    back = g.bevel_height(z, zm, m)
    pump = HY.centre_v - (HY.mid_wall / 2 + 5 + HY.rotor_width) - 15.2  # end of the pump rotor
    length = pump - back if large else 100
    return solid(g.bevel(z, zm, m, HY.mitre_face)
                 + Pos(0, 0, back - 1) * Cylinder(HY.shaft_diameter / 2, length, align=MIN))


def jointed_shaft(length: float):
    """Gelenkwelle on Z = 0..length with a joint ball at both ends."""
    d = HY.shaft_diameter
    s = Pos(0, 0, 25) * Cylinder(d * 0.45, length - 50, align=MIN)
    s += Pos(0, 0, 60) * Cylinder(d * 0.62, min(170, length * 0.45), align=MIN)
    for z, sgn in ((0, 1), (length, -1)):
        s += Pos(0, 0, z) * Sphere(d * 0.62)
        s += Pos(0, 0, z + sgn * 22) * Cylinder(d * 0.75, 34)
    return solid(s)


def handwheel(diameter: float, spokes: int, knob: bool, dish=0.0, shaft=0.0):
    """Hand wheel in the plane Z = 0; hub and shaft run towards +Z."""
    r = diameter / 2 - 11
    s = Pos(0, 0, dish) * Cylinder(24, 34)
    if shaft:
        s += Pos(0, 0, dish) * Cylinder(HY.shaft_diameter / 2, shaft, align=MIN)
    for i in range(spokes):
        a = radians(360 * (i + 0.5) / spokes)
        s += rod((15 * cos(a), 15 * sin(a), dish), (r * cos(a), r * sin(a), 0), 14)
    # rim as a turned octagon ring: robust in the boolean operations
    s += spin([(r + 11 * cos(radians(22.5 + 45 * k)), 11 * sin(radians(22.5 + 45 * k)))
               for k in range(8)])
    if knob:
        s += Pos(r, 0, -70) * Cylinder(10, 70, align=MIN)
    return solid(s)


def gunner_bracket():
    """Column and arm that carry bevels 4 and 5 of the gunner's hand wheel."""
    u, v0, v1, w = HW.gunner_u, HW.gunner_v, HW.bevel5_v, HW.gunner_shaft_w
    base = np.array(RI.support_profile)[:, 1].max()
    box = 42.0
    arm = cyl_v(32, v0 + box - 5, v1 - box + 5, u, w) - cyl_v(24, v0, v1, u, w)
    s = arm + Pos(u, v0, w) * (Box(2 * box, 2 * box, 2 * box) - Box(2 * box - 10, 2 * box - 10,
                                                                   2 * box - 10))
    s += Pos(u, v1, w) * (Box(2 * box, 2 * box, 2 * box) - Box(2 * box - 10, 2 * box - 10,
                                                              2 * box - 10))
    s += Pos(u, v1 - 10, base) * Box(26, 60, w - box - base + 3, align=MIN)
    s += Pos(u, v1 - 10, base) * Box(140, 100, 12, align=MIN)
    r = HY.shaft_diameter / 2 + 1
    s -= cyl_v(r, v0, v1, u, w) + Pos(u, v0, w - 100) * Cylinder(r, 100, align=MIN)
    s -= cyl_u(r, u - 100, u, v1, w)
    return solid(s & _prism(SH.wall_inner_radius - 1))


def chain():
    """Roller chain between the commander's wheel and the upper worm,
    simplified to a band. Turret frame."""
    ou, ov = traverse_origin()
    v0, v1, w = HW.commander_v, ov + TV.worm_offset, TV.upper_worm_w
    r = HW.sprocket_radius
    u = HW.chain_u
    slab = lambda rad: (cyl_u(rad, u - 6, u + 6, v0, w) + cyl_u(rad, u - 6, u + 6, v1, w)  # noqa: E731
                        + Pos(u, (v0 + v1) / 2, w) * Box(12, v1 - v0, 2 * rad))
    return solid(slab(r + 8) - slab(r))


def sprocket():
    n = 14
    r = HW.sprocket_radius
    s = Cylinder(r - 5, 10)
    for i in range(n):
        s += Rot(0, 0, 360 * i / n) * Pos(r - 5.5, 0, 0) * Box(8, 5, 5)
    return solid(s - Cylinder(14.2, 40))


# ---- floor --------------------------------------------------------------

def turret_floor():
    r, t, w = FL.diameter / 2, FL.plate, FL.top_w
    s = Pos(0, 0, w - t) * Cylinder(r, t, align=MIN)
    s += Pos(0, 0, w - FL.rim_height) * (Cylinder(r, FL.rim_height, align=MIN)
                                         - Cylinder(r - 6, FL.rim_height, align=MIN))
    c = FL.centre_radius
    s += Pos(0, 0, w - FL.centre_rim) * Cylinder(c + 6, FL.centre_rim, align=MIN)
    # the ribs taper to the height of the rim, clear of the floor beams of the hull
    ends = [(c + 4, w - 1), (c + 4, w - FL.rib_height), (FL.rib_taper_radius - 50, w - FL.rib_height),
            (FL.rib_taper_radius, w - FL.rim_height), (r - 4, w - FL.rim_height), (r - 4, w - 1)]
    for i in range(6):
        s += Rot(0, 0, 30 + 60 * i) * side(ends, -4, 4)
    return solid(s - Cylinder(c, 5000))


def _tube(points, d):
    s = rod(points[0], points[1], d)
    for a, b in zip(points[1:], points[2:]):
        s = s + Pos(*a) * Sphere(d / 2) + rod(a, b, d)
    return s


def floor_leg(which: str):
    """Tubes that hang the floor on the turret. left / rear / front."""
    w0, d, r0 = FL.top_w, FL.leg_diameter, FL.leg_foot_radius
    ang = {"left": 90.0, "rear": 210.0, "front": -30.0}[which]
    a = radians(ang)
    base = np.array(RI.support_profile)[:, 1].max()
    at = lambda r, w: (r * cos(a), r * sin(a), w)  # noqa: E731
    foot = Rot(0, 0, ang) * Pos(r0, 0, w0) * Box(60, 150, 14, align=MIN)
    if which == "front":  # ends under the sleeve of the cross tube
        top = w0 + FL.leg_height_right
        head = (EL.beam_u, r0 * sin(a) - 35, top)
        s = _tube([at(r0, w0 + 5), at(r0, w0 + 180), (head[0], head[1], top - 120),
                   (head[0], head[1], top - 4)], d)
        s += Pos(head[0], head[1], top - 14) * Box(110, 130, 14, align=MIN)
        s += Pos(head[0], head[1], top - 1) * Box(70, 110, 45, align=MIN)
        s -= cyl_v(EL.beam_sleeve_diameter / 2, -700, 300, EL.beam_u, EL.beam_w)
    else:
        rt = 868
        s = _tube([at(r0, w0 + 5), at(r0, w0 + 160), at(rt, -160), at(rt, base + 3)], d)
        s += Rot(0, 0, ang) * Pos((rt + 1030) / 2, 0, base + 0.2) * Box(1030 - rt, 40, 7, align=MIN)
        s &= Pos(0, 0, base + 7.2) * Box(BIG, BIG, BIG, align=(Align.CENTER, Align.CENTER, Align.MAX))
        s -= _ring_bolt_heads()
    return solid(s + foot)


# ---- gun (local frame: s along -u from the muzzle brake tip; the parts are
# modelled in the trunnion frame) -------------------------------------------

def _s(s: float) -> float:
    """u' of a point s behind the tip of the muzzle brake."""
    return GU.tip_u - TR.u - s


def _bore_profile():
    """(s, radius) of bore and chamber from the muzzle to the breech face."""
    s0, s1 = MB.length - MB.barrel_seat, MB.length - MB.barrel_seat + GU.inner_tube_length
    c = GU.chamber_length
    return [(s0 - 5, 44), (s1 - c, 44), (s1 - c + GU.chamber_shoulder / 2, GU.calibre / 2 + 1),
            (s1 - c + GU.chamber_shoulder, GU.chamber_front_diameter / 2),
            (s1 + 1, GU.chamber_rear_diameter / 2)]


def _on_gun(profile):
    return lathe_u([(_s(s), r) for s, r in profile])


def gun_tube():
    """Seelenrohr with bore and chamber (rifling not modelled)."""
    s0 = MB.length - MB.barrel_seat
    s1 = s0 + GU.inner_tube_length
    j0 = _jacket_front()
    rb = GU.jacket_bore / 2 - 0.2
    out = [(s0, 0), (s0, 60), (MB.length, 60), (MB.length, GU.muzzle_diameter / 2),
           (j0, GU.thin_rear_diameter / 2), (j0 + 40, rb), (s1, rb), (s1, 0)]
    bore = _bore_profile()
    return solid(_on_gun(out) - _on_gun([(bore[0][0], 0)] + bore + [(bore[-1][0], 0)]))


def _breech_rear() -> float:
    return MB.length - MB.barrel_seat + GU.tube_length


def _jacket_front() -> float:
    # the jacket ends at the breech face of the inner tube
    return MB.length - MB.barrel_seat + GU.inner_tube_length - GU.jacket_length


def gun_jacket():
    """Mantelrohr: slides in the two bushings of the cradle."""
    s0 = _jacket_front()
    s1 = s0 + GU.jacket_length
    a, b = s0 + GU.jacket_cone, s0 + GU.jacket_cone + GU.jacket_ring_length
    rb, r = GU.jacket_bore / 2, GU.jacket_diameter / 2
    out = [(s0, 60), (s0, GU.jacket_front_diameter / 2), (a, GU.jacket_ring / 2),
           (b, GU.jacket_ring / 2), (b, r), (s1, r), (s1, 60)]
    core = [(s0 - 1, 0), (s0 - 1, GU.thin_rear_diameter / 2 + 0.2),
            (s0, GU.thin_rear_diameter / 2 + 0.2), (s0 + 40, rb), (s1 + 1, rb), (s1 + 1, 0)]
    return solid(_on_gun(out) - _on_gun(core))


def _wedge_box(gap=0.0):
    s = MB.length - MB.barrel_seat + GU.inner_tube_length
    return _s(s) - BR.wedge_thickness / 2 - 0.5, BR.wedge_thickness - 2 * gap


def breech_ring():
    """Breech ring with the vertical wedge way and the lugs of the recoil gear."""
    s1 = _breech_rear()
    u1, u0 = _s(s1 - BR.length), _s(s1)
    h, c = BR.height / 2, BR.rear_chamfer
    s = side([(u1, -h), (u1, h), (u0 + 2 * c, h), (u0, h - c), (u0, c - h), (u0 + 2 * c, -h)],
             -BR.width / 2, BR.width / 2)
    face = MB.length - MB.barrel_seat + GU.inner_tube_length
    s -= _on_gun([(0, 0), (0, GU.jacket_diameter / 2 + 0.2), (face, GU.jacket_diameter / 2 + 0.2),
                  (face, 0)])
    uw, t = _wedge_box()
    s -= Pos(uw, 0, 0) * Box(t, BR.wedge_width, 1000)
    s -= cyl_u(BR.loading_radius, u0 - 10, uw)
    s -= side([(u0 - 5, 0), (uw, 0), (uw, 400), (u0 - 5, 400)], -BR.loading_radius,
              BR.loading_radius)
    for sg in (-1, 1):  # lugs for the piston rods
        s += Pos(u1 - 39, sg * (BR.width / 2 + 27), CR.cylinder_w) * Box(70, 60, 64)
        s -= cyl_u(CR.rod_diameter / 2 + 0.2, u1 - 80, u1, sg * CR.cylinder_v, CR.cylinder_w)
    return solid(s)


def breech_block():
    """Vertical wedge, closed position."""
    uw, t = _wedge_box(0.5)
    s = Pos(uw, 0, 0) * Box(t, BR.wedge_width - 1, BR.height - 6)
    return solid(s - (Pos(uw - t / 2, 0, BR.loading_radius + 60) * Box(40, 2 * BR.loading_radius,
                                                                      120)))


def muzzle_brake():
    r0, r1, rm, r2 = (d / 2 for d in (MB.front_face_diameter, MB.front_diameter, MB.max_diameter,
                                      MB.rear_diameter))
    ch = (r1 - r0) * tan(radians(30))
    sm, le, st = MB.max_s, MB.length, MB.rear_straight
    out = [(0, 0), (0, r0), (ch, r1), (sm - 70, r1), (sm - 28, rm - 6), (sm, rm), (sm + 30, rm - 6),
           (sm + 90, r1 - 12), (le - st, r2), (le, r2), (le, 0)]
    s = _on_gun(out)
    seat = le - MB.barrel_seat
    s -= _on_gun([(-1, 0), (-1, MB.baffle_bore / 2), (le + 1, MB.baffle_bore / 2), (le + 1, 0)])
    s -= _on_gun([(seat, 0), (seat, 60.2), (le + 1, 60.2), (le + 1, 0)])
    rc = MB.chamber_bore / 2
    for c, ln in ((MB.window1_s, MB.window_length), (MB.window2_s, MB.window2_length)):
        s -= _on_gun([(c - ln / 2, 0), (c - ln / 2, rc), (c + ln / 2, rc), (c + ln / 2, 0)])
        win = Pos(_s(c), 0, 0) * Box(ln, 400, MB.window_height)
        win = fillet(win.edges().filter_by(Axis.Y), 15)
        s -= win
    return solid(s)


# ---- mantlet and cradle (trunnion frame) --------------------------------

def mantlet():
    h, m = MA.half_height, MA
    wing = [(m.wing_rear, -h), (m.edge_u, -h), (m.face_u, 45 - h), (m.face_u, h - 45),
            (m.edge_u, h), (m.wing_rear, h)]
    s = side(wing, -m.right, m.left)
    v0, v1 = -(CH.right_face - m.end_gap), CH.left_face - m.end_gap
    body = [(m.body_rear_low - 22, -170), (m.body_rear_low, -h), (m.edge_u, -h), (m.edge_u, h), (m.body_rear, h),
            (100, 170)]
    s += side(body, v0, v1)
    b, bh = m.boss_u, m.boss_half_height
    boss = side([(150, -h), (m.edge_u, -h), (m.face_u, 20 - h), (b, -bh), (b, bh),
                 (m.face_u, h - 20), (m.edge_u, h), (150, h)], -600, 600)
    bw = m.boss_half_width
    boss &= plan([(150, -bw - 130), (m.face_u - 30, -bw - 130), (b, -bw), (b, bw),
                  (m.face_u - 30, bw + 130), (150, bw + 130)], -400, 400)
    s += boss
    band = side([(m.drum_rear, -400), (130, -400), (130, 400), (m.drum_rear, 400)], v0, v1)
    s += cyl_v(m.seal_radius, v0, v1) & band
    room = cyl_v(m.cavity_radius, v0 + m.end_wall, v1 - m.end_wall)
    s -= room & side([(-300, -400), (m.cavity_front, -400), (m.cavity_front, 400), (-300, 400)],
                     -1000, 1000)
    from .interior import pockets               # room for the sight and the machine gun
    s -= pockets()
    s -= cyl_u(CR.sleeve_outer / 2 + 0.5, -400, 600)
    s -= cyl_u(m.mg_hole / 2, -400, 600, m.mg_v, m.mg_w)
    for d in (-1, 1):
        ends = [-400, *(m.sight_hole_rear + x for x in m.sight_hole_fronts[:-1]), 600]
        for r, a, b in zip(m.sight_hole_radii, ends, ends[1:]):
            s -= cyl_u(r, a, b, m.sight_v + d * m.sight_spacing / 2, m.mg_w)
    for sg, v in ((1, v1), (-1, v0)):  # spherical seats of the trunnion bushings
        c = v - sg * TR.bush_width / 2
        s -= Pos(0, c, 0) * Sphere(TR.bush_sphere_radius + 0.2)
        s -= cyl_v(TR.journal_diameter / 2 + 12, v - 80 if sg > 0 else v - 10,
                   v + 10 if sg > 0 else v + 80)
    return solid(s)


def trunnion_bush():
    """Spherical bronze bushing. Centre at origin, bore on v."""
    s = Sphere(TR.bush_sphere_radius) & Box(300, TR.bush_width, 300)
    return solid(s - cyl_v(TR.journal_diameter / 2 + 0.2, -100, 100))


def sleeve_tube():
    """Schutzrohr in front of the mantlet, with its flange bolts."""
    u0, u1 = MA.boss_u + 0.2, SL.end_u
    r, ri, rf, rc = (d / 2 for d in (SL.outer_diameter, SL.inner_diameter, SL.flange_diameter,
                                     SL.collar_diameter))
    ri = max(ri, CR.sleeve_outer / 2 + 0.5)
    s = lathe_u([(u0, ri), (u0, rf), (u0 + SL.flange_length, rf), (u0 + SL.flange_length, rc),
                 (u0 + SL.collar_length, rc), (u0 + SL.collar_length + 20, r), (u1 - 40, r),
                 (u1, r - 22), (u1, ri)])
    for i in range(SL.bolts):
        a = radians(30 + 360 * i / SL.bolts)
        v, w = SL.bolt_circle / 2 * cos(a), SL.bolt_circle / 2 * sin(a)
        hexa = extrude(Plane((u0 + SL.flange_length - 1, v, w), z_dir=(1, 0, 0))
                       * RegularPolygon(24, 6), 26)
        tip = Solid.make_cone(22, 1, 26, Plane((u0 + SL.flange_length + 24, v, w),
                                               z_dir=(1, 0, 0)))
        s += hexa + tip
    return solid(s)


def cradle():
    """Welded cradle: gun sleeve, two plates and thin webs."""
    ro, ri = CR.sleeve_outer / 2, CR.bush_outer / 2 + 0.2
    u_rear, t = CR.rear_plate_u, CR.plate_thickness
    u_front = _s(CR.bush1_s) + CR.bush_length / 2 + 10  # carries the front bushing too
    hw, hh, fh, wb = CR.half_width, CR.rear_half_height, CR.front_half_height, CR.web
    u_f, wl = MA.cavity_front - 0.5, CR.web_bottom
    s = Pos(u_rear + t / 2, 0, 0) * Box(t, 2 * hw, 2 * hh)
    s += Pos(u_f - t / 2, 0, 0) * Box(t, 2 * hw, 2 * fh)
    s += cyl_u(ro, u_rear + 1, u_front)
    for sg in (-1, 1):
        s += side([(u_rear + 5, wl), (u_f - 5, wl), (u_f - 5, 60), (u_rear + 5, 60)],
                  *sorted((sg * hw, sg * (hw - wb))))
        s += Pos((u_rear + u_f) / 2, sg * (hw + 105) / 2, wl + wb / 2) \
            * Box(u_f - u_rear - 10, hw - 105, wb)
        s -= cyl_u(CR.cylinder_diameter / 2 + 0.3, u_rear - 5, u_f + 5,
                   sg * CR.cylinder_v, CR.cylinder_w)
    s -= cyl_u(ri, u_rear - 5, u_front + 5)
    return solid(s)


def gun_bush():
    """Bronze bushing of the cradle. Centre at origin, axis on u."""
    length = CR.bush_length
    s = cyl_u(CR.bush_outer / 2, -length / 2, length / 2)
    return solid(s - cyl_u(CR.bush_bore / 2 + 0.3, -length, length))


def recoil_cylinder():
    """Recoil brake (right) or recuperator (left). Rear face at u = 0."""
    length = _cylinder_length()
    r = CR.cylinder_diameter / 2
    s = cyl_u(r, 0, length)
    return solid(s - cyl_u(r - 10, 24, length - 20) - cyl_u(CR.rod_diameter / 2 + 0.3, -30, 30))


def recoil_rod():
    """Piston rod from the breech lug into the cylinder (moves with the gun).
    Origin at the lug, rod towards +u."""
    end = _lug_gap() + _cylinder_length() - 20.5
    assert end - 24 - 24 - _lug_gap() > GU.recoil_max, "the cylinder is too short for the recoil"
    s = cyl_u(CR.rod_diameter / 2, -60, end)
    return solid(s + cyl_u(CR.cylinder_diameter / 2 - 10.4, end - 24, end))


def _cylinder_length() -> float:
    """The cylinders pass the front plate and end at the back of the mantlet."""
    return MA.cavity_front - 2 - CR.rear_plate_u


def _lug_gap() -> float:
    """Distance from the lug face on the breech to the rear plate, gun run out."""
    return CR.rear_plate_u - (_s(_breech_rear() - BR.length) - 4)


def elevation_sector():
    """Zahnbogen on the right side of the cradle (trunnion frame)."""
    rs, _, m, zs = _elevation_gear()
    ang = pinion_direction()
    a0 = ang - EL.max - EL.sector_margin
    a1 = ang - EL.min + EL.sector_margin
    pitch = 360 / zs
    r_root, r_tip = rs - 1.25 * m, rs + m
    pts = []
    n0, n1 = int(np.ceil((a0 - ang) / pitch)), int(np.floor((a1 - ang) / pitch))
    rb = rs * cos(g.ALPHA)
    half = (pi * m / 2 - 0.15) / (2 * rs)
    inv = lambda a: tan(a) - a  # noqa: E731
    for k in range(n0, n1 + 1):
        c = radians(ang + k * pitch)
        rads = np.linspace(max(r_root, rb), r_tip, 5)
        hw = [half + inv(g.ALPHA) - inv(acos(min(1, rb / q))) for q in rads]
        rads = [r_root] + list(rads)
        hw = [hw[0]] + hw
        pts += [(q * cos(c - h), q * sin(c - h)) for q, h in zip(rads, hw)]
        pts += [(q * cos(c + h), q * sin(c + h)) for q, h in zip(rads[::-1], hw[::-1])]
    ri = rs - EL.sector_depth
    inner = [(ri * cos(radians(a)), ri * sin(radians(a))) for a in np.linspace(a1, a0, 24)]
    v0, v1 = EL.pinion_v0 + 4, EL.pinion_v1 - 4
    s = side(pts + inner, v0, v1)
    # web from the cradle side plate to the toothed arc
    web = [(-400, CR.web_bottom + 5), (-300, 40), (-520, 40)]
    web += [((ri + 8) * cos(radians(a)), (ri + 8) * sin(radians(a)))
            for a in np.linspace(a0 + 1, a1 - 6, 12)]
    s += side(web, v0, v0 + 14)
    for u in (-360, -430, -500):  # distance pieces to the cradle
        s += cyl_v(22, v0 + 5, -CR.half_width - 0.2, u, -20)
    return solid(s)


def balance_arm():
    """Arm fixed to the mantlet, end pin 560 mm behind the trunnions."""
    a = BA.lower_arm
    s = side([(MA.cavity_front - 1, -60), (MA.cavity_front - 1, 60), (-200, 60), (-a, 24),
              (-a, -24), (-200, -60)], BA.v - 9, BA.v + 9)
    s += cyl_v(26, BA.v - 9, BA.v + 9, -a, 0)
    return solid(s - cyl_v(11, -900, 900, -a, 0))


def balance_link():
    """Link of 180 mm along +X, eyes at 0 and at the end. Pins included."""
    le = BA.link
    s = side([(0, -16), (le, -16), (le, 16), (0, 16)], -27, -11)
    for x in (0, le):
        s += cyl_v(26, -27, -11, x, 0) + cyl_v(10.8, -27, 10, x, 0)
    return solid(s)


def balance_roof_arm():
    """Arm of 360 mm along +X that turns about the roof bearing at 0."""
    le = BA.roof_arm
    s = side([(0, -26), (le, -18), (le, 18), (0, 26)], -9, 9)
    s += cyl_v(32, -9, 9) + cyl_v(26, -9, 9, le, 0)
    return solid(s - cyl_v(11, -50, 50, le, 0) + cyl_v(16, -40, 20))


def balance_bracket():
    """Bearing of the balance arm under the roof (turret frame)."""
    u, w = BA.pivot_u, BA.pivot_w
    lo_ = lambda x: roof_top(x) - SH.roof_thickness / cos(radians(SH.roof_slope))  # noqa: E731
    s = side([(u - 45, w), (u + 45, w), (u + 55, lo_(u + 55)), (u - 55, lo_(u - 55))],
             BA.v - 40, BA.v - 14)
    s += cyl_v(34, BA.v - 40, BA.v - 14, u, w)
    return solid(s - cyl_v(16.3, -900, 900, u, w))


# ---- elevation gear -----------------------------------------------------

def pinion_direction() -> float:
    """Angle (deg, u to w) from the trunnion axis to the elevation pinion."""
    return degrees(atan2(EL.pinion_w - TR.w, EL.pinion_u - TR.u)) % 360


def _elevation_gear():
    """Pitch radius of sector and pinion, module and (virtual) sector teeth."""
    a = hypot(EL.pinion_u - TR.u, EL.pinion_w - TR.w)
    rp = EL.module * EL.pinion_teeth / 2
    return a - rp, rp, EL.module, 2 * (a - rp) / EL.module


def _worm_foot():
    """Point of the elevation worm axis next to the wheel, and its direction.

    The worm axis passes the wheel at the centre distance and cuts the hand
    wheel shaft, which runs inside the cross tube."""
    a = (EL.worm_module * EL.wheel_teeth + EL.worm_diameter) / 2
    b, p = np.array([EL.beam_u, EL.beam_w]), np.array([EL.pinion_u, EL.pinion_w])
    d = p - b
    dist = np.linalg.norm(d)
    ang = atan2(d[1], d[0]) - np.arcsin(a / dist)
    t = np.array([cos(ang), sin(ang)])
    return b + t * (d @ t), t, b


def bock():
    """Plate that carries the elevation gear, standing on the turret ring."""
    pt, t = EL.bock_v, EL.bock_plate
    u0, u1, w0, w1 = EL.bock_u0, EL.bock_u1, EL.bock_bottom, EL.bock_top
    pts = [(u0, w1), (u0, -115), (500, -180), (580, w0), (660, w0), (u1 + 35, -210),
           (u1 + 35, -165), (u1, -60), (u1, w1)]
    s = side(pts, pt - t, pt) - cyl_v(EL.bock_hole / 2, -900, 0, EL.pinion_u, EL.pinion_w)
    base = np.array(RI.support_profile)[:, 1].max()
    top = side([(u0, w1 - t), (u1, w1 - t), (u1, w1), (u0, w1)], pt - 330, pt - t + 1)
    foot = side([(u0, base + 0.2), (u1, base + 0.2), (u1, w1 - 2), (u0, w1 - 2)], pt - 420, pt - 290)
    s += (top + foot) - Cylinder(np.array(RI.support_profile)[:, 0].min() + 12, 1000) \
        + (top & Cylinder(1000, 1000))
    s -= _ring_bolt_heads()
    s = s & fuse(_prism(SH.wall_inner_radius - 1), _prism(SH.wall_inner_radius - 1).moved(
        Location((0, 0, -600))))
    return solid(s)


def elevation_housing():
    f, t, _ = _worm_foot()
    p = (EL.pinion_u, EL.pinion_w)
    vw = EL.wheel_v
    rw = EL.worm_module * EL.wheel_teeth / 2 + EL.worm_module
    q = lambda k: (f[0] + t[0] * k, vw, f[1] + t[1] * k)  # noqa: E731
    out = cyl_v(rw + 14, EL.bock_v + 0.2, vw + 40, *p)
    out += cyl_v(40, vw, EL.pinion_v0 - 6, *p)
    out += rod(q(-62), q(70), 90)
    room = cyl_v(rw + 4, EL.bock_v - 10, vw + 28, *p) + cyl_v(28.5, -600, 0, *p)
    room += rod(q(-90), q(58), 68)
    return solid(out - room)


def elevation_pinion():
    """Pinion, shaft and slip-clutch hub. Axis = Z, wheel centre at Z = 0."""
    d0, d1 = EL.pinion_v0 - EL.wheel_v, EL.pinion_v1 - EL.wheel_v
    s = Pos(0, 0, d0) * g.spur(EL.pinion_teeth, EL.module, 0, d1 - d0, thinning=0.15)
    s += Pos(0, 0, -34) * Cylinder(28, d1 + 34 + 6, align=MIN)
    return solid(s)


def elevation_wheel():
    z, m = EL.wheel_teeth, EL.worm_module
    s = g.worm_wheel(z, m, EL.worm_starts, EL.worm_diameter, 40)
    return solid(s - Cylinder(28.3, 100))


def elevation_worm():
    """Worm on Z, worm centre at 0; the shaft carries bevel towards -Z."""
    f, _, b = _worm_foot()
    dist = float(np.linalg.norm(f - b))
    z, m = HY.mitre_teeth, HY.mitre_module
    s = g.worm(EL.worm_starts, EL.worm_module, EL.worm_diameter, 84)
    s += Pos(0, 0, -dist + z * m / 2 - 1) * Cylinder(13, dist - z * m / 2 + 57, align=MIN)
    s += Pos(0, 0, -dist) * g.bevel(z, z, m, HY.mitre_face)
    return solid(s)


def cross_tube():
    """Bruecke: tube under the gun with the elevation shaft inside."""
    u, w = EL.beam_u, EL.beam_w
    v0, v1 = EL.bock_v + 0.2, EL.beam_end_v
    f, t, _ = _worm_foot()
    s = cyl_v(EL.beam_diameter / 2, v0 + 10, v1, u, w)
    s += cyl_v(EL.beam_sleeve_diameter / 2, v0, v0 + 270, u, w)
    s -= cyl_v(EL.beam_diameter / 2 - 6, v0 - 1, v1 - 12, u, w)
    s -= cyl_v(EL.beam_sleeve_diameter / 2 - 10, v0 - 1, v0 + 255, u, w)
    s -= cyl_v(HY.shaft_diameter / 2 + 1, 0, 400, u, w)
    vw = EL.wheel_v
    s -= rod((u, vw, w), (u + t[0] * 200, vw, w + t[1] * 200), 96)
    return solid(s)


def elevation_handwheel():
    """Wheel, long shaft and bevel gear. Frame: axis = Z, bevel apex at 0,
    the wheel at +Z."""
    z, m = HY.mitre_teeth, HY.mitre_module
    back = z * m / 2
    length = HW.elevation_v - EL.wheel_v
    s = g.bevel(z, z, m, HY.mitre_face) + Pos(0, 0, back - 1) * Cylinder(
        HY.shaft_diameter / 2, length - back, align=MIN)
    wheel = handwheel(HW.elevation_diameter, 4, True, dish=30)
    s += Pos(0, 0, length) * Rot(180, 0, 0) * wheel
    return solid(s)


# ---- kinematics ---------------------------------------------------------

@dataclass(frozen=True)
class State:
    traverse: float = 0.0   # turret to the left, deg
    elevation: float = 0.0  # muzzle up, deg
    recoil: float = 0.0     # gun back, mm
    hand: float = 0.0       # part of the traverse made by hand, deg


def pinion_ratio() -> float:
    return RI.teeth / TV.pinion_teeth


def worm_ratio() -> float:
    return TV.wheel_teeth / TV.worm_starts


def hand_deg_per_turn() -> float:
    """Traverse for one turn of the gunner's (or commander's) hand wheel."""
    return 360 / worm_ratio() / 2 / pinion_ratio()


def elevation_deg_per_turn() -> float:
    rs, rp, _, _ = _elevation_gear()
    return 360 * EL.worm_starts / EL.wheel_teeth * rp / rs


def motor_rpm(traverse_speed: float) -> float:
    """Speed of the oil motor for a traverse speed in deg/s."""
    return traverse_speed / 360 * 60 * pinion_ratio() * 2 * worm_ratio()


JOINTS = {
    "turret": "axis +Z (vehicle) at placement.axis_x; everything except the hull group",
    "pinion_shaft": "axis +w: -(ring teeth / pinion teeth) x traverse, relative to the turret",
    "sun_wheel_upper": "axis +w: 2 x pinion angle x share moved by hand",
    "sun_wheel_lower": "axis +w: 2 x pinion angle x share moved by oil",
    "worms": "wheel teeth / worm starts x wheel angle",
    "gun": "axis -v at the trunnions: elevation; recoil slides the recoil group along -u'",
    "elevation_pinion": "axis -v... : -(sector radius / pinion radius) x elevation",
    "elevation_worm": "wheel teeth / worm starts x pinion angle, hand wheel 1:1",
}


def _screw(m: np.ndarray, deg: float) -> np.ndarray:
    return m @ rz(deg)


def _worm_phase(m_worm: np.ndarray, m_wheel: np.ndarray, z: int, starts: int) -> float:
    """Turn of the worm about its axis (deg) that puts a thread crest in the
    tooth gap of the wheel, for the wheel position in m_wheel."""
    c, axis = m_worm[:3, 3], m_worm[:3, 2]
    o, wz = m_wheel[:3, 3], m_wheel[:3, 2]
    to = c - o
    to = to - wz * (to @ wz)
    to /= np.linalg.norm(to)
    x = m_wheel[:3, :3].T @ to
    contact = degrees(atan2(x[1], x[0]))       # wheel angle that faces the worm
    gap = 180.0 / z                            # tooth gap centre
    offset = (gap - contact) % (360.0 / z)     # next gap, wheel deg
    # wheel deg to a shift along the worm: positive wheel turn moves the rim along wz x to
    along = np.cross(wz, to) @ axis
    pitch_deg = offset * z / 360.0             # in tooth pitches
    face = m_worm[:3, :3].T @ (-to)
    facing = degrees(atan2(face[1], face[0]))  # worm side that faces the wheel
    return facing - along * pitch_deg * 360.0 / starts


def _worm_sign(m_worm, m_wheel) -> float:
    """Sign of worm turn for a positive wheel turn (right-hand worm)."""
    c, axis = m_worm[:3, 3], m_worm[:3, 2]
    o, wz = m_wheel[:3, 3], m_wheel[:3, 2]
    to = c - o
    # turning the worm by +a moves the threads by -lead*a/360 along its axis
    return -float(np.sign(np.cross(wz, to) @ axis))


def _gear_phase(z1, a1, dir12, z2, ratio_sign=-1):
    """Angle of gear 2 so that one of its gaps faces a tooth of gear 1.

    a1 = angle of gear 1 (a tooth points there), dir12 = direction from gear 1
    to gear 2, both measured in one plane with one sense."""
    lag = (a1 - dir12 + 180.0 / z1) % (360.0 / z1) - 180.0 / z1
    return dir12 + 180.0 + 180.0 / z2 + ratio_sign * lag * z1 / z2


def balance_state(elevation: float):
    """Angles (deg, u to w) of link and roof arm for a gun elevation."""
    e = radians(elevation)
    a = np.array([TR.u - BA.lower_arm * cos(e), TR.w - BA.lower_arm * sin(e)])
    q = np.array([BA.pivot_u, BA.pivot_w])
    d = np.linalg.norm(a - q)
    l1, l2 = BA.link, BA.roof_arm
    x = (l1**2 - l2**2 + d**2) / (2 * d)
    h = sqrt(max(l1**2 - x**2, 0.0))
    ex = (q - a) / d
    # the joint stands above and behind the line from arm end to roof bearing
    best = a + ex * x + h * np.array([-ex[1], ex[0]])
    link = degrees(atan2(*(best - a)[::-1]))
    roof = degrees(atan2(*(best - q)[::-1]))
    return a, best, link, roof


def side_frame(u, v, w, deg=0.0) -> np.ndarray:
    """Local X along the direction `deg` in the (u, w) plane, local Y = v... for
    parts drawn with `side` around their own origin."""
    return trans(u, v, w) @ elev(deg)


def assembly(st: State = State()) -> list[tuple[str, str, np.ndarray, str]]:
    """All instances as (name, part, 4x4 in the vehicle frame, group)."""
    out: list[tuple[str, str, np.ndarray, str]] = []
    z0 = PL.hull_deck_z + PL.bottom_gap
    base = trans(PL.axis_x, 0, z0)
    tur = base @ rz(st.traverse)
    ident = np.eye(4)

    def add(name, part, m=ident, group="turret"):
        out.append((name, part, (base if group == "hull" else tur) @ m, group))

    # hull side of the ring
    for p in ("hull_seat", "toothed_ring", "inner_race", "ring_seal", "water_tube"):
        add(p, p, group="hull")
    low = -SE.thickness - SE.deck_thickness
    for i in range(RI.hull_bolts):
        m = rz(360 * i / RI.hull_bolts) @ trans(RI.hull_bolt_circle / 2, 0, low) \
            @ mat((0, 0, 0), (0, 0, -1))
        add(f"hull_bolt_{i + 1:02d}", "hull_bolt", m, "hull")
    # turret side
    for p in ("turret_wall", "front_plate", "crossbeam", "roof", "cheek_left", "cheek_right",
              "trunnion_left", "trunnion_right", "cupola", "cupola_hatch", "loader_hatch",
              "escape_hatch", "pistol_plug", "support_ring", "outer_race", "turret_floor",
              "floor_leg_left", "floor_leg_rear", "floor_leg_front", "gunner_bracket", "bock",
              "elevation_housing", "cross_tube", "balance_bracket", "chain"):
        add(p, p)
    for i in range(CU.slits):
        for p in ("vision_block", "vision_glass", "vision_clamp"):
            add(f"cupola_{p}_{i + 1}", p, _slit_frame(i))
    add("aiming_wire", "aiming_wire", _slit_frame(0))
    for left in (True, False):
        where = "left" if left else "right"
        add(f"vision_plug_{where}", f"vision_plug_{where}")
        for p in ("vision_block", "vision_glass", "vision_frame", "vision_cover"):
            add(f"{p}_{where}", p, side_port(left))
    top = max(w for _, w in RI.support_profile)
    for i in range(RI.turret_bolts):
        m = rz(7.5 + 360 * i / RI.turret_bolts) @ trans(RI.turret_bolt_circle / 2, 0, top)
        add(f"turret_bolt_{i + 1:02d}", "turret_bolt", m)
    # balls roll at half the turret angle
    n = RI.balls
    for i in range(n):
        m = rz(-st.traverse / 2 + 360 * i / n) @ trans(RI.ball_circle / 2, 0, RI.ball_w)
        add(f"ball_{i + 1:03d}", "load_ball" if i % 2 == 0 else "spacer_ball", m)

    # ---- traverse gear
    ou, ov = traverse_origin()
    o = trans(ou, ov, 0)
    add("traverse_housing", "traverse_housing", o)
    phi = degrees(atan2(ov, ou))
    # angle of the pinion in the turret: pure rolling in the fixed ring
    pin0 = phi * (1 - pinion_ratio())
    pin = pin0 - pinion_ratio() * st.traverse
    add("pinion_shaft", "pinion_shaft", o @ rz(pin))
    turn = pin - pin0
    share = st.hand / st.traverse if st.traverse else 0.0
    up, lo = 2 * turn * share, 2 * turn * (1 - share)
    mid = o @ trans(0, 0, _wmid())
    zs, zp = TV.sun_teeth, TV.planet_teeth
    # sun gears: gap over the planets' upper tooth, tooth in the planets' lower gap
    up0 = pin0 + 180 / zs
    m_up = mid @ rz(up0 + up)
    m_lo = mid @ rz(pin0 + lo) @ mat((0, 0, 0), (0, 0, -1), (1, 0, 0))
    add("sun_wheel_upper", "sun_wheel", m_up)
    add("sun_wheel_lower", "sun_wheel", m_lo)
    for i in (0, 1):
        # planet: tooth 0 up, axis along the cross of the pinion shaft
        roll = -(up - lo) / 2 * zs / zp
        axis = (1, 0, 0) if i == 0 else (-1, 0, 0)
        m = mid @ rz(pin) @ mat((0, 0, 0), axis, (0, 0, 1)) @ rz(roll)
        add(f"planet_{i + 1}", "planet", m)
    of, wu, wl = TV.worm_offset, TV.upper_worm_w, TV.lower_worm_w
    m = o @ mat((0, of, wu), (1, 0, 0), (0, 0, 1))
    wheel = mid @ trans(0, 0, wu - _wmid()) @ rz(up0 + up)
    ph = _worm_phase(m, wheel @ rz(-up), TV.wheel_teeth, TV.worm_starts)
    w_up = _worm_sign(m, wheel) * worm_ratio() * up
    add("worm_upper", "worm_upper", _screw(m, ph + w_up))
    m = o @ mat((of, 0, wl), (0, -1, 0), (0, 0, 1))
    lo_c = o @ trans(0, 0, wl) @ rz(pin0 + lo) @ mat((0, 0, 0), (0, 0, -1), (1, 0, 0))
    lo_0 = o @ trans(0, 0, wl) @ rz(pin0) @ mat((0, 0, 0), (0, 0, -1), (1, 0, 0))
    ph = _worm_phase(m, lo_0, TV.wheel_teeth, TV.worm_starts)
    w_lo = -_worm_sign(m, lo_c) * worm_ratio() * lo
    add("worm_lower", "worm_lower", _screw(m, ph + w_lo))

    # ---- bevel 3 and the jointed shaft down to the oil motor
    mz = HY.mitre_teeth
    half = 180 / mz
    b3 = np.array(bevel3_apex())
    fw, fh_ = FL.top_w, HY.shaft_height
    add("bevel_3a", "mitre_short", mat(b3, (0, 1, 0), (0, 0, 1)) @ rz(-w_lo))
    add("bevel_3b", "mitre_joint", mat(b3, (0, 0, -1), (0, 1, 0)) @ rz(half + w_lo))
    b2 = np.array([0.0, HY.output_v, fw + fh_])
    add("bevel_2b", "mitre_joint", mat(b2, (0, 0, 1), (0, 1, 0)) @ rz(half - w_lo))
    add("bevel_2a", "mitre_motor", mat(b2, (0, -1, 0), (0, 0, 1)) @ rz(w_lo))
    a, b = joint_ends_power()
    add("power_shaft", "power_shaft", mat(a, b - a) @ rz(-w_lo))
    # ---- oil pump and motor
    c = trans(0, HY.centre_v, fw)
    add("hydraulic_housing", "hydraulic_housing", c)
    ax = c @ mat((0, 0, fh_), (0, 1, 0), (0, 0, 1))
    add("guide_axle", "guide_axle", ax)
    zc = HY.mid_wall / 2 + 5 + HY.rotor_width / 2
    ecc = HY.eccentricity
    for nm, sg, ang in (("pump", -1, 0.0), ("motor", 1, -w_lo)):
        m = ax @ trans(0, 0, sg * zc)
        if sg < 0:
            m = m @ mat((0, 0, 0), (0, 0, -1), (1, 0, 0))
        add(f"{nm}_rotor", "vane_rotor", m @ rz(ang))
        # the casing ring is shifted sideways (u)
        add(f"{nm}_casing", "vane_casing", ax @ trans(0, ecc, sg * zc))
        for i in range(HY.vanes):
            q = m @ rz(ang + 360 / HY.vanes * i)
            loc = np.linalg.inv(ax @ trans(0, 0, sg * zc)) @ q
            d = loc[:2, 0]
            e = ecc * d[1]
            reach = e + sqrt(HY.casing_ring_inner**2 - ecc**2 + e**2)
            add(f"{nm}_vane_{i + 1}", "vane", q @ trans(reach - 0.6, 0, 0))
    k1 = HY.input_small_teeth
    b1 = np.array([0.0, 0.0, fw + fh_])
    add("bevel_1a", "input_gear_large", mat(b1, (0, 1, 0), (0, 0, -1)))
    add("bevel_1b", "input_gear_small", mat(b1, (0, 0, -1), (0, 1, 0)) @ rz(180 / k1))

    # ---- gunner's and commander's hand wheels
    gw = np.array([HW.gunner_u, HW.gunner_v, HW.gunner_shaft_w])
    g5 = np.array([HW.gunner_u, HW.bevel5_v, HW.gunner_shaft_w])
    # signs: bevel 5 output looks along -u and drives the worm shaft (+u axis)
    add("bevel_5b", "mitre_joint_hand", mat(g5, (-1, 0, 0), (0, 0, 1)) @ rz(-w_up))
    add("bevel_4_5_shaft", "hand_cross_shaft", mat(g5, (0, -1, 0), (0, 0, 1)) @ rz(half + w_up))
    a, b = joint_ends_hand()
    add("hand_shaft", "hand_shaft", mat(a, b - a) @ rz(w_up))
    add("gunner_wheel", "gunner_wheel", mat(gw, (0, 0, -1), (0, 1, 0)) @ rz(w_up))
    cv, cw = HW.commander_v, TV.upper_worm_w
    for nm, v in (("sprocket_worm", ov + of), ("sprocket_wheel", cv)):
        add(nm, "sprocket", mat((HW.chain_u, v, cw), (1, 0, 0), (0, 0, 1)) @ rz(w_up))
    add("commander_wheel", "commander_wheel",
        mat((HW.commander_u, cv, cw), (1, 0, 0), (0, 0, 1)) @ rz(w_up))

    # ---- elevating mass
    e = T0 @ elev(st.elevation)
    for p in ("mantlet", "sleeve_tube", "cradle", "elevation_sector", "balance_arm"):
        add(p, p, e, "elevating")
    for nm, s in (("gun_bush_front", CR.bush1_s), ("gun_bush_rear", CR.bush2_s)):
        add(nm, "gun_bush", e @ trans(_s(s)), "elevating")
    for nm, sg in (("recuperator", 1), ("recoil_brake", -1)):
        add(nm, "recoil_cylinder", e @ trans(CR.rear_plate_u, sg * CR.cylinder_v, CR.cylinder_w),
            "elevating")
    for nm, v in (("bush_left", CH.left_face - MA.end_gap - TR.bush_width / 2),
                  ("bush_right", -(CH.right_face - MA.end_gap - TR.bush_width / 2))):
        add(f"trunnion_{nm}", "trunnion_bush", e @ trans(0, v, 0), "elevating")
    r = e @ trans(-st.recoil)
    for p in ("gun_tube", "gun_jacket", "breech_ring", "breech_block", "muzzle_brake"):
        add(p, p, r, "recoiling")
    lug = _s(_breech_rear() - BR.length) - 4
    for nm, sg in (("rod_left", 1), ("rod_right", -1)):
        add(nm, "recoil_rod", r @ trans(lug, sg * CR.cylinder_v, CR.cylinder_w), "recoiling")

    # ---- elevation drive
    rs, rp, _, _ = _elevation_gear()
    ang = pinion_direction()
    gear = -rs / rp * st.elevation
    p = (EL.pinion_u, EL.wheel_v, EL.pinion_w)
    # local X = u, local Y = w, local Z = -v would point outboard; the pinion
    # stands towards +v, so use Z = +v and count angles the other way round
    pin_m = mat(p, (0, 1, 0), (1, 0, 0))
    pa = ang + 180 + 180 / EL.pinion_teeth + gear
    m_pin = pin_m @ rz(-pa)
    add("elevation_pinion", "elevation_pinion", m_pin)
    add("elevation_wheel", "elevation_wheel", m_pin)
    f, t, b = _worm_foot()
    m = mat((f[0], EL.wheel_v, f[1]), (t[0], 0, t[1]), (0, 1, 0))
    m0 = pin_m @ rz(-(pa - gear))
    ph = _worm_phase(m, m0, EL.wheel_teeth, EL.worm_starts)
    we = _worm_sign(m, m0) * EL.wheel_teeth / EL.worm_starts * -gear
    add("elevation_worm", "elevation_worm", _screw(m, ph + we))
    # hand wheel shaft: its bevel meshes with the one on the worm shaft
    hx = np.array([t[0], 0, t[1]])
    hm = mat((b[0], EL.wheel_v, b[1]), (0, 1, 0), hx)
    # tooth of the worm bevel nearest to +v
    lag = (ph + we + 180 / mz) % (360 / mz) - 180 / mz
    add("elevation_handwheel", "elevation_handwheel", hm @ rz(half - lag))

    # ---- balance linkage
    a, _, link, roof_a = balance_state(st.elevation)
    add("balance_link", "balance_link", side_frame(a[0], BA.v, a[1], link))
    add("balance_roof_arm", "balance_roof_arm", side_frame(BA.pivot_u, BA.v, BA.pivot_w, roof_a))
    return out


def bevel3_apex():
    ou, ov = traverse_origin()
    back = HY.mitre_teeth * HY.mitre_module / 2
    return ou + TV.worm_offset, ov + LOWER_WORM[0] - back - 22, TV.lower_worm_w


JOINT_STUB = 48.0
JOINT_BALL = 18.0  # the shaft ends stop short of the joint centre


def joint_ends_power():
    back = HY.mitre_teeth * HY.mitre_module / 2 + JOINT_STUB
    b3 = np.array(bevel3_apex()) + (0, 0, -back)
    b2 = np.array([0.0, HY.output_v, FL.top_w + HY.shaft_height + back])
    return b2, b3


def joint_ends_hand():
    ou, ov = traverse_origin()
    back = HY.mitre_teeth * HY.mitre_module / 2 + JOINT_STUB
    a = np.array([ou + UPPER_WORM[1] + 40, ov + TV.worm_offset, TV.upper_worm_w])
    b = np.array([HW.gunner_u - back, HW.bevel5_v, HW.gunner_shaft_w])
    return a, b


def hand_cross_shaft():
    """Shaft with bevel 5 (apex at 0) and bevel 4 at the other end. Axis = Z."""
    z, m = HY.mitre_teeth, HY.mitre_module
    length = HW.bevel5_v - HW.gunner_v
    b = z * m / 2
    s = g.bevel(z, z, m, HY.mitre_face) + Pos(0, 0, length) * Rot(180, 0, 0) \
        * g.bevel(z, z, m, HY.mitre_face)
    s += Pos(0, 0, b - 1) * Cylinder(HY.shaft_diameter / 2, length - 2 * b + 2, align=MIN)
    return solid(s)


def gunner_wheel():
    """Bevel 4 (apex at 0), shaft and wheel on +Z (down in the turret)."""
    z, m = HY.mitre_teeth, HY.mitre_module
    drop = HW.gunner_shaft_w - HW.gunner_wheel_w
    s = g.bevel(z, z, m, HY.mitre_face)
    s += Pos(0, 0, z * m / 2 - 1) * Cylinder(HY.shaft_diameter / 2, drop, align=MIN)
    wheel = handwheel(HW.gunner_diameter, 3, True)
    return solid(s + Pos(0, 0, drop) * Rot(180, 0, 0) * wheel)


def build_parts() -> dict[str, tuple]:
    """name > (builder, material)."""
    ou, ov = traverse_origin()
    a, b = joint_ends_power()
    c, d = joint_ends_hand()
    lp, lh = float(np.linalg.norm(b - a)), float(np.linalg.norm(d - c))
    motor = HY.output_v - HY.centre_v - (HY.mid_wall / 2 + 5 + HY.rotor_width) \
        - HY.mitre_teeth * HY.mitre_module / 2 - 16
    steel, bronze, rubber = "steel", "bronze", "rubber"
    front = UPPER_WORM[1] + 40 - JOINT_BALL
    back = ou - HW.chain_u + 8
    low_front = -LOWER_WORM[0] + 22 - 1.5
    return {
        "hull_seat": (hull_seat, steel), "toothed_ring": (toothed_ring, steel),
        "inner_race": (inner_race, steel), "outer_race": (outer_race, steel),
        "load_ball": (lambda: ball(RI.load_ball), steel),
        "spacer_ball": (lambda: ball(RI.spacer_ball), steel),
        "ring_seal": (ring_seal, rubber), "water_tube": (water_tube, rubber),
        "support_ring": (support_ring, steel),
        "hull_bolt": (lambda: bolt(60), steel), "turret_bolt": (lambda: bolt(38), steel),
        "turret_wall": (turret_wall, steel), "front_plate": (front_plate, steel),
        "crossbeam": (crossbeam, steel), "roof": (roof, steel),
        "cheek_left": (lambda: cheek(True), steel), "cheek_right": (lambda: cheek(False), steel),
        "trunnion_left": (lambda: trunnion(True), steel),
        "trunnion_right": (lambda: trunnion(False), steel),
        "cupola": (cupola, steel), "cupola_hatch": (cupola_hatch, steel),
        "loader_hatch": (loader_hatch, steel), "escape_hatch": (escape_hatch, steel),
        "pistol_plug": (pistol_plug, steel),
        "vision_block": (vision_block, steel), "vision_glass": (vision_glass, "glass"), "vision_clamp": (vision_clamp, steel),
        "aiming_wire": (aiming_wire, steel), "vision_plug_left": (lambda: vision_plug(True), steel), "vision_plug_right": (lambda: vision_plug(False), steel), "vision_frame": (vision_frame, steel),
        "vision_cover": (vision_cover, steel),
        "mantlet": (mantlet, steel), "trunnion_bush": (trunnion_bush, bronze),
        "sleeve_tube": (sleeve_tube, steel), "cradle": (cradle, steel),
        "gun_bush": (gun_bush, bronze), "recoil_cylinder": (recoil_cylinder, steel),
        "recoil_rod": (recoil_rod, steel), "gun_tube": (gun_tube, steel),
        "gun_jacket": (gun_jacket, steel), "breech_ring": (breech_ring, steel),
        "breech_block": (breech_block, steel), "muzzle_brake": (muzzle_brake, steel),
        "elevation_sector": (elevation_sector, steel), "balance_arm": (balance_arm, steel),
        "balance_link": (balance_link, steel), "balance_roof_arm": (balance_roof_arm, steel),
        "balance_bracket": (balance_bracket, steel), "bock": (bock, steel),
        "elevation_housing": (elevation_housing, steel),
        "elevation_pinion": (elevation_pinion, steel),
        "elevation_wheel": (elevation_wheel, bronze), "elevation_worm": (elevation_worm, steel),
        "elevation_handwheel": (elevation_handwheel, steel), "cross_tube": (cross_tube, steel),
        "traverse_housing": (traverse_housing, steel), "pinion_shaft": (pinion_shaft, steel),
        "planet": (planet, steel), "sun_wheel": (sun_wheel, bronze),
        "worm_upper": (lambda: traverse_worm(front, back), steel),
        "worm_lower": (lambda: traverse_worm(low_front, 90), steel),
        "mitre_short": (lambda: mitre(1), steel), "mitre_joint": (lambda: mitre(JOINT_STUB - JOINT_BALL), steel),
        "mitre_joint_hand": (lambda: mitre(JOINT_STUB - JOINT_BALL), steel),
        "mitre_motor": (lambda: mitre(motor), steel),
        "power_shaft": (lambda: jointed_shaft(lp), steel),
        "hand_shaft": (lambda: jointed_shaft(lh), steel),
        "hand_cross_shaft": (hand_cross_shaft, steel), "gunner_wheel": (gunner_wheel, steel),
        "gunner_bracket": (gunner_bracket, steel), "chain": (chain, steel),
        "sprocket": (sprocket, steel),
        "commander_wheel": (lambda: handwheel(HW.commander_diameter, 3, False, 0,
                                              HW.chain_u - HW.commander_u + 4), steel),
        "hydraulic_housing": (hydraulic_housing, steel), "guide_axle": (guide_axle, steel),
        "vane_rotor": (vane_rotor, steel), "vane": (vane, steel),
        "vane_casing": (vane_casing, steel),
        "input_gear_large": (lambda: input_gear(True), steel),
        "input_gear_small": (lambda: input_gear(False), steel),
        "turret_floor": (turret_floor, steel),
        "floor_leg_left": (lambda: floor_leg("left"), steel),
        "floor_leg_rear": (lambda: floor_leg("rear"), steel),
        "floor_leg_front": (lambda: floor_leg("front"), steel),
    }
