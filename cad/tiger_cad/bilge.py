"""Bilge pump (Lenzpumpe) of Tiger 131 below the turret, its drive and pipes, and the lever
that couples the gearbox either to the turret or to the pump (Schaltung).

Dimensions and sources: params/bilge.yaml. Units are millimetres; vehicle frame (X forward,
Y left, Z up). The parts join those of propshaft.py, which calls PARTS and assembly().

Drive: shaft behind the cone clutch (propshaft.aux_shaft) > claw sleeve on its splines >
loose bevel gear > upright shaft > pump. The turret gears hang on the same shaft, so they
turn along when the pump runs.

Lever: one turn of the lever moves two concentric shafts in the column. Each has an arm, a
rod and a second lever at the gearbox; one lever slides the cone, the other one the rail with
the fork of the claw sleeve. Arms and levers are equal, so the rods stay parallel. The slotted
plate in the head of the column that divides the motion is not drawn; cone_open() and
claws_in() hold its two curves.
"""
from __future__ import annotations

from math import asin, cos, degrees, pi, radians, sin

import numpy as np
from build123d import Axis, Plane, Polygon, Pos, RectangleRounded, Rot, Sphere, extrude, revolve

from . import hull as hu
from . import propshaft as ps
from .drive_gears import Bevel
from .engine_aux import bar, fuse
from .engine_bay import bearing_inner, bearing_outer, heads, rz, splined, tooth
from .hull import block, frame, put, rod, solid

DR, SE, PU, PI = (ps.BI[k] for k in ("drive", "selector", "pump", "pipe"))
X, Y, Z = np.eye(3)
HO, M_AUX, U0 = ps.HO, ps.M_AUX, ps.PUMP_U
X0, YA, ZA = ps.APEX
APEX = np.array([DR.apex_x, YA, ZA])
BV = Bevel(int(DR.bevel_teeth), int(DR.bevel_teeth), DR.bevel_module, DR.bevel_face, DR.bevel_module)
M_GEAR = frame(APEX, -X, Z)                              # loose gear and sleeve, behind the apex
M_PUMP = frame(APEX, -Z, X)                              # shaft down to the pump
HEEL = BV.heel_z
B02 = ps.B02
R = DR.shaft_radius
GEAR_END, CLAW = 32.0, 6.0                               # claws of the loose gear stand on GEAR_END
OUT = GEAR_END + DR.claw_travel + 0.5                    # tips of the sleeve's claws when it is out
GROOVE = OUT + 11, OUT + 17
PUMP_BEAR = HEEL + 4.5
FLANGE = ZA - PU.flange_z                                # joint between gearbox and pump, down from the shaft
RAIL_Y = YA + ps.RAIL_Y


# ---- the lever's slotted plate ------------------------------------------------------

OPEN = 0.8, 1.6                                           # the cone is wide open from .. to
CLAWS = 1.1, 1.55                                         # the claws begin to enter, are home


def _ramp(x: float, a: float, b: float) -> float:
    t = min(max((x - a) / (b - a), 0.0), 1.0)
    return (1 - cos(pi * t)) / 2


def cone_open(s: float) -> float:
    """0 closed .. 1 open; lever s: 0 turret, 1 off, 2 bilge pump."""
    return _ramp(s, 0.0, OPEN[0]) - _ramp(s, OPEN[1], 2.0)


def claws_in(s: float) -> float:
    return _ramp(s, *CLAWS)


def lever_angles(s: float) -> tuple[float, float]:
    """Turn (deg, about +Z) of the clutch lever and of the pump lever, and of the column shafts."""
    return (-degrees(asin(cone_open(s) * DR.cone_travel / SE.short_arm)),
            -degrees(asin(claws_in(s) * DR.claw_travel / SE.short_arm)))


# ---- drive ----------------------------------------------------------------------------

def _claws(z0, z1, r0, r1, turn=0.0):
    n = int(DR.claws)
    w = pi * r0 / n / 2 - 0.3
    return Rot(0, 0, turn) * fuse(*[Rot(0, 0, 360 * k / n) * block((r0 + 0.3, r1 - 0.3), (-w, w), (z0, z1)) for k in range(n)])


def loose_gear():
    s = tooth(BV, -X, -Z, False, M_GEAR) + rz(HEEL - 0.3, GEAR_END, 18.5) + _claws(GEAR_END - 1, GEAR_END + CLAW, R + 0.5, 18.5)
    return solid(s - rz(0, 60, R + 0.1))


def claw_sleeve():
    """Origin at the apex; drawn as it stands when it is out."""
    a, (g0, g1) = OUT, GROOVE
    s = rz(a + CLAW, g1 + 4, 19) - rz(g0, g1, 25, 15.5) + _claws(a, a + CLAW + 1, R + 0.5, 18.5, 180 / DR.claws)
    s -= splined(a - 5, g1 + 9, R + 0.15, 8)
    return solid(s)


def pump_shaft():
    """Bevel gear with the shaft down to the pump; a slot takes the tongue of the pump."""
    r = B02[0] / 2
    s = tooth(BV, -Z, -X, True, M_PUMP) + rz(HEEL - 0.3, PUMP_BEAR, 11) + rz(HEEL - 1, FLANGE + 6, r) + bearing_inner(PUMP_BEAR, *B02)
    return solid(s - block((-20, 20), (-2.6, 2.6), (FLANGE + 0.5, FLANGE + 7)))


def _oval(p, d, along, t, r, ears, bore, hole):
    """Flange with two ears: from the point p, thickness t along d, ears along `along`."""
    p, d, e = (np.asarray(v, float) for v in (p, d, along))
    s = fuse(rod(p, p + t * d, r), *[rod(p + k * ears * e, p + k * ears * e + t * d, 9) for k in (-1, 1)])
    pl = Plane(tuple(p), x_dir=tuple(e), z_dir=tuple(d))
    s += extrude(pl * RectangleRounded(2 * ears, 0.95 * r, 0.3 * r), t)
    s -= fuse(*[rod(p + k * ears * e - d, p + k * ears * e + (t + 1) * d, hole) for k in (-1, 1)])
    return s - rod(p - d, p + (t + 1) * d, bore) if bore else s


EARS = 34.0


def case():
    """Case of the bevel gears and the claw sleeve, bolted to the rear of the gearbox below the turret."""
    x = lambda u: X0 + U0 - u  # noqa: E731               # u: back from the apex
    front, back = X0 - 52, x(68 + B02[2] + 5)
    s = block((front - 8, front), (YA - 44, YA + 44), (ZA - 44, ZA + 44))
    s += block((back, front - 1), (YA - 32, YA + 32), (ZA - 32, ZA + 32))
    s += rod((APEX[0], YA, ZA - 30), (APEX[0], YA, PU.flange_z), 24)
    s += _oval((APEX[0], YA, PU.flange_z), Z, Y, 7, 27, EARS, 0, 4.2)
    s += block((x(-13), x(0)), (RAIL_Y - 12, YA - 30), (ZA - 9, ZA + 9))              # guide of the rail
    inn = [block((x(65), front + 1), (YA - 27, YA + 27), (ZA - 27, ZA + 27)), rod((x(60), YA, ZA), (x(68 + B02[2]), YA, ZA), B02[1] / 2),
           rod((APEX[0], YA, ZA - 26), (APEX[0], YA, ZA - PUMP_BEAR - B02[2]), B02[1] / 2), rod((APEX[0], YA, ZA - 30), (APEX[0], YA, PU.flange_z - 1), 13),
           rod((x(60), YA, ZA), (x(68 + B02[2] + 3), YA, ZA), 9), rod((x(-14), RAIL_Y, ZA), (x(1), RAIL_Y, ZA), 6.1),
           block((x(GROOVE[1] + 2), x(GROOVE[0] - DR.claw_travel - 2)), (YA - 33, YA - 20), (ZA - 8, ZA + 8))]
    s = s.cut(*inn)
    bolts = [put(h, frame((front - 8, YA + a * 37.5, ZA + b * 37.5), -X, Z)) for a in (-1, 1) for b in (-1, 1) for h in heads(0, 1, -0.1, 13, 5.5)]
    return solid(fuse(s, *bolts))


# ---- rail and forks: frame of the shaft (z = forward from the turret's axis, x up, y left) ------

def _shaft(s):
    """From the vehicle frame into the frame of the shaft."""
    return put(s, np.linalg.inv(M_AUX))


def _collars(u, r):
    t = 4.2
    return [rod((X0 + u + k * t, RAIL_Y, ZA), (X0 + u + k * (t + 3.2), RAIL_Y, ZA), r) for k in (-1, 1)]


def _half_ring(u0, u1, r0, r1):
    c = [(X0 + u, YA, ZA) for u in (u0, u1)]
    s = rod(*c, r1) - rod((c[0][0] - 1, YA, ZA), (c[1][0] + 1, YA, ZA), r0)
    return s & block((c[0][0] - 1, c[1][0] + 1), (YA - r1 - 1, YA), (ZA - r1 - 1, ZA + r1 + 1))


def shift_rail():
    """Rail with the fork of the claw sleeve, sleeve out."""
    g0, g1 = U0 - GROOVE[1] + 0.3, U0 - GROOVE[0] - 0.3
    s = rod((X0 + g0 - 6, RAIL_Y, ZA), (X0 + 144, RAIL_Y, ZA), 6) + rod((X0 + g0 - 3, RAIL_Y, ZA), (X0 + g1 + 3, RAIL_Y, ZA), 10)
    s += _half_ring(g0, g1, 15.8, 23.5) + block((X0 + g0, X0 + g1), (RAIL_Y, YA - 20), (ZA - 6, ZA + 6))
    return solid(_shaft(fuse(s, *_collars(ps.LEVER_U[1], 17))))


def cone_fork():
    """Fork of the cone on a tube that slides on the rail."""
    g0, g1 = ps.HUB[1] + 0.3, ps.HUB[2] - 0.3
    u = ps.LEVER_U[0]
    s = rod((X0 + u - 8, RAIL_Y, ZA), (X0 + g1, RAIL_Y, ZA), 10)
    s += _half_ring(g0, g1, 30.3, 42) + block((X0 + g0, X0 + g1), (RAIL_Y, YA - 36), (ZA - 9, ZA + 9))
    s = fuse(s, *_collars(u, 17)) - rod((X0 + u - 20, RAIL_Y, ZA), (X0 + 160, RAIL_Y, ZA), 6.1)
    return solid(_shaft(s))


# ---- levers, rods and column ------------------------------------------------------------

PIVOT = [np.array([X0 + u, YA + ps.LEVER_Y, ZA]) for u in ps.LEVER_U]     # cone, claws
ARM = (SE.cone_arm, SE.claw_arm)
LEVEL = (0.0, 20.0)                                                         # of the rods above the shaft
COLUMN = np.array([SE.column_x, YA + ps.LEVER_Y, ZA])
PIN = 4.0


def _arm(length, z, hub, bore):
    """Arm to -Y with an eye for the pin of the rod."""
    s = fuse(rz(z - 8, z + 8, hub), block((-5, 5), (-length, 0), (z - 4, z + 4)), Pos(0, -length, 0) * rz(z - 4, z + 4, 8))
    return s - rz(z - 40, z + 40, bore) - Pos(0, -length, 0) * rz(z - 5, z + 5, PIN + 0.1)


def lever(k: int):
    """Bell crank at the gearbox on its stud; origin on the shaft's level, tip at +Y."""
    a, z = SE.short_arm, LEVEL[k]
    s = _arm(ARM[k], z, 9.5, 5.1) + rz(ps.SHELF + 1, z + 8, 9.5, 5.1)
    s += block((-2.5, 2.5), (8, a), (-4, 4)) + Pos(0, a, 0) * rz(-5, 5, 3.9)
    return solid(s - rz(-60, 60, 5.1))


def lever_stud(k: int):
    top = LEVEL[k] + 8.5
    return solid(rz(ps.SHELF - 13, top + 1, 5) + heads(0, 1, ps.SHELF - 8.1, 17, 7, d=-1)[0] + rz(top, top + 4, 8.5))


def rod_length(k: int) -> float:
    return float(COLUMN[0] - PIVOT[k][0])


def link(k: int):
    """Rod between the lever and the arm of the column; origin at the rear pin, X = forward."""
    n = rod_length(k)
    s = rod((22, 0, 0), (n - 22, 0, 0), SE.rod_radius)
    for x, d in ((0, 1), (n, -1)):
        fork = block(tuple(sorted((x - 9 * d, x + 26 * d))), (-8, 8), (-9, 9)) - block(tuple(sorted((x - 10 * d, x + 13 * d))), (-10, 10), (-4.4, 4.4))
        s += fork + rod((x, 0, -9.8), (x, 0, 9.8), PIN)
    return solid(s)


TOP = SE.tube_top
SHAFT_R, SLEEVE_R = 6.5, (8.0, 10.5)


def column_shaft(k: int):
    """Shafts in the column: 0 the inner one for the cone, 1 the hollow one for the pump. Origin on the shaft's level."""
    if k == 0:
        s = _arm(ARM[0], LEVEL[0], 13, 0.5) + rz(-10, TOP - ZA + 12, SHAFT_R)
    else:
        s = _arm(ARM[1], LEVEL[1], 13, SLEEVE_R[0]) + rz(LEVEL[1] - 8, TOP - ZA + 6, SLEEVE_R[1], SLEEVE_R[0])
    return solid(s)


def column():
    """Tube with its bracket on the rear wall of the gearbox and the head for the lever."""
    c, r = COLUMN, SE.tube_radius
    z0 = ZA + LEVEL[1] + 10
    wall = SE.wall_x - 0.2
    s = rod((c[0], c[1], z0), (c[0], c[1], TOP), r) + rod((c[0], c[1], TOP - 8), (c[0], c[1], TOP + 32), 36)
    s += rod((c[0], c[1], 985), (c[0], c[1], 1075), r + 7)
    y = c[1] + 18.0
    s += block((c[0], wall), (y - 5, y), (985, 1075)) + block((wall - 10, wall), (y - 8, y + 62), (950, 1110))
    s -= block((wall - 11, wall - 5), (y + 0.1, y + 63), (985, 1075))
    s += extrude(Plane((wall - 5, y, 1030), x_dir=(1, 0, 0), z_dir=(0, -1, 0)) * Polygon((0, 78), (0, -78), (-110, -40), (-110, 40), align=None), 5)
    s = s.cut(rod((c[0], c[1], z0 - 1), (c[0], c[1], TOP - 4), SLEEVE_R[1] + 0.1), rod((c[0], c[1], z0 + 20), (c[0], c[1], TOP - 20), r - 2.5), rod((c[0], c[1], TOP - 5), (c[0], c[1], TOP + 26), 32),
              rod((c[0], c[1], TOP), (c[0], c[1], TOP + 40), 12.1))
    bolts = [put(h, frame((wall - 10, y + b, zz), -X, Z)) for b in (18, 48) for zz in (968, 1092) for h in heads(0, 1, -0.1, 17, 7)]
    return solid(fuse(s, *bolts))


def hand_lever():
    """Origin on the top of the column's head, the lever points along +X."""
    n = SE.lever_length
    s = rz(-9, 10, 12) + rz(0.3, 16, 17)
    tip = np.array([n, 0, 60.0])
    s += rod((8, 0, 8), tip, 6) + rod(0.62 * tip + (0, 0, 4), tip, 9) + Pos(*tip) * Sphere(15)
    return solid(s)


# ---- pump ------------------------------------------------------------------------------

SUCTION_Z = PU.bottom_z + 45


def pump_body():
    x, r, h = APEX[0], PU.body_radius, PU.plate / 2
    f, b = PU.flange_z, PU.bottom_z
    s = _oval((x, YA, f), -Z, Y, 7, 27, EARS, 13, 4.2)
    s += block((x - h, x + h), (YA - h, YA + h), (f - 15, f - 7)) + rod((x, YA, b + 8), (x, YA, f - 7), r) + block((x - h, x + h), (YA - h, YA + h), (b + 8, b + 18))
    s += rod((x, YA, b), (x, YA, b + 9), 16)
    s += fuse(*[rod((x + i * (h - 7), YA + j * (h - 7), b + 1), (x + i * (h - 7), YA + j * (h - 7), f - 5), 4) for i in (-1, 1) for j in (-1, 1)])
    s += rod((x, YA, PI.outlet_z), (x, YA - h - 8, PI.outlet_z), 17) + _oval((x, YA - h - 8, PI.outlet_z), Y, X, 7, 21, 32, 0, 4.2)     # delivery, to the right
    s += block((x - 30, x + 30), (YA, YA + h + 8), (SUCTION_Z - 22, SUCTION_Z + 22)) + block((x - 38, x + 38), (YA + h, YA + h + 8), (SUCTION_Z - 28, SUCTION_Z + 28))
    inn = [rod((x, YA, b + 15), (x, YA, f - 25), r - 6), rod((x, YA, f - 26), (x, YA, f + 1), 9), rod((x, YA - r + 8, PI.outlet_z), (x, YA - h - 9, PI.outlet_z), 14),
           block((x - 25, x + 25), (YA + r - 9, YA + h + 9), (SUCTION_Z - 17, SUCTION_Z + 17))]
    inn += [rod((x + i * 33, YA + h - 1, SUCTION_Z + j * 23), (x + i * 33, YA + h + 9, SUCTION_Z + j * 23), 3.6) for i in (-1, 1) for j in (-1, 1)]
    return solid(s.cut(*inn))


def pump_rotor():
    """Shaft with the tongue and the impeller; frame of the pump shaft."""
    s = rz(FLANGE + 7.5, ZA - PU.bottom_z - 15.5, 8.5) + block((-6.5, 6.5), (-2.4, 2.4), (FLANGE + 1, FLANGE + 9))
    z0, z1 = ZA - PU.flange_z + 42, ZA - PU.bottom_z - 20
    s += rz(z1 - 4, z1, 32) + fuse(*[Rot(0, 0, 60 * k) * block((7, 31), (-1.5, 1.5), (z0, z1 - 3)) for k in range(6)])
    return solid(s)


def suction():
    """Elbow with a rectangular mouth down to the belly plate."""
    x, y0 = APEX[0], YA + PU.plate / 2 + 8.2
    z1 = SUCTION_Z + 22
    out = block((x - 30, x + 30), (y0, y0 + 52), (PU.mouth_z + 4, z1)) + block((x - 38, x + 38), (y0, y0 + 8), (SUCTION_Z - 28, SUCTION_Z + 28))
    out += block((x - 40, x + 40), (y0, y0 + 60), (PU.mouth_z + 2, PU.mouth_z + 8))
    inn = block((x - 26, x + 26), (y0 + 4, y0 + 48), (PU.mouth_z, z1 - 4)) + block((x - 25, x + 25), (y0 - 1, y0 + 6), (SUCTION_Z - 17, SUCTION_Z + 17))
    s = out - inn
    s += fuse(*[rod((x + i * 33, y0 - 8, SUCTION_Z + j * 23), (x + i * 33, y0 + 12, SUCTION_Z + j * 23), 3.5) for i in (-1, 1) for j in (-1, 1)])
    return solid(s)


def sieve():
    x, y0, z = APEX[0], YA + PU.plate / 2 + 8.2, PU.mouth_z
    s = block((x - 40, x + 40), (y0, y0 + 60), (z, z + 2))
    n = 11
    holes = [block((x - 25 + 50 * i / n + 0.7, x - 25 + 50 * (i + 1) / n - 0.7), (y0 + 5 + 42 * j / n + 0.6, y0 + 5 + 42 * (j + 1) / n - 0.6), (z - 1, z + 3))
             for i in range(n) for j in range(n)]
    return solid(s.cut(*holes))


# ---- pipes -------------------------------------------------------------------------------

P0 = np.array([APEX[0], YA - PU.plate / 2 - 8.2, PI.outlet_z])
BEND = 40.0
Q1 = np.array([APEX[0], PI.run_y, PI.outlet_z])
Q2 = np.array([-2110.0, PI.run_y, PI.outlet_z])
Q3 = Q2 + 40 * (Q2 - Q1) / np.linalg.norm(Q2 - Q1)
Q34 = np.array([PI.cross_x + 60, PI.run_y, Q3[2]])
Q4 = np.array([PI.cross_x, PI.centre_y, PI.outlet_z + 4])                # between the two batteries, below the shaft
Q45 = np.array([PI.riser_x, PI.centre_y, PI.outlet_z + 10])
Q5 = np.array([PI.riser_x, PI.riser_y, PI.outlet_z + 14])
Q55 = np.array([PI.riser_x, PI.riser_y, 1210.0])          # beside the valves of the fuel tanks, then out to the hole
Q56 = np.array([PI.riser_x, PI.hole_y, 1350.0])
Q6 = np.array([PI.riser_x, PI.hole_y, PI.hole_z], float)
WALL = float(hu.FW.x_front)
FUNNEL_Z = PI.hole_z - 90


def _tube(points, extra=(), bend=BEND):
    return fuse(bar(points, PI.radius, bend), *extra)


def _bore(points, bend=BEND):
    a, b = (np.asarray(points[k], float) for k in (0, -1))
    d0, d1 = a - points[1], b - points[-2]
    r = PI.radius - PI.wall
    return [bar(points, r, bend), rod(a, a + d0 / np.linalg.norm(d0) * 9, r), rod(b, b + d1 / np.linalg.norm(d1) * 9, r)]


def pipe_front():
    """Pipe with its flange on the pump."""
    pts = [P0, Q1, Q2]
    fl = _oval(P0, -Y, X, 7, 21, 32, 0, 4.2)
    screws = [rod(P0 + k * 32 * X + a * Y, P0 + k * 32 * X - b * Y, q) for k in (-1, 1) for a, b, q in ((8, 8, 4), (-6.9, 12, 6.5))]
    s = _tube(pts, [fl]).cut(*_bore(pts))
    return solid(fuse(s, *screws))


def hose():
    d = (Q3 - Q2) / np.linalg.norm(Q3 - Q2)
    a, b, r = Q2 - 28 * d, Q3 + 28 * d, PI.radius
    s = rod(a, b, r + 4) - rod(a - d, b + d, r + 0.1)
    for p in (a + 6 * d, b - 14 * d):
        s += rod(p, p + 8 * d, r + 5.5) - rod(p - d, p + 9 * d, r + 3)
    return solid(s)


def pipe_rear():
    """Pipe along the floor and up in front of the bulkhead; flange at the hole above the tank."""
    end = np.array([WALL + 0.2, PI.hole_y, PI.hole_z])
    pts = [Q3, Q34, Q4, Q45, Q5, Q55, Q56, Q6]
    f = _oval(end, X, Y, 6, 22, 33, 0, 4.2)
    n0 = np.array([PI.riser_x, PI.hole_y, FUNNEL_Z])
    r = PI.radius - PI.wall
    elbow = fuse(f, rod(Q6, end, PI.radius), Pos(*Q6) * Sphere(PI.radius))
    elbow = elbow.cut(rod(Q6, end - 3 * X, r), Pos(*Q6) * Sphere(r), rod(Q6 - 30 * Z, Q6, r))
    nipple = rod(n0 - 17.8 * Y, n0 - 34 * Y, 9) - rod(n0, n0 - 40 * Y, 6)
    s = fuse(_tube(pts).cut(*_bore(pts)[:2]), elbow, nipple) - rod(n0, n0 - 40 * Y, 6)
    screws = [rod(end + k * 33 * Y + a * X, end + k * 33 * Y - b * X, q) for k in (-1, 1) for a, b, q in ((7, 20, 4), (11, -5.9, 6.5))]
    return solid(fuse(s, *screws))


def funnel():
    """Funnel with a cock, to fill the pump."""
    n = np.array([PI.riser_x, PI.hole_y - 34.2, FUNNEL_Z])
    c = n - 26 * Y
    s = rod(n + 8 * Y, c, 11) + rod(c - 11 * Z, c + 45 * Z, 8) + rod(c - 24 * X + 18 * Z, c + 14 * X + 18 * Z, 5) + block((c[0] - 27, c[0] - 22), (c[1] - 14, c[1] + 14), (c[2] + 13, c[2] + 23))
    cup = revolve(Plane.XZ * Polygon((5, 40), (8, 40), (34, 80), (34, 83), (31.5, 83), (5, 43), align=None), Axis.Z)
    s = s + Pos(*c) * cup
    return solid(s - rod(n + 9 * Y, n - 0.5 * Y, 9.1) - rod(c, c + 50 * Z, 4.5) - rod(n, c, 4.5))


def flap():
    """Self-closing flap behind the bulkhead."""
    e = np.array([WALL - hu.FW.thickness - 0.2, PI.hole_y, PI.hole_z])
    s = _oval(e, -X, Y, 5, 22, 33, 18, 4.2)
    s += rod(e - 5 * X - 14 * Y + 21 * Z, e - 5 * X + 14 * Y + 21 * Z, 4)
    s += rod(e - 4.9 * X, e - 8 * X, 21) + block((e[0] - 9, e[0] - 5), (e[1] - 14, e[1] + 14), (e[2], e[2] + 22))
    return solid(s)


def clip():
    """Holds the pipe to the bulkhead."""
    x, y, z = PI.riser_x, PI.riser_y, 1165.0
    s = rod((x, y, z - 12), (x, y, z + 12), PI.radius + 3) + block((WALL + 0.2, x - 15), (y - 6, y + 6), (z - 12, z + 12)) + block((WALL + 0.2, WALL + 4.2), (y - 34, y + 34), (z - 12, z + 12))
    return solid(s - rod((x, y, z - 13), (x, y, z + 13), PI.radius + 0.1))


# part: (function, material, colour)
PARTS = {
    "pump_bevel_gear": (loose_gear, "steel", "gear"), "claw_sleeve": (claw_sleeve, "steel", "steel"), "pump_shaft": (pump_shaft, "steel", "gear"),
    "pump_drive_case": (case, "alu", "housing"), "shift_rail": (shift_rail, "steel", "steel"), "cone_fork": (cone_fork, "steel", "steel"),
    "clutch_lever": (lambda: lever(0), "steel", "steel"), "pump_lever": (lambda: lever(1), "steel", "steel"),
    "clutch_lever_stud": (lambda: lever_stud(0), "steel", "steel"), "pump_lever_stud": (lambda: lever_stud(1), "steel", "steel"),
    "clutch_rod": (lambda: link(0), "steel", "steel"), "pump_rod": (lambda: link(1), "steel", "steel"),
    "clutch_column_shaft": (lambda: column_shaft(0), "steel", "steel"), "pump_column_shaft": (lambda: column_shaft(1), "steel", "steel"),
    "lever_column": (column, "steel", "steel"), "turret_drive_lever": (hand_lever, "steel", "steel"),
    "bilge_pump": (pump_body, "alu", "cover"), "bilge_pump_rotor": (pump_rotor, "steel", "steel"), "suction_elbow": (suction, "alu", "cover"),
    "suction_sieve": (sieve, "steel", "steel"), "bilge_pipe_front": (pipe_front, "steel", "steel"), "bilge_hose": (hose, "rubber", "rubber"),
    "bilge_pipe_rear": (pipe_rear, "steel", "steel"), "bilge_funnel": (funnel, "steel", "steel"), "bilge_flap": (flap, "steel", "steel"),
    "bilge_pipe_clip": (clip, "steel", "steel"), "bearing_6202": (lambda: bearing_outer(*B02), "steel", "steel"),
}


def assembly(crank: float, s: float) -> list[tuple[str, str, np.ndarray, str | None]]:
    a = radians(ps.RATE["aux"] * crank)
    c1, c2 = (radians(v) for v in lever_angles(s))
    pull = claws_in(s) * DR.claw_travel
    out = [("pump_bevel_gear", ps.spin(M_GEAR, -a), "pump"), ("claw_sleeve", ps.spin(ps.along(M_GEAR, -pull), -a), "sleeve"),
           ("pump_shaft", ps.spin(M_PUMP, a), "pump"), ("bilge_pump_rotor", ps.spin(M_PUMP, a), "pump"),
           ("shift_rail", ps.along(M_AUX, pull), "selector"), ("cone_fork", ps.along(M_AUX, cone_open(s) * DR.cone_travel), "selector")]
    for k, (n, ang) in enumerate((("clutch", c1), ("pump", c2))):
        m = ps.spin(frame(PIVOT[k], Z, X), ang)
        end = PIVOT[k] + ARM[k] * np.array([sin(ang), -cos(ang), 0]) + LEVEL[k] * Z
        out += [(f"{n}_lever", m, "selector"), (f"{n}_rod", frame(end, Z, X), "selector"),
                (f"{n}_column_shaft", ps.spin(frame(COLUMN, Z, X), ang), "selector"), (f"{n}_lever_stud", frame(PIVOT[k], Z, X), None)]
    head = frame((COLUMN[0], COLUMN[1], TOP + 32), Z, -X)
    out.append(("turret_drive_lever", ps.spin(head, radians(SE.lever_angle * (s - 1))), "selector"))
    eye = np.eye(4)
    out += [(n, eye, None) for n in ("pump_drive_case", "lever_column", "bilge_pump", "suction_elbow", "suction_sieve", "bilge_pipe_front", "bilge_hose",
                                    "bilge_pipe_rear", "bilge_funnel", "bilge_flap", "bilge_pipe_clip")]
    rows = [(n, n, m, b) for n, m, b in out]
    rows += [("bearing_pump_1", "bearing_6202", ps.along(M_GEAR, 68), None), ("bearing_pump_2", "bearing_6202", ps.along(M_PUMP, PUMP_BEAR), None)]
    return rows
