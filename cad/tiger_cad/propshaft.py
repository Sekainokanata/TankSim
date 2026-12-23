"""Propeller shafts of Tiger 131 and the power path to the turret: two equal cardan
shafts between engine and gearbox, the gearbox below the turret (Turmantrieb) that
also carries the bearing between them, the small cardan shaft that comes back from
the gearbox, and the claw coupling in the middle of the turret floor.

Dimensions and sources: params/propshaft.yaml. Units are millimetres.

Frame: vehicle frame (X forward, Y left, Z up). Parts that turn have their own frame
with the axis along local Z; RATE holds their turn about it per turn of the crank
(crank: + about +X). Parts of the housing stand still and are drawn in the vehicle frame.

Path to the turret: input shaft of the gearbox > pair of gears in its rear cover
(olvar.yaml, turret_output) > cardan shaft > cone clutch > bevel gears > three spur gears
> claw coupling > bevel gears of the hydraulic unit on the turret floor (turret.py).
The bilge pump on the rear end of the clutch shaft and the lever that selects between
turret and pump are in bilge.py; build_parts() and assembly() take them in. At rest the
lever stands on "turret": the cone clutch is closed.
"""
from __future__ import annotations

from math import cos, hypot, pi, radians, sin, tan

import numpy as np
from build123d import Axis, Plane, Polygon, Pos, Rot, revolve

from . import drivetrain as dt
from . import engine_body as eb
from . import hull as hu
from . import olvar as ol
from .drive_gears import Bevel
from .engine_aux import fuse
from .engine_bay import bearing_inner, bearing_outer, heads, rz, splined, tooth
from .gears import spur
from .hull import block, frame, rod, solid
from .params import load
from .shapes import size

P = load("propshaft")
BI = load("bilge")
MS, HO, AS, CO = (P[k] for k in ("main_shaft", "housing", "aux_shaft", "coupling"))
X, Y, Z = np.eye(3)
VERT = Z


# ---- where the shafts run -----------------------------------------------------

GX, GZ = dt.OUTPUT_AXIS                                # station 0 and upper shaft of the gearbox
ENGINE_FACE = np.array([hu.EB.engine_x - (eb.FW.x_face - eb.FW.thickness), 0.0, hu.EB.crank_z])
GEARBOX_FACE = np.array([GX - ol.s_end, 0.0, GZ + ol.LOWER[1]])
MID = (ENGINE_FACE + GEARBOX_FACE) / 2                # both main shafts equal, both ends bend alike
HALF = HO.mid_length / 2
PTO_FACE = np.array([GX - ol.s_tf, ol.TURRET_OUT[0], GZ + ol.TURRET_OUT[1]])
AUX_FACE = np.array([HO.clutch_flange_x, HO.aux_y, HO.aux_z], float)
APEX = np.array([HO.drive_x, HO.aux_y, HO.aux_z], float)     # bevel gears below the turret


class Cardan:
    """Shaft with a joint at both ends between two flanges that face each other along X.
    Joint 1 is the rear one."""

    def __init__(self, name, par, rear, front, rate):
        self.name, self.p, self.rate = name, par, rate
        self.j1, self.j2 = rear + par.joint_gap * X, front - par.joint_gap * X
        d = self.j2 - self.j1
        self.length = float(np.linalg.norm(d))
        self.axis = d / self.length
        self.bend = float(np.degrees(np.arccos(self.axis @ X)))
        self.m1, self.m2 = frame(self.j1, X, VERT), frame(self.j2, -X, VERT)   # local X = ears of the flange yokes

    def pose(self, crank: float) -> dict[str, np.ndarray]:
        """Exact joint geometry after `crank` degrees of the engine."""
        t = radians(self.rate * crank)
        y1, y2 = spin(self.m1, t), spin(self.m2, -t)
        e1 = y1[:3, 0]
        e2 = np.cross(self.axis, e1)
        e2 /= np.linalg.norm(e2)                        # ears of the tube
        tube = frame(self.j1, self.axis, np.cross(e2, self.axis))
        slider = tube.copy()
        slider[:3, 3] = self.j2
        return {"yoke_1": y1, "yoke_2": y2, "cross_1": frame(self.j1, np.cross(e1, e2), e1),
                "cross_2": frame(self.j2, np.cross(y2[:3, 0], e2), y2[:3, 0]), "tube": tube, "slider": slider}


def spin(m: np.ndarray, a: float) -> np.ndarray:
    """The frame turned by `a` (rad) about its own Z axis."""
    q, c, s = m.copy(), cos(a), sin(a)
    q[:3, 0], q[:3, 1] = c * m[:3, 0] + s * m[:3, 1], -s * m[:3, 0] + c * m[:3, 1]
    return q


BV = Bevel(int(HO.bevel_teeth), int(HO.bevel_teeth), HO.bevel_module, HO.bevel_face, HO.bevel_module)
AUX_RATE = -ol.TO_IN.z / ol.TO_OUT.z                 # shaft to the cone clutch, about +X
UP_RATE = -AUX_RATE                                  # upright bevel shaft, about +Z (gear 1 ahead of the axis, gear 2 above it)
RATE = {"main": 1.0, "aux": AUX_RATE, "clutched": AUX_RATE, "up": UP_RATE, "idler": -UP_RATE, "centre": UP_RATE}

REAR = Cardan("rear_shaft", MS, ENGINE_FACE, MID - HALF * X, 1.0)
FRONT = Cardan("front_shaft", MS, MID + HALF * X, GEARBOX_FACE, 1.0)
AUX = Cardan("aux_shaft", AS, AUX_FACE, PTO_FACE, AUX_RATE)
assert abs(REAR.length - FRONT.length) < 1e-9

# ---- cardan shafts --------------------------------------------------------------


def _ears(p, axis: int, z0: float):
    """Pair of ears whose bores lie on local X (0) or Y (1), from z0 to the joint at z = 0."""
    s = []
    for k in (-1, 1):
        x = tuple(sorted((k * p.ear_inner, k * p.ear_outer)))
        e = block(x, (-p.ear_radius, p.ear_radius), tuple(sorted((z0, 0.0)))) + rod((x[0], 0, 0), (x[1], 0, 0), p.ear_radius)
        s.append(e if axis == 0 else e.rotate(Axis.Z, 90))
    return fuse(*s)


def _phase(p) -> float:
    return pi / p.bolts


def yoke(p):
    """Flange yoke, origin at the joint; the flange lies at -Z."""
    g, t = p.joint_gap, p.flange_thickness
    s = rz(-g, -g + t, p.flange_radius, p.ear_inner + 1) + _ears(p, 0, -g + t - 1)
    s -= rod((-2 * p.ear_outer, 0, 0), (2 * p.ear_outer, 0, 0), p.cross_radius)
    a = [_phase(p) + 2 * pi * k / p.bolts for k in range(int(p.bolts))]
    return solid(s.cut(*[Pos(p.bolt_circle * cos(q), p.bolt_circle * sin(q), 0) * rz(-g - 1, -g + t + 1, p.bolt_diameter / 2 + 0.3) for q in a]))


def bolts(p, stud: bool):
    """Ring of bolts of one flange joint in the frame of the yoke, held together by nothing:
    a thin ring under the heads stands for the locking plates. stud: screwed into the flywheel."""
    g, t, d = p.joint_gap, p.flange_thickness, p.bolt_diameter
    top = -g + t
    key = 1.6 * d
    a = [_phase(p) + 2 * pi * k / p.bolts for k in range(int(p.bolts))]
    low = -g - eb.FW.web + 1 if stud else -g - t - 1.05 * d
    inner = max(p.bolt_circle - 0.35 * d, hypot(p.ear_outer, p.ear_radius) + 1)      # clear of the ears
    s = rz(top, top + 0.8, max(p.bolt_circle + 0.55 * d, inner + 3), inner)
    s = fuse(s, *heads(p.bolt_circle, p.bolts, top + 0.5, key, 0.7 * d, _phase(p)))
    s = fuse(s, *[Pos(p.bolt_circle * cos(q), p.bolt_circle * sin(q), 0) * rz(low, top + 1, d / 2) for q in a])
    if not stud:
        s = fuse(s, *heads(p.bolt_circle, p.bolts, -g - t, key, 0.8 * d, _phase(p), d=-1))
    return solid(s)


def cross(p):
    h = p.ear_outer - 0.5
    r = p.cross_radius - 0.05
    return solid(rod((-h, 0, 0), (h, 0, 0), r) + rod((0, -h, 0), (0, h, 0), r) + rz(-r - 4, r + 4, p.cross_hub))


def shaft_tube(p, length):
    """Tube with the rear yoke and the splined sleeve at the front end."""
    n, r, e = p.neck, p.tube_radius, p.ear_outer
    end = length - n - 28
    s0 = end - p.sleeve_length
    s = _ears(p, 1, n + 2) + revolve(Plane.XZ * Polygon((0, n), (e, n), (e, n + 8), (r, n + 8 + (e - r)), (0, n + 8 + (e - r)), align=None), Axis.Z)
    s += rz(n + 9, s0 + 1, r) + rz(s0, end, p.spline_radius + p.sleeve_wall) + rz(end - 14, end, p.spline_radius + p.sleeve_wall + 3)
    s -= rz(n + 24, s0 - 8, r - p.tube_wall)
    s -= rz(s0 - 9, end + 1, p.spline_radius + 0.2)
    return solid(s - rod((0, -2 * e, 0), (0, 2 * e, 0), p.cross_radius))


def shaft_slider(p, length):
    """Splined end with the front yoke; origin at the front joint, the shaft goes to -Z."""
    n, r, e = p.neck, p.spline_radius, p.ear_outer
    s = _ears(p, 1, -n - 2) + revolve(Plane.XZ * Polygon((0, -n), (e, -n), (e, -n - 8), (r, -n - 8 - 0.4 * (e - r)), (0, -n - 8 - 0.4 * (e - r)), align=None), Axis.Z)
    s += splined(-n - 28 - p.sleeve_length + 12, -n - 9, r, 16)
    s -= rz(-n - 28 - p.sleeve_length, -n - 40, r - 9)
    return solid(s - rod((0, -2 * e, 0), (0, 2 * e, 0), p.cross_radius))


# ---- shaft through the housing -----------------------------------------------------

M_MAIN = frame(MID, X, VERT)
B14, B07, B08 = size(HO.mid_bearing), size(HO.small_bearing), size(HO.clutch_bearing)
SPAN = HO.bearing_span / 2
TUBE_END = SPAN + B14[2] / 2 + 2                       # end faces of the housing tube
COVER_T = 10.0


def mid_shaft():
    """Splined shaft between the two propeller shafts with inner rings and nuts."""
    e = HO.mid_shaft_length / 2
    s = rz(-HALF + 44, HALF - 44, B14[0] / 2) + splined(-e + 3, -HALF + 45, 30, 16) + splined(HALF - 45, e - 3, 30, 16)
    s += rz(-SPAN + B14[2] / 2, SPAN - B14[2] / 2, B14[0] / 2 + 4)
    for k in (-1, 1):
        s += Pos(0, 0, k * SPAN - B14[2] / 2) * bearing_inner(0, *B14)
        s += heads(0, 1, k * (HALF + 0.2), 66, 18, d=k)[0]
    return solid(s)


def mid_flange():
    """Flange on the splines, face at z = mid_length / 2."""
    p, t = MS, MS.flange_thickness
    s = rz(HALF - t, HALF, p.flange_radius, 30.1) + rz(HALF - 43.5, HALF - t + 1, 41, 30.1)
    a = [_phase(p) + 2 * pi * k / p.bolts for k in range(int(p.bolts))]
    return solid(s.cut(*[Pos(p.bolt_circle * cos(q), p.bolt_circle * sin(q), 0) * rz(HALF - t - 1, HALF + 1, p.bolt_diameter / 2 + 0.3) for q in a]))


def mid_cover():
    """Cover with the oil seal, inner face at z = 0."""
    s = rz(0, COVER_T, 65.5, 41.5)
    return solid(fuse(s, *heads(60, 6, COVER_T - 0.1, 10, 5)))


# ---- shaft with the cone clutch and the bevel gears -----------------------------------

M_AUX = frame(APEX, X, VERT)
M_UP = frame(APEX, Z, X)
BACK = BV.heel_z
AUX_BEAR = (BACK + 7, BACK + 84)                        # rear faces of the two bearings
CLUTCH = AUX_BEAR[1] + B07[2] + 16                       # small end of the cone
FACE = AUX_FACE[0] - APEX[0]                             # flange face
CAP_BEAR = FACE - 50
SLOPE = tan(radians(12))
UP_BEAR = (BACK + 7, HO.spur_z - HO.aux_z - 8 - B07[2])
SPUR = HO.spur_z - HO.aux_z
PITCH = HO.spur_teeth * HO.spur_module                   # distance of the spur gears
assert abs(2 * PITCH + HO.aux_y) < 1e-9


HUB = 137.0, 139.3, 147.7                                # collar and groove for the fork on the hub of the cone
PUMP_U = BI["drive"].apex_x - HO.drive_x                  # bevel gears of the bilge pump
B02 = size(BI["drive"].bearing)
PUMP_BEAR = PUMP_U - 68.0                                 # front face of the bearing at the rear end
RAIL_Y = -BI["selector"].rail_offset                      # shift rail beside the shaft


def aux_shaft():
    """Bevel shaft with the splines of the cone in front; the rear end drives the bilge pump."""
    r = B07[0] / 2
    s = tooth(BV, X, Z, False, M_AUX) + rz(BACK - 0.2, AUX_BEAR[0], 22) + rz(BACK, CLUTCH + HO.cone_width, r)
    s += rz(AUX_BEAR[0] + B07[2], AUX_BEAR[1], r + 4)
    for z in AUX_BEAR:
        s += bearing_inner(z, *B07)
    q = BI["drive"].shaft_radius
    s += rz(PUMP_U - 38.5, BACK + 1, q) + splined(PUMP_BEAR + 2, PUMP_U - 38, q, 8) + rz(PUMP_BEAR - B02[2] - 2, PUMP_BEAR + 3, B02[0] / 2)
    s += rz(PUMP_U - 13.4, PUMP_U - 12.2, q + 2) + Pos(0, 0, PUMP_BEAR - B02[2]) * bearing_inner(0, *B02)
    return solid(s)


def clutch_cone():
    """Inner cone, slides on the shaft; its hub has a groove for the fork."""
    a, w, ro = CLUTCH, HO.cone_width, HO.cone_radius
    ring = [(ro - 9 - w * SLOPE, a), (ro - w * SLOPE, a), (ro, a + w), (ro - 9, a + w)]
    s = revolve(Plane.XZ * Polygon(*ring, align=None), Axis.Z) + rz(a + w / 2 - 5, a + w / 2 + 5, ro - 6) + rz(HUB[0], a + w, 30)
    s += rz(HUB[0], HUB[1], 36) + rz(HUB[2], a + 2, 36)
    s = s.cut(rz(a - 20, a + w + 1, B07[0] / 2 + 0.05), *[Pos(56 * cos(q), 56 * sin(q), 0) * rz(a + 3, a + w, 11) for q in (2 * pi * k / 6 for k in range(6))])
    return solid(s)


def clutch_bell():
    """Outer cone of the clutch on the shaft of the cardan flange."""
    a, w, ro = CLUTCH, HO.cone_width, HO.cone_radius
    r = lambda z: ro - (a + w - z) * SLOPE + 0.25  # noqa: E731
    z0, z1 = a + 2, a + w + 10
    s = revolve(Plane.XZ * Polygon((r(z0), z0), (r(z1 - 7) + 5, z0), (r(z1 - 7) + 5, z1), (0, z1), (0, z1 - 7), (r(z1 - 7), z1 - 7), align=None), Axis.Z)
    s += rz(z1 - 1, CAP_BEAR + 1, 26) + rz(CAP_BEAR, FACE - 3, B08[0] / 2) + bearing_inner(CAP_BEAR, *B08)
    p = AS
    s += rz(FACE - p.flange_thickness, FACE, p.flange_radius)
    q = [_phase(p) + 2 * pi * k / p.bolts for k in range(int(p.bolts))]
    return solid(s.cut(*[Pos(p.bolt_circle * cos(v), p.bolt_circle * sin(v), 0) * rz(FACE - 10, FACE + 1, p.bolt_diameter / 2 + 0.3) for v in q]))


def up_shaft():
    """Upright shaft: bevel gear below, spur gear above."""
    r = B07[0] / 2
    s = tooth(BV, Z, X, True, M_UP) + rz(BACK - 0.2, UP_BEAR[0], 22) + rz(BACK, SPUR + HO.spur_width + 3, r)
    s += rz(UP_BEAR[0] + B07[2], UP_BEAR[1], r + 4) + rz(UP_BEAR[1] + B07[2], SPUR + 1, 21)
    for z in UP_BEAR:
        s += bearing_inner(z, *B07)
    # a tooth points at the idler (+Y = local Y)
    g = spur(int(HO.spur_teeth), HO.spur_module, 0, HO.spur_width).rotate(Axis.Z, 90)
    return solid(s + Pos(0, 0, SPUR) * g)


IDLER_BEAR = (30.0, 62.0, 16.0)


def idler_gear():
    """Origin on the lower face; a tooth points along +X."""
    w, z = HO.spur_width, (HO.spur_width - IDLER_BEAR[2]) / 2
    s = spur(int(HO.spur_teeth), HO.spur_module, 0, w) - rz(-1, w + 1, IDLER_BEAR[1] / 2 - 0.2)
    return solid(s + Pos(0, 0, z) * bearing_outer(*IDLER_BEAR))


def idler_axle():
    z = (HO.spur_width - IDLER_BEAR[2]) / 2
    s = rz(-8, HO.spur_width + 8, IDLER_BEAR[0] / 2) + bearing_inner(z, *IDLER_BEAR)
    return solid(s)


TOP = HO.spur_width + 3 + B07[2]                          # upper bearing of the centre gear ends here
DRIVER = TOP + 6                                          # lower face of the coupling
CLAW = CO.disc + 1.0


def centre_gear():
    """Spur gear on the axis of the turret with the lower half of the coupling;
    origin on the lower face of the gear, claws along local X."""
    r, w = B07[0] / 2, HO.spur_width
    g = spur(int(HO.spur_teeth), HO.spur_module, 0, w)
    s = g + rz(-19, DRIVER + 1, r) + rz(-5, w + 3, r + 4)
    s += bearing_inner(-5 - B07[2], *B07) + bearing_inner(w + 3, *B07)
    s += rz(DRIVER, DRIVER + 10, CO.radius) + _claws(DRIVER + 9, DRIVER + 10 + CLAW)
    return solid(s)


def _claws(z0, z1, turn=0.0):
    c = CO.claw_width / 2
    return Rot(0, 0, turn) * fuse(*[block((k * 20, k * (CO.radius - 1)), (-c, c), (z0, z1)) & rz(z0, z1, CO.radius) for k in (-1, 1)])


def coupling_disc():
    """Loose disc with four slots, origin in its lower face."""
    c = CO.claw_width / 2 + 0.25
    s = rz(0, CO.disc, CO.radius + 3, 17)
    for q in (0, 90, 180, 270):
        s -= Rot(0, 0, q) * block((19, CO.radius + 9), (-c, c), (-1, CO.disc + 1))
    return solid(s)


LOW = HO.spur_z + DRIVER + 10                             # height of the lower driver's face
TURRET_SHAFT = hu.turret_axis_x(), 1045.0                 # lower end of the upright shaft in the turret (turret.input_gear)
HIGH = TURRET_SHAFT[1] - 5.0                              # face of the upper driver
CLAW_LENGTH = HIGH - LOW


def claw_shaft():
    """Shaft with claws at both ends (along local Y), origin on the lower driver's face."""
    a, b = CLAW + 0.7, CLAW_LENGTH - CLAW - 0.7
    s = rz(a, a + 7, CO.radius) + rz(b - 7, b, CO.radius) + rz(a, b, 18)
    s += _claws(0.7, a + 1, 90) + _claws(b - 1, CLAW_LENGTH - 0.7, 90)
    return solid(s)


def upper_driver():
    """Clamped on the shaft of the bevel gear in the turret; origin on its lower face, claws along X."""
    s = rz(0, 9, CO.radius) + rz(8, 34, 25) + _claws(-CLAW, 1)
    return solid(s - rz(TURRET_SHAFT[1] - HIGH, 40, 14.05) - rz(-1, 6, 10))


# ---- housing (does not turn; vehicle frame) ----------------------------------------

LID = HO.spur_z + HO.spur_width + 3                       # underside of the lid


LEVER_Y = RAIL_Y - 14.5 - BI["selector"].short_arm         # pivots of the levers, from the shaft
LEVER_U = 115.0, 62.0                                      # lever of the cone, of the claws
SHELF = -20.0                                              # top of their shelf, from the shaft


def housing():
    """Case with the bearing tube of the main shaft, the bevel drive and the clutch cup."""
    x0, zm, w = HO.drive_x, float(MID[2]), HO.case_wall
    ya, za = HO.aux_y, HO.aux_z
    A = lambda u: np.array([APEX[0] + u, ya, za])  # noqa: E731
    M = lambda u: np.array([MID[0] + u, 0, zm])  # noqa: E731
    ro14, ro7 = B14[1] / 2, B07[1] / 2
    # outside
    out = [rod(M(-TUBE_END), M(TUBE_END), ro14 + w)]
    out += [rod(M(k * TUBE_END), M(k * (TUBE_END - 11)), 68) for k in (-1, 1)]
    f = 7.0                                                 # floor of the spur gears, just above the main tube
    slab = [rod((x0, y, HO.spur_z - 5 - f), (x0, y, LID), 62) for y in (ya, 0)]
    slab.append(block((x0 - 62, x0 + 62), (ya, 0), (HO.spur_z - 5 - f, LID)))
    out += slab
    low = HO.spur_z - 5 - B07[2] - 2                       # seat of the lower bearing of the centre gear
    out.append(rod((x0, 0, low - 6), (x0, 0, HO.spur_z - 5), ro7 + 8))
    out.append(rod((x0, ya, za), (x0, ya, HO.spur_z - 5), ro7 + w))
    out.append(rod(A(0), A(CLUTCH - 4), ro7 + w))
    out.append(block((x0 - 52, x0 + 48), (ya - 48, ya + 48), (za - 48, za + 48)))
    c0, c1 = CLUTCH - 20, CAP_BEAR - 6
    out.append(rod(A(c0), A(c1), 94 + 0.7 * w))
    # ribs and feet on the angle bars
    top, t = angle_top(), 10.0
    yr, yl = HO.angle_right_y, HO.angle_left_y
    out += [block((x0 - 5, x0 + 5), (yr + 8, ya - 30), (top, HO.spur_z - 8)), block((x0 - 62, x0 + 62), (yr + 8, yr + 44), (top, top + t))]
    # shelf for the two levers of the fork rail
    out.append(block((x0 + 46, x0 + CLUTCH - 18), (ya + LEVER_Y - 12, ya - 40), (za + SHELF - 8, za + SHELF)))
    for xm in RIBS:
        out += [block((xm - 4, xm + 4), (10, yl - 8), (top, zm)), block((xm - 32, xm + 32), (yl - 44, yl - 8), (top, top + t))]
    s = fuse(*out)
    # inside
    inn = [rod(M(-TUBE_END - 1), M(TUBE_END + 1), 48)]
    inn += [rod(M(k * (TUBE_END + 1)), M(k * (TUBE_END - B14[2] - 2)), ro14) for k in (-1, 1)]
    inn += [rod((x0, y, HO.spur_z - 5), (x0, y, LID + 1), 62 - f) for y in (ya, 0)]
    inn.append(rod((x0, -PITCH, HO.spur_z - 9), (x0, -PITCH, HO.spur_z), IDLER_BEAR[0] / 2 + 0.05))
    inn.append(block((x0 - 62 + f, x0 + 62 - f), (ya, 0), (HO.spur_z - 5, LID + 1)))
    inn.append(rod((x0, 0, HO.spur_z - 5 - B07[2]), (x0, 0, HO.spur_z), ro7))
    inn.append(rod((x0, 0, zm), (x0, 0, HO.spur_z - 5), 20))
    inn += [rod((x0, ya, za + z), (x0, ya, za + z + B07[2]), ro7) for z in UP_BEAR] + [rod((x0, ya, za), (x0, ya, HO.spur_z), 26)]
    inn.append(rod((x0, ya, za + UP_BEAR[1]), (x0, ya, HO.spur_z), ro7))
    inn.append(rod((x0, ya, za), (x0, ya, za + UP_BEAR[0] + B07[2]), ro7))
    inn.append(block((x0 - 45, x0 + 41), (ya - 41, ya + 41), (za - 41, za + 42)))
    inn += [rod(A(z), A(z + B07[2]), ro7) for z in AUX_BEAR] + [rod(A(0), A(CLUTCH), 26), rod(A(0), A(AUX_BEAR[0] + B07[2]), ro7),
                                                                rod(A(AUX_BEAR[1]), A(CLUTCH), ro7)]
    inn.append(rod(A(c0 + 5), A(c1 + 1), 94))
    rail = lambda a, b, r: rod((x0 + a, ya + RAIL_Y, za), (x0 + b, ya + RAIL_Y, za), r)  # noqa: E731
    inn += [rod(A(-60), A(0), BI["drive"].shaft_radius + 3), rail(-20, 20, 6.1), rail(c0 - 5, c0 + 10, 10.1)]
    inn += [rod((x0 + u, ya + LEVER_Y, za + SHELF - 9), (x0 + u, ya + LEVER_Y, za + SHELF + 1), 5.1) for u in LEVER_U]
    s = s.cut(*inn)
    s = s.cut(*[rod((x, y, top - 1), (x, y, top + t + 1), 5.5) for x, y in feet()])
    return solid(s)


def feet() -> list[tuple[float, float]]:
    """Bolts between the case and the angle bars."""
    yr, yl = HO.angle_right_y + 28, HO.angle_left_y - 28
    return [(HO.drive_x + k * 45, yr) for k in (-1, 1)] + [(x + k * 20, yl) for x in RIBS for k in (-1, 1)]


def clutch_cap():
    """Cap over the cone clutch with the front bearing."""
    u, ro8 = CAP_BEAR, B08[1] / 2
    s = rz(u - 6, u, 94 + 0.7 * HO.case_wall) + rz(u - 4, u + B08[2] + 5, ro8 + 7)
    s = s - rz(u, u + B08[2], ro8) - rz(u - 7, u + 1, 29) - rz(u + B08[2] - 1, u + B08[2] + 6, 25)
    return solid(fuse(s, *heads(92, 8, u - 0.1, 10, 5, pi / 8)))


def lid():
    """Lid over the spur gears with the collar below the turret floor."""
    x0, ya, t = HO.drive_x, HO.aux_y, 6.0
    ro7 = B07[1] / 2
    s = fuse(rod((x0, ya, LID), (x0, ya, LID + t), 62), block((x0 - 62, x0 + 62), (ya, 0), (LID, LID + t)),
             rod((x0, 0, LID), (x0, 0, LID + t), HO.collar_radius))
    ring = rod((x0, 0, LID), (x0, 0, LID + 20), HO.collar_radius) - rod((x0, 0, LID - 1), (x0, 0, LID + 21), HO.collar_radius - 6)
    s += ring + rod((x0, 0, LID), (x0, 0, LID + B07[2] + 3), ro7 + 7)
    for k in range(3):                                    # lugs of the collar
        a = pi / 2 + 2 * pi * k / 3
        s += rod((x0 + 133 * cos(a), 133 * sin(a), LID + 12), (x0 + 133 * cos(a), 133 * sin(a), LID + 20), 12)
    s -= rod((x0, 0, LID - 1), (x0, 0, LID + B07[2]), ro7) + rod((x0, 0, LID - 1), (x0, 0, LID + 30), 24)
    s -= rod((x0, -PITCH, LID - 1), (x0, -PITCH, LID + 5), IDLER_BEAR[0] / 2 + 0.05)
    at = [(x0 + k * 54, y) for k in (-1, 1) for y in (ya, -PITCH - 12)] + [(x0, ya - 55)]
    nuts = [Pos(x, y, LID + t - 0.1) * h for x, y in at for h in heads(0, 1, 0, 13, 5.5)]
    return solid(fuse(s, *nuts))


STRUT_TOP = hu.BELLY_TOP + hu.ST.cross_height              # stiffeners across the belly plate carry the angle bars
STRUTS = [hu.ST.cross_x_first - k * hu.ST.cross_pitch - hu.ST.cross_thickness / 2 for k in (2, 3)]


RIBS = (HO.drive_x - 95.0, HO.drive_x + 55.0)            # left feet of the case, between the stiffeners


def angle_top() -> float:
    return STRUT_TOP + HO.angle_thickness


def angles():
    """The two angle bars across the stiffeners, the upright leg on the outside; the torsion bars pass below."""
    s, t = HO.angle_size, HO.angle_thickness
    x = (STRUTS[1] - 15, STRUTS[0] + 15)
    out = []
    for outer, k in ((HO.angle_right_y, 1), (HO.angle_left_y, -1)):
        flat = block(x, (outer, outer + k * s), (STRUT_TOP, STRUT_TOP + t))
        web = block(x, (outer, outer + k * t), (STRUT_TOP, STRUT_TOP + s))
        b = flat + web
        for px, py in feet():
            if min(outer, outer + k * s) < py < max(outer, outer + k * s):
                b -= rod((px, py, STRUT_TOP - 1), (px, py, STRUT_TOP + t + 1), 5.3)
        out.append(solid(b))
    return out


def foot_bolt():
    """M10 bolt with nut, origin on the top of the foot."""
    return solid(rz(-10 - HO.angle_thickness - 10, 1, 5) + heads(0, 1, 0, 17, 7)[0] + heads(0, 1, -10 - HO.angle_thickness, 17, 8, d=-1)[0])


# ---- assembly ------------------------------------------------------------------------

# part: (function, material, colour)
PARTS = {
    "main_yoke": (lambda: yoke(MS), "steel", "steel"), "main_cross": (lambda: cross(MS), "steel", "gear"),
    "main_tube": (lambda: shaft_tube(MS, REAR.length), "steel", "steel"), "main_slider": (lambda: shaft_slider(MS, REAR.length), "steel", "steel"),
    "main_bolts": (lambda: bolts(MS, False), "steel", "gear"), "main_studs": (lambda: bolts(MS, True), "steel", "gear"),
    "aux_yoke": (lambda: yoke(AS), "steel", "steel"), "aux_cross": (lambda: cross(AS), "steel", "gear"),
    "aux_tube": (lambda: shaft_tube(AS, AUX.length), "steel", "steel"), "aux_slider": (lambda: shaft_slider(AS, AUX.length), "steel", "steel"),
    "aux_bolts": (lambda: bolts(AS, False), "steel", "gear"),
    "mid_shaft": (mid_shaft, "steel", "gear"), "mid_flange": (mid_flange, "steel", "steel"), "mid_cover": (mid_cover, "steel", "cover"),
    "bevel_shaft": (aux_shaft, "steel", "gear"), "clutch_cone": (clutch_cone, "steel", "steel"), "clutch_bell": (clutch_bell, "steel", "steel"), "upright_shaft": (up_shaft, "steel", "gear"),
    "idler_gear": (idler_gear, "steel", "gear"), "idler_axle": (idler_axle, "steel", "steel"), "centre_gear": (centre_gear, "steel", "gear"),
    "coupling_disc": (coupling_disc, "bronze", "bronze"), "claw_shaft": (claw_shaft, "steel", "steel"), "upper_driver": (upper_driver, "steel", "steel"),
    "housing": (housing, "alu", "housing"), "clutch_cap": (clutch_cap, "alu", "cover"), "housing_lid": (lid, "alu", "cover"),
    "angle_right": (lambda: angles()[0], "steel", "steel"), "angle_left": (lambda: angles()[1], "steel", "steel"),
    "foot_bolt": (foot_bolt, "steel", "steel"),
    "bearing_6014": (lambda: bearing_outer(*B14), "steel", "steel"), "bearing_6007": (lambda: bearing_outer(*B07), "steel", "steel"),
    "bearing_6008": (lambda: bearing_outer(*B08), "steel", "steel"),
}


def build_parts() -> dict[str, tuple]:
    from . import bilge
    return PARTS | bilge.PARTS


def along(m: np.ndarray, z: float) -> np.ndarray:
    out = m.copy()
    out[:3, 3] = m[:3, 3] + z * m[:3, 2]
    return out


def assembly(crank: float = 0.0, selector: float = 0.0) -> list[tuple[str, str, np.ndarray, str | None]]:
    """(instance, part, matrix, body) with the crank turned by `crank` degrees. body: a key of
    RATE for parts that turn evenly about their own Z axis, "joint" for the parts of the cardan
    shafts between the flange yokes, "pump", "sleeve" and "selector" for the parts of bilge.py that move by
themselves, None for parts that stand still. selector: 0 turret, 1 off, 2 bilge pump; the shaft
behind the clutch and the pump turn with the crank here in every position."""
    from . import bilge
    out = []
    for c, kind in ((REAR, "main"), (FRONT, "main"), (AUX, "aux")):
        pose = c.pose(crank)
        for k in ("yoke_1", "yoke_2"):
            sg = "" if k == "yoke_1" else "-"
            out.append((f"{c.name}_{k}", f"{kind}_yoke", pose[k], sg + kind))
            part = "main_studs" if c is REAR and k == "yoke_1" else f"{kind}_bolts"
            out.append((f"{c.name}_bolts_{k[-1]}", part, pose[k], sg + kind))
        for k in ("cross_1", "cross_2", "tube", "slider"):
            out.append((f"{c.name}_{k}", f"{kind}_{k.split('_')[0]}", pose[k], "joint"))
    centre = frame((HO.drive_x, 0, HO.spur_z), Z, -Y)      # a tooth points at the idler
    idler = frame((HO.drive_x, -PITCH, HO.spur_z), Z, Y)
    # the idler has a gap towards both neighbours (34 teeth)
    idler = spin(idler, pi / HO.spur_teeth)
    turning = [("mid_shaft", "mid_shaft", M_MAIN, "main"), ("mid_flange_front", "mid_flange", M_MAIN, "main"),
               ("mid_flange_rear", "mid_flange", frame(MID, -X, VERT), "-main"),
               ("bevel_shaft", "bevel_shaft", M_AUX, "clutched"), ("clutch_cone", "clutch_cone", along(M_AUX, bilge.cone_open(selector) * BI["drive"].cone_travel), "clutched"),
               ("clutch_bell", "clutch_bell", M_AUX, "aux"),
               ("upright_shaft", "upright_shaft", M_UP, "up"), ("idler_gear", "idler_gear", idler, "idler"),
               ("centre_gear", "centre_gear", centre, "centre")]
    low = along(centre, LOW - HO.spur_z)
    high = along(centre, HIGH - HO.spur_z)
    turning += [("coupling_disc_lower", "coupling_disc", along(low, 0.5), "centre"), ("claw_shaft", "claw_shaft", low, "centre"),
                ("coupling_disc_upper", "coupling_disc", along(high, -0.5 - CO.disc), "centre"), ("upper_driver", "upper_driver", high, "centre")]
    for n, p, m, body in turning:
        out.append((n, p, spin(m, radians((-1 if body[0] == "-" else 1) * RATE[body.lstrip("-")] * crank)), body))
    eye = np.eye(4)
    out += [(n, n, eye, None) for n in ("housing", "housing_lid", "angle_right", "angle_left")]
    out += [("clutch_cap", "clutch_cap", M_AUX, None), ("idler_axle", "idler_axle", along(idler, 0), None),
            ("mid_cover_front", "mid_cover", along(M_MAIN, TUBE_END), None), ("mid_cover_rear", "mid_cover", along(frame(MID, -X, VERT), TUBE_END), None)]
    out += [(f"foot_bolt_{k + 1}", "foot_bolt", frame((x, y, angle_top() + 10), Z, X), None) for k, (x, y) in enumerate(feet())]
    b = [("bearing_6014", along(M_MAIN, z - B14[2] / 2)) for z in (-SPAN, SPAN)]
    b += [("bearing_6007", along(M_AUX, z)) for z in AUX_BEAR] + [("bearing_6007", along(M_UP, z)) for z in UP_BEAR]
    b += [("bearing_6007", along(centre, z)) for z in (-5 - B07[2], HO.spur_width + 3)] + [("bearing_6008", along(M_AUX, CAP_BEAR))]
    out += [(f"bearing_{k + 1}", p, m, None) for k, (p, m) in enumerate(b)]
    return out + bilge.assembly(crank, selector)
