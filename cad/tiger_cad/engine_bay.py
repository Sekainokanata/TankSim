"""Things fixed to the walls of the engine bay of Tiger 131: the fan gearbox on
each side wall with its cardan shaft, the bearings and shafts inside the fan
ducts, and the fuel pipes between tanks, valves and engine.

Dimensions and sources: params/engine_bay.yaml. Units are millimetres.

Frame: vehicle frame (X forward, Y left, Z up). Everything is designed on the
left side; the right side is its mirror image. Parts that turn have their own
frame with the axis along local Z, pointing outwards (drive shafts), up through
the fan (fan shafts) or from the lower to the upper bevel gear (shaft in the
gearbox). A shaft and its mirror image turn the same way about these axes, as
the two side outputs of the engine do.
"""
from __future__ import annotations

from math import atan2, cos, degrees, pi, radians, sin, tan

import numpy as np
from build123d import Axis, Cone, Plane, Pos, RegularPolygon, Rot, Sphere, extrude

from . import engine_aux as ea
from . import hull as hu
from .drive_gears import Bevel, bevel_gear
from .engine_aux import bar, fuse
from .hull import block, disc, frame, mirrored, put, rod, solid
from .params import load

P = load("engine_bay")
WG, CA, SE, IN, FU = (P[k] for k in ("wall_gearbox", "cardan", "seal", "insert", "fuel"))
EB = hu.EB
FD = ea.FD
CLEAR = 0.2                                        # running clearance

ENGINE = np.diag([-1.0, -1.0, 1.0, 1.0])           # engine frame in the vehicle
ENGINE[:3, 3] = (EB.engine_x, 0, EB.crank_z)
MIRROR = np.diag([1.0, -1.0, 1.0, 1.0])

# ---- where the shafts run (left side) -------------------------------------

_a = radians(FD.drive_angle)
OUT = np.array([sin(_a), cos(_a), 0.0])             # side output of the engine
FLANGE = np.array([EB.engine_x - FD.drive_flange_x, FD.drive_flange_y, EB.crank_z + ea.FAN_Z])
JOINT1 = FLANGE + CA.joint_gap * OUT
_y2 = WG.flange_y - CA.joint_gap
# both joints bend by the same angle, so that the box is driven evenly
JOINT2 = np.array([JOINT1[0] + (_y2 - JOINT1[1]) * tan(_a / 2), _y2, JOINT1[2]])
CARDAN = (JOINT2 - JOINT1) / np.linalg.norm(JOINT2 - JOINT1)
CARDAN_LENGTH = float(np.linalg.norm(JOINT2 - JOINT1))

Y, VERT = np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
_fx, _fz = hu.fan_axis()
A1 = np.array([JOINT2[0], WG.shaft_y, JOINT2[2]])   # input shaft meets the shaft in the box
A2 = np.array([_fx, WG.shaft_y, _fz])               # and the fan drive axis
UP = (A2 - A1) / np.linalg.norm(A2 - A1)            # along the shaft in the box
SPAN = float(np.linalg.norm(A2 - A1))
_s, _c = hu._tilt(hu.CO.fan_tilt)
FLOW = np.array([-_s, 0.0, _c])                     # through the fans
FANS = [np.array([_fx, y, _fz]) for y in hu.fan_ys()]

G_IN = Bevel(int(WG.input_teeth), int(WG.input_mate_teeth), WG.module, WG.input_face, WG.module)
G_LOW = Bevel(int(WG.input_mate_teeth), int(WG.input_teeth), WG.module, WG.input_face, WG.module)
G_HIGH = Bevel(int(WG.output_mate_teeth), int(WG.output_teeth), WG.module, WG.output_face, WG.module)
G_OUT = Bevel(int(WG.output_teeth), int(WG.output_mate_teeth), WG.module, WG.output_face, WG.module)
G_DRIVE = Bevel(int(IN.drive_teeth), int(IN.fan_teeth), IN.module, IN.face, IN.module)
G_FAN = Bevel(int(IN.fan_teeth), int(IN.drive_teeth), IN.module, IN.face, IN.module)

SHAFT_RATIO = -G_IN.z / G_LOW.z                     # shaft in the box over the cardan shaft, about UP
MAIN_RATIO = G_IN.z / G_LOW.z * G_HIGH.z / G_OUT.z  # fan drive shaft over the cardan shaft
FAN_RATIO = MAIN_RATIO * G_DRIVE.z / G_FAN.z        # fan over the cardan shaft, about FLOW


# ---- helpers ----------------------------------------------------------------

def rz(z0, z1, r, r_in=0.0):
    """Cylinder or ring about local Z."""
    z0, z1 = min(z0, z1), max(z0, z1)
    s = rod((0, 0, z0), (0, 0, z1), r)
    return s - rod((0, 0, z0 - 1), (0, 0, z1 + 1), r_in) if r_in else s


def tooth(b: Bevel, axis, contact, gap: bool, m: np.ndarray):
    """Gear with its apex at the origin of the shaft frame m, on the side of `axis`
    (vehicle direction); a tooth, or a gap, points at `contact`."""
    f = frame((0, 0, 0), axis, contact)
    g = bevel_gear(b)
    if gap:
        g = g.rotate(Axis.Z, 180 / b.z)
    turn = np.eye(4)
    turn[:3, :3] = m[:3, :3].T @ f[:3, :3]
    return put(g, turn)


def bearing_inner(z0, d, od, w):
    """Inner ring with its balls."""
    t, rm = (od - d) / 2, (od + d) / 4
    n = int(2 * pi * rm / (0.72 * t))
    balls = [Pos(rm * cos(2 * pi * k / n), rm * sin(2 * pi * k / n), z0 + w / 2) * Sphere(0.29 * t) for k in range(n)]
    return fuse(rz(z0, z0 + w, d / 2 + 0.28 * t, d / 2 - 0.5), *balls)


def bearing_outer(d, od, w):
    """Outer ring, z = 0 at one face."""
    from build123d import Torus
    t, rm = (od - d) / 2, (od + d) / 4
    return solid(rz(0, w, od / 2, od / 2 - 0.28 * t) - Pos(0, 0, w / 2) * Torus(rm, 0.29 * t + 0.15))


def heads(circle, n, z, size=10, height=4, start=0.0, d=1):
    """Ring of bolt heads standing on the plane z."""
    return [extrude(Plane((circle * cos(a), circle * sin(a), z), z_dir=(0, 0, d)) * RegularPolygon(size / 2, 6, major_radius=False), height)
            for a in (start + 2 * pi * k / n for k in range(int(n)))]


def splined(z0, z1, r, teeth=16):
    """Shaft end with splines, tip radius r."""
    s = rz(z0, z1, r)
    z = (z0 + z1) / 2
    return s.cut(*[Rot(0, 0, 360 * k / teeth) * Pos(r, 0, z) * block((-1.4, 2), (-pi * r / teeth / 2, pi * r / teeth / 2), (-(z1 - z0), z1 - z0))
                   for k in range(teeth)])


# ---- gearbox on the wall ----------------------------------------------------

M_IN = frame(A1, Y, UP)
M_MID = frame(A1, UP, Y)
M_OUT = frame(A2, Y, UP)
NUL, QB = (35, 72, 17), (25, 52, 15)
S30, S35 = (30, 62, 16), (35, 72, 17)
IN_BEAR = (-G_IN.heel_z - 7 - NUL[2], -G_IN.heel_z - 7 - NUL[2] - QB[2])       # inner faces towards the engine
IN_FACE = WG.flange_y - WG.shaft_y
SEAL_W = 9.0
MID_BEAR = (39.0, 39.0 + S35[2] + 1.5)
OUT_BEAR = (G_OUT.heel_z + 7, G_OUT.heel_z + 7 + S30[2] + 1.0)
NECK_END = OUT_BEAR[1] + S30[2] + 8


def wall_input():
    """Bevel shaft on the engine side with its coupling flange."""
    h = G_IN.heel_z
    s = tooth(G_IN, -Y, UP, False, M_IN)
    s += rz(-h - 7, -h + 0.2, 23)
    s += rz(IN_BEAR[0], -h - 2, NUL[0] / 2) + rz(IN_FACE + 6, IN_BEAR[0] + 1, QB[0] / 2)
    s += rz(IN_FACE + 7, IN_BEAR[1], WG.seal_id / 2) + rz(IN_FACE, IN_FACE + 7.5, CA.flange_radius)
    s += bearing_inner(IN_BEAR[0], *NUL) + bearing_inner(IN_BEAR[1], *QB)
    a = atan2(VERT @ M_IN[:3, 1], VERT @ M_IN[:3, 0]) + pi / 6                      # bolts of the joint flange
    s = s.cut(*[Pos(CA.bolt_circle * cos(a + k * pi / 3), CA.bolt_circle * sin(a + k * pi / 3), 0) * rz(IN_FACE - 1, IN_FACE + 9, 3.6)
                for k in range(6)])
    s -= rz(IN_FACE - 1, IN_FACE + 4, 16)
    s += heads(0, 1, IN_FACE + 4.2, 21, 3.9, d=-1)[0]
    return solid(s)


def wall_shaft():
    """Shaft in the box with a bevel gear outside each crossing."""
    a, b, r = G_LOW.heel_z, SPAN + G_HIGH.heel_z, WG.shaft_radius
    s = rz(-a - 14, b + 15, r)
    s += tooth(G_LOW, -UP, -Y, True, M_MID) + rz(-a - 6, -a + 0.2, 22) + heads(0, 1, -a - 14, 30, 8)[0]
    high = tooth(G_HIGH, UP, Y, False, M_MID)
    s += Pos(0, 0, SPAN) * high + rz(b - 0.2, b + 6, 26) + heads(0, 1, b + 6, 30, 8)[0]
    s += rz(MID_BEAR[0], MID_BEAR[0] + S35[2], S35[0] / 2)
    s += bearing_inner(MID_BEAR[0], *S35) + bearing_inner(MID_BEAR[1], *S30)
    return solid(s)


def wall_output():
    """Bevel shaft that reaches through the wall into the first fan drive."""
    h = G_OUT.heel_z
    end = FANS[0][1] - A2[1] - HOLLOW_END + 45
    s = tooth(G_OUT, Y, UP, True, M_OUT) + rz(h - 0.2, OUT_BEAR[0], 24)
    s += rz(h - 1, NECK_END + 6, S30[0] / 2) + rz(NECK_END, end - 47, 14) + splined(end - 48, end, IN.through_radius)
    s += bearing_inner(OUT_BEAR[0], *S30) + bearing_inner(OUT_BEAR[1], *S30)
    return solid(s)


def _cyl(o, d, a, b, r):
    return rod(o + a * d, o + b * d, r)


def wall_box():
    """Light alloy case with feet, oil pump and filler neck, bolted to the engine wall."""
    t, back = WG.wall, WG.back_y - A2[1]
    lo, hi = -G_LOW.heel_z - 19, SPAN + G_HIGH.heel_z + 19
    r1, r2 = G_LOW.r + 9, G_HIGH.r + 6.5
    ri = NUL[1] / 2 + t
    outer = fuse(_cyl(A1, UP, lo - t, SPAN - 45, r1 + t), _cyl(A1, UP, SPAN - 52, hi + t, r2 + t),
                 _cyl(A1, Y, IN_BEAR[1] - SEAL_W - 1, 0, ri), _cyl(A2, Y, 0, back, G_OUT.r + 5 + t),
                 _cyl(A2, Y, back - 5, NECK_END, S30[1] / 2 + t))
    # feet on the wall, inside the ring of the water seal
    side_ = np.cross(Y, UP)
    for q in (0, 55, -55, 112, -112):
        d = cos(radians(q)) * UP + sin(radians(q)) * side_
        p = A2 + 88 * d
        wall_y = EB.wall_y - 0.2 - A2[1]
        outer += _cyl(p, Y, wall_y - 26, wall_y, 13)
        arm = extrude(Plane(tuple(A2 + (wall_y - 14) * Y), x_dir=tuple(d), z_dir=tuple(Y)) * Pos(66, 0) * _rect(48, 20), 14)
        outer += arm
    # oil pump at the lower end, filler neck, strainer cover
    outer += _cyl(A1, UP, lo - t - WG.pump_length, lo, WG.pump_radius) + _cyl(A1, UP, lo - t - 6, lo, r1 + t)
    outer += _cyl(A1, UP, lo - t - WG.pump_length - 7, lo - t - WG.pump_length + 1, 12)
    top = A1 + 0.62 * SPAN * UP
    z = np.array([0, 0, 1.0])
    outer += rod(top, top + 78 * z, 17) + rod(top + 78 * z, top + 90 * z, 21)
    # inside
    inner = fuse(_cyl(A1, UP, lo, MID_BEAR[0] - 1, r1), _cyl(A1, UP, MID_BEAR[1] + S30[2] + 1, hi, r2),
                 _cyl(A1, Y, -G_IN.heel_z - 6, 0, G_IN.r + 5), _cyl(A2, Y, 0, OUT_BEAR[0] - 1, G_OUT.r + 5))
    inner = fuse(inner, _cyl(A1, UP, MID_BEAR[0] - 2, MID_BEAR[0] + S35[2], S35[1] / 2), _cyl(A1, UP, MID_BEAR[1], hi, S30[1] / 2),
                 _cyl(A1, UP, MID_BEAR[0], MID_BEAR[1] + 5, 27),
                 _cyl(A1, Y, IN_BEAR[0], 0, NUL[1] / 2), _cyl(A1, Y, IN_BEAR[1], 0, QB[1] / 2),
                 _cyl(A1, Y, IN_BEAR[1] - SEAL_W - 2, 0, WG.seal_id / 2 + CLEAR),
                 _cyl(A2, Y, 0, OUT_BEAR[0] + S30[2], S30[1] / 2), _cyl(A2, Y, 0, OUT_BEAR[1] + S30[2], S30[1] / 2),
                 _cyl(A2, Y, 0, NECK_END + 1, 16.5), rod(top + 0.35 * r2 * z, top + 86 * z, 13))
    s = outer - inner
    # bolts of the feet and round the cover of the upper gear
    for q in (0, 55, -55, 112, -112):
        d = cos(radians(q)) * UP + sin(radians(q)) * side_
        p = A2 + 88 * d
        s += extrude(Plane(tuple(p + (EB.wall_y - 26.0 - A2[1]) * Y), z_dir=(0, -1, 0)) * RegularPolygon(6.5, 6, major_radius=False), 6)
    m = frame(A1, UP, Y)
    for z0, r, d in ((hi + t, r2 - 2, 1), (lo - t - WG.pump_length, WG.pump_radius - 6, -1)):
        s += fuse(*[put(h, m) for h in heads(r, 6, z0 - 0.1 * d, 10, 4.5, d=d)])
    return solid(s)


def _rect(w, h):
    from build123d import Rectangle
    return Rectangle(w, h)


# ---- cardan shaft -----------------------------------------------------------

M_Y1 = frame(JOINT1, OUT, VERT)                     # joint yokes: local X = axis of the ears
M_Y2 = frame(JOINT2, -Y, VERT)
M_TUBE = frame(JOINT1, CARDAN, VERT)                # ears of the tube along local Y


def _ears(axis: int, z0, z1, r_in, r_out):
    """Pair of ears whose bores lie on local X (0) or Y (1), from z0 to the joint at z = 0."""
    s = []
    for k in (-1, 1):
        x = tuple(sorted((k * r_in, k * r_out)))
        w = (-CA.ear_radius, CA.ear_radius)
        e = block(x, w, tuple(sorted((z0, 0.0)))) + rod((x[0], 0, 0), (x[1], 0, 0), CA.ear_radius)
        s.append(e if axis == 0 else e.rotate(Axis.Z, 90))
    return fuse(*s)


def cardan_flange():
    """Flange yoke; origin at the joint, the flange lies at -Z. Six M6 bolts hold it."""
    g = CA.joint_gap
    s = rz(-g, -g + 6, CA.flange_radius) + _ears(0, -g + 5, 0, 15, 25)
    s -= rod((-40, 0, 0), (40, 0, 0), CA.cross_radius)
    start = pi / 6
    for h in heads(CA.bolt_circle, CA.flange_bolts, -g + 6, 10, 4, start):
        s += h
    for h in heads(CA.bolt_circle, CA.flange_bolts, -g - 14, 10, 5, start):
        s += h
    for k in range(int(CA.flange_bolts)):
        a = start + 2 * pi * k / CA.flange_bolts
        s += Pos(CA.bolt_circle * cos(a), CA.bolt_circle * sin(a), 0) * rz(-g - 15, -g + 7, 3)
    return solid(s)


def cardan_cross():
    r, h = CA.cross_radius - 0.05, CA.cross_half
    return solid(rod((-h, 0, 0), (h, 0, 0), r) + rod((0, -h, 0), (0, h, 0), r) + rz(-9, 9, 11))


def cardan_tube():
    """Tube with a yoke at both ends and the splined sleeve that takes up the length."""
    L, r = CARDAN_LENGTH, CA.tube_radius
    a = 20.0
    s = _ears(1, a, 0, 15, 25) + Pos(0, 0, L) * _ears(1, -a, 0, 15, 25)
    s += rz(a - 1, a + 8, 25) + rz(L - a - 8, L - a + 1, 25)
    s += rz(a + 7, L - a - 7, r) - rz(a + 14, L - a - 14, r - CA.tube_wall)
    s += rz(L - a - 58, L - a - 7, r + 5) + rz(L - a - 66, L - a - 57, r + 7)
    for z in (0, L):
        s -= rod((0, -40, z), (0, 40, z), CA.cross_radius)
    return solid(s)


def cardan_pose(turn: float) -> dict[str, np.ndarray]:
    """Matrices of the left cardan shaft (exact joint geometry) when the engine
    flange has turned by `turn` degrees about OUT."""
    def spin(m, a):
        q = m.copy()
        c, s = cos(a), sin(a)
        q[:3, 0], q[:3, 1] = c * m[:3, 0] + s * m[:3, 1], -s * m[:3, 0] + c * m[:3, 1]
        return q
    t = radians(turn)
    y1 = spin(M_Y1, t)
    e1 = y1[:3, 0]                                          # ears of the engine yoke
    e2 = np.cross(CARDAN, e1)
    e2 /= np.linalg.norm(e2)                                # ears of the tube
    y2 = spin(M_Y2, -t)
    cross1 = frame(JOINT1, np.cross(e1, e2), e1)
    cross2 = frame(JOINT2, np.cross(y2[:3, 0], e2), y2[:3, 0])
    return {"cardan_flange_engine": y1, "cardan_flange_box": y2, "cardan_cross_1": cross1, "cardan_cross_2": cross2,
            "cardan_tube": frame(JOINT1, CARDAN, np.cross(e2, CARDAN))}


# ---- seal between wall and duct -----------------------------------------------

M_SEAL = frame((_fx, 0, _fz), Y, UP)
DUCT_Y = hu.CO.centre_y - hu.CO.radiator_width / 2          # face of the duct


def seal_rubber():
    c = 0.1
    return solid(rz(hu.WALL_OUT + c, DUCT_Y - c, SE.wall_ring_circle + SE.ring_width / 2, hu.CO.shaft_hole_radius + 3))


def seal_wall_ring():
    y, r, w = EB.wall_y - 0.1, SE.wall_ring_circle, SE.ring_width / 2
    return solid(fuse(rz(y - SE.ring_plate, y, r + w, r - w), *heads(r, SE.wall_ring_bolts, y - SE.ring_plate + 0.1, 10, 4, d=-1)))


def seal_duct_ring():
    y, r, w = DUCT_Y + hu.CO.duct_wall + 0.1, SE.duct_ring_circle, SE.ring_width / 2
    return solid(fuse(rz(y, y + SE.ring_plate, r + w, r - w), *heads(r, SE.duct_ring_bolts, y + SE.ring_plate - 0.1, 10, 4)))


# ---- drives inside the ducts ----------------------------------------------------

B7 = (IN.bearing_id, IN.bearing_od, IN.bearing_width)
HOLLOW_END = G_DRIVE.heel_z * (1 - G_DRIVE.width / G_DRIVE.cone_distance) + IN.hollow_length      # from the fan axis to the open end
DRIVE_BEAR = (-G_DRIVE.heel_z - 6 - B7[2], -G_DRIVE.heel_z - 6 - 2 * B7[2] - 13)
FAN_BEAR = (G_FAN.heel_z + 6, G_FAN.heel_z + 6 + B7[2] + 2)
PLANE = hu.CO.fan_plane                                  # fan plane above the drive axis
M_HOLLOW = [frame(f, Y, FLOW) for f in FANS]
M_FAN = [frame(f, FLOW, Y) for f in FANS]                # local Y = FLOW x Y
M_THROUGH = frame(FANS[0], Y, FLOW)


def hollow_shaft():
    """Hollow bevel shaft on the drive axis, apex of the gears at the origin."""
    h, r, ri = G_DRIVE.heel_z, B7[0] / 2, IN.through_radius + 0.3
    s = tooth(G_DRIVE, -Y, FLOW, False, M_HOLLOW[0]) + rz(-h - 6, -h + 0.2, 24) + rz(-HOLLOW_END, -h, r)
    s -= rz(-HOLLOW_END - 1, 0, ri)
    s += rz(DRIVE_BEAR[1] - 9, DRIVE_BEAR[1], 24, r - 1)                            # shaft nut
    s += bearing_inner(DRIVE_BEAR[0], *B7) + bearing_inner(DRIVE_BEAR[1], *B7)
    return solid(s)


def fan_shaft():
    """Shaft of one fan with its bevel gear, steel hub, six bolts and nut."""
    h, r = G_FAN.heel_z, B7[0] / 2
    s = tooth(G_FAN, FLOW, -Y, True, M_FAN[0]) + rz(h - 0.2, h + 6, 24) + rz(h - 8, FAN_BEAR[1] + B7[2] + 3, r)
    top = PLANE - 12.2                                  # underside of the fan disc
    s += rz(FAN_BEAR[1] + B7[2] + 2, top + 1, 15) + rz(top - 26, top, 24) + rz(top - 9, top, IN.hub_radius)
    s += rz(top, top + 12, 10) + heads(0, 1, top, 30, 11)[0]
    s += fuse(*heads(32, 6, top + 8.4, 10, 3.5, pi / 6))
    s += fuse(*[Pos(32 * cos(a), 32 * sin(a), 0) * rz(top - 2, top + 9, 3) for a in (pi / 6 + k * pi / 3 for k in range(6))])
    s += bearing_inner(FAN_BEAR[0], *B7) + bearing_inner(FAN_BEAR[1], *B7)
    return solid(s)


def through_shaft():
    """Splined shaft that carries the drive on to the outer fan; origin at the first fan."""
    r, z0 = IN.through_radius, -HOLLOW_END + 60
    z1 = z0 + IN.through_length
    return solid(rz(z0 + 60, z1 - 45, r - 1.5) + splined(z0, z0 + 61, r) + splined(z1 - 46, z1, r))


def fan_insert():
    """Bearing housing of one fan with the flange that hangs on the guide vanes.
    Own frame like the hollow shaft: Z = drive axis outwards, X = through the fan."""
    rb, r1 = IN.body_radius, B7[1] / 2 + 6
    x = lambda a, b, r: rod((a, 0, 0), (b, 0, 0), r)  # noqa: E731
    f = PLANE + IN.flange_z                             # upper face of the flange
    z0 = DRIVE_BEAR[1] - 12
    z1 = z0 + 2 * IN.body_half
    top = FAN_BEAR[1] + B7[2] + 7
    outer = rz(z0, z1, rb) + x(0, top, r1) + x(f - IN.flange_plate, f, IN.flange_radius)
    for k in range(8):                                  # ribs under the flange
        outer += block((8, f - 1), (40, IN.stud_circle - 10), (-2.5, 2.5)).rotate(Axis.X, 45 * k + 22.5) & \
            Pos(f, 0, 0) * Rot(0, -90, 0) * Cone(IN.stud_circle - 6, 40, f - 8, align=ea.MIN)
    g = G_FAN.r + 3.5
    inner = rz(-G_DRIVE.heel_z - 5, z1 - 6, rb - 6) + x(0, FAN_BEAR[0] - 1, g)
    inner = fuse(inner, rz(DRIVE_BEAR[0], 0, B7[1] / 2), rz(DRIVE_BEAR[1], 0, B7[1] / 2), rz(z0 - 1, 0, B7[0] / 2 + 6.8),
                 rz(0, r1 + 4, 20), x(0, FAN_BEAR[1] + B7[2], B7[1] / 2), x(0, top + 1, 18.5))
    s = outer - inner
    a = [pi / 8 + 2 * pi * k / IN.studs for k in range(int(IN.studs))]
    for q in a:                                         # stud nuts
        o = (f - 0.1, IN.stud_circle * cos(q), IN.stud_circle * sin(q))
        s += extrude(Plane(o, z_dir=(1, 0, 0)) * RegularPolygon(6.5, 6, major_radius=False), 4.5)
    return solid(s)


# ---- assembly ---------------------------------------------------------------

def _shift(m, z):
    q = m.copy()
    q[:3, 3] += z * m[:3, 2]
    return q


def left_drive() -> list[tuple[str, str, np.ndarray, str | None]]:
    """(instance, part, matrix, turning body) of the left fan drive at rest."""
    I = np.eye(4)
    c = cardan_pose(0.0)
    out = [("wall_box", "wall_box", I, None),
           ("wall_input", "wall_input", M_IN, "cardan"), ("wall_shaft", "wall_shaft", M_MID, "wall_shaft"),
           ("wall_output", "wall_output", M_OUT, "main"),
           ("cardan_flange_engine", "cardan_flange", c["cardan_flange_engine"], "cardan"),
           ("cardan_flange_box", "cardan_flange", c["cardan_flange_box"], "cardan_box"),
           ("cardan_cross_1", "cardan_cross", c["cardan_cross_1"], "cross_1"),
           ("cardan_cross_2", "cardan_cross", c["cardan_cross_2"], "cross_2"),
           ("cardan_tube", "cardan_tube", c["cardan_tube"], "tube"),
           ("fan_through_shaft", "through_shaft", M_THROUGH, "main")]
    out += [(n, n, M_SEAL, None) for n in ("seal_rubber", "seal_wall_ring", "seal_duct_ring")]
    out += [("bearing_input_1", "bearing_6207", _shift(M_IN, IN_BEAR[0]), None),
            ("bearing_input_2", "bearing_6205", _shift(M_IN, IN_BEAR[1]), None),
            ("bearing_shaft_1", "bearing_6207", _shift(M_MID, MID_BEAR[0]), None),
            ("bearing_shaft_2", "bearing_6206", _shift(M_MID, MID_BEAR[1]), None),
            ("bearing_output_1", "bearing_6206", _shift(M_OUT, OUT_BEAR[0]), None),
            ("bearing_output_2", "bearing_6206", _shift(M_OUT, OUT_BEAR[1]), None)]
    for k in (0, 1):
        out += [(f"fan_insert_{k + 1}", "fan_insert", M_HOLLOW[k], None),
                (f"fan_hollow_shaft_{k + 1}", "hollow_shaft", M_HOLLOW[k], "main"),
                (f"fan_shaft_{k + 1}", "fan_shaft", M_FAN[k], "fan")]
        out += [(f"bearing_drive_{k + 1}{j + 1}", "bearing_6207", _shift(M_HOLLOW[k], DRIVE_BEAR[j]), None) for j in (0, 1)]
        out += [(f"bearing_fan_{k + 1}{j + 1}", "bearing_6207", _shift(M_FAN[k], FAN_BEAR[j]), None) for j in (0, 1)]
    return out


# parts that are their own mirror image keep one shape for both sides
SYMMETRIC = {"cardan_flange", "cardan_cross", "cardan_tube", "through_shaft", "seal_rubber", "seal_wall_ring", "seal_duct_ring",
             "bearing_6205", "bearing_6206", "bearing_6207"}


# ---- fuel ------------------------------------------------------------------------

WALL_X = hu.FW.x_front - hu.FW.thickness                 # rear face of the bulkhead
VX = WALL_X - 21                                         # connections of the valves
PUMPS = [np.array([EB.engine_x - x, -(ea.al.FUEL_FLANGE_Y - 48.1), EB.crank_z + ea.OZ]) for x in (ea.FP.x1, ea.FP.x2)]
CARB_X = [EB.engine_x - x for x in (ea.eb.IN.carb_x1, ea.eb.IN.carb_x2)]
CARB_IN = ea.eb.IN.channel_y - ea.eb.IN.carb_width / 2  # inner face of the carburettors
MANIFOLD_IN = ea.eb.IN.channel_y - 48                    # inner edge of their flanges
FLANGE_Z = EB.crank_z + ea.eb.IN.carb_flange_z
UP_X, UP_Z = FU.wall_tank_x, FU.wall_tank_z              # pipe of the upper tank goes through the engine room wall
VENT_X, VENT_Z = FU.wall_vent_x, FU.wall_vent_z
OUT_X, OUT_Z = FU.wall_out_x, FU.wall_out_z              # end of the vent pipe


def _unit(a, b):
    d = np.asarray(b, float) - np.asarray(a, float)
    return d / np.linalg.norm(d)


def nut(p, d, af, length=16.0, bore=0.0):
    """Union nut from p along d."""
    s = extrude(Plane(tuple(p), z_dir=tuple(d)) * RegularPolygon(af / 2, 6, major_radius=False), length)
    p, d = np.asarray(p, float), np.asarray(d, float)
    return s - rod(p - d, p + (length + 1) * d, bore) if bore else s


def line(points, bore, bend, af=0.0, wall=None, ends=(True, True), extra=()):
    """Pipe along a polyline, with a union nut at the ends; `extra` is drilled with it."""
    wall = FU.wall if wall is None else wall
    p = [np.asarray(q, float) for q in points]
    s = bar(p, bore / 2 + wall, bend)
    if af:
        for on, a, b in ((ends[0], p[0], p[1]), (ends[1], p[-1], p[-2])):
            if on:
                s += nut(a, _unit(a, b), af)
    if extra:
        s = fuse(s, *extra)
    out = [rod(a, a - _unit(a, b), bore / 2) for a, b in ((p[0], p[1]), (p[-1], p[-2]))]
    return s.cut(bar(p, bore / 2, bend), *out)


def _r(points):
    return [(x, -y, z) for x, y, z in points]


def valve_battery():
    """Block with the valves of the upper and the lower tank; levers in the fighting compartment."""
    w, h, d, y, z = FU.valve_width / 2, FU.valve_height / 2, FU.valve_depth, FU.valve_y, FU.valve_z
    s = block((WALL_X - d - 0.1, WALL_X - 0.1), (y - w, y + w), (z - h, z + h))
    s = fillet_x(s, 5)
    for k in (-1, 1):
        yy = y + k * FU.valve_pitch / 2
        s += rod((VX, yy, z - h + 1), (VX, yy, z - h - 14), 14.9)                     # to the tanks
        s += rod((VX, y + k * (w - 1), z), (VX, y + k * (w + 12), z), 12.9)           # to the other side and the filter
        s += rod((WALL_X - d - 6, yy, z + FU.spindle_dz), (WALL_X + 24, yy, z + FU.spindle_dz), 6)            # spindle through the bulkhead
        s += nut((WALL_X - d, yy, z + FU.spindle_dz), (-1, 0, 0), 24, 9)
        s += block((WALL_X + 16, WALL_X + 24), (yy - 7, yy + 7), (z + 6, z + 58)) + rod((WALL_X + 15, yy, z + 56), (WALL_X + 48, yy, z + 56), 7)
        for zz in (z - 18, z + 18):                                                    # fixing screws
            s += nut((WALL_X - d, y + k * (w - 8), zz), (-1, 0, 0), 10, 5)
    return solid(s)


def fillet_x(s, r):
    return s.fillet(r, s.edges().filter_by(Axis.X))


def _valve(k, which):
    """Connection of the left battery: 'upper'/'lower' tank at the bottom, side k = -1 inner, 1 outer."""
    if which:
        return VX, FU.valve_y + (-1 if which == "upper" else 1) * FU.valve_pitch / 2, FU.valve_z - FU.valve_height / 2 - 14.2
    return VX, FU.valve_y + k * (FU.valve_width / 2 + 12.2), FU.valve_z


def tank_pipe_upper():
    """From the rear of the upper tank through the wall and forward to the valve."""
    v = _valve(0, "upper")
    p = [(-3671, 625, UP_Z), (UP_X, 625, UP_Z), (UP_X, 540, UP_Z), (-3722, 536, 1112), (-3110, 578, 1000), (-3010, 610, 958), (VX, v[1], 975), v]
    y0, y1 = EB.wall_y, hu.WALL_OUT
    fitting = [rod((UP_X, y0 - 8, UP_Z), (UP_X, y1 + 8, UP_Z), 15)]
    fitting += [nut((UP_X, a, UP_Z), (0, d, 0), FU.nut_20, 9) for a, d in ((y1 + 0.2, 1), (y0 - 0.2, -1))]
    return solid(line(p, FU.tank_id, 24, FU.nut_20, extra=fitting))


def tank_pipe_lower():
    v = _valve(0, "lower")
    x = hu.FU.lower_x_front
    return solid(line([(x + 0.2, 700, 750), (x + 62, 700, 750), (VX - 20, v[1] + 8, 815), (VX, v[1], 880), v], FU.tank_id, 24, FU.nut_20))


def main_pipe():
    """Joins the two valve batteries, over the recess of the bulkhead."""
    v, r = _valve(-1, ""), FU.main_id / 2 + FU.wall
    x = VX - 10
    half = [v, (VX, 566, FU.valve_z), (VX - 40, 546, 1082), (-3076, 527, 1204), (-3088, 488, 1340), (-3045, 430, FU.main_z - 10), (x, 380, FU.main_z)]
    s = line(half + _r(half)[::-1], FU.main_id, 26, FU.nut_16)
    for y in (250, 0, -250):                            # clips on the bulkhead
        s += block((x - r - 2, WALL_X - 0.1), (y - 7, y + 7), (FU.main_z - r - 2, FU.main_z + r + 2)) - \
            block((x + r + 2, WALL_X - 4), (y - 8, y + 8), (FU.main_z - r, FU.main_z + r + 3)) - rod((x, y - 9, FU.main_z), (x, y + 9, FU.main_z), r - 0.5)
    return solid(s)


def fuel_filter():
    """Electric pump with filter bowl on the bulkhead beside the left lower tank."""
    r, h, y, z = FU.filter_radius, FU.filter_height, FU.filter_y, FU.filter_z
    x = WALL_X - r - 14
    s = disc(x, y, r - 8, z + 12, z + 72) + disc(x, y, r, z + 70, z + 108) + disc(x, y, r - 5, z + 106, z + h - 18) + disc(x, y, r - 10, z + h - 20, z + h)
    s += disc(x, y, 9, z, z + 14) + block((x, WALL_X - 0.1), (y - 24, y + 24), (z + 74, z + 104))
    for zz in (z + 136, z + 89):
        s += rod((x, y - r + 8, zz), (x, y - r - 12, zz), 10.9)
    for k in range(6):
        a = pi / 6 + k * pi / 3
        s += nut((x + (r - 6) * cos(a), y + (r - 6) * sin(a), z + 107.8), (0, 0, 1), 8, 4)
    return solid(s)


def _filter_port(z):
    return WALL_X - FU.filter_radius - 14, FU.filter_y - FU.filter_radius - 12.2, FU.filter_z + z


def feed_hose():
    a, b = _valve(1, ""), _filter_port(136)
    return solid(line([a, (a[0], a[1] + 28, a[2]), (b[0], b[1] - 28, b[2]), b], FU.hose_id, 22, FU.nut_13, FU.hose_wall))


def suction_hose():
    """From the filter to the lower side of the two pumps on the engine."""
    a, (p, q) = _filter_port(89), PUMPS
    z = p[2] - 82
    s = line([a, (a[0], a[1] - 40, a[2]), (-3045, 690, 880), (-3105, 590, 800), (-3170, 440, z + 6), (-3232, p[1], z), (q[0], q[1], z), (q[0], q[1], q[2] - 54.3)],
             FU.hose_id, 15, FU.nut_13, FU.hose_wall)
    s += rod((p[0], p[1], z), (p[0], p[1], p[2] - 54.3), 8.5) + nut((p[0], p[1], p[2] - 54.3), (0, 0, -1), 22, 12)
    return solid(s)


def pressure_pipe():
    """From both pumps up in front of the engine and along between the four carburettors."""
    p, q = PUMPS
    z, r = p[2] + 78, FU.pressure_id / 2 + FU.wall
    zc = FLANGE_Z + 76
    s = line([(q[0], q[1], q[2] + 54.3), (q[0], q[1], z), (-3236, p[1], z), (-3132, 192, 1220), (-3132, 158, 1300), (-3300, 20, zc - 8), (-3345, 0, zc), (CARB_X[1], 0, zc)],
             FU.pressure_id, 14, FU.nut_8, ends=(True, False))
    s += rod((p[0], p[1], p[2] + 54.3), (p[0], p[1], z), r) + nut((p[0], p[1], p[2] + 54.3), (0, 0, 1), FU.nut_8, 14)
    s += Pos(p[0], p[1], z) * Sphere(r + 4)
    for x in CARB_X:
        s += rod((x, -CARB_IN + 0.2, zc), (x, CARB_IN - 0.2, zc), 6) + rod((x - 9, 0, zc), (x + 9, 0, zc), 8.5)
        s += nut((x, CARB_IN - 0.2, zc), (0, -1, 0), 14, 4) + nut((x, -CARB_IN + 0.2, zc), (0, 1, 0), 14, 4)
    return solid(s)


def vent_pipes():
    """From the tops of both tanks of one side to the cock at the top of the bulkhead."""
    x, z = VENT_X, VENT_Z
    zt = FU.cock_z
    s = line([(x, 625, 1660), (x, 625, z), (x, 520, z), (WALL_X - 28, 470, z), (WALL_X - 28, 60, zt), (WALL_X - 28, 24.4, zt)], FU.vent_id, 13, FU.nut_10)
    r = FU.vent_id / 2 + FU.wall
    y0, y1 = EB.wall_y, hu.WALL_OUT
    s += nut((x, y1 + 0.2, z), (0, 1, 0), FU.nut_10, 7, r - FU.wall) + nut((x, y0 - 0.2, z), (0, -1, 0), FU.nut_10, 7, r - FU.wall)
    low = hu.FU.lower_z + hu.FU.lower_volume * 1e6 / ((hu.FU.lower_y_outer - hu.FU.lower_y_inner) * hu.FU.lower_length)
    s += line([(-3170, 625, low + 0.2), (-3170, 625, low + 18), (-3170, 562, low + 18), (-3108, 536, 1190), (x, 530, 1655), (x, 530, z)], FU.vent_id, 9, 0)
    s += disc(-3170, 625, 10, low + 0.2, low + 9) + Pos(x, 530, z) * Sphere(r + 4)
    return solid(s)


def vent_cock():
    """Three-way cock: tanks open to the radiator room, or shut under water."""
    x, z = WALL_X - 28, FU.cock_z
    s = rod((x - 14, 0, z), (WALL_X + 26, 0, z), 7) + rod((x - 13, 0, z), (x + 13, 0, z), 15) + rod((x, -24, z), (x, 24, z), 8.9)
    s += rod((x, 0, z), (x, 0, z - 24), 8.9) + block((x, WALL_X - 0.1), (-12, 12), (z + 8, z + 20)) + block((WALL_X - 5, WALL_X - 0.1), (-22, 22), (z + 8, z + 34))
    s += block((WALL_X + 16, WALL_X + 25), (-7, 7), (z, z + 52)) + rod((WALL_X + 16, 0, z + 50), (WALL_X + 48, 0, z + 50), 7)
    return solid(s)


def vent_outlet():
    """From the cock to the right radiator room."""
    x, r = WALL_X - 28, FU.vent_id / 2 + FU.wall
    s = line([(x, 0, FU.cock_z - 24.4), (x, 0, 1580), (x - 14, -25, 1562), (-3090, -430, 1500), (-3400, -468, 1450), (-3580, -448, 1364), (-3754, -533, 1240), (OUT_X, -535, OUT_Z),
              (OUT_X, -600, OUT_Z)], FU.vent_id, 12, FU.nut_10, ends=(True, False))
    for a, d in ((-hu.WALL_OUT - 0.2, -1), (-EB.wall_y + 0.2, 1)):
        s += nut((OUT_X, a, OUT_Z), (0, d, 0), FU.nut_10, 7, r - FU.wall)
    return solid(s)


def primer_pump():
    """Hand pump for starting, on the crew side of the bulkhead."""
    x, y, z = hu.FW.x_front + 0.1, FU.primer_y, FU.primer_z
    c = lambda a, b, r: rod((x + a, y, z), (x + b, y, z), r)  # noqa: E731
    s = c(0, 6, 26) + c(5, 96, 15) + c(94, 108, 18) + c(107, 122, 5) + c(120, 132, 15)
    s += fuse(*[nut((x + 5.8, y + 20.5 * cos(a), z + 20.5 * sin(a)), (1, 0, 0), 8, 4) for a in (0.0, 2 * pi / 3, 4 * pi / 3)])
    s += rod((x + 40, y, z), (x + 40, y - 26, z), 7)                                    # suction side
    return solid(s)


def primer_pipe():
    """Thin pipe from the pump to a nozzle below every carburettor."""
    y, z, zn = FU.primer_y, FU.primer_z, FLANGE_Z - 3
    s = line([(WALL_X - 0.2, y, z), (WALL_X - 40, y, z), (-3160, 60, z - 14), (-3235, -36, zn + 26), (-3318, 0, zn), (CARB_X[1], 0, zn)], FU.primer_id, 20, FU.nut_4, ends=(True, False))
    for x in CARB_X:
        s += rod((x, -MANIFOLD_IN + 0.2, zn), (x, MANIFOLD_IN - 0.2, zn), 3) + rod((x - 6, 0, zn), (x + 6, 0, zn), 5.5)
        for k in (-1, 1):
            s += nut((x, k * (MANIFOLD_IN - 0.2), zn), (0, -k, 0), 10, 8)
    return solid(s)


# part: (function, material, colour, mirrored on the right)
FUEL = {
    "valve_battery": (valve_battery, "alu", "fuel", True),
    "tank_pipe_upper": (tank_pipe_upper, "steel", "pipe", True), "tank_pipe_lower": (tank_pipe_lower, "steel", "pipe", True),
    "vent_pipes": (vent_pipes, "steel", "vent", True),
    "main_pipe": (main_pipe, "steel", "pipe", False), "fuel_filter": (fuel_filter, "alu", "fuel", False),
    "feed_hose": (feed_hose, "rubber", "rubber", False), "suction_hose": (suction_hose, "rubber", "rubber", False),
    "pressure_pipe": (pressure_pipe, "copper", "pipe", False), "vent_cock": (vent_cock, "bronze", "fuel", False),
    "vent_outlet": (vent_outlet, "steel", "vent", False), "primer_pump": (primer_pump, "bronze", "fuel", False),
    "primer_pipe": (primer_pipe, "copper", "pipe", False),
}


def pose(turn: float = 0.0) -> dict[str, np.ndarray]:
    """Motion of every turning body of the left drive after `turn` degrees of the
    engine flange about OUT: matrix by which it is turned about its own Z axis."""
    a = {"cardan": turn, "main": turn * MAIN_RATIO, "wall_shaft": turn * SHAFT_RATIO, "fan": turn * FAN_RATIO}
    out = {}
    for k, v in a.items():
        c, s = cos(radians(v)), sin(radians(v))
        m = np.eye(4)
        m[:2, :2] = [[c, -s], [s, c]]
        out[k] = m
    return out


def drive_side(turn: float) -> list[tuple[str, str, np.ndarray, str | None]]:
    spin, joint = pose(turn), cardan_pose(turn)
    out = []
    for n, p, m, body in left_drive():
        out.append((n, p, joint[n] if n in joint else m @ spin[body] if body else m, body))
    return out


def drive_assembly(turn: float = 0.0) -> list[tuple[str, str, np.ndarray, str | None]]:
    """Both sides; `turn` is the angle of both engine flanges about their outward axes."""
    out = [(f"{n}_L", p if p in SYMMETRIC else f"{p}_L", m, b) for n, p, m, b in drive_side(turn)]
    out += [(f"{n}_R", p if p in SYMMETRIC else f"{p}_R", MIRROR @ m @ MIRROR, b) for n, p, m, b in drive_side(-turn)]
    return out


# part: (function, material, colour)
DRIVE = {
    "wall_box": (wall_box, "alu", "housing"), "wall_input": (wall_input, "steel", "gear"),
    "wall_shaft": (wall_shaft, "steel", "gear"), "wall_output": (wall_output, "steel", "gear"),
    "cardan_flange": (cardan_flange, "steel", "steel"), "cardan_cross": (cardan_cross, "steel", "steel"),
    "cardan_tube": (cardan_tube, "steel", "steel"),
    "seal_rubber": (seal_rubber, "rubber", "rubber"), "seal_wall_ring": (seal_wall_ring, "steel", "steel"),
    "seal_duct_ring": (seal_duct_ring, "steel", "steel"),
    "fan_insert": (fan_insert, "alu", "cover"), "hollow_shaft": (hollow_shaft, "steel", "gear"),
    "fan_shaft": (fan_shaft, "steel", "gear"), "through_shaft": (through_shaft, "steel", "steel"),
    "bearing_6205": (lambda: bearing_outer(*QB), "steel", "steel"), "bearing_6206": (lambda: bearing_outer(*S30), "steel", "steel"),
    "bearing_6207": (lambda: bearing_outer(*S35), "steel", "steel"),
}


def build_parts() -> dict[str, tuple]:
    """part -> (function, material, colour)."""
    out = {}
    for n, (make, mat, col) in DRIVE.items():
        if n in SYMMETRIC:
            out[n] = (make, mat, col)
        else:
            out[n + "_L"] = (make, mat, col)
            out[n + "_R"] = ((lambda f=make: solid(mirrored(f()))), mat, col)
    for n, (make, mat, col, both) in FUEL.items():
        out[n + "_L" if both else n] = (make, mat, col)
        if both:
            out[n + "_R"] = ((lambda f=make: solid(mirrored(f()))), mat, col)
    return out


def assembly(turn: float = 0.0) -> list[tuple[str, str, np.ndarray, str | None]]:
    """(instance, part, matrix, turning body); see drive_assembly."""
    fuel = [n for n in build_parts() if n.removesuffix("_L").removesuffix("_R") in FUEL]
    return drive_assembly(turn) + [(n, n, np.eye(4), None) for n in fuel]
