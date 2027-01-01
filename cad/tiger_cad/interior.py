"""What is inside Tiger 131: gunner's sight TZF 9b, coaxial MG 34, seats, spring balancer,
ammunition racks with their 92 rounds, batteries and wiring; and the crank arms of the idlers.

Units are millimetres. Parts are drawn in the frame in which their source gives them:
  vehicle   X forward, Y left, Z up; origin on the first road wheel axis, centre line, ground
  turret    u, v, w: origin on the traverse axis at the bottom of the turret
  trunnion  the same directions from the trunnion axis, gun level; things that move with the gun
Parts that occur several times or move on their own have a frame of their own.

`build_parts()` lists every part with its group and material, `assembly(elevation)` every
instance in the vehicle frame with the turret at 12 o'clock, and what it moves with.
"""
from __future__ import annotations

from math import atan2, cos, degrees, hypot, radians, sin, sqrt

import numpy as np
from build123d import Axis, Box, Compound, Edge, Face, Plane, Pos, Rot, Solid, Sphere, Text, Wire, extrude, fillet

from . import hull as hu
from . import layout as lo
from . import turret as tu
from .fittings import rope, together
from .hull import block, frame, mirrored, plan, put, rod, side, solid, spin
from .params import load

P = load("interior")
PO, SI, MG, BL, GS, CS, LS, DS, RD, AM, BG, EL, IA, MA, SB = (P[k] for k in (
    "pocket", "sight", "mg", "balancer", "gunner_seat", "commander_seat", "loader_seat", "driver_seat",
    "round", "ammo", "bags", "electric", "idler_arm", "materials", "spare_blocks"))
AXIS_X = hu.TURRET.axis_x
RING_Z = hu.O.deck_z + hu.TURRET.bottom_gap                 # w = 0 of the turret
M_TURRET = tu.trans(AXIS_X, 0, RING_Z)
M_GUN = M_TURRET @ tu.T0
RING_TOP = max(w for _, w in tu.RI.support_profile)         # upper face of the ring that the turret stands on
WALL = tu.SH.wall_inner_radius
I4 = np.eye(4)
GAP = 0.3                                                   # between parts that rest on each other


# ---- helpers ------------------------------------------------------------------

def roof_low(u: float) -> float:
    """Underside of the turret roof."""
    slope = tu.SH.roof_slope if u > tu.SH.roof_break_u else 0.0
    return tu.roof_top(u) - tu.SH.roof_thickness / cos(radians(slope))


def polar(radius: float, deg: float) -> np.ndarray:
    """Point of the turret, `deg` to the left of straight ahead."""
    return np.array([radius * cos(radians(deg)), radius * sin(radians(deg))])


def capsule(a, b, r: float, y0: float, y1: float):
    """Slab with round ends in the (x, z) plane."""
    (x0, z0), (x1, z1) = a, b
    n = np.array([-(z1 - z0), x1 - x0]) / hypot(x1 - x0, z1 - z0) * r
    s = side([(x0 - n[0], z0 - n[1]), (x1 - n[0], z1 - n[1]), (x1 + n[0], z1 + n[1]), (x0 + n[0], z0 + n[1])], y0, y1)
    return s + rod((x0, y0, z0), (x0, y1, z0), r) + rod((x1, y0, z1), (x1, y1, z1), r)


def blob(points, z0: float, z1: float, edge: float = 0.0):
    """Slab with a smooth closed outline (x, y); the upper edge is rounded."""
    line = Edge.make_spline([(x, y, z0) for x, y in points], periodic=True)
    s = extrude(Face(Wire([line])), z1 - z0, dir=(0, 0, 1))
    return fillet(s.edges().group_by(Axis.Z)[-1], edge) if edge else s


def pillow(width: float, depth: float, thick: float, corner: float, edge: float = 8.0):
    """Cushion around the origin, lying from z = 0 up."""
    s = Pos(0, 0, thick / 2) * Box(depth, width, thick)
    s = fillet(s.edges().filter_by(Axis.Z), corner)
    return fillet(s.edges().group_by(Axis.Z)[-1], edge)


def bolt(p, d, r: float = 9.0, head: float = 7.0):
    """Head of a bolt that stands on p."""
    p, d = np.asarray(p, float), np.asarray(d, float)
    return rod(p, p + head * d, r)


# ---- gunner's sight (trunnion frame) ----------------------------------------------

V_SIGHT, W_SIGHT = tu.MA.sight_v, tu.MA.mg_w
FACE = tu.MA.cavity_front
OBJ = tu.MA.sight_spacing / 2
JOINT = np.array([SI.joint_u, SI.joint_w], float)
HANGER = np.array([SI.hanger_u, SI.hanger_w], float)


def pockets():
    """Hollows behind the mantlet for the head of the sight and the machine gun (cut in turret.mantlet)."""
    out = None
    for v in (V_SIGHT, tu.MA.mg_v):
        h = PO.half_width
        s = side([(FACE - 20, PO.w_low), (PO.depth_u, PO.w_low), (PO.depth_u, PO.w_high), (FACE - 20, PO.w_high)], v - h, v + h)
        out = s if out is None else out + s
    return out


def _at_gun(s):
    """The room of the sight, moved to the machine gun."""
    return Pos(0, tu.MA.mg_v - tu.MA.sight_v, 0) * s


def _drum_room():
    """Room inside the drum of the mantlet, in which everything behind it has to stay (trunnion frame)."""
    m = tu.MA
    return rod((0, m.sight_v - 200, 0), (0, m.sight_v + 200, 0), m.seal_radius + 1) & block((m.drum_rear - 1, 60), (m.sight_v - 200, m.sight_v + 200), (0, 400)) \
        - rod((0, m.sight_v - 201, 0), (0, m.sight_v + 201, 0), m.cavity_radius - 1.5)


def sight_mount():
    """Spindelbock with the slide, bolted to the mantlet: plate, two cheeks, table, slide with the
    upright that carries the head, and the screw at the rear that pulls the slide tight."""
    v, h, t = V_SIGHT, SI.table_half, SI.table_w
    f, r = FACE - GAP, SI.table_u
    s = block((f - 10, f), (v - h, v + h), (-118, t - 1))
    for k in (-1, 1):
        s += side([(f - 5, t - 1), (f - 5, -117), (20, -108), (-60, -68), (-150, -42), (r, t - 15), (r, t - 1)], v + k * h, v + k * (h - 7))
        for w in (-55, -102):
            s += bolt((f - 10, v + k * 58, w), (-1, 0, 0), 10, 8)
    s += block((r, f - 5), (v - h, v + h), (t - 12, t)) - block((r + 45, r + 120), (v - 45, v + 45), (t - 20, t + 5)) \
        - block((r + 150, f - 40), (v - 45, v + 45), (t - 20, t + 5))
    s += block((r + 14, 45), (v - h + 12, v + h - 12), (t, t + 9)) - block((r + 45, r + 120), (v - 45, v + 45), (t - 1, t + 20)) \
        - block((r + 150, 10), (v - 45, v + 45), (t - 1, t + 20))
    s += block((33.5, 45), (v - h + 14, v + h - 14), (t + 8, 34))                                    # upright below the head
    s += block((r - 46, r + 2), (v - 16, v + 16), (t - 55, t + 14)) - block((r - 34, r - 1), (v - 17, v + 17), (t - 44, t - 10))
    s += rod((r + 14, v, t + 2), (r - 100, v, t + 2), 8) + rod((r - 92, v, t - 32), (r - 92, v, t + 36), 5.5)
    return solid(s)


def sight_head():
    """Head with the two objectives, the seal in the hollow of the mantlet, and the outer cheeks of the joint."""
    v, w, h = V_SIGHT, W_SIGHT, SI.width / 2
    s = block((-26, 33), (v - h, v + h), (36, 116))
    s = fillet(s.edges().filter_by(Axis.X), 14)
    for k in (-1, 1):
        s += rod((30, v + k * OBJ, w), (SI.head_u - 14, v + k * OBJ, w), 27) + rod((SI.head_u - 15, v + k * OBJ, w), (SI.head_u, v + k * OBJ, w), 21)
        s -= rod((SI.head_u - 6, v + k * OBJ, w), (SI.head_u + 5, v + k * OBJ, w), 16)
        s += capsule((JOINT[0] + 37, JOINT[1]), (JOINT[0] - 37, JOINT[1]), 38, v + k * h, v + k * (h - 13))
        s += block((-66, -24), (v + k * h, v + k * (h - 13)), (46, 114))
        s += rod((JOINT[0], v + k * h, JOINT[1]), (JOINT[0], v + k * (h + 7), JOINT[1]), 16)
    return solid(s - _drum_room())


def sight_body():
    """Tube from the joint to the eyepieces, drawn where it stands with the gun level."""
    v, h = V_SIGHT, SI.width / 2 - 13.4
    a, b, r = np.array([JOINT[0] - 45, JOINT[1]]), np.array([SI.tube_end_u, SI.tube_end_w], float), SI.tube_radius
    s = capsule((JOINT[0] + 26, JOINT[1]), (JOINT[0] - 37, JOINT[1]), 37.5, v - h, v + h)
    for k in (-1, 1):
        s += rod((a[0], v + k * 33, a[1]), (b[0] - 5, v + k * 33, b[1]), r)
    s += side([(a[0], a[1] - 17), (b[0], b[1] - 17), (b[0], b[1] + 17), (a[0], a[1] + 17)], v - 33, v + 33)
    s += side([(-503, 172), (-505, 88), (-552, 82), (-588, 70), (-618, 72), (-618, 128), (-561, 176)], v - 60, v + 60)
    e0, e1 = np.array([SI.eye_u0, SI.eye_w0], float), np.array([SI.eye_u1, SI.eye_w1], float)
    at = lambda t, y: (e0[0] + t * (e1[0] - e0[0]), y, e0[1] + t * (e1[1] - e0[1]))  # noqa: E731
    for k in (-1, 1):
        y = v + k * SI.eye_spacing / 2
        s += rod(at(0, y), at(0.94, y), SI.eye_radius - 1.5) + rod(at(0.2, y), at(0.36, y), SI.eye_radius + 2)
        s -= rod(at(0.88, y), at(1.1, y), 16)
    # clamp with the filter knob on the left, and the arm up to the hanger
    s += block((-552, -508), (v - 64, v + 64), (72, 182))
    s += rod((-530, v + 63, 45), (-530, v + 77, 45), 34) + rod((-530, v + 70, 40), (-545, v + 70, -28), 6.5) + block((-546, -514), (v + 58, v + 70), (40, 100))
    x, z = HANGER
    s += side([(-512, 180), (-552, 180), (-552, 196), (-600, 199), (-600, 210), (-540, 210), (-512, 200)], v - 32, v + 32)
    for k in (-1, 1):
        s += side([(-598, 199), (x, z - 11), (x, z + 11), (-598, 210)], v + k * 24, v + k * 32) + rod((x, v + k * 24, z), (x, v + k * 32, z), 11)
    s -= rod((x, v - 40, z), (x, v + 40, z), 6.2)
    for e in np.linspace(tu.EL.min, tu.EL.max, 4):              # the drum turns with the gun, the tube hardly does
        s -= put(_drum_room(), tu.trans(JOINT[0], 0, JOINT[1]) @ tu.elev(e - sight_state(e)[2]) @ tu.trans(-JOINT[0], 0, -JOINT[1]))
    return solid(s)


def sight_pads():
    """Rubber eyecups and the pad for the forehead."""
    v = V_SIGHT
    d = np.array([SI.eye_u1 - SI.eye_u0, 0, SI.eye_w1 - SI.eye_w0], float)
    d /= np.linalg.norm(d)
    items = []
    for k in (-1, 1):
        p = np.array([SI.eye_u0, v + k * SI.eye_spacing / 2, SI.eye_w0]) + 0.945 * hypot(SI.eye_u1 - SI.eye_u0, SI.eye_w1 - SI.eye_w0) * d
        items.append(rod(p, p + 20 * d, 29) - rod(p - d, p + 21 * d, 17))
    pad = capsule((-722, 186), (-722, 214), 12, v - 75, v + 75)
    items.append(pad + rod((-722, v - 40, 196), (-612, v - 40, 130), 5) + rod((-722, v + 40, 196), (-612, v + 40, 130), 5))
    s = together(items)
    return solid(s - side([(-503, 172), (-505, 60), (-618.3, 60), (-618.3, 128), (-561, 176)], v - 61, v + 61))


ROOF_PIN = np.array([SI.roof_u - tu.TR.u, roof_low(SI.roof_u) - SI.roof_drop - tu.TR.w])      # trunnion frame
HANG = float(np.linalg.norm(HANGER - ROOF_PIN))


def sight_hanger():
    """Yoke between the roof and the sight; origin on the roof pin, X towards the lower pin."""
    n = HANG
    s = plan([(0, -74), (0, 74), (48, 66), (105, 23), (n, 23), (n, -23), (105, -23), (48, -66)], -4, 4)
    s = s + rod((0, -98, 0), (0, 98, 0), 8) + rod((n, -23, 0), (n, 23, 0), 10) + rod((n, -36, 0), (n, 36, 0), 5.8)
    return solid(s - plan([(20, -45), (20, 45), (50, 40), (72, 16), (72, -16), (50, -40)], -5, 5))


def sight_lugs():
    """The two bearings of the yoke under the roof (turret frame)."""
    u, w = SI.roof_u, ROOF_PIN[1] + tu.TR.w
    items = []
    for k in (-1, 1):
        v = V_SIGHT + k * SI.roof_spacing / 2
        top = [(x, roof_low(x) - GAP) for x in (u + 34, u - 24)]
        s = side([(u + 34, top[0][1] - 9), top[0], top[1], (u - 24, top[1][1] - 9)], v - 21, v + 21)
        s += side([(u - 13, w), (u + 13, w), (u + 13, roof_low(u + 13) - 3), (u - 13, roof_low(u - 13) - 3)], v - 10, v + 10) + rod((u, v - 10, w), (u, v + 10, w), 13)
        items.append(s - rod((u, v - 11, w), (u, v + 11, w), 8.2))
    return together(items)


def _joint(a, b, r1: float, r2: float, near):
    """Point at distance r1 from a and r2 from b, on the side of `near`."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = np.linalg.norm(b - a)
    e = (b - a) / d
    x = (r1 ** 2 - r2 ** 2 + d ** 2) / (2 * d)
    h = sqrt(max(r1 ** 2 - x ** 2, 0.0))
    n = np.array([-e[1], e[0]])
    return min((a + x * e + k * h * n for k in (-1, 1)), key=lambda p: np.linalg.norm(p - near))


def _turn(deg: float) -> np.ndarray:
    a = radians(deg)
    return np.array([[cos(a), -sin(a)], [sin(a), cos(a)]])


def _angle(d) -> float:
    return degrees(atan2(d[1], d[0]))


def sight_state(elevation: float):
    """Joint and lower pin (u', w' from the trunnion, turret at rest) and the turns (deg, u to w)
    of the tube and of the hanger. The head follows the gun; the tube hangs from the roof."""
    j = _turn(elevation) @ JOINT
    h = _joint(j, ROOF_PIN, float(np.linalg.norm(HANGER - JOINT)), HANG, HANGER)
    return j, h, _angle(h - j) - _angle(HANGER - JOINT), _angle(h - ROOF_PIN)


# ---- coaxial machine gun (trunnion frame) --------------------------------------------

V_MG, W_MG = tu.MA.mg_v, tu.MA.mg_w
MG_ARM = (V_MG + MG.arm_dv, MG.arm_w)


def mg34():
    v, w = V_MG, W_MG
    bar = lambda a, b, r: rod((a, v, w), (b, v, w), r)  # noqa: E731
    r0, end = MG.receiver_u0, MG.rear_u
    s = bar(r0 + 5, MG.muzzle_u - 45, MG.jacket_radius) + bar(MG.muzzle_u - 46, MG.muzzle_u - 6, 16)
    s += Solid.make_cone(16, 21, 26, Plane((MG.muzzle_u - 20, v, w), z_dir=(1, 0, 0)))
    s -= bar(MG.muzzle_u - 60, MG.muzzle_u + 10, 8)
    s += bar(r0 - 2, r0 + 12, 25)                                                                 # hinge of the jacket
    s += block((-560, r0), (v - 20, v + 20), (w - 34, w + 24))
    s += block((-432, r0 - 14), (v - 34, v + 34), (w + 12, w + 38)) + block((-520, -430), (v - 17, v + 17), (w + 20, w + 33))
    s += bar(end, -558, 18.5) + bar(end - 6, end + 26, 22)
    s += block((r0 - 88, r0 - 30), (v + 19, v + 36), (w - 2, w + 13)) + rod((-470, v - 19, w - 4), (-470, v - 48, w - 4), 6)   # feed, cocking handle
    s += side([(-498, w - 30), (-534, w - 30), (-556, w - 122), (-522, w - 126)], v - 14, v + 14)                              # grip
    s += rope([(-440, v, w - 33), (-446, v, w - 72), (-490, v, w - 72), (-502, v, w - 50)], 6)
    return solid(s)


def mg_mount():
    """Bracket on the mantlet, spring housing in which the gun recoils, clamp, and the arm to the rear bearing."""
    v, w, (va, wa) = V_MG, W_MG, MG_ARM
    f, a, b, r = FACE - GAP, MG.housing_u0, MG.housing_u1, MG.housing_radius
    tube = lambda x0, x1, ro, ri: rod((x0, v, w), (x1, v, w), ro) - rod((x0 + 1, v, w), (x1 - 1, v, w), ri)  # noqa: E731  (x0 > x1)
    s = block((f - 12, f), (v - 52, v + 52), (-118, -28))
    for k in (-1, 1):
        for z in (-48, -98):
            s += bolt((f - 12, v + k * 36, z), (-1, 0, 0), 10, 8)
    s += side([(f - 5, -30), (f - 5, -116), (10, -112), (-110, -40), (b + 4, -18), (b + 4, 30), (a, 30), (a, 0)], v - 8, v + 8)
    s += tube(a, b, r, MG.jacket_radius + 1) + tube(a + 4, a - 18, r + 6, 30) + tube(b + 30, b, r + 5, 30)
    s -= _at_gun(_drum_room())
    s += block((b + 1, b + 29), (v, va), (wa - 16, wa + 16)) + block((b + 1, b + 29), (v - 12, v + 12), (wa - 16, w - 30))
    s += rod((b + 36, va, wa), (-452, va, wa), MG.arm_radius) + rod((b + 40, va, wa), (b - 8, va, wa), 21)
    s += tube(MG.clamp_u0, MG.clamp_u1, 42, MG.jacket_radius + 0.3)
    s += block((MG.clamp_u1, MG.clamp_u0), (v + 20, va + 8), (wa - 14, wa + 52)) + rod((-239, v, w + 38), (-239, v, w + 58), 8) + rod((-239, v, w + 55), (-239, v - 60, w + 55), 6)
    # rear bearing and the fork that holds the end of the gun
    s += rod((-440, va, wa), (-545, va, wa), 20) + rod((-545, va, wa), (-575, va, wa), 9) + rod((-575, va, wa), (-592, va, wa), 17)
    s += block((-540, -524), (v + 21, va), (wa - 12, wa + 14)) + block((-540, -524), (v + 21, v + 28), (wa - 12, w + 6))
    return solid(s)


def mg_bag():
    """Belt bag in its frame, hanging on the arm at the left of the gun."""
    va, wa = MG_ARM
    v0, v1 = V_MG + 37, V_MG + 106
    b = block((MG.bag_u0, MG.bag_u1), (v0, v1), (-100, 62))
    b = fillet(b.edges().filter_by(Axis.X), 12) - block((MG.bag_u0 + 12, MG.bag_u1 - 12), (v0 + 6, v1 - 6), (30, 80))
    b += block((MG.bag_u0 - 3, MG.bag_u1 + 3), (v0 - 1, v1 + 2), (34, 40)) - block((MG.bag_u0 + 12, MG.bag_u1 - 12), (v0 + 6, v1 - 6), (30, 80))
    return solid(b - rod((MG.bag_u0 - 9, va, wa), (MG.bag_u1 + 9, va, wa), MG.arm_radius + 0.4))


# ---- spring balancer ---------------------------------------------------------------

PIVOT = np.array([tu.BA.pivot_u, tu.BA.pivot_w], float)
REAR = np.array([BL.rear_u, BL.rear_v, BL.rear_w], float)
FOOT = np.array([BL.foot_u, BL.foot_w], float)
AUX_V = tu.BA.v - 9 - GAP - BL.aux_radius - 10


def balance_lever():
    """Long arm of the bell crank, which pushes on the spring; frame of turret.balance_roof_arm:
    origin on the roof bearing, X along the short arm."""
    n, v = BL.lever, BL.lever_v - tu.BA.v
    s = side([(0, -26), (n - 14, -13), (n - 14, 13), (0, 26)], v - 9, v + 9) + rod((0, v - 14, 0), (0, v + 14, 0), 30)
    s += rod((n, v - 14, 0), (n, v + 14, 0), 21) + rod((0, v - 40, 0), (0, -40.5, 0), 16)
    s -= Pos(n, v, 0) * Sphere(12.5)
    for e in np.linspace(tu.EL.min, tu.EL.max, 6):               # room for the neck of the spindle
        a, d = radians(lever_angle(e)), -_spring_direction(e)
        q = np.array([d[0] * cos(a) + d[2] * sin(a), d[1], -d[0] * sin(a) + d[2] * cos(a)])
        s -= rod((n, v, 0), np.array([n, v, 0]) + 40 * q, 10)
    return solid(Rot(0, -lever_offset(), 0) * s)


def lever_offset() -> float:
    """Angle (deg, u to w) between the short and the long arm: the long one hangs straight down at mid elevation."""
    return -90 - tu.balance_state(BL.lever_mid)[3]


def balance_bearing():
    """Second bearing of the bell crank, under the roof beside the wall (turret frame)."""
    v = BL.lever_v
    u, w = PIVOT
    y0, y1 = v - 34, v - 17
    s = side([(u - 26, w), (u + 26, w), (u + 40, roof_low(u + 40) - GAP), (u - 40, roof_low(u - 40) - GAP)], y0, y1) + rod((u, y0, w), (u, y1, w), 26)
    return solid(s - rod((u, y0 - 1, w), (u, y1 + 1, w), 16.3))


def balance_spring():
    """Main spring in its tube; origin on the rear ball, X towards the lever. Only the end of the spring rod is separate."""
    r, a, b = BL.diameter / 2, 34.0, 34.0 + BL.length
    s = rod((a, 0, 0), (b, 0, 0), r) - rod((a + 12, 0, 0), (b - 12, 0, 0), r - 5) - rod((b - 13, 0, 0), (b + 40, 0, 0), 14.3)
    s += rod((a + 2, 0, 0), (a - 14, 0, 0), 30) + rod((a - 10, 0, 0), (4, 0, 0), 12) + Pos(0, 0, 0) * Sphere(19)
    s += rod((b - 1, 0, 0), (b + 9, 0, 0), 24) - rod((b - 2, 0, 0), (b + 10, 0, 0), 14.3)
    for x in (a + 8, b - 20):
        s += rod((x, 0, 0), (x + 12, 0, 0), r + 2) - rod((x - 1, 0, 0), (x + 13, 0, 0), r - 2)
    return solid(s)


def balance_rod():
    """Spindle that carries the push of the spring to the lever; origin on the ball in the lever, X as the spring."""
    s = rod((-420, 0, 0), (-34, 0, 0), 14) + rod((-40, 0, 0), (-6, 0, 0), 8.5) + Sphere(12.2)
    return solid(s + rod((-46, 0, 0), (-34, 0, 0), 17))


def balance_block():
    """Block on the wall with the socket of the rear ball."""
    u, v, w = REAR
    d = np.array([u, v]) / hypot(u, v)
    e = np.array([-d[1], d[0]])
    reach = WALL - hypot(u, v)
    box = lambda a, b, c, z0, z1: plan([tuple(REAR[:2] + x * d + y * e) for x, y in ((a, -c), (b, -c), (b, c), (a, c))], z0, z1)  # noqa: E731
    s = box(-26, reach - 14, 26, w - 30, w + 30) + box(reach - 26, reach - 4, 45, w - 55, w + 55)
    return solid(s - Pos(u, v, w) * Sphere(19.3) - _toward_lever(22.0))


def _toward_lever(r: float):
    """Room for the neck of the spring at every elevation."""
    out = None
    for e in (tu.EL.min, 0.0, tu.EL.max):
        d = _spring_direction(e)
        s = Solid.make_cone(r * 0.75, r * 2.2, 60, Plane(tuple(REAR), z_dir=tuple(d)))
        s += rod(REAR + 17 * d, REAR + 75 * d, 31.5)
        out = s if out is None else out + s
    return out


def aux_spring():
    """Zusatzausgleicher: spring tube that swings on two pins in the arm; origin on the pins, X down to its foot."""
    r = BL.aux_radius
    s = rod((-BL.aux_up, 0, 0), (BL.aux_down, 0, 0), r) - rod((-BL.aux_up + 8, 0, 0), (BL.aux_down + 1, 0, 0), r - 4)
    s += rod((-BL.aux_up - 14, 0, 0), (-BL.aux_up + 1, 0, 0), 12) + rod((-18, 0, 0), (18, 0, 0), r + 4) - rod((-19, 0, 0), (19, 0, 0), r - 1)
    reach = tu.BA.v - 9 - GAP - AUX_V
    return solid(s + rod((0, r - 2, 0), (0, reach, 0), 10))


def aux_rod():
    """Rod of the auxiliary spring, with its knob; origin on the knob, X as the tube."""
    s = Sphere(12) + rod((0, 0, 0), (-190, 0, 0), 8) + rod((-190, 0, 0), (-182, 0, 0), BL.aux_radius - 4.5)
    return solid(s)


def aux_stand():
    """Lagerbock on the turret ring, with the socket for the knob (turret frame)."""
    (u, w), v, z = FOOT, AUX_V, RING_TOP + GAP
    s = block((u - 55, u + 55), (v - 38, v + 38), (z, z + 10)) + side([(u - 42, z + 5), (u + 42, z + 5), (u + 20, w + 2), (u - 20, w + 2)], v - 20, v + 20)
    for k in (-1, 1):
        s += bolt((u + k * 47, v - 24, z + 10), (0, 0, 1)) + bolt((u + k * 47, v + 24, z + 10), (0, 0, 1))
    return solid(s - Pos(u, v, w) * Sphere(12.3) - Solid.make_cone(10, 34, 40, Plane((u, v, w), z_dir=(0, 0, 1))) - tu._ring_bolt_heads())


def lever_angle(elevation: float) -> float:
    return tu.balance_state(elevation)[3] + lever_offset()


def _lever_tip(elevation: float) -> np.ndarray:
    a = radians(lever_angle(elevation))
    return np.array([PIVOT[0] + BL.lever * cos(a), BL.lever_v, PIVOT[1] + BL.lever * sin(a)])


def _along(d) -> np.ndarray:
    """Upward direction square to d."""
    d = np.asarray(d, float)
    return np.array([0, 0, 1.0]) - d[2] * d


def _spring_direction(elevation: float) -> np.ndarray:
    d = _lever_tip(elevation) - REAR
    return d / np.linalg.norm(d)


def spring_length(elevation: float) -> float:
    """Between the rear ball and the ball in the lever."""
    return float(np.linalg.norm(_lever_tip(elevation) - REAR))


def _aux_state(elevation: float):
    """Pins of the auxiliary spring (u, w of the turret) and the direction (deg) to its foot."""
    p = np.array([tu.TR.u, tu.TR.w]) + _turn(elevation) @ np.array([BL.aux_u, 0.0])
    return p, _angle(FOOT - p)


# ---- seats in the turret (turret frame) -----------------------------------------------

def seat_beam():
    """Left part of the beam under the gun: thin tube below the seat, up to the bracket on the turret ring."""
    u, v, w, d = GS.riser_u, GS.riser_v, GS.tube_w, GS.tube
    bottom = tu.EL.beam_w - tu.EL.beam_diameter / 2
    s = rope([(tu.EL.beam_u, 60, bottom - d / 2 - 1), (tu.EL.beam_u - 20, 140, bottom - d / 2 - 8), (470, 250, w), (u + 60, v - 130, w), (u + 8, v - 12, w + 6), (u, v, w + 60),
              (u, v, -60), (u, v, 80), (u - 14, v + 50, 152), (u - 48, 950, 158)], d)
    s += block((tu.EL.beam_u - 34, tu.EL.beam_u + 34), (50, 130), (bottom - 12, bottom - GAP))
    p = np.array([u - 48, 960.0])
    foot = plan([(p[0] - 55, 940), (p[0] + 55, 940), (p[0] + 50, 1010), (p[0] - 50, 1010)], RING_TOP + GAP, RING_TOP + 14)
    foot += side([(p[0] - 30, RING_TOP + 10), (p[0] + 30, RING_TOP + 10), (p[0] + 18, RING_TOP + 48), (p[0] - 18, RING_TOP + 48)], 938, 992)
    return solid(s + foot - tu._ring_bolt_heads())


def _seat_frame() -> np.ndarray:
    """On the underside of the cushion; X = forward for the gunner."""
    a, t = -radians(GS.turn), radians(GS.tilt)
    return frame((GS.pad_u, GS.pad_v, GS.pad_top_w - 38), (-sin(t) * cos(a), -sin(t) * sin(a), cos(t)), (cos(a), sin(a), 0))


def _heart(width: float, depth: float):
    """Outline of a saddle shaped cushion, narrow at the front (X)."""
    k = [(-0.5, 0), (-0.5, 0.36), (-0.36, 0.5), (-0.05, 0.5), (0.3, 0.33), (0.5, 0.14), (0.5, -0.14), (0.3, -0.33), (-0.05, -0.5), (-0.36, -0.5), (-0.5, -0.36)]
    return [(a * depth, b * width) for a, b in k]


def gunner_cushion():
    return solid(put(blob(_heart(GS.pad_width, GS.pad_depth), GAP, 38, 10), _seat_frame()))


def gunner_seat_frame():
    """Pan, its support on the tube, and the foot rest for the commander behind it."""
    s = put(blob(_heart(GS.pad_width - 24, GS.pad_depth - 24), -4, 0) + block((-95, 95), (-45, 45), (-14, -3)), _seat_frame())
    r = GS.tube / 2
    z = GS.tube_w + r + 0.6
    s += block((GS.pad_u - 60, GS.pad_u + 60), (GS.pad_v - 45, GS.pad_v + 25), (z, GS.pad_top_w - 45))
    # foot rest
    u, v, a, b, w = GS.rest_u, GS.rest_v, GS.rest_length / 2, GS.rest_width / 2, GS.tube_w - 12
    d = 16
    loop = rope([(u + x * (b - d / 2), v + y * (a - d / 2), w) for x, y in ((0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1))], d, closed=True)
    arm = block((u + b - 12, GS.pad_u - 50), (v - 35, v + 60), (w - 5, w + 5)) + block((GS.pad_u - 60, GS.pad_u - 50), (v - 35, v + 60), (w - 5, z + 12))
    s = s + loop + arm
    path = _beam_room(r + 0.5)
    return solid(s - path)


def _beam_room(r: float):
    """The straight part of the tube below the seat, with some room."""
    a, b = np.array([470.0, 250.0, GS.tube_w]), np.array([GS.riser_u + 60.0, GS.riser_v - 130.0, GS.tube_w])
    return rod(a - 0.4 * (b - a), b + 0.8 * (b - a), r)


def gunner_back():
    """Back rest on its clamp on the upright tube."""
    u, v, c = GS.riser_u, GS.riser_v, GS.clamp / 2
    a = -radians(GS.turn)
    f, n = np.array([cos(a), sin(a), 0]), np.array([-sin(a), cos(a), 0])
    p = np.array([u, v, 0.0]) - GS.back_behind * f - (GS.riser_v - GS.back_v) * n + np.array([0, 0, GS.back_rise])
    s = rod((u, v, -c), (u, v, c), GS.tube / 2 + 9) - rod((u, v, -c - 1), (u, v, c + 1), GS.tube / 2 + 0.3)
    s += rope([(u - 28, v - 8, 0), (u - 90, v - 30, 0), tuple(p + (-26, 0, -GS.back_rise + 8)), tuple(p + (-26, 0, 0))], 22)
    s += put(block((-22, -14), (-70, 70), (-38, 38)), frame(p, (0, 0, 1), f))
    return solid(s), p, f


def gunner_back_frame():
    return gunner_back()[0]


def gunner_back_pad():
    _, p, f = gunner_back()
    s = pillow(GS.back_width, GS.back_height, 30, 18)
    return solid(put(s, frame(p - 13.5 * f, f, (0, 0, -1))))


SEAT_ANGLE = degrees(atan2(CS.post_v, CS.post_u))


def commander_seat_frame():
    """Post on the turret ring with the two folding seats: the lower one down, the upper one up as a back rest."""
    u, v = CS.post_u, CS.post_v
    r = hypot(u, v)
    z0 = RING_TOP + GAP
    out = Rot(0, 0, SEAT_ANGLE) * (block((r + 25, 1040), (-60, 60), (z0, z0 + 12)) + block((r - 10, r + 66), (-9, 9), (z0 + 6, z0 + 70)))
    out += rod((u, v, z0 - 45), (u, v, z0 + CS.height), 19) + rod((u, v, z0 - 45), (u, v, z0 - 15), 27) + rod((u, v, z0 + 2), (u, v, z0 + 60), 26)
    top = z0 + CS.height - 14
    low = top - CS.pad_pitch
    out += rod((u, v, top - 22), (u, v, top + 14), 26)
    out += rod((u + 32, v - 80, low), (u + 32, v + 80, low), 9) + block((u, u + 34), (v - 22, v + 22), (low - 10, low + 8))
    out += block((u + 30, u + CS.lower_depth - 45), (v - 90, v - 70), (low - 7, low + 2)) + block((u + 30, u + CS.lower_depth - 45), (v + 70, v + 90), (low - 7, low + 2))
    out += block((u + 48, u + CS.lower_depth - 14), (v - CS.lower_width / 2 + 14, v + CS.lower_width / 2 - 14), (low + 1, low + 5))
    out += rod((u + 32, v - 60, top), (u + 32, v + 60, top), 9) + block((u, u + 34), (v - 20, v + 20), (top - 9, top + 9))
    out += block((u + 34, u + 40), (v - 60, v + 60), (top - 4, top + CS.upper_depth - 45))
    return solid(out - tu._ring_bolt_heads())


def _commander_low() -> tuple[float, float]:
    top = RING_TOP + GAP + CS.height - 14
    return top, top - CS.pad_pitch


def commander_cushion():
    s = pillow(CS.lower_width, CS.lower_depth - 42, CS.pad + 10, 60)
    return solid(Pos(CS.post_u + 42 + (CS.lower_depth - 42) / 2, CS.post_v, _commander_low()[1] + 5 + GAP) * s)


def commander_back_pad():
    s = blob(_heart(CS.upper_width, CS.upper_depth), 0, CS.pad + 5, 8)
    m = frame((CS.post_u + 41 + GAP, CS.post_v, _commander_low()[0] + CS.upper_depth / 2 - 20), (1, 0, 0), (0, 0, 1))
    return solid(put(s, m))


def loader_seat_frame():
    """Tube on the rear edge of the trestle of the elevation gear, with the seat pan and the back rest."""
    u, v, r, w = LS.tube_u, LS.tube_v, LS.tube / 2, LS.pan_top_w - 38
    s = rod((u, v, w), (u, v, w + LS.tube_height), r)
    e = tu.EL.bock_v
    s += block((tu.EL.bock_u0 - 12, tu.EL.bock_u0 - GAP), (v - 30, e), (-LS.bracket / 2 + 20, LS.bracket / 2 + 20))
    for z in (-LS.bracket / 2 + 40, LS.bracket / 2):
        s += block((u, tu.EL.bock_u0 - 11), (v - 24, v + 24), (z - 14, z + 14)) + rod((u, v, z - 16), (u, v, z + 16), r + 9)
        s += bolt((tu.EL.bock_u0 - 12, e - 9, z), (-1, 0, 0), 8, 6)
    s += rod((u, v, w), (u, v, w + 34), r + 9)
    end = u - LS.reach
    for k in (-1, 1):
        s += block((end + 70, u - 4), (v + k * 81 - 12, v + k * 81 + 12), (w + 4, w + 22))
    s += block((u - 26, u + 12), (v - 93, v + 93), (w + 4, w + 22))
    s += plan([(end + 14, v - LS.pan_width / 2 + 70), (end + 70, v - LS.pan_width / 2 + 14), (u - 70, v - LS.pan_width / 2 + 14), (u - 70, v + LS.pan_width / 2 - 14),
               (end + 70, v + LS.pan_width / 2 - 14), (end + 14, v + LS.pan_width / 2 - 70)], w + 21, w + 25)
    top = w + LS.tube_height
    s += block((u - 30, u + 5), (v - 14, v + 14), (top - 40, top - 22)) + block((u - 32, u - 27), (v - 75, v + 75), (top - 75, top + 10))
    return solid(s)


def loader_cushion():
    d = LS.reach - 68
    s = pillow(LS.pan_width, d, 13 + 20, 80, 10)
    return solid(Pos(LS.tube_u - LS.reach + d / 2, LS.tube_v, LS.pan_top_w - 38 + 25 + GAP) * s)


def loader_back_pad():
    w = LS.pan_top_w - 38 + LS.tube_height - 32
    s = pillow(LS.back_width, LS.back_height, 28, 18)
    return solid(put(s, frame((LS.tube_u - 32 - GAP, LS.tube_v, w), (-1, 0, 0), (0, 0, 1))))


# ---- seats in the hull; origin on the floor plate below the middle of the stand, X = forward ---------

def driver_seat_stand():
    """Welded stand: two side plates with the rows of holes for the seat, joined by two bent tubes."""
    a, b, h, t = DS.bolt_x / 2, DS.bolt_y / 2, DS.spacer + DS.stand, 5.0
    s = None
    for k in (-1, 1):
        y0, y1 = k * b - 12, k * b - 12 + t
        web = side([(-a - 28, DS.spacer + 1), (-a + 38, DS.spacer + 1), (-a + 62, h - 105), (-a + 100, h - 70), (a - 100, h - 70), (a - 62, h - 105), (a - 38, DS.spacer + 1),
                    (a + 28, DS.spacer + 1), (a + 58, h), (-a - 58, h)], y0, y1)
        rail = block((-a - 58, a + 58), (y0, y0 + 34), (h - 6, h))
        for x in np.arange(-a - 30, a + 31, 46):
            if abs(x) > 60:
                rail -= rod((x, y0 + 20, h - 7), (x, y0 + 20, h + 1), 6)
        q = web + rail
        for x in (-a, a):
            q += block((x - 28, x + 28), (y0 - 14, y0 + 30), (DS.spacer + 0.5, DS.spacer + 7)) + bolt((x, y0 + 20, DS.spacer + 7), (0, 0, 1), 11, 9)
            q += block((x - 30, x + 30), (y0 - 16, y0 + 32), (GAP, DS.spacer + 1))
        s = q if s is None else s + q
    for x in (-a - 4, a + 4):
        s += rope([(x, -b - 8, h - 45), (x, -b + 70, h - 22), (x, b - 78, h - 22), (x, b - 16, h - 45)], 32)
    return solid(s)


def driver_seat_frame():
    """Pan on two runners, and the frame of the back rest."""
    h, w, d = DS.spacer + DS.stand + GAP, DS.pad_width, DS.pad_depth
    s = None
    for k in (-1, 1):
        q = block((-d / 2, d / 2), (k * DS.bolt_y / 2 - 9, k * DS.bolt_y / 2 + 19), (h, h + 14))
        s = q if s is None else s + q
    s += block((-d / 2 + 6, d / 2 - 6), (-w / 2 + 6, w / 2 - 6), (h + 13, h + 18))
    m = _back_frame()
    back = block((-6, 0), (-w / 2 + 25, w / 2 - 25), (20, DS.back_height - 20))
    for k in (-1, 1):
        back += block((-8, 0), (k * (w / 2 - 40) - 14, k * (w / 2 - 40) + 14), (-34, 60))
    return solid(s + put(back, m) + rod((-d / 2 - 2, -w / 2 + 20, h + 14), (-d / 2 - 2, w / 2 - 20, h + 14), 10))


def _back_frame() -> np.ndarray:
    t = radians(DS.back_tilt)
    return frame((-DS.pad_depth / 2 - 2, 0, DS.spacer + DS.stand + 40), (-sin(t), 0, cos(t)), (cos(t), 0, sin(t)))


def driver_cushions():
    h = DS.spacer + DS.stand + 18 + 2 * GAP
    s = Pos(4, 0, h) * pillow(DS.pad_width, DS.pad_depth - 8, 75, 45, 16)
    back = put(pillow(DS.pad_width - 20, DS.back_height - 70, 60, 45, 16), frame((GAP, 0, DS.back_height / 2 + 50), (1, 0, 0), (0, 0, 1)))
    return together([s, put(back, _back_frame())])


# ---- rounds; origin in the middle of the case head, X towards the nose ------------------------------

def _case_profile():
    r, b, s, m = (d / 2 for d in (RD.rim_diameter, RD.body_diameter, RD.shoulder_diameter, RD.mouth_diameter))
    n = RD.case_length
    return [(0, 0), (r, 0), (r, 6), (b - 2, 7), (b - 2, 12), (b, 13), (s, n - 118), (m, n - 80), (m, n), (43.8, n), (43.8, n - 60), (0, n - 60)]


def case():
    return solid(Rot(0, 90, 0) * spin(_case_profile()))


def _shot(length: float, blunt: float):
    n, b = RD.case_length, 43.6
    nose = length - n
    ogive = [(b * sqrt(1 - t ** 2) + blunt * t ** 2, n + 85 + t * (nose - 85)) for t in np.linspace(0, 1, 7)]
    return solid(Rot(0, 90, 0) * spin([(0, n - 59), (b, n - 59), (b, n + 6), (b + 0.9, n + 8), (b + 0.9, n + 26), (b, n + 28), *ogive[:-1], (blunt, length), (0, length)]))


def shot_ap():
    return _shot(RD.ap_length, 6.0)


def shot_he():
    return _shot(RD.he_length, 11.0)


# ---- racks in the sponsons (vehicle frame, left side) ----------------------------------------------

RACK_Y = hu.UPPER_IN - 3                                   # wall side of the racks
BINS = {"rear": (AM.rear_x0, AM.rear_x1), "front": (AM.front_x0, AM.front_x1)}
STATIONS = 0.13, 0.46, 0.80
R_RIM = RD.rim_diameter / 2


def _rack(which: str):
    """Frame of a rack: X = forward along the slope of the sponson floor, Z = up; and the pitch of the rows."""
    x0, x1 = BINS[which]
    z = [hu.sponson_top(x0), hu.sponson_top(x1)]
    lift = max(0.0, max(hu.sponson_top(x) - np.interp(x, (x0, x1), z) for x in np.linspace(x0, x1, 30)))
    m = frame((x0, 0, z[0] + lift + 1), (z[0] - z[1], 0, x1 - x0), (x1 - x0, 0, z[1] - z[0]))
    room = hu.ROOF_LOW - 16 - (z[1] + lift + 1)
    return m, hypot(x1 - x0, z[1] - z[0]), min(AM.pitch_z, (room - 6) / 4)


def _rows(which: str):
    pitch = _rack(which)[2]
    return [6 + R_RIM + k * pitch for k in range(4)]


def _columns():
    return [RACK_Y - 14 - R_RIM - k * AM.pitch_y for k in range(4)]


def sponson_rack(which: str):
    """Posts at the wall with the cross bars, the closed panel at the forward end and the open frame at the rear."""
    m, n, pitch = _rack(which)
    ys, zs = _columns(), _rows(which)
    low, top = ys[-1] - R_RIM - 2, zs[-1] + R_RIM + 6
    s = block((n - 3, n - 1), (low, RACK_Y), (0, top)) + block((1, 5), (RACK_Y - 30, RACK_Y), (0, top)) + block((1, 5), (low, low + 26), (0, top))
    s += block((1, 5), (low, RACK_Y), (0, 5)) + block((1, 5), (low, RACK_Y), (top - 5, top))
    s += block((n - 26, n - 1), (low, low + 1.5), (0, top))
    s += block((1, n - 1), (RACK_Y - 6, RACK_Y), (0, 5)) + block((1, n - 1), (RACK_Y - 6, RACK_Y), (top - 5, top))
    for t in STATIONS:
        x = t * n
        s += block((x - 20, x + 20), (RACK_Y - 8, RACK_Y), (0, top))
        for z in zs:
            s += block((x - 18, x + 18), (low, RACK_Y - 7), (z - R_RIM - 2.8, z - R_RIM - 0.8))
    return solid(put(s, m))


def sponson_pads(which: str):
    """Wooden rests between the rows, hollowed out for the rounds."""
    m, n, pitch = _rack(which)
    ys, zs = _columns(), _rows(which)
    low, items = ys[-1] - R_RIM - 2, []
    for t in STATIONS:
        x = t * n
        r = R_RIM + 0.6
        b = None
        for z in zs:
            q = block((x - 16, x + 16), (low + 1, RACK_Y - 9), (z - R_RIM - 0.5, z - 22))
            b = q if b is None else b + q
        for y in ys:
            for z in zs:
                b -= rod((x - 17, y, z), (x + 17, y, z), r)
        items.append(b)
    return together([put(b, m) for b in items])


def sponson_doors(which: str):
    """The sheet doors, four strips each, folded up under the roof."""
    x0, x1 = BINS[which]
    y = _columns()[-1] - R_RIM - 14
    s = None
    for k in range(4):
        q = block((x0 + 12, x1 - 12), (y - 4 * k - 2, y - 4 * k), (hu.ROOF_LOW - 34 - 112, hu.ROOF_LOW - 34))
        s = q if s is None else s + q
    for k in range(4):
        z = hu.ROOF_LOW - 34 if k % 2 == 0 else hu.ROOF_LOW - 146
        s += rod((x0 + 12, y - 4 * k - 3, z), (x1 - 12, y - 4 * k - 3, z), 3.2)
    for x in (x0 + 90, x1 - 90):
        s += block((x - 12, x + 12), (y - 8, y), (hu.ROOF_LOW - 36, hu.ROOF_LOW - GAP))
    return solid(s)


def sponson_rounds():
    """[(which, side, matrix)] of the 64 rounds; those of the right rear rack point backwards."""
    out = []
    for which in BINS:
        m, n, _ = _rack(which)
        for k in (1, -1):
            back = which == "rear" and k < 0
            for y in _columns():
                for z in _rows(which):
                    q = m @ (tu.trans(n - 16, k * y, z) @ tu.mat((0, 0, 0), (0, 0, 1), (-1, 0, 0)) if back else tu.trans(16, k * y, z))
                    out.append((which, k, q))
    return out


# ---- bin at the driver's left -------------------------------------------------------------------

def _nose_bin() -> tuple[float, float, float]:
    """Top height, front end at the top, rear end."""
    top = hu.ROOF_LOW - AM.nose_top
    x1 = hu.FRONT_IN.x(top) - 14
    return top, x1, x1 - AM.nose_length


def _nose_shell(inset: float):
    top, x1, x0 = _nose_bin()
    y1, y0 = hu.UPPER_IN - 2 - inset, hu.UPPER_IN - AM.nose_depth + inset
    dx = 14 + inset
    low = [(x, hu.sponson_top(x) + 2 + inset) for x in (hu.FRONT_IN.x(hu.sponson_top(0)) - dx, hu.SP.x_break_front, x0 + inset)]
    s = side([(x0 + inset, top - inset), (hu.FRONT_IN.x(top - inset) - dx, top - inset), *low], y0, y1)
    if inset:
        return s
    edges = [e for e in s.edges() if abs(e.center().Y - y0) < 1 and abs(e.center().Z - top) < 1]
    return fillet(edges, 45)


def nose_bin():
    """Bin for six rounds: sheet box with a door of three strips."""
    top, x1, x0 = _nose_bin()
    y = hu.UPPER_IN - AM.nose_depth
    s = _nose_shell(0) - _nose_shell(AM.sheet)
    d0, d1 = x0 + 4, x0 + 4 + AM.nose_door
    z1, z2 = top - 125, top - 225
    floor = lambda x: hu.sponson_top(x) + 18  # noqa: E731
    s += rod((d0 + 16, y - 1, z1), (d1 - 16, y - 1, z1), 4) + rod((d0 + 16, y - 1, floor(d0)), (d1 - 16, y - 1, floor(d1)), 4)
    s += block((d1, d1 + 8), (y - 3, y + 1), (floor(d1), top - 40))
    for z in (z1 - 40, z1 - 58, z2 - 60, z2 - 78):
        s += rod((d0 + 45, y + 0.5, z), (d1 - 45, y + 0.5, z), 2.5)
    for x, z in ((x0 + 118, top - 60), (d1 - 5, top - 70)):
        s += block((x - 11, x + 11), (y - 13, y + 1), (z - 32, z + 32)) + rod((x - 14, y - 9, z + 20), (x + 14, y - 9, z + 20), 5)
    return solid(s)


def nose_rounds():
    top, x1, x0 = _nose_bin()
    ys = [hu.UPPER_IN - 2 - 8 - R_RIM - k * 121 for k in (0, 1)]
    z = lambda k: hu.sponson_top(x0) + 12 + R_RIM + 40 + k * 118  # noqa: E731
    return [tu.trans(x0 + 14, y, z(k)) for y in ys for k in range(3)]


# ---- racks at the side walls and bins below the turret floor --------------------------------------

def _floor_z():
    return [AM.floor_z + k * AM.floor_pitch for k in range(4)]


def floor_rack(x0: float):
    """Two stands with straps for four rounds one above the other, against the left side wall."""
    s, y = None, AM.floor_y
    wall = hu.LOWER_IN - GAP
    z0, z1 = _floor_z()[0] - R_RIM - 8, _floor_z()[-1] + 40
    for x in (x0 + 150, x0 + 640):
        q = block((x - 18, x + 18), (wall - 5, wall), (z0, z1)) + block((x - 18, x + 18), (y - R_RIM - 6, wall - 4), (z0, z0 + 5)) + block((x - 18, x + 18), (y - R_RIM - 6, y - R_RIM - 2), (z0, z0 + 40))
        for z in _floor_z():
            q += block((x - 15, x + 15), (y - 10, wall - 4), (z - R_RIM - 1, z - 26)) - rod((x - 16, y, z), (x + 16, y, z), R_RIM + 0.6)
        s = q if s is None else s + q
    return solid(together([b for b in s.solids()]))


def floor_rounds():
    return [(k, tu.trans(x, k * AM.floor_y, z)) for x in (AM.floor_rear_x0, AM.floor_front_x0) for k in (1, -1) for z in _floor_z()]


def _tray(outline):
    z0, z1 = hu.BELLY_TOP + AM.box_low + GAP, hu.BELLY_TOP + AM.box_high - GAP
    p = [np.array(q, float) for q in outline]
    c = [p[i] - p[i - 1] for i in range(len(p))]
    inner = []
    for i, q in enumerate(p):                                # rectangular corners; the outline runs anticlockwise
        a, b = c[i] / np.linalg.norm(c[i]), c[(i + 1) % len(p)] / np.linalg.norm(c[(i + 1) % len(p)])
        inner.append(tuple(q + AM.sheet * (np.array([-a[1], a[0]]) + np.array([-b[1], b[0]]))))
    s = plan(outline, z0, z1) - plan(inner, z0 + AM.sheet, z1 + 1)
    return s + (plan(outline, z1 - 24, z1) - plan([tuple(np.array(q) + 2 * (np.array(q) - np.array(o))) for q, o in zip(inner, outline)], z1 - 25, z1 + 1))


def _box_y():
    return hu.LOWER_IN - AM.box_wall


def tool_bin():
    """Bin below the floor at the left."""
    y = _box_y()
    x = lambda u: AXIS_X + u  # noqa: E731
    return solid(_tray([(x(AM.left_front), y - AM.left_width), (x(AM.left_front), y), (x(AM.left_rear), y), (x(AM.left_rear), y - AM.narrow), (x(AM.left_notch), y - AM.narrow),
                        (x(AM.left_notch), y - AM.left_width)]))


def round_bin():
    """Bin below the floor at the right, for six rounds."""
    y = _box_y()
    x = lambda u: AXIS_X + u  # noqa: E731
    a, b = -y, -y + AM.right_width
    c = -y + AM.narrow
    return solid(_tray([(x(AM.right_rear), a), (x(AM.right_step), a), (x(AM.right_step), c), (x(AM.right_front), c), (x(AM.right_front), b), (x(AM.right_notch), b), (x(AM.right_notch), c),
                        (x(AM.right_rear), c)]))


def bin_rounds():
    y = _box_y()
    z = hu.BELLY_TOP + AM.box_low + GAP + AM.sheet + 0.5 + R_RIM
    inner = -y + AM.right_width - AM.sheet - R_RIM - 2
    outer = [-y + AM.sheet + R_RIM + 2, -y + AM.narrow - R_RIM - 6]
    return [tu.trans(AXIS_X + u + 6, q, z + k * 114) for u, q in ((AM.right_notch, inner), (AM.right_rear, outer[0]), (AM.right_rear, outer[1])) for k in (0, 1)]


# ---- belt bags on the right wall ----------------------------------------------------------------

def belt_bag():
    """Canvas bag with its strap: X towards the wall, Z up, origin at the wall in the middle of its lower edge."""
    b, h, d = BG.width, BG.height, BG.depth
    s = block((-d, 0), (-b / 2, b / 2), (0, h))
    s = fillet(s.edges().filter_by(Axis.Z), 10)
    s += block((-d - 2, -d + 1), (-9, 9), (20, h - 10)) + block((-d - 3, 0), (-b / 2 - 1.5, b / 2 + 1.5), (h - 44, h - 16)) + block((-d - 7, -d), (-17, 17), (h - 52, h - 22))
    return solid(s)


def _bag_at(k: int) -> np.ndarray:
    a = -(BG.first_angle + k * BG.step)
    r = sqrt(WALL ** 2 - (BG.width / 2 + 2) ** 2) - 9
    return tu.rz(a) @ tu.trans(r, 0, BG.bottom_w)


def bag_rail():
    """Two upright strips on the ring and the roof, and the strip between them that holds the bags."""
    a0, a1 = -(BG.first_angle - 6), -(BG.first_angle + 3 * BG.step + 6)
    s = None
    for a in (a0, a1):
        q = Rot(0, 0, a) * block((WALL - 9, WALL - 3), (-15, 15), (RING_TOP + GAP, tu.SH.wall_height - tu.SH.roof_thickness - GAP))
        s = q if s is None else s + q
    z = BG.bottom_w + BG.height - 36
    ring = [polar(WALL - 6, a) for a in np.linspace(a0, a1, 9)]
    for p, q in zip(ring, ring[1:]):
        d = (q - p) / np.linalg.norm(q - p)
        n = np.array([-d[1], d[0]])
        s += plan([tuple(p - 1.5 * n - d), tuple(q - 1.5 * n + d), tuple(q + 1.5 * n + d), tuple(p + 1.5 * n - d)], z, z + 22)
    return solid(s)


# ---- electric gear of the turret (turret frame) ----------------------------------------------------

def _board() -> np.ndarray:
    """X = to the rear along the wall, Y = to the wall, Z = up; origin at the lower edge of the board."""
    p = polar(EL.board_radius, EL.board_angle)
    out = np.array([*(p / EL.board_radius), 0])
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 3] = np.cross(out, (0, 0, 1)), out, (*p, tu.SH.wall_height - tu.SH.roof_thickness - EL.board_drop - EL.board_height)
    return m


def board_frame():
    """Two strips from the roof and one from the turret ring that carry the board."""
    b, h, c = EL.strap_span / 2, EL.board_height, EL.strap
    foot = RING_TOP + GAP - _board()[2, 3]
    s = block((-30, 30), (4.5, 9.5), (foot, h - 60)) + block((-30, 30), (4.5, 44), (foot, foot + 6)) + block((-b - c / 2, b + c / 2), (4.5, 9.5), (h - 75, h - 50))
    for k in (-1, 1):
        s += block((k * b - c / 2, k * b + c / 2), (4.5, 9.5), (h - 76, h + EL.board_drop - GAP))
    return solid(put(s, _board()) - tu._ring_bolt_heads())


def board():
    return solid(put(block((-EL.board_width / 2, EL.board_width / 2), (0, 4), (0, EL.board_height)), _board()))


def board_gear():
    """Spare battery, two junctions, socket, main switch and lamp switch, and the two intercom boxes."""
    h = EL.board_height
    knob = lambda x, z, r, t: rod((x, -GAP, z), (x, -t, z), r)  # noqa: E731
    case_ = lambda x, z, a, b, t: fillet(block((x - a / 2, x + a / 2), (-t, -GAP), (z - b / 2, z + b / 2)).edges().filter_by(Axis.Y), 6)  # noqa: E731
    items = [case_(0, h - 47, 136, 100, 58), case_(0, 160, 60, 30, 26), case_(-90, 57, 65, 104, 40), case_(90, 57, 65, 104, 40)]
    items += [knob(k * 90, h - 82, 19, 24) for k in (-1, 1)] + [knob(-90, 160, 19, 22) + block((-96, -84), (-10, -GAP), (128, 192)), knob(90, 160, 18, 14) + rod((90, -14, 160), (90, -18, 188), 3)]
    return together([put(s, _board()) for s in items])


def cable_box():
    """Kasten 5c, where the cables come up from the floor."""
    a = radians(122)
    s = fillet(block((-34, 0), (-60, 60), (0, 140)).edges().filter_by(Axis.X), 8)
    return solid(put(s + rod((-17, 0, -40), (-17, 0, 5), 12), tu.rz(degrees(a)) @ tu.trans(WALL - 12, 0, 215)))


SMOKE_BOX = (-150.0, 918.0, 12.0), (4.0, 219.0, 0.0)            # u, v, turn
LAMPS = (-6.0, 727.0), (880.0, 489.0), (540.0, 700.0), (572.0, -780.0)


def smoke_box():
    """Trigger box of the smoke launchers, hanging from the roof: origin on the roof."""
    s = block((-28, 28), (-70, 70), (-46, -GAP)) + block((-20, 20), (-84, 84), (-6, -GAP))
    for k in (-1, 0, 1):
        s += rod((-28, k * 40, -26), (-36, k * 40, -26), 9)
    return solid(s)


def lamp():
    return solid(rod((0, 0, -18), (0, 0, -GAP), 34) + (Pos(0, 0, -18) * Sphere(26) & block((-40, 40), (-40, 40), (-60, -17))))


def _roof_frame(u, v, turn=0.0) -> np.ndarray:
    slope = -tu.SH.roof_slope if u > tu.SH.roof_break_u else 0.0
    return tu.trans(u, v, roof_low(u)) @ tu.elev(slope) @ tu.rz(turn)


def turret_cables():
    """Lines of the lamps and of the smoke launchers under the roof, and the sleeve along the ring."""
    m = _board()
    at = lambda x, y, z: tuple((m @ (x, y, z, 1))[:3])  # noqa: E731
    top = lambda u, v, d=9: (u, v, roof_low(u) - d)  # noqa: E731
    h = EL.board_height
    items = [rope([at(-60, 20, h - 30), at(-60, 20, h + 30), top(255, 935), top(420, 860), top(700, 780), top(930, 720), top(985, 640), top(985, 200), top(985, -250), top(940, -300),
                   top(640, -300), top(572, -360), top(572, -742)], 12)]
    items.append(rope([top(985, 489, 9), top(950, 489, 9), top(918, 489, 9)], 7))
    items.append(rope([top(420, 850, 10), top(500, 760, 10), top(540, 738, 10)], 7))
    items.append(rope([at(50, 20, h - 30), at(50, 20, h + 34), top(60, 900), top(10, 820), top(-6, 765)], 9))
    items.append(rope([at(90, 20, h - 30), at(95, 24, h + 28), top(-40, 975, 12), top(-118, 950, 16)], 9))
    items.append(rope([at(20, 20, h - 30), at(20, 14, h + 36), top(110, 820), top(120, 500), top(90, 330), top(4, 306)], 9))
    a = lambda r, deg, w: (*polar(r, deg), w)  # noqa: E731
    items.append(rope([a(WALL - 30, 119, 214), a(WALL - 30, 118, 184), a(WALL - 28, 112, 174), a(WALL - 26, 104, 172), a(WALL - 26, 95, 172), a(WALL - 28, 84, 178), a(EL.board_radius + 23, 79.5, 190),
                       a(EL.board_radius + 23, 79.5, 395)], 22))
    return together(items)


# ---- spare vision blocks behind the commander: X towards the wall, Y to the side, Z up, 0 in the middle of the back of the box ----

def _stowage(k: int) -> np.ndarray:
    """Place of the box in the turret: the back of its brackets touches the curved wall."""
    a = 180.0 - SB.angle[k]
    r = sqrt(WALL ** 2 - ((SB.bracket_pitch + SB.bracket_width) / 2) ** 2) - SB.bracket - GAP
    return tu.trans(*polar(r, a), roof_low(tu.CU.u) - SB.drop) @ tu.rz(a)


def block_box():
    """Open box of sheet metal on its two brackets, with the bar that keeps the blocks in."""
    w, h, d, t = SB.width / 2, SB.height / 2, SB.depth, SB.sheet
    wide, thick = SB.bar
    s = block((-d, 0), (-w, w), (-h, h)) - block((-d - 1, -t), (-w + t, w - t), (-h + t, h - t))
    for k in (-1, 1):
        y = k * SB.bracket_pitch / 2
        b = (y - SB.bracket_width / 2, y + SB.bracket_width / 2)
        s += block((0, 5), b, (-h - 6, h + 6)) + block((0, SB.bracket), b, (h + 1, h + 6)) + block((0, SB.bracket), b, (-h - 6, -h - 1))
        for z in (-h + 13, h - 13):
            s += rod((-t - 3, y, z), (1, y, z), 5)
        # arms of the bar: from the bolt near the back down to the middle of the front
        q = side([(-15, h - 24), (-15, h - 12), (-4, h - 12), (-4, h - 22), (-d + 8, -wide / 2), (-d - 6, -wide / 2), (-d - 6, wide / 2), (-d + 4, wide / 2)], *sorted((k * (w + 2), k * (w + 2 + thick))))
        s += q + rod((-10, k * (w - 0.5), h - 17), (-10, k * (w + 9), h - 17), 5)
    s += block((-d - 6, -d - 6 + thick), (-w - 2 - thick, w + 2 + thick), (-wide / 2, wide / 2))
    return solid(s)


def block_box_text():
    """Black letters on the bar."""
    m = frame((-SB.depth - 6 - 0.02, 0, -0.5), (-1, 0, 0), (0, -1, 0))
    return Compound(children=[f for f in put(extrude(Text("2 Schutzgläser", font_size=9, font="DejaVu Sans").faces(), 0.3, dir=(0, 0, 1)), m).solids()])


def _spares() -> list[np.ndarray]:
    """The two blocks in a box (turret.vision_block: X outwards, long side Y), on end and head to tail."""
    half, out = tu.VB.depth / 2, []
    for k in (-1, 1):
        x = np.array([-k, 0, 0.0])
        m = np.eye(4)
        m[:3, 0], m[:3, 1], m[:3, 2] = x, (0, 0, 1), np.cross(x, (0, 0, 1))
        m[:3, 3] = np.array([-SB.sheet - 3.5 - half, k * SB.pair_pitch / 2, -SB.height / 2 + SB.sheet + GAP + tu.VB.width / 2]) + half * x
        out.append(m)
    return out


# ---- batteries and lines in the hull (vehicle frame) ---------------------------------------------

def battery_frame():
    """Frame of the left battery on its four legs, with the hold-down bar."""
    x, y, a, b = EL.frame_x, EL.frame_y, EL.frame_length / 2, EL.frame_width / 2
    z = hu.BELLY_TOP + EL.frame_low
    s = block((x - a, x + a), (y - b, y + b), (z + GAP, z + EL.frame_height)) - block((x - a + 4, x + a - 4), (y - b + 4, y + b - 4), (z + 5, z + 99))
    s -= block((x - a + 70, x + a - 70), (y - b + 60, y + b - 60), (z - 1, z + 9))
    for i in (-1, 1):
        for y0 in (y - b + 6, y + b - 40):
            s += block((x + i * (a - 30) - 15, x + i * (a - 30) + 15), (y0, y0 + 28), (hu.BELLY_TOP + GAP, z + 3))
        px = x + i * (a - 8)
        s += rod((px, y, z + 4), (px, y, z + EL.frame_height + EL.battery_height - 12), 5)
    s += block((x - a + 2, x + a - 2), (y - 14, y + 14), (z + 6 + EL.battery_height, z + 12 + EL.battery_height))
    return solid(s)


def battery():
    """Lead battery; origin in the middle of its foot."""
    a, b, h = EL.battery_length, EL.battery_width, EL.battery_height
    s = Pos(0, 0, h / 2) * Box(a, b, h)
    s = fillet(s.edges().filter_by(Axis.Z), 10)
    s -= block((-a, a), (-20, 20), (h - 6, h + 1))
    for i in range(6):
        for k in (-1, 1):
            s += rod(((i - 2.5) * a / 6.4, k * 72, h - 1), ((i - 2.5) * a / 6.4, k * 72, h + 9), 15)
    for i in (-1, 1):
        s += rod((i * (a / 2 - 40), 125, h - 1), (i * (a / 2 - 40), 125, h + 20), 9)
    return solid(s)


def hull_cables():
    """Cables of the batteries: the link between them, the two to the starter behind the bulkhead, and the one forward to the crew."""
    z = hu.BELLY_TOP + EL.frame_low + 5 + GAP + EL.battery_height + 28.5                             # resting on the terminals
    x, y, a = EL.frame_x, EL.frame_y, EL.battery_length / 2 - 40
    wall, end = hu.FW.x_front + 0.5, EL.battery_length / 2
    items = []
    r, l = -y - 125, y + 125
    items.append(rope([(x + a, l + 8, z), (x + a, 150, z), (x + a, -150, z), (x + a, r - 8, z)], 16))
    for k, q in ((1, l), (-1, r)):
        items.append(rope([(x - a + 8, q, z), (x - a - 25, q, z), (x - end - 12, q, z - 6), (wall + 20, k * (abs(q) + 6), z - 45), (wall + 18, k * (abs(q) + 25), 800), (wall, k * (abs(q) + 25), 790)], 16))
    items.append(rope([(x + a - 8, l + 17, z), (x + a + 25, l + 14, z), (x + end + 18, l, z - 14), (x + end + 34, 380, 850), (x + end + 50, 362, 740), (x + a + 200, 352, 712), (-1300, 352, 712), (-860, 352, 712),
                       (-560, 350, 712)], 14))
    items.append(fillet(block((-560, -430), (325, 385), (690, 790)).edges().filter_by(Axis.X), 8))
    return together(items)


# ---- crank arm of the idler (vehicle frame, left side) ----------------------------------------------

def idler_axis() -> np.ndarray:
    """Axle of the idler (X, Z): where the layout of the track puts it."""
    return np.array([lo.solve_track()[0], lo.IDL.z])


def crank_axis() -> np.ndarray:
    """Axis of the crank in the hull (X, Z)."""
    return np.array([lo.IDL.pivot_x, lo.IDL.pivot_z], float)


def crank_radius() -> float:
    return float(np.linalg.norm(idler_axis() - crank_axis()))


def idler_arm():
    """Leitradkurbel: thick shaft through the side of the hull, short arm, axle of the idler."""
    (x, z), (xi, zi) = crank_axis(), idler_axis()
    y0, y1 = hu.LOWER_IN - 100, hu.PL.lower_half_width + 27
    s = rod((x, y0, z), (x, y1 + 5, z), IA.shaft_radius) + rod((x, y1, z), (x, y1 + 40, z), 106)
    d = np.array([xi - x, zi - z]) / crank_radius()
    n = np.array([-d[1], d[0]])
    a, b, c = np.array([x, z]), np.array([xi, zi]), 84
    s += rod((xi, y1 + 12, zi), (xi, y1 + 58, zi), c)
    s += side([tuple(a - 104 * n), tuple(b - c * n), tuple(b + c * n), tuple(a + 104 * n)], y1 + 12, y1 + 40)
    s += rod((xi, y1 + 55, zi), (xi, 1398, zi), IA.axle_radius) + rod((xi, y1 + 55, zi), (xi, 1228, zi), 72) + rod((xi, 1384, zi), (xi, 1406, zi), 78)
    yc, bore = abs(lo.vehicle_centre_y()), 105                    # bearings that fill the hub of the wheel
    for k in (-1, 1):
        s += rod((xi, yc + k * 40, zi), (xi, yc + k * 66, zi), bore - 0.5)
    s += block((x - 9, x + 9), (y1 + 2, y1 + 24), (z + 100, z + 118))                                # pointer on top
    return solid(s)


def idler_bearing():
    """Sleeve of the crank in the side wall, with the ring outside and its two marks."""
    x, z = crank_axis()
    y, w = hu.LOWER_IN, hu.PL.lower_half_width
    s = rod((x, y - 60, z), (x, w + 24, z), IA.sleeve_radius) + rod((x, w + GAP, z), (x, w + 24, z), IA.ring_radius) + rod((x, y - 16, z), (x, y - GAP, z), IA.ring_radius - 12)
    s -= rod((x, y - 61, z), (x, w + 25, z), IA.shaft_radius + GAP)
    for k in (-1, 1):
        a = radians(k * IA.mark)
        s += put(block((-7, 7), (-1, 5), (118, 130)), frame((x, w + 24, z), (sin(a), 0, cos(a)), (cos(a), 0, -sin(a))))
    return solid(s)


def idler_adjuster():
    """Lever on the crank inside the hull and the threaded rod to the rear plate that turns it."""
    x, z = crank_axis()
    y = hu.LOWER_IN - 98
    r = IA.shaft_radius
    tip = np.array([x + 20, z + 150])
    s = rod((x, y, z), (x, y + 26, z), r + 24) + side([(x - 70, z + 40), (x + 70, z + 40), (tip[0] + 26, tip[1]), (tip[0] - 26, tip[1])], y, y + 26) + rod((tip[0], y, tip[1]), (tip[0], y + 26, tip[1]), 30)
    s -= rod((x, y - 1, z), (x, y + 27, z), r + GAP)
    end = np.array([hu.REAR_IN.x(tip[1]) + 5, tip[1]])
    s += rod((tip[0], y - 20, tip[1]), (tip[0], y + 2, tip[1]), 22) + rod((tip[0], y - 12, tip[1]), (end[0] + 30, y - 12, end[1]), 14) + rod((end[0] + 40, y - 12, end[1]), (end[0], y - 12, end[1]), 26)
    return solid(s)


# ---- lists -----------------------------------------------------------------------------------

def _right(make, *args):
    return lambda: solid(mirrored(make(*args)))


def build_parts():
    """{part: (function, group, material)}"""
    p = {
        "sight_mount": (sight_mount, "sight", "black"), "sight_head": (sight_head, "sight", "black"), "sight_body": (sight_body, "sight", "black"),
        "sight_pads": (sight_pads, "sight", "rubber"), "sight_hanger": (sight_hanger, "sight", "black"), "sight_lugs": (sight_lugs, "sight", "ivory"),
        "mg34": (mg34, "machine gun", "gun"), "mg_mount": (mg_mount, "machine gun", "ivory"), "mg_bag": (mg_bag, "machine gun", "canvas"),
        "balance_lever": (balance_lever, "balancer", "ivory"), "balance_bearing": (balance_bearing, "balancer", "ivory"), "balance_spring": (balance_spring, "balancer", "black"),
        "balance_rod": (balance_rod, "balancer", "steel"), "balance_block": (balance_block, "balancer", "ivory"), "aux_spring": (aux_spring, "balancer", "black"),
        "aux_rod": (aux_rod, "balancer", "steel"), "aux_stand": (aux_stand, "balancer", "ivory"),
        "seat_beam": (seat_beam, "seat", "ivory"), "gunner_seat_frame": (gunner_seat_frame, "seat", "grey"), "gunner_cushion": (gunner_cushion, "seat", "leather"),
        "gunner_back_frame": (gunner_back_frame, "seat", "grey"), "gunner_back_pad": (gunner_back_pad, "seat", "leather"),
        "commander_seat_frame": (commander_seat_frame, "seat", "grey"), "commander_cushion": (commander_cushion, "seat", "leather"), "commander_back_pad": (commander_back_pad, "seat", "leather"),
        "loader_seat_frame": (loader_seat_frame, "seat", "grey"), "loader_cushion": (loader_cushion, "seat", "leather"), "loader_back_pad": (loader_back_pad, "seat", "leather"),
        "driver_seat_stand": (driver_seat_stand, "seat", "grey"), "driver_seat_frame": (driver_seat_frame, "seat", "grey"), "driver_cushions": (driver_cushions, "seat", "leather"),
        "case": (case, "ammunition", "case"), "shot_ap": (shot_ap, "ammunition", "shot_ap"), "shot_he": (shot_he, "ammunition", "shot_he"),
        "nose_bin": (nose_bin, "rack", "ivory"), "tool_bin": (tool_bin, "rack", "ivory"), "round_bin": (round_bin, "rack", "ivory"),
        "belt_bag": (belt_bag, "machine gun", "canvas"), "bag_rail": (bag_rail, "machine gun", "ivory"),
        "board_frame": (board_frame, "electric", "ivory"), "board": (board, "electric", "black"), "board_gear": (board_gear, "electric", "grey"), "cable_box": (cable_box, "electric", "grey"),
        "smoke_box": (smoke_box, "electric", "black"), "lamp": (lamp, "electric", "grey"), "turret_cables": (turret_cables, "electric", "rubber"),
        "block_box": (block_box, "vision blocks", "ivory"), "block_box_text": (block_box_text, "vision blocks", "rubber"),
        "spare_block": (tu.vision_block, "vision blocks", "black"), "spare_glass": (tu.vision_glass, "vision blocks", "glass"),
        "battery_frame_L": (battery_frame, "electric", "steel_painted"), "battery_frame_R": (_right(battery_frame), "electric", "steel_painted"), "battery": (battery, "electric", "battery"),
        "hull_cables": (hull_cables, "electric", "rubber"),
        "idler_arm_L": (idler_arm, "idler", "outside"), "idler_arm_R": (_right(idler_arm), "idler", "outside"),
        "idler_bearing_L": (idler_bearing, "idler", "outside"), "idler_bearing_R": (_right(idler_bearing), "idler", "outside"),
        "idler_adjuster_L": (idler_adjuster, "idler", "steel_painted"), "idler_adjuster_R": (_right(idler_adjuster), "idler", "steel_painted"),
    }
    for w in BINS:
        for make, name, material in ((sponson_rack, "sponson_rack", "ivory"), (sponson_pads, "sponson_pads", "wood"), (sponson_doors, "sponson_doors", "ivory")):
            p[f"{name}_{w}_L"] = ((lambda f=make, k=w: f(k)), "rack", material)
            p[f"{name}_{w}_R"] = (_right(make, w), "rack", material)
        x0 = AM.floor_rear_x0 if w == "rear" else AM.floor_front_x0
        p[f"floor_rack_{w}_L"] = ((lambda x=x0: floor_rack(x)), "rack", "wood")
        p[f"floor_rack_{w}_R"] = (_right(floor_rack, x0), "rack", "wood")
    return p


# Closed shells of thin sheet that are drawn solid have none; sheet parts are drawn with their thickness.
DENSITY = {"wood": "wood_density", "leather": "soft_density", "canvas": "soft_density", "rubber": "rubber_density", "battery": "battery_density",
           "shot_ap": "shot_density", "shot_he": "shot_density", "case": "powder_density"}
LIGHT = {"sight_head": 0.4, "sight_body": 0.4, "sight_mount": 1.0, "board_gear": 0.3, "cable_box": 0.3, "smoke_box": 0.3, "lamp": 0.3, "spare_glass": 0.32}
"""Share of metal in parts whose hollow inside is not drawn."""


def density(part: str, material: str) -> float:
    return getattr(MA, DENSITY.get(material, "steel_density")) * LIGHT.get(part, 1.0)


def _rounds():
    """[(name, matrix, kind)] of the 92 rounds. Two of three are armour piercing at the front racks, the rest high explosive."""
    out = []
    for n, (which, k, m) in enumerate(sponson_rounds()):
        out.append((f"round_{which}_{'L' if k > 0 else 'R'}_{n % 16 + 1:02d}", m, "ap" if n % 2 else "he"))
    out += [(f"round_nose_{i + 1:02d}", m, "ap") for i, m in enumerate(nose_rounds())]
    out += [(f"round_floor_{'L' if k > 0 else 'R'}_{i + 1:02d}", m, "ap") for i, (k, m) in enumerate(floor_rounds())]
    out += [(f"round_bin_{i + 1:02d}", m, "ap") for i, m in enumerate(bin_rounds())]
    return out


def poses(elevation: float) -> dict[str, np.ndarray]:
    """Frames (vehicle, turret at 12 o'clock) of everything that moves when the gun is elevated."""
    gun = M_GUN @ tu.elev(elevation)
    j, h, tube, hang = sight_state(elevation)
    out = {n: gun for n in ("sight_mount", "sight_head", "mg34", "mg_mount", "mg_bag")}
    body = M_GUN @ tu.trans(j[0], 0, j[1]) @ tu.elev(tube) @ tu.trans(-JOINT[0], 0, -JOINT[1])
    out |= {"sight_body": body, "sight_pads": body}
    out["sight_hanger"] = M_GUN @ tu.trans(ROOF_PIN[0], V_SIGHT, ROOF_PIN[1]) @ tu.elev(hang)
    out["balance_lever"] = M_TURRET @ tu.side_frame(PIVOT[0], tu.BA.v, PIVOT[1], tu.balance_state(elevation)[3])
    d = _spring_direction(elevation)
    out["balance_spring"] = M_TURRET @ frame(REAR, _along(d), d)
    out["balance_rod"] = M_TURRET @ frame(_lever_tip(elevation), _along(d), d)
    p, a = _aux_state(elevation)
    out["aux_spring"] = M_TURRET @ tu.side_frame(p[0], AUX_V, p[1], a)
    out["aux_rod"] = M_TURRET @ tu.side_frame(FOOT[0], AUX_V, FOOT[1], a)
    return out


GUN = ("sight_mount", "sight_head", "mg34", "mg_mount", "mg_bag")
TURRET = ("sight_lugs", "balance_bearing", "balance_block", "aux_stand", "seat_beam", "gunner_seat_frame", "gunner_cushion", "gunner_back_frame", "gunner_back_pad", "commander_seat_frame",
          "commander_cushion", "commander_back_pad", "loader_seat_frame", "loader_cushion", "loader_back_pad", "bag_rail", "board_frame", "board", "board_gear", "cable_box", "turret_cables")
HULL = ("nose_bin", "tool_bin", "round_bin", "battery_frame_L", "battery_frame_R", "hull_cables")


def assembly(elevation: float = 0.0) -> list[tuple[str, str, np.ndarray, str]]:
    """(instance, part, matrix, what it moves with): elevating (with the gun), linked (driven by the
    elevation), turret, hull, or idler (outside of the hull)."""
    out = [(n, n, m, "elevating" if n in GUN else "linked") for n, m in poses(elevation).items()]
    out += [(n, n, M_TURRET, "turret") for n in TURRET]
    out += [(f"belt_bag_{k + 1}", "belt_bag", M_TURRET @ _bag_at(k), "turret") for k in range(4)]
    out += [(f"smoke_box_{i + 1}", "smoke_box", M_TURRET @ _roof_frame(*q), "turret") for i, q in enumerate(SMOKE_BOX)]
    out += [(f"lamp_{i + 1}", "lamp", M_TURRET @ _roof_frame(*q), "turret") for i, q in enumerate(LAMPS)]
    for k in range(2):
        m = M_TURRET @ _stowage(k)
        out += [(f"block_box_{k + 1}", "block_box", m, "turret"), (f"block_box_text_{k + 1}", "block_box_text", m, "turret")]
        out += [(f"spare_{p}_{2 * k + i + 1}", f"spare_{p}", m @ q, "turret") for i, q in enumerate(_spares()) for p in ("block", "glass")]
    parts = build_parts()
    out += [(n, n, I4, "hull") for n in parts if n in HULL or n.startswith(("sponson_", "floor_rack"))]
    z = hu.BELLY_TOP + EL.frame_low + 5 + GAP
    out += [(f"battery_{s}", "battery", tu.trans(EL.frame_x, k * EL.frame_y, z) @ (I4 if k > 0 else tu.rz(180)), "hull") for k, s in ((1, "L"), (-1, "R"))]
    out += [(f"driver_{n}", f"driver_{n}", tu.trans(DS.x, DS.y, hu.BELLY_TOP), "hull") for n in ("seat_stand", "seat_frame", "cushions")]     # the radio operator sits in controls.py
    for n, m, kind in _rounds():
        out += [(f"{n}_case", "case", m, "hull"), (f"{n}_shot", f"shot_{kind}", m, "hull")]
    out += [(n, n, I4, "idler") for n in parts if n.startswith("idler_")]
    return out
