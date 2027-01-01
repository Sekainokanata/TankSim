"""Places of the driver and the radio operator of Tiger 131: steering wheel, pedals, brake levers, gear
selector, instrument panel, visor, compass, radio set, and the machine gun in the front plate.

Everything is in the vehicle frame (X forward, Y left, Z up) as it stands at rest: wheel straight, pedals
up, levers off, first gear, direction lever in the middle, needles at their first mark, machine gun level.
Only the parts of the machine gun have the centre of the ball as their origin (X along the barrel).
params/controls.yaml has the main dimensions with their sources; the small shapes follow the plates named
there and are estimated. `moves()` lists every joint with its axis, travel and channel (build_rig.py).
"""
from __future__ import annotations

from math import acos, asin, cos, degrees, hypot, radians, sin, sqrt

import numpy as np
from build123d import Axis, Box, Circle, Compound, Cylinder, Edge, Face, Plane, Pos, Rot, Solid, Sphere, Text, Vector, Wire, extrude, fillet

from . import hull as hu
from . import interior as it
from .fittings import bent, rope, together
from .hull import block, frame, front_frame, mirrored, plan, put, rod, side, solid, spin
from .params import load
from .turret import trans

P = load("controls")
WH, PE, BK, GE, PA, DR, RA, MG, BA, USE = (P[k] for k in ("wheel", "pedals", "brakes", "gears", "panel", "driver", "radio", "hull_mg", "bags", "use"))
PS, KF, CH, BE = (P[k] for k in ("periscope", "kff2", "starter", "belt"))
GAP = 0.3
I4 = np.eye(4)
BOX_SIDE = 155.3                                            # left and right face of the gearbox case ...
BOX_BULGE = 193.0                                           # ... and of its clutch housing (X -560 to -380)
BOX_TOP = 1162.0
STEER_SIDE = 360.0                                          # left face of the steering unit


# ---- helpers ------------------------------------------------------------------

def text(s: str, size: float, thick: float = 0.4):
    """Raised letters around the origin, facing +Z."""
    return extrude(Text(s, font_size=size, font="DejaVu Sans").faces(), thick, dir=(0, 0, 1))


def apart(items):
    """One part from many pieces that do not touch (much faster than joining them)."""
    return Compound(children=[s for q in items for s in q.solids()])


def ribbed(w: float, h: float, t: float, n: int):
    """Tread plate of a pedal: X across, Y up, ribs on the +Z face."""
    s = fillet((Pos(0, 0, -t / 2) * Box(w, h, t)).edges().filter_by(Axis.Z), 6)
    for y in np.linspace(-h / 2 + 8, h / 2 - 8, n):
        s += Pos(0, float(y), 1) * Box(w - 10, 4, 3)
    return s


def about_y(p, axis, deg: float) -> np.ndarray:
    """Point (x, z) turned about an axis along +Y through `axis`: up goes forward for deg > 0."""
    a, x, z = radians(deg), p[0] - axis[0], p[1] - axis[1]
    return np.array([axis[0] + x * cos(a) + z * sin(a), axis[1] + z * cos(a) - x * sin(a)])


# ---- steering wheel --------------------------------------------------------------

HUB = np.array([WH.x, WH.y, WH.z], float)
COLUMN = np.array([cos(radians(WH.tilt)), 0, -sin(radians(WH.tilt))])         # from the wheel down to the box
FOOT = HUB + WH.column * COLUMN
M_WHEEL = frame(HUB, -COLUMN, (0, -1, 0))                    # local X to the driver's right, Y up in the wheel, Z to the driver


def steering_wheel():
    """Hub, four spokes and the shaft in the column."""
    r = WH.diameter / 2 - WH.rim / 2
    s = Pos(0, 0, -6) * Cylinder(30, 40) + Pos(0, 0, 16) * Cylinder(17, 10) + rod((0, 0, -20), (0, 0, -150), 13)
    for a in (45, 135, 225 + 3, 315 - 3):
        q = Rot(0, 0, a) * (block((24, r - 2), (-9, 9), (-9, -2)) + block((20, 60), (-13, 13), (-11, -1)))
        s += q
    return solid(put(s, M_WHEEL))


def steering_rim():
    """Rim with grips for the fingers, open at the bottom."""
    r, a0 = WH.diameter / 2 - WH.rim / 2, WH.open / 2 - 90
    p = lambda a: Vector(r * cos(radians(a)), r * sin(radians(a)), 0)  # noqa: E731
    a1 = 180 - a0
    arc = Edge.make_three_point_arc(p(a0), p(90), p(a1))
    s = Solid.sweep((Plane(arc @ 0, z_dir=arc % 0) * Circle(WH.rim / 2 - 1.5)).face(), Wire([arc]))
    n = 33
    for k in range(n):
        a = a0 + (a1 - a0) * k / (n - 1)
        s += Pos(*p(a)) * Sphere(WH.rim / 2)
    for a in (45, 135, 228, 312):                          # seats of the spokes
        s -= Rot(0, 0, a) * block((r - 20, r - 1.9), (-9.1, 9.1), (-9.1, -1.9))
    return solid(put(s, M_WHEEL))


def steering_column():
    """Column with its rib, the box with the bevel gears, and the tube to the steering unit."""
    a, b = HUB + 45 * COLUMN, FOOT - 30 * COLUMN
    s = rod(a, b, 27) + rod(a, a + 40 * COLUMN, 31) - rod(a - COLUMN, b, 14)
    m = frame(FOOT, -COLUMN, (0, 1, 0))
    s += put(fillet(block((-46, 46), (-46, 46), (-34, 34)).edges().filter_by(Axis.Z), 14), m)
    for x in (-36, 36):
        for y in (-36, 36):
            s += put(rod((x, y, 33), (x, y, 41), 7), m)
    s += rod(FOOT, (FOOT[0], STEER_SIDE + 6, FOOT[2]), 26) + rod((FOOT[0], STEER_SIDE + GAP, FOOT[2]), (FOOT[0], STEER_SIDE + 11, FOOT[2]), 42)
    # rib between column and tube
    q = lambda along, y: (*(FOOT - along * COLUMN)[[0]], y, (FOOT - along * COLUMN)[2])  # noqa: E731
    n = np.cross(COLUMN, (0, 1, 0))
    tri = [np.array(q(20, WH.y - 40)), np.array(q(190, WH.y - 22)), np.array(q(20, WH.y - 130))]
    s += extrude(Face(Wire.make_polygon([Vector(*(t - 4 * n)) for t in tri], close=True)), 8, dir=tuple(n))
    s -= rod(a - COLUMN, b, 14)
    return solid(s)


# ---- pedals ----------------------------------------------------------------------------------

PEDAL = np.array([PE.x, PE.z], float)
ROD_Z = 668.0                                                # the rods from the pedals to the rear
ARM = ROD_Z - PE.z                                           # of the pedals
CROSS = np.array([265.0, 730.0])                             # cross shaft of the clutch
CLUTCH_END = np.array([-430.0, 790.0])                       # shaft of the clutch in the gearbox
CLUTCH_ROD = 690.0
BRAKE = np.array([BK.shaft_x, BK.shaft_z], float)
CLUTCH_ROD_Y = 214.0


def pedal_stand():
    """Brackets on the lower nose plate with the shaft of the two pedals and the hinge of the accelerator."""
    s = rod((PE.x, 452, PE.z), (PE.x, 632, PE.z), 11)
    foot = lambda x: hu.CHIN_IN.z(x) + GAP * 1.2  # noqa: E731
    for y in (456, 546, 640):
        s += side([(PE.x - 45, foot(PE.x - 45)), (PE.x + 45, foot(PE.x + 45)), (PE.x + 16, PE.z + 14), (PE.x - 16, PE.z + 14)], y - 4, y + 4)
    s += side([(PE.x - 45, foot(PE.x - 45)), (PE.x + 45, foot(PE.x + 45)), (PE.x + 45, foot(PE.x + 45) + 6), (PE.x - 45, foot(PE.x - 45) + 6)], 380, 644)
    x, z = _gas_hinge()
    for y in (PE.gas_y - 34, PE.gas_y + 34):
        s += side([(x - 5, foot(x - 5)), (PE.x - 30, foot(PE.x - 30)), (x + 12, z + 12), (x - 12, z + 8), (x - 12, z - 8)], y - 3, y + 3)
    s += rod((x, PE.gas_y - 37, z), (x, PE.gas_y + 37, z), 5)
    return solid(s)


def _gas_hinge() -> tuple[float, float]:
    return PE.x - 52.0, PE.z - 26.0


def _pedal(y: float, pad_y: float, w: float, h: float, pin_side: float):
    """Lever of a pedal with its tread; the arm for the rod is above the shaft."""
    x, z = PEDAL
    s = rod((x, y - 16, z), (x, y + 16, z), 20)
    s += rope([(x, y, z + 12), (x - 6, y, z + 60), (x - 30, y, z + 112), (x - 58, y, z + 152)], 20)
    top = np.array([x - 62, pad_y, z + 158])
    n = np.array([-0.80, 0, 0.60])
    s += put(ribbed(w, h, 9, 6), frame(top + 12 * n, n, (0, -1, 0)))
    s += rod(top - (0, pad_y - y, 0), top + 6 * n, 9)
    s += side([(x - 13, z + 13), (x + 13, z + 13), (x + 9, ROD_Z + 9), (x - 9, ROD_Z + 9)], pin_side - 5, pin_side + 5)
    s += rod((x, min(y, pin_side - 5), z + 16), (x, max(y, pin_side + 5), z + 16), 9)
    s -= rod((x, y - 40, z), (x, y + 40, z), 11 + GAP)
    return s


def pedal_clutch():
    y = PE.clutch_y
    return solid(_pedal(y, y - 6, 84, 58, y + 18) + rod((PE.x, y + 8, ROD_Z), (PE.x, y + 36, ROD_Z), 5))


def pedal_brake():
    y = PE.brake_y
    return solid(_pedal(y, y, 70, 62, y + 22) + rod((PE.x, y + 12, ROD_Z), (PE.x, y + 40, ROD_Z), 5))


def pedal_gas():
    """Long plate on a hinge."""
    x, z = _gas_hinge()
    d = np.array([0.50, 0, 0.866])
    n = np.array([-0.866, 0, 0.50])
    m = frame(np.array([x, PE.gas_y, z]) + 118 * d + 9 * n, n, (0, -1, 0))
    s = put(ribbed(56, 214, 5, 15), m) + rod((x, PE.gas_y - 29, z), (x, PE.gas_y + 29, z), 10)
    s += put(block((-20, 20), (-108, -60), (-12, -4)), m)
    s -= rod((x, PE.gas_y - 40, z), (x, PE.gas_y + 40, z), 5 + GAP)
    return solid(s)


def _fork(p, d, y, slot=0.0):
    """End of a pull rod around the pin at p = (x, z); d points along the rod (x, z). A slot along the rod lets the
    pin run on when another control moves it."""
    d = np.asarray(d, float) / hypot(*d)
    a = np.array([p[0], y, p[1]], float)
    e = np.array([d[0], 0, d[1]])
    b = a + slot * e
    s = rod(b + 14 * e, b + 44 * e, 8) + it.capsule((a[0], a[2]), (b[0] + e[0], b[2] + e[2]), 12, y - 5, y + 5) + rod(b, b + 20 * e, 7)
    return s - it.capsule((a[0], a[2]), (b[0] + 0.01 * e[0], b[2] + 0.01 * e[2]), 5 + (1.5 if slot else GAP), y - 20, y + 20)


def pull_rod(a, b, y: float, slot: float = 0.0):
    """Rod with an eye at both ends, a and b = (x, z); the slot is at b."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = (b - a) / np.linalg.norm(b - a)
    p, q = a + 30 * d, b - 30 * d
    return solid(_fork(a, d, y) + _fork(b, -d, y, slot) + rod((p[0], y, p[1]), (q[0], y, q[1]), 5.5))


Y_BRAKE_ROD, Y_CLUTCH_ROD = PE.brake_y + 34.0, PE.clutch_y + 30.0


def brake_pedal_rod():
    return pull_rod((PE.x, ROD_Z), (BRAKE[0], ROD_Z), Y_BRAKE_ROD, 15.0)


def clutch_rod_front():
    return pull_rod((PE.x, ROD_Z), (CROSS[0], ROD_Z), Y_CLUTCH_ROD)


def clutch_rod_rear():
    return pull_rod((CROSS[0], CLUTCH_ROD), (CLUTCH_END[0], CLUTCH_ROD), CLUTCH_ROD_Y)


def clutch_cross_stand():
    s = None
    for y in (330, 560):
        q = side([(CROSS[0] - 34, hu.BELLY_TOP + GAP), (CROSS[0] + 34, hu.BELLY_TOP + GAP), (CROSS[0] + 34, hu.BELLY_TOP + 8), (CROSS[0] + 15, hu.BELLY_TOP + 30), (CROSS[0] + 13, CROSS[1]),
                  (CROSS[0] - 13, CROSS[1]), (CROSS[0] - 15, hu.BELLY_TOP + 30), (CROSS[0] - 34, hu.BELLY_TOP + 8)], y - 9, y + 9) + rod((CROSS[0], y - 14, CROSS[1]), (CROSS[0], y + 14, CROSS[1]), 19)
        s = q if s is None else s + q
    return solid(s - rod((CROSS[0], 200, CROSS[1]), (CROSS[0], 700, CROSS[1]), 10 + GAP))


def clutch_cross_shaft():
    """Shaft that takes the movement of the clutch pedal over to the gearbox."""
    x, z = CROSS
    s = rod((x, CLUTCH_ROD_Y - 4, z), (x, Y_CLUTCH_ROD - 1, z), 10)
    s += side([(x - 13, z + 6), (x + 13, z + 6), (x + 9, ROD_Z - 9), (x - 9, ROD_Z - 9)], Y_CLUTCH_ROD - 14, Y_CLUTCH_ROD - 6) + rod((x, Y_CLUTCH_ROD - 14, ROD_Z), (x, Y_CLUTCH_ROD + 6, ROD_Z), 5)
    s += side([(x - 13, z + 6), (x + 13, z + 6), (x + 9, CLUTCH_ROD - 9), (x - 9, CLUTCH_ROD - 9)], CLUTCH_ROD_Y + 6, CLUTCH_ROD_Y + 14) + rod((x, CLUTCH_ROD_Y - 6, CLUTCH_ROD), (x, CLUTCH_ROD_Y + 14, CLUTCH_ROD), 5)
    return solid(s)


def clutch_arm():
    """Lever on the shaft of the clutch at the left of the gearbox."""
    x, z = CLUTCH_END
    y = CLUTCH_ROD_Y
    s = rod((x, BOX_BULGE + 0.8, z), (x, y + 14, z), 17)
    s += side([(x - 14, z), (x + 14, z), (x + 9, CLUTCH_ROD - 9), (x - 9, CLUTCH_ROD - 9)], y + 6, y + 14) + rod((x, y - 6, CLUTCH_ROD), (x, y + 14, CLUTCH_ROD), 5)
    return solid(s)


# ---- brakes and the levers beside the seat ---------------------------------------------------------

CAM = np.array([BRAKE[0] + 48, BRAKE[1] + 12])                # pin of the rod to the brake; the shaft pulls it down
DRUM_PIN = np.array([218.0, 838.0])                           # end of the lever of the brake (drivetrain.brake_stator)
HAND = np.array([BK.hand_x, BK.hand_z], float)
HAND_PIN, HAND_CAM = HAND + (0, -16), BRAKE + (0, 62)
HAND_LINK_Y = 803.0


def brake_shaft():
    """Shaft across the hull under the gearbox with the arms of the pedal and of the hand brake."""
    x, z = BRAKE
    s = rod((x, -784, z), (x, 815, z), 14)
    y = Y_BRAKE_ROD
    s += rod((x, y - 18, z), (x, y - 2, z), 24)
    s += side([(x - 16, z), (x + 16, z), (x + 9, ROD_Z + 9), (x - 9, ROD_Z + 9)], y - 14, y - 6) + rod((x, y - 14, ROD_Z), (x, y + 6, ROD_Z), 5)
    y = HAND_LINK_Y
    s += rod((x, y + 6, z), (x, y + 14, z), 24) + side([(x - 14, z), (x + 14, z), (x + 9, HAND_CAM[1] + 8), (x - 9, HAND_CAM[1] + 8)], y + 6, y + 12)
    return solid(s + rod((x, y - 6, HAND_CAM[1]), (x, y + 12, HAND_CAM[1]), 5))


def brake_cam(k: int):
    """Cam at one brake. The pedal and the hand brake turn it with the shaft, the lever beside the seat alone."""
    def make():
        x, z = BRAKE
        y = k * BK.drum_y
        a, b = (y - 16, y - 8.5) if k > 0 else (y + 8.5, y + 16)
        s = rod((x, a - 4, z), (x, b + 4 * (k < 0), z), 24) + it.capsule((x, z), tuple(CAM), 12, a, b) + rod((CAM[0], min(a, y - 6), CAM[1]), (CAM[0], max(b, y + 6), CAM[1]), 5)
        return solid(s - rod((x, y - 60, z), (x, y + 60, z), 14 + GAP))
    return make


def brake_unit():
    """Bearing casting on the floor beside the seat, and the bearing at the right wall."""
    x, z = BRAKE
    f = hu.BELLY_TOP + GAP
    s = block((x - 62, x + 62), (560, 712), (f, f + 12))
    for y0, y1 in ((566, 610), (676, 706)):
        s += rod((x, y0, z), (x, y1, z), 27) + side([(x - 40, f), (x + 40, f), (x + 24, z), (x - 24, z)], y0 + 6, y1 - 6)
    for px in (x - 48, x + 48):
        for y in (576, 696):
            s += rod((px, y, f + 11), (px, y, f + 21), 9)
    q = rod((x, -784, z), (x, -hu.LOWER_IN + GAP, z), 26) + block((x - 27, x + 45), (-hu.LOWER_IN + GAP, -hu.LOWER_IN + 9), (z - 45, z + 45))
    q -= rod((x, -790, z), (x, -hu.LOWER_IN + 12, z), 14 + GAP)
    return together([s - rod((x, 500, z), (x, 720, z), 14 + GAP), q])


def brake_rod(k: int):
    return lambda: pull_rod(CAM, DRUM_PIN, k * BK.drum_y)


def brake_lever(k: int):
    """Lever of the brake: from the rod to the drum."""
    def make():
        y = k * BK.drum_y
        c = np.array([520.0, 972.0])                          # axis of the brake
        d = (c - DRUM_PIN) / np.linalg.norm(c - DRUM_PIN)
        e = c - (272 + 1.0) * d
        s = it.capsule(tuple(DRUM_PIN), tuple(DRUM_PIN + 22 * d), 13, y - 14, y - 7) + rod((DRUM_PIN[0], y - 14, DRUM_PIN[1]), (DRUM_PIN[0], y + 7, DRUM_PIN[1]), 5)
        n = np.array([-d[1], d[0]])
        return solid(s + side([tuple(DRUM_PIN + 13 * n), tuple(e + 13 * n), tuple(e - 13 * n), tuple(DRUM_PIN - 13 * n)], y - 14, y - 7) - rod((c[0], y - 200, c[1]), (c[0], y + 200, c[1]), 272 + 0.5))
    return make


def steer_lever(y: float):
    """Lever of one brake: tube in a socket on the shaft, with a rubber grip."""
    def make():
        x, z = BRAKE
        s = rod((x, y - 15, z), (x, y + 15, z), 27)
        tube = [(x + 4, y, z + 20), (x + 30, y, z + 110), (x + 78, y, z + 215), (x + 150, y, z + 340), (x + 190, y, z + 455)]
        s += rope(tube, 26) + rod(tube[0], (x + 22, y, z + 82), 18)
        return solid(s - rod((x, y - 40, z), (x, y + 40, z), 14 + GAP))
    return make


def steer_grip(y: float):
    def make():
        x, z = BRAKE
        a, b = np.array([x + 150.0, y, z + 340]), np.array([x + 190.0, y, z + 455])
        d = (b - a) / np.linalg.norm(b - a)
        s = rod(b + 0.5 * d, b + 100 * d, 13)
        for t in (2, 26, 50, 74, 97):
            s += rod(b + (t - 1.5) * d, b + (t + 1.5) * d, 16)
        return solid(s)
    return make


def hand_brake():
    """Curved flat lever with the grip and the trigger of the pawl."""
    x, z = HAND
    y = BK.hand_y
    pts = [np.array(p, float) for p in ((x, z), (x - 18, z + 150), (x - 10, z + 310), (x + 28, z + 430))]
    s = rod((x, y - 6, z), (x, y + 6, z), 26)
    for p, q in zip(pts, pts[1:]):
        s += it.capsule(tuple(p), tuple(q), 13, y - 5, y + 5)
    s += it.capsule(tuple(HAND), tuple(HAND_PIN), 13, y - 5, y + 5) + rod((HAND_PIN[0], HAND_LINK_Y - 6, HAND_PIN[1]), (HAND_PIN[0], y, HAND_PIN[1]), 5)
    a, b = pts[-1], pts[-1] + (42, 118)
    s += rod((a[0], y, a[1]), (b[0], y, b[1]), 14)
    s += bent([(a[0] - 26, y, a[1] - 20), (a[0] - 22, y, a[1] + 40), (b[0] - 30, y, b[1] - 6)], 8) + rod((a[0] - 26, y, a[1] - 20), (a[0], y, a[1] - 12), 5)
    s += rod((a[0] - 26, y, a[1] - 20), (x - 14 - 20, y, z + 140), 3.5)
    s += block((x - 44, x - 16), (y - 6, y + 6), (z + 112, z + 142))                    # pawl
    return solid(s - rod((x, y - 30, z), (x, y + 30, z), 12 + GAP))


def hand_quadrant():
    """Toothed quadrant beside the lever, on a foot on the wall."""
    x, z = HAND
    y0, y1 = BK.hand_y + 8, BK.hand_y + 16
    pts = [(x + 100 * sin(radians(a)), z + 100 * cos(radians(a))) for a in np.arange(-62, 26, 4)]
    s = side([(x + 24, z - 30), *pts[::-1], (x - 40, z - 30)], y0, y1)
    for a in np.arange(-60, 24, 5):
        s -= rod((x + 102 * sin(radians(a)), y0 - 1, z + 102 * cos(radians(a))), (x + 102 * sin(radians(a)), y1 + 1, z + 102 * cos(radians(a))), 3)
    s += rod((x, BK.hand_y - 12, z), (x, hu.LOWER_IN - GAP, z), 12) + block((x - 40, x + 40), (hu.LOWER_IN - 10, hu.LOWER_IN - GAP), (z - 40, z + 40))
    return solid(s)


def hand_link():
    return pull_rod(HAND_PIN, HAND_CAM, HAND_LINK_Y, 9.0)


# ---- gears -------------------------------------------------------------------------------------

DRUM = np.array([GE.drum_x, GE.drum_z], float)
DIRECTION = np.array([GE.direction_x, GE.direction_z], float)
HAND_GAS = np.array([112.0, 930.0])


def gear_angle(gear: float) -> float:
    """Degrees above straight to the rear."""
    return GE.first + GE.step * (gear - 1)


def gear_drum():
    """Drum with a notch for every gear on its plate at the gearbox."""
    x, z = DRUM
    y, r = GE.drum_y, GE.drum_radius
    s = rod((x, y, z), (x, y + 38, z), r) - rod((x, y + 10, z), (x, y + 39, z), r - 5) + rod((x, y, z), (x, y + 40, z), 12)
    for g in range(1, 9):
        a = radians(gear_angle(g))
        p = np.array([x - r * cos(a), z + r * sin(a)])
        s -= rod((p[0], y + 26, p[1]), (p[0], y + 39, p[1]), 4.6)      # not down to the inner wall: it would only touch it
    s += side([(x - 120, BOX_TOP - 40), (x - 60, z + 34), (x + 40, z + 34), (x + 70, BOX_TOP - 60), (x + 70, BOX_TOP - 90), (x - 120, BOX_TOP - 90)], BOX_SIDE + GAP, BOX_SIDE + 7)
    s += rod((x, BOX_SIDE + 6, z), (x, y + 1, z), 24)
    for dx in (-100, 52):
        s += rod((x + dx, BOX_SIDE + 6, BOX_TOP - 72), (x + dx, BOX_SIDE + 14, BOX_TOP - 72), 9)
    return solid(s)


def gear_marks():
    """Numbers of the gears on the drum."""
    x, z = DRUM
    out = []
    for g in range(1, 9):
        a = radians(gear_angle(g))
        n = np.array([-cos(a), 0, sin(a)])
        # letters stand upright for the driver: their right is to -Y, their top towards higher gears
        up = np.array([sin(a), 0, cos(a)])
        m = frame(np.array([x, GE.drum_y + 13, z]) + (GE.drum_radius + 0.05) * n, n, np.cross(up, n))
        out.append(put(text(str(g), 12, 1.0), m))
    return apart(out)


def gear_lever():
    """Selector lever, standing at the first gear."""
    x, z = DRUM
    y = GE.drum_y
    a = radians(gear_angle(1))
    d = np.array([-cos(a), 0, sin(a)])
    c = np.array([x, y + 46, z], float)
    s = rod((x, y + 40.5, z), (x, y + 54, z), 16) + rod(c, c + (GE.lever - 14) * d, 6.5) + Pos(*(c + GE.lever * d)) * Sphere(17)
    return solid(s + rod(c + 70 * d, c + 70 * d - (0, 12, 0), 5))


def direction_lever():
    x, z = DIRECTION
    top = np.array([-67.0, 200.0, 965.0])
    s = rod((x, BOX_SIDE + 1, z), (x, 200, z), 20) + rope([(x - 6, 193, z + 10), (x - 40, 196, z + 60), (x - 100, 200, z + 128), tuple(top)], 14)
    return solid(s + Pos(*top) * Sphere(19))


def hand_gas_lever():
    """Hand throttle: small lever with a knob on the gearbox."""
    x, z = HAND_GAS
    top = np.array([x - 8.0, 190.0, z + 172])
    return solid(rod((x, BOX_SIDE + 1, z), (x, 184, z), 16) + rod((x, 176, z), top, 5) + Pos(*top) * Sphere(14))


# ---- instrument panel (x to the driver's right, y up along the face, z towards the driver) -------------------

_t = radians(PA.tilt)
M_PANEL = frame((PA.front_x, PA.bottom_y, PA.bottom_z), (0, sin(_t), cos(_t)), (-1, 0, 0))
PX = PA.width / 978.0                                        # mm per pixel of D 656/23 Bild 31


def _px(u: float, v: float) -> tuple[float, float]:
    return (u - 190.0) * PX, (628.0 - v) * PX


DIALS = {  # centre, outside diameter
    "rev": (_px(431, 477), PA.rev_dial), "speed": (_px(625, 393), PA.speed_dial),
    "temp": (_px(778, 387), PA.temp_dial), "oil": (_px(633, 560), PA.oil_dial)}


def _oil_angle(v: float) -> float:
    return float(np.interp(v, [0, 1, 2, 3, 4, 6, 12], [-145, -110, -53, 3, 48, 100, 150]))


def dial_angle(name: str, v: float) -> float:
    """Needle, degrees clockwise from the top. Marks read off Bild 31."""
    return {"rev": lambda: 30 + (v - 500) * 0.1057, "speed": lambda: 31 + 3.4 * v,
            "temp": lambda: -62 + (v - 40) * 1.55, "oil": lambda: _oil_angle(v)}[name]()


REST = {"rev": 300.0, "speed": 0.0, "temp": 40.0, "oil": 0.0}         # where the needles stand still
RANGE = {"rev": (300, 3500), "speed": (0, 90), "temp": (40, 120), "oil": (0, 12)}


def panel():
    """Sheet with the bent top, the bezels of the four dials, and the struts to the gearbox."""
    w, h, t = PA.width, PA.height, 3.0
    s = block((0, w), (0, h), (-t, 0)) + block((0, w), (h - t, h), (-34, 0)) + block((0, w), (0, t), (-22, 0)) + block((w - t, w), (0, h), (-22, 0))
    s += plan([(0, h - t), (0, h), (-40, h - 6), (-40, h - 6 - t)], -34, 0)
    s = put(s, M_PANEL)
    for c, d in DIALS.values():
        q = rod((*c, -34), (*c, 9), d / 2) - rod((*c, 1.5), (*c, 10), d / 2 - 5)
        s += put(q, M_PANEL)
    n = np.array([0, sin(_t), cos(_t)])
    for x in (PA.front_x - 60, PA.front_x - 520):              # struts on the top of the gearbox case
        foot = block((x - 22, x + 22), (92, 138), (BOX_TOP + GAP, BOX_TOP + 6))
        p = np.array([x, PA.bottom_y, PA.bottom_z]) - 10 * n + np.array([0, -8, 8])
        s += foot + rod((x, 116, BOX_TOP + 4), p, 9)
    return solid(s)


def panel_gear():
    """Switches, lamps, socket, ignition switch and the two fuse blocks."""
    s = []
    for u, v in ((250, 388), (250, 488)):
        x, y = _px(u, v)
        s.append(rod((x, y, GAP), (x, y, 9), 18) + rod((x, y, 8), (x, y, 17), 12) + rod((x, y, 14), (x + 2, y - 32, 26), 4))
    for u, v in ((535, 306), (700, 300)):
        x, y = _px(u, v)
        q = rod((x - 36, y + 4, 20), (x + 36, y - 1, 20), 12.5) + rod((x - 38, y + 4.1, 20), (x - 30, y + 3.6, 20), 14) + rod((x + 30, y - 0.6, 20), (x + 38, y - 1.1, 20), 14)
        s.append(q + block((x - 12, x + 12), (y - 5, y + 5), (GAP, 12)))
    x, y = _px(846, 300)
    s.append(rod((x, y, GAP), (x, y, 5), 24) + rod((x, y, 4), (x, y, 30), 20) + rod((x, y, 18), (x + 26, y - 6, 18), 8))
    x, y = _px(746, 515)
    s.append(block((x - 17, x + 17), (y - 40, y + 16), (GAP, 7)) + rod((x, y, 6), (x, y, 14), 18) + rod((x, y, 12), (x, y, 26), 8) + block((x - 2, x + 2), (y - 62, y), (14, 18)))
    for u in (958, 1080):
        x, y = _px(u, 510)
        q = fillet(block((x - 25, x + 25), (y - 51, y + 51), (GAP, 14)).edges().filter_by(Axis.Z), 5)
        for k in range(6):
            yy = y + 41 - 16.4 * k
            q += rod((x - 13, yy, 17), (x + 13, yy, 17), 3.5) + block((x - 21, x - 12), (yy - 4.5, yy + 4.5), (13, 21)) + block((x + 12, x + 21), (yy - 4.5, yy + 4.5), (13, 21))
        s.append(q)
    return put(together(s), M_PANEL)


DARK = ("temp",)                                              # a black face with light figures; the others are light


def _faces(names):
    return [rod((*DIALS[n][0], 1.8), (*DIALS[n][0], 3.0), DIALS[n][1] / 2 - 5.3) for n in names]


def _radial(c, r0, r1, deg, w, z0, z1):
    return Pos(c[0], c[1], 0) * Rot(0, 0, -deg) * block((-w / 2, w / 2), (r0, r1), (z0, z1))


def _figures(names):
    """Numbers and graduation."""
    out, z = [], 3.01
    grid = {"rev": (range(300, 3501, 100), (500, 1000, 1500, 2000, 2500, 3000, 3500), 8.5), "speed": (range(0, 91, 2), range(0, 91, 10), 6.5),
            "temp": (range(40, 121, 10), (40, 60, 80, 100, 120), 4.6), "oil": ((0, 1, 2, 3, 4, 5, 6, 8, 10, 12), (0, 1, 2, 3, 4, 6, 12), 6.0)}
    word = {"oil": ("OEL", 9.0, 3.4), "temp": ("°C", -16.0, 6.5), "speed": ("Km", 12.0, 4.0), "rev": ("U/min", 20.0, 6.0)}
    for name in names:
        small, big, size = grid[name]
        c, d = DIALS[name]
        r = d / 2 - 6.5
        for v in small:
            long_ = v in big
            out.append(_radial(c, r - (5 if long_ else 3), r, dial_angle(name, v), 1.2 if long_ else 0.7, z, z + 0.4))
        for v in big:
            a, q = radians(dial_angle(name, v)), r - 6 - size * 0.85
            out.append(Pos(c[0] + q * sin(a), c[1] + q * cos(a), z) * text(str(v), size))
        t, dy, size = word[name]
        out.append(Pos(c[0], c[1] + dy, z) * text(t, size))
    return out


def panel_light():
    """The light faces of the dials, the figures on the dark one, and the plates with writing."""
    out = _faces(n for n in DIALS if n not in DARK) + _figures(DARK)
    for (u, v), w, h in (((965, 347), 76, 52), ((1095, 330), 74, 38), ((1096, 384), 74, 20), ((890, 505), 16, 92), ((1141, 508), 20, 88), ((250, 432), 38, 8), ((250, 528), 38, 8)):
        x, y = _px(u, v)
        out.append(block((x - w / 2, x + w / 2), (y - h / 2, y + h / 2), (GAP, 1.3)))
    return put(apart(out), M_PANEL)


def panel_dark():
    """The dark face, the figures on the light ones and the writing on the plates (the words of Bild 31 that matter to the driver)."""
    out = _faces(DARK) + _figures([n for n in DIALS if n not in DARK])
    lines = [((965, 325), "Nicht Anlassen", 7.0), ((965, 345), "solange Motor oder Anlasser", 3.6), ((965, 355), "sich bewegen", 3.6), ((965, 372), "Druckknopf loslassen", 5.0),
             ((1095, 312), "Pz Kpfw Tiger  Ausf. E", 5.0), ((1095, 330), "Turm Nr.", 4.0), ((1095, 344), "Fahrgest. Nr.  250122", 4.0), ((1096, 380), "Entstört nach Gruppe", 4.6)]
    for (u, v), t, size in lines:
        out.append(Pos(*_px(u, v), 1.31) * text(t, size, 0.3))
    return put(apart(out), M_PANEL)


def needle(name: str):
    def make():
        c, d = DIALS[name]
        r, a = d / 2 - 10, dial_angle(name, REST[name])
        s = Pos(*c, 4.6) * Rot(0, 0, -a) * plan([(-2.0, -r * 0.22), (2.0, -r * 0.22), (0.7, r), (-0.7, r)], -0.5, 0.5)
        return solid(put(s + rod((*c, 3.2), (*c, 6.2), d / 14), M_PANEL))
    return make


# ---- visor from the inside, compass, floor behind the seat -----------------------------------------------

M_VISOR = front_frame(hu.FF.visor_y, hu.FF.visor_z)          # x to the left, y up, z outwards; inner face of the plate at z = -100
INNER = -hu.PL.front


def visor_frame():
    """Frame for the glass on the inner face, with the closed housings of the slides at both sides."""
    f = INNER - GAP
    w, h = hu.FF.visor_port_width / 2, hu.FF.visor_port_height / 2
    s = block((-w - 40, w + 40), (-h - 34, h + 34), (f - 46, f))
    s = fillet(s.edges().filter_by(Axis.Z), 14) - block((-w - 0.5, w + 0.5), (-h - 0.5, h + 0.5), (f - 60, f + 1))
    s += block((-w - 40, w + 40), (h + 6, h + 26), (f - 54, f - 40))
    for x in (-w - 22, w + 22):
        for y in (-h - 18, h + 18):
            s += rod((x, y, f - 52), (x, y, f - 40), 9)
    for k in (-1, 1):
        x0, x1 = sorted((k * (w + 44), k * (w + 92)))
        s += fillet(block((x0, x1), (-104, 104), (f - 44, f)).edges().filter_by(Axis.Z), 16)
    for x in (-70, 70):                                       # wing screws that hold the glass
        s += rod((x, h + 26, f - 48), (x, h + 48, f - 48), 5) + block((x - 11, x + 11), (h + 40, h + 50), (f - 50, f - 46))
    return solid(put(s, M_VISOR))


def visor_glass():
    w, h = hu.FF.visor_port_width / 2 - 1, hu.FF.visor_port_height / 2 - 1
    f = INNER - 46
    return solid(put(block((-w, w), (-h, h), (f, f + DR.glass_thickness)), M_VISOR))


def _visor_wheel():
    return front_frame(DR.handwheel_y, DR.handwheel_z)


def visor_drive():
    """Box of the shaft that moves the shields."""
    m, f = _visor_wheel(), INNER - GAP
    s = block((-34, 34), (-34, 34), (f - 40, f)) + rod((0, 0, f - 40), (0, 0, f - 70), 14)
    s += block((30, 255 - hu.FF.visor_port_width / 2 - 92.5), (-14, 14), (f - 30, f))
    return solid(put(s, m))


def visor_wheel():
    m, f = _visor_wheel(), INNER - GAP - 84
    ring = Pos(0, 0, f) * Solid.make_torus(56, 9)
    s = ring + rod((0, 0, f - 12), (0, 0, f + 13), 17)
    for a in (90, 210, 330):
        s += Pos(0, 0, f) * Rot(0, 0, a) * block((10, 54), (-6, 6), (-4, 4))
    s += rod((44, 0, f), (56, 0, f - 40), 7)
    return solid(put(s, m))


def compass():
    """Directional gyro (Kurskreisel) in its bracket at the driver's left."""
    c = np.array([DR.compass_x, DR.compass_y, DR.compass_z])
    m = frame(c, (-1, 0, 0), (0, -1, 0))                      # x to the driver's right, y up, z to the driver
    s = fillet(block((-58, 58), (-46, 56), (-50, 50)).edges().filter_by(Axis.Z), 22) + rod((0, -46, 0), (0, -74, 0), 40) + rod((0, -72, 0), (0, -84, 0), 48)
    s = s + rod((0, -22, 48), (0, -22, 72), 15)
    s -= block((-42, 42), (6, 38), (47, 60))
    top, low = hu.FRONT_IN.x(c[2] - 90) - c[0], hu.FRONT_IN.x(c[2] - 150) - c[0]
    s += extrude(Face(Wire.make_polygon([Vector(-20, -84, -40), Vector(-20, -84, 30), Vector(-20, -92, 30), Vector(-20, -150, -low + 1), Vector(-20, -90, -top + 1)], close=True)), 40, dir=(1, 0, 0))
    return solid(put(s, m))


def compass_card():
    c = np.array([DR.compass_x, DR.compass_y, DR.compass_z])
    m = frame(c, (-1, 0, 0), (0, -1, 0))
    return solid(put(block((-41, 41), (7, 37), (47.3, 48.5)), m))


def driver_floor():
    """Floor plate behind the seat: slopes down at its front, with the lid of the tool bin and the oil can holder."""
    x0, d, w, z = DR.floor_rear_x, DR.floor_depth, DR.floor_width, DR.floor_z
    y1 = hu.LOWER_IN - 14.0
    y0 = y1 - w                                               # towards the gearbox
    # outline from B:Driver-floor-panel, from the rear edge
    q = lambda a, b: (x0 + a, y0 + b)  # noqa: E731
    outline = [q(0, 0), q(374, 0), q(396, 22), q(396, 40), q(502, 40), q(518, 60), q(518, 409), q(444, 409), q(444, w), q(0, w)]
    bend = x0 + 250
    top = side([(x0, z), (x0, z + 3), (bend, z + 3), (x0 + d, z + 3 - 26), (x0 + d, z - 26), (bend, z)], y0, y1)
    s = top & plan(outline, z - 60, z + 20)
    s -= plan([q(230, 83), q(406, 83), q(406, 132), q(230, 132)], z - 60, z + 20)        # slot for a lever
    s += block((x0, x0 + 3), (y0, y1), (z, z + 24))
    lid = side([(x0 + 90, z + 3), (x0 + 90, z + 6), (bend, z + 6), (x0 + 376, z + 6 - 12), (x0 + 376, z - 9), (bend, z + 3)], y0 + 206, y0 + 541)
    for y in (243, 275, 475, 508):
        lid -= rod((x0 + 232, y0 + y, z - 5), (x0 + 232, y0 + y, z + 12), 12)
    s += lid
    bin_ = block((x0 + 92, x0 + 374), (y0 + 208, y0 + 539), (z - 57, z - 1)) - block((x0 + 94, x0 + 372), (y0 + 210, y0 + 537), (z - 55, z + 5))
    s += bin_ - side([(bend, z + 1), (x0 + d, z - 26), (x0 + d, z + 60), (bend, z + 60)], y0, y1)
    s -= block((-567, -423), (318, 392), (z - 60, z + 40))        # room for the box of the cables
    ring = rod((x0 + 46, y0 + 447, z + 2), (x0 + 46, y0 + 447, z + 52), 34) - rod((x0 + 46, y0 + 447, z + 4), (x0 + 46, y0 + 447, z + 53), 32)
    s += ring
    for y in (y0 + 20, y1 - 20):                              # angles that stiffen the plate
        s += block((x0 + 4, bend - 4), (y - 3, y), (z - 22, z + 1))
    return solid(s)


def headset_box():
    x0, z = DR.floor_rear_x + 44, DR.floor_z + 3 + GAP
    y0 = hu.LOWER_IN - 14.0 - DR.floor_width
    s = fillet(block((x0, x0 + 171), (y0 + 1, y0 + 91), (z, z + 158)).edges().filter_by(Axis.Z), 5)
    s += block((x0 - 1.5, x0 + 172.5), (y0 - 0.5, y0 + 92.5), (z + 158, z + 171)) + block((x0 + 74, x0 + 98), (y0 + 91, y0 + 97), (z + 130, z + 166))
    return solid(s)


def _periscope_frame() -> np.ndarray:
    """X along the slot of the left hatch, towards its edge, Y the way the periscope looks, Z up; 0 on the lid."""
    a = radians(-hu.RO.periscope_angle)
    turn = np.eye(4)
    turn[:2, :2] = [[cos(a), -sin(a)], [sin(a), cos(a)]]
    return trans(hu.RO.hatch_x, hu.RO.hatch_y, hu.ROOF_LOW + hu.RO.hatch_thickness) @ turn @ trans(hu.RO.periscope_offset, 0, 0)


def _periscope_windows():
    """(y of the face, sign of the way out, height of the middle): above towards the outside, below towards the driver."""
    half, h = PS.prism[1] / 2, PS.window[1]
    return (half, 1, PS.above - 5 - h / 2), (-half, -1, -PS.below + 5 + h / 2)


def periscope():
    """Periscope in the left hatch: case with a slanted mirror at either end, and its holder under the lid."""
    w, d = PS.prism[0] / 2, PS.prism[1] / 2
    up, low, lid = PS.above, -PS.below, -hu.PL.roof - GAP
    c = 2 * d - 8
    s = extrude(Plane.YZ * _polygon([(d, up), (d - 8, up), (-d, up - c), (-d, low), (-d + 8, low), (d, low + c)]), w, both=True)
    for y, k, z in _periscope_windows():
        s -= block((-PS.window[0] / 2, PS.window[0] / 2), (y - 4 * k, y + k), (z - PS.window[1] / 2, z + PS.window[1] / 2))
    t, deep, flange = PS.holder
    hold = block((-84, 84), (-flange / 2, flange / 2), (lid - 10, lid)) + block((-82, 82), (-t / 2, t / 2), (lid - deep + 13, lid - 9)) + fillet(block((-83, 83), (-t / 2 - 1, t / 2 + 1), (lid - deep - 1, lid - deep + 10)).edges().filter_by(Axis.Z), 4)
    for x in (-66, 66):
        for y in (-flange / 2 + 11, flange / 2 - 11):
            hold += rod((x, y, lid - 17), (x, y, lid - 9), 8)
    for k in (-1, 1):                                          # the two screws that clamp the case
        hold += rod((k * 81, 0, lid - 24), (k * 92, 0, lid - 24), 11)
    hold += rod((-30, -t / 2 - 10, lid - 32), (30, -t / 2 - 10, lid - 32), 5) + block((-30, -24), (-t / 2 - 10, -t / 2 + 1), (lid - 36, lid - 28)) + block((24, 30), (-t / 2 - 10, -t / 2 + 1), (lid - 36, lid - 28))
    return solid(put(s + hold, _periscope_frame()))


def periscope_glass():
    """The two windows of the periscope."""
    a, b = (v / 2 - 0.2 for v in PS.window)
    return apart([put(block((-a, a), (y - 3.5 * k, y - 1.5 * k), (z - b, z + b)), _periscope_frame()) for y, k, z in _periscope_windows()])


def periscope_sight() -> dict:
    """For the picture through it (crew.yaml, build_crew.py): middle of the upper window and the way it looks, deg to the
    left; tangents of the half field at an eye `relief` mm behind the lower window. The way through the glass
    (index 1.52, the height between the windows and once the thickness) looks shorter by the index."""
    m = _periscope_frame()
    (y, _, z), (_, _, low) = _periscope_windows()
    return {"at": [float(v) for v in (m @ [0, y, z, 1])[:3]], "yaw": 90.0 - hu.RO.periscope_angle, "way": (z - low + PS.prism[1]) / 1.52, "window": [v / 2 for v in PS.window]}


def _polygon(points):
    return Face(Wire.make_polygon([Vector(a, b, 0) for a, b in points], close=True))


def visor_welds():
    """The two holes for the driver's telescope KFF 2 above the visor, filled with weld."""
    r = KF.weld / 2
    bead = [(0, 0.05), (r, 0.05), (r - 1, 2.0), (r - 4, 3.4), (r - 7, 2.2), (r - 9, 1.6), (r - 11, 3.0), (r - 14, 4.0), (r - 17, 2.4), (r - 19, 1.8), (r - 21, 3.2), (0, 3.9)]
    flush = [(0, 0.05), (r, 0.05), (r, 0.35), (0, 0.35)]        # ground off where the upper shield slides over them
    top = hu.FF.visor_slit / 2 + hu.FF.visor_upper + shield_shift(VISOR[1])
    low = block((-300, 300), (-300, top + 1), (0.35, 50))
    return apart([put(Pos(k * KF.spacing / 2, KF.above, 0) * (spin(bead) + spin(flush)) - low, M_VISOR) for k in (-1, 1)])


def kff_plate():
    """Plate under the roof to which the telescope KFF 2 was to be screwed."""
    (x0, x1), (y0, y1), z = KF.plate_x, KF.plate_y, hu.ROOF_LOW - GAP
    s = block((x0, x1), (y0, y1), (z - KF.plate_thickness, z))
    for x in (x0 + 24, x1 - 24):
        for y in np.linspace(y0 + 40, y1 - 40, 3):
            s -= rod((x, float(y), z - KF.plate_thickness - 1), (x, float(y), z - 1), 5)
    return solid(s)


# ---- lever of the starting device of the carburettors, on the side wall behind the driver's seat ----------------------

CHOKE = np.array([CH.x, CH.z], float)
CHOKE_Y = hu.LOWER_IN - CH.bracket[1] - 26.0                   # middle of the lever
CHOKE_PIN = np.array([CH.x - 30.0, CH.z + 62.0])               # of the cable on the lever
CHOKE_END = np.array([CH.x - 120.0, CH.z + 84.0])              # where its tube begins
CHOKE_BULKHEAD = float(hu.FW.x_front)


def choke_lever():
    """Hand lever with its knob; the cable is hung in the ear behind it."""
    x, z = CHOKE
    y, r = CHOKE_Y, CH.knob / 2
    top = np.array([x + 32.0, y - 14.0, z + sqrt(CH.lever ** 2 - 32.0 ** 2)])
    s = rod((x, y - 9, z), (x, y + 22, z), 17) + side([(x - 17, z), (x + 17, z), (x + 17, z + 74), (x - 1, z + 74)], y - 4, y + 4)
    s += rope([(x + 8, y, z + 58), (x + 12, y, z + 100), (x + 24, y - 8, z + 160), tuple(top)], 15) + Pos(*top) * Sphere(r)
    s += side([(x - 4, z + 48), (x - 30, z + 53), (x - 39, z + 62), (x - 30, z + 71), (x - 2, z + 74)], y - 4, y + 4)
    p = CHOKE_PIN
    return solid(s - rod((x, y - 12, z), (x, y + 25, z), 9 + GAP) - rod((p[0], y - 9, p[1]), (p[0], y + 12, p[1]), 3.5 + GAP))


def choke_bracket():
    """Bent plate on the wall with the pin of the lever and the two notches it catches in."""
    h, d, w = CH.bracket
    x, z, wall = *CHOKE, hu.LOWER_IN - GAP
    y = wall - d
    s = block((x - w / 2, x + w / 2), (y, y + 6), (z - h / 2, z + h / 2))
    for k in (-1, 1):
        s += block((x - w / 2, x + w / 2), (y, wall), sorted((z + k * h / 2, z + k * (h / 2 - 6))))
    s += rod((x, CHOKE_Y - 13, z), (x, y + 1, z), 9) + rod((x, CHOKE_Y - 18, z), (x, CHOKE_Y - 11, z), 14) + rod((x, y - 1.5, z), (x, y + 1, z), 24)
    for dx, dz in ((-18, 44), (18, 44), (0, -44)):
        s += rod((x + dx, y - 6, z + dz), (x + dx, y + 1, z + dz), 7)
    return solid(s)


def choke_rod():
    """End of the cable, between the lever and its tube; it slides and swings with the lever."""
    a, b = CHOKE_PIN, CHOKE_END
    n = (b - a) / np.linalg.norm(b - a)
    p = lambda s, v: (float(a[0] + s * n[0]), v, float(a[1] + s * n[1]))  # noqa: E731
    y = CHOKE_Y
    return solid(rod((a[0], y - 8, a[1]), (a[0], y + 11, a[1]), 3.5) + rod(p(0, y + 8), p(float(np.linalg.norm(b - a)) + 52, y + 8), 1.7) + rod((a[0], y + 5, a[1]), (a[0], y + 11, a[1]), 7))


def choke_cable():
    """Tube of the cable: along the wall above the racks to the bulkhead, and there to the middle, where it goes through to the engine."""
    (x, z), y, wall = CHOKE_END, CHOKE_Y + 8, hu.LOWER_IN
    n = (CHOKE_END - CHOKE_PIN) / np.linalg.norm(CHOKE_END - CHOKE_PIN)
    r, bulk = CH.cable / 2, CHOKE_BULKHEAD
    p = lambda s: (float(x + s * n[0]), y, float(z + s * n[1]))  # noqa: E731
    line = [p(80), p(95), p(115), (x - 170, wall - 36, 1084), (x - 230, wall - 26, 1112), (x - 300, wall - 14, 1150), (x - 380, wall - 8, 1180), (-1040, wall - 8, 1190), (-1400, wall - 8, 1190), (-2150, wall - 8, 1190), (bulk + 170, wall - 8, 1192), (bulk + 80, wall - 40, 1215),
            (bulk + 56, wall - 140, 1262), (bulk + 54, wall - 290, 1318), (bulk + 38, wall - 356, 1334), (bulk + 12, wall - 370, 1336)]
    s = rope(line, CH.cable) + (rod(p(0), p(81), 6) + rod(p(0), p(22), 8) - rod(p(-5), p(77), 3.8))
    s += rod((bulk + GAP, wall - 370, 1336), (bulk + 20, wall - 370, 1336), 11)
    for cx in (-1080, -1450, -1900, -2400):                     # clips on the wall
        s += block((cx - 8, cx + 8), (wall - 14, wall - GAP), (1188, 1211)) - rod((cx - 9, wall - 7, 1206), (cx + 9, wall - 7, 1206), 2.5)
    return solid(s)


# ---- radio set (x forward along the rack, y up, z towards the operator) ------------------------------------------

RACK_W = 2 * RA.width + 16
RACK_X0 = RA.front_x - RACK_W                                 # rear end of the rack
FACE_Y = RA.back_y - RA.depth                                 # front of the cases


def _slot(col: int, high: bool) -> np.ndarray:
    """Lower left corner of the front of a set; col 0 is on the operator's left, to the rear."""
    return frame((RACK_X0 + 4 + col * (RA.width + 8), FACE_Y, (RA.shelf_high if high else RA.shelf_low) + GAP), (0, -1, 0), (1, 0, 0))


def radio_rack():
    """Rack of angles and sheet on the gearbox: two shelves, end plates, feet, straps."""
    x0, x1, y0, y1 = RACK_X0, RA.front_x, FACE_Y + 4, RA.back_y + 3
    zl, zh, h = RA.shelf_low, RA.shelf_high, RA.height
    s = block((x0, x1), (y0, y1), (zl - 3, zl)) + block((x0, x1), (y0, y1), (zh - 3, zh))
    for a in (x0 - 3, x1):
        s += block((a, a + 3), (y0, y1), (zl - 3, zh + h - 40)) - block((a - 1, a + 4), (y0 + 24, y1 - 24), (zl + 24, zh - 26)) - block((a - 1, a + 4), (y0 + 24, y1 - 24), (zh + 22, zh + h - 62))
    s += block((x0, x1), (y1 - 3, y1), (zh - 26, zh)) + block((x0, x1), (y1 - 3, y1), (zl - 3, zl + 20))
    for x in (x0 + 60, x1 - 84):
        for y in (-128, -8):
            s += block((x, x + 24), (y - 10, y + 10), (BOX_TOP + GAP, zl - 2)) - block((x + 3, x + 25), (y - 7, y + 11), (BOX_TOP + 5, zl - 4))
    return solid(s)


def radio_case():
    """Case of a transmitter or receiver, with the two strips on top that earth it."""
    w, h, d = RA.width, RA.height, RA.depth
    s = fillet(block((0, w), (0, h - 1), (-d, -9)).edges().filter_by(Axis.Z), 7) - block((3, w - 3), (3, h - 4), (-13, 0))
    for x in (40, w - 70):
        s += block((x, x + 30), (h - 1.5, h), (-d + 14, -20))
    return solid(s)


def _front(w, h):
    return fillet(block((3.4, w - 3.4), (3.4, h - 4.4), (-12.6, -6)).edges().filter_by(Axis.Z), 5)


def _knob(x, y, r, pointer=True):
    s = rod((x, y, -7), (x, y, 7), r)
    for a in range(0, 360, 45):
        s -= rod((x + r * cos(radians(a)), y + r * sin(radians(a)), -2), (x + r * cos(radians(a)), y + r * sin(radians(a)), 8), r * 0.14)
    return s + rod((x, y, -6.2), (x, y, -3), r * 1.35)


def _sockets(x, y, dx=0.0, dy=15.0):
    return [rod((x + k * dx, y + k * dy, -7), (x + k * dx, y + k * dy, -1), 5) - rod((x + k * dx, y + k * dy, -5), (x + k * dx, y + k * dy, 0), 2.2) for k in (0, 1)]


def _handle(x0, x1, y):
    return bent([(x0, y, -7), (x0, y, 12), (x1, y, 12), (x1, y, -7)], 8)


def _screws(w, h):
    return [rod((x, y, -7), (x, y, -4), 4) for x in (14, w - 14) for y in (14, h - 16)]


def receiver_front():
    """Ukw.E.e: dial window, tuning knob, switches, sockets."""
    w, h = RA.width, RA.height
    s = _front(w, h) + _knob(38, 84, 18) + _knob(262, 84, 14) + _handle(120, 196, 92) + _knob(214, 40, 10)
    s += rod((266, 34, -7), (266, 34, 2), 19) - rod((266, 34, -2), (266, 34, 3), 15)
    s += rod((214, 148, -7), (214, 148, -2), 11) + rod((214, 148, -4), (218, 160, 10), 3.5)
    s -= block((98, 176), (134, 168), (-7.5, -5))
    for q in _sockets(258, 128) + _sockets(276, 128) + _sockets(24, 28) + _sockets(44, 28) + _screws(w, h):
        s += q
    return solid(s)


def transmitter_front():
    """10 W.S.c: dial window, meter, tuning and antenna knobs, sockets."""
    w, h = RA.width, RA.height
    s = _front(w, h) + _knob(262, 132, 20) + _knob(262, 84, 14) + _handle(112, 188, 90) + _knob(202, 44, 13)
    s += rod((266, 34, -7), (266, 34, 2), 19) - rod((266, 34, -2), (266, 34, 3), 15)
    s += rod((206, 152, -7), (206, 152, -1), 22) - rod((206, 152, -4), (206, 152, 0), 18) + block((90, 172), (118, 126), (-7, -3))
    s -= block((94, 168), (136, 170), (-7.5, -5))
    for q in _sockets(26, 140) + _sockets(26, 100) + _sockets(26, 26) + _sockets(46, 26) + _screws(w, h):
        s += q
    return solid(s)


def radio_dials():
    """Lit dials and labels of the receiver and the transmitter in the upper row."""
    m0, m1 = _slot(0, True), _slot(1, True)
    a = [block((99, 175), (135, 167), (-7.3, -6.7)), block((60, 100), (112, 118), (-6, -5.5)), block((236, 292), (174, 180), (-6, -5.5)), block((14, 58), (56, 61), (-6, -5.5))]
    b = [block((95, 167), (137, 169), (-7.3, -6.7)), rod((206, 152, -3.9), (206, 152, -3.3), 17.7), block((236, 292), (174, 180), (-6, -5.5)), block((14, 58), (56, 61), (-6, -5.5))]
    return together([put(q, m0) for q in a] + [put(q, m1) for q in b])


def radio_cover():
    """Clip-on cover of the second receiver, stowed closed in the lower row."""
    w, h = RA.width, RA.height
    s = fillet(block((0, w), (0, h - 1), (-8.5, 9)).edges().filter_by(Axis.Z), 7)
    for y in (h * 0.28, h * 0.72):
        s += block((26, w - 26), (y - 5, y + 5), (8, 12))
    for x in (-1.5, w - 8.5):
        s += block((x, x + 10), (h / 2 - 18, h / 2 + 18), (-8, 13))
    return solid(s)


def morse_drawer():
    """Drawer with the Morse key, and the two sockets that hold the plugs of the power cables."""
    m = _slot(1, False)
    s = block((24, 170), (120, 186), (-150, 0)) - block((27, 167), (123, 187), (-147, -3)) + rod((97, 150, 0), (97, 150, 14), 8)
    s += block((62, 132), (123, 130), (-110, -40)) + block((90, 104), (130, 140), (-104, -46)) + rod((97, 138, -52), (97, 154, -52), 10)
    s += block((20, 24), (118, 203.4), (-150, 0)) + block((170, 174), (118, 203.4), (-150, 0))
    for x in (212, 268):
        s += block((x - 24, x + 24), (150, 203.4), (-34, -30)) + rod((x, 170, -31), (x, 170, -8), 17) + rod((x, 170, -9), (x, 170, 6), 20)
    return solid(put(s, m))


ICOM = (RACK_X0 - 112.0, FACE_Y + 14.0, RA.shelf_high - 40.0)


def intercom_box():
    """Kasten Pz. Nr. 20 at the rear end of the rack: switches and the sockets of two headsets."""
    m = frame(ICOM, (0, -1, 0), (1, 0, 0))
    s = fillet(block((0, 104), (0, 190), (-74, 0)).edges().filter_by(Axis.Z), 6) + block((103, 109 - GAP), (30, 160), (-70, -40))
    s += Pos(52, 118, 6) * _knob(0, 0, 13)
    for y in (166, 34):
        s += rod((34, y, 0), (34, y, 6), 9) + rod((34, y, 4), (52, y + 6, 18), 3.5)
    for y in (66, 88):
        for x in (32, 48):
            s += rod((x, y, 0), (x, y, 5), 5)
        s += block((60, 88), (y - 5, y + 5), (0, 3))
    return solid(put(s, m))


def antenna_box():
    """Adapter between the transmitter and the rod antenna, above the rack."""
    x, z = RA.front_x - 66, RA.shelf_high + RA.height + 14
    s = fillet(block((x, x + 62), (FACE_Y + 30, FACE_Y + 92), (z, z + 50)).edges().filter_by(Axis.Z), 5) + rod((x + 31, FACE_Y + 61, z + 49), (x + 31, FACE_Y + 61, z + 62), 9)
    s += rod((x + 14, FACE_Y + 30, z + 25), (x + 14, FACE_Y + 18, z + 25), 9)
    return solid(s + block((x, x + 3), (FACE_Y + 34, FACE_Y + 88), (RA.shelf_high + RA.height + GAP * 2, z + 1)) + block((x, x + 62), (FACE_Y + 34, FACE_Y + 88), (RA.shelf_high + RA.height + GAP * 2, z - 11)))


# ---- transformers under the operator, the operator's seat --------------------------------------------------

Y_IN, Y_OUT = -325.0, -874.0
BOX_Z1 = RA.box_z + RA.box_height


def transformer_box():
    """Sheet box in the floor with two bays."""
    x0, x1, z0, z1 = RA.box_x0, RA.box_x1, RA.box_z, BOX_Z1
    s = block((x0, x1), (Y_OUT, Y_IN), (z0, z1)) - block((x0 + 3, RA.box_split - 1.5), (Y_OUT + 3, Y_IN - 3), (z0 + 3, z1 + 1)) \
        - block((RA.box_split + 1.5, x1 - 3), (Y_OUT + 3, Y_IN - 3), (z0 + 3, z1 + 1))
    s += block((x0, x1), (Y_IN - 1, Y_IN + 12), (z1 - 22, z1 - 18))
    return solid(s)


def _transformer(l: float, w: float, h: float):
    """Converter in its louvred case: X = length, plug at the front."""
    s = fillet((Pos(0, 0, h / 2 + 6) * Box(l, w, h - 12)).edges().filter_by(Axis.X), 14) + Pos(0, 0, 3.5) * Box(l - 30, w - 20, 7)
    for x in np.linspace(-l / 2 + 34, l / 2 - 34, 5):
        s -= Pos(float(x), 0, h) * Box(9, w * 0.62, 6)
    s += rod((l / 2 - 1, 0, h * 0.45), (l / 2 + 20, 0, h * 0.45), 20) + rod((l / 2 + 19, 0, h * 0.45), (l / 2 + 26, 0, h * 0.45), 16)
    return solid(s)


def converter_large():
    """U 10a for the transmitter (as U 10/E of TM-E 11-227: 260 x 165 x 114 mm)."""
    return _transformer(234, 165, 104)


def converter_small():
    """E.U.a for the receivers."""
    return _transformer(190, 120, 92)


def operator_floor():
    """Lids of the box: checker plate behind, and the panel in front that carries the cushion; post of the back rest."""
    x0, x1, z = RA.box_x0 - 6, RA.box_x1 + 6, BOX_Z1 + GAP
    a = block((x0, RA.box_split - 1), (Y_OUT - 6, Y_IN + 6), (z, z + 5)) - rod(((x0 + RA.box_split) / 2, -560, z - 1), ((x0 + RA.box_split) / 2, -560, z + 6), 14)
    b = block((RA.box_split + 1, x1), (Y_OUT - 6, Y_IN + 6), (z, z + 5))
    for q, u0, u1 in ((a, x0, RA.box_split), (b, RA.box_split, x1)):
        for x in (u0 + 14, u1 - 14):
            for y in (Y_OUT + 10, Y_IN - 10):
                q += rod((x, y, z + 4), (x, y, z + 8), 6)
    x = RA.box_split - 60.0
    y = RA.seat_y
    c = block((x - 40, x + 40), (y - 60, y + 60), (z + 4.9, z + 11)) + rope([(x, y, z + 8), (x - 4, y, z + 150), (x + 2, y, z + 260), (x + 10, y, z + 330)], 30)
    for dx in (-28, 28):
        for dy in (-46, 46):
            c += rod((x + dx, y + dy, z + 10), (x + dx, y + dy, z + 18), 8)
    c += block((x + 6, x + 26), (y - 120, y + 120), (z + 300, z + 330)) + rod((x + 14, y, z + 315), (x + 22, y, z + 315), 24)
    return together([a + c, b])


def operator_cushion():
    s = Pos(RA.seat_x, RA.seat_y, BOX_Z1 + 5 + 2 * GAP) * it.pillow(390, 370, 72, 40, 16)
    return solid(s)


def operator_back():
    """Curved back rest on its post."""
    x, z = RA.box_split - 60.0 + 26 + GAP, BOX_Z1 + 5 + 190
    r, half = 420.0, 190.0
    a = degrees(asin(half / r))
    back = [(x + r * (1 - cos(radians(d))), RA.seat_y + r * sin(radians(d))) for d in np.linspace(-a, a, 13)]
    front = [(px + 44, RA.seat_y + (py - RA.seat_y) * 0.94) for px, py in back[::-1]]
    s = plan(back + front, z, z + 230)
    return solid(fillet(s.edges().group_by(Axis.Z)[-1] + s.edges().group_by(Axis.Z)[0], 10))


def radio_cables():
    """Cables: transmitter and receiver to each other, to the intercom, the adapter and down to the converters."""
    a, b = _slot(0, True), _slot(1, True)
    w = lambda m, x, y, z=6.0: tuple((m @ [x, y, z, 1])[:3])  # noqa: E731
    out = []

    def cable(points, d):
        out.append(rope(points, d))
    f = FACE_Y
    c = RA.front_x - 330.0
    # power cables from the two multi-pin sockets down in front of the lower row and to the box in the floor
    for m, off in ((a, 0.0), (b, 26.0)):
        p = w(m, 266, 34, 3.2)
        x = p[0]
        cable([p, (x, f - 26, p[2] - 10), (x - 8, f - 30, p[2] - 90), (x - 30, f - 34, RA.shelf_low + 40), (c + off, -240, 1186), (c + off, -294, 1140), (c + off, -301, 1050), (c + off, -302, BOX_Z1 + 30)], 13)
    p, q = w(a, 276, 143, 0), w(b, 26, 155, 0)
    cable([p, (p[0] + 12, f - 24, p[2] - 14), (q[0] - 12, f - 24, q[2] - 16), q], 6)
    p, q = w(a, 24, 43, 0), (ICOM[0] + 48, ICOM[1] - 5.3, ICOM[2] + 66)
    cable([p, (p[0] - 16, f - 24, p[2] - 18), (RACK_X0 - 24, f - 26, q[2] - 6), (q[0] + 16, f - 16, q[2] - 8), q], 6)
    x, z = RA.front_x - 66 + 14, RA.shelf_high + RA.height + 14 + 25
    p = w(b, 262, 132, 14)
    cable([(x, FACE_Y + 17.5, z), (x + 2, f - 12, z - 6), (x + 30, f - 22, z - 50), (x + 34, f - 16, z - 96), w(b, 292, 100, -2.5)], 7)
    # lead of the antenna along the roof to the rear
    x, y, z = RA.front_x - 66 + 31, FACE_Y + 61, RA.shelf_high + RA.height + 14 + 62.3
    cable([(x, y, z), (x, y - 6, z + 32), (x - 60, y - 20, z + 58), (x - 240, y - 24, z + 62), (x - 560, y - 40, z + 62)], 8)
    # headsets of the driver and the operator
    for y0, ye in ((88, -300.0),):
        p = (ICOM[0] + 40, ICOM[1] - 5.3, ICOM[2] + y0)
        cable([p, (p[0] - 6, p[1] - 26, p[2] - 30), (p[0] + 4, p[1] - 34, p[2] - 180), (p[0] + 30, p[1] - 40, p[2] - 210), (p[0] + 50, p[1] - 30, p[2] - 160)], 6)
    return together(out)


# ---- machine gun in the front plate; origin = centre of the ball, X along the barrel ------------------------------------

M_PLATE = front_frame(hu.FF.mg_y, hu.FF.mg_z)
BALL = (M_PLATE @ [0, 0, MG.ball_depth, 1])[:3]
SCOPE = np.array([MG.sight_x, MG.sight_side, 0.0])             # box in line with the objective
_a = radians(MG.sight_angle)
EYE = SCOPE + MG.sight_offset * np.array([0, cos(_a), -sin(_a)])


def eye_and_objective(yaw: float = 0.0, pitch: float = 0.0) -> dict:
    """Where the telescope KZF 2 begins and ends in the vehicle frame, for the picture through it."""
    m = mg_pose(yaw, pitch)
    p = lambda v: [round(float(c), 1) for c in (m @ [*v, 1.0])[:3]]  # noqa: E731
    return {"eyepiece": p(EYE - (MG.sight_rear, 0, 0)), "objective": p(SCOPE + (MG.sight_front, 0, 0)), "muzzle": p((MUZZLE, 0, 0)),
            "receiver": p(((MG.receiver + MG_REAR) / 2, 0, 0)), "ball": p((0, 0, 0)), "direction": [round(float(c), 5) for c in m[:3, 0]]}


_shift = MG.receiver - it.MG.receiver_u0
MUZZLE = it.MG.muzzle_u + _shift
MG_REAR = it.MG.rear_u + _shift


def mg_pose(yaw: float, pitch: float) -> np.ndarray:
    """yaw to the left, pitch up, degrees: about the upright axis first, then across the gun."""
    y, p = radians(yaw), radians(-pitch)
    a, b = np.eye(4), np.eye(4)
    a[:2, :2] = [[cos(y), -sin(y)], [sin(y), cos(y)]]
    b[0, 0], b[0, 2], b[2, 0], b[2, 2] = cos(p), sin(p), -sin(p), cos(p)
    return trans(*BALL) @ a @ b


def hullmg_ball():
    """Ball with the bores of the barrel and the sight, and its neck with the flange for the gun."""
    r, js = MG.ball_radius, it.MG.jacket_radius
    s = Sphere(r) + rod((-60, 0, 0), (-150, 0, 0), 44) + rod((-148, 0, 0), (-160, 0, 0), 74)
    s -= rod((-200, 0, 0), (r + 10, 0, 0), js + 6)
    s -= rod((-200, MG.sight_side, 0), (r + 10, MG.sight_side, 0), 24)
    for a in range(30, 390, 60):
        p = np.array([0, 62 * cos(radians(a)), 62 * sin(radians(a))])
        if hypot(p[1] - MG.sight_side, p[2]) > 36:
            s += rod(p + (-159, 0, 0), p + (-167, 0, 0), 7)
    return solid(s)


def hullmg_gun():
    return solid(Pos(_shift, -it.V_MG, -it.W_MG) * it.mg34())


def hullmg_sight():
    """Telescope KZF 2: two tubes offset by two prism boxes, tilted by a sixteenth of a turn."""
    c = MG.sight_box / 2
    m = frame(SCOPE, (1, 0, 0), (0, cos(_a), -sin(_a)))       # x from the objective tube to the eyepiece tube, z forward
    o = MG.sight_offset
    s = block((-c, c), (-c, c), (-c, c)) + block((o - c, o + c), (-c, c), (-c, c)) + rod((c - 1, 0, 0), (o - c + 1, 0, 0), 14.5)
    s += rod((0, 0, c - 1), (0, 0, 100), 17.5) + rod((0, 0, 99), (0, 0, MG.sight_front), 19) + rod((0, 0, c - 1), (0, 0, c + 8), 22)
    s += rod((o, 0, -c + 1), (o, 0, -110), 19) + rod((o, 0, -109), (o, 0, -123), 26) + rod((o, 0, -122), (o, 0, -165), 22) + rod((o, 0, -164), (o, 0, -212), 17)
    s += rod((o, 0, -144), (o, 32, -144), 11) + rod((o, 0, -144), (o + 32, 0, -144), 11)
    return solid(put(s, m) - rod((SCOPE[0] + 140, SCOPE[1], 0), (SCOPE[0] + 160, SCOPE[1], 0), 14))


def hullmg_eyecup():
    e = EYE
    s = None
    for k in range(4):
        x = e[0] - 212.5 - k * 9
        q = Solid.make_cone(21, 27, 5, Plane((x, e[1], e[2]), z_dir=(-1, 0, 0))) + Solid.make_cone(27, 21, 5, Plane((x - 4.5, e[1], e[2]), z_dir=(-1, 0, 0)))
        s = q if s is None else s + q
    return solid(s - rod((e[0] - 200, e[1], e[2]), (e[0] - 260, e[1], e[2]), 14))


TUBE_Y, TUBE_Z = 47.0, -MG.handle_down
HEAD_Y = EYE[1] + 36
CUSHION = EYE[0] - 239.0                                       # for the forehead, just in front of the eyepiece


def hullmg_frame():
    """Clamp on the barrel jacket, the bar with trigger and knob below the gun, the arm of the sight, and the post
    and rod of the two pads for the head."""
    js = it.MG.jacket_radius
    s = rod((-168, 0, 0), (-196, 0, 0), 34) - rod((-160, 0, 0), (-200, 0, 0), js + 0.4)
    s += block((-194, -172), (6, TUBE_Y + 12), (-46, -26)) + block((-194, -172), (TUBE_Y - 12, TUBE_Y + 12), (TUBE_Z - 6, -26))
    s += rod((-172, TUBE_Y, TUBE_Z), (-545, TUBE_Y, TUBE_Z), 13) + rod((-172, TUBE_Y, TUBE_Z), (-245, TUBE_Y, TUBE_Z), 18) + rod((-400, TUBE_Y, TUBE_Z), (-546, TUBE_Y, TUBE_Z), 17)
    s += rod((-545, TUBE_Y, TUBE_Z), (-556, TUBE_Y, TUBE_Z), 26) + rod((-555, TUBE_Y, TUBE_Z), (-580, TUBE_Y, TUBE_Z), 8) + rod((-580, TUBE_Y, TUBE_Z), (-592, TUBE_Y, TUBE_Z), 15)
    s += rope([(-418, TUBE_Y, TUBE_Z - 12), (-430, TUBE_Y, TUBE_Z - 40), (-448, TUBE_Y, TUBE_Z - 70), (-446, TUBE_Y, TUBE_Z - 98)], 7)                     # trigger
    # sight: a strap under its lower box, on the clamp
    e = EYE
    s += rod((-184, TUBE_Y, -36), (-184, e[1] - 6, e[2] - 40), 7) + rod((-184, e[1] - 6, e[2] - 40), (-160, e[1] - 6, e[2] - 40), 7)
    # cap for the head: arm from the bar, post, rod
    x = MG.head_x
    s += block((x - 12, x + 12), (TUBE_Y, HEAD_Y), (TUBE_Z - 7, TUBE_Z + 7)) + rod((x, HEAD_Y, TUBE_Z), (x, HEAD_Y, 56), 9)
    # cushion for the forehead: arm from the clamp over the sight
    s += rod((-184, 0, 30), (-184, 60, 62), 8) + rod((-184, 60, 62), (-184, HEAD_Y, 62), 8) + rod((-184, HEAD_Y, 62), (CUSHION, HEAD_Y, 62), 8) + rod((CUSHION, HEAD_Y, 62), (CUSHION, HEAD_Y, 38), 8)
    s += Pos(-184, HEAD_Y, 62) * Sphere(8) + Pos(-184, 60, 62) * Sphere(8) + Pos(CUSHION, HEAD_Y, 62) * Sphere(8)
    return solid(s - rod((-160, 0, 0), (-200, 0, 0), js + 0.4))


def hullmg_pads():
    """Cap above the operator's head, whose movement points the gun, and the cushion for the forehead."""
    x = MG.head_x
    cap = [(0, 56.3), (70, 56.3), (83, 60), (80, 66), (50, 76), (0, 82)]
    a = Pos(x, HEAD_Y, 0) * spin(cap)
    b = fillet(block((CUSHION - 20, CUSHION + 2), (HEAD_Y - 62, HEAD_Y + 62), (0, 37.7)).edges(), 6)
    return together([a, b])


def _belt_path(back: bool) -> list[tuple[float, float]]:
    """(y, z) of the rounds of the belt, or of the empty loops on the other side, one pitch apart. The full belt comes up out
    of the left bag, over the roller and into the feed; the empty one leaves on the right and falls into the other bag."""
    if back:
        pts = [(-42, 5), (-54, 3), (-64, -8), (-67, -30), (-69, -70), (-68, -110)]
    else:
        y, z, r = BE.roller
        r += BE.round[1] / 2 + 1.6
        pts = [(43, 6), (54, 9)] + [(y + r * cos(radians(a)), z + r * sin(radians(a))) for a in (105, 75, 45, 20, 0)] + [(90, -40), (96, -80), (103, -125), (104, -140)]
    w = smooth_line([(0.0, a, b) for a, b in pts])
    n = int(w.length / BE.pitch)
    return [(float(p.Y), float(p.Z)) for p in (w @ (k * BE.pitch / w.length) for k in range(n + 1))]


def smooth_line(points):
    return Edge.make_spline([Vector(*p) for p in points])


def _in_bag() -> list[tuple[float, float]]:
    """The upper folds of the belt that are seen in the open bag."""
    y0, y1 = BE.bag_y
    return [(y, z) for z in (BE.bag_z[1] - 48, BE.bag_z[1] - 62) for y in np.arange(y0 + 11, y1 - 9, BE.pitch - 1.5)]


def hullmg_rounds():
    """Cartridges of the belt, from the bag to the feed."""
    length, base, bullet = BE.round
    r, x = base / 2, BE.base_x
    one = [(0, 0), (r, 0), (r, 1.2), (r - 0.7, 1.4), (r - 0.7, 3), (r, 3.6), (r - 0.5, 46), (bullet / 2 + 0.4, 50), (bullet / 2 + 0.4, 57), (bullet / 2, 57.1), (bullet / 2, 64), (bullet / 2 - 1.1, 72), (1.1, length - 0.6), (0, length)]
    shape = Rot(0, 90, 0) * spin(one)
    return apart([Pos(x, y, z) * shape for y, z in _belt_path(False) + _in_bag()])


def hullmg_belt():
    """Loops of the belt around the rounds and, on the right, without them; a strip holds each to the next."""
    r, x = BE.round[1] / 2 + 0.15, BE.base_x + 8
    ring = rod((0, 0, 0), (34, 0, 0), r + 0.9) - rod((-1, 0, 0), (35, 0, 0), r)
    out = []
    for path in (_belt_path(False), _belt_path(True)):
        for k, (y, z) in enumerate(path):
            q = Pos(x, y, z) * ring
            if k + 1 < len(path):
                d = np.array(path[k + 1]) - (y, z)
                n = np.linalg.norm(d)
                m = frame((x + 17, y, z), (1, 0, 0), (0, d[0] / n, d[1] / n))
                q += put(block((r + 0.3, n - r - 1.2), (-0.5, 0.5), (-9, 9)), m)
            out.append(q)
    return apart(out)


def hullmg_bag():
    """Bag under the gun for the spent cases, and beside it for the empty belt, open on top."""
    (y0, y1), z0, x0, x1 = BE.empty_y, BE.empty_z, -478, -354
    b = fillet(block((x0, x1), (y0, y1), (z0, -34.6)).edges().filter_by(Axis.Z), 10)
    b -= block((x0 + 3, x1 - 3), (y0 + 3, y1 - 3), (z0 + 3, 0)) + block((x0 - 1, x1 + 1), (y0 - 1, -38), (-62, 0))
    return solid(b)


def hullmg_feed_bag():
    """Canvas bag with the full belt, open, its lid hanging down at the left."""
    (y0, y1), (z0, z1), x0, x1 = BE.bag_y, BE.bag_z, BE.base_x - 15, BE.base_x + 95
    b = fillet(block((x0, x1), (y0, y1), (z0, z1)).edges().filter_by(Axis.Z), 10) - block((x0 + 3, x1 - 3), (y0 + 3, y1 - 3), (z1 - 75, z1 + 1))
    b += block((x0 + 6, x1 - 6), (y1 - 1, y1 + 3), (z1 - 92, z1 - 2)) + block((x0 - 1.5, x1 + 1.5), (y0 - 1.5, y0 + 1), (z1 - 120, z1 - 92))
    for x in (x0 + 24, x1 - 24):
        b += block((x - 9, x + 9), (y0 - 1.5, y0 + 1), (z0 + 20, z1 - 30))
    return solid(b)


def hullmg_bag_frame():
    """What carries the full bag on the bar below the gun: two arms, a wire around the mouth, and the roller for the belt."""
    (y0, y1), z1, x0, x1 = BE.bag_y, BE.bag_z[1], BE.base_x - 15, BE.base_x + 95
    ry, rz, rr = BE.roller
    s = bent([(x0 - 4, y0 - 4, z1 - 8), (x1 + 4, y0 - 4, z1 - 8), (x1 + 4, y1 + 6.5, z1 - 8), (x0 - 4, y1 + 6.5, z1 - 8), (x0 - 4, y0 - 4, z1 - 8)], 5)
    for x in (x0 - 4, x1 + 4):
        s += rod((x, TUBE_Y + 3, TUBE_Z), (x, y0 - 4, z1 - 8), 3.5) + block((x - 2.5, x + 2.5), (y0 - 8, y0), (z1 - 8, rz)) + rod((x - 2.5, ry, rz), (x + 2.5, ry, rz), 9)
    s += rod((x0 - 4, ry, rz), (x1 + 4, ry, rz), rr)
    return solid(s - rod((-172, TUBE_Y, TUBE_Z), (-400, TUBE_Y, TUBE_Z), 13 + GAP) - rod((-399.5, TUBE_Y, TUBE_Z), (-546, TUBE_Y, TUBE_Z), 17 + GAP))


def hullmg_ring():
    """Ring that holds the ball against the plate, on the inner face (Heft 60 Tafel 75, 3)."""
    f = INNER - GAP
    s = spin([(124, f - 12), (165, f - 12), (165, f), (124, f)])
    for a in range(0, 360, 45):
        p = 146 * cos(radians(a + 22.5)), 146 * sin(radians(a + 22.5))
        s += rod((*p, f - 11), (*p, f - 21), 10)
    return solid(put(s, M_PLATE))


# ---- belt bags in the sponson beside the operator ----------------------------------------------------------

BAG_H = it.BG.height


def splash_plates():
    """Plates on the walls of the right sponson with the rails on which the belt bags hang, and the box of tools."""
    z0, z1, t = BA.bottom_z - 14, BA.bottom_z + BAG_H - 8, 4.0
    wall = -hu.UPPER_IN + 9
    xf = BA.side_x - (BA.side_count - 1) * BA.pitch
    s = block((xf - 60, BA.side_x + 58), (wall, wall + t), (z0, z1)) + block((xf - 60, BA.side_x + 58), (wall + t - 1, wall + 10), (z1 - 34, z1 - 26))
    for x in np.linspace(xf, BA.side_x, 3):
        for z in (z0 + 40, z1 - 60):
            s += rod((x, -hu.UPPER_IN + GAP, z), (x, wall + 1, z), 14)
    y0, y1 = BA.end_y - 62, BA.end_y + (BA.end_count - 1) * BA.pitch + 62
    f = _front_wall(9)
    q = block((-t, 0), (y0, y1), (z0 - BA.bottom_z, z1 - BA.bottom_z)) + block((-10, -t + 1), (y0, y1), (z1 - 34 - BA.bottom_z, z1 - 26 - BA.bottom_z))
    for y in (y0 + 40, y1 - 40):
        q += rod((-1, y, 60), (9 - GAP, y, 60), 14) + rod((-1, y, 180), (9 - GAP, y, 180), 14)
    r = block((BA.rear_x, BA.rear_x + t), (y0, y1), (z0 - 130, z1)) + block((BA.rear_x + t - 1, BA.rear_x + 10), (y0, y1), (z1 - 34, z1 - 26))
    return together([s, put(q, f), r])


def _front_wall(gap: float) -> np.ndarray:
    """X towards the front plate, Y left, Z up along the plate; origin on the line of the lower edge of the bags."""
    a = radians(hu.O.front_angle)
    z = (-sin(a), 0, cos(a))
    x = (cos(a), 0, sin(a))
    p = np.array([hu.FRONT_IN.x(BA.bottom_z), 0, BA.bottom_z]) - gap * np.array(x)
    return frame(p, z, x)


def bags() -> list[np.ndarray]:
    """Frames of the belt bags (interior.belt_bag: X towards the wall)."""
    y = -hu.UPPER_IN + 9 + 10 + GAP
    turn = lambda deg: np.array([[cos(radians(deg)), -sin(radians(deg)), 0, 0], [sin(radians(deg)), cos(radians(deg)), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])  # noqa: E731
    out = [trans(BA.side_x - k * BA.pitch, y, BA.bottom_z) @ turn(-90) for k in range(int(BA.side_count))]
    out += [_front_wall(9 + 10 + GAP) @ trans(0, BA.end_y + k * BA.pitch, 0) for k in range(int(BA.end_count))]
    out += [trans(BA.rear_x + 10 + GAP, BA.end_y + k * BA.pitch, BA.bottom_z) @ turn(180) for k in range(int(BA.end_count))]
    return out


def mg_toolbox():
    """Small box of tools of the machine gun on the rear plate, below the bags."""
    x, y, z = BA.rear_x + 4 + GAP, BA.end_y + 10, BA.bottom_z - 130
    s = fillet(block((x, x + 62), (y, y + 190), (z, z + 92)).edges().filter_by(Axis.Y), 5) + block((x, x + 65), (y - 2, y + 192), (z + 92, z + 108))
    return solid(s + block((x + 62, x + 70), (y + 84, y + 106), (z + 74, z + 100)))


# ---- lists ---------------------------------------------------------------------------------------------

def _right(make):
    return lambda: solid(mirrored(make()))


def build_parts():
    """{part: (function, group, material)}"""
    p = {
        "steering_wheel": (steering_wheel, "steering", "black"), "steering_rim": (steering_rim, "steering", "rubber"), "steering_column": (steering_column, "steering", "ivory"),
        "pedal_stand": (pedal_stand, "pedals", "grey"), "pedal_clutch": (pedal_clutch, "pedals", "black"), "pedal_brake": (pedal_brake, "pedals", "black"), "pedal_gas": (pedal_gas, "pedals", "black"),
        "brake_pedal_rod": (brake_pedal_rod, "pedals", "steel"), "clutch_rod_front": (clutch_rod_front, "pedals", "steel"), "clutch_rod_rear": (clutch_rod_rear, "pedals", "steel"),
        "clutch_cross_stand": (clutch_cross_stand, "pedals", "grey"), "clutch_cross_shaft": (clutch_cross_shaft, "pedals", "grey"), "clutch_arm": (clutch_arm, "pedals", "grey"),
        "brake_cam_L": (brake_cam(1), "brakes", "steel_dark"), "brake_cam_R": (brake_cam(-1), "brakes", "steel_dark"),
        "brake_shaft": (brake_shaft, "brakes", "grey"), "brake_unit": (brake_unit, "brakes", "grey"),
        "brake_rod_L": (brake_rod(1), "brakes", "steel"), "brake_rod_R": (brake_rod(-1), "brakes", "steel"),
        "brake_lever_L": (brake_lever(1), "brakes", "steel_painted"), "brake_lever_R": (brake_lever(-1), "brakes", "steel_painted"),
        "steer_lever_L": (steer_lever(BK.lever_left_y), "brakes", "grey"), "steer_lever_R": (steer_lever(BK.lever_right_y), "brakes", "grey"),
        "steer_grip_L": (steer_grip(BK.lever_left_y), "brakes", "rubber"), "steer_grip_R": (steer_grip(BK.lever_right_y), "brakes", "rubber"),
        "hand_brake": (hand_brake, "brakes", "black"), "hand_quadrant": (hand_quadrant, "brakes", "grey"), "hand_link": (hand_link, "brakes", "steel"),
        "gear_drum": (gear_drum, "gears", "black"), "gear_marks": (gear_marks, "gears", "marks"), "gear_lever": (gear_lever, "gears", "black"),
        "direction_lever": (direction_lever, "gears", "black"), "hand_gas_lever": (hand_gas_lever, "gears", "black"),
        "panel": (panel, "panel", "black"), "panel_gear": (panel_gear, "panel", "black"), "panel_light": (panel_light, "panel", "marks"), "panel_dark": (panel_dark, "panel", "rubber"),
        "visor_frame": (visor_frame, "visor", "ivory"), "visor_glass": (visor_glass, "visor", "glass"), "visor_drive": (visor_drive, "visor", "ivory"), "visor_wheel": (visor_wheel, "visor", "black"),
        "compass": (compass, "visor", "black"), "compass_card": (compass_card, "visor", "marks"),
        "periscope_L": (periscope, "visor", "black"), "periscope_R": (_right(periscope), "visor", "black"),
        "periscope_glass_L": (periscope_glass, "visor", "glass"), "periscope_glass_R": (_right(periscope_glass), "visor", "glass"),
        "visor_welds": (visor_welds, "visor", "outside"), "kff_plate": (kff_plate, "visor", "ivory"),
        "choke_lever": (choke_lever, "starting lever", "black"), "choke_bracket": (choke_bracket, "starting lever", "ivory"),
        "choke_rod": (choke_rod, "starting lever", "steel"), "choke_cable": (choke_cable, "starting lever", "steel_dark"),
        "driver_floor": (driver_floor, "floor", "steel_painted"), "headset_box": (headset_box, "floor", "ivory"),
        "radio_rack": (radio_rack, "radio", "ivory"), "radio_case": (radio_case, "radio", "grey"), "receiver_front": (receiver_front, "radio", "black"),
        "transmitter_front": (transmitter_front, "radio", "black"), "radio_dials": (radio_dials, "radio", "marks"), "radio_cover": (radio_cover, "radio", "grey"),
        "morse_drawer": (morse_drawer, "radio", "ivory"), "intercom_box": (intercom_box, "radio", "black"), "antenna_box": (antenna_box, "radio", "black"),
        "transformer_box": (transformer_box, "radio", "steel_painted"), "converter_large": (converter_large, "radio", "grey"), "converter_small": (converter_small, "radio", "grey"),
        "radio_cables": (radio_cables, "radio", "rubber"),
        "operator_floor": (operator_floor, "seat", "grey"), "operator_cushion": (operator_cushion, "seat", "leather"), "operator_back": (operator_back, "seat", "leather"),
        "hullmg_ball": (hullmg_ball, "machine gun", "outside"), "hullmg_gun": (hullmg_gun, "machine gun", "gun"), "hullmg_sight": (hullmg_sight, "machine gun", "black"),
        "hullmg_eyecup": (hullmg_eyecup, "machine gun", "rubber"), "hullmg_frame": (hullmg_frame, "machine gun", "ivory"), "hullmg_pads": (hullmg_pads, "machine gun", "leather"),
        "hullmg_rounds": (hullmg_rounds, "machine gun", "case"), "hullmg_belt": (hullmg_belt, "machine gun", "steel_dark"), "hullmg_feed_bag": (hullmg_feed_bag, "machine gun", "canvas"),
        "hullmg_bag_frame": (hullmg_bag_frame, "machine gun", "ivory"),
        "hullmg_bag": (hullmg_bag, "machine gun", "canvas"), "hullmg_ring": (hullmg_ring, "machine gun", "ivory"),
        "splash_plates": (splash_plates, "machine gun", "ivory"), "mg_toolbox": (mg_toolbox, "machine gun", "grey"), "belt_bag": (it.belt_bag, "machine gun", "canvas"),
    }
    for n in DIALS:
        p[f"needle_{n}"] = (needle(n), "panel", "marks" if n in DARK else "rubber")
    return p


LIGHT = {"radio_case": 0.0, "panel_gear": 0.4, "converter_large": 0.35, "converter_small": 0.35, "compass": 0.4, "hullmg_sight": 0.4, "periscope_L": 0.4, "periscope_R": 0.4, "periscope_glass_L": 0.32, "periscope_glass_R": 0.32,
         "receiver_front": 0.4, "transmitter_front": 0.4, "radio_cover": 0.15, "intercom_box": 0.4, "antenna_box": 0.4, "panel": 0.5, "headset_box": 0.15, "mg_toolbox": 0.2, "belt_bag": 0.6}
"""Share of metal in parts whose hollow inside is not drawn."""


def density(part: str, material: str) -> float:
    if material == "glass":
        return 2500.0
    if part == "radio_case":                                  # the set weighs what its source says
        return RA.mass / (radio_case().volume * 1e-9)
    return it.density("", material) * LIGHT.get(part, 1.0)


DRUM_C = np.array([520.0, 972.0])                             # axis of the brakes
SHIELDS = ("hull_visor_upper", "hull_visor_lower")             # parts of the hull (hull.visor_shield) that the driver moves


def shield_shift(wheel: float) -> float:
    """How far (mm) each shield of the visor goes from its place in the CAD, away from the slit, for the handwheel
    (deg, + = clockwise = open). Cams between closed, 0 deg, and wide open, 180 deg."""
    half = DR.shield_lift / 2
    rest = degrees(acos(1 - hu.FF.visor_slit / 2 / half))
    return half * (1 - cos(radians(min(max(rest + wheel * DR.shield_cam / 360, 0.0), 180.0)))) - hu.FF.visor_slit / 2


VISOR = tuple((a - degrees(acos(1 - hu.FF.visor_slit / DR.shield_lift))) * 360 / DR.shield_cam for a in (0, 180))       # handwheel: closed, open
LIMITS = {"wheel": (-WH.turn, WH.turn), "pedal_brake": (0, 1), "pedal_clutch": (0, 1), "pedal_gas": (0, 1), "lever_L": (0, 1), "lever_R": (0, 1), "hand_brake": (0, 1),
          "gear_select": (0, 7), "direction": (-1, 1), "hand_gas": (0, 1), "choke": (0, 1), **{f"needle_{n}": tuple(map(float, r)) for n, r in RANGE.items()},
          "visor_wheel": VISOR, "hullmg_yaw": (-MG.yaw_right, MG.yaw_left), "hullmg_pitch": (-MG.pitch_down, MG.pitch_up)}
"""Channels, with what they may be: degrees, share of the travel, gear less one, or what the instrument shows."""
MG_PARTS = ("hullmg_ball", "hullmg_gun", "hullmg_sight", "hullmg_eyecup", "hullmg_frame", "hullmg_pads", "hullmg_bag", "hullmg_rounds", "hullmg_belt", "hullmg_feed_bag", "hullmg_bag_frame")


def linkage(pivot_a, pin_a, angle, pivot_b, pin_b):
    """Rod between the pins of two levers in the XZ plane, lever a turned by angle(x) degrees about +Y: gives the
    functions for the angle of lever b and for the shift in X and Z and the turn of the rod about its rest pin a."""
    pivot_a, pin_a, pivot_b, pin_b = (np.asarray(v, float) for v in (pivot_a, pin_a, pivot_b, pin_b))
    length, radius = np.linalg.norm(pin_b - pin_a), np.linalg.norm(pin_b - pivot_b)
    bearing = lambda v: degrees(np.arctan2(v[1], v[0]))  # noqa: E731

    def solve(x):
        a = about_y(pin_a, pivot_a, angle(x))
        d = pivot_b - a                                       # circles about a and the pivot; the crossing next to the rest pin
        c = np.linalg.norm(d)
        u = (length ** 2 - radius ** 2 + c ** 2) / (2 * c)
        h, e = np.sqrt(length ** 2 - u ** 2), d / c
        b = min((a + u * e + k * h * np.array([-e[1], e[0]]) for k in (-1, 1)), key=lambda q: np.linalg.norm(q - pin_b))
        less = lambda v, w: (bearing(v) - bearing(w) + 180) % 360 - 180  # noqa: E731
        return less(pin_b - pivot_b, b - pivot_b), a - pin_a, less(pin_b - pin_a, b - a)
    return (lambda x: solve(x)[0]), (lambda x: solve(x)[1][0]), (lambda x: solve(x)[1][1]), (lambda x: solve(x)[2])


def _choke(x: float) -> tuple[float, float, float]:
    """Shift in X and Z and turn of the end of the cable: its pin goes with the lever, and it points into its tube."""
    a = about_y(CHOKE_PIN, CHOKE, CH.throw * x)
    bearing = lambda v: degrees(np.arctan2(v[1], v[0]))  # noqa: E731
    return float(a[0] - CHOKE_PIN[0]), float(a[1] - CHOKE_PIN[1]), bearing(CHOKE_END - CHOKE_PIN) - bearing(CHOKE_END - a)


def moves() -> list[dict]:
    """Every joint: parts, kind, origin, axis, terms (the channels and their factors, added up) and the value of the
    joint for that sum: a factor, or a function over the span, held at its ends. Rotations are right-handed about
    the axis. A part named more than once has the joints one inside the other, the first one outermost."""
    y = (0, 1, 0)
    pt = lambda p, v=0.0: (float(p[0]), v, float(p[1]))  # noqa: E731
    out = []

    def add(parts, kind, origin, axis, terms, value, span=(0, 1)):
        terms = {terms: 1.0} if isinstance(terms, str) else dict.fromkeys(terms, 1.0) if not isinstance(terms, dict) else terms
        out.append({"parts": parts, "kind": kind, "origin": origin, "axis": tuple(float(v) for v in axis), "terms": terms, "value": value, "span": span})

    def rod_(parts, pin, terms, fx, fz, turn):
        add(parts, "slide", (0, 0, 0), (1, 0, 0), terms, fx)
        add(parts, "slide", (0, 0, 0), (0, 0, 1), terms, fz)
        add(parts, "rotate", pt(pin), y, terms, turn)

    # the wheel turns clockwise for the driver when he steers to the right: channel positive to the left
    add(["steering_wheel", "steering_rim"], "rotate", tuple(HUB), -COLUMN, "wheel", 1.0)
    # brakes: pedal, rod, shaft under the gearbox, cams, rods, levers at the drums
    press = lambda x: PE.travel * x  # noqa: E731
    pin, foot = np.array([PE.x, ROD_Z]), np.array([BRAKE[0], ROD_Z])
    shaft, *along = linkage(PEDAL, pin, press, BRAKE, foot)
    add(["pedal_brake"], "rotate", pt(PEDAL), y, "pedal_brake", press)
    rod_(["brake_pedal_rod"], pin, "pedal_brake", *along)
    add(["brake_shaft"], "rotate", pt(BRAKE), y, ("pedal_brake", "hand_brake"), shaft)
    drum, *along = linkage(BRAKE, CAM, shaft, DRUM_C, DRUM_PIN)
    for s in "LR":
        by = ("pedal_brake", "hand_brake", f"lever_{s}")
        add([f"brake_cam_{s}"], "rotate", pt(BRAKE), y, by, shaft)
        rod_([f"brake_rod_{s}"], CAM, by, *along)
        add([f"brake_lever_{s}"], "rotate", pt(DRUM_C), y, by, drum)
        add([f"steer_lever_{s}", f"steer_grip_{s}"], "rotate", pt(BRAKE), y, f"lever_{s}", -BK.lever_travel)
    # hand brake: worked back from the shaft, which it turns as far as the pedal does
    hand, *back = linkage(BRAKE, HAND_CAM, shaft, HAND, HAND_PIN)
    add(["hand_brake"], "rotate", pt(HAND), y, "hand_brake", hand)
    rod_(["hand_link"], HAND_CAM, "hand_brake", *back)
    # clutch: pedal, cross shaft, lever at the gearbox
    front, end = np.array([CROSS[0], ROD_Z]), np.array([CLUTCH_END[0], CLUTCH_ROD])
    cross_, *along = linkage(PEDAL, pin, press, CROSS, front)
    add(["pedal_clutch"], "rotate", pt(PEDAL), y, "pedal_clutch", press)
    rod_(["clutch_rod_front"], pin, "pedal_clutch", *along)
    add(["clutch_cross_shaft"], "rotate", pt(CROSS), y, "pedal_clutch", cross_)
    rear = np.array([CROSS[0], CLUTCH_ROD])
    arm, *along = linkage(CROSS, rear, cross_, CLUTCH_END, end)
    rod_(["clutch_rod_rear"], rear, "pedal_clutch", *along)
    add(["clutch_arm"], "rotate", pt(CLUTCH_END), y, "pedal_clutch", arm)
    add(["pedal_gas"], "rotate", pt(_gas_hinge()), y, "pedal_gas", PE.gas_travel)
    # upwards for a lever that points to the rear is turning up into forward
    add(["gear_lever"], "rotate", pt(DRUM), y, "gear_select", GE.step)
    add(["direction_lever"], "rotate", pt(DIRECTION), y, "direction", GE.direction_throw)
    add(["hand_gas_lever"], "rotate", pt(HAND_GAS), y, "hand_gas", 20.0)
    add(["choke_lever"], "rotate", pt(CHOKE), y, "choke", CH.throw)
    rod_(["choke_rod"], CHOKE_PIN, "choke", lambda x: _choke(x)[0], lambda x: _choke(x)[1], lambda x: _choke(x)[2])
    for n, (c, _) in DIALS.items():
        o = tuple(float(v) for v in (M_PANEL @ [*c, 0, 1])[:3])
        add([f"needle_{n}"], "rotate", o, -M_PANEL[:3, 2], f"needle_{n}", lambda v, n=n: dial_angle(n, v) - dial_angle(n, REST[n]), RANGE[n])
    m = _visor_wheel()
    f = (m @ [0, 0, INNER, 1])[:3]
    add(["visor_wheel"], "rotate", tuple(float(v) for v in f), m[:3, 2], "visor_wheel", 1.0)
    for n, k in zip(SHIELDS, (1, -1)):
        add([n], "slide", (0, 0, 0), k * M_VISOR[:3, 1], "visor_wheel", shield_shift, VISOR)
    # machine gun: yaw to the left, then pitch up, as mg_pose
    add(list(MG_PARTS), "rotate", tuple(map(float, BALL)), (0, 0, 1), "hullmg_yaw", 1.0)
    add(list(MG_PARTS), "rotate", tuple(map(float, BALL)), y, "hullmg_pitch", -1.0)
    return out


REST_OF = {f"needle_{n}": v for n, v in REST.items()}


def pose(q: dict) -> dict[str, np.ndarray]:
    """Movement from rest of the parts that move, for these channels (missing ones at rest)."""
    out = {}
    for j in moves():
        x = sum(c * q.get(k, REST_OF.get(k, 0.0)) for k, c in j["terms"].items())
        v = j["value"](min(max(x, j["span"][0]), j["span"][1])) if callable(j["value"]) else j["value"] * x
        a = np.array(j["axis"])
        a = a / np.linalg.norm(a)
        m = np.eye(4)
        if j["kind"] == "slide":
            m[:3, 3] = v * a
        else:
            k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            m[:3, :3] = np.eye(3) + sin(radians(v)) * k + (1 - cos(radians(v))) * k @ k
            m[:3, 3] = np.array(j["origin"]) - m[:3, :3] @ np.array(j["origin"])
        for n in j["parts"]:
            out[n] = out.get(n, I4) @ m
    return out


def assembly(q: dict | None = None) -> list[tuple[str, str, np.ndarray, str]]:
    """(instance, part, matrix, moves or stands)."""
    moving = pose(q or {})
    several = {"radio_case", "converter_small", "converter_large", "belt_bag", "receiver_front", "transmitter_front", "radio_cover"}
    frames = dict.fromkeys(MG_PARTS, mg_pose(0.0, 0.0))        # the others are drawn in place
    out = [(n, n, moving.get(n, I4) @ frames.get(n, I4), "moves" if n in moving else "stands") for n in build_parts() if n not in several]
    r0, t1, r2 = _slot(0, True), _slot(1, True), _slot(0, False)
    out += [("receiver_1", "radio_case", r0, "stands"), ("transmitter", "radio_case", t1, "stands"), ("receiver_2", "radio_case", r2, "stands"),
            ("receiver_front", "receiver_front", r0, "stands"), ("transmitter_front", "transmitter_front", t1, "stands"), ("radio_cover", "radio_cover", r2, "stands")]
    z = RA.box_z + 3 + GAP
    side_ = np.array([[0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])             # plug towards the side wall
    out += [("converter_transmitter", "converter_large", trans(-485, -520, z) , "stands"),
            ("converter_receiver_1", "converter_small", trans(-215, -740, z) @ side_, "stands"), ("converter_receiver_2", "converter_small", trans(-55, -740, z) @ side_, "stands")]
    return out + [(f"hull_bag_{k + 1:02d}", "belt_bag", m, "stands") for k, m in enumerate(bags())]
