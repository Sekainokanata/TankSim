"""Shapes of the auxiliaries of the Maybach HL 230 P 45 (Tiger 131).

Fan drive with magnetos, water pump and pipes, oil pumps, cooler, filter and
tank, fuel pumps, generator, starters, air filters, exhaust shrouds and
mounts. Dimensions and sources: params/engine_aux.yaml; shaft positions:
aux_layout.py.

Frame: engine frame (see engine.py). Castings, tanks and pipes are built in
place. Parts that turn or are used more than once have their own frame with
the axis along X and are placed by assembly().
"""
from __future__ import annotations

from math import atan2, cos, degrees, pi, radians, sin, sqrt, tan

import numpy as np
from build123d import (
    Axis, Circle, Cone, FilletPolyline, Part, Plane, Polyline, Pos, RegularPolygon, Rot, Sphere, Torus, extrude, sweep,
)

from . import aux_layout as al
from . import engine as en
from . import engine_body as eb
from .engine_body import GE, MIN, X_CASE, X_CRANK_GEAR, X_REAR, X_WALL, box, gear_blank, offset_poly, prism, rod, solid, xrod

A = al.A
FD, MG, IG, WP, PI_, OP, OC, OF, OT = (A[k] for k in (
    "fan_drive", "magneto", "ignition", "water_pump", "water_pipes", "oil_pump", "oil_cooler", "oil_filter", "oil_tank"))
FP, GN, ST, AF, EX, MT = (A[k] for k in ("fuel_pump", "generator", "starter", "air_filter", "exhaust_shroud", "mounts"))

M = al.M
W = GE.width
FAN_Z = float(al.FAN[1])
PUMP_Z = float(al.PUMP[1])
OY, OZ = (float(v) for v in al.OIL)
AXLE_R = al.radius(8)                       # axles of the small idlers
GAP = 0.25                                  # running clearance


# ---------------------------------------------------------------- helpers --

def fuse(first, *rest):
    return first.fuse(*rest) if rest else first


def round_box(x0, x1, y0, y1, z0, z1, r, axis=Axis.X, keep=lambda e: True):
    b = box(x0, x1, y0, y1, z0, z1)
    return b.fillet(r, [e for e in b.edges().filter_by(axis) if keep(e.center())])


def hexagon(p, d, width, height):
    """Bolt head or nut standing on point p along d."""
    return extrude(Plane(origin=tuple(p), z_dir=tuple(d)) * RegularPolygon(width / 2, 6, major_radius=False), height)


def bolts(x, y, z, radius, n, size=13, height=7, start=0.0, d=1):
    """Ring of bolt heads on a face normal to X."""
    return [hexagon((x, y + radius * cos(a), z + radius * sin(a)), (d, 0, 0), size, height)
            for a in (start + 2 * pi * k / n for k in range(n))]


def bar(points, r, bend=0.0):
    """Round bar along a polyline; corners rounded with radius bend."""
    pts = [tuple(float(v) for v in p) for p in points]
    path = FilletPolyline(*pts, radius=bend) if bend and len(pts) > 2 else Polyline(*pts)
    face = Plane(origin=path @ 0, z_dir=path % 0) * Circle(r)
    return sweep(face, path)


def pipe(points, r, wall, bend=0.0):
    """Tube along a polyline, open at both ends."""
    p, q = (np.asarray(points[k], float) for k in (0, -1))
    ends = [rod(p, p - np.asarray(points[1], float), r - wall, 1), rod(q, q - np.asarray(points[-2], float), r - wall, 1)]
    return bar(points, r, bend).cut(bar(points, r - wall, bend), *ends)


def tangent_loop(p, rp, q, rq, x0, x1):
    """Prism over the convex hull of two circles in the (y, z) plane."""
    p, q = np.asarray(p, float), np.asarray(q, float)
    d = q - p
    L = float(np.linalg.norm(d))
    base, dev = atan2(d[1], d[0]), np.arccos((rp - rq) / L)
    pt = lambda c, r, a: c + r * np.array([cos(a), sin(a)])
    poly = [pt(p, rp, base + dev), pt(q, rq, base + dev), pt(q, rq, base - dev), pt(p, rp, base - dev)]
    return prism([tuple(v) for v in poly], x0, x1).fuse(xrod(x0, x1, *p, rp), xrod(x0, x1, *q, rq))


def ring(x0, x1, y, z, ro, ri):
    return xrod(x0, x1, y, z, ro) - xrod(x0 - 1, x1 + 1, y, z, ri)


def gear(teeth, bore, width=W, hub=0.0, module=M, holes=True):
    """Spur gear with a thinned web, axis = X, centred on x = 0."""
    g = gear_blank(int(teeth), module, width, bore)
    r0, r1 = max(hub, bore + 7), al.radius(teeth, module) - 1.25 * module - 6
    if r1 - r0 > 8:
        for a, b in ((-width, -width / 2 + 4), (width / 2 - 4, width)):
            g -= ring(a, b, 0, 0, r1, r0)
        if holes and r1 - r0 > 18:
            rm, rh = (r0 + r1) / 2, (r1 - r0) / 2 - 4
            n = int(min(8, 2 * pi * rm / (2.6 * rh)))
            g = g.cut(*[xrod(-width, width, rm * cos(2 * pi * k / n), rm * sin(2 * pi * k / n), rh) for k in range(n)])
    return solid(g)


# ------------------------------------------------------------- fan drive ---

SHAFT_X0 = FD.body_x0 + 6
MAG_X = 925.0                                      # plane of the magneto gears
FAN_GEAR_X = X_CRANK_GEAR
BEVEL_X = FD.drive_flange_x + FD.drive_flange_y * tan(radians(FD.drive_angle))      # where the three axes meet
SIDE_FACE = 122.0                                  # distance of the housing flanges from there


def side_direction(k: int) -> np.ndarray:
    """Unit vector along the side output shaft; k = 1 right (+Y), -1 left."""
    a = radians(FD.drive_angle)
    return np.array([-sin(a), k * cos(a), 0.0])


def bevel_angles() -> tuple[float, float]:
    """Pitch cone half angles of the centre and the side bevel gears."""
    s = radians(90 - FD.drive_angle)
    c = atan2(sin(s), cos(s) + 1 / FD.bevel_ratio)
    return c, s - c


def _between_heads(z0, z1):
    """Section of the room between the two cylinder heads."""
    half = [(419.5, 129), (440, 139), (470, 149), (500, 150), (520, 142), (640, FD.body_half_width)]
    pts = [(np.interp(z, [a for a, _ in half], [b for _, b in half]), z)
           for z in [z0, *[a for a, _ in half if z0 < a < z1], z1]]
    return [(-y, z) for y, z in pts] + pts[::-1]


def fan_housing() -> Part:
    """Casting between the heads: gear case over the large idler, body with
    the change gear, upper column for the magnetos, clutch cylinder."""
    w = 7.0
    x0, x1, xb = FD.body_x0, FD.band_x1, FD.band_x0
    top, cw, ct, hw = FD.body_top, FD.column_half_width, FD.column_top, FD.body_half_width
    r, xc = FD.clutch_radius, FD.clutch_x1 - 12
    lower = prism(_between_heads(419.5, 520), 848, 934)
    body = round_box(x0, x1, -hw, hw, 505, top, 24)
    column = round_box(xb, x1, -cw, cw, 600, ct, 34, keep=lambda c: c.Z > 700)
    cyl = [xrod(x1 - 5, xc, 0, FAN_Z, r), xrod(xc - 10, xc, 0, FAN_Z, FD.cover_radius)]
    apex = np.array([BEVEL_X, 0, FAN_Z])
    sides = []
    for k in (1, -1):
        d = side_direction(k)
        sides += [rod(apex, d, 47, SIDE_FACE), rod(apex + (SIDE_FACE - 10) * d, d, FD.side_flange_radius, 10)]
    hump = xrod(842, xb + 1, 0, FAN_Z, 93.2)                   # over the two large gears, below the air filter
    out = fuse(lower, body, column, hump, *cyl, *sides)

    cuts = [prism(offset_poly(_between_heads(412, 519), w), 843, 927),
            round_box(x0 + w, x1 - w, -hw + w, hw - w, 512, top - w, 18),
            box(843, 927, -138, 138, 500, 530),
            round_box(xb + w, x1 - w, -cw + w, cw - w, 560, ct - w, 28, keep=lambda c: c.Z > 700),
            xrod(x1 - w - 1, xc + 1, 0, FAN_Z, r - w),
            xrod(840, 927, *al.IDLER, al.radius(GE.idler_teeth + 2) + 4),
            xrod(845, 927, 0, FAN_Z, 90.6),
            xrod(x0 - 1, x0 + w + 1, 0, FAN_Z, 58),                        # governor opening
            box(xb - 1, xb + w + 1, -70, 70, 800, 834)]                    # window above the magnetos
    for k in (1, -1):
        cuts.append(rod(apex, side_direction(k), 40, SIDE_FACE + 1))
    for y, z in al.MAGNETOS:
        cuts.append(xrod(xb - 1, x1 + 1, y, z, MG.hole_radius))
    out = out.cut(*cuts)
    # bearing walls of the fan shaft, axle bosses
    room = box(840, 927, -hw + 2, hw - 2, 520, top - 2)
    wall = xrod(866, 874, 0, FAN_Z, 60) & room
    ribs = [wall, xrod(x1 - w, x1 + 6, 0, FAN_Z, r - 2), box(866, 874, -hw + 3, hw - 3, FAN_Z - 14, FAN_Z + 14),
            xrod(x1 - 22, x1 - 3, *al.MAG_IDLER, 15)]
    bores = [xrod(860, 880, 0, FAN_Z, 26), xrod(x1 - 20, x1 + 10, 0, FAN_Z, 26), xrod(x1 - 23, x1 - 4, *al.MAG_IDLER, AXLE_R)]
    return solid(out.fuse(*ribs).cut(*bores))


def fan_covers() -> Part:
    """Governor cover, end cover of the clutch, inspection covers."""
    x0, x1 = FD.body_x0, FD.clutch_x1
    p = [xrod(x0 - 8, x0, 0, FAN_Z, 74), xrod(x0 - 14, x0 - 8, 0, FAN_Z, 40), *bolts(x0 - 8, 0, FAN_Z, 66, 8, 11, 5, d=-1),
         xrod(x1 - 12, x1, 0, FAN_Z, FD.cover_radius), xrod(x1, x1 + 8, 0, FAN_Z, 34),
         *bolts(x1, 0, FAN_Z, FD.cover_radius - 8, 8, 13, 7, start=pi / 8)]
    for y, z in al.MAGNETOS:
        p.append(xrod(FD.band_x0 - 6, FD.band_x0, y, z, MG.hole_radius + 8))
    p.append(box(FD.band_x0 - 6, FD.band_x0, -84, 84, 794, 840))
    return solid(fuse(p[0], *p[1:]))


def fan_shaft() -> Part:
    """Shaft from the governor to the clutch, with the governor weights and
    the drum of the slip clutch. x = 0 at the engine origin."""
    r = FD.shaft_radius
    c, _ = bevel_angles()
    back = BEVEL_X - FD.bevel_radius / tan(c)
    p = xrod(SHAFT_X0, FD.clutch_x1 - 22, 0, 0, r)
    p += xrod(778, 792, 0, 0, 52)                                          # weight carrier
    for k in range(4):
        a = k * pi / 2
        p += xrod(792, 812, 38 * cos(a), 38 * sin(a), 13)
    p += xrod(818, 836, 0, 0, 62) - xrod(817, 837, 0, 0, 44)               # shift ring
    p += xrod(822, 830, 0, 0, 45)
    p += xrod(BEVEL_X + 32, FD.clutch_x1 - 26, 0, 0, 62) - xrod(BEVEL_X + 40, FD.clutch_x1 - 25, 0, 0, 54)
    for x in range(int(BEVEL_X) + 48, int(FD.clutch_x1) - 32, 12):         # plates
        p += xrod(x, x + 5, 0, 0, 55)
    p -= xrod(back - 32, BEVEL_X - 28, 0, 0, r - 6)
    return solid(p)


def centre_bevel() -> Part:
    """Bevel gear on the fan shaft, pitch cone with its apex at x = 0."""
    c, _ = bevel_angles()
    return _bevel(FD.bevel_radius, c, FD.shaft_radius, 22)


def side_bevel() -> Part:
    """Side output: bevel gear, shaft and coupling flange. Apex at x = 0, the
    shaft runs along +X."""
    _, s = bevel_angles()
    r = FD.bevel_radius / FD.bevel_ratio
    end = FD.drive_flange_y / cos(radians(FD.drive_angle))
    g = Rot(0, 180, 0) * _bevel(r, s, 8, 22)
    back = r / tan(s)
    g += xrod(back - 8, end - 6, 0, 0, 15) + xrod(end - 8, end, 0, 0, FD.drive_flange_radius)
    g += xrod(SIDE_FACE - 22, SIDE_FACE - 2, 0, 0, 39)                     # bearing
    g += fuse(*[xrod(SIDE_FACE, SIDE_FACE + 6, 0, 0, 40), xrod(SIDE_FACE, end - 8, 0, 0, 20)])
    g = g.cut(*[xrod(end - 10, end + 1, 29 * cos(k * pi / 3), 29 * sin(k * pi / 3), 4.5) for k in range(6)])
    return solid(g)


def _bevel(r, half, bore, face):
    """Bevel gear without cut teeth: frustum just inside the pitch cone. The
    gear lies at negative x, apex at x = 0."""
    h, f = r / tan(half), face * cos(half)
    r1 = r - f * tan(half)
    cone = Pos(-h + f / 2, 0, 0) * Rot(0, 90, 0) * Cone(r - 0.6, r1 - 0.6, f)
    return solid(cone + xrod(-h - 8, -h + 0.5, 0, 0, r * 0.72) - xrod(-h - 20, 10, 0, 0, bore))


def clutch_lever() -> Part:
    """Lever on the clutch end and the pull rod to the firewall."""
    x, y, z = FD.lever_pivot_x, FD.lever_pivot_y, FD.rod_z
    tip = np.array([FD.rod_x, FD.rod_y])
    d = tip - (x, y)
    L = float(np.linalg.norm(d))
    arm = Pos(x, y, z + 16) * Rot(0, 0, degrees(atan2(d[1], d[0]))) * box(0, L, -11, 11, 0, 8)
    p = fuse(arm, rod((x, y, z + 16), (0, 0, 1), 14, 8), rod((*tip, z + 16), (0, 0, 1), 11, 8),
             rod((*tip, z - 8), (0, 0, 1), 6, 26), rod((x, y, z + 9), (0, 0, 1), 8, 10),
             xrod(-60, FD.rod_x, FD.rod_y, z, 5), xrod(FD.rod_x - 40, FD.rod_x + 10, FD.rod_y, z, 8))
    return solid(p)


def cap_towers(side: int = 1) -> list[tuple[float, float]]:
    """(x, y) of the six lead sockets on the cap, from the damper end inwards;
    two staggered rows, the first one towards the engine centre line."""
    x0 = 24 + (MG.length - 68) / 2
    return [(x0 + (2.5 - k) * IG.tower_pitch, side * (-1) ** (k + 1) * IG.tower_y) for k in range(6)]


def magneto() -> Part:
    """Bosch JGN 6: axis = X, mounting face at x = 0, body at +x."""
    L, b, u, d = MG.length, MG.width / 2, MG.height_up, MG.height_down
    p = round_box(10, L - 34, -b, b, -d, 40, 20, keep=lambda c: c.Z < 0)
    p += round_box(24, L - 44, -b + 6, b - 6, 30, u, 22, keep=lambda c: c.Z > 50)       # distributor cap
    p += xrod(0, 12, 0, 0, 54) + xrod(-6, 1, 0, 0, MG.hole_radius - 0.3)
    p += xrod(L - 36, L - 8, 0, 6, 44) + xrod(L - 9, L, 0, 6, 36)                       # breaker housing
    for x, y in cap_towers():
        p += rod((x, y, u - 4), (0, 0, 1), IG.tower_radius, 12)
    p -= xrod(-7, 12, 0, 0, 30)
    return solid(p)


# ------------------------------------------------------ ignition leads ---
# sockets from the damper end: the lead of the n-th spark of this magneto, and
# the cylinder it goes to (D 655/31c p.13)
SOCKETS = {"R": (5, 1, 3, 6, 2, 4), "L": (1, 5, 6, 3, 4, 2)}
CYLINDER = {"R": {1: 1, 2: 5, 3: 3, 4: 6, 5: 2, 6: 4}, "L": {1: 12, 2: 8, 3: 10, 4: 7, 5: 11, 6: 9}}
CAP_TOP = float(al.MAGNETOS[0][1]) + MG.height_up + 8


def _bank(which: str) -> str:
    return "left" if which == "R" else "right"


def plug_place(cyl: int) -> np.ndarray:
    """Point on the chamber roof from which the plug stands up along Z."""
    side = "left" if cyl <= 6 else "right"
    p, _ = eb.plug_axis()
    x = eb.CYL_X[(cyl - 1) % 6] + (p[0] if side == "left" else -p[0])
    return np.asarray(eb.vt.to_engine(side, x, (p[1], p[2])), float)


def spark_plug() -> Part:
    """M14 plug, z = 0 at the chamber roof."""
    r, h = IG.plug_thread / 2 - 0.1, 14.1
    c = lambda a, b, q: rod((0, 0, a), (0, 0, 1), q, b - a)  # noqa: E731
    p = c(0.5, h + 0.5, r) - c(0, 9, r - 2.2)
    p = p.fuse(c(-1, 10, 1.3), c(h, h + 3, 9.4), hexagon((0, 0, h + 3), (0, 0, 1), IG.plug_hex, 9), c(h + 11, h + 34, 5.6), c(h + 33, h + 42, 3))
    p += box(r - 2, r, -1.4, 1.4, -3, 2) + box(-1.5, r, -1.4, 1.4, -3, -1.8)          # side electrode
    return solid(p)


def ignition_hose(which: str) -> Part:
    """Shielding of one magneto: holder with six nipples beside the cap and the
    braided hose with the six leads down to the box on the head cover (solid)."""
    k = 1 if which == "R" else -1
    y, z = IG.comb_y, IG.comb_z
    xs = [FD.band_x1 + 0.2 + x for x, _ in cap_towers()]
    x0, x1 = min(xs) - 10, max(xs) + 10
    p = round_box(x0, x1, y - 9, y + 9, z - 9, z + 9, 5)
    for x in xs:
        p += rod((x, y, z + 8), (0, 0, 1), 5, 8)
    p += box(x0 + 2, x1 - 2, y + 8, y + 10.5, z - 7, z + 7)                             # number plates
    yb, zb = _lead_box()
    xh = eb.HD.lead_hole_x
    path = [(x0 + 1, y, z), (x0 - 16, y + 4, z), (x0 - 60, y + 30, z - 8), (850, 200, 740), (xh, yb, 690), (xh, yb, zb + 24.2)]
    p += bar(path, IG.hose_radius, 24)
    p += rod((xh, yb, zb + 24.2), (0, 0, 1), IG.hose_radius + 7, 4) + rod((xh, yb, zb + 28), (0, 0, 1), IG.hose_radius + 3, 14)
    p += xrod(x0 - 12, x0 + 1, y + 2, z, IG.hose_radius + 2)
    p = solid(p)
    return p if k == 1 else p.mirror(Plane.XZ)


def _lead_box() -> tuple[float, float]:
    """(y, z) of the middle of the floor of the lead box, right side of the vehicle."""
    q = np.asarray(eb.vt.to_engine("left", 0.0, (-86.0, 192.0)), float)
    return float(q[1]), float(q[2])


def ignition_lead(cyl: int) -> Part:
    """Lead of one cylinder where it can be seen: from the cap to the holder, and
    inside the box from the hose to the plug connector."""
    which, k = ("R", 1) if cyl <= 6 else ("L", -1)
    spark = next(n for n, c in CYLINDER[which].items() if c == cyl)
    x, dy = cap_towers()[SOCKETS[which].index(spark)]
    x += FD.band_x1 + 0.2
    y, r = float(al.MAGNETOS[0][0]) + dy, IG.lead_radius
    top = CAP_TOP + 8                                       # below the frame of the engine hatch
    cap = bar([(x, y, CAP_TOP + 0.2), (x, y, top), (x, IG.comb_y, top), (x, IG.comb_y, IG.comb_z + 16.2)], r, 6.5)
    cap += rod((x, y, CAP_TOP + 0.2), (0, 0, 1), IG.tower_radius - 0.6, 8)
    # inside the box: three columns in two layers, the nearest plug takes the middle one
    yb, zb = _lead_box()
    q = plug_place(cyl)
    qy = abs(q[1])
    n = 5 - (cyl - 1) % 6                                   # 0 = nearest to the hole
    col, high = (0, 7, -7)[n // 2], n % 2 == 1
    xh, z = eb.HD.lead_hole_x + (-3.6 if high else 3.6), zb + (15.5 if high else 7.0)
    zc = q[2] + 14.1 + 62
    points = [(xh, yb + col, zb + 23.8), (xh, yb + col, z), (q[0] + 26, yb + col, z), (q[0], qy, z), (q[0], qy, zc)]
    if n < 1:
        points = [points[0], points[1], (q[0], qy, z), points[-1]]
    box_ = bar(points, r, 5.5 if n else 4)
    box_ += rod((q[0], qy, zc - 34), (0, 0, 1), 8.6, 36) - rod((q[0], qy, zc - 35), (0, 0, 1), 6, 29)
    p = Part(solid(cap).solids() + solid(box_).solids())
    return p if k == 1 else p.mirror(Plane.XZ)


def magneto_gear() -> Part:
    """Gear on the magneto shaft; x = 0 in the plane of the magneto gears."""
    g = gear(FD.magneto_teeth, 8, 12)
    return solid(g + xrod(-9, FD.band_x1 + 9 - MAG_X, 0, 0, 12) - xrod(-20, 60, 0, 0, 6))


def small_axle(x0, x1, head=0.0) -> Part:
    p = xrod(x0, x1, 0, 0, AXLE_R - 0.05)
    if head:
        p += xrod(x1, x1 + 5, 0, 0, head) - xrod(x1 + 2, x1 + 6, 0, 0, 5)
    return solid(p)


# ------------------------------------------------------------ water pump ---

PUMP_LUG = WP.lug_y


def _volute(r0, r1, n=24):
    """Spiral outline round (0, 0), largest on the lower right."""
    pts = []
    for k in range(n):
        a = 2 * pi * k / n
        grow = ((a - radians(250)) % (2 * pi)) / (2 * pi)
        r = r0 + (r1 - r0) * grow
        pts.append((r * sin(a), r * cos(a)))
    return pts


def water_pump_housing() -> Part:
    x0, x1, w = WP.x_front, WP.x_back, 6.0
    xm = X_REAR - 2.5                                           # the seat on the block and between the heads
    low = -WP.seat_drop
    at = Pos(0, 0, PUMP_Z)
    outer = prism(_volute(WP.radius - 8, WP.radius), x0 + 12, xm)
    # seat on the block, a bowl towards the crank
    seat = (xrod(xm - 26, xm, 0, 105, 192) & box(x0, xm, -118, 118, low - 1, -20))
    boss = xrod(xm - 1, x1, 0, 0, 86) & box(xm - 1, x1, -90, 90, eb.BL.valley_top_z + 1.8 - PUMP_Z, 90)
    body = outer.fuse(seat, boss)
    body = body.fuse(box(xm - 40, xm - 8, 60, PUMP_LUG, 42, 84), xrod(x0, x0 + 14, 0, 0, 74),
                     rod((x0 + 46, 0, WP.radius - 14), (0, 0, 1), 9, 24))
    # suction elbow: from the eye down to the oil cooler side
    b = radians(-118)
    d = np.array([0, sin(b), cos(b)])
    body = body.fuse(xrod(x0, x0 + 34, 0, 0, 40), rod((x0 + 27, 0, 0), d, 27, 118))
    room = prism(offset_poly(_volute(WP.radius - 8, WP.radius), w), x0 + 38, xm - w)
    cuts = [room, xrod(x0 + 12, x0 + 39, 0, 0, 30), rod((x0 + 27, 0, 0), d, 20, 119),
            xrod(xm - w - 1, x1 + 1, 0, 0, WP.shaft_radius + 0.3), xrod(xm + 12, x1 + 1, 0, 0, 22)]
    for y in (-42, 42):                                         # delivery ports into the block
        cuts.append(xrod(xm - 12, xm + 1, y, eb.BL.valley_top_z - eb.BL.wall - 22 - PUMP_Z, 16))
    body = body.cut(*cuts)
    bolts_ = [hexagon((xm - 13, y, z), (0, 0, 1), 13, 30) for y, z in ((104, -30), (-104, -30))]
    return solid(at * body.fuse(*bolts_))


def water_pump_shaft() -> Part:
    """Impeller, long shaft through the intake casting and its gear; x = 0
    at the engine origin."""
    x0 = WP.x_front
    r = WP.shaft_radius
    p = xrod(x0 + 24, FD.pump_gear_x + 6, 0, 0, r)
    ri, hub = WP.impeller_radius, xrod(X_REAR - 18, X_REAR - 12, 0, 0, WP.impeller_radius)
    vanes = []
    for k in range(int(WP.vanes)):
        v = box(x0 + 41, X_REAR - 13, r + 4, ri, -2, 2)
        vanes.append(v.rotate(Axis.X, 360 * k / WP.vanes))
    p = p.fuse(hub, *vanes, xrod(x0 + 40, X_REAR - 12, 0, 0, r + 8))
    p += xrod(4, 20, 0, 0, 22.7) + xrod(800, 816, 0, 0, 22.7)                 # bearings in the tunnel
    return solid(p)


PUMP_GEAR_W = 10.0


def _roof_point(side: str, x: float):
    """Point and normal of the top of the head cover, on the V side."""
    t, h = eb.vt.bank_vectors(side)
    out = eb.cover_outline()
    up = lambda e: float((np.array(e[1]) - e[0]) @ np.array([t[2], h[2]])) / np.linalg.norm(np.array(e[1]) - e[0])
    p, q = min(((p, q) for p, q in zip(out, out[1:]) if p[1] > 150), key=lambda e: abs(up(e)))      # the level edge
    m = 0.5 * np.array(p) + 0.5 * np.array(q)
    e = np.array(q) - np.array(p)
    n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
    n = n if n[1] > 0 else -n
    o = eb.vt.to_engine(side, x, tuple(m))
    return np.asarray(o, float), n[0] * np.asarray(t) + n[1] * np.asarray(h)


def water_outlet(side: str) -> Part:
    """Outlet stub on the head cover at the damper end; the left one (-Y)
    carries the branch for the connecting pipe."""
    r, x = PI_.outlet_radius, PI_.outlet_x
    o, n = _roof_point(side, x)
    k = 1 if side == "left" else -1                # 'left' bank = +Y
    foot = o + 0.3 * n
    up = [foot, foot + 46 * n, np.array([x, k * 262.0, 690.0])]
    if k < 0:
        up.append(np.array([x, k * 262.0, PI_.outlet_top]))
    else:
        up += [np.array([x + 36, k * 255.0, PI_.cross_z]), np.array([x + 110, k * 240.0, PI_.cross_z])]
    out, inn = bar(up, r, 34), bar(up, r - 3, 34).fuse(
        rod(foot + n, -n, r - 3, 4), rod(up[-1] - _unit(up[-2], up[-1]), _unit(up[-2], up[-1]), r - 3, 3))
    fl = extrude(Plane(origin=tuple(foot), z_dir=tuple(n)) * RegularPolygon(50, 3, major_radius=True), 10)
    out = out.fuse(rod(foot, n, 42, 10), fl)
    if k < 0:
        q0, q1 = np.array([x, -262.0, PI_.cross_z]), np.array([x + 90, -245.0, PI_.cross_z])
        out, inn = out.fuse(rod(q0, q1 - q0, r, float(np.linalg.norm(q1 - q0)))), inn.fuse(
            rod(q0, q1 - q0, r - 3, float(np.linalg.norm(q1 - q0)) + 1))
        out = out.fuse(rod((x, -262.0, PI_.outlet_top - 6), (0, 0, 1), r + 2, 6))
    return solid(out.cut(inn))


def water_cross_pipe() -> Part:
    """Hose joints and pipe from the right outlet to the branch on the left."""
    x, z, r = PI_.outlet_x, PI_.cross_z, PI_.outlet_radius
    xc = PI_.cross_x
    pts = [(x + 110.5, 240, z), (xc - 30, 215.8, z), (xc, 120, z), (xc, -120, z), (xc - 30, -218.6, z), (x + 90.5, -245, z)]
    p = pipe(pts, r, 3, bend=50)
    for a, b in ((pts[0], pts[1]), (pts[-1], pts[-2])):          # rubber sleeves with two clamps each
        a, d = np.array(a, float), _unit(a, b)
        s = rod(a - 34 * d, d, r + 6, 68).fuse(*[rod(a + q * d, d, r + 7.5, 8) for q in (-28, 20)])
        s = s.fuse(rod(a + 2 * d, d, r + 3, 30))
        p = p.fuse(s - rod(a - 40 * d, d, r + 0.2, 40.2) - rod(a - 2 * d, d, r - 1, 60))
    return solid(p)


def _unit(a, b):
    d = np.asarray(b, float) - np.asarray(a, float)
    return d / np.linalg.norm(d)


def suction_pipe() -> Part:
    """Elbow from the oil cooler to the pump inlet passage on the block."""
    r = PI_.suction_radius
    x, y = PI_.suction_x, PI_.suction_y
    top = OC.z + sqrt(OC.radius ** 2 - (y - OC.y) ** 2)
    t = np.asarray(eb.vt.bank_vectors("right")[0], float)
    seat = np.array([44.0, *_flank(232.0)])
    pts = [(x, y, top + 34), (x, y, 206), (120, -400, 268), seat + 100 * t, seat + 0.2 * t]
    p = pipe(pts, r, 3, bend=62)
    fl = Plane(origin=tuple(seat), z_dir=tuple(t)) * box(-56, 56, -48, 48, 0.3, 12)
    p = p.fuse(fl) - rod(seat - 20 * t, t, r - 3, 40)
    low = Plane(origin=tuple(seat), z_dir=tuple(t)) * box(-400, 400, -400, 400, -200, 0.3)
    return solid(p - low)


def _flank(z):
    """Point of the outer face of the right bank at height z."""
    pts = [p for p in eb.block_outline() if p[0] < 0 and p[1] > 100]
    pts = sorted(pts, key=lambda p: p[1])
    for a, b in zip(pts, pts[1:]):
        if a[1] <= z <= b[1]:
            return a[0] + (b[0] - a[0]) * (z - a[1]) / (b[1] - a[1]), z
    raise ValueError(z)


def suction_hose() -> Part:
    """Rubber sleeve with two clamps between the cooler stub and the elbow."""
    x, y, r = PI_.suction_x, PI_.suction_y, PI_.suction_radius
    top = OC.z + sqrt(OC.radius ** 2 - (y - OC.y) ** 2)
    s = rod((x, y, top + 8), (0, 0, 1), r + 5, 66) - rod((x, y, top), (0, 0, 1), r + 0.2, 90)
    for z in (top + 14, top + 58):
        s += rod((x, y, z), (0, 0, 1), r + 6.5, 10) - rod((x, y, z - 1), (0, 0, 1), r + 0.2, 12)
    return solid(s)


# ------------------------------------------------------------- oil system --

def oil_pump_shaft() -> Part:
    """Shaft of the three pumps with the drive gears and the two fuel pump
    cams; x = 0 at the engine origin, axis = X."""
    x1 = X_CRANK_GEAR + 12
    p = xrod(20, x1, 0, 0, 10)
    for x, w in PUMPS.values():
        p += Pos(x, 0, 0) * gear_blank(int(OP.pump_teeth), OP.pump_module, w, 5) + xrod(x - w, x + w, 0, 0, 9)
    cams = []
    for x, a in ((FP.x1, 0.0), (FP.x2, 180.0)):
        cam = xrod(x - 8, x + 8, 0, 0, FP.cam_base_radius).fuse(xrod(x - 8, x + 8, 0, FP.cam_lift + 3, FP.cam_base_radius - 3))
        cams.append(cam.rotate(Axis.X, a))
    return solid(p.fuse(*cams))


PUMPS = {"front": (OP.front_x, OP.scavenge_width), "pressure": (OP.pressure_x, OP.pressure_width),
         "rear": (OP.rear_x, OP.scavenge_width)}
PUMP_C = OP.pump_module * OP.pump_teeth                       # distance of the two pump gears


def oil_pump_gear(which: str) -> Part:
    return gear_blank(int(OP.pump_teeth), OP.pump_module, PUMPS[which][1], 6)


def oil_pump_housing(which: str) -> Part:
    """Pump body with its bearing plates and the suction stub. x = 0 at the
    middle of the gears, y = z = 0 on the drive shaft."""
    w = PUMPS[which][1]
    ra = OP.pump_module * (OP.pump_teeth + 2) / 2 + 0.15
    h, t = w / 2, 10.0
    p = tangent_loop((0, 0), ra + 7, (0, -PUMP_C), ra + 7, -h - t, h + t)
    p = p.fuse(box(-h - t, h + t, -46, 20, -PUMP_C / 2 - 16, -PUMP_C / 2 + 16))            # pad on the block side
    # driven gear on a fixed pin
    pin = xrod(-h - t, h + t, 0, -PUMP_C, 5.8)
    p = p.cut(xrod(-h - 0.1, h + 0.1, 0, 0, ra), xrod(-h - 0.1, h + 0.1, 0, -PUMP_C, ra), xrod(-h - t - 1, h + t + 1, 0, 0, 10.2))
    p = p.fuse(pin)
    zb = -PUMP_C - ra - 7
    if which == "pressure":
        p = p.fuse(box(-16, 16, -14, 30, eb.SUCTION_Z - OZ - 12, zb + 6))
        p = p.cut(rod((0, 40, eb.SUCTION_Z - OZ), (0, -1, 0), 11.05, 34), rod((0, 14, eb.SUCTION_Z - OZ), (0, 0, 1), 8, 30))
    else:
        foot = eb.BL.bottom_z - 12 - OZ
        p = p.fuse(rod((0, 0, foot), (0, 0, 1), 14, zb + 4 - foot), rod((0, 0, foot), (0, 0, 1), 26, 4))
        p = p.cut(rod((0, 0, foot + 4), (0, 0, 1), 10, zb + 14 - foot))
        p = p.cut(*[rod((14 * cos(a), 14 * sin(a), foot - 1), (0, 0, 1), 3, 6) for a in np.arange(8) * pi / 4])
    return solid(p)


def oil_bearing() -> Part:
    """Bearing bush of the pump shaft in a web of the block."""
    return solid(ring(-5, 5, 0, 0, eb.OIL_SHAFT_BORE - 0.05, 10.2))


def _cooler_shell(r0, x0, x1):
    return xrod(x0, x1, OC.y, OC.z, r0)


def oil_cooler() -> Part:
    x0, x1, y, z, r, t = OC.x0, OC.x1, OC.y, OC.z, OC.radius, OC.wall
    xs, ys = PI_.suction_x, PI_.suction_y
    top = OC.z + sqrt(r ** 2 - (ys - y) ** 2)
    out = [_cooler_shell(r, x0, x1)]
    for x in (x0 + 4, x1 - 12):                                       # rolled rims
        out.append(xrod(x, x + 8, y, z, r + 3))
    out.append(rod((xs, ys, z), (0, 0, 1), PI_.suction_radius, top - z + 32))
    xi, yi = x1 - 52, y - 30                                         # inlet from the radiator
    out.append(rod((xi, yi, z), (0, 0, 1), 33, 140))
    out.append(rod((x1 - 40, y + 12, z), (0, 0, -1), 20, r + 26))    # drain stub
    inner = [_cooler_shell(r - t, x0 + t, x1 - t), rod((xs, ys, z), (0, 0, 1), PI_.suction_radius - 3, 400),
             rod((xi, yi, z), (0, 0, 1), 30, 400), rod((x1 - 40, y + 12, z), (0, 0, -1), 16, r + 16)]
    p = fuse(*out).cut(*inner)
    # oil connections on the flywheel face, thermostat housing on the other end
    p = p.fuse(tangent_loop((y - 5, 14), 17, (y - 19, -30), 17, x0 - 14, x0 + 1),
               xrod(x1 - 1, x1 + 14, y, z, 40), round_box(x1 + 13, x1 + 48, y - 34, y + 34, z - 30, z + 34, 10),
               rod((x1 + 30, y, z + 30), (0, 0, 1), 17, 22))
    p = p.cut(*[xrod(x0 - 15, x0 + 4, y - 5 - k * 14, 14 - k * 44, 8) for k in (0, 1)])
    return solid(p)


def cooler_coil() -> Part:
    """Oil coil in the cooler, drawn as rows of closed rings on two radii with
    their headers (the original is a wound tube)."""
    y, z, rt = OC.y, OC.z, OC.coil_tube_radius
    x0, x1 = OC.x0 + 34, OC.x1 - 34
    rings = []
    for r in (52, 84):
        n = 18
        for k in range(n):
            x = x0 + (x1 - x0) * k / (n - 1)
            rings.append(Pos(x, y, z) * Rot(0, 90, 0) * Torus(r, rt))
    heads = [box(x0, x1, y + r - 3, y + r + 3, z - 3, z + 3) for r in (52, 84)] + [box(x0 + 9, x0 + 15, y + 50, y + 86, z - 2.5, z + 2.5)]
    return solid(heads[0].fuse(*heads[1:], *rings))


def cooler_brackets() -> Part:
    """Two brackets on the block, with the straps round the cooler."""
    y, z, r = OC.y, OC.z, OC.radius
    p = []
    for x in (OC.x0 + 130, OC.x1 - 130):
        plate = box(x - 15, x + 15, y + 40, -eb.BL.gallery_bulge - 0.3, z - 72, z + 26)
        ear = box(x - 13, x + 13, y - r - 18, y - r + 2, z - 9, z + 9) - box(x - 14, x + 14, y - r - 19, y - r - 1, z - 2, z + 2)
        p.append(solid(plate.fuse(xrod(x - 13, x + 13, y, z, r + 3.2), ear).cut(xrod(x - 20, x + 20, y, z, r + 0.2))))
    return p[0] + p[1]


def _filter_plane():
    a = radians(OF.tilt)
    return Plane(origin=(OF.x, OF.y, OF.z), x_dir=(0, 1, 0), z_dir=(-cos(a), 0, sin(a)))


def oil_filter() -> Part:
    """Housing with its lid at the flywheel end and the foot on the block."""
    r, L = OF.radius, OF.length
    pl = _filter_plane()
    body = pl * (Pos(0, 0, -L / 2) * eb.Cylinder(r, L - 16, align=MIN))
    lid = pl * (Pos(0, 0, L / 2 - 17) * eb.Cylinder(r + 9, 9, align=MIN) + Pos(0, 0, L / 2 - 8) * eb.Cylinder(r - 8, 12, align=MIN))
    nuts = [pl * Pos(0, 0, L / 2 - 8) * Pos((r + 2) * cos(k * pi / 3), (r + 2) * sin(k * pi / 3), 0) * extrude(RegularPolygon(6, 6), 6)
            for k in range(6)]
    room = pl * (Pos(0, 0, -L / 2 + 5) * eb.Cylinder(r - 5, L - 23, align=MIN))
    foot = box(OF.x - 70, OF.x + 70, OF.y + 20, -200, OF.z - 34, OF.z + 30) - prism(
        [(-eb.BL.half_width, -400), (-eb.BL.gallery_bulge - 0.3, -400), (-eb.BL.gallery_bulge - 0.3, -30), _shift(_flank(117.0)), _shift(_flank(180.0)), (0, 180)],
        -500, 2000)
    neck = pl * (Pos(0, 0, 30) * eb.Cylinder(18, 20, align=MIN))
    return solid(body.fuse(lid, foot, neck, *nuts).cut(room))


def _shift(p, d=0.3):
    return p[0] - d, p[1]


def filter_element() -> Part:
    """Stack of the edge filter in the housing."""
    r, L = OF.radius - 12, OF.length - 50
    pl = _filter_plane()
    s = Pos(0, 0, -L / 2) * eb.Cylinder(9, L, align=MIN)
    n = 14
    for k in range(n):
        s += Pos(0, 0, -L / 2 + 6 + k * (L - 18) / (n - 1)) * eb.Cylinder(r, 6, align=MIN)
    return solid(pl * s)


def oil_pipes() -> Part:
    """From the cooler to the filter, and from the gallery to the cooler."""
    x, y = OC.x0 - 14, OC.y
    fb = OF.z - 34.0
    a = pipe([(x, y - 5, 14), (x - 16, y - 5, 14), (OF.x + 104, OF.y - 24, OF.z - 22)], 9, 1.5, bend=12)
    b = pipe([(x, y - 19, -30), (x - 18, y - 19, -30), (x - 18, -eb.BL.gallery_bulge - 0.2, -30)], 9, 1.5, bend=12)
    a = a - (_filter_plane() * (Pos(0, 0, -OF.length / 2 - 0.05) * eb.Cylinder(OF.radius + 0.1, OF.length, align=MIN)))
    return solid(a) + solid(b)


def oil_tank() -> Part:
    """Welded tank with the tube for the starter shaft and the outlet elbow."""
    x0, x1, y0, y1, z0, z1, t = OT.x0, OT.x1, OT.y0, OT.y1, OT.z0, OT.z1, OT.sheet
    pts = [(y0, z0), (y1 - 42, z0), (y1, z0 + 34), (y1, z1), (y0, z1)]
    shell = prism(pts, x0, x1)
    shell = shell.fillet(14, [e for e in shell.edges().filter_by(Axis.X) if e.center().Y > y0 + 5])
    room = prism(offset_poly(pts, t), x0 + t, x1 - t)
    room = room.fillet(12, [e for e in room.edges().filter_by(Axis.X) if e.center().Y > y0 + 10])
    ty, tz, tr = OT.tube_y, OT.tube_z, OT.tube_radius
    sx, sz = OP.pressure_x, eb.SUCTION_Z
    p = shell.cut(room)
    xm = (x0 + x1) / 2
    baffle = prism(offset_poly(pts, t + 0.0), xm - 1, xm + 1) - prism([(y0 + 20, z0 + 4), (y0 + 60, z0 + 4), (y0 + 60, z0 + 40), (y0 + 20, z0 + 40)], xm - 2, xm + 2)
    fx = OT.filler_x
    extra = [baffle, xrod(x0, x1, ty, tz, tr), xrod(xm - 8, xm + 8, ty, tz, tr + 9),
             # flange welded round the middle, ribs of the outer wall
             *[box(x, x + 4, y1 - 1, y1 + 5, z0 + 50, z1 - 24) for x in np.linspace(x0 + 70, x1 - 74, 4)],
             # pads on the block
             *[box(x - 26, x + 26, eb.BL.half_width + 0.3, y0 + 1, z, z + 40) for x in (x0 + 60, x1 - 80) for z in (-100, 60)],
             rod((fx, y1 - 24, z1 - 3), (0, 0, 1), 24, 9),
             # outlet: down and into the block
             rod((sx, y0 + 38, z0 + 2), (0, 0, -1), 22, z0 - sz + 12), rod((sx, y0 + 38, sz), (0, -1, 0), 12.7, y0 + 38 - eb.BL.half_width - 0.3),
             Pos(sx, y0 + 38, sz) * Sphere(20)]
    p = p.fuse(*extra)
    p = p.cut(xrod(x0 - 1, x1 + 1, ty, tz, tr - 2), rod((fx, y1 - 24, z1 - 9), (0, 0, 1), 17, 20),
              rod((sx, y0 + 38, z0 + 4), (0, 0, -1), 16, z0 - sz), rod((sx, y0 + 40, sz), (0, -1, 0), 11.05, 60))
    return solid(p)


def oil_suction_tube() -> Part:
    """Steel tube through the crankcase from the tank to the pressure pump."""
    y1 = OT.y0 + 20
    y0 = OY + 8
    return solid(rod((OP.pressure_x, y0, eb.SUCTION_Z), (0, 1, 0), 11, y1 - y0) - rod((OP.pressure_x, y0 - 1, eb.SUCTION_Z), (0, 1, 0), 9.5, y1 - y0 + 2))


def oil_filler() -> Part:
    """Filler pipe, clamp, cap and dipstick; leads round the outside of the
    exhaust shroud."""
    x, y0, z0 = OT.filler_x, OT.y1 - 24, OT.z1 + 6.3
    pts = [(x, y0, z0), (x, y0, z0 + 40), (x, 537, z0 + 110), (x, 537, 430), (x, 440, 590), (x, 425, 640)]
    p = pipe(pts, 16, 1.5, bend=50)
    p += rod((x, y0, z0), (0, 0, 1), 24, 6) - rod((x, y0, z0 - 1), (0, 0, 1), 14.5, 9)
    d = _unit(pts[-2], pts[-1])
    e = np.array(pts[-1], float)
    p += rod(e - 6 * d, d, 27, 22) - rod(e - 7 * d, d, 14.5, 9)
    p += Pos(*(e + 16 * d)) * Sphere(24)
    return solid(p)


# -------------------------------------------------------------- fuel pumps --

def fuel_pump() -> Part:
    """Solex diaphragm pump: mounting face at x = 0, body along +X."""
    r = FP.body_radius
    p = box(0, 8, -20, 20, -32, 32)
    p += xrod(0, 24, 0, 0, 19) + xrod(22, 34, 0, 0, r) + xrod(34, 40, 0, 0, r + 4) + xrod(40, 56, 0, 0, r - 2)
    p += Pos(56, 0, 0) * Rot(0, 90, 0) * Cone(r - 2, 24, 14, align=MIN) + xrod(68, 76, 0, 0, 10)
    p = p.fuse(*[hexagon((40, (r + 0) * cos(k * pi / 4), (r + 0) * sin(k * pi / 4)), (1, 0, 0), 7, 4) for k in range(8)],
               rod((48, 0, 30), (0, 0, 1), 8, 24), rod((48, 0, -30), (0, 0, -1), 8, 24),
               *[hexagon((8, 0, z), (1, 0, 0), 11, 7) for z in (-26, 26)])
    return solid(p - xrod(-1, 44, 0, 0, 7.15))


def fuel_tappet() -> Part:
    """Push rod of a fuel pump: x = 0 at the pump face, tip towards -X. It is
    pushed in by the preload of 0.5 to 1 mm (book p.126)."""
    tip = -FP.tappet + 0.8
    return solid(xrod(tip + 6, 30, 0, 0, 7) + xrod(tip, tip + 6, 0, 0, 9.5))


def fuel_pump_carrier() -> Part:
    """Spacer on the block between the oil pump bay and the two pumps."""
    y0, y1 = -eb.BL.gallery_bulge - 0.3, al.FUEL_FLANGE_Y
    xa, xb = FP.x1, FP.x2
    p = box(xa - 32, xb + 32, y0 - 10, y0, OZ - 40, OZ + 40).fuse(
        *[box(x - 22, x + 22, y1, y0 - 5, OZ - 34, OZ + 34) for x in (xa, xb)], box(xa, xb, y1 + 14, y0 - 5, OZ - 6, OZ + 6))
    p = p.cut(*[rod((x, y0 + 5, OZ), (0, -1, 0), 7.15, 90) for x in (xa, xb)],
              *[box(x - 14, x + 14, y1 + 8, y0 - 12, OZ + 10, OZ + 28) for x in (xa, xb)])
    return solid(p)


# --------------------------------------------------------------- generator --

GEN_FACE = X_WALL - 4 - eb.BL.wall                             # machined seat on the block


def generator() -> Part:
    """Bosch GTLN 700: axis = X, x = 0 at the mounting flange, body at -x."""
    r, L = GN.radius, GN.length
    p = xrod(-L, 0, 0, 0, r) - xrod(-L + 6, -8, 0, 0, r - 7)
    p += xrod(0, 7, 0, 0, 41.8)
    p -= xrod(-9, 8, 0, 0, 15.3)
    for x in (-L + 34, -30):
        p += ring(x - 7, x + 7, 0, 0, r + 1.8, r - 1)
    for k in range(4):                                       # poles
        a = pi / 4 + k * pi / 2
        p += (xrod(-L + 70, -46, 0, 0, r - 6) - xrod(-L + 60, -40, 0, 0, 52.5)) & rod(
            (-L / 2 - 0, 0, 0), (0, cos(a), sin(a)), 40, 120)
    p += rod((-60, 0, 0), (0, sin(radians(35)), cos(radians(35))), 13, r + 10) - xrod(-L + 7, -9, 0, 0, r - 8)  # terminals
    # cooling air elbow at the free end, up and outwards
    a = np.array([-L + 34.0, -40.0, 30.0])
    b = np.array([-L + 34.0, -146.0, 68.0])
    d = (b - a) / np.linalg.norm(b - a)
    p += rod(a, d, 27, float(np.linalg.norm(b - a))) - rod(a, d, 24.5, 200) - xrod(-L + 7, -9, 0, 0, r - 8)
    return solid(p)


def generator_armature() -> Part:
    """Armature, commutator and shaft with the seat of the gear."""
    L = GN.length
    p = xrod(-L + 9, X_CRANK_GEAR + 12 - GEN_FACE, 0, 0, 14) - xrod(X_CRANK_GEAR + 11 - GEN_FACE, 900, 0, 0, 5)
    p += xrod(-L + 70, -46, 0, 0, 50) + xrod(-L + 28, -L + 60, 0, 0, 36)
    p = p.cut(*[box(-L + 60, -40, -1.5, 1.5, 42, 60).rotate(Axis.X, 15 * k) for k in range(24)])
    return solid(p)


def generator_bracket() -> Part:
    """Saddle on the block and the strap round the generator."""
    y, z, r = GN.y, GN.z, GN.radius
    x = GEN_FACE - GN.length + 92
    strap = ring(x - 14, x + 14, y, z, r + 3.2, r + 0.2)
    plate = box(x - 14, x + 14, y + 40, -196, 118, 196) - xrod(x - 20, x + 20, y, z, r + 0.2)
    pts = [_shift(_flank(q)) for q in (117.0, 130.0, 183.0, 199.0)]
    plate -= prism([(0, 117), *pts, (0, 199)], x - 20, x + 20)
    ear = box(x - 14, x + 14, y - 30, y - 10, z + r - 1, z + r + 22) - box(x - 15, x + 15, y - 22, y - 18, z + r, z + r + 30)
    return solid(plate.fuse(strap, ear - xrod(x - 20, x + 20, y, z, r + 0.2)))


# --------------------------------------------------------------- starters ---

PINION_X = eb.FW.x_face + ST.pinion_gap                        # flywheel face of the resting pinion
PINION_W = 22.0


def ring_gear() -> Part:
    """Starter ring shrunk on the flywheel; turns with it."""
    g = gear_blank(int(ST.ring_teeth), ST.ring_module, eb.RING_SEAT_W, eb.RING_SEAT_R + 0.05)
    return Pos(eb.FW.x_face - eb.RING_SEAT_W / 2, 0, 0) * g


def starter_pinion() -> Part:
    """Pinion with its shaft; x = 0 at the free face of the pinion."""
    g = Pos(PINION_W / 2, 0, 0) * gear_blank(int(ST.pinion_teeth), ST.ring_module, PINION_W, 8)
    return solid(g + xrod(-5, 66, 0, 0, 11))


def _nose(pin, body, r_body, x0, x1):
    """Gear housing between the pinion and the body of a starter."""
    p = tangent_loop(pin, 33, body, min(r_body, 60), x0, x1)
    return p - xrod(x0 - 1, x1 - 6, *pin, 27)


NOSE_X = (X_REAR + 8, 36.0)


def _clear_of_block(p):
    """Keeps a part off the side of the block and its foot flange."""
    w, zb = eb.BL.half_width, eb.BL.bottom_z
    return p - prism([(0, zb - 40), (eb.BL.pan_flange_half + 0.5, zb - 40), (eb.BL.pan_flange_half + 0.5, zb + 14.5), (w + 0.5, zb + 14.5),
                      (w + 0.5, 117), (206, 185), (0, 185)], X_REAR - 0.5, 1000)


def electric_starter() -> Part:
    """Bosch BPD 6/24."""
    y, z, r = ST.electric_y, ST.electric_z, ST.electric_radius
    x0 = NOSE_X[1]
    x1 = x0 + ST.electric_length
    p = xrod(x0 - 1, x1 - 70, y, z, r)
    # end cap over brushes and solenoid, with the slanting roof of the photographs
    p += prism([(y - 40, z - r + 6), (y + 40, z - r + 6), (y + r - 4, z), (y + 34, z + r - 6), (y - 34, z + r - 6), (y - r + 4, z)], x1 - 71, x1)
    p += xrod(x1 - 78, x1 - 68, y, z, r + 1.5)
    p += _nose(al.PINION["electric"], (y, z), r, *NOSE_X)
    p = p.fuse(*[hexagon((x1 - 110, y + (r - 2) * cos(a), z + (r - 2) * sin(a)), (0, cos(a), sin(a)), 13, 6) for a in (0.2, -0.6)])
    p = _clear_of_block(p)
    p = p.cut(xrod(-40, 45, *al.PINION["electric"], 11.3), xrod(x0 + 10, x1 - 80, y, z, r - 9) - xrod(x0, x1, y, z, r - 26))
    return solid(p)


def inertia_starter() -> Part:
    """Bosch AL/ZMJ: flywheel starter with the cranking gear on its rear end."""
    y, z, r = ST.inertia_y, ST.inertia_z, ST.inertia_radius
    x0 = NOSE_X[1]
    x1 = x0 + ST.inertia_length
    p = xrod(x0 - 1, x0 + 120, y, z, r - 14)
    p += xrod(x0 + 118, x1 - 26, y, z, r) + xrod(x0 + 112, x0 + 122, y, z, r + 1.5)
    p += _nose(al.PINION["inertia"], (y, z), r, *NOSE_X)
    p += tangent_loop((y, z), 62, (OT.tube_y, OT.tube_z), 30, x1 - 28, x1 - 2)       # crank gear housing
    p += xrod(x1 - 3, x1 + 4, OT.tube_y, OT.tube_z, 20)
    p = _clear_of_block(p)
    p = p.cut(xrod(-40, 45, *al.PINION["inertia"], 11.3), xrod(x0 + 126, x1 - 34, y, z, r - 7),
              xrod(x1 - 20, x1 + 10, OT.tube_y, OT.tube_z, 10.3))
    return solid(p)


def inertia_wheel() -> Part:
    """Flywheel of the inertia starter, spun to about 10,000 rpm."""
    y, z, r = ST.inertia_y, ST.inertia_z, ST.inertia_radius - 11
    x0 = NOSE_X[1] + 134
    p = xrod(0, 74, 0, 0, r) - xrod(12, 75, 0, 0, r - 24) + xrod(-6, 80, 0, 0, 12)
    return solid(p)


INERTIA_WHEEL_X = NOSE_X[1] + 134


def starter_cradle() -> Part:
    """Two saddles bolted to the block, with the straps of both starters."""
    ye, ze, re = ST.electric_y, ST.electric_z, ST.electric_radius
    yi, zi, ri = ST.inertia_y, ST.inertia_z, ST.inertia_radius - 14
    w = eb.BL.half_width + 0.3
    out = []
    for x in (70.0, 122.0):
        plate = box(x - 9, x + 9, w, 262, -150, 116)
        s = ring(x - 9, x + 9, ye, ze, re + 3.2, re + 0.2).fuse(ring(x - 9, x + 9, yi, zi, ri + 3.2, ri + 0.2), plate)
        s = s.cut(xrod(x - 20, x + 20, ye, ze, re + 0.2), xrod(x - 20, x + 20, yi, zi, ri + 0.2))
        s = _clear_of_block(s)
        out.append(s)
    return solid(fuse(*out))


def starter_shaft() -> Part:
    """Shaft from the chain drive through the oil tank to the inertia starter,
    axis = X, x = 0 at the engine origin."""
    x0, x1 = NOSE_X[1] + ST.inertia_length - 18, ST.chain_x + 12
    xj = OT.x1 + 40
    p = xrod(x0, x1, 0, 0, 10) + xrod(xj, xj + 60, 0, 0, 19)
    p -= box(xj + 22, xj + 38, -25, 25, 11, 25) + box(xj + 22, xj + 38, -25, 25, -25, -11)
    return solid(p + xrod(xj + 29.9, xj + 30.1, 0, 0, 10) + rod((xj + 30, 0, -17), (0, 0, 1), 5, 34))


def sprocket(which: str) -> Part:
    """Chain wheel, x = 0 in the plane of the chain."""
    n = int(getattr(ST, f"chain_teeth_{which}"))
    p, d = ST.chain_pitch, 8.5
    rp = p / (2 * sin(pi / n))
    w = 7.0
    s = xrod(-w / 2, w / 2, 0, 0, rp + 0.3 * d)
    s = s.cut(*[xrod(-w, w, rp * cos(2 * pi * k / n), rp * sin(2 * pi * k / n), d / 2 + 0.1) for k in range(n)])
    bore = 10.05 if which == "shaft" else 14.0
    s = s.fuse(xrod(-14, 14, 0, 0, bore + 9) if which == "shaft" else xrod(-14, 40, 0, 0, bore + 9))
    s -= xrod(-20, 60, 0, 0, bore)
    if which == "crank":                                       # claw for the hand crank
        s -= box(30, 41, -4, 4, -40, 40)
    return solid(s)


def starter_chain() -> Part:
    """Roller chain, drawn as two closed side bands."""
    a, b = (0.0, 0.0), (OT.tube_y, OT.tube_z)
    ra, rb = (ST.chain_pitch / (2 * sin(pi / n)) for n in (ST.chain_teeth_crank, ST.chain_teeth_shaft))
    out = None
    for x in (-6.4, 4.6):
        band = tangent_loop(a, ra + 5, b, rb + 5, x, x + 1.8) - tangent_loop(a, ra - 5, b, rb - 5, x - 1, x + 3)
        out = band if out is None else out + band
    # rollers' pins, to hold both bands together
    d = np.array(b) - a
    L = float(np.linalg.norm(d))
    u, n = d / L, np.array([-d[1], d[0]]) / L
    pins = []
    for s in np.arange(60, L - 60, 4 * ST.chain_pitch):
        for k in (1, -1):
            c = np.array(a) + s * u + k * (ra + (rb - ra) * s / L) * n * sqrt(1 - ((ra - rb) / L) ** 2) + u * (ra - rb) / L * ra
            pins.append(xrod(-6, 6, *c, 2.2))
    return solid(out.fuse(*pins))


def chain_support() -> Part:
    """Arm on the damper-end engine carrier with the bearings of both wheels."""
    x = ST.chain_x + 16
    a, b = (0.0, 0.0), (OT.tube_y, OT.tube_z)
    arm = tangent_loop(a, 38, b, 34, x, x + 6)
    arm += xrod(x, x + 22, *b, 22)
    post = [box(MT_X1, x + 1, 258, 296, z, z + 8) for z in (-4, 118)]
    post += [box(x - 1, x + 6, 258, 296, -4, 126)]
    p = arm.fuse(*post)
    return solid(p.cut(xrod(x - 5, x + 30, *a, 23.4), xrod(x - 5, x + 30, *b, 10.3)))


# ------------------------------------------------------------- air filters --

FILTER_X = [AF.datum_x - AF.front_offset, AF.datum_x - AF.front_offset + AF.spacing]
FILTER_Z = AF.top_z - AF.height


def air_filter() -> Part:
    """Oil bath filter: pot, lid, air channel and catches. Origin at the
    middle of the bottom, axis = Z."""
    R, H, t, rp = AF.diameter / 2, AF.height, AF.sheet, AF.port_radius
    cyl = lambda r, z0, z1: Pos(0, 0, z0) * eb.Cylinder(r, z1 - z0, align=MIN)
    pot = cyl(R - 5, 0, H - 14)
    pot = pot.fillet(18, [e for e in pot.edges() if e.center().Z < 1])
    room = cyl(R - 5 - t, t, H - 10)
    room = room.fillet(17, [e for e in room.edges() if e.center().Z < t + 1])
    p = pot - room - cyl(rp + 6, -1, 20)
    p += cyl(rp + 6, 0, 118) - cyl(rp + 6 - t, -1, 119)                                 # clean air tube, sits on the port
    p += cyl(rp + 40, 88, 90) - cyl(rp + 5, 87, 91)
    # lid with its rim and top
    lid = cyl(R, H - 34, H - 9) - cyl(R - 5 + 0.0, H - 35, H - 9 - t)
    top = cyl(R - 12, H - 10, H) - cyl(R - 12 - t, H - 11, H - t)
    top += cyl(150, H - 70, H - 3) - cyl(150 - t, H - 71, H - 2)                         # skirt that turns the air into the oil
    inlet = [Pos(0, 0, H - 24) * Rot(0, 0, 30 * k) * box(R - 9, R + 3, -34, 34, -7, 7) for k in range(0, 12, 2)]
    p = p + lid + top
    p = p.cut(*inlet)
    p += cyl(5, 18, H) + box(-rp - 6, rp + 6, -4, 4, 19, 23)                        # tie bolt on its bridge
    p += Pos(0, 0, H - 3) * eb.Cylinder(9, 3, align=MIN)
    for k in range(int(AF.catches)):
        a = Rot(0, 0, 360 * k / AF.catches + 30)
        p += a * box(R - 6, R + 4, -7, 7, H - 74, H - 28) - a * box(R - 1, R + 2, -8, 8, H - 66, H - 38)
    return solid(p)


def filter_element_mesh() -> Part:
    """Wire mesh pack between the pot and the clean air tube (solid ring)."""
    r1, r0 = 144.0, AF.port_radius + 9
    return solid(Pos(0, 0, 92) * (eb.Cylinder(r1, 34, align=MIN) - Pos(0, 0, -1) * eb.Cylinder(r0, 36, align=MIN)))


def air_duct() -> Part:
    """Luftsammelrohr: sheet duct over the four carburettors that carries the
    two filters."""
    t, hw = 2.0, AF.duct_half_width
    zc = eb.IN.carb_flange_z + eb.IN.carb_height + 0.3
    zt = FILTER_Z - 0.3
    c1, c2, hl = eb.IN.carb_x1, eb.IN.carb_x2, eb.IN.carb_length / 2 + 8
    # the lower side dips between the carburettors
    prof = [(c1 - hl, zc), (c1 + hl, zc), (c1 + hl + 40, AF.duct_mid_z), (c2 - hl - 40, AF.duct_mid_z),
            (c2 - hl, zc), (c2 + hl, zc), (c2 + hl, zt), (c1 - hl, zt)]

    def slab(poly, w):
        pts = [(x, z) for x, z in poly]
        f = Plane((0, w, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)) * eb.Polygon(*pts, align=None)
        return extrude(f, 2 * w)

    out = slab(prof, hw)
    out = out.fillet(9, [e for e in out.edges().filter_by(Axis.Z)])
    room = slab([tuple(p) for p in offset_poly(prof, t)], hw - t)
    p = out - room
    for x in FILTER_X:
        r = AF.port_radius
        p = p.fuse(rod((x, 0, zt - 1), (0, 0, 1), r + 4.5, 18))
        p = p.cut(rod((x, 0, zt - t - 1), (0, 0, 1), r + 2, 40))
        p = p.fuse(box(x - r - 3, x + r + 3, -9, 9, zt - 6, zt), rod((x, 0, zt - 4), (0, 0, 1), 9, 16))
        p = p.cut(rod((x, 0, zt - 10), (0, 0, 1), 5.2, 40))
    for x in (c1, c2):
        for k in (-1, 1):
            for d in (-1, 1):
                p = p.cut(rod((x + d * eb.IN.carb_bore_spacing / 2, k * eb.IN.channel_y, zc - 2), (0, 0, 1), 34, 6))
    return solid(p)


# --------------------------------------------------------- exhaust covering --

def _pipe_axis(side: str) -> np.ndarray:
    return np.asarray(eb.vt.to_engine(side, 0.0, (eb.EX.pipe_t, eb.EX.pipe_h)), float)[1:]


def exhaust_shroud(side: str) -> Part:
    """Two half shells round the exhaust manifold with the slots for the
    ports, the closed upper opening and the air pipes at both ends."""
    y, z = _pipe_axis(side)
    k = np.sign(y)
    r, t, x0, x1 = EX.radius, EX.sheet, EX.x0, EX.x1
    p = xrod(x0, x1, y, z, r) - xrod(x0 - 1, x1 + 1, y, z, r - t)
    # slot on the engine side for the six ports and the edge of the head cover
    sx0, sx1 = eb.CYL_X[0] - 66, X_CASE + 6
    open_side = [(y - k * 12, z - 44), (y - k * 90, z - 90), (y - k * 90, z + 90), (y - k * 30, z + 90), (y - k * 30, z)]
    p -= prism(open_side, sx0, sx1)
    # joint flanges of the half shells on the outer side, bands
    p += box(x0 + 20, x1 - 10, *sorted((y + k * (r - 1), y + k * (r + 7))), z - 2, z + 2)
    for x in (x0 + 26, 240, 560, x1 - 16):
        band = ring(x - 8, x + 8, y, z, r + 2, r - 0.5) - prism(open_side, sx0 - 1, sx1 + 1)
        p += band
    # upper opening with its cap
    px = EX.port_x
    p += rod((px, y, z + r - 6), (0, 0, 1), EX.port_radius, 16) - xrod(x0, x1, y, z, r - t)
    p += rod((px, y, z + r + 9), (0, 0, 1), EX.port_radius + 1.5, 3)
    # rear end: plate round the outlet flange, stub for the hose to the rear duct
    rf = eb.EX.pipe_bore / 2 + eb.EX.wall + 1.5
    p += ring(x1 - 2, x1, y, z, r, rf)
    stub = rod((x1 - 60, y, z), (0, k * 0.0 + 0.0001, 1), 26, r + 40) - rod((x1 - 60, y, z), (0, 0.0001, 1), 24, r + 60)
    p += stub - xrod(x0, x1, y, z, r - 0.8)
    p -= rod((x1 - 60, y, z), (0, 0.0001, 1), 24, r + 60)
    return solid(p)


def exhaust_elbow(side: str) -> Part:
    """From the manifold flange down to the flange in line with the muffler."""
    y, z = _pipe_axis(side)
    k = np.sign(y)
    r, w = eb.EX.pipe_bore / 2, 4.5
    xf = eb.CYL_X[-1] + eb.EX.tail + 0.3
    a, b = np.array([xf, y, z]), np.array([xf + 126, k * EX.elbow_y, EX.elbow_z])
    m1, m2 = a + (40, 0, 0), b - (40, 0, 0)
    path = [a, m1, m2, b]
    p = bar(path, r + w, 52).fuse(xrod(xf, xf + 11, y, z, r + w + 18), xrod(b[0] - 12, b[0], b[1], b[2], r + w + 6),
                              *[xrod(b[0] - 12, b[0], b[1] + 66 * cos(q), b[2] + 66 * sin(q), 13) for q in (pi / 2, pi / 2 + 2 * pi / 3, pi / 2 - 2 * pi / 3)],
                              *[tangent_loop((b[1], b[2]), 24, (b[1] + 66 * cos(q), b[2] + 66 * sin(q)), 13, b[0] - 12, b[0])
                                for q in (pi / 2, pi / 2 + 2 * pi / 3, pi / 2 - 2 * pi / 3)])
    p = p.cut(bar(path, r, 52), xrod(xf - 1, xf + 1, y, z, r), xrod(b[0] - 1, b[0] + 1, b[1], b[2], r),
              *[xrod(xf - 1, xf + 12, y + (r + w + 10) * cos(q), z + (r + w + 10) * sin(q), 5.5) for q in np.arange(4) * pi / 2])
    return solid(p)


def exhaust_link(side: str) -> Part:
    """Pipe from the elbow to the hull's exhaust pipe in the rear plate."""
    k = np.sign(_pipe_axis(side)[0])
    r, w = 44.5, 3.0
    x0 = eb.CYL_X[-1] + eb.EX.tail + 126.6
    y, z0, z1 = k * EX.elbow_y, EX.elbow_z, EX.hull_pipe_z
    xm = (x0 + EX.hull_pipe_x) / 2
    p = pipe([(x0, y, z0), (xm, y, z0), (xm, y, z1), (EX.hull_pipe_x, y, z1)], r, w, bend=48)
    tri = [(pi / 2 + q) for q in (0, 2 * pi / 3, -2 * pi / 3)]
    fl = fuse(*[tangent_loop((y, z0), 24, (y + 66 * cos(q), z0 + 66 * sin(q)), 13, x0, x0 + 10) for q in tri], xrod(x0, x0 + 10, y, z0, r + 6))
    fl = fl.cut(xrod(x0 - 1, x0 + 11, y, z0, r - 1))
    p = p.fuse(fl)
    for k in range(8):                                          # bellows
        o = (xm, y, (z0 + z1) / 2 - 40 + 10 * k)
        p += rod(o, (0, 0, 1), r + 6, 5) - rod((xm, y, o[2] - 1), (0, 0, 1), r - 1, 7)
    return solid(p)


# ----------------------------------------------------------------- mounts ---

MT_X0, MT_X1 = X_CASE + 1.0, X_CASE + 13.0


def flywheel_ring() -> Part:
    """Ring round the flywheel, bolted to the block and to the firewall."""
    ri, ro = MT.ring_inner, MT.ring_outer
    xa, xb = X_REAR - 12.0, X_REAR - 0.3
    p = xrod(xa, xb, 0, 0, ri + 12) - xrod(xa - 1, xb + 1, 0, 0, 142)
    p += ring(-112, xb, 0, 0, ri + 12, ri) + ring(-112, -100, 0, 0, ro, ri)
    # keep clear of the heads and the water pump, flat at the top
    p -= box(-200, 100, -400, 400, 274, 500)
    for q in al.PINION.values():
        p -= xrod(-60, 0, *q, 35)
        p -= xrod(-100, -59, *q, 29)
    p = p.fuse(*[hexagon((-112, (ro - 14) * cos(a), (ro - 14) * sin(a)), (-1, 0, 0), 17, 9)
                 for a in np.radians(np.arange(12) * 30 + 15) if (ro - 14) * sin(a) < 250])
    return solid(p)


def rear_carrier() -> Part:
    """Frame at the damper end that stands on the two posts of the hull."""
    fy, fz = MT.foot_y, MT.foot_z
    out = [(-205, 60), (-205, -130), (-fy - 32, fz + 40), (-fy - 32, fz), (-fy + 60, fz), (-150, -232),
           (150, -232), (fy - 60, fz), (fy + 32, fz), (fy + 32, fz + 40), (300, -10), (300, 130), (252, 130), (205, 60)]
    p = prism(out, MT_X0, MT_X1) - xrod(MT_X0 - 1, MT_X1 + 1, 0, 0, 152)
    p -= box(MT_X0 - 1, MT_X1 + 1, -140, 140, 30, 200)
    for k in (-1, 1):
        p += box(MT_X0, MT_X0 + 74, *sorted((k * (fy - 34), k * (fy + 32))), fz, fz + 14)
        p += prism([(k * (fy - 4), fz + 13), (k * (fy + 6), fz + 13), (k * (fy + 6), fz + 60), (k * (fy - 4), fz + 60)], MT_X1 - 1, MT_X1 + 40)
        p -= rod((MT_X0 + 50, k * (fy + 18), fz - 1), (0, 0, 1), 9, 20)
    return solid(p)


# --------------------------------------------------------------- assembly ---

def _mate(p_drv, z_drv, a_drv, p, z):
    """Angle about X that puts gear (p, z) into mesh with (p_drv, z_drv) at angle a_drv."""
    d = np.asarray(p, float) - np.asarray(p_drv, float)
    b = atan2(-d[0], d[1])
    f = ((b - a_drv) * z_drv / (2 * pi)) % 1.0
    return b + pi + (f - 0.5) * 2 * pi / z


def shaft_angles(theta: float) -> dict[str, float]:
    """Angle about +X (rad) of every shaft at crank angle theta (deg)."""
    crank = en.ROTATION * radians(theta)
    zi, zc = GE.idler_teeth, GE.crank_teeth
    out = {"crank": crank}

    def follow(name, drv_p, drv_z, a0, ratio0, p, z):
        """ratio0: speed of the driver over the crank (signed)."""
        a = _mate(drv_p, drv_z, a0, p, z)
        ratio = -ratio0 * drv_z / z
        out[name] = a + ratio * crank
        return a, ratio

    idl = -zc / zi
    fan = follow("fan", al.IDLER, zi, 0.0, idl, al.FAN, FD.input_teeth)
    # the magneto and water pump gears on the fan shaft have a tooth where the input gear has one
    follow("water_pump", al.FAN, FD.pump_drive_teeth, *fan, al.PUMP, FD.pump_shaft_teeth)
    mi = follow("magneto_idler", al.FAN, FD.magneto_drive_teeth, *fan, al.MAG_IDLER, FD.magneto_idler_teeth)
    for n, p in zip("RL", al.MAGNETOS):
        follow(f"magneto_{n}", al.MAG_IDLER, FD.magneto_idler_teeth, *mi, p, FD.magneto_teeth)
    c0 = eb.mesh_offsets()["crank"]
    oi = follow("oil_idler", (0, 0), zc, c0, 1.0, al.OIL_IDLER, OP.idler_teeth)
    oil = follow("oil_pump", al.OIL_IDLER, OP.idler_teeth, *oi, al.OIL, OP.gear_teeth)
    q = al.OIL + (0, -PUMP_C)
    follow("oil_pump_driven", al.OIL, OP.pump_teeth, *oil, q, OP.pump_teeth)
    gi = follow("generator_idler", al.IDLER, zi, 0.0, idl, al.GEN_IDLER, GN.idler_teeth)
    follow("generator", al.GEN_IDLER, GN.idler_teeth, *gi, al.GEN, GN.teeth)
    # bevel gears have no teeth to match: angles only show the speed
    out["side"] = fan[1] * crank * FD.bevel_ratio
    return out


def assembly(theta: float = 0.0) -> list[tuple[str, str, np.ndarray]]:
    I = np.eye(4)
    ang = shaft_angles(theta)

    def at(x, p=(0.0, 0.0), a=0.0):
        m = I.copy()
        m[:3, 3] = (x, *p)
        return eb.spin(m, a)

    def along(o, d, a=0.0):
        """Frame whose +X points along d."""
        d = np.asarray(d, float) / np.linalg.norm(d)
        up = np.array([0, 0, 1.0]) if abs(d[2]) < 0.9 else np.array([0, 1.0, 0])
        y = np.cross(up, d)
        y /= np.linalg.norm(y)
        m = I.copy()
        m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = d, y, np.cross(d, y), o
        return eb.spin(m, a)

    fixed = [n for n, v in PARTS.items() if v[3]]
    out = [(n, n, I) for n in fixed]
    out += [("fan_shaft", "fan_shaft", at(0, al.FAN, ang["fan"])),
            ("fan_input_gear", "fan_input_gear", at(FAN_GEAR_X, al.FAN, ang["fan"])),
            ("water_pump_drive_gear", "water_pump_drive_gear", at(FD.pump_gear_x, al.FAN, ang["fan"])),
            ("magneto_drive_gear", "magneto_drive_gear", at(MAG_X, al.FAN, ang["fan"])),
            ("magneto_idler", "magneto_idler", at(MAG_X, al.MAG_IDLER, ang["magneto_idler"])),
            ("magneto_idler_axle", "magneto_idler_axle", at(MAG_X, al.MAG_IDLER)),
            ("centre_bevel", "centre_bevel", at(BEVEL_X, al.FAN, ang["fan"])),
            ("water_pump_shaft", "water_pump_shaft", at(0, al.PUMP, ang["water_pump"])),
            ("water_pump_gear", "water_pump_gear", at(FD.pump_gear_x, al.PUMP, ang["water_pump"]))]
    for n, p, k in zip("RL", al.MAGNETOS, (1, -1)):
        out += [(f"magneto_{n}", "magneto", at(FD.band_x1 + 0.2, p)), (f"magneto_gear_{n}", "magneto_gear", at(MAG_X, p, ang[f"magneto_{n}"])),
                (f"side_bevel_{n}", "side_bevel", along((BEVEL_X, 0, FAN_Z), side_direction(k), ang["side"]))]
    out += [("oil_pump_shaft", "oil_pump_shaft", at(0, al.OIL, ang["oil_pump"])),
            ("oil_pump_drive_gear", "oil_pump_drive_gear", at(X_CRANK_GEAR, al.OIL, ang["oil_pump"])),
            ("oil_pump_idler", "oil_pump_idler", at(X_CRANK_GEAR, al.OIL_IDLER, ang["oil_idler"])),
            ("oil_pump_idler_axle", "idler_axle", at(X_CRANK_GEAR, al.OIL_IDLER)),
            ("generator_idler", "generator_idler", at(X_CRANK_GEAR, al.GEN_IDLER, ang["generator_idler"])),
            ("generator_idler_axle", "idler_axle", at(X_CRANK_GEAR, al.GEN_IDLER)),
            ("generator", "generator", at(GEN_FACE, al.GEN)),
            ("generator_armature", "generator_armature", at(GEN_FACE, al.GEN, ang["generator"])),
            ("generator_gear", "generator_gear", at(X_CRANK_GEAR, al.GEN, ang["generator"]))]
    for which, (x, _) in PUMPS.items():
        out += [(f"oil_pump_housing_{which}", f"oil_pump_housing_{which}", at(x, al.OIL)),
                (f"oil_pump_driven_{which}", f"oil_pump_gear_{'pressure' if which == 'pressure' else 'scavenge'}",
                 at(x, al.OIL + (0, -PUMP_C), ang["oil_pump_driven"]))]
    for k, x in enumerate((eb.DISC_X[1], eb.DISC_X[2], eb.DISC_X[3], eb.DISC_X[4], eb.DISC_X[5]), 1):
        out.append((f"oil_bearing_{k}", "oil_bearing", at(x, al.OIL)))
    out.append(("oil_bearing_6", "oil_bearing", at(X_WALL - 10, al.OIL)))
    lift = _fuel_lifts(ang["oil_pump"])
    for k, x in enumerate((FP.x1, FP.x2)):
        out += [(f"fuel_pump_{k + 1}", "fuel_pump", along((x, al.FUEL_FLANGE_Y - 0.1, OZ), (0, -1, 0))),
                (f"fuel_tappet_{k + 1}", "fuel_tappet", along((x, al.FUEL_FLANGE_Y - lift[k], OZ), (0, -1, 0)))]
    for c in range(1, 13):
        m = I.copy()
        m[:3, 3] = plug_place(c)
        out.append((f"spark_plug_{c}", "spark_plug", m))
    out += [("ring_gear", "ring_gear", at(0, a=ang["crank"]))]
    for n, q in al.PINION.items():
        a = _mate((0, 0), ST.ring_teeth, 0.0, q, ST.pinion_teeth)
        out.append((f"starter_pinion_{n}", "starter_pinion", at(PINION_X, q, a)))
    out += [("inertia_wheel", "inertia_wheel", at(INERTIA_WHEEL_X, (ST.inertia_y, ST.inertia_z))),
            ("starter_shaft", "starter_shaft", at(0, (OT.tube_y, OT.tube_z))),
            ("sprocket_crank", "sprocket_crank", at(ST.chain_x)),
            ("sprocket_shaft", "sprocket_shaft", at(ST.chain_x, (OT.tube_y, OT.tube_z))),
            ("starter_chain", "starter_chain", at(ST.chain_x))]
    for k, x in enumerate(FILTER_X, 1):
        m = I.copy()
        m[:3, 3] = (x, 0, FILTER_Z)
        out += [(f"air_filter_{k}", "air_filter", m), (f"air_filter_mesh_{k}", "air_filter_mesh", m)]
    return out


def _fuel_lifts(a: float) -> list[float]:
    """Lift of both tappets at the angle of the pump shaft."""
    e, r1 = FP.cam_lift + 3, FP.cam_base_radius - 3
    return [max(FP.cam_base_radius, e * sin(a + q) + r1) - FP.cam_base_radius for q in (0.0, pi)]


# part: (function, material, colour, built in place)
PARTS = {
    "fan_housing": (fan_housing, "alu", "housing", True),
    "fan_covers": (fan_covers, "alu", "cover", True),
    "fan_shaft": (fan_shaft, "steel", "steel", False),
    "fan_input_gear": (lambda: gear(FD.input_teeth, FD.shaft_radius + 0.05), "steel", "gear", False),
    "water_pump_drive_gear": (lambda: gear(FD.pump_drive_teeth, FD.shaft_radius + 0.05, PUMP_GEAR_W), "steel", "gear", False),
    "magneto_drive_gear": (lambda: gear(FD.magneto_drive_teeth, FD.shaft_radius + 0.05, 12), "steel", "gear", False),
    "magneto_idler": (lambda: gear(FD.magneto_idler_teeth, AXLE_R + 0.15, 12), "steel", "gear", False),
    "magneto_idler_axle": (lambda: small_axle(-9, 16), "steel", "steel", False),
    "magneto_gear": (magneto_gear, "steel", "gear", False),
    "magneto": (magneto, "alu", "electric", False),
    "spark_plug": (spark_plug, "steel", "electric", False),
    "ignition_hose_R": (lambda: ignition_hose("R"), "steel", "steel", True),
    "ignition_hose_L": (lambda: ignition_hose("L"), "steel", "steel", True),
    **{f"ignition_lead_{c}": (lambda c=c: ignition_lead(c), "rubber", "lead", True) for c in range(1, 13)},
    "centre_bevel": (centre_bevel, "steel", "gear", False),
    "side_bevel": (side_bevel, "steel", "gear", False),
    "clutch_lever": (clutch_lever, "steel", "steel", True),
    "water_pump_housing": (water_pump_housing, "alu", "water", True),
    "water_pump_shaft": (water_pump_shaft, "steel", "steel", False),
    "water_pump_gear": (lambda: gear(FD.pump_shaft_teeth, WP.shaft_radius + 0.05, PUMP_GEAR_W), "steel", "gear", False),
    "water_outlet_R": (lambda: water_outlet("left"), "alu", "water", True),
    "water_outlet_L": (lambda: water_outlet("right"), "alu", "water", True),
    "water_cross_pipe": (water_cross_pipe, "steel", "water", True),
    "suction_pipe": (suction_pipe, "steel", "water", True),
    "suction_hose": (suction_hose, "rubber", "rubber", True),
    "oil_pump_shaft": (oil_pump_shaft, "steel", "steel", False),
    "oil_pump_drive_gear": (lambda: gear(OP.gear_teeth, 10.05), "steel", "gear", False),
    "oil_pump_idler": (lambda: gear(OP.idler_teeth, AXLE_R + 0.15), "steel", "gear", False),
    "idler_axle": (lambda: small_axle(-6.5, X_CASE - 1 - X_CRANK_GEAR), "steel", "steel", False),
    "oil_pump_housing_front": (lambda: oil_pump_housing("front"), "iron", "oil", False),
    "oil_pump_housing_pressure": (lambda: oil_pump_housing("pressure"), "iron", "oil", False),
    "oil_pump_housing_rear": (lambda: oil_pump_housing("rear"), "iron", "oil", False),
    "oil_pump_gear_scavenge": (lambda: oil_pump_gear("front"), "steel", "gear", False),
    "oil_pump_gear_pressure": (lambda: oil_pump_gear("pressure"), "steel", "gear", False),
    "oil_bearing": (oil_bearing, "steel", "steel", False),
    "oil_suction_tube": (oil_suction_tube, "steel", "oil", True),
    "oil_cooler": (oil_cooler, "steel", "oil", True),
    "cooler_coil": (cooler_coil, "copper", "copper", True),
    "cooler_brackets": (cooler_brackets, "steel", "steel", True),
    "oil_filter": (oil_filter, "alu", "oil", True),
    "filter_element": (filter_element, "steel", "steel", True),
    "oil_pipes": (oil_pipes, "steel", "copper", True),
    "oil_tank": (oil_tank, "steel", "tank", True),
    "oil_filler": (oil_filler, "steel", "tank", True),
    "fuel_pump": (fuel_pump, "alu", "fuel", False),
    "fuel_tappet": (fuel_tappet, "steel", "steel", False),
    "fuel_pump_carrier": (fuel_pump_carrier, "alu", "housing", True),
    "generator": (generator, "steel", "electric", False),
    "generator_armature": (generator_armature, "steel", "copper", False),
    "generator_gear": (lambda: gear(GN.teeth, 14.05), "steel", "gear", False),
    "generator_idler": (lambda: gear(GN.idler_teeth, AXLE_R + 0.15), "steel", "gear", False),
    "generator_bracket": (generator_bracket, "steel", "steel", True),
    "ring_gear": (ring_gear, "steel", "gear", False),
    "starter_pinion": (starter_pinion, "steel", "gear", False),
    "electric_starter": (electric_starter, "steel", "electric", True),
    "inertia_starter": (inertia_starter, "alu", "electric", True),
    "inertia_wheel": (inertia_wheel, "steel", "steel", False),
    "starter_cradle": (starter_cradle, "steel", "steel", True),
    "starter_shaft": (starter_shaft, "steel", "steel", False),
    "sprocket_crank": (lambda: sprocket("crank"), "steel", "gear", False),
    "sprocket_shaft": (lambda: sprocket("shaft"), "steel", "gear", False),
    "starter_chain": (starter_chain, "steel", "steel", False),
    "chain_support": (chain_support, "steel", "housing", True),
    "air_filter": (air_filter, "steel", "filter", False),
    "air_filter_mesh": (filter_element_mesh, "mesh", "steel", False),
    "air_duct": (air_duct, "steel", "housing", True),
    "exhaust_shroud_R": (lambda: exhaust_shroud("left"), "steel", "shroud", True),
    "exhaust_shroud_L": (lambda: exhaust_shroud("right"), "steel", "shroud", True),
    "exhaust_elbow_R": (lambda: exhaust_elbow("left"), "iron", "exhaust", True),
    "exhaust_elbow_L": (lambda: exhaust_elbow("right"), "iron", "exhaust", True),
    "exhaust_link_R": (lambda: exhaust_link("left"), "steel", "exhaust", True),
    "exhaust_link_L": (lambda: exhaust_link("right"), "steel", "exhaust", True),
    "flywheel_ring": (flywheel_ring, "alu", "housing", True),
    "rear_carrier": (rear_carrier, "steel", "steel", True),
}
