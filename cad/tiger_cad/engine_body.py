"""Shapes of the Maybach HL 230 around its crank mechanism (Tiger 131).

Block, liners, main bearings, oil pan, cylinder heads and covers, camshafts,
valve train, timing gears, flywheel, damper, intake and exhaust manifolds.
Dimensions and their sources: params/engine_body.yaml. Kinematics of the
valve train: valvetrain.py.

Frames (mm)
  engine frame: see engine.py. Used by block, bearings, pan, gears, camshafts
    (origin moved to the shaft axis), flywheel, damper, intake manifold.
  bank frame (x, t, h): x = engine X, t = outwards from the V, h = up along
    the bore, origin on the deck. build123d X, Y, Z = x, t, h.
    Castings with a gear end are built for the left bank; the right-bank
    variant is the mirror image (t -> -t), so that every placement is a pure
    rotation. Valve-train parts are symmetric in x and the same on both
    banks: the right bank uses them turned by 180 deg about h.
"""
from __future__ import annotations

from math import atan2, cos, degrees, pi, radians, sin, sqrt, tan

import numpy as np
from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    Circle,
    Compound,
    Cone,
    Cylinder,
    Edge,
    Face,
    Helix,
    Location,
    Part,
    Plane,
    Polygon,
    Pos,
    RectangleRounded,
    RegularPolygon,
    Rot,
    SlotOverall,
    Solid,
    Sphere,
    Spline,
    Wire,
    extrude,
    loft,
    mirror,
    revolve,
    sweep,
)

from . import aux_layout as al
from . import engine as en
from . import valvetrain as vt
from .params import load

B = vt.B
BK, LN, BL, BE, PN, HD = (B[k] for k in ("bank", "liner", "block", "bearing", "pan", "head"))
VA, SP, CS, RK, GE = (B[k] for k in ("valve", "spring", "camshaft", "rocker", "gears"))
FW, DA, IN, EX = (B[k] for k in ("flywheel", "damper", "intake", "exhaust"))
PS = load("propshaft")["main_shaft"]                       # its flange is bolted to the flywheel

PITCH = en.EN.cylinder_pitch
BORE = en.EN.bore
CYL_X = [en.throw_x(i) for i in range(en.THROWS)]
DISC_X = [i * PITCH for i in range(en.THROWS + 1)]
X_END = DISC_X[-1]
MIN = (Align.CENTER, Align.CENTER, Align.MIN)

X_REAR = -BL.bearing_width / 2                   # flywheel-side face of the block
X_WALL = X_END + BL.bearing_width / 2          # damper-side face of the last main bearing
X_CASE = X_WALL + BL.case_length               # damper-side face of the gear case
X_CRANK_GEAR = X_END + GE.x_crank_plane
X_CAM_GEAR = X_END + GE.x_cam_plane

# room that the block leaves for the auxiliaries (engine_aux.py)
PUMP_POCKET_R = al.radius(al.FD.pump_shaft_teeth + 2) + 3     # driven gear of the water pump shaft
OIL_SHAFT_BORE = 24.0
SUCTION_Z = -156.0
RING_SEAT_R, RING_SEAT_W = 219.0, 22.0                        # starter ring on the flywheel


# ---------------------------------------------------------------- helpers --

def fuse(parts):
    parts = list(parts)
    out = parts[0]
    return out.fuse(*parts[1:]) if len(parts) > 1 else out


def solid(shape) -> Part:
    """One Part with merged faces out of whatever a boolean returned."""
    return Part(Compound(children=list(shape.solids())).wrapped)


def rod(p, d, r, length) -> Part:
    """Cylinder of radius r from point p along direction d."""
    return Plane(origin=tuple(p), z_dir=tuple(d)) * Cylinder(r, length, align=MIN)


def xrod(x0, x1, y, z, r) -> Part:
    return rod((x0, y, z), (1, 0, 0), r, x1 - x0)


def prism(points, x0, x1) -> Part:
    """Polygon given in the (Y, Z) plane, extruded from x0 to x1."""
    p = list(points)
    if sum(p[i - 1][0] * p[i][1] - p[i][0] * p[i - 1][1] for i in range(len(p))) < 0:
        p = p[::-1]                      # counter-clockwise, so that the extrusion runs along +X
    f = Plane((x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Polygon(*p, align=None)
    return extrude(f, x1 - x0)


def round_prism(points, x0, x1, radius: float, z_from: float) -> Part:
    """prism() with the corners above z_from rounded."""
    p = prism(points, x0, x1)
    edges = [e for e in p.edges().filter_by(Axis.X) if e.center().Z > z_from]
    return p.fillet(radius, edges)


def box(x0, x1, y0, y1, z0, z1) -> Part:
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def offset_poly(points, d):
    """Offset a simple polygon inwards by d (mitred corners)."""
    p = np.array(points, float)
    if sum(p[i - 1][0] * p[i][1] - p[i][0] * p[i - 1][1] for i in range(len(p))) < 0:
        p = p[::-1]
    out = []
    for i in range(len(p)):
        a, b, c = p[i - 1], p[i], p[(i + 1) % len(p)]
        u, v = (b - a) / np.linalg.norm(b - a), (c - b) / np.linalg.norm(c - b)
        n1, n2 = np.array([-u[1], u[0]]), np.array([-v[1], v[0]])
        out.append(tuple(b + d * (n1 + n2) / (1 + n1 @ n2)))
    return out


def th3(p, x=0.0):
    return (x, float(p[0]), float(p[1]))


# --------------------------------------------------------------- placement --

def bank_matrix(side: str, x: float = 0.0, p=(0.0, 0.0), same_part: bool = False) -> np.ndarray:
    """Matrix of a bank-frame part put at (x, t, h). same_part: the part is
    used on both banks (turned by 180 deg about h on the right bank);
    otherwise the right bank has its own mirrored variant."""
    t, h = vt.bank_vectors(side)
    m = np.eye(4)
    if side == "left":
        cols = ((1.0, 0, 0), t, h)
    elif same_part:
        cols = ((-1.0, 0, 0), t, h)
    else:
        cols = ((1.0, 0, 0), -t, h)
    for i, c in enumerate(cols):
        m[:3, i] = c
    m[:3, 3] = vt.to_engine(side, x, p)
    return m


def to_bank(side: str, yz) -> np.ndarray:
    """(t, h) of an engine point (y, z)."""
    t, h = vt.bank_vectors(side)
    v = np.array([0.0, yz[0], yz[1]])
    return np.array([v @ t, v @ h - BK.deck_height])


def spin(m: np.ndarray, angle: float) -> np.ndarray:
    """m followed (on the part side) by a rotation of angle rad about local X."""
    r = np.eye(4)
    c, s = cos(angle), sin(angle)
    r[1, 1], r[1, 2], r[2, 1], r[2, 2] = c, -s, s, c
    return m @ r


def variant(part: Part, side: str) -> Part:
    return part if side == "left" else mirror(part, about=Plane.XZ)


# ---------------------------------------------------- liner, bearings, pan --

def liner() -> Part:
    """Wet liner, bank frame, top on the deck."""
    length = BK.deck_height - LN.bottom_height
    r = BORE / 2
    out = Pos(0, 0, -length) * Cylinder(r + LN.wall, length, align=MIN)
    out += Pos(0, 0, -LN.collar_height) * Cylinder(LN.collar_od / 2, LN.collar_height, align=MIN)
    return out - Pos(0, 0, -length - 1) * Cylinder(r, length + 2, align=MIN)


def main_bearing() -> Part:
    """Outer ring and rollers; the rollers run on the crank disc. Axis = X."""
    r_in = en.CR.disc_diameter / 2 + 0.05
    w, d = BL.bearing_width - 0.4, BE.roller_diameter
    ring = xrod(-w / 2, w / 2, 0, 0, BL.tunnel_bore / 2 - 0.02) - xrod(-w, w, 0, 0, r_in + d)
    lip = xrod(-w / 2, w / 2, 0, 0, r_in + d + 1) - xrod(-w, w, 0, 0, r_in + d - 4)
    lip -= box(-BE.roller_length / 2 - 0.5, BE.roller_length / 2 + 0.5, -200, 200, -200, 200)
    ring = solid(ring + lip)
    n = int(BE.roller_count)
    rollers = [xrod(-BE.roller_length / 2, BE.roller_length / 2, (r_in + d / 2) * cos(2 * pi * k / n),
                    (r_in + d / 2) * sin(2 * pi * k / n), d / 2 - 0.02) for k in range(n)]
    return Part(Compound(children=[*ring.solids(), *[s for r in rollers for s in r.solids()]]).wrapped)


def oil_pan() -> Part:
    z, d, w = BL.bottom_z, PN.depth, PN.wall
    f = BL.pan_flange_half
    y0, y1 = -(BL.gallery_bulge + 12), f
    x0, x1 = X_REAR, X_CASE
    p = box(x0, x1, y0, y1, z - 8, z)
    p += box(x0 + 22, x1 - 22, y0 + 22, y1 - 22, z - d, z)
    p -= box(x0 + 22 + w, x1 - 22 - w, y0 + 22 + w, y1 - 22 - w, z - d + w, z + 1)
    return solid(p)


# -------------------------------------------------------------------- block --

def _bank_poly(points, side):
    """Bank (t, s) points, s = distance from the crank axis, to engine (y, z)."""
    t, h = vt.bank_vectors(side)
    return [tuple((a * t + s * h)[1:]) for a, s in points]


def block_outline() -> list[tuple[float, float]]:
    """Outer section of the block in the engine (y, z) plane, clockwise from
    the inner deck corner of the left bank."""
    D, ti, to = BK.deck_height, BK.deck_inner, BK.deck_outer
    r = BORE / 2 + LN.wall
    tw = r + 8 + BL.wall
    bankpts = [(-ti, D), (to, D), (to, D - 20), (tw, D - 32), (tw, 262)]
    left = _bank_poly(bankpts, "left")
    right = _bank_poly(bankpts, "right")
    W, zb = BL.half_width, BL.bottom_z
    f, g = BL.pan_flange_half, BL.gallery_bulge
    ztop = left[0][1]
    lower_l = [(W, 117), (W, zb + 14), (f, zb + 14), (f, zb)]
    lower_r = [(-(g + 12), zb), (-(g + 12), zb + 14), (-g, zb + 14), (-g, -30), (-W - 26, 117)]
    return [(left[0][0], ztop), *left[1:], *lower_l, *lower_r, *right[1:][::-1], (right[0][0], ztop)]


def _crankcase_poly(inset: float):
    W, zb, g = BL.half_width, BL.bottom_z, BL.gallery_bulge
    return [(W - inset, zb - 1), (W - inset, 117 - inset), (120, 117 + 40 - inset),
            (-120, 117 + 40 - inset), (-W + 24 + inset, 117 - inset), (-W + 24 + inset, zb - 1)]


def block() -> Part:
    """Cylinder block and crankcase, one casting. Engine frame."""
    D, w = BK.deck_height, BL.wall
    x0, x1 = X_REAR, X_CASE
    body = prism(block_outline(), x0, x1)

    r_l = BORE / 2 + LN.wall
    cuts = []
    # --- V between the banks: water chamber under the top plate, open space below
    zt, zf = BL.valley_top_z, BL.valley_floor_z
    th, hh = vt.bank_vectors("left")
    def valley_y(z, extra=0.0):
        # inner face of the V wall (t = -(r_l + 5 + wall)) at height z
        t = -(r_l + 4 + w + extra)
        s = (z - t * th[2]) / hh[2]
        return t * th[1] + s * hh[1]
    ya, yb = valley_y(zt - w), valley_y(zf + w)
    x_pocket = al.FD.pump_gear_x - 8
    cuts.append(prism([(ya, zt - w), (-ya, zt - w), (-yb, zf + w), (yb, zf + w)],
                      x0 + w, x_pocket - w))
    cuts.append(xrod(x_pocket, x_pocket + 16, *al.PUMP, PUMP_POCKET_R))
    for y in (-42, 42):                                   # delivery ports of the water pump
        cuts.append(xrod(x0 - 1, x0 + w + 1, y, zt - w - 22, 16))
    yc, yd = valley_y(zf), valley_y(230)
    cuts.append(prism([(yc, zf), (-yc, zf), (-yd, 230), (yd, 230)], x0 + w, X_WALL - w))

    # --- crank chambers between the bearing webs, open to the pan
    for i in range(en.THROWS):
        a = DISC_X[i] + BL.web / 2
        b = DISC_X[i + 1] - BL.web / 2
        cuts.append(prism(_crankcase_poly(w), a, b))
        cuts.append(xrod(a, b, 0, 0, BL.tunnel_bore / 2 + 12))
    # gear case at the damper end: room for the gears, open at the top
    outline = offset_poly(block_outline(), w)
    outline = [(y, z if z > BL.bottom_z + 30 else BL.bottom_z - 1) for y, z in outline]
    case = prism(outline, X_WALL - 4, X_CASE - w)
    cuts.append(case)
    # generator drive on the oil cooler side of the gear case
    for q, teeth in ((al.GEN_IDLER, al.GN.idler_teeth), (al.GEN, al.GN.teeth)):
        rq = al.radius(teeth + 2) + 4
        body += xrod(X_WALL - 4 - w, X_CASE, *q, rq + w)
        cuts.append(xrod(X_WALL - 4, X_CASE - w, *q, rq))
    cuts.append(xrod(X_WALL - 5 - w, X_WALL, *al.GEN, 42))         # spigot of the generator
    # bays of the oil pumps, open to the pan, and the bores of their shaft
    oy, oz = al.OIL
    for i in range(en.THROWS):
        cuts.append(box(DISC_X[i] + BL.web / 2, DISC_X[i + 1] - BL.web / 2, -BL.gallery_bulge + w, -150,
                        BL.bottom_z - 1, -45))
    cuts.append(xrod(x0 + w, X_WALL, oy, oz, OIL_SHAFT_BORE))
    for x in (al.FP.x1, al.FP.x2):                                  # tappets of the fuel pumps
        cuts.append(rod((x, oy, oz), (0, -1, 0), 11, 100))
    # suction pipe from the oil tank to the pressure pump
    cuts.append(rod((al.OP.pressure_x, 150, SUCTION_Z), (0, 1, 0), 13, 90))
    wheel_r = GE.module_crank * (GE.idler_teeth + 2) / 2 + 4
    cuts.append(xrod(X_WALL - 4, X_CASE - w, 0, idler_axis()[1], wheel_r))
    idler_r = GE.module_cam * (GE.cam_idler_teeth + 2) / 2 + 4
    for side in ("left", "right"):
        t, h = vt.bank_vectors(side)
        c = cam_idler_axis(side)
        deck = Plane(origin=(0, *(BK.deck_height * h)[1:]), x_dir=(1, 0, 0), z_dir=tuple(h))
        under = deck * box(X_WALL - 20, X_CASE + 1, -200, 200, -400, 0)
        body += xrod(X_WALL - 4 - w, X_CASE, *c, idler_r + w) & under
        cuts.append(xrod(X_WALL - 4, X_CASE - w, *c, idler_r))

    # --- water jackets and liner seats
    for side in ("left", "right"):
        t, h = vt.bank_vectors(side)
        pl = lambda x, s: Plane(origin=(x, *(s * h)[1:]), x_dir=(1, 0, 0), z_dir=tuple(h))
        jx0, jx1 = CYL_X[0] - r_l - 9, CYL_X[-1] + r_l + 9
        s0, s1 = LN.bottom_height + 62, D - 16
        slab = pl((jx0 + jx1) / 2, s0) * Box(jx1 - jx0, 2 * (r_l + 8) - 4, s1 - s0, align=MIN)
        # keep metal round the head bolts, between the cylinders
        for xb in DISC_X[1:-1]:
            for tb in (-1, 1):
                q = np.array([xb, 0, 0]) + tb * BL.bolt_t * t + (D - 70) * h
                slab -= rod(q, h, 15, 80)
        cuts.append(slab)
        for x in CYL_X:
            cuts.append(pl(x, 60) * Cylinder(r_l + 0.05, D - 60 + 1, align=MIN))
            cuts.append(pl(x, D - LN.collar_height) * Cylinder(LN.collar_od / 2 + 0.05, 20, align=MIN))
            # opening for the rods and the piston skirt below the liner
            cuts.append(pl(x, 60) * Cylinder(r_l - 0.5, LN.bottom_height - 60, align=MIN))
        for xb in DISC_X:
            for tb in (-1, 1):
                q = np.array([xb, 0, 0]) + tb * BL.bolt_t * t + (D - 42) * h
                cuts.append(rod(q, h, BL.bolt_diameter / 2 - 0.0, 60))
    # --- oil galleries on the oil cooler side
    for z in (88, 38, -7):
        cuts.append(xrod(x0 - 1, X_WALL + 1, -BL.gallery_y - 14, z, BL.gallery_bore / 2))
    body = body.cut(*cuts)

    # --- rings that carry the main bearings
    rings = []
    for x in DISC_X:
        hw = BL.bearing_width / 2
        rings.append(xrod(max(x - hw, x0), min(x + hw, X_WALL), 0, 0, BL.tunnel_ring_od / 2))
    # bosses for the large idler axle
    iy, iz = idler_axis()
    rings.append(xrod(X_WALL - 90, X_WALL + 2, iy, iz, 36))
    rings.append(xrod(X_CASE - 15, X_CASE + 12, iy, iz, 34))
    # bosses for the camshaft idlers
    for side in ("left", "right"):
        c = cam_idler_axis(side)
        rings.append(xrod(X_WALL - 14, X_CAM_GEAR - GE.width / 2 - 4, c[0], c[1], 30))
    # boss in the outer wall for the axle of the generator idler
    rings.append(xrod(X_CASE - 24, X_CASE, *al.GEN_IDLER, 22))
    body = body.fuse(*rings)
    bores = [xrod(X_CASE - 30, X_CASE + 1, *al.GEN_IDLER, al.radius(8)),
             xrod(x0 - 1, X_CASE + 20, 0, 0, BL.tunnel_bore / 2),
             xrod(X_WALL - 100, X_CASE + 20, iy, iz, AXLE_R)]
    for side in ("left", "right"):
        c = cam_idler_axis(side)
        bores.append(xrod(X_WALL - 38, X_CAM_GEAR + 20, c[0], c[1], 14))
        t, h = vt.bank_vectors(side)
        for tb in (-1, 1):
            bores.append(rod(np.array([X_END, 0, 0]) + tb * BL.bolt_t * t + (D - 42) * h, h, BL.bolt_diameter / 2, 60))
        # keep the rings clear of the liners' lower ends
        for x in CYL_X:
            bores.append(Plane(origin=(x, *(60 * h)[1:]), x_dir=(1, 0, 0), z_dir=tuple(h))
                         * Cylinder(r_l - 0.5, LN.bottom_height - 60, align=MIN))
    body = body.cut(*bores)
    # arm in the outer wall for the axle of the oil pump idler
    arm = xrod(X_CASE - 24, X_CASE, *al.OIL_IDLER, 22) - xrod(X_CASE - 30, X_CASE + 1, *al.OIL_IDLER, al.radius(8))
    return solid(body + arm)


# ------------------------------------------------------------------- gears --

AXLE_R = 19.0


def idler_axis() -> tuple[float, float]:
    """(y, z) of the large idler axle: on the centre line, at the centre
    distance given by the teeth."""
    return 0.0, GE.module_crank * (GE.crank_teeth + GE.idler_teeth) / 2


def cam_axis(side: str) -> np.ndarray:
    return vt.to_engine(side, 0.0, (CS.t, CS.h))[1:]


def cam_idler_axis(side: str) -> np.ndarray:
    """(y, z) of the camshaft idler: in mesh with the second ring of the large
    idler and with the camshaft gear, on the outer, lower side."""
    o, c = np.array(idler_axis()), cam_axis(side)
    m = GE.module_cam
    r1 = m * (GE.idler_cam_teeth + GE.cam_idler_teeth) / 2
    r2 = m * (GE.cam_teeth + GE.cam_idler_teeth) / 2
    d = c - o
    L = float(np.linalg.norm(d))
    a = (r1 ** 2 - r2 ** 2 + L ** 2) / (2 * L)
    q = sqrt(r1 ** 2 - a ** 2)
    n = np.array([d[1], -d[0]]) / L
    cand = [o + a * d / L + k * q * n for k in (-1, 1)]
    return min(cand, key=lambda p: p[1])


def gear_blank(teeth: int, module: float, width: float, bore: float) -> Part:
    """External involute spur gear, axis = X, centred on x = 0, one tooth
    centred on +Z."""
    z, m = int(teeth), module
    al = radians(GE.pressure_angle)
    rp, rb = m * z / 2, m * z / 2 * cos(al)
    ra, rf = rp + m, rp - 1.25 * m
    inv = lambda a: tan(a) - a
    half = pi / (2 * z) - GE.backlash / 2 / (2 * rp)
    pts = []
    n = 5
    for k in range(z):
        c = 2 * pi * k / z
        flank = []
        for r in np.linspace(max(rb, rf), ra, n):
            phi = np.arccos(min(1.0, rb / r))
            flank.append((r, half + inv(al) - inv(phi)))
        if rb > rf:
            flank.insert(0, (rf, flank[0][1]))
        prof = [(r, c - a) for r, a in flank] + [(r, c + a) for r, a in flank[::-1]]
        pts += [(r * sin(a), r * cos(a)) for r, a in prof]
    g = prism(pts, -width / 2, width / 2)
    return g - xrod(-width, width, 0, 0, bore)


def crank_gear() -> Part:
    g = gear_blank(GE.crank_teeth, GE.module_crank, GE.width, GE.crank_bore / 2)
    return solid(g)


def large_idler() -> Part:
    """Two toothed rings on one wheel, x = 0 in the plane of the crank gear."""
    dx = X_CAM_GEAR - X_CRANK_GEAR
    m = GE.module_crank
    w = GE.width
    r_web = m * GE.idler_cam_teeth / 2 - 14
    a = gear_blank(GE.idler_teeth, m, w, m * GE.idler_teeth / 2 - 16)
    b = gear_blank(GE.idler_cam_teeth, GE.module_cam, w, r_web)
    web = xrod(-w / 2 + 1.5, -w / 2 + 9, 0, 0, m * GE.idler_teeth / 2 - 15)
    web += xrod(dx - w / 2, -w / 2 + 2, 0, 0, r_web + 1) - xrod(dx - w, dx + w, 0, 0, r_web - 8)
    hub = xrod(dx - 4, 18, 0, 0, 46)
    p = a.fuse(Pos(dx, 0, 0) * b, web, hub)
    p = p.cut(xrod(-60, 60, 0, 0, 36),
              *[xrod(-60, 60, 118 * cos(2 * pi * k / 10), 118 * sin(2 * pi * k / 10), 20)
                for k in range(10)])
    return solid(p)


def large_idler_axle() -> Part:
    """Axle (Zwischenradbolzen) with the taper roller bearings as one sleeve."""
    dx = X_CAM_GEAR - X_CRANK_GEAR
    a = xrod(X_WALL - 90 - X_CRANK_GEAR, X_CASE + 12 - X_CRANK_GEAR, 0, 0, AXLE_R - 0.05)
    a += xrod(dx - 4, 18, 0, 0, 35.95)
    a += Pos(X_CASE + 12 - X_CRANK_GEAR, 0, 0) * (Plane.YZ * extrude(RegularPolygon(27, 6), 14))
    return solid(a)


def cam_idler() -> Part:
    g = gear_blank(GE.cam_idler_teeth, GE.module_cam, GE.width, 28)
    g += xrod(-GE.width / 2, GE.width / 2, 0, 0, 27.9) - xrod(-20, 20, 0, 0, 20)
    pin = xrod(-GE.width / 2 - 3, GE.width / 2 + 3, 0, 0, 19.9) + xrod(-42, 0, 0, 0, 13.9)
    return Part(Compound(children=[*solid(g).solids(), *solid(pin).solids()]).wrapped)


def cam_gear() -> Part:
    """Camshaft gear with four lightening holes, bolted to the shaft flange."""
    w = GE.width
    r = GE.module_cam * GE.cam_teeth / 2
    g = gear_blank(GE.cam_teeth, GE.module_cam, w, 23.05)
    ring = xrod(2, 20, 0, 0, r - 16) - xrod(0, 21, 0, 0, 40)
    holes = [xrod(-20, 20, 62 * cos(pi / 4 + k * pi / 2), 62 * sin(pi / 4 + k * pi / 2), 14) for k in range(4)]
    bolts = [xrod(w / 2 - 0.5, w / 2 + 6, 29.5 * cos(k * pi / 3), 29.5 * sin(k * pi / 3), 5) for k in range(6)]
    return solid(g.cut(ring, *holes).fuse(*bolts))


# --------------------------------------------------------------- camshaft --

def camshaft(side: str) -> Part:
    """Camshaft of one bank at crank angle 0. Axes parallel to the engine
    frame, origin on the shaft axis, x = engine X."""
    x0 = DISC_X[0] - RK.pedestal_width / 2 - 6
    x1 = X_CAM_GEAR - GE.width / 2 - 8
    parts = [xrod(x0, x1 + 2, 0, 0, CS.shaft_diameter / 2)]
    for x in DISC_X:
        parts.append(xrod(x - RK.pedestal_width / 2 - 1, x + RK.pedestal_width / 2 + 1, 0, 0,
                          CS.journal_diameter / 2))
    parts.append(xrod(x1, X_CAM_GEAR - GE.width / 2, 0, 0, 36))            # gear flange
    parts.append(xrod(X_CAM_GEAR - GE.width / 2 - 1, X_CAM_GEAR + GE.width / 2 + 1, 0, 0, 23))
    sx = 1 if side == "left" else -1
    for i, x in enumerate(CYL_X):
        cyl = en.cylinder_of(i, side)
        for kind in ("intake", "exhaust"):
            prof = vt.cam_profile(kind, cyl)[::4]
            area = float(np.sum(np.roll(prof[:, 0], 1) * prof[:, 1] - prof[:, 0] * np.roll(prof[:, 1], 1)))
            prof = prof if area > 0 else prof[::-1]     # face normal along +X
            xc = x + sx * vt.geo(kind).x_rocker
            pl = Plane((xc - CS.lobe_width / 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
            edge = Edge.make_spline([(float(a), float(b)) for a, b in prof], periodic=True)
            parts.append(extrude(pl * Face(Wire([edge])), CS.lobe_width))
    return solid(fuse(parts) - xrod(x0 - 1, X_CAM_GEAR - 20, 0, 0, 8))


# ------------------------------------------------------------- valve train --

def _spring_seat(kind: str) -> np.ndarray:
    """(t, h) of the spring seat: installed length below the retainer."""
    g = vt.geo(kind)
    return np.array(g.tip) - (RETAINER_DROP + SP.outer_closed) * np.array(g.axis)


RETAINER_DROP = 7.0   # stem tip to the spring face of the retainer
FACE_MARGIN = 2.0     # cylindrical edge of the valve head


def valve(kind: str) -> Part:
    """Valve, origin at the centre of the face, +Z along the stem."""
    g = vt.geo(kind)
    R, s, L = g.head / 2, g.stem / 2, g.length
    w = VA.seat_width * sin(radians(VA.seat_angle))
    z1 = FACE_MARGIN + w
    pts = [(0, 0), (R, 0), (R, FACE_MARGIN), (R - w, z1), (R * 0.62, z1 + 4), (R * 0.36, z1 + 10),
           (s, z1 + 20), (s, L), (0, L)]
    f = Plane.XZ * Polygon(*pts, align=None)
    v = revolve(f, Axis.Z)
    if kind == "exhaust":   # hollow, salt-cooled
        v -= Pos(0, 0, 14) * Cylinder(s - 3, L - 40, align=MIN)
    return solid(v)


def valve_guide(kind: str) -> Part:
    """Guide, same frame as the valve."""
    g = vt.geo(kind)
    od = getattr(VA, f"guide_od_{kind}")
    a, b = guide_span(kind)
    return Pos(0, 0, a) * (Cylinder(od / 2 - 0.02, b - a, align=MIN)
                           - Cylinder(g.stem / 2 + 0.04, b - a, align=MIN))


def guide_span(kind: str) -> tuple[float, float]:
    top = vt.geo(kind).length - RETAINER_DROP - SP.outer_closed + 8
    return (46.0, top) if kind == "intake" else (40.0, top)


def spring(which: str) -> Part:
    """Valve spring at its closed length, origin on the seat, axis = Z."""
    g = lambda k: getattr(SP, f"{which}_{k}")
    d, D, n, L = g("wire"), g("mean_diameter"), g("turns"), g("closed")
    path = Helix(pitch=(L - d) / n, height=L - d, radius=D / 2)
    pl = Plane(origin=path @ 0, z_dir=path % 0)
    s = sweep(pl * Circle(d / 2 - 0.02), path=path, is_frenet=True)
    return solid(Pos(0, 0, d / 2) * s)


def retainer(kind: str) -> Part:
    """Spring retainer with the split cones, origin at the stem tip, +Z up."""
    s = vt.geo(kind).stem / 2
    R = SP.retainer_od / 2
    p = Pos(0, 0, -RETAINER_DROP) * Cylinder(R, 4, align=MIN)
    p += Pos(0, 0, -RETAINER_DROP - 3) * Cylinder(SP.inner_mean_diameter / 2 - SP.inner_wire / 2 - 0.3, 8.5, align=MIN)
    return p - Pos(0, 0, -40) * Cylinder(s, 80, align=MIN)


def rocker(kind: str) -> Part:
    """Rocker, valve closed. Origin on the shaft axis in the plane of the
    cylinder, axes = bank frame."""
    g = vt.geo(kind)
    pv = np.array([RK.shaft_t, RK.shaft_h])
    x0 = g.x_rocker
    ro = np.array(g.roller) - pv
    pad = vt._pad_centre(g) - pv
    hw = RK.hub_width / 2
    hub = xrod(x0 - hw, x0 + hw, 0, 0, RK.hub_od / 2)
    # --- fork for the roller
    parts = [hub]
    lw = CS.lobe_width / 2 + 0.8
    e = ro / np.linalg.norm(ro)
    n = np.array([-e[1], e[0]])
    for sgn in (-1, 1):
        a, b = sorted((x0 + sgn * lw, x0 + sgn * (lw + 6)))
        poly = [tuple(q) for q in (20 * n, ro + 11 * n, ro - 11 * n, -20 * n)]
        parts += [prism(poly, a, b), xrod(a, b, *ro, 11)]
    # --- curved arm to the valve, from the hub plane x0 to the plane of the valve
    k = pad / np.linalg.norm(pad)
    up = np.array([-k[1], k[0]])
    if up @ np.array(g.axis) < 0:
        up = -up
    L = float(np.linalg.norm(pad))
    secs = []
    for f, bulge, hgt, wid in ((0.0, 4, 34, 24), (0.35, 13, 30, 18), (0.7, 11, 24, 15),
                               (1.0, 0, 2 * RK.pad_radius - 2, 18)):
        c = f * pad + bulge * up
        x = x0 * (1 - f) ** 1.2 if f < 1 else 0.0
        d = (pad + (0 if f < 0.5 else -14) * up)
        d = d / np.linalg.norm(d)
        pl = Plane(origin=(x, *c), x_dir=(1, 0, 0), z_dir=(0, *d))
        secs.append(pl * RectangleRounded(wid, hgt, 3))
    arm = loft(secs, ruled=False)
    parts.append(arm)
    parts.append(xrod(-9, 9, *pad, RK.pad_radius))
    p = fuse(parts)
    p = p.cut(xrod(x0 - hw - 1, x0 + hw + 1, *(np.array([0, 0])), RK.bush_od / 2),
              xrod(x0 - lw, x0 + lw, *ro, RK.roller_diameter / 2 + 1.5),
              xrod(x0 - 30, x0 + 30, *ro, 6))
    return solid(p)


def rocker_bush() -> Part:
    """Eccentric bush for the valve clearance, with its adjusting segment.
    Origin on the shaft axis, centred on the hub (x = 0)."""
    hw = RK.hub_width / 2
    b = xrod(-hw, hw, 0, 0, RK.bush_od / 2 - 0.02)
    return b - xrod(-hw - 1, hw + 1, 0, 0, RK.shaft_diameter / 2 + 0.02)


def rocker_roller() -> Part:
    """Roller with its pin, axis = X, centred."""
    w = CS.lobe_width / 2
    r = xrod(-w, w, 0, 0, RK.roller_diameter / 2)
    return solid(r + xrod(-w - 6.5, w + 6.5, 0, 0, 5.98))


def rocker_shaft() -> Part:
    """One shaft per bank, x = engine X, origin on its axis."""
    a, b = DISC_X[0] - RK.pedestal_width / 2 - 3, DISC_X[-1] + RK.pedestal_width / 2 + 3
    return xrod(a, b, 0, 0, RK.shaft_diameter / 2) - xrod(a - 1, b + 1, 0, 0, RK.shaft_bore / 2)


def pedestal() -> Part:
    """Split bearing block for the camshaft and the rocker shaft (7 per bank).
    Bank frame, x = 0 in its middle, foot on the floor of the valve chamber."""
    w = RK.pedestal_width / 2
    c, r = np.array([CS.t, CS.h]), np.array([RK.shaft_t, RK.shaft_h])
    z0 = HD.floor
    rc = CS.journal_diameter / 2 + 4 + 9
    foot = BL.bolt_t - 16                              # clear of the head bolts
    p = prism([(c[0] - rc, z0), (foot, z0), (foot, z0 + 16), (c[0] + rc, c[1]), (r[0] + 24, r[1]),
               (r[0] - 24, r[1]), (c[0] - rc, c[1])], -w, w)
    p += xrod(-w, w, *c, rc)
    p += xrod(-w, w, *r, 24)
    p = p.cut(xrod(-w - 1, w + 1, *c, CS.journal_diameter / 2 + CS.bearing_clearance / 2),
              xrod(-w - 1, w + 1, *r, RK.shaft_diameter / 2 + 0.02))
    # joint of the two halves, through the camshaft axis
    return Part(Compound(children=[*p.cut(box(-w - 1, w + 1, -200, 200, c[1] - 0.05, c[1] + 0.05)).solids()]).wrapped)


# ------------------------------------------------------------------- head --

def dome_solid(extra: float = 0.0) -> Part:
    """Combustion chamber roof: spherical cap over the bore, above the deck."""
    a, h = HD.chamber_diameter / 2, HD.dome_height
    R = (a * a + h * h) / (2 * h)
    s = Pos(0, 0, h - R) * Sphere(R + extra)
    return s & Cylinder(a + extra + 5, h + extra + 1, align=MIN)


def valve_pocket(kind: str, extra: float = 0.0) -> Part:
    """Space swept in the roof by the valve head, down to the deck."""
    g = vt.geo(kind)
    u = np.array(g.axis)
    top = np.array(g.face) + (FACE_MARGIN + 0.2) * u
    r = g.head / 2 + 1.5 + extra
    c = rod(th3(top), th3(-u), r, 70)
    return c & box(-100, 100, -HD.chamber_diameter / 2 - extra, HD.chamber_diameter / 2 + extra, 0, 100)


def chamber() -> Part:
    """Combustion space above the deck, valve heads not subtracted."""
    c = dome_solid() + valve_pocket("intake") + valve_pocket("exhaust")
    return solid(c & Cylinder(HD.chamber_diameter / 2, 100, align=MIN))


def _flange_plane(kind: str, off: float = 0.0) -> Plane:
    a = radians(getattr(HD, f"{kind}_flange_tilt"))
    n = np.array([-cos(a), sin(a) * -1]) if kind == "intake" else np.array([cos(a), -sin(a)])
    c = np.array([getattr(HD, f"{kind}_flange_t"), getattr(HD, f"{kind}_flange_h")]) + off * n
    return Plane(origin=th3(c), x_dir=(1, 0, 0), z_dir=th3(n))


def port_section(kind: str, extra: float = 0.0):
    w, h = getattr(HD, f"{kind}_port_width") + 2 * extra, getattr(HD, f"{kind}_port_height") + 2 * extra
    return SlotOverall(w, h) if kind == "intake" else RectangleRounded(w, h, 9 + extra)


def seat_cone(kind: str, extra: float = 0.0) -> Part:
    """Conical valve seat, parallel to the cone of the valve."""
    g = vt.geo(kind)
    u = np.array(g.axis)
    p = np.array(g.face) + (FACE_MARGIN - 0.03) * u
    r = g.head / 2 + extra
    return Plane(origin=th3(p), z_dir=th3(u)) * Cone(
        r, r - VA.seat_width, VA.seat_width * tan(radians(VA.seat_angle)), align=MIN)


def port(kind: str, extra: float = 0.0) -> Part:
    """Port from the valve seat to the manifold face."""
    g = vt.geo(kind)
    u = np.array(g.axis)
    seat = np.array(g.face) + (FACE_MARGIN + 1.0) * u
    r = g.head / 2 - VA.seat_width + extra
    bowl_len = 20.0
    c = rod(th3(seat), th3(u), r, bowl_len + 4 + extra)
    c += seat_cone(kind, extra)
    e = seat + (bowl_len * 0.55) * u
    fp = _flange_plane(kind)
    d = np.array([fp.origin.Y, fp.origin.Z]) - e
    d = d / np.linalg.norm(d)
    start = e - 0.0 * d
    n = d if kind == "exhaust" else d
    s1 = Plane(origin=th3(start), x_dir=(1, 0, 0), z_dir=th3(n)) * RectangleRounded(
        2 * r * 0.98, min(2 * r, getattr(HD, f"{kind}_port_height") + 2 * extra), 8)
    s2 = _flange_plane(kind) * port_section(kind, extra)
    duct = loft([s1, s2], ruled=True)
    tail = extrude(s2, 3)
    return solid(c.fuse(duct, tail))


def head_outline() -> list[tuple[float, float]]:
    ti, to, hg = -BK.deck_inner, BK.deck_outer, HD.gasket_plane
    a, b = radians(HD.intake_flange_tilt), radians(HD.exhaust_flange_tilt)
    fi = lambda h: HD.intake_flange_t - (h - HD.intake_flange_h) * tan(a)
    fe = lambda h: HD.exhaust_flange_t + (h - HD.exhaust_flange_h) * tan(b)
    return [(fi(4), 0), (to, 0), (fe(4), 4), (fe(58), 58), (HD.cover_outer_t, hg - 10), (HD.cover_outer_t, hg),
            (HD.cover_inner_t, hg), (HD.cover_inner_t, 72), (fi(70), 70), (fi(4), 4)]


def plug_axis() -> tuple[np.ndarray, np.ndarray]:
    """(point on the chamber roof, direction) of the spark plug: straight up in
    the engine frame, 30 deg towards the V in the bank frame."""
    a, h = HD.chamber_diameter / 2, HD.dome_height
    R = (a * a + h * h) / (2 * h)
    z = h - R + sqrt(R * R - HD.plug_x ** 2 - HD.plug_t ** 2)
    b = radians(en.EN.bank_angle / 2)
    return np.array([HD.plug_x, HD.plug_t, z]), np.array([0.0, -sin(b), cos(b)])


GEAR_BULGE = (X_CAM_GEAR - GE.width / 2 - 14, X_CAM_GEAR + GE.width / 2 + 13)


def head_x() -> tuple[float, float]:
    return X_REAR - 2.0, X_CASE


def _gear_bulge_poly(grow: float = 0.0, top: float = 235.0):
    r = GE.module_cam * (GE.cam_teeth + 2) / 2 + 5 + grow
    return CS.t, CS.h, r


def head(side: str = "left") -> Part:
    """Cylinder head for six cylinders with ports, water jacket, valve chamber
    and the slot for the camshaft gear. Bank frame."""
    w, fl, hg = HD.wall, HD.floor, HD.gasket_plane
    x0, x1 = head_x()
    body = prism(head_outline(), x0, x1)
    bt, bh, br = _gear_bulge_poly()
    bulge = xrod(GEAR_BULGE[0], x1, bt, bh, br + w) & box(-1e3, 2e3, 60, 400, 0, hg)
    body = body.fuse(bulge)

    # --- valve chamber above the floor
    body = body.cut(box(x0 + w, x1 - w, HD.cover_inner_t + w, HD.cover_outer_t - w, fl, hg + 1))

    # --- water jacket: a box round ports, chambers, bolts, guides and plugs
    jacket = box(x0 + w, GEAR_BULGE[0] - 12, -BK.deck_inner + w + 2, BK.deck_outer - w, 9, fl - 9)
    keep, solids_up, holes = [], [], []
    p0, pd = plug_axis()
    for x in CYL_X:
        xp = x + (HD.plug_x if side == "left" else -HD.plug_x)
        q = np.array([xp, p0[1], p0[2]])
        plug_boss = rod(q, pd, 16, 90)
        plug_wall = rod(q, pd, 9.5, 14).fuse(rod(q + 12 * pd, pd, 15, 78))
        keep.append(Pos(x, 0, 0) * dome_solid(w))
        for kind in ("intake", "exhaust"):
            g = vt.geo(kind)
            u = np.array(g.axis)
            keep.append(Pos(x, 0, 0) * port(kind, 6.0))
            seat = _spring_seat(kind)
            boss = rod(th3(seat - 40 * u, x), th3(u), 25, 40)
            keep.append(boss)
            solids_up.append(boss & box(x - 60, x + 60, HD.cover_inner_t + 1, HD.cover_outer_t - 1, fl - 12, 200))
            holes.append(Pos(x, 0, 0) * port(kind) - plug_wall)     # the port bends round the plug
            holes.append(Pos(x, 0, 0) * valve_pocket(kind))
            holes.append(Pos(x, 0, 0) * seat_cone(kind))
            a, b = guide_span(kind)
            f = np.array(g.face)
            holes.append(rod(th3(f + 20 * u, x), th3(u), getattr(VA, f"guide_od_{kind}") / 2, 200))
            # the springs and the retainer stand free above their seat
            holes.append(rod(th3(seat, x), th3(u), 24.5, 60))
        keep.append(plug_boss)
        holes.append(rod(q - 8 * pd, pd, 7, 60))
        holes.append(rod(q + 14 * pd, pd, HD.plug_tube_od / 2, 200))
        holes.append(Pos(x, 0, 0) * (dome_solid() & Cylinder(HD.chamber_diameter / 2, 90, align=MIN)))
    for xb in DISC_X:
        for t in (-BL.bolt_t, BL.bolt_t):
            keep.append(rod((xb, t, 0), (0, 0, 1), 16, fl))
            holes.append(rod((xb, t, -1), (0, 0, 1), BL.bolt_diameter / 2 + 0.75, 200))
    jacket = jacket.cut(*keep)
    # slot for the camshaft gear and its idler, open to the gear case
    slot = box(X_CAM_GEAR - GE.width / 2 - 5, X_CRANK_GEAR + GE.width / 2 + 5, -BK.deck_inner + w + 6,
               HD.cover_outer_t - w, -1, hg + 1)
    slot = slot & prism([(-BK.deck_inner + w + 6, -1), (BK.deck_outer - w, -1), (BK.deck_outer - w, 6),
                         (HD.cover_outer_t - w, 72), (HD.cover_outer_t - w, hg + 1), (-BK.deck_inner + w + 6, hg + 1)],
                        x1 - 100, x1)
    gear_room = xrod(X_CAM_GEAR - GE.width / 2 - 5, X_CAM_GEAR + GE.width / 2 + 7, bt, bh, br) \
        & box(-1e3, 2e3, -400, 400, 20, 400)
    o, c = to_bank("left", idler_axis()), to_bank("left", cam_idler_axis("left"))
    wheel = xrod(X_CAM_GEAR - GE.width / 2 - 5, X_CRANK_GEAR + GE.width / 2 + 5, *o,
                 GE.module_crank * (GE.idler_teeth + 2) / 2 + 4)
    small = xrod(X_CAM_GEAR - GE.width / 2 - 5, X_CAM_GEAR + GE.width / 2 + 5, *c,
                 GE.module_cam * (GE.cam_idler_teeth + 2) / 2 + 4)
    body = body.fuse(*solids_up).cut(jacket, *holes, slot, gear_room, wheel, small)
    return variant(solid(body), side)


def cover_outline() -> list[tuple[float, float]]:
    hg = HD.gasket_plane
    return [(HD.cover_inner_t, hg), (HD.cover_inner_t, 160), (-92, 190), (-62, 211), (8, 243), (55, 234),
            (99, 200), (130, 170), (HD.cover_outer_t, 136), (HD.cover_outer_t, hg)]


def head_cover(side: str = "left") -> Part:
    """Valve chamber cover with the six plug tubes and the plug lead box."""
    x0, x1 = head_x()
    k = HD.cover_thickness
    hg = HD.gasket_plane
    out = cover_outline()
    bt, bh, br = _gear_bulge_poly()
    body = round_prism(out, x0, x1, 28, 150)
    body = body.fuse(xrod(GEAR_BULGE[0], x1, bt, bh, br + k) & box(-1e3, 2e3, -400, 400, hg, 400))
    inner = offset_poly(out, k)
    zmin = min(z for _, z in inner)
    inner = [(y, hg - 1 if abs(z - zmin) < 1e-6 else z) for y, z in inner]
    room = round_prism(inner, x0 + k, x1 - k, 28 - k, 150)
    room = room.fuse(xrod(GEAR_BULGE[0] + k, x1 - k, bt, bh, br) & box(-1e3, 2e3, -400, 400, hg - 1, 400))
    body = body.cut(room)
    # plug tubes, from below the gasket plane to the lead box on the roof
    p0, pd = plug_axis()
    tubes, bores = [], []
    clip = prism(out, x0, x1)
    b = radians(en.EN.bank_angle / 2)
    roof = (-78.0, 201.0)
    for x in CYL_X:
        q = np.array([x + (HD.plug_x if side == "left" else -HD.plug_x), p0[1], p0[2]])
        s = (hg - 14 - q[2]) / pd[2]
        tubes.append(rod(q + s * pd, pd, HD.plug_tube_od / 2 - 0.1, 220) & box(x - 90, x + 90, -400, 400, 0, 212))
        bores.append(rod(q + (s - 1) * pd, pd, HD.plug_tube_od / 2 - 2.1, 230))
    lead = Pos(0, 0, 0) * box(CYL_X[0] - 45, CYL_X[-1] + 60, -30, 30, 0, 24)
    pl = Plane(origin=(0, -86.0, 192.0), x_dir=(1, 0, 0), z_dir=(0, -sin(b), cos(b)))
    lead = pl * lead
    lead_room = pl * box(CYL_X[0] - 42, CYL_X[-1] + 57, -27, 27, 2, 21)
    body = body.fuse(lead, *tubes)
    # the tubes only stand inside the cover
    body = body.cut(lead_room, *bores)
    x0, x1 = CYL_X[0] - 45, CYL_X[-1] + 60
    body = body.cut(pl * box(x0, x1, -30, 30, 24, 60)).fuse(pl * box(x0, x1, -30, 30, 21, 24))     # closed lid
    # lid of the lead box: hole for the shielding hose of the six plug leads
    body = body.cut(pl * Pos(HD.lead_hole_x, 0, 15) * Cylinder(HD.lead_hole_radius, 20, align=MIN))
    return variant(solid(body), side)


def head_bolt() -> Part:
    """Cylinder head bolt, bank frame, x = t = 0, from the valve chamber floor."""
    r = BL.bolt_diameter / 2
    b = Pos(0, 0, HD.floor) * Cylinder(14, 2.5, align=MIN)
    b += Pos(0, 0, HD.floor + 2) * extrude(RegularPolygon(13.9, 6), 10)
    b += Pos(0, 0, -36) * Cylinder(r - 0.05, HD.floor + 36.5, align=MIN)
    return solid(b)


# --------------------------------------------------------------- manifolds --

def _flange_engine(side: str):
    """Intake flange plane of the head in the engine frame."""
    fp = _flange_plane("intake")
    c = vt.to_engine(side, 0.0, (fp.origin.Y, fp.origin.Z))
    t, h = vt.bank_vectors(side)
    n = fp.z_dir.Y * t + fp.z_dir.Z * h
    return c, n


def intake_manifold() -> Part:
    """Intake casting in the V: two lengthwise channels, twelve runners, four
    carburettor flanges and the governor shaft tunnel. Engine frame."""
    w, cw, ch, cy = IN.wall, IN.channel_width, IN.channel_height, IN.channel_y
    z0 = BL.valley_top_z + 1.5 + w
    zc = z0 + ch / 2
    x0, x1 = CYL_X[0] - 48, CYL_X[-1] + 48
    outer, inner = [], []
    for side in ("left", "right"):
        s = 1 if side == "left" else -1
        sec = lambda e: Plane((x0 - e, s * cy, zc), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * RectangleRounded(
            cw + 2 * e, ch + 2 * e, 12)
        outer.append(extrude(sec(w), x1 - x0 + 2 * w))
        inner.append(extrude(sec(0), x1 - x0))
        c, n = _flange_engine(side)
        for x in CYL_X:
            for e, lst in ((w, outer), (0.0, inner)):
                f = Plane(origin=(x, c[1], c[2]), x_dir=(1, 0, 0), z_dir=tuple(-n)) * port_section("intake", e)
                g = Plane((x, s * (cy + 8), zc), x_dir=(1, 0, 0), z_dir=(0, s, 0)) * SlotOverall(
                    HD.intake_port_width + 2 * e, ch - 1 + 2 * e)
                lst.append(loft([g, f], ruled=True))
            pl = Plane(origin=tuple(np.array([x, c[1], c[2]]) + 9 * n), x_dir=(1, 0, 0), z_dir=tuple(-n))
            outer.append(extrude(pl * RectangleRounded(PITCH - 6, HD.intake_port_height + 12, 14), 9))
            pin = Plane(origin=(x, c[1], c[2]), x_dir=(1, 0, 0), z_dir=tuple(-n))
            inner.append(extrude(pin * port_section("intake"), 1.0))
            inner.append(extrude(Plane(origin=tuple(np.array([x, c[1], c[2]]) + 12 * n), x_dir=(1, 0, 0),
                                       z_dir=tuple(-n)) * port_section("intake", -1.0), 13))
    # web between the channels and governor shaft tunnel
    outer.append(box(x0 - w, x1 + w, -cy + 20, cy - 20, z0 - w, z0 + 4))
    outer.append(xrod(x0 - 25, x1 + 40, 0, zc + 2, 28))
    inner.append(xrod(x0 - 60, x1 + 60, 0, zc + 2, 23))
    # carburettor flanges
    zt = IN.carb_flange_z
    for x in (IN.carb_x1, IN.carb_x2):
        for s in (-1, 1):
            outer.append(box(x - IN.carb_length / 2, x + IN.carb_length / 2, s * cy - 48, s * cy + 48, zt - 10, zt))
            outer.append(box(x - 66, x + 66, s * cy - 32, s * cy + 32, zc, zt - 5))
            for d in (-1, 1):
                inner.append(rod((x + d * IN.carb_bore_spacing / 2, s * cy, zc), (0, 0, 1), IN.carb_bore / 2, 80))
    # room for the gear at the end of the water pump shaft
    inner.append(xrod(al.FD.pump_gear_x - 8, x1 + 60, 0, zc + 2, PUMP_POCKET_R))
    return solid(outer[0].fuse(*outer[1:]).cut(*inner))


def carburettor() -> Part:
    """Solex 52 FFJ II D, outer envelope with its two barrels. Origin at the
    middle of the flange, barrels = Z."""
    L, W, H = IN.carb_length, IN.carb_width, IN.carb_height
    s = IN.carb_bore_spacing / 2
    b = box(-L / 2, L / 2, -48, 48, 0, 10)
    b += box(-s - 34, s + 34, -34, 34, 8, H - 12)
    b += box(-L / 2 + 6, L / 2 - 6, -W / 2, W / 2, 62, 122)                 # float chambers
    b += box(-L / 2, L / 2, -W / 2 + 8, W / 2 - 8, H - 14, H)
    cuts = []
    for d in (-1, 1):
        cuts.append(rod((d * s, 0, -1), (0, 0, 1), IN.carb_bore / 2, H + 2))
        cuts.append(Pos(d * s, 0, H - 30) * Cone(IN.carb_bore / 2, 35, 30.1, align=MIN))
    b = b.cut(*cuts)
    for d in (-1, 1):   # venturi
        v = Pos(d * s, 0, 70) * (Cylinder(IN.carb_bore / 2, 34, align=MIN)
                                 - Cylinder(IN.carb_bore / 2 - 6, 34, align=MIN))
        b += v
    b += rod((-L / 2 - 14, 0, 28), (1, 0, 0), 5, L + 28)                     # throttle shaft
    return solid(b)


EX_SPLIT = (CYL_X[2] + CYL_X[3]) / 2


def exhaust_manifold(half: str, side: str = "left") -> Part:
    """Half exhaust manifold for three cylinders. half: 'closed' (cylinders at
    the flywheel end, rounded end, spigot) or 'outlet' (damper end, socket and
    outlet flange). Bank frame."""
    r, w = EX.pipe_bore / 2, EX.wall
    t, h = EX.pipe_t, EX.pipe_h
    cyl = CYL_X[:3] if half == "closed" else CYL_X[3:]
    outer, inner = [], []
    if half == "closed":
        xa = CYL_X[0] - EX.closed_end + r
        outer += [xrod(xa, EX_SPLIT - 12, t, h, r + w), Pos(xa, t, h) * Sphere(r + w),
                  xrod(EX_SPLIT - 13, EX_SPLIT + 22, t, h, r + w - 0.0)]
        inner += [xrod(xa, EX_SPLIT + 40, t, h, r), Pos(xa, t, h) * Sphere(r)]
        # grooves for three cast-iron sealing rings
        grooves = [xrod(EX_SPLIT + k, EX_SPLIT + k + 3, t, h, r + w + 1) - xrod(EX_SPLIT + k - 1, EX_SPLIT + k + 4, t, h, r + w - 2)
                   for k in (0, 7, 14)]
        inner += grooves
    else:
        xb = CYL_X[-1] + EX.tail
        outer += [xrod(EX_SPLIT + 24, xb, t, h, r + w), xrod(EX_SPLIT - 10, EX_SPLIT + 34, t, h, r + 2 * w + 0.3),
                  xrod(xb - 12, xb, t, h, r + w + 18)]
        inner += [xrod(EX_SPLIT, xb + 1, t, h, r), xrod(EX_SPLIT - 11, EX_SPLIT + 23, t, h, r + w + 0.3)]
        inner += [xrod(xb - 20, xb + 1, t + (r + w + 10) * cos(k * pi / 2 + pi / 4),
                       h + (r + w + 10) * sin(k * pi / 2 + pi / 4), 5.5) for k in range(4)]
    fp = _flange_plane("exhaust")
    c = np.array([fp.origin.Y, fp.origin.Z])
    n = np.array([fp.z_dir.Y, fp.z_dir.Z])
    b = radians(en.EN.bank_angle / 2)
    e_in = np.array([cos(b), sin(b)])                       # horizontal in the engine frame
    ph, pw = HD.exhaust_port_height, HD.exhaust_port_width
    entry = np.array([t, h]) - 0.55 * r * np.array([-sin(b), cos(b)]) - 0.5 * r * e_in
    mid = c + 34 * n + np.array([0.0, 6.0])
    for x in cyl:
        for e, lst in ((w, outer), (0.0, inner)):
            f0 = Plane(origin=th3(c, x), x_dir=(1, 0, 0), z_dir=th3(n)) * port_section("exhaust", e)
            d1 = (mid - c) / np.linalg.norm(mid - c)
            f1 = Plane(origin=th3(mid, x), x_dir=(1, 0, 0), z_dir=th3(0.5 * d1 + 0.5 * e_in)) * RectangleRounded(
                pw - 2 + 2 * e, ph - 1 + 2 * e, 10)
            f2 = Plane(origin=th3(entry, x), x_dir=(1, 0, 0), z_dir=th3(e_in)) * RectangleRounded(
                pw - 8 + 2 * e, ph - 3 + 2 * e, 12)
            lst.append(loft([f0, f1], ruled=True))
            lst.append(loft([f1, f2], ruled=True))
        fl = Plane(origin=th3(c, x), x_dir=(1, 0, 0), z_dir=th3(n)) * RectangleRounded(116, ph + 20, 14)
        outer.append(extrude(fl, 11))
        inner.append(extrude(Plane(origin=th3(c - 1 * n, x), x_dir=(1, 0, 0), z_dir=th3(n)) * port_section("exhaust"), 2))
    return variant(solid(outer[0].fuse(*outer[1:]).cut(*inner)), side)


# ------------------------------------------------------ flywheel, damper ---

def flywheel() -> Part:
    R, T, xf, web = FW.diameter / 2, FW.thickness, FW.x_face, FW.web
    p = xrod(xf - T, xf - RING_SEAT_W, 0, 0, R) + xrod(xf - T, xf, 0, 0, RING_SEAT_R)
    p = p.cut(xrod(xf - T + web, xf + 1, 0, 0, R - 42) - xrod(xf - T, xf + 1, 0, 0, 75),
              xrod(xf - T - 1, xf + 1, 0, 0, en.CR.end_shaft_diameter / 2 + 0.02),
              *[xrod(xf - T - 1, xf + 1, 58 * cos(k * pi / 6), 58 * sin(k * pi / 6), 7) for k in range(12)],
              # studs of the propeller shaft (params/propshaft.yaml)
              *[xrod(xf - T - 1, xf - T + web + 1, PS.bolt_circle * cos((k + 0.5) * pi / 4), PS.bolt_circle * sin((k + 0.5) * pi / 4),
                     PS.bolt_diameter / 2 + 0.05) for k in range(int(PS.bolts))])
    return solid(p)


def damper() -> Part:
    """Vibration damper with its crank flange, x = 0 on the flange face next to
    the crank gear."""
    R, T = DA.diameter / 2, DA.thickness
    p = xrod(0, 12, 0, 0, 105) + xrod(0, T, 0, 0, 62)
    p += xrod(2, T, 0, 0, R) - xrod(12, T + 1, 0, 0, R - 72)
    p -= xrod(10, T - 8, 0, 0, R - 8) - xrod(9, T, 0, 0, R - 64)
    p -= xrod(-1, T + 1, 0, 0, en.CR.end_shaft_diameter / 2 + 0.02)
    mass = xrod(12, T - 10, 0, 0, R - 11) - xrod(11, T, 0, 0, R - 60)
    return Part(Compound(children=[*solid(p).solids(), *solid(mass).solids()]).wrapped)


# ---------------------------------------------------------------- assembly --

def assembly(theta: float) -> list[tuple[str, str, np.ndarray]]:
    """(instance, part, matrix) of every part of this file at crank angle theta.
    The matrix of a spring holds the scale along its axis that the lift asks for."""
    I = np.eye(4)
    def at(x, y=0.0, z=0.0, a=0.0):
        m = I.copy(); m[:3, 3] = (x, y, z)
        return spin(m, a)
    out = [("block", "block", I), ("oil_pan", "oil_pan", I), ("intake_manifold", "intake_manifold", I)]
    out += [(f"main_bearing_{k + 1}", "main_bearing", at(x)) for k, x in enumerate(DISC_X)]
    crank = en.ROTATION * radians(theta)
    iy, iz = idler_axis()
    out += [("flywheel", "flywheel", at(0, a=crank)),
            ("damper", "damper", at(X_CRANK_GEAR + GE.width / 2 + DA.flange_gap, a=crank)),
            ("crank_gear", "crank_gear", at(X_CRANK_GEAR, a=crank + mesh_offsets()["crank"])),
            ("large_idler", "large_idler", at(X_CRANK_GEAR, iy, iz, -crank * GE.crank_teeth / GE.idler_teeth)),
            ("large_idler_axle", "large_idler_axle", at(X_CRANK_GEAR, iy, iz))]
    n = 0
    for x in (IN.carb_x1, IN.carb_x2):
        for s in (1, -1):
            n += 1
            out.append((f"carburettor_{n}", "carburettor", at(x, s * IN.channel_y, IN.carb_flange_z)))
    for side in ("left", "right"):
        S = side[0].upper()
        off = mesh_offsets()[side]
        ci, ca = cam_idler_axis(side), cam_axis(side)
        wheel = -crank * GE.crank_teeth / GE.idler_teeth
        ai = -wheel * GE.idler_cam_teeth / GE.cam_idler_teeth
        cam = radians(vt.CAM_SPEED * theta)
        out += [(f"head_{S}", f"head_{S}", bank_matrix(side)),
                (f"head_cover_{S}", f"head_cover_{S}", bank_matrix(side)),
                (f"camshaft_{S}", f"camshaft_{S}", at(0, *ca, cam)),
                (f"cam_gear_{S}", "cam_gear", at(X_CAM_GEAR, *ca, cam + off[1])),
                (f"cam_idler_{S}", "cam_idler", at(X_CAM_GEAR, *ci, ai + off[0])),
                (f"rocker_shaft_{S}", "rocker_shaft", bank_matrix(side, 0, (RK.shaft_t, RK.shaft_h))),
                (f"exhaust_closed_{S}", f"exhaust_closed_{S}", bank_matrix(side)),
                (f"exhaust_outlet_{S}", f"exhaust_outlet_{S}", bank_matrix(side))]
        for k, x in enumerate(DISC_X):
            out.append((f"pedestal_{S}{k + 1}", "pedestal", bank_matrix(side, x, same_part=True)))
            for t, q in ((-BL.bolt_t, "i"), (BL.bolt_t, "o")):
                out.append((f"head_bolt_{S}{k + 1}{q}", "head_bolt", bank_matrix(side, x, (t, 0), True)))
        for k, x in enumerate(CYL_X):
            c = en.cylinder_of(k, side)
            out.append((f"liner_{c:02d}", "liner", bank_matrix(side, x, same_part=True)))
            for kind in ("intake", "exhaust"):
                out += valve_instances(kind, c, theta)
    return out


def valve_frame(kind: str, side: str, x: float, p) -> np.ndarray:
    """Frame at bank point p with local +Z along the valve axis."""
    u = np.array(vt.geo(kind).axis)
    m = bank_matrix(side, x, p, True)
    a = atan2(-u[0], u[1])   # rotation about local X that brings +Z to the axis
    return spin(m, a)


def spring_scale(kind: str, cyl: int, theta: float, which: str = "outer") -> float:
    c = getattr(SP, f"{which}_closed")
    return (c - vt.lift(kind, vt.phase(cyl, theta))) / c


def valve_instances(kind: str, cyl: int, theta: float) -> list[tuple[str, str, np.ndarray]]:
    side = "left" if cyl <= 6 else "right"
    x = CYL_X[(cyl - 1) % 6]
    g = vt.geo(kind)
    u = np.array(g.axis)
    phi = vt.phase(cyl, theta)
    lift = vt.lift(kind, phi)
    ang = vt.rocker_angle(kind, vt.arm_lift(kind, phi))
    down = -lift * u
    sx = 1 if side == "left" else -1
    n = f"{cyl:02d}"
    piv = (RK.shaft_t, RK.shaft_h)
    roller = vt.roller_centre(kind, vt.arm_lift(kind, phi))
    seat = _spring_seat(kind)
    def squeezed(which, p):
        return valve_frame(kind, side, x, p) @ np.diag([1.0, 1.0, spring_scale(kind, cyl, theta, which), 1.0])
    return [
        (f"valve_{kind}_{n}", f"valve_{kind}", valve_frame(kind, side, x, np.array(g.face) + down)),
        (f"guide_{kind}_{n}", f"guide_{kind}", valve_frame(kind, side, x, g.face)),
        (f"retainer_{kind}_{n}", f"retainer_{kind}", valve_frame(kind, side, x, np.array(g.tip) + down)),
        (f"spring_outer_{kind}_{n}", "spring_outer", squeezed("outer", seat)),
        (f"spring_inner_{kind}_{n}", "spring_inner",
         squeezed("inner", seat + (SP.outer_closed - SP.inner_closed) * u)),
        (f"rocker_{kind}_{n}", f"rocker_{kind}", spin(bank_matrix(side, x, piv, True), ang)),
        (f"rocker_bush_{kind}_{n}", "rocker_bush",
         bank_matrix(side, x + sx * g.x_rocker, piv, True)),
        (f"rocker_roller_{kind}_{n}", "rocker_roller", bank_matrix(side, x + sx * g.x_rocker, roller, True)),
    ]


def mesh_offsets() -> dict:
    """Angles (rad about X) that bring the teeth into mesh at crank angle 0
    with the large idler at 0. A gear at angle 0 has a tooth on +Z."""
    def mate(p_drv, z_drv, a_drv, p, z):
        # direction from the driver to the driven gear, as angle from +Z about +X
        d = np.array(p) - np.array(p_drv)
        b = atan2(-d[0], d[1])
        f = ((b - a_drv) * z_drv / (2 * pi)) % 1.0        # tooth phase of the driver at the contact
        # the driven gear needs a gap where the driver has a tooth, turning the other way
        a = b + pi + (f - 0.5) * 2 * pi / z
        return a % (2 * pi / z)
    o = idler_axis()
    out = {"crank": mate(o, GE.idler_teeth, 0.0, (0.0, 0.0), GE.crank_teeth)}
    for side in ("left", "right"):
        ci, ca = cam_idler_axis(side), cam_axis(side)
        a1 = mate(o, GE.idler_cam_teeth, 0.0, ci, GE.cam_idler_teeth)
        a2 = mate(ci, GE.cam_idler_teeth, a1, ca, GE.cam_teeth)
        out[side] = (a1, a2)
    return out
