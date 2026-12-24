"""What Tiger 131 carried on the outside in April 1943: stowage bin, Feifel air
cleaners and their ducts, smoke launchers, tow cables, track cable, spare links,
tool box, jack, antenna and the brackets for all of them.

Units are millimetres. Every part is modelled in place in the vehicle frame (X
forward, Y left, Z up; origin on the first road wheel axis, centre line, ground),
the bin and the smoke launchers with the turret at 12 o'clock.

Things on the rear plate are drawn in its own frame: x = left, y = out of the
plate, z = up the plate, with z = `top_t` at its upper edge (the frame of the survey
drawings of the air cleaners).

`build_parts()` lists every part with its group and material, `assembly()` every instance.
"""
from __future__ import annotations

from math import cos, pi, radians, sin, sqrt

import numpy as np
from build123d import Circle, Edge, Face, Part, Plane, Pos, Rectangle, Rot, Solid, Vector, Wire, extrude, loft, make_hull, sweep

from . import hull as hu
from . import running_gear as rg
from . import turret as tu
from .hull import block, disc, frame, plan, put, rod, side, solid
from .params import load

P = load("fittings")
BI, SM, FE, RE, RO, TC, NO = (P[k] for k in ("bin", "smoke", "feifel", "rear", "roof", "track_cable", "nose"))
DECK, SIDE = hu.O.deck_z, hu.PL.upper_half_width
AXIS_X = hu.TURRET.axis_x
RING_Z = DECK + hu.TURRET.bottom_gap                       # w = 0 of the turret
BIG = 9000.0


# ---- helpers ------------------------------------------------------------------

def band(points, thick: float) -> list[tuple[float, float]]:
    """Outline of a bent strip: `points` is one face, the metal lies to its left."""
    p = [np.asarray(q, float) for q in points]
    d = [(b - a) / np.linalg.norm(b - a) for a, b in zip(p, p[1:])]
    n = [np.array([-v[1], v[0]]) for v in d]
    back = []
    for k, q in enumerate(p):
        if k in (0, len(p) - 1):
            back.append(q + thick * n[0 if k == 0 else -1])
        else:
            m = n[k - 1] + n[k]
            back.append(q + thick * m / (1 + n[k - 1] @ n[k]))
    return [tuple(q) for q in p + back[::-1]]


def prism_x(outline, x0: float, x1: float):
    """Prism from a (y, z) outline, along x."""
    return hu.cross(outline, x0, x1)


def smooth(points, closed: bool = False) -> Wire:
    """Line of straight pieces and arcs without corners: every arc starts and ends half way to the next point."""
    p = [np.asarray(q, float) for q in points]
    n = len(p)
    mid = lambda i, k: (p[i % n] + p[k % n]) / 2  # noqa: E731
    edges = []

    def line(a, b):
        if np.linalg.norm(b - a) > 1e-6:
            edges.append(Edge.make_line(tuple(a), tuple(b)))

    here = mid(-1, 0) if closed else p[0]
    for i in range(0 if closed else 1, n if closed else n - 1):
        a = mid(i - 1, i) if closed or i > 1 else p[0]
        b = mid(i, i + 1) if closed or i < n - 2 else p[-1]
        u, v = a - p[i], b - p[i]
        reach = min(np.linalg.norm(u), np.linalg.norm(v))
        u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
        a, b = p[i] + reach * u, p[i] + reach * v
        line(here, a)
        half = np.arccos(np.clip(u @ v, -1, 1)) / 2              # half the angle between the two pieces
        if pi / 2 - half < 1e-4:
            line(a, b)
        else:
            c = (u + v) / np.linalg.norm(u + v)
            tip = p[i] + (reach / cos(half) - reach * np.tan(half)) * c
            edges.append(Edge.make_three_point_arc(tuple(a), tuple(tip), tuple(b)))
        here = b
    if not closed:
        line(here, p[-1])
    return Wire(edges)


def rope(points, d: float, closed: bool = False):
    """Round bar or rope along the smooth line through the points."""
    w = smooth(points, closed)
    return Solid.sweep((Plane(w @ 0, z_dir=w % 0) * Circle(d / 2)).face(), w)


def bent(points, d: float):
    """Round bar along straight pieces with mitred corners."""
    out = None
    for a, b in zip(points, points[1:]):
        s = rod(a, b, d / 2)
        out = s if out is None else out + s
    for p in points[1:-1]:
        out += Pos(*p) * Solid.make_sphere(d / 2, angle1=-90)
    return out


def eye(end, ahead, up, length: float, width: float, d: float, sleeve: float):
    """Pear shaped loop at the end of a cable: `end` is where the sleeve leaves the cable, `ahead` points to the tip."""
    m = frame(end, up, ahead)
    k = np.array([(0.30, 0), (0.48, 0.30), (0.72, 0.5), (0.92, 0.33), (1.0, 0), (0.92, -0.33), (0.72, -0.5), (0.48, -0.30)])
    s = rope([(a * length, b * (width - d), 0) for a, b in k], d, closed=True)
    s += rod((-0.35 * length, 0, 0), (0.36 * length, 0, 0), sleeve / 2)
    return put(s, m)


def together(items):
    """One part from pieces that touch or stand apart."""
    out = None
    for s in items:
        out = s if out is None else out + s
    return solid(out)


# ---- stowage bin (turret) --------------------------------------------------------

def _corner() -> tuple[float, float]:
    r = tu.SH.wall_outer_radius
    return -sqrt(r * r - BI.inner_half_width ** 2), BI.inner_half_width


def _on_side(radius: float, inset: float) -> tuple[float, float]:
    """Point (u, v) of the left side face, moved inwards by `inset`, at a radius from the turret axis."""
    a = radians(BI.side_angle)
    u, v = _corner()
    p, g = np.array([u - inset * sin(a), v - inset * cos(a)]), np.array([-cos(a), sin(a)])
    b = p @ g
    return tuple(p + (-b + sqrt(b * b - p @ p + radius ** 2)) * g)


def _bin_top(u: float) -> float:
    return BI.top_w + (u + tu.SH.wall_outer_radius) * np.tan(radians(BI.top_slope))


def _bin_body(inset: float):
    r0, r1 = tu.SH.wall_outer_radius + BI.wall_gap + inset, BI.outer_radius - inset
    a, b = _on_side(r0, inset), _on_side(r1, inset)
    m = lambda p: (p[0], -p[1], 0)  # noqa: E731
    f = Face(Wire([Edge.make_line((*a, 0), (*b, 0)), Edge.make_three_point_arc((*b, 0), (-r1, 0, 0), m(b)),
                   Edge.make_line(m(b), m(a)), Edge.make_three_point_arc(m(a), (-r0, 0, 0), (*a, 0))]))
    s = Pos(0, 0, BI.bottom_w + inset) * extrude(f, 800, dir=(0, 0, 1))
    z = lambda u: _bin_top(u) - inset  # noqa: E731
    s -= side([(-2000, z(-2000)), (0, z(0)), (0, BIG), (-2000, BIG)], -BIG, BIG)
    w = tu.SH.wall_height - BI.notch_drop - inset
    half = BI.notch_width / 2 + inset
    return s - block((-tu.SH.wall_outer_radius - BI.notch_depth - inset, 0), (-half, half), (w, BIG))


def _on_turret(shape):
    return Pos(AXIS_X, 0, RING_Z) * shape


def bin_body():
    return solid(_on_turret(_bin_body(0) - _bin_body(BI.sheet)))


def bin_lid():
    """Left lid with its rim and hinges, lying on the top."""
    a = radians(BI.side_angle)
    c, g, h = np.array(_corner()), np.array([-cos(a), sin(a)]), np.array([-sin(a), -cos(a)])
    p = [c + BI.lid_offset * g, c + (BI.lid_offset + BI.lid_length) * g]
    p += [p[1] + BI.lid_width * h, p[0] + BI.lid_width * h]
    tall = plan([tuple(q) for q in p], 0, 2000)
    slab = side([(-2000, _bin_top(-2000) + 0.5), (0, _bin_top(0) + 0.5), (0, _bin_top(0) + 0.5 + BI.lid_rim),
                 (-2000, _bin_top(-2000) + 0.5 + BI.lid_rim)], -BIG, BIG)
    s = tall & slab
    for k in (0.22, 0.78):
        q = p[0] + k * BI.lid_width * h
        s += rod((*(q - 30 * h), _bin_top(q[0]) + 9), (*(q + 30 * h), _bin_top(q[0]) + 9), 8)
    return solid(_on_turret(s))


def bin_straps():
    """The strips on the roof and below the bin that carry it, and the two latches at the rear."""
    items, r, t, w = [], tu.SH.wall_outer_radius, BI.strap_plate, BI.strap_width / 2
    for k in (-1, 1):
        top = block((-r - BI.top_strap_length + 45, -r + 45), (-w, w), (tu.SH.wall_height + 0.6, tu.SH.wall_height + 0.6 + t))
        low = block((-r - 1 - BI.low_strap_length, -r - 1), (-w, w), (BI.bottom_w - 0.2 - t, BI.bottom_w - 0.2))
        low += block((-r - 1 - t, -r - 1), (-w, w), (BI.bottom_w - 49, BI.bottom_w - 1))
        z = _bin_top(-BI.outer_radius)
        latch = block((-BI.outer_radius - 14, -BI.outer_radius - 0.3), (-BI.latch_width / 2, BI.latch_width / 2), (z - 95, z - 12))
        for s, deg in ((top, BI.top_strap_angle), (low, BI.low_strap_angle), (latch, 15.0)):
            items.append(Rot(0, 0, k * deg) * s)
    return _on_turret(Part(items))


# ---- smoke launchers (turret) ------------------------------------------------------

def _smoke_place(left: bool):
    """Upper fold (v, w), the outward normal and the direction down the face, for the left hand."""
    u0 = SM.bracket_u - SM.bracket_width / 2
    v = abs(tu.wall_v(u0, tu.SH.wall_outer_radius, left)) + 1
    a = radians(SM.face_angle)
    return np.array([v, tu.roof_top(u0) + 0.3]), np.array([cos(a), sin(a)]), np.array([sin(a), -cos(a)])


def smoke_bracket(left: bool):
    top, _, down = _smoke_place(left)
    u0, u1, t = SM.bracket_u - SM.bracket_width / 2, SM.bracket_u + SM.bracket_width / 2, SM.bracket_plate
    low = top + SM.face_length * down
    r = tu.SH.wall_outer_radius
    # the metal lies above the roof tab, outside the face and below the lower tab
    line = [(low[0] - 260, low[1]), tuple(low), tuple(top), (top[0] - SM.roof_tab, top[1])]
    outline = band(line[::-1], t)
    s = prism_x(outline, u0, u1)
    wall = [(u0 - 1, abs(tu.wall_v(u0 - 1, r, left)) + 0.3), (u1 + 1, abs(tu.wall_v(u1 + 1, r, left)) + 0.3), (u1 + 1, 0), (u0 - 1, 0)]
    s = solid(s - plan(wall, 0, top[1] - 40))
    return _on_turret(s if left else solid(hu.mirrored(s)))


def smoke_launcher(left: bool):
    """Base plate with two bolts and three pots."""
    top, n2, down2 = _smoke_place(left)
    t = SM.bracket_plate
    up3 = lambda q: np.array([0.0, *q])  # noqa: E731
    n, down, ahead = up3(n2), up3(down2), np.array([1.0, 0, 0])
    mid = np.array([SM.bracket_u, *(top + SM.face_length / 2 * down2)]) + n * (t + 0.5)
    m = frame(mid, n, ahead)
    items = [put(block((-42, 42), (-135, 135), (0, 8)), m)]
    for k in (-1, 1):
        q = mid + k * SM.bolt_spacing / 2 * down
        items.append(rod(q, q + 26 * n, 16))
    a = radians(SM.tube_rise)
    r, length = SM.tube_diameter / 2, SM.tube_length
    for k, fan in ((-1, SM.fan_top), (0, SM.fan_middle), (1, SM.fan_bottom)):
        axis = cos(radians(fan)) * (cos(a) * ahead - sin(a) * down) + sin(radians(fan)) * n
        foot = mid + k * SM.tube_pitch * down + n * (r + 26 + 8 * (k + 1)) - 60 * axis
        items.append(rod(foot, foot + length * axis, r) - rod(foot + 5 * axis, foot + (length + 5) * axis, r - 4))
        items.append(rod(mid + k * SM.tube_pitch * 0.8 * down + n * 4, foot + 50 * axis - n * 0.6 * r, 13)
                     - rod(foot + 5 * axis, foot + (length + 5) * axis, r - 4))
    s = together(items)
    return _on_turret(s if left else solid(hu.mirrored(s)))


# ---- rear plate --------------------------------------------------------------------

def rear_frame(y: float = 0.0) -> np.ndarray:
    """x = left, y = out of the plate, z = up the plate."""
    up = np.array([hu.REAR.d[0], 0, hu.REAR.d[1]])
    top = np.array([hu.REAR.x(hu.O.rear_top_z), y, hu.O.rear_top_z])
    return frame(top - FE.top_t * up, up, (0, 1, 0))


def _drum(s: float, profile):
    return Pos(s, FE.axis_d, 0) * hu.spin(profile)


def feifel():
    """Air cleaner of the right side. x runs from its middle to the centre line of the vehicle."""
    h, d = FE.drum_spacing / 2, FE.axis_d
    r, rb = FE.drum_radius, FE.body_radius
    s = extrude(Pos(0, d, FE.body_t0) * (Rectangle(2 * h, 2 * rb) + Pos(-h, 0) * Circle(rb) + Pos(h, 0) * Circle(rb)),
                FE.body_t1 - FE.body_t0)
    for k in (-1, 1):
        s += _drum(k * h, [(0, FE.cap_t0), (FE.cap_radius, FE.cap_t0), (FE.cap_radius, FE.cap_t0 + 9), (FE.neck_radius, FE.cap_t0 + 9),
                           (FE.neck_radius, FE.cone_t0), (r, FE.cone_t1), (r, FE.drum_t1 - 7), (r - 1.5, FE.drum_t1), (0, FE.drum_t1)])
    s += rod((-h, d, FE.upper_pipe_t), (h, d, FE.upper_pipe_t), FE.pipe_radius)
    s += rod((-2.5, d, FE.upper_pipe_t), (2.5, d, FE.upper_pipe_t), FE.pipe_radius + 5)
    f = FE.flange / 2
    for t, x0 in ((FE.upper_pipe_t, h), (FE.lower_pipe_t, h)):
        s += rod((x0, d, t), (FE.flange_s, d, t), FE.pipe_radius)
        s += block((FE.flange_s - 6, FE.flange_s), (d - f, d + f), (t - f, t + f))
    s += rod((0, d + rb - 1, FE.hatch_t), (0, d + rb + 14, FE.hatch_t), 53)
    s += rod((0, d + rb + 13, FE.hatch_t), (0, d + rb + 17, FE.hatch_t), 56)
    return s


def feifel_mount():
    """Straps of the cleaner and the welded blocks, right side."""
    h, r_in = FE.drum_spacing / 2, FE.axis_d - FE.drum_radius
    top, items = FE.top_t, []
    for k in (-1, 1):
        items.append(Pos(k * h, 0, 0) * block((-20, 20), (-36, 0), (top, top + 18)))
        strap = band([(-36, top + 23), (17, top + 23), (17, top + 74), (r_in - 1, top + 74), (r_in - 1, top + 174)], 4)
        items.append(prism_x(strap, k * h - 17.5, k * h + 17.5))
        for t in (top + 99, top + 149):
            items.append(rod((k * h, r_in - 4, t), (k * h, r_in - 26, t), 11))
        x = k * FE.block_low_s
        items.append(block((x - 20, x + 20), (0, 20), (FE.body_t0 - 33, FE.body_t0)))
        arm = [(x + k * 20, 20.5), (x - k * 38, 20.5), (x - k * 62, FE.axis_d - FE.drum_radius - 4)]
        arm = band(arm if k < 0 else arm[::-1], 4)
        items.append(plan(arm, FE.cone_t1 - 1, FE.body_t0 - 1))
    return Part([solid(i) if not isinstance(i, Solid) else i for i in items])


def _feifel_right(make):
    return put(make(), rear_frame(-FE.centre_y))


def hoses():
    """The two trunks of the left side: clean air to the duct, and the intake with its open end."""
    items = []
    for p in (FE.hose_up, FE.hose_low):
        items.append(rope(p, 2 * FE.hose_radius))
        a, b = np.array(p[-2], float), np.array(p[-1], float)
        e = (b - a) / np.linalg.norm(b - a)
        items.append(rod(b - 14 * e, b - 4 * e, FE.hose_radius + 6))
    return Part([solid(i) for i in items])


def vee_duct():
    """Duct over the slot of the engine hatch with a leg to either side of the air intake cap."""
    x1, x0 = FE.vee_front_x, FE.vee_front_x - FE.vee_depth
    z0, z1, w = DECK + 0.5, DECK + 0.5 + FE.vee_height, FE.vee_leg_width / 2
    y = FE.vee_half_width
    s = plan([(x1, -y + 60), (x1, y - 60), (x0, y), (x0, -y)], z0, z1)
    # leg: from the box to the mouth of the trunk
    end = np.array(FE.hose_up[-1], float)
    back = end - np.array(FE.hose_up[-2], float)
    back /= np.linalg.norm(back)                                      # points forward, out of the trunk
    mouth = Plane(tuple(end + 1.0 * back), z_dir=tuple(back))
    foot = Plane((x0 + 6, y - w - 5, (z0 + z1) / 2), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    middle = Plane((-3520, 350, (z0 + z1) / 2 + 6), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    leg = loft([foot * Rectangle(2 * w - 10, z1 - z0 - 2), middle * Rectangle(130, z1 - z0)])
    leg += loft([middle * Rectangle(130, z1 - z0), mouth * Circle(FE.hose_radius)])
    leg += rod(end + 1.0 * back, end + 12.0 * back, FE.hose_radius + 6)
    return solid(s + leg + hu.mirrored(leg))


def toolbox_frame():
    """Bracket of the track tool box on the left, and its two straps."""
    y1 = SIDE - RE.frame_side
    y0, a, d = y1 - RE.frame_width, RE.frame_angle, RE.frame_depth
    t1 = FE.top_t - RE.frame_drop
    t0 = t1 - RE.frame_height
    items = []
    for y, k in ((y0, 1), (y1, -1)):
        items.append(prism_x([(0.2, t1), (50, t1), (d, t0 + RE.frame_lip), (d, t0), (0.2, t0)], y, y + k * 3))
        items.append(block((y, y + k * a), (0.2, 5), (t0, t1)))
        items.append(block((y, y + k * a), (0.2, d), (t0, t0 + 5)))
    items.append(block((y0, y1), (d - 25, d), (t0, t0 + 5)))
    items.append(block((y0, y1), (d - 3, d), (t0 - 25, t0 + 25)))
    top = t0 + 6 + RE.toolbox_height
    for k in (-1, 1):
        y = (y0 + y1) / 2 + k * 85
        items.append(prism_x(band([(0.2, top + 12), (6, top + 1), (d - 6, top + 1), (d + 1, top - 6), (d + 1, t0 - 20)], 2.5), y - 15, y + 15))
        items.append(block((y - 20, y + 20), (d + 3, d + 14), (t0 + 70, t0 + 110)))
    return put(together(items), rear_frame())


def toolbox():
    y1 = SIDE - RE.frame_side
    y = y1 - RE.frame_width / 2
    w, t0, d0 = RE.toolbox_width / 2, FE.top_t - RE.frame_drop - RE.frame_height + 5.5, 7.0
    d1, lid = d0 + RE.toolbox_depth, RE.toolbox_height - 30
    s = block((y - w, y + w), (d0, d1), (t0, t0 + lid)) + block((y - w - 2, y + w + 2), (d0 - 1, d1 + 1.5), (t0 + lid - 4, t0 + lid + 30))
    for k in (-1, 1):
        s += block((y + k * 150 - 14, y + k * 150 + 14), (d1 - 1, d1 + 14), (t0 + lid - 50, t0 + lid + 6))
    s += block((y - 24, y + 24), (d1 - 1, d1 + 10), (t0 + 38, t0 + 86))
    return put(solid(s), rear_frame())


def _jack_t() -> float:
    return FE.top_t - RE.jack_drop


def jack():
    """15 t jack lying on its side, foot to the outside."""
    t, d, r, half = _jack_t(), RE.jack_out, RE.jack_radius, RE.jack_length / 2
    y = (RE.jack_y0 + RE.jack_y1) / 2
    s = rod((y - half + 90, d, t), (y + 160, d, t), r - 8)
    s += rod((y + 60, d, t), (y + 175, d, t), r) + rod((y + 170, d, t), (y + half - 25, d, t), 30)
    s += rod((y + half - 28, d, t), (y + half, d, t), 42)
    foot = Plane((y - half, d, t), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    s += loft([foot * Rectangle(150, 150), Plane((y - half + 24, d, t), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Rectangle(150, 150)])
    s += loft([Plane((y - half + 24, d, t), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Rectangle(140, 140),
               Plane((y - half + 110, d, t), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Rectangle(76, 76)])
    s += rod((y + 110, d, t), (y + 110, d + r + 28, t), 17)             # drive of the ratchet
    return put(solid(s), rear_frame())


def jack_holders():
    t, d, r = _jack_t(), RE.jack_out, RE.jack_radius
    items = []
    for y in (RE.jack_y0, RE.jack_y1):
        # the inner one holds the screw, the outer one the foot
        low = r if y == RE.jack_y1 else 30
        low = 76 if y == RE.jack_y1 else 43
        loop = [(0.3, t - low - 0.5), (d + 82, t - low - 0.5), (d + 82, t + low + 0.5), (0.3, t + low + 0.5)]
        items.append(prism_x(band(loop[::-1], 7), y - 16, y + 16))
    return put(Part([solid(i) for i in items]), rear_frame())


def mudguard_frame():
    """Welded frame above the left rear mudguard, with the two openings."""
    y0, h = RE.mudguard_frame_inner, RE.mudguard_frame_height
    t0 = FE.top_t - (hu.O.rear_top_z - hu.SP.z_rear) / cos(radians(hu.O.rear_angle)) + 5
    s = block((y0, y0 + RE.mudguard_frame_width), (0.2, RE.mudguard_frame_plate), (t0, t0 + h))
    for a, b in ((25, 285), (310, 565)):
        s -= block((y0 + a, y0 + b), (-10, 100), (t0 + 20, t0 + h - 20))
    s += block((y0 + 420, y0 + 480), (0.2, 12), (t0 + 15, t0 + h - 15))            # carrier of the lamp
    s += rod((y0 + 20, 26, t0 + h - 9), (y0 + 570, 26, t0 + h - 9), 9)             # hinge
    return put(solid(s), rear_frame())


def starter_adapter():
    """The two tubes on the centre line and the adapter of the inertia starter stored on them."""
    t = FE.top_t - RE.adapter_drop
    a, r = radians(RE.post_angle), RE.post_spacing / 2
    d0, d1 = RE.post_length, RE.post_length + RE.adapter_plate
    items = []
    for k in (-1, 1):
        p = (k * r * sin(a), t + k * r * cos(a))
        items.append(rod((p[0], 0.3, p[1]), (p[0], d0 + 1, p[1]), RE.post_diameter / 2))
        items.append(rod((p[0], d1 - 1, p[1]), (p[0], d1 + 14, p[1]), 13))
    circles = [Circle(RE.adapter_radius)] + [Pos(0, k * RE.adapter_reach) * Circle(RE.adapter_end) for k in (-1, 1)]
    face = make_hull([e for c in circles for e in c.edges()])
    dish = extrude(face, RE.adapter_plate - 14)
    dish = put(dish, frame((0, d0, t), (0, 1, 0), (-1, 0, 0)))
    items.append(dish)
    items.append(rod((0, d0, t), (0, d1, t), RE.adapter_radius - 22) - rod((0, d1 - 12, t), (0, d1 + 5, t), RE.adapter_radius - 34))
    items.append(rod((0, d0 + 4, t), (0, d1 + 22, t), 38) - rod((0, d0 + 8, t), (0, d1 + 30, t), 24))
    for k in (-1, 1):
        items.append(rod((0, d0 + 4, t + k * RE.adapter_reach), (0, d1 + 2, t + k * RE.adapter_reach), 20))
    return put(together(items), rear_frame())


# ---- roof of the hull ------------------------------------------------------------------

def _grooves(long: bool) -> list[float]:
    """Middle of the grooves from the middle of the base, the outer one first (survey drawing)."""
    return [84.5, 43, -1, -45, -88] if long else [64.5, 23, -22, -63.5]


def _holder_x() -> tuple[float, float]:
    return RO.holder_x, RO.holder_x - RO.holder_pitch


def holders(long: bool):
    """Two clamps for the cable and the rods of the gun brush, drawn on the left."""
    items, w = [], RO.holder_width / 2
    half = (RO.holder_long if long else RO.holder_short) / 2
    g = _grooves(long)
    for x in _holder_x():
        s = block((x - w, x + w), (RO.holder_y - half, RO.holder_y + half), (DECK + 0.2, DECK + RO.holder_height))
        for k, y in enumerate(g):
            outer = k in (0, len(g) - 1)
            r, dz = (18, 9) if outer else (22, 15)
            s -= rod((x - 50, RO.holder_y + y, DECK + RO.holder_height - dz + r), (x + 50, RO.holder_y + y, DECK + RO.holder_height - dz + r), r)
        for y in (-half + 11, half - 11):
            s += disc(x, RO.holder_y + y, 6, DECK + 10, DECK + (RO.holder_stud if y < 0 else RO.holder_clamp_z + 8))
        z = DECK + _clamp_z()
        s += block((x - w, x + w), (RO.holder_y - half, RO.holder_y + half), (z, z + 6))
        items.append(solid(s))
    return Part(items)


def _clamp_z() -> float:
    """The strip lies on the rods, a little above the drawn place."""
    return max(RO.holder_clamp_z, RO.holder_height - 15 + RO.rod_diameter + 0.5)


def cleaning_rods(long: bool):
    mid, r = sum(_holder_x()) / 2, RO.rod_diameter / 2
    z = DECK + RO.holder_height - 15 + r + 0.2
    items = []
    for y in _grooves(long)[1:-1]:
        s = disc(0, 0, r, 0, RO.rod_length - 60) + disc(0, 0, r - 6, 0, RO.rod_length)
        items.append(put(s, frame((mid + RO.rod_length / 2, RO.holder_y + y, z), (-1, 0, 0), (0, 0, 1))))
    return Part([solid(i) for i in items])


def tow_cable(long: bool):
    """32 mm cable, both ends beside the crew hatch, folded once over the engine deck. Drawn on the left."""
    g, x, r = _grooves(long), _holder_x(), RO.cable_diameter / 2
    z = DECK + RO.holder_height - 9 + r + 0.3
    out, inn = RO.holder_y + g[0], RO.holder_y + g[-1]
    flat = DECK + 32
    e0 = (RO.cable_eye_x0 - 30 - RO.cable_eye_length, RO.cable_eye_y0, flat)
    e1 = (RO.cable_eye_x1 - 30 - RO.cable_eye_length, RO.cable_eye_y1, flat)
    line = [e0, (e0[0] - 300, (e0[1] * 2 + out) / 3, flat + 1), (x[0] + 60, out, z), (x[0] - 60, out, z), (x[1] + 60, out, z), (x[1] - 60, out, z)]
    line += [tuple(p) for p in RO.cable_loop]
    line += [(x[1] - 60, inn, z), (x[1] + 60, inn, z), (x[0] - 60, inn, z), (x[0] + 60, inn, z), (e1[0] - 250, (e1[1] * 2 + inn) / 3, flat + 1), e1]
    s = [rope(line, RO.cable_diameter)]
    for e in (e0, e1):
        s.append(eye(e, (1, 0, 0), (0, 0, 1), RO.cable_eye_length, RO.cable_eye_width, 28, 50))
    return Part([solid(i) for i in s])


def cable_length() -> float:
    """Length of the tow cable between the ends of the eyes (mm)."""
    s = max(tow_cable(True).solids(), key=lambda q: q.volume)
    return s.volume / (pi * RO.cable_diameter ** 2 / 4) + 2 * RO.cable_eye_length


def cable_clips():
    """Small clips of the left cable: at the eyes and on the plate above the radiator."""
    items = []
    for x, y in ((RO.cable_eye_x0, RO.cable_eye_y0), (RO.cable_eye_x1, RO.cable_eye_y1)):
        x -= 90                                            # inside the loop
        items.append(block((x - 30, x + 30), (y - 18, y + 18), (DECK + 0.2, DECK + 12)))
        items.append(block((x - 4, x + 14), (y - 15, y + 15), (DECK + 11, DECK + 58)))
        items.append(block((x - 4, x + 60), (y - 15, y + 15), (DECK + 52, DECK + 60)))
    loop = [np.array(p, float) for p in RO.cable_loop]
    for k in (4, 6):
        p, d = (loop[k] + loop[k + 1]) / 2, loop[k + 1] - loop[k]          # here the rope touches the line of the points
        z0 = hu.CO.grille_top_z + 0.2
        top = p[2] + RO.cable_diameter / 2 + 4
        m = frame((p[0], p[1], 0), (0, 0, 1), d)
        q = band([(27, z0), (27, top), (-27, top), (-27, z0)][::-1], 5)
        items.append(put(prism_x(q, -13, 13), m))
    return Part([solid(i) for i in (together(items[:3]), together(items[3:6]), *items[6:])])


def headlight_plate():
    """Welded base of the headlamp and the cap over its cable, left."""
    x, y, a, w = RO.headlight_x, RO.headlight_y, RO.headlight_length / 2, RO.headlight_width / 2
    s = plan([(x - a, y + w), (x + a, y + w), (x + a, y - w + 40), (x + a - 40, y - w), (x - a + 40, y - w), (x - a, y - w + 40)],
             DECK + 0.2, DECK + RO.headlight_plate)
    cap = disc(RO.wire_cap_x, RO.wire_cap_y, RO.wire_cap_radius, DECK + 0.2, DECK + 16)
    cap += disc(RO.wire_cap_x, RO.wire_cap_y, RO.wire_cap_radius - 12, DECK + 15, DECK + 30)
    cap += rod((RO.wire_cap_x, RO.wire_cap_y, DECK + 12), (RO.wire_cap_x, RO.wire_cap_y + 48, DECK + 12), 9)
    return Part([solid(s), solid(cap)])


def _smine_pair(x, y, turn: float):
    a, w = RO.smine_length / 2, RO.smine_width / 2
    out = []
    for k in (-1, 1):
        s = block((-a, a), (-w, w), (0.2, RO.smine_plate)) - disc(-a + 18, 0, 5, 3, 99) - disc(a - 18, 0, 5, 3, 99)
        out.append(Pos(x, y, DECK) * Rot(0, 0, turn) * Pos(0, k * RO.smine_spacing / 2, 0) * s)
    return out


def smine_front():
    """Strips for the mine launcher at the left front corner."""
    return Part([solid(s) for s in _smine_pair(*RO.smine_front, 45)])


def smine_side():
    return Part([solid(s) for s in _smine_pair(*RO.smine_side, 90)])


def smine_rear():
    """The two arms at the left rear corner."""
    z, w, n = DECK + 38, RO.smine_width / 2, RO.smine_arm
    x0 = hu.REAR.x(DECK) + 30
    x1 = x0 + RO.smine_spacing + 10
    arm = block((x0 - w, x0 + w), (SIDE - 62, SIDE - 62 + n), (z, z + RO.smine_plate))
    arm += block((x0 - w, x0 + w), (SIDE - 62, SIDE - 24), (hu.O.rear_top_z + 0.3, z + 1))
    arm2 = block((x1 - w, x1 + w), (SIDE + 26, SIDE - 62 + n), (z, z + RO.smine_plate))
    arm2 += prism_x([(SIDE + 26, z + 1), (SIDE - 82 + n, z + 1), (SIDE + 32, z - 85), (SIDE + 26, z - 85)], x1 - 4, x1 + 4)
    arm2 += block((x1 - 25, x1 + 25), (SIDE + 0.3, SIDE + 27), (z - 90, z + 1))
    return Part([solid(arm), solid(arm2)])


def jack_block():
    """Wooden block below the jack."""
    h = RO.block_size / 2 - 4
    s = block((RO.block_x - h, RO.block_x + h), (RO.block_y - h, RO.block_y + h), (DECK + 0.5, DECK + RO.block_height))
    return solid(s)


def jack_block_stops():
    """Corners and strap of the block."""
    h, items = RO.block_size / 2, []
    for i in (-1, 1):
        for k in (-1, 1):
            x, y = RO.block_x + i * h, RO.block_y + k * h
            s = block((x - i * 4, x + i * 2), (y - k * 42, y + k * 2), (DECK + 0.2, DECK + 45))
            s += block((x - i * 42, x + i * 2), (y - k * 4, y + k * 2), (DECK + 0.2, DECK + 45))
            items.append(solid(s))
    top = DECK + RO.block_height + 0.5
    q = [(RO.block_y - h - 40, DECK + 0.3), (RO.block_y - h - 3, DECK + 0.3), (RO.block_y - h - 3, top), (RO.block_y + h + 3, top),
         (RO.block_y + h + 3, DECK + 0.3), (RO.block_y + h + 40, DECK + 0.3)]
    items.append(solid(prism_x(band(q, 2.5), RO.block_x - 15, RO.block_x + 15)))
    return Part(items)


def antenna_foot() -> np.ndarray:
    """Middle of the rubber foot, about which the post and the rod bend over."""
    return np.array([RO.antenna_x, RO.antenna_y, DECK + RO.antenna_foot_z])


def antenna_base():
    x, y = RO.antenna_x, RO.antenna_y
    return solid(put(hu.spin([(0, 0.3), (44, 0.3), (44, 8), (30, 14), (26, 50), (17, 58), (0, 58)]), frame((x, y, DECK), (0, 0, 1), (1, 0, 0))))


def antenna_post():
    """Bare metal, so that it touches the rod."""
    x, y = RO.antenna_x, RO.antenna_y
    return solid(put(hu.spin([(0, 58.1), (16.9, 58.1), (15, 96), (8, 102), (8, 150), (0, 150)]), frame((x, y, DECK), (0, 0, 1), (1, 0, 0))))


def antenna():
    x, y, z = RO.antenna_x, RO.antenna_y, DECK + 150.2
    return solid(Pos(x, y, z) * Solid.make_cone(6, 1.5, RO.antenna_length))


def antenna_tube():
    """Tube for the spare antennas on the right side plate, lid to the front."""
    y, z, r = RO.tube_y, DECK + RO.tube_radius + 1, RO.tube_radius
    s = rod((RO.tube_x0, y, z), (RO.tube_x1 - 60, y, z), r) + rod((RO.tube_x1 - 62, y, z), (RO.tube_x1, y, z), r + 0.8)
    for x in (RO.tube_x0 + 250, RO.tube_x1 - 330):
        s += block((x - 12, x + 12), (y - 5, y + 30), (DECK + 0.2, DECK + 12))
    return solid(s)


# ---- cable on the left side ---------------------------------------------------------------

def track_cable():
    pts = [(x, SIDE + out, z) for x, out, z in TC.path]
    s = [rope(pts, TC.diameter)]
    for a, b in ((pts[0], pts[1]), (pts[-1], pts[-2])):
        d = np.array(a, float) - np.array(b, float)
        s.append(eye(np.array(a) + d / np.linalg.norm(d) * 0.34 * TC.eye_length, d, (0, 1, 0), TC.eye_length, 50, 11, 24))
    return Part([solid(i) for i in s])


def track_cable_clips():
    items, out = [], SIDE + 46
    for x, z, h in TC.clips:
        q = [(SIDE + 0.3, z + h), (out, z + h), (out, z - h), (SIDE + 0.3, z - h)]
        items.append(solid(prism_x(band(q, 5), x - 15, x + 15)))
    for (x0, _, z0), (x1, _, z1) in ((TC.path[0], TC.path[1]), (TC.path[-1], TC.path[-2])):          # pins in the eyes
        k = 0.96 * TC.eye_length / sqrt((x0 - x1) ** 2 + (z0 - z1) ** 2)
        x, z = x0 + k * (x0 - x1), z0 + k * (z0 - z1)
        items.append(solid(rod((x, SIDE + 0.3, z), (x, SIDE + 34, z), 9) + rod((x, SIDE + 30, z), (x, SIDE + 37, z), 17)))
    return Part(items)


# ---- nose ----------------------------------------------------------------------------------

def _nose_frame(s: float, out: float, y: float = 0.0) -> np.ndarray:
    """x = left, y = down along the upper nose plate, z = out of it."""
    d = hu.NOSE.d
    n = np.array([d[1], -d[0]]) * -1.0
    p = np.array([hu.O.nose_x, hu.O.nose_z]) + s * d + out * n
    down = np.array([d[0], 0, d[1]])
    return frame((p[0], y, p[1]), (n[0], 0, n[1]), np.cross(down, (n[0], 0, n[1])))


def spare_links() -> list[np.ndarray]:
    """Frames of the links of a piece of track that lies across the nose, guide teeth outwards."""
    n, pitch, half = int(NO.links), rg.TR.pitch, rg.TR.width / 2
    return [_nose_frame(half - NO.link_top, rg.link_height() + 0.5, (k - (n - 1) / 2) * pitch) for k in range(n)]


def track_bar():
    """Bar over the links, its ends bent back to the nose."""
    m = _nose_frame(NO.bar_s0 + NO.bar_width / 2, 0)
    half, h, w = 850.0, rg.link_height() + 2, NO.bar_width / 2
    q = band([(half, 0.4), (half, h + NO.bar_plate), (-half, h + NO.bar_plate), (-half, 0.4)], NO.bar_plate)
    # outline in (x, z) of the nose frame
    f = Face(Wire.make_polygon([Vector(a, -w, b) for a, b in q], close=True))
    return put(solid(extrude(f, 2 * w, dir=(0, 1, 0))), m)


def nose_step():
    """Step of the crew: two channels hanging from the bar and a plate on a third."""
    m = _nose_frame(NO.bar_s0, 0)
    y, half, c = NO.step_y, NO.step_width / 2, NO.step_channel
    h = rg.link_height() + 2 + NO.bar_plate + 0.3
    x0 = _nose_x_sign() * y
    items = []
    for k in (-1, 1):
        x = x0 + k * (half - c / 2)
        items.append(block((x - c / 2, x + c / 2), (8, NO.step_drop), (h, h + 20)) - block((x - c / 2 + 5, x + c / 2 - 5), (0, NO.step_drop + 9), (h + 5, h + 40)))
    d = NO.step_drop
    items.append(block((x0 - half, x0 + half), (d - 1, d + 6), (h - 10, h + 85)))
    items.append(block((x0 - half, x0 + half), (d + 5, d + 24), (h + 20, h + 26)) + block((x0 - half, x0 + half), (d + 5, d + 24), (h + 58, h + 64)))
    return put(together(items), m)


def _nose_x_sign() -> float:
    return float(np.sign(_nose_frame(0, 0)[1, 0]))


def glacis_handle():
    x, y, h = NO.handle_x, NO.handle_y, NO.handle_width / 2
    z = hu.GLACIS.z(x)
    pts = [(x, y - h, z + 2), (x, y - h, z + NO.handle_height), (x, y + h, z + NO.handle_height), (x, y + h, z + 2)]
    return solid(bent(pts, 16))


def _glacis_frame() -> np.ndarray:
    """x = right, z = out of the glacis, at the shovel."""
    n = np.array([-hu.GLACIS.d[1], hu.GLACIS.d[0]])
    return frame((NO.shovel_x, 0, hu.GLACIS.z(NO.shovel_x)), (n[0], 0, n[1]), (0, -1, 0))


def _shovel():
    """Shovel lying across the glacis, blade to the right."""
    end = -NO.shovel_y1 - 155                                  # x runs to the right
    z, r = 34, 17
    blade0 = end + NO.shovel_length - 330
    s = rod((end + 10, 0, z), (blade0 + 60, 0, z), r) + rod((end + 12, -55, z), (end + 12, 55, z), 14)
    f = Face(Wire.make_polygon([Vector(a, b, z - 14) for a, b in
                                ((blade0, -105), (blade0 + 210, -110), (blade0 + 330, 0), (blade0 + 210, 110), (blade0, 105))], close=True))
    s += extrude(f, 5, dir=(0, 0, 1)) + loft([Plane((blade0 - 60, 0, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Circle(r),
                                              Plane((blade0 + 130, 0, z - 8), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Circle(5)])
    return solid(s), blade0 - 60


def shovel_handle():
    s, end = _shovel()
    return put(solid(s & block((-BIG, end), (-300, 300), (-300, 300))), _glacis_frame())


def shovel_blade():
    s, end = _shovel()
    return put(solid(s & block((end, BIG), (-300, 300), (-300, 300))), _glacis_frame())


def shovel_clips():
    items = []
    for y in (NO.shovel_y0, NO.shovel_y1):
        x = -y
        q = band([(-34, 0.4), (-19, 0.4), (-19, 53), (19, 53), (19, 0.4), (34, 0.4)], 4)
        items.append(solid(prism_x(q, x - 14, x + 14)))
    return put(Part(items), _glacis_frame())


def towing_holes() -> list[tuple[float, float]]:
    """(x, z) of the holes in the lugs of the lower side plates, front and rear (hull.lower_side)."""
    nose, chin = (hu.O.nose_x, hu.O.nose_z), (hu.O.chin_x, hu.O.chin_z)
    reach = hu.PL.lug_reach / 2
    return [hu._edge(hu.NOSE, hu._along(nose, chin, 0.44), nose, reach)[0], hu._edge(hu.REAR, (hu.REAR.x(815), 815), nose, reach)[0]]


def shackle():
    """Hanging from a pin along Y through the origin."""
    d, t = NO.shackle_rod, hu.PL.lower_side / 2
    w, low = t + d / 2 + 3, -(NO.shackle_length - t - d)
    path = Wire([Edge.make_line((0, -w, 0), (0, -w, low)), Edge.make_three_point_arc((0, -w, low), (0, 0, low - w), (0, w, low)),
                 Edge.make_line((0, w, low), (0, w, 0))])
    s = sweep(Plane((0, -w, 0), z_dir=(0, 0, -1)) * Circle(d / 2), path=path)
    for k in (-1, 1):
        s += rod((0, k * (w - d / 2), 0), (0, k * (w + d / 2), 0), 31)
    s += rod((0, -w - d / 2 - 12, 0), (0, w + d / 2 + 12, 0), hu.PL.lug_hole / 2 - 3)
    return solid(s)


# Closed cases of thin sheet are drawn as solid bodies; their mass is that of the sheet.
SHEET = {"feifel_R": 1.5, "feifel_L": 1.5, "hoses_L": 0.6, "hoses_R": 0.6, "vee_duct": 1.5, "toolbox": 2.0, "antenna_tube": 2.0}


# ---- lists -----------------------------------------------------------------------------------

I4 = np.eye(4)
ON_TURRET = ("bin_", "smoke_")


def _right(make):
    return lambda: _flip(make())


def _flip(shape):
    s = [hu.mirrored(q) for q in shape.solids()]
    return s[0] if len(s) == 1 else Part(s)


def build_parts() -> dict[str, tuple]:
    """part -> (function, group, material)."""
    parts = {
        "bin_body": (bin_body, "stowage", "steel"),
        "bin_lid_L": (bin_lid, "stowage", "steel"), "bin_lid_R": (_right(bin_lid), "stowage", "steel"),
        "bin_straps": (bin_straps, "stowage", "steel"),
        "feifel_R": (lambda: solid(_feifel_right(feifel)), "air", "steel"),
        "feifel_L": (lambda: _flip(solid(_feifel_right(feifel))), "air", "steel"),
        "feifel_mount_R": (lambda: _feifel_right(feifel_mount), "air", "steel"),
        "feifel_mount_L": (lambda: _flip(_feifel_right(feifel_mount)), "air", "steel"),
        "hoses_L": (hoses, "air", "steel"), "hoses_R": (_right(hoses), "air", "steel"),
        "vee_duct": (vee_duct, "air", "steel"),
        "toolbox": (toolbox, "stowage", "steel"), "toolbox_frame": (toolbox_frame, "stowage", "steel"),
        "jack": (jack, "tool", "steel"), "jack_holders": (jack_holders, "bracket", "steel"),
        "mudguard_frame_L": (mudguard_frame, "bracket", "steel"), "mudguard_frame_R": (_right(mudguard_frame), "bracket", "steel"),
        "starter_adapter": (starter_adapter, "tool", "steel"),
        "holders_L": (lambda: holders(False), "bracket", "steel"), "holders_R": (_right(lambda: holders(True)), "bracket", "steel"),
        "cleaning_rods_L": (lambda: cleaning_rods(False), "tool", "wood"),
        "cleaning_rods_R": (_right(lambda: cleaning_rods(True)), "tool", "wood"),
        "tow_cable_L": (lambda: tow_cable(False), "cable", "rope"), "tow_cable_R": (_right(lambda: tow_cable(True)), "cable", "rope"),
        "cable_clips_L": (cable_clips, "bracket", "steel"), "cable_clips_R": (_right(cable_clips), "bracket", "steel"),
        "headlight_plate_L": (headlight_plate, "bracket", "steel"), "headlight_plate_R": (_right(headlight_plate), "bracket", "steel"),
        "smine_front_L": (smine_front, "bracket", "steel"), "smine_front_R": (_right(smine_front), "bracket", "steel"),
        "smine_side_L": (smine_side, "bracket", "steel"),
        "smine_rear_L": (smine_rear, "bracket", "steel"), "smine_rear_R": (_right(smine_rear), "bracket", "steel"),
        "jack_block": (jack_block, "tool", "wood"), "jack_block_stops": (jack_block_stops, "bracket", "steel"),
        "antenna_base": (antenna_base, "antenna", "rubber"), "antenna_post": (antenna_post, "antenna", "bare"),
        "antenna": (antenna, "antenna", "bare"),
        "antenna_tube": (antenna_tube, "antenna", "steel"),
        "track_cable": (track_cable, "cable", "rope"), "track_cable_clips": (track_cable_clips, "bracket", "steel"),
        "track_bar": (track_bar, "bracket", "steel"), "nose_step": (nose_step, "bracket", "steel"),
        "glacis_handle": (glacis_handle, "bracket", "steel"),
        "shovel_handle": (shovel_handle, "tool", "wood"), "shovel_blade": (shovel_blade, "tool", "tool"), "shovel_clips": (shovel_clips, "bracket", "steel"),
        "shackle": (shackle, "tool", "steel"),
    }
    for left, s in ((True, "L"), (False, "R")):
        parts[f"smoke_bracket_{s}"] = (lambda k=left: smoke_bracket(k), "smoke", "steel")
        parts[f"smoke_launcher_{s}"] = (lambda k=left: smoke_launcher(k), "smoke", "steel")
    return parts


def density(material: str) -> float:
    return P["materials"].wood_density if material == "wood" else P["materials"].steel_density


def assembly() -> list[tuple[str, str, np.ndarray]]:
    """(instance, part, matrix). The part "track_link" is the one of the running gear."""
    out = [(n, n, I4) for n in build_parts() if n != "shackle"]
    y = hu.PL.lower_half_width - hu.PL.lower_side / 2
    for (x, z), where in zip(towing_holes(), ("front", "rear")):
        for k, s in ((1, "L"), (-1, "R")):
            out.append((f"shackle_{where}_{s}", "shackle", frame((x, k * y, z), (0, 0, 1), (1, 0, 0))))
    out += [(f"spare_link_{i + 1}", "track_link", m) for i, m in enumerate(spare_links())]
    return out
