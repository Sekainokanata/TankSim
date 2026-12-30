"""Running gear parts of Tiger 131 (first pilot).

Units are millimetres. Local axes of each part:
  * wheels (sprocket, road wheel): rotation axis = Z, wheel centre at origin;
    sprocket: +Z = outer side, the hollow for the final drive faces -Z
  * track link: X = direction of travel (pitch), Y = across the track
    (+Y = outer side, away from the hull), Z = up; the wheel path is the
    top face (z = 0), the bar points to -Z. The link is asymmetric: guide
    teeth and sprocket windows are centred on the original 520 mm section,
    which sits on the hull side (see track_centre_offset()).
  * swing arm and torsion bar: torsion axis = Y

Shapes are deliberately simple where the source material says nothing;
every such dimension is marked "estimated" in params/running_gear.yaml.
"""
from __future__ import annotations

from math import cos, pi, radians, sin

from build123d import (
    Align,
    Axis,
    Box,
    Circle,
    Cylinder,
    Part,
    Plane,
    Polygon,
    Pos,
    Rectangle,
    Rot,
    extrude,
    revolve,
)

from .params import load

P = load("running_gear")
FD = load("final_drive")["output_spline"]
TR, SP, RW, SU = P["track"], P["sprocket"], P["road_wheel"], P["suspension"]


def _rev(*rz):
    """Solid of revolution about Z from a closed (r, z) polygon."""
    return revolve(Plane.XZ * Polygon(*rz, align=None), Axis.Z)


def track_centre_offset() -> float:
    """Y of the 520 mm section centre (guide teeth, sprocket, wheel rows)
    relative to the centre of the full 725 mm link. Negative = hull side."""
    return -(TR.width - TR.inner_section_width) / 2


def eye_radius() -> float:
    """Outer radius of the hinge eyes around the track pin."""
    return TR.eye_diameter / 2


def pin_depth() -> float:
    """Depth of the pin axis below the wheel path. The hinge eyes are flush
    with the wheel path, so wheels never ride on them."""
    return eye_radius()


def link_height() -> float:
    """Wheel path to ground contact (tip of the bar)."""
    return TR.link_height


def sprocket_pitch_radius() -> float:
    """Radius of the circle through the track pin centres on the sprocket."""
    return TR.pitch / (2 * sin(pi / SP.teeth))


# --------------------------------------------------------------------------
# Drive sprocket
# --------------------------------------------------------------------------
def sprocket() -> Part:
    n = int(SP.teeth)
    r_tip = SP.outer_diameter / 2
    r_pitch = sprocket_pitch_radius()
    seat_r = 36.0  # radius of the tooth gap where the link bar sits (estimated)
    r_inner = r_tip * SP.ring_inner_ratio
    step = 2 * pi / n

    ring2d = Circle(r_tip) - Circle(r_inner)
    tip_gap = SP.gap_at_tip  # half width of the gap at the tooth tip
    for k in range(n):  # tooth gaps centred on the pin positions, open outwards
        a = k * step
        ring2d -= Pos(r_pitch * cos(a), r_pitch * sin(a)) * Circle(seat_r)
        flare = Polygon((r_pitch, -seat_r), (r_tip, -tip_gap), (r_tip + 20, -tip_gap),
                        (r_tip + 20, tip_gap), (r_tip, tip_gap), (r_pitch, seat_r), align=None)
        ring2d -= Rot(0, 0, k * 360 / n) * flare
    for k in range(n):  # one bolt under each tooth (Byrden)
        a = (k + 0.5) * step
        ring2d -= Pos((r_inner + 22) * cos(a), (r_inner + 22) * sin(a)) * Circle(8)
    ring = extrude(ring2d, amount=SP.ring_thickness / 2, both=True)

    half = SP.ring_spacing / 2
    body = Pos(0, 0, half) * ring + Pos(0, 0, -half) * ring

    # Hourglass body (Heft 60 plate 19): closed cone on the hull side, open to
    # take the final drive housing; ten windows on the outer side (+Z)
    t, rw = SP.body_wall, SP.waist_diameter / 2
    zf = half - SP.ring_thickness / 2             # inner faces of the toothed rings
    rf = r_inner + 38                             # bolting flange
    r_fl = r_inner - 14
    r_g = 281.0                                   # clears the guide horns (r 286, z -130..-100)
    outer = [(rf, -zf), (rf, -zf + 14), (r_fl + t, -zf + 18), (r_g, -138), (r_g, -92), (240, -58),
             (rw + 6, -15),
             (rw, 20), (rw + 14, 80), (r_fl - 32, zf - 34), (r_fl + 6, zf - 14), (rf, zf - 14), (rf, zf)]
    inner = [(r_fl, zf), (r_fl - 44, zf - 34), (rw + 14 - t, 80), (rw - t, 20), (rw + 6 - t, -15),
             (240 - t, -58), (r_g - t, -92), (r_g - t, -138), (r_fl, -zf + 18), (r_fl, -zf)]
    shell = _rev(*outer, *inner)
    spokes = int(SP.spokes)
    for k in range(spokes):
        a = (k + 0.5) * 360 / spokes
        shell -= Rot(0, 0, a) * Pos((rw + r_inner) / 2, 0, 133) * extrude(
            Plane.YZ * Polygon((-32, -38), (32, -38), (58, 42), (-58, 42), align=None),
            amount=110, both=True)
    r_hub, r_spl = SP.hub_diameter / 2, FD.outer_diameter / 2
    hub = _rev((r_spl - 6, 14), (r_hub, 14), (r_hub, 36), (rw - 3, 28), (rw - 3, 46),
               (r_hub, 56), (r_hub, 136), (r_spl - 6, 136))
    grooves, w = None, pi * (r_spl - 3) / FD.teeth + 0.4
    for k in range(int(FD.teeth)):
        g = Rot(0, 0, 360 * k / FD.teeth) * Pos(r_spl - 4, 0, 75) * Box(9, w, 140)
        grooves = g if grooves is None else grooves + g
    hub -= grooves + Pos(0, 0, 75) * Cylinder(r_spl - 5.7, 140)
    return body + shell + hub


# --------------------------------------------------------------------------
# Track link
# --------------------------------------------------------------------------
def _across(a: float, b: float, x0: float, x1: float, z0: float, z1: float) -> Part:
    """Box between two distances from the hull end of the link."""
    w = TR.width / 2
    return Pos((x0 + x1) / 2, (a + b) / 2 - w, (z0 + z1) / 2) * Box(x1 - x0, b - a, z1 - z0)


def track_link() -> Part:
    """One link (Byrden's dimensioned drawing, the Bovington photograph). The wheel path is z = 0;
    below it lie the hinge eyes, ribs with deep pockets between them, and one tall bar beside the
    joint on the +X side."""
    p, w, h = TR.pitch, TR.width, TR.link_height
    r, zp, web = eye_radius(), -pin_depth(), -TR.web_depth
    big = 2 * w

    def along(d, x, y0, y1):
        return Pos(x, (y0 + y1) / 2 - w / 2, zp) * Rot(90, 0, 0) * Cylinder(d, y1 - y0)

    half = p / 2 - r - TR.joint_gap                    # the plate and the ribs end before the eyes of the neighbours
    body = _across(0, w, -half, half, web, 0)
    # the outer end of the plate thins out to the edge of the wheel path
    (y0, y1), (d0, d1) = TR.wing, TR.wing_depth
    body -= extrude(Plane.YZ * Polygon((y0 - w / 2, -d0), (y1 - w / 2, -d1), (w / 2 + 5, -d1), (w / 2 + 5, -h), (y0 - w / 2, -h),
                                       align=None), amount=big, both=True)
    # eyes: numbers are pairs of distances from the hull end, the front ones on the side of the bar
    for x, spans in ((p / 2, TR.eyes_front), (-p / 2, TR.eyes_rear)):
        for a, b in zip(spans[::2], spans[1::2]):
            a, b = a + TR.eye_side_gap / 2, b - TR.eye_side_gap / 2
            body += along(r, x, a, b) + _across(a, b, min(x, 0), max(x, 0), zp, 0)

    # the bar: seen from the front flat in the middle and round at both ends, with three shallow notches
    (a0, a1), (b0, b1), (za, zb) = TR.bar_start, TR.bar_end, TR.bar_end_height
    n = 12
    tip = [(a0 + (a1 - a0) * k / n, za * (1 - k / n) ** 2) for k in range(n + 1)]
    for a, b in zip(TR.notches[::2], TR.notches[1::2]):
        d = TR.notch_depth
        tip += [(a, 0), (a + d, d), (b - d, d), (b, 0)]
    tip += [(b0 + (b1 - b0) * k / n, zb * (k / n) ** 2) for k in range(n + 1)]
    front = Plane.YZ * Polygon(*[(y - w / 2, z - h) for y, z in tip], (b1 - w / 2, web + 6), (a0 - w / 2, web + 6), align=None)
    f, d, xb = TR.bar_flat / 2, TR.bar_draft, TR.bar_x
    side = Plane.XZ * Polygon((xb - f - d, web), (xb - f, -h), (xb + f, -h), (xb + f + d, web), (xb + f + d, web + 6), (xb - f - d, web + 6), align=None)
    bar = extrude(front, amount=big, both=True) & extrude(side, amount=big, both=True)
    # room for the teeth of the sprocket, through the whole link behind the bar
    holes = TR.sprocket_holes
    for a, b in zip(holes[::2], holes[1::2]):
        lo_, hi = (a - 1 if a == 0 else a), b
        body -= _across(lo_, hi, -half - 5, half + 5, -h - 1, 1)
        bar -= _across(lo_, hi, -half, TR.tooth_room, -h - 1, 1) + _across(lo_, hi, -half, half + 20, web, 1)
    body += bar

    for a, b in zip(TR.pockets[::2], TR.pockets[1::2]):
        body -= _across(a, b, TR.pocket_x[0], TR.pocket_x[1], -h, -TR.pocket_plate)

    # strap round the outer hole: a flat U from rib to rib under the tip of the tooth
    (y0, y1), (x0, x1), t = TR.strap_y, TR.strap_x, TR.strap_thickness
    c, m = (y0 + y1) / 2 - w / 2, 16
    under = [(c + (y1 - y0) / 2 * (2 * k / m - 1), TR.strap_depth + (TR.web_depth - TR.strap_depth) * abs(2 * k / m - 1) ** 4) for k in range(m + 1)]
    q = [(y, -z) for y, z in under] + [(y, -z + t) for y, z in reversed(under)]
    body += Pos((x0 + x1) / 2, 0, 0) * extrude(Plane.YZ * Polygon(*q, align=None), amount=(x1 - x0) / 2, both=True)

    # room for the eyes of the neighbours, and the pins
    for x, spans in ((p / 2, TR.eyes_rear), (-p / 2, TR.eyes_front)):
        for a, b in zip(spans[::2], spans[1::2]):
            body -= along(r + TR.joint_gap, x, a - TR.eye_side_gap / 2, b + TR.eye_side_gap / 2)
    for x in (p / 2, -p / 2):
        body -= along(TR.pin_diameter / 2 + 0.5, x, -10, w + 10)

    # Two guide teeth, tapered towards the tip
    gl, gh = TR.guide_tooth_length / 2, TR.guide_tooth_height
    profile = Plane.XZ * Polygon((-gl, -TR.pocket_plate), (gl, -TR.pocket_plate), (gl * 0.55, gh), (-gl * 0.55, gh), align=None)
    tooth = extrude(profile, amount=TR.guide_tooth_thickness / 2, both=True)
    yc = track_centre_offset()
    for k in (-1, 1):
        body += Pos(0, yc + k * TR.guide_tooth_offset, 0) * tooth
    return body.solids()[0] if len(body.solids()) == 1 else body


# --------------------------------------------------------------------------
# Road wheel (early type with rubber tyre)
# --------------------------------------------------------------------------
def _revolved(points: list[tuple[float, float]]) -> Part:
    """Revolve a closed (radius, axial) outline about the Z axis."""
    face = Plane.XZ * Polygon(*points, align=None)
    return revolve(face, Axis.Z)


def road_wheel() -> tuple[Part, Part]:
    """Return (steel wheel, rubber tyre) as separate bodies for materials."""
    r_out = RW.diameter / 2
    r_rim = r_out - RW.tyre_thickness
    hw = RW.tyre_width / 2
    dish, th = RW.disc_dish_depth, RW.disc_thickness
    r_hub = RW.hub_diameter / 2

    tyre = _revolved([(r_rim, -hw), (r_out - 6, -hw), (r_out, -hw + 6),
                      (r_out, hw - 6), (r_out - 6, hw), (r_rim, hw)])
    rim = _revolved([(r_rim - 14, -hw), (r_rim, -hw), (r_rim, hw), (r_rim - 14, hw)])
    disc = _revolved([(r_hub, dish), (r_rim - 13, 0), (r_rim - 13, th),
                      (r_hub, dish + th)])
    hub = _revolved([(48, dish - 30), (r_hub, dish - 30), (r_hub, dish + th + RW.hub_proud),
                     (48, dish + th + RW.hub_proud)])
    wheel = rim + disc + hub
    nb = int(RW.hub_bolts)
    for k in range(nb):
        a = 2 * pi * k / nb
        r = (48 + r_hub) / 2
        wheel -= Pos(r * cos(a), r * sin(a), dish) * Cylinder(9, 200)
    return wheel, tyre


# --------------------------------------------------------------------------
# Idler (double rim straddling the guide teeth)
# --------------------------------------------------------------------------
def idler() -> Part:
    ID = P["idler"]
    r_out = ID.diameter / 2
    half = ID.rim_spacing / 2
    rw, rt = ID.rim_width / 2, ID.rim_thickness
    r_hub = ID.hub_diameter / 2
    rim = _revolved([(r_out - rt, -rw), (r_out, -rw + 8), (r_out, rw - 8), (r_out - rt, rw)])
    disc2d = Circle(r_out - rt + 2) - Circle(r_hub - 5)
    n = int(ID.spokes)
    rm = (r_hub + r_out - rt) / 2
    for k in range(n):
        a = (k + 0.5) * 2 * pi / n
        disc2d -= Pos(rm * cos(a), rm * sin(a)) * Circle((r_out - rt - r_hub) * 0.3)
    disc = extrude(disc2d, amount=6, both=True)
    body = None
    for side in (-1, 1):
        part = Pos(0, 0, side * half) * rim + Pos(0, 0, side * (half - rw + 6)) * disc
        body = part if body is None else body + part
    hub = Cylinder(r_hub, 2 * half + 40) - Cylinder(r_hub - 25, 2 * half + 60)
    return body + hub


# --------------------------------------------------------------------------
# Swing arm and torsion bar
# --------------------------------------------------------------------------
def swing_arm(stub_length: float = 380.0) -> Part:
    """Arm in its own frame: torsion axis along Y at the origin, wheel axle
    parallel to Y at (arm_length, 0, 0); the arm body spans y = 0..thickness and
    the axle stub continues outwards (+Y) by stub_length. The static angle
    is applied when the suspension is assembled."""
    L, T = SU.arm_length, SU.arm_thickness
    boss = Pos(0, T / 2, 0) * Rot(90, 0, 0) * Cylinder(SU.arm_pivot_boss_radius, T)
    beam = Pos(L / 2, T / 2, 0) * Box(L, T * 0.65, 110)
    axle_boss = Pos(L, T / 2, 0) * Rot(90, 0, 0) * Cylinder(SU.arm_axle_boss_radius, T)
    axle = Pos(L, T + stub_length / 2, 0) * Rot(90, 0, 0) * Cylinder(45, stub_length)
    arm = boss + beam + axle_boss + axle
    arm -= Pos(0, T / 2, 0) * Rot(90, 0, 0) * Cylinder(SU.spline_arm_end_od / 2, T + 20)
    return arm


def _spline(od: float, teeth: int, length: float) -> Part:
    r_o, r_i = od / 2, od / 2 - 2.5
    pts = []
    for k in range(teeth):
        a0 = 2 * pi * k / teeth
        da = 2 * pi / teeth
        for frac, r in ((0.0, r_i), (0.2, r_o), (0.6, r_o), (0.8, r_i)):
            a = a0 + frac * da
            pts.append((r * cos(a), r * sin(a)))
    return extrude(Polygon(*pts, align=None), amount=length)


def torsion_bar(end_bar: bool = False) -> Part:
    """Bar along +Y from the hull end (y = 0) to the arm end."""
    d = SU.torsion_bar_diameter_end if end_bar else SU.torsion_bar_diameter
    L, ls = SU.torsion_bar_length, SU.spline_length
    shaft = Pos(0, L / 2, 0) * Rot(90, 0, 0) * Cylinder(d / 2, L - 2 * ls)
    hull_end = Rot(-90, 0, 0) * _spline(SU.spline_hull_end_od, int(SU.spline_hull_end_teeth), ls)
    arm_end = Pos(0, L - ls, 0) * Rot(-90, 0, 0) * _spline(
        SU.spline_arm_end_od, int(SU.spline_arm_end_teeth), ls)
    return shaft + hull_end + arm_end


def mass_kg(part: Part, density: float) -> float:
    return part.volume * 1e-9 * density
