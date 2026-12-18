"""Running gear parts of Tiger 131 (first pilot).

Units are millimetres. Local axes of each part:
  * wheels (sprocket, road wheel): rotation axis = Z, wheel centre at origin
  * track link: X = direction of travel (pitch), Y = across the track
    (+Y = outer side, away from the hull), Z = up; the wheel path is the
    top face (z = 0), grousers point to -Z. The link is asymmetric: guide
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
TR, SP, RW, SU = P["track"], P["sprocket"], P["road_wheel"], P["suspension"]


def track_centre_offset() -> float:
    """Y of the 520 mm section centre (guide teeth, sprocket, wheel rows)
    relative to the centre of the full 725 mm link. Negative = hull side."""
    return -(TR.width - TR.inner_section_width) / 2


def knuckle_radius() -> float:
    """Outer radius of the hinge eyes around the track pin."""
    return TR.pin_diameter / 2 + 16


def pin_depth() -> float:
    """Depth of the pin axis below the wheel path. The hinge eyes are flush
    with the wheel path, so wheels never ride on them."""
    return knuckle_radius()


def link_height() -> float:
    """Wheel path to ground contact (bottom of the grousers)."""
    return 2 * knuckle_radius() + TR.grouser_height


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
    r_inner = r_pitch - seat_r - 50.0
    step = 2 * pi / n

    ring2d = Circle(r_tip) - Circle(r_inner)
    tip_gap = seat_r + 16.0  # half width of the gap at the tooth tip (estimated)
    for k in range(n):  # tooth gaps centred on the pin positions, open outwards
        a = k * step
        ring2d -= Pos(r_pitch * cos(a), r_pitch * sin(a)) * Circle(seat_r)
        flare = Polygon((r_pitch, -seat_r), (r_tip + 20, -tip_gap),
                        (r_tip + 20, tip_gap), (r_pitch, seat_r), align=None)
        ring2d -= Rot(0, 0, k * 360 / n) * flare
    for k in range(n):  # one bolt under each tooth (Byrden)
        a = (k + 0.5) * step
        ring2d -= Pos((r_inner + 22) * cos(a), (r_inner + 22) * sin(a)) * Circle(8)
    ring = extrude(ring2d, amount=SP.ring_thickness / 2, both=True)

    half = SP.ring_spacing / 2
    body = Pos(0, 0, half) * ring + Pos(0, 0, -half) * ring

    # Carrier discs with spokes, one behind each toothed ring
    r_hub = SP.hub_diameter / 2
    disc2d = Circle(r_inner + 40) - Circle(r_hub - 5)
    spokes = int(SP.spokes)
    for k in range(spokes):
        a = (k + 0.5) * 2 * pi / spokes
        rm = (r_hub + r_inner) / 2
        disc2d -= Pos(rm * cos(a), rm * sin(a)) * Circle((r_inner - r_hub) * 0.28)
    disc = extrude(disc2d, amount=9, both=True)
    z_disc = half - SP.ring_thickness / 2 - 9
    body += Pos(0, 0, z_disc) * disc + Pos(0, 0, -z_disc) * disc

    hub = Cylinder(r_hub, SP.ring_spacing + 20) - Cylinder(r_hub - 25, SP.ring_spacing + 40)
    return body + hub


# --------------------------------------------------------------------------
# Track link
# --------------------------------------------------------------------------
def track_link(plate_thickness: float | None = None) -> Part:
    """One link. The hinge eyes are flush with the wheel path (z = 0), the
    plate lies at the bottom of the eyes and the grousers below it."""
    p, w = TR.pitch, TR.width
    t = plate_thickness or TR.plate_thickness
    pin_r = TR.pin_diameter / 2
    kr = knuckle_radius()
    z_axis = -pin_depth()
    z_plate_top = -2 * kr + t

    link = Pos(0, 0, -2 * kr + t / 2) * Box(p - 2 * kr - 4, w, t)

    k = int(TR.knuckle_count)
    seg = w / k
    for i in range(k):
        x = p / 2 if i % 2 == 0 else -p / 2
        y = -w / 2 + seg * (i + 0.5)
        knuckle = Pos(x, y, z_axis) * Rot(90, 0, 0) * Cylinder(kr, seg - 4)
        web = Pos(x / 2, y, -2 * kr + t / 2) * Box(abs(x), seg - 4, t)
        link += knuckle + web
    for x in (p / 2, -p / 2):
        link -= Pos(x, 0, z_axis) * Rot(90, 0, 0) * Cylinder(pin_r + 0.5, w + 10)

    # Two guide teeth, rising from the plate to guide_tooth_height above
    # the wheel path, tapered towards the tip
    gl, gh = TR.guide_tooth_length / 2, TR.guide_tooth_height
    profile = Plane.XZ * Polygon((-gl, z_plate_top), (gl, z_plate_top), (gl * 0.55, gh),
                                 (-gl * 0.55, gh), align=None)
    tooth = extrude(profile, amount=TR.guide_tooth_thickness / 2, both=True)
    yc = track_centre_offset()
    for side in (-1, 1):
        link += Pos(0, yc + side * TR.guide_tooth_offset, 0) * tooth

    # Two transverse grousers on the ground side
    for x in (-p * 0.18, p * 0.18):
        link += Pos(x, 0, -2 * kr - TR.grouser_height / 2) * Box(18, w, TR.grouser_height)

    # Windows for the sprocket teeth, cut through the whole link
    depth = link_height()
    for side in (-1, 1):
        link -= Pos(0, yc + side * TR.sprocket_window_offset, -depth / 2) * Box(
            TR.sprocket_window_width, SP.ring_thickness + 8, depth + 2
        )
    return link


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
    hub = _revolved([(48, dish - 30), (r_hub, dish - 30), (r_hub, dish + th + 20),
                     (48, dish + th + 20)])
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
    boss = Pos(0, T / 2, 0) * Rot(90, 0, 0) * Cylinder(75, T)
    beam = Pos(L / 2, T / 2, 0) * Box(L, T * 0.65, 110)
    axle_boss = Pos(L, T / 2, 0) * Rot(90, 0, 0) * Cylinder(70, T)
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
