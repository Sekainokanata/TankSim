"""Detailed running gear parts of Tiger 131 for acoustics (modal analysis).

Same local axes and units (mm) as running_gear.py, so these parts can replace
the first pilot parts in the assembly one by one:
  * wheels: rotation axis = Z, centre at origin
  * track link: X = pitch direction, Y = across (+Y outer), Z = up,
    wheel path at z = 0, grousers towards -Z

Every new dimension comes from params/running_gear_detail.yaml; the base
dimensions (pitch, width, diameters) still come from running_gear.yaml.
Written 2026-12-16 by the cloud thread of the 戦車シミュレータ channel.
"""
from __future__ import annotations

from math import cos, pi, sin

from build123d import (
    Axis,
    Box,
    Circle,
    Cylinder,
    Part,
    Plane,
    Polygon,
    Pos,
    Rot,
    extrude,
    fillet,
    revolve,
)

from . import running_gear as rg
from .params import load

D = load("running_gear_detail")
TR, SP, RW, ID = rg.TR, rg.SP, rg.RW, rg.P["idler"]
DP, DW, DS, DI = D["track_pin"], D["road_wheel"], D["sprocket"], D["idler"]
STEEL = rg.P["materials"].steel_density


def _revolved(points):
    return revolve(Plane.XZ * Polygon(*points, align=None), Axis.Z)


# --------------------------------------------------------------------------
# Track link
# --------------------------------------------------------------------------
def track_link() -> Part:
    """Since 2026-12-31 the link of the vehicle itself (running_gear.py, after Byrden's dimensioned
    drawing) is as detailed as the modal analysis needs. Its pockets end 1 mm before the rear edge of
    the plate; that skin of 1 mm would ring like a sheet of its own (1.5 kHz and up), so here they go through."""
    keep = TR.pocket_x
    TR.pocket_x = [-(TR.pitch / 2 - rg.eye_radius() - TR.joint_gap) - 1, keep[1]]
    try:
        return rg.track_link()
    finally:
        TR.pocket_x = keep


def track_pin() -> Part:
    r = TR.pin_diameter / 2
    pin = Rot(90, 0, 0) * Cylinder(r, DP.length)
    head = Pos(0, -DP.length / 2 - DP.head_length / 2 + 1, 0) * Rot(90, 0, 0) * Cylinder(
        DP.head_diameter / 2, DP.head_length)
    return pin + head


# --------------------------------------------------------------------------
# Road wheel, early type with rubber tyre
# --------------------------------------------------------------------------
def road_wheel() -> tuple[Part, Part]:
    """(steel wheel, rubber tyre). Dished pressed disc, rim band with two
    flanges holding the tyre, hub flange with 8 bolt holes, hub cap."""
    r_out = RW.diameter / 2
    r_rim = r_out - RW.tyre_thickness
    hw = RW.tyre_width / 2
    dish, th = RW.disc_dish_depth, RW.disc_thickness
    r_hub = RW.hub_diameter / 2
    fb, fh = DW.rim_band_thickness, DW.rim_flange_height
    bore = DW.hub_bore / 2

    tyre = _revolved([(r_rim, -hw), (r_out - 8, -hw), (r_out, -hw + 8),
                      (r_out, hw - 8), (r_out - 8, hw), (r_rim, hw)])
    rim = _revolved([(r_rim - fb, -hw - 4), (r_rim + fh, -hw - 4), (r_rim + fh, -hw),
                     (r_rim, -hw), (r_rim, hw), (r_rim + fh, hw), (r_rim + fh, hw + 4),
                     (r_rim - fb, hw + 4)])
    disc = _revolved([(r_hub - 4, dish), (r_rim - fb + 1, 0), (r_rim - fb + 1, th),
                      (r_hub - 4, dish + th)])
    hf = DW.hub_flange_thickness
    hub = _revolved([(bore, dish - 40), (bore + 22, dish - 40), (bore + 22, dish - hf),
                     (r_hub, dish - hf), (r_hub, dish + th + 6), (bore, dish + th + 6)])
    cap = _revolved([(0, dish + th + 6), (DW.hub_cap_diameter / 2, dish + th + 6),
                     (DW.hub_cap_diameter / 2 - 10, dish + th + 40), (0, dish + th + 46)])
    wheel = rim + disc + hub
    nb = int(RW.hub_bolts)
    rb = (bore + 22 + r_hub) / 2
    for k in range(nb):
        a = 2 * pi * k / nb
        wheel -= Pos(rb * cos(a), rb * sin(a), dish) * Cylinder(9, 120)
    wheel += cap
    return wheel, tyre


# --------------------------------------------------------------------------
# Drive sprocket
# --------------------------------------------------------------------------
def _tooth_ring_2d(r_tip, r_pitch, r_inner, n, seat_r):
    """Toothed ring outline: a circular seat for the link bar at each pin
    position, flanks opening outwards (involute-like straight flare as in
    running_gear.py) and tooth tips rounded with tooth_tip_radius."""
    ring = Circle(r_tip) - Circle(r_inner)
    step = 2 * pi / n
    tip_gap = seat_r + 16.0
    for k in range(n):
        a = k * step
        ring -= Pos(r_pitch * cos(a), r_pitch * sin(a)) * Circle(seat_r)
        flare = Polygon((r_pitch, -seat_r), (r_tip + 20, -tip_gap),
                        (r_tip + 20, tip_gap), (r_pitch, seat_r), align=None)
        ring -= Rot(0, 0, k * 360 / n) * flare
    tips = [v for v in ring.vertices()
            if (v.X ** 2 + v.Y ** 2) ** 0.5 > r_pitch + 20]
    try:
        ring = fillet(tips, DS.tooth_tip_radius)
    except Exception:  # keep sharp tips if the kernel refuses
        pass
    return ring


def sprocket() -> Part:
    n = int(SP.teeth)
    r_tip = SP.outer_diameter / 2
    r_pitch = rg.sprocket_pitch_radius()
    seat_r = DS.seat_radius
    r_inner = r_pitch - seat_r - 50.0
    ring2d = _tooth_ring_2d(r_tip, r_pitch, r_inner, n, seat_r)
    step = 2 * pi / n
    for k in range(n):  # one bolt under each tooth (Byrden)
        a = (k + 0.5) * step
        ring2d -= Pos((r_inner + 22) * cos(a), (r_inner + 22) * sin(a)) * Circle(9)
    ring = extrude(ring2d, amount=SP.ring_thickness / 2, both=True)
    half = SP.ring_spacing / 2
    body = Pos(0, 0, half) * ring + Pos(0, 0, -half) * ring

    # Cast carriers with spokes behind each ring
    r_hub = SP.hub_diameter / 2
    ct = DS.carrier_thickness
    disc2d = Circle(r_inner + 40) - Circle(r_hub - 5)
    spokes = int(SP.spokes)
    rm = (r_hub + r_inner) / 2
    for k in range(spokes):
        a = (k + 0.5) * 2 * pi / spokes
        disc2d -= Pos(rm * cos(a), rm * sin(a)) * Circle((r_inner - r_hub) * 0.28)
    for k in range(n):  # bolt holes matching the ring
        a = (k + 0.5) * step
        disc2d -= Pos((r_inner + 22) * cos(a), (r_inner + 22) * sin(a)) * Circle(9)
    disc = extrude(disc2d, amount=ct / 2, both=True)
    z_disc = half - SP.ring_thickness / 2 - ct / 2
    body += Pos(0, 0, z_disc) * disc + Pos(0, 0, -z_disc) * disc

    # Hub tube with a flange for the final drive
    bore = DS.hub_bore / 2
    hub = Cylinder(r_hub, SP.ring_spacing + 20) - Cylinder(bore, SP.ring_spacing + 40)
    flange = Pos(0, 0, -half - 10) * (Cylinder(r_hub + 40, 24) - Cylinder(bore, 30))
    nf = int(DS.flange_bolts)
    for k in range(nf):
        a = 2 * pi * k / nf
        flange -= Pos((r_hub + 20) * cos(a), (r_hub + 20) * sin(a), -half - 10) * Cylinder(10, 40)
    return body + hub + flange


# --------------------------------------------------------------------------
# Idler
# --------------------------------------------------------------------------
def idler() -> Part:
    r_out = ID.diameter / 2
    half = ID.rim_spacing / 2
    rw, rt = ID.rim_width / 2, ID.rim_thickness
    r_hub = ID.hub_diameter / 2
    dt = DI.disc_thickness
    bore = DI.hub_bore / 2
    off = DI.dish_offset
    rim = _revolved([(r_out - rt, -rw), (r_out - 6, -rw), (r_out, -rw + 8), (r_out, rw - 8),
                     (r_out - 6, rw), (r_out - rt, rw)])
    body = None
    n = int(ID.spokes)
    rm = (r_hub + r_out - rt) / 2
    for side in (-1, 1):
        # dished disc: conical from hub (offset inwards) to the rim
        zr = side * half
        zh = side * (half - off)
        pts = [(r_hub - 4, zh - dt / 2), (r_out - rt + 2, zr - dt / 2),
               (r_out - rt + 2, zr + dt / 2), (r_hub - 4, zh + dt / 2)]
        disc = _revolved(pts)
        for k in range(n):
            a = (k + 0.5) * 2 * pi / n
            disc -= Pos(rm * cos(a), rm * sin(a), (zr + zh) / 2) * Cylinder(
                (r_out - rt - r_hub) * 0.28, 200)
        part = Pos(0, 0, zr) * rim + disc
        body = part if body is None else body + part
    hub = Cylinder(r_hub, 2 * half + 40) - Cylinder(bore, 2 * half + 60)
    return body + hub
