"""Tiger 131 hull and turret armour (build123d).

Frame (mm): X forward, origin at the first road-wheel axle (same as the
running-gear CAD); Y left, origin on the vehicle centre line; Z up, origin
on the ground. Every dimension comes from params/hull.yaml.

Three kinds of solid are built:
  * armour: the steel plates (outer envelope minus the inner cavity),
  * cavity: the air inside, split into compartments for the interior sound,
  * envelope: closed outer surfaces for the boundary-element model
    (hull, turret, mantlet, mufflers and the running-gear blocks).
"""
from __future__ import annotations

from math import atan2, acos, cos, degrees, radians, sin, tan, hypot

from build123d import (Axis, Box, Cylinder, Location, Plane, Polygon, Pos, Rot,
                       Part, Solid, extrude, Circle, Wire, Face, make_face,
                       Line, ThreePointArc, Sketch, offset, Kind, fillet)

from .params import load

P = load("hull")
OV, LH, SS, TR, TU, GN, MB, EX, ED = (P["overall"], P["lower_hull"], P["superstructure"],
                                      P["turret_ring"], P["turret"], P["gun"],
                                      P["muzzle_brake"], P["exhaust"], P["engine_deck"])


# --------------------------------------------------------------------------
# 2-D helpers in the side plane (x, z)
# --------------------------------------------------------------------------
def _line_intersect(p1, d1, p2, d2):
    """Intersection of p1 + t d1 and p2 + s d2 (2-D)."""
    den = d1[0] * d2[1] - d1[1] * d2[0]
    t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
    return (p1[0] + t * d1[0], p1[1] + t * d1[1])


def inset_polygon(pts, thick):
    """Move every edge of a counter-clockwise polygon inwards by its own
    plate thickness and return the new corner points."""
    n = len(pts)
    lines = []
    for i in range(n):
        p, q = pts[i], pts[(i + 1) % n]
        dx, dz = q[0] - p[0], q[1] - p[1]
        L = hypot(dx, dz)
        nx, nz = -dz / L, dx / L  # left normal = inward for CCW
        lines.append(((p[0] + nx * thick[i], p[1] + nz * thick[i]), (dx, dz)))
    return [_line_intersect(*lines[i - 1], *lines[i]) for i in range(n)]


def lower_profile():
    """Outer side profile of the lower hull (between the tracks), CCW in (x, z),
    with the plate thickness of each edge."""
    zb = OV.ground_clearance
    xt, zt = LH.nose_top
    x_nb = xt - (zt - LH.nose_bottom_z) * tan(radians(LH.nose_angle))
    x_ln = x_nb - (LH.nose_bottom_z - zb) * tan(radians(LH.lower_nose_angle))
    xf = xt - LH.glacis_depth
    zf = zt + LH.glacis_depth * tan(radians(90 - LH.glacis_angle))
    zr = OV.hull_height
    xft = xf - (zr - zf) * tan(radians(SS.front_angle))
    xrt = LH.rear_plate_top_x
    xrb = xrt + (zr - LH.rear_plate_bottom_z) * tan(radians(LH.rear_angle))
    pts = [(LH.rear_bottom_x, zb), (x_ln, zb), (x_nb, LH.nose_bottom_z), (xt, zt),
           (xf, zf), (xft, zr), (xrt, zr), (xrb, LH.rear_plate_bottom_z)]
    th = [LH.belly_thickness, LH.lower_nose_thickness, LH.nose_thickness,
          LH.glacis_thickness, SS.front_thickness, SS.roof_thickness,
          LH.rear_thickness, LH.rear_bottom_thickness]
    names = ["belly", "lower_nose", "upper_nose", "glacis", "front_plate", "roof",
             "rear_plate", "rear_bottom"]
    return pts, th, names


def sponson_profile():
    """Side profile of the parts over the tracks, CCW: the floor line (superstructure.
    sponson_floor, front to rear) from the rear plate to the front plate, then the roof."""
    zr = OV.hull_height
    pts_l, _, _ = lower_profile()
    xf, zf = pts_l[4]
    floor = [tuple(p) for p in SS.sponson_floor]
    z0, (xa, za), (xb, zb) = floor[0][1], floor[-2], floor[-1]
    x_front = xf + (zf - z0) * tan(radians(SS.front_angle))
    ta, slope = tan(radians(LH.rear_angle)), (za - zb) / (xa - xb)
    xrt = LH.rear_plate_top_x                  # the floor line carried on to the rear plate
    x_rear = (xrt + (zr - zb + slope * xb) * ta) / (1 + slope * ta)
    pts = [(x_rear, zb + slope * (x_rear - xb))] + floor[-2:0:-1] + [(x_front, z0), pts_l[5], (xrt, zr)]
    k = len(floor) - 1
    th = [SS.sponson_floor_thickness] * k + [SS.front_thickness, SS.roof_thickness, LH.rear_thickness]
    names = [f"sponson_floor_{i + 1}" for i in range(k)] + ["front_plate", "roof", "rear_plate"]
    return pts, th, names


def _extrude_xz(pts, half_width) -> Part:
    """Extrude an (x, z) polygon symmetrically along Y."""
    face = Plane.XZ * Polygon(*pts, align=None)
    return extrude(face, amount=half_width, both=True)


# --------------------------------------------------------------------------
# Hull
# --------------------------------------------------------------------------
def hull_outer() -> Part:
    lo, _, _ = lower_profile()
    sp, _, _ = sponson_profile()
    return _extrude_xz(lo, LH.outer_half_width) + _extrude_xz(sp, SS.outer_half_width)


def hull_inner() -> Part:
    lo, lt, _ = lower_profile()
    sp, st, _ = sponson_profile()
    a = _extrude_xz(inset_polygon(lo, lt), LH.outer_half_width - LH.side_thickness)
    b = _extrude_xz(inset_polygon(sp, st), SS.outer_half_width - SS.side_thickness)
    return a + b


def ring_hole() -> Part:
    r = TR.bore_diameter / 2
    return Pos(TR.axis_x, 0, OV.hull_height) * Cylinder(r, 200)


def hull_armour(with_holes: bool = True) -> Part:
    body = hull_outer() - hull_inner()
    if with_holes:
        body -= ring_hole()
        for key in ("driver", "radio_operator"):
            x, y, z, d = P["hatches"].param(key).value
            body -= Pos(x, y, z) * Cylinder(d / 2, 200)
    # firewall between the fighting and the engine compartments
    inner = hull_inner()
    fw = Pos(SS.firewall_x, 0, 1000) * Box(SS.firewall_thickness, 4000, 3000)
    body += fw & inner
    return body


def hull_cavity_parts() -> dict[str, Part]:
    """Air inside the hull, split at the front bulkhead line and the firewall."""
    inner = hull_inner()
    big = 20000
    xf, xw, t = SS.front_bulkhead_x, SS.firewall_x, SS.firewall_thickness
    front = inner & (Pos(xf + big / 2, 0, 1000) * Box(big, 8000, 8000))
    fight = inner & (Pos((xf + xw + t / 2) / 2, 0, 1000) * Box(xf - xw - t / 2, 8000, 8000))
    engine = inner & (Pos(xw - t / 2 - big / 2, 0, 1000) * Box(big, 8000, 8000))
    w, d, zt = SS.firewall_recess                  # the lower middle of the firewall is set back
    fight += inner & (Pos(xw + t / 2 - d / 2, 0, zt / 2) * Box(d, w, zt))
    engine -= Pos(xw - d / 2, 0, zt / 2) * Box(d + t, w + 2 * t, zt + 2 * t)
    return {"driver_compartment": front, "fighting_compartment": fight,
            "engine_compartment": engine}


# --------------------------------------------------------------------------
# Turret (built at turret angle 0 around its own axis, then placed)
# --------------------------------------------------------------------------
def _turret_plan(inset: float = 0.0, front_inset: float | None = None) -> Face:
    """Plan of the turret walls in the turret frame (axis at the origin): the bent
    plate (rear_radius) and one straight wall per side, tangent to it, reaching
    front_half_width [left, right] at the front plate. The inner face is the same
    outline moved in by the wall thickness."""
    R0, F0 = TU.rear_radius, TU.front_x_offset
    R = R0 - inset
    F = F0 - (front_inset if front_inset is not None else inset)

    def side(W):
        """Angle of the tangent point and half width at x = F of one wall."""
        a = atan2(W, F0) + acos(R0 / hypot(F0, W))
        return a, (R - F * cos(a)) / sin(a)

    al, wl = side(TU.front_half_width[0])
    ar, wr = side(TU.front_half_width[1])
    tl = (R * cos(al), R * sin(al))
    tr = (R * cos(ar), -R * sin(ar))
    edges = [Line((F, -wr), (F, wl)), Line((F, wl), tl),
             ThreePointArc(tl, (-R, 0), tr), Line(tr, (F, -wr))]
    return make_face(Wire(edges))


def _front_cut(z0, x_front, height):
    """Half-space in front of the inclined front plate (10 deg, top leans back)."""
    ang = TU.front_angle
    blk = Box(2000, 6000, 4000, align=None)
    blk = Pos(0, -3000, -2000) * blk  # x from 0 to 2000 in front of the plane
    return Pos(x_front, 0, z0) * Rot(0, -ang, 0) * blk


def _roof_cut(z_top):
    """Half-space above the front part of the roof, which slopes down forward of roof_break_x."""
    blk = Pos(0, -3000, 0) * Box(4000, 6000, 2000, align=None)
    return Pos(TU.roof_break_x, 0, z_top) * Rot(0, TU.roof_slope, 0) * blk


def turret_local() -> dict[str, Part]:
    z0 = OV.hull_height + OV.turret_hull_gap
    h_wall = TU.wall_height
    z_top = OV.turret_roof_height
    outer = Pos(0, 0, z0) * extrude(_turret_plan(0), amount=z_top - z0)
    outer -= _front_cut(z0, TU.front_x_offset, z_top - z0)
    outer -= _roof_cut(z_top)
    inner = Pos(0, 0, z0 - 1) * extrude(_turret_plan(TU.wall_thickness, TU.front_thickness),
                                        amount=h_wall + 1)
    inner -= _front_cut(z0 - 1, TU.front_x_offset - TU.front_thickness, h_wall)
    inner -= _roof_cut(z0 + h_wall)
    shell = outer - inner
    # cupola drum on the roof (left rear)
    cx, cy = TU.cupola_center
    ro = TU.cupola_outer_diameter / 2
    cup = Pos(cx, cy, z_top + TU.cupola_height / 2) * (
        Cylinder(ro, TU.cupola_height) - Cylinder(ro - TU.cupola_wall, TU.cupola_height + 2))
    cup += Pos(cx, cy, z_top + TU.cupola_height - 10) * Cylinder(ro - TU.cupola_wall, 20)
    shell = shell + cup - Pos(cx, cy, z_top) * Cylinder(ro - TU.cupola_wall, 200)
    # mantlet: a flat block in front of the front plate (the real shape is in cad/tiger_cad/turret.py)
    xt, zt = GN.trunnion_x_offset, OV.line_of_fire
    mantlet = Pos(TU.mantlet_front_x - TU.mantlet_thickness / 2, TU.mantlet_left_extra / 2, zt) * Box(
        TU.mantlet_thickness, TU.mantlet_width, TU.mantlet_height)
    mantlet -= Pos(xt, 0, zt) * Rot(0, 90, 0) * Cylinder(GN.root_od / 2, 3000)
    # gun barrel (tapered) and muzzle brake
    x_root = TU.mantlet_front_x
    x_tip = GN.muzzle_tip_x_turret_forward - TR.axis_x
    x_brake = x_tip - MB.length
    L = x_brake - x_root
    from build123d import Cone
    barrel = Pos(x_root + L / 2, 0, zt) * Rot(0, 90, 0) * Cone(GN.root_od / 2, GN.muzzle_od / 2, L)
    barrel -= Pos(x_root + L / 2, 0, zt) * Rot(0, 90, 0) * Cylinder(GN.bore / 2, L + 10)
    brake = muzzle_brake_local()
    brake = Pos(x_brake, 0, zt) * brake
    return {"turret_shell": shell, "mantlet": mantlet, "barrel": barrel, "muzzle_brake": brake,
            "turret_outer": outer + Pos(cx, cy, z_top + TU.cupola_height / 2) * Cylinder(ro, TU.cupola_height)}


def muzzle_brake_local() -> Part:
    """Double-baffle muzzle brake along +X from x = 0 (rear face) to its length.
    Two chambers with left and right ports, central holes in the baffles."""
    Lb, ro, rb = MB.length, MB.outer_diameter / 2, MB.bore_hole / 2
    tb, lc, hp = MB.baffle_thickness, MB.chamber_length, MB.port_height
    body = Pos(Lb / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(ro, Lb)
    body -= Pos(Lb / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(rb, Lb + 2)
    x_rear_wall = Lb - 2 * lc - 2 * tb  # thickness of the rear collar
    for k in range(2):
        x0 = x_rear_wall + k * (lc + tb)
        cham = Pos(x0 + lc / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(ro - 18, lc)
        port = Pos(x0 + lc / 2, 0, 0) * Box(lc, 2 * ro + 10, hp)
        body -= cham + port
    return body


def place_turret(parts: dict[str, Part], angle_deg: float) -> dict[str, Part]:
    loc = Location((TR.axis_x, 0, 0)) * Location((0, 0, 0), (0, 0, angle_deg))
    return {k: loc * v for k, v in parts.items()}


# --------------------------------------------------------------------------
# Mufflers and running-gear blocks (for the acoustic envelope)
# --------------------------------------------------------------------------
def mufflers() -> Part:
    x = EX.muffler_x
    z_top = OV.hull_height + 20
    z_mid = z_top - EX.muffler_length / 2
    out = None
    for s in (1, -1):
        m = Pos(x, s * EX.muffler_y, z_mid) * Cylinder(EX.muffler_diameter / 2, EX.muffler_length)
        h = EX.outlet_z - z_top + 20                       # outlet pipe, 20 mm into the drum
        m += Pos(x, s * EX.muffler_y, EX.outlet_z - h / 2) * Cylinder(50, h)
        out = m if out is None else out + m
    return out


def running_gear_block(side: int, mirror_ground: bool) -> Part:
    """Solid standing in for one side's track, wheels and arms: the outline of
    the track loop in side view (sprocket arc, upper run on the road wheels,
    idler arc, lower run on the ground), filled across from the lower hull side
    to the outer edge of the track. With mirror_ground the outline is joined to
    its mirror image below Z = 0 (rigid-ground image model for the BEM)."""
    import numpy as np
    rs, xs, zs = 457 + 76, 690.0, 797.0
    ri, xi, zi = 350 + 76, -4220.1, 670.0
    z_run = 952.0
    upper = [(xs + rs * cos(radians(a)), zs + rs * sin(radians(a))) for a in np.linspace(-90, 90, 13)]
    upper += [(-515.0, z_run), (-3090.0, z_run)]
    upper += [(xi + ri * cos(radians(a)), zi + ri * sin(radians(a))) for a in np.linspace(90, 270, 13)]
    if mirror_ground:
        pts = upper + [(x, -z) for x, z in reversed(upper)]
    else:
        pts = upper + [(-3700.0, 0.0), (100.0, 0.0)]
    y_in, y_out = LH.outer_half_width, 1411 + 362.5
    face = Plane.XZ * Polygon(*pts, align=None)
    blk = extrude(face, amount=(y_out - y_in) / 2, both=True)
    return Pos(0, side * (y_in + y_out) / 2, 0) * blk
