"""Crank mechanism of the Maybach HL 230 (Tiger 131).

Units are millimetres. Engine frame (see params/engine.yaml):
  X = crankshaft axis (+X away from the flywheel), Z = up, Y = left bank side.
  Origin on the crank axis at the centre of the flywheel-end main disc.

Construction (sources in engine.yaml):
  * tunnel crankcase, crankshaft with 7 large discs that run in roller
    bearings, 6 crankpins (one per pair of opposite cylinders)
  * fork-and-blade connecting rods: the fork rod (Gabelpleuel) carries the
    bearing shell on the crankpin, the blade rod (Nebenpleuel) of the other
    bank runs on the outside of that shell between the fork cheeks. Both
    pistons of a pair therefore follow the same slider-crank law; the left
    and right cylinders of a pair stand at the same X.

Local axes of the parts:
  * crankshaft: its own engine frame at crank angle 0 (pin 1 straight up)
  * rods: big-end centre at origin, rod axis = +Z (towards the small end),
    crankpin axis = X
  * piston: pin centre at origin, cylinder axis = +Z (crown up), pin axis = X
"""
from __future__ import annotations

from dataclasses import dataclass
from math import asin, cos, degrees, radians, sin, sqrt

import numpy as np
from build123d import (
    Box,
    Cylinder,
    Part,
    Pos,
    Rot,
    Polygon,
    extrude,
    Plane,
)

from .params import load

P = load("engine")
EN, CR, RD, PI = P["engine"], P["crankshaft"], P["rods"], P["piston"]

THROWS = 6
ROTATION = -1  # see pin_vector()


def crank_radius() -> float:
    return EN.stroke / 2


def pin_length() -> float:
    """Crankpin length between two discs."""
    return EN.cylinder_pitch - CR.disc_thickness


def throw_x(i: int) -> float:
    """X of the centre of crankpin i (0 = flywheel end)."""
    return CR.disc_thickness / 2 + pin_length() / 2 + i * EN.cylinder_pitch


def throw_angles() -> list[float]:
    """Angular position of each crankpin (deg, about +X, 0 = up at crank
    angle 0). Inline-6 throw arrangement: pins 1&6, 2&5, 3&4 in line, 120 deg
    apart, as required by the bank firing order 1-5-3-6-2-4."""
    return [0.0, 240.0, 120.0, 120.0, 240.0, 0.0]


def bank_axis(side: str) -> np.ndarray:
    """Unit vector of a cylinder axis (from crank axis towards the head)."""
    h = radians(EN.bank_angle / 2)
    s = 1.0 if side == "left" else -1.0
    return np.array([0.0, s * sin(h), cos(h)])


def pin_vector(theta_deg: float, throw: int) -> np.ndarray:
    """Crankpin centre (YZ) for crank angle theta. The crank turns the
    negative way about +X (ROTATION = -1): that is the only direction for
    which the firing order of engine.yaml fires every cylinder at its own TDC
    with the 1-6 bank on +Y (checked in firing_check())."""
    a = radians(ROTATION * (theta_deg + throw_angles()[throw]))
    r = crank_radius()
    # rotation about +X: (y, z) of the up vector (0, 1) -> (-sin a, cos a)
    return np.array([0.0, -r * sin(a), r * cos(a)])


@dataclass
class SliderState:
    piston_s: float       # distance crank axis -> piston pin along the bore
    rod_angle: float      # rod tilt from the bore axis (rad), + towards rotation
    pin: np.ndarray       # crankpin centre (3,)
    wrist: np.ndarray     # piston pin centre (3,)


def slider(theta_deg: float, throw: int, side: str) -> SliderState:
    u = bank_axis(side)
    c = pin_vector(theta_deg, throw)
    c[0] = throw_x(throw)
    cy = c.copy(); cy[0] = 0
    along = float(cy @ u)
    perp = cy - along * u
    d = float(np.linalg.norm(perp))
    L = RD.length
    s = along + sqrt(L * L - d * d)
    wrist = s * u
    wrist[0] = throw_x(throw)
    return SliderState(s, asin(d / L), c, wrist)


def cylinder_of(throw: int, side: str) -> int:
    """Cylinder number: left bank 1-6, right bank 7-12, from the flywheel."""
    return throw + 1 if side == "left" else throw + 7


def tdc_angles(throw: int, side: str) -> float:
    """Crank angle (0..360) at which this piston is at top dead centre."""
    angs = np.arange(0, 360, 0.05)
    s = [slider(a, throw, side).piston_s for a in angs]
    return float(angs[int(np.argmax(s))])


def firing_check() -> dict:
    """Assign firing TDCs (0..720) from the firing order and check they are
    60 deg apart and coincide with a geometric TDC of each cylinder."""
    order = [int(c) for c in str(EN.firing_order).split("-")]
    cyl_tdc = {}
    for t in range(THROWS):
        for side in ("left", "right"):
            cyl_tdc[cylinder_of(t, side)] = tdc_angles(t, side)
    first = cyl_tdc[order[0]]
    errors = []
    fire = {}
    for k, cyl in enumerate(order):
        target = (first + 60 * k) % 720
        ok = min(abs(((target - cyl_tdc[cyl]) % 360)), 360 - abs(((target - cyl_tdc[cyl]) % 360)))
        errors.append(ok)
        fire[cyl] = target
    return {"tdc_deg": cyl_tdc, "firing_deg": fire, "max_error_deg": max(errors)}


# ---------------------------------------------------------------- shapes ----

def crankshaft() -> Part:
    r = crank_radius()
    R = CR.disc_diameter / 2
    t = CR.disc_thickness
    lp = pin_length()
    part = None

    def add(p):
        nonlocal part
        part = p if part is None else part + p

    for k in range(THROWS + 1):
        x = k * EN.cylinder_pitch
        add(Pos(x, 0, 0) * Rot(0, 90, 0) * Cylinder(R, t))
    for i in range(THROWS):
        a = radians(ROTATION * throw_angles()[i])
        y, z = -r * sin(a), r * cos(a)
        add(Pos(throw_x(i), y, z) * Rot(0, 90, 0) * Cylinder(CR.crankpin_diameter / 2, lp + 2))
        # counterweights on the inner faces of both discs, opposite the pin
        for side in (-1, 1):
            xf = throw_x(i) + side * (lp / 2 - CR.counterweight_thickness / 2)
            add(Pos(xf, 0, 0) * Rot(degrees(a) + 180, 0, 0) * _sector(
                CR.counterweight_outer_radius, CR.counterweight_angle, CR.counterweight_thickness))
    ends = CR.end_shaft_length
    add(Pos(-t / 2 - ends / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(CR.end_shaft_diameter / 2, ends))
    xe = THROWS * EN.cylinder_pitch + t / 2 + ends / 2
    add(Pos(xe, 0, 0) * Rot(0, 90, 0) * Cylinder(CR.end_shaft_diameter / 2, ends))
    # seat of the crank gear next to the damper-end disc
    xs = THROWS * EN.cylinder_pitch + t / 2
    add(Pos(xs + CR.gear_seat_length / 2, 0, 0) * Rot(0, 90, 0)
        * Cylinder(CR.gear_seat_diameter / 2, CR.gear_seat_length))
    return part


def _sector(radius: float, angle_deg: float, thickness: float) -> Part:
    """Circular sector in the YZ plane centred on +Z, extruded along X."""
    n = 24
    pts = [(0.0, 0.0)]
    for k in range(n + 1):
        a = radians(-angle_deg / 2 + angle_deg * k / n)
        pts.append((radius * sin(a), radius * cos(a)))
    sk = Plane.YZ * Polygon(*pts, align=None)
    body = extrude(sk, thickness)
    bb = body.bounding_box()
    return Pos(-(bb.min.X + bb.max.X) / 2, 0, 0) * body


def _rod(big_bore: float, big_od: float, big_width: float, small_width: float,
         yoke: float = 0.0) -> Part:
    """Rod blank. yoke > 0 adds a full-width bridge of that height above the big end,
    which joins the two fork cheeks to the thin shank."""
    L = RD.length
    big = Rot(0, 90, 0) * Cylinder(big_od / 2, big_width)
    small = Pos(0, 0, L) * Rot(0, 90, 0) * Cylinder(RD.small_end_od / 2, small_width)
    wb, ws = RD.shank_width_big, RD.shank_width_small
    z0, z1 = big_od / 2 - 6, L - RD.small_end_od / 2 + 6
    prof = Plane.YZ * Polygon((-wb / 2, z0), (wb / 2, z0), (ws / 2, z1), (-ws / 2, z1), align=None)
    shank = extrude(prof, RD.shank_thickness)
    bb = shank.bounding_box()
    shank = Pos(-(bb.min.X + bb.max.X) / 2, 0, 0) * shank
    rod = big + small + shank
    if yoke > 0:
        # from inside the cheeks to `yoke` above the slot for the blade rod
        zb, zt = big_od / 2 - 12, big_od / 2 + 2 + yoke
        rod += Pos(0, 0, (zb + zt) / 2) * Box(big_width, wb, zt - zb)
    rod -= Rot(0, 90, 0) * Cylinder(big_bore / 2, big_width + 2)
    rod -= Pos(0, 0, L) * Rot(0, 90, 0) * Cylinder(PI.pin_diameter / 2, small_width + 2)
    return rod


def fork_rod() -> Part:
    """Fork rod with its bearing shell (shell included: it rides on the pin)."""
    blade_gap = RD.blade_width + 2 * RD.side_clearance
    width = blade_gap + 2 * RD.fork_cheek_width
    od = RD.fork_shell_od + 2 * RD.big_end_wall
    rod = _rod(CR.crankpin_diameter + RD.pin_clearance, od, width, PI.pin_length - 4,
               yoke=RD.fork_yoke_height)
    # cut the slot for the blade rod, keep the shell (inner ring) solid
    slot = Box(blade_gap, od + 4, od + 4)
    rod -= slot
    shell = Rot(0, 90, 0) * Cylinder(RD.fork_shell_od / 2, width)
    shell -= Rot(0, 90, 0) * Cylinder((CR.crankpin_diameter + RD.pin_clearance) / 2, width + 2)
    return rod + shell


def blade_rod() -> Part:
    od = RD.fork_shell_od + 0.165 + 2 * RD.big_end_wall
    return _rod(RD.fork_shell_od + 0.165, od, RD.blade_width, RD.blade_width)


def piston() -> Part:
    D = EN.bore - 0.3
    H, ch = PI.height, PI.compression_height
    top = ch
    body = Pos(0, 0, top - H / 2) * Cylinder(D / 2, H)
    body -= Pos(0, 0, top - PI.crown_thickness - (H - PI.crown_thickness) / 2) * Cylinder(
        D / 2 - PI.skirt_wall, H - PI.crown_thickness + 0.1)
    boss = Rot(0, 90, 0) * Cylinder(PI.pin_diameter / 2 + 10, D - 2 * PI.skirt_wall + 1)
    body += boss
    body -= Rot(0, 90, 0) * Cylinder(PI.pin_diameter / 2, D + 2)
    # room for the small end between the bosses
    body -= Box(PI.pin_length - 4 + 2, RD.small_end_od + 6, RD.small_end_od + 6)
    body += Rot(0, 90, 0) * (Cylinder(PI.pin_diameter / 2 + 10, D - 2 * PI.skirt_wall + 1)
                             - Cylinder(PI.pin_diameter / 2 + 10, PI.pin_length - 2))
    body -= Rot(0, 90, 0) * Cylinder(PI.pin_diameter / 2, D + 2)
    return body


def piston_pin() -> Part:
    pin = Rot(0, 90, 0) * Cylinder(PI.pin_diameter / 2 - 0.02, PI.pin_length)
    return pin - Rot(0, 90, 0) * Cylinder(PI.pin_bore / 2, PI.pin_length + 2)


def mass_kg(shape, density: float) -> float:
    return shape.volume * 1e-9 * density


# --------------------------------------------------------------- placement --

def rod_matrix(st: SliderState, side: str) -> np.ndarray:
    """Local rod frame (big end at origin, +Z to the small end, X = pin axis)."""
    z = st.wrist - st.pin
    z = z / np.linalg.norm(z)
    x = np.array([1.0, 0, 0])
    y = np.cross(z, x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, y, z, st.pin
    return m


def piston_matrix(st: SliderState, side: str) -> np.ndarray:
    z = bank_axis(side)
    x = np.array([1.0, 0, 0])
    y = np.cross(z, x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, y, z, st.wrist
    return m


def crank_matrix(theta_deg: float) -> np.ndarray:
    a = radians(ROTATION * theta_deg)
    m = np.eye(4)
    m[1, 1], m[1, 2], m[2, 1], m[2, 2] = cos(a), -sin(a), sin(a), cos(a)
    return m


def assembly(theta_deg: float) -> list[tuple[str, str, np.ndarray]]:
    """(instance name, part name, 4x4 matrix) for crank angle theta."""
    fork_side = str(EN.fork_rod_bank)
    out = [("crankshaft", "crankshaft", crank_matrix(theta_deg))]
    for t in range(THROWS):
        for side in ("left", "right"):
            st = slider(theta_deg, t, side)
            cyl = cylinder_of(t, side)
            rod = "fork_rod" if side == fork_side else "blade_rod"
            out.append((f"rod_{cyl:02d}", rod, rod_matrix(st, side)))
            out.append((f"piston_{cyl:02d}", "piston", piston_matrix(st, side)))
            out.append((f"piston_pin_{cyl:02d}", "piston_pin", piston_matrix(st, side)))
    return out
