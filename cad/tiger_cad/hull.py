"""Hull of Tiger 131: armour, bulkhead, floor, roof, engine and radiator
compartments, hatches, exhaust and mudguards.

Units are millimetres. Every part is modelled in place in the vehicle frame
(X forward, Y left, Z up; origin on the first road wheel axis, centre line,
ground), except the parts that occur several times, which have their own frame.
Left-hand parts end in _L; the _R parts are their mirror images unless the two
sides differ in the original.

Plates are the nominal plates of the drawings: flat, with plain butt joints.
The interlocking tabs, the weld seams and the +-5 mm plate tolerance of the
real hull are left out.

`build_parts()` lists every part with its material, `assembly()` every instance.
"""
from __future__ import annotations

from math import cos, pi, radians, sin

import numpy as np
from build123d import (
    Axis, Box, Cylinder, Face, Location, Part, Plane, Pos, Rot, Solid, Sphere, Vector, Wire,
    extrude, fillet, loft, offset, revolve,
)

from . import drivetrain as dt
from . import final_drive as fd
from . import layout as lo
from . import running_gear as rg
from .params import load

P = load("hull")
TURRET = load("turret")["placement"]
BAY = load("engine_bay")["fuel"]                    # holes for the fuel pipes
BILGE = load("bilge")
CT, BS = load("controls")["hull_mg"], load("controls")["brakes"]     # ball of the machine gun; shaft of the brakes
O, PL, SP, RO, FF, FW, ST, EB, CO, FU, EX, FE = (P[k] for k in (
    "outline", "plates", "sponson", "roof", "front_fittings", "firewall", "structure",
    "engine_bay", "cooling", "fuel", "exhaust", "fenders"))

BIG = 9000.0
BELLY_TOP = O.belly_z + PL.belly
ROOF_LOW = O.deck_z - PL.roof
UPPER_IN = PL.upper_half_width - PL.upper_side      # inner face of the upper side plates
LOWER_IN = PL.lower_half_width - PL.lower_side
SEAT = UPPER_IN + PL.roof_seat                      # edge of the plates let into the sides
WALL_OUT = EB.wall_y + EB.wall_thickness


# ---- plane geometry in the (X, Z) section -------------------------------

class Line:
    """Line through (x, z) with a unit direction; `offset` moves it to its right."""

    def __init__(self, p, d):
        self.p = np.asarray(p, float)
        self.d = np.asarray(d, float) / np.linalg.norm(d)

    def offset(self, dist: float) -> "Line":
        return Line(self.p + dist * np.array([self.d[1], -self.d[0]]), self.d)

    def meet(self, other: "Line") -> tuple[float, float]:
        s, _ = np.linalg.solve(np.column_stack([self.d, -other.d]), other.p - self.p)
        return tuple(self.p + s * self.d)

    def x(self, z: float) -> float:
        return float(self.p[0] + (z - self.p[1]) * self.d[0] / self.d[1])

    def z(self, x: float) -> float:
        return float(self.p[1] + (x - self.p[0]) * self.d[1] / self.d[0])


def _tilt(deg):
    return sin(radians(deg)), cos(radians(deg))


_s, _c = _tilt(O.front_angle)
FRONT = Line((O.glacis_x, O.glacis_z), (_s, -_c))                        # downwards
GLACIS = Line((O.glacis_x, O.glacis_z), (O.nose_x - O.glacis_x, O.nose_z - O.glacis_z))
NOSE = Line((O.nose_x, O.nose_z), (O.chin_x - O.nose_x, O.chin_z - O.nose_z))
_s, _c = _tilt(O.lower_nose_angle)
CHIN = Line((O.chin_x, O.chin_z), (-_c, -_s))
_s, _c = _tilt(O.rear_bottom_angle)
TAIL = Line((O.rear_x, O.rear_z), (_c, -_s))                             # forwards along the rear bottom plate
_s, _c = _tilt(O.rear_angle)
REAR = Line((O.rear_x, O.rear_z), (-_s, _c))                             # upwards
FRONT_IN, GLACIS_IN = FRONT.offset(PL.front), GLACIS.offset(PL.glacis)
NOSE_IN, CHIN_IN = NOSE.offset(PL.upper_nose), CHIN.offset(PL.lower_nose)
TAIL_IN, REAR_IN = TAIL.offset(-PL.rear_bottom), REAR.offset(PL.rear)
FLOOR_FRONT = Line((SP.x_break_front, SP.z_front), (1, 0))
FLOOR_MID = Line((SP.x_break_front, SP.z_front),
                 (SP.x_break_rear - SP.x_break_front, SP.z_break_rear - SP.z_front))
FLOOR_REAR = Line((SP.x_break_rear, SP.z_break_rear),
                  (SP.x_rear - SP.x_break_rear, SP.z_rear - SP.z_break_rear))
ROOF_FRONT = (FRONT.x(ROOF_LOW) - O.front_deck_width
              - PL.roof * (O.front_deck_width - O.front_top_width) / (O.front_top_z - O.deck_z))
X_BELLY = (CHIN.x(O.belly_z), TAIL.x(O.belly_z))      # front and rear edge of the belly plate


def sponson_z(x: float) -> float:
    """Underside of the sponson floor."""
    if x >= SP.x_break_front:
        return SP.z_front
    return FLOOR_MID.z(x) if x >= SP.x_break_rear else FLOOR_REAR.z(x)


def sponson_top(x: float) -> float:
    return sponson_z(x) + PL.sponson_floor


def _sponson_line(x0: float, x1: float, dz: float = 0.0) -> list[tuple[float, float]]:
    """Points of the sponson underside, moved up by dz, from x0 back to x1 (x0 > x1)."""
    xs = [x0] + [x for x in (SP.x_break_front, SP.x_break_rear) if x1 < x < x0] + [x1]
    return [(x, sponson_z(x) + dz) for x in xs]


# ---- solids -------------------------------------------------------------

def side(points, y0: float, y1: float):
    """Prism from an (x, z) outline between y0 and y1."""
    y0, y1 = min(y0, y1), max(y0, y1)
    face = Face(Wire.make_polygon([Vector(x, y1, z) for x, z in points], close=True))
    return extrude(face, y1 - y0, dir=(0, -1, 0))


def plan(points, z0: float, z1: float):
    face = Face(Wire.make_polygon([Vector(x, y, z0) for x, y in points], close=True))
    return extrude(face, z1 - z0, dir=(0, 0, 1))


def cross(points, x0: float, x1: float):
    """Prism from a (y, z) outline between x0 and x1."""
    x0, x1 = min(x0, x1), max(x0, x1)
    face = Face(Wire.make_polygon([Vector(x0, y, z) for y, z in points], close=True))
    return extrude(face, x1 - x0, dir=(1, 0, 0))


def block(x, y, z):
    """Box from three (low, high) pairs."""
    lo, hi = (np.array([min(p) if k == 0 else max(p) for p in (x, y, z)], float) for k in (0, 1))
    return Pos(*((lo + hi) / 2)) * Box(*(hi - lo))


def rod(a, b, r: float):
    a, b = Vector(*map(float, a)), Vector(*map(float, b))      # Vector takes NumPy integers for zeros
    return Solid.make_cylinder(r, (b - a).length, Plane(a, z_dir=b - a))


def disc(x, y, r, z0, z1):
    return rod((x, y, z0), (x, y, z1), r)


def spin(profile):
    """Solid of revolution about Z from an (R, Z) outline."""
    return revolve(Face(Wire.make_polygon([Vector(r, 0, z) for r, z in profile], close=True)), Axis.Z)


def solid(shape):
    items = shape.solids()
    return items[0] if len(items) == 1 else Part(items)


def mirrored(shape):
    return shape.mirror(Plane.XZ)


def frame(origin, z, x) -> np.ndarray:
    z = np.asarray(z, float) / np.linalg.norm(z)
    x = np.asarray(x, float) - z * (np.asarray(x, float) @ z)
    x /= np.linalg.norm(x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, origin
    return m


def put(shape, m: np.ndarray):
    return shape.moved(Location(Plane(origin=tuple(m[:3, 3]), x_dir=tuple(m[:3, 0]),
                                      z_dir=tuple(m[:3, 2]))))


def front_frame(y: float, z: float) -> np.ndarray:
    """Frame on the outer face of the front plate: X = left, Y = up the plate, Z = outwards."""
    s, c = _tilt(O.front_angle)
    return frame((FRONT.x(z), y, z), (c, 0, s), (0, 1, 0))


# ---- armour -------------------------------------------------------------

def _edge(line: Line, a, b, dist: float):
    """The two points of a lug: a and b on the line, moved outwards by dist."""
    n = np.array([line.d[1], -line.d[0]])
    return [tuple(np.asarray(p, float) - dist * n) for p in (a, b)]


def _along(a, b, s: float):
    return tuple(np.asarray(a) + s * (np.asarray(b) - np.asarray(a)))


def front_plate():
    """Superstructure front: full width, down to the sponsons beside the lower hull."""
    top, low = O.front_top_z, SP.z_front
    s = side([(FRONT.x(top), top), (FRONT.x(low), low), (FRONT_IN.x(low), low), (FRONT_IN.x(top), top)],
             -PL.upper_half_width, PL.upper_half_width)
    # above the roof the plate is bevelled on the inside
    s -= side([(FRONT.x(top) - O.front_top_width, top + 1), (FRONT.x(O.deck_z) - O.front_deck_width, O.deck_z),
               (ROOF_FRONT, ROOF_LOW), (ROOF_FRONT - 300, ROOF_LOW), (ROOF_FRONT - 300, top + 1)], -BIG, BIG)
    a, b = FRONT.meet(GLACIS_IN), FRONT_IN.meet(GLACIS_IN)
    s -= side([a, (a[0] + 50, a[1]), (a[0] + 50, low - 50), (b[0] - 50, low - 50), (b[0] - 50, b[1]), b],
              -LOWER_IN, LOWER_IN)
    for k in (-1, 1):
        y0, y1 = k * O.front_end_slope_y, k * (PL.upper_half_width + 1)
        s -= cross([(y0, top), (y1, O.front_end_top_z), (y1, top + 1), (y0, top + 1)], 0, 900)
    s -= put(block((-FF.visor_port_width / 2, FF.visor_port_width / 2),
                   (-FF.visor_port_height / 2, FF.visor_port_height / 2), (-200, 50)),
             front_frame(FF.visor_y, FF.visor_z))
    s -= put(rod((0, 0, -200), (0, 0, 50), FF.mg_hole_radius), front_frame(FF.mg_y, FF.mg_z))
    return solid(s)


def glacis():
    return solid(side([(O.glacis_x, O.glacis_z), (O.nose_x, O.nose_z), GLACIS_IN.meet(NOSE),
                       GLACIS_IN.meet(FRONT)], -LOWER_IN, LOWER_IN))


def upper_nose():
    return solid(side([GLACIS_IN.meet(NOSE), (O.chin_x, O.chin_z), CHIN.meet(NOSE_IN),
                       GLACIS_IN.meet(NOSE_IN)], -LOWER_IN, LOWER_IN))


def lower_nose():
    x = X_BELLY[0]
    return solid(side([CHIN.meet(NOSE_IN), (x, O.belly_z), (x, CHIN_IN.z(x)), CHIN_IN.meet(NOSE_IN)],
                      -LOWER_IN, LOWER_IN))


def belly():
    return block((X_BELLY[1], X_BELLY[0]), (-LOWER_IN, LOWER_IN), (O.belly_z, BELLY_TOP))


def rear_plate():
    top = O.rear_top_z
    s = side([(REAR.x(top), top), (O.rear_x, O.rear_z), TAIL.meet(REAR_IN), (REAR_IN.x(top), top)],
             -UPPER_IN, UPPER_IN)
    z = sponson_z(REAR_IN.x(SP.z_rear))
    for k in (-1, 1):
        s -= block((-BIG, 0), (k * LOWER_IN, k * BIG), (0, z))
    s -= block((O.rear_notch_x, 0), (-BIG, BIG), (ROOF_LOW, BIG))
    for k in (-1, 1):
        s -= rod((-5000, k * EX.y, EX.pipe_z), (-4000, k * EX.y, EX.pipe_z), EX.pipe_diameter / 2 + 2)
    return solid(s)


def rear_bottom():
    x = X_BELLY[1]
    return solid(side([TAIL.meet(REAR_IN), (x, O.belly_z), (x, TAIL_IN.z(x)), TAIL_IN.meet(REAR_IN)],
                      -LOWER_IN, LOWER_IN))


def lower_side(which: str):
    """Side plate of the lower hull with the towing lugs at both ends."""
    low = O.belly_z - PL.side_below_belly
    nose, chin = (O.nose_x, O.nose_z), (O.chin_x, O.chin_z)
    f = [_along(nose, chin, k) for k in (0.12, 0.25, 0.62, 0.78)]
    f[1:3] = _edge(NOSE, f[1], f[2], PL.lug_reach)
    r = [(REAR.x(z), z) for z in (980.0, 930.0, 700.0, 640.0)]
    r[1:3] = _edge(REAR, r[1], r[2], PL.lug_reach)
    zf = SP.z_front
    points = ([(CHIN.x(low), low), chin, *f[::-1], nose, (O.glacis_x, O.glacis_z)]
              + _sponson_line(FRONT.x(zf), SP.x_rear) + r
              + [(O.rear_x, O.rear_z), (TAIL.x(low), low)])
    s = side(points, LOWER_IN, PL.lower_half_width)
    holes = [_edge(NOSE, _along(nose, chin, 0.44), nose, PL.lug_reach / 2)[0],
             _edge(REAR, (REAR.x(815), 815), nose, PL.lug_reach / 2)[0]]
    for x, z in holes:
        s -= rod((x, 0, z), (x, BIG, z), PL.lug_hole / 2)
    for x, z in arm_pivots(which):
        s -= rod((x, 0, z), (x, BIG, z), bearing_tube_radius() + 0.5)
    x, z = dt.OUTPUT_AXIS
    s -= rod((x, 0, z), (x, BIG, z), fd.H.sleeve_diameter / 2 + 1)
    from .interior import IA, crank_axis        # crank arm of the idler
    x, z = crank_axis()
    s -= rod((x, 0, z), (x, BIG, z), IA.sleeve_radius + 0.5)
    s = solid(s)
    return s if which == "L" else solid(mirrored(s))


def upper_side():
    """Left side plate; the roof and the sponson floor sit in its notches."""
    z0, z1 = SP.z_front, O.deck_z
    bottom = _sponson_line(FRONT_IN.x(z0), SP.x_rear)
    s = side([(FRONT_IN.x(z1), z1)] + bottom + [(REAR.x(z1), z1)], UPPER_IN, PL.upper_half_width)
    s -= block((-BIG, BIG), (UPPER_IN - 1, SEAT), (ROOF_LOW, BIG))
    up = _sponson_line(500, -5000, PL.sponson_floor)
    s -= side(up + [(-5000, 0), (500, 0)], UPPER_IN - 1, SEAT)
    return solid(s)


def sponson_floor():
    z = SP.z_front
    x1 = REAR_IN.x(SP.z_rear + 3)
    low = _sponson_line(FRONT_IN.x(z), x1)
    s = side(low + [(a, b + PL.sponson_floor) for a, b in low[::-1]], LOWER_IN + PL.weld_notch, SEAT)
    s -= side([(FRONT_IN.x(0), 0), (FRONT_IN.x(3000), 3000), (BIG, 3000), (BIG, 0)], 0, BIG)
    s -= side([(REAR_IN.x(0), 0), (REAR_IN.x(3000), 3000), (-BIG, 3000), (-BIG, 0)], 0, BIG)
    return solid(s)


def roof():
    x0 = FRONT.x(O.deck_z)
    yc = RO.rear_centre_half_width
    s = plan([(x0, -SEAT), (x0, SEAT), (RO.rear_x_side, SEAT), (RO.rear_x_side, yc), (RO.rear_x_centre, yc),
              (RO.rear_x_centre, -yc), (RO.rear_x_side, -yc), (RO.rear_x_side, -SEAT)], ROOF_LOW, O.deck_z)
    s -= side([(ROOF_FRONT, ROOF_LOW), (FRONT.x(O.deck_z) - O.front_deck_width, O.deck_z), (BIG, O.deck_z + 1),
               (BIG, ROOF_LOW - 1), (ROOF_FRONT, ROOF_LOW - 1)], -BIG, BIG)
    z = (ROOF_LOW - 1, O.deck_z + 1)
    s -= disc(turret_axis_x(), 0, RO.turret_hole_radius, *z)
    for k in (-1, 1):
        s -= disc(RO.hatch_x, k * RO.hatch_y, RO.hatch_diameter / 2, *z)
    s -= disc(RO.ventilator_x, RO.ventilator_y, RO.ventilator_hole_radius, *z)
    return solid(s)


def turret_axis_x() -> float:
    return TURRET.axis_x


def crew_hatch():
    """Left hatch, closed: lid with the armour cover of the periscope."""
    r, rt = RO.hatch_diameter / 2 - RO.hatch_gap, RO.hatch_top_diameter / 2 - RO.hatch_gap
    h = RO.hatch_thickness
    s = spin([(0, h - PL.roof), (rt - 20, h - PL.roof), (rt - 20, 0), (r, 0), (r, h - (r - rt)), (rt, h), (0, h)])
    l, w, t, hp = RO.periscope_length, RO.periscope_width, RO.periscope_wall, RO.periscope_height
    box = block((-l / 2, l / 2), (-w / 2, w / 2), (h, h + hp))
    box -= block((-l / 2 + t, l / 2 - t), (-w, w), (h - 1, h + hp - t))
    at = Rot(0, 0, -RO.periscope_angle) * Pos(RO.periscope_offset, 0, 0)
    a, b = RO.periscope_slot
    s = s + at * box - at * block((-a / 2, a / 2), (-b / 2, b / 2), (-1, h + 1))      # the periscope looks along its Y, outwards
    return solid(s.moved(Location((RO.hatch_x, RO.hatch_y, ROOF_LOW))))


def ventilator():
    r, rc, h, g = RO.ventilator_cap_radius, RO.ventilator_collar_radius, RO.ventilator_height, RO.ventilator_gap
    t = 8.0
    outer = [(r, g), (0.93 * r, g + 45), (0.79 * r, h - 10), (0, h)]
    inner = [(0, h - t), (0.79 * r - t, h - 10 - t), (0.93 * r - t, g + 45 - t / 2), (r - t, g)]
    s = spin(outer + inner)
    s += spin([(rc - t, 0), (rc, 0), (rc, g + 20), (rc - t, g + 20)])
    for k in range(4):                                # webs between collar and cap
        s += (block((rc - t, 0.93 * r - 4), (-4, 4), (g + 2, g + 40))).moved(Location((0, 0, 0), (0, 0, 45 + 90 * k)))
    return solid(s.moved(Location((RO.ventilator_x, RO.ventilator_y, O.deck_z))))


# ---- driver's visor and machine gun --------------------------------------

def visor_shield(upper: bool):
    w, gap = FF.visor_width / 2 - 1, FF.visor_slit / 2
    t = (gap, gap + FF.visor_upper) if upper else (-gap - FF.visor_lower, -gap)
    s = block((-w, w), t, (0.5, FF.visor_shield_depth))
    if upper:                                         # sloped top face
        s = fillet(s.edges().filter_by(Axis.X).sort_by(Axis.Z)[-2:].sort_by(Axis.Y)[-1:], 30)
    return solid(put(s, front_frame(FF.visor_y, FF.visor_z)))


def visor_block(k: int):
    """Fixed cover beside the shields; k = +1 left, -1 right."""
    a = k * FF.visor_width / 2
    b = a + k * FF.visor_block_width
    t0 = (O.glacis_z + 7 - FF.visor_z) / cos(radians(O.front_angle))
    s = block((a, b), (t0, t0 + FF.visor_block_height), (0, FF.visor_block_depth))
    return solid(put(s, front_frame(FF.visor_y, FF.visor_z)))


def visor_guard():
    """Bar bolted to the glacis plate below the visor."""
    d, n = GLACIS.d, -np.array([GLACIS.d[1], -GLACIS.d[0]])
    p0 = np.array([O.glacis_x, O.glacis_z]) + (FF.visor_block_depth + 8) * d
    out = [p0, p0 + FF.guard_depth * d, p0 + FF.guard_depth * d + 0.4 * FF.guard_height * n,
           p0 + 0.4 * FF.guard_depth * d + FF.guard_height * n, p0 + FF.guard_height * n]
    return solid(side([tuple(p) for p in out], FF.visor_y - FF.guard_width / 2, FF.visor_y + FF.guard_width / 2))


def mg_bezel():
    """Dome in front of the ball, with one funnel for the barrel and the sight beside it (Heft 60 Tafel 75).
    The ball itself moves: controls.hullmg_ball."""
    r, h, c, side_ = FF.mg_bezel_radius, FF.mg_bezel_depth, CT.ball_depth, CT.sight_side
    s = spin([(0, 0), (r, 0), (r, 0.3 * h), (0.93 * r, 0.55 * h), (0.75 * r, 0.8 * h), (0.45 * r, h), (0, h)])         # flat in front: a cone there is not meshed whole
    s -= Pos(0, 0, c) * Sphere(CT.ball_radius + 1.5)
    rim = lambda z, wide, low, high: Face(Wire.make_polygon(                       # noqa: E731
        [Vector(x, y, z) for x, y in ((side_ / 2 - wide, low), (side_ / 2 + wide, low), (side_ / 2 + wide, high), (side_ / 2 - wide, high))], close=True))
    # it begins inside the hollow for the ball: a lip in front of that would hide what the sight looks at when the gun is turned to the left
    s -= loft([rim(20, 70, -37, 37), rim(h + 1, 108, -67, 74)])
    return solid(put(s, front_frame(FF.mg_y, FF.mg_z)))


# ---- bulkhead ------------------------------------------------------------

def firewall():
    x1 = FW.x_front
    x0 = x1 - FW.thickness
    z = sponson_top(x1)
    half = [(LOWER_IN, BELLY_TOP + FW.step_height), (LOWER_IN, z), (UPPER_IN, z), (UPPER_IN, ROOF_LOW)]
    s = cross(half + [(-y, w) for y, w in half[::-1]], x0, x1)
    hole = block((x0 - 5, x1 + 5), (FW.opening_right_y, FW.opening_left_y), (0, FW.opening_top_z))
    s -= fillet(hole.edges().filter_by(Axis.X), FW.opening_corner)
    # spindles of the fuel valves, vent cock and starting pump (engine_bay.py)
    holes = [(k * (BAY.valve_y + j * BAY.valve_pitch / 2), BAY.valve_z + BAY.spindle_dz, 6.5) for k in (-1, 1) for j in (-1, 1)]
    for y, z, r in [*holes, (0, BAY.cock_z, 7.5), (BAY.primer_y, BAY.primer_z, 4)]:
        s -= rod((x0 - 5, y, z), (x1 + 5, y, z), r)
    p = BILGE["pipe"]                                     # pipe of the bilge pump with its two screws (bilge.py)
    for dy, r in ((0, p.radius - p.wall), (-33, 4.2), (33, 4.2)):
        s -= rod((x0 - 5, p.hole_y + dy, p.hole_z), (x1 + 5, p.hole_y + dy, p.hole_z), r)
    return solid(s - _wall_fittings(1) - _wall_fittings(-1))


def _wall_fittings(k: int):
    """Room for the bearings and bar seats on the left (k = 1) or right wall at the bulkhead."""
    room = Part()
    for i, r, h in ((k, ST.bearing_flange_radius, ST.bearing_flange), (-k, ST.anchor_flange_radius, ST.anchor_flange)):
        for x, z in arm_pivots("L" if i == 1 else "R"):
            if abs(x - FW.x_front) < FW.step_depth + r:
                room += rod((x, k * (LOWER_IN - h - 3), z), (x, k * LOWER_IN, z), r + 3)
    return room


def firewall_step(k: int):
    """Shelf and lower part of the bulkhead beside the recess, behind a torsion bar; k = 1 left, -1 right."""
    x, t, z = FW.x_front - FW.step_depth, FW.recess_plate, BELLY_TOP + FW.step_height
    y = tuple(sorted((k * (ST.long_y + ST.long_thickness / 2), k * LOWER_IN)))
    s = block((x, FW.x_front + FW.step_lip), y, (z - t, z)) + block((x, x + t), y, (BELLY_TOP, z))
    return solid(s - _wall_fittings(k))


def _door_shape(x0, x1, r_gap=0.0):
    """U-shaped opening of the back panel."""
    z, w = BELLY_TOP + FW.crank_height, FW.door_half_width - r_gap
    return (rod((x0, 0, z), (x1, 0, z), w)
            + block((x0, x1), (-w, w), (z, BELLY_TOP + FW.door_top - r_gap)))


def firewall_recess():
    """Box behind the opening; its back panel carries the front of the engine."""
    xa, t, w = FW.x_front - FW.recess_depth, FW.recess_plate, FW.recess_half_width
    zt = BELLY_TOP + FW.recess_height
    zl = BELLY_TOP + FW.step_height                   # the shelf of firewall_step
    s = block((xa - t, xa), (-w, w), (zl, zt))
    s += block((xa - t, xa), (-FW.foot_half_width, FW.foot_half_width), (BELLY_TOP, zl + 1))
    xb = FW.x_front - FW.thickness
    s += block((xa, xb), (-w, w), (zt - t, zt))
    for k in (-1, 1):
        s += block((xa, xb), (k * (w - t), k * w), (zl, zt))
    x = (xa - t - 5, xa + 5)
    s -= _door_shape(*x)
    zc = BELLY_TOP + FW.crank_height
    for k in range(12):
        a = pi / 12 + k * pi / 6
        y, z = FW.bolt_circle * cos(a), zc + FW.bolt_circle * sin(a)
        s -= rod((x[0], y, z), (x[1], y, z), 7)
    s -= rod((x[0], FW.duct_y, BELLY_TOP + FW.duct_z), (x[1], FW.duct_y, BELLY_TOP + FW.duct_z), FW.duct_diameter / 2)
    zh = BELLY_TOP + FW.hatch_z
    s -= block(x, (FW.duct_y - FW.hatch_width / 2, FW.duct_y + FW.hatch_width / 2),
               (zh - FW.hatch_height / 2 + 10, zh + FW.hatch_height / 2 - 10))
    s -= block(x, (FW.port_y - FW.port_width / 2, FW.port_y + FW.port_width / 2),
               (BELLY_TOP + FW.port_z, BELLY_TOP + FW.port_z + FW.port_height))
    return solid(s)


def firewall_door():
    """Retaining door above the engine mount; closes the U-shaped opening."""
    xa = FW.x_front - FW.recess_depth
    z = BELLY_TOP + FW.crank_height
    s = _door_shape(xa - FW.recess_plate, xa, 1.0)
    s -= rod((xa - 50, 0, z), (xa + 50, 0, z), FW.mount_radius)
    return solid(s & block((xa - 50, xa + 50), (-BIG, BIG), (z + 60, BIG)))


# ---- hull floor ----------------------------------------------------------

def arm_pivots(which: str) -> list[tuple[float, float]]:
    """(x, z) of the torsion bar axes whose arms are on that side."""
    return [lo.arm_pivot(i, which) for i in range(int(lo.ST.count))]


def bearing_tube_radius() -> float:
    return ST.bearing_bore_radius + 15


def long_strut(which: str):
    z0, z1, t = BELLY_TOP, BELLY_TOP + ST.long_height, ST.long_thickness / 2
    s = block((TAIL_IN.x(z0) + 5, CHIN_IN.x(z0) - 5), (ST.long_y - t, ST.long_y + t), (z0, z1))
    k = 1 if which == "L" else -1
    if k < 0:
        s = mirrored(s)
    other = "R" if which == "L" else "L"
    for pivots, r in ((arm_pivots(which), ST.ring_outer_radius), (arm_pivots(other), 60)):
        for x, z in pivots:
            s -= rod((x, k * (ST.long_y - 30), z), (x, k * (ST.long_y + 30), z), r)
    s -= rod((BS.shaft_x, k * (ST.long_y - 30), BS.shaft_z), (BS.shaft_x, k * (ST.long_y + 30), BS.shaft_z), 22)     # shaft of the brakes (controls.py)
    return solid(s)


def cross_strut(notched: bool):
    """Transverse strut in its own frame: X from the front face backwards is negative."""
    h, he, y0 = ST.cross_height, ST.cross_end_height, LOWER_IN - ST.cross_end_length
    half = [(LOWER_IN, 0), (LOWER_IN, he), (y0, h)]
    if notched:
        g = ST.gearbox_notch_half_width
        half += [(g + 40, h), (g, h - ST.gearbox_notch_height)]
    s = cross(half + [(-y, z) for y, z in half[::-1]], -ST.cross_thickness, 0)
    for k in (-1, 1):
        s -= block((-50, 50), (k * ST.long_y - ST.long_thickness / 2 - 0.5, k * ST.long_y + ST.long_thickness / 2 + 0.5),
                   (-1, he))
    return solid(s)


def _above_belly(shape):
    """Cut a wall fitting (frame of `wall_frame`) off at the belly plate."""
    z = BELLY_TOP + 1 - lo.arm_pivot(0, "L")[1]
    return shape & Pos(0, z + 500, 0) * Box(1000, 1000, 1000)


def wall_frame(x: float, k: int, z: float) -> np.ndarray:
    """Frame on the inner face of the left (k = 1) or right hull side: Z inwards, Y up."""
    return frame((x, k * LOWER_IN, z), (0, -k, 0), (k, 0, 0))


def arm_bearing():
    """Outer bearing of a swing arm; Z = 0 on the inner face of the hull side, +Z inwards."""
    r, rt = ST.bearing_bore_radius, bearing_tube_radius()
    return solid(_above_belly(spin([
        (r, -PL.lower_side), (rt, -PL.lower_side), (rt, 0), (ST.bearing_flange_radius, 0),
        (ST.bearing_flange_radius, ST.bearing_flange), (rt, ST.bearing_flange), (rt, ST.bearing_length),
        (r, ST.bearing_length)])))


def arm_ring():
    """Inner bearing ring of a swing arm in the longitudinal strut, centred on the strut."""
    ro, ri, h = ST.ring_outer_radius, ST.ring_inner_radius, ST.ring_length / 2
    return solid(spin([(ri, -h), (ro, -h), (ro, h), (ri, h)]))


def bar_anchor():
    """Fixed seat of a torsion bar on the opposite wall; frame as arm_bearing."""
    ri = rg.SU.spline_hull_end_od / 2 + ST.anchor_bore_gap
    ro, rf, f, h = ST.anchor_radius, ST.anchor_flange_radius, ST.anchor_flange, ST.anchor_length
    return solid(_above_belly(spin([(0, 0), (rf, 0), (rf, f), (ro, f), (ro, h), (ri, h), (ri, f), (0, f)])))


def floor_beam():
    """U-beam under the crew floor (left)."""
    z1, h, t = BELLY_TOP + ST.beam_top, ST.beam_height, ST.beam_wall
    x, y = (FW.x_front, ST.beam_front_x), ST.beam_y
    s = block(x, (y - ST.beam_width, y), (z1 - h, z1))
    return solid(s - block((x[0] - 1, x[1] + 1), (0, y - t), (z1 - h + t, z1 - t)))


def _floor_panel(x, y):
    """Tread plate on a frame of flat strips, clear of the turret floor."""
    z = ST.floor_top_z
    face = Face(Wire.make_polygon([Vector(a, b, 0) for a, b in ((x[0], y[0]), (x[1], y[0]), (x[1], y[1]), (x[0], y[1]))],
                                  close=True))
    plate = extrude(face, ST.floor_plate, dir=(0, 0, 1)) - disc(turret_axis_x(), 0, ST.floor_turret_radius, -1, 50)
    outline = plate.faces().sort_by(Axis.Z)[0]
    low = ST.floor_frame - ST.floor_plate
    rim = extrude(outline, low, dir=(0, 0, -1)) - extrude(offset(outline, -12), low + 1, dir=(0, 0, -1))
    return solid((plate + rim).moved(Location((0, 0, z - ST.floor_plate))))


def floor_front(left: bool):
    x, w = (ST.floor_front_rear_x, ST.floor_front_x), ST.floor_half_width
    return _floor_panel(x, (ST.floor_front_gap_left, w) if left else (-w, ST.floor_front_gap_right))


def floor_rear(where: str):
    x = (FW.x_front + 5, turret_axis_x() - 300)
    y = {"L": (470, ST.floor_half_width), "R": (-ST.floor_half_width, -470), "C": (-460, 460)}[where]
    if where == "C":
        x = (x[0], turret_axis_x() - 500)
    s = _floor_panel(x, y)
    if where == "R":                                      # notch for the pipe of the bilge pump
        p = BILGE["pipe"]
        s -= block((x[0] - 1, p.riser_x + p.radius + 8), (p.riser_y - p.radius - 8, p.riser_y + p.radius + 8), (ST.floor_top_z - 60, ST.floor_top_z + 5))
    return solid(s)


# ---- engine compartment ---------------------------------------------------

def compartment_floor():
    """Sheet floor between the engine room wall and the sponson floor."""
    x0, x1 = FW.x_front - FW.thickness, REAR_IN.x(SP.z_rear + 20)
    t = EB.wall_thickness
    pts = [(x0, sponson_top(x0)), (x1, sponson_top(x1))]
    s = side(pts + [(x1, pts[1][1] - t), (x0, pts[0][1] - t)], WALL_OUT, LOWER_IN + PL.weld_notch)
    return solid(s)


def fan_axis() -> tuple[float, float]:
    """(x, z) of the fan drive shaft."""
    return (CO.radiator_x_front - CO.radiator_thickness - CO.fan_axis_offset, _radiator_base() + CO.fan_axis_height)


def fan_plane_centre() -> tuple[float, float]:
    s, c = _tilt(CO.fan_tilt)
    x, z = fan_axis()
    return x - CO.fan_plane * s, z + CO.fan_plane * c


def _radiator_base() -> float:
    return sponson_top(CO.radiator_x_front + 45)


def engine_wall(which: str = "L"):
    """Sheet wall between the engine and the radiator compartment; the right one
    is mirrored afterwards."""
    x0, x1, xf = FW.x_front - FW.thickness, REAR_IN.x(SP.z_rear + 20), EB.frame_x_front
    t, z = EB.wall_thickness, ROOF_LOW - EB.frame_depth
    s = side([(x0, sponson_top(x0) - t), (x0, ROOF_LOW), (xf, ROOF_LOW), (xf, z), (REAR_IN.x(z), z),
              (x1, sponson_top(x1) - t)], EB.wall_y, WALL_OUT)
    s -= side([(REAR_IN.x(0), 0), (REAR_IN.x(3000), 3000), (-BIG, 3000), (-BIG, 0)], 0, BIG)
    x, z = fan_axis()
    s -= rod((x, 0, z), (x, BIG, z), CO.shaft_hole_radius)
    # fuel pipe of the upper tank, vent pipe, end of the vent pipe on the right (engine_bay.py)
    holes = [(BAY.wall_tank_x, BAY.wall_tank_z, 15.5), (BAY.wall_vent_x, BAY.wall_vent_z, 7)]
    if which == "R":
        holes.append((BAY.wall_out_x, BAY.wall_out_z, 7))
    for x, z, r in holes:
        s -= rod((x, 0, z), (x, BIG, z), r)
    return solid(s)


def cover_frame():
    """Frame that carries the engine hatch; its rear end is cut by the rear plate."""
    x0, w, b = EB.frame_x_front, EB.frame_half_width, EB.frame_bar
    z = (ROOF_LOW - EB.frame_depth, ROOF_LOW)
    s = block((O.rear_notch_x, x0), (-w, w), z)
    a = x0 - b
    c = a - EB.frame_opening
    d = c - EB.frame_crossbar
    zz = (z[0] - 1, z[1] + 1)
    s -= block((c, a), (b - w, w - b), zz) + block((d - EB.frame_rear_opening, d), (b - w, w - b), zz)
    s -= side([(REAR_IN.x(0), 0), (REAR_IN.x(3000), 3000), (-BIG, 3000), (-BIG, 0)], -BIG, BIG)
    return solid(s)


def engine_hatch():
    w = EB.hatch_half_width
    s = block((EB.hatch_x_rear + 2, EB.hatch_x_front), (-w, w), (ROOF_LOW, ROOF_LOW + EB.hatch_thickness))
    return solid(s - disc(EB.air_cap_x, 0, EB.air_hole_radius, ROOF_LOW - 1, O.deck_z + 1))


def _mushroom(x, y, r, h, hole):
    """Armoured cap on a short perforated collar."""
    s = spin([(0, h - 14), (r - 8, h - 14), (r - 8, h * 0.35), (r, h * 0.35), (r, h - 12), (r - 25, h), (0, h)])
    for k in range(4):
        s += block((-10, 10), (hole + 4, hole + 24), (0, h - 13)).moved(Location((0, 0, 0), (0, 0, 45 + 90 * k)))
    return solid(s.moved(Location((x, y, O.deck_z))))


def air_cap():
    return _mushroom(EB.air_cap_x, 0, EB.air_cap_radius, EB.air_cap_height, EB.air_hole_radius)


def rear_cover():
    w = EB.hatch_half_width
    s = block((O.rear_notch_x, EB.hatch_x_rear), (-w, w), (ROOF_LOW, O.deck_z))
    s -= disc(EB.snorkel_x, EB.snorkel_y, EB.snorkel_radius - 45, ROOF_LOW - 1, O.deck_z + 1)
    s -= disc(EB.snorkel_x, EB.intake_y, EB.intake_radius - 20, ROOF_LOW - 1, O.deck_z + 1)
    return solid(s)


def snorkel_cap():
    return _mushroom(EB.snorkel_x, EB.snorkel_y, EB.snorkel_radius, EB.snorkel_height, EB.snorkel_radius - 45)


def intake_cap():
    s = disc(EB.snorkel_x, EB.intake_y, EB.intake_radius, O.deck_z, O.deck_z + 20)
    return solid(s + disc(EB.snorkel_x, EB.intake_y, EB.intake_radius - 21, ROOF_LOW, O.deck_z + 1))


# ---- radiator compartments (left side) -------------------------------------

def _slots(x, y, rows: int, bays: int, z):
    """Openings of a grille: `bays` columns across, `rows` along the vehicle."""
    rim, rib, slat = CO.grille_rim, CO.grille_rib, CO.slat
    x, y = (min(x) + rim, max(x) - rim), (min(y) + rim, max(y) - rim)
    dx, dy = (x[1] - x[0] + slat) / rows, (y[1] - y[0] + rib) / bays
    return [block((x[0] + i * dx, x[0] + (i + 1) * dx - slat), (y[0] + j * dy, y[0] + (j + 1) * dy - rib), z)
            for i in range(rows) for j in range(bays)]


def inlet_grille():
    x1 = CO.inlet_x_front
    x0, xs = x1 - CO.inlet_length, x1 - CO.inlet_length + CO.inlet_seat
    top, y = CO.grille_top_z, (CO.grille_inner_y, SEAT)
    mid = top - CO.grille_bars
    s = side([(x0, mid), (x0, top), (x1 - CO.inlet_bevel, top), (x1 - CO.inlet_lip, O.deck_z), (x1, O.deck_z),
              (x1, mid)], *y)
    s -= _slots((x0, xs), y, int(CO.inlet_slots), int(CO.inlet_bays), (mid - 1, top + 1))
    c = (CO.filler_x, CO.filler_y)
    s += disc(*c, CO.filler_radius, mid, top)
    b, yb = (mid - CO.grille_base, mid), (y[0] + 2, UPPER_IN - 2)
    s += block((x0, xs), yb, b) - block((x0 + 40, xs - 40), (yb[0] + 40, yb[1] - 40), (b[0] - 1, b[1] + 1))
    return solid(s - disc(*c, FU.upper_neck_radius + 15, 0, BIG))


def filler_cap():
    c, z = (CO.filler_x, CO.filler_y), CO.grille_top_z
    return solid(disc(*c, CO.filler_radius - 5, z, z + 15) + disc(*c, FU.upper_neck_radius + 13, z - 25, z + 1))


def inlet_duct():
    """Welded duct under the grille: slides the air down to the radiator."""
    xs, t = CO.inlet_x_front - CO.inlet_length + CO.inlet_seat, CO.duct_plate
    x0 = xs - CO.inlet_seat
    z1 = CO.grille_top_z - CO.grille_bars - CO.grille_base
    z0, w = z1 - CO.duct_depth, CO.duct_width / 2
    s_, c_ = _tilt(CO.duct_slope)
    slope = Line((xs, z1), (-c_, -s_))
    foot = (slope.x(z0), z0)
    wall = [(xs, z1), (x0, z1), (x0 - 60, z1 - 60), (x0 - 60, z0), foot]
    yc = CO.centre_y
    s = side(wall, yc - w, yc - w + t) + side(wall, yc + w - t, yc + w)
    inner = slope.offset(t)
    s += side([(xs, z1), (inner.x(z1), z1), (inner.x(z0 + t), z0 + t), (x0 - 60, z0 + t), (x0 - 60, z0), foot],
              yc - w, yc + w)
    c, r = (CO.filler_x, CO.filler_y), FU.upper_neck_radius + 15
    s += disc(*c, r + 5, z0, z1) & side([(xs, z1), (x0 - 60, z1), (x0 - 60, z0), foot], yc - w, yc + w)
    return solid(s - disc(*c, r, 0, BIG))


def radiator():
    x1, w, h = CO.radiator_x_front, CO.radiator_width / 2, CO.radiator_height
    x0, z, f = x1 - CO.radiator_thickness, _radiator_base(), CO.radiator_foot
    half = [(w, f), (w, h - CO.radiator_shoulder), (w * 0.55, h)]
    s = cross(half + [(-y, v) for y, v in half[::-1]], x0, x1).moved(Location((0, CO.centre_y, z)))
    for k in (-1, 1):
        y = CO.centre_y + k * (w - 110)
        s += block((x0 + 20, x1 + 40), (y - 50, y + 50), (z, z + f + 1))
    return solid(s)


def fan_duct():
    """Curved casting from the radiator up to the two fans."""
    x0, z0, wall = CO.radiator_x_front - CO.radiator_thickness, _radiator_base(), CO.duct_wall
    outline = [(0, 592), (117, 592), (525, 356), (525, 330), (416, 181), (349, 128), (189, 69), (0, 37)]
    pts = [(x0 - a, z0 + b) for a, b in outline]
    yc, w = CO.centre_y, CO.radiator_width / 2
    face = Face(Wire.make_polygon([Vector(x, 0, z) for x, z in pts], close=True))
    inner = offset(face, -wall)
    s = side(pts, yc - w, yc + w)
    room = side(pts, yc - w + 1, yc + w - 1)
    s -= Pos(0, yc + w - wall, 0) * extrude(inner, 2 * (w - wall), dir=(0, -1, 0))
    s -= block((x0 - wall - 2, x0 + 1), (yc - w + wall, yc + w - wall), (z0 + 37 + 2 * wall, z0 + 592 - 2 * wall))
    n = np.array([-sin(radians(CO.fan_tilt)), 0, cos(radians(CO.fan_tilt))])
    for y in fan_ys():
        cx, cz = fan_plane_centre()
        c = np.array([cx, y, cz])
        s -= rod(c - 60 * n, c + 60 * n, CO.fan_diameter / 2)
        s += put(_guide_vanes(), frame(c, n, (0, 1, 0))) & room
    x, z = fan_axis()
    for k in (-1, 1):                                 # room for the clamping ring of the water seal
        s -= rod((x, yc + k * (w - wall), z), (x, yc + k * (w - wall - 14), z), 100)
    return solid(s - rod((x, WALL_OUT, z), (x, yc - w + wall + 5, z), CO.shaft_hole_radius))


def _guide_vanes():
    """Collar below a fan with the fixed vanes and the ring that carries the bearings; frame of the fan."""
    r, zt = CO.fan_diameter / 2, CO.vane_ring_z
    zb = zt - CO.vane_height
    s = rod((0, 0, zb), (0, 0, -3), r + CO.duct_wall) - rod((0, 0, zb - 1), (0, 0, 0), r)
    r0, r1 = CO.vane_ring_inner, CO.vane_ring_radius
    s += rod((0, 0, zt - 8), (0, 0, zt), r1) + (rod((0, 0, zb), (0, 0, zt), r1) - rod((0, 0, zb - 1), (0, 0, zt + 1), r1 - 5))
    s -= rod((0, 0, zt - 20), (0, 0, zt + 1), r0)
    n = int(CO.vane_count)
    vane = Pos((r1 + r) / 2, 0, (zb + zt) / 2) * Rot(20, 0, 0) * Box(r - r1 + 5, 4, CO.vane_height + 8)
    keep = rod((0, 0, zb), (0, 0, zt), r + 3)
    for k in range(n):
        s += (Rot(0, 0, 360 * (k + 0.5) / n) * vane) & keep
    return s


def fan_ys() -> tuple[float, float]:
    return CO.centre_y - CO.fan_spacing / 2, CO.centre_y + CO.fan_spacing / 2


def fan():
    """Fan in its own frame: Z = air flow, Z = 0 at the outlet plane."""
    r, h, d = CO.fan_diameter / 2 - CO.fan_gap, CO.fan_hub_radius, CO.fan_depth
    t = CO.fan_hub_rim                                # dish: rim and disc, open towards the drive
    s = rod((0, 0, -d), (0, 0, -4), h) - rod((0, 0, -d - 1), (0, 0, -4 - t), h - t)
    s -= rod((0, 0, -d), (0, 0, 0), CO.fan_bore)
    for k in range(6):                                # bolts of the steel hub (engine_bay.fan_shaft)
        s -= Rot(0, 0, 60 * k) * rod((32, 0, -d), (32, 0, 0), 3.3)
    n = int(CO.fan_blades)
    blade = Pos((h + r) / 2 - 6, 0, -d / 2) * Rot(35, 0, 0) * Box(r - h + 4, 78, 5)
    keep = rod((0, 0, -d - 10), (0, 0, -2), r)
    for k in range(n):
        s += (Rot(0, 0, 360 * k / n) * blade) & keep
    return solid(s)


def radiator_cover():
    """Plate above the radiator, level with the grilles; ledges carry it at both sides."""
    x, z, y = (CO.outlet_x_front, CO.inlet_x_front - CO.inlet_length), CO.cover_z, (CO.grille_inner_y, SEAT)
    s = block(x, y, (z, CO.grille_top_z))
    s += block(x, (UPPER_IN, SEAT), (ROOF_LOW, z + 1)) + block(x, (y[0], y[0] + 25), (ROOF_LOW, z + 1))
    return solid(s)


def outlet_grille():
    x, y = (O.rear_notch_x, CO.outlet_x_front), (CO.grille_inner_y, SEAT)
    top = CO.grille_top_z
    s = block(x, y, (top - CO.grille_bars, top))
    return solid(s - _slots(x, y, int(CO.outlet_slots), int(CO.outlet_bays), (0, BIG)))


# ---- fuel, exhaust, mudguards ----------------------------------------------

def upper_tank():
    """Wedge-shaped tank under the inlet duct; it lies on the sloping sponson floor."""
    a, h, w = FU.upper_length, FU.upper_height, FU.upper_width / 2
    s = side([(0, 0), (0, h), (-FU.upper_top, h), (-a, FU.upper_rear_height), (-a, 0)], -w, w)
    x = FU.upper_x_front
    slope = -np.degrees(np.arctan2(FLOOR_REAR.d[1], FLOOR_REAR.d[0]) - np.pi)
    s = s.rotate(Axis.Y, slope).moved(Location((x, CO.centre_y, sponson_top(x) + FU.strip)))
    c = (CO.filler_x, CO.centre_y)
    return solid(s + rod((*c, sponson_top(c[0]) + h - 60), (*c, sponson_top(x) + h + 128), FU.upper_neck_radius))


def lower_tank():
    y = (FU.lower_y_inner, FU.lower_y_outer)
    h = FU.lower_volume * 1e6 / ((y[1] - y[0]) * FU.lower_length)
    return block((FU.lower_x_front - FU.lower_length, FU.lower_x_front), y, (FU.lower_z, FU.lower_z + h))


def muffler():
    """Muffler in its own frame: Z up, origin at the lower end of the tube."""
    r, t, h = EX.diameter / 2, EX.wall, EX.length
    rv = EX.valve_diameter / 2
    s = spin([(rv - 6, h - t), (r - t, h - t), (r - t, t), (61, t), (61, 0), (r, 0), (r, h), (rv, h),
              (rv, h + EX.valve_height), (rv - 6, h + EX.valve_height)])
    flap = Pos(-rv, 0, h + EX.valve_height) * Rot(0, -70, 0) * Pos(rv, 0, 6) * Cylinder(rv, 8)
    return solid(s + flap + block((-rv - 8, -rv + 8), (-15, 15), (h + EX.valve_height - 30, h + EX.valve_height + 8)))


def exhaust_pipe():
    """Pipe through the rear plate into the bottom of the left muffler."""
    x, z, r = EX.x, EX.pipe_z, 60.0
    inner = REAR_IN.x(z) + 60
    s = rod((x, EX.y, z), (inner, EX.y, z), r) + rod((x, EX.y, z), (x, EX.y, EX.z_bottom), r)
    s += Pos(x, EX.y, z) * Sphere(r)
    i = rod((x, EX.y, z), (inner + 1, EX.y, z), r - 4) + rod((x, EX.y, z), (x, EX.y, EX.z_bottom + 1), r - 4)
    return solid(s - i - Pos(x, EX.y, z) * Sphere(r - 4))


def exhaust_guard():
    """Cast armour around the pipe below the muffler."""
    x, z1 = EX.x, EX.z_bottom - 5
    z0, r, t = z1 - EX.guard_height, 145.0, 25.0
    def body(r, a, b):  # noqa: E306
        return disc(x, EX.y, r, a, b) + block((x, x + 500), (EX.y - r, EX.y + r), (a, b))
    s = body(r, z0, z1) - body(r - t, z0 + t, z1 + 1)
    return solid(s - side([(REAR.x(0), 0), (REAR.x(3000), 3000), (BIG, 3000), (BIG, 0)], -BIG, BIG))


def exhaust_shield():
    x, w, t = EX.x, EX.shield_width / 2, EX.shield_plate
    def body(r, a, b):  # noqa: E306
        half = disc(x, EX.y, r, a, b) & block((x - 500, x), (-BIG, BIG), (0, BIG))
        return half + block((x, x + 115), (EX.y - r, EX.y + r), (a, b))
    return solid(body(w, EX.shield_z0, EX.shield_z1) - body(w - t, EX.shield_z0 - 1, EX.shield_z1 + 1)
                 - block((x + 100, x + 200), (EX.y - w + t, EX.y + w - t), (0, BIG)))


def _skirt_line():
    return Line((298, FE.skirt_z_front), (298 + 4561, FE.skirt_z_front - FE.skirt_z_rear))


def skirt():
    """One side skirt (left) in its frame: X along the row, Y as in the vehicle, Z = 0 at the top edge."""
    n = (FE.skirt_x_front - FE.skirt_x_rear) / FE.skirt_count
    y0, t, w, b, h = PL.upper_half_width, FE.sheet, FE.skirt_width, FE.skirt_leg, FE.skirt_drop
    y1 = y0 + w + t
    return solid(cross([(y0, 0), (y0 + t, 0), (y0 + t, -b), (y1, -h), (y1, -h - FE.skirt_lip),
                        (y1 - t, -h - FE.skirt_lip), (y1 - t, -h - 1), (y0, -b - 2)], 3 - n, -3))


def front_mudguard():
    g = GLACIS.offset(-FE.front_gap)
    t = g.offset(-FE.sheet)
    x0, x1 = FRONT.x(O.glacis_z + 40) + 5, FE.front_x
    s = side([(x0, g.z(x0)), (x1, g.z(x1)), (x1, g.z(x1) - 40), (x1 + FE.sheet, g.z(x1) - 40),
              (x1 + FE.sheet, t.z(x1)), (x0, t.z(x0))], FE.front_inner_y, PL.upper_half_width + FE.skirt_width)
    return solid(s)


def rear_mudguard():
    z = SP.z_rear - 12
    top = Line((REAR.x(z) - 6, z), (FE.rear_x - REAR.x(z) + 6, FE.rear_z - z))
    low = top.offset(-FE.sheet)
    x0, x1 = top.p[0], FE.rear_x
    return solid(side([(x0, top.z(x0)), (x1, top.z(x1)), (x1, low.z(x1)), (x0, low.z(x0))],
                      FE.front_inner_y, PL.upper_half_width - 2))


# ---- lists ------------------------------------------------------------------

I4 = np.eye(4)


def build_parts() -> dict[str, tuple]:
    """part -> (function, material, group)."""
    parts = {
        "front_plate": (front_plate, "armour"), "glacis": (glacis, "armour"),
        "upper_nose": (upper_nose, "armour"), "lower_nose": (lower_nose, "armour"),
        "belly": (belly, "armour"), "rear_plate": (rear_plate, "armour"),
        "rear_bottom": (rear_bottom, "armour"), "roof": (roof, "armour"),
        "lower_side_L": (lambda: lower_side("L"), "armour"), "lower_side_R": (lambda: lower_side("R"), "armour"),
        "ventilator": (ventilator, "fitting"),
        "visor_upper": (lambda: visor_shield(True), "fitting"),
        "visor_lower": (lambda: visor_shield(False), "fitting"),
        "visor_block_L": (lambda: visor_block(1), "fitting"), "visor_block_R": (lambda: visor_block(-1), "fitting"),
        "visor_guard": (visor_guard, "fitting"), "mg_bezel": (mg_bezel, "fitting"),
        "firewall": (firewall, "inner"), "firewall_recess": (firewall_recess, "inner"),
        "firewall_door": (firewall_door, "inner"),
        "firewall_step_L": (lambda: firewall_step(1), "inner"), "firewall_step_R": (lambda: firewall_step(-1), "inner"),
        "long_strut_L": (lambda: long_strut("L"), "inner"), "long_strut_R": (lambda: long_strut("R"), "inner"),
        "cross_strut": (lambda: cross_strut(False), "inner"),
        "cross_strut_front": (lambda: cross_strut(True), "inner"),
        "arm_bearing": (arm_bearing, "inner"), "arm_ring": (arm_ring, "inner"), "bar_anchor": (bar_anchor, "inner"),
        "floor_front_L": (lambda: floor_front(True), "floor"), "floor_front_R": (lambda: floor_front(False), "floor"),
        "floor_rear_L": (lambda: floor_rear("L"), "floor"), "floor_rear_R": (lambda: floor_rear("R"), "floor"),
        "floor_rear_C": (lambda: floor_rear("C"), "floor"),
        "cover_frame": (cover_frame, "deck"), "engine_hatch": (engine_hatch, "deck"), "air_cap": (air_cap, "deck"),
        "rear_cover": (rear_cover, "deck"), "snorkel_cap": (snorkel_cap, "deck"), "intake_cap": (intake_cap, "deck"),
        "fan": (fan, "cooling"), "muffler": (muffler, "exhaust"),
    }
    for name, make, group in (
            ("upper_side", upper_side, "armour"), ("sponson_floor", sponson_floor, "armour"),
            ("crew_hatch", crew_hatch, "deck"), ("floor_beam", floor_beam, "floor"),
            ("compartment_floor", compartment_floor, "inner"),
            ("engine_wall", engine_wall, "inner"),
            ("inlet_grille", inlet_grille, "deck"), ("filler_cap", filler_cap, "deck"),
            ("radiator_cover", radiator_cover, "deck"), ("outlet_grille", outlet_grille, "deck"),
            ("inlet_duct", inlet_duct, "cooling"), ("radiator", radiator, "cooling"), ("fan_duct", fan_duct, "cooling"),
            ("upper_tank", upper_tank, "fuel"), ("lower_tank", lower_tank, "fuel"),
            ("exhaust_pipe", exhaust_pipe, "exhaust"), ("exhaust_guard", exhaust_guard, "exhaust"),
            ("exhaust_shield", exhaust_shield, "exhaust"), ("skirt", skirt, "fender"),
            ("front_mudguard", front_mudguard, "fender"), ("rear_mudguard", rear_mudguard, "fender")):
        parts[name + "_L"] = (make, group)
        parts[name + "_R"] = (lambda f=make: solid(mirrored(f())), group)
    parts["engine_wall_R"] = (lambda: solid(mirrored(engine_wall("R"))), "inner")
    return parts


MATERIAL = {"radiator": "radiator", "fan_duct": "alloy", "fan": "alloy", "upper_tank": "fuel", "lower_tank": "fuel"}


def material(part: str) -> str:
    return MATERIAL.get(part.removesuffix("_L").removesuffix("_R"), "steel")


def density(mat: str) -> float:
    return getattr(P["materials"], mat + "_density")


def assembly() -> list[tuple[str, str, np.ndarray]]:
    """(instance, part, matrix) of the whole hull."""
    out = []
    several = {"cross_strut", "cross_strut_front", "arm_bearing", "arm_ring", "bar_anchor", "fan", "muffler",
               "skirt_L", "skirt_R"}
    out += [(n, n, I4) for n in build_parts() if n not in several]
    for k in range(int(ST.cross_count)):
        m = frame((ST.cross_x_first - k * ST.cross_pitch, 0, BELLY_TOP), (0, 0, 1), (1, 0, 0))
        out.append((f"cross_strut_{k + 1}", "cross_strut" if k else "cross_strut_front", m))
    for which, k in (("L", 1), ("R", -1)):
        for i, (x, z) in enumerate(arm_pivots(which), 1):
            out.append((f"arm_bearing_{which}{i}", "arm_bearing", wall_frame(x, k, z)))
            out.append((f"arm_ring_{which}{i}", "arm_ring", frame((x, k * ST.long_y, z), (0, -k, 0), (1, 0, 0))))
            out.append((f"bar_anchor_{which}{i}", "bar_anchor", wall_frame(x, -k, z)))
        s, c = _tilt(CO.fan_tilt)
        cx, cz = fan_plane_centre()
        for j, y in enumerate(fan_ys(), 1):
            out.append((f"fan_{which}{j}", "fan", frame((cx, k * y, cz), (-s, 0, c), (c, 0, s))))
        out.append((f"muffler_{which}", "muffler", frame((EX.x, k * EX.y, EX.z_bottom), (0, 0, 1), (1, 0, 0))))
        line = _skirt_line()
        n = (FE.skirt_x_front - FE.skirt_x_rear) / FE.skirt_count
        for j in range(int(FE.skirt_count)):
            x = FE.skirt_x_front - j * n
            m = frame((x, 0, line.z(x)), (-line.d[1], 0, line.d[0]), (line.d[0], 0, line.d[1]))
            out.append((f"skirt_{which}{j + 1}", f"skirt_{which}", m))
    return out


def openings() -> dict:
    """Centres of the openings and sound-relevant points in the vehicle frame."""
    g = CO.grille_top_z
    x_in = CO.inlet_x_front - CO.inlet_length + CO.inlet_seat / 2
    cx, cz = fan_plane_centre()
    return {
        "turret_axis": [turret_axis_x(), 0, O.deck_z],
        "crew_hatches": [[RO.hatch_x, k * RO.hatch_y, O.deck_z] for k in (1, -1)],
        "ventilator": [RO.ventilator_x, RO.ventilator_y, O.deck_z],
        "driver_visor": [FRONT.x(FF.visor_z), FF.visor_y, FF.visor_z],
        "hull_machine_gun": [FRONT.x(FF.mg_z), FF.mg_y, FF.mg_z],
        "inlet_grilles": [[x_in, k * CO.centre_y, g] for k in (1, -1)],
        "outlet_grilles": [[(O.rear_notch_x + CO.outlet_x_front) / 2, k * CO.centre_y, g] for k in (1, -1)],
        "fans": [[cx, k * y, cz] for k in (1, -1) for y in fan_ys()],
        "exhaust_outlets": [[EX.x, k * EX.y, EX.z_bottom + EX.length + EX.valve_height] for k in (1, -1)],
        "firewall_front_x": FW.x_front,
        "firewall_recess_x": FW.x_front - FW.recess_depth,
        "sponson_underside": [[SP.x_break_front, SP.z_front], [SP.x_break_rear, SP.z_break_rear], [SP.x_rear, SP.z_rear]],
    }
