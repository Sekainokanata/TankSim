"""Layout of the running gear (left side; the right side is mirrored).

World frame (mm): X forward, Y left (outwards for the left track), Z up.
Origin: X at the first (front) road wheel axle, Y at the centre of the
520 mm section of the track (guide teeth centre), Z on the ground.

The track runs around the sprocket, the idler and the road wheels; the
upper run rests on the road wheels of stations 2 to 7, as D 656/21
describes (the tank has no return rollers). The idler is the track tensioner, so its fore-aft
position is solved so that exactly `links_per_side` links close the loop.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import asin, atan2, cos, pi, radians, sin

import numpy as np

from . import running_gear as rg
from .params import load

L = load("layout")
ST, ROWS, SUS, SPL, IDL = L["stations"], L["rows"], L["suspension"], L["sprocket"], L["idler"]


# --------------------------------------------------------------------------
# small matrix helpers (4x4, column vectors, mm)
# --------------------------------------------------------------------------
def translate(x: float, y: float, z: float) -> np.ndarray:
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def rot_x(deg: float) -> np.ndarray:
    a = radians(deg)
    m = np.eye(4)
    m[1:3, 1:3] = [[cos(a), -sin(a)], [sin(a), cos(a)]]
    return m


def rot_y(deg: float) -> np.ndarray:
    a = radians(deg)
    m = np.eye(4)
    m[0, 0], m[0, 2], m[2, 0], m[2, 2] = cos(a), sin(a), -sin(a), cos(a)
    return m


def rot_z(deg: float) -> np.ndarray:
    a = radians(deg)
    m = np.eye(4)
    m[0:2, 0:2] = [[cos(a), -sin(a)], [sin(a), cos(a)]]
    return m


def frame(origin, x_dir, y_dir, z_dir) -> np.ndarray:
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x_dir, y_dir, z_dir, origin
    return m


# Wheels are modelled with their axle along local Z; these map it to world Y.
AXLE_Z_TO_Y_OUT = rot_x(-90)   # local +Z -> world +Y
AXLE_Z_TO_Y_IN = rot_x(90)     # local +Z -> world -Y


@dataclass
class Instance:
    name: str
    part: str          # mesh name (file stem of the exported GLB)
    material: str
    matrix: np.ndarray

    def as_dict(self) -> dict:
        return {"name": self.name, "part": self.part, "material": self.material,
                "matrix": [round(float(v), 4) for v in self.matrix.reshape(-1)]}


@dataclass
class Layout:
    instances: list[Instance] = field(default_factory=list)
    track_pins: np.ndarray | None = None
    idler_x: float = 0.0
    closure_error: float = 0.0
    notes: dict = field(default_factory=dict)


# --------------------------------------------------------------------------
# geometry of the static (loaded) state
# --------------------------------------------------------------------------
def pin_line_offset() -> float:
    """Distance from the wheel-side face of a link to its pin axis."""
    return rg.pin_depth()


def wheel_centre_height() -> float:
    """Road wheel axle height on flat ground: grouser + plate + radius."""
    return rg.link_height() + rg.RW.diameter / 2


def station_x(i: int) -> float:
    return -i * ST.spacing


def arm_direction(side: str = "L") -> int:
    """+1: leading arm (wheel ahead of its pivot), -1: trailing arm."""
    return int(ST.arm_direction if side == "L" else ST.arm_direction_right)


def arm_pivot(i: int, side: str = "L") -> tuple[float, float]:
    """(x, z) of the torsion bar axis of station i (0 = front)."""
    th = radians(rg.SU.arm_static_angle)
    d = arm_direction(side)  # -1: wheel behind the pivot (trailing arm)
    return station_x(i) - d * rg.SU.arm_length * cos(th), wheel_centre_height() + rg.SU.arm_length * sin(th)


def station_rows(i: int) -> list[tuple[str, float]]:
    key = ROWS.odd_station_rows if i % 2 == 0 else ROWS.even_station_rows  # i=0 is station 1
    out = []
    for row in str(key).split(","):
        if row == "central2":
            out += [("central_in", -ROWS.central), ("central_out", ROWS.central)]
        else:
            out.append((row, getattr(ROWS, row)))
    return out


# --------------------------------------------------------------------------
# track path
# --------------------------------------------------------------------------
def _circles(idler_x: float) -> list[tuple[float, float, float]]:
    t2 = pin_line_offset()
    circ = [(SPL.x, rg.SP.center_height, rg.sprocket_pitch_radius()),
            (idler_x, IDL.z, rg.P["idler"].diameter / 2 + t2)]
    zc = wheel_centre_height()
    circ += [(station_x(i), zc, rg.RW.diameter / 2 + t2) for i in range(int(ST.count))]
    return circ


def _ext_tangent(ca, ra, cb, rb):
    """Tangent points of the line leaving circle A towards circle B with both
    circles on the left of the direction of travel (a counter-clockwise
    loop). A radius of 0 makes that end a point."""
    ca, cb = np.asarray(ca, float), np.asarray(cb, float)
    d = cb - ca
    dist = float(np.linalg.norm(d))
    u = d / dist
    right = np.array([u[1], -u[0]])
    a = (ra - rb) / dist
    n = a * u + np.sqrt(max(1 - a * a, 0.0)) * right
    return ca + ra * n, cb + rb * n


def _arc(c, r, p_in, p_out, step_deg=0.25) -> list[np.ndarray]:
    """Points on circle c from p_in to p_out going counter-clockwise."""
    a0 = atan2(p_in[1] - c[1], p_in[0] - c[0])
    a1 = atan2(p_out[1] - c[1], p_out[0] - c[0])
    while a1 < a0:
        a1 += 2 * pi
    n = max(int(np.degrees(a1 - a0) / step_deg), 1)
    return [np.array([c[0] + r * cos(a), c[1] + r * sin(a)]) for a in np.linspace(a0, a1, n + 1)]


def top_supports() -> list[int]:
    """Stations (0-based) whose road wheels carry the upper track run."""
    first, last = (int(v) for v in str(rg.TR.top_run_supported_stations).split("-"))
    return list(range(first - 1, last))


def belt_polygon(idler_x: float) -> np.ndarray:
    """Pin line of the track as a closed polygon, counter-clockwise in the
    X-Z plane seen from +Y (bottom run goes forward).

    D 656/21 p.71: no return rollers; the upper run lies on all road wheels
    except the first and the last. Between the sprocket or idler and the
    first or last supporting wheel the run is taken as straight (the links
    may kink at the support, as a chain does)."""
    t2 = pin_line_offset()
    zc = wheel_centre_height()
    rw = rg.RW.diameter / 2 + t2
    spr = (np.array([SPL.x, rg.SP.center_height]), rg.sprocket_pitch_radius())
    idl = (np.array([idler_x, IDL.z]), rg.P["idler"].diameter / 2 + t2)
    n = int(ST.count)
    first = (np.array([station_x(0), zc]), rw)
    last = (np.array([station_x(n - 1), zc]), rw)
    sup = [np.array([station_x(i), zc + rw]) for i in top_supports()]

    # tangent points, following the loop: idler -> last wheel (bottom run
    # starts) -> first wheel -> sprocket -> supports -> idler
    i_out, l_in = _ext_tangent(*idl, *last)
    f_out, s_in = _ext_tangent(*first, *spr)
    s_out, _ = _ext_tangent(*spr, sup[0], 0.0)
    _, i_in = _ext_tangent(sup[-1], 0.0, *idl)
    l_out = last[0] + np.array([0.0, -rw])     # bottom of the last wheel
    f_in = first[0] + np.array([0.0, -rw])     # bottom of the first wheel

    pts = []
    pts += _arc(*last, l_in, l_out)
    pts += _arc(*first, f_in, f_out)
    pts += _arc(*spr, s_in, s_out)
    pts += sup
    pts += _arc(*idl, i_in, i_out)
    # drop consecutive duplicates
    out = [pts[0]]
    for q in pts[1:]:
        if np.linalg.norm(q - out[-1]) > 1e-6:
            out.append(q)
    return np.array(out)


def end_wheel_gaps(idler_x: float) -> tuple[float, float]:
    """Clearance between the upper run and the first / last road wheel
    (D 656/21: about a hand's breadth at the right track tension)."""
    poly = belt_polygon(idler_x)
    top = poly[poly[:, 1] > wheel_centre_height()]
    wheel_top = wheel_centre_height() + rg.RW.diameter / 2
    gaps = []
    for x in (station_x(0), station_x(int(ST.count) - 1)):
        order = np.argsort(top[:, 0])
        z = np.interp(x, top[order, 0], top[order, 1])
        gaps.append(float(z - pin_line_offset() - wheel_top))
    return gaps[0], gaps[1]


def place_pins(poly: np.ndarray, n: int, pitch: float, start: np.ndarray) -> np.ndarray:
    """Walk the closed polygon from `start`, putting pins `pitch` apart
    (straight-line distance, as real links are rigid)."""
    seg_a = poly
    seg_b = np.roll(poly, -1, axis=0)
    # locate the segment holding the start point
    d = np.linalg.norm((seg_a + seg_b) / 2 - start, axis=1)
    k = int(np.argmin(d))
    pins = [start]
    cur = start
    for _ in range(n):
        while True:
            a, b = seg_a[k % len(poly)], seg_b[k % len(poly)]
            if np.linalg.norm(b - cur) >= pitch:
                # solve |a + s (b - a) - cur| = pitch for the s beyond cur
                dvec = b - a
                f = a - cur
                A = dvec @ dvec
                B = 2 * f @ dvec
                C = f @ f - pitch ** 2
                s = (-B + np.sqrt(max(B * B - 4 * A * C, 0))) / (2 * A)
                cur = a + s * dvec
                pins.append(cur)
                break
            k += 1
    return np.array(pins)


def link_matrix(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Track link of the left side between two pins (x, z): centre between the pins, local Z
    towards the inside of the loop, local Y = world +Y, link centre offset outwards."""
    xd = np.array([b[0] - a[0], 0.0, b[1] - a[1]])
    xd /= np.linalg.norm(xd)
    zd = np.cross(xd, np.array([0.0, 1.0, 0.0]))  # inward for a counter-clockwise loop
    mid = np.array([(a[0] + b[0]) / 2, -rg.track_centre_offset(), (a[1] + b[1]) / 2])
    return frame(mid + zd * pin_line_offset(), xd, np.cross(zd, xd), zd)


def track_phase(f: float, rest: tuple | None = None) -> np.ndarray:
    """Pins of the running track after every link has moved on by the fraction f of a
    pitch in the direction of the link numbers. The sprocket has then turned by exactly
    f teeth, so the pins it carries stay in its gaps. The rest of the loop closes with a
    pitch that differs from the real one by a few hundredths of a millimetre (the slack
    a chain takes up in its sag). Same order as Layout.track_pins."""
    ix, pins, _ = rest or solve_track()
    n, c = len(pins), np.array([SPL.x, rg.SP.center_height])
    r = rg.sprocket_pitch_radius()
    on = [k for k in range(n) if abs(np.linalg.norm(pins[k] - c) - r) < 1e-3]
    k0 = on[len(on) // 2]
    a = f * 2 * pi / rg.SP.teeth
    d = pins[k0] - c
    start = c + np.array([cos(a) * d[0] - sin(a) * d[1], sin(a) * d[0] + cos(a) * d[1]])
    poly = belt_polygon(ix)

    def gap(pitch):
        q = place_pins(poly, n, pitch, start)
        back = q[n] - start
        return float(back @ np.array([-sin(a) * d[0] - cos(a) * d[1], cos(a) * d[0] - sin(a) * d[1]])) / r, q
    lo_, hi_ = rg.TR.pitch - 0.3, rg.TR.pitch + 0.3
    for _ in range(40):
        mid = (lo_ + hi_) / 2
        lo_, hi_ = (mid, hi_) if gap(mid)[0] < 0 else (lo_, mid)
    g, q = gap((lo_ + hi_) / 2)
    assert abs(g) < 1e-3 and np.linalg.norm(q[n] - start) < 1e-2, (f, g)
    return np.roll(q[:n], k0, axis=0)


def solve_track(n_links: int | None = None):
    n = int(n_links or rg.TR.links_per_side)
    pitch = rg.TR.pitch
    # start the chain at the bottom of the first road wheel
    start = np.array([station_x(0), wheel_centre_height() - rg.RW.diameter / 2 - pin_line_offset()])

    def closure(ix: float) -> float:
        pins = place_pins(belt_polygon(ix), n, pitch, start)
        # pins[n] should coincide with pins[0]; signed by direction of travel
        # along the loop: positive = chain too short to close.
        gap = pins[n] - pins[0]
        return float(np.linalg.norm(gap)) * (1 if _ahead(pins[n - 1], pins[n], pins[0]) else -1)

    lo, hi = IDL.x_initial + 400, IDL.x_initial - 400  # closer idler = slack
    f_lo, f_hi = closure(lo), closure(hi)
    if f_lo * f_hi > 0:
        raise RuntimeError(f"idler bracket failed: {f_lo:.1f}, {f_hi:.1f}")
    for _ in range(50):
        mid = (lo + hi) / 2
        f_mid = closure(mid)
        if f_lo * f_mid <= 0:
            hi, f_hi = mid, f_mid
        else:
            lo, f_lo = mid, f_mid
        if abs(hi - lo) < 0.01:
            break
    ix = (lo + hi) / 2
    pins = place_pins(belt_polygon(ix), n, pitch, start)
    return ix, pins[:n], float(np.linalg.norm(pins[n] - pins[0]))


def _ahead(prev, last, first) -> bool:
    """True if `first` still lies ahead of `last` (chain did not reach it)."""
    return float((last - prev) @ (first - last)) > 0


# --------------------------------------------------------------------------
# full layout
# --------------------------------------------------------------------------
def build_layout(side: str = "L") -> Layout:
    """Layout of one side. side "L" is built directly; "R" is built as a
    left-hand layout with the right-hand arm direction and then mirrored
    about the vehicle centre line (see mirror_to_right)."""
    lay = Layout()
    inst = lay.instances
    ix, pins, err = solve_track()
    lay.idler_x, lay.track_pins, lay.closure_error = ix, pins, err

    # sprocket and idler, axle along world Y, centred on the 520 mm section
    # turn the sprocket so that its tooth gaps sit on the track pins it carries
    sz = rg.SP.center_height
    d = np.linalg.norm(pins - np.array([SPL.x, sz]), axis=1)
    pin = pins[int(np.argmin(np.abs(d - rg.sprocket_pitch_radius())))]
    phi = np.degrees(np.arctan2(pin[1] - sz, pin[0] - SPL.x))
    step = 360.0 / rg.SP.teeth
    phase = (-phi) % step  # turning by +phase puts a tooth gap on that pin (checked by overlap)
    inst.append(Instance("sprocket_L", "sprocket", "steel",
                         translate(SPL.x, 0, sz) @ AXLE_Z_TO_Y_OUT @ rot_z(phase)))
    inst.append(Instance("idler_L", "idler", "steel",
                         translate(ix, 0, IDL.z) @ AXLE_Z_TO_Y_OUT))

    zc = wheel_centre_height()
    th = rg.SU.arm_static_angle
    d = arm_direction(side)
    arm_y0 = SUS.arm_inner_face_y
    hub_rot = AXLE_Z_TO_Y_IN if SUS.wheel_hub_side < 0 else AXLE_Z_TO_Y_OUT
    hw = rg.RW.tyre_width / 2
    for i in range(int(ST.count)):
        sx = station_x(i)
        rows = station_rows(i)
        for row, y in rows:
            rot = hub_rot
            if row == "central_in":  # back to back pair: inner one is mirrored
                rot = AXLE_Z_TO_Y_OUT if hub_rot is AXLE_Z_TO_Y_IN else AXLE_Z_TO_Y_IN
            m = translate(sx, y, zc) @ rot
            inst.append(Instance(f"wheel_L{i + 1}_{row}", "road_wheel", "steel", m))
            inst.append(Instance(f"tyre_L{i + 1}_{row}", "road_wheel_tyre", "rubber", m))
        # swing arm: local axle at (+arm_length, 0, 0) must point from the
        # pivot to the wheel axle; rotation about Y by (180 - angle) for a
        # trailing arm, by (+angle) for a leading arm.
        px, pz = arm_pivot(i, side)
        stub = max(y for _, y in rows) + 60 - (arm_y0 + rg.SU.arm_thickness)
        ang = 180 - th if d < 0 else th
        inst.append(Instance(f"arm_L{i + 1}", f"swing_arm_{int(round(stub))}", "steel",
                             translate(px, arm_y0, pz) @ rot_y(ang)))
        bar = "torsion_bar_end" if i in (0, int(ST.count) - 1) else "torsion_bar"
        inst.append(Instance(f"torsion_bar_L{i + 1}", bar, "steel",
                             translate(px, arm_y0 + rg.SU.arm_thickness - rg.SU.torsion_bar_length, pz)))

    n = len(pins)
    for k in range(n):
        inst.append(Instance(f"link_L{k + 1:02d}", "track_link", "track_steel", link_matrix(pins[k], pins[(k + 1) % n])))

    lay.notes = {
        "idler_x_mm": round(ix, 1),
        "closure_gap_mm": round(err, 3),
        "wheel_centre_height_mm": round(zc, 1),
        "sprocket_to_idler_mm": round(SPL.x - ix, 1),
        "idler_x_vs_drawing_mm": round(ix - IDL.x_drawing, 1),
        "gap_first_wheel_mm": round(end_wheel_gaps(ix)[0], 1),
        "gap_last_wheel_mm": round(end_wheel_gaps(ix)[1], 1),
    }
    if side == "R":
        mirror_to_right(lay)
    return lay


# --------------------------------------------------------------------------
# right side
# --------------------------------------------------------------------------
# Local reflection used for each mesh when the left-hand layout is mirrored.
# M_right = F @ M @ G: F mirrors the world about the vehicle centre line, G
# mirrors the part in its own frame, so F @ M @ G is a proper rigid motion
# (no negative scale) of the same mesh.
#   wheels, tyres, sprocket, idler: G = mirror in local Y (a plane through
#     the axle; the parts are symmetric to it), giving the exact mirror image
#   track link: G = mirror in local X: the same link turned end for end, so
#     its 725 mm extension still faces outwards and the guide teeth inwards
#   swing arm: G = mirror in local Z: the same arm turned about the vertical,
#     stub outwards (the arm is symmetric to its local XY plane)
#   torsion bar: G = mirror in local X (plane through the bar axis)
_LOCAL_MIRROR = {"track_link": (-1, 1, 1), "swing_arm": (1, 1, -1),
                 "torsion_bar": (-1, 1, 1)}


def vehicle_centre_y() -> float:
    return float(SUS.vehicle_centre_y)


def world_mirror() -> np.ndarray:
    yc = vehicle_centre_y()
    m = np.diag([1.0, -1.0, 1.0, 1.0])
    m[1, 3] = 2 * yc
    return m


def local_mirror(part: str) -> np.ndarray:
    key = next((k for k in _LOCAL_MIRROR if part.startswith(k)), None)
    sx, sy, sz = _LOCAL_MIRROR[key] if key else (1, -1, 1)
    return np.diag([sx, sy, sz, 1.0])


def mirror_to_right(lay: Layout) -> None:
    f = world_mirror()
    for inst in lay.instances:
        inst.matrix = f @ inst.matrix @ local_mirror(inst.part)
        inst.name = inst.name.replace("_L", "_R", 1)
        assert np.linalg.det(inst.matrix[:3, :3]) > 0.999, inst.name


def arm_stub_lengths() -> list[int]:
    """Distinct axle stub lengths needed by the layout (one mesh each)."""
    hw = rg.RW.tyre_width / 2
    out = set()
    for i in range(int(ST.count)):
        stub = max(y for _, y in station_rows(i)) + 60 - (SUS.arm_inner_face_y + rg.SU.arm_thickness)
        out.add(int(round(stub)))
    return sorted(out)
