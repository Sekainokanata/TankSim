"""Drivetrain of Tiger 131 in the world frame of the running gear CAD:
gearbox, steering unit, brakes and both final drives, and its kinematics.

World frame (mm): see layout.py. The input shafts of the final drives
fix the axis of the steering unit: 45.8 deg up and back from the sprocket axis.
"""
from __future__ import annotations

from math import cos, pi, radians, sin

import numpy as np

from . import final_drive as fd
from . import olvar as ol
from . import running_gear as rg
from . import steering as st
from .layout import SPL, SUS, build_layout, frame, translate
from .shapes import Assembly

assert abs(ol.CENTRES - st.LOWER_SHAFT) < 1e-9, "gearbox and steering unit disagree on the lower shaft"

TRACK_GAUGE = 2822.0                                        # mm, D 656/21 p.72 (725 mm track)
SPROCKET = (float(SPL.x), float(rg.SP.center_height))          # x, z
_A = radians(fd.G.input_angle)
OUTPUT_AXIS = (SPROCKET[0] - fd.CENTRES * cos(_A), SPROCKET[1] + fd.CENTRES * sin(_A))


def steering_frame() -> np.ndarray:
    return translate(OUTPUT_AXIS[0], SUS.vehicle_centre_y, OUTPUT_AXIS[1])


def final_drive_frame(side: str) -> np.ndarray:
    """Local Z outwards from the hull side, local X towards the input shaft."""
    yc = SUS.vehicle_centre_y
    half = SUS.hull_side_y - yc
    sg = 1.0 if side == "L" else -1.0
    z = np.array((0.0, sg, 0.0))
    x = np.array((-cos(_A), 0.0, sin(_A)))
    return frame((SPROCKET[0], yc + sg * half, SPROCKET[1]), x, np.cross(z, x), z)


def sprocket_matrix(side: str) -> np.ndarray:
    lay = build_layout(side)
    return next(i.matrix for i in lay.instances if i.part == "sprocket")


def carrier_turn(side: str, sprocket: np.ndarray) -> float:
    """Turn of the carrier that brings its splines in line with the sprocket."""
    x = np.linalg.inv(final_drive_frame(side))[:3, :3] @ sprocket[:3, 0]
    step = 2 * pi / fd.OS.teeth
    a = np.arctan2(x[1], x[0])
    return float((a + step / 2) % step - step / 2)


def assembly(with_sprockets: bool = True) -> Assembly:
    a = Assembly()
    if with_sprockets:
        a.part("sprocket", rg.sprocket())
    for side in ("L", "R"):
        m = sprocket_matrix(side)
        a.merge(fd.assembly(carrier_turn(side, m)), final_drive_frame(side), f"fd_{side}_")
        if with_sprockets:
            a.put(f"sprocket_{side}", "sprocket", m, f"fd_{side}_carrier")
    a.merge(st.assembly(), steering_frame(), "st_")
    a.merge(ol.assembly(), steering_frame(), "ol_")
    return a


# --------------------------------------------------------------------------
# kinematics: speeds of all bodies from the tooth counts alone
# --------------------------------------------------------------------------
# Signs: X shafts positive about +X, Y shafts positive about +Y (vehicle axes),
# engine = +1 (clockwise seen from behind).
STEER = {   # engaged clutches of the L 600 C
    "straight": ("hold",),                    # both steering clutches lock the Stuetzwelle
    "right_large": ("cl_100", "cl_61"), "right_small": ("cl_65", "cl_61"),
    "left_large": ("cl_100", "cl_51"), "left_small": ("cl_65", "cl_51"),
}


def equations(gear: int | None, steer: str, reverse: bool, engine: float):
    """Meshes, planetary sets and closed clutches as rows * speeds = rhs:
    (names, rows, rhs, True for the rows of clutches and brakes)."""
    names = ["IN", "L1", "L3", "L5", "L7", "U2", "U4", "U6", "U8", "OUT", "R9", "R10", "ACC", "BRK", "IDL", "TUR",
             "main", "out_L", "out_R", "sun_L", "sun_R", "support", "counter", "clutch", "cl_61", "cl_51",
             "cl_65", "cl_100", "bevel", "idler_a", "idler_b",
             "pinion_L", "sunfd_L", "sprocket_L", "pinion_R", "sunfd_R", "sprocket_R"]
    ix = {n: k for k, n in enumerate(names)}
    rows, rhs, clutch = [], [], []

    def eq(terms, value=0.0, closed=False):
        r = np.zeros(len(names))
        for n, c in terms:
            r[ix[n]] += c
        rows.append(r)
        rhs.append(value)
        clutch.append(closed)

    def mesh(a, za, b, zb):                  # external gears on parallel shafts
        eq([(a, float(za)), (b, float(zb))])

    def lock(a, b):
        eq([(a, 1.0), (b, -1.0)], closed=True)

    z = {i: ol.W[i].z for i in ol.W}
    eq([("IN", 1.0)], engine)
    for a, i, b, j in (("L1", 1, "U2", 2), ("L3", 3, "U4", 4), ("L5", 5, "U6", 6), ("L7", 7, "U8", 8),
                       ("L5", 5, "R9", 9), ("R10", 10, "U8", 8)):
        mesh(a, z[i], b, z[j])
    mesh("IN", ol.BR_IN.z, "IDL", ol.BR_IDLER.z)
    mesh("IDL", ol.BR_IDLER.z, "BRK", ol.BR_BELL.z)
    mesh("IN", ol.TO_IN.z, "TUR", ol.TO_OUT.z)
    mesh("ACC", ol.AC_BELL.z, "U2", ol.AC_GEAR.z)
    if gear is None:
        eq([("OUT", 1.0)], closed=True)
    else:
        lock("IN", "L1")                     # main clutch
        for a, b in ol.joined(gear, reverse):
            lock(a, b)
    # bevel sets: wheel 17 on the left, wheel 49 on the right of the pinion
    eq([("OUT", st.MB.pinion_teeth), ("main", -st.MB.gear_teeth)])
    eq([("IN", st.DB.pinion_teeth), ("bevel", st.DB.gear_teeth)])
    for s in ("L", "R"):
        eq([(f"sun_{s}", st.PL.sun), ("main", st.PL.ring), (f"out_{s}", -(st.PL.sun + st.PL.ring))])
    mesh("sun_L", st.G116.z, "support", st.G30.z)
    mesh("support", st.G26.z, "idler_a", st.IDLER_A.z)
    mesh("idler_a", st.IDLER_A.z, "sun_R", st.G101.z)
    mesh("support", st.G67.z, "cl_61", st.G61.z)
    mesh("support", st.G56.z, "idler_b", st.IDLER_B.z)
    mesh("idler_b", st.IDLER_B.z, "cl_51", st.G51.z)
    mesh("bevel", st.G53.z, "counter", st.G71.z)
    mesh("counter", st.G71.z, "cl_65", st.G65.z)
    mesh("counter", st.G36.z, "cl_100", st.G100.z)
    for c in STEER[steer]:
        if c == "hold":
            eq([("support", 1.0)], closed=True)
            eq([("clutch", 1.0)], closed=True)
        else:
            lock("clutch", c)
    for s in ("L", "R"):
        eq([(f"pinion_{s}", 1.0), (f"out_{s}", -1.0)])
        mesh(f"pinion_{s}", fd.T.pinion, f"sunfd_{s}", fd.T.gear)
        eq([(f"sunfd_{s}", fd.T.sun), (f"sprocket_{s}", -(fd.T.sun + fd.T.ring))])
    return names, np.array(rows), np.array(rhs), np.array(clutch)


def speeds(gear: int | None, steer: str = "straight", reverse: bool = False,
           engine: float = 1.0, idle_nan: bool = True) -> dict[str, float]:
    """Solve the linear system of meshes, planetary sets and closed clutches.
    gear None = neutral, output shaft held (pivot turn). Bodies that idle behind an
    open clutch have no fixed speed: nan, or with idle_nan False the smallest speeds
    that still keep every mesh."""
    names, rows, rhs, _ = equations(gear, steer, reverse, engine)
    x, *_ = np.linalg.lstsq(rows, rhs, rcond=None)
    err = np.abs(rows @ x - rhs).max()
    if err > 1e-9:
        raise ValueError(f"locked gear train: {gear} {steer} reverse={reverse} ({err:.2e})")
    free = null_bodies(rows, names) if idle_nan else ()
    return {n: (float("nan") if n in free else float(x[names.index(n)])) for n in names}


def null_bodies(a: np.ndarray, names: list[str]) -> set[str]:
    """Bodies whose speed is not fixed by the closed clutches (they idle)."""
    _, sv, vt = np.linalg.svd(a)
    rank = int((sv > 1e-9).sum())
    return {n for k, n in enumerate(names) if np.abs(vt[rank:, k]).max(initial=0.0) > 1e-9}


def gearbox_ratio(gear: int, reverse: bool = False) -> float:
    return 1.0 / speeds(gear, reverse=reverse)["OUT"]


def turning_radius(gear: int, steer: str, track_gauge: float, reverse: bool = False) -> float:
    """Radius of the vehicle centre without track slip, in the unit of the gauge."""
    v = speeds(gear, steer, reverse)
    l, r = v["sprocket_L"], v["sprocket_R"]
    return abs(track_gauge / 2 * (l + r) / (l - r))


# the double ring 6/8 rests in the middle of its travel
RING_PART = {"ol_dog_68": 0.5, **{f"ol_dog_{n}": 1.0 for n in ("46", "24", "35", "13", "V", "R")}}


def ring_shift(gear: int | None, reverse: bool = False) -> dict[str, float]:
    """Travel along X (mm) of each sliding claw ring from the drawn, disengaged
    position to the position in this gear."""
    closed = {frozenset(p) for p in ol.joined(gear, reverse)} if gear else set()
    out = {}
    for name, (_, own, partner, _, side) in ol.RINGS.items():
        item = "ol_dog_68" if name.startswith("68") else f"ol_dog_{name}"
        on = frozenset((own, partner)) in closed
        out[item] = out.get(item, 0.0) - (side * ol.S.shift_travel * RING_PART[item] if on else 0.0)
    return out


def body_speeds(gear: int | None, steer: str = "straight", reverse: bool = False,
                idle_nan: bool = True) -> dict[str, float]:
    """speeds() for the body names of assembly(). Planets: absolute speed about
    their own axis; they also travel round with their carrier."""
    return _bodies(speeds(gear, steer, reverse, idle_nan=idle_nan))


def motion(gear: int | None, steer: str = "straight", reverse: bool = False) -> dict[str, np.ndarray]:
    """Speed of every body per unit speed of the engine shaft, the left and the right
    sprocket (+ = forward), with the rings of this gear in and the main clutch and the
    steering clutches free to slip. Keeps every mesh, also while a clutch slips."""
    names, rows, _, clutch = equations(gear, steer, reverse, 1.0)
    unit = np.eye(len(names))
    at = names.index
    a = list(rows[~clutch][1:])                        # the first row is IN = engine
    a += [unit[at(x)] - unit[at(y)] for x, y in (ol.joined(gear, reverse) if gear else [])]
    # the drum of the steering clutches goes with the support shaft
    a += [unit[at("clutch")] - (unit[at(STEER[steer][1])] if len(STEER[steer]) > 1 else 0)]
    a = np.vstack([a, unit[at("IN")], unit[at("sprocket_L")], unit[at("sprocket_R")]])
    rhs = np.zeros((len(a), 3))
    rhs[-3:] = np.eye(3)
    x, *_ = np.linalg.lstsq(a, rhs, rcond=None)
    if np.abs(a @ x - rhs).max() > 1e-9:
        raise ValueError(f"no motion for {gear} {steer} reverse={reverse}")
    cols = [_bodies(dict(zip(names, x[:, k].tolist()))) for k in range(3)]
    return {n: np.array([c[n] for c in cols]) for n in cols[0]}


def claw_corrections(gear: int, reverse: bool = False) -> list[tuple[str, str, dict[str, float]]]:
    """For every pair of bodies that the claw rings join in this gear: small turns
    of all bodies that turn the first by 1 against the second, leave the other
    pairs, the engine shaft and the vehicle where they are and keep every mesh.
    The friction clutches slip. The synchronisers do this before a ring goes in."""
    names, rows, _, clutch = equations(gear, "straight", reverse, 1.0)
    pairs = ol.joined(gear, reverse)
    unit = np.eye(len(names))
    turn = [unit[names.index(a)] - unit[names.index(b)] for a, b in pairs]
    hold = [unit[names.index(n)] for n in ("out_L", "out_R")]
    a = np.vstack([rows[~clutch], turn, hold])        # the row IN = engine is among the first
    out = []
    for k, (one, other) in enumerate(pairs):
        rhs = np.zeros(len(a))
        rhs[(~clutch).sum() + k] = 1.0
        x, *_ = np.linalg.lstsq(a, rhs, rcond=None)
        if np.abs(a @ x - rhs).max() > 1e-9:
            raise ValueError(f"claws of {one} and {other} cannot be lined up in gear {gear}")
        out.append((f"ol_{one}", f"ol_{other}", _bodies(dict(zip(names, x.tolist())))))
    return out


def _bodies(v: dict[str, float]) -> dict[str, float]:
    out = {f"ol_{n}": v[n] for n in ("IN", "L1", "L3", "L5", "L7", "U2", "U4", "U6", "U8", "OUT", "R9", "R10",
                                     "ACC", "BRK", "IDL", "TUR")}
    out |= {f"st_{n}": v[n] for n in ("main", "out_L", "out_R", "sun_L", "sun_R", "support", "counter", "clutch",
                                      "cl_61", "cl_51", "cl_65", "cl_100", "bevel", "idler_a", "idler_b")}
    out["st_steer_in"] = v["IN"]
    for s, sg in (("L", 1.0), ("R", -1.0)):           # final drive axes point outwards
        c = v[f"out_{s}"]
        for k in (1, 2, 3):
            out[f"st_planet_{s}{k}"] = c - (v[f"sun_{s}"] - c) * st.PL.sun / st.PL.planet
        c = v[f"sprocket_{s}"]
        for n, w in (("pinion", v[f"pinion_{s}"]), ("sun", v[f"sunfd_{s}"]), ("carrier", c)):
            out[f"fd_{s}_{n}"] = sg * w
        for k in (1, 2, 3, 4):
            out[f"fd_{s}_planet_{k}"] = sg * (c - (v[f"sunfd_{s}"] - c) * fd.T.sun / fd.T.planet)
    return out


def mesh_orders(gear: int | None, steer: str = "straight", reverse: bool = False) -> dict[str, float]:
    """Tooth meshes per engine revolution (meshing frequency / engine rev/s),
    nan where the gears idle. In a planetary set it is counted against the carrier."""
    v = speeds(gear, steer, reverse)
    z = {i: ol.W[i].z for i in ol.W}
    out = {f"gearbox_{i}-{j}": z[i] * abs(v[b]) for i, j, b in
           ((1, 2, "L1"), (3, 4, "L3"), (5, 6, "L5"), (7, 8, "L7"), (5, 9, "L5"), (10, 8, "R10"))}
    out["brake1_drive"] = ol.BR_IN.z * abs(v["IN"])
    out["accelerator"] = ol.AC_BELL.z * abs(v["ACC"])
    out["main_bevel"] = st.MB.pinion_teeth * abs(v["OUT"])
    out["steering_bevel"] = st.DB.pinion_teeth * abs(v["IN"])
    out["steering_53-71-65"] = st.G53.z * abs(v["bevel"])
    out["steering_36-100"] = st.G36.z * abs(v["counter"])
    out["steering_67-61"] = st.G67.z * abs(v["support"])
    out["steering_56-idler-51"] = st.G56.z * abs(v["support"])
    out["steering_30-116"] = st.G30.z * abs(v["support"])
    out["steering_26-idler-101"] = st.G26.z * abs(v["support"])
    for s in ("L", "R"):
        out[f"steering_planetary_{s}"] = st.PL.ring * abs(v["main"] - v[f"out_{s}"])
        out[f"final_drive_spur_{s}"] = fd.T.pinion * abs(v[f"pinion_{s}"])
        out[f"final_drive_planetary_{s}"] = fd.T.ring * abs(v[f"sprocket_{s}"])
    return out
