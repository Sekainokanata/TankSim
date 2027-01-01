"""Motion of the whole Tiger 131 from the tooth counts and linkages of the CAD, for Unreal.

usage: python build_rig.py [output_dir]

Run build_vehicle.py into the same output_dir first. Needs numpy only (and the
parameters; no part is built).

Writes output_dir/vehicle/rig.json (read by TigerMechanism.cpp in Unreal):
  channels  the numbers that say where every mechanism stands: crank angle, angle of
            every body of the drivetrain, turret, gun, recoil, claw rings (deg or mm)
  cases     for every gear and steering position the speed of each channel per unit speed of
            the crank, the left and the right sprocket (three numbers), the speed of the
            sprockets over the crank with all clutches closed, and the claw rings (mm)
  claws     for every gear the pairs of bodies that rings join, and the small turns that line
            up one pair before its ring goes in without disturbing any mesh
  tables    periodic or limited functions of an angle: pistons, rods, valves, rockers ...
  movers    every node or part instance that moves by itself: a chain of joints
  tracks    the links of each side; their places follow from the wheels (TigerDrive.cpp)
  drive     the numbers of TigerDrive.h: masses, springs, engine, clutches, ratios (SI units)
  covers    instances to hide: the shell of the vehicle, and everything that stands still
and output_dir/vehicle/rig_samples.json: a few states with the matrix of every
instance, to test the player in Unreal.

A mover's matrix is  D(parent) * J1 * J2 ... * M(rest),  D(parent) being the motion
of the nearest moving node above it. A joint turns about or slides along a fixed
line of the vehicle frame at rest (right-hand rule, mm, deg) by
    q = sum(coefficient * channel),  or  q = table(sum) - table(0).
Joint "scale" stretches the part along its own Z by table(sum) / table(0) (springs).
In the file joints and rest matrices are given in the frame of the node the
part hangs on, so that  J1 * J2 ... * rest  is its place under that node.

Every joint is found from the assembly functions of the CAD (how far a part moves
for a small turn) and the whole rig is then compared with them at random states.
"""
from __future__ import annotations

import json
import sys
from math import asin, degrees
from pathlib import Path

import numpy as np
import yaml
from build123d import import_step

from tiger_cad import bilge as bi
from tiger_cad import controls as ct
from tiger_cad import drivetrain as dt
from tiger_cad import engine as en
from tiger_cad import engine_aux as ea
from tiger_cad import engine_bay as bay
from tiger_cad import engine_body as eb
from tiger_cad import engine_heat
from tiger_cad import hull_contact
from tiger_cad import fittings as fi
from tiger_cad import interior as it
from tiger_cad import layout as lo
from tiger_cad import olvar as ol
from tiger_cad import propshaft as ps
from tiger_cad import running_gear as rg
from tiger_cad import turret as tu
from tiger_cad.params import load

FAN_OVER_SHAFT = 124 / 110 * 70 / 66   # joint shaft > fan main shaft > fan, D 656/21 PDF p.82
FAN_STAGES = (1.0, 1.5)           # engine > joint shaft, same place
CLAW_PITCH = 360 / ol.D.claws
SOUND = Path(__file__).resolve().parents[1] / "tools" / "tank_drivetrain_sound" / "params" / "drivetrain.yaml"
AUX = Path(__file__).resolve().parents[1] / "tools" / "tank_aux_sound" / "params" / "auxiliary.yaml"
STEERS = ["straight", "left_large", "left_small", "right_large", "right_small"]
GEARS = [-4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 6, 7, 8]
TURRET = ("oil", "hand", "elevation", "recoil")
EPS = 1e-6


# ------------------------------------------------------------- small maths --

def rot(axis, deg) -> np.ndarray:
    a, (x, y, z) = np.radians(deg), axis
    c, s, v = np.cos(a), np.sin(a), 1 - np.cos(a)
    return np.array([[c + x * x * v, x * y * v - z * s, x * z * v + y * s],
                     [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
                     [z * x * v - y * s, z * y * v + x * s, c + z * z * v]])


def turn(origin, axis, deg) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = rot(axis, deg)
    o = np.asarray(origin, float)
    m[:3, 3] = o - m[:3, :3] @ o
    return m


def slide(axis, d) -> np.ndarray:
    m = np.eye(4)
    m[:3, 3] = np.asarray(axis, float) * d
    return m


def inv(m: np.ndarray) -> np.ndarray:
    return np.linalg.inv(m)


def axis_angle(r: np.ndarray) -> tuple[np.ndarray, float]:
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / 2
    s = np.linalg.norm(v)
    return (v / s if s > 0 else np.array([0, 0, 1.0])), degrees(np.arctan2(s, (np.trace(r[:3, :3]) - 1) / 2))


def centre(d: np.ndarray, axis) -> np.ndarray:
    """Point of the axis of a pure rotation nearest to the origin."""
    a = np.eye(3) - d[:3, :3]
    p = np.linalg.lstsq(np.vstack([a, np.asarray(axis)[None]]), np.append(d[:3, 3], 0.0), rcond=None)[0]
    return p


# -------------------------------------------------------------------- rig --

class Rig:
    def __init__(self, vehicle: dict):
        self.nodes, self.inst = vehicle["nodes"], {i["name"]: i for i in vehicle["instances"]}
        self.channels: list[str] = []
        self.tables: dict[str, dict] = {}
        self.movers: dict[str, list[dict]] = {}
        self.tracks: dict[str, dict] = {}

    def channel(self, name: str) -> str:
        if name not in self.channels:
            self.channels.append(name)
        return name

    def table(self, name: str, start: float, step: float, values, period: float = 0.0) -> str:
        """period 0: held at both ends. Equal tables are kept once."""
        v = np.round(np.asarray(values, float), 6)
        for k, t in self.tables.items():
            if (t["start"], t["step"], t["period"]) == (start, step, period) and np.array_equal(t["values"], v):
                return k
        self.tables[name] = {"start": start, "step": step, "period": period, "values": v}
        return name

    def joint(self, kind: str, terms: dict, origin=(0, 0, 0), axis=(0, 0, 1), table: str | None = None) -> dict:
        assert all(c in self.channels for c in terms), terms
        return {"kind": kind, "origin": [float(v) for v in origin], "axis": [float(v) for v in axis],
                "terms": {k: float(v) for k, v in terms.items()}, "table": table}

    def move(self, name: str, *joints: dict) -> None:
        assert name in self.nodes or name in self.inst, name
        assert name not in self.movers, name
        self.movers[name] = list(joints)

    # ---- evaluation, the same rules as TigerMechanism.cpp
    def read(self, name: str, x: float) -> float:
        t = self.tables[name]
        v, u = t["values"], x - t["start"]
        if t["period"]:
            u = (u % t["period"]) / t["step"]
            i = int(u)
            return v[i % len(v)] + (v[(i + 1) % len(v)] - v[i % len(v)]) * (u - i)
        u = min(max(u / t["step"], 0.0), len(v) - 1.0)
        i = min(int(u), len(v) - 2)
        return v[i] + (v[i + 1] - v[i]) * (u - i)

    def matrix(self, joints: list[dict], q: dict) -> tuple[np.ndarray, float]:
        d, scale = np.eye(4), 1.0
        for j in joints:
            x = sum(c * q.get(k, 0.0) for k, c in j["terms"].items())
            if j["kind"] == "scale":
                scale = self.read(j["table"], x) / self.read(j["table"], 0.0)
                continue
            if j["table"]:
                x = self.read(j["table"], x) - self.read(j["table"], 0.0)
            d = d @ (turn(j["origin"], j["axis"], x) if j["kind"] == "rotate" else slide(j["axis"], x))
        return d, scale

    def pose(self, q: dict) -> dict[str, np.ndarray]:
        """Matrix of every instance."""
        motion = {}
        for n, node in self.nodes.items():             # parents come first
            up = motion[node["parent"]] if node["parent"] else np.eye(4)
            motion[n] = up @ self.matrix(self.movers[n], q)[0] if n in self.movers else up
        out = {}
        for name, t in self.tracks.items():
            travel = sum(c * q.get(k, 0) for k, c in t["terms"].items())
            if all(q.get(f"arm_{name[-1]}{i + 1}", 0.0) == 0 for i in range(8)):    # else TigerDrive.cpp only
                out |= track_links(t["links"], name[-1], travel)
        for n, i in self.inst.items():
            if n.startswith("gear_link_"):
                continue
            m = np.array(i["matrix"])
            if n in self.movers:
                d, s = self.matrix(self.movers[n], q)
                m = d @ m @ np.diag([1, 1, s, 1])
            out[n] = motion[i["node"]] @ m
        return out


def track_links(names: list[str], side: str, travel: float) -> dict[str, np.ndarray]:
    """Links of one track after this travel (pitches) with the wheels in the CAD position."""
    whole = int(np.floor(travel))
    pins = lo.track_phase(travel - whole)
    n = len(pins)
    shift = np.eye(4)
    shift[1, 3] = -lo.vehicle_centre_y()
    out = {}
    for k, name in enumerate(names):
        m = lo.link_matrix(pins[(k + whole) % n], pins[(k + whole + 1) % n])
        if side == "R":
            m = lo.world_mirror() @ m @ lo.local_mirror("track_link")
        out[name] = shift @ m
    return out


# ---------------------------------------------------------------- drivetrain --

def drivetrain(rig: Rig, vehicle: dict) -> list[dict]:
    bodies = list(dt.body_speeds(1))
    for b in bodies:
        node = vehicle["nodes"][f"body_{b}"]
        m = np.array(node["matrix"])
        rig.channel(b)
        terms = {b: 1.0}
        if node["parent"].startswith("body_"):         # planets: speed against their carrier
            terms[rig.channel(node["parent"][5:])] = -1.0
        rig.move(f"body_{b}", rig.joint("rotate", terms, m[:3, 3], m[:3, 2]))
    rings = list(dt.ring_shift(None))
    for r in rings:
        rig.channel(r)
        rig.move(f"drive_{r}", rig.joint("slide", {r: 1.0}, axis=(1, 0, 0)))
    cases = []
    for g in GEARS:
        for s in STEERS:
            back = g < 0
            m, v = dt.motion(abs(g) or None, s, back), dt.speeds(abs(g) or None, s, back)
            if g == 0:                                 # neutral: the gearbox output is free, taken as standing
                assert abs(v["sprocket_L"] + v["sprocket_R"]) < 1e-2 * abs(v["sprocket_L"]) or s == "straight"
            sides = [v["sprocket_L"], v["sprocket_R"]]
            speeds, fixed = {b: float(m[b] @ [1.0, *sides]) for b in bodies}, dt.body_speeds(abs(g) or None, s, back)
            for b in bodies:
                assert np.isnan(fixed[b]) or abs(fixed[b] - speeds[b]) < 1e-9, (g, s, b)
            cases.append({"gear": g, "steer": s, "motion": m, "sides": sides, "speeds": speeds,
                          "rings": dt.ring_shift(abs(g) or None, back)})
    return cases


def running_gear(rig: Rig) -> None:
    tooth = 360 / rg.SP.teeth
    per_degree = rg.TR.pitch / tooth                    # track travel per degree of the sprocket, mm
    wheel = per_degree / np.radians(rg.RW.diameter / 2)
    pin_r = lo.idler_pin_radius()
    idler = 2 * degrees(asin(rg.TR.pitch / 2 / pin_r)) / tooth
    for side, sign in (("L", 1.0), ("R", -1.0)):       # the final drive axes point outwards
        body = f"fd_{side}_carrier"
        arms = {}
        for k in range(int(lo.ST.count)):              # each arm turns about its torsion bar, + about Y
            c = rig.channel(f"arm_{side}{k + 1}")
            x, z = lo.arm_pivot(k, side)
            arms[str(k + 1)] = (c, rig.joint("rotate", {c: 1.0}, (x, 0, z), (0, 1, 0)))
            rig.move(f"gear_arm_{side}{k + 1}", arms[str(k + 1)][1])
        for n, i in rig.inst.items():
            o = np.array(i["matrix"])[:3, 3]
            if i["node"] == f"Drive_{side}":
                rig.move(n, rig.joint("rotate", {body: sign * (idler if "idler" in n else 1.0)}, o, (0, 1, 0)))
            elif i["node"] == f"RoadWheels_{side}":    # gear_wheel_L3_outer: carried by the arm, turned by the track
                c, arm = arms[n.split("_")[2][1:]]
                rig.move(n, arm, rig.joint("rotate", {body: sign * wheel, c: -1.0}, o, (0, 1, 0)))
        links = [f"gear_link_{side}{k + 1:02d}" for k in range(int(rg.TR.links_per_side))]
        assert all(x in rig.inst for x in links)
        assert np.allclose(rig.nodes[f"Track_{side}"]["matrix"], np.eye(4))    # TigerMechanism.cpp moves them in this frame
        # driving forward the upper run goes forward, against the link numbers
        rig.tracks[f"track_{side}"] = {"links": links, "terms": {body: -sign / tooth}}


def gun_floor() -> list[float]:
    """Lowest elevation (rad) for every degree of traverse, as found by check_clearance.py."""
    v = json.loads((Path(__file__).resolve().parent / "params/gun_floor.json").read_text(encoding="utf-8"))["elevation_deg"]
    assert len(v) == 360 and min(v) >= tu.EL.min and max(v) < 0
    return np.radians(v).tolist()


def antenna(rig: Rig) -> None:
    """Post and rod bend over at the rubber foot (Antenna.cpp): first about Y, then about X."""
    c, foot = [rig.channel(n) for n in ("antenna_roll", "antenna_tilt")], fi.antenna_foot()
    for n in ("fit_antenna_post", "fit_antenna"):
        rig.move(n, rig.joint("rotate", {c[0]: 1.0}, foot, (1, 0, 0)), rig.joint("rotate", {c[1]: 1.0}, foot, (0, 1, 0)))


# what can push the antenna over, for Antenna.cpp: the barrel as a row of radii, the others as bodies between planes
BARREL = ("turret_sleeve_tube", "turret_gun_jacket", "turret_gun_tube", "turret_muzzle_brake")
BODIES = (("turret_mantlet",),
          ("turret_turret_wall", "turret_front_plate", "turret_cheek_left", "turret_cheek_right", "turret_roof", "turret_cupola"),
          ("fit_smoke_launcher_L", "fit_smoke_bracket_L"), ("fit_smoke_launcher_R", "fit_smoke_bracket_R"),
          ("fit_bin_body", "fit_bin_lid_L", "fit_bin_lid_R"))
FRONT_EDGE = 1915.0      # mm, lower edge of the front of the turret; the lower one behind it does not come over the antenna
BARREL_POINTS = 48


def antenna_values(vehicle: dict, out: Path) -> dict:
    inst, nodes = {i["name"]: i for i in vehicle["instances"]}, vehicle["nodes"]
    axis, trunnion = np.array(nodes["Turret"]["matrix"])[:3, 3], np.array(nodes["Gun_elevating"]["matrix"])[:3, 3]

    def mesh(name):
        step = out / vehicle["meshes"][inst[name]["mesh"]]["glb"].replace(".glb", ".step")
        v, t = import_step(str(step)).tessellate(1.0, 0.2)
        m = np.array(inst[name]["matrix"])
        return np.array([(p.X, p.Y, p.Z) for p in v]) @ m[:3, :3].T + m[:3, 3], np.array(t)

    parts = [(v - trunnion, t) for v, t in map(mesh, BARREL)]
    end = max(v[:, 0].max() for v, _ in parts)
    at = np.linspace(0, end - 0.5, BARREL_POINTS)
    fine = np.linspace(0, end - 0.5, 16 * (BARREL_POINTS - 1) + 1)
    radius = np.zeros(len(fine))
    for v, t in parts:
        a, b = np.vstack([v[t[:, [0, 1]]], v[t[:, [1, 2]]], v[t[:, [2, 0]]]]).transpose(1, 0, 2)
        for i, x in enumerate(fine):                    # where the edges of the mesh pass this place
            on = (a[:, 0] <= x) & (b[:, 0] > x)
            if on.any():
                k = ((x - a[on, 0]) / (b[on, 0] - a[on, 0]))[:, None]
                p = a[on] + (b[on] - a[on]) * k
                radius[i] = max(radius[i], np.hypot(p[:, 1], p[:, 2]).max())
    # straight from place to place, and nowhere thinner than the gun (its flanges are narrow)
    radius = [radius[max(0, 16 * i - 15):16 * i + 16].max() for i in range(BARREL_POINTS)]
    turns = np.arange(16) * np.pi / 8
    normals = [(np.cos(s) * np.cos(u), np.cos(s) * np.sin(u), np.sin(s)) for s in (0, np.pi / 4, -np.pi / 4) for u in turns]
    normals = np.array(normals + [(0, 0, 1), (0, 0, -1)])
    reach = []
    for k, names in enumerate(BODIES):
        v = np.vstack([mesh(n)[0] for n in names])
        if k == 0:
            v = v - trunnion
        else:
            v = np.column_stack([v[:, 0] - axis[0], v[:, 1], np.maximum(v[:, 2], FRONT_EDGE)])
        reach += (v @ normals.T).max(0).tolist()

    A, foot, R = load("drive")["antenna"], fi.antenna_foot(), fi.RO
    # solid steel: the post and the cone of the rod, by height over the foot
    base = R.antenna_base_height - R.antenna_foot_z
    s = np.linspace(0, base + R.antenna_length, 4000)
    area = np.where(s < base, 8.0 ** 2, (6 - 4.5 * np.clip((s - base) / R.antenna_length, 0, 1)) ** 2)
    return {"antenna_foot": (foot / 1000).tolist(), "antenna_length": s[-1] / 1000, "antenna_radius": 0.008,
            "antenna_rate": 2 * np.pi * A.frequency, "antenna_damping": A.damping,
            "antenna_arm": 1000 * (area * s).sum() / (area * s ** 2).sum(),
            "gun_trunnion": [(trunnion[0] - axis[0]) / 1000, trunnion[2] / 1000],
            "barrel_from": 0.0, "barrel_step": (at[1] - at[0]) / 1000, "barrel": (np.array(radius) / 1000).tolist(),
            "body_normals": normals.reshape(-1).tolist(), "body_reach": (np.array(reach) / 1000).tolist()}


def drive_values(cases: list[dict], more: dict) -> dict:
    """Numbers for TigerDrive.cpp (SI units, rad). Engine, clutches, brakes and inertias of the drive
    are the ones of the drivetrain sound."""
    P, N = load("drive"), yaml.safe_load(SOUND.read_text(encoding="utf-8"))
    n = {a: {b: e["value"] for b, e in v.items() if isinstance(e, dict) and "value" in e} for a, v in N.items()
         if isinstance(v, dict)}
    M, S, C, D, S0, SU, SP = P["mass"], P["suspension"], P["contact"], P["driver"], P["ground"], rg.SU, rg.SP
    ix, pins, _, sag = lo.solve_track()
    r = rg.sprocket_pitch_radius()
    centre = np.array([lo.SPL.x, SP.center_height])
    on = [k for k in range(len(pins)) if abs(np.linalg.norm(pins[k] - centre) - r) < 1e-3]
    k0 = on[len(on) // 2]
    count = int(lo.ST.count)

    def bar(i):
        d = SU.torsion_bar_diameter_end if i in (0, count - 1) else SU.torsion_bar_diameter
        return S.shear_modulus * 1e6 * np.pi * (d / 1000) ** 4 / 32 / ((SU.torsion_bar_length - 2 * SU.spline_length) / 1000)
    # clutch: friction x force x radius x faces; brakes the same on the steering output
    k, b, e = n["main_clutch"], n["brakes"], n["engine_standin"]
    neutral = dt.motion(1)
    ratio = [0.0 if g == 0 else dt.motion(abs(g), "straight", g < 0) for g in GEARS]
    fan = yaml.safe_load(AUX.read_text(encoding="utf-8"))["fan"]
    fan = {a: v["value"] for a, v in fan.items() if isinstance(v, dict)}
    # flow and pressure of the fans from the heat of the engine; the sound has the same values (ref_flow, ref_dp of AUX)
    flow, rise = engine_heat.fan_point()
    power = fan["count"] * flow * rise / fan["efficiency"] / fan["drive_efficiency"]
    print(f"  fans at 3000 rpm: {flow:.2f} m3/s and {rise:.0f} Pa each, {power / 1000:.1f} kW from the engine")
    out = {
        "mass": M.vehicle, "centre_x": M.centre_x / 1000, "centre_z": M.centre_z / 1000,
        "ixx": M.inertia_xx, "iyy": M.inertia_yy, "izz": M.inertia_zz, "unsprung": M.unsprung_wheel,
        "station_x": [lo.station_x(i) / 1000 for i in range(count)],
        "pivot_x_left": [lo.arm_pivot(i, "L")[0] / 1000 for i in range(count)],
        "pivot_x_right": [lo.arm_pivot(i, "R")[0] / 1000 for i in range(count)],
        "pivot_z": lo.arm_pivot(0)[1] / 1000, "arm_length": SU.arm_length / 1000,
        "arm_angle": np.radians(SU.arm_static_angle), "bar_rate": [bar(i) for i in range(count)],
        "track_y": dt.TRACK_GAUGE / 2000, "wheel_radius": rg.RW.diameter / 2000, "wheel_z": lo.wheel_centre_height() / 1000,
        "pin_offset": lo.pin_line_offset() / 1000, "pitch": rg.TR.pitch / 1000,
        "sprocket_x": lo.SPL.x / 1000, "sprocket_z": SP.center_height / 1000, "sprocket_radius": r / 1000,
        "sprocket_teeth": SP.teeth, "idler_x": ix / 1000, "idler_z": lo.IDL.z / 1000,
        "idler_radius": lo.idler_pin_radius() / 1000,
        "grouser": (rg.link_height() - lo.pin_line_offset()) / 1000,
        "rest_pin": (pins[k0] / 1000).tolist(), "rest_pin_index": k0, "rest_sag": sag * 1000,
        "bump_travel": S.bump_travel / 1000, "bump_stiffness": S.bump_stiffness, "max_travel": (np.array(S.max_travel) / 1000).tolist(), "max_stiffness": S.max_stiffness,
        "damper_rebound": S.damper_rebound, "arm_friction": S.arm_friction,
        **{a: getattr(C, a) for a in ("wheel_stiffness", "wheel_damping", "belt_stiffness", "belt_damping", "track_stiffness",
                                      "track_damping", "shear_damping")},
        **{a: getattr(S0, a) for a in ("friction_long", "friction_lat", "cohesion", "shear_length")},
        "soil_modulus": np.array(S0.kc, float) / (rg.TR.width / 1000) + np.array(S0.kphi, float), "soil_exponent": S0.exponent,
        "soil_weight": S0.weight, "track_width": rg.TR.width / 1000, "patch_length": S0.patch_length / 1000,
        "gear_loss": P["drive_loss"].gears,
        "rolling": n["running"]["rolling_coeff"],
        "curve_rpm": e["torque_curve_rpm"], "curve_nm": e["torque_curve_nm"],
        "engine_friction": e["friction_nm"], "engine_friction_per_rpm": e["friction_per_rpm"],
        "idle_rpm": e["idle_rpm"], "governor_rpm": e["governor_rpm"], "max_rpm": D.max_engine_rpm,
        # the reference is stage 1 at 3000 rpm; the power goes with the cube of the speed
        "fan_power": [power, power * FAN_STAGES[1] ** 3], "fan_ref_rpm": fan["ref_fan_rpm"] / FAN_OVER_SHAFT,
        "engine_inertia": e["inertia"] + k["drive_inertia"] + n["propshaft"]["inertia"],
        "input_inertia": k["driven_inertia"] + n["gearbox"]["shaft_inertia"],
        "side_inertia": n["running"]["sprocket_side_inertia"], "main_inertia": n["steering"]["main_inertia"],
        "delta_inertia": n["steering"]["delta_inertia"],
        "clutch_capacity": k["mu_kinetic"] * k["normal_force_max"] * k["mean_radius"] * k["faces"],
        "bite_rpm": D.clutch_bite_rpm, "full_rpm": D.clutch_full_rpm,
        "steer_capacity": n["steering"]["clutch_capacity"], "steer_time": n["steering"]["clutch_fill_time"],
        "brake_capacity": b["mu_kinetic"] * b["normal_force_max"] * b["mean_radius"] * b["faces"] *
        b["self_energizing"] * abs(neutral["st_out_L"][1]),
        "gun_impulse": P["gun"].impulse,
        **turret_values(P["turret"]), **more,
        "main_per_side": neutral["ol_OUT"][1:].tolist(), "out_per_sprocket": float(neutral["st_out_L"][1]),
        "support_per_side": neutral["st_support"][1:].tolist(),
        "gear_ratio": [0.0 if g == 0 else float(m["ol_L1"][1] / m["ol_OUT"][1]) for g, m in zip(GEARS, ratio)],
        "steer_ratio": [next(c for c in cases if c["gear"] == 1 and c["steer"] == s)["speeds"]["st_support"] for s in STEERS],
    }
    return {a: [float(x) for x in np.atleast_1d(v)] for a, v in out.items()} | hull_contact.values()       # where hull and turret touch the ground


def turret_values(T) -> dict:
    """The oil gear of the turret: the numbers of the traverse sound, tooth counts and sizes of the CAD."""
    A = {k: v["value"] for k, v in yaml.safe_load(AUX.read_text(encoding="utf-8"))["turret"].items() if isinstance(v, dict)}
    TV, HY = tu.TV, tu.HY
    axis = tu.PL.axis_x
    # both worms work on one differential, so each turns the pinion shaft half as fast as its wheel
    ratio = 2 * TV.wheel_teeth / TV.worm_starts * tu.RI.teeth / TV.pinion_teeth
    assert abs(ratio / (A["differential"] * A["wheel_teeth"] / A["worm_starts"] * A["ring_teeth"] / A["pinion_teeth"]) - 1) < 1e-9
    return {
        "turret_mass": T.mass, "turret_inertia": T.inertia, "turret_axis_x": axis / 1000,
        "turret_offset": [T.centre_u / 1000, T.centre_v / 1000],
        "turret_friction": A["bearing_mu"] * T.mass * 9.81 * A["race_radius"] + A["extra_friction"],
        "pump_ratio": ps.RATE["centre"] * HY.input_small_teeth / HY.input_large_teeth, "pump_volume": A["pump_vmax"], "motor_volume": A["motor_v"],
        "oil_leak": A["leak"], "relief_pressure": A["relief_pressure"], "relief_gain": A["relief_gain"],
        "oil_efficiency": A["motor_eff"], "pedal_time": A["pedal_tau"], "stroke_rate": A["stroke_rate"] / A["max_eccentricity"],
        "traverse_ratio": ratio, "worm_tan": A["worm_lead_tan"], "worm_mu": A["worm_mu"], "worm_radius": A["worm_radius"],
        "worm_inertia": A["worm_inertia"], "worm_friction": T.worm_friction, "worm_viscous": T.worm_viscous,
        "turret_clutch_time": T.clutch_time, "turret_run_down": T.run_down,
        "gun_floor": gun_floor(), "gun_stop": T.gun_stop,
    }


# -------------------------------------------------------------------- engine --

def engine_pose(where: np.ndarray, theta: float) -> dict[str, np.ndarray]:
    return {f"engine_{n}": where @ m for n, _, m in (*en.assembly(theta), *eb.assembly(theta), *ea.assembly(theta))}


def one_dof(d: np.ndarray) -> tuple[str, np.ndarray, np.ndarray, np.ndarray] | None:
    """A series of motions (n, 4, 4), the first one the identity, as one joint:
    (kind, origin, axis, q). None when it is more than that."""
    if np.abs(d[:, :3, :3] - np.eye(3)).max() < 1e-7:
        t = d[:, :3, 3]
        far = t[np.linalg.norm(t, axis=1).argmax()]
        axis = far / np.linalg.norm(far)
        q = t @ axis
        return ("slide", np.zeros(3), axis, q) if np.abs(t - q[:, None] * axis).max() < 1e-4 else None
    k = int(np.argmin(np.trace(d[:, :3, :3], axis1=1, axis2=2)))          # the largest angle
    axis, _ = axis_angle(d[k])
    o = centre(d[k], axis)
    if np.abs(d[:, :3, :3] @ axis - axis).max() > 1e-6 or \
            np.abs(d[:, :3, :3] @ o + d[:, :3, 3] - o).max() > 1e-3:
        return None
    x = np.cross(axis, [1.0, 0, 0] if abs(axis[0]) < 0.9 else [0, 1.0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(axis, x)
    v = d[:, :3, :3] @ x
    return "rotate", o, axis, np.degrees(np.unwrap(np.arctan2(v @ y, v @ x)))


def engine(rig: Rig, where: np.ndarray) -> None:
    rig.channel("crank")
    rig.channel("fan")
    th = np.arange(0.0, 720.0, 1.0)
    series = [engine_pose(where, t) for t in th]
    names = list(series[0])
    m = {n: np.array([s[n] for s in series]) for n in names}
    crank = None

    def fit(name, d, before=()):
        """Joint for the motions d of the part, after the joints in `before`."""
        for j in before:
            back = np.array([inv(rig.matrix([j], {"crank": t})[0]) for t in th])
            d = back @ d
        got = one_dof(d)
        if got is None:
            return None
        kind, o, axis, q = got
        ratio = q[1] - q[0]
        if kind == "rotate" and np.abs(q - q[0] - ratio * th).max() < 1e-5:
            return [*before, rig.joint(kind, {"crank": ratio}, o, axis)]
        turns = round((q[-1] - q[0]) / 360) / 2 if kind == "rotate" else 0      # whole turns per cycle of 720 deg
        q = q - turns * th
        assert abs(q[-1] - q[0]) < 0.2 + np.abs(np.diff(q)).max(), name
        if turns:                                        # rods: back by one turn against the crank, and the swing
            before = (*before, rig.joint(kind, {"crank": turns}, o, axis))
        return [*before, rig.joint(kind, {"crank": 1.0}, o, axis, rig.table(name, 0.0, 1.0, q, 720.0))]

    for n in names:
        scale = np.linalg.norm(m[n][:, :3, 2], axis=1)
        if np.ptp(scale) > 1e-9:                         # springs: fixed foot, scaled along the coil
            assert np.ptp(m[n][:, :3, 3], axis=0).max() < 1e-9, n
            rig.move(n, rig.joint("scale", {"crank": 1.0}, table=rig.table(n, 0.0, 1.0, scale, 720.0)))
            continue
        d = m[n] @ inv(m[n][0])
        if np.abs(d - np.eye(4)).max() < EPS:
            continue
        if n == "engine_crankshaft":
            crank = fit(n, d)
            rig.move(n, *crank)
        elif n.startswith("engine_rod_"):
            rig.move(n, *fit(n, d, crank))
        elif n.startswith("engine_rocker_roller_"):      # carried by the rocker, not turned with it
            arm = rig.movers[n.replace("rocker_roller", "rocker")]
            rig.move(n, *fit(n, d, arm))
        elif n.startswith("engine_fuel_tappet_"):        # its cam turns with the oil pump shaft
            turn_ = rig.movers["engine_oil_pump_shaft"][0]
            a0, k = ea.shaft_angles(0.0)["oil_pump"], int(n[-1]) - 1
            a = np.arange(0.0, 360.0)
            # +1 deg of the joint is +1 deg about the axis found for the shaft
            sg = np.sign((where[:3, :3] @ [1, 0, 0]) @ turn_["axis"])
            lifts = [ea._fuel_lifts(a0 + sg * np.radians(v))[k] for v in a]
            rig.move(n, rig.joint("slide", turn_["terms"], axis=where[:3, :3] @ [0, -1, 0],
                                  table=rig.table(n, 0.0, 1.0, lifts, 360.0)))
        else:
            rig.move(n, *fit(n, d))
        assert all(j is not None for j in rig.movers[n]), n
    for n in ("engine_side_bevel_R", "engine_side_bevel_L"):       # behind the two-speed clutch
        j = rig.movers[n][0]
        j["terms"] = {"fan": j["terms"]["crank"]}
    for n, i in rig.inst.items():
        if i["mesh"] == "hull_fan":
            f = np.array(i["matrix"])                     # Z = air flow; the blades push it when turning about -Z
            rig.move(n, rig.joint("rotate", {"fan": -FAN_OVER_SHAFT}, f[:3, 3], f[:3, 2]))


# --------------------------------------------------------------- fan drives --

def flange_turn() -> float:
    """Turn of the engine flanges about their outward axes per degree of the fan channel."""
    return float(np.degrees(ea.shaft_angles(1.0)["side"] - ea.shaft_angles(0.0)["side"]))


def bay_pose(fan: float) -> dict[str, np.ndarray]:
    return {f"bay_{n}": m for n, _, m, _ in bay.drive_assembly(fan * flange_turn())}


def fan_drives(rig: Rig) -> None:
    """Gearboxes on the walls, cardan shafts and the shafts in the ducts."""
    s = flange_turn()
    assert abs(s * bay.FAN_RATIO + FAN_OVER_SHAFT) < 1e-9
    ratio = {"cardan": 1.0, "cardan_box": -1.0, "main": bay.MAIN_RATIO, "wall_shaft": bay.SHAFT_RATIO, "fan": bay.FAN_RATIO}
    series = [bay_pose(t) for t in range(361)]
    rest = series[0]

    def even(m, k):
        return rig.joint("rotate", {"fan": s * k}, m[:3, 3], m[:3, 2])

    for n, _, m, body in bay.drive_assembly(0.0):
        if body is None:
            continue
        name = f"bay_{n}"
        if body in ratio:
            rig.move(name, even(m, ratio[body]))
            continue
        # joint crosses rock in the yoke that carries them; the tube runs a little unevenly
        side = n[-1]
        carrier = {"cross_1": ("cardan_flange_engine_", 1.0), "cross_2": ("cardan_flange_box_", -1.0)}.get(body)
        first = even(rest[f"bay_{carrier[0]}{side}"], carrier[1]) if carrier else even(m, 1.0)
        d = np.array([inv(rig.matrix([first], {"fan": t})[0]) @ series[t][name] @ inv(rest[name]) for t in range(361)])
        kind, o, axis, q = one_dof(d)
        assert kind == "rotate" and abs(q[-1]) < 1e-6, name
        rig.move(name, first, rig.joint("rotate", {"fan": 1.0}, o, axis, rig.table(name, 0.0, 1.0, q[:-1], 360.0)))


# ---------------------------------------------------------- propeller shafts --

def prop_pose(crank: float, selector: float = 0.0) -> dict[str, np.ndarray]:
    return {f"prop_{n}": m for n, _, m, _ in ps.assembly(crank, selector)}


def turret_lever(rig: Rig, rest: dict, cone: dict) -> None:
    """Lever between turret and bilge pump, the parts it moves, and the pump.
    Channels: selector (0 turret, 1 off, 2 pump); shaft and bilge, the angles behind the cone
    clutch and behind the claws, as degrees of the crank with the clutches in."""
    step = 0.01
    s = np.arange(0, 2 + step / 2, step)
    angles = np.array([bi.lever_angles(v) for v in s])
    curves = {"cone": [bi.cone_open(v) * bi.DR.cone_travel for v in s], "claws": [bi.claws_in(v) * bi.DR.claw_travel for v in s],
              "clutch_lever": angles[:, 0], "pump_lever": angles[:, 1]}

    def by_lever(kind, m, name, sign=1.0, axis=2):
        return rig.joint(kind, {"selector": 1.0}, m[:3, 3], sign * m[:3, axis], rig.table(f"selector_{name}", 0.0, step, curves[name]))

    rate = ps.RATE["aux"]
    gear, down = rest["pump_bevel_gear"], rest["pump_shaft"]
    rig.move("prop_clutch_cone", by_lever("slide", rest["clutch_cone"], "cone"), cone)
    rig.move("prop_cone_fork", by_lever("slide", rest["cone_fork"], "cone"))
    rig.move("prop_shift_rail", by_lever("slide", rest["shift_rail"], "claws"))
    rig.move("prop_claw_sleeve", by_lever("slide", rest["shift_rail"], "claws"), rig.joint("rotate", {"shaft": -rate}, gear[:3, 3], gear[:3, 2]))
    rig.move("prop_pump_bevel_gear", rig.joint("rotate", {"bilge": -rate}, gear[:3, 3], gear[:3, 2]))
    for n in ("pump_shaft", "bilge_pump_rotor"):
        rig.move(f"prop_{n}", rig.joint("rotate", {"bilge": rate}, down[:3, 3], down[:3, 2]))
    for k in ("clutch", "pump"):
        lever = by_lever("rotate", rest[f"{k}_lever"], f"{k}_lever")
        rig.move(f"prop_{k}_lever", lever)
        rig.move(f"prop_{k}_column_shaft", by_lever("rotate", rest[f"{k}_column_shaft"], f"{k}_lever"))
        # arms and levers are equal: the rod stays parallel
        rig.move(f"prop_{k}_rod", lever, by_lever("rotate", rest[f"{k}_rod"], f"{k}_lever", -1.0))
    m = rest["turret_drive_lever"]
    rig.move("prop_turret_drive_lever", rig.joint("rotate", {"selector": bi.SE.lever_angle}, m[:3, 3], m[:3, 2]))


def propeller_shafts(rig: Rig) -> None:
    """Both propeller shafts, the gearbox below the turret and the coupling up to the turret floor."""
    rest = prop_pose(0.0)

    def even(m, rate):
        return rig.joint("rotate", {"crank": rate}, m[:3, 3], m[:3, 2])

    for c in ("shaft", "bilge", "selector"):
        rig.channel(c)
    first = {}
    for n, _, m, body in ps.assembly(0.0):
        if body and body.lstrip("-") in ps.RATE:
            sign, key = (-1, body[1:]) if body[0] == "-" else (1, body)
            first[n] = rig.joint("rotate", {"crank" if key in ("main", "aux") else "shaft": sign * ps.RATE[key]}, m[:3, 3], m[:3, 2])
            if n != "clutch_cone":
                rig.move(f"prop_{n}", first[n])
    turret_lever(rig, {n: m for n, _, m, _ in ps.assembly(0.0)}, first["clutch_cone"])
    for c in (ps.REAR, ps.FRONT, ps.AUX):
        # one table over a turn of the flanges; they turn with c.rate per crank
        t = np.arange(361.0)
        series = [c.pose(v / c.rate) for v in t]
        for k in ("cross_1", "cross_2", "tube", "slider"):
            name = f"prop_{c.name}_{k}"
            # joint crosses rock in the yoke that carries them; the tube runs a little unevenly
            j = first[f"{c.name}_yoke_{k[-1]}"] if k.startswith("cross") else even(rest[name], c.rate)
            d = np.array([inv(rig.matrix([j], {"crank": v / c.rate})[0]) @ s[k] @ inv(rest[name]) for v, s in zip(t, series)])
            kind, o, axis, q = one_dof(d)
            assert kind == "rotate" and abs(q[-1]) < 1e-6, name
            rig.move(name, j, rig.joint("rotate", {"crank": c.rate}, o, axis, rig.table(name, 0.0, 1.0, q[:-1], 360.0)))


# -------------------------------------------------------------------- turret --

def turret_pose(q: dict) -> dict[str, np.ndarray]:
    oil, hand = q.get("oil", 0.0), q.get("hand", 0.0)
    if abs(oil + hand) < 1e-9 and abs(hand) > 0:
        raise ValueError("State has no pose for hand = -oil")
    st = tu.State(oil + hand, q.get("elevation", 0.0), q.get("recoil", 0.0), hand)
    return {f"turret_{n}": m for n, _, m, _ in tu.assembly(st)}


def turret(rig: Rig, vehicle: dict) -> None:
    for c in TURRET:
        rig.channel(c)
    node = {n: np.array(vehicle["nodes"][n]["matrix"]) for n in ("Turret", "Gun_elevating", "Gun_recoiling")}
    jt = rig.joint("rotate", {"oil": 1.0, "hand": 1.0}, node["Turret"][:3, 3], node["Turret"][:3, 2])
    je = rig.joint("rotate", {"elevation": 1.0}, node["Gun_elevating"][:3, 3], node["Gun_elevating"][:3, 2])
    rig.move("Turret", jt)
    rig.move("Gun_elevating", je)
    rig.move("Gun_recoiling", rig.joint("slide", {"recoil": 1.0}, axis=node["Gun_recoiling"][:3, 2]))
    rest = turret_pose({})
    small = {"oil": 0.002, "hand": 0.002, "elevation": 0.01}
    moved = {c: turret_pose({c: d}) for c, d in small.items()}
    inside = [n for n in rest if rig.inst[n]["node"] == "Turret"]

    def terms(n, before=()):
        """Turn of the part against the turret for each channel, after the joints in `before`."""
        out, line = {}, None
        for c, d in small.items():
            up = rig.matrix([jt, *before], {c: d})[0]
            m = inv(up) @ moved[c][n] @ inv(rest[n])
            if np.abs(m - np.eye(4)).max() < 1e-7:
                continue
            axis, deg = axis_angle(m)
            o = centre(m, axis)
            if line is None:
                line = (o, axis)
            sg = 1.0 if axis @ line[1] > 0 else -1.0
            assert np.abs(axis * sg - line[1]).max() < 1e-4 and \
                np.linalg.norm(np.cross(o - line[0], line[1])) < 2e-2, (n, c, o, axis, line)
            out[c] = sg * deg / d
        return out, line

    special = ("turret_planet", "turret_balance", "turret_motor_vane", "turret_pump")
    for n in inside:
        if n.startswith(special):
            continue
        k, line = terms(n)
        if k:
            rig.move(n, rig.joint("rotate", k, *line))
    pinion = rig.movers["turret_pinion_shaft"][0]
    for n in ("turret_planet_1", "turret_planet_2"):     # carried by the cross of the pinion shaft
        k, line = terms(n, [pinion])
        rig.move(n, pinion, rig.joint("rotate", k, *line))

    # balance linkage: driven by the arm on the gun
    e = np.arange(tu.EL.min, tu.EL.max + 0.5, 0.5)
    series = [turret_pose({"elevation": v}) for v in e]
    for n, before in (("turret_balance_roof_arm", []), ("turret_balance_link", [je])):
        d = np.array([inv(rig.matrix(before, {"elevation": v})[0]) @ s[n] @ inv(rest[n]) for v, s in zip(e, series)])
        kind, o, axis, q = one_dof(d)
        rig.move(n, *before, rig.joint(kind, {"elevation": 1.0}, o, axis, rig.table(n, float(e[0]), 0.5, q)))

    sight_and_balancer(rig, je)

    # the hatch of the commander, by hand
    rig.channel("commander_hatch")
    m = np.array(rig.inst["turret_cupola_hatch"]["matrix"])
    at, axis = tu.hatch_hinge()
    rig.move("turret_cupola_hatch", rig.joint("rotate", {"commander_hatch": 1.0}, (m @ [*at, 1])[:3], m[:3, :3] @ axis))

    # oil pump and motor: rotors, and vanes that follow the eccentric casing ring
    motor = rig.movers["turret_motor_rotor"][0]
    ax = np.array(rig.inst["turret_pump_rotor"]["matrix"])
    HY = tu.HY
    # the upright shaft hangs on the coupling in the middle of the floor: against the turret it turns
    # by the coupling less the traverse
    down, back = (np.array(rig.inst[f"turret_bevel_1{k}"]["matrix"])[:3, 2] for k in "ba")
    upright = {"shaft": down[2] * ps.RATE["centre"], "oil": -down[2], "hand": -down[2]}
    # both axes point away from the common apex, so the two gears turn opposite ways about them
    large = {c: -v * HY.input_small_teeth / HY.input_large_teeth for c, v in upright.items()}
    pump = rig.joint("rotate", {c: v * np.sign(back @ ax[:3, 2]) for c, v in large.items()}, ax[:3, 3], ax[:3, 2])
    rig.move("turret_pump_rotor", pump)
    for which, rotor in (("motor", motor), ("pump", pump)):
        casing = np.array(rig.inst[f"turret_{which}_casing"]["matrix"])[:3, 3]
        for i in range(HY.vanes):
            n = f"turret_{which}_vane_{i + 1}"
            m = np.array(rig.inst[n]["matrix"])
            c, out = np.array(rotor["origin"]), m[:3, 0]
            off = casing - c
            reach = []
            for a in range(360):
                u = rot(rotor["axis"], a) @ out
                reach.append(off @ u + np.sqrt(HY.casing_ring_inner ** 2 - HY.eccentricity ** 2 + (off @ u) ** 2))
            rig.move(n, rotor, rig.joint("slide", rotor["terms"], axis=out, table=rig.table(n, 0.0, 1.0, reach, 360.0)))
    for n, k in (("turret_bevel_1a", large), ("turret_bevel_1b", upright)):
        m = np.array(rig.inst[n]["matrix"])
        rig.move(n, rig.joint("rotate", k, m[:3, 3], m[:3, 2]))


def sight_and_balancer(rig: Rig, je: dict) -> None:
    """Sight and spring balancer. The head of the sight and the machine gun move with the gun (node Gun_elevating)."""
    e = np.arange(tu.EL.min, tu.EL.max + 0.5, 0.5)
    rest, series = it.poses(0.0), [it.poses(v) for v in e]
    curve = lambda n, q: rig.table(f"in_{n}", float(e[0]), 0.5, q)  # noqa: E731
    by_gun = lambda kind, o, axis, table: rig.joint(kind, {"elevation": 1.0}, o, axis, table)  # noqa: E731
    for n, before in (("sight_body", [je]), ("sight_hanger", []), ("balance_lever", []), ("aux_spring", [je]), ("aux_rod", [])):
        d = np.array([inv(rig.matrix(before, {"elevation": v})[0]) @ s[n] @ inv(rest[n]) for v, s in zip(e, series)])
        kind, o, axis, q = one_dof(d)
        assert kind == "rotate", n
        rig.move(f"in_{n}", *before, by_gun(kind, o, axis, curve(n, q)))
    rig.move("in_sight_pads", *rig.movers["in_sight_body"])
    # the main spring follows the ball in the lever: it swings about its rear ball sideways and up, the spindle also slides
    m = rest["balance_spring"]
    x = np.array([s["balance_spring"][:3, 0] for s in series])
    side = np.degrees(np.arctan2(x[:, 1], x[:, 0]))
    down = -np.degrees(np.arcsin(x[:, 2]))
    swing = [by_gun("rotate", m[:3, 3], (0, 0, 1), curve("balance_side", side)), by_gun("rotate", m[:3, 3], m[:3, 1], curve("balance_down", down))]
    rig.move("in_balance_spring", *swing)
    rig.move("in_balance_rod", *swing, by_gun("slide", (0, 0, 0), m[:3, 0], curve("balance_length", [it.spring_length(v) for v in e])))


def controls(rig: Rig) -> None:
    """Levers, pedals and their rods, needles, the hull machine gun: the joints of tiger_cad/controls.py, curves as tables."""
    for c in ct.LIMITS:
        rig.channel(c)
    chains: dict[str, list] = {}
    for k, j in enumerate(ct.moves()):
        lo, hi = j["span"]
        table, terms = None, j["terms"]
        if callable(j["value"]):
            n = 48                                            # steps that meet the kinks of the oil gauge
            table = rig.table(f"ct_{j['parts'][0]}_{k}", lo, (hi - lo) / n, [j["value"](lo + (hi - lo) * i / n) for i in range(n + 1)])
        else:
            terms = {c: v * j["value"] for c, v in terms.items()}
        joint = rig.joint(j["kind"], terms, j["origin"], j["axis"], table)
        for part in j["parts"]:
            chains.setdefault(part, []).append(joint)
    for part, joints in chains.items():
        rig.move(part if part in ct.SHIELDS else f"ct_{part}", *joints)


def control_values() -> dict:
    """What Mechanism/Controls.cpp needs to move them as the vehicle is driven."""
    flat = lambda v: [float(x) for x in v] if isinstance(v, (list, tuple)) else [float(v)]  # noqa: E731
    return {k: flat(p) for k, p in ((k, p.value) for k, p in ct.USE.items())} | {"wheel_small": [float(ct.WH.turn)], "visor_limits": list(ct.VISOR)}


# -------------------------------------------------------------------- check --

# parts whose CAD function only gives the angle up to one tooth
TOOTH = {"turret_elevation_handwheel": 360 / tu.HY.mitre_teeth}


def difference(a: np.ndarray, b: np.ndarray, name: str) -> float:
    """Largest distance (mm) between points 100 mm from the origin of the part."""
    if name in TOOTH:
        r = inv(b) @ a
        deg = degrees(np.arctan2(r[1, 0], r[0, 0]))
        a = a @ turn((0, 0, 0), (0, 0, 1), -round(deg / TOOTH[name]) * TOOTH[name])
    return float(max(np.linalg.norm(a[:3, 3] - b[:3, 3]), 100 * np.abs(a[:3, :3] - b[:3, :3]).max()))


def check(rig: Rig, where: np.ndarray, cases: list[dict]) -> dict:
    rng = np.random.default_rng(131)
    worst: dict[str, tuple] = {}

    def note(key, value, what):
        if value > worst.get(key, (-1,))[0]:
            worst[key] = (round(value, 5), what)

    for n, m in rig.pose({}).items():
        note("rest", difference(m, np.array(rig.inst[n]["matrix"]), ""), n)
    for _ in range(12):
        t = float(rng.uniform(0, 5000))
        got, want = rig.pose({"crank": t, "fan": t}), engine_pose(where, t)
        for n, m in want.items():
            note("engine", difference(got[n], m, n), (n, round(t, 1)))
        for n, m in bay_pose(t).items():
            note("fan drives", difference(got[n], m, n), (n, round(t, 1)))
        lever = float(rng.uniform(0, 2))
        got = rig.pose({"crank": t, "shaft": t, "bilge": t, "selector": lever})
        for n, m in prop_pose(t, lever).items():
            note("propeller shafts", difference(got[n], m, n), (n, round(t, 1)))
        q = {"oil": float(rng.uniform(-300, 300)), "hand": float(rng.uniform(-3, 3)),
             "elevation": float(rng.uniform(tu.EL.min, tu.EL.max)), "recoil": float(rng.uniform(0, tu.GU.recoil_max))}
        got, want = rig.pose(q), turret_pose(q)
        for n, m in want.items():
            if not n.startswith(("turret_pump", "turret_bevel_1")):
                note("turret", difference(got[n], m, n), (n, {k: round(v, 2) for k, v in q.items()}))
        for n, m in it.poses(q["elevation"]).items():
            up = turn(rig.nodes["Turret"]["matrix"][0][3] * np.array([1.0, 0, 0]), (0, 0, 1), q["oil"] + q["hand"])
            note("inside", difference(got[f"in_{n}"], up @ m, n), (n, round(q["elevation"], 2)))
        h = {c: float(rng.uniform(lo, hi)) for c, (lo, hi) in ct.LIMITS.items()}
        got = rig.pose(h)
        for n, _, m, _ in ct.assembly(h):
            note("controls", difference(got[f"ct_{n}"], m, n), (n, {k: round(v, 2) for k, v in h.items()}))
        for n in ct.SHIELDS:
            note("visor", difference(got[n], ct.pose(h)[n] @ np.array(rig.inst[n]["matrix"]), n), (n, round(h["visor_wheel"], 1)))
        # the shaft of the bevel gears in the turret stays in the coupling while turret and engine turn
        got = rig.pose(q | {"crank": t, "shaft": t})
        a, b = (got[n] @ inv(np.array(rig.inst[n]["matrix"])) for n in ("turret_bevel_1b", "prop_upper_driver"))
        note("coupling", float(np.abs(a - b)[:3, :3].max()) * 100, (round(t, 1), round(q["oil"], 1)))
    # speeds of meshing gears against the tooth counts, in every gear: solved by drivetrain.speeds,
    # so only the ratio of sprocket to engine is looked at again here
    for c in cases:
        note("gearbox to propeller shafts", 100 * max(abs(c["speeds"]["ol_IN"] - ps.RATE["main"]), abs(c["speeds"]["ol_TUR"] - ps.RATE["aux"])), c["gear"])
        if c["steer"] == "straight" and c["gear"] > 0:
            v = c["speeds"]
            note("sprockets apart, straight", abs(v["fd_L_carrier"] + v["fd_R_carrier"]), c["gear"])
    return worst


def local(rig: Rig, name: str) -> dict:
    """The mover in the frame of the node above it."""
    own = rig.nodes.get(name) or rig.inst[name]
    up = inv(np.array(rig.nodes[own["parent"] if name in rig.nodes else own["node"]]["matrix"]))
    joints = [j | {"origin": np.round((up @ [*j["origin"], 1.0])[:3], 7).tolist(),
                   "axis": np.round(up[:3, :3] @ j["axis"], 12).tolist(),
                   "terms": {k: round(v, 10) for k, v in j["terms"].items()}} for j in rig.movers.get(name, [])]
    return {"rest": np.round((up @ np.array(own["matrix"]))[:3], 9).reshape(-1).tolist(), "joints": joints}


def covers(rig: Rig) -> dict:
    skin = ("roof", "engine_hatch", "rear_cover", "air_cap", "snorkel_cap", "intake_cap", "ventilator", "crew_hatch",
            "inlet_grille", "outlet_grille", "radiator_cover", "filler_cap", "upper_side", "glacis", "front_plate",
            "upper_nose", "visor", "mg_", "skirt", "front_mudguard")
    linked = {n for p in rig.tracks.values() for n in p["links"]}

    def still(n):
        node = rig.inst[n]["node"]
        while node not in (None, "Turret"):            # the turret counts as standing still here
            if node in rig.movers:
                return False
            node = rig.nodes[node]["parent"]
        return n not in rig.movers and n not in linked
    fixed = [n for n in rig.inst if still(n)]
    shell = [n for n in fixed if n.startswith(tuple(f"hull_{s}" for s in skin)) or
             rig.inst[n]["node"] in ("Turret", "Turret_carried", "Hull_carried", "Drivetrain_cases")]
    shell += [n for n in rig.inst if n not in fixed and (rig.inst[n]["node"] == "Hull_carried" or n == "turret_cupola_hatch" or n in ct.SHIELDS)]      # the antenna, the hatch and the visor, which move
    shell += [n for n in fixed if n.startswith(("ct_visor_welds", "ct_kff_plate", "ct_periscope"))]      # they hang on the front plate, the roof and the hatches
    return {"shell": shell, "fixed": fixed}


def claws(vehicle: dict, gear: int) -> list[tuple]:
    """(body a, body b, a - b with claws over gaps, turns that change a - b by 1 deg).
    In the drawing the gears stand as their teeth mesh, so the claws of some rings are off."""
    mats = {i["name"]: np.array(i["matrix"]) for i in vehicle["instances"]}

    def lie(part):                                   # local X of the part about the vehicle's X
        return degrees(np.arctan2(mats[part][2, 0], mats[part][1, 0]))
    out = []
    for a, b, turn_ in dt.claw_corrections(abs(gear), gear < 0) if gear else []:
        for name, (_, own, partner, _, _) in ol.RINGS.items():
            if {f"ol_{own}", f"ol_{partner}"} == {a, b}:
                part = "drive_ol_" + ("rad" + partner[1:])
                off = lie(part) - lie("drive_ol_dog_" + ("68" if name.startswith("68") else name))
                out.append((a, b, (off if a == f"ol_{own}" else -off) % CLAW_PITCH, turn_))
    assert len(out) == (4 if gear else 0), gear
    return out


def run(q: dict, vehicle: dict, cases: list[dict], gear: int, steer: str, crank: float) -> dict:
    """Shift into the gear (ring speeds, then line up the claws, then the rings) and turn the crank."""
    case = next(c for c in cases if c["gear"] == gear and c["steer"] == steer)
    q = q | case["rings"]
    for a, b, at, turn_ in claws(vehicle, gear):
        off = q.get(a, 0.0) - q.get(b, 0.0) - at
        off -= round(off / CLAW_PITCH) * CLAW_PITCH
        q |= {n: q.get(n, 0.0) - off * v for n, v in turn_.items()}
    q |= {n: q.get(n, 0.0) + v * crank for n, v in case["speeds"].items()}
    return q | {n: q.get(n, 0.0) + crank for n in ("crank", "fan", "shaft")}


def samples(rig: Rig, vehicle: dict, cases: list[dict]) -> list[dict]:
    """States of one long run through some gears, for the test in Unreal."""
    out, q = [], {}
    hands = [{c: round(float(lo + (hi - lo) * f), 3) for c, (lo, hi) in ct.LIMITS.items()} for f in (0.8, 0.35, 1.0)]
    arms = {f"arm_{s}{k + 1}": round(9 * float(np.sin(k + (s == "R"))), 3) for s in "LR" for k in range(8)}
    for crank, gear, steer, extra in (
            (37.3, 1, "straight", {}),
            (123456.7, 4, "left_small", {"oil": 23.4, "elevation": 11.0, "recoil": 310.0, "selector": 0.4, "antenna_roll": 12.0, "antenna_tilt": -31.0} | hands[0]),
            (3512.9, -1, "right_large", {"oil": -60.2, "hand": 1.7, "elevation": -6.5, "recoil": 580.0, "selector": 1.3, "bilge": 77.7} | hands[1]),
            (1e6, 8, "right_large", {"oil": 71.0, "hand": -20.3, "elevation": 3.0, "recoil": 0.0, "selector": 2.0, "bilge": -1234.5} | arms | hands[2])):
        q = run(q, vehicle, cases, gear, steer, crank) | extra
        q = {n: float(q.get(n, 0.0)) for n in rig.channels}
        pose = rig.pose(q)
        out.append({"channels": [q[n] for n in rig.channels],
                    "matrices": {n: np.round(m[:3], 5).reshape(-1).tolist() for n, m in pose.items()}})
    return out


def main(out: Path) -> None:
    folder = out / "vehicle"
    vehicle = json.loads((folder / "assembly_vehicle.json").read_text(encoding="utf-8"))
    where = np.array(vehicle["nodes"]["Engine"]["matrix"])
    rig = Rig(vehicle)
    engine(rig, where)
    fan_drives(rig)
    propeller_shafts(rig)
    cases = drivetrain(rig, vehicle)
    running_gear(rig)
    turret(rig, vehicle)
    antenna(rig)
    controls(rig)
    worst = check(rig, where, cases)
    for k, v in worst.items():
        print(f"  largest difference, {k}: {v[0]} mm at {v[1]}")
    assert worst["rest"][0] < 0.02 and max(worst[k][0] for k in ("engine", "fan drives", "propeller shafts", "coupling", "gearbox to propeller shafts", "turret", "inside", "controls", "visor")) < 0.05, worst

    ch, bodies = rig.channels, list(cases[0]["motion"])
    data = {
        "units": "mm, deg; vehicle frame of assembly_vehicle.json",
        "channels": ch,
        "gears": GEARS, "steers": STEERS, "fan_stages": FAN_STAGES,
        "limits": {"elevation": [tu.EL.min, tu.EL.max], "recoil": [0, tu.GU.recoil_max],
                   "traverse_deg_per_s": tu.TV.power_deg_per_s, "commander_hatch": [0, tu.CU.hatch_open]} | {k: list(v) for k, v in ct.LIMITS.items()},
        "controls": control_values(),
        "engine_heat": engine_heat.values(),        # EngineHeat.cpp
        "track_mm_per_sprocket_deg": rg.TR.pitch * rg.SP.teeth / 360, "track_gauge": dt.TRACK_GAUGE,
        # row per gear and steering position (gears first); three numbers per body channel
        "motion_channels": bodies,
        "motion": [[round(float(v), 12) for b in bodies for v in c["motion"][b]] for c in cases],
        "sides": [[round(float(v), 15) for v in c["sides"]] for c in cases],
        "ring_channels": [n for n in ch if n in cases[0]["rings"]],
        "rings": [[c["rings"][n] for n in ch if n in c["rings"]] for c in cases],
        "claw_pitch": CLAW_PITCH,
        "claws": [[{"a": a, "b": b, "at": round(at, 9), "turn": {n: round(v, 12) for n, v in t.items() if abs(v) > 1e-12}}
                   for a, b, at, t in claws(vehicle, g)] for g in GEARS],
        "tables": {k: t | {"values": t["values"].tolist()} for k, t in rig.tables.items()},
        "movers": {n: local(rig, n) for n in rig.movers},
        "tracks": {k: t | {"rest": [local(rig, n)["rest"] for n in t["links"]]} for k, t in rig.tracks.items()},
        "gun": {"axis_x": vehicle["nodes"]["Turret"]["matrix"][0][3],       # where the shot pushes, mm
                "trunnion": [vehicle["nodes"]["Gun_elevating"]["matrix"][r][3] for r in range(3)]},
        # selector where the cone clutch is wide open and where the claws of the bilge pump enter; their pitch on the crank
        "turret_lever": {"open": bi.OPEN, "claws": bi.CLAWS, "claw_pitch": 360 / bi.DR.claws / abs(ps.RATE["aux"]),
                         "pump_rate": abs(ps.RATE["aux"]), "pump_flow": bi.PU.flow, "pump_speed": bi.PU.speed},
        "drive": drive_values(cases, antenna_values(vehicle, out)),
        "covers": covers(rig),
    }
    path = folder / "rig.json"
    path.write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
    (folder / "drive.txt").write_text(          # the same numbers for sim/drive_check
        "".join(f"{k} {len(v)} {' '.join(repr(x) for x in v)}\n" for k, v in data["drive"].items()), encoding="utf-8")
    (folder / "rig_samples.json").write_text(json.dumps(samples(rig, vehicle, cases), separators=(",", ":")), encoding="utf-8")
    print(f"{path}: {len(ch)} channels, {len(rig.movers)} movers, {len(rig.tables)} tables, "
          f"{sum(len(p['links']) for p in rig.tracks.values())} track links, {path.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path("out"))
