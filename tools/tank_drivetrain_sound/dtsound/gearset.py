"""Gear geometry and kinematics (params/gear_teeth.yaml, from the drivetrain CAD).

OLVAR OG 40 12 16 A (D 656/21 PDF p.66): two shafts, four gear pairs in constant
mesh, 1-2, 3-4, 5-6 and 7-8, plus 5-9 and 8-10 for reverse. Claw rings choose the
path three times:
    cylinder 1   U2 = U4 (G)  or  L1 = L3 (B)
    cylinder 2   U4 = U6 (G)  or  L3 = L5 (B)
    cylinder 3   OUT = U8 (G) or  OUT = U6 (B)
    hand lever   L5 = L7 (forward) or R9 = R10 (reverse)
(L, U, R = wheel on the lower, upper, reverse shaft). So a gear uses one to four
loaded pairs, and the other pairs run along unloaded and rattle. All wheels turn in
bearings of the case, not on another shaft.

"Arrangement" (arr) = the gear whose rings are set, -1 or 1..8. It stays when the
box is in neutral and changes while the dogs are out."""
from __future__ import annotations

import math
from dataclasses import dataclass

from .params import P, TEETH

GB = TEETH["gearbox"]
WHEEL = GB["wheels"]
KM = P("gear_noise", "mesh_stiffness_per_m") * P("gear_noise", "mesh_series_factor")
ARRS = (-1, 1, 2, 3, 4, 5, 6, 7, 8)
MORE_REVERSE = (-4, -3, -2)    # the rings of gears 4, 3, 2 with the hand lever in reverse; only for the C++ library
# the first wheel is the reference wheel (its angle x teeth = mesh phase)
PAIRS = ((1, 2), (3, 4), (5, 6), (7, 8), (5, 9), (8, 10))
PAIR_NAMES = tuple(f"mesh_{a}_{b}" for a, b in PAIRS)
BODY = {i: ("R" if i > 8 else "L" if i % 2 else "U") + str(i) for i in range(1, 11)}
Z = {i: WHEEL[i]["teeth"] for i in WHEEL}
RAD = {i: WHEEL[i]["module_mm"] * Z[i] / 2000 for i in WHEEL}                 # pitch radius (m)
J_BODY = {BODY[i]: 0.5 * WHEEL[i]["mass_kg"] * RAD[i] ** 2 for i in WHEEL}    # wheel as a disc
J_BODY["OUT"] = P("gearbox", "output_shaft_inertia")


def joined(arr: int):
    """Bodies locked together by the claw rings."""
    c1, c2, c3 = GB["gears"][GB["reverse_as_gear"] - arr - 1 if arr < 0 else arr]
    return [("U2", "U4") if c1 == "G" else ("L1", "L3"), ("U4", "U6") if c2 == "G" else ("L3", "L5"),
            ("OUT", "U8") if c3 == "G" else ("OUT", "U6"), ("R9", "R10") if arr < 0 else ("L5", "L7")]


def _open_ring(arr: int):
    """The claw ring that separates input and output while the box is in neutral or between
    two gears: cylinder 3 if it holds wheel 6, else the hand lever's ring."""
    r = joined(arr)
    return r[2] if r[2] == ("OUT", "U6") else r[3]


def _walk(rings, start, skip=None):
    """Bodies that `start` turns: speeds (magnitudes, relative to `start`) and the pairs on
    the way to each; skip = pair index taken out."""
    speed, path, todo = {start: 1.0}, {start: ()}, [start]
    while todo:
        a = todo.pop()
        for x, y in rings:
            for p, q in ((x, y), (y, x)):
                if p == a and q not in speed:
                    speed[q], path[q] = speed[a], path[a]
                    todo.append(q)
        for k, (i, j) in enumerate(PAIRS):
            if k == skip:
                continue
            for p, q in ((i, j), (j, i)):
                if BODY[p] == a and BODY[q] not in speed:
                    speed[BODY[q]], path[BODY[q]] = speed[a] * Z[p] / Z[q], path[a] + (k,)
                    todo.append(BODY[q])
    return speed, path


@dataclass
class PairState:
    """One gear pair in one arrangement."""
    loaded: bool         # carries the drive torque
    c_in: float          # speed of the reference wheel = c_in w2 + c_out w3
    c_out: float
    torque: float        # torque on the reference wheel / torque at the gearbox output
    loose_m: float       # inertia of the bodies behind the pair at the pitch circle (kg)
    loose_r: float       # pitch radius of the loose wheel (m)


def _arrangement(arr):
    rings = joined(arr)
    w, path = _walk(rings, "L1")                      # in gear
    opened = [r for r in rings if r != _open_ring(arr)]
    by_in, by_out = _walk(opened, "L1")[0], _walk(opened, "OUT")[0]
    pairs = []
    for k, (i, j) in enumerate(PAIRS):
        a = BODY[i]
        # the wheel that nothing but this pair turns is the loose one
        driven = {**_walk(opened, "L1", skip=k)[0], **_walk(opened, "OUT", skip=k)[0]}
        loose = j if a in driven else i
        J = sum(J_BODY[n] * s * s for n, s in _walk(opened, BODY[loose], skip=k)[0].items())
        pairs.append(PairState(k in path["OUT"], by_in.get(a, 0.0), by_out.get(a, 0.0), w["OUT"] / w[a],
                               J / RAD[loose] ** 2, RAD[loose]))
    return 1.0 / w["OUT"], pairs, sum(J_BODY[n] * s * s for n, s in by_in.items())


ARR = {a: _arrangement(a) for a in MORE_REVERSE + ARRS}
RATIO = {0: 0.0, **{a: ARR[a][0] for a in ARR}}


def input_group_inertia(arr: int) -> float:
    """Everything the main clutch turns while the output dog is out, at the input shaft."""
    return P("gearbox", "shaft_inertia") + ARR[arr][2]


def pair_table(arr: int) -> list[PairState]:
    return ARR[arr][1]


@dataclass
class Mesh:
    name: str
    z: int              # teeth on the reference gear
    other: int          # teeth on the other gear
    r_ref: float        # pitch radius of the reference gear (m)
    b: float            # face width (m)
    m_eq: float         # equivalent mass of the pair at the pitch circle (kg)
    housing: str
    kind: str = "spur"  # spur | helical | bevel

    @property
    def k(self):
        return KM * self.b

    @property
    def fn(self):
        return math.sqrt(self.k / self.m_eq) / (2 * math.pi)

    @property
    def var(self):
        """Relative variation of the mesh stiffness."""
        return P("gear_noise", {"spur": "spur_stiffness_var", "helical": "helical_stiffness_var",
                                "bevel": "bevel_stiffness_var"}[self.kind])

    @property
    def prof_scale(self):
        """Profile error seen by the mesh: averaged along the contact lines of oblique teeth."""
        return 1.0 if self.kind == "spur" else P("gear_noise", "oblique_profile_scale")


def _series(J1, r1, J2, r2):
    return 1.0 / (r1 ** 2 / J1 + r2 ** 2 / J2)


def _coaxial(arr, body):
    """Inertia of a wheel with the wheels the claw rings lock to it (short, stiff shafts)."""
    grp, todo = {body}, [body]
    while todo:
        a = todo.pop()
        for x, y in joined(arr):
            for p, q in ((x, y), (y, x)):
                if p == a and q not in grp:
                    grp.add(q)
                    todo.append(q)
    return sum(J_BODY[n] for n in grp)


def gearbox_meshes():
    out = []
    for k, (i, j) in enumerate(PAIRS):
        # the pair mode moves a little with the arrangement; use the mean equivalent mass
        # over the gears in which the pair is loaded
        me = [_series(_coaxial(a, BODY[i]), RAD[i], _coaxial(a, BODY[j]), RAD[j])
              for a in ARRS if ARR[a][1][k].loaded]
        out.append(Mesh(PAIR_NAMES[k], Z[i], Z[j], RAD[i], min(WHEEL[i]["width_mm"], WHEEL[j]["width_mm"]) / 1000,
                        sum(me) / len(me), "gearbox", "helical" if WHEEL[i]["helical"] else "spur"))
    return out


ST = TEETH["steering"]
FD = TEETH["final_drive"]


def steering_meshes():
    b, p = ST["bevel"], ST["planetary"]
    r1, r2 = b["module_mm"] * b["pinion"] / 2000, b["module_mm"] * b["wheel"] / 2000
    rr, rp = p["module_mm"] * p["ring"] / 2000, p["module_mm"] * p["planet"] / 2000
    # ring gears and bevel wheel sit on one shaft
    J_main = P("steering", "main_shaft_inertia") + b["wheel_mass_kg"] * r2 ** 2 + 2 * p["ring_mass_kg"] * rr ** 2
    out = [Mesh("bevel", b["pinion"], b["wheel"], r1, b["width_mm"] / 1000,
                _series(J_BODY["OUT"] + J_BODY["U8"], r1, J_main, r2), "steering", "bevel")]
    for side in "LR":
        out.append(Mesh(f"steer_planet_{side}", p["ring"], p["planet"], rr, p["width_mm"] / 1000,
                        _series(J_main, rr, 0.5 * p["planet_mass_kg"] * rp ** 2, rp), "steering"))
    return out


def final_meshes(side):
    s, p = FD["spur"], FD["planetary"]
    r1, r2 = s["module_mm"] * s["pinion"] / 2000, s["module_mm"] * s["wheel"] / 2000
    rr, rp = p["module_mm"] * p["ring"] / 2000, p["module_mm"] * p["planet"] / 2000
    return [Mesh(f"fd_spur_{side}", s["pinion"], s["wheel"], r1, s["width_mm"] / 1000,
                 _series(0.5 * s["pinion_mass_kg"] * r1 ** 2, r1, 0.5 * s["wheel_mass_kg"] * r2 ** 2, r2),
                 f"final_{side}"),
            # the ring gear is bolted to the case
            Mesh(f"fd_planet_{side}", p["ring"], p["planet"], rr, p["width_mm"] / 1000,
                 0.5 * p["planet_mass_kg"], f"final_{side}")]


if __name__ == "__main__":
    print("arr  ratio    J_in   " + "  ".join(f"{n[5:]:>16s}" for n in PAIR_NAMES))
    for a in ARRS:
        print(f"{a:3d} {RATIO[a]:7.3f} {input_group_inertia(a):6.3f}   " + "  ".join(
            f"{'*' if s.loaded else ' '}{s.c_in:5.2f}{s.c_out:5.2f}{s.loose_m:5.1f}" for s in pair_table(a)))
    for m in gearbox_meshes() + steering_meshes() + final_meshes("L"):
        print(f"{m.name:16s} z={m.z:3d}/{m.other:3d} r={m.r_ref * 1000:6.1f} mm  m={m.m_eq:6.2f} kg k={m.k:.2e}  fn={m.fn:7.0f} Hz {m.kind}")
