"""Gear geometry from the estimated tooth counts (params/gear_teeth.yaml):
ratios, pitch radii, inertias, mesh stiffness and the pair's torsional mode.

Everything here is derived from estimated teeth, so it is all [推定]."""
from __future__ import annotations

import math
from dataclasses import dataclass

from .params import P, TEETH

RHO_STEEL = 7850.0
GB = TEETH["gearbox"]
MS = GB["splitter_module_mm"]["value"] / 1000
MM = GB["main_module_mm"]["value"] / 1000
BS = P("gearbox", "face_width_split")
BM = P("gearbox", "face_width_main")
WEB = P("gearbox", "web_factor")
KM = P("gear_noise", "mesh_stiffness_per_m") * P("gear_noise", "mesh_series_factor")


def disc_J(r, b):
    return 0.5 * RHO_STEEL * math.pi * b * r ** 4 * WEB


def disc_m(r, b):
    return RHO_STEEL * math.pi * b * r ** 2 * WEB ** 0.5


SPLIT = {s: (GB[f"split_{s}"]["input"], GB[f"split_{s}"]["layshaft"]) for s in "AB"}
SPLIT_RATIO = {s: z1 / z0 for s, (z0, z1) in SPLIT.items()}
MAIN = [(p["layshaft"], p["main"]) for p in GB["main_pairs"]]
REV = GB["reverse"]


def gear_def(gear: int):
    """(split letter, main pair index or 'R', total ratio). gear -1 = reverse."""
    if gear == -1:
        s = REV["split"]
        return s, "R", SPLIT_RATIO[s] * REV["main"] / REV["layshaft"]
    if gear == 0:
        return "A", None, 0.0
    s = "AB"[(gear - 1) % 2]
    k = (gear - 1) // 2
    d, c = MAIN[k]
    return s, k, SPLIT_RATIO[s] * c / d


RATIO = {g: gear_def(g)[2] for g in range(-1, 9)}


def input_group_inertia(split: str) -> float:
    """Input shaft + layshaft + every gear driven by it, referred to the input
    shaft, for the given splitter selection."""
    Jsh = P("gearbox", "shaft_inertia")
    s = SPLIT_RATIO[split]
    J = Jsh                                    # input shaft
    z0, z1 = SPLIT[split]
    J += disc_J(MS * z0 / 2, BS)               # selected input gear (locked)
    lay = Jsh + sum(disc_J(MS * SPLIT[x][1] / 2, BS) for x in "AB")
    lay += sum(disc_J(MM * d / 2, BM) for d, _ in MAIN) + disc_J(MM * REV["layshaft"] / 2, BM)
    J += lay / s ** 2
    other = "B" if split == "A" else "A"
    zu0, zu1 = SPLIT[other]                    # loose input gear, runs at w_lay*zu1/zu0
    J += disc_J(MS * zu0 / 2, BS) * (zu1 / zu0 / s) ** 2
    for d, c in MAIN:                          # main gears turned by the layshaft
        J += disc_J(MM * c / 2, BM) * (d / c / s) ** 2
    J += disc_J(MM * REV["main"] / 2, BM) * (REV["layshaft"] / REV["main"] / s) ** 2
    return J


@dataclass
class Mesh:
    name: str
    z: int              # teeth on the reference gear
    shaft: str          # reference shaft (its angle times z = mesh phase)
    r_ref: float        # pitch radius of the reference gear (m)
    b: float            # face width (m)
    J1: float
    r1: float
    J2: float
    r2: float
    housing: str
    spur: bool = True

    @property
    def k(self):
        return KM * self.b

    @property
    def fn(self):
        m_eq = 1.0 / (self.r1 ** 2 / self.J1 + self.r2 ** 2 / self.J2)
        return math.sqrt(self.k / m_eq) / (2 * math.pi)


def gearbox_meshes():
    out = []
    for s in "AB":
        z0, z1 = SPLIT[s]
        r0, r1 = MS * z0 / 2, MS * z1 / 2
        out.append(Mesh(f"split_{s}", z1, "lay", r1, BS, disc_J(r0, BS) + 0.05, r0,
                        disc_J(r1, BS) + 0.3, r1, "gearbox"))
    for k, (d, c) in enumerate(MAIN):
        rd, rc = MM * d / 2, MM * c / 2
        out.append(Mesh(f"main_{k + 1}", d, "lay", rd, BM, disc_J(rd, BM) + 0.3, rd,
                        disc_J(rc, BM) + 0.2, rc, "gearbox"))
    rd, rr = MM * REV["layshaft"] / 2, MM * REV["main"] / 2
    out.append(Mesh("reverse", REV["layshaft"], "lay", rd, BM, disc_J(rd, BM) + 0.3, rd,
                    disc_J(rr, BM) + 0.2, rr, "gearbox"))
    return out


ST = TEETH["steering"]
FD = TEETH["final_drive"]


def steering_meshes():
    bp, bw = ST["bevel"]["pinion"], ST["bevel"]["wheel"]
    mb = 0.011
    out = [Mesh("bevel", bp, "output", mb * bp / 2, 0.08, 1.5, mb * bp / 2, 2.0, mb * bw / 2,
                "steering", spur=False)]
    zr, zs = ST["planetary"]["ring"], ST["planetary"]["sun"]
    mp = 0.006
    for side in "LR":
        out.append(Mesh(f"steer_planet_{side}", zr, f"ring_rel_{side}", mp * zr / 2, 0.06,
                        2.0, mp * zr / 2, 0.08, mp * ST["planetary"]["planet"] / 2, "steering"))
    return out


def final_meshes(side):
    zp, zw = FD["spur"]["pinion"], FD["spur"]["wheel"]
    m1 = 0.012
    zr, zs, zpl = FD["planetary"]["ring"], FD["planetary"]["sun"], FD["planetary"]["planet"]
    m2 = 0.012
    return [Mesh(f"fd_spur_{side}", zp, f"fd_in_{side}", m1 * zp / 2, 0.10, 0.4, m1 * zp / 2,
                 6.0, m1 * zw / 2, f"final_{side}"),
            Mesh(f"fd_planet_{side}", zr, f"sprocket_{side}", m2 * zr / 2, 0.12, 30.0, m2 * zr / 2,
                 0.6, m2 * zpl / 2, f"final_{side}")]


if __name__ == "__main__":
    for g in range(-1, 9):
        print(g, gear_def(g))
    print("J_in A/B", input_group_inertia("A"), input_group_inertia("B"))
    for m in gearbox_meshes() + steering_meshes() + final_meshes("L"):
        print(f"{m.name:16s} z={m.z:3d} r={m.r_ref * 1000:6.1f} mm  k={m.k:.2e}  fn={m.fn:7.0f} Hz")
