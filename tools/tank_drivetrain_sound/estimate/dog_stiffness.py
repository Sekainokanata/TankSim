"""Torsional spring and damping of the claws and shafts of the OLVAR (gearbox.dog_stiffness, dog_damping), from the CAD.

    python3 estimate/dog_stiffness.py [gears, default 1..8]          (about 10 s per gear)

The sound's chain has one spring with play between the input side of the gearbox and its output.
Here every wheel is a mass of its own: the bodies of cad/tiger_cad/olvar.py (diameters and lengths
between the claws and the wheels) are the springs in torsion, with the claw rings, the meshes and
their play in between. The input side runs into the output side with 8 rad/s, once in this model
and once in the chain's. Printed per gear: all springs on the way in series, and by how many dB the blow
of the one spring is above the blow at the ring on the output shaft, per band, A-weighted and at the
peak. The one spring needs much damping: in the gearbox a blow runs out into the wheels and shafts,
in the chain it would only throw the two sides apart again. Everything is seen from the output shaft."""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
sys.path[:0] = [str(HERE.parents[1]), str(HERE.parents[3] / "cad")]
from dtsound import gearset as gs  # noqa: E402
from dtsound.params import P  # noqa: E402
from tiger_cad import olvar as o  # noqa: E402

G, E, HERTZ = 79300.0, 206000.0, 14000.0     # N/mm2; contact of two flanks N/mm per mm
FS = 48000 * 40
SPEED = 8.0                                  # rad/s
ZETA = 0.107                                 # of every spring here; 0.05 or 0.2 change the bands by 1 to 5 dB
BANDS = (60, 90, 130, 165, 250, 500, 1000, 4000)                     # Hz
CHAIN = ((P("gearbox", "dog_stiffness"), P("gearbox", "dog_damping")), (4.0e5, 77), (6.0e6, 300))      # now, before
PLAY = P("gearbox", "dog_backlash")
HUB = P("main_clutch", "driven_inertia")
OUT_SIDE = P("steering", "main_inertia")


def twist(*segments):
    """rad per N m of tubes (outer radius, inner radius, length in mm) in a row."""
    return sum(max(n, 0) / (G * math.pi / 2 * (r ** 4 - i ** 4)) for r, i, n in segments) * 1000


r8, r7, r1, r_out = (o.size(o.B[k] if isinstance(o.B, dict) else getattr(o.B, k))[0] / 2 for k in ("rad8", "rad7", "rad1", "output"))
at = {k: v[3] for k, v in o.RINGS.items()}
mid = o.ring_station
CLAW_WIDTH = math.pi * 54 / 12 * 0.95
_b = o.RO - o.RI
_claws = 1 / ((o.CLAW / 2) ** 3 / (3 * E * _b * CLAW_WIDTH ** 3 / 12) + 1.2 * o.CLAW / 2 / (G * _b * CLAW_WIDTH) + 1 / (HERTZ * _b))
RING = 2 * 1000 / (_claws * 12 * 0.5 * 54 ** 2) + twist((o.RO, o.RI, o.RING))          # half of the 12 claws carry
HUB_L1 = twist((35, 15, o.s_cl - o.s12 - 64), (r1, 15, 40))
OUT_PIN = twist((r_out, 17.6, o.s78 - 80 - 130), (36, 17.6, at["68_G"] - o.s78 + 80))
# ring: the two bodies and their twist between wheel and claws
LINKS = [
    ("L1", "L3", twist((42, 27, o.s12 - at["13"])), twist((o.RI, 15, mid("13") - o.s34))),
    ("U2", "U4", twist((o.RI, o.RI - 9, o.s12 - 16 - mid("24")), (r1, 10, 16)), twist((42, 17.6, at["24"] - o.s34))),
    ("U4", "U6", twist((o.RI, o.RI - 9, o.s34 - 12 - mid("46")), (42, 17.6, 12)), twist((42, 17.6, at["46"] - o.s56))),
    ("L3", "L5", twist((46, 27, o.s34 - at["35"])), twist((o.RI, 15, mid("35") - o.s56))),
    ("L5", "L7", twist((46, 27, o.s56 - at["V"])), twist((o.RI, 15, mid("V") - o.s78 - 80), (r7 + 5, 15, 75))),
    ("U8", "OUT", twist((r8, 38, at["68_G"] - o.s78)), 0.0),
    ("U6", "OUT", twist((42, 17.6, o.s56 - at["68_B"])), 0.0),
]
NAMES = ["HUB", "L1", "U2", "L3", "U4", "L5", "U6", "L7", "U8", "OUT", "PIN"]


def network(arr):
    """Masses and springs (a, b, stiffness, half play) of one gear, and the springs that carry the torque."""
    rings = [set(r) for r in gs.joined(arr)]
    speed, path = gs._walk(gs.joined(arr), "L1")
    speed |= {"HUB": 1.0, "PIN": speed["OUT"]}
    J = gs.J_BODY | {"HUB": HUB, "OUT": 0.05, "PIN": OUT_SIDE - gs.J_BODY["U8"] - 0.05}
    ratio = {n: speed[n] / speed["OUT"] for n in NAMES}
    J = np.array([J[n] * ratio[n] ** 2 for n in NAMES])
    springs, carries = [("HUB", "L1", ratio["L1"] ** 2 / HUB_L1, 0.0), ("OUT", "PIN", 1 / OUT_PIN, 0.0)], [True, True]
    for a, b, ta, tb in LINKS:
        if {a, b} in rings:
            springs.append((a, b, ratio[a] ** 2 / (ta + tb + RING), None))
            carries.append("OUT" not in gs._walk([r for r in gs.joined(arr) if set(r) != {a, b}], "L1")[0])
    for q, (i, j) in enumerate(gs.PAIRS[:4]):
        a, r = gs.BODY[i], gs.RAD[i]
        springs.append((a, gs.BODY[j], ratio[a] ** 2 * gs.KM * o.W[i].width / 1000 * r * r, 0.15e-3 / r / ratio[a]))
        carries.append(q in path["OUT"])
    # the claws share the play that the meshes leave
    left = PLAY - sum(s[3] for s, c in zip(springs, carries) if c and s[3])
    n = sum(c and s[3] is None for s, c in zip(springs, carries))
    springs = [(a, b, k, left / n if h is None else h) for a, b, k, h in springs]
    return J, springs, carries


def blow(J, springs, first, seconds=0.05, damping=None):
    """Torque in every spring after the masses `first` start with SPEED. What is in contact pushes, it does not pull."""
    a, b = (np.array([s[i] for s in springs]) for i in (0, 1))
    k, play = (np.array([s[i] for s in springs]) for i in (2, 3))
    c = 2 * ZETA * np.sqrt(k * J[a] * J[b] / (J[a] + J[b])) if damping is None else damping
    free = play > 0
    th, w = np.zeros(len(J)), np.where(first, SPEED, 0.0)
    out = np.zeros((int(seconds * FS), len(k)))
    for t in range(len(out)):
        d, v = th[a] - th[b], w[a] - w[b]
        over, under = k * (d - play) + c * v, k * (d + play) + c * v
        T = np.where(free, np.where(d > play, np.maximum(over, 0), np.where(d < -play, np.minimum(under, 0), 0.0)), over)
        w += (np.bincount(b, T, len(J)) - np.bincount(a, T, len(J))) / J / FS
        th += w / FS
        out[t] = T
    return out


def levels(T):
    """dB per band, dB(A) from 60 Hz to 8 kHz, and of the peak."""
    f = np.fft.rfftfreq(len(T), 1 / FS)
    m = (f > 60) & (f < 8000)
    f, S = f[m], np.abs(np.fft.rfft(T)[m] / FS) ** 2
    A = 1.2589 * 12194 ** 2 * f ** 4 / ((f ** 2 + 20.6 ** 2) * np.sqrt((f ** 2 + 107.7 ** 2) * (f ** 2 + 737.9 ** 2)) * (f ** 2 + 12194 ** 2))
    parts = [S[(f >= lo) & (f < hi)].sum() for lo, hi in zip(BANDS, BANDS[1:])]
    return 10 * np.log10(np.array(parts + [(S * A ** 2).sum(), np.abs(T).max() ** 2]))


if __name__ == "__main__":
    for arr in [int(x) for x in sys.argv[1:]] or range(1, 9):
        J, springs, carries = network(arr)
        idx = {n: i for i, n in enumerate(NAMES)}
        T = blow(J, [(idx[a], idx[b], k, h) for a, b, k, h in springs], np.array([n not in ("OUT", "PIN") for n in NAMES]))
        ring = T[:, [i for i, s in enumerate(springs) if s[1] == "OUT"][0]]
        print(f"gear {arr}: in series {1 / sum(1 / s[2] for s, c in zip(springs, carries) if c):.1e} N m/rad")
        J2 = np.array([(gs.input_group_inertia(arr) + HUB) * gs.RATIO[arr] ** 2, OUT_SIDE])
        for k, c in CHAIN:
            one = blow(J2, [(0, 1, k, PLAY)], np.array([True, False]), damping=c)[:, 0]
            d = levels(one) - levels(ring)
            print(f"   {k:.1e} / {c:3.0f}:  bands {' '.join(f'{x:+5.1f}' for x in d[:-2])}   dB(A) {d[-2]:+5.1f}   peak {d[-1]:+5.1f}", flush=True)
