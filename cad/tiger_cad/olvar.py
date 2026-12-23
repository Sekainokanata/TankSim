"""Gearbox Maybach OLVAR OG 40 12 16 A: eight forward gears, reverse.

Local frame: that of the steering unit (X forward, Y left, Z up, origin where
the output axis meets the Hauptwelle). Stations s are distances behind that
point; the front flange is at s = apex_forward. All shafts are parallel to X:
the lower (input) shaft with gears 1, 3, 5, 7, the upper (output) shaft with
2, 4, 6, 8 and the reverse shaft on the right with 9 and 10.

Every gear wheel is a body of its own (L1, U2, L3, U4, L5, U6, L7, U8, R9,
R10); dog clutch rings join neighbours. The rings are placed disengaged;
SHIFTS lists the travel that engages each of them.
"""
from __future__ import annotations

from math import acos, atan2, cos, degrees, pi, sin, sqrt

from build123d import Pos, RectangleRounded, Rot, extrude

from . import steering as st
from .drive_gears import Gear, mesh_phase, third_axis, toothed_disc
from .layout import frame, rot_y, translate
from .params import load
from .shapes import (Assembly, axis_x, bearing, bored_gear, claw_ring, holes, rev, rod,
                     size, tube)

P = load("olvar")
T, G, S, D, MC, SY, C, B, TO = (P[k] for k in (
    "teeth", "gear_data", "stations", "dog_clutch", "main_clutch", "sync", "case", "bearings", "turret_output"))
APEX = S.apex_forward

CENTRES = (T.z7 + T.z8) * G.spur_module / 2          # upper to lower shaft
M_A = 2 * CENTRES / (T.z5 + T.z6)                    # transverse module of 3-4, 5-6, 5-9
M_B = 2 * CENTRES / (T.z1 + T.z2)                    # of 1-2


def _helix(mn, mt):
    return degrees(acos(mn / mt))


BETA_A, BETA_B = _helix(G.helical_normal_module_a, M_A), _helix(G.helical_normal_module_b, M_B)


def wheel(i: int) -> Gear:
    z, w = int(getattr(T, f"z{i}")), getattr(G, f"w{i}")
    if i in (7, 8, 10):
        return Gear(z, G.spur_module, w)
    hand = -1 if i in (2, 4, 6, 9) else 1
    if i in (1, 2):
        return Gear(z, M_B, w, hand * BETA_B, m_n=G.helical_normal_module_b)
    return Gear(z, M_A, w, hand * BETA_A, m_n=G.helical_normal_module_a)


W = {i: wheel(i) for i in range(1, 11)}
BR_IN, BR_IDLER, BR_BELL, AC_BELL, AC_GEAR = (
    Gear(int(z), SY.module, 14) for z in (SY.brake1_input_teeth, SY.brake1_idler_teeth,
                                         SY.brake1_bell_teeth, SY.accel_input_teeth, SY.accel_bell_teeth))

UPPER = (0.0, 0.0)                                   # (y, z)
LOWER = (0.0, -CENTRES)
REVERSE = third_axis(LOWER, UPPER, W[5].r + W[9].r, W[8].r + W[10].r, 1)
IDLER = third_axis(LOWER, UPPER, BR_IN.r + BR_IDLER.r, BR_IDLER.r + BR_BELL.r, 1)

# output for the turret drive, driven by the input shaft in the rear cover
TO_IN, TO_OUT = (Gear(int(z), TO.module, TO.width) for z in (TO.drive_teeth, TO.driven_teeth))
TURRET_OUT = (TO.y, LOWER[1] - sqrt((TO_IN.r + TO_OUT.r) ** 2 - TO.y ** 2))

s78, s56, s34, s12 = (APEX + d for d in (S.d_78, S.d_56, S.d_34, S.d_12))
s_cl = APEX + S.d_clutch
s_b1 = APEX + S.d_brake1 + 32                        # gear plane of brake I
s_ac = APEX + S.d_accelerator - 5                    # gear plane of the accelerator
s_rear = APEX + S.d_rear_wall
s_end = APEX + S.d_rear_end
s_to, s_tf = APEX + TO.d_gear, APEX + TO.d_flange    # turret output: gears, flange face

s_to_bearings = (s_to - 39, s_to + 43)               # their centres
PF, AF = (load("propshaft")[k] for k in ("main_shaft", "aux_shaft"))     # flanges

CLAW, RING = 9.0, 22.0                               # claw height, ring body width
RO, RI = D.outer_diameter / 2, D.inner_diameter / 2

# ring: (axis, body it is splined to, partner, station of the partner's claw base,
#        +1 if the partner lies behind the ring)
RINGS = {
    "68_G": (UPPER, "OUT", "U8", s78 + 78, -1),
    "68_B": (UPPER, "OUT", "U6", s78 + 78 + RING + 2 * CLAW + S.shift_travel, 1),
    "46": (UPPER, "U4", "U6", s56 + 46, -1),
    "24": (UPPER, "U2", "U4", s34 + 40, -1),
    "35": (LOWER, "L5", "L3", s34 - 35, 1),
    "13": (LOWER, "L3", "L1", s12 - 37, 1),
    "V": (LOWER, "L7", "L5", s56 - 49, 1),
    "R": (REVERSE, "R10", "R9", s56 - 54, 1),
}


def ring_station(name: str) -> float:
    """Centre of the ring when it is engaged with its partner."""
    _, _, _, base, side = RINGS[name]
    return base - side * (CLAW + RING / 2)


def gear_claws(s_base: float, side: int):
    """Claws of a gear hub, standing on the plane s_base and pointing to +s
    (side = 1) or -s, in a frame whose Z runs along s."""
    r = claw_ring(RO, RI, 6, int(D.claws), CLAW, faces=(1,), phase=180.0 / D.claws)
    m = Pos(0, 0, s_base - 3) if side > 0 else Pos(0, 0, s_base + 3) * Rot(180, 0, 0)
    return m * r


# --------------------------------------------------------------------------
# parts. Shaft parts are drawn along s (local Z = backwards from the apex)
# --------------------------------------------------------------------------
def stack(*segs):
    """Turned body from contiguous segments: s0, r1, s1, r2, s2, ... """
    pts = [(0, segs[0])]
    s = segs[0]
    for r, s1 in zip(segs[1::2], segs[2::2]):
        pts += [(r, s), (r, s1)]
        s = s1
    pts.append((0, s))
    return rev(*pts)


def _teeth(i, s):
    # toothed bodies are defined for Z = +X; turned about Y they run along s
    return Pos(0, 0, s) * Rot(0, 180, 0) * toothed_disc(W[i])


def _recess(i, s, r_in, web, rim=9.0, lightening=0):
    """Turned recesses on both faces of wheel i, and holes in the web."""
    r_out, h = W[i].r_root - rim, W[i].width / 2
    out = tube(r_out, r_in, s - h - 2, s - web / 2) + tube(r_out, r_in, s + web / 2, s + h + 2)
    if lightening:
        out += holes((r_out + r_in) / 2, lightening, 0.6 * (r_out - r_in), s - h, s + h, phase=11)
    return out


def output_shaft():
    r = size(B.output)[0] / 2
    base = RINGS["68_G"][3]
    end = base + RING + 2 * CLAW + S.shift_travel - 5
    s = st.pinion16_teeth() + stack(100, r, s78 - 80, 36, base + 5, RI, end)
    return s - rod(17.6, base + 28, end + 1)


def rad8():
    base = RINGS["68_G"][3]
    r = size(B.rad8)[0] / 2
    s = _teeth(8, s78) + stack(s78 - 74, r, s78 - 42, 63, s78 + 35, r, base - 1, RO, base)
    s += gear_claws(base, 1)
    s -= _recess(8, s78, 63.5, 20, 14, 6)
    return s - rod(38, s78 - 80, base + 20)


def rad6():
    b0, b1 = RINGS["68_B"][3], RINGS["46"][3]
    s = _teeth(6, s56) + stack(b0 - 34, 17, b0, RO, b0 + 6, 42, b1 - 6, RO, b1)
    s += gear_claws(b0, -1) + gear_claws(b1, 1)
    return s - rod(17.6, s56 - 5, b1 + 20)


def rad4():
    b = RINGS["24"][3]
    front = ring_station("46") - RING / 2 - 1
    s = _teeth(4, s34) + stack(s56 + 5, 17, front, RI, s34 - 12, 42, b - 6, RO, b) + gear_claws(b, 1)
    s -= _recess(4, s34, 46, 10, 9, 6)
    return s - tube(RI - 9, 26, front - 1, s34 - 8) - rod(17.6, s34 - 4, b + 20)


def rad2():
    front = ring_station("24") - RING / 2 - 1
    rb = size(B.rad2)[0] / 2
    s = _teeth(2, s12) + stack(s34 + 5, 17, front, RI, s12 - 16, rb + 12, s12 + 24, rb, s12 + 62, size(B.brake1)[0] / 2, s_rear - 9)
    s -= _recess(2, s12, rb + 13, 11, 9, 6)
    return s - rod(10, s12 - 10, s_rear) - tube(RI - 9, 26, front - 1, s12 - 16)


def rad7():
    r = size(B.rad7)[0] / 2
    b = RINGS["V"][3]
    s = _teeth(7, s78) + stack(s78 - 74, r, s78 + 75, r + 5, s78 + 80, RI, b - 12, 26, s56 + 4)
    return s - rod(15, s78 - 80, s56 + 10)


def rad5():
    b, rear = RINGS["V"][3], ring_station("35") + RING / 2 + 1
    s = _teeth(5, s56) + stack(b, RO, b + 6, 46, s56 + 14, RI, rear, 26, s34 + 2) + gear_claws(b, -1)
    s -= _recess(5, s56, 50, 18, 11, 6)
    return s - rod(27, b - 20, s56 + 6) - rod(15, s56, s34 + 10)


def rad3():
    b, rear = RINGS["35"][3], ring_station("13") + RING / 2 + 1
    rd = W[3].r_root - 4
    s = _teeth(3, s34) + stack(b, RO, b + 6, 46, s34 + 12, rd, s34 + 20, RI, rear, 26, s12 + 2)  # disc: brake II
    s += gear_claws(b, -1)
    return s - rod(27, b - 20, s34 + 6) - rod(15, s34, s12 + 10)


def rad1():
    b = RINGS["13"][3]
    rb = size(B.rad1)[0] / 2
    s = _teeth(1, s12) + stack(b, RO, b + 6, 42, s12 + 24, rb, s12 + 64, 35, s_cl + 60) + gear_claws(b, -1)
    return s - rod(27, b - 20, s12 + 6) - rod(15, s12, s_cl + 70)


def clutch_hub():
    """Lamellentraeger with the fixed end disc."""
    ri = MC.plate_inner / 2
    s = Pos(0, 0, s_cl) * Rot(0, 180, 0) * toothed_disc(Gear(48, 2 * (ri - 1) / 50, 96))
    s -= rev((36, 0), (36, s_cl - 60), (60, s_cl - 60), (60, s_cl - 8), (36, s_cl - 8), (36, s_cl + 20),
             (70, s_cl + 24), (70, s_cl + 60), (0, s_cl + 60), (0, 0))
    return s + tube(MC.plate_outer / 2, ri - 8, s_cl - 58, s_cl - 46)


def clutch_drum():
    """Aussentrommel, driven by the engine through the input shaft."""
    r = MC.drum_diameter / 2
    s = tube(r, r - 5, s_cl - 62, s_cl + 74) + tube(r, 27, s_cl + 66, s_cl + 74)
    return s - holes(0.72 * r, 8, 26, s_cl + 60, s_cl + 80)


def input_shaft():
    s = stack(s_cl + 74, 30, s_b1 - 10, 32.5, s_ac + 12, AC_BELL.r - 18, s_ac + 14, AC_BELL.r - 18.5, s_ac + 26,
              32.4, s_end - PF.flange_thickness)
    s += Pos(0, 0, s_b1) * toothed_disc(BR_IN)
    return s - rod(15, s_cl, s_end + 1)


def input_flange():
    """Takes the flange of the propeller shaft (params/propshaft.yaml)."""
    s = tube(PF.flange_radius, 13.5, s_end - PF.flange_thickness, s_end) + tube(46, 32.5, s_end - 60, s_end - 7)
    return s - holes(PF.bolt_circle, int(PF.bolts), PF.bolt_diameter + 1, s_end - 14, s_end + 2, 180 / PF.bolts)


def turret_drive_gear():
    return bored_gear(TO_IN, 32.45, 44, (-TO.width / 2 - 10, TO.width / 2 + 10))


def turret_output_shaft():
    """Shaft with its gear and the flange of the turret drive, drawn along s; gear plane at 0."""
    r, f = size(TO.bearing)[0] / 2, s_tf - s_to
    s = bored_gear(TO_OUT, r, 28, (-TO.width / 2 - 8, TO.width / 2 + 8), web=9, rim=6)
    s += rod(r, s_to_bearings[0] - 10 - s_to, f - 4) + tube(28, 0, f - 24, f - 2)
    s += tube(AF.flange_radius, 0, f - AF.flange_thickness, f)
    return s - holes(AF.bolt_circle, int(AF.bolts), AF.bolt_diameter + 0.6, f - 10, f + 2, degrees(_turret_phase()) - 180 / AF.bolts)


def _turret_phase() -> float:
    """Angle at which the driven gear meshes; the holes of the flange stay at 45 deg to the vertical."""
    return mesh_phase(atan2(TURRET_OUT[1] - LOWER[1], TURRET_OUT[0] - LOWER[0]), 0.0, TO_IN, TO_OUT)


def pressure_plate():
    return tube(MC.plate_outer / 2, MC.plate_inner / 2 + 1, 0, 14) - holes(100, int(MC.springs), 18, 6, 20)


def spring():
    return tube(8, 5.5, 0, 30)


def plate(lined: bool):
    ro, ri = MC.plate_outer / 2, MC.plate_inner / 2
    if lined:
        s = tube(ro + 4, ri + 3, -1.5, 1.5)
        return s - holes(ro + 6, 48, 6, -3, 3)
    return tube(ro, ri, -3, 3)


def brake1_cone():
    r = BR_BELL.r
    rb = size(B.brake1)[0] / 2
    return rev((rb, -30), (34, -30), (34, -26), (r - 13, -30), (r - 13, -12), (r - 18, -12), (r - 18, -24),
               (34, -19), (34, -12), (rb, -12))


def brake1_bell():
    """Friction bell with a gear rim, turned backwards by the input shaft."""
    r = BR_BELL.r
    return toothed_disc(BR_BELL) + tube(r - 6, 0, -34, 2) - rev(
        (0, -9), (r - 12, -9), (r - 12, -40), (0, -40)) - rev(
        (0, 8), (0, -3), (r - 12, -3), (r - 12, 8)) - rod(36, -40, 20)


def accel_bell():
    r = AC_BELL.r
    s = bored_gear(AC_BELL, r - 12)
    s += tube(r - 11, 34, -5, 1)
    return s + tube(r - 6, r - 16.5, 0, 28)


def accel_gear():
    return bored_gear(AC_GEAR, size(B.brake1)[0] / 2, 35, (-8, 8), web=6, rim=7)


def rad10():
    r, b = size(B.reverse)[0] / 2, RINGS["R"][3]
    s = Pos(0, 0, s78) * toothed_disc(W[10])              # spur: no need to turn it
    s += stack(s78 - 90, 24, s78 - 72, r, s78 + 75, r + 5, s78 + 79, RI, b - 12, 16, s56 + 20)
    return s + rev((0, s78 - 106), (48, s78 - 106), (40, s78 - 84), (0, s78 - 84))   # cone of brake III


def rad9():
    b, r = RINGS["R"][3], size(B.reverse)[0] / 2
    s = _teeth(9, s56) + stack(b, RO, b + 6, 42, s56 + 20, r, s56 + 62) + gear_claws(b, -1)
    s -= _recess(9, s56, 43, 14, 9)
    return s - rod(17, b - 20, s56 + 24)


def dog_ring(two_sided: bool, side: int = 1):
    faces = (-1, 1) if two_sided else (side,)
    return claw_ring(RO, RI + 0.2, RING, int(D.claws), CLAW, faces=faces)


def case():
    """Gearbox case, drawn along s; local x = Z, y = Y (see to_case)."""
    t = C.wall
    z0, z1 = LOWER[1] - C.bottom, C.top
    y0, y1 = -C.right, C.left
    s0, s1 = APEX, s_rear

    def block(g, a, b):
        return Pos((z0 + z1) / 2, (y0 + y1) / 2, a) * extrude(
            _round_rect(z1 - z0 + 2 * g, y1 - y0 + 2 * g, 28 + g), amount=b - a)

    def bore(axis, r, a, b):
        return Pos(axis[1], axis[0], 0) * rod(r, a, b)

    c0, c1 = s_cl - 88, s_cl + 86
    # the bulge round the clutch slopes into the case at both ends; the same wall inside
    c = C.clutch_slope

    def bulge(r, a, b, c):
        return Pos(LOWER[1], LOWER[0], 0) * rev(
            (0, a), (r - c, a), (r, a + c), (r, b - c), (r - c, b), (0, b))

    s = block(0, s0, s1) + bulge(C.clutch_radius, c0, c1, c)
    s -= block(-t, s0 + 14, s1 - 12) + bulge(C.clutch_radius - t, c0 + t, c1 - t, c - t * (2 - 2 ** 0.5))
    s += block(14, s0, s0 + 13)                                   # mounting flange
    r8, r7, r10 = (size(getattr(B, k))[1] / 2 for k in ("rad8", "rad7", "reverse"))
    webs = [(s78 - 58, 13, [(UPPER, r8), (LOWER, r7), (REVERSE, r10)]),
            (s78 + 57, 13, [(UPPER, r8), (LOWER, r7), (REVERSE, r10)]),
            (s56 + 48, 11, [(UPPER, RO + 6), (LOWER, RO + 6), (REVERSE, r10)]),
            (s12 + 43, 13, [(UPPER, size(B.rad2)[1] / 2), (LOWER, size(B.rad1)[1] / 2)])]
    for sc, w, bores in webs:
        p = block(-t + 1, sc - w / 2, sc + w / 2)
        for axis, r in bores:
            p -= bore(axis, r, sc - w, sc + w)
        s += p
    # output bearing bush in the front wall
    ro = size(B.output)[1] / 2
    s += bore(UPPER, ro + 11, s0 - 42, s0 + 126)
    s -= bore(UPPER, ro, s0 - 50, s0 + 127)
    s -= bore(LOWER, 26, s0 - 1, s0 + 20)
    s -= bore(REVERSE, 62, s0 + 12, s0 + 20)
    # rear bearings, cover over the input shaft
    s += bore(LOWER, 118, s1 - 2, s_end - 66)
    # turret output: two bearings with the gear between them
    rt, rb, (b0, b1), w = TO_OUT.r_tip + 3, size(TO.bearing)[1] / 2, s_to_bearings, size(TO.bearing)[2] / 2
    f0, f1 = s_to - TO.width / 2 - 14, s_to + TO.width / 2 + 14
    s += bore(TURRET_OUT, rb + t, s1 - 2, f0 + 1) + bore(TURRET_OUT, rt + 7, f0 - 7, f1 + 7) + bore(TURRET_OUT, rb + t, f1, b1 + w + 8)
    s -= bore(LOWER, 106, s1 - 13, s_end - 78)
    s -= bore(TURRET_OUT, rt, f0, f1) + bore(TURRET_OUT, rb, s1 + 1, b1 + w) + bore(TURRET_OUT, 30, f0, b1 + w + 9)
    s += bore(LOWER, 72, s1 + 4, s1 + 27) + (bore(LOWER, 110, s1 + 8, s1 + 18))
    s -= bore(LOWER, 60, s1 - 13, s1 + 28) + bore(LOWER, 48, s1, s_end)
    s += bore(UPPER, 62, s1 - 26, s1 - 5)
    s -= bore(UPPER, 50, s1 - 31, s1 - 7)
    return s


def _round_rect(a, b, r):
    return RectangleRounded(a, b, r)


def assembly() -> Assembly:
    a = Assembly()

    def along(axis, angle=0.0):
        """Frame of a part drawn along s: Z backwards, X towards `angle` in (Y, Z)."""
        return axis_x(0, axis[0], axis[1], angle) @ _turn()

    def at(axis, s, angle=0.0):
        return axis_x(-s, axis[0], axis[1], angle)

    def direction(p, q):
        return atan2(q[1] - p[1], q[0] - p[0])

    for b, ax in (("IN", LOWER), ("L1", LOWER), ("L3", LOWER), ("L5", LOWER), ("L7", LOWER), ("ACC", LOWER),
                  ("U2", UPPER), ("U4", UPPER), ("U6", UPPER), ("U8", UPPER), ("OUT", UPPER), ("BRK", UPPER),
                  ("R9", REVERSE), ("R10", REVERSE), ("IDL", IDLER), ("TUR", TURRET_OUT)):
        a.axis(b, (0, ax[0], ax[1]), (1, 0, 0))

    ph = {i: 0.0 for i in (1, 3, 5, 7)}
    up = direction(LOWER, UPPER)
    for lo, hi in ((1, 2), (3, 4), (5, 6), (7, 8)):
        ph[hi] = mesh_phase(up, 0.0, W[lo], W[hi])
    ph[9] = mesh_phase(direction(LOWER, REVERSE), 0.0, W[5], W[9])
    ph[10] = mesh_phase(direction(UPPER, REVERSE), ph[8], W[8], W[10])
    shapes = {1: rad1, 2: rad2, 3: rad3, 4: rad4, 5: rad5, 6: rad6, 7: rad7, 8: rad8, 9: rad9, 10: rad10}
    for i, f in shapes.items():
        a.part(f"ol_rad{i}", f())
        ax = LOWER if i in (1, 3, 5, 7) else REVERSE if i > 8 else UPPER
        body = ("L" if ax is LOWER else "U" if ax is UPPER else "R") + str(i)
        # along() turns local X to -angle; the turned teeth of _teeth() undo that, gear 10 has none
        off = pi if i == 10 else 0.0
        a.put(f"rad{i}", f"ol_rad{i}", along(ax, ph[i] + off), body)
    a.part("ol_output_shaft", output_shaft())
    # the pinion tooth space has to face the wheel on the left (+Y)
    a.put("output_shaft", "ol_output_shaft", along(UPPER, 0.0), "OUT")
    a.part("ol_dog_double", dog_ring(True))
    a.part("ol_dog_ring", dog_ring(False))
    for name, (ax, body, partner, base, side) in RINGS.items():
        if name == "68_B":
            continue
        s = ring_station(name) - side * (S.shift_travel / 2 if name == "68_G" else S.shift_travel)
        if name == "68_G":
            a.put("dog_68", "ol_dog_double", at(ax, s), body)
        else:                                           # claws point to the partner
            m = at(ax, s) if side < 0 else along(ax) @ _shift(s)
            a.put(f"dog_{name}", "ol_dog_ring", m, body)

    # ---- clutch, input, synchronising cones ------------------------------
    for n, f, b in (("clutch_hub", clutch_hub, "L1"), ("clutch_drum", clutch_drum, "IN"),
                    ("input_shaft", input_shaft, "IN"), ("input_flange", input_flange, "IN")):
        a.part("ol_" + n, f())
        a.put(n, "ol_" + n, along(LOWER), b)
    a.part("ol_steer_shaft", rod(13, APEX - 4, s_end))
    a.put("steer_shaft", "ol_steer_shaft", along(LOWER), "IN")
    a.part("ol_plate_lined", plate(True), "lining")
    a.part("ol_plate_steel", plate(False))
    a.part("ol_pressure_plate", pressure_plate())
    a.part("ol_spring", spring())
    s = s_cl - 45.9
    for i in range(int(MC.lined_plates + MC.steel_plates)):
        lined = i % 2 == 0
        w = 3.0 if lined else 6.0
        a.put(f"clutch_plate_{i + 1}", "ol_plate_lined" if lined else "ol_plate_steel",
              along(LOWER) @ _shift(s + w / 2), "IN" if lined else "L1")
        s += w + 0.1
    a.put("pressure_plate", "ol_pressure_plate", along(LOWER) @ _shift(s), "L1")
    for k in range(int(MC.springs)):
        th = 2 * pi * k / MC.springs
        a.put(f"clutch_spring_{k + 1}", "ol_spring",
              along(LOWER) @ _shift(s + 6.5, 100 * cos(th), 100 * sin(th)), "L1")
    a.part("ol_brake1_cone", brake1_cone())
    a.part("ol_brake1_bell", brake1_bell())
    a.part("ol_brake1_idler", bored_gear(BR_IDLER, 12))
    a.part("ol_accel_bell", accel_bell())
    a.part("ol_accel_gear", accel_gear())
    a.put("brake1_cone", "ol_brake1_cone", along(UPPER) @ _shift(s_b1), "U2")
    p_i = mesh_phase(direction(LOWER, IDLER), pi, BR_IN, BR_IDLER)
    p_b = mesh_phase(direction(IDLER, UPPER), p_i, BR_IDLER, BR_BELL)
    a.put("brake1_idler", "ol_brake1_idler", at(IDLER, s_b1, p_i), "IDL")
    a.put("brake1_bell", "ol_brake1_bell", along(UPPER, p_b + pi) @ _shift(s_b1), "BRK")
    a.put("accel_bell", "ol_accel_bell", along(LOWER) @ _shift(s_ac), "ACC")
    a.put("accel_gear", "ol_accel_gear",
          along(UPPER, mesh_phase(up, pi, AC_BELL, AC_GEAR) + pi) @ _shift(s_ac), "U2")

    # ---- output for the turret drive -------------------------------------
    a.part("ol_turret_drive_gear", turret_drive_gear())
    a.part("ol_turret_output_shaft", turret_output_shaft())
    a.put("turret_drive_gear", "ol_turret_drive_gear", at(LOWER, s_to), "IN")
    a.put("turret_output_shaft", "ol_turret_output_shaft", along(TURRET_OUT, _turret_phase() + pi) @ _shift(s_to), "TUR")

    # ---- bearings and case -----------------------------------------------
    seats = [("output", UPPER, APEX - 24), ("output", UPPER, APEX + 106),
             ("rad8", UPPER, s78 - 58), ("rad8", UPPER, s78 + 57), ("rad7", LOWER, s78 - 58),
             ("rad7", LOWER, s78 + 56), ("reverse", REVERSE, s78 - 58), ("reverse", REVERSE, s78 + 57),
             ("reverse", REVERSE, s56 + 48), ("rad1", LOWER, s12 + 43), ("rad2", UPPER, s12 + 43),
             ("brake1", UPPER, s_rear - 20), ("reverse", LOWER, s_rear + 15.5)]
    a.part("bearing_" + TO.bearing, bearing(TO.bearing))
    for k, x in enumerate(s_to_bearings):
        a.put(f"bearing_turret_{k}", "bearing_" + TO.bearing, at(TURRET_OUT, x))
    for n, (key, ax, s) in enumerate(seats):
        text = getattr(B, key)
        if "bearing_" + text not in a.parts:
            a.part("bearing_" + text, bearing(text))
        a.put(f"bearing_{key}_{n}", "bearing_" + text, at(ax, s))
    a.part("ol_case", case(), "cast", housing=True)
    # case is drawn with local x = Z, y = Y, z = s (backwards): right-handed
    a.put("gearbox_case", "ol_case", frame((0, 0, 0), (0, 0, 1), (0, 1, 0), (-1, 0, 0)))
    return a


def _turn():
    return rot_y(180)


def _shift(s, x=0.0, y=0.0):
    return translate(x, y, s)


# --------------------------------------------------------------------------
# shift positions
# --------------------------------------------------------------------------
# state of the three hydraulic cylinders per gear (D 656/21 p.66)
GEARS = {1: "GGG", 2: "GBG", 3: "BGG", 4: "BBG", 5: "GGB", 6: "GBB", 7: "BGB", 8: "BBB"}


def joined(gear: int, reverse: bool = False) -> list[tuple[str, str]]:
    """Pairs of bodies locked together. The cylinders 1 and 2 select the ratio
    into gear 5/6; the hand lever locks L5 to shaft 7 (V) or R9 to shaft 10 (R)."""
    c1, c2, c3 = GEARS[gear]
    out = [("U2", "U4") if c1 == "G" else ("L1", "L3"), ("U4", "U6") if c2 == "G" else ("L3", "L5"),
           ("OUT", "U8") if c3 == "G" else ("OUT", "U6")]
    out.append(("R9", "R10") if reverse else ("L5", "L7"))
    return out
