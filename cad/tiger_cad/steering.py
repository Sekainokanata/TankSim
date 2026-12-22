"""Steering unit Henschel L 600 C, disc brakes and the shafts to the final drives.

Local frame: vehicle directions (X forward, Y left, Z up) with the origin on
the main shaft (Hauptwelle) at the vehicle centre line. Tooth data from the
gear diagram HSK J 3008 (D 656/21, Abb. 72).

Rotating bodies
  main       Hauptwelle with bevel wheel 17 and both planetary ring gears
  out_L/R    planet carriers = outputs to the final drives
  sun_L/R    sun 24 with its large spur gear 116 / 101
  support    Stuetzwelle ("Nullwelle"): 30 + 67 left, 26 + 56 right, stands still
             when driving straight ahead
  clutch     Kupplungswelle (steering shaft) with the hubs of all four clutches
  cl_61, cl_51   gears with the drums of the steering clutches (right / left turn)
  cl_65, cl_100  gears with the drums of the small / large radius clutch
  counter    Vorgelegewelle 71 + 36 around the Stuetzwelle
  bevel      Kegelradwelle 49 + 53, driven at engine speed by
  steer_in   Lenkantriebswelle with bevel pinion 27
"""
from __future__ import annotations

from math import atan2, cos, pi, sin

from build123d import Box, Circle, Cylinder, Plane, Pos, Rot, extrude, make_hull

from .drive_gears import Bevel, Gear, bevel_gear, mesh_phase, ring_gear, third_axis, toothed_disc
from .layout import rot_y, rot_z, translate
from .params import load
from .shapes import (Assembly, axis_x, axis_y, bearing, bolts, bored_gear, holes, rev, rod, size,
                     tube)

P = load("steering_l600c")
MB, PL, ST, RT, DB, L, CL, B, BR, H = (P[k] for k in (
    "main_bevel", "planetary", "support_train", "radius_train", "drive_bevel", "layout",
    "clutch", "bearings", "brake", "housing"))
LOWER_SHAFT = 181.5            # gearbox lower axis below the upper one, checked in drivetrain.py


def spur(z, width=None):
    return Gear(int(z), ST.module, width or ST.width)


def helical(z, hand):
    return Gear(int(z), ST.helical_module, ST.helical_width, hand * ST.helix,
                m_n=ST.helical_normal_module)


def radius(z):
    return Gear(int(z), RT.module, RT.width)


G116, G101 = spur(ST.sun_gear_left), spur(ST.sun_gear_right)
G30, G26, IDLER_A = spur(ST.pinion_left), spur(ST.pinion_right), spur(ST.idler)
G61, G67 = helical(ST.clutch_left, 1), helical(ST.gear_left, -1)
G51, IDLER_B, G56 = helical(ST.clutch_right, 1), helical(ST.helical_idler, -1), helical(ST.gear_right, 1)
G53, G71, G36 = radius(RT.bevel_gear), radius(RT.countershaft_big), radius(RT.countershaft_small)
G65, G100 = radius(RT.clutch_small_radius), radius(RT.clutch_large_radius)
SUN = Gear(int(PL.sun), PL.module, PL.width)
PLANET = Gear(int(PL.planet), PL.module, PL.width - 2)
RING = Gear(int(PL.ring), PL.module, PL.width, internal=True)
WHEEL17 = Bevel(int(MB.gear_teeth), int(MB.pinion_teeth), MB.module, MB.width, MB.normal_module, MB.spiral)
PINION16 = Bevel(int(MB.pinion_teeth), int(MB.gear_teeth), MB.module, MB.width, MB.normal_module, -MB.spiral)
WHEEL49 = Bevel(int(DB.gear_teeth), int(DB.pinion_teeth), DB.module, DB.width, DB.module, relief=0.03)
PINION27 = Bevel(int(DB.pinion_teeth), int(DB.gear_teeth), DB.module, DB.width, DB.module, relief=0.03)

# shaft axes as (z, x), the transverse plane of all Y shafts
MAIN = (0.0, 0.0)
BEVEL = (-LOWER_SHAFT, L.bevel_shaft_x)
SUPPORT = third_axis(MAIN, BEVEL, G116.r + G30.r, G53.r + G71.r, -1)
CLUTCH = third_axis(SUPPORT, MAIN, G65.r + G71.r, L.main_to_clutch, 1)
IDLER_A_AXIS = third_axis(SUPPORT, MAIN, G26.r + IDLER_A.r, G101.r + IDLER_A.r, -1)
IDLER_B_AXIS = third_axis(SUPPORT, CLUTCH, G56.r + IDLER_B.r, G51.r + IDLER_B.r, -1)


def direction(p, q) -> float:
    return atan2(q[1] - p[1], q[0] - p[0])


# --------------------------------------------------------------------------
# parts (axis = local Z)
# --------------------------------------------------------------------------
def main_shaft():
    """Hauptwelle with the bells that hold the ring gears."""
    r, ro = size(B.main)[0] / 2, 147
    y = L.y_planets - PL.width / 2
    bell = [(r, 178), (58, 184), (120, y - 30), (ro, y - 26), (ro, y), (ro - 12, y), (ro - 12, y - 17),
            (36, y - 17)]
    s = rev((36, 0), (r, 0), *bell)
    return s + rev((36, 0), (r, 0), *bell).mirror(Plane.XY)


def wheel17():
    r = size(B.main)[0] / 2
    h = WHEEL17.heel_z
    s = bevel_gear(WHEEL17) + rev((r, h - 34), (67.5, h - 30), (95.5, h - 0.5), (100, h + 0.5), (100, h + 12), (r, h + 16))
    return s - rod(r, 0, 200)


def pinion16_teeth():
    """Teeth and back of the main bevel pinion; its shaft belongs to the gearbox."""
    h = PINION16.heel_z
    return bevel_gear(PINION16) + rev((0, h - 32), (65, h - 30), (90, h - 0.5), (94, h + 0.5), (94, h + 12), (0, h + 12))


def carrier():
    """Flanschwelle with planet pins; z = 0 at the planet centre, +Z outwards."""
    y = PL.width / 2
    s = rev((0, -y - 14), (112, -y - 14), (112, -y - 1.5), (36, -y - 1.5), (28, -y - 1),
            (28, 176), (0, 176))
    for k in range(int(PL.planets)):
        a = 2 * pi * k / PL.planets
        s += Pos(2 * SUN.r * cos(a), 2 * SUN.r * sin(a), 0) * rod(16, -y - 10, y + 2)
    return s


def output_flange():
    return tube(75, 28, -8, 8) + tube(46, 28, -34, 0) - holes(60, 6, 14, -10, 10)


def sun():
    s = toothed_disc(SUN)
    s += rod(35, 15, 100)
    return s - rod(30, -30, 110)


def clutch_drum():
    r = CL.drum_diameter / 2
    w = CL.drum_width / 2
    s = tube(r, r - 4, -w, w) + tube(r, 45, -w, -w + 4)
    return s - holes(0.8 * r, 6, 14, -w - 1, -w + 6)


def clutch_hub():
    """Lamellentraeger: splined hub with the fixed end disc of the plate pack."""
    r_i = CL.plate_inner / 2
    s = Pos(0, 0, 4) * toothed_disc(Gear(48, 2 * (r_i - 1) / 50, 36))
    s += rod(CL.plate_outer / 2, -23, -14)
    s -= tube(r_i - 12, 40, 0, 30)
    return s - rod(size(B.clutch_shaft)[0] / 2, -40, 40)


def plate_steel():
    return tube(CL.plate_outer / 2, CL.plate_inner / 2, -2.25, 2.25)


def plate_lined():
    s = tube(CL.plate_outer / 2 + 1.5, CL.plate_inner / 2 + 2, -1.75, 1.75)
    return s - holes(CL.plate_outer / 2 + 3, 36, 5, -3, 3)


def pressure_ring():
    r_p = CL.piston_diameter / 2
    return rev((r_p + 0.5, 0), (118, 0), (118, 7), (r_p + 8, 13), (r_p + 0.5, 13))


def piston():
    r_p = CL.piston_diameter / 2
    r_b = size(B.release)[0] / 2
    return rev((r_b - 8, 8), (r_p, 0), (r_p, 9), (r_b, 14), (r_b, 42), (r_b - 8, 42))


def support_side(left: bool):
    """Half of the Stuetzwelle: spur pinion and shaft (the helical gear is keyed on)."""
    g = G30 if left else G26
    s = toothed_disc(g)
    r = size(B.support)[0] / 2
    s += rod(r, -56, 0) + rod(26, -27, 0) + rod(20, 0, 58) + rod(24, 0, 19)
    return s - rod(13.2, -60, 60)


def countershaft():
    r = size(B.countershaft)[0] / 2
    y = L.y_radius_gears
    return tube(r, 15, -y - 22, y + 22)


def clutch_shaft():
    r = size(B.clutch_shaft)[0] / 2
    return rod(r, -L.y_outer_clutch - 70, L.y_outer_clutch + 70) - rod(6, -500, 500)


def bevel_shaft():
    return rod(size(B.bevel_shaft)[0] / 2, -122, 176)


def wheel49():
    h = WHEEL49.heel_z
    r = size(B.bevel_shaft)[0] / 2
    s = bevel_gear(WHEEL49) + rev((r, h - 12), (50, h - 11), (74, h - 0.5), (74, h + 7), (34, h + 9),
                                  (34, h + 22), (r, h + 22))
    return s - rod(r, 0, 100)


def pinion27():
    """Lenkantriebswelle: bevel pinion and shaft up to the gearbox flange."""
    h = PINION27.heel_z
    r = size(B.bevel_pinion)[0] / 2
    end = L.bevel_shaft_x + 172
    return bevel_gear(PINION27) + rev((0, h - 20), (24, h - 19), (40, h - 0.5), (40, h + 5), (28, h + 8),
                                      (28, h + 12), (r, h + 12), (r, end), (0, end))


def pinion27_sleeve():
    """Flanged bush with the bearings of the bevel pinion."""
    h, D, b = PINION27.heel_z, *size(B.bevel_pinion)[1:]
    end = L.bevel_shaft_x + 177
    s = tube(D / 2 + 9, D / 2, h + 13, end) + tube(D / 2 + 9, 28, h + 40, h + 56)
    return s + tube(D / 2 + 24, D / 2, end - 12, end)


def brake_rotor():
    """Argus FB 650.4: ribbed rotating case with the friction faces inside."""
    r, w, gap = BR.diameter / 2, BR.case_width / 2, BR.lining_gap / 2 + 0.4
    t = BR.disc_thickness
    s = tube(r - 12, r - 22, -gap - t, gap + t)
    s += tube(r - 12, 100, gap, gap + t) + tube(r - 12, 100, -gap - t, -gap)
    ribs = 40
    rib = Box(r - 118, 5, w - gap - t)
    for k in range(ribs):
        for side in (-1, 1):
            s += Rot(0, 0, 360 * k / ribs) * Pos((r + 112) / 2, 0, side * (w + gap + t) / 2) * rib
    s += rev((36, -w), (100.5, -gap - t), (100.5, -gap), (53, -gap), (53, 214), (36, 214))
    return s


def brake_stator():
    """Lined discs inside the case and the bracket to the hull side."""
    gap, w = BR.lining_gap / 2, BR.case_width / 2
    r = BR.diameter / 2 - 26
    s = tube(r, 118, gap - 8, gap) + tube(r, 118, -gap, -gap + 8)
    s += tube(r - 30, 118, -gap + 8, gap - 8) - tube(r - 40, 128, -gap + 14, gap - 14)
    s += tube(118.5, 62, -8, 8) + tube(74, 62, 0, w + 10)
    return s


def half_shaft():
    """Lenkgetriebewelle: shaft with a tooth coupling at each end; z = 0 at the steering unit."""
    length = BR.y - BR.case_width / 2 - 8 - (L.y_output_flange + 8)
    s = rod(24, 20, length - 20)
    for z, d in ((0, 1), (length, -1)):
        lo, hi = sorted((z, z + d * 58))
        s += tube(62, 52, lo, hi) + Pos(0, 0, (lo + hi) / 2) * toothed_disc(Gear(30, 3.2, 22))
        flo, fhi = sorted((z, z + d * 14))
        s += tube(75, 52, flo, fhi)
    return s


def brake_coupling_flange():
    return tube(75, 0, 0, 8) + rod(35.5, 0, 90)


def _plate(y: float, w: float, grow: float = 0.0):
    """Slab across Y with the outline of the housing: hull of circles round the shafts."""
    circles = [(MAIN, 186), (SUPPORT, 104), (CLUTCH, 142), (BEVEL, 100), (IDLER_A_AXIS, 78),
               ((-LOWER_SHAFT - 20, -110), 70)]          # the last one: foot of the gearbox flange
    edges = []
    for (z, x), r in circles:
        edges += (Pos(z, x) * Circle(r + grow)).edges()
    return Pos(0, 0, y - w / 2) * extrude(make_hull(edges), amount=w)


def _bore(axis, r, y0, y1):
    return Pos(axis[0], axis[1], 0) * rod(r, y0, y1)


def housing():
    """Case in the frame of the Y shafts (local x = Z, y = X, z = Y)."""
    t = H.wall
    y_in, y_c = 352, L.y_outer_clutch + 72
    s = _plate(0, 2 * (y_in + t), t) - _plate(0, 2 * y_in)
    # the clutch shaft is longer than the case is wide
    s += _bore(CLUTCH, 142 + t, -y_c - t, y_c + t) - _bore(CLUTCH, 142, -y_c, y_c)
    s -= _bore(CLUTCH, 141, -y_c, y_c) & _plate(0, 2 * y_c)
    s -= _plate(0, 2 * y_in)
    for side in (-1, 1):
        def web(y, w, bores):
            p = _plate(side * y, w)
            for axis, r in bores:
                p -= _bore(axis, r, side * y - w, side * y + w)
            return p
        s += web(98, 13, [(MAIN, 134), (SUPPORT, 50), (BEVEL, 50), (CLUTCH, 55)])
        s += web(158, 13, [(MAIN, 90), (SUPPORT, 60), (CLUTCH, 136), (BEVEL, 74)])
        s += web(250, 13, [(MAIN, 152), (SUPPORT, 50), (CLUTCH, 55)])
        s -= _bore(MAIN, size(B.carrier)[1] / 2, side * 300, side * 400) if side > 0 else \
            _bore(MAIN, size(B.carrier)[1] / 2, -400, -300)
    # flat rear face for the gearbox flange, engine speed shaft and output bevel pinion
    s -= Pos(0, -250, -61) * Box(900, 2 * (250 - 177), 470)
    s += (Pos(0, -172, -61) * Box(2 * 188, 10, 470)) & _plate(0, 2 * y_in)
    s -= Pos(0, -172, 0) * Rot(90, 0, 0) * Cylinder(125, 40)
    s -= Pos(-LOWER_SHAFT, -172, 0) * Rot(90, 0, 0) * Cylinder(size(B.bevel_pinion)[1] / 2 + 25, 60)
    return s


def assembly() -> Assembly:
    a = Assembly()
    wm = 180 / pi

    def at(axis, y, angle=0.0, flip=False):
        return axis_y(axis[1], y, axis[0], angle, flip)

    def body(name, axis, y=0.0):
        a.axis(name, (axis[1], y, axis[0]), (0, 1, 0))

    for n, ax in (("main", MAIN), ("out_L", MAIN), ("out_R", MAIN), ("sun_L", MAIN), ("sun_R", MAIN),
                  ("support", SUPPORT), ("counter", SUPPORT), ("clutch", CLUTCH), ("cl_61", CLUTCH),
                  ("cl_51", CLUTCH), ("cl_65", CLUTCH), ("cl_100", CLUTCH), ("bevel", BEVEL),
                  ("idler_a", IDLER_A_AXIS), ("idler_b", IDLER_B_AXIS)):
        body(n, ax)
    a.axis("steer_in", (0, 0, BEVEL[0]), (1, 0, 0))

    # ---- parts -----------------------------------------------------------
    a.part("st_main_shaft", main_shaft())
    a.part("st_main_bevel_gear", wheel17())
    a.part("st_ring_gear", ring_gear(RING, 294))
    a.part("st_planet", toothed_disc(PLANET) - rod(20, -30, 30))
    a.part("st_planet_bush", tube(20, 16, -19, 19), "bronze")
    a.part("st_sun", sun())
    a.part("st_carrier", carrier())
    a.part("st_output_flange", output_flange())
    a.part("st_gear_116", bored_gear(G116, 35, 48, (-16, 16), web=9, rim=9, lightening=4))
    a.part("st_gear_101", bored_gear(G101, 35, 48, (-16, 16), web=9, rim=9, lightening=4))
    a.part("st_support_left", support_side(True))
    a.part("st_support_right", support_side(False))
    a.part("st_support_shaft", rod(13, -L.y_helical - 26, L.y_helical + 26))
    a.part("st_gear_67", bored_gear(G67, 24, 36, (-12, 12), web=10, rim=8))
    a.part("st_gear_56", bored_gear(G56, 24, 36, (-12, 12), web=10, rim=8))
    a.part("st_idler_spur", bored_gear(IDLER_A, size(B.idler_a)[1] / 2))
    a.part("st_idler_helical", bored_gear(IDLER_B, size(B.idler_b)[1] / 2))
    a.part("st_countershaft", countershaft())
    r_s = size(B.countershaft)[0] / 2
    a.part("st_gear_71", bored_gear(G71, r_s, 34, (-14, 12), web=7, rim=7))
    a.part("st_gear_36", bored_gear(G36, r_s, 34, (-14, 12)))
    a.part("st_clutch_shaft", clutch_shaft())
    a.part("st_gear_65", bored_gear(G65, 45, 52, (-7.5, 12), web=9, rim=7))
    a.part("st_gear_100", bored_gear(G100, 45, 52, (-7.5, 12), web=9, rim=8))
    a.part("st_gear_61", bored_gear(G61, 45, 52, (-12, 18), web=10, rim=7))
    a.part("st_gear_51", bored_gear(G51, 45, 52, (-12, 18)))
    for n, f in (("clutch_drum", clutch_drum), ("clutch_hub", clutch_hub), ("plate_steel", plate_steel),
                 ("pressure_ring", pressure_ring), ("piston", piston)):
        a.part("st_" + n, f())
    a.part("st_plate_lined", plate_lined(), "lining")
    a.part("st_bevel_shaft", bevel_shaft())
    a.part("st_drive_bevel_gear", wheel49())
    a.part("st_gear_53", bored_gear(G53, r_s, 34, (-10, 10), web=8, rim=7))
    a.part("st_drive_bevel_pinion", pinion27())
    a.part("st_bevel_pinion_sleeve", pinion27_sleeve(), "cast")
    a.part("st_case", housing(), "cast", housing=True)
    a.part("st_brake_rotor", brake_rotor(), "cast")
    a.part("st_brake_stator", brake_stator(), "lining")
    a.part("st_half_shaft", half_shaft())
    a.part("st_brake_flange", brake_coupling_flange())
    done = {}
    for key in ("main", "carrier", "support", "countershaft", "clutch_shaft", "release", "idler_a",
                "idler_b", "bevel_shaft", "bevel_pinion"):
        text = getattr(B, key)
        if text not in done:
            done[text] = a.part("bearing_" + text, bearing(text))

    def brg(key, name, m, b="case"):
        a.put("bearing_" + name, "bearing_" + getattr(B, key), m, b)

    # ---- main shaft and planetaries --------------------------------------
    a.put("main_shaft", "st_main_shaft", at(MAIN, 0), "main")
    a.put("main_bevel_gear", "st_main_bevel_gear", at(MAIN, 0, -pi / 2 + pi / WHEEL17.z), "main")
    y_p, y_g, y_h, y_r = L.y_planets, L.y_sun_gears, L.y_helical, L.y_radius_gears
    for s, sg in (("L", 1), ("R", -1)):
        flip = sg < 0
        z_out = lambda y: at(MAIN, sg * y, 0, flip)
        brg("main", f"main_{s}", at(MAIN, sg * 158))
        a.put(f"sun_{s}", "st_sun", z_out(y_p), f"sun_{s}")
        a.put(f"carrier_{s}", "st_carrier", z_out(y_p), f"out_{s}")
        a.put(f"output_flange_{s}", "st_output_flange", z_out(L.y_output_flange), f"out_{s}")
        brg("carrier", f"carrier_{s}", at(MAIN, sg * 336))
        m0 = z_out(y_p)
        for k in range(int(PL.planets)):
            th = 2 * pi * k / PL.planets
            ph = mesh_phase(th, 0.0, SUN, PLANET)
            m = m0 @ translate(2 * SUN.r * cos(th), 2 * SUN.r * sin(th), 0)
            a.put(f"planet_{s}{k + 1}", "st_planet", m @ rot_z(ph * wm), f"planet_{s}{k + 1}")
            a.put(f"planet_bush_{s}{k + 1}", "st_planet_bush", m, f"planet_{s}{k + 1}")
            a.axis(f"planet_{s}{k + 1}", m[:3, 3], (0, 1, 0))
            if k == 0:
                ring = mesh_phase(th + pi, ph, PLANET, RING)
        a.put(f"ring_gear_{s}", "st_ring_gear", m0 @ rot_z(ring * wm), "main")

    # ---- Stuetzwelle and the gears to the suns ---------------------------
    ph30 = 0.0
    a.put("support_shaft", "st_support_shaft", at(SUPPORT, 0), "support")
    a.put("support_left", "st_support_left", at(SUPPORT, y_g, ph30), "support")
    a.put("gear_116", "st_gear_116", at(MAIN, y_g, mesh_phase(direction(SUPPORT, MAIN), ph30, G30, G116)), "sun_L")
    # flipped parts: angles in the (Z, X) plane run on, teeth are symmetric about local X
    a.put("support_right", "st_support_right", at(SUPPORT, -y_g, 0.0, True), "support")
    pa = mesh_phase(direction(SUPPORT, IDLER_A_AXIS), 0.0, G26, IDLER_A)
    a.put("idler_spur", "st_idler_spur", at(IDLER_A_AXIS, -y_g, pa), "idler_a")
    a.put("gear_101", "st_gear_101",
          at(MAIN, -y_g, mesh_phase(direction(IDLER_A_AXIS, MAIN), pa, IDLER_A, G101)), "sun_R")
    a.put("gear_67", "st_gear_67", at(SUPPORT, y_h), "support")
    a.put("gear_61", "st_gear_61", at(CLUTCH, y_h, mesh_phase(direction(SUPPORT, CLUTCH), 0.0, G67, G61)), "cl_61")
    a.put("gear_56", "st_gear_56", at(SUPPORT, -y_h, 0.0, True), "support")
    pb = mesh_phase(direction(SUPPORT, IDLER_B_AXIS), 0.0, G56, IDLER_B)
    a.put("idler_helical", "st_idler_helical", at(IDLER_B_AXIS, -y_h, pb, True), "idler_b")
    a.put("gear_51", "st_gear_51",
          at(CLUTCH, -y_h, mesh_phase(direction(IDLER_B_AXIS, CLUTCH), pb, IDLER_B, G51), True), "cl_51")
    for sg, s in ((1, "L"), (-1, "R")):
        brg("support", f"support_{s}", at(SUPPORT, sg * 250))
        brg("countershaft", f"countershaft_{s}", at(SUPPORT, sg * 98))
        brg("clutch_shaft", f"clutch_shaft_in_{s}", at(CLUTCH, sg * 98))
        brg("clutch_shaft", f"clutch_shaft_out_{s}", at(CLUTCH, sg * 256))
        brg("bevel_shaft", f"bevel_shaft_{s}", at(BEVEL, sg * 98))
    for j, dy in enumerate((-7.6, 15.6)):
        brg("idler_a", f"idler_spur_{j}", at(IDLER_A_AXIS, -y_g + dy), "idler_a")
    for j, dy in enumerate((-8.6, 8.6)):
        brg("idler_b", f"idler_helical_{j}", at(IDLER_B_AXIS, -y_h + dy), "idler_b")

    a.part("st_idler_pin_spur", rod(size(B.idler_a)[0] / 2, -30, 32))
    a.part("st_idler_pin_helical", rod(size(B.idler_b)[0] / 2, -18, 17))
    a.put("idler_pin_spur", "st_idler_pin_spur", at(IDLER_A_AXIS, -y_g))
    a.put("idler_pin_helical", "st_idler_pin_helical", at(IDLER_B_AXIS, -y_h, 0.0, True))

    # ---- engine speed input, countershaft, clutches ----------------------
    a.put("drive_bevel_pinion", "st_drive_bevel_pinion",
          axis_x(BEVEL[1], 0, BEVEL[0]) @ rot_y180(), "steer_in")
    a.put("bevel_pinion_sleeve", "st_bevel_pinion_sleeve", axis_x(BEVEL[1], 0, BEVEL[0]) @ rot_y180())
    brg("bevel_pinion", "bevel_pinion_a", axis_x(BEVEL[1] - PINION27.heel_z - 26, 0, BEVEL[0]))
    brg("bevel_pinion", "bevel_pinion_b", axis_x(BEVEL[1] - PINION27.heel_z - 70, 0, BEVEL[0]))
    a.put("bevel_shaft", "st_bevel_shaft", at(BEVEL, 0), "bevel")
    a.put("drive_bevel_gear", "st_drive_bevel_gear", at(BEVEL, 0, -pi / 2 + pi / WHEEL49.z, True), "bevel")
    a.put("gear_53", "st_gear_53", at(BEVEL, y_r), "bevel")
    a.put("countershaft", "st_countershaft", at(SUPPORT, 0), "counter")
    p71 = mesh_phase(direction(BEVEL, SUPPORT), 0.0, G53, G71)
    a.put("gear_71", "st_gear_71", at(SUPPORT, y_r, p71), "counter")
    a.put("gear_36", "st_gear_36", at(SUPPORT, -y_r, 0.0, True), "counter")
    a.put("gear_65", "st_gear_65", at(CLUTCH, y_r, mesh_phase(direction(SUPPORT, CLUTCH), p71, G71, G65)), "cl_65")
    a.put("gear_100", "st_gear_100",
          at(CLUTCH, -y_r, mesh_phase(direction(SUPPORT, CLUTCH), 0.0, G36, G100), True), "cl_100")
    a.put("clutch_shaft", "st_clutch_shaft", at(CLUTCH, 0), "clutch")
    for gear, sg, y in (("cl_65", 1, L.y_inner_clutch), ("cl_100", -1, L.y_inner_clutch),
                        ("cl_61", 1, L.y_outer_clutch), ("cl_51", -1, L.y_outer_clutch)):
        def put(part, dz, b, suffix=""):
            a.put(f"{gear}_{part}{suffix}", "st_" + part, at(CLUTCH, sg * (y + dz), 0.0, sg < 0), b)
        put("clutch_drum", 0, gear)
        put("clutch_hub", 0, "clutch")
        z, gapp = -13.9, 0.1
        for i in range(int(CL.lined_plates + CL.steel_plates)):
            lined = i % 2 == 0
            t = 3.5 if lined else 4.5
            put("plate_lined" if lined else "plate_steel", z + t / 2, gear if lined else "clutch", f"_{i + 1}")
            z += t + gapp
        put("pressure_ring", z + 0.4, "clutch")
        put("piston", z + 14, "clutch")
        brg("release", f"release_{gear}", at(CLUTCH, sg * (y + z + 14 + 28)))
    a.put("case", "st_case", at(MAIN, 0))

    # ---- shafts and brakes -----------------------------------------------
    for s, sg in (("L", 1), ("R", -1)):
        m = lambda y: at(MAIN, sg * y, 0.0, sg < 0)
        a.put(f"half_shaft_{s}", "st_half_shaft", m(L.y_output_flange + 8), f"out_{s}")
        a.put(f"brake_flange_{s}", "st_brake_flange", m(BR.y - BR.case_width / 2 - 8), f"out_{s}")
        a.put(f"brake_rotor_{s}", "st_brake_rotor", m(BR.y), f"out_{s}")
        a.put(f"brake_stator_{s}", "st_brake_stator", m(BR.y))
    return a


def rot_y180():
    return rot_y(180)
