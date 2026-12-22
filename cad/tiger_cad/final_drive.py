"""Final drive (Seitenvorgelege): 19:42 spur stage and a planetary stage with
fixed ring gear, sun 14, four planets 20, ring 54; the carrier drives the sprocket.

Local frame: Z = axis of the drive sprocket, pointing away from the hull, z = 0 on the
outer face of the hull side; the input shaft lies on the +X axis. The same
unit fits both sides of the vehicle (D 656/21).
"""
from __future__ import annotations

from math import cos, pi, sin

from build123d import Circle, Pos, Rot, extrude, make_hull

from .drive_gears import Gear, centre_distance, mesh_phase, planet_position_ok, ring_gear, toothed_disc
from .layout import rot_z, translate
from .params import load
from .shapes import (MIN, Assembly, bearing, bolts, holes, rev, rod, size, splined_rod, tube)

P = load("final_drive")
T, G, B, S, OS, H = (P["teeth"], P["gear_data"], P["bearings"], P["stations"],
                     P["output_spline"], P["housing"])

PINION = Gear(int(T.pinion), G.module, G.pinion_width)
GEAR = Gear(int(T.gear), G.module, G.gear_width)
SUN = Gear(int(T.sun), G.module, G.sun_width)
PLANET = Gear(int(T.planet), G.module, G.planet_width)
RING = Gear(int(T.ring), G.module, G.ring_width, internal=True)
CENTRES = centre_distance(PINION, GEAR)
ORBIT = centre_distance(SUN, PLANET)


def ratio_spur() -> float:
    return T.gear / T.pinion


def ratio_planetary() -> float:
    return 1 + T.ring / T.sun


def ratio() -> float:
    return ratio_spur() * ratio_planetary()


def pinion_shaft():
    zg, w = S.gear_centre, G.pinion_width
    s = Pos(0, 0, zg) * toothed_disc(PINION)
    r_in, r_out = size(B.pinion_inner)[0] / 2, size(B.pinion_outer)[0] / 2
    s += rod(r_in + 8, zg - w / 2 - 5, zg)
    s += rod(r_in, zg - w / 2 - 55, zg)
    s += rod(r_out + 7, zg, zg + w / 2 + 4) + rod(r_out, zg, zg + w / 2 + 32)
    s += splined_rod(8, 35, 5, -S.sleeve_length - 3, zg - w / 2 - 55)   # carries the brake hub
    return s


def sun_shaft():
    z0, zp = S.gear_centre - G.gear_width / 2, S.planet_centre
    w = G.sun_width / 2
    r_in, r_out = size(B.gear_shaft_inner)[0] / 2, size(B.gear_shaft_outer)[0] / 2
    s = Pos(0, 0, zp) * toothed_disc(SUN)
    s += rev((0, z0 - 17), (42, z0 - 17), (42, z0 + 60), (50, z0 + 66), (50, zp - w), (0, zp - w))
    s += rev((0, zp + w), (44, zp + w), (r_out + 5, zp + w + 52), (r_out, zp + w + 52),
             (r_out, zp + w + 80), (0, zp + w + 80))
    return s - rod(18, z0 - 20, zp + w + 90)          # oil way to the sun teeth


def big_gear():
    """42 tooth gear with a dished web; the hub runs in the cover bearing."""
    w = G.gear_width / 2
    r_b = size(B.gear_shaft_inner)[0] / 2
    s = toothed_disc(GEAR)
    r_rim = GEAR.r_root - 12
    r_o = size(B.gear_shaft_inner)[1] / 2 + 6          # room for the cover bearing
    s -= rev((r_b, -w - 1), (r_b, -w + 23), (r_o, -w + 23), (r_o + 20, -w + 28), (r_rim - 6, -w + 28),
             (r_rim, -w - 1))
    s -= rev((r_b + 14, w + 1), (r_rim, w + 1), (r_rim - 6, 18), (r_b + 14, 18))
    s += rod(r_b, -w - 17, -w + 1)
    s -= rod(42, -w - 40, w + 1)
    return s - rod(50, 27, w + 2)


def planet():
    d = size(B.planet)[1]
    return toothed_disc(PLANET) - rod(d / 2, -40, 40)


def planet_pin():
    d = size(B.planet)[0]
    return tube(d / 2, 12, -44, 52)


def carrier():
    """Planet cage and output flange in one body (bolted parts in the original)."""
    zp, hw = S.planet_centre, G.planet_width / 2
    r_cage = RING.r_tip - 10
    r_boss = size(B.carrier_inner)[0] / 2
    r_out = size(B.carrier_outer)[0] / 2
    r_spl = OS.outer_diameter / 2
    z_ring, z_fl = zp - hw - 4, zp + hw + 4           # faces beside the planets
    z_spl = S.carrier_end - OS.length
    s = rev((r_boss - 14, S.carrier_start), (r_boss, S.carrier_start), (r_boss, z_ring - 11),
            (r_cage, z_ring - 11), (r_cage, z_ring), (r_boss - 14, z_ring))
    s += rev((66, z_fl), (r_cage, z_fl), (r_cage, z_fl + 18), (r_out + 18, z_fl + 18),
             (r_out + 9, z_fl + 32), (r_out, z_fl + 32), (r_out, z_spl - 12), (r_spl - 9, z_spl - 6),
             (r_spl - 9, S.carrier_end), (46, S.carrier_end), (45, z_fl + 85), (66, z_fl + 20))
    s += splined_rod(int(OS.teeth), r_spl, 6, z_spl, S.carrier_end - 12) - rod(r_spl - 12, z_spl - 1, S.carrier_end)
    posts = tube(r_cage, 78, z_ring - 1, z_fl + 1)
    for k in range(int(T.planets)):                   # windows for the planets
        a = 2 * pi * k / T.planets
        posts -= Pos(ORBIT * cos(a), ORBIT * sin(a), 0) * tube(PLANET.r_tip + 4, 0, z_ring, z_fl)
        posts -= Rot(0, 0, 90 * k) * Pos(ORBIT + 60, 0, (z_ring + z_fl) / 2) * extrude(
            Circle(PLANET.r_tip + 4), amount=(z_fl - z_ring) / 2, both=True)
    s += posts
    s -= holes(ORBIT, int(T.planets), size(B.planet)[0], z_ring - 40, z_fl + 40)
    return s


def _outline(r_main: float, r_lobe: float):
    return make_hull([*Circle(r_main).edges(), *(Pos(CENTRES, 0) * Circle(r_lobe)).edges()])


def cover():
    """Flat inner cover against the hull, with the sleeve of the input shaft."""
    t = S.cover_thickness
    d_in, D_in, b_in = size(B.gear_shaft_inner)
    Dp, bp = size(B.pinion_inner)[1:]
    s = extrude(_outline(H.flange_radius, H.pinion_lobe_radius), amount=t)
    s += tube(D_in / 2 + 14, 0, 0, 44)
    r_s = H.sleeve_diameter / 2
    s += Pos(CENTRES, 0, 0) * rod(r_s, -S.sleeve_length, t)
    s -= rod(D_in / 2, 4, 60) + rod(D_in / 2 - 12, -1, 5)
    z_b = S.gear_centre - G.pinion_width / 2 - 5
    s -= Pos(CENTRES, 0, 0) * (rod(Dp / 2, z_b - bp, t + 1) + rod(r_s - 14, -S.sleeve_length + 24, z_b - bp - 6)
                               + rod(56, -S.sleeve_length - 1, z_b))
    return s


def housing():
    t, zp = S.cover_thickness, S.planet_centre
    Dc, bc = size(B.carrier_inner)[1:]
    Do, bo = size(B.carrier_outer)[1:]
    Dp, bp = size(B.pinion_outer)[1:]
    r_r, r_n = H.ring_stage_radius, H.nose_radius
    z_part = zp - G.ring_width / 2 - 14               # outer face of the partition
    z1 = S.gear_centre + G.gear_width / 2 + 5
    z_lobe = S.gear_centre + G.pinion_width / 2 + 2   # end of the pinion chamber
    z_pb = S.gear_centre + G.pinion_width / 2 + 5     # outer pinion bearing
    s = Pos(0, 0, t) * extrude(_outline(H.flange_radius - 6, H.pinion_lobe_radius - 6), amount=z_lobe + 5 - t)
    s += rod(H.flange_radius - 9, t, z_part) + Pos(CENTRES, 0, 0) * rod(Dp / 2 + 12, t, z_pb + bp + 5)
    s += rev((0, z_part - 20), (r_r, z_part - 20), (r_r, zp + 42), (r_n + 42, zp + 72),
             (r_n + 4, zp + 96), (r_n, zp + 100), (r_n, zp + 152), (0, zp + 152))
    # gear chamber
    r_ch = GEAR.r_tip + 62
    s -= Pos(0, 0, t - 1) * extrude(_outline(r_ch, PINION.r_tip + 6), amount=z_lobe - t + 1)
    s -= rod(r_ch, t, z1)
    s -= (tube(r_ch, Dc / 2 + 14, z1 - 1, z_part - 14)
          - Pos(CENTRES, 0, 0) * rod(Dp / 2 + 12, z1 - 2, z_part))
    # partition bores: carrier bearing and outer pinion bearing
    s -= rod(Dc / 2, z1 - 1, z_part + 1)
    s -= Pos(CENTRES, 0, 0) * rod(Dp / 2, z_lobe - 1, z_pb + bp)
    # planetary chamber
    s -= rev((0, z_part), (RING.r_root + 22, z_part), (G.ring_outer_diameter / 2, z_part),
             (G.ring_outer_diameter / 2, zp + 36), (r_n + 34, zp + 66), (Do / 2 - 6, zp + 68),
             (Do / 2 - 6, zp + 74), (0, zp + 74))
    s -= rod(Do / 2, zp + 74, zp + 142) + rod(size(B.carrier_outer)[0] / 2 + 6, zp + 140, zp + 160)
    return s


def pose(turn: float) -> dict[str, float]:
    """Angles (rad, about +Z) of every body when the carrier has turned by `turn`."""
    sun = turn * ratio_planetary()
    return {"carrier": turn, "sun": sun, "pinion": -sun * ratio_spur(),
            "planet": turn * (1 - T.ring / T.planet)}


def assembly(turn: float = 0.0) -> Assembly:
    """All parts with the carrier turned by `turn` (rad) from the reference pose."""
    a = Assembly()
    now = pose(turn)
    assert planet_position_ok(int(T.sun), int(T.ring), int(T.planets))
    zg, zp = S.gear_centre, S.planet_centre
    n = int(T.planets)
    a.part("fd_pinion", pinion_shaft())
    a.part("fd_gear", big_gear())
    a.part("fd_sun_shaft", sun_shaft())
    a.part("fd_planet", planet())
    a.part("fd_planet_pin", planet_pin())
    a.part("fd_carrier", carrier())
    a.part("fd_ring_gear", ring_gear(RING, G.ring_outer_diameter))
    a.part("fd_cover", cover(), "cast", housing=True)
    a.part("fd_housing", housing(), "cast", housing=True)
    for key in ("gear_shaft_inner", "gear_shaft_outer", "pinion_inner", "pinion_outer",
                "planet", "carrier_outer", "carrier_inner"):
        a.part("bearing_" + getattr(B, key), bearing(getattr(B, key)))

    deg = 180 / pi
    ph_gear = mesh_phase(pi, 0.0, PINION, GEAR)       # from the pinion (+X) to the big gear
    a.put("pinion", "fd_pinion", translate(CENTRES, 0, 0) @ rot_z(now["pinion"] * deg), "pinion")
    a.put("gear", "fd_gear", translate(0, 0, zg) @ rot_z((ph_gear + now["sun"]) * deg), "sun")
    a.put("sun_shaft", "fd_sun_shaft", rot_z(now["sun"] * deg), "sun")
    a.put("carrier", "fd_carrier", rot_z(turn * deg), "carrier")
    for k in range(n):
        th = 2 * pi * k / n
        x, y = ORBIT * cos(th + turn), ORBIT * sin(th + turn)
        ph0 = mesh_phase(th, 0.0, SUN, PLANET)
        ph = ph0 + now["planet"]
        body = f"planet_{k + 1}"
        a.put(f"planet_{k + 1}", "fd_planet", translate(x, y, zp) @ rot_z(ph * deg), body)
        a.put(f"planet_pin_{k + 1}", "fd_planet_pin", translate(x, y, zp), "carrier")
        for j, dz in enumerate((-13.6, 13.6)):
            a.put(f"planet_bearing_{k + 1}{'ab'[j]}", "bearing_" + B.planet, translate(x, y, zp + dz), body)
        a.axis(body, (x, y, zp), (0, 0, 1))
        if k == 0:
            ph_ring = mesh_phase(th + pi, ph0, PLANET, RING)
    a.put("ring_gear", "fd_ring_gear", translate(0, 0, zp) @ rot_z(ph_ring * deg))
    a.put("cover", "fd_cover", translate(0, 0, 0))
    a.put("housing", "fd_housing", translate(0, 0, 0))

    def put_bearing(key, x, z):
        a.put("bearing_" + key, "bearing_" + getattr(B, key), translate(x, 0, z))

    put_bearing("gear_shaft_inner", 0, 4 + size(B.gear_shaft_inner)[2] / 2)
    put_bearing("gear_shaft_outer", 0, zp + G.sun_width / 2 + 52 + 11.5)
    put_bearing("pinion_inner", CENTRES, zg - G.pinion_width / 2 - 5 - size(B.pinion_inner)[2] / 2)
    put_bearing("pinion_outer", CENTRES, zg + G.pinion_width / 2 + 4 + size(B.pinion_outer)[2] / 2)
    put_bearing("carrier_outer", 0, zp + 74 + size(B.carrier_outer)[2] / 2)
    put_bearing("carrier_inner", 0, S.carrier_start + size(B.carrier_inner)[2] / 2)
    a.axis("pinion", (CENTRES, 0, 0), (0, 0, 1))
    a.axis("sun", (0, 0, 0), (0, 0, 1))
    a.axis("carrier", (0, 0, 0), (0, 0, 1))
    return a
