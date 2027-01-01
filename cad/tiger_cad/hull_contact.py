"""Where hull, track sides and turret touch the ground when the vehicle falls or lies: params/hull_contact.yaml -> UE Mechanism/TigerDrive.cpp.

Needs no CAD library. build_rig.py adds values() to the "drive" part of the rig file; sim/drive_check/check.py uses it too.
Each spot is X, Y, Z (vehicle frame; the ones of the turret from its axis at 0 deg, Z from the ground), the area it stands for in
soil and how much that area grows with the depth. The numbers of spots must be those of TigerDrive.h (HullSpots, TrackSpots, TurretSpots).

    python cad/tiger_cad/hull_contact.py            prints the lines for drive.txt
"""
from __future__ import annotations

from math import cos, pi, radians, sin, tan
from pathlib import Path

import yaml

PARAMS = Path(__file__).resolve().parents[1] / "params"
HULL, TRACK, TURRET = 46, 24, 19


def _read(name: str) -> dict[str, dict]:
    raw = yaml.safe_load((PARAMS / f"{name}.yaml").read_text(encoding="utf-8"))
    return {s: {k: v["value"] for k, v in g.items() if isinstance(v, dict) and "value" in v}
            for s, g in raw.items() if isinstance(g, dict)}


def _steps(a: float, b: float, n: int) -> list[float]:
    return [a + (b - a) * i / (n - 1) for i in range(n)]


def spots() -> dict[str, list[tuple[float, ...]]]:
    """{hull, track, turret: [(x, y, z, area, growth)]}, mm and m2, m2/m."""
    c = _read("hull_contact")["spots"]
    hull, turret, gear, layout, bin_ = _read("hull"), _read("turret"), _read("running_gear"), _read("layout"), _read("fittings")["bin"]
    o, plates = hull["outline"], hull["plates"]
    wide, spread = c["edge_width"] / 1000, c["edge_spread"]

    def edge(x, y, z, long):                          # long: mm of edge that the spot stands for
        return x, y, z, long / 1000 * wide, long / 1000 * spread

    # lower hull: the belly, then the corners in front of and behind it
    low, high = plates["lower_half_width"], plates["upper_half_width"]
    front = o["chin_x"] - (o["chin_z"] - o["belly_z"]) / tan(radians(o["lower_nose_angle"]))
    rear = o["rear_x"] + (o["rear_z"] - o["belly_z"]) / tan(radians(o["rear_bottom_angle"]))
    rows, pitch = _steps(front, rear, c["belly_rows"]), (front - rear) / (c["belly_rows"] - 1)
    flat = pitch * low / 1e6                           # the middle third row carries half of the width
    h = [(x, 0.0, o["belly_z"], flat, 0.0) if y == 0 else (x, y, o["belly_z"], flat / 2, pitch / 1000 * spread) for x in rows for y in (-low, 0.0, low)]
    for x, z in ((o["chin_x"], o["chin_z"]), (o["nose_x"], o["nose_z"]), (o["rear_x"], o["rear_z"])):
        h += [edge(x, y, z, low) for y in (-low, 0.0, low)]
    # upper hull: the upper edges of the sides, the front and the rear plate
    top = o["glacis_x"] - (o["front_top_z"] - o["glacis_z"]) * tan(radians(o["front_angle"]))
    deck = _steps(top, o["rear_notch_x"], c["deck_rows"])
    long = (deck[0] - deck[1])
    for side in (high, -high):
        for k, x in enumerate(deck):
            h.append(edge(x, side, o["front_top_z"] if k == 0 else o["rear_top_z"] if k == len(deck) - 1 else o["deck_z"], long))
    h += [edge(o["rear_notch_x"], 0.0, o["rear_top_z"], high), edge(top, 0.0, o["front_top_z"], high)]
    h += [edge(o["glacis_x"], y, o["glacis_z"], high / 2) for y in (high, -high)]

    # outer sides of the tracks: lower edge between the end wheels, upper edge over the wheels
    out = (c["track_gauge"] + gear["track"]["width"]) / 2
    last = -(layout["stations"]["count"] - 1) * layout["stations"]["spacing"]
    over = gear["track"]["link_height"] * 2 + gear["road_wheel"]["diameter"]
    half = layout["sprocket"]["x"] / 2
    t = []
    for z, a, b in ((c["track_low_z"], half, last - half), (over, layout["sprocket"]["x"], last - layout["sprocket"]["x"])):
        row = _steps(a, b, c["track_rows"])
        t += [edge(x, side, z, row[0] - row[1]) for side in (out, -out) for x in row]

    # turret: edge of the roof, front corners, mantlet, cupola, bin
    s, m, cup = turret["shell"], turret["mantlet"], turret["cupola"]
    base = turret["placement"]["hull_deck_z"] + turret["placement"]["bottom_gap"]
    r, roof = s["wall_outer_radius"], base + s["wall_height"]
    n = c["turret_ring"]
    u = [edge(r * cos(a), r * sin(a), roof, pi * r / n) for a in (pi / 2 + pi * k / (n - 1) for k in range(n))]
    nose = turret["trunnion"]["u"] + s["front_plate_face"]
    drop = (nose - s["roof_break_u"]) * tan(radians(s["roof_slope"]))
    for side, angle in ((1, radians(s["left_angle"])), (-1, radians(s["right_angle"]))):       # straight walls that run to the front from the round one
        u.append(edge(nose, side * (r * cos(angle) - (nose - r * sin(angle)) * tan(angle)), roof - drop, nose))
    face, mid = turret["trunnion"]["u"] + m["face_u"], base + turret["trunnion"]["w"]
    u += [edge(face, v, mid + w, m["half_height"] * 2) for v in (m["left"], -m["right"]) for w in (m["half_height"], -m["half_height"])]
    rc = cup["drum_diameter"] / 2
    u += [edge(cup["u"] + rc * cos(a), cup["v"] + rc * sin(a), roof + cup["height"], pi * rc / 2) for a in (0, pi / 2, pi, 3 * pi / 2)]
    back, width = bin_["outer_radius"], bin_["inner_half_width"]
    lower = base + bin_["top_w"] - (back - r) * tan(radians(bin_["top_slope"]))
    far = (back * back - width * width) ** 0.5
    u += [edge(-far, v, lower, width) for v in (width, -width)] + [edge(-back, 0.0, base + bin_["bottom_w"], 2 * width)]
    return {"hull": h, "track": t, "turret": u}


def values() -> dict[str, list[float]]:
    """{name: numbers} as FParams::Set of TigerDrive.cpp takes them, SI units and rad."""
    c, all_ = _read("hull_contact")["contact"], spots()
    assert [len(all_[k]) for k in ("hull", "track", "turret")] == [HULL, TRACK, TURRET], "other numbers of spots than in TigerDrive.h"
    out = {f"{k}_spots": [x for p in v for x in (p[0] / 1000, p[1] / 1000, p[2] / 1000, p[3], p[4])] for k, v in all_.items()}
    out.update(spot_stiffness=c["stiffness"], spot_slide=c["slide_stiffness"], spot_return=c["rebound"], spot_slow=c["rest_speed"],
               spot_friction=c["friction"], lean_from=radians(c["lean_from"]), lean_to=radians(c["lean_to"]))
    return {a: [float(x) for x in v] if isinstance(v, (list, tuple)) else [float(v)] for a, v in out.items()}


if __name__ == "__main__":
    for name, numbers in values().items():
        print(name, len(numbers), *(f"{v:.6g}" for v in numbers))
