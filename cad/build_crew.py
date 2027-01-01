"""Writes what the crew sees with (params/crew.yaml) for the game: python build_crew.py

UE/TankSim/Content/TankSim/Crew/crew.txt has one value per line, "name value [value ...]"; the C++ of Source/TankSim/Crew
and sim/sight_check read it. Angles in deg, sight picture in mil (6400 to the turn), places in m in the vehicle frame
(X forward, Y left, Z up) with the turret ahead and the gun level; the objective of the sight from the trunnion.
"""
from __future__ import annotations

from math import cos, radians, sin
from pathlib import Path

import yaml

from tiger_cad import params

ROOT = Path(__file__).resolve().parents[1]
TARGET = ROOT / "UE" / "TankSim" / "Content" / "TankSim" / "Crew" / "crew.txt"
VIEWS = ("gunner", "commander", "hatch", "loader", "driver", "radio", "periscope")


def port_x() -> float:
    """Inner face of the front plate at the driver's visor, vehicle frame."""
    from tiger_cad import hull
    return float(hull.FRONT.x(hull.FF.visor_z)) - hull.PL.front / cos(radians(hull.O.front_angle))


def lamps(base: tuple[float, float]) -> list[float]:
    """The four lamps of the turret, just below their glasses: x, y, z of each in m."""
    from tiger_cad import interior
    out = []
    for q in interior.LAMPS:
        at = interior._roof_frame(*q) @ [0, 0, -90, 1]
        out += [(float(at[0]) + base[0]) / 1000, float(at[1]) / 1000, (float(at[2]) + base[1]) / 1000]
    return out


def ball_sight() -> list[str]:
    """Where the machine gun in the front plate turns, and the front lens of its sight from there with the gun straight."""
    from tiger_cad import controls
    at = controls.eye_and_objective()
    m = lambda p: " ".join(f"{float(x) / 1000:.9g}" for x in p)  # noqa: E731
    return [f"ball.at {m(at['ball'])}", f"ball.objective {m([a - b for a, b in zip(at['objective'], at['ball'])])}"]


def periscope(data: dict) -> dict:
    """The entries of the periscope in the driver's hatch with what the CAD says: where its upper window is and which way it looks;
    half the window to the side and up, and half the blur of its edge, as tangents."""
    from tiger_cad import controls
    at = controls.periscope_sight()
    d = dict(data)
    way = data["relief"]["value"] + at["way"]
    entry = lambda v, unit="": {"value": v, "unit": unit}  # noqa: E731
    d["pivot"] = entry([at["at"][0] + 5 * cos(radians(at["yaw"])), at["at"][1] + 5 * sin(radians(at["yaw"])), at["at"][2]], "mm")
    d["yaw"] = entry([at["yaw"] + v for v in data["yaw"]["value"]])
    d["look"] = entry([at["yaw"] + data["look"]["value"][0], data["look"]["value"][1]])
    d["window"] = entry([v / way for v in at["window"]])
    d["blur"] = entry(data["pupil"]["value"] / 2 / way)
    return d


def lines(data: dict) -> list[str]:
    out = []
    turret = params.load("turret")
    base = turret["placement"].axis_x, turret["placement"].hull_deck_z + turret["placement"].bottom_gap
    data = data | {"periscope": periscope(data["periscope"])}
    for group, entries in data.items():
        for name, entry in entries.items():
            v = entry["value"] if isinstance(entry["value"], list) else [entry["value"]]
            if name == "pivot":
                if group == "driver":
                    v = [port_x(), *v[1:]]
                elif entries["frame"]["value"] == 1:
                    v = [v[0] + base[0], v[1], v[2] + base[1]]
            if entry["unit"] == "mm":
                v = [x / 1000 for x in v]
            out.append(f"{group}.{name} " + " ".join(f"{float(x):.9g}" for x in v))
    for name, key in (("radius", "radii"), ("front", "fronts"), ("rear", "rear")):       # the hole of the sight in the mantlet
        v = getattr(turret["mantlet"], f"sight_hole_{key}")
        out.append(f"sight.hole_{name} " + " ".join(f"{float(x) / 1000:.9g}" for x in (v if isinstance(v, list) else [v])))
    out += ball_sight()
    out.append("view.lamps " + " ".join(f"{x:.9g}" for x in lamps(base)))
    return out


def main() -> None:
    data = yaml.safe_load((ROOT / "cad" / "params" / "crew.yaml").read_text(encoding="utf-8"))
    text = lines(data)
    TARGET.parent.mkdir(parents=True, exist_ok=True)
    TARGET.write_text("\n".join(text) + "\n", encoding="utf-8", newline="\n")
    print(f"{TARGET.relative_to(ROOT)}: {len(text)} values")


if __name__ == "__main__":
    main()
