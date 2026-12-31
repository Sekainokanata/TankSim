"""Values of the heat of the engine for the game: params/engine_heat.yaml -> UE Mechanism/EngineHeat.cpp.

Needs no CAD library. build_rig.py writes values() into the rig file; sim/heat_check/check.py uses it too.
The torque curve and the friction come from the same file as those of the driving model, the sizes from hull.yaml.
"""
from __future__ import annotations

from math import log, log10, pi
from pathlib import Path

import yaml

CAD = Path(__file__).resolve().parents[1]
DRIVETRAIN = CAD.parent / "tools" / "tank_drivetrain_sound" / "params" / "drivetrain.yaml"
CP, PR = 1006.0, 0.71       # air


def _read(path: Path) -> dict[str, dict]:
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    return {s: {k: v["value"] for k, v in g.items() if isinstance(v, dict) and "value" in v}
            for s, g in raw.items() if isinstance(g, dict)}


def walther(t1: float, v1: float, t2: float, v2: float) -> tuple[float, float]:
    """A and B of log10(log10(v + 0.7)) = A - B log10(T), v in mm2/s, T in K."""
    y1, y2, x1, x2 = log10(log10(v1 + 0.7)), log10(log10(v2 + 0.7)), log10(t1 + 273.15), log10(t2 + 273.15)
    b = (y1 - y2) / (x2 - x1)
    return y1 + b * x1, b


def viscosity(oil: tuple[float, float], t: float) -> float:
    return 10 ** 10 ** (oil[0] - oil[1] * log10(t + 273.15)) - 0.7


def values() -> dict[str, list[float]]:
    """{name: numbers} as FEngineHeat::Set takes them, SI units and deg C."""
    p, hull, engine = _read(CAD / "params" / "engine_heat.yaml"), _read(CAD / "params" / "hull.yaml")["cooling"], _read(DRIVETRAIN)["engine_standin"]
    fuel, mass, water, k, core, fan, air, oil = (p[n] for n in ("fuel", "mass", "water", "conduct", "core", "fan", "air", "oil"))

    # full power at 3000 rpm: the reference of the heat into the metal
    curve = dict(zip(engine["torque_curve_rpm"], engine["torque_curve_nm"]))
    inside = (curve[3000] + engine["friction_nm"] + 3000 * engine["friction_per_rpm"]) * 3000 * pi / 30
    full = inside / fuel["work"][-1]

    # fan: pressure = density x (a n^2 - b Q^2), n in turns per second, Q in m3/s of one fan
    d, hub = hull["fan_diameter"] / 1000, 2 * hull["fan_hub_radius"] / 1000
    ring = pi / 4 * (d * d - hub * hub)
    g = fan["gears"]
    ratio = [s * g[0] / g[1] * g[2] / g[3] for s in fan["stages"]]
    # way of the air: loss = density x r Q^2, before the core, in it, and behind it (hot)
    n = fan["per_radiator"]
    face, open_ = core["width"] * core["height"] / 1e6, core["open"]
    long = core["surface"] * core["depth"] / 1000 / open_              # surface over open area
    before = n * n / 2 * (air["inlet_loss"] / air["inlet_open"] ** 2 + air["duct_loss"] / air["duct_open"] ** 2)
    middle = n * n / 2 * (core["friction"] * long + air["core_ends"]) / (face * open_) ** 2
    behind = air["vane_loss"] / 2 / ring ** 2 + n * n / 2 * air["outlet_loss"] / air["outlet_open"] ** 2
    # core: heat transfer of the air side of one radiator at 5 kg/s of air
    at = 5.0
    side = core["fit"] * core["colburn"] / PR ** (2 / 3) * at / (face * open_) * CP * core["surface"] * face * core["depth"] / 1000 * core["fin"]

    iron = mass["iron_heat"]
    rest = water["total"] - 2 * water["radiator"]
    radiator = water["radiator"] * water["heat"] + mass["radiator_metal"] * mass["radiator_heat"]
    thick = walther(*oil["viscosity"])
    cold, warm = oil["drag_at"]
    drag = log(oil["drag_cold"] / oil["drag_warm"]) / log(viscosity(thick, cold) / viscosity(thick, warm))
    out = {
        "curve_rpm": engine["torque_curve_rpm"], "curve_nm": engine["torque_curve_nm"],
        "friction": [engine["friction_nm"], engine["friction_per_rpm"]],
        "fuel_load": fuel["load"], "fuel_work": fuel["work"], "fuel_litre": fuel["heat"] * fuel["density"],
        "metal": [full, fuel["metal_share"], fuel["metal_exponent"]],
        "to_oil": [fuel["friction_oil"], fuel["piston_oil"]],
        "store": [mass["hot_iron"] * iron + mass["pistons"] * mass["piston_heat"] * mass["piston_hotter"],
                  (mass["engine"] - mass["hot_iron"] - mass["pistons"]) * iron,
                  water["jacket"] * water["heat"], (rest - water["jacket"]) * water["heat"], radiator, radiator, oil["volume"] * oil["density"] * oil["heat"]],
        "hot_water": k["hot_water"], "hot_block": k["hot_block"], "block_water": k["block_water"], "block_oil": k["block_oil"],
        "run": [3000, k["speed_exponent"]], "oil_cooler": [k["oil_cooler"], k["oil_bypass"]],
        "surface": [k["block_air"], k["radiator_air"]],
        "water_flow": [water["flow"], water["still"]], "water_heat": water["heat"], "water_litres": [water["total"], 2 * water["radiator"]],
        "boil": [water["boils"], water["latent"]], "hot_mark": water["hot_mark"],
        "core_air": [side / at ** core["flow_exponent"], core["flow_exponent"]],
        "core_water": [core["water_side"][0] / (3000 * water["flow"]) ** 0.8, core["water_side"][1]],
        "fan_ratio": ratio, "fan_curve": [fan["pressure_none"] * (pi * d) ** 2, fan["pressure_drop"] / ring ** 2],
        "fans_per_radiator": n, "air_way": [before, middle, behind, air["slow_loss"]], "chimney": air["chimney"],
        "oil_thick": thick, "oil_pressure": [oil["gain"], oil["gain_exponent"], oil["set"], oil["rise"], oil["gain_at"]],
        "oil_drag": [oil["drag_warm"], drag, warm],
        "keep": p["driver"]["keep"], "lever_rate": p["driver"]["rate"], "warm": p["warm"]["start"],
    }
    return {a: [float(x) for x in v] if isinstance(v, (list, tuple)) else [float(v)] for a, v in out.items()}


def fan_point(stage: int = 1, rpm: float = 3000, air: float = 20, behind: float = 20) -> tuple[float, float]:
    """Flow (m3/s) and pressure (Pa) of one fan, where its curve meets the resistance; as FEngineHeat::Blow without the warm air that rises.

    behind: deg C of the air behind the radiator, where the fans stand. The driving model has one power for all states, that of
    cool air (25.8 kW for four fans with their losses); at 45 deg C it would be 8 % less, half a per cent of the engine.
    """
    v = values()
    a, b = v["fan_curve"]
    before, middle, after, _ = v["air_way"]
    cold, warm = (353.05 / (t + 273.15) for t in (air, behind))
    push = warm * a * (v["fan_ratio"][stage - 1] * rpm / 60) ** 2
    flow = (push / (warm * b + before * warm ** 2 / cold + middle * 2 * warm ** 2 / (cold + warm) + after * warm)) ** 0.5
    return flow, push - warm * b * flow ** 2


if __name__ == "__main__":
    print("# one fan at 3000 rpm: %.2f m3/s, %.0f Pa" % fan_point())
    for name, numbers in values().items():
        print(name, *(f"{v:.6g}" for v in numbers))
