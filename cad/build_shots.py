"""Writes the values of the shots (params/shots.yaml) for the game: python build_shots.py

UE/TankSim/Content/TankSim/Shots/shots.txt has one value per line, "name value [value ...]", in SI units; the C++ of
Source/TankSim/Shots and sim/shot_check read it. Says where shell and charge differ from the sound of the gun.
"""
from __future__ import annotations

import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "cad" / "params" / "shots.yaml"
TARGET = ROOT / "UE" / "TankSim" / "Content" / "TankSim" / "Shots" / "shots.txt"
SOUND = ROOT / "tools" / "tank_weapon_sound" / "params" / "weapon.yaml"
GROUPS = {"mg_gun": "mg"}


def lines(data: dict) -> list[str]:
    out = []
    for group, entries in data.items():
        for name, entry in entries.items():
            value = entry["value"] if isinstance(entry["value"], list) else [entry["value"]]
            if entry["unit"] == "deg":
                value = [math.radians(v) for v in value]
            elif entry["unit"] == "1/min":
                value = [v / 60 for v in value]
            out.append(f"{GROUPS.get(group, group)}.{name} " + " ".join(f"{float(v):.9g}" for v in value))
    return out


def differences(data: dict, sound: dict) -> list[str]:
    ammo, mg = sound["ammo"], sound["mg34"]
    pairs = {
        "ap.mass": (data["ap"]["mass"], ammo["Pzgr39"]["projectile_mass"]),
        "ap.speed": (data["ap"]["speed"], ammo["Pzgr39"]["v0"]),
        "gun.charge": (data["gun"]["charge"], ammo["Pzgr39"]["charge_mass"]),
        "he.mass": (data["he"]["mass"], ammo["Sprgr"]["projectile_mass"]),
        "he.speed": (data["he"]["speed"], ammo["Sprgr"]["v0"]),
        "gun.heat": (data["gun"]["heat"], sound["blast"]["propellant_energy"]),
        "mg.mass": (data["mg"]["mass"], mg["bullet_mass"]),
        "mg.speed": (data["mg"]["speed"], mg["v0"]),
        "mg_gun.charge": (data["mg_gun"]["charge"], mg["charge_mass"]),
        "mg_gun.rate": (data["mg_gun"]["rate"], mg["rate"]),
    }
    return [f"{name}: {a['value']} here, {b['value']} in {SOUND.name}" for name, (a, b) in pairs.items()
            if abs(float(a["value"]) - float(b["value"])) > 0.01 * abs(float(b["value"]))]


def main() -> None:
    data = yaml.safe_load(SOURCE.read_text(encoding="utf-8"))
    TARGET.parent.mkdir(parents=True, exist_ok=True)
    TARGET.write_text("\n".join(lines(data)) + "\n", encoding="utf-8", newline="\n")
    print(f"{TARGET.relative_to(ROOT)}: {len(lines(data))} values")
    for line in differences(data, yaml.safe_load(SOUND.read_text(encoding="utf-8"))):
        print("differs from the sound:", line)


if __name__ == "__main__":
    main()
