"""Build the Tiger 131 hull and turret, export STEP/GLB/STL, write masses and
source positions. Run from this folder:  python build_hull.py
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

from build123d import export_step, export_stl, export_gltf, Mesher

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tiger_hull import hull as H  # noqa: E402

OUT = Path(__file__).resolve().parent.parent / "out"
STEEL = 7850e-9  # kg/mm3


def save(part, name, glb=True):
    (OUT / "step").mkdir(parents=True, exist_ok=True)
    (OUT / "stl").mkdir(parents=True, exist_ok=True)
    (OUT / "glb").mkdir(parents=True, exist_ok=True)
    export_step(part, str(OUT / "step" / f"{name}.step"))
    export_stl(part, str(OUT / "stl" / f"{name}.stl"), tolerance=1.0, angular_tolerance=0.2)
    if glb:
        export_gltf(part, str(OUT / "glb" / f"{name}.glb"), unit=__import__("build123d").Unit.MM,
                    binary=True, linear_deflection=1.0, angular_deflection=0.2)


def main():
    info = {"masses_kg": {}, "volumes_m3": {}}
    armour = H.hull_armour()
    save(armour, "hull_armour")
    info["masses_kg"]["hull_armour"] = armour.volume * STEEL
    outer = H.hull_outer()
    save(outer, "hull_outer_envelope")
    for name, part in H.hull_cavity_parts().items():
        save(part, f"cavity_{name}", glb=False)
        info["volumes_m3"][name] = part.volume * 1e-9
    tur = H.turret_local()
    for ang in (0,):
        placed = H.place_turret(tur, ang)
        for k, v in placed.items():
            save(v, f"{k}_az{ang:03d}")
            if k != "turret_outer":
                info["masses_kg"][k] = v.volume * STEEL
    mf = H.mufflers()
    save(mf, "mufflers")
    for s, nm in ((1, "L"), (-1, "R")):
        save(H.running_gear_block(s, False), f"running_gear_block_{nm}", glb=False)
    # turret cavity (air inside the turret walls, down to the ring)
    from build123d import Pos, Cylinder
    tur_air = H.place_turret({"a": tur["turret_outer"] - tur["turret_shell"]}, 0)["a"]
    save(tur_air, "cavity_turret_az000", glb=False)
    info["volumes_m3"]["turret"] = tur_air.volume * 1e-9
    info["masses_kg"]["turret_total_no_gun_internals"] = sum(
        info["masses_kg"][k] for k in ("turret_shell", "mantlet", "barrel", "muzzle_brake"))
    lo, lt, ln = H.lower_profile()
    sp, st, sn = H.sponson_profile()
    info["profiles_mm"] = {"lower_hull": dict(zip(ln, lo)), "sponson": dict(zip(sn, sp))}
    info["muffler_axis_x_mm"] = H.muffler_axis_x()
    (OUT / "build_report.json").write_text(json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(info, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
