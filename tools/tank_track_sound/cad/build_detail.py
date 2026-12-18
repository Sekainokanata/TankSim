"""Build the detailed running gear parts (running_gear_detail.py), export
STEP / GLB, preview PNGs and a mass table, for FEM and for the sound model.

    python build_detail.py [out_dir]     (default: out_detail/)
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

from build123d import export_gltf, export_step

from build import COLORS, RUBBER, STEEL, render, triangles
from tiger_cad import running_gear as rg
from tiger_cad import running_gear_detail as d


def main(out_dir: Path) -> None:
    parts_dir, prev_dir = out_dir / "parts", out_dir / "previews"
    parts_dir.mkdir(parents=True, exist_ok=True)
    prev_dir.mkdir(parents=True, exist_ok=True)
    link = d.track_link()
    wheel, tyre = d.road_wheel()
    meshes = {
        "track_link_detail": (link, "track_steel", STEEL),
        "track_pin": (d.track_pin(), "steel", STEEL),
        "road_wheel_detail": (wheel, "steel", STEEL),
        "road_wheel_tyre_detail": (tyre, "rubber", RUBBER),
        "sprocket_detail": (d.sprocket(), "steel", STEEL),
        "idler_detail": (d.idler(), "steel", STEEL),
    }
    table = {}
    for name, (shape, mat, rho) in meshes.items():
        export_step(shape, str(parts_dir / f"{name}.step"))
        export_gltf(shape, str(parts_dir / f"{name}.glb"), binary=True,
                    linear_deflection=0.3, angular_deflection=0.3)
        tri = triangles(shape, tol=1.5)
        render([(tri, COLORS[mat])], prev_dir / f"{name}.png", name)
        if name.startswith(("road_wheel", "sprocket", "idler")):
            render([(tri, COLORS[mat])], prev_dir / f"{name}_face.png", name + " (axis view)",
                   elev=90, azim=-90, ortho=True)
        bb = shape.bounding_box()
        table[name] = {"mass_kg": round(rg.mass_kg(shape, rho), 2),
                       "bbox_mm": [round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1)],
                       "valid": shape.is_valid, "solids": len(shape.solids())}
        print(f"{name:24s} {table[name]}", flush=True)
    table["track_link_detail"]["plate_thickness_mm"] = round(
        float(link.label.split("=")[1][:-2]), 2)
    (out_dir / "masses.json").write_text(json.dumps(table, indent=1, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent / "out_detail")
