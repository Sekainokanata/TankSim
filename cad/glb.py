"""glTF export of a part, checked against the part itself.

build123d 0.14 turns a part to the Y-up axes of glTF in the wrong order
(location * rotation), so a part that carries a location of its own, for example
Pos(...) * Box(...), lands turned and displaced in the .glb while its .step is
right. 0.15 has the right order. Here the part is exported inside a compound
without a location, for which both orders are the same, and the written mesh is
compared with the part.
"""
from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np
from build123d import Compound, Shape
from build123d import export_gltf as _export_gltf

TOLERANCE = 0.05        # mm between the boxes of the written mesh and of the tessellated part


def export_gltf(shape: Shape, file_path: str, linear_deflection: float, angular_deflection: float, **kw) -> None:
    v, _ = shape.tessellate(linear_deflection, angular_deflection)
    v = np.array([(p.X, p.Y, p.Z) for p in v])
    if not _export_gltf(Compound([shape]), file_path, linear_deflection=linear_deflection,
                        angular_deflection=angular_deflection, **kw):
        raise RuntimeError(f"{file_path}: not written")
    g = vertices(Path(file_path))
    # both are chords of the same surfaces, but not always the same chords
    limit = max(TOLERANCE, 2 * linear_deflection)
    error = max(np.abs(g.min(0) - v.min(0)).max(), np.abs(g.max(0) - v.max(0)).max())
    if error > limit:
        raise RuntimeError(f"{file_path}: the mesh is up to {error:.2f} mm away from the part")


def _node_matrix(node: dict) -> np.ndarray:
    if "matrix" in node:
        return np.array(node["matrix"], float).reshape(4, 4).T
    m = np.eye(4)
    x, y, z, w = node.get("rotation", (0, 0, 0, 1))
    m[:3, :3] = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                          [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                          [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
                         ) * np.array(node.get("scale", (1, 1, 1)))
    m[:3, 3] = node.get("translation", (0, 0, 0))
    return m


def vertices(path: Path) -> np.ndarray:
    """All vertices of a .glb in the axes of the CAD (mm, Z up)."""
    raw = path.read_bytes()
    size = struct.unpack_from("<I", raw, 12)[0]
    doc, data = json.loads(raw[20:20 + size]), 28 + size
    out = []

    def walk(k: int, m: np.ndarray) -> None:
        node = doc["nodes"][k]
        m = m @ _node_matrix(node)
        for prim in doc["meshes"][node["mesh"]]["primitives"] if "mesh" in node else ():
            acc = doc["accessors"][prim["attributes"]["POSITION"]]
            view = doc["bufferViews"][acc["bufferView"]]
            p = np.ndarray((acc["count"], 3), "<f4", raw, data + view.get("byteOffset", 0) + acc.get("byteOffset", 0),
                           (view.get("byteStride", 12), 4))
            out.append(p @ m[:3, :3].T + m[:3, 3])
        for c in node.get("children", ()):
            walk(c, m)

    for k in doc["scenes"][doc.get("scene", 0)]["nodes"]:
        walk(k, np.eye(4))
    x, y, z = (np.vstack(out) * 1000).T
    return np.column_stack([x, -z, y])
