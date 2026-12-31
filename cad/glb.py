"""glTF export of a part, checked against the part itself.

build123d 0.14 turns a part to the Y-up axes of glTF in the wrong order
(location * rotation), so a part that carries a location of its own, for example
Pos(...) * Box(...), lands turned and displaced in the .glb while its .step is
right. 0.15 has the right order. Here the part is exported inside a compound
without a location, for which both orders are the same, and the written mesh is
compared with the part.

The mesher can also leave out a whole face without an error. Such a hole is found
by the edges that have a triangle on one side only.
"""
from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np
from build123d import Compound, Shape
from build123d import export_gltf as _export_gltf

TOLERANCE = 0.05        # mm between the boxes of the written mesh and of the tessellated part
OPEN = 1.0              # mm of edges with a triangle on one side only, above which there is a hole


def export_gltf(shape: Shape, file_path: str, linear_deflection: float, angular_deflection: float, **kw) -> None:
    """Writes the part; where the mesher leaves a face out (a hole in the skin), again with finer steps."""
    for fine in (1, 0.8, 0.6, 0.45, 0.3):
        _export(shape, file_path, fine * linear_deflection, fine * angular_deflection, **kw)
        hole = open_length(Path(file_path))
        if hole < OPEN:
            return
    raise RuntimeError(f"{file_path}: the mesh has holes with {hole:.0f} mm of edges")


def _export(shape: Shape, file_path: str, linear_deflection: float, angular_deflection: float, **kw) -> None:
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


def open_length(path: Path) -> float:
    """Length of the edges of a .glb that have a triangle on one side only, mm."""
    raw = path.read_bytes()
    size = struct.unpack_from("<I", raw, 12)[0]
    doc, data = json.loads(raw[20:20 + size]), 28 + size
    points, tris, n = [], [], 0
    for mesh in doc["meshes"]:
        for prim in mesh["primitives"]:
            if prim.get("mode", 4) != 4:
                continue
            acc, ind = doc["accessors"][prim["attributes"]["POSITION"]], doc["accessors"][prim["indices"]]
            view, vind = doc["bufferViews"][acc["bufferView"]], doc["bufferViews"][ind["bufferView"]]
            points.append(np.ndarray((acc["count"], 3), "<f4", raw, data + view.get("byteOffset", 0) + acc.get("byteOffset", 0),
                                     (view.get("byteStride", 12), 4)) * 1000.0)
            kind = {5121: "u1", 5123: "<u2", 5125: "<u4"}[ind["componentType"]]
            tris.append(np.frombuffer(raw, kind, ind["count"], data + vind.get("byteOffset", 0) + ind.get("byteOffset", 0))
                        .reshape(-1, 3).astype(np.int64) + n)
            n += acc["count"]
    p, t = np.vstack(points), np.vstack(tris)
    key, same = np.unique(np.round(p, 2), axis=0, return_inverse=True)      # faces do not share their points
    t = same.ravel()[t]
    t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
    e = np.vstack([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]])
    way, back = e[:, 0] * len(key) + e[:, 1], e[:, 1] * len(key) + e[:, 0]
    ids, count = np.unique(np.concatenate([way, back]), return_inverse=True)
    net = np.bincount(count[:len(e)], minlength=len(ids)) - np.bincount(count[len(e):], minlength=len(ids))
    k = ids[net > 0]
    return float(np.linalg.norm(key[k // len(key)] - key[k % len(key)], axis=1).sum())
