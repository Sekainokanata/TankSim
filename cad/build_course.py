"""Test course for the driving model: one mesh of obstacles that lies on the flat floor of the level.

    python build_course.py [out]        -> out/course/course.glb and course.json

Vehicle frame (m, X forward, Y left, Z up); the vehicle starts at the origin. A lane is a grid of
heights z(x, y); the same x twice makes a vertical face. Where the height is 0 the floor shows.
"""
from __future__ import annotations

import json
import struct
import sys
from pathlib import Path

import numpy as np

HALF = 4.0                      # half width of a lane
# where the floor is not the dry field: whole tiles of 4 m of cad/ue _soil() and TigerSoil.h; x and y in m
AREAS = {"Road": {"tag": "SoilHard", "x": (-200, 600), "y": (32, 40)}, "SoftSoil": {"tag": "SoilSoft", "x": (12, 72), "y": (-44, -32)}}


def ramp(height: float, deg: float) -> float:
    return height / np.tan(np.radians(deg))


def bump(x, start: float, length: float, height: float):
    """One wave from 0 up and back to 0."""
    u = (np.asarray(x) - start) / length
    return np.where((u > 0) & (u < 1), height / 2 * (1 - np.cos(2 * np.pi * u)), 0.0)


def lanes() -> dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]]:
    out = {}

    # ahead: waves, single bumps under one track, step with ramp, hill
    xs = list(np.arange(14, 32.01, 0.1))
    left = sum(bump(xs, 14 + 3 * k, 3, 0.15) for k in range(6))
    right = left.copy()
    more = np.arange(38, 47.61, 0.1)
    xs += list(more)
    left = np.append(left, bump(more, 38, 1.5, 0.2) + bump(more, 46, 1.5, 0.2))
    right = np.append(right, bump(more, 42, 1.5, 0.2))
    line = [(56, 0), (56, 0.5), (66, 0.5), (66 + ramp(0.5, 15), 0),
            (76, 0), (76 + ramp(4, 20), 4), (95, 4), (95 + ramp(4, 30), 0)]
    xs += [x for x, _ in line]
    left, right = (np.append(v, [z for _, z in line]) for v in (left, right))
    ys = np.array([-HALF, 0, 0, HALF])
    zs = np.stack([right, right, left, left], axis=1)
    out["ahead"] = np.array(xs), ys, zs

    # to the right: the highest step of the manual (0.79 m) and the steepest climb (D 656/23: 35 deg, here 30)
    line = [(14, 0), (14, 0.79), (26, 0.79), (26 + ramp(0.79, 20), 0),
            (36, 0), (36 + ramp(5, 30), 5), (55, 5), (55 + ramp(5, 20), 0)]
    zs = np.array([z for _, z in line], float)
    out["steep"] = np.array([x for x, _ in line], float), np.array([-HALF, HALF]) - 18, np.stack([zs, zs], axis=1)

    # to the left: a slope across, 20 deg, that comes and goes
    xs = np.arange(14, 46.01, 0.25)
    ys = np.linspace(-HALF, HALF, 17)
    turn = np.clip(np.minimum(xs - 14, 46 - xs) / 8, 0, 1)
    turn = turn * turn * (3 - 2 * turn)
    out["across"] = xs, ys + 18, np.outer(turn, (ys + HALF) * np.tan(np.radians(20)))
    return out


def mesh(xs, ys, zs) -> tuple[np.ndarray, np.ndarray]:
    """Points and normals, three per triangle; walls at the edges down to the floor."""
    xs, ys = np.concatenate([xs[:1], xs, xs[-1:]]), np.concatenate([ys[:1], ys, ys[-1:]])
    zs = np.pad(zs, 1)
    grid = np.stack([*np.meshgrid(xs, ys, indexing="ij"), zs], axis=-1)
    a, b, c, d = grid[:-1, :-1], grid[1:, :-1], grid[1:, 1:], grid[:-1, 1:]
    tri = np.concatenate([np.stack([a, b, c], 2).reshape(-1, 3, 3), np.stack([a, c, d], 2).reshape(-1, 3, 3)])
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    size = np.linalg.norm(normal, axis=1)
    keep = (size > 1e-9) & (tri[:, :, 2].max(axis=1) > 1e-6)
    tri, normal = tri[keep], normal[keep] / size[keep, None]
    return tri.reshape(-1, 3), np.repeat(normal, 3, axis=0)


def write_glb(path: Path, points: np.ndarray, normals: np.ndarray) -> None:
    def up(v):                                       # glTF: Y up, the same turn as the export of Blender
        return np.stack([v[:, 0], v[:, 2], -v[:, 1]], axis=1).astype("<f4")
    p, n = up(points), up(normals)
    uv = (points[:, :2] / 10).astype("<f4")
    blobs = [p.tobytes(), n.tobytes(), uv.tobytes()]
    views, at = [], 0
    for b in blobs:
        views.append({"buffer": 0, "byteOffset": at, "byteLength": len(b), "target": 34962})
        at += len(b)
    acc = [{"bufferView": k, "componentType": 5126, "count": len(p), "type": t} for k, t in enumerate(("VEC3", "VEC3", "VEC2"))]
    acc[0] |= {"min": p.min(axis=0).tolist(), "max": p.max(axis=0).tolist()}
    doc = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
           "nodes": [{"name": "TestCourse", "mesh": 0}],
           "meshes": [{"name": "TestCourse", "primitives": [
               {"attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2}, "material": 0}]}],
           "materials": [{"name": "course", "pbrMetallicRoughness": {"baseColorFactor": [0.2, 0.17, 0.13, 1], "metallicFactor": 0,
                                                                    "roughnessFactor": 0.95}}],
           "accessors": acc, "bufferViews": views, "buffers": [{"byteLength": at}]}
    text = json.dumps(doc, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    body = b"".join(blobs)
    path.write_bytes(struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(body)) +
                     struct.pack("<I4s", len(text), b"JSON") + text + struct.pack("<I4s", len(body), b"BIN\0") + body)


def main(out: Path) -> None:
    folder = out / "course"
    folder.mkdir(parents=True, exist_ok=True)
    parts = [mesh(*lane) for lane in lanes().values()]
    points, normals = (np.concatenate(v) for v in zip(*parts))
    write_glb(folder / "course.glb", points, normals)
    box = [points.min(axis=0).tolist(), points.max(axis=0).tolist()]
    (folder / "course.json").write_text(json.dumps({"box": box, "triangles": len(points) // 3, "areas": AREAS}), encoding="utf-8")
    print(f"{folder / 'course.glb'}: {len(points) // 3} triangles, {box}")


if __name__ == "__main__":
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path("out"))
