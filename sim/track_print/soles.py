"""The ground side of a track link as a height field, taken from the mesh of the CAD.

Heights are mm over the tips of the grousers, [along][across]; along: forward +, across: the outer side of the
vehicle last. OPEN where there is a hole.
"""
from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
OPEN = 500.0


def values(name: str) -> dict:
    """A parameter file as plain values."""
    tree = yaml.safe_load((ROOT / "cad/params" / name).read_text(encoding="utf-8"))
    return {k: {n: v["value"] for n, v in part.items()} for k, part in tree.items()}


GEAR = values("running_gear.yaml")
T = GEAR["track"]
PRINT = values("track_print.yaml")
LINK = ROOT / "cad/out/parts/track_link.glb"
PIN_DEPTH = T["eye_diameter"] / 2                  # from the wheel side of the link
PIN_UP = T["link_height"] - PIN_DEPTH              # from the tip of the bar


def axes(nx: int, ny: int, across: float) -> tuple[np.ndarray, np.ndarray]:
    """Centres of the cells: along the link, and across from the middle of the track."""
    p = T["pitch"]
    return (np.arange(nx) + 0.5) * p / nx - p / 2, (np.arange(ny) + 0.5) * across / ny - across / 2


def link(x: np.ndarray, y: np.ndarray, bar_ahead: bool) -> np.ndarray:
    """The link of the CAD from below, with the eyes of its neighbours. Left track: the bar lies ahead of the
    middle of the link; the right track has the same link turned end for end, so there it lies behind."""
    if not LINK.exists():
        raise SystemExit(f"{LINK} is missing: run  python build.py out --no-check  in cad/ first")
    wide = np.concatenate([x - T["pitch"], x, x + T["pitch"]])
    s = from_mesh(LINK, wide, y).reshape(3, len(x), len(y)).min(0)
    return s if bar_ahead else s[::-1]


def from_mesh(path: Path, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """The underside of one link alone: the mesh from the CAD, or the one the game shows (blender/export/running_gear_L.glb)."""
    b = path.read_bytes()
    n = struct.unpack("<I", b[12:16])[0]
    j, blob = json.loads(b[20:20 + n]), b[28 + n:]
    mesh = next((m for m in j["meshes"] if m.get("name") == "track_link"), j["meshes"][0])

    def array(k, kind, width):
        a = j["accessors"][k]
        v = j["bufferViews"][a["bufferView"]]
        return np.frombuffer(blob, kind, a["count"] * width, v.get("byteOffset", 0) + a.get("byteOffset", 0))

    faces = []
    for prim in mesh["primitives"]:
        v = array(prim["attributes"]["POSITION"], "<f4", 3).reshape(-1, 3) * 1000.0
        kind = {5123: "<u2", 5125: "<u4"}[j["accessors"][prim["indices"]]["componentType"]]
        faces.append(v[array(prim["indices"], kind, 1).reshape(-1, 3)])
    v = np.concatenate(faces)
    if j["asset"]["generator"].startswith("Khronos"):      # out of Blender: y up, z = -(across). The CAD turns the node instead
        v = np.stack([v[..., 0], -v[..., 2], v[..., 1]], -1)
    low = v[..., 2].min()
    s = np.full((len(x), len(y)), OPEN)
    for t in v:
        i0, i1 = np.searchsorted(x, [t[:, 0].min(), t[:, 0].max()])
        j0, j1 = np.searchsorted(y, [t[:, 1].min(), t[:, 1].max()])
        area = (t[1, 0] - t[0, 0]) * (t[2, 1] - t[0, 1]) - (t[2, 0] - t[0, 0]) * (t[1, 1] - t[0, 1])
        if i0 == i1 or j0 == j1 or abs(area) < 1e-6:
            continue
        X, Y = np.meshgrid(x[i0:i1], y[j0:j1], indexing="ij")
        u = ((X - t[0, 0]) * (t[2, 1] - t[0, 1]) - (t[2, 0] - t[0, 0]) * (Y - t[0, 1])) / area
        w = ((t[1, 0] - t[0, 0]) * (Y - t[0, 1]) - (X - t[0, 0]) * (t[1, 1] - t[0, 1])) / area
        z = t[0, 2] + u * (t[1, 2] - t[0, 2]) + w * (t[2, 2] - t[0, 2]) - low
        part = s[i0:i1, j0:j1]
        inside = (u >= -1e-9) & (w >= -1e-9) & (u + w <= 1 + 1e-9)
        part[inside] = np.minimum(part, z)[inside]
    return s
