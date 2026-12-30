"""The ground side of a track link as a height field: from the CAD, and from the dimensioned drawing.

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


def axes(nx: int, ny: int, across: float) -> tuple[np.ndarray, np.ndarray]:
    """Centres of the cells: along the link, and across from the middle of the track."""
    p = T["pitch"]
    return (np.arange(nx) + 0.5) * p / nx - p / 2, (np.arange(ny) + 0.5) * across / ny - across / 2


def cad(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """track_link() of cad/tiger_cad/running_gear.py seen from below (the same numbers, without build123d)."""
    p = T["pitch"]
    return np.minimum.reduce([_one_link(x + k * p, y) for k in (-1, 0, 1)])       # the eyes reach into the next pitch


def _one_link(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    p, w, g = T["pitch"], T["width"], T["grouser_height"]
    kr = T["pin_diameter"] / 2 + 16
    X, Y = np.meshgrid(x, y, indexing="ij")
    s = np.full(X.shape, OPEN)

    def put(where, height):
        s[where] = np.minimum(s, height)[where]

    put(np.abs(X) <= (p - 2 * kr - 4) / 2, g)
    k = int(T["knuckle_count"])
    seg = w / k
    for i in range(k):
        side = 1 if i % 2 == 0 else -1
        here = np.abs(Y - (-w / 2 + seg * (i + 0.5))) <= (seg - 4) / 2
        put(here & (X * side >= 0) & (X * side <= p / 2), g)
        d = np.abs(X - side * p / 2)
        put(here & (d <= kr), g + kr - np.sqrt(np.maximum(kr ** 2 - d ** 2, 0)))
    for x0 in (-0.18 * p, 0.18 * p):
        put((np.abs(X - x0) <= 9) & (np.abs(Y) <= w / 2), 0.0)
    yc = -(w - T["inner_section_width"]) / 2
    half = (GEAR["sprocket"]["ring_thickness"] + 8) / 2
    for side in (-1, 1):
        s[(np.abs(X) <= T["sprocket_window_width"] / 2) & (np.abs(Y - yc - side * T["sprocket_window_offset"]) <= half)] = OPEN
    s[np.abs(Y) > w / 2] = OPEN
    return s


def drawing(x: np.ndarray, y: np.ndarray, bar_ahead: bool) -> np.ndarray:
    """The link as drawn by Byrden and photographed at Bovington: one bar, deep pockets behind it."""
    D = PRINT["drawing"]
    p, w = T["pitch"], T["width"]
    X, Y = np.meshgrid(x if bar_ahead else -x, y + w / 2, indexing="ij")
    s = np.full(X.shape, float(D["web_height"]))
    d = np.minimum(np.abs(X - p / 2), np.abs(X + p / 2))
    r = D["eye_radius"]
    eye = d <= r
    s[eye] = (D["pin_up"] - np.sqrt(np.maximum(r ** 2 - d ** 2, 0)))[eye]
    s[~eye & (d <= r + 4)] = D["web_height"] + 6
    along = (X >= D["pocket_x"][0]) & (X <= D["pocket_x"][1])
    q = D["pockets"]
    for a, b in zip(q[::2], q[1::2]):
        s[along & (Y >= a) & (Y <= b)] = D["pocket_height"]
    a, b, za, zb = D["wing"]
    wing = Y >= a
    s[wing] = np.maximum(s, za + (zb - za) * np.clip((Y - a) / (b - a), 0, 1))[wing]
    h = D["holes"]
    for a, b in zip(h[::2], h[1::2]):
        s[along & (Y >= a) & (Y <= b)] = OPEN
    a, b = D["strap_y"]
    mid = (a + b) / 2
    strap = (X >= D["strap_x"][0]) & (X <= D["strap_x"][1]) & (Y >= a) & (Y <= b)
    s[strap] = (D["strap_height"] + (D["web_height"] - D["strap_height"]) * np.clip(np.abs(Y - mid) / ((b - a) / 2), 0, 1) ** 4)[strap]
    # the bar: flat tip, rounded ends, shallow notches, a little wider at its root
    (a0, a1), (b0, b1), (za, zb) = D["bar_start"], D["bar_end"], D["bar_end_height"]
    tip = np.where(Y < a1, za * ((a1 - Y) / (a1 - a0)) ** 2, np.where(Y > b0, zb * ((Y - b0) / (b1 - b0)) ** 2, 0.0))
    n = D["notches"]
    for a, b in zip(n[::2], n[1::2]):
        tip = np.where((Y >= a) & (Y <= b), D["notch_depth"], tip)
    out = np.maximum(np.abs(X - D["bar_x"]) - D["bar_flat"] / 2, 0)
    bar = np.where(out <= D["bar_draft"], tip + (D["web_height"] - tip) * out / D["bar_draft"], OPEN)
    bar[Y > b1] = OPEN
    s = np.minimum(s, bar)
    s[(Y < 0) | (Y > w)] = OPEN
    return s


def from_mesh(path: Path, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """The underside of the mesh of the link that the game shows (blender/export/running_gear_L.glb), one link alone."""
    b = path.read_bytes()
    n = struct.unpack("<I", b[12:16])[0]
    j, blob = json.loads(b[20:20 + n]), b[28 + n:]
    prim = next(m for m in j["meshes"] if m["name"] == "track_link")["primitives"][0]

    def array(k, kind, width):
        a = j["accessors"][k]
        v = j["bufferViews"][a["bufferView"]]
        return np.frombuffer(blob, kind, a["count"] * width, v.get("byteOffset", 0) + a.get("byteOffset", 0))

    v = array(prim["attributes"]["POSITION"], "<f4", 3).reshape(-1, 3) * 1000.0
    a = j["accessors"][prim["indices"]]
    f = array(prim["indices"], {5123: "<u2", 5125: "<u4"}[a["componentType"]], 1).reshape(-1, 3)
    v = np.column_stack([v[:, 0], -v[:, 2], v[:, 1]])        # glTF: y up, z = -(across)
    low = v[:, 2].min()
    s = np.full((len(x), len(y)), OPEN)
    for t in v[f]:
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
