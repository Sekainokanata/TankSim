"""Crop, grass, flowers, bushes and stones as meshes, made by calculation.

    python make_plants.py        -> out/plants/*.glb

Metres, Z up. The crop is 1 m high; the material makes it as high as out/fields.png says.
Vertex colour: red 1 = ear or petals (0 stalk and leaves), green = a number of its own for each stalk, blue = height above the ground.
Plants are open sheets: the material shows them from both sides.
"""
from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np

OUT = Path(__file__).parent / "out/plants"


class Mesh:
    def __init__(self):
        self.p, self.n, self.c, self.t, self.count = [], [], [], [], 0

    def add(self, points, normals, colors, triangles):
        self.p.append(np.asarray(points, float))
        self.n.append(np.asarray(normals, float))
        self.c.append(np.asarray(colors, float))
        self.t.append(np.asarray(triangles) + self.count)
        self.count += len(points)

    def ribbon(self, middle, width, side, part, own, top=None):
        """A leaf or stalk along the points of middle; width at each; side: across it. Ends in a point if the last width is 0."""
        middle, width = np.asarray(middle, float), np.asarray(width, float)
        side = np.broadcast_to(np.asarray(side, float), middle.shape)
        along = np.gradient(middle, axis=0)
        normal = np.cross(side, along)
        normal /= np.linalg.norm(normal, axis=1, keepdims=True) + 1e-9
        normal = normal * np.sign(normal[:, 2:3] + 1e-6)
        # light as on a full stand and not as on a single sheet: mostly upward
        normal = 0.45 * normal + [0, 0, 0.75]
        normal /= np.linalg.norm(normal, axis=1, keepdims=True)
        left, right = middle - side * width[:, None] / 2, middle + side * width[:, None] / 2
        n = len(middle)
        pts = np.empty((2 * n, 3))
        pts[0::2], pts[1::2] = left, right
        nor = np.repeat(normal, 2, axis=0)
        high = np.clip(pts[:, 2] / (top or 1.0), 0, 1)
        col = np.stack([np.full(2 * n, float(part)), np.full(2 * n, own), high], axis=1)
        tri = []
        for k in range(n - 1):
            a = 2 * k
            tri.append([a, a + 1, a + 3])
            if width[k + 1] > 0:
                tri.append([a, a + 3, a + 2])
            else:
                tri[-1] = [a, a + 1, a + 2]
        self.add(pts, nor, col, tri)

    def write(self, name: str, uv=None) -> dict:
        p, n, c, t = (np.concatenate(v) for v in (self.p, self.n, self.c, self.t))
        up = lambda v: np.stack([v[:, 0], v[:, 2], -v[:, 1]], axis=1).astype("<f4")
        q = up(p)
        rgba = np.concatenate([c, np.ones((len(c), 1))], axis=1).astype("<f4")
        uv = np.asarray(np.stack([p[:, 0], p[:, 1]], axis=1) if uv is None else uv).astype("<f4")
        blobs = [q.tobytes(), up(n).tobytes(), uv.tobytes(), rgba.tobytes(), t.astype("<u4").tobytes()]
        views, at = [], 0
        for k, b in enumerate(blobs):
            views.append({"buffer": 0, "byteOffset": at, "byteLength": len(b), "target": 34963 if k == 4 else 34962})
            at += len(b)
        acc = [{"bufferView": k, "componentType": 5126, "count": len(q), "type": y} for k, y in enumerate(("VEC3", "VEC3", "VEC2", "VEC4"))]
        acc[0] |= {"min": q.min(axis=0).tolist(), "max": q.max(axis=0).tolist()}
        acc.append({"bufferView": 4, "componentType": 5125, "count": int(t.size), "type": "SCALAR"})
        doc = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"name": name, "mesh": 0}],
               "meshes": [{"name": name, "primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2, "COLOR_0": 3},
                                                          "indices": 4, "material": 0}]}],
               "materials": [{"name": name, "doubleSided": True, "pbrMetallicRoughness": {"baseColorFactor": [0.2, 0.25, 0.08, 1], "metallicFactor": 0}}],
               "accessors": acc, "bufferViews": views, "buffers": [{"byteLength": at}]}
        text = json.dumps(doc, separators=(",", ":")).encode()
        text += b" " * (-len(text) % 4)
        body = b"".join(blobs)
        OUT.mkdir(parents=True, exist_ok=True)
        (OUT / f"{name}.glb").write_bytes(struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(body)) + struct.pack("<I4s", len(text), b"JSON") +
                                          text + struct.pack("<I4s", len(body), b"BIN\0") + body)
        return {"triangles": len(t), "size": np.ptp(p, axis=0).round(2).tolist()}


def bent(foot, length, lean, a, steps, droop=0.0):
    """Points of a stalk or leaf that starts steeply and leans over more and more, towards the angle a."""
    s = np.linspace(0, 1, steps)
    angle = lean * s + droop * s * s                       # from upright
    out = np.concatenate([[0], np.cumsum(np.sin((angle[1:] + angle[:-1]) / 2))]) * length / (steps - 1)
    up = np.concatenate([[0], np.cumsum(np.cos((angle[1:] + angle[:-1]) / 2))]) * length / (steps - 1)
    return np.asarray(foot) + np.stack([out * np.cos(a), out * np.sin(a), up], axis=1)


def across(a):
    return np.array([-np.sin(a), np.cos(a), 0.0])


TILE, DRILL = 0.7, 0.175                                # m; Unreal lays the near crop on a grid of 63 m / 90, and four drilled rows fill it


def crop(kind: str, half: int, seed: int) -> Mesh:
    """Drilled rows along X; two meshes on the same place (half 0, 1) take turns with the rows. The origin is the middle of the first tile.

    near: a tile, stalks with leaves and ears. mid: four tiles, the others to the east and south, as the grid goes on in Unreal; each stalk a strip of the width that a pixel has there.
    far: a square metre and more of broader strips; tops of one height, or each tuft looks like a small tree.
    """
    rng, m = np.random.default_rng(seed), Mesh()
    rows = lambda n: (TILE / 2 - (np.arange(half, n, 2) + 0.5) * DRILL).tolist()  # noqa: E731, from north to south
    if kind == "near":
        for row in rows(4):
            for x in (np.arange(18) + 0.5) * TILE / 18 - TILE / 2 + rng.normal(0, 0.012, 18):
                own, a = rng.random(), rng.uniform(0, 2 * np.pi)
                foot = [x, row + rng.normal(0, 0.012), -0.03]
                high = rng.uniform(0.80, 0.95)
                stalk = bent(foot, high, rng.uniform(0.02, 0.16), a, 3)
                m.ribbon(stalk, [0.006, 0.005, 0.004], across(a), 0, own)
                ear = bent(stalk[-1], rng.uniform(0.09, 0.12), rng.uniform(0.1, 0.5), a, 3)
                for turn in (0.0, np.pi / 2):              # two sheets across each other: thick from everywhere
                    m.ribbon(ear, [0.008, 0.017, 0.0], across(a + turn), 1, own)
                for at in rng.uniform(0.15, 0.75, 2):
                    b = rng.uniform(0, 2 * np.pi)
                    base = stalk[0] + (stalk[-1] - stalk[0]) * at
                    m.ribbon(bent(base, rng.uniform(0.18, 0.30), 0.5, b, 4, rng.uniform(1.0, 2.2)), [0.010, 0.013, 0.009, 0.0], across(b), 0, own)
    elif kind == "mid":
        for row in rows(8):
            for x in (np.arange(20) + rng.uniform(0, 1, 20)) * TILE / 10 - TILE / 2:
                own, a = rng.random(), rng.uniform(0, 2 * np.pi)
                stalk = bent([x, row + rng.normal(0, 0.02), -0.03], rng.uniform(0.78, 0.95), 0.12, a, 2)
                m.ribbon(stalk, [0.030, 0.022], across(a), 0, own)
                m.ribbon(bent(stalk[-1], rng.uniform(0.08, 0.12), 0.3, a, 2), [0.030, 0.0], across(a), 1, own)
    else:
        for x, y in rng.uniform(-0.55, 0.55, (46, 2)):
            own, a = rng.random(), rng.uniform(0, 2 * np.pi)
            stalk = bent([x, y, -0.03], rng.uniform(0.82, 0.94), 0.12, a, 2)
            m.ribbon(stalk, [0.060, 0.055], across(a), 0, own)
            m.ribbon(bent(stalk[-1], rng.uniform(0.07, 0.12), 0.3, a, 2), [0.055, 0.0], across(a), 1, own)
    return m


def grass(near: bool, seed: int) -> Mesh:
    rng, m = np.random.default_rng(seed), Mesh()
    if near:
        tufts = rng.uniform(-0.25, 0.25, (12, 2))
        for x, y in tufts:
            size = rng.uniform(0.5, 1.0)
            for _ in range(int(9 * size)):
                own, a = rng.random(), rng.uniform(0, 2 * np.pi)
                foot = [x + rng.normal(0, 0.018), y + rng.normal(0, 0.018), -0.02]
                m.ribbon(bent(foot, size * rng.uniform(0.14, 0.38), rng.uniform(0.1, 0.6), a, 4, rng.uniform(0, 0.9)),
                         [0.0045, 0.005, 0.0035, 0.0], across(a), 0, own, 0.4)
            if rng.random() < 0.5:                          # a stalk in seed
                a = rng.uniform(0, 2 * np.pi)
                stalk = bent([x, y, -0.02], rng.uniform(0.30, 0.45), 0.25, a, 3)
                m.ribbon(stalk, [0.003, 0.003, 0.002], across(a), 0, 0.95, 0.4)
                m.ribbon(bent(stalk[-1], 0.05, 0.4, a, 3), [0.004, 0.010, 0.0], across(a), 0, 0.98, 0.4)
    else:
        for x, y in rng.uniform(-0.5, 0.5, (12, 2)):
            a = rng.uniform(0, 2 * np.pi)
            m.ribbon(bent([x, y, -0.02], rng.uniform(0.15, 0.30), 0.3, a, 2), [0.15, 0.03], across(a), 0, rng.random(), 0.4)
    return m


def flowers(seed: int) -> Mesh:
    """Annuals of April: low leaves, thin stalks, open petals; the material gives each stalk its colour."""
    rng, m = np.random.default_rng(seed), Mesh()
    for x, y in rng.uniform(-0.4, 0.4, (9, 2)):
        own = rng.random()
        for _ in range(5):
            b = rng.uniform(0, 2 * np.pi)
            m.ribbon(bent([x, y, -0.01], rng.uniform(0.08, 0.16), 0.7, b, 3, 0.8), [0.012, 0.022, 0.0], across(b), 0, own, 0.4)
        a = rng.uniform(0, 2 * np.pi)
        stalk = bent([x, y, -0.01], rng.uniform(0.18, 0.42), 0.2, a, 3)
        m.ribbon(stalk, [0.003, 0.003, 0.002], across(a), 0, own, 0.4)
        r, n = rng.uniform(0.018, 0.034), 8
        ring = np.arange(n) * 2 * np.pi / n
        rim = stalk[-1] + np.stack([r * np.cos(ring), r * np.sin(ring), np.where(np.arange(n) % 2, 0.35, 0.10) * r], axis=1)
        pts = np.concatenate([[stalk[-1]], rim])
        m.add(pts, np.tile([0, 0, 1.0], (n + 1, 1)), np.tile([1.0, own, 0.8], (n + 1, 1)), [[0, k + 1, (k + 1) % n + 1] for k in range(n)])
    return m


def bush(seed: int) -> Mesh:
    """A thorny dwarf bush, knee high."""
    rng, m = np.random.default_rng(seed), Mesh()
    for _ in range(26):
        a, lean = rng.uniform(0, 2 * np.pi), rng.uniform(0.2, 1.25)
        long = rng.uniform(0.35, 0.60)
        branch = bent([rng.normal(0, 0.05), rng.normal(0, 0.05), -0.03], long, lean, a, 5, rng.uniform(-0.3, 0.4))
        own = rng.random()
        m.ribbon(branch, [0.012, 0.010, 0.008, 0.005, 0.0], across(a), 0, 0.99, 0.6)
        for s in rng.uniform(0.25, 1.0, 16):
            k = s * 4
            base = branch[int(min(k, 3))] + (branch[int(min(k, 3)) + 1] - branch[int(min(k, 3))]) * (k - int(min(k, 3)))
            b = rng.uniform(0, 2 * np.pi)
            m.ribbon(bent(base, rng.uniform(0.03, 0.075), rng.uniform(0.3, 1.6), b, 3), [0.008, 0.016, 0.0], across(b), 0, 0.8 * own, 0.6)
    return m


def stone(seed: int, flat: float, fine: int) -> Mesh:
    """A broken block of limestone, half a metre across, sunk a little into the ground."""
    rng, m = np.random.default_rng(seed), Mesh()
    lat, lon = np.meshgrid(np.linspace(0, np.pi, fine + 1), np.linspace(0, 2 * np.pi, 2 * fine + 1), indexing="ij")
    d = np.stack([np.sin(lat) * np.cos(lon), np.sin(lat) * np.sin(lon), np.cos(lat)], axis=-1)
    r = np.full(lat.shape, 1.0)
    for _ in range(26):                                     # cut by planes: flat faces and sharp edges
        n = rng.normal(size=3) * [1, 1, 1.3]
        n /= np.linalg.norm(n)
        away = rng.uniform(0.55, 0.95)
        c = d @ n
        r = np.where(c > 1e-3, np.minimum(r, away / np.maximum(c, 1e-3)), r)
    for wave in range(5):                                   # weathered: small bumps
        n = rng.normal(size=(6, 3)) * 2.5 * 1.7 ** wave
        r *= 1 + 0.028 / 1.35 ** wave * np.sin(d @ n.T + rng.uniform(0, 6.3, 6)).mean(axis=-1) * 2
    r[:, -1] = r[:, 0]
    p = d * r[..., None] * [0.28, 0.25 * rng.uniform(0.7, 1.1), 0.25 * flat]
    p[..., 2] += 0.25 * flat * 0.45
    e, f = np.gradient(p, axis=0), np.gradient(p, axis=1)
    f[:, 0] = f[:, -1] = (p[:, 1] - p[:, -2]) / 2
    normal = np.cross(e, f)
    size = np.linalg.norm(normal, axis=-1, keepdims=True)
    normal = np.where(size > 1e-9, normal / np.maximum(size, 1e-9), d)
    rows, cols = lat.shape
    a = np.arange(rows * cols).reshape(rows, cols)
    q = np.stack([a[:-1, :-1], a[1:, :-1], a[1:, 1:], a[:-1, 1:]], axis=-1).reshape(-1, 4)
    tri = np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])
    pts = p.reshape(-1, 3)
    size = np.linalg.norm(np.cross(pts[tri[:, 1]] - pts[tri[:, 0]], pts[tri[:, 2]] - pts[tri[:, 0]]), axis=1)
    m.add(pts, normal.reshape(-1, 3), np.tile([0.0, rng.random(), 0.5], (len(pts), 1)), tri[size > 1e-10])
    return m


def main() -> None:
    made = {}
    for k in range(2):
        for n, kind in enumerate(("near", "far", "mid")):
            made[f"crop_{kind}_{k}"] = crop(kind, k, 10 + 10 * n + k if n < 2 else 80 + k)
        made[f"grass_near_{k}"] = grass(True, 30 + k)
        made[f"grass_far_{k}"] = grass(False, 40 + k)
        made[f"flowers_{k}"] = flowers(50 + k)
        made[f"bush_{k}"] = bush(60 + k)
    for k, (flat, fine) in enumerate(((0.9, 12), (0.6, 12), (0.75, 12), (0.45, 28), (0.55, 28))):
        made[f"stone_{k}"] = stone(70 + k, flat, fine)
    print(json.dumps({k: m.write(k) for k, m in made.items()}, indent=1))


if __name__ == "__main__":
    main()
