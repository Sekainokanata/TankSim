"""Texture maps of the paint, markings, dust and wear of Tiger 131.

usage: python build_looks.py [output_dir]

Run build_vehicle.py into the same output_dir first. Needs numpy, scipy, pillow, pyyaml and
embreex. The maps change only when params/looks.yaml or the outside of the vehicle changes, so they are
kept in the repository (looks/textures) and the normal way CAD -> Blender -> Unreal does not need this script.

Writes looks/textures/:
  tiger131_masks.png   atlas (tiger_cad/looks.py): R second camouflage colour, G dust, B wear of edges and
                       contact faces, A soot, oil and dirt in corners
  tiger131_marks.png   same atlas: distance to the edge of the markings, 0.5 = edge, R red, G white, B black
  surface.png          tile: RG slope of a cast skin, BA slope of a fine sprayed or rolled skin
  noise.png            tile: R soft blotches, G ragged patches (chips), B scratches, A fine grain;
                       R, G and A are spread evenly over 0..1, so that a threshold is a share of the area
and output_dir/vehicle/looks_report.json.
"""
from __future__ import annotations

import json
import struct
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image, ImageChops, ImageDraw
from scipy import ndimage as nd

from tiger_cad import looks

DEST = Path(__file__).resolve().parent / "looks" / "textures"
PX, MM = looks.ATLAS_PX, looks.MM_PER_PX
SDF_MM = 24.0               # distance from the edge to the end of the scale
AO_RAYS, AO_FAR = 32, 700.0  # mm
TILE = 1024


# ---- noise --------------------------------------------------------------------

def even(a: np.ndarray) -> np.ndarray:
    """Same order of values, evenly spread over 0..1."""
    r = np.empty(a.size, np.float32)
    r[np.argsort(a, axis=None, kind="stable")] = np.linspace(0, 1, a.size, dtype=np.float32)
    return r.reshape(a.shape)


def band(rng, n: int, low: float, high: float, slope: float = 1.0) -> np.ndarray:
    """Periodic noise with waves between `low` and `high` cycles per tile."""
    f = np.hypot(np.fft.fftfreq(n)[:, None] * n, np.fft.rfftfreq(n)[None, :] * n)
    amp = np.where(f > 0, 1 / np.maximum(f, 1) ** slope, 0) * np.exp(-(f / high) ** 4) * (1 - np.exp(-(f / low) ** 4))
    a = np.fft.irfft2(np.fft.rfft2(rng.standard_normal((n, n))) * amp, s=(n, n))
    return (a / a.std()).astype(np.float32)


def slope(h: np.ndarray, scale: float) -> tuple[np.ndarray, np.ndarray]:
    gx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) / 2
    gy = (np.roll(h, 1, 0) - np.roll(h, -1, 0)) / 2            # up in the picture
    s = scale / np.sqrt((gx.var() + gy.var()) / 2)
    return tuple(np.clip(0.5 - g * s, 0, 1) for g in (gx, gy))


def tiles() -> None:
    rng = np.random.default_rng(131)
    cast = band(rng, TILE, 24, 90, 0.6)
    cast = cast + 0.5 * np.abs(band(rng, TILE, 40, 160, 0.4))
    fine = band(rng, TILE, 120, 420, 0.0)
    save("surface", [*slope(cast, 0.16), *slope(fine, 0.14)])
    blotch = even(band(rng, TILE, 1.5, 40, 1.6))
    ragged = even(band(rng, TILE, 6, 330, 1.05) + 0.35 * band(rng, TILE, 60, 400, 0.3))
    # scratches: short straight lines, drawn over the edges of the tile
    big = Image.new("L", (3 * TILE, 3 * TILE))
    d = ImageDraw.Draw(big)
    for _ in range(420):
        x, y, a = *(rng.random(2) * TILE), rng.normal(0.15, 0.7)
        half, v = rng.gamma(2, 22), int(rng.integers(60, 256))
        for i in range(3):
            for j in range(3):
                cx, cy = x + i * TILE, y + j * TILE
                d.line([cx - half * np.cos(a), cy - half * np.sin(a), cx + half * np.cos(a), cy + half * np.sin(a)], fill=v)
    scratch = np.asarray(big.crop((TILE, TILE, 2 * TILE, 2 * TILE)), np.float32) / 255
    grain = even(band(rng, TILE, 60, 500, 0.2))
    save("noise", [blotch, ragged, scratch, grain])


def save(name: str, channels) -> None:
    a = np.stack([(np.clip(c, 0, 1) * 255 + 0.5).astype(np.uint8) for c in channels], -1)
    if a.shape[2] == 4:
        a[..., 3] = np.maximum(a[..., 3], 1)          # Unreal paints over the colours of points with alpha 0
    Image.fromarray(a).save(DEST / f"{name}.png")


class Solid:
    """Noise in space, so that it runs on over the edges of the charts. Values about -1..1."""

    def __init__(self, seed: int, n: int = 48):
        self.g = nd.gaussian_filter(np.random.default_rng(seed).standard_normal((n, n, n)), 0.7, mode="wrap").astype(np.float32)
        self.g /= self.g.std() * 1.6

    def __call__(self, p: np.ndarray, wave: float) -> np.ndarray:
        return nd.map_coordinates(self.g, (p / wave).T + 7.3, order=1, mode="grid-wrap")


# ---- geometry -------------------------------------------------------------------

def read_glb(path: Path) -> np.ndarray:
    """Triangles (n, 3, 3) in mm in the axes of the CAD part (the file is in m, Y up)."""
    b = path.read_bytes()
    n = struct.unpack("<I", b[12:16])[0]
    j, blob = json.loads(b[20:20 + n]), b[28 + n:]

    def array(k):
        a = j["accessors"][k]
        v = j["bufferViews"][a["bufferView"]]
        at = v.get("byteOffset", 0) + a.get("byteOffset", 0)
        kind = {5123: "<u2", 5125: "<u4", 5126: "<f4"}[a["componentType"]]
        width = {"SCALAR": 1, "VEC3": 3}[a["type"]]
        return np.frombuffer(blob, kind, a["count"] * width, at).reshape(-1, width)

    def matrix(node):
        if "matrix" in node:
            return np.array(node["matrix"], float).reshape(4, 4).T
        m = np.eye(4)
        x, y, z, w = node.get("rotation", (0, 0, 0, 1))
        m[:3, :3] = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                              [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                              [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]) * node.get("scale", (1, 1, 1))
        m[:3, 3] = node.get("translation", (0, 0, 0))
        return m

    out = []

    def walk(k, up):
        node = j["nodes"][k]
        m = up @ matrix(node)
        if "mesh" in node:
            for q in j["meshes"][node["mesh"]]["primitives"]:
                v = array(q["attributes"]["POSITION"]) @ m[:3, :3].T + m[:3, 3]
                out.append(v[array(q["indices"]).reshape(-1, 3).astype(int)])
        for c in node.get("children", []):
            walk(c, m)

    for k in j["scenes"][j.get("scene", 0)]["nodes"]:
        walk(k, np.eye(4))
    t = np.concatenate(out) * 1000
    return np.stack([t[..., 0], -t[..., 2], t[..., 1]], -1)            # Y up -> Z up


def scene(tris: np.ndarray):
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene
    s = EmbreeScene()
    TriangleMesh(s, tris.astype(np.float32))
    return s


def shoot(s, o: np.ndarray, d: np.ndarray, far=None) -> dict:
    """Rays in parallel slices. Distances (inf: no hit) and triangle numbers."""
    parts = np.array_split(np.arange(len(o)), max(1, len(o) // 200000))

    def one(i):
        r = s.run(o[i].astype(np.float32), d[i].astype(np.float32), query="INTERSECT", output=True,
                  dists=None if far is None else np.full(len(i), far, np.float32))
        return np.where(r["primID"] < 0, np.inf, r["tfar"]), r["primID"]
    with ThreadPoolExecutor(4) as pool:
        got = list(pool.map(one, parts))
    return np.concatenate([g[0] for g in got]), np.concatenate([g[1] for g in got])


class Chart:
    def __init__(self, name: str):
        self.name = name
        self.family, d, u, v, lo, size, at, k = looks.CHARTS[name]
        self.d, self.u, self.v = (np.array(a, float) for a in (d, u, v))
        self.x0, self.y0 = round(at[0] / MM), round(at[1] / MM)
        # sample points at the pixel centres of the atlas
        x1, y1 = int((at[0] + size[0] * k) / MM), int((at[1] + size[1] * k) / MM)
        self.shape = (y1 - self.y0, x1 - self.x0)
        self.mm = MM / k
        a = lo[0] + ((np.arange(self.x0, x1) + 0.5) * MM - at[0]) / k
        b = lo[1] + size[1] - ((np.arange(self.y0, y1) + 0.5) * MM - at[1]) / k
        self.a, self.b = np.meshgrid(a, b)

    def look(self, s, tris, normals) -> None:
        """Position, normal and edges of what the chart shows."""
        o = self.a.reshape(-1, 1) * self.u + self.b.reshape(-1, 1) * self.v + self.d * 9000
        t, k = shoot(s, o, np.broadcast_to(-self.d, o.shape))
        self.hit = k >= 0
        t[~self.hit] = 9000
        self.p = o - self.d * t[:, None]
        self.n = np.where(self.hit[:, None], normals[k], self.d)
        self.n *= np.sign(np.sum(self.n * self.d, 1) + 1e-9)[:, None]
        h, w = self.shape
        p, n, hit = self.p.reshape(h, w, 3), self.n.reshape(h, w, 3), self.hit.reshape(h, w)
        # an edge that sticks out: the neighbour lies below the face, or there is none
        edge = np.zeros(self.shape, np.float32)
        for step in sorted({max(1, round(r / self.mm)) for r in (3, 7, 14, 24)}):
            weight = np.exp(-step * self.mm / 15)
            for dy, dx in ((0, step), (0, -step), (step, 0), (-step, 0)):
                q = np.roll(p, (dy, dx), (0, 1))
                gone = ~np.roll(hit, (dy, dx), (0, 1))
                below = -np.sum((q - p) * n, -1)
                edge = np.maximum(edge, weight * np.where(gone, 1, np.clip(below / (0.4 * step * self.mm) - 0.3, 0, 1)))
        self.edge = np.where(hit, edge, 0)

    def occlusion(self, s) -> None:
        """Share of the sky that near parts hide, at a quarter of the points."""
        h, w = self.shape
        i = np.arange(h * w).reshape(h, w)[::2, ::2]
        small = i.shape
        i = i.ravel()
        n, p, rng = self.n[i], self.p[i], np.random.default_rng(5)
        total = np.zeros(len(i), np.float32)
        use = np.nonzero(self.hit[i])[0]
        for _ in range(AO_RAYS):
            d = rng.standard_normal((len(use), 3))
            d = n[use] + d / np.linalg.norm(d, axis=1, keepdims=True) * 0.999      # cosine weighted
            d /= np.linalg.norm(d, axis=1, keepdims=True)
            t, _ = shoot(s, p[use] + n[use] * 0.6, d, AO_FAR)
            total[use] += np.where(t < AO_FAR, 1 - t / AO_FAR, 0)
        a = nd.gaussian_filter((total / AO_RAYS).reshape(small), 1.2)
        self.hidden = np.repeat(np.repeat(a, 2, 0), 2, 1)[:h, :w].astype(np.float32)
        self.hidden = nd.gaussian_filter(self.hidden, 1.0)


# ---- paint ------------------------------------------------------------------------

def ramp(x, a, b):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def patches(p: np.ndarray, blobs, warp: float, n1: Solid) -> np.ndarray:
    """Distance (mm, about) into the nearest grey-green patch, negative outside."""
    q = p + warp * np.stack([n1(p + k * 911.0, 700) + 0.45 * n1(p - k * 577.0, 230) for k in range(3)], -1)
    best = np.full(len(p), -1e9, np.float32)
    for x, y, z, rx, ry, rz in blobs:
        r = np.sqrt((((q - (x, y, z)) / (rx, ry, rz)) ** 2).sum(1))
        best = np.maximum(best, (1 - r) * (rx + ry + rz) / 3)
    return best


def outside(c: Chart, raw: dict, shift: float, n1: Solid, n2: Solid) -> list[np.ndarray]:
    """Masks of hull and turret."""
    w = {k: v["value"] for k, v in raw["weather"].items()}
    cam = {k: v["value"] for k, v in raw["camouflage"].items()}
    f, p, n = "hull" if c.family == "hull" else "turret", c.p, c.n
    depth = patches(p, cam[f"{f}_patches"], cam["warp"], n1) + shift
    camo = ramp(depth, -cam["fade"] / 2, cam["fade"] / 2)
    x, y, z = p.T
    up, hidden = np.clip(n[:, 2], 0, 1), c.hidden.ravel()
    low = 1 - ramp(z, 700, 1750)
    cloud = 0.5 + 0.5 * n2(p, 420) + 0.25 * n2(p, 110)
    dust = w["dust_side"] + w["dust_up"] * up ** 1.5 + w["dust_low"] * low * (1 - up) + 0.35 * hidden * (1 - up)
    dust *= 0.72 + 0.5 * np.clip(cloud, 0, 1)
    # rain and hands draw lines down the sides
    side = (1 - up) * np.where(np.abs(n[:, 2]) < 0.6, 1, 0)
    along = np.stack([x, y, z * 0.045], -1)
    lines = ramp(n2(along, 46), 0.25, 1.1) * ramp(n2(along + 333.0, 170), -0.4, 0.5)
    dust *= 1 - 0.35 * lines * side
    if f == "turret":
        dust *= w["dust_turret"]
    wear = w["edge"] * c.edge.ravel() * np.clip(0.75 + 0.8 * n2(p, 260), 0.1, 1.5)
    # where the crew climbs and stands
    tread = np.zeros(len(p), np.float32)
    for cx, cy, r in ((-200, 900, 480), (-200, -900, 480), (700, 0, 700), (-2360, 540, 420), (-2030, -650, 420), (-3600, 0, 700)):
        tread = np.maximum(tread, 1 - ramp(np.hypot(x - cx, y - cy), 0.4 * r, r))
    wear += 0.07 * tread * up
    grime = 0.85 * hidden ** 1.3 + 0.35 * lines * side
    # soot of the gun and of the exhausts, oil below the filler caps and round the engine hatch
    if f == "turret":
        soot = w["soot"] * ramp(x, 2830, 3120) * (0.72 + 0.28 * np.clip(n2(p, 90), 0, 1))
    else:
        soot = np.zeros(len(p))
        for cy in (375, -375):
            r = np.hypot(np.hypot(x + 4840, y - cy), np.maximum(0, 1960 - z) * 0.55)
            soot = np.maximum(soot, w["soot"] * (1 - ramp(r, 90, 520)))
        for cx, cy in ((-3122, 1030), (-3122, -1030)):
            grime = np.maximum(grime, 0.55 * (1 - ramp(np.hypot(x - cx, y - cy) * (1 + 0.4 * n2(p, 120)), 90, 330)) * up)
    dust *= (1 - 0.5 * np.clip(grime, 0, 1) * (1 - 0.5 * up)) * (1 - 0.85 * soot)
    grime = np.maximum(grime, soot)
    return [camo, dust, wear, grime]


def running(c: Chart, raw: dict, n2: Solid) -> list[np.ndarray]:
    """Masks of the parts of the running gear, in the axes of the part."""
    w = {k: v["value"] for k, v in raw["weather"].items()}
    p, hidden, edge = c.p, c.hidden.ravel(), c.edge.ravel()
    x, y, z = p.T
    cloud = np.clip(0.5 + 0.6 * n2(p, 160) + 0.3 * n2(p, 45), 0, 1)
    r = np.hypot(x, y)
    if c.family == "link":
        # cast steel without paint: faces that touch the ground, the wheels and the sprocket shine
        wear = 0.45 * edge
        dust = 0.35 + 0.45 * hidden + 0.3 * cloud
        if c.name == "link_ground":
            top = ramp(-z, 55, 74)                                 # the bars that stand on the ground
            wear = np.maximum(wear, 0.85 * top)
            dust = np.where(top > 0, dust * (1 - 0.8 * top), dust) + 0.35 * (1 - top)
        elif c.name == "link_inside":
            top = np.exp(-((z - np.median(z[c.hit])) / 6) ** 2)
            wear = np.maximum(wear, 0.4 * top * (0.4 + 0.6 * cloud))
            horn = ramp(z, 45, 80)
            wear, dust = np.maximum(wear, 0.6 * horn), dust * (1 - 0.6 * horn)
        return [np.zeros(len(p)), dust, wear, 0.8 * hidden]
    dust = w["dust_wheel"] * (0.72 + 0.4 * cloud) + 0.25 * hidden
    wear = 0.7 * w["edge"] * edge
    grime = 0.7 * hidden ** 1.2
    if c.family == "wheel":
        spokes = np.arctan2(y, x)
        # grease thrown out of the hub, and the running face of the tyre rubbed clean
        ring = np.stack([spokes * 160, r * 0.12, 0 * r], -1)
        grime = np.maximum(grime, (1 - ramp(r + 45 * n2(ring, 40), 85, 210)) * 0.65)
        rim = ramp(r, 385, 399)
        dust, wear = dust * (1 - 0.55 * rim), np.maximum(wear, 0.5 * rim)
    elif c.family == "sprocket":
        tooth = ramp(r, 395, 425)
        wear, dust = np.maximum(wear, 0.95 * tooth), dust * (1 - 0.75 * tooth)
    elif c.family == "idler":
        rim = ramp(r, 325, 346)
        wear, dust = np.maximum(wear, 0.8 * rim), dust * (1 - 0.6 * rim)
    return [np.zeros(len(p)), dust, wear, grime]


# ---- markings -----------------------------------------------------------------------

class Stencil:
    """Drawing at 1 px = `mm`, turned into distances and laid into the atlas."""

    def __init__(self, chart: Chart, cx: float, cz: float, half: float, mm: float = 0.8):
        self.c, self.cx, self.cz, self.half, self.mm = chart, cx, cz, half, mm
        n = int(2 * half / mm)
        self.im = {k: Image.new("L", (n, n)) for k in "rwb"}

    def px(self, pts):
        return [((a + self.half) / self.mm, (self.half - b) / self.mm) for a, b in pts]

    def poly(self, k, pts, fill=255):
        ImageDraw.Draw(self.im[k]).polygon(self.px(pts), fill=fill)

    def box(self, k, w, h, fill=255):
        self.poly(k, [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)], fill)

    def stroke(self, k, pts, width):
        ImageDraw.Draw(self.im[k]).line(self.px(pts), fill=255, width=round(width / self.mm), joint="curve")

    def lay(self, out: np.ndarray) -> None:
        c = self.c
        col = (c.a - self.cx + self.half) / self.mm - 0.5
        row = (self.half - (c.b - self.cz)) / self.mm - 0.5
        ys, xs = np.nonzero((np.abs(c.a - self.cx) < self.half) & (np.abs(c.b - self.cz) < self.half))
        at = np.stack([row[ys, xs], col[ys, xs]])
        for k, im in enumerate(self.im.values()):
            m = np.asarray(im) > 127
            if m.any():
                d = (nd.distance_transform_edt(m) - nd.distance_transform_edt(~m)) * self.mm
                v = np.clip(0.5 + 0.5 * nd.map_coordinates(d, at, order=1, mode="nearest") / SDF_MM, 0, 1)
                t = out[..., k]
                t[c.y0 + ys, c.x0 + xs] = np.maximum(t[c.y0 + ys, c.x0 + xs], v)


def digit(s: Stencil, k: str, which: str, x: float, h: float, w: float) -> None:
    """Upright numerals drawn with a brush of one width, as in the photographs."""
    r, t = h / 2, w / 2
    if which == "1":
        s.stroke(k, [(x, -r), (x, r - t * 0.3), (x - 0.24 * h, r - 0.26 * h)], w)
        return
    a = 0.235 * h                                         # half the width of the 3
    up, dn = 0.245 * h, 0.255 * h
    arc = lambda cy, ry, a0, a1: [(x + (a - t) * np.cos(q), cy + (ry - t) * np.sin(q)) for q in np.radians(np.linspace(a0, a1, 40))]  # noqa: E731
    s.stroke(k, arc(r - up, up, 155, -90), w)
    s.stroke(k, arc(-r + dn, dn + t, 90, -155), w)


def markings(charts: dict, raw: dict) -> np.ndarray:
    m = {k: v["value"] for k, v in raw["markings"].items()}
    out = np.zeros((PX, PX, 3), np.float32)

    def cross(chart, a, b):
        s, size = Stencil(charts[chart], a, b, 170), m["cross_size"]
        core, line = m["cross_core"] * size, m["cross_outline"]
        wide = core + 2 * m["cross_white"] * size
        for w, h in ((wide, size), (size, wide)):
            s.box("b", w + 2 * line, h + 2 * line)
            s.box("w", w, h)
        for w, h in ((core, size + 2 * line), (size + 2 * line, core)):
            s.box("w", w, h, 0)
        s.im["b"] = ImageChops.subtract(s.im["b"], s.im["w"])
        s.lay(out)

    def company(chart, a, b):
        s, le, h = Stencil(charts[chart], a, b, 170), m["rhomb_length"], m["rhomb_height"]
        lean = 0.35 * h
        s.poly("w", [(-le / 2, -h / 2), (le / 2 - lean, -h / 2), (le / 2, h / 2), (-le / 2 + lean, h / 2)])
        s.poly("w", [(-le * 0.10 - 5, -h / 2), (-le * 0.10 + 5, -h / 2), (le * 0.10 + 5, h / 2), (le * 0.10 - 5, h / 2)], 0)
        s.poly("r", [(-le * 0.10 - 5, -h / 2), (-le * 0.10 + 5, -h / 2), (le * 0.10 + 5, h / 2), (le * 0.10 - 5, h / 2)])
        digit(s, "w", "1", le / 2 + 0.42 * m["rhomb_digit"], m["rhomb_digit"], 9)
        s.lay(out)

    def number(chart, a, b):
        h, w = m["digit_height"], m["digit_stroke"]
        s = Stencil(charts[chart], a, b, 330)
        for which, x in (("1", -0.62), ("3", 0.0), ("1", 0.62)):
            digit(s, "r", which, x * h, h, w)
        s.lay(out)

    # the left charts run from the front to the rear: right = -X
    cross("hull_left", -m["cross_centre_x"], m["cross_centre_z"])
    cross("hull_right", m["cross_centre_x"], m["cross_centre_z"])
    cross("hull_rear", -m["rear_cross_y"], m["rear_cross_z"])
    company("hull_left", -m["rhomb_x"], m["rhomb_z"])
    company("hull_right", m["rhomb_x"], m["rhomb_z"])
    company("hull_rear", -m["rhomb_rear_y"], m["rhomb_rear_z"])
    number("turret_left", -m["digit_left_x"], m["digit_z"])
    number("turret_right", m["digit_right_x"], m["digit_z"])
    number("bin_rear", 0.0, m["digit_bin_z"])
    return out


# ---- all --------------------------------------------------------------------------------

def main(out: Path) -> None:
    start = time.time()
    DEST.mkdir(parents=True, exist_ok=True)
    raw = looks.raw()
    tiles()
    data = json.loads((out / "vehicle" / "assembly_vehicle.json").read_text(encoding="utf-8"))
    soup: dict[str, list] = {}
    for i in data["instances"]:
        f = looks.family(i["mesh"])
        if f is None:
            continue
        own = f not in looks.IN_PLACE
        if own and i["mesh"] in soup.get(f + "/done", []):
            continue
        t = read_glb(out / data["meshes"][i["mesh"]]["glb"])
        if own:
            soup.setdefault(f + "/done", []).append(i["mesh"])
        else:
            m = np.array(i["matrix"])
            t = t @ m[:3, :3].T + m[:3, 3]
        soup.setdefault(f, []).append(t)
    soup = {k: np.concatenate(v) for k, v in soup.items() if not k.endswith("/done")}
    vehicle = np.concatenate([soup[f] for f in looks.IN_PLACE])
    charts, scenes = {n: Chart(n) for n in looks.CHARTS}, {}
    for f, t in soup.items():
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
        scenes[f] = (scene(t), t, n)
    around = scene(vehicle)
    for c in charts.values():
        c.look(*scenes[c.family])
        c.occlusion(around if c.family in looks.IN_PLACE else scenes[c.family][0])
    print(f"geometry {time.time() - start:.0f} s")

    # move the edge of the patches until they cover the ordered share of what one sees
    n1, n2 = Solid(17), Solid(29)
    cam = {k: v["value"] for k, v in raw["camouflage"].items()}
    report = {"camouflage": {}}
    shift = {}
    for f in ("hull", "turret"):
        depth = np.concatenate([patches(c.p[c.hit][::7], cam[f"{f}_patches"], cam["warp"], n1)
                                for c in charts.values() if c.family == f and c.name != "hull_bottom"])
        shift[f] = -float(np.quantile(depth, 1 - cam["second_share"]))
        report["camouflage"][f] = {"patches_grown_by_mm": round(shift[f], 1),
                                   "share_as_drawn": round(float((depth > 0).mean()), 3), "share": cam["second_share"]}
    shift["bin"] = shift["turret"]
    masks = np.zeros((PX, PX, 4), np.float32)
    for c in charts.values():
        ch = outside(c, raw, shift[c.family], n1, n2) if c.family in looks.IN_PLACE else running(c, raw, n2)
        img = np.stack([np.clip(a, 0, 1) for a in ch], -1).reshape(*c.shape, 4).astype(np.float32)
        hit = c.hit.reshape(c.shape)
        report.setdefault("mean", {})[c.name] = dict(zip(("camo", "dust", "wear", "grime"), img[hit].mean(0).round(3).tolist()))
        if not hit.all():                              # carry the values on over the outline
            near = nd.distance_transform_edt(~hit, return_distances=False, return_indices=True)
            img = img[near[0], near[1]]
        h, w = c.shape
        masks[c.y0:c.y0 + h, c.x0:c.x0 + w] = img
    save("tiger131_masks", np.moveaxis(masks, -1, 0))
    save("tiger131_marks", np.moveaxis(markings(charts, raw), -1, 0))
    report["files_MB"] = {f.name: round(f.stat().st_size / 1e6, 2) for f in sorted(DEST.glob("*.png"))}
    report["seconds"] = round(time.time() - start)
    (out / "vehicle" / "looks_report.json").write_text(json.dumps(report, indent=1), encoding="utf-8")
    print(json.dumps(report, indent=1))


if __name__ == "__main__":
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path("out"))
