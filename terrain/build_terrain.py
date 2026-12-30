"""The land around Point 174 for UE: heights, what lies on the ground, and the land outside up to the far hills.

    python fetch.py              once
    python build_terrain.py      -> out/  (about half a minute)

out/heights.r16      2017 x 2017, uint16, row = y from north to south; z = z0 + value * dz of terrain.json
out/ground.png       what covers the ground, 1 m: R crop, G rough grass, B bare stony ground; the rest is the track
out/fields.png       the parcels, 1 m: R height of the crop (255 = 1 m), G ripeness, B direction of the rows (255 = 180 deg)
out/soil.r8          0 hard, 1 firm field, 2 soft: 2016 x 2016 squares of 1 m, the kinds of TigerDrive
out/ring_*.glb       the land outside, east = X; UV 0 lies over outside_near.png (first ring) or outside_far.png
out/outside_*.png    its colours: reflectance measured by the satellite, as sRGB
out/terrain.json     all numbers
"""
from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage
from scipy.spatial import cKDTree

import heights as H

HERE = Path(__file__).parent
OUT = HERE / "out"
DZ = 1 / 256                              # m per step of the height map: 256 m in all, 4 mm fine


def grid(half: float, step: float):
    n = int(round(2 * half / step)) + 1
    axis = np.linspace(-half, half, n)
    return axis, *np.meshgrid(axis, axis, indexing="xy")          # [row = y from south, column = x]


def bilinear(axis_step: float, half: float, coarse: np.ndarray, x, y) -> np.ndarray:
    return ndimage.map_coordinates(coarse, [(y + half) / axis_step, (x + half) / axis_step], order=1, mode="nearest")


def gullies(p: dict, dem: H.Dem, x, y, rng) -> tuple[np.ndarray, np.ndarray]:
    """Depth (m) of the dry beds, and the area that drains there (m2)."""
    g, half, cell = p["gullies"], p["half"] + 1200, 4.0
    _, cx, cy = grid(half, cell)
    z = dem(cx, cy, curved=False)
    z = z + 0.10 * H.noise(z.shape, 30, cell, rng)                # else the beds run straight in steps of 45 deg
    area = H.drainage(z, cell)
    depth = np.where(area > g["from_area"], g["depth_at_1ha"] * (area / 1e4) ** g["power"], 0)
    depth = np.minimum(depth, g["most"])
    # each point of a bed gets its V of the depth there; the deepest one counts
    rows, cols = np.nonzero(depth)
    bed = np.stack([cx[rows, cols], cy[rows, cols]], axis=1)
    tree = cKDTree(bed)
    near, which = tree.query(np.stack([x.ravel(), y.ravel()], axis=1), k=6, distance_upper_bound=25, workers=-1)
    deep = np.append(depth[rows, cols], 0.0)[which]
    wide = np.maximum(deep * g["width_by_depth"], 3.0) / 2 + 1.0
    cut = (deep * np.exp(-(np.minimum(near, 1e3) / wide) ** 2)).max(axis=1).reshape(x.shape)
    return ndimage.gaussian_filter(cut, 1.5), np.append(area[rows, cols], 0.0)[which[:, 0]].reshape(x.shape)


def parcels(p: dict, x, y, rng) -> dict[str, np.ndarray]:
    """Fields of 1943: nothing shows them, so blocks along the track of the sizes that are usual there."""
    f = p["fields"]
    a = np.radians(f["direction"])
    # bend the straight grid a little; crossing rows of unequal fields
    u = x * np.cos(a) + y * np.sin(a) + 14 * H.noise(x.shape, 500, 1, rng)
    v = -x * np.sin(a) + y * np.cos(a) + 14 * H.noise(x.shape, 500, 1, rng)
    rows = np.cumsum(rng.uniform(*f["across"], 40)) - 1700
    row = np.searchsorted(rows, v)
    ident = np.zeros(x.shape, int)
    margin = np.full(x.shape, 1e3)
    for r in np.unique(row):
        ends = np.cumsum(rng.uniform(*f["along"], 30)) - 1700 - rng.uniform(0, 300)
        here = row == r
        k = np.searchsorted(ends, u[here])
        ident[here] = r * 100 + k
        edges = np.sort(np.concatenate([ends, [-9e3, 9e3]]))
        n = np.searchsorted(edges, u[here])
        margin[here] = np.minimum(u[here] - edges[n - 1], edges[n] - u[here])
    lines = np.sort(np.concatenate([rows, [-9e3, 9e3]]))
    n = np.searchsorted(lines, v)
    margin = np.minimum(margin, np.minimum(v - lines[n - 1], lines[n] - v))
    names, inverse = np.unique(ident, return_inverse=True)
    inverse = inverse.reshape(x.shape)
    kinds = list(f["kinds"])
    pick = rng.choice(len(kinds), len(names), p=[f["kinds"][k]["share"] for k in kinds])
    value = lambda key: np.array([f["kinds"][kinds[k]][key] for k in pick])
    height = value("height") * rng.uniform(0.88, 1.10, len(names))
    ripe = np.clip(value("ripe") + rng.uniform(-0.12, 0.12, len(names)), 0, 1)
    turn = np.where(rng.random(len(names)) < 0.7, 0.0, 90.0) + f["direction"]
    return {"height": height[inverse], "ripe": ripe[inverse], "rows": turn[inverse] % 180, "margin": margin,
            "sown": value("sown").astype(float)[inverse], "count": len(names)}


def write_glb(path: Path, name: str, points, normals, uv, triangles) -> None:
    """One indexed mesh; frame X east, Y north, Z up, turned to Y up as in cad/build_course.py."""
    up = lambda v: np.stack([v[:, 0], v[:, 2], -v[:, 1]], axis=1).astype("<f4")
    p = up(points)
    blobs = [p.tobytes(), up(normals).tobytes(), uv.astype("<f4").tobytes(), triangles.astype("<u4").tobytes()]
    views, at = [], 0
    for k, b in enumerate(blobs):
        views.append({"buffer": 0, "byteOffset": at, "byteLength": len(b), "target": 34963 if k == 3 else 34962})
        at += len(b)
    acc = [{"bufferView": k, "componentType": 5126, "count": len(p), "type": t} for k, t in enumerate(("VEC3", "VEC3", "VEC2"))]
    acc[0] |= {"min": p.min(axis=0).tolist(), "max": p.max(axis=0).tolist()}
    acc.append({"bufferView": 3, "componentType": 5125, "count": triangles.size, "type": "SCALAR"})
    doc = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"name": name, "mesh": 0}],
           "meshes": [{"name": name, "primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2},
                                                      "indices": 3, "material": 0}]}],
           "materials": [{"name": "land", "pbrMetallicRoughness": {"baseColorFactor": [0.15, 0.14, 0.08, 1], "metallicFactor": 0,
                                                                  "roughnessFactor": 1}}],
           "accessors": acc, "bufferViews": views, "buffers": [{"byteLength": at}]}
    text = json.dumps(doc, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    body = b"".join(blobs)
    path.write_bytes(struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(body)) +
                     struct.pack("<I4s", len(text), b"JSON") + text + struct.pack("<I4s", len(body), b"BIN\0") + body)


def rings(p: dict, dem: H.Dem) -> list[dict]:
    """Square frames round each other; the outer edge of each lies on the straight lines of the next, coarser one."""
    out, inner = [], p["half"]
    for k, (half, step) in enumerate(p["rings"]):
        axis, x, y = grid(half, step)
        z = dem(x, y)
        if k + 1 < len(p["rings"]):
            wide = p["rings"][k + 1][1]
            _, cx, cy = grid(half, wide)
            edge = np.maximum(np.abs(x), np.abs(y)) > half - 1e-6
            z[edge] = bilinear(wide, half, dem(cx, cy), x[edge], y[edge])
        gy, gx = np.gradient(z, step)
        normals = np.stack([-gx, -gy, np.ones_like(gx)], axis=-1)
        normals /= np.linalg.norm(normals, axis=-1, keepdims=True)
        cover = 4040 if k == 0 else p["rings"][-1][0] + 400
        uv = np.stack([(x + cover) / (2 * cover), (cover - y) / (2 * cover)], axis=-1)
        n = len(axis)
        a = np.arange(n * n).reshape(n, n)
        quads = np.stack([a[:-1, :-1], a[:-1, 1:], a[1:, 1:], a[1:, :-1]], axis=-1)
        middle = (axis[:-1] + axis[1:]) / 2
        hole = (np.abs(middle)[:, None] < inner) & (np.abs(middle)[None, :] < inner)
        quads = quads[~hole]
        triangles = np.concatenate([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])
        used, triangles = np.unique(triangles, return_inverse=True)
        triangles = triangles.reshape(-1, 3)
        points = np.stack([x, y, z], axis=-1).reshape(-1, 3)[used]
        name = f"ring_{k + 1}"
        write_glb(OUT / f"{name}.glb", name, points, normals.reshape(-1, 3)[used], uv.reshape(-1, 2)[used], triangles)
        out.append({"name": name, "half": half, "step": step, "triangles": len(triangles),
                    "box": [points.min(axis=0).tolist(), points.max(axis=0).tolist()]})
        inner = half
    return out


def to_srgb(linear: np.ndarray) -> np.ndarray:
    v = np.clip(linear, 0, 1)
    return np.round(255 * np.where(v < 0.0031308, 12.92 * v, 1.055 * v ** (1 / 2.4) - 0.055)).astype("u1")


def without_later(later: dict, linear: np.ndarray, half: float, name: str) -> np.ndarray:
    """The picture of the land without the motorway and the lakes behind dams that were not there in 1943."""
    rows, cols = np.mgrid[:linear.shape[0], :linear.shape[1]].astype(float)
    step = 2 * half / linear.shape[0]
    x, y = (cols + 0.5) * step - half, half - (rows + 0.5) * step
    take = lambda a, b: np.stack([ndimage.map_coordinates(linear[..., k], [(half - b) / step - 0.5, (a + half) / step - 0.5], order=1, mode="nearest")
                                  for k in range(3)], axis=-1)
    if name == "near":
        line, wide = np.array(later["motorway"]["line"], float), later["motorway"]["half_width"]
        long = np.r_[0, np.cumsum(np.hypot(*np.diff(line, axis=0).T))]
        fine = np.arange(0, long[-1], 2.0)
        line = ndimage.gaussian_filter1d(np.column_stack([np.interp(fine, long, line[:, k]) for k in (0, 1)]), 40, axis=0, mode="nearest")
        far, nearest = cKDTree(line).query(np.column_stack([x.ravel(), y.ravel()]))
        far, foot = far.reshape(x.shape), line[nearest].reshape(*x.shape, 2)
        # mirrored at the edge of the strip: the fields run on up to the middle
        out = np.stack([x, y], axis=-1) - foot
        out /= np.maximum(far, 1e-6)[..., None]
        new = take(foot[..., 0] + out[..., 0] * (2 * wide - far), foot[..., 1] + out[..., 1] * (2 * wide - far))
        return np.where((far < wide)[..., None], new, linear)
    picture = linear.copy()
    for lake in later["lakes"]:
        west, east, south, north = lake["box"]
        smooth = ndimage.gaussian_filter(linear, (2, 2, 0))
        grey = linear[..., 1]
        mean = ndimage.uniform_filter(grey, 7)
        rough = np.sqrt(np.maximum(ndimage.uniform_filter(grey * grey, 7) - mean ** 2, 0)) / mean
        red, green, blue = np.moveaxis(smooth, -1, 0)
        water = (green > 1.08 * red) & ((rough < 0.06) | (blue > 0.88 * red))            # green, and even or bluish
        water &= (x > west) & (x < east) & (y > south) & (y < north)
        water = ndimage.binary_opening(water, iterations=2)
        label, count = ndimage.label(water)
        sizes = ndimage.sum(water, label, range(1, count + 1))
        water = ndimage.binary_dilation(np.isin(label, 1 + np.flatnonzero(sizes > 0.04 * sizes.max())), iterations=5)
        soft = np.clip(ndimage.gaussian_filter(ndimage.binary_dilation(water, iterations=2).astype(float), 2), 0, 1)[..., None]
        picture = picture * (1 - soft) + take(x + lake["from"][0], y + lake["from"][1]) * soft
        print("lake:", round(water.sum() * step * step / 1e6, 1), "km2")
    return picture


def main() -> None:
    p = yaml.safe_load((HERE / "tunisia.yaml").read_text(encoding="utf-8"))
    rng = np.random.default_rng(174)
    centre, half = p["centre"]["value"], p["half"]
    dem = H.Dem(HERE / "data/dem.npz", centre, p["curvature_radius"])
    OUT.mkdir(exist_ok=True)

    axis, x, y = grid(half, 1.0)
    base = dem(x, y)
    slope = np.hypot(*np.gradient(ndimage.gaussian_filter(base, 6)))

    # ---- what the ground is: pale, stony places from the image of 2026 (the rock has not moved), crop elsewhere
    image = np.load(HERE / "data/image_near.npz")
    rgb = image["rgb"].astype(float)
    pale = rgb.sum(axis=0) / 3 - 0.35 * (rgb[1] - rgb[0])
    pale = ndimage.gaussian_filter(pale, 2.2)                     # 22 m: without the terraces and roads of today
    at = image["half"] - 5
    pale = ndimage.map_coordinates(pale, [(at - y) / 10, (x + at) / 10], order=3, mode="nearest")
    lo, mid, hi = np.percentile(pale, [10, 60, 97])
    edge = 0.10 * H.noise(x.shape, 60, 1, rng) + 0.07 * H.noise(x.shape, 14, 1, rng)
    stony = np.clip((pale - lo) / (hi - lo) + edge + 0.9 * (slope - 0.10), 0, 1.3)
    summit = np.exp(-(np.hypot(x - 200, y - 230) / 130) ** 2)     # the photographs show bare limestone up there
    stony = stony + 0.35 * summit
    bare = H.smoothstep(stony, 0.80, 1.05)
    rough = H.smoothstep(stony, 0.52, 0.66)

    # ---- heights
    cut, area = gullies(p, dem, x, y, rng)
    z = base - cut
    small = np.zeros_like(z)
    for length, on_field, on_rough in p["relief"]["waves"]:
        small += H.noise(z.shape, length, 1, rng) * (on_field + (on_rough - on_field) * rough)
    z += small
    bed = H.smoothstep(cut, 0.25, 0.6)
    rough = np.maximum(rough, bed)

    t = p["track"]
    line = H.along(t["line"])
    inside = np.abs(line).max(axis=1) < half + 60
    line = line[inside]
    level = dem(line[:, 0], line[:, 1])
    # over a bed the track goes through a shallow ford: it follows the ground, but evened out
    level = ndimage.gaussian_filter1d(level, t["level_over"] / 2, mode="nearest") + 0.05
    far, which = cKDTree(line).query(np.stack([x.ravel(), y.ravel()], axis=1), distance_upper_bound=40, workers=-1)
    far = np.minimum(far, 1e3).reshape(x.shape)
    level = np.append(level, 0.0)[which].reshape(x.shape)
    on = 1 - H.smoothstep(far, t["width"] / 2, t["width"] / 2 + t["shoulder"])
    ruts = t["rut_depth"] * np.exp(-((far - t["rut_gauge"] / 2) / 0.35) ** 2)
    z = z * (1 - on) + (level - ruts) * on
    # the edge of a cart track is not a ruler's
    track = 1 - H.smoothstep(far + 0.35 * H.noise(x.shape, 9, 1, rng), t["width"] / 2 - 0.4, t["width"] / 2 + 0.6)
    verge = (1 - H.smoothstep(far, t["width"] / 2 + 0.5, t["width"] / 2 + 4.0)) * (1 - track)
    rough = np.maximum(rough, verge)

    # ---- the border meets the first ring: straight between its points
    size, step = p["rings"][0]
    _, rx, ry = grid(half, step)
    coarse = bilinear(step, half, dem(rx, ry), x, y)
    border = H.smoothstep(np.maximum(np.abs(x), np.abs(y)), half - 40, half)
    z = z * (1 - border) + coarse * border

    z0 = float(np.floor(z.min()))
    steps = np.round((z - z0) / DZ)
    if steps.max() > 65535:
        raise RuntimeError("the heights do not fit")
    steps[::-1].astype("<u2").tofile(OUT / "heights.r16")

    field = parcels(p, x, y, rng)
    fallow = 1 - field["sown"] * H.smoothstep(field["margin"] + 0.5 * H.noise(x.shape, 6, 1, rng), 0.6, 1.6)
    rough = np.maximum(rough, fallow)
    crop = (1 - rough) * (1 - bare)
    grass = rough * (1 - bare)
    cover = np.stack([crop * (1 - track), grass * (1 - track), bare * (1 - track), track], axis=-1)
    cover8 = np.round(255 * cover / cover.sum(axis=-1, keepdims=True)).astype("u1")[::-1]

    middle = lambda a: (a[:-1, :-1] + a[1:, :-1] + a[:-1, 1:] + a[1:, 1:]) / 4
    soil = np.ones((2 * half, 2 * half), "u1")
    soil[middle(track) > 0.5] = 0
    soil[(middle(bare) > 0.6)] = 0
    if p["gullies"]["damp"]:
        soil[(middle(area.astype(float)) > 6e4) & (middle(cut) > 0.45) & (middle(track) < 0.3)] = 2   # damp silt in the larger beds
    soil[::-1].tofile(OUT / "soil.r8")

    plants = np.stack([255 * field["height"], 255 * field["ripe"], 255 * field["rows"] / 180], axis=-1)[::-1]
    # textures of 2048 points over the square; UE wants powers of two to stream them
    to_2k = lambda a, how: Image.fromarray(a).resize((2048, 2048), how)
    to_2k(cover8[..., :3], Image.BILINEAR).save(OUT / "ground.png")
    to_2k(np.round(plants).astype("u1"), Image.NEAREST).save(OUT / "fields.png")
    for name, side in (("near", 2048), ("far", 4096)):
        # the colours of the satellite image: 255 is a reflectance of 0.355
        data = np.load(HERE / f"data/image_{name}.npz")
        linear = data["rgb"].transpose(1, 2, 0) / 255 * 0.355
        linear = without_later(p["later"], linear, float(data["half"]), name)
        Image.fromarray(to_srgb(linear)).resize((side, side), Image.BICUBIC).save(OUT / f"outside_{name}.png")

    np.savez_compressed(OUT / "work.npz", z=z.astype("f4"), base=base.astype("f4"), cut=cut.astype("f4"), cover=cover8, soil=soil[::-1])
    info = {"half": half, "size": len(axis), "z0": z0, "dz": DZ, "lowest": float(z.min()), "highest": float(z.max()),
            "centre_utm32n": centre, "places": {}, "track": line[::5].round(2).tolist(),
            "cover_share": dict(zip(("crop", "grass", "bare", "track"), (cover8.reshape(-1, 4).mean(axis=0) / 255).round(3).tolist())),
            "soil_share": [round(float((soil == k).mean()), 4) for k in range(3)], "parcels": field["count"], "rings": rings(p, dem),
            "credit": p["sources"]["credit"].strip()}
    for name, latlon in p["places"].items():
        a, b = H.place(centre, latlon)
        near = np.hypot(x - a, y - b) < 60
        k = np.argmax(np.where(near, z, -1e9))
        info["places"][name] = {"x": round(a, 1), "y": round(b, 1), "z": round(float(z[int(round(b)) + half, int(round(a)) + half]), 2),
                                "highest_within_60m": [float(x.flat[k]), float(y.flat[k]), round(float(z.flat[k]), 2)]}
    (OUT / "terrain.json").write_text(json.dumps(info, indent=1), encoding="utf-8")
    print(json.dumps({k: v for k, v in info.items() if k != "track"}, indent=1))


if __name__ == "__main__":
    main()
