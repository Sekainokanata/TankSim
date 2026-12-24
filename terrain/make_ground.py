"""Close-up pictures of four kinds of ground, made by calculation: no photographs, nothing to license.

    python make_ground.py        -> out/ground/<name>_color.png and _shape.png (about a minute)

Each repeats without a seam. color: sRGB, shaded only in the gaps; shape: normal x, normal y (UE: green down), roughness.
use_materials.py puts photographs in their place, in the same layout and with the same mean colour.
"""
from __future__ import annotations

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage

from build_terrain import to_srgb
from heights import noise, smoothstep

SIZE = 2048
OUT = Path(__file__).parent / "out/ground"

# side m; soil: linear colour; lumps and stones: (how many per m2, smallest and largest radius m, colour, spread, how far it stands out)
KINDS = {
    "crop": dict(side=2.5, seed=1, soil=(0.150, 0.105, 0.066), wave=[(0.5, 0.012), (0.12, 0.006), (0.03, 0.0025), (0.008, 0.0008)],
                 pieces=[(900, 0.006, 0.045, (0.155, 0.108, 0.068), 0.10, 0.75), (16, 0.006, 0.022, (0.36, 0.33, 0.27), 0.12, 0.6)], straw=60, cracks=0.35),
    "rough": dict(side=2.5, seed=2, soil=(0.200, 0.155, 0.100), wave=[(0.6, 0.016), (0.15, 0.007), (0.03, 0.0025), (0.008, 0.0008)],
                  pieces=[(260, 0.005, 0.030, (0.205, 0.158, 0.102), 0.10, 0.6), (70, 0.006, 0.055, (0.40, 0.37, 0.30), 0.14, 0.55)], straw=900, cracks=0.1),
    "bare": dict(side=4.0, seed=3, soil=(0.330, 0.285, 0.205), wave=[(1.0, 0.030), (0.3, 0.012), (0.06, 0.004), (0.01, 0.001)],
                 pieces=[(420, 0.006, 0.030, (0.42, 0.385, 0.31), 0.13, 0.55), (26, 0.03, 0.17, (0.50, 0.465, 0.385), 0.10, 0.5)], straw=60, cracks=0.0),
    "track": dict(side=2.5, seed=4, soil=(0.360, 0.305, 0.215), wave=[(0.7, 0.006), (0.15, 0.002), (0.02, 0.0007), (0.006, 0.0004)],
                  pieces=[(700, 0.003, 0.016, (0.43, 0.39, 0.31), 0.12, 0.35), (14, 0.012, 0.035, (0.47, 0.43, 0.35), 0.10, 0.35)], straw=15, cracks=0.0),
}


def pieces(height, color, k, rng, cell):
    """Stones and clods: broken lumps with flat faces, laid into the ground from small to large."""
    per_m2, small, large, rgb, spread, stand = k
    n = int(per_m2 * (SIZE * cell) ** 2)
    radius = np.sort(small * (1 - rng.random(n) * (1 - (small / large) ** 1.9)) ** (-1 / 1.9))
    for r in radius:
        half = int(np.ceil(1.5 * r / cell)) + 1
        d = np.arange(-half, half + 1) * cell / r
        x, y = np.meshgrid(d, d)
        turn, flat = rng.uniform(0, np.pi), rng.uniform(0.6, 1.0)
        u, v = x * np.cos(turn) + y * np.sin(turn), (y * np.cos(turn) - x * np.sin(turn)) / flat
        # a rounded lump cut by planes
        top = 1 - (u * u + v * v) ** 1.2
        for _ in range(7):
            a, lean = rng.uniform(0, 2 * np.pi), rng.uniform(0.5, 2.5)
            top = np.minimum(top, rng.uniform(0.45, 0.95) - lean * (u * np.cos(a) + v * np.sin(a) - rng.uniform(0.2, 0.7)))
        inside = top > 0
        if not inside.any():
            continue
        cx, cy = rng.integers(0, SIZE, 2)
        rows, cols = (cy + np.arange(-half, half + 1)) % SIZE, (cx + np.arange(-half, half + 1)) % SIZE
        at = np.ix_(rows, cols)
        ground = height[cy, cx]
        new = ground + r * stand * top - 0.25 * r * stand
        old = height[at]
        over = inside & (new > old)
        height[at] = np.where(over, new, old)
        tone = np.exp(rng.normal(0, spread)) * (1 + rng.normal(0, 0.03, 3))
        color[at] = np.where(over[..., None], np.asarray(rgb) * tone, color[at])


def straw(height, color, per_m2, rng, cell):
    """Dead stalks and leaves that lie about."""
    n = int(per_m2 * (SIZE * cell) ** 2)
    for _ in range(n):
        long, a = rng.uniform(0.02, 0.12), rng.uniform(0, 2 * np.pi)
        steps = int(long / cell)
        bend = np.cumsum(rng.normal(0, 0.012, steps)) + a
        x = (rng.integers(SIZE) + np.cumsum(np.cos(bend))).astype(int) % SIZE
        y = (rng.integers(SIZE) + np.cumsum(np.sin(bend))).astype(int) % SIZE
        tone = rng.uniform(0.6, 1.15) * np.array([0.42, 0.35, 0.20])
        for o in range(int(rng.integers(1, 3))):
            height[(y + o) % SIZE, x] = np.maximum(height[(y + o) % SIZE, x], ndimage.gaussian_filter1d(height[y, x], 12, mode="nearest") + 0.0015)
            color[(y + o) % SIZE, x] = tone


def make(name: str) -> str:
    k = KINDS[name]
    rng = np.random.default_rng(k["seed"])
    cell = k["side"] / SIZE
    height = np.zeros((SIZE, SIZE))
    for length, size in k["wave"]:
        height += size * noise(height.shape, length, cell, rng)
    if k["cracks"]:
        # drying cracks: the borders between the areas nearest to scattered points
        pts = np.zeros((SIZE, SIZE), bool)
        n = int(130 * k["side"] ** 2)
        pts[rng.integers(0, SIZE, n), rng.integers(0, SIZE, n)] = True
        wide = np.pad(pts, 256, mode="wrap")
        label = np.zeros(wide.shape, int)
        label[wide] = np.arange(1, wide.sum() + 1)
        near = ndimage.distance_transform_edt(~wide, return_distances=False, return_indices=True)
        area = label[tuple(near)]
        line = (area != np.roll(area, 1, 0)) | (area != np.roll(area, 1, 1))
        crack = np.exp(-(ndimage.distance_transform_edt(~line)[256:-256, 256:-256] * cell / 0.004) ** 2)
        crack *= smoothstep(noise(height.shape, 0.5, cell, rng), 0.0, 1.0)
        height -= 0.02 * k["cracks"] * crack
    tint = 1 + 0.10 * noise(height.shape, 0.4, cell, rng) + 0.05 * noise(height.shape, 0.05, cell, rng)
    grain = 1 + 0.09 * noise(height.shape, 0.004, cell, rng)
    color = np.asarray(k["soil"]) * (tint * grain)[..., None]
    for p in k["pieces"]:
        pieces(height, color, p, rng, cell)
    height += 0.0004 * noise(height.shape, 0.005, cell, rng)
    straw(height, color, k["straw"], rng, cell)

    # hollows get less light from the sky; what sticks out is dry and paler
    hollow = np.zeros_like(height)
    for size, share in ((0.006, 0.45), (0.02, 0.35), (0.06, 0.2)):
        soft = ndimage.gaussian_filter(height, size / cell, mode="wrap")
        hollow += share * np.clip((soft - height) / size, -0.6, 1.0)
    color = color * (1 - 0.65 * np.clip(hollow, 0, 1) + 0.25 * np.clip(-hollow, 0, 1))[..., None]

    gx = (np.roll(height, -1, 1) - np.roll(height, 1, 1)) / (2 * cell)
    gy = (np.roll(height, -1, 0) - np.roll(height, 1, 0)) / (2 * cell)      # down the picture
    normal = np.stack([-gx, -gy, np.ones_like(gx)], axis=-1)
    normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
    rough = np.clip(0.93 - 0.10 * smoothstep(color.mean(axis=-1), 0.25, 0.5), 0, 1)
    shape = np.stack([normal[..., 0] * 0.5 + 0.5, normal[..., 1] * 0.5 + 0.5, rough], axis=-1)
    OUT.mkdir(parents=True, exist_ok=True)
    Image.fromarray(to_srgb(color)).save(OUT / f"{name}_color.png")
    Image.fromarray(np.round(255 * shape).astype("u1")).save(OUT / f"{name}_shape.png")
    (OUT / f"{name}.json").write_text(json.dumps({"side": k["side"], "mean": color.mean(axis=(0, 1)).round(4).tolist(), "from": "make_ground.py"}))
    return f"{name}: mean colour {color.mean(axis=(0, 1)).round(3)}, height {np.ptp(height):.3f} m, side {k['side']} m"


if __name__ == "__main__":
    names = sys.argv[1:] or list(KINDS)
    with ProcessPoolExecutor(4) as pool:
        for line in pool.map(make, names):
            print(line, flush=True)
