"""Orthographic z-buffer renderer with a cut plane, for sections of gearboxes.

raster.py draws whole assemblies; this one also removes everything in front of
a plane pixel by pixel: where the inside of a solid shows, the cut face is painted flat.
"""
from __future__ import annotations

from pathlib import Path

import matplotlib.image
import numpy as np

SS = 2                                                # supersampling
CHUNK = 6_000_000                                     # pixels tested at a time


def _view(elev: float, azim: float) -> np.ndarray:
    """Rows: right, up, towards the viewer (same angles as matplotlib)."""
    e, a = np.radians(elev), np.radians(azim)
    d = np.array((np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)))
    right = np.array((-np.sin(a), np.cos(a), 0.0))
    return np.array((right, np.cross(d, right), d))


def render(tri_sets, path: Path, elev=22.0, azim=-58.0, width=1600, cut=None) -> None:
    """tri_sets: list of (triangles (n,3,3), rgb). cut: (normal, offset) removes
    everything with normal . p > offset; look along -normal for a section."""
    tri = np.vstack([t for t, _ in tri_sets])
    col = np.vstack([np.tile(c, (len(t), 1)) for t, c in tri_sets])
    solid = np.repeat(np.arange(len(tri_sets)), [len(t) for t, _ in tri_sets])
    if cut is not None:
        d = tri @ np.array(cut[0], float) - cut[1]
        keep = d.min(axis=1) <= 0
        tri, col, solid, d = tri[keep], col[keep], solid[keep], d[keep]
    v = _view(elev, azim)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n = n @ v.T / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)
    facing = n[:, 2] > 0
    n *= np.where(facing, 1.0, -1.0)[:, None]
    light = np.array((-0.45, 0.6, 0.66))
    shade = 0.32 + 0.68 * np.clip(n @ (light / np.linalg.norm(light)), 0, 1)
    rgb = np.clip(col * shade[:, None] * 1.25, 0, 1)
    if cut is not None:
        tone = 1.18 + 0.14 * (solid[~facing] % 3)[:, None]
        rgb[~facing] = np.clip(col[~facing] * tone, 0, 1)
    p = tri @ v.T
    lo, hi = p.reshape(-1, 3).min(0), p.reshape(-1, 3).max(0)
    w = width * SS
    scale = w * 0.95 / (hi[0] - lo[0])
    h = int((hi[1] - lo[1]) * scale + 0.05 * w)
    x = (p[:, :, 0] - lo[0]) * scale + 0.025 * w
    y = (hi[1] - p[:, :, 1]) * scale + 0.025 * w
    z = p[:, :, 2]
    depth = np.full(w * h, -np.inf)
    owner = np.full(w * h, -1, dtype=np.int64)
    x0 = np.clip(np.ceil(x.min(1) - 0.5), 0, w - 1).astype(np.int64)
    x1 = np.clip(np.floor(x.max(1) - 0.5), 0, w - 1).astype(np.int64)
    y0 = np.clip(np.ceil(y.min(1) - 0.5), 0, h - 1).astype(np.int64)
    y1 = np.clip(np.floor(y.max(1) - 0.5), 0, h - 1).astype(np.int64)
    nx, ny = np.maximum(x1 - x0 + 1, 0), np.maximum(y1 - y0 + 1, 0)
    area = (x[:, 1] - x[:, 0]) * (y[:, 2] - y[:, 0]) - (x[:, 2] - x[:, 0]) * (y[:, 1] - y[:, 0])
    size = nx * ny * (np.abs(area) > 1e-9)
    order = np.flatnonzero(size)
    block = np.cumsum(size[order]) // CHUNK
    for b in np.unique(block):
        ids = order[block == b]
        t = np.repeat(ids, size[ids])
        k = np.arange(len(t)) - np.repeat(np.cumsum(size[ids]) - size[ids], size[ids])
        px, py = x0[t] + k % nx[t], y0[t] + k // nx[t]
        fx, fy = px + 0.5 - x[t, 0], py + 0.5 - y[t, 0]
        b1 = (fx * (y[t, 2] - y[t, 0]) - (x[t, 2] - x[t, 0]) * fy) / area[t]
        b2 = ((x[t, 1] - x[t, 0]) * fy - fx * (y[t, 1] - y[t, 0])) / area[t]
        ok = (b1 >= 0) & (b2 >= 0) & (b1 + b2 <= 1)
        if cut is not None:
            ok &= d[t, 0] * (1 - b1 - b2) + d[t, 1] * b1 + d[t, 2] * b2 <= 0
        t, b1, b2, idx = t[ok], b1[ok], b2[ok], (py * w + px)[ok]
        zz = z[t, 0] * (1 - b1 - b2) + z[t, 1] * b1 + z[t, 2] * b2
        s = np.argsort(zz, kind="stable")
        s = s[zz[s] > depth[idx[s]]]
        depth[idx[s]] = zz[s]                         # the last, nearest one wins
        owner[idx[s]] = t[s]
    img = np.ones((h * w, 3))
    hit = owner >= 0
    img[hit] = rgb[owner[hit]]
    dm = np.where(hit, depth, lo[2] - 100)
    if cut is not None:
        dm[hit & ~facing[owner]] = cut[1]
    dm = dm.reshape(h, w)
    edge = np.zeros((h, w), bool)                     # outline where the depth jumps
    for ax in (0, 1):
        edge |= np.abs(np.diff(dm, axis=ax, prepend=dm.take([0], axis=ax))) > 12
        if cut is not None:                           # and between neighbours in the cut
            shown = np.where(hit & ~facing[owner], solid[owner], -1).reshape(h, w)
            edge |= np.diff(shown, axis=ax, prepend=shown.take([0], axis=ax)) != 0
    img = img.reshape(h, w, 3)
    img[edge] *= 0.35
    h2, w2 = h // SS, w // SS
    img = img[:h2 * SS, :w2 * SS].reshape(h2, SS, w2, SS, 3).mean(axis=(1, 3))
    matplotlib.image.imsave(path, (img * 255).astype(np.uint8))
