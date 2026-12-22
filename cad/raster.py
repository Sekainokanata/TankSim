"""Small z-buffer renderer for previews of large assemblies.

matplotlib sorts whole triangles by depth, which breaks down when many parts
overlap. This one samples every triangle about twice per pixel and keeps the
nearest sample, with numpy only. Orthographic view.
"""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def _basis(elev: float, azim: float):
    e, a = np.radians(elev), np.radians(azim)
    toward = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    right = np.array([-np.sin(a), np.cos(a), 0.0])
    return right, np.cross(toward, right), toward


def _samples(tri, step=0.6):
    """Points on 2D+depth triangles, spaced below `step` pixels.

    Rows run along the longest edge, so thin triangles stay cheap."""
    edges = np.stack([np.linalg.norm((tri[:, (k + 1) % 3] - tri[:, k])[:, :2], axis=1)
                      for k in range(3)], axis=1)
    k = edges.argmax(axis=1)
    rows = np.arange(len(tri))
    a, b, c = tri[rows, k], tri[rows, (k + 1) % 3], tri[rows, (k + 2) % 3]
    ab, ac = (b - a)[:, :2], (c - a)[:, :2]
    longest = edges.max(axis=1)
    height = np.abs(ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]) / (longest + 1e-9)
    size = lambda x: np.exp2(np.ceil(np.log2(np.clip(x / step, 1, None)))).astype(int)  # noqa: E731
    n1, n2 = size(longest), size(height)
    for s1, s2 in {*zip(n1.tolist(), n2.tolist())}:
        idx = np.nonzero((n1 == s1) & (n2 == s2))[0]
        u, v = np.meshgrid((np.arange(s1) + 0.5) / s1, (np.arange(s2) + 0.5) / s2)
        u, v = u.ravel()[None, :, None], v.ravel()[None, :, None]
        block = max(1, 3_000_000 // u.size)
        for m in range(0, len(idx), block):
            q = idx[m:m + block]
            p = (1 - v) * (a[q][:, None] * (1 - u) + b[q][:, None] * u) + v * c[q][:, None]
            yield np.repeat(q, u.size), p.reshape(-1, 3)


def render_solid(tri_sets, path: Path, title: str, elev=20, azim=-60, width=1500, margin=40):
    """tri_sets: list of (triangles (n,3,3), rgb)."""
    right, up, toward = _basis(elev, azim)
    tri = np.vstack([t for t, _ in tri_sets])
    base = np.vstack([np.tile(c, (len(t), 1)) for t, c in tri_sets])
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    light = right * -0.35 + up * 0.55 + toward * 0.75
    light /= np.linalg.norm(light)
    n *= np.sign(n @ toward + 1e-9)[:, None]
    shade = 0.30 + 0.70 * np.clip(n @ light, 0, 1)
    rgb = np.clip(base * shade[:, None] * 1.15, 0, 1)
    flat = np.stack([tri @ right, tri @ up, tri @ toward], axis=-1)
    lo, hi = flat.reshape(-1, 3).min(0), flat.reshape(-1, 3).max(0)
    scale = (width - 2 * margin) / max(hi[0] - lo[0], (hi[1] - lo[1]) * 1.5)
    w = int((hi[0] - lo[0]) * scale) + 2 * margin
    h = int((hi[1] - lo[1]) * scale) + 2 * margin
    px = (flat - lo) * [scale, scale, 1.0] + [margin, margin, 0]
    depth = np.full(w * h, -np.inf)
    owner = np.full(w * h, -1)
    for q, p in _samples(px):
        cell = (h - 1 - p[:, 1].astype(int)) * w + p[:, 0].astype(int)
        front = p[:, 2] > depth[cell]
        cell, z, q = cell[front], p[front, 2], q[front]
        order = np.argsort(z, kind="stable")
        depth[cell[order]], owner[cell[order]] = z[order], q[order]  # the nearest is written last
    img = np.ones((w * h, 3))
    hit = owner >= 0
    img[hit] = rgb[owner[hit]]
    # dark lines where the depth jumps
    d = np.where(hit, depth, depth[hit].min() - 500).reshape(h, w)
    jump = np.zeros((h, w), bool)
    jump[:, 1:] |= np.abs(np.diff(d, axis=1)) > 14 / scale + 6
    jump[1:, :] |= np.abs(np.diff(d, axis=0)) > 14 / scale + 6
    img = img.reshape(h, w, 3)
    img[jump] *= 0.45
    fig = plt.figure(figsize=(w / 100, h / 100 + 0.35), dpi=100)
    axes = fig.add_axes([0, 0, 1, h / (h + 35)])
    axes.imshow(img, interpolation="nearest")
    axes.set_axis_off()
    fig.suptitle(title, fontsize=11, y=0.995)
    fig.savefig(path)
    plt.close(fig)
