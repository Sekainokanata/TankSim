"""Interior air volume as a voxel mask.

source = boxes: union of boxes and cylinders from params (provisional shape).
source = mesh:  voxelise a closed mesh of the interior air (from the sibling
                thread's hull model, ../tank_hull_model/), see `from_mesh`.
Everything downstream (cavity modes, panel coupling, ear and source points)
only uses the mask, the grid origin and the spacing, so the real geometry can
be swapped in without touching the rest.
"""
from __future__ import annotations

from dataclasses import dataclass

from pathlib import Path

import numpy as np

from .params import P, PROJ


YC_ = 0.0          # vehicle frame (tank_common/vehicle_frame.yaml): hull centreline Y = 0 (was -1.411 in the old sound frame)


@dataclass
class Grid:
    mask: np.ndarray        # (nx, ny, nz) bool, True = air
    origin: np.ndarray      # centre of cell (0,0,0), m
    h: float

    def centres(self, idx):
        return self.origin + np.asarray(idx) * self.h

    def index_of(self, pos):
        return np.round((np.asarray(pos, float) - self.origin) / self.h).astype(int)

    def nearest_air(self, pos):
        """Index (i,j,k) of the air cell nearest to pos (sources inside solids move to the surface)."""
        ijk = self.index_of(pos)
        sh = np.array(self.mask.shape)
        if np.all(ijk >= 0) and np.all(ijk < sh) and self.mask[tuple(ijk)]:
            return tuple(ijk)
        air = np.argwhere(self.mask)
        d = np.linalg.norm(self.centres(air) - np.asarray(pos, float), axis=1)
        return tuple(air[np.argmin(d)])

    @property
    def volume(self):
        return float(self.mask.sum()) * self.h ** 3


def boundary_faces(g: Grid):
    """Faces between air and non-air: (cell index (3,), face centre (3,), inward normal (3,))."""
    m = g.mask
    out_c, out_p, out_n = [], [], []
    pad = np.pad(m, 1, constant_values=False)
    for ax in range(3):
        for s in (-1, 1):
            nb = np.roll(pad, -s, axis=ax)[1:-1, 1:-1, 1:-1]
            cells = np.argwhere(m & ~nb)
            if len(cells) == 0:
                continue
            nvec = np.zeros(3)
            nvec[ax] = -s                              # inward (from the wall into the air cell)
            pos = g.centres(cells)
            pos[:, ax] += s * g.h / 2
            out_c.append(cells)
            out_p.append(pos)
            out_n.append(np.repeat(nvec[None], len(cells), 0))
    return np.concatenate(out_c), np.concatenate(out_p), np.concatenate(out_n)


def from_boxes() -> Grid:
    h = float(P("geometry", "grid"))
    yc = float(P("geometry", "centre_y"))
    tx = P("geometry", "tub_x")
    hw = float(P("geometry", "tub_half_width"))
    tz = P("geometry", "tub_z")
    shw = float(P("geometry", "sponson_half_width"))
    sz = P("geometry", "sponson_z")
    txc = float(P("geometry", "turret_centre_x"))
    tr = float(P("geometry", "turret_inner_radius"))
    tfx = float(P("geometry", "turret_front_x"))
    trz = float(P("geometry", "turret_roof_z"))
    cx, cy = P("geometry", "cupola_xy")
    cr = float(P("geometry", "cupola_radius"))
    ctz = float(P("geometry", "cupola_top_z"))
    lo = np.array([tx[0], yc - shw, tz[0]])
    hi = np.array([tx[1], yc + shw, ctz])
    n = np.floor((hi - lo) / h).astype(int)
    origin = lo + h / 2 + ((hi - lo) - n * h) / 2
    X, Y, Z = np.meshgrid(*[origin[a] + np.arange(n[a]) * h for a in range(3)], indexing="ij")
    tub = (np.abs(Y - yc) < hw) & (Z > tz[0]) & (Z < tz[1])
    spon = (np.abs(Y - yc) < shw) & (Z > sz[0]) & (Z < sz[1])
    tur = ((X - txc) ** 2 + (Y - yc) ** 2 < tr ** 2) & (Z >= tz[1] - h) & (Z < trz) & (X < tfx)
    cup = ((X - cx) ** 2 + (Y - cy) ** 2 < cr ** 2) & (Z >= trz - h) & (Z < ctz)
    mask = tub | spon | tur | cup
    mask &= (X > tx[0]) & (X < tx[1])
    for _, (bx, by, bz) in P("geometry", "solids").items():
        mask &= ~((X > bx[0]) & (X < bx[1]) & (Y > by[0]) & (Y < by[1]) & (Z > bz[0]) & (Z < bz[1]))
    # keep only the largest connected air region
    from scipy.ndimage import label
    lab, nl = label(mask)
    if nl > 1:
        sizes = np.bincount(lab.ravel())[1:]
        mask = lab == (1 + int(np.argmax(sizes)))
    return Grid(mask, origin, h)


def read_stl(path):
    """Triangles (n, 3, 3) of an ASCII or binary STL."""
    b = Path(path).read_bytes()
    if b[:5] == b"solid" and b"facet" in b[:400]:
        v = [list(map(float, ln.split()[1:4])) for ln in b.decode(errors="ignore").splitlines()
             if ln.strip().startswith("vertex")]
        return np.array(v).reshape(-1, 3, 3)
    n = int(np.frombuffer(b[80:84], "<u4")[0])
    rec = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].astype(float)


def _inside_columns(tri, X, Y, z):
    """Ray parity along +Z: bool (len(X), len(z)) for the column centres X, Y (1-D)."""
    hits = [[] for _ in range(len(X))]
    for t in tri:
        (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) = t
        d = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(d) < 1e-14:
            continue
        a = ((y1 - y2) * (X - x2) + (x2 - x1) * (Y - y2)) / d
        b = ((y2 - y0) * (X - x2) + (x0 - x2) * (Y - y2)) / d
        c = 1 - a - b
        ok = np.nonzero((a >= 0) & (b >= 0) & (c >= 0))[0]
        zz = a[ok] * z0 + b[ok] * z1 + c[ok] * z2
        for k, zv in zip(ok, zz):
            hits[k].append(zv)
    out = np.zeros((len(X), len(z)), bool)
    for k, hz in enumerate(hits):
        if len(hz) < 2:
            continue
        hz = np.sort(hz)
        for z_in, z_out in zip(hz[0::2], hz[1::2]):
            out[k] |= (z > z_in) & (z < z_out)
    return out


def from_mesh(paths=None, h=None) -> Grid:
    """Voxelise closed meshes of the interior AIR (hull frame, mm) by ray parity.

    The hull model of ../tank_hull_model/ gives the air of the front compartment, the
    fighting compartment and the turret (turret forward) as separate solids. They are
    joined, the turret ring is opened between them, the solids listed in
    geometry.solids are taken out, and the largest connected region is kept.
    """
    h = h or float(P("geometry", "grid"))
    paths = paths or [PROJ / p for p in P("geometry", "mesh_paths")]
    tris = []
    for p in paths:
        t = read_stl(p) / 1000.0
        # hull_mm / 1000 is already the vehicle frame (no Y shift since 2026-12-17)
        tris.append(t)
    allv = np.concatenate([t.reshape(-1, 3) for t in tris])
    lo, hi = allv.min(0) - h, allv.max(0) + h
    n = np.ceil((hi - lo) / h).astype(int)
    origin = lo + h / 2
    ax = [origin[a] + np.arange(n[a]) * h for a in range(3)]
    XX, YY = np.meshgrid(ax[0], ax[1], indexing="ij")
    eps = np.array([1.234567e-5, 2.345671e-5])           # keep rays off edges and vertices
    mask = np.zeros(tuple(n), bool)
    for t in tris:
        ins = _inside_columns(t, XX.ravel() + eps[0], YY.ravel() + eps[1], ax[2])
        mask |= ins.reshape(tuple(n))
    X, Y, Z = np.meshgrid(*ax, indexing="ij")
    # turret ring: the hull roof hole under the turret (the two solids only touch)
    txc = float(P("geometry", "turret_centre_x"))
    rr = float(P("geometry", "ring_radius"))
    zr = float(P("geometry", "ring_z"))
    mask |= ((X - txc) ** 2 + (Y - YC_) ** 2 < rr ** 2) & (np.abs(Z - zr) < 1.6 * h)
    for _, (bx, by, bz) in P("geometry", "solids").items():
        mask &= ~((X > bx[0]) & (X < bx[1]) & (Y > by[0]) & (Y < by[1]) & (Z > bz[0]) & (Z < bz[1]))
    from scipy.ndimage import label
    lab, nl = label(mask)
    if nl > 1:
        sizes = np.bincount(lab.ravel())[1:]
        mask = lab == (1 + int(np.argmax(sizes)))
    return Grid(mask, origin, h)


def build() -> Grid:
    src = P("geometry", "source")
    if src == "boxes":
        return from_boxes()
    if src == "mesh":
        return from_mesh()
    raise ValueError(src)
