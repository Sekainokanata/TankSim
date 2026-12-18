"""Acoustic modes of the interior air (rigid walls), finite volumes on the voxel grid.

-lap(p) = k^2 p with zero normal gradient at every air/non-air face (the
standard 7-point finite-volume Laplacian, Neumann walls automatically).
Mode shapes are normalised so that the integral of phi^2 over the volume = 1,
which is what the modal sums in paths.py assume:

    p(r, w) = rho c^2 sum_n phi_n(r) * j w Q_n / (w_n^2 - w^2 + 2 j zeta_n w_n w)

with Q_n = integral of (volume velocity density) * phi_n. Mode 0 (constant,
w = 0) is replaced in paths.py by the Helmholtz "breathing" mode of the whole
volume through the openings (ring gap, slits, open hatches).
"""
from __future__ import annotations

import hashlib
import json
import time

import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import eigsh

from . import geometry as G
from .params import C_AIR, CACHE, P


def laplacian(g: G.Grid):
    m = g.mask
    idx = -np.ones(m.shape, int)
    cells = np.argwhere(m)
    idx[tuple(cells.T)] = np.arange(len(cells))
    rows, cols, vals = [], [], []
    diag = np.zeros(len(cells))
    for ax in range(3):
        for s in (-1, 1):
            nb = cells.copy()
            nb[:, ax] += s
            ok = (nb[:, ax] >= 0) & (nb[:, ax] < m.shape[ax])
            j = -np.ones(len(cells), int)
            j[ok] = idx[tuple(nb[ok].T)]
            good = j >= 0
            rows.append(np.nonzero(good)[0])
            cols.append(j[good])
            diag[good] += 1.0
    r = np.concatenate(rows)
    c = np.concatenate(cols)
    A = sp.csr_matrix((-np.ones(len(r)), (r, c)), shape=(len(cells), len(cells)))
    A = A + sp.diags(diag)
    return A / g.h ** 2, cells, idx                    # A = -lap, positive semi-definite


def _key(g):
    h = hashlib.sha1(g.mask.tobytes() + g.origin.tobytes() + str(g.h).encode()).hexdigest()[:12]
    return f"cavity_{h}_{int(P('modes', 'f_max_cavity'))}"


def modes(g: G.Grid | None = None, verbose=True):
    """-> dict(f (n,), phi (n_modes, n_cells), cells (n_cells,3), idx grid->cell)."""
    g = g or G.build()
    CACHE.mkdir(exist_ok=True, parents=True)
    f_key = CACHE / (_key(g) + ".npz")
    A, cells, idx = laplacian(g)
    if f_key.exists():
        d = np.load(f_key)
        return dict(f=d["f"], phi=d["phi"], cells=cells, idx=idx, grid=g)
    fmax = float(P("modes", "f_max_cavity"))
    kmax2 = (2 * np.pi * fmax / C_AIR) ** 2
    V = g.volume
    n_est = int(4 * np.pi * V * (fmax / C_AIR) ** 3 / 3 * 1.35 + 40)   # Weyl + surface/edge terms
    t0 = time.time()
    # spectrum slicing: several shift-invert runs, keep what lies in each slice
    n_sl = max(1, n_est // 220)
    edges = np.linspace(0, kmax2 * 1.02, n_sl + 1)
    lams, vecs = [], []
    for a, b in zip(edges[:-1], edges[1:]):
        sigma = -1.0 if a == 0 else 0.5 * (a + b)
        need = int(n_est * ((b ** 1.5 - a ** 1.5) / kmax2 ** 1.5)) + 60
        lam, v = eigsh(A, k=min(need, A.shape[0] - 2), sigma=sigma, which="LM", tol=1e-8)
        keep = (lam >= a - 1e-9) & (lam < b)
        lams.append(lam[keep])
        vecs.append(v[:, keep])
        if verbose:
            print(f"  slice {a:.1f}-{b:.1f}: {keep.sum()} modes ({time.time() - t0:.0f} s)", flush=True)
    lam = np.concatenate(lams)
    v = np.concatenate(vecs, axis=1)
    o = np.argsort(lam)
    lam, v = lam[o], v[:, o]
    lam = np.clip(lam, 0, None)
    # drop near-duplicates from overlapping slices
    keep = np.r_[True, np.diff(lam) > 1e-7 * (1 + lam[1:])]
    lam, v = lam[keep], v[:, keep]
    f = C_AIR * np.sqrt(lam) / (2 * np.pi)
    phi = (v / np.sqrt(g.h ** 3)).T.astype(np.float32)          # integral phi^2 dV = 1
    np.savez_compressed(f_key, f=f, phi=phi)
    (CACHE / (_key(g) + ".json")).write_text(json.dumps(
        {"n_cells": int(len(cells)), "volume_m3": V, "n_modes": int(len(f)), "f_max": float(f.max()),
         "wall_s": round(time.time() - t0, 1)}, indent=1), encoding="utf-8")
    return dict(f=f, phi=phi, cells=cells, idx=idx, grid=g)


def value_at(md, ijk):
    """phi_n at a grid cell (n_modes,)."""
    c = md["idx"][tuple(ijk)]
    assert c >= 0, "not an air cell"
    return md["phi"][:, c].astype(float)


if __name__ == "__main__":
    g = G.build()
    print("cells", int(g.mask.sum()), "volume", round(g.volume, 2), "m3", "shape", g.mask.shape)
    md = modes(g)
    print("modes", len(md["f"]), "first", np.round(md["f"][:12], 1))
