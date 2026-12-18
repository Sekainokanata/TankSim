"""Minimal reader for OpenFOAM binary (LSB, label 32, scalar 64) polyMesh and
volume fields, used instead of OpenFOAM function objects (see README.md)."""
import re
from pathlib import Path
import numpy as np

def _body(path):
    b = Path(path).read_bytes()
    i = b.index(b"FoamFile"); j = b.index(b"}", i)
    return b, j + 1

def _list(b, pos, dtype, width=1):
    """Read 'N (binary...)' starting at or after pos; return array, end."""
    m = re.compile(rb"(\d+)\s*\(").search(b, pos)
    n = int(m.group(1)); s = m.end()
    nbytes = n * width * np.dtype(dtype).itemsize
    a = np.frombuffer(b[s:s + nbytes], dtype=dtype)
    if width > 1:
        a = a.reshape(n, width)
    return a, s + nbytes + 1

def read_points(case):
    b, p = _body(Path(case) / "constant/polyMesh/points")
    return _list(b, p, "<f8", 3)[0]

def read_labels(case, name):
    b, p = _body(Path(case) / "constant/polyMesh" / name)
    return _list(b, p, "<i4")[0]

def read_faces(case):
    b, p = _body(Path(case) / "constant/polyMesh/faces")
    offs, e = _list(b, p, "<i4")
    flat, _ = _list(b, e, "<i4")
    return offs, flat

def read_boundary(case):
    t = (Path(case) / "constant/polyMesh/boundary").read_text(errors="ignore", encoding="utf-8")
    out = {}
    for m in re.finditer(r"(\w+)\s*\{[^}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);", t):
        out[m.group(1)] = (int(m.group(3)), int(m.group(2)))
    return out

def geometry(case):
    """Face centres, face area vectors, cell centres (area-weighted face centres)."""
    pts = read_points(case); offs, flat = read_faces(case)
    own = read_labels(case, "owner"); nei = read_labels(case, "neighbour")
    nf = len(offs) - 1; nv = np.diff(offs)
    fc = np.zeros((nf, 3)); fa = np.zeros((nf, 3))
    for k in np.unique(nv):                       # faces grouped by vertex count
        sel = np.nonzero(nv == k)[0]
        idx = flat[offs[sel][:, None] + np.arange(k)[None, :]]
        P = pts[idx]                              # [n, k, 3]
        c0 = P.mean(axis=1)
        a = np.zeros((len(sel), 3)); cw = np.zeros((len(sel), 3))
        for q in range(k):
            p1, p2 = P[:, q], P[:, (q + 1) % k]
            tri = 0.5 * np.cross(p1 - c0, p2 - c0)
            mag = np.linalg.norm(tri, axis=1)[:, None]
            a += tri; cw += mag * (c0 + p1 + p2) / 3
        fc[sel] = cw / np.linalg.norm(a, axis=1)[:, None]; fa[sel] = a
    ncell = own.max() + 1
    w = np.linalg.norm(fa, axis=1)
    cc = np.zeros((ncell, 3)); ws = np.zeros(ncell)
    for lab in (own, nei):
        f = np.arange(len(lab))
        np.add.at(cc, lab, fc[f] * w[f, None]); np.add.at(ws, lab, w[f])
    cc /= ws[:, None]
    return dict(fc=fc, fa=fa, cc=cc, own=own, nei=nei, boundary=read_boundary(case))

def read_field(path):
    """internalField of a volScalarField/volVectorField (nonuniform binary or uniform)."""
    b, p = _body(path)
    i = b.index(b"internalField", p)
    seg = b[i:i + 200]
    if b"nonuniform" in seg:
        width = 3 if b"List<vector>" in seg else 1
        return _list(b, i, "<f8", width)[0]
    m = re.search(rb"uniform\s+\(?([-\d.eE+ ]+)\)?", seg)
    return np.array([float(x) for x in m.group(1).split()])
