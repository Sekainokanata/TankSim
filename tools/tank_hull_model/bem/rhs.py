"""Right-hand side for the Burton-Miller equation, integrated with numpy.

b_i = ∫ φ_i (u_inc + η ∂u_inc/∂n) dA for P1 hat functions φ_i, u_inc = sum of
free-space Green's functions of a source and its ground image. Each triangle is
split into 4^levels sub-triangles with a 6-point Dunavant rule; elements close to
a source (distance < 4 × size) are split further, so a source 6 cm off the
surface is integrated accurately (checked in verify_sphere.py)."""
import numpy as np

# Dunavant degree-4, 6 points (barycentric a,b,c; weight sums to 1)
_A, _B = 0.445948490915965, 0.091576213509771
_WA, _WB = 0.223381589678011, 0.109951743655322
BARY = np.array([[_A, _A, 1 - 2 * _A], [_A, 1 - 2 * _A, _A], [1 - 2 * _A, _A, _A],
                 [_B, _B, 1 - 2 * _B], [_B, 1 - 2 * _B, _B], [1 - 2 * _B, _B, _B]])
W = np.array([_WA] * 3 + [_WB] * 3)

def _subdivide(levels):
    """Sub-triangles of the reference triangle as barycentric corner triples."""
    tris = [np.eye(3)]
    for _ in range(levels):
        new = []
        for t in tris:
            m01, m12, m20 = (t[0] + t[1]) / 2, (t[1] + t[2]) / 2, (t[2] + t[0]) / 2
            new += [np.array([t[0], m01, m20]), np.array([m01, t[1], m12]),
                    np.array([m20, m12, t[2]]), np.array([m01, m12, m20])]
        tris = new
    pts = np.concatenate([BARY @ t for t in tris])          # barycentric coords of all points
    w = np.concatenate([W / len(tris)] * len(tris))
    return pts, w

RULES = {l: _subdivide(l) for l in (0, 2, 4)}

def assemble(space, k, sources, eta):
    """Return b [n_dofs, n_sources]. sources: array [n_src, 3] of real sources;
    each is paired with its image (z -> -z)."""
    g = space.grid
    V = g.vertices.T; E = g.elements.T; Nrm = g.normals; Ar = g.volumes
    l2g = space.local2global; mult = space.local_multipliers
    nd = space.global_dof_count
    P = V[E]                                                  # [ne, 3, 3]
    cent = P.mean(axis=1); size = np.sqrt(Ar)
    out = np.zeros((nd, len(sources)), complex)
    for j, s in enumerate(sources):
        qs = [np.asarray(s, float), np.asarray(s, float) * np.array([1, 1, -1])]
        dmin = np.min([np.linalg.norm(cent - q, axis=1) for q in qs], axis=0)
        lev = np.where(dmin < 1.5 * size, 4, np.where(dmin < 4 * size, 2, 0))
        for L in (0, 2, 4):
            sel = np.nonzero(lev == L)[0]
            if len(sel) == 0:
                continue
            bary, w = RULES[L]
            X = np.einsum("qa,eac->eqc", bary, P[sel])        # [ne, nq, 3]
            n = Nrm[sel][:, None, :]
            f = np.zeros(X.shape[:2], complex)
            for q in qs:
                d = X - q; r = np.linalg.norm(d, axis=2)
                gr = np.exp(1j * k * r) / (4 * np.pi * r)
                dg = gr * (1j * k - 1 / r) * np.sum(d * n, axis=2) / r
                f += gr + eta * dg
            fw = f * w[None, :] * Ar[sel][:, None]             # [ne, nq]
            # P1 hat function on the triangle = barycentric coordinate of the local vertex
            loc = fw @ bary                                    # [ne, 3]
            loc *= mult[sel]
            np.add.at(out[:, j], l2g[sel].ravel(), loc.ravel())
    return out
