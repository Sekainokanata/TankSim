"""Screening by the tank's own body and by terrain (stand-in for the BEM
directivity tables of design doc 8.2 and for Steam Audio's path finding).

Body: convex axis-aligned boxes in the vehicle frame.  For one source S and
listener L (both in the vehicle frame), the routes round a box are:
  over the top   - in the vertical plane through S and L
  round each side - in the horizontal plane (unfolded with the height change)
The path difference z of each route gives, per frequency, ISO 9613-2 (eq. 14)
    Dz = 10 lg(3 + 20 C3 z / lambda),   C3 = (1 + (5 lambda/e)^2) / (1/3 + (5 lambda/e)^2)
(e = distance between the two edges of a thick obstacle, C3 = 1 for one edge).
Routes add on an energy basis.  A route whose line of sight passes close
above an edge (not blocked) gets the Kurze-Anderson value for a negative
Fresnel number N = -2 z / lambda (0 dB at N <= -0.19, 5 dB at N = 0), so the
level is continuous when the line of sight crosses the edge.

Terrain: thin vertical walls (two ground points + top height), over-the-top
diffraction only, same formulae.
"""
from __future__ import annotations

import numpy as np

EPS = 1e-9


# ------------------------------------------------------------ geometry helpers
def seg_box_hit(S, L, lo, hi):
    """Does the segment S-L pass through the open box [lo, hi]?"""
    d = L - S
    t0, t1 = 0.0, 1.0
    for i in range(3):
        if abs(d[i]) < EPS:
            if S[i] <= lo[i] + 1e-6 or S[i] >= hi[i] - 1e-6:
                return False
            continue
        a = (lo[i] - S[i]) / d[i]
        b = (hi[i] - S[i]) / d[i]
        if a > b:
            a, b = b, a
        t0, t1 = max(t0, a), min(t1, b)
        if t0 >= t1 - 1e-9:
            return False
    return True


def _clip_interval(P0, P1, lo, hi):
    """Parameter interval [ta, tb] of segment P0-P1 (2D) inside rectangle, or None."""
    d = P1 - P0
    t0, t1 = 0.0, 1.0
    for i in range(2):
        if abs(d[i]) < EPS:
            if P0[i] < lo[i] or P0[i] > hi[i]:
                return None
            continue
        a = (lo[i] - P0[i]) / d[i]
        b = (hi[i] - P0[i]) / d[i]
        if a > b:
            a, b = b, a
        t0, t1 = max(t0, a), min(t1, b)
    return (t0, t1) if t0 < t1 else None


def _hull_chain(points):
    """Convex hull (monotone chain), returns CCW list."""
    pts = sorted(set(map(tuple, points)))
    if len(pts) < 3:
        return [np.array(p) for p in pts]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return [np.array(p) for p in lower[:-1] + upper[:-1]]


def _two_chains(A, B, poly):
    """Both paths from A to B along the convex hull of {A, B, poly}.
    Returns [(length, n_edges, edge_span)] for each side."""
    hull = _hull_chain([tuple(A), tuple(B)] + [tuple(p) for p in poly])
    idx = {tuple(np.round(p, 9)): i for i, p in enumerate(hull)}
    ia = idx.get(tuple(np.round(A, 9)))
    ib = idx.get(tuple(np.round(B, 9)))
    if ia is None or ib is None:          # A or B inside the hull of the obstacle
        return []
    n = len(hull)
    out = []
    for step in (1, -1):
        L, i, verts = 0.0, ia, []
        while i != ib:
            j = (i + step) % n
            L += float(np.linalg.norm(hull[j] - hull[i]))
            if j != ib:
                verts.append(hull[j])
            i = j
        span = float(np.linalg.norm(verts[-1] - verts[0])) if len(verts) > 1 else 0.0
        out.append((L, len(verts), span))
    return out


def iso_dz(z, lam, e=0.0):
    """ISO 9613-2 barrier attenuation [dB], z >= 0 path difference."""
    if e > 0:
        r = (5 * lam / e) ** 2
        c3 = (1 + r) / (1 / 3 + r)
    else:
        c3 = 1.0
    return 10 * np.log10(3 + 20 * c3 * z / lam)


def ka_negative(z, lam):
    """Kurze-Anderson, illuminated side (line of sight clears the edge by z)."""
    x = np.sqrt(2 * np.pi * 2 * z / lam)
    out = np.zeros_like(lam)
    m = x < np.sqrt(2 * np.pi * 0.19)
    xm = np.maximum(x[m], 1e-6)
    out[m] = np.maximum(5 + 20 * np.log10(xm / np.tan(xm)), 0.0)
    return out


# ------------------------------------------------------------ body boxes
def box_routes(S, L, lo, hi):
    """Path differences of the routes round one box. Returns (blocked, routes)
    where routes = [(z, e)] (e = edge spacing for thick obstacles)."""
    direct = float(np.linalg.norm(L - S))
    blocked = seg_box_hit(S, L, lo, hi)
    routes = []
    # over the top: vertical plane through S and L
    hS, hL = S[:2], L[:2]
    iv = _clip_interval(hS, hL, lo[:2], hi[:2])
    if iv is not None:
        dh = float(np.linalg.norm(hL - hS))
        a, b = iv[0] * dh, iv[1] * dh
        A2, B2 = np.array([0.0, S[2]]), np.array([dh, L[2]])
        # only the upper chain: the box stands on the ground (lo z = 0)
        top = _upper_route(A2, B2, a, b, hi[2])
        if top is not None:
            routes.append(top)
    # round the sides: horizontal plane
    rect = [np.array([lo[0], lo[1]]), np.array([hi[0], lo[1]]), np.array([hi[0], hi[1]]), np.array([lo[0], hi[1]])]
    if blocked:
        dz = L[2] - S[2]
        for Lr, nv, span in _two_chains(hS, hL, rect):
            if nv == 0:
                continue
            Lr3 = np.hypot(Lr, dz)
            routes.append((Lr3 - direct, span))
    else:
        # lit side: vertical corner edges that the line of sight passes close to
        # (clearance as a negative path difference, for continuity at grazing)
        d2 = float(np.linalg.norm(hL - hS))
        for C in rect:
            t = float(np.dot(C - hS, hL - hS)) / max(d2 * d2, EPS)
            if not (0.0 < t < 1.0):
                continue
            hz = S[2] + t * (L[2] - S[2])
            if not (lo[2] <= hz <= hi[2]):
                continue
            Lr = np.hypot(np.linalg.norm(C - hS) + np.linalg.norm(hL - C), L[2] - S[2])
            routes.append((-(Lr - direct), 0.0))
    return blocked, routes, direct


def _upper_route(A, B, a, b, top):
    """Route over the top of the slice [a, b] x [.., top] from A to B (2D).
    Returns (z, e) with z possibly negative (line of sight clears by -z)."""
    pts = [A, np.array([a, top]), np.array([b, top]), B]
    # line of sight height at a and b
    def los(x):
        return A[1] + (B[1] - A[1]) * (x - A[0]) / max(B[0] - A[0], EPS)
    direct = float(np.linalg.norm(B - A))
    if los(a) >= top and los(b) >= top:
        # illuminated: nearest edge to the line of sight
        ea, eb = np.array([a, top]), np.array([b, top])
        za = np.linalg.norm(ea - A) + np.linalg.norm(B - ea) - direct
        zb = np.linalg.norm(eb - A) + np.linalg.norm(B - eb) - direct
        return (-min(za, zb), 0.0)
    hull = [A]
    for p in pts[1:-1]:
        hull.append(p)
    hull.append(B)
    # upper convex chain
    chain = [hull[0]]
    for p in hull[1:]:
        chain.append(p)
        while len(chain) >= 3:
            o, m_, q = chain[-3], chain[-2], chain[-1]
            cr = (m_[0] - o[0]) * (q[1] - o[1]) - (m_[1] - o[1]) * (q[0] - o[0])
            if cr >= 0:            # m_ below the line o-q: drop it
                chain.pop(-2)
            else:
                break
    Lr = sum(float(np.linalg.norm(chain[i + 1] - chain[i])) for i in range(len(chain) - 1))
    nv = len(chain) - 2
    e = float(np.linalg.norm(chain[-2] - chain[1])) if nv >= 2 else 0.0
    return (Lr - direct, e)


def body_attenuation_db(S, L, boxes, f, c, max_db=25.0):
    """Attenuation [dB] (>= 0) per frequency from all boxes (max over boxes)."""
    lam = c / np.maximum(np.asarray(f, float), 1.0)
    total = np.zeros_like(lam)
    for lo, hi in boxes:
        blocked, routes, direct = box_routes(S, L, lo, hi)
        if not routes:
            continue
        if blocked:
            e_sum = np.zeros_like(lam)
            for z, e in routes:
                if z < 0:
                    z = 0.0
                a = np.minimum(iso_dz(z, lam, e), max_db)
                e_sum += 10 ** (-a / 10)
            att = -10 * np.log10(np.maximum(e_sum, 10 ** (-max_db / 10)))
            att = np.clip(att, 0.0, max_db)
        else:
            att = np.zeros_like(lam)
            for z, e in routes:
                if z < 0:
                    att = np.maximum(att, ka_negative(-z, lam))
        total = np.maximum(total, att)
    return total


def push_out(P, boxes, margin=0.02):
    """If a source point is inside a box, move it to the nearest face."""
    P = np.array(P, float)
    for lo, hi in boxes:
        if np.all(P > lo) and np.all(P < hi):
            d = np.concatenate([P - lo, hi - P])
            k = int(np.argmin(d))
            if k < 3:
                P[k] = lo[k] - margin
            else:
                P[k - 3] = hi[k - 3] + margin
    return P


# ------------------------------------------------------------ terrain walls
def wall_attenuation_db(S, L, walls, f, c, max_db=20.0):
    """walls: [(p1_xy, p2_xy, top)] in world coordinates; S, L world."""
    lam = c / np.maximum(np.asarray(f, float), 1.0)
    total = np.zeros_like(lam)
    for p1, p2, top in walls:
        p1, p2 = np.asarray(p1, float), np.asarray(p2, float)
        d1 = L[:2] - S[:2]
        d2 = p2 - p1
        den = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(den) < EPS:
            continue
        w = p1 - S[:2]
        t = (w[0] * d2[1] - w[1] * d2[0]) / den
        u = (w[0] * d1[1] - w[1] * d1[0]) / den
        if not (0 < t < 1 and 0 <= u <= 1):
            continue
        X = np.array([*(S[:2] + t * d1), top])
        z = np.linalg.norm(X - S) + np.linalg.norm(L - X) - np.linalg.norm(L - S)
        h_los = S[2] + t * (L[2] - S[2])
        if h_los < top:
            att = np.minimum(iso_dz(z, lam), max_db)
        else:
            att = ka_negative(z, lam)
        total = np.maximum(total, att)
    return total
