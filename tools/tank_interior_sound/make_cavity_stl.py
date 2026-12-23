"""The interior's air (cavity_driver_compartment, cavity_fighting_compartment, cavity_turret_az000 STL)
without build123d (2026-12-23, for the cloud, where build123d is not installed).

    python3 make_cavity_stl.py ../tank_hull_model ../tank_hull_model/out/stl

The same parameters (tank_hull_model/cad/params/hull.yaml) and the same profile functions
(tiger_hull.hull.lower_profile / sponson_profile / inset_polygon, with build123d stubbed out) as
tiger_hull.hull.hull_cavity_parts and build_hull.py (turret air = turret_outer - turret_shell); the
solids are prisms and a convex turret, written as closed triangle shells. Checked: the voxel air
volume of isound is 12.53 m3 (12.56 m3 with the build123d STL, tank_common/作業メモ_2026-12-22).
Where build123d is installed, use tank_hull_model/cad/build_hull.py instead."""
import sys, types, math
from pathlib import Path
import numpy as np

root = Path(sys.argv[1]); out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
m = types.ModuleType("build123d")
class _D:
    def __init__(self, *a, **k): pass
m.__getattr__ = lambda name: _D
sys.modules["build123d"] = m
sys.path.insert(0, str(root / "cad"))
from tiger_hull import hull as H

def clip(poly, k, c, keep_ge):
    """Sutherland-Hodgman: keep p[k] >= c (keep_ge) or <= c."""
    out = []
    n = len(poly)
    inside = lambda p: (p[k] >= c) if keep_ge else (p[k] <= c)
    for i in range(n):
        a, b = poly[i - 1], poly[i]
        ia, ib = inside(a), inside(b)
        if ib:
            if not ia:
                t = (c - a[k]) / (b[k] - a[k]); out.append(tuple(a[j] + t * (b[j] - a[j]) for j in range(2)))
            out.append(tuple(b))
        elif ia:
            t = (c - a[k]) / (b[k] - a[k]); out.append(tuple(a[j] + t * (b[j] - a[j]) for j in range(2)))
    # drop repeated points
    res = []
    for p in out:
        if not res or math.dist(p, res[-1]) > 1e-6: res.append(p)
    if len(res) > 1 and math.dist(res[0], res[-1]) < 1e-6: res.pop()
    return res

def area(poly):
    return 0.5 * sum(poly[i - 1][0] * poly[i][1] - poly[i][0] * poly[i - 1][1] for i in range(len(poly)))

def ear_clip(poly):
    pts = list(poly)
    if area(pts) < 0: pts = pts[::-1]
    idx = list(range(len(pts))); tris = []
    def cross(o, a, b): return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        for j in range(len(idx)):
            i0, i1, i2 = idx[j - 1], idx[j], idx[(j + 1) % len(idx)]
            a, b, c = pts[i0], pts[i1], pts[i2]
            if cross(a, b, c) <= 1e-9: continue
            ok = True
            for q in idx:
                if q in (i0, i1, i2): continue
                p = pts[q]
                if cross(a, b, p) >= 0 and cross(b, c, p) >= 0 and cross(c, a, p) >= 0: ok = False; break
            if ok:
                tris.append((i0, i1, i2)); idx.pop(j); break
    tris.append(tuple(idx))
    return pts, tris

def prism_xz(poly, y0, y1):
    """Closed triangles of an (x, z) polygon extruded from y0 to y1."""
    pts, tris = ear_clip(poly)          # CCW in (x, z)
    T = []
    P = lambda p, y: (p[0], y, p[1])
    for a, b, c in tris:
        T.append((P(pts[a], y0), P(pts[b], y0), P(pts[c], y0)))
        T.append((P(pts[a], y1), P(pts[c], y1), P(pts[b], y1)))
    n = len(pts)
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        T.append((P(a, y0), P(b, y1), P(b, y0))); T.append((P(a, y0), P(a, y1), P(b, y1)))
    if vol(T) < 0:
        T = [(a, c, b) for a, b, c in T]
    return T

def box(x0, x1, y0, y1, z0, z1):
    return prism_xz([(x0, z0), (x1, z0), (x1, z1), (x0, z1)], y0, y1)

def write(name, T):
    with open(out / f"{name}.stl", "w") as f:
        f.write(f"solid {name}\n")
        for t in T:
            f.write(" facet normal 0 0 0\n  outer loop\n")
            for v in t: f.write(f"   vertex {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n")
            f.write("  endloop\n endfacet\n")
        f.write(f"endsolid {name}\n")

def vol(T):
    return sum(np.dot(a, np.cross(b, c)) for a, b, c in (np.array(t, float) for t in T)) / 6e9

LH, SS = H.LH, H.SS
lo, lt, _ = H.lower_profile(); sp, st, _ = H.sponson_profile()
lo_in = H.inset_polygon(lo, lt); sp_in = H.inset_polygon(sp, st)
w_lo = LH.outer_half_width - LH.side_thickness; w_sp = SS.outer_half_width - SS.side_thickness
xf, xw, t = SS.front_bulkhead_x, SS.firewall_x, SS.firewall_thickness
# check: the sponson's inner profile lies inside the lower one (so |y| < w_lo is the lower profile alone)
def inpoly(poly, pts):
    P = np.array(poly); x, z = pts[:, 0], pts[:, 1]; ins = np.zeros(len(pts), bool)
    for i in range(len(P)):
        (x1, z1), (x2, z2) = P[i - 1], P[i]
        c = ((z1 > z) != (z2 > z)) & (x < (x2 - x1) * (z - z1) / (z2 - z1 + 1e-30) + x1)
        ins ^= c
    return ins
spc = clip(clip(sp_in, 0, xw, True), 0, 2000, False)
xs = np.linspace(min(p[0] for p in spc), max(p[0] for p in spc), 300)
zs = np.linspace(min(p[1] for p in spc), max(p[1] for p in spc), 200)
XX, ZZ = np.meshgrid(xs, zs); pts = np.c_[XX.ravel(), ZZ.ravel()]
ins_sp = inpoly(spc, pts); ins_lo = inpoly(lo_in, pts)
print("sponson-only area fraction outside lower (x > firewall):", float((ins_sp & ~ins_lo).sum()) / max(ins_sp.sum(), 1))

def hull_piece(xa, xb):
    T = []
    p = clip(clip(lo_in, 0, xa, True), 0, xb, False)
    if len(p) >= 3: T += prism_xz(p, -w_lo, w_lo)
    q = clip(clip(sp_in, 0, xa, True), 0, xb, False)
    if len(q) >= 3:
        T += prism_xz(q, w_lo, w_sp); T += prism_xz(q, -w_sp, -w_lo)
    return T

drv = hull_piece(xf, 1e5)
fig = hull_piece(xw + t / 2, xf)
w, d, zt = SS.firewall_recess
belly_in = lo_in[0][1]
fig += box(xw + t / 2 - d, xw + t / 2, -w / 2, w / 2, max(belly_in, min(p[1] for p in lo_in)), zt)
write("cavity_driver_compartment", drv); write("cavity_fighting_compartment", fig)

# turret air (turret 0 deg): inner prism of the plan inset 80 / front 100, cut by the front plate
# (5 deg) and the roof (flat, 9 deg down forward of roof_break_x), plus the cupola drum's air
from scipy.spatial import HalfspaceIntersection, ConvexHull
TU, OV, TR = H.TU, H.OV, H.TR
R0, F0 = TU.rear_radius, TU.front_x_offset
R = R0 - TU.wall_thickness; F = F0 - TU.front_thickness
def side(W):
    a = math.atan2(W, F0) + math.acos(R0 / math.hypot(F0, W))
    return a, (R - F * math.cos(a)) / math.sin(a)
al, wl = side(TU.front_half_width[0]); ar, wr = side(TU.front_half_width[1])
hs = []          # A x + b <= 0
hs.append([1, 0, 0, -F])                                  # x <= F (front, refined by the plane below)
# straight walls: tangent at angle al (left), -ar (right): n = (cos a, sin a), n.p <= R
hs.append([math.cos(al), math.sin(al), 0, -R]); hs.append([math.cos(ar), -math.sin(ar), 0, -R])
for th in np.linspace(al, 2 * math.pi - ar, 97):          # the arc behind the tangent points
    hs.append([math.cos(th), math.sin(th), 0, -R])
z0 = OV.hull_height + OV.turret_hull_gap; zi0, zi1 = z0 - 1, z0 + TU.wall_height
hs.append([0, 0, -1, zi0]); hs.append([0, 0, 1, -zi1])
a = math.radians(TU.front_angle); xF = F0 - TU.front_thickness
hs.append([math.cos(a), 0, math.sin(a), -(math.cos(a) * xF + math.sin(a) * zi0)])
s = math.radians(TU.roof_slope); xb = TU.roof_break_x
hs.append([math.sin(s), 0, math.cos(s), -(math.sin(s) * xb + math.cos(s) * zi1)])
hs = np.array(hs, float)
hi = HalfspaceIntersection(hs, np.array([0.0, 0.0, 0.5 * (zi0 + zi1)]))
ch = ConvexHull(hi.intersections)
V = hi.intersections + np.array([TR.axis_x, 0, 0])
cen = V.mean(0)
Tt = []
for f in ch.simplices:
    a_, b_, c_ = V[f]
    if np.dot(np.cross(b_ - a_, c_ - a_), a_ - cen) < 0: b_, c_ = c_, b_
    Tt.append((tuple(a_), tuple(b_), tuple(c_)))
# cupola air: r = ro - wall, from the inner roof (zi1) up to under its top disk
cx, cy = TU.cupola_center; rc = TU.cupola_outer_diameter / 2 - TU.cupola_wall
zc0, zc1 = zi1, OV.turret_roof_height + TU.cupola_height - 20
ang = np.linspace(0, 2 * math.pi, 49)[:-1]
ring = [(TR.axis_x + cx + rc * math.cos(q), cy + rc * math.sin(q)) for q in ang]
cyl = []
n = len(ring)
for i in range(n):
    p, q = ring[i], ring[(i + 1) % n]
    c0 = (TR.axis_x + cx, cy)
    cyl.append(((c0[0], c0[1], zc0), (q[0], q[1], zc0), (p[0], p[1], zc0)))
    cyl.append(((c0[0], c0[1], zc1), (p[0], p[1], zc1), (q[0], q[1], zc1)))
    cyl.append(((p[0], p[1], zc0), (q[0], q[1], zc0), (q[0], q[1], zc1)))
    cyl.append(((p[0], p[1], zc0), (q[0], q[1], zc1), (p[0], p[1], zc1)))
write("cavity_turret_az000", Tt + cyl)   # one file: the two shells only touch at z = zi1 (ray parity stays right)
print("volumes m3: driver %.3f fighting %.3f turret %.3f cupola %.3f" % (vol(drv), vol(fig), vol(Tt), vol(cyl)))
print("tangent half widths at front:", round(wl), round(wr), "turret z", zi0, zi1)
