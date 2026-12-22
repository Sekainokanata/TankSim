"""Radiation of point sources on the Tiger 131 envelope over rigid ground (BEM).

Burton-Miller, sound-hard, P1 (checked against the series solution for a rigid
sphere in verify_sphere.py). Ground: image method (envelope mirrored at Z = 0,
each source paired with its image). For every frequency the matrix is LU-
factorised once and solved for all sources; the field is evaluated on a
hemisphere of radius R_OBS around the turret axis.

Writes raw/az{az}_h{h}_f{f}.npz with
  p_tank  [n_src, n_obs]  total pressure with the tank (source strength 1: p_free = e^{ikr}/4πr)
  p_gnd   [n_src, n_obs]  same source over the bare rigid ground
  p_free  [n_src, n_obs]  same source in free space
Usage: python run_bem.py --az 0 --h 0.4 --f 25 31.5 40
"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np
import scipy.linalg as sla
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bempp_cl.api as bempp  # noqa
from bempp_cl.api.operators.boundary import helmholtz, sparse  # noqa
from bempp_cl.api.operators.potential import helmholtz as hpot  # noqa
from geometry import H, envelope, mesh  # noqa
from rhs import assemble as rhs_assemble  # noqa
from build123d import export_step  # noqa

C = 343.0
AXIS_X = H.TR.axis_x / 1000   # turret axis, m (hull frame), centre of the observation sphere
R_OBS = 100.0
AZ_OBS = np.arange(0, 360, 10.0)                 # 0 = forward (+X), 90 = left (+Y)
EL_OBS = np.array([0, 5, 10, 20, 30, 45, 60, 75, 90.0])

def obs_points():
    A, E = np.meshgrid(np.radians(AZ_OBS), np.radians(EL_OBS), indexing="ij")
    x = AXIS_X + R_OBS * np.cos(E) * np.cos(A)
    y = R_OBS * np.cos(E) * np.sin(A)
    z = R_OBS * np.sin(E)
    return np.vstack([x.ravel(), y.ravel(), z.ravel()])

def green(k, src, pts):
    r = np.linalg.norm(pts - src[:, None], axis=0)
    return np.exp(1j * k * r) / (4 * np.pi * r)

def far_matrix(space, pts, k):
    """Double-layer potential D[u](x) = ∫ dG(x,y)/dn_y u(y) dS_y as a matrix
    [n_obs, n_dofs] for P1 coefficients. The observation points are 100 m away,
    so a 6-point rule per triangle is exact to plotting accuracy (checked against
    bempp's potential operator: see check_far_matrix)."""
    from rhs import BARY, W
    g = space.grid
    V = g.vertices.T; E = g.elements.T; Nrm = g.normals; Ar = g.volumes
    X = np.einsum("qa,eac->eqc", BARY, V[E])                  # [ne, nq, 3]
    wq = (W[None, :] * Ar[:, None])                             # [ne, nq]
    M = np.zeros((pts.shape[1], space.global_dof_count), complex)
    l2g = space.local2global; mult = space.local_multipliers
    for i0 in range(0, len(E), 2000):
        sl = slice(i0, i0 + 2000)
        d = pts.T[:, None, None, :] - X[None, sl]                # [no, ne, nq, 3]
        r = np.linalg.norm(d, axis=3)
        G = np.exp(1j * k * r) / (4 * np.pi * r)
        dG = G * (1j * k - 1 / r) * (-np.sum(d * Nrm[None, sl, None, :], axis=3) / r)
        kw = dG * wq[None, sl]                                   # [no, ne, nq]
        loc = np.einsum("oeq,qa->oea", kw, BARY) * mult[sl][None]   # [no, ne, 3]
        for a in range(3):
            np.add.at(M.T, l2g[sl][:, a], loc[:, :, a].T)
    return M

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--az", type=int, default=0)
    ap.add_argument("--h", type=float, default=0.4)
    ap.add_argument("--f", type=float, nargs="+", required=True)
    ap.add_argument("--single", action="store_true", help="single precision assembly")
    a = ap.parse_args()
    if a.single:
        bempp.GLOBAL_PARAMETERS.precision = "single"
    S = json.load(open(HERE.parent / "out" / "sources.json", encoding="utf-8"))["turret"][str(a.az)]["sources"]
    names = list(S)
    src = np.array([np.array(S[n]["hull_mm"]) / 1000 for n in names])
    tag = f"az{a.az:03d}_h{int(round(a.h*1000)):03d}"
    st = HERE / "mesh" / f"envelope_az{a.az:03d}.step"
    if not st.exists():
        export_step(envelope(a.az), str(st))
    msh = HERE / "mesh" / f"{tag}.msh"
    if not msh.exists():
        mesh(st, a.h, msh, refine_pts=[p for n, p in zip(names, src) if n != "muzzle"])
    grid = bempp.import_grid(str(msh))
    sp = bempp.function_space(grid, "P", 1)
    N = sp.global_dof_count
    print(f"{tag}: {grid.number_of_elements} triangles, {N} dofs", flush=True)
    pts = obs_points()
    (HERE / "raw").mkdir(exist_ok=True)
    log = []
    for f in a.f:
        k = 2 * np.pi * f / C
        eta = 1j / k
        t0 = time.time()
        print(f"f={f} start", flush=True)
        I = sparse.identity(sp, sp, sp).weak_form().A
        A = helmholtz.hypersingular(sp, sp, sp, k).weak_form().A
        A *= eta
        print(f"  W {time.time()-t0:.1f}s", flush=True)
        A -= helmholtz.double_layer(sp, sp, sp, k).weak_form().A
        A += 0.5 * (I.toarray() if hasattr(I, "toarray") else I)
        t1 = time.time()
        lu = sla.lu_factor(A, overwrite_a=True, check_finite=False)
        del A
        t2 = time.time()
        U = sla.lu_solve(lu, rhs_assemble(sp, k, src, eta), check_finite=False)
        del lu
        p_s = (far_matrix(sp, pts, k) @ U).T
        p_free = np.array([green(k, s, pts) for s in src])
        p_gnd = p_free + np.array([green(k, s * np.array([1, 1, -1]), pts) for s in src])
        t3 = time.time()
        np.savez_compressed(HERE / "raw" / f"{tag}_f{f:07.2f}.npz", p_tank=p_gnd + p_s, p_gnd=p_gnd,
                            p_free=p_free, names=names, src=src, f=f, az=a.az, h=a.h, dofs=N,
                            az_obs=AZ_OBS, el_obs=EL_OBS, r_obs=R_OBS, axis_x=AXIS_X)
        msg = (f"f={f:7.2f} Hz  assemble {t1-t0:6.1f}s  LU {t2-t1:6.1f}s  rest {t3-t2:6.1f}s  "
               f"lambda/h={C/f/a.h:.1f}")
        print(msg, flush=True); log.append(msg)
    with open(HERE / "raw" / "run_log.txt", "a", encoding="utf-8") as fh:
        fh.write(f"{time.strftime('%H:%M:%S')} {tag} N={N}\n" + "\n".join(log) + "\n")

if __name__ == "__main__":
    main()
