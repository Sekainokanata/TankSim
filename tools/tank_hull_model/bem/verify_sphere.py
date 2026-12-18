"""Check the Burton-Miller sound-hard formulation used in run_bem.py against the
series solution for a rigid sphere in a plane wave (exp(+ikr) convention)."""
import numpy as np, time, sys
import bempp_cl.api as bempp
from bempp_cl.api.operators.boundary import helmholtz, sparse
from bempp_cl.api.operators.potential import helmholtz as hpot
from scipy.special import spherical_jn, spherical_yn, eval_legendre

def series(k, a, pts):
    r = np.linalg.norm(pts, axis=0); ct = pts[0] / r
    us = np.zeros(r.shape, complex)
    for n in range(60):
        jp = spherical_jn(n, k*a, True); hp = jp + 1j*spherical_yn(n, k*a, True)
        h = spherical_jn(n, k*r) + 1j*spherical_yn(n, k*r)
        us += -(1j**n)*(2*n+1)*jp/hp*h*eval_legendre(n, ct)
    return us

def solve(k, h, sign):
    grid = bempp.shapes.sphere(r=1.0, h=h)
    sp = bempp.function_space(grid, "P", 1)
    I = sparse.identity(sp, sp, sp); K = helmholtz.double_layer(sp, sp, sp, k)
    W = helmholtz.hypersingular(sp, sp, sp, k)
    eta = sign*1j/k
    A = (0.5*I - K + eta*W).weak_form().A
    if not isinstance(A, np.ndarray): A = np.asarray(A.todense()) if hasattr(A,'todense') else A
    @bempp.complex_callable
    def f(x, n, d, res):
        res[0] = np.exp(1j*k*x[0]) + eta*1j*k*n[0]*np.exp(1j*k*x[0])
    g = bempp.GridFunction(sp, fun=f, dual_space=sp)
    rhs = g.projections(sp)
    u = np.linalg.solve(A, rhs)
    th = np.linspace(0, np.pi, 19); pts = 3*np.vstack([np.cos(th), np.sin(th), 0*th])
    D = hpot.double_layer(sp, pts, k)
    us = D.evaluate(bempp.GridFunction(sp, coefficients=u)).ravel()
    ref = series(k, 1.0, pts)
    return sp.global_dof_count, np.max(np.abs(us-ref))/np.max(np.abs(ref))

import sys as _s
if "--plane" in _s.argv:
 for k in (1.0, np.pi, 4.4934):
    for s in (1, -1):
        t=time.time(); n, e = solve(k, 0.12, s)
        print(f"k={k:.4f} sign={s:+d} dofs={n} rel.err={e:.3e} ({time.time()-t:.1f}s)")


# ---- point source 6 cm from a rigid unit sphere, gmsh mesh refined near it ----
def point_series(k, a, r0, pts):
    r = np.linalg.norm(pts, axis=0); ct = (pts[2]) / r   # source on +z axis
    us = np.zeros(r.shape, complex)
    for n in range(120):
        jp = spherical_jn(n, k*a, True); hp = jp + 1j*spherical_yn(n, k*a, True)
        h0 = spherical_jn(n, k*r0) + 1j*spherical_yn(n, k*r0)
        h = spherical_jn(n, k*r) + 1j*spherical_yn(n, k*r)
        us += -(1j*k/(4*np.pi))*(2*n+1)*h0*jp/hp*h*eval_legendre(n, ct)
    return us

def point_test(k, h, r0=1.06):
    import sys; sys.path.insert(0, ".")
    from geometry import mesh
    mesh(None, h, "mesh/_sphere.msh", refine_pts=[(0, 0, r0)], sphere_r=1.0)
    grid = bempp.import_grid("mesh/_sphere.msh")
    sp = bempp.function_space(grid, "P", 1)
    I = sparse.identity(sp, sp, sp); K = helmholtz.double_layer(sp, sp, sp, k)
    W = helmholtz.hypersingular(sp, sp, sp, k); eta = 1j/k
    A = (0.5*I - K + eta*W).weak_form().A
    src = np.array([0, 0, r0])
    @bempp.complex_callable
    def f(x, n, d, res):
        dx = x - src; r = np.sqrt(dx[0]**2+dx[1]**2+dx[2]**2)
        g = np.exp(1j*k*r)/(4*np.pi*r)
        dg = g*(1j*k - 1/r)*(dx[0]*n[0]+dx[1]*n[1]+dx[2]*n[2])/r
        res[0] = g + eta*dg
    rhs = bempp.GridFunction(sp, fun=f, dual_space=sp).projections(sp)
    from rhs import assemble
    rhs2 = assemble(sp, k, [src], eta)[:, 0]
    # image source of rhs.assemble lies at z=-r0, inside the sphere for this test -> subtract it
    src_i = src*np.array([1,1,-1])
    @bempp.complex_callable
    def fi(x, n, d, res):
        dx = x - src_i; r = np.sqrt(dx[0]**2+dx[1]**2+dx[2]**2)
        g = np.exp(1j*k*r)/(4*np.pi*r)
        dg = g*(1j*k - 1/r)*(dx[0]*n[0]+dx[1]*n[1]+dx[2]*n[2])/r
        res[0] = g + eta*dg
    rhs2 -= bempp.GridFunction(sp, fun=fi, dual_space=sp).projections(sp)
    print("   numpy rhs vs bempp rhs (order 6): rel diff", np.linalg.norm(rhs2-rhs)/np.linalg.norm(rhs))
    rhs = rhs2
    u = np.linalg.solve(A, rhs)
    th = np.linspace(0, np.pi, 19); pts = 5*np.vstack([np.sin(th), 0*th, np.cos(th)])
    us = hpot.double_layer(sp, pts, k).evaluate(bempp.GridFunction(sp, coefficients=u)).ravel()
    ref = point_series(k, 1.0, r0, pts)
    dx = pts - src[:, None]; rr = np.linalg.norm(dx, axis=0); ui = np.exp(1j*k*rr)/(4*np.pi*rr)
    e_tot = np.max(np.abs((us+ui)-(ref+ui)))/np.max(np.abs(ref+ui))
    return sp.global_dof_count, e_tot

if __name__ == "__main__" and "--point" in sys.argv:
    bempp.GLOBAL_PARAMETERS.quadrature.regular = 6
    for k, h in ((1.0, 0.4), (3.66, 0.2), (6.4, 0.11)):
        t = time.time(); n, e = point_test(k, h)
        print(f"point source r0=1.06: k={k} h={h} dofs={n} total-field rel.err={e:.3e} ({time.time()-t:.1f}s)")


def check_far_matrix(k=np.pi, h=0.12):
    """Plane wave on the rigid unit sphere, scattered field at r = 100 m from
    run_bem.far_matrix compared with the series solution."""
    from run_bem import far_matrix
    grid = bempp.shapes.sphere(r=1.0, h=h)
    sp = bempp.function_space(grid, "P", 1)
    I = sparse.identity(sp, sp, sp); K = helmholtz.double_layer(sp, sp, sp, k)
    W = helmholtz.hypersingular(sp, sp, sp, k); eta = 1j / k
    A = (0.5 * I - K + eta * W).weak_form().A
    @bempp.complex_callable
    def f(x, n, d, res):
        res[0] = np.exp(1j*k*x[0]) + eta*1j*k*n[0]*np.exp(1j*k*x[0])
    u = np.linalg.solve(A, bempp.GridFunction(sp, fun=f, dual_space=sp).projections(sp))
    th = np.linspace(0, np.pi, 19); pts = 100 * np.vstack([np.cos(th), np.sin(th), 0 * th])
    b = far_matrix(sp, pts, k) @ u
    ref = series(k, 1.0, pts)
    return np.max(np.abs(b - ref)) / np.max(np.abs(ref))

if __name__ == "__main__" and "--far" in sys.argv:
    print("far_matrix vs bempp potential: rel. diff", check_far_matrix())
