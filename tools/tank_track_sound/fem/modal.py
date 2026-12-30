"""Modal analysis of the detailed running gear parts (FEM).

STEP (cad/out_detail/parts) -> gmsh linear tets -> scikit-fem quadratic
(P2) elasticity -> scipy eigsh (shift-invert) -> mode table.

For each mode the table gives:
  f_hz            natural frequency
  eta             loss factor used by the sound model (material + joints,
                  from params/running_gear_detail.yaml materials)
  gain[point]     mass-normalised mode shape at an excitation / listening
                  point, in the direction named for that point
                  (m/(N s^2) units folded: phi in 1/sqrt(kg))
  rad_surface     sqrt(int over the whole boundary of (u.n)^2 dA) of the
                  mass-normalised shape (m^2/sqrt(kg))
  sigma           radiation efficiency 1/(1+(fc/f)^2) (plate approximation,
                  fc from the dominant thickness)
  rad             rad_surface * sqrt(sigma)   (2026-12-17: was rad_surface *
                  sigma; power ~ sigma, so pressure ~ sqrt(sigma)). The sound
                  model multiplies by sqrt(Q/(4 pi)) itself (track_sound.yaml
                  radiation.directivity_q).

2026-12-17: gains are interpolated at the point with the P2 basis (probes),
falling back to the nearest node only when the point lies outside the mesh;
the eigen solver factorises K - sigma M with MKL PARDISO (much less memory
than SuperLU) when pypardiso is available. Mesh size can be scaled for the
convergence study:

    python modal.py [--scale S] [--out DIR] [--no-shapes] [part ...]

Boundary conditions: wheels clamped on the hub bore; the track link is
free-free (the 6 rigid modes are dropped); the pin is not analysed.
The rubber tyre is not meshed: its mass is smeared onto the rim band as
extra density, and its stiffness enters the sound model as the contact
spring (see track sound model).

    parts: link wheel sprocket idler
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import gmsh
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla
import yaml
from skfem import Basis, BilinearForm, ElementTetP2, ElementVector, FacetBasis, MeshTet
from skfem.helpers import dot
from skfem.models.elasticity import lame_parameters, linear_elasticity

ROOT = Path(__file__).resolve().parents[1]
PARTS = ROOT / "cad" / "out_detail" / "parts"
OUT = ROOT / "fem" / "out"
DET = yaml.safe_load((ROOT / "cad" / "params" / "running_gear_detail.yaml").read_text(encoding="utf-8"))
RG = yaml.safe_load((ROOT / "cad" / "params" / "running_gear.yaml").read_text(encoding="utf-8"))


def v(group, key, src=DET):
    return float(src[group][key]["value"])


E = v("materials", "steel_youngs_modulus") * 1e9
NU = v("materials", "steel_poisson")
RHO = float(RG["materials"]["steel_density"]["value"])
RHO_RUBBER = float(RG["materials"]["rubber_density"]["value"])
ETA_STEEL = v("materials", "cast_steel_loss_factor")
SCALE = 1.0            # mesh size multiplier (convergence study)

os.environ.setdefault("PYPARDISO_MKL_RT", "/usr/local/lib/libmkl_rt.so.3")
try:
    import pypardiso
except Exception:          # pragma: no cover
    pypardiso = None


# ---------------------------------------------------------------- meshing
def mesh_step(step: Path, size: float) -> MeshTet:
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add(step.stem)
    gmsh.model.occ.importShapes(str(step))
    gmsh.model.occ.synchronize()
    size = size * SCALE
    gmsh.option.setNumber("Mesh.MeshSizeMax", size)
    gmsh.option.setNumber("Mesh.MeshSizeMin", size * 0.3)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 12)
    gmsh.option.setNumber("Mesh.Algorithm3D", 10)  # HXT
    gmsh.model.mesh.generate(3)
    tags, coords, _ = gmsh.model.mesh.getNodes()
    xyz = coords.reshape(-1, 3) / 1000.0  # mm -> m
    idx = {t: i for i, t in enumerate(tags)}
    et, nt = gmsh.model.mesh.getElementsByType(4)
    tets = np.vectorize(idx.get)(nt.reshape(-1, 4))
    gmsh.finalize()
    used = np.unique(tets)
    remap = -np.ones(len(xyz), int)
    remap[used] = np.arange(len(used))
    return MeshTet(xyz[used].T, remap[tets].T)


# ---------------------------------------------------------------- solving

FMAX = None          # Hz; when set, solve shift slices until all modes below FMAX are found
SLICE_K = 60         # modes per shift slice


def _eig(Kc, Mc, sigma, k):
    """k eigenpairs of Kc x = lam Mc x nearest sigma, sorted by lam."""
    if pypardiso is not None:
        A = (Kc - sigma * Mc).tocsr()
        solver = pypardiso.PyPardisoSolver(mtype=-2)
        U = sp.triu(A, format="csr")
        solver.factorize(U)
        OPinv = sla.LinearOperator(A.shape, matvec=lambda x: solver.solve(U, np.asarray(x).ravel()),
                                   dtype=float)
        lam_, X = sla.eigsh(Kc, k=k, M=Mc, sigma=sigma, which="LM", OPinv=OPinv)
        solver.free_memory(everything=True)
    else:
        lam_, X = sla.eigsh(Kc, k=k, M=Mc, sigma=sigma, which="LM")
    o = np.argsort(lam_)
    return lam_[o], X[:, o]


def _cut(f):
    """A frequency between two of the top modes of a slice, not inside a
    (numerically split) doublet: everything below it is trusted."""
    for j in range(len(f) - 2, 1, -1):
        if (f[j] - f[j - 1]) / f[j] > 1e-4:
            return 0.5 * (f[j] + f[j - 1])
    raise RuntimeError("slice too small to place a cut")


def _slices(Kc, Mc, f, X, fmax):
    """Spectrum slicing (2026-12-17): continue the first slice with new
    shifts placed at the cut of the previous slice. Each new slice holds the
    SLICE_K modes nearest its shift, i.e. a contiguous run of the spectrum
    around the cut, so no mode between slices is missed; modes below the cut
    come from the previous slice. The overlap is checked (count and
    frequencies) and printed."""
    fs, Xs = [], []
    lo = 0.0
    while True:
        if f[-1] >= fmax:
            m = (f >= lo) & (f <= fmax)
            fs.append(f[m]); Xs.append(X[:, m])
            break
        hi = _cut(f)
        m = (f >= lo) & (f < hi)
        fs.append(f[m]); Xs.append(X[:, m])
        prev_over = f[f >= hi]
        # place the shift above the cut by 0.7 of the previous slice's half
        # width (in lambda), so most of the new slice is new; the run must
        # still reach below the cut, otherwise retry with the shift at the cut
        l_hi = (2 * np.pi * hi) ** 2
        lw = ((2 * np.pi * f[-1]) ** 2 - (2 * np.pi * f[0]) ** 2) / 2
        lam_, Xn = _eig(Kc, Mc, l_hi + 0.7 * lw, SLICE_K)
        fn = np.sqrt(np.clip(lam_, 0, None)) / (2 * np.pi)
        if fn[0] >= hi:
            lam_, Xn = _eig(Kc, Mc, l_hi, SLICE_K)
            fn = np.sqrt(np.clip(lam_, 0, None)) / (2 * np.pi)
        # overlap check: modes of the new slice in [hi, top of old slice]
        new_over = fn[(fn >= hi) & (fn <= prev_over[-1] * (1 + 1e-4))]
        ok = len(new_over) == len(prev_over) and np.allclose(new_over, prev_over, rtol=1e-4)
        print(f"  slice at {hi:.1f} Hz: {fn[0]:.1f}..{fn[-1]:.1f} Hz, overlap "
              f"{len(prev_over)}/{len(new_over)} {'ok' if ok else 'MISMATCH'}", flush=True)
        if not ok:
            raise RuntimeError(f"slice overlap mismatch: {prev_over}, {fn[fn >= hi][:4]}")
        lo, f, X = hi, fn, Xn
    return np.concatenate(fs), np.concatenate(Xs, axis=1)

def solve(mesh: MeshTet, n_modes: int, clamp=None, extra_rho=None, free=False):
    e = ElementVector(ElementTetP2())
    ib = Basis(mesh, e, intorder=4)
    lam, mu = lame_parameters(E, NU)
    K = linear_elasticity(lam, mu).assemble(ib)

    if extra_rho is None:
        rho_el = np.full(mesh.nelements, RHO)
    else:
        rho_el = RHO + extra_rho(mesh.p[:, mesh.t].mean(axis=1))

    @BilinearForm
    def mass(u, w, p):
        return p["rho"] * dot(u, w)

    M = mass.assemble(ib, rho=ib.interpolate(np.repeat(rho_el[:, None], 0, 1)) if False
                      else rho_el[:, None] * np.ones((1, ib.X.shape[-1])))
    if clamp is not None:
        facets = mesh.facets_satisfying(clamp)
        D = ib.get_dofs(facets).all()
        I = ib.complement_dofs(D)
    else:
        I = np.arange(K.shape[0])
    Kc, Mc = K[I][:, I].tocsc(), M[I][:, I].tocsc()
    sigma = -(2 * np.pi * 5.0) ** 2 if free else 0.0
    k = n_modes + (6 if free else 0)
    lam_, X = _eig(Kc, Mc, sigma, k)
    f = np.sqrt(np.clip(lam_, 0, None)) / (2 * np.pi)
    if free:
        keep = f > 20.0
        f, X = f[keep], X[:, keep]
    if FMAX is None:
        f, X = f[:n_modes], X[:, :n_modes]
    else:
        f, X = _slices(Kc, Mc, f, X, FMAX)
    full = np.zeros((K.shape[0], X.shape[1]))
    full[I] = X
    mass_kg = float((rho_el * mesh_volumes(mesh)).sum())
    return ib, f, full, mass_kg


def mesh_volumes(mesh: MeshTet) -> np.ndarray:
    p = mesh.p[:, mesh.t]
    a, b, c = p[:, 1] - p[:, 0], p[:, 2] - p[:, 0], p[:, 3] - p[:, 0]
    return np.abs(np.einsum("ij,ij->j", a, np.cross(b, c, axis=0))) / 6


def shape_at(ib: Basis, X: np.ndarray, point, direction) -> np.ndarray:
    """Mode shape component along `direction` at `point`, interpolated with
    the P2 basis; nearest node if the point is outside the mesh."""
    d = np.asarray(direction, float)
    d /= np.linalg.norm(d)
    try:
        Pm = ib.probes(np.asarray(point, float).reshape(3, 1))   # (3, N)
        return d @ (Pm @ X)
    except Exception:
        pass
    nodes = ib.doflocs[:, ib.nodal_dofs[0]]
    j = np.argmin(((nodes.T - np.asarray(point)) ** 2).sum(1))
    comp = np.array([X[ib.nodal_dofs[c, j]] for c in range(3)])  # (3, modes)
    return d @ comp


def radiation(mesh: MeshTet, ib: Basis, X: np.ndarray, f: np.ndarray, h_plate: float):
    """sqrt(int (u.n)^2 dA) * sigma(f) over the whole boundary."""
    fb = FacetBasis(mesh, ElementVector(ElementTetP2()), facets=mesh.boundary_facets(),
                    intorder=4)
    out = []
    n = fb.normals
    dA = fb.dx
    for i in range(X.shape[1]):
        u = fb.interpolate(X[:, i]).value  # (3, nf, nq)
        un = (u * n).sum(0)
        out.append(np.sqrt((un ** 2 * dA).sum()))
    # plate coincidence frequency in air, c=343, for the dominant thickness
    cl = np.sqrt(E / (RHO * (1 - NU ** 2)))
    fc = 343.0 ** 2 / (1.8138 * cl * h_plate)
    sigma = 1.0 / (1.0 + (fc / np.maximum(f, 1.0)) ** 2)
    return np.array(out), sigma, fc


# ---------------------------------------------------------------- parts
def part_link():
    m = mesh_step(PARTS / "track_link_detail.step", 9.0)
    ib, f, X, mass = solve(m, 30, free=True)
    yc = -(725 - 520) / 2 / 1000
    pts = {  # name: (point m, direction)
        "wheel_path_centre": ((0, yc + 0.048, 0.0), (0, 0, 1)),
        "wheel_path_outer": ((0, yc + 0.178, 0.0), (0, 0, 1)),
        "guide_tooth_tip": ((0, yc + 0.115, 0.095), (0, 1, 0)),
        # 2026-12-31, new link: the tooth pushes the pin that lies bare in the hole, the pin the eye beside it
        "sprocket_window": ((-0.083, 0.1135, -0.026), (1, 0, 0)),
        "grouser_bottom": ((0.032, 0.020, -0.100), (0, 0, 1)),       # the one bar, beside its middle notch
        "extension_end": ((0.0, 0.355, -0.010), (0, 0, 1)),
    }
    return m, ib, f, X, mass, pts, 0.020, v("materials", "joint_loss_factor_link")


def _wheel_bore_clamp(bore_r):
    return lambda x: np.abs(np.hypot(x[0], x[1]) - bore_r) < 2.5e-3


def part_wheel():
    m = mesh_step(PARTS / "road_wheel_detail.step", 14.0)
    r_out = v("road_wheel", "diameter", RG) / 2 / 1000
    r_rim = r_out - v("road_wheel", "tyre_thickness", RG) / 1000
    fb = v("road_wheel", "rim_band_thickness") / 1000
    tyre_mass = 11.48
    hw = v("road_wheel", "tyre_width", RG) / 2 / 1000
    band_vol = np.pi * (r_rim ** 2 - (r_rim - fb) ** 2) * (2 * hw + 0.008)
    extra = tyre_mass / band_vol

    def extra_rho(c):
        r = np.hypot(c[0], c[1])
        return np.where(r > r_rim - fb - 1e-3, extra, 0.0)

    ib, f, X, mass = solve(m, 40, clamp=_wheel_bore_clamp(v("road_wheel", "hub_bore") / 2000),
                           extra_rho=extra_rho)
    pts = {
        "rim_radial": ((0, -(r_rim - 0.004), 0.0), (0, 1, 0)),
        "rim_axial": ((0, -(r_rim - 0.004), 0.0), (0, 0, 1)),
        "disc_mid_axial": ((0, -(r_rim * 0.62), 0.035), (0, 0, 1)),
    }
    return m, ib, f, X, mass, pts, 0.008, v("materials", "joint_loss_factor_wheel")


def part_sprocket():
    m = mesh_step(PARTS / "sprocket_detail.step", 18.0)
    half = v("sprocket", "ring_spacing", RG) / 2 / 1000
    rp = 0.130 / (2 * np.sin(np.pi / 20))
    a = np.pi / 20  # a tooth lies half a step from the seat at angle 0
    pts = {
        "tooth_tip_tangential": ((0.452 * np.cos(a), 0.452 * np.sin(a), half),
                                 (-np.sin(a), np.cos(a), 0)),
        "seat_radial": ((rp - 0.036, 0.0, half), (1, 0, 0)),
        "ring_axial": ((0.38 * np.cos(a), 0.38 * np.sin(a), half), (0, 0, 1)),
    }
    return (m, *solve(m, 40, clamp=_wheel_bore_clamp(v("sprocket", "hub_bore") / 2000))[0:4], pts,
            0.028, v("materials", "joint_loss_factor_wheel"))


def part_idler():
    m = mesh_step(PARTS / "idler_detail.step", 14.0)
    half = v("idler", "rim_spacing", RG) / 2 / 1000
    pts = {
        "rim_radial": ((0, -0.345, half), (0, 1, 0)),
        "rim_axial": ((0, -0.345, half), (0, 0, 1)),
    }
    return (m, *solve(m, 40, clamp=_wheel_bore_clamp(v("idler", "hub_bore") / 2000))[0:4], pts,
            0.012, v("materials", "joint_loss_factor_wheel"))


PARTS_FN = {"link": part_link, "wheel": part_wheel, "sprocket": part_sprocket, "idler": part_idler}


def run(name: str, out_dir: Path = OUT, shapes: bool = True) -> dict:
    t0 = time.time()
    m, ib, f, X, mass, pts, h, eta_joint = PARTS_FN[name]()
    rad_s, sig, fc = radiation(m, ib, X, f, h)
    rad = rad_s * np.sqrt(sig)
    gains = {k: shape_at(ib, X, p, d).tolist() for k, (p, d) in pts.items()}
    eta = ETA_STEEL + eta_joint
    res = {
        "part": name, "elements": int(m.nelements), "dofs": int(X.shape[0]),
        "fem_mass_kg": round(mass, 2), "coincidence_hz": round(float(fc), 1),
        "eta": eta, "f_hz": [round(float(x), 2) for x in f],
        "gain": {k: [float(f"{g:.4g}") for g in gv] for k, gv in gains.items()},
        "rad": [float(f"{r:.4g}") for r in rad],
        "rad_surface": [float(f"{r:.4g}") for r in rad_s],
        "sigma": [float(f"{x:.4g}") for x in sig],
        "mesh_scale": SCALE,
        "rad_definition": "rad = rad_surface * sqrt(sigma); multiply by sqrt(Q/4pi) for p at 1 m",
        "points_m": {k: [list(map(float, p)), list(map(float, d))] for k, (p, d) in pts.items()},
        "fmax_hz": FMAX,
        "seconds": round(time.time() - t0, 1),
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / f"modes_{name}.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    if shapes:
        np.save(out_dir / f"shapes_{name}.npy", X.astype(np.float32))
    print(f"{name}: {m.nelements} tets, {X.shape[0]} dof, mass {mass:.1f} kg, "
          f"f1..5 {np.round(f[:5], 1)} Hz, {res['seconds']} s", flush=True)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="*")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--no-shapes", action="store_true")
    ap.add_argument("--fmax", type=float, default=5700.0,
                    help="solve all modes up to this frequency (Hz); 0 = fixed mode counts of the first version")
    a = ap.parse_args()
    SCALE = a.scale
    FMAX = a.fmax or None
    for n in a.parts or list(PARTS_FN):
        run(n, a.out, not a.no_shapes)
