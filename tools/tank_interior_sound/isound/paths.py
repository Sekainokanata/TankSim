"""Transfer functions from each kind of source to an ear inside the compartment.

Frequency grid: rfft of NFFT samples at FS. Every transfer function is
"pressure at the ear per unit source" where the source unit is
  int_ac / bay_ac / ext_ac : pressure at 1 m in free field (Pa*m)
  force                    : point force on a panel (N)

Low band (below the crossover, design doc 9.2): modal sum over the air modes of
the compartment (voxel finite volumes, cavity.py) with the 0th mode replaced by
the Helmholtz breathing of the whole volume through its openings. Panels driven
by forces are simply supported plates; their modes put volume velocity into
the air modes (weak coupling: the air does not load the steel back).

High band: statistical (SEA-like) energy balance in a diffuse field, plus the
direct sound for acoustic sources. The reverberant part is realised with a
shared decaying noise tail per ear (band T60 from Eyring), shaped by each
source's smooth power transfer, so different sources keep their own spectra.

The two bands are blended with power-complementary cos/sin weights on log f.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from . import cavity as CV
from . import geometry as GE
from .params import C_AIR, FS, P, RHO, RHOC
from .params import frame as _frame

NFFT = 65536
F = np.fft.rfftfreq(NFFT, 1 / FS)
W = 2 * np.pi * F
K = W / C_AIR
YC = 0.0          # vehicle frame: hull centreline (was -1.411 in the old sound frame)


def steel():
    return P("steel", "E"), P("steel", "rho"), P("steel", "nu")


def plate_D(h):
    E, _, nu = steel()
    return E * h ** 3 / (12 * (1 - nu ** 2))


def f_coinc(h):
    E, rho, _ = steel()
    return C_AIR ** 2 / (2 * np.pi) * math.sqrt(rho * h / plate_D(h))


def crossover_weights():
    f1, f2 = P("modes", "crossover")
    x = np.clip((np.log(np.maximum(F, 1)) - math.log(f1)) / (math.log(f2) - math.log(f1)), 0, 1)
    th = x * np.pi / 2
    return np.cos(th), np.sin(th)


def alpha_f():
    b = np.array(P("absorption", "bands_hz"), float)
    a = np.array(P("absorption", "alpha"), float)
    return np.interp(np.log(np.maximum(F, 1)), np.log(b), a)


# ------------------------------------------------------------------ panels
@dataclass
class Panel:
    name: str
    axis: int            # normal axis 0/1/2
    plane: float
    u_ax: int
    u0: float
    u1: float
    v_ax: int
    v0: float
    v1: float
    h: float
    sign: float          # inward normal sign along axis
    f: np.ndarray = None
    mn: np.ndarray = None
    M: float = 0.0
    faces: np.ndarray = None    # air cell flat indices of the faces on the panel
    fpos: np.ndarray = None

    @property
    def a(self):
        return self.u1 - self.u0

    @property
    def b(self):
        return self.v1 - self.v0

    @property
    def m2(self):
        return steel()[1] * self.h

    def psi(self, pts):
        u = (np.asarray(pts)[..., self.u_ax] - self.u0) / self.a
        v = (np.asarray(pts)[..., self.v_ax] - self.v0) / self.b
        u, v = np.clip(u, 0, 1), np.clip(v, 0, 1)
        return np.sin(np.pi * self.mn[:, 0][:, None] * u[None]) * np.sin(np.pi * self.mn[:, 1][:, None] * v[None])


AX = {"x": 0, "y": 1, "z": 2}


class GridPanel(Panel):
    """A plate with welded stiffeners, solved on a grid (2026-12-23, 本拠: the floor's 25 / 40 Hz).

    The floor of the crew compartment is the 25 mm belly plate with 4 transverse struts
    (135 x 10 mm, pitch 515 mm) and 2 longitudinal struts (190 x 8 mm at y +-465 mm) welded on it
    (cad/params/hull.yaml structure, B:Struts-5 / B:Floor-struts), not one plain 3.5 x 1.8 m plate.
    Kirchhoff plate on a grid of nodes (finite-difference energy method): the strain energy
    1/2 D (w_xx^2 + w_yy^2 + 2 nu w_xx w_yy + 2 (1 - nu) w_xy^2) at every node, plus
    1/2 EI w_ss^2 of a strut along its line (EI about the strut's own centroid plus its offset
    from the plate's mid-plane, the plate counted in D), lumped masses. Edges: clamped (w = 0,
    no slope: ghost node = mirror) or simply supported (ghost = - mirror). The modes are mass
    normalised, so the modal mass is 1 and psi() is the mode shape (bilinear between nodes)."""

    def build(self, d):
        g = d.get("grid_h", 0.04)
        E, rho, nu = steel()
        nx = max(int(round(self.a / g)), 4)
        ny = max(int(round(self.b / g)), 4)
        hx, hy = self.a / nx, self.b / ny
        xs = self.u0 + hx * np.arange(nx + 1)
        ys = self.v0 + hy * np.arange(ny + 1)
        ed = d.get("edges", {})
        bc = [ed.get("u0", "ss"), ed.get("u1", "ss"), ed.get("v0", "ss"), ed.get("v1", "ss")]
        # unknowns: interior nodes 1..nx-1 x 1..ny-1
        ni, nj = nx - 1, ny - 1
        N = ni * nj

        def col(i, j):
            """-> list of (unknown index, weight) for w at node (i, j), ghost nodes via the edges."""
            s = 1.0
            if i < 0:
                i, s = -i, s * (1.0 if bc[0] == "clamped" else -1.0)
            if i > nx:
                i, s = 2 * nx - i, s * (1.0 if bc[1] == "clamped" else -1.0)
            if j < 0:
                j, s = -j, s * (1.0 if bc[2] == "clamped" else -1.0)
            if j > ny:
                j, s = 2 * ny - j, s * (1.0 if bc[3] == "clamped" else -1.0)
            if i in (0, nx) or j in (0, ny):
                return []
            return [((i - 1) * nj + (j - 1), s)]

        from scipy import sparse
        rows, cols_, vals = {k: [] for k in "xyz"}, {k: [] for k in "xyz"}, {k: [] for k in "xyz"}
        wnode = np.zeros((nx + 1, ny + 1))
        for i in range(nx + 1):
            for j in range(ny + 1):
                wnode[i, j] = hx * hy * (0.5 if i in (0, nx) else 1.0) * (0.5 if j in (0, ny) else 1.0)
        r = 0
        idx = np.arange((nx + 1) * (ny + 1)).reshape(nx + 1, ny + 1)
        for i in range(nx + 1):
            for j in range(ny + 1):
                r = idx[i, j]
                for (di, dj, c, key) in ((1, 0, 1 / hx ** 2, "x"), (0, 0, -2 / hx ** 2, "x"), (-1, 0, 1 / hx ** 2, "x"),
                                          (0, 1, 1 / hy ** 2, "y"), (0, 0, -2 / hy ** 2, "y"), (0, -1, 1 / hy ** 2, "y"),
                                          (1, 1, 0.25 / (hx * hy), "z"), (1, -1, -0.25 / (hx * hy), "z"),
                                          (-1, 1, -0.25 / (hx * hy), "z"), (-1, -1, 0.25 / (hx * hy), "z")):
                    for q, s in col(i + di, j + dj):
                        rows[key].append(r); cols_[key].append(q); vals[key].append(c * s)
        nn = (nx + 1) * (ny + 1)
        Bx = sparse.csr_matrix((vals["x"], (rows["x"], cols_["x"])), shape=(nn, N))
        By = sparse.csr_matrix((vals["y"], (rows["y"], cols_["y"])), shape=(nn, N))
        Bz = sparse.csr_matrix((vals["z"], (rows["z"], cols_["z"])), shape=(nn, N))
        Dp = plate_D(self.h)
        Wd = sparse.diags(wnode.ravel() * Dp)
        K = Bx.T @ Wd @ Bx + By.T @ Wd @ By + nu * (Bx.T @ Wd @ By + By.T @ Wd @ Bx) + 2 * (1 - nu) * (Bz.T @ Wd @ Bz)
        m_node = wnode.ravel() * rho * self.h
        # struts: EI and mass on their lines (nearest grid line)
        self.struts = []
        st = d.get("stiffeners", {})
        for kind, lines, along in (("cross", st.get("cross", {}), "y"), ("long", st.get("long", {}), "x")):
            if not lines:
                continue
            for pos in lines.get("at", []):
                hs, ts = float(lines["h"]), float(lines["t"])
                if along == "y":                      # a line x = pos, bending along y
                    i = int(round((pos - self.u0) / hx))
                    if not 0 < i < nx:
                        continue
                    nodes = [(i, j) for j in range(ny + 1)]
                    B, w_len = By, hy
                    coord = ys
                else:
                    j = int(round((pos - self.v0) / hy))
                    if not 0 < j < ny:
                        continue
                    nodes = [(i, j) for i in range(nx + 1)]
                    B, w_len = Bx, hx
                    coord = xs
                ei, ms = np.zeros(nn), np.zeros(nn)
                for k, (i_, j_) in enumerate(nodes):
                    hh = hs
                    nt = lines.get("notch")
                    if nt and abs(coord[k]) < float(nt["half_width"]) and abs(pos - float(nt.get("at", pos))) < 1e-6:
                        hh = hs - float(nt["depth"])
                    e_ = self.h / 2 + hh / 2          # strut centroid above the plate's mid-plane
                    As, Ap = ts * hh, float(lines["flange"]) * self.h
                    # extra I of plate + strut about their common neutral axis (the plate's own
                    # b t^3 / 12 is in D): I_s + A_s e^2 A_p / (A_p + A_s)
                    I = ts * hh ** 3 / 12 + As * e_ ** 2 * Ap / (Ap + As)
                    ln = w_len * (0.5 if k in (0, len(nodes) - 1) else 1.0)
                    ei[idx[i_, j_]] = E * I * ln
                    ms[idx[i_, j_]] = rho * ts * hh * ln
                K = K + B.T @ sparse.diags(ei) @ B
                m_node = m_node + ms
                self.struts.append((kind, pos, hs, ts))
        # interior unknowns' mass
        inner = np.array([idx[i, j] for i in range(1, nx) for j in range(1, ny)])
        Mv = m_node[inner]
        from scipy.linalg import eigh
        Ks = K.toarray()
        Ms = 1.0 / np.sqrt(Mv)
        A = Ks * Ms[:, None] * Ms[None, :]
        fmax = P("modes", "f_max_panel")
        wmax = 2 * np.pi * fmax
        lam, vec = eigh(A, subset_by_value=(0.0, wmax ** 2))
        lam = np.maximum(lam, 0.0)
        phi = vec * Ms[:, None]                         # mass normalised: phi^T M phi = 1
        full = np.zeros(((nx + 1) * (ny + 1), len(lam)))
        full[inner] = phi
        self.f = np.sqrt(lam) / (2 * np.pi)
        self.shapes = full.reshape(nx + 1, ny + 1, -1)     # (nx+1, ny+1, nm)
        self.gx, self.gy = xs, ys
        self.mn = np.zeros((len(self.f), 2), int)
        self.M = 1.0
        self.mass = float(m_node.sum())

    def psi(self, pts):
        p = np.asarray(pts, float)
        u = np.clip((p[..., self.u_ax] - self.u0) / (self.gx[1] - self.gx[0]), 0, len(self.gx) - 1 - 1e-9)
        v = np.clip((p[..., self.v_ax] - self.v0) / (self.gy[1] - self.gy[0]), 0, len(self.gy) - 1 - 1e-9)
        i0, j0 = np.floor(u).astype(int), np.floor(v).astype(int)
        fu, fv = u - i0, v - j0
        S = self.shapes
        out = (S[i0, j0] * ((1 - fu) * (1 - fv))[..., None] + S[i0 + 1, j0] * (fu * (1 - fv))[..., None]
               + S[i0, j0 + 1] * ((1 - fu) * fv)[..., None] + S[i0 + 1, j0 + 1] * (fu * fv)[..., None])
        return np.moveaxis(out, -1, 0)                  # (nm, npts)


def panel_eta(pn, f):
    """Loss factor of a panel at f (Hz): params modes.panel_eta, plus for a panel with
    eta_coupling_100hz the energy that leaves it into the plates it joins (2026-12-23):
    eta_c = c_g L tau / (pi omega A) ~ f^-1/2 (Cremer / Heckl / Petersson, SEA coupling loss
    factor of a plate edge), given at 100 Hz."""
    e = P("modes", "panel_eta")
    c = getattr(pn, "eta_c100", 0.0)
    if c:
        e = e + c * np.sqrt(100.0 / np.maximum(np.asarray(f, float), 1.0))
    return e


def _panels(md):
    g = md["grid"]
    cells, fpos, nrm = GE.boundary_faces(g)
    flat = md["idx"][tuple(cells.T)]
    out = {}
    fmax = P("modes", "f_max_panel")
    for name, d in P("panels").items():
        if "plane" not in d:
            continue
        ax = AX[d["plane"][0]]
        sign = 1.0 if d["normal"][0] == "+" else -1.0
        cls = GridPanel if d.get("model") == "grid" else Panel
        pn = cls(name, ax, float(d["plane"][1]), AX[d["u"][0]], d["u"][1], d["u"][2],
                 AX[d["v"][0]], d["v"][1], d["v"][2], float(d["h"]), sign)
        pn.eta_c100 = float(d.get("eta_coupling_100hz", 0.0))
        tol = float(d.get("tol", 0.6 * g.h + 0.03))
        sel = (nrm[:, ax] == sign) & (np.abs(fpos[:, ax] - pn.plane) < tol)
        for a_, lo, hi in ((pn.u_ax, pn.u0, pn.u1), (pn.v_ax, pn.v0, pn.v1)):
            sel &= (fpos[:, a_] > lo - 1e-6) & (fpos[:, a_] < hi + 1e-6)
        pn.faces, pn.fpos = flat[sel], fpos[sel]
        if isinstance(pn, GridPanel):
            pn.build(d)
            out[name] = pn
            continue
        c = math.sqrt(plate_D(pn.h) / pn.m2)
        mm = []
        for m in range(1, 80):
            for n in range(1, 80):
                fmn = np.pi / 2 * c * ((m / pn.a) ** 2 + (n / pn.b) ** 2)
                if fmn <= fmax or m == n == 1:       # small thick plates: at least the fundamental
                    mm.append((m, n, fmn))
        mm = np.array(mm)
        pn.mn = mm[:, :2].astype(int)
        pn.f = mm[:, 2]
        pn.M = pn.m2 * pn.a * pn.b / 4
        out[name] = pn
    return out


# ------------------------------------------------------------------ model
class Interior:
    """One compartment state (hatch openings). Build once per hatch state."""

    def __init__(self, hatches: dict | None = None, verbose=False, leak=None):
        """leak: closed-hatch leaks (params closed_leak_radius); None = on unless
        ISOUND_HATCH_LEAK=0 (2026-12-18, for the old/new comparison)."""
        if leak is None:
            leak = os.environ.get("ISOUND_HATCH_LEAK", "1") != "0"
        self.leak = bool(leak)
        self.md = md = CV.modes(verbose=verbose)
        self.g = g = md["grid"]
        self.V = g.volume
        cells, _, _ = GE.boundary_faces(g)
        self.S = len(cells) * g.h ** 2
        self.hatches = dict(hatches or {})
        # openings (area actually open)
        self.open = {}
        for name, d in P("openings").items():
            frac = float(d.get("always", self.hatches.get(name, 0.0)))
            if frac <= 0:
                # 2026-12-18 本拠 review v3 answer 2: a closed hatch leaks through its edge gap
                # for every source (weapons used it alone before, via H_aperture radius)
                rl = (P("closed_leak_radius") or {}).get(name) if leak else None
                if rl:
                    S = math.pi * float(rl) ** 2
                    self.open[name + "_leak"] = dict(S=S, l=d["thick"] + 1.7 * float(rl), pos=np.array(d["pos"], float),
                                                     baffle=d.get("baffle", 2.0), tau=1.0, normal=d["normal"])
                continue
            S = d["area"] * frac
            a = math.sqrt(S / math.pi)
            l_eff = d["thick"] + 1.7 * a
            self.open[name] = dict(S=S, l=l_eff, pos=np.array(d["pos"], float), baffle=d.get("baffle", 2.0),
                                   tau=d.get("tau", 1.0), normal=d["normal"])
        A_open = sum(o["S"] for o in self.open.values())
        al = alpha_f()
        a_mean = (self.S * al + A_open) / (self.S + A_open)
        self.A = -(self.S + A_open) * np.log(1 - a_mean)                   # Eyring
        self.R = (self.S + A_open) * a_mean / (1 - a_mean)                 # room constant
        self.T60 = 0.161 * self.V / self.A
        # modal damping
        f = md["f"].astype(float)
        wn = 2 * np.pi * f
        T60n = np.interp(f, F, self.T60)
        zeta = np.maximum(6.91 / (np.maximum(wn, 1) * T60n), P("modal_zeta_min"))
        # 0th mode: Helmholtz breathing
        sl = sum(o["S"] / o["l"] for o in self.open.values())
        wn[0] = C_AIR * math.sqrt(sl / self.V)
        any_hatch = any(k.endswith("hatch") for k in self.open)
        zeta[0] = P("modes", "helmholtz_zeta_open" if any_hatch else "helmholtz_zeta_closed")
        self.f_helm = wn[0] / 2 / np.pi
        self.zeta = zeta
        f2 = P("modes", "crossover")[1]
        self.kl = np.nonzero(F <= f2 * 1.02)[0]
        w = W[self.kl]
        self.Dinv = 1.0 / (wn[:, None] ** 2 - w[None] ** 2 + 2j * zeta[:, None] * wn[:, None] * w[None])
        self.wL, self.wH = crossover_weights()
        self.panels = _panels(md)
        self._tails = {}

    # --- mode shapes at points
    def phi_at(self, pos):
        """Trilinear interpolation over air cells; solid neighbours dropped."""
        g = self.g
        x = (np.asarray(pos, float) - g.origin) / g.h
        i0 = np.floor(x).astype(int)
        fr = x - i0
        acc = 0.0
        wsum = 0.0
        for d in np.ndindex(2, 2, 2):
            ijk = i0 + np.array(d)
            if np.any(ijk < 0) or np.any(ijk >= g.mask.shape) or not g.mask[tuple(ijk)]:
                continue
            w = np.prod(np.where(np.array(d) == 1, fr, 1 - fr))
            acc = acc + w * CV.value_at(self.md, ijk)
            wsum += w
        if wsum < 1e-6:
            return CV.value_at(self.md, g.nearest_air(pos))
        return acc / wsum

    def src_pos(self, pos):
        """Source position moved into the air (sources inside solids sit on their surface)."""
        ijk = self.g.nearest_air(pos)
        return self.g.centres(np.array(ijk))

    # --- reverberant tail per ear (shared by all sources at that ear)
    def tail(self, key):
        if key in self._tails:
            return self._tails[key]
        rng = np.random.default_rng(abs(hash(key)) % (2 ** 31))
        n = NFFT
        t = np.arange(n) / FS
        noise = np.fft.rfft(rng.standard_normal(n))
        out = np.zeros(len(F), complex)
        edges = [0, 350, 700, 1400, 2800, 5600, 11200, FS / 2 + 1]
        for lo, hi in zip(edges[:-1], edges[1:]):
            m = ((F >= lo) & (F < hi)).astype(float)
            fc = math.sqrt(max(lo, 175) * min(hi, 20000))
            T = float(np.interp(fc, F, self.T60))
            x = np.fft.irfft(noise * m, n) * np.exp(-6.91 * t / T)
            ramp = np.minimum(t / 0.004, 1)                  # 4 ms onset after the direct sound
            out += np.fft.rfft(x * ramp)
        # normalise: E|T(f)|^2 = 1 (smoothed over 1/6 octave)
        pw = np.abs(out) ** 2
        sm = np.empty_like(pw)
        cs = np.r_[0, np.cumsum(pw)]
        for k in range(len(F)):
            lo = int(k / 2 ** (1 / 12))
            hi = max(int(k * 2 ** (1 / 12)) + 1, lo + 1)
            hi = min(hi, len(F))
            sm[k] = (cs[hi] - cs[lo]) / (hi - lo)
        out /= np.sqrt(sm + 1e-30)
        self._tails[key] = out
        return out

    # --- low band pieces
    def _low_monopole(self, ps, pe):
        """4 pi c^2 sum phi_s phi_e / D_n  (pressure per Pa*m)."""
        a = self.phi_at(ps) * self.phi_at(pe)
        H = np.zeros(len(F), complex)
        H[self.kl] = 4 * np.pi * C_AIR ** 2 * (a @ self.Dinv)
        return H

    def _low_volume(self, qn, pe):
        """qn: (n_modes, n_low) modal volume velocity per unit input -> pressure."""
        H = np.zeros(len(F), complex)
        w = W[self.kl]
        H[self.kl] = RHO * C_AIR ** 2 * 1j * w * np.einsum("n,nk,nk->k", self.phi_at(pe), qn, self.Dinv)
        return H

    def _panel_qn(self, pn: Panel, pos):
        """Modal volume velocity per newton at pos on panel pn (low band)."""
        key = ("qn", pn.name)
        if key not in self._tails:
            phi_f = self.md["phi"][:, pn.faces].astype(float)            # (nm, nf)
            C = phi_f @ pn.psi(pn.fpos).T * self.g.h ** 2                # (nm, npm)
            self._tails[key] = C
        C = self._tails[key]
        w = W[self.kl]
        wm = 2 * np.pi * pn.f
        eta = np.broadcast_to(panel_eta(pn, pn.f), pn.f.shape)[:, None]        # per mode (2026-12-23)
        psiF = pn.psi(np.asarray(pos, float)[None])[:, 0]
        Ym = 1j * w[None] * psiF[:, None] / (pn.M * (wm[:, None] ** 2 * (1 + 1j * eta) - w[None] ** 2))
        return C @ Ym

    # --- transfer functions
    def phi_surface(self, solid):
        """Modal excitation by a solid box's whole surface (an extended radiator: a case radiates
        into the modes averaged over its surface, not into the value at one corner)."""
        key = ("surf", solid)
        if key not in self._tails:
            b = np.array(P("geometry", "solids")[solid], float)      # [[x0,x1],[y0,y1],[z0,z1]]
            g = self.g
            air = np.argwhere(g.mask)
            c = g.centres(air)
            m = 1.5 * g.h
            near = np.all((c >= b[:, 0] - m) & (c <= b[:, 1] + m), axis=1)
            idx = self.md["idx"][tuple(air[near].T)]
            ph = self.md["phi"][:, idx].astype(float)
            # each mode gets the rms of its shape over the surface (the case surface vibrates in
            # many patches with unrelated phase, "rain on the roof"), with the sign of the mean
            sg = np.sign(ph.mean(axis=1))
            sg[sg == 0] = 1.0
            self._tails[key] = sg * np.sqrt((ph ** 2).mean(axis=1))
        return self._tails[key]

    def H_int(self, ps, pe, solid=None):
        if solid:
            b = np.array(P("geometry", "solids")[solid], float)
            near = np.clip(np.asarray(pe, float), b[:, 0], b[:, 1])     # nearest point of the case
            r = max(float(np.linalg.norm(np.asarray(pe) - near)), 0.3)
            H = np.zeros(len(F), complex)
            H[self.kl] = 4 * np.pi * C_AIR ** 2 * ((self.phi_surface(solid) * self.phi_at(pe)) @ self.Dinv)
            H *= self.wL
        else:
            ps = self.src_pos(ps)
            r = max(float(np.linalg.norm(np.asarray(pe) - ps)), 0.3)
            H = self.wL * self._low_monopole(ps, pe)
        direct = np.exp(-1j * K * r) / r
        rev = np.sqrt(16 * np.pi / self.R)
        H += self.wH * (direct + rev * self.tail(tuple(np.round(pe, 3))))
        return H

    def H_force(self, panel, pos, pe):
        pn = self.panels[panel]
        H = self.wL * self._low_volume(self._panel_qn(pn, pos), pe)
        h = pn.h
        D = plate_D(h)
        Y = 1 / (8 * math.sqrt(D * pn.m2))
        fc = f_coinc(h)
        eta = panel_eta(pn, F)
        sig = _sigma(pn, fc)
        p2 = 4 * RHOC ** 2 * sig * Y / (np.maximum(W, 1) * eta * pn.m2 * self.R)
        # the shortest path from the force point to the ear (no direct sound: the
        # reverberant tail starts after the structural + air delay)
        r = float(np.linalg.norm(np.asarray(pe) - np.asarray(pos)))
        H += self.wH * np.sqrt(p2) * self.tail(tuple(np.round(pe, 3))) * np.exp(-1j * K * r)
        return H

    def H_bay(self, ps, pe):
        """Engine-bay source -> firewall (mass law) -> compartment."""
        pn = self.panels["firewall"]
        Vb, Sb, ab = P("engine_bay", "volume"), P("engine_bay", "surface"), P("engine_bay", "alpha")
        Rb = Sb * ab / (1 - ab)
        fc_ = _frame().value("interior", "firewall_center")       # 2026-12-18 v4: z 1.1 -> 1.125
        c_fw = np.array([pn.plane, YC + float(fc_[1]), float(fc_[2])])
        r = max(float(np.linalg.norm(c_fw - np.asarray(ps))), 0.3)
        g_bay = math.sqrt(1 / r ** 2 + 16 * np.pi / Rb)                  # p at the firewall per Pa*m
        delay = np.exp(-1j * K * r)
        # low band: firewall moves as a limp mass under 2x the bay pressure
        key = ("fwq",)
        if key not in self._tails:
            self._tails[key] = self.md["phi"][:, pn.faces].astype(float).sum(1) * self.g.h ** 2
        s_n = self._tails[key]
        w = W[self.kl]
        qn = (2 * g_bay / (1j * np.maximum(w, 1)[None] * pn.m2)) * s_n[:, None] * np.ones((1, len(w)))
        H = self.wL * self._low_volume(qn, pe) * delay
        # high band: field-incidence transmission loss with the coincidence dip
        tau = _tau_wall(pn.h, P("engine_bay", "firewall_eta"))
        S_fw = len(pn.faces) * self.g.h ** 2
        p2 = g_bay ** 2 * S_fw * tau / self.R
        H += self.wH * np.sqrt(p2) * self.tail(tuple(np.round(pe, 3))) * delay
        return H

    def H_ext(self, ps, pe):
        """Exterior source -> each open opening -> compartment."""
        H = np.zeros(len(F), complex)
        w = np.maximum(W[self.kl], 1)
        for name, o in self.open.items():
            r = max(float(np.linalg.norm(o["pos"] - np.asarray(ps))), 0.3)
            bar = barrier(ps, o["pos"]) * _facing(ps, o)
            pb = o["baffle"] * bar * np.exp(-1j * K * r) / r                    # blocked pressure per Pa*m
            # low band: volume velocity through the neck (mass + radiation resistance)
            Z = 1j * w * RHO * o["l"] / o["S"] + RHOC * (w / C_AIR) ** 2 / np.pi
            inner = o["pos"] + _inward(o["normal"]) * 0.10
            qn = self.phi_at(inner)[:, None] * (pb[self.kl] / Z)[None]
            H += self.wL * self._low_volume(qn, pe)
            # high band: transmitted power -> reverberant + direct from the opening
            pf = np.abs(pb) / o["baffle"]
            Wt = pf ** 2 * o["S"] * o["tau"] / (2 * RHOC)
            r_oe = float(np.linalg.norm(np.asarray(pe) - o["pos"]))
            dirm = aperture_direct(o, pe, pf, Wt)               # finite aperture (2026-12-17 v2 T2)
            revm = np.sqrt(Wt * 4 * RHOC / self.R)
            ph = np.exp(-1j * K * (r + r_oe))
            H += self.wH * (dirm * ph + revm * self.tail(tuple(np.round(pe, 3))) * np.exp(-1j * K * r))
        return H

    def H_aperture(self, opening, pe, toward=None, radius=None):
        """Source signal = free-field pressure outside an opening (Pa, at its centre, as in
        tank_weapon_sound interior_sources.json loader_hatch_aperture) -> pressure at the ear.
        The opening need not be open in this Interior: radius (m) gives the open area
        (pi r^2, e.g. the closed hatch's leak). toward: where the sound comes from (for the
        incidence factor of the plate around the opening)."""
        d = P("openings")[opening]
        S = math.pi * radius ** 2 if radius else float(d["area"])
        a = math.sqrt(S / math.pi)
        o = dict(S=S, l=d["thick"] + 1.7 * a, pos=np.array(d["pos"], float), baffle=d.get("baffle", 2.0),
                 tau=d.get("tau", 1.0), normal=d["normal"])
        bar = _facing(toward, o) if toward is not None else np.full(len(F), 0.5)
        pb = o["baffle"] * bar * np.ones(len(F))          # blocked pressure per Pa free field
        H = np.zeros(len(F), complex)
        w = np.maximum(W[self.kl], 1)
        Z = 1j * w * RHO * o["l"] / o["S"] + RHOC * (w / C_AIR) ** 2 / np.pi
        inner = o["pos"] + _inward(o["normal"]) * 0.10
        qn = self.phi_at(inner)[:, None] * (pb[self.kl] / Z)[None]
        H += self.wL * self._low_volume(qn, pe)
        pf = np.abs(pb) / o["baffle"]
        Wt = pf ** 2 * o["S"] * o["tau"] / (2 * RHOC)
        r_oe = float(np.linalg.norm(np.asarray(pe) - o["pos"]))
        dirm = aperture_direct(o, pe, pf, Wt)
        revm = np.sqrt(Wt * 4 * RHOC / self.R)
        H += self.wH * (dirm * np.exp(-1j * K * r_oe) + revm * self.tail(tuple(np.round(pe, 3))))
        return H


def aperture_direct(o, pe, pf, Wt, n_ring=10):
    """Direct sound from an opening of finite size into the compartment (2026-12-17, 本拠
    review v2 T2; replaces the point source sqrt(W rho c / 2 pi r^2)).

    The opening is a disk of the same area, split into n_ring x (6 i) equal-area patches.
    Each patch radiates its share of the transmitted power W into the inner half space with
    the Fresnel-Kirchhoff obliquity of edge diffraction, intensity ((1 + cos t) / 2)^2
    normalised over the half space (6 / 7 pi), for ka >> 1, and evenly (1 / 2 pi) for
    ka << 1 (a small hole radiates like a point); blend w = (ka)^2 / (1 + (ka)^2).
    Patches add in power (the sound arrives from many directions through a large hatch).
    Each patch is a small disk, so R^2 -> R^2 + dS / 2 pi (no divergence on the patch),
    and the result is capped at the pressure in the opening itself, pf sqrt(tau)
    (the field just inside cannot exceed what passes through). Far from the opening it
    tends to the old point source times the obliquity (+2.3 dB on the axis at high f,
    less off axis)."""
    S = o["S"]
    a = math.sqrt(S / math.pi)
    nv = _inward(o["normal"])
    # two axes in the plane of the opening
    t1 = np.cross(nv, [1.0, 0, 0] if abs(nv[0]) < 0.9 else [0, 1.0, 0])
    t1 /= np.linalg.norm(t1)
    t2 = np.cross(nv, t1)
    pts, dS = [], []
    for i in range(n_ring):
        r0, r1 = a * math.sqrt(i / n_ring), a * math.sqrt((i + 1) / n_ring)
        rm = 0.5 * (r0 + r1)
        m = max(1, 6 * i)
        for j in range(m):
            th = 2 * math.pi * (j + 0.5 * (i % 2)) / m
            pts.append(o["pos"] + rm * (math.cos(th) * t1 + math.sin(th) * t2))
            dS.append(S / n_ring / m)
    pts, dS = np.array(pts), np.array(dS)
    d = np.asarray(pe, float)[None] - pts
    R2 = (d ** 2).sum(1)
    R = np.sqrt(R2)
    c = np.clip(d @ nv / np.maximum(R, 1e-9), 0, 1)
    vis = (d @ nv) > 0
    gK = (((1 + c) / 2) ** 2 * 6 / (7 * math.pi) * dS * vis / (R2 + dS / (2 * math.pi))).sum()
    gU = ((1 / (2 * math.pi)) * dS * vis / (R2 + dS / (2 * math.pi))).sum()
    ka2 = (K * a) ** 2
    wk = ka2 / (1 + ka2)
    p2 = Wt * RHOC / S * (wk * gK + (1 - wk) * gU)
    return np.minimum(np.sqrt(p2), pf * math.sqrt(o["tau"]))


def _facing(ps, o):
    """Angle factor of an opening in a large plate: 1 for a source in front along the
    normal (full pressure doubling), 1/2 at grazing incidence, and for a source behind
    the plate a diffraction loss (Maekawa) with the path difference ~ |cos| * min(r, 1 m)."""
    n_out = -_inward(o["normal"])
    d = np.asarray(ps, float) - o["pos"]
    r = float(np.linalg.norm(d)) + 1e-9
    c = float(d @ n_out) / r
    if c >= 0:
        return np.full(len(F), 0.5 * (1 + c))
    delta = -c * min(r, 1.0)
    N = 2 * delta * np.maximum(F, 1) / C_AIR
    att = np.minimum(10 * np.log10(3 + 20 * N), 25.0)
    return 0.5 * 10 ** (-att / 20)


def _inward(n):
    v = np.zeros(3)
    v[AX[n[1]]] = -1.0 if n[0] == "+" else 1.0
    return v


def _sigma(pn: Panel, fc):
    """Radiation efficiency of a baffled plate (Maidanik / Leppington, simplified)."""
    f = np.maximum(F, 1)
    U = 2 * (pn.a + pn.b)
    S = pn.a * pn.b
    s_above = 1 / np.sqrt(np.maximum(1 - fc / f, 1e-3))
    s_below = U * C_AIR / (np.pi ** 2 * S * fc) * np.sqrt(f / fc)
    s = np.where(f > fc * 1.05, np.minimum(s_above, 3.0), np.minimum(s_below, 1.0))
    return s


def _tau_wall(h, eta):
    """Field-incidence transmission coefficient of a steel wall (mass law + Sharp)."""
    m2 = steel()[1] * h
    f = np.maximum(F, 1)
    fc = f_coinc(h)
    TL_field = 20 * np.log10(m2 * f) - 47.5
    TL_sharp = 20 * np.log10(m2 * f) + 10 * np.log10(2 * eta * f / (np.pi * fc)) - 47.0
    x = np.clip((np.log(f) - np.log(fc / 2)) / np.log(2), 0, 1)
    TL = np.where(f < fc / 2, TL_field, np.where(f > fc, TL_sharp, (1 - x) * TL_field + x * np.minimum(TL_sharp, TL_field)))
    return 10 ** (-np.maximum(TL, 0) / 10)


def barrier(ps, po):
    """Maekawa loss over the hull edge for a source below the edge and a receiver above it.
    Returns the amplitude factor on the frequency grid.

    2026-12-18 本拠レビュー v4: the edges from the common frame. Old code took y +-1.49 (the
    sponson's inner face) as the outer edge and as the test for "under the hull", so every
    track source (|y| 1.411) went round the bow at (1.05, z 0.90). Now: a source inside the
    lower hull's outer width (hull.lower_half_width 0.96, between the tracks) and behind the bow
    goes round the bow edge (interior.bow_edge: nose plate's lower corner, x 1.0402, z 0.78);
    any other source goes over the sponson's outer top edge
    (hull_inner.sponson_outer_top_edge: y +-1.57, z 1.78 = head_out.hull_edge_z)."""
    ze = P("head_out", "hull_edge_z")
    ps, po = np.asarray(ps, float), np.asarray(po, float)
    if ps[2] >= ze or po[2] <= ze:
        return np.ones(len(F))
    Fr = _frame()
    side = 1.0 if ps[1] > YC else -1.0
    y_edge = YC + side * float(Fr.value("hull_inner", "sponson_outer_top_edge")[0])
    bx, bz = (float(v) for v in Fr.value("interior", "bow_edge"))
    if abs(ps[1] - YC) < float(Fr.value("hull", "lower_half_width")) and ps[0] < bx:
        # under the hull (between the tracks): round the bow
        e = np.array([bx, ps[1], bz])
    else:
        e = np.array([0.5 * (ps[0] + po[0]), y_edge, ze])
    d = np.linalg.norm(ps - e) + np.linalg.norm(e - po) - np.linalg.norm(ps - po)
    N = 2 * d * np.maximum(F, 1) / C_AIR
    att = np.minimum(10 * np.log10(3 + 20 * N), 25.0)
    return 10 ** (-att / 20)


def H_head_out(ps, pe):
    """Free-field exterior source to the commander's head above the cupola."""
    r = max(float(np.linalg.norm(np.asarray(pe) - np.asarray(ps))), 0.3)
    return barrier(ps, pe) * np.exp(-1j * K * r) / r


@lru_cache(None)
def headset_filter():
    b = np.array(P("headset", "bands_hz"), float)
    a = np.array(P("headset", "attenuation_db"), float)
    att = np.interp(np.log(np.maximum(F, 1)), np.log(b), a)
    return 10 ** (-att / 20)
