"""Gear noise from the transmission error (TE), design doc 5.4.

Loaded mesh (dogged gear pair, steering bevel, steering planetary, final
drive spur and planetary):
    TE(u) = profile harmonics (fixed per mesh)
          + per-tooth pitch errors of BOTH gears (-> sidebands at the shaft
            rates, the hunting-tooth pattern repeats after z1*z2 meshes)
          + eccentricity of both gears (1x per revolution)
          + load part: F_t / k * stiffness variation * contact shape
    mesh force   F = k * TE through the pair's torsional mode
                 H(s) = s^2 / (s^2 + 2 zeta wn s + wn^2)
                 (below the mode the gears' inertia limits the force)
    bearing force into the housing = bearing_transfer * F
    u = mesh position in teeth = z_ref * theta_ref / 2pi

Loose gear (constant-mesh gear not dogged, e.g. the 3 idle main gears in
3rd gear): one DOF with backlash, driven by the layshaft motion (engine
firing pulses) and held against the flank only by its bearing drag
-> it leaves the flank and strikes back = gear rattle; with steady speed
it stays on the flank and only whines lightly.

Planetary: 4 (final drive) / 3 (steering) planets; each planet's mesh
(own mesh phase, own load share) is heard through the ring with a window
that moves with the carrier, which gives the planet-pass modulation
(N_planet x carrier rate and its sidebands). 2026-12-17: the old
planet_pass() gain was flat for N >= 3 and had no effect.

Oil churning: band noise, level ~ (shaft speed)^1.5.

C++: one FMesh per mesh (TE tables + 2-pole filter state); FLooseGear =
the 4-variable state of rattle_dof."""
from __future__ import annotations

import math

import numpy as np
from numba import njit
from scipy.signal import bilinear, lfilter

from .params import FS, P

TE_PROF = np.array(P("gear_noise", "te_profile_um")) * 1e-6
TE_PITCH = P("gear_noise", "te_pitch_um") * 1e-6
ECC = P("gear_noise", "eccentricity_um") * 1e-6
VAR = P("gear_noise", "spur_stiffness_var")
# 2026-12-17 本拠の回答(その2 の 1、案 a): scale of the stiffness-variation force
STIFF_SCALE = P("gear_noise", "stiffness_force_scale")
ZETA = P("gear_noise", "pair_mode_zeta")
BT = P("gear_noise", "bearing_transfer")
K_RATTLE = P("gear_noise", "rattle_stiffness")
BL = P("gear_noise", "rattle_backlash")


def contact_shape(u, contact_ratio=1.5):
    """Zero-mean mesh stiffness pattern: double contact for (eps-1) of each
    mesh cycle, single contact the rest (smoothed: 6 harmonics)."""
    d = contact_ratio - 1.0
    s = np.zeros_like(u)
    for h in range(1, 7):
        s += (2 / (h * np.pi)) * np.sin(h * np.pi * d) * np.cos(2 * np.pi * h * u) * np.exp(-0.15 * h * h)
    return -s          # stiffness high in double contact -> TE low


def _smooth_table(u, table):
    z = len(table)
    i = np.floor(u).astype(np.int64)
    f = u - i
    s = f * f * (3 - 2 * f)
    return table[i % z] * (1 - s) + table[(i + 1) % z] * s


class MeshTE:
    """Fixed random manufacturing errors of one gear pair."""

    def __init__(self, z1, z2, seed, prof_scale=1.0, var=VAR):
        r = np.random.default_rng(seed)
        self.z1, self.z2 = z1, z2
        self.prof = TE_PROF * prof_scale * r.uniform(0.7, 1.3, len(TE_PROF))
        self.ph = r.uniform(0, 2 * np.pi, len(TE_PROF))
        self.p1 = r.normal(0, TE_PITCH, z1)
        self.p2 = r.normal(0, TE_PITCH, z2)
        self.p1 -= self.p1.mean()
        self.p2 -= self.p2.mean()
        self.e = ECC * r.uniform(0.5, 1.0, 2)
        self.eph = r.uniform(0, 2 * np.pi, 2)
        self.var = var

    def te(self, u, F_t=None, k=1.0):
        x = np.zeros_like(u)
        for h, (a, ph) in enumerate(zip(self.prof, self.ph), start=1):
            x += a * np.cos(2 * np.pi * h * u + ph)
        x += _smooth_table(u, self.p1) + _smooth_table(u, self.p2)
        x += self.e[0] * np.sin(2 * np.pi * u / self.z1 + self.eph[0])
        x += self.e[1] * np.sin(2 * np.pi * u / self.z2 + self.eph[1])
        if F_t is not None:
            x += np.abs(F_t) / k * self.var * STIFF_SCALE * contact_shape(u)
        return x


def pair_filter(x, fn, zeta=ZETA):
    wn = 2 * np.pi * fn
    b, a = bilinear([1.0, 0.0, 0.0], [1.0, 2 * zeta * wn, wn * wn], FS)
    return lfilter(b, a, x)


def smooth(x, fc=40.0):
    a = math.exp(-2 * math.pi * fc / FS)
    return lfilter([1 - a], [1, -a], x)


def other_teeth(mesh):
    r_o = mesh.r1 if abs(mesh.r1 - mesh.r_ref) > 1e-9 else mesh.r2
    return int(round(mesh.z * r_o / mesh.r_ref))


F_FLOOR = P("gear_noise", "light_load_floor")
KV_MAX = P("gear_noise", "kv_max")
KV_STATS = None                 # set to {} to collect (fraction of time limited, min gain) per mesh


def kv_limit(F_dyn, F_t):
    """Limit the dynamic mesh force to (KV_MAX - 1) x the static force (+ floor), as
    the ISO 6336 dynamic factor Kv = 1 + F_dyn,max / F_t <= KV_MAX (2026-12-17, 本拠の決定):
    the pair modes come from estimated gear sizes, so a chance coincidence of the
    mesh frequency with a mode must not set the level. The peak envelope
    (10 ms running max, smoothed) sets a slowly varying gain, so the waveform keeps
    its shape (no clipping harmonics)."""
    from scipy.ndimage import maximum_filter1d, minimum_filter1d
    from scipy.signal import filtfilt
    w = int(0.010 * FS)
    env = np.maximum(maximum_filter1d(np.abs(F_dyn), size=w), 1e-9)
    lim = (KV_MAX - 1.0) * F_t + F_FLOOR
    g = minimum_filter1d(np.minimum(1.0, lim / env), size=2 * w)   # widened, so the smoothing
    a = math.exp(-2 * math.pi * 30.0 / FS)                           # below does not let peaks through
    g = np.clip(filtfilt([1 - a], [1, -a], g), 0.0, 1.0)
    return F_dyn * g, g


def loaded_mesh_force(mesh, u, torque_ref, seed, mask=None, prof_scale=1.0, var=None):
    """Bearing force (N) of a loaded mesh. torque_ref is the torque on the
    reference gear (N m)."""
    te = MeshTE(mesh.z, other_teeth(mesh), seed, prof_scale, VAR if var is None else var)
    F_t = np.abs(smooth(torque_ref)) / mesh.r_ref
    x = te.te(u, F_t, mesh.k)
    if mask is not None:
        x = x * mask
        F_t = F_t * mask
    F_dyn = pair_filter(mesh.k * x, mesh.fn)
    F_dyn, g = kv_limit(F_dyn, F_t)
    if KV_STATS is not None:
        ld = F_t > 0.2 * np.max(F_t)
        Ftm = float(np.mean(F_t[ld])) if ld.any() else 0.0
        KV_STATS[mesh.name] = [float(np.mean(g < 0.999)), float(np.min(g)), Ftm,
                               float(np.sqrt(np.mean(F_dyn[ld] ** 2))) / (Ftm + 1e-9) if ld.any() else 0.0,
                               float(np.percentile(np.abs(F_dyn[ld]), 99.9)) / (Ftm + 1e-9) if ld.any() else 0.0]
    # the teeth can only push: when the dynamic force would exceed the
    # static load the flanks separate. Below the static load the flank
    # contact is lost (lower clip 0); above it the gear flies in the
    # backlash and comes back with at most about the same force (upper
    # clip 2 F_t + floor; under load the Kv limit above keeps it inside). So a mesh without load (clutch out during a
    # shift, coasting through zero torque) only whispers instead of giving
    # k * TE (kN) as if it were held. floor = drag of bearings and oil.
    F_tot = np.clip(F_t + F_dyn, 0.0, 2.0 * F_t + F_FLOOR)
    return BT * (F_tot - smooth(F_tot, 30.0))


def planet_window(theta_carrier, n_planets, i, kappa=None):
    """Transfer of planet i's mesh to the housing point, as the planet
    moves with the carrier: von Mises window exp(kappa (cos - 1)),
    normalised so that the N windows sum to 1 on average. kappa ~ 2-4:
    the planet near the point is heard ~10-20 dB above the far ones."""
    kappa = P("gear_noise", "planet_window_kappa") if kappa is None else kappa
    w = np.exp(kappa * (np.cos(theta_carrier - 2 * np.pi * i / n_planets) - 1.0))
    return w / (n_planets * np.exp(-kappa) * np.i0(kappa))


def planet_phases(z_ring, n_planets):
    """Mesh phase of each planet (fraction of a tooth): planet i meets the
    ring at angle 2 pi i / N, i.e. i * z_ring / N teeth further on
    (sequential phasing when z_ring / N is not whole)."""
    return np.array([(i * z_ring / n_planets) % 1.0 for i in range(n_planets)])


def planet_mesh_force(mesh, u, torque_per_planet, theta_carrier, n_planets, z_ring, seed,
                      mask=None, prof_scale=1.0, var=None, rng=None):
    """Sum over the planets of (mesh force of planet i with its own mesh
    phase and load share) x (its moving transfer window). This replaces
    planet_pass(), whose sum of N raised cosines is constant for N >= 3
    (no modulation at all). The modulation now comes from
      - the window shape (harmonics N, 2N .. of the carrier rate),
      - the planets' mesh phases (with sequential phasing the near planet
        and the far ones do not cancel),
      - unequal load sharing (carrier pin position errors, +-5 % est.)."""
    rng = rng or np.random.default_rng(seed)
    share = 1.0 + rng.normal(0.0, P("gear_noise", "planet_load_share_sd"), n_planets)
    share *= n_planets / share.sum()
    ph = planet_phases(z_ring, n_planets)
    out = np.zeros_like(u)
    for i in range(n_planets):
        f = loaded_mesh_force(mesh, u + ph[i], torque_per_planet * share[i], seed + 1000 * i,
                              mask, prof_scale, var)
        out += f * planet_window(theta_carrier, n_planets, i)
    return out


def planet_pass(theta_carrier, n_planets, sharpness=2.0):
    """OLD (kept for comparison only; constant for N >= 3, see
    planet_mesh_force)."""
    g = np.zeros_like(theta_carrier)
    for i in range(n_planets):
        g += (0.5 + 0.5 * np.cos(theta_carrier - 2 * np.pi * i / n_planets)) ** sharpness
    return g / g.mean()


@njit(cache=True)
def rattle_dof(th_drv, r_drv, J_g, r_g, w_shaft, drag, te, loaded, k, bl, sub, c_sq=2.1, drag_visc=0.015):
    """Loose gear. th_drv: angle of the driving (layshaft) gear per sample;
    te: transmission error (m) per sample; loaded: 1 where the gear is
    dogged (then it just follows). Returns the force on the flanks (N).
    Inside the backlash the oil squeezed out of the closing gap damps the
    approach: c = mu_oil * b * L^3 / h^3 (two flat strips, L = contact
    width), here c_sq = mu*b*L^3/(bl/2)^3 at the full gap, h >= 3 um.
    Bearing drag = drag + drag_visc * |relative speed| (N m)."""
    n = len(th_drv)
    out = np.zeros(n)
    dt = 1.0 / FS / sub
    c = 2 * 0.05 * math.sqrt(k * J_g / (r_g * r_g))
    # start on the driven flank, gear speed = layshaft surface speed
    w0 = (th_drv[1] - th_drv[0]) * FS * r_drv / r_g
    th = th_drv[0] * r_drv / r_g - (0.5 * bl + drag / r_g / k) / r_g
    w = w0
    for t in range(1, n):
        if loaded[t] > 0.5:
            th = th_drv[t] * r_drv / r_g - (0.5 * bl) / r_g
            w = (th_drv[t] - th_drv[t - 1]) * FS * r_drv / r_g
            continue
        for s in range(sub):
            f = (s + 1.0) / sub
            sd = (th_drv[t - 1] + f * (th_drv[t] - th_drv[t - 1])) * r_drv
            vd = (th_drv[t] - th_drv[t - 1]) * FS * r_drv
            y = r_g * th - sd - te[t]
            yd = r_g * w - vd
            F = 0.0
            hb = 0.5 * bl
            if -hb <= y <= hb:
                h = hb - y if yd > 0 else hb + y
                if h < 3e-6:
                    h = 3e-6
                F = c_sq * (hb / h) ** 3 * yd
            if y > 0.5 * bl:
                F = k * (y - 0.5 * bl) + c * yd
                if F < 0:
                    F = 0.0
            elif y < -0.5 * bl:
                F = k * (y + 0.5 * bl) + c * yd
                if F > 0:
                    F = 0.0
            wr = w - w_shaft[t]
            Td = (drag + drag_visc * abs(wr)) * math.tanh(wr / 0.5)
            a = (-r_g * F - Td) / J_g
            w += a * dt
            th += w * dt
            out[t] += F / sub
    return out


def churn_force(w, rng, scale, f_lo=150.0, f_hi=5000.0):
    """Oil churning as a random force on the housing, ~ (w / 300 rad/s)^1.5."""
    n = len(w)
    x = rng.standard_normal(n)
    b, a = bilinear([2 * np.pi * f_hi, 0], [1, 2 * np.pi * (f_lo + f_hi), (2 * np.pi) ** 2 * f_lo * f_hi], FS)
    x = lfilter(b, a, x)
    x /= x.std() + 1e-12
    return 25.0 * scale * (np.abs(w) / 300.0) ** 1.5 * x
