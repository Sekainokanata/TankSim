"""Offline propagation renderer (listening prototype of design doc 8.1).

Per source:
  1. emission-time geometry: for each frame time t, solve the retarded time
     tau from  c (t - tau) = |E(t) - S(tau)|  (4 fixed-point steps); the
     per-sample delay t - tau is interpolated linearly between frames and the
     dry signal is read at tau with cubic (Catmull-Rom) interpolation.  This
     gives the Doppler shift and the propagation delay without any extra step.
  2. one time-varying filter per frame (hop 256 = the UE block):
        H = [ A(R1)/R1 D(u1) + Q A(R2)/R2 D(u2) e^{-i w dtau} ] S_body S_wall
     A = ISO 9613-1 air absorption, D = directivity, Q = spherical-wave
     reflection coefficient of the ground (image source), dtau = (R2 - R1)/c,
     S = screening by the hull boxes and terrain walls.
     Filtering is windowed overlap-add: Hann 1024, hop 256, FFT 2048 (zero
     padded), plus a 128-sample linear-phase pre-delay that is removed again,
     so the zero-phase parts of H do not wrap round.
  3. two ears (listening only): per-ear delay from the ear positions and the
     Brown-Duda head shadow.  UE uses Steam Audio's HRTF instead.
Geometry (screening, Q, directivity) is evaluated at the head centre.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from . import atmos, ground, screen, directivity, ear

ROOT = Path(__file__).resolve().parents[1]
from .common import resolve as _resolve_common  # noqa: E402
PAR = _resolve_common(yaml.safe_load((ROOT / "params" / "propagation.yaml").read_text(encoding="utf-8")))   # "@..." = 共通の車両座標
FS = int(PAR["common"]["fs"]["value"])
HOP = int(PAR["common"]["block"]["value"])
NFFT = int(PAR["common"]["fft"]["value"])
NWIN = NFFT // 2
PRE = 128
WIN = np.hanning(NWIN + 1)[:-1]               # periodic Hann: sum over hop N/4 = 2
WSUM = WIN.sum() / HOP
FREQ = np.fft.rfftfreq(NFFT, 1 / FS)
FC = np.geomspace(20, FS / 2, 160)            # coarse grid for the smooth parts


def _boxes():
    hs = PAR["hull_screen"]
    return [(np.array([b["x"][0], b["y"][0], b["z"][0]]), np.array([b["x"][1], b["y"][1], b["z"][1]]))
            for b in (hs["hull_box"], hs["turret_box"])]


BOXES = _boxes()
MAX_DB = float(PAR["hull_screen"]["max_attenuation_db"]["value"])


@dataclass
class Source:
    name: str
    sig: np.ndarray              # Pa*m at 1 m, mono, starts at source time 0
    pos: np.ndarray              # vehicle frame (m)
    kind: str = "omni"           # omni | exhaust | grille


@dataclass
class Trajectory:
    """Vehicle pose as functions of absolute time t (s)."""
    origin: callable             # t (array) -> (n, 2) world XY of the vehicle-frame origin
    yaw: callable                # t (array) -> (n,) rad, vehicle X axis from world X


def straight(x0, y0, speed, yaw=0.0):
    d = np.array([np.cos(yaw), np.sin(yaw)])
    return Trajectory(lambda t: np.array([x0, y0])[None, :] + np.asarray(t, float)[:, None] * speed * d[None, :],
                      lambda t: np.full(np.shape(t), yaw))


def parked(x0, y0, yaw=0.0):
    return straight(x0, y0, 0.0, yaw)


@dataclass
class Listener:
    pos: np.ndarray              # world, head centre
    facing: float                # rad, direction the nose points (world XY)


@dataclass
class Conditions:
    temp_c: float = 15.0
    rh: float = 70.0
    p_kpa: float = 101.325
    ground: str = "grass"
    walls: list = field(default_factory=list)     # [((x1,y1),(x2,y2),top)]
    body_screen: bool = True
    reflection: bool = True


def to_world(p_veh, origin_xy, yaw):
    """p_veh (3,), origin (n,2), yaw (n,) -> (n,3)."""
    c, s = np.cos(yaw), np.sin(yaw)
    x = origin_xy[:, 0] + c * p_veh[0] - s * p_veh[1]
    y = origin_xy[:, 1] + s * p_veh[0] + c * p_veh[1]
    return np.stack([x, y, np.full_like(x, p_veh[2])], axis=1)


def to_vehicle(P_world, origin_xy, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    dx = P_world[:, 0] - origin_xy[:, 0]
    dy = P_world[:, 1] - origin_xy[:, 1]
    return np.stack([c * dx + s * dy, -s * dx + c * dy, P_world[:, 2]], axis=1)


def retarded(E, t, traj, p_veh, c, iters=5):
    """E: (n,3) receiver positions at times t. Returns tau (n,)."""
    tau = t - np.linalg.norm(E - to_world(p_veh, traj.origin(t), traj.yaw(t)), axis=1) / c
    for _ in range(iters):
        S = to_world(p_veh, traj.origin(tau), traj.yaw(tau))
        tau = t - np.linalg.norm(E - S, axis=1) / c
    return tau


def read_cubic(x, pos):
    """Catmull-Rom read of x at fractional sample positions pos (zeros outside)."""
    n = len(x)
    i = np.floor(pos).astype(np.int64)
    u = pos - i
    xp = np.concatenate([[0.0, 0.0], x, [0.0, 0.0, 0.0]])
    j = i + 2
    ok = (i >= -1) & (i < n)
    j = np.clip(j, 1, n + 2)
    y0, y1, y2, y3 = xp[j - 1], xp[j], xp[j + 1], xp[j + 2]
    out = y1 + 0.5 * u * (y2 - y0 + u * (2 * y0 - 5 * y1 + 4 * y2 - y3 + u * (3 * (y1 - y2) + y3 - y0)))
    return np.where(ok, out, 0.0)


def _interp_f(Hc):
    """coarse grid (nt, nfc) complex -> full FFT grid (nt, nf)."""
    lf = np.log(np.maximum(FREQ, FC[0]))
    lc = np.log(FC)
    re = np.array([np.interp(lf, lc, h.real) for h in Hc])
    im = np.array([np.interp(lf, lc, h.imag) for h in Hc])
    return re + 1j * im


def axis_to_world(axis_veh, yaw):
    """Radiation axis from the vehicle frame to the world, turned by the hull
    yaw (n,) -> (n,3).  Same as the C++ (tanksnd propagation.cpp): yaw only,
    no pitch or roll.  2026-12-18 (本拠レビュー v3 #7): before this the
    Python prototype used the vehicle axis unrotated (no difference while every
    axis is vertical, as now)."""
    a = np.asarray(axis_veh, float)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.stack([cy * a[0] - sy * a[1], sy * a[0] + cy * a[1], np.full_like(cy, a[2])], axis=1)


def _directivity(kind, dirs, c, yaw):
    if kind == "omni":
        return np.ones((dirs.shape[0], FC.size))
    d = PAR["directivity"]["exhaust" if kind == "exhaust" else "grille"]
    ax = axis_to_world(d["axis"], np.broadcast_to(np.asarray(yaw, float), (dirs.shape[0],)))
    return directivity.gain(d["kind"], ax, dirs, FC, c, d["radius_m"], d["floor_db"])


def path_filters(src: Source, traj: Trajectory, lis: Listener, cond: Conditions, t_frames):
    """Per-frame complex filter at the head centre, on the full FFT grid,
    without the direct-path delay (that is applied as a variable delay)."""
    c = atmos.sound_speed(cond.temp_c)
    nt = len(t_frames)
    E = np.repeat(lis.pos[None, :], nt, 0)
    tau = retarded(E, t_frames, traj, src.pos, c)
    org, yaw = traj.origin(tau), traj.yaw(tau)
    S = to_world(src.pos, org, yaw)
    d1 = E - S
    R1 = np.maximum(np.linalg.norm(d1, axis=1), 0.05)
    Ei = E * np.array([1, 1, -1])
    d2 = Ei - S
    R2 = np.maximum(np.linalg.norm(d2, axis=1), 0.05)
    alpha = atmos.alpha(FC, cond.temp_c, cond.rh, cond.p_kpa)
    A1 = 10 ** (-alpha[None, :] * R1[:, None] / 20)
    A2 = 10 ** (-alpha[None, :] * R2[:, None] / 20)
    D1 = _directivity(src.kind, d1 / R1[:, None], c, yaw)
    D2 = _directivity(src.kind, d2 / R2[:, None], c, yaw)
    Hc = A1 * D1 / R1[:, None]
    if cond.reflection:
        g = PAR["grounds"][cond.ground]
        sin_psi = (S[:, 2] + E[:, 2]) / R2
        Q = ground.q_numpy(FC, sin_psi, R2, g["sigma"], g["layer_m"], c)
        refl = Q * A2 * D2 / R2[:, None]
    # screening (dB), decimated in time: every 4th frame, interpolated
    att = np.zeros((nt, FC.size))
    if cond.body_screen or cond.walls:
        step = 4
        ks = np.unique(np.r_[np.arange(0, nt, step), nt - 1])
        Ev = to_vehicle(E[ks], org[ks], yaw[ks])
        sv = screen.push_out(src.pos, BOXES)
        a_s = np.zeros((len(ks), FC.size))
        for m, k in enumerate(ks):
            if cond.body_screen:
                a_s[m] = screen.body_attenuation_db(sv, Ev[m], BOXES, FC, c, MAX_DB)
            if cond.walls:
                a_s[m] = np.maximum(a_s[m], screen.wall_attenuation_db(S[k], E[k], cond.walls, FC, c))
        for j in range(FC.size):
            att[:, j] = np.interp(np.arange(nt), ks, a_s[:, j])
    gs = 10 ** (-att / 20)
    H = _interp_f(Hc * gs)
    if cond.reflection:
        dtau = (R2 - R1) / c
        H = H + _interp_f(refl * gs) * np.exp(-2j * np.pi * FREQ[None, :] * dtau[:, None])
    return H, dict(tau=tau, R1=R1, S=S)


def ear_positions(lis: Listener):
    a = float(PAR["listener"]["head_radius"]["value"])
    left = np.array([-np.sin(lis.facing), np.cos(lis.facing), 0.0])
    return {"L": lis.pos + a * left, "R": lis.pos - a * left}, left


def stft_filter(y, H, n_out):
    """Windowed OLA filtering of y (n,) with per-frame H (nk, nf)."""
    nk = H.shape[0]
    out = np.zeros(n_out + NFFT)
    ypad = np.concatenate([y, np.zeros(NFFT)])
    lin = np.exp(-2j * np.pi * FREQ * PRE / FS)
    for k0 in range(0, nk, 256):
        k1 = min(nk, k0 + 256)
        idx = (np.arange(k0, k1) * HOP)[:, None] + np.arange(NWIN)[None, :]
        fr = ypad[idx] * WIN[None, :]
        X = np.fft.rfft(fr, NFFT, axis=1)
        Y = np.fft.irfft(X * H[k0:k1] * lin[None, :], NFFT, axis=1)
        for m, k in enumerate(range(k0, k1)):
            s = k * HOP
            out[s:s + NFFT] += Y[m]
    out = out[PRE:PRE + n_out] / WSUM
    return out


def render(sources, traj: Trajectory, lis: Listener, cond: Conditions, t0: float, dur: float,
           ears=True, return_parts=False):
    """Pressure at the ear(s), stereo (n, 2) in Pa, for absolute times
    [t0, t0 + dur).  Source signals start at source time 0."""
    c = atmos.sound_speed(cond.temp_c)
    n = int(round(dur * FS))
    nk = n // HOP + 1
    # frame centres (absolute time)
    t_frames = t0 + (np.arange(nk) * HOP + NWIN / 2) / FS
    t_samp = t0 + np.arange(n) / FS
    ep, left = ear_positions(lis)
    out = np.zeros((n, 2))
    parts = {}
    a = float(PAR["listener"]["head_radius"]["value"])
    amin = float(PAR["listener"]["alpha_min"]["value"])
    thmin = float(PAR["listener"]["theta_min_deg"]["value"])
    for src in sources:
        H, info = path_filters(src, traj, lis, cond, t_frames)
        for ch, side in enumerate(("L", "R")):
            Ep = ep[side] if ears else lis.pos
            tf_ear = retarded(np.repeat(Ep[None, :], nk, 0), t_frames, traj, src.pos, c)
            tau_s = np.interp(t_samp, t_frames, tf_ear)
            y = read_cubic(src.sig, tau_s * FS)
            if ears:
                dirs = info["S"] - lis.pos[None, :]
                dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
                axis = left if side == "L" else -left
                theta = np.arccos(np.clip(dirs @ axis, -1, 1))
                Hs = ear.shadow(theta, FREQ, c, a, amin, thmin)
                Hk = H * Hs
            else:
                Hk = H
            # H is evaluated at frame centres; frame k starts at sample k*HOP of y
            yk = stft_filter(y, Hk, n)
            out[:, ch] += yk
            if return_parts:
                parts.setdefault(src.name, np.zeros((n, 2)))[:, ch] += yk
    return (out, parts) if return_parts else out
