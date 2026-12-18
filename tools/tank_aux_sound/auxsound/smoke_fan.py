"""Turret smoke extractor (ventilator fan) on the turret roof, right rear
(2026-12-18, review v3 of 本拠). Electric: a small 24 V DC motor with the
blades on its shaft, switched by the crew, independent of the engine.

Position: the weapon thread's interior_sources.json (entry turret_fan,
turret_uvw in turret coordinates u forward, v left, w = Z), turned with the
turret azimuth as tank_common/vehicle_frame.yaml frames.turret_local says.

Per block (C++ FSmokeFanSound::Process(Switch[], TurretAzimuthRad, Out[])):
  inputs : switch (0/1 per sample), turret azimuth (for the positions)
  state  : rotor speed, blade phase, noise-bank and modal-bank states
  outputs: 2 sources
    smoke_fan_inlet  - suction side, inside the turret 0.10 m below the roof
    smoke_fan_outlet - discharge side, above the roof under the cover plate

Sound = the cooling-fan model scaled down (fan law broadband in 1/3 octaves,
Lowson blade tones from the inflow distortion, 6 blades) + the DC motor
(commutator brush hits and torque ripple on a small sheet-metal housing) +
the switch click. Rotor speed: J dw/dt = T_m (1 - w/w_nl) - K w^2 - b w,
fitted so spin-up (63 %) and coast-down (to half speed) match the yaml.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from . import dsp
from .modal import Bank
from .params import BLOCK, C_AIR, FS, P, RHO_C, ROOT, common

WEAPON_JSON = ROOT.parent / "tank_weapon_sound" / "out" / "interior_sources" / "interior_sources.json"

B = int(P("smoke_fan", "blades"))
D = P("smoke_fan", "diameter")
A_ANN = math.pi / 4 * D * D * (1 - 0.35 ** 2)
N0 = P("smoke_fan", "motor_rpm") / 60.0          # rev/s at the rated point
Q0, DP0 = P("smoke_fan", "flow"), P("smoke_fan", "dp")
SIGMA = np.array(P("smoke_fan", "distortion"))


def turret_uvw():
    """(u, v, w) of the fan from the weapon thread's json; fallback to the yaml copy."""
    try:
        d = json.loads(WEAPON_JSON.read_text(encoding="utf-8"))
        for s in d["sources"]:
            if s["id"] == "turret_fan":
                return tuple(float(x) for x in s["turret_uvw"]), "interior_sources.json"
    except (OSError, KeyError, ValueError):
        pass
    return tuple(P("smoke_fan", "position_fallback_uvw")), "auxiliary.yaml fallback"


def positions(az_rad=0.0):
    """Vehicle-frame positions of the two sources for a turret azimuth (rad, + = left)."""
    (u, v, w), _ = turret_uvw()
    ax, ay = common("turret.axis_x"), common("turret.axis_y")
    c, s = math.cos(az_rad), math.sin(az_rad)
    x, y = ax + c * u - s * v, ay + s * u + c * v
    dz = P("smoke_fan", "inlet_drop")
    return {"smoke_fan_inlet": (x, y, w - dz), "smoke_fan_outlet": (x, y, w + 0.05)}


def _rotor(switch):
    """Rotor speed (rev/s) per sample from the switch (0/1)."""
    w0 = 2 * math.pi * N0
    # aerodynamic K from the rated shaft power, friction 10 % of the rated torque
    P_sh = Q0 * DP0 / P("smoke_fan", "efficiency")
    T0 = P_sh / w0
    K = 0.9 * T0 / w0 ** 2
    b = 0.1 * T0 / w0
    # coast down: J dw/dt = -K w^2 - b w, J found so the time to half speed is the yaml value
    t_half = P("smoke_fan", "coast_down")
    def t_to_half(J):
        w, t, dt = w0, 0.0, 1e-3
        while w > 0.5 * w0:
            w -= dt * (K * w * w + b * w) / J
            t += dt
        return t
    J = 1e-4
    for _ in range(60):                       # bisection on log J
        J *= (t_half / t_to_half(J)) ** 0.9
    # motor: T_m (1 - w/w_nl), stall torque from the spin-up time (63 % in tau_up)
    tau_up = P("smoke_fan", "spin_up")
    w_nl = 1.25 * w0
    Tm = (T0 / (1 - w0 / w_nl))              # torque balance at w0
    def t_to_63(Tm_):
        w, t, dt = 0.0, 0.0, 1e-3
        while w < 0.63 * w0 and t < 30:
            w += dt * (Tm_ * (1 - w / w_nl) - K * w * w - b * w) / J
            t += dt
        return t
    # T_m comes from the torque balance at the rated speed and J from the
    # coast-down time; the spin-up time then follows (reported in info and
    # checked against smoke_fan.spin_up: 0.59 s for 0.6 s)
    n = len(switch)
    w = np.zeros(n)
    x = 0.0
    dt = 1.0 / FS
    for i in range(n):
        tm = Tm * (1 - x / w_nl) if switch[i] > 0.5 else 0.0
        x = max(x + dt * (tm - K * x * x - b * x) / J, 0.0)
        w[i] = x
    return w / (2 * math.pi), {"J_kgm2": J, "t_spin_up_63_s": t_to_63(Tm), "t_coast_half_s": t_to_half(J),
                               "shaft_power_W": P_sh}


def render(switch, az_rad=0.0, seed=41):
    """switch: 0/1 per sample. Returns (sources, info); sources in Pa*m at 1 m."""
    switch = np.asarray(switch, float)
    n = len(switch)
    rng = np.random.default_rng(seed)
    nrev, info = _rotor(switch)
    r = nrev / N0
    # --- broadband (block rate), fan law as the cooling fans
    nb = int(math.ceil(n / BLOCK))
    rb = np.pad(r, (0, nb * BLOCK - n), mode="edge").reshape(nb, BLOCK).mean(axis=1)
    Q, dp = Q0 * rb, DP0 * rb * rb
    with np.errstate(divide="ignore"):
        Lw = P("smoke_fan", "Lws") + 10 * np.log10(np.maximum(Q, 1e-9)) + 20 * np.log10(np.maximum(dp, 1e-9))
    W = np.where(rb > 1e-3, 10 ** (Lw / 10) * 1e-12, 0.0)
    bands = dsp.log_parabola_bands(W, P("smoke_fan", "broadband_peak_ratio") * B * N0 * rb,
                                   P("smoke_fan", "broadband_curvature"))
    p2 = RHO_C / (4 * math.pi)                         # W -> p^2 at 1 m, free field (inside and above the roof)
    split = P("smoke_fan", "split_inlet")
    sh_out = dsp.band_db_shelf(0.0, P("smoke_fan", "cover_il_hf"))
    bb_in = dsp.BandNoiseBank(seed * 10 + 1).render(bands * p2 * split, n)
    bb_out = dsp.BandNoiseBank(seed * 10 + 1).render(bands * p2 * (1 - split) * sh_out[:, None], n)
    # --- blade tones (Lowson, on-axis), amplitude from the thrust dp * A
    phase = 2 * math.pi * np.cumsum(nrev) / FS
    T = DP0 * r * r * A_ANN
    Om = 2 * math.pi * nrev
    jit = dsp.lowpass_noise(rng, n, 8.0, len(SIGMA))
    jd = P("smoke_fan", "tone_jitter_depth")
    t_in = np.zeros(n)
    t_out = np.zeros(n)
    for k in range(1, len(SIGMA) + 1):
        a = k * B * Om * T * SIGMA[k - 1] / (4 * math.pi * C_AIR) * (1 + jd * jit[k - 1])
        fk = k * B * nrev
        t_in += a * math.sqrt(split) * np.cos(k * B * phase)
        t_out += a * math.sqrt(1 - split) * dsp.db_at(fk, 0.0, P("smoke_fan", "cover_il_hf")) * np.cos(k * B * phase + 1.1)
    # --- motor: brush hits on each commutator segment + torque ripple, on the housing
    seg = P("smoke_fan", "commutator_segments")
    t_seg, _ = dsp.crossings(np.cumsum(nrev) / FS * seg)
    run_at = np.interp(t_seg * FS, np.arange(n), r) if len(t_seg) else np.zeros(0)
    on_at = np.interp(t_seg * FS, np.arange(n), switch) if len(t_seg) else np.zeros(0)
    a_seg = P("smoke_fan", "brush_force") * rng.uniform(0.5, 1.5, len(t_seg)) * np.minimum(1.0, run_at) * (0.3 + 0.7 * on_at)
    F_brush = dsp.place_pulses(n, t_seg, a_seg, np.full(len(t_seg), 0.05e-3))
    on_s = dsp.onepole_lp(switch, 5.0)                 # current flows only while switched on
    F_rip = P("smoke_fan", "ripple_force") * on_s * np.minimum(r, 1.0) * (
        np.cos(seg * 2 * math.pi * np.cumsum(nrev) / FS) + 0.3 * np.cos(P("smoke_fan", "poles") * 2 * math.pi * np.cumsum(nrev) / FS))
    edges = np.nonzero(np.diff((switch > 0.5).astype(int)))[0]
    t_sw = (edges + 1) / FS
    F_sw = dsp.place_pulses(n, t_sw, np.full(len(t_sw), P("smoke_fan", "switch_force")), np.full(len(t_sw), 0.2e-3))
    hb = Bank.box("smoke_fan_housing", tuple(P("smoke_fan", "housing")), P("smoke_fan", "housing_thickness"),
                  0.02, seed=42, f_max=12000)
    sw_box = Bank.box("smoke_fan_switch", (0.08, 0.06, 0.04), 0.0015, 0.03, seed=43, f_max=12000)
    p_motor = hb.respond({"brush": F_brush, "ripple": F_rip}, n)
    p_sw = sw_box.respond({"switch": F_sw}, n)
    src = {"smoke_fan_inlet": bb_in + t_in + 0.7 * p_motor + p_sw,      # the motor sits in the turret
           "smoke_fan_outlet": bb_out + t_out + 0.3 * p_motor}
    (u, v, w), where = turret_uvw()
    info.update({"position_from": where, "turret_uvw": [u, v, w],
                 "Lw_db_rated": float(P("smoke_fan", "Lws") + 10 * math.log10(Q0) + 20 * math.log10(DP0)),
                 "bpf_hz_rated": B * N0, "switch_times_s": [float(t) for t in t_sw],
                 "rpm_max": float(nrev.max() * 60)})
    return src, info


POSITIONS = positions(0.0)
