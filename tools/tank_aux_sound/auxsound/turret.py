"""Turret traverse (design doc ch. 6): hydraulic (variable-displacement vane
pump driven from the engine, fixed motor, relief valves) and manual
(handwheel -> chain -> worm). One mechanical model serves both:

  worm shaft (J_w) --worm/wheel/differential/pinion, backlash, mesh stiffness--> turret (J_t)

  hydraulic: motor -> bevel gears 1:1 -> worm shaft; pump flow set by the
             eccentricity e (gunner's pedal through a servo) x pump speed
  manual   : handwheel -> chain 1:1 -> worm shaft

2026-12-22, from the turret CAD (cad/params/turret.yaml): 204 ring teeth, two-start worms
on 53-tooth wheels, a differential that halves one wheel's speed, pump and motor in one
casing on the turret floor. The real gear has one worm for each drive and the differential
adds them; one worm shaft stands here for the one that turns (the other holds).

Worm friction follows the Coulomb worm law (torque factor
tan(gamma +- rho)/tan(gamma)) with a speed-dependent mu, so at low speed the
worm is self-locking (the turret cannot back-drive it): an abrupt stop ends
with the turret overrunning into the worm flank (backlash knock).

C++: FTraverseMechanics::Step (per sample, state 9 doubles), then the sound
parts (pump ripple, relief, motor ripple, spur mesh, ring contact, bearing
grit and rolling, chain, detent) feed FModalBank instances.
"""
from __future__ import annotations

import math

import numpy as np
from numba import njit

from . import dsp
from .modal import Bank, plate_modes, ring_modes
from .params import FS, P

G = 9.81
RING = int(P("turret", "ring_teeth"))
Z_PIN = int(P("turret", "pinion_teeth"))
Z_WHEEL = int(P("turret", "wheel_teeth"))
SPUR = P("turret", "motor_spur")
I_SPUR = SPUR[1] / SPUR[0]                    # motor turns per worm turn (1)
I_WR = P("turret", "differential") * Z_WHEEL / P("turret", "worm_starts") * RING / Z_PIN   # worm turns per turret turn (720.8)
CHAIN = P("manual", "chain_teeth")
I_HW = CHAIN[1] / CHAIN[0]                     # handwheel turns per worm turn (1)
W_MAX = math.radians(P("turret", "max_rate"))
R_PITCH = P("turret", "ring_module") * RING / 2


def derived():
    """Pump size check: e = e_max at the reference engine speed gives 6 deg/s."""
    w_ref = P("turret", "rate_ref_engine_rpm") * P("turret", "pump_ratio") * 2 * math.pi / 60
    q_need = P("turret", "motor_v") * W_MAX * I_WR * I_SPUR / (2 * math.pi)
    q_pump = P("turret", "pump_vmax") * w_ref / (2 * math.pi)
    return {"motor_rpm_at_max_rate": W_MAX * I_WR * I_SPUR * 60 / (2 * math.pi),
            "worm_rpm_at_max_rate": W_MAX * I_WR * 60 / (2 * math.pi),
            "flow_needed_Lmin": q_need * 60e3, "pump_flow_ref_Lmin": q_pump * 60e3,
            "handwheel_turns_per_rev": I_WR * I_HW,
            "deg_per_handwheel_turn": 360.0 / (I_WR * I_HW),
            "ring_pitch_diameter_m": 2 * R_PITCH}


@njit(cache=True)
def _mech(w_pump, pedal, manual, th_hand, prm):
    """Per-sample traverse mechanics. prm: packed parameters (see pack())."""
    (J_t, J_w, k_c, c_c, b, ripple, T_t, T_wc, c_wv, tan_g, mu_hi, mu_lo, v_mu, r_w,
     e_max, tau_e, e_rate, Vp, Vm, beta2V, C_leak, p_set, K_rv, eta_m,
     k_arm, T_arm, c_arm, i_wr, i_sp, i_hw, ring) = prm
    n = len(w_pump)
    dt = 1.0 / 48000.0
    out = np.zeros((9, n))
    th_t = 0.0
    w_t = 0.0
    th_w = 0.0
    w_w = 0.0
    p = 0.0
    e = 0.0
    eps_w = 1e-3
    eps_t = 1e-6
    for i in range(n):
        # --- servo of the eccentricity
        e_cmd = pedal[i] * e_max if manual[i] < 0.5 else 0.0
        de = (e_cmd - e) / tau_e
        if de > e_rate:
            de = e_rate
        elif de < -e_rate:
            de = -e_rate
        e += de * dt
        # --- mesh contact (ring coordinate)
        dlt = th_w / i_wr - th_t
        ddl = w_w / i_wr - w_t
        phi = th_t * ring / (2.0 * math.pi)
        kk = k_c * (1.0 + ripple * math.tanh(4.0 * math.sin(2.0 * math.pi * phi)))
        if dlt > b:
            Tc = kk * (dlt - b) + c_c * ddl
            if Tc < 0.0:
                Tc = 0.0
        elif dlt < -b:
            Tc = kk * (dlt + b) + c_c * ddl
            if Tc > 0.0:
                Tc = 0.0
        else:
            Tc = 0.0
        # --- hydraulics
        hyd = manual[i] < 0.5
        w_m = w_w * i_sp
        Qp = Vp * (e / e_max) * w_pump[i] / (2.0 * math.pi)
        Qm = Vm * w_m / (2.0 * math.pi) if hyd else 0.0
        # leak and relief implicit: the relief valve is much stiffer than the oil
        Qrv = 0.0
        kb = dt * beta2V
        p0 = p + kb * (Qp - Qm)
        p = p0 / (1.0 + kb * C_leak)
        if abs(p) > p_set:
            ps = p_set if p > 0.0 else -p_set
            p = (p0 + kb * K_rv * ps) / (1.0 + kb * (C_leak + K_rv))
            Qrv = K_rv * (p - ps)
        T_drive = 0.0
        if hyd:
            T_drive = eta_m * p * Vm / (2.0 * math.pi) * i_sp
        else:
            tgt = th_hand[i] / i_hw
            T_drive = k_arm * (tgt - th_w) - c_arm * w_w
            if T_drive > T_arm:
                T_drive = T_arm
            elif T_drive < -T_arm:
                T_drive = -T_arm
        # --- worm shaft
        v_s = abs(w_w) * r_w / math.cos(math.atan(tan_g))
        mu = mu_hi + (mu_lo - mu_hi) * math.exp(-v_s / v_mu)
        rho = math.atan(mu)
        gam = math.atan(tan_g)
        T_m0 = -Tc / i_wr                                  # frictionless mesh torque on the worm
        if abs(w_w) < eps_w:
            cap = abs(Tc / i_wr) * (math.tan(gam + math.atan(mu_lo)) / tan_g - 1.0) + T_wc
            net = T_drive + T_m0
            if abs(net) <= cap:
                w_w = 0.0
                acc_w = 0.0
            else:
                s = 1.0 if net > 0.0 else -1.0
                sig = s * (1.0 if Tc > 0.0 else -1.0)
                Tw = T_m0 * math.tan(gam + rho * sig) / tan_g
                acc_w = (T_drive + Tw - T_wc * s) / J_w
        else:
            s = 1.0 if w_w > 0.0 else -1.0
            sig = s * (1.0 if Tc > 0.0 else -1.0)
            Tw = T_m0 * math.tan(gam + rho * sig) / tan_g
            acc_w = (T_drive + Tw - T_wc * s - c_wv * w_w) / J_w
        # --- turret (Karnopp stiction)
        if abs(w_t) < eps_t and abs(Tc) <= T_t:
            w_t = 0.0
            acc_t = 0.0
        else:
            s = 1.0 if (w_t > 0.0 or (w_t == 0.0 and Tc > 0.0)) else -1.0
            acc_t = (Tc - T_t * s) / J_t
            w_new = w_t + acc_t * dt
            if w_t != 0.0 and w_new * w_t < 0.0 and abs(Tc) <= T_t:
                acc_t = -w_t / dt
        w_w_new = w_w + acc_w * dt
        if w_w != 0.0 and w_w_new * w_w < 0.0 and abs(w_w) < 10 * eps_w:
            w_w_new = 0.0
        w_w = w_w_new
        w_t = w_t + acc_t * dt
        th_w += w_w * dt
        th_t += w_t * dt
        out[0, i] = th_t
        out[1, i] = w_t
        out[2, i] = th_w
        out[3, i] = w_w
        out[4, i] = p
        out[5, i] = Qrv
        out[6, i] = Tc
        out[7, i] = e
        out[8, i] = T_drive
    return out


def pack():
    J_t = P("turret", "inertia")
    J_w = P("turret", "worm_inertia")
    k_c = P("turret", "mesh_stiffness")
    J_wr = J_w * I_WR ** 2
    J_eq = J_t * J_wr / (J_t + J_wr)
    c_c = 2 * P("turret", "mesh_damping_ratio") * math.sqrt(k_c * J_eq)
    T_t = P("turret", "bearing_mu") * P("turret", "mass") * G * P("turret", "race_radius") + P("turret", "extra_friction")
    mu = P("turret", "worm_mu")
    V = P("turret", "line_volume")
    ka = P("manual", "arm_stiffness") * I_HW ** 2          # at the worm shaft
    Ta = P("manual", "max_torque") * I_HW
    return np.array([J_t, J_w, k_c, c_c, P("turret", "backlash"), P("turret", "mesh_ripple"), T_t,
                     0.15, 0.002, P("turret", "worm_lead_tan"), mu[0], mu[1], mu[2], P("turret", "worm_radius"),
                     P("turret", "max_eccentricity"), P("turret", "pedal_tau"), P("turret", "stroke_rate"),
                     P("turret", "pump_vmax"), P("turret", "motor_v"), 2 * P("turret", "bulk_modulus") / V,
                     P("turret", "leak"), P("turret", "relief_pressure"), P("turret", "relief_gain"),
                     P("turret", "motor_eff"), ka, Ta, 2 * 0.7 * math.sqrt(ka * J_w),
                     float(I_WR), float(I_SPUR), float(I_HW), float(RING)])


def simulate(w_engine, pedal, manual, th_hand):
    w_pump = np.asarray(w_engine, float) * P("turret", "pump_ratio")
    o = _mech(w_pump, np.asarray(pedal, float), np.asarray(manual, float), np.asarray(th_hand, float), pack())
    keys = ["th_t", "w_t", "th_w", "w_w", "p", "q_relief", "T_c", "e", "T_drive"]
    return {k: o[i] for i, k in enumerate(keys)} | {"w_pump": w_pump}


# ---------------------------------------------------------------- structures
def banks():
    ring = ring_modes(1.0, 0.08, 0.10, 6000)
    rng = np.random.default_rng(41)
    walls = [plate_modes(1.6, 0.85, 0.080, 6000, 30, rng) for _ in range(3)]
    roof = plate_modes(1.8, 1.6, 0.025, 6000, 40, rng)
    turret = Bank.assemble("turret", [(ring[0], ring[1], ring[2], 0.03)] +
                           [(w[0], w[1], w[2], 0.01) for w in walls] +
                           [(roof[0], roof[1], roof[2], 0.02)], seed=42)
    pump = Bank.box("pump_housing", (0.304, 0.242, 0.292), 0.014, 0.02, seed=43, f_max=9000)
    floor = Bank.assemble("basket_floor", [plate_modes(1.4, 1.4, 0.008, 6000, 60, rng) + (0.02,)], seed=44)
    gearbox = Bank.box("traverse_gearbox", (0.35, 0.23, 0.23), 0.014, 0.02, seed=45, f_max=9000)
    hand = Bank.box("handwheel_case", (0.16, 0.12, 0.10), 0.005, 0.03, seed=46, f_max=10000)
    return {"turret": turret, "pump": pump, "floor": floor, "gearbox": gearbox, "hand": hand}


def _ripple_force(n_rev, Z, dQ1, Z0, area, contact, rng, n_h=6):
    """Pressure ripple (Z0 * flow ripple) on the port area + vane tip contact;
    harmonics of Z x shaft rate. At well under 1 MPa the oil trapped between two vanes
    hardly compresses, so the ripple is the kinematic one (|sin|-like, about 1/k^2)."""
    dec = P("turret", "ripple_decay")
    ph = np.cumsum(n_rev) / FS * Z * 2 * np.pi
    F = np.zeros_like(n_rev)
    pe = rng.uniform(0, 2 * np.pi, n_h)
    for k in range(1, n_h + 1):
        a = Z0 * dQ1 * area / k ** dec + contact / k ** 0.8
        F += a * np.cos(k * ph + pe[k - 1])
    return F


def render(w_engine, pedal, manual, th_hand, detent_events=(), seed=21):
    """Returns (sources Pa*m at 1 m, sim dict). detent_events: list of
    (time s, 'snap'|'release')."""
    n = len(w_engine)
    rng = np.random.default_rng(seed)
    sim = simulate(w_engine, pedal, manual, th_hand)
    B = banks()
    Z0 = P("turret", "hose_factor") * P("turret", "oil_density") * P("turret", "oil_c") / (math.pi / 4 * P("turret", "pipe_d") ** 2)
    hyd = np.asarray(manual) < 0.5
    run = np.clip(np.abs(w_engine) / 30.0, 0, 1)

    # ---- pump: vane passing ripple + vane contact; relief valve
    n_p = sim["w_pump"] / (2 * np.pi)
    Qp = P("turret", "pump_vmax") * np.abs(sim["e"]) / P("turret", "max_eccentricity") * n_p
    dQ = P("turret", "ripple_kin") * Qp + Qp * np.abs(sim["p"]) / P("turret", "bulk_modulus")
    Zv = int(P("turret", "pump_vanes"))
    F_pump = _ripple_force(n_p, Zv, dQ, Z0, P("turret", "ripple_port_area"), P("turret", "vane_contact") * run, rng)
    qmax = P("turret", "pump_vmax") * P("turret", "rate_ref_engine_rpm") * P("turret", "pump_ratio") / 60
    qr = np.abs(sim["q_relief"]) / qmax
    a_seat = P("turret", "relief_seat_area")
    F_rv = P("turret", "relief_noise") * P("turret", "relief_pressure") * a_seat * np.sqrt(np.clip(qr, 0, 2))
    f_whistle = P("turret", "poppet_hz") * (1 + 0.05 * qr)
    ph_w = np.cumsum(f_whistle) / FS * 2 * np.pi
    jit = dsp.lowpass_noise(rng, n, 30.0, 1)[0]
    whistle = F_rv * (np.cos(ph_w + 0.4 * jit) + 0.3 * np.cos(2 * ph_w))
    hiss = F_rv * dsp.bandpass(rng.standard_normal(n), 1500, 11000) * 1.2
    F_flow = 0.004 * np.sqrt(np.abs(Qp * sim["p"])) * dsp.bandpass(rng.standard_normal(n), 300, 6000)
    pump_in = {"cam": F_pump + whistle, "relief": hiss + F_flow}

    # ---- motor (in the pump's casing) + bevel gears + worm in the traverse gearbox
    n_w = sim["w_w"] / (2 * np.pi)
    n_m = np.abs(n_w) * I_SPUR * hyd
    Qm = P("turret", "motor_v") * n_m
    dQm = P("turret", "ripple_kin") * Qm
    F_motor = _ripple_force(n_m, int(P("turret", "motor_vanes")), dQm, Z0, P("turret", "ripple_port_area"),
                            0.5 * P("turret", "vane_contact") * (n_m > 0.5), rng)
    pump_in["motor"] = F_motor
    p_pump = B["pump"].respond(pump_in, n)
    p_floor = B["floor"].respond({"mount": dsp.onepole_lp(F_pump + F_motor + whistle + hiss, 1200.0) * 0.3}, n)
    r_sp = P("turret", "spur_module") * SPUR[0] / 2
    T_m = np.abs(sim["T_drive"]) / I_SPUR * hyd
    Fs_stat = T_m / r_sp
    F_dyn = 0.10 * Fs_stat + P("turret", "spur_stiffness") * P("turret", "spur_te") * 1e-6 * 0.05 * (n_m > 0.2)
    ph_m = np.cumsum(n_m) / FS * 2 * np.pi * SPUR[0]
    F_spur = F_dyn * (np.cos(ph_m) + 0.4 * np.cos(2 * ph_m + 1.0))
    # worm: sliding friction noise ~ mu * tooth normal force, band set by the sliding speed
    N_w = np.abs(sim["T_c"]) / R_PITCH / (RING / Z_PIN) * 0 + np.abs(sim["T_c"]) / I_WR / P("turret", "worm_radius")
    v_s = np.abs(sim["w_w"]) * P("turret", "worm_radius") / math.cos(math.atan(P("turret", "worm_lead_tan")))
    rough = dsp.bandpass(rng.standard_normal(n), 200, 6000)
    F_worm = 0.02 * 0.08 * N_w * rough * np.clip(v_s / 0.3, 0, 1.5)
    gear_in = {"spur": F_spur, "worm": F_worm}

    # ---- ring: dynamic part of the pinion/ring contact + bearing
    F_ring = dsp.highpass(sim["T_c"], 15.0) / R_PITCH
    v_ball = np.abs(sim["w_t"]) * P("turret", "race_radius") / 2
    nb = int(P("turret", "bearing_load_balls"))
    rate = nb * v_ball * P("turret", "grit_per_m")
    ev = rng.random(n) < rate / FS
    t_ev = np.nonzero(ev)[0] / FS
    lo, hi = P("turret", "grit_force")
    amps = np.exp(rng.uniform(math.log(lo), math.log(hi), len(t_ev))) * rng.choice([-1, 1], len(t_ev))
    grit = dsp.place_pulses(n, t_ev, amps, np.full(len(t_ev), 80e-6))
    roll = P("turret", "roll_force_rms") * np.abs(sim["w_t"]) / W_MAX * dsp.bandpass(rng.standard_normal(n), 150, 4000)
    gp_ring = {0: 1.0, 1: 0.25, 2: 0.25, 3: 0.25, 4: 0.10}
    for k in ("pinion", "race_a", "race_b", "race_c"):
        B["turret"].point(k, gp_ring)
    k_ev = rng.integers(0, 3, len(t_ev))
    races = {}
    for j, name in enumerate(("race_a", "race_b", "race_c")):
        races[name] = dsp.place_pulses(n, t_ev[k_ev == j], amps[k_ev == j], np.full((k_ev == j).sum(), 80e-6)) + roll / math.sqrt(3)
    # 2026-12-17 (本拠レビュー v2 T3): the ring modes (group 0: ring gear + race, where the
    # pinion mesh and the balls drive) and the shell modes (groups 1-4: three 80 mm walls and
    # the 25 mm roof) radiate from different points. Same forces, same modes; the two parts
    # add up to the old single "turret_shell" signal exactly.
    drive = {"pinion": F_ring, **races}
    p_ring = B["turret"].respond(drive, n, groups=(0,))
    p_turret = B["turret"].respond(drive, n, groups=(1, 2, 3, 4))
    del grit

    # ---- manual: chain rollers, detent plate, pin snap
    n_h = sim["w_w"] * I_HW / (2 * np.pi) * (~hyd)                 # handwheel rev/s (from the worm, follows the hand)
    th_h_turns = np.cumsum(n_h) / FS
    hand_in = {}
    t1, _ = dsp.crossings(th_h_turns * CHAIN[0])
    t2, _ = dsp.crossings(th_h_turns / I_HW * CHAIN[1])
    vrel = lambda t: np.abs(np.interp(t * FS, np.arange(n), n_h))     # noqa: E731
    a1 = P("manual", "chain_impact") * vrel(t1) * rng.uniform(0.6, 1.4, len(t1))
    a2 = P("manual", "chain_impact") * vrel(t2) * rng.uniform(0.6, 1.4, len(t2))
    hand_in["chain"] = dsp.place_pulses(n, np.r_[t1, t2], np.r_[a1, a2], np.full(len(t1) + len(t2), 0.4e-3))
    t3, _ = dsp.crossings(th_h_turns * P("manual", "lock_holes"))
    a3 = P("manual", "tick_force") * rng.uniform(0.7, 1.3, len(t3))
    snaps = [t for t, kind in detent_events if kind == "snap"]
    rel = [t for t, kind in detent_events if kind == "release"]
    hand_in["detent"] = dsp.place_pulses(n, np.r_[t3, snaps, rel],
                                         np.r_[a3, np.full(len(snaps), P("manual", "snap_force")),
                                               np.full(len(rel), 0.4 * P("manual", "snap_force"))],
                                         np.r_[np.full(len(t3), 0.25e-3), np.full(len(snaps) + len(rel), 0.3e-3)])
    p_hand = B["hand"].respond(hand_in, n)
    # the worm case also hears the chain and the worm when cranked by hand
    p_gear = B["gearbox"].respond({**gear_in, "chain": 0.3 * hand_in["chain"]}, n)

    src = {"turret_ring": p_ring, "turret_shell": p_turret, "traverse_pump": p_pump + p_floor,
           "traverse_gearbox": p_gear, "handwheel": p_hand}
    sim["F_pump_rms"] = float(np.sqrt((F_pump ** 2).mean()))
    return src, sim


POSITIONS = {"turret_ring": tuple(P("turret", "centre")),            # ring mesh, 1.79 m
             "turret_shell": tuple(P("turret", "shell_position")),   # shell near its centre of gravity, 2.208 m
             "traverse_pump": tuple(P("turret", "pump_position")),
             "traverse_gearbox": tuple(P("turret", "gearbox_position")),
             "handwheel": tuple(P("manual", "position"))}
