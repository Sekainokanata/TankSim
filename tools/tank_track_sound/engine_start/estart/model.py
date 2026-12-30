"""HL 230 start-to-idle stand-in engine model and intake source.

This is a "filling and emptying" model, sample by sample at 48 kHz:
  * 12 cylinders (slider-crank volume, intake/exhaust valves with the D 655/31c
    timing, compressible orifice flow, polytropic gas, Wiebe heat release,
    misfires while the mixture builds up)
  * 4 carburettor plenums (one per Solex twin carburettor, 3 cylinders each),
    filled through the throttle
  * crank dynamics J dw/dt = T_gas - T_friction + T_starter
  * electric starter (Bosch BPD 6/24, series DC motor through the pinion,
    overrunning) and inertia starter (hand-cranked flywheel, slipping
    multi-plate clutch, then locked, then overrun)

It stands in for the PC engine sound v1 (commit ad936a4, not visible here):
the crank and cylinder part is to be replaced by v1's own model, keeping the
outputs listed in INTERFACE.md (crank angle, speed, valve flows per cylinder,
throttle flow per carburettor). The intake acoustics (acoustics.py) only
needs those outputs.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml
from numba import njit

ROOT = Path(__file__).resolve().parents[1]
FS = 48000
R_AIR, KAPPA, P_AMB, T_AMB = 287.0, 1.35, 101325.0, 288.0


def _val(node):
    v = node["value"]
    if isinstance(v, str):
        try:
            return float(v)
        except ValueError:
            return v
    return v


PAR = {g: {k: _val(n) for k, n in d.items()}
       for g, d in yaml.safe_load((ROOT / "params" / "intake_start.yaml").read_text(encoding="utf-8")).items()}
EN, IN, SE, SI = PAR["engine"], PAR["intake"], PAR["starter_electric"], PAR["starter_inertia"]


def firing_offsets() -> np.ndarray:
    """Firing TDC (deg, in the 0..720 cycle) of cylinders 1..12."""
    order = [int(c) for c in EN["firing_order"].split("-")]
    off = np.zeros(12)
    for pos, c in enumerate(order):
        off[c - 1] = (EN["cyl1_firing_deg"] + 60 * pos) % 720
    return off


def carb_of_cylinder() -> np.ndarray:
    """Carburettor 0..3 feeding each cylinder: 1-3, 4-6, 7-9, 10-12 (estimated)."""
    return (np.arange(12) // int(IN["cylinders_per_carb"])).astype(np.int64)


# starter command codes (per sample)
OFF, ELECTRIC, INERTIA_SPIN, INERTIA_ENGAGE = 0, 1, 2, 3


@njit(cache=True)
def _psi(pr, k):
    crit = (2.0 / (k + 1.0)) ** (k / (k - 1.0))
    if pr < crit:
        pr = crit
    if pr > 1.0:
        pr = 1.0
    return np.sqrt(2.0 * k / (k - 1.0) * (pr ** (2.0 / k) - pr ** ((k + 1.0) / k)))


@njit(cache=True)
def _orifice(area, p1, T1, p2, T2):
    """Mass flow 1 -> 2 (negative = backflow)."""
    if area <= 0.0:
        return 0.0
    if p1 >= p2:
        return area * p1 / np.sqrt(R_AIR * T1) * _psi(p2 / p1, KAPPA)
    return -area * p2 / np.sqrt(R_AIR * T2) * _psi(p1 / p2, KAPPA)


@njit(cache=True)
def _lift(a, a_open, dur):
    u = (a - a_open) % 720.0
    if u >= dur:
        return 0.0
    s = np.sin(np.pi * u / dur)
    return s * s


@njit(cache=True)
def simulate(n, throttle_cmd, starter_cmd, ignition, rng_u, warm,
             fire_off, carb, geo, valve, comb, fric, se, si, inp, J, omega0, theta0, rpm_target):
    """Run n samples. Returns per-sample traces (see names in run())."""
    bore, stroke, rod, cr = geo[0], geo[1], geo[2], geo[3]
    A_p = np.pi * bore * bore / 4
    r = stroke / 2
    Vd = A_p * stroke
    Vc = Vd / (cr - 1.0)
    ivo, ivc, evo, evc, dv_in, dv_ex, lift_max, cd = valve
    a_iv = 360.0 - ivo
    dur_iv = 180.0 + ivo + ivc
    a_ev = 180.0 - evo
    dur_ev = 180.0 + evo + evc
    A_in_max = cd * np.pi * dv_in * lift_max
    A_ex_max = cd * np.pi * dv_ex * lift_max
    spark, wdur, wa, wm, lhv, afr_start, afr_idle, eta_c = comb
    t_cold, t_warm, t_lin = fric
    se_P, se_free, se_ratio = se
    se_wfree = se_free * 2 * np.pi / 60
    se_Tstall = se_P * 6.75 / se_wfree     # series motor: T = Ts (1 - w/wf)^2, P max at wf/3
    si_crank, si_up, si_J, si_ratio, si_Tc, si_P, si_T, si_loss = si
    phi = 0.0                       # hand crank, rad
    V_m, A_th_max, th_idle, gov_p, gov_i = inp

    dt = 1.0 / FS
    th = theta0                     # cycle angle, deg
    w = omega0                      # rad/s
    wf = 0.0                        # inertia starter flywheel, rad/s
    m_c = np.zeros(12)
    p_c = np.full(12, P_AMB)
    for c in range(12):
        m_c[c] = P_AMB * Vc * 2 / (R_AIR * T_AMB)
    p_m = np.full(4, P_AMB if omega0 < 1.0 else P_AMB * 0.3)
    thr_eff = throttle_cmd[0] if throttle_cmd[0] >= 0.0 else th_idle
    Q_tot = np.zeros(12)            # heat of the current cycle (J), 0 = misfire
    prime = np.zeros(12)            # wall film build-up, 0..1
    integ = 0.0                     # idle governor integrator
    out_theta = np.empty(n)
    out_rpm = np.empty(n)
    out_Tst = np.empty(n)
    out_wst = np.empty(n)           # starter motor or flywheel speed, rpm
    out_slip = np.empty(n)
    out_mth = np.empty((n, 4))      # throttle mass flow per carburettor
    out_pm = np.empty((n, 4))
    out_min = np.empty((n, 12))     # intake valve mass flow per cylinder
    out_mex = np.empty((n, 2))      # exhaust valve mass flow per bank
    out_pc = np.empty((n, 12))
    out_thr = np.empty(n)
    ev_s = np.zeros(4000, np.int64)
    ev_c = np.zeros(4000, np.int64)
    ev_f = np.zeros(4000, np.int64)
    n_ev = 0
    k_u = 0
    prev_local = np.zeros(12)
    for c in range(12):
        prev_local[c] = (th - fire_off[c]) % 720.0
    for i in range(n):
        rpm = w * 60.0 / (2 * np.pi)
        # throttle: command, or governor when the command is negative
        if throttle_cmd[i] >= 0.0:
            thr = throttle_cmd[i]
            integ = 0.0
        else:
            err = (rpm_target[i] - rpm) / 800.0
            # anti-windup (2026-12-17): while the throttle sits on its lower
            # stop (0.002) and the error is negative, stop integrating, so the
            # integrator does not pile up below idle after a blip.
            if not (th_idle + gov_p * err + integ <= 0.002 and err < 0.0):
                integ += err * dt * gov_i
            if integ < -th_idle:
                integ = -th_idle
            thr = th_idle + gov_p * err + integ
            if thr < 0.002:
                thr = 0.002
        thr_eff += (thr - thr_eff) * dt / 0.12     # throttle linkage / foot: ~0.1 s
        A_th = thr_eff * A_th_max
        out_thr[i] = thr_eff
        T_gas = 0.0
        mdot_in_carb = np.zeros(4)
        mex = np.zeros(2)
        for c in range(12):
            a = (th - fire_off[c]) % 720.0          # 0 = firing TDC
            ar = a * np.pi / 180.0
            s = np.sin(ar)
            x = r * (1 - np.cos(ar)) + rod - np.sqrt(rod * rod - r * r * s * s)
            dxda = r * s * (1 + r * np.cos(ar) / np.sqrt(rod * rod - r * r * s * s))
            V = Vc + A_p * x
            dV = A_p * dxda * w
            if i == 0:
                m_c[c] = p_c[c] * V / (R_AIR * T_AMB)
            T_c = p_c[c] * V / (m_c[c] * R_AIR)
            Ain = A_in_max * _lift(a, a_iv, dur_iv)
            Aex = A_ex_max * _lift(a, a_ev, dur_ev)
            k = carb[c]
            mi = _orifice(Ain, p_m[k], T_AMB, p_c[c], T_c)
            me = _orifice(Aex, p_c[c], T_c, P_AMB * (1.0 + 0.04 * min(rpm / 800.0, 1.5)), 850.0)
            # limit the step so a valve never overshoots pressure balance
            lim = 0.3 * m_c[c] / dt
            if mi > lim:
                mi = lim
            if mi < -lim:
                mi = -lim
            if me > lim:
                me = lim
            if me < -lim:
                me = -lim
            # combustion: decide at intake valve closing
            prev = prev_local[c]
            a_ivc = (a_iv + dur_iv) % 720.0
            if prev < a_ivc and a >= a_ivc:
                speed_ok = min(max((rpm - 40.0) / 160.0, 0.0), 1.0)
                p_fire = speed_ok * (0.25 + 0.75 * prime[c])
                if ignition[i] > 0 and rng_u[k_u % rng_u.shape[0]] < p_fire:
                    afr = afr_start + (afr_idle - afr_start) * warm
                    Q_tot[c] = eta_c * m_c[c] / (1.0 + afr) * lhv
                    Q_tot[c] *= 0.94 + 0.12 * rng_u[(k_u + 2500) % rng_u.shape[0]]   # cycle-to-cycle spread
                    fired = 1
                else:
                    Q_tot[c] = 0.0
                    fired = 0
                k_u += 1
                if ignition[i] > 0 and rpm > 30.0:
                    prime[c] = min(1.0, prime[c] + 0.34)
                if n_ev < ev_s.shape[0]:
                    ev_s[n_ev] = i
                    ev_c[n_ev] = c + 1
                    ev_f[n_ev] = fired
                    n_ev += 1
            prev_local[c] = a
            # Wiebe heat release around firing TDC (a near 720 / 0)
            dQ = 0.0
            if Q_tot[c] > 0.0:
                u = ((a + spark) % 720.0) / wdur
                if u < 1.0:
                    xb_rate = wa * (wm + 1) * u ** wm * np.exp(-wa * u ** (wm + 1)) / wdur
                    dQ = Q_tot[c] * xb_rate * w * 180.0 / np.pi
            dm = mi - me
            h_in = T_AMB if mi > 0 else T_c
            h_ex = T_c if me > 0 else 850.0
            dp = (-KAPPA * p_c[c] * dV + (KAPPA - 1.0) * dQ
                  + KAPPA * R_AIR * (mi * h_in - me * h_ex)) / V
            p_c[c] += dp * dt
            m_c[c] += dm * dt
            if m_c[c] < 1e-6:
                m_c[c] = 1e-6
            if p_c[c] < 2000.0:
                p_c[c] = 2000.0
            T_gas += (p_c[c] - P_AMB) * A_p * dxda
            mdot_in_carb[k] += mi
            mex[c // 6] += me
            out_min[i, c] = mi
            out_pc[i, c] = p_c[c]
        for k in range(4):
            mth = _orifice(A_th, P_AMB, T_AMB, p_m[k], T_AMB)
            p_m[k] += R_AIR * T_AMB / V_m * (mth - mdot_in_carb[k]) * dt
            if p_m[k] < 3000.0:
                p_m[k] = 3000.0
            out_mth[i, k] = mth
            out_pm[i, k] = p_m[k]
        # friction: Coulomb-like near standstill, cold -> warm
        T_f = (t_cold + (t_warm - t_cold) * warm) + t_lin * rpm
        # starters
        T_st = 0.0
        slip = 0.0
        J_eff = J
        cmd = starter_cmd[i]
        if cmd == ELECTRIC:
            wm_ = w * se_ratio
            if wm_ < se_wfree:
                T_st = se_Tstall * (1 - wm_ / se_wfree) ** 2 * se_ratio * 0.85
            out_wst[i] = max(wm_, 0.0) * 60 / (2 * np.pi)
        else:
            out_wst[i] = 0.0
        if cmd == INERTIA_SPIN:
            # the men: as much torque as their arms give, then as much power, and no faster than si_crank
            wc = wf / si_up
            hold = min(max((1.0 - wc * 60.0 / (2 * np.pi) / si_crank) / 0.05, 0.0), 1.0)
            T_men = min(si_T, si_P / max(wc, 1e-3)) * hold * (1.0 + 0.3 * np.cos(2 * phi))
            wf += (T_men / si_up / si_J - wf / si_loss) * dt
            phi += wc * dt
        elif cmd == INERTIA_ENGAGE:
            we = w * si_ratio
            if wf > we + 0.5:
                T_st = si_Tc
                wf -= (si_Tc / si_ratio / si_J + wf / si_loss) * dt
                slip = (wf - we) * 60 / (2 * np.pi)
            elif wf > 1.0 and we <= wf + 0.5 and T_gas < T_f:
                # locked: flywheel and engine turn together, as long as the engine is the one that is pulled
                J_eff = J + si_J * si_ratio * si_ratio
                wf = w * si_ratio
            else:                           # the engine is faster: the clutch runs free
                wf -= wf / si_loss * dt
        else:
            wf -= wf * dt / si_loss         # coasting flywheel
        if cmd >= INERTIA_SPIN or wf > 0:
            if cmd != ELECTRIC:
                out_wst[i] = wf * 60 / (2 * np.pi)
        tf = T_f if w > 0.05 else min(T_f, abs(T_gas + T_st))
        acc = (T_gas + T_st - np.sign(w + 1e-9) * tf) / J_eff
        if J_eff > J and cmd == INERTIA_ENGAGE:
            wf = (w + acc * dt) * si_ratio
        w += acc * dt
        if w < 0.0:
            w = 0.0
        th = (th + w * dt * 180.0 / np.pi) % 720.0
        out_theta[i] = th
        out_rpm[i] = w * 60.0 / (2 * np.pi)
        out_Tst[i] = T_st
        out_slip[i] = slip
        out_mex[i, 0] = mex[0]
        out_mex[i, 1] = mex[1]
    return (out_theta, out_rpm, out_Tst, out_wst, out_slip, out_mth, out_pm, out_min, out_mex,
            out_pc, out_thr, ev_s[:n_ev], ev_c[:n_ev], ev_f[:n_ev])


NAMES = ("theta_deg", "rpm", "starter_torque", "starter_rpm", "clutch_slip_rpm", "mdot_throttle",
         "p_plenum", "mdot_intake_valve", "mdot_exhaust_bank", "p_cyl", "throttle", "ev_sample",
         "ev_cyl", "ev_fired")


def run(throttle_cmd, starter_cmd, ignition, warm=0.0, seed=1, omega0=0.0, theta0=0.0,
        rpm_target=None):
    n = len(throttle_cmd)
    rng = np.random.default_rng(seed)
    geo = np.array([EN["bore"], EN["stroke"], EN["conrod_length"], EN["compression_ratio"]])
    valve = np.array([EN["ivo_btdc"], EN["ivc_abdc"], EN["evo_bbdc"], EN["evc_atdc"],
                      EN["intake_valve_diameter"], EN["exhaust_valve_diameter"], EN["valve_lift"],
                      EN["valve_cd"]])
    comb = np.array([EN["spark_btdc"], EN["wiebe_duration"], EN["wiebe_a"], EN["wiebe_m"],
                     EN["fuel_lhv"], EN["afr_start"], EN["afr_idle"], EN["combustion_efficiency"]])
    fric = np.array([EN["friction_torque_cold"], EN["friction_torque_warm"], EN["friction_speed_coeff"]])
    se = np.array([SE["power"], SE["free_speed"], SE["pinion_ratio"]])
    si = np.array([SI["crank_rpm"], SI["step_up_ratio"], SI["flywheel_inertia"], SI["engage_ratio"],
                   SI["clutch_torque"], SI["men_power"], SI["men_torque"], SI["loss_time"]])
    inp = np.array([IN["plenum_volume"], IN["throttle_area_max"], IN["throttle_idle"],
                    IN["idle_gov_p"], IN["idle_gov_i"]])
    if rpm_target is None:
        rpm_target = np.full(n, EN["idle_rpm"])
    res = simulate(n, np.asarray(throttle_cmd, float), np.asarray(starter_cmd, np.int64),
                   np.asarray(ignition, np.int64), rng.random(5000), float(warm),
                   firing_offsets(), carb_of_cylinder(), geo, valve, comb, fric, se, si, inp,
                   float(EN["inertia"]), float(omega0), float(theta0), np.asarray(rpm_target, float))
    return dict(zip(NAMES, res))
