"""Torsional chain of the Tiger drivetrain (design doc 5.1), shared with the
vehicle physics: engine -> propeller shaft (2 universal joints) -> main
clutch at the OLVAR input -> OLVAR (dog clutch with backlash) -> L 600 C
(symmetric double differential, steering clutches B/C driven by the
engine side of the main clutch) -> intermediate shafts with a barrel gear coupling at each
end -> final drives -> sprockets -> track springs -> hull (surge and yaw).

2026-12-17 (fix request #7-#10, D 656/21): the main clutch is built into
the OLVAR (p.45, plates changed by opening the gearbox p.52/55), so it sits
AFTER the propeller shaft; with the clutch out the propshaft turns with
the engine. The synchro accelerator is driven from the engine side
(intermediate gear 22, p.46), i.e. from DOF 1. Propshaft: universal joints
(p.31, p.148), no rubber coupling; the residual 2nd-order Cardan error of
two joints with unequal angles is a small imposed twist. Intermediate
shafts: barrel gear couplings at both ends (p.112) -> backlash dead zone.
2026-12-22 (drivetrain CAD, D 656/21 p.42/p.66): the steering drive shaft runs
through the gearbox from the clutch drum, so the steering clutches hang on
DOF 1, not on the clutch's driven side; steering keeps its drive in a shift.

Degrees of freedom (angles in rad on their own shaft, x in m, psi in rad):
  0 engine crank + flywheel + front half of the propshaft
  1 rear half of the propshaft + clutch driving side (drum and
    lined plates) + accelerator + steering drive
  2 clutch driven side (steel plates, hub) + gearbox input group
  3 gearbox output + steering main path
  4 steering difference D (at the steering output shafts: wL = w3/i + D', wR = w3/i - D')
  5 sprocket left           6 sprocket right
  7 hull x (forward)        8 hull yaw psi (positive = turning left)

Every friction contact (main clutch, 4 steering clutches, 2 brakes) is a
LuGre bristle model with an exact exponential update of the bristle state,
so sticking and slipping both work at 48 kHz without stiffness problems.
The dog clutch is a dead-zone spring (backlash) that the shift sequencer
asks to engage; if the relative speed is too high the sleeve is thrown back
from the dog faces (ratchet ticks) instead.

Real-time use: call step_block() once per 256-sample block with the
commands for the start and the end of the block (linear ramps inside).
C++ port: one struct FDrivetrainState (the arrays below) and one function.
"""
from __future__ import annotations

import math

import numpy as np
from numba import njit

from .gearset import input_group_inertia
from .params import FS, G, P

# ---------------------------------------------------------------- indices
# parameter vector
(K_JE, K_J1, K_J2, K_J3, K_J4, K_JS,
 K_KPS, K_CPS, K_KH, K_CH, K_IBS, K_IFD, K_IB, K_IC,
 K_RS, K_KT, K_CT, K_M, K_IZ, K_BH, K_LC, K_MURR, K_MUT,
 K_MC_R, K_MC_N, K_MC_MUK, K_MC_MUS, K_MC_VS, K_MC_SL, K_MC_NMAX, K_SIG0,
 K_ST_MUK, K_ST_MUS, K_ST_VS, K_ST_SL, K_ST_CAP, K_ST_DRUM, K_ST_R, K_DDRAG,
 K_BR_MUK, K_BR_MUS, K_BR_VS, K_BR_SL, K_BR_R, K_BR_N, K_BR_NMAX, K_BR_SE,
 K_DOGK, K_DOGC, K_DOGB, K_DOGSLIP, K_DOGN, K_SYNC_CAP, K_SYNC_ACC,
 K_EFRIC, K_EFRIC_RPM, K_P6, K_P6F, K_P12, K_CYLV, K_IDLE, K_GOV,
 K_CHURN, K_CARDAN, K_HBL, K_HGAP_C,
 K_AUX_FAN, K_AUX_GEN_P, K_AUX_GEN_CUT, K_AUX_GEN_NL, NPAR) = range(71)

# commands (start and end of block)
(C_THR, C_MC, C_ST0, C_ST1, C_ST2, C_ST3, C_BRL, C_BRR, C_SYNC, C_DOGREQ, C_DOGREL, NCMD) = range(12)

# recorded per sample
REC = ["w0", "w1", "w2", "w3", "w4", "w5", "w6", "vx", "wpsi",
       "th0", "th2", "th3", "th4", "th5", "th6",
       "T_eng", "T_mc", "slip_mc", "N_mc", "T_dog", "dog_phi",
       "T_hL", "T_hR", "T_bL", "T_bR", "N_bL", "N_bR",
       "T_st0", "T_st1", "T_st2", "T_st3", "N_st0", "N_st1", "N_st2", "N_st3",
       "slip_st0", "slip_st1", "slip_st2", "slip_st3",
       "T_sync", "ratchet", "engage", "x", "psi", "F_L", "F_R", "a2", "dog_on", "ratio",
       "T_ps", "hgapL", "hgapR"]
R = {n: i for i, n in enumerate(REC)}
NREC = len(REC)

# state vector
(S_TH, S_OM) = (0, 9)            # th[0..8], om[9..17]
S_ZMC, S_ZST, S_ZBL, S_ZBR = 18, 19, 23, 24
S_DOGON, S_DOGRATIO, S_DOGPHI0, S_RATCH, S_IDLEI, S_RATIO_SET = 25, 26, 27, 28, 29, 30
S_GENON = 31                     # generator relay (2026-12-18)
NSTATE = 32


def build_params(arr=1):
    """arr: which claw rings are set (gearset.ARRS)."""
    p = np.zeros(NPAR)
    Jps = P("propshaft", "inertia")
    p[K_JE] = P("engine_standin", "inertia") + Jps / 2
    p[K_J1] = Jps / 2 + P("main_clutch", "drive_inertia")
    p[K_J2] = input_group_inertia(arr) + P("main_clutch", "driven_inertia")
    p[K_J3] = P("steering", "main_inertia")
    p[K_J4] = P("steering", "delta_inertia")
    p[K_JS] = P("running", "sprocket_side_inertia")
    p[K_KPS] = P("propshaft", "stiffness")
    p[K_CPS] = 2 * P("propshaft", "damping_ratio") * math.sqrt(p[K_KPS] * p[K_JE] * p[K_J1] / (p[K_JE] + p[K_J1]))
    p[K_IBS] = P("ratios", "bevel") * P("ratios", "steer_straight")
    p[K_IFD] = P("ratios", "final_drive")
    p[K_KH] = P("steering", "halfshaft_stiffness")
    Jout = p[K_JS] / p[K_IFD] ** 2
    p[K_CH] = 2 * P("steering", "halfshaft_damping_ratio") * math.sqrt(p[K_KH] * Jout)
    p[K_IB] = P("ratios", "steer_B_factor")
    p[K_IC] = P("ratios", "steer_C_factor")
    p[K_RS] = P("running", "sprocket_radius")
    p[K_KT] = P("running", "track_stiffness")
    p[K_M] = P("running", "vehicle_mass")
    p[K_CT] = 2 * P("running", "track_damping_ratio") * math.sqrt(p[K_KT] * p[K_M] / 2)
    p[K_IZ] = P("running", "yaw_inertia")
    p[K_BH] = P("running", "track_gauge") / 2
    p[K_LC] = P("running", "contact_length")
    p[K_MURR] = P("running", "rolling_coeff")
    p[K_MUT] = P("running", "turn_coeff")
    p[K_MC_R] = P("main_clutch", "mean_radius")
    p[K_MC_N] = P("main_clutch", "faces")
    p[K_MC_MUK] = P("main_clutch", "mu_kinetic")
    p[K_MC_MUS] = P("main_clutch", "mu_static")
    p[K_MC_VS] = P("main_clutch", "stribeck_speed")
    p[K_MC_SL] = P("main_clutch", "mu_slope")
    p[K_MC_NMAX] = P("main_clutch", "normal_force_max")
    p[K_SIG0] = P("main_clutch", "bristle_stiffness")
    p[K_ST_MUK] = P("steering", "clutch_mu_kinetic")
    p[K_ST_MUS] = P("steering", "clutch_mu_static")
    p[K_ST_VS] = P("steering", "clutch_stribeck")
    p[K_ST_SL] = P("steering", "clutch_mu_slope")
    p[K_ST_CAP] = P("steering", "clutch_capacity")
    p[K_ST_DRUM] = P("steering", "clutch_drum_ratio")
    p[K_ST_R] = P("steering", "clutch_radius")
    p[K_DDRAG] = P("steering", "drag_free")
    p[K_BR_MUK] = P("brakes", "mu_kinetic")
    p[K_BR_MUS] = P("brakes", "mu_static")
    p[K_BR_VS] = P("brakes", "stribeck_speed")
    p[K_BR_SL] = P("brakes", "mu_slope")
    p[K_BR_R] = P("brakes", "mean_radius")
    p[K_BR_N] = P("brakes", "faces")
    p[K_BR_NMAX] = P("brakes", "normal_force_max")
    p[K_BR_SE] = P("brakes", "self_energizing")
    p[K_DOGK] = P("gearbox", "dog_stiffness")
    p[K_DOGC] = P("gearbox", "dog_damping")
    p[K_DOGB] = P("gearbox", "dog_backlash")
    p[K_DOGSLIP] = P("gearbox", "dog_engage_slip")
    p[K_DOGN] = P("gearbox", "dog_teeth")
    p[K_SYNC_CAP] = P("gearbox", "synchro_capacity")
    p[K_SYNC_ACC] = P("gearbox", "synchro_accel_ratio")
    p[K_EFRIC] = P("engine_standin", "friction_nm")
    p[K_EFRIC_RPM] = P("engine_standin", "friction_per_rpm")
    p[K_P6] = P("engine_standin", "pulse_order6")
    p[K_P6F] = P("engine_standin", "pulse_order6_floor")
    p[K_P12] = P("engine_standin", "pulse_order12")
    p[K_CYLV] = P("engine_standin", "cyl_variation")
    p[K_IDLE] = P("engine_standin", "idle_rpm")
    p[K_GOV] = P("engine_standin", "governor_rpm")
    p[K_CHURN] = P("gearbox", "churn_coeff")
    b1, b2 = [math.radians(x) for x in P("propshaft", "joint_angles_deg")]
    p[K_CARDAN] = abs(b1 * b1 - b2 * b2) / 4.0     # amplitude of the 2nd-order twist (rad)
    p[K_HBL] = P("steering", "coupling_backlash") / 2.0   # half of the total dead zone
    p[K_HGAP_C] = P("steering", "coupling_gap_damping")
    # 2026-12-18 本拠 review v3: power taken by the auxiliaries at the crank
    p[K_AUX_FAN], p[K_AUX_GEN_P], p[K_AUX_GEN_CUT], p[K_AUX_GEN_NL] = aux_load_coeffs()
    return p


def _aux_module():
    import importlib
    import sys
    from .params import ROOT
    d = str(ROOT.parent / "tank_aux_sound")
    if d not in sys.path:
        sys.path.insert(0, d)
    return importlib.import_module("auxsound.load")


def aux_load_coeffs(fan_stage=None, clutch=None):
    """Chain coefficients of the auxiliaries' crank torque, from ../tank_aux_sound/auxsound/load.py
    (values in its params/auxiliary.yaml): (Kf with T_fan = Kf w|w| (N m s^2, w = crank rad/s),
    generator power with the relay closed (W), cut-in engine rpm (relay opens at 0.9 x),
    generator no-load torque (N m; no-load power is proportional to rpm))."""
    AL = _aux_module()
    AP = AL.P
    stage = int(P("aux_load", "fan_stage") if fan_stage is None else fan_stage)
    cl = P("aux_load", "fan_clutch") if clutch is None else clutch
    i_fan = AP("fan", "ratio_flange")[stage - 1] * AL.I_TAIL
    w_ref = 2 * math.pi * AL.REF_RPM / 60.0
    kf = AL.P_REF * (AL.N_FANS / 2) * (float(cl[0]) + float(cl[1])) / AL.ETA_DRIVE * i_fan ** 3 / w_ref ** 3
    gp = AP("generator", "electrical_power") / AP("generator", "efficiency")
    gnl = AP("generator", "no_load_power") / (2000.0 * 2 * math.pi / 60.0)
    return kf, gp, AP("generator", "cut_in_engine_rpm"), gnl


def fan_clutch():
    """The clutch of the cooling fans and their run after it, one side (../tank_aux_sound/auxsound/clutch.py)."""
    _aux_module()
    import importlib
    return importlib.import_module("auxsound.clutch")


CLUTCH = fan_clutch()
_fan_step = CLUTCH.step
FAN_TAKEN, FAN_TORQUE = CLUTCH.TAKEN, CLUTCH.TORQUE


def aux_torque(rpm, p=None):
    """Crank torque (N m) of the auxiliaries along an rpm series, as the chain computes it."""
    if p is None:
        p = build_params("A")
    rpm = np.atleast_1d(np.asarray(rpm, float))
    w = rpm * 2 * math.pi / 60.0
    on = np.zeros(len(rpm), bool)
    state = False
    for k, r in enumerate(rpm):
        if not state and r > p[K_AUX_GEN_CUT]:
            state = True
        elif state and r < 0.9 * p[K_AUX_GEN_CUT]:
            state = False
        on[k] = state
    gen = np.where(on, p[K_AUX_GEN_P] / np.maximum(w, 1.0), p[K_AUX_GEN_NL])
    return np.where(w > 1.0, p[K_AUX_FAN] * w * np.abs(w) + gen, 0.0)


TQ_RPM = np.array(P("engine_standin", "torque_curve_rpm"), float)
TQ_NM = np.array(P("engine_standin", "torque_curve_nm"), float)


def new_state():
    s = np.zeros(NSTATE)
    return s


# ---------------------------------------------------------------- kernels
@njit(cache=True)
def _interp(x, xp, fp):
    if x <= xp[0]:
        return fp[0] * x / xp[0] if x > 0 else 0.0
    for i in range(1, len(xp)):
        if x <= xp[i]:
            t = (x - xp[i - 1]) / (xp[i] - xp[i - 1])
            return fp[i - 1] + t * (fp[i] - fp[i - 1])
    return fp[-1]


@njit(cache=True)
def _lugre(z, v, g, sig0, dt):
    """Exact exponential update of the LuGre bristle (angle units).
    v: slip speed (rad/s), g: Coulomb/Stribeck torque level (>= 0).
    Returns (z_new, torque)."""
    if g < 1e-3:
        return 0.0, 0.0
    zss = g / sig0 if v >= 0 else -g / sig0
    rate = sig0 * abs(v) / g
    zn = zss + (z - zss) * math.exp(-rate * dt)
    zmax = g / sig0
    if zn > zmax:
        zn = zmax
    elif zn < -zmax:
        zn = -zmax
    dz = (zn - z) / dt
    # bristle damping only near sticking (avoids extra damping in sliding)
    sig1 = 2.0 * math.sqrt(sig0 * 0.3) * math.exp(-(v / 0.5) ** 2)
    return zn, sig0 * zn + sig1 * dz


@njit(cache=True)
def _deadzone(phi, dphi, b, k, c, c_gap):
    """Spring with a dead zone of +-b (backlash); damping only in contact,
    plus the grease drag in the gap."""
    if phi > b:
        return k * (phi - b) + c * dphi
    if phi < -b:
        return k * (phi + b) + c * dphi
    return c_gap * dphi


@njit(cache=True)
def _mu(vsurf, muk, mus, vs, slope):
    a = abs(vsurf)
    return muk + (mus - muk) * math.exp(-(a / vs) ** 2) + slope * a


@njit(cache=True)
def step_block(st, p, c0, c1, n, rec, i0, tq_rpm, tq_nm, rng_cyl, fan_st, fan_q, fan_in, fan_ratio, fan_eff):
    dt = 1.0 / 48000.0
    th = st[0:9]
    om = st[9:18]
    ibs, ifd, rs, bh = p[K_IBS], p[K_IFD], p[K_RS], p[K_BH]
    J = np.empty(9)
    J[0], J[1], J[2], J[3], J[4] = p[K_JE], p[K_J1], p[K_J2], p[K_J3], p[K_J4]
    J[5] = p[K_JS]
    J[6] = p[K_JS]
    J[7] = p[K_M]
    J[8] = p[K_IZ]
    T = np.zeros(9)
    sig0 = p[K_SIG0]
    for k in range(n):
        f = (k + 0.5) / n
        thr = c0[C_THR] + f * (c1[C_THR] - c0[C_THR])
        mcf = c0[C_MC] + f * (c1[C_MC] - c0[C_MC])
        T[:] = 0.0
        # ---------------- engine stand-in (replace by v1's crank torque)
        rpm = om[0] * 60.0 / (2 * math.pi)
        # idle governor: PI to idle rpm, acts only when the driver is off
        err = (p[K_IDLE] - rpm) / p[K_IDLE]
        st[S_IDLEI] += err * dt * 3.0
        if st[S_IDLEI] < 0:
            st[S_IDLEI] = 0.0
        if st[S_IDLEI] > 0.5:
            st[S_IDLEI] = 0.5
        idle_thr = 1.2 * err + st[S_IDLEI]
        if idle_thr < 0:
            idle_thr = 0.0
        thr_eff = thr if thr > idle_thr else idle_thr
        gov = 1.0 - (rpm - p[K_GOV]) / 200.0
        if gov < 0:
            gov = 0.0
        if gov < thr_eff:
            thr_eff = gov
        T_full = _interp(rpm, tq_rpm, tq_nm)
        fric = (p[K_EFRIC] + p[K_EFRIC_RPM] * abs(rpm)) * math.tanh(om[0] / 2.0)
        T_ind = thr_eff * (T_full + p[K_EFRIC] + p[K_EFRIC_RPM] * rpm)
        if rpm < 80:
            T_ind = 0.0 if thr_eff < 0.01 else T_ind
        a6 = p[K_P6] * T_ind + p[K_P6F] * min(1.0, rpm / 300.0)
        a12 = p[K_P12] * (p[K_P6] * T_ind + p[K_P6F])
        ph = th[0]
        cyl = 0.0
        for h in range(1, 6):
            cyl += rng_cyl[h] * math.cos(0.5 * h * ph + rng_cyl[h + 6])
        T_eng = T_ind * (1.0 + p[K_CYLV] * cyl) + a6 * math.cos(6 * ph) + a12 * math.cos(12 * ph + 0.7) - fric
        # auxiliaries at the crank (2026-12-18, tank_aux_sound/auxsound/load.py): cooling fans
        # (T = Kf w|w|, n^3 power) and the generator (relay with hysteresis: full power above
        # cut-in, no-load torque below). T_eng stays the engine's net torque, so v1's load (from
        # T_eng) includes them; the drivetrain gets T_eng - T_aux
        if st[S_GENON] < 0.5:
            if rpm > p[K_AUX_GEN_CUT]:
                st[S_GENON] = 1.0
        elif rpm < 0.9 * p[K_AUX_GEN_CUT]:
            st[S_GENON] = 0.0
        T_aux = 0.0
        if om[0] > 1.0:
            # while the clutch takes the fans along or lets them go (fan_st, 2027-01-01): what it passes on
            if fan_st[FAN_TAKEN] > 0.5:
                T_aux = p[K_AUX_FAN] * om[0] * om[0]
            else:
                T_aux = 2.0 * fan_st[FAN_TORQUE] * fan_ratio / fan_eff
            if st[S_GENON] > 0.5:
                T_aux += p[K_AUX_GEN_P] / om[0]
            else:
                T_aux += p[K_AUX_GEN_NL]
        T[0] += T_eng - T_aux
        # ---------------- propeller shaft (engine -> gearbox input, 2 universal joints)
        # residual Cardan error of two joints with unequal angles: the rear
        # end lags the front by eps = A sin(2 th) (A = |b1^2 - b2^2| / 4)
        eps = p[K_CARDAN] * math.sin(2.0 * th[0])
        deps = p[K_CARDAN] * 2.0 * math.cos(2.0 * th[0]) * om[0]
        T_ps = p[K_KPS] * (th[0] - eps - th[1]) + p[K_CPS] * (om[0] - deps - om[1])
        T[0] -= T_ps
        T[1] += T_ps
        # ---------------- main clutch at the OLVAR input (multi-plate, LuGre)
        v = om[1] - om[2]
        N_mc = mcf * p[K_MC_NMAX]
        g = N_mc * p[K_MC_R] * p[K_MC_N] * _mu(v * p[K_MC_R], p[K_MC_MUK], p[K_MC_MUS], p[K_MC_VS], p[K_MC_SL])
        st[S_ZMC], T_mc = _lugre(st[S_ZMC], v, g, sig0, dt)
        T[1] -= T_mc
        T[2] += T_mc
        # oil churning on the input group
        T[2] -= p[K_CHURN] * om[2] * math.sqrt(abs(om[2]))
        # ---------------- central synchro (D 656/21 p.46): brake I to the housing,
        # or the accelerator cone driven from the engine side through
        # intermediate gear 22 (DOF 1, turns with the engine while the clutch is out);
        # both act on the first gear pair = the input group
        sync = c1[C_SYNC]
        T_sync = 0.0
        if sync < -0.5:
            T_sync = -p[K_SYNC_CAP] * math.tanh(om[2] / 1.0)
        elif sync > 0.5:
            vs_ = om[1] * p[K_SYNC_ACC] - om[2]
            T_sync = p[K_SYNC_CAP] * math.tanh(vs_ / 1.0)
            T[1] -= T_sync * p[K_SYNC_ACC]
        T[2] += T_sync
        # ---------------- dog clutch (engaged ratio with backlash)
        ratchet = 0.0
        engage = 0.0
        T_dog = 0.0
        phi = 0.0
        req = c1[C_DOGREQ]
        if st[S_DOGON] > 0.5:
            r = st[S_DOGRATIO]
            phi = th[2] / r - th[3] - st[S_DOGPHI0]
            dphi = om[2] / r - om[3]
            b = p[K_DOGB]
            if phi > b:                                     # the claws push, they do not pull
                T_dog = max(p[K_DOGK] * (phi - b) + p[K_DOGC] * dphi, 0.0)
            elif phi < -b:
                T_dog = min(p[K_DOGK] * (phi + b) + p[K_DOGC] * dphi, 0.0)
            if c1[C_DOGREL] > 0.5 and abs(T_dog) < 400.0:
                st[S_DOGON] = 0.0
            T[3] += T_dog
            T[2] -= T_dog / r
        elif req != 0.0:
            r = req
            dw = om[2] / r - om[3]
            if abs(dw) < p[K_DOGSLIP]:
                st[S_DOGON] = 1.0
                st[S_DOGRATIO] = r
                # the sleeve slides in where the dogs meet: start at the
                # driving flank, just touching
                sgn = 1.0 if dw >= 0 else -1.0
                st[S_DOGPHI0] = th[2] / r - th[3] - sgn * p[K_DOGB]
                engage = abs(dw) + 0.05
                st[S_RATCH] = 0.0
            else:
                # sleeve pressed on the dog faces: thrown back once per dog
                st[S_RATCH] += abs(dw) * dt * p[K_DOGN] / (2 * math.pi)
                if st[S_RATCH] >= 1.0:
                    st[S_RATCH] -= 1.0
                    ratchet = abs(dw)
        # ---------------- steering clutches (B+, B-, C+, C-) at the difference shaft
        T_st = np.zeros(4)
        N_st = np.zeros(4)
        slip_st = np.zeros(4)
        for j in range(4):
            fr = c0[C_ST0 + j] + f * (c1[C_ST0 + j] - c0[C_ST0 + j])
            i_x = p[K_IB] if j < 2 else p[K_IC]
            sgn = 1.0 if (j % 2) == 0 else -1.0
            vj = sgn * om[1] / i_x - om[4]
            slip_st[j] = vj
            N_st[j] = fr
            gj = fr * p[K_ST_CAP] * _mu(vj * p[K_ST_DRUM] * p[K_ST_R], p[K_ST_MUK], p[K_ST_MUS], p[K_ST_VS], p[K_ST_SL]) / p[K_ST_MUK]
            st[S_ZST + j], T_st[j] = _lugre(st[S_ZST + j], vj, gj, sig0 * 20, dt)
            T[4] += T_st[j]
            T[1] -= sgn * T_st[j] / i_x
        T[4] -= p[K_DDRAG] * om[4]
        # ---------------- half shafts / final drive compliance
        # barrel gear couplings at both ends of each intermediate shaft
        # (D 656/21 p.112): their backlash is a dead zone in the shaft twist;
        # inside it only the grease in the capsules drags
        phL = th[3] / ibs + th[4] - th[5] * ifd
        phR = th[3] / ibs - th[4] - th[6] * ifd
        dpL = om[3] / ibs + om[4] - om[5] * ifd
        dpR = om[3] / ibs - om[4] - om[6] * ifd
        T_hL = _deadzone(phL, dpL, p[K_HBL], p[K_KH], p[K_CH], p[K_HGAP_C])
        T_hR = _deadzone(phR, dpR, p[K_HBL], p[K_KH], p[K_CH], p[K_HGAP_C])
        T[3] -= (T_hL + T_hR) / ibs
        T[4] -= T_hL - T_hR
        T[5] += T_hL * ifd
        T[6] += T_hR * ifd
        # ---------------- brakes (at the final-drive input shafts)
        brl = c0[C_BRL] + f * (c1[C_BRL] - c0[C_BRL])
        brr = c0[C_BRR] + f * (c1[C_BRR] - c0[C_BRR])
        vL = om[5] * ifd
        vR = om[6] * ifd
        gL = brl * p[K_BR_NMAX] * p[K_BR_SE] * p[K_BR_R] * p[K_BR_N] * _mu(vL * p[K_BR_R], p[K_BR_MUK], p[K_BR_MUS], p[K_BR_VS], p[K_BR_SL])
        gR = brr * p[K_BR_NMAX] * p[K_BR_SE] * p[K_BR_R] * p[K_BR_N] * _mu(vR * p[K_BR_R], p[K_BR_MUK], p[K_BR_MUS], p[K_BR_VS], p[K_BR_SL])
        st[S_ZBL], T_bL = _lugre(st[S_ZBL], vL, gL, sig0 * 10, dt)
        st[S_ZBR], T_bR = _lugre(st[S_ZBR], vR, gR, sig0 * 10, dt)
        T[5] -= T_bL * ifd
        T[6] -= T_bR * ifd
        # ---------------- tracks and hull
        sL = rs * th[5] - (th[7] - bh * th[8])
        sR = rs * th[6] - (th[7] + bh * th[8])
        F_L = p[K_KT] * sL + p[K_CT] * (rs * om[5] - (om[7] - bh * om[8]))
        F_R = p[K_KT] * sR + p[K_CT] * (rs * om[6] - (om[7] + bh * om[8]))
        T[5] -= F_L * rs
        T[6] -= F_R * rs
        T[7] += F_L + F_R
        T[8] += bh * (F_R - F_L)
        T[7] -= p[K_MURR] * p[K_M] * 9.81 * math.tanh(om[7] / 0.05)
        T[8] -= p[K_MUT] * p[K_M] * 9.81 * p[K_LC] / 4 * math.tanh(om[8] / 0.01)
        # ---------------- integrate (semi-implicit Euler)
        a2 = T[2] / J[2]
        for d in range(9):
            om[d] += dt * T[d] / J[d]
            th[d] += dt * om[d]
        _fan_step(fan_st, fan_q, om[0] * fan_ratio, fan_in)
        # ---------------- record
        row = rec[i0 + k]
        row[0] = om[0]; row[1] = om[1]; row[2] = om[2]; row[3] = om[3]; row[4] = om[4]
        row[5] = om[5]; row[6] = om[6]; row[7] = om[7]; row[8] = om[8]
        row[9] = th[0]; row[10] = th[2]; row[11] = th[3]; row[12] = th[4]; row[13] = th[5]; row[14] = th[6]
        row[15] = T_eng; row[16] = T_mc; row[17] = v; row[18] = N_mc; row[19] = T_dog; row[20] = phi
        row[21] = T_hL; row[22] = T_hR; row[23] = T_bL; row[24] = T_bR
        row[25] = brl * p[K_BR_NMAX] * p[K_BR_SE]; row[26] = brr * p[K_BR_NMAX] * p[K_BR_SE]
        for j in range(4):
            row[27 + j] = T_st[j]
            row[31 + j] = N_st[j]
            row[35 + j] = slip_st[j]
        row[39] = T_sync; row[40] = ratchet; row[41] = engage
        row[42] = th[7]; row[43] = th[8]; row[44] = F_L; row[45] = F_R; row[46] = a2
        row[47] = st[S_DOGON]; row[48] = st[S_DOGRATIO] if st[S_DOGON] > 0.5 else 0.0
        row[49] = T_ps
        row[50] = 1.0 if abs(phL) < p[K_HBL] else 0.0
        row[51] = 1.0 if abs(phR) < p[K_HBL] else 0.0


class Chain:
    """Python wrapper; the C++ version is the same state + one call per block."""

    def __init__(self, rpm0=800.0, arr=1, seed=3):
        self.p = build_params(arr)
        self.arr = arr
        self.st = new_state()
        self.st[S_OM + 0] = rpm0 * 2 * math.pi / 60
        self.st[S_OM + 1] = self.st[S_OM + 0]
        self.st[S_OM + 2] = self.st[S_OM + 0]
        self.st[S_TH + 5] = 0.0
        self.fan_st = np.array(CLUTCH.START)
        self.fan_in = 1.0
        self.fan_stage = int(P("aux_load", "fan_stage"))
        rng = np.random.default_rng(seed)
        self.rng_cyl = np.concatenate([rng.normal(0, 1, 6), rng.uniform(0, 2 * np.pi, 6)])

    def set_arrangement(self, arr):
        """Claw rings moved while the output dog is out: the inertia of the input group
        changes (the input shaft keeps its speed; the synchro does the rest)."""
        if arr != self.arr:
            self.p[K_J2] = input_group_inertia(arr) + P("main_clutch", "driven_inertia")
            self.arr = arr

    def set_fan_stage(self, stage):
        """Cooling fan stage (1 = 1:1, 2 = 1:1.5; D 656/21 p.82) switched while running
        (review v4, 2026-12-18): only the fans' crank torque coefficient changes. The fans'
        own slip clutches (tank_aux_sound fan.py) carry the speed change; their slip is not
        a crank load here (aux_load uses the steady fan power, as before), unless they
        are just being taken along (set_fans)."""
        stage = 2 if int(stage) == 2 else 1
        self.p[K_AUX_FAN] = aux_load_coeffs(fan_stage=stage)[0]
        self.fan_stage = stage

    def set_fans(self, on):
        """The clutch of the cooling fans in / out (2027-01-01), as tanksnd_drivetrain_set_fans."""
        self.fan_in = 1.0 if on else 0.0

    def run(self, c0, c1, rec, i0, n):
        step_block(self.st, self.p, c0, c1, n, rec, i0, TQ_RPM, TQ_NM, self.rng_cyl, self.fan_st, CLUTCH.PARAMS,
                   self.fan_in, CLUTCH.drive_ratio(self.fan_stage), float(_aux_module().ETA_DRIVE))

    # helpers for the sequencer
    def w(self, i):
        return self.st[S_OM + i]

    def dog_on(self):
        return self.st[S_DOGON] > 0.5
